/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_idprop.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"
#include "BKE_unit.hh"
#include "BLI_listbase.h"
#include "BLI_math_geom.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "DNA_space_types.h"
#include "DNA_userdef_types.h"
#include "DNA_workspace_types.h"
#include "ED_mesh.hh"
#include "ED_mesh_sketch.hh"
#include "ED_numinput.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_transform_snap_object_context.hh"
#include "ED_view3d.hh"
#include "GPU_immediate.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"
#include "MEM_guardedalloc.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface.hh"
#include "UI_resources.hh"
#include "WM_api.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"
#include "bmesh.hh"

#include "exact_drawing.hh"
#include "mesh_sketch_annotations.hh"
#include "mesh_sketch_preferences.hh"

namespace blender::ed::mesh_sketch {

StringRef active_tool_id(const bContext *C)
{
  if (const bToolRef *tool = WM_toolsystem_ref_from_context(C)) {
    return tool->idname;
  }
  return {};
}

std::string format_length(const UnitSettings &units, const double length, const int precision)
{
  if (units.system != USER_UNIT_NONE) {
    char buffer[64];
    BKE_unit_value_as_string_scaled(
        buffer, sizeof(buffer), length, -precision, B_UNIT_LENGTH, units, false, true);
    return buffer;
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(precision) << length << " BU";
  return text.str();
}

void add_status_readout(bContext *C, WorkspaceStatus &status, const Span<std::string> fields)
{
  std::string text;
  for (const std::string &field : fields) {
    if (!field.empty()) {
      if (!text.empty()) {
        text += " | ";
      }
      text += field;
    }
  }

  ScrArea *area = CTX_wm_area(C);
  if (area) {
    for (const ARegion &region : area->regionbase) {
      if (region.runtime->visible && ELEM(region.regiontype, RGN_TYPE_TOOL_HEADER, RGN_TYPE_HEADER)) {
        ED_area_status_text(area, text.c_str());
        return;
      }
    }
  }
  status.item(std::move(text), ICON_NONE);
}

void clear_status(bContext *C)
{
  ED_area_status_text(CTX_wm_area(C), nullptr);
  ED_workspace_status_text(C, nullptr);
}

namespace {

namespace idprop = bke::idprop;
namespace snap = ed::transform;

enum class AnnotationKind : int { Linear, Angular, Guide };
using ScreenLine = std::array<float2, 2>;

constexpr float min_span = 1e-6f;
constexpr float pick_size = 9.0f;
constexpr const char *anchor_id_layer = ".mesh_sketch_anchor_id";
constexpr StringRef anchor_sequence_name("mesh_sketch_anchor_sequence");

struct Anchor {
  float3 position = float3(0);
  Object *object = nullptr;
  Vector<int> indices;
  Vector<int> vertex_ids;
  Vector<float> weights;
  int64_t native_vertex = 0;
  int64_t native_edge = 0;
  double parameter = 0.0;
};

struct Annotation {
  AnnotationKind kind = AnnotationKind::Linear;
  std::array<Anchor, 3> points;
  /* Linear: extension direction. Angular: plane normal. Guide: line direction. */
  float3 direction = float3(0);
  float offset = 0;
  bool selected = false;
  bool local_direction = false;
};

struct Pick {
  Anchor anchor;
  BMEdge *edge = nullptr;
  Vector<BMFace *> faces;
  float3 normal = float3(0);
  float3 native_direction = float3(0);
  bool snapped = false;
};

struct AnnotationLayout {
  Vector<ScreenLine, 48> lines;
  float2 label = float2(0);
  float measurement = 0;
  bool has_label = false;
};

struct AnnotationTool {
  ARegion *region = nullptr;
  std::string tool_id;
  snap::SnapObjectContext *snap_context = nullptr;
  std::unique_ptr<exact_drawing::Source> native;
  ViewOpsData *navigation = nullptr;
  void *draw_handle = nullptr;
  Annotation annotation;
  Pick hover;
  Vector<BMFace *> first_faces;
  Vector<float3> offset_directions;
  int offset_mode = 0;
  float3 plane_normal = float3(0, 0, 1);
  int stage = 0;
  int2 press_position = int2(0);
  bool dragging_guide = false;
  bool numeric = false;
  NumInput input{};
};

struct StrokeEdge {
  Object *object;
  BMEdge *edge;
  int64_t native_edge = 0;
  Vector<float3, 2> points;
};

struct EraseStroke {
  ARegion *region = nullptr;
  std::string tool_id;
  snap::SnapObjectContext *snap_context = nullptr;
  std::unique_ptr<exact_drawing::Source> native;
  void *draw_handle = nullptr;
  Vector<StrokeEdge> edges;
  float2 previous = float2(0);
};

static bool guides_visible(const Scene &scene)
{
  const IDProperty *props = scene.id.properties;
  const IDProperty *hidden = IDP_GetPropertyFromGroup_null(props, hidden_guides_name);
  return !hidden || hidden->type != IDP_BOOLEAN || !IDP_bool_get(hidden);
}

static IDProperty *annotations(Scene &scene)
{
  const IDProperty *props = scene.id.properties;
  return props ? IDP_GetPropertyTypeFromGroup(props, annotations_name, IDP_GROUP) : nullptr;
}

static void save_vector(IDProperty &record, const StringRef key, const float3 &value)
{
  IDP_AddToGroup(&record, idprop::create(key, Span<float>(&value.x, 3)).release());
}

static float3 read_vector(const IDProperty &record, const StringRef key)
{
  const IDProperty *value = IDP_GetPropertyTypeFromGroup(&record, key, IDP_ARRAY);
  if (!value || value->subtype != IDP_FLOAT || value->len != 3) {
    return float3(0);
  }
  return float3(IDP_array_float_get(value));
}

static void save_anchor(IDProperty &record, const StringRef key, const Anchor &anchor)
{
  auto point = idprop::create_group(key);
  save_vector(*point, "position", anchor.position);
  if (anchor.object && (anchor.native_vertex || anchor.native_edge)) {
    IDP_AddToGroup(point.get(), idprop::create("object", &anchor.object->id).release());
    const bool vertex = anchor.native_vertex != 0;
    IDP_AddToGroup(
        point.get(),
        idprop::create(vertex ? "native_vertex" : "native_edge",
                       std::to_string(vertex ? anchor.native_vertex : anchor.native_edge))
            .release());
    if (!vertex) {
      IDP_AddToGroup(point.get(), idprop::create("parameter", anchor.parameter).release());
    }
  }
  else if (anchor.object && !anchor.indices.is_empty()) {
    IDP_AddToGroup(point.get(), idprop::create("object", &anchor.object->id).release());
    IDP_AddToGroup(point.get(), idprop::create("indices", anchor.indices.as_span()).release());
    IDP_AddToGroup(point.get(), idprop::create("weights", anchor.weights.as_span()).release());
    if (!anchor.vertex_ids.is_empty()) {
      IDP_AddToGroup(point.get(),
                     idprop::create("vertex_ids", anchor.vertex_ids.as_span()).release());
    }
  }
  IDP_AddToGroup(&record, point.release());
}

static Anchor read_anchor(const IDProperty &record, const StringRef key)
{
  Anchor anchor;
  const IDProperty *point = IDP_GetPropertyTypeFromGroup(&record, key, IDP_GROUP);
  if (!point) {
    return anchor;
  }
  anchor.position = read_vector(*point, "position");
  const IDProperty *object = IDP_GetPropertyTypeFromGroup(point, "object", IDP_ID);
  const IDProperty *indices = IDP_GetPropertyTypeFromGroup(point, "indices", IDP_ARRAY);
  const IDProperty *weights = IDP_GetPropertyTypeFromGroup(point, "weights", IDP_ARRAY);
  anchor.object = object ? id_cast<Object *>(static_cast<ID *>(object->data.pointer)) : nullptr;
  const auto read_id = [&](const char *name) {
    const IDProperty *value = IDP_GetPropertyTypeFromGroup(point, name, IDP_STRING);
    int64_t id = 0;
    if (value) {
      const StringRef number(IDP_string_get(value));
      const auto result = std::from_chars(number.begin(), number.end(), id);
      if (result.ec == std::errc() && result.ptr == number.end() && id > 0) {
        return id;
      }
    }
    return int64_t(0);
  };
  anchor.native_vertex = read_id("native_vertex");
  anchor.native_edge = read_id("native_edge");
  if (anchor.native_edge) {
    if (const IDProperty *parameter = IDP_GetPropertyTypeFromGroup(point, "parameter", IDP_DOUBLE)) {
      anchor.parameter = IDP_double_get(parameter);
    }
  }
  if (anchor.object && indices && indices->subtype == IDP_INT && weights &&
      weights->subtype == IDP_FLOAT && indices->len == weights->len)
  {
    anchor.indices.extend(Span<int>(IDP_array_int_get(indices), indices->len));
    anchor.weights.extend(Span<float>(IDP_array_float_get(weights), weights->len));
    const IDProperty *ids = IDP_GetPropertyTypeFromGroup(point, "vertex_ids", IDP_ARRAY);
    if (ids && ids->subtype == IDP_INT && ids->len == indices->len) {
      anchor.vertex_ids.extend(Span<int>(IDP_array_int_get(ids), ids->len));
    }
  }
  return anchor;
}

static std::optional<Annotation> read_annotation(const IDProperty &record)
{
  if (record.type != IDP_GROUP) {
    return std::nullopt;
  }
  const IDProperty *kind = IDP_GetPropertyTypeFromGroup(&record, "kind", IDP_INT);
  if (!kind || IDP_int_get(kind) < 0 || IDP_int_get(kind) > int(AnnotationKind::Guide)) {
    return std::nullopt;
  }
  Annotation result;
  result.kind = AnnotationKind(IDP_int_get(kind));
  result.points = {
      read_anchor(record, "first"), read_anchor(record, "second"), read_anchor(record, "third")};
  result.direction = read_vector(record, "direction");
  if (const IDProperty *offset = IDP_GetPropertyTypeFromGroup(&record, "offset", IDP_FLOAT)) {
    result.offset = IDP_float_get(offset);
  }
  if (const IDProperty *selected = IDP_GetPropertyTypeFromGroup(&record, "selected", IDP_BOOLEAN))
  {
    result.selected = IDP_bool_get(selected);
  }
  if (const IDProperty *local = IDP_GetPropertyTypeFromGroup(
          &record, "local_direction", IDP_BOOLEAN))
  {
    result.local_direction = IDP_bool_get(local);
  }
  return result;
}

static void store_annotation(Scene &scene, const Annotation &annotation)
{
  IDProperty *root = annotations(scene);
  if (!root) {
    root = idprop::create_group(annotations_name).release();
    IDP_ReplaceInGroup(IDP_EnsureProperties(&scene.id), root);
  }
  int number = root->len + 1;
  std::string name;
  do {
    name = std::to_string(number++);
  } while (IDP_GetPropertyFromGroup(root, name));
  auto record = idprop::create_group(name);
  IDP_AddToGroup(record.get(), idprop::create("kind", int(annotation.kind)).release());
  IDP_AddToGroup(record.get(), idprop::create("offset", annotation.offset).release());
  IDP_AddToGroup(record.get(), idprop::create_bool("selected", annotation.selected).release());
  IDP_AddToGroup(record.get(),
                 idprop::create_bool("local_direction", annotation.local_direction).release());
  save_vector(*record, "direction", annotation.direction);
  save_anchor(*record, "first", annotation.points[0]);
  if (annotation.kind != AnnotationKind::Guide) {
    save_anchor(*record, "second", annotation.points[1]);
    if (annotation.kind == AnnotationKind::Angular) {
      save_anchor(*record, "third", annotation.points[2]);
    }
  }
  IDP_AddToGroup(root, record.release());
}

static void assign_anchor_ids(Scene &scene, Annotation &annotation)
{
  IDProperty *props = IDP_EnsureProperties(&scene.id);
  const IDProperty *sequence = IDP_GetPropertyTypeFromGroup(props, anchor_sequence_name, IDP_INT);
  int last_id = sequence ? IDP_int_get(sequence) : 0;
  Map<Object *, int> layer_offsets;
  for (Anchor &anchor : annotation.points) {
    if (!anchor.object || anchor.indices.is_empty()) {
      continue;
    }
    BMEditMesh *edit = BKE_editmesh_from_object(anchor.object);
    if (!edit) {
      continue;
    }
    BMesh *bm = edit->bm;
    const int offset = layer_offsets.lookup_or_add_cb(anchor.object, [&]() {
      int layer = CustomData_get_offset_named(&bm->vdata, CD_PROP_INT32, anchor_id_layer);
      if (layer < 0) {
        BM_data_layer_add_named(bm, &bm->vdata, CD_PROP_INT32, anchor_id_layer);
        layer = CustomData_get_offset_named(&bm->vdata, CD_PROP_INT32, anchor_id_layer);
      }
      else {
        BMIter iterator;
        BMVert *vertex;
        BM_ITER_MESH (vertex, &iterator, bm, BM_VERTS_OF_MESH) {
          last_id = std::max(last_id, BM_ELEM_CD_GET_INT(vertex, layer));
        }
      }
      return layer;
    });
    BM_mesh_elem_table_ensure(bm, BM_VERT);
    for (const int index : anchor.indices) {
      int id = 0;
      if (index >= 0 && index < bm->totvert) {
        BMVert *vertex = BM_vert_at_index(bm, index);
        id = BM_ELEM_CD_GET_INT(vertex, offset);
        if (id <= 0 && last_id < std::numeric_limits<int>::max()) {
          id = ++last_id;
          BM_ELEM_CD_SET_INT(vertex, offset, id);
        }
      }
      anchor.vertex_ids.append(id);
    }
  }
  for (Object *object : layer_offsets.keys()) {
    EDBMUpdate_Params update{};
    EDBM_update(id_cast<Mesh *>(object->data), &update);
  }
  if (!layer_offsets.is_empty()) {
    IDP_ReplaceInGroup(props, idprop::create(anchor_sequence_name, last_id).release());
  }
}

static float3 anchor_position(const Anchor &anchor)
{
  if (anchor.object && (anchor.native_vertex || anchor.native_edge)) {
    if (const auto local = exact_drawing::annotation_anchor(
            *anchor.object, anchor.native_vertex, anchor.native_edge, anchor.parameter))
    {
      return float3(math::transform_point(double4x4(anchor.object->object_to_world()), *local));
    }
    return anchor.position;
  }
  if (!anchor.object || anchor.object->type != OB_MESH || anchor.indices.is_empty()) {
    return anchor.position;
  }
  auto resolve_position = [&](const int count, auto position, auto identifier) {
    float3 co(0);
    for (const int i : anchor.indices.index_range()) {
      int index = anchor.indices[i];
      const int id = anchor.vertex_ids.is_empty() ? 0 : anchor.vertex_ids[i];
      if (id > 0 && (index < 0 || index >= count || identifier(index) != id)) {
        /* Topology edits can shift the index. If the measured vertex is gone, use its saved
         * position instead of accidentally measuring an unrelated vertex. */
        index = -1;
        for (int candidate = 0; candidate < count; candidate++) {
          if (identifier(candidate) == id) {
            index = candidate;
            break;
          }
        }
      }
      if (index < 0 || index >= count) {
        return anchor.position;
      }
      co += position(index) * anchor.weights[i];
    }
    return math::transform_point(anchor.object->object_to_world(), co);
  };
  if (BMEditMesh *edit = BKE_editmesh_from_object(anchor.object)) {
    BMesh *bm = edit->bm;
    BM_mesh_elem_table_ensure(bm, BM_VERT);
    const int offset = CustomData_get_offset_named(&bm->vdata, CD_PROP_INT32, anchor_id_layer);
    return resolve_position(
        bm->totvert,
        [&](int index) { return float3(BM_vert_at_index(bm, index)->co); },
        [&](int index) {
          return offset >= 0 ? BM_ELEM_CD_GET_INT(BM_vert_at_index(bm, index), offset) : 0;
        });
  }
  const Mesh &mesh = *id_cast<Mesh *>(anchor.object->data);
  const Span<float3> positions = mesh.vert_positions();
  const int *ids = static_cast<const int *>(
      CustomData_get_layer_named(&mesh.vert_data, CD_PROP_INT32, anchor_id_layer));
  return resolve_position(
      positions.size(),
      [&](int index) { return positions[index]; },
      [&](int index) { return ids ? ids[index] : 0; });
}

static std::optional<float2> project(const ARegion &region, const float3 &position)
{
  float2 screen;
  if (ED_view3d_project_float_global(&region, position, screen, V3D_PROJ_TEST_CLIP_NEAR) !=
      V3D_PROJ_RET_OK)
  {
    return std::nullopt;
  }
  return screen;
}

/* Clip the infinite line in homogeneous coordinates before projecting it. This keeps the
 * guide continuous in perspective, including when the saved anchor is outside the view. */
static std::optional<ScreenLine> guide_screen_line(const ARegion &region,
                                                   const float3 &anchor,
                                                   const float3 &direction)
{
  const auto *rv3d = static_cast<const RegionView3D *>(region.regiondata);
  const double4x4 projection{float4x4(rv3d->persmat)};
  const double4 point = projection * double4(double3(anchor), 1);
  const double4 step = projection * double4(double3(direction), 0);
  double low = -std::numeric_limits<double>::infinity();
  double high = -low;
  for (int axis = 0; axis < 3; axis++) {
    for (const int sign : {-1, 1}) {
      const double origin = point.w + sign * point[axis];
      const double slope = step.w + sign * step[axis];
      if (std::abs(slope) < 1e-12) {
        if (origin < 0) {
          return std::nullopt;
        }
      }
      else if (slope > 0) {
        low = std::max(low, -origin / slope);
      }
      else {
        high = std::min(high, -origin / slope);
      }
    }
  }
  if (!(low < high) || !std::isfinite(low) || !std::isfinite(high)) {
    return std::nullopt;
  }
  auto screen = [&](double parameter) {
    const double4 clip = point + parameter * step;
    return float2((clip.x / clip.w + 1) * region.winx * 0.5,
                  (clip.y / clip.w + 1) * region.winy * 0.5);
  };
  const ScreenLine line{screen(low), screen(high)};
  return math::distance_squared(line[0], line[1]) > 1e-4f ? std::optional(line) : std::nullopt;
}

static std::optional<float> line_parameter_from_cursor(const ARegion &region,
                                                       const float2 &mouse,
                                                       const float3 &origin,
                                                       const float3 &axis)
{
  float3 ray_origin, ray_direction;
  ED_view3d_win_to_ray(&region, mouse, ray_origin, ray_direction);
  const float alignment = math::dot(axis, ray_direction);
  const float denominator = 1 - alignment * alignment;
  if (denominator < 1e-6f) {
    return std::nullopt;
  }
  const float3 displacement = ray_origin - origin;
  return (math::dot(displacement, axis) - alignment * math::dot(displacement, ray_direction)) /
         denominator;
}

static std::optional<float3> point_on_plane(const ARegion &region,
                                            const float2 &mouse,
                                            const float3 &origin,
                                            const float3 &normal)
{
  float3 ray_origin, ray_direction;
  ED_view3d_win_to_ray(&region, mouse, ray_origin, ray_direction);
  const float denominator = math::dot(ray_direction, normal);
  if (std::abs(denominator) < 1e-6f) {
    return std::nullopt;
  }
  return ray_origin + ray_direction * (math::dot(origin - ray_origin, normal) / denominator);
}

static const ToolPreferences &annotation_style(const AnnotationKind kind)
{
  return kind == AnnotationKind::Guide ? tool_preferences(Tool::Guide, 0) :
                                         tool_preferences(Tool::Dimension, int(kind));
}

static void add_world_line(AnnotationLayout &layout,
                           const ARegion &region,
                           const float3 &a,
                           const float3 &b)
{
  const auto start = project(region, a);
  const auto end = project(region, b);
  if (start && end) {
    layout.lines.append({*start, *end});
  }
}

static void add_arrow(AnnotationLayout &layout, const float2 &tip, const float2 &tail)
{
  const float2 direction = math::normalize(tail - tip);
  const float2 side(-direction.y, direction.x);
  for (int sign : {-1, 1}) {
    layout.lines.append({tip, tip + U.pixelsize * (8 * direction + sign * 3 * side)});
  }
}

static AnnotationLayout annotation_layout(const ARegion &region, const Annotation &annotation)
{
  AnnotationLayout layout;
  const float3 p0 = anchor_position(annotation.points[0]);
  if (annotation.kind == AnnotationKind::Guide) {
    if (const auto line = guide_screen_line(region, p0, annotation.direction)) {
      layout.lines.append(*line);
    }
    return layout;
  }

  const float3 p1 = anchor_position(annotation.points[1]);
  float3 direction = annotation.direction;
  if (annotation.local_direction && annotation.points[0].object) {
    const Object &object = *annotation.points[0].object;
    direction = annotation.kind == AnnotationKind::Angular ?
                    math::transpose(float3x3(object.world_to_object())) * direction :
                    float3x3(object.object_to_world()) * direction;
  }
  if (annotation.kind == AnnotationKind::Linear) {
    const float3 span = p1 - p0;
    const float3 extension = math::normalize(direction);
    /* A projected dimension measures the separation of the parallel extension lines. */
    const float3 projected_span = span - extension * math::dot(span, extension);
    if (math::length_squared(projected_span) < min_span * min_span) {
      return layout;
    }
    const float3 a = p0 + annotation.offset * extension;
    const float3 b = a + projected_span;
    add_world_line(layout, region, p0, a);
    add_world_line(layout, region, p1, b);
    if (const auto start = project(region, a)) {
      if (const auto end = project(region, b)) {
        layout.lines.append({*start, *end});
        add_arrow(layout, *start, *end);
        add_arrow(layout, *end, *start);
        const float2 axis = math::normalize(*end - *start);
        layout.label = (*start + *end) / 2 + float2(-axis.y, axis.x) * 10.0f;
        layout.has_label = true;
      }
    }
    layout.measurement = math::length(projected_span);
    return layout;
  }

  const float3 p2 = anchor_position(annotation.points[2]);
  const float3 normal = math::normalize(direction);
  const float3 ray = p1 - p0;
  const float3 x = math::normalize(ray - normal * math::dot(ray, normal));
  const float3 y = math::normalize(math::cross(normal, x));
  const float3 second = p2 - p0;
  const float angle = std::atan2(math::dot(second, y), math::dot(second, x));
  if (math::length_squared(x) == 0 || math::length_squared(y) == 0 || std::abs(angle) < min_span ||
      annotation.offset < min_span)
  {
    return layout;
  }
  auto arc_point = [&](float theta) {
    return p0 + annotation.offset * (x * std::cos(theta) + y * std::sin(theta));
  };
  add_world_line(layout, region, p0, arc_point(0));
  add_world_line(layout, region, p0, arc_point(angle));
  constexpr int segments = 32;
  for (int i = 0; i < segments; i++) {
    add_world_line(
        layout, region, arc_point(angle * i / segments), arc_point(angle * (i + 1) / segments));
  }
  if (const auto start = project(region, arc_point(0))) {
    if (const auto next = project(region, arc_point(angle / segments))) {
      add_arrow(layout, *start, *next);
    }
  }
  if (const auto end = project(region, arc_point(angle))) {
    if (const auto prev = project(region, arc_point(angle * (segments - 1) / segments))) {
      add_arrow(layout, *end, *prev);
    }
  }
  if (const auto midpoint = project(region, arc_point(angle * 0.5f))) {
    const float2 center = project(region, p0).value_or(*midpoint);
    layout.label = *midpoint + 13 * math::normalize(*midpoint - center);
    layout.has_label = true;
  }
  layout.measurement = std::abs(angle);
  return layout;
}

static void draw_lines(Span<ScreenLine> lines,
                       const float4 &color,
                       const float width,
                       const bool dashed = false)
{
  if (lines.is_empty()) {
    return;
  }
  Vector<ScreenLine, 128> dashes;
  if (dashed) {
    const float dash_length = 6 * U.pixelsize;
    for (const ScreenLine &line : lines) {
      const float length = math::distance(line[0], line[1]);
      const float2 axis = math::normalize(line[1] - line[0]);
      for (float t = 0; t < length; t += dash_length * 2) {
        dashes.append({line[0] + axis * t, line[0] + axis * std::min(length, t + dash_length)});
      }
    }
    lines = dashes;
  }
  if (lines.is_empty()) {
    return;
  }
  const auto blend = GPU_blend_get();
  GPU_blend(GPU_BLEND_ALPHA);
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_UNIFORM_COLOR);
  float viewport[4];
  GPU_viewport_size_get_f(viewport);
  immUniform2fv("viewportSize", &viewport[2]);
  immUniform1f("lineWidth", width * U.pixelsize);
  immUniformColor4fv(color);
  immBegin(GPU_PRIM_LINES, lines.size() * 2);
  for (const ScreenLine &line : lines) {
    for (const float2 &point : line) {
      immVertex3f(pos, point.x, point.y, 0);
    }
  }
  immEnd();
  immUnbindProgram();
  GPU_blend(blend);
}

static std::string format_scene_length(const Scene &scene, const float length)
{
  return format_length(scene.unit, length, global_preferences().decimal_precision);
}

static void draw_measurement(const float2 &position,
                             const std::string &label,
                             const ToolPreferences &style)
{
  uiFontStyle font = ui::style_get()->widget;
  font.points = style.label_font_size;
  const auto blend = GPU_blend_get();
  GPU_blend(GPU_BLEND_ALPHA);
  ui::fontstyle_draw_simple_backdrop(&font,
                                     position.x,
                                     position.y,
                                     label,
                                     style.annotation_color,
                                     float4(0.06f, 0.06f, 0.06f, 0.9f));
  GPU_blend(blend);
}

static std::string format_measurement(const Scene &scene,
                                      const AnnotationKind kind,
                                      const float value)
{
  if (kind != AnnotationKind::Angular) {
    return format_scene_length(scene, value);
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(global_preferences().decimal_precision);
  if (annotation_style(kind).radians) {
    text << value << " rad";
  }
  else {
    text << value * 180 / M_PI << "°";
  }
  return text.str();
}

static void draw_annotation(const Scene &scene,
                            const ARegion &region,
                            const Annotation &annotation)
{
  const auto &style = annotation_style(annotation.kind);
  const auto layout = annotation_layout(region, annotation);
  const float4 color = annotation.selected ? float4(1, 0.55f, 0.15f, 1) : style.annotation_color;
  draw_lines(
      layout.lines, color, style.annotation_width, annotation.kind == AnnotationKind::Guide);
  if (layout.has_label && style.show_measurements) {
    draw_measurement(
        layout.label, format_measurement(scene, annotation.kind, layout.measurement), style);
  }
}

static void draw_saved_annotations(const bContext *C, ARegion *region, void *)
{
  const View3D *view = CTX_wm_view3d(C);
  if (!view || (view->flag2 & V3D_HIDE_OVERLAYS)) {
    return;
  }
  Scene &scene = *CTX_data_scene(C);
  if (const IDProperty *root = annotations(scene)) {
    for (const IDProperty &record : root->data.group) {
      if (const auto annotation = read_annotation(record)) {
        if (annotation->kind != AnnotationKind::Guide || guides_visible(scene)) {
          draw_annotation(scene, *region, *annotation);
        }
      }
    }
  }
}

static std::optional<Pick> pick_mesh(bContext *C,
                                     snap::SnapObjectContext *context,
                                     const float2 &mouse,
                                     const eSnapMode modes,
                                     float distance,
                                     const snap::SnapObjectParams *snap_params = nullptr,
                                     const float3 *previous = nullptr,
                                     const float3 *initial = nullptr)
{
  snap::SnapObjectParams params = snap_params ? *snap_params : snap::SnapObjectParams{};
  params.edit_mode_type = modes & (SCE_SNAP_TO_FACE | SCE_SNAP_TO_FACE_MIDPOINT |
                                   SCE_SNAP_INDIVIDUAL_NEAREST) ?
                              snap::SNAP_GEOM_FINAL :
                              snap::SNAP_GEOM_EDIT;
  params.occlusion_test = snap::SNAP_OCCLUSION_AS_SEEM;
  const Object *evaluated = nullptr;
  int index = -1;
  Pick pick;
  const eSnapMode type = snap::snap_object_project_view3d_ex(
      context,
      CTX_data_ensure_evaluated_depsgraph(C),
      CTX_wm_region(C),
      CTX_wm_view3d(C),
      modes,
      &params,
      initial ? &initial->x : nullptr,
      mouse,
      previous ? &previous->x : nullptr,
      &distance,
      pick.anchor.position,
      nullptr,
      &index,
      &evaluated,
      nullptr,
      pick.normal);
  if (type == SCE_SNAP_TO_NONE) {
    return std::nullopt;
  }
  pick.snapped = true;
  if (!evaluated) {
    return pick;
  }
  Object *object = DEG_get_original(const_cast<Object *>(evaluated));
  BMEditMesh *edit = object->type == OB_MESH && !id_cast<Mesh *>(object->data)->solid_storage ?
                         BKE_editmesh_from_object(object) :
                         nullptr;
  if (!edit || index < 0) {
    return pick;
  }

  BMesh *bm = edit->bm;
  pick.anchor.object = object;
  BM_mesh_elem_index_ensure(bm, BM_VERT);
  BMIter iter;
  BMFace *face;
  if (ELEM(type, SCE_SNAP_TO_POINT, SCE_SNAP_TO_EDGE_ENDPOINT) && index < bm->totvert) {
    BM_mesh_elem_table_ensure(bm, BM_VERT);
    BMVert *vertex = BM_vert_at_index(bm, index);
    pick.anchor.indices.append(index);
    pick.anchor.weights.append(1);
    BM_ITER_ELEM (face, &iter, vertex, BM_FACES_OF_VERT) {
      if (!BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
        pick.faces.append(face);
      }
    }
  }
  else if (ELEM(type,
                SCE_SNAP_TO_EDGE,
                SCE_SNAP_TO_EDGE_MIDPOINT,
                SCE_SNAP_TO_EDGE_PERPENDICULAR) &&
           index < bm->totedge)
  {
    BM_mesh_elem_table_ensure(bm, BM_EDGE);
    pick.edge = BM_edge_at_index(bm, index);
    if (BM_elem_flag_test(pick.edge, BM_ELEM_HIDDEN)) {
      return std::nullopt;
    }
    const float4x4 world = object->object_to_world();
    const float3 a = math::transform_point(world, float3(pick.edge->v1->co));
    const float3 b = math::transform_point(world, float3(pick.edge->v2->co));
    const float3 delta = b - a;
    const float squared_length = math::length_squared(delta);
    if (squared_length < min_span * min_span) {
      return std::nullopt;
    }
    float t = std::clamp(math::dot(pick.anchor.position - a, delta) / squared_length, 0.0f, 1.0f);
    /* An edge hit can win at a raster-rounded endpoint. Keep exact vertex attachment there. */
    const float3 &endpoint = t <= 0.5f ? a : b;
    if (type == SCE_SNAP_TO_EDGE) {
      if (const auto projected = project(*CTX_wm_region(C), endpoint)) {
        if (math::distance(mouse, *projected) <= 1.5f * U.pixelsize) {
          t = t <= 0.5f ? 0 : 1;
        }
      }
    }
    if (t == 0 || t == 1) {
      pick.anchor.position = endpoint;
      pick.anchor.indices = {BM_elem_index_get(t == 0 ? pick.edge->v1 : pick.edge->v2)};
      pick.anchor.weights = {1};
    }
    else {
      pick.anchor.indices = {BM_elem_index_get(pick.edge->v1), BM_elem_index_get(pick.edge->v2)};
      pick.anchor.weights = {1 - t, t};
    }
    BM_ITER_ELEM (face, &iter, pick.edge, BM_FACES_OF_EDGE) {
      if (!BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
        pick.faces.append(face);
      }
    }
  }
  else if (ELEM(type, SCE_SNAP_TO_FACE, SCE_SNAP_TO_FACE_MIDPOINT, SCE_SNAP_INDIVIDUAL_NEAREST) &&
           index < bm->totface)
  {
    BM_mesh_elem_table_ensure(bm, BM_FACE);
    face = BM_face_at_index(bm, index);
    pick.faces.append(face);
    Vector<float3, 8> positions;
    BMLoop *loop;
    BM_ITER_ELEM (loop, &iter, face, BM_LOOPS_OF_FACE) {
      positions.append(math::transform_point(object->object_to_world(), float3(loop->v->co)));
      pick.anchor.indices.append(BM_elem_index_get(loop->v));
    }
    pick.anchor.weights.resize(positions.size());
    interp_weights_poly_v3(pick.anchor.weights.data(),
                           reinterpret_cast<float (*)[3]>(positions.data()),
                           positions.size(),
                           pick.anchor.position);
  }
  return pick;
}

static std::array<float3, 2> edge_coordinates(const Object &object, const BMEdge &edge)
{
  return {math::transform_point(object.object_to_world(), float3(edge.v1->co)),
          math::transform_point(object.object_to_world(), float3(edge.v2->co))};
}

static const exact_drawing::Curve *native_curve(const exact_drawing::Geometry &geometry,
                                                const int64_t id)
{
  for (const auto &curve : geometry.curves) {
    if (curve.id == id) {
      return &curve;
    }
  }
  return nullptr;
}

static Vector<float3, 2> native_edge_points(const exact_drawing::Source &source, const int64_t id)
{
  Vector<float3, 2> points;
  const auto &geometry = source.source().geometry();
  const auto *edge = exact_drawing::Index{&geometry}.edge(id);
  const auto *curve = edge ? native_curve(geometry, edge->curve_id) : nullptr;
  if (curve) {
    const double4x4 world(source.object().object_to_world());
    for (int i = 0; i <= 48; ++i) {
      const double t = math::interpolate(edge->parameter_range[0], edge->parameter_range[1], i / 48.0);
      if (const auto point = exact_drawing::evaluate_curve(*curve, t)) {
        points.append(float3(math::transform_point(world, point->position)));
      }
    }
  }
  return points;
}

static std::optional<Pick> pick_native(const exact_drawing::Source &source,
                                       const ARegion &region,
                                       const float2 &mouse,
                                       const eSnapMode modes,
                                       const float radius,
                                       const float3 *previous = nullptr)
{
  const auto &geometry = source.source().geometry();
  const double4x4 world(source.object().object_to_world());
  const auto &rv3d = *static_cast<const RegionView3D *>(region.regiondata);
  float best = radius;
  float best_depth = -std::numeric_limits<float>::infinity();
  std::optional<Pick> result;
  auto consider = [&](const float3 &point, const int64_t vertex, const int64_t edge,
                      const double t, const float3 &direction) {
    if (const auto screen = project(region, point)) {
      const float distance = math::distance(*screen, mouse);
      const float depth = math::transform_point(float4x4(rv3d.viewmat), point).z;
      if (distance < best || (distance == best && depth > best_depth)) {
        best = distance;
        best_depth = depth;
        result.emplace();
        result->anchor.position = point;
        result->anchor.object = &source.object();
        result->anchor.native_vertex = vertex;
        result->anchor.native_edge = edge;
        result->anchor.parameter = t;
        result->native_direction = direction;
        result->snapped = true;
      }
    }
  };
  if (modes & SCE_SNAP_TO_POINT) {
    for (const auto &vertex : geometry.vertices) {
      consider(float3(math::transform_point(world, vertex.position)), vertex.id, 0, 0, float3(0));
    }
  }
  if (!(modes & (SCE_SNAP_TO_EDGE | SCE_SNAP_TO_EDGE_MIDPOINT | SCE_SNAP_TO_EDGE_PERPENDICULAR))) {
    return result;
  }
  for (const auto &edge : geometry.edges) {
    const auto *curve = native_curve(geometry, edge.curve_id);
    if (!curve) {
      continue;
    }
    const double a = edge.parameter_range[0], b = edge.parameter_range[1];
    auto evaluate = [&](const double t) -> std::optional<float3> {
      if (const auto value = exact_drawing::evaluate_curve(*curve, t)) {
        return float3(math::transform_point(world, value->position));
      }
      return std::nullopt;
    };
    auto consider_parameter = [&](const double t) {
      const auto position = evaluate(t);
      const auto left = exact_drawing::evaluate_curve(*curve, std::max(a, t - (b - a) / 10000));
      const auto right = exact_drawing::evaluate_curve(*curve, std::min(b, t + (b - a) / 10000));
      if (position && left && right) {
        const double3 tangent = math::transform_direction(world, right->position - left->position);
        consider(*position, 0, edge.id, t, float3(math::normalize(tangent)));
      }
    };
    if (modes & SCE_SNAP_TO_EDGE_MIDPOINT) {
      consider_parameter((a + b) / 2);
      continue;
    }
    auto point_a = evaluate(a);
    auto screen_a = point_a ? project(region, *point_a) : std::nullopt;
    double segment_start = a;
    double nearest = a;
    double nearest_start = a;
    double nearest_end = a;
    float nearest_distance = best + 1;
    for (int i = 1; i <= 48; ++i) {
      const double t = math::interpolate(a, b, i / 48.0);
      const auto point_b = evaluate(t);
      const auto screen_b = point_b ? project(region, *point_b) : std::nullopt;
      if (screen_a && screen_b) {
        const float2 delta = *screen_b - *screen_a;
        const float screen_length = math::length_squared(delta);
        if ((modes & SCE_SNAP_TO_EDGE_PERPENDICULAR) && previous) {
          const float3 span = *point_b - *point_a;
          const float length = math::length_squared(span);
          if (length > 0) {
            const float u = math::dot(*previous - *point_a, span) / length;
            if (u >= 0 && u <= 1) {
              consider_parameter(math::interpolate(segment_start, t, double(u)));
            }
          }
        }
        if ((modes & SCE_SNAP_TO_EDGE) && screen_length > 0) {
          const float u = std::clamp(math::dot(mouse - *screen_a, delta) / screen_length, 0.0f, 1.0f);
          const float distance = math::distance(mouse, *screen_a + delta * u);
          if (distance < nearest_distance) {
            nearest_distance = distance;
            nearest = math::interpolate(segment_start, t, double(u));
            nearest_start = segment_start;
            nearest_end = t;
          }
        }
      }
      segment_start = t;
      point_a = point_b;
      screen_a = screen_b;
    }
    if (nearest_end > nearest_start) {
      /* Refine a curved hit against the exact support inside its closest screen segment. */
      auto distance_at = [&](double t) {
        const auto point = evaluate(t);
        const auto screen = point ? project(region, *point) : std::nullopt;
        return screen ? math::distance_squared(mouse, *screen) :
                        std::numeric_limits<float>::infinity();
      };
      for (int step = 0; step < 12; ++step) {
        const double left = math::interpolate(nearest_start, nearest_end, 1.0 / 3);
        const double right = math::interpolate(nearest_start, nearest_end, 2.0 / 3);
        if (distance_at(left) <= distance_at(right)) {
          nearest_end = right;
        }
        else {
          nearest_start = left;
        }
      }
      if (distance_at((nearest_start + nearest_end) / 2) < distance_at(nearest)) {
        nearest = (nearest_start + nearest_end) / 2;
      }
      consider_parameter(nearest);
    }
  }
  return result;
}

static void add_world_polyline(AnnotationLayout &layout,
                               const ARegion &region,
                               const Span<float3> points)
{
  for (int i = 1; i < points.size(); ++i) {
    add_world_line(layout, region, points[i - 1], points[i]);
  }
}

static float3 face_normal(const Object &object, const BMFace &face)
{
  return math::normalize(math::transpose(float3x3(object.world_to_object())) * float3(face.no));
}

static void append_direction(Vector<float3> &directions, const float3 &axis)
{
  if (math::length_squared(axis) < min_span * min_span) {
    return;
  }
  const float3 direction = math::normalize(axis);
  if (std::none_of(directions.begin(), directions.end(), [&](const float3 &existing) {
        return std::abs(math::dot(existing, direction)) > 0.9999f;
      }))
  {
    directions.append(direction);
  }
}

static void linear_directions(AnnotationTool &tool)
{
  const auto &points = tool.annotation.points;
  const float3 span = math::normalize(points[1].position - points[0].position);
  Vector<float3> normals;
  if (points[0].object && points[0].object == points[1].object) {
    for (const BMFace *face : tool.first_faces) {
      if (tool.hover.faces.contains(const_cast<BMFace *>(face))) {
        append_direction(normals, face_normal(*points[0].object, *face));
      }
    }
  }
  tool.offset_directions.clear();
  for (const float3 &normal : normals) {
    append_direction(tool.offset_directions, normal - span * math::dot(normal, span));
  }
  tool.offset_mode = 0;
  if (tool.offset_directions.is_empty()) {
    append_direction(tool.offset_directions, math::cross(tool.plane_normal, span));
    if (tool.offset_directions.is_empty()) {
      append_direction(tool.offset_directions, math::cross(float3(0, 1, 0), span));
    }
    if (tool.offset_directions.is_empty()) {
      append_direction(tool.offset_directions, math::cross(float3(1, 0, 0), span));
    }
  }
  else {
    /* N cycles from face-normal extrusion through in-face offsets, then legal projections. */
    for (const float3 &normal : normals) {
      append_direction(tool.offset_directions, math::cross(normal, span));
    }
    for (int i = 0; i < 3; i++) {
      float3 axis(0);
      axis[i] = 1;
      if (std::abs(span[i]) > 1e-5f && std::abs(span[i]) < 0.9999f &&
          std::any_of(normals.begin(), normals.end(), [&](const float3 &normal) {
            return std::abs(math::dot(normal, axis)) < 1e-5f;
          }))
      {
        append_direction(tool.offset_directions, axis);
      }
    }
  }
  tool.annotation.direction = tool.offset_directions.first();
}

static Pick dimension_pick(bContext *C, const AnnotationTool &tool, const wmEvent &event)
{
  const float2 mouse(event.mval);
  const Scene &scene = *CTX_data_scene(C);
  const ToolSettings &settings = *scene.toolsettings;
  const View3D &view = *CTX_wm_view3d(C);
  const float3 origin = tool.stage == 0 ? float3(scene.cursor.location) :
                                          tool.annotation.points[0].position;
  Pick pick;
  pick.normal = tool.plane_normal;
  pick.anchor.position =
      point_on_plane(*tool.region, mouse, origin, tool.plane_normal).value_or(origin);
  const bool use_snap = bool(settings.snap_flag & SCE_SNAP) != bool(event.modifier & KM_CTRL);
  if (!use_snap || (event.modifier & KM_SHIFT)) {
    return pick;
  }

  const eSnapMode modes = settings.snap_mode;
  const float3 *previous = tool.stage > 0 ? &origin : nullptr;
  const float radius = 2 * global_preferences().snap_strength * U.pixelsize;
  snap::SnapObjectParams params = exact_drawing::snap_params_from_tool_settings(settings);
  params.grid_size = ED_view3d_grid_view_scale(&scene, &view, tool.region, nullptr);
  constexpr eSnapMode surface_modes = SCE_SNAP_TO_FACE | SCE_SNAP_TO_FACE_MIDPOINT |
                                      SCE_SNAP_INDIVIDUAL_NEAREST;
  eSnapMode edge_vertex_modes = modes & (SCE_SNAP_TO_GEOM & ~surface_modes);
  if (edge_vertex_modes & SCE_SNAP_TO_EDGE_MIDPOINT) {
    edge_vertex_modes &= ~SCE_SNAP_TO_EDGE;
  }
  if (!previous) {
    edge_vertex_modes &= ~SCE_SNAP_TO_EDGE_PERPENDICULAR;
  }
  if (edge_vertex_modes != SCE_SNAP_TO_NONE) {
    const bool include_native = tool.native &&
                                !(params.snap_target_select & SCE_SNAP_TARGET_NOT_ACTIVE);
    if (include_native) {
      if (auto hit = pick_native(
              *tool.native, *tool.region, mouse, edge_vertex_modes, radius, previous))
      {
        return std::move(*hit);
      }
    }
    auto external_params = params;
    if (tool.native) {
      external_params.snap_target_select |= SCE_SNAP_TARGET_NOT_ACTIVE;
    }
    if (auto hit = pick_mesh(
            C, tool.snap_context, mouse, edge_vertex_modes, radius, &external_params, previous))
    {
      return std::move(*hit);
    }
  }
  if ((edge_vertex_modes & SCE_SNAP_TO_EDGE) && !(view.flag2 & V3D_HIDE_OVERLAYS)) {
    float distance = radius;
    if (snap_construction_line(scene, *tool.region, mouse, distance, pick.anchor.position)) {
      pick.snapped = true;
      return pick;
    }
  }
  eSnapMode faces = modes & surface_modes;
  if (modes & SCE_SNAP_INDIVIDUAL_PROJECT) {
    faces |= SCE_SNAP_TO_FACE;
  }
  if (faces & SCE_SNAP_TO_FACE_MIDPOINT) {
    faces = SCE_SNAP_TO_FACE_MIDPOINT;
  }
  if ((faces | (modes & SCE_SNAP_TO_GRID)) != SCE_SNAP_TO_NONE) {
    const float3 *initial = faces & SCE_SNAP_INDIVIDUAL_NEAREST ? &pick.anchor.position : nullptr;
    if (auto hit = pick_mesh(C,
                             tool.snap_context,
                             mouse,
                             faces | (modes & SCE_SNAP_TO_GRID),
                             radius,
                             &params,
                             previous,
                             initial))
    {
      return std::move(*hit);
    }
  }
  if ((modes & SCE_SNAP_TO_VOLUME) &&
      exact_drawing::snap_to_volume(tool.snap_context,
                                    CTX_data_ensure_evaluated_depsgraph(C),
                                    tool.region,
                                    &view,
                                    settings,
                                    params,
                                    mouse,
                                    pick.anchor.position))
  {
    pick.snapped = true;
    return pick;
  }
  if (modes & SCE_SNAP_TO_INCREMENT) {
    const double3 anchor(origin);
    const float3 unsnapped = pick.anchor.position;
    exact_drawing::snap_incremental(scene,
                                    view,
                                    *tool.region,
                                    settings,
                                    previous ? Span<double3>(&anchor, 1) : Span<double3>(),
                                    pick.anchor.position);
    pick.snapped = math::distance_squared(unsnapped, pick.anchor.position) > 1e-12f;
  }
  return pick;
}

static void update_dimension(bContext *C, AnnotationTool &tool, const wmEvent &event)
{
  Annotation &annotation = tool.annotation;
  const float2 mouse(event.mval);
  if (annotation.kind == AnnotationKind::Linear && tool.stage == 2) {
    const float3 start = annotation.points[0].position;
    const float3 end = annotation.points[1].position;
    const float3 midpoint = (start + end) * 0.5f;
    const float3 span = math::normalize(end - start);
    const float3 direction = tool.offset_directions[tool.offset_mode];
    const float3 normal = math::normalize(math::cross(span, direction));
    if (const auto point = point_on_plane(*tool.region, mouse, midpoint, normal)) {
      const float3 other = math::cross(normal, span);
      annotation.offset = math::dot(*point - midpoint, other) / math::dot(direction, other);
      annotation.direction = direction;
    }
    return;
  }

  tool.hover = dimension_pick(C, tool, event);
  if (annotation.kind == AnnotationKind::Angular && tool.stage > 0) {
    const float3 origin = annotation.points[0].position;
    const float3 delta = tool.hover.anchor.position - origin;
    const float height = math::dot(delta, tool.plane_normal);
    if (std::abs(height) > min_span) {
      tool.hover.anchor.position -= tool.plane_normal * height;
    }
  }
  if (annotation.kind == AnnotationKind::Angular && tool.stage == 2) {
    const float3 origin = annotation.points[0].position;
    if (const auto point = point_on_plane(*tool.region, mouse, origin, tool.plane_normal)) {
      const float length = math::distance(*point, origin);
      if (length > min_span && !(event.modifier & KM_ALT)) {
        annotation.offset = length;
      }
    }
  }
}

static void update_guide(bContext *C, AnnotationTool &tool, const wmEvent &event)
{
  const ToolPreferences &style = tool_preferences(Tool::Guide, 0);
  const float2 mouse(event.mval);
  if (tool.stage == 0) {
    if (tool.native) {
      tool.hover = pick_native(*tool.native, *tool.region, mouse, SCE_SNAP_TO_EDGE,
                               style.pick_radius * U.pixelsize).value_or(Pick{});
    }
    else {
      auto pick = pick_mesh(
          C, tool.snap_context, mouse, SCE_SNAP_TO_EDGE, style.pick_radius * U.pixelsize);
      tool.hover = pick && pick->edge && !pick->faces.is_empty() ? std::move(*pick) : Pick{};
    }
    return;
  }

  const float3 origin = tool.hover.anchor.position;
  const float3 direction = tool.annotation.direction;
  const Object &object = *tool.hover.anchor.object;
  float best_score = std::numeric_limits<float>::infinity();
  float3 best_axis(0);
  float offset = tool.annotation.offset;
  Vector<float3, 2> normals;
  for (const BMFace *face : tool.hover.faces) {
    normals.append(face_normal(object, *face));
  }
  if (tool.native) {
    normals.append(tool.plane_normal);
  }
  for (const float3 &normal : normals) {
    const float3 side = math::normalize(math::cross(normal, direction));
    const auto distance = line_parameter_from_cursor(*tool.region, mouse, origin, side);
    if (!distance) {
      continue;
    }
    const auto line = guide_screen_line(*tool.region, origin + side * *distance, direction);
    if (!line) {
      continue;
    }
    const float screen_distance = dist_squared_to_line_segment_v2(mouse, (*line)[0], (*line)[1]);
    /* Favor the nearest guide that can reach the pointer with a small 3D offset. */
    const float score = screen_distance + std::abs(*distance) * 0.01f;
    if (score < best_score) {
      best_score = score;
      best_axis = side;
      offset = *distance;
    }
  }
  if (math::length_squared(best_axis) == 0) {
    return;
  }
  if (!(event.modifier & KM_SHIFT) && !tool.numeric) {
    const eSnapMode modes = SCE_SNAP_TO_POINT | SCE_SNAP_TO_EDGE;
    const float radius = 2 * global_preferences().snap_strength * U.pixelsize;
    const auto snap_point = tool.native ? pick_native(*tool.native, *tool.region, mouse, modes, radius) :
                                          pick_mesh(C, tool.snap_context, mouse, modes, radius);
    if (snap_point) {
      offset = math::dot(snap_point->anchor.position - origin, best_axis);
    }
  }
  if (tool.numeric && hasNumInput(&tool.input)) {
    const float sign = offset < 0 ? -1 : 1;
    if (applyNumInput(&tool.input, &offset)) {
      offset = std::abs(offset) * sign;
    }
  }
  tool.annotation.points[0].position = origin + best_axis * offset;
  tool.annotation.offset = offset;
}

static void draw_dimension_target(const ARegion &region, const Pick &pick)
{
  const auto position = project(region, pick.anchor.position);
  if (!position) {
    return;
  }
  const float2 center = *position;
  const float size = (pick.snapped ? 6.0f : 4.0f) * U.pixelsize;
  const float2 x(size, 0), y(0, size);
  if (pick.snapped) {
    const ScreenLine diamond[] = {{center + x, center + y},
                                  {center + y, center - x},
                                  {center - x, center - y},
                                  {center - y, center + x}};
    const Span<ScreenLine> outline(diamond, std::size(diamond));
    draw_lines(outline, float4(0.04f, 0.04f, 0.04f, 1), 3.5f);
    draw_lines(outline, float4(1.0f, 0.75f, 0.0f, 1), 1.5f);
  }
  else {
    const ScreenLine cross[] = {{center - x, center + x}, {center - y, center + y}};
    draw_lines({cross, std::size(cross)}, float4(0.85f, 0.85f, 0.85f, 1), 1.5f);
  }
}

static Annotation annotation_preview(const AnnotationTool &tool)
{
  Annotation preview = tool.annotation;
  if (preview.kind == AnnotationKind::Angular && tool.stage == 2) {
    preview.points[2] = tool.hover.anchor;
    preview.points[2].object = nullptr;
  }
  return preview;
}

static void draw_tool_preview(const bContext *C, ARegion *region, void *arg)
{
  const auto &tool = *static_cast<const AnnotationTool *>(arg);
  if (region != tool.region || tool.tool_id != active_tool_id(C)) {
    return;
  }
  const Annotation &annotation = tool.annotation;
  const ToolPreferences &style = annotation_style(annotation.kind);
  AnnotationLayout layout;
  if (annotation.kind == AnnotationKind::Guide) {
    if (tool.hover.anchor.native_edge) {
      add_world_polyline(layout, *region,
                         native_edge_points(*tool.native, tool.hover.anchor.native_edge));
    }
    else if (tool.hover.edge) {
      const auto edge = edge_coordinates(*tool.hover.anchor.object, *tool.hover.edge);
      add_world_line(layout, *region, edge[0], edge[1]);
    }
    if (tool.stage == 1) {
      const AnnotationLayout guide = annotation_layout(*region, annotation);
      draw_lines(guide.lines, style.annotation_color, style.annotation_width, true);
      add_world_line(layout, *region, tool.hover.anchor.position, annotation.points[0].position);
    }
  }
  else if (tool.stage < 2) {
    if (tool.stage == 1) {
      add_world_line(layout, *region, annotation.points[0].position, tool.hover.anchor.position);
    }
    draw_dimension_target(*region, tool.hover);
  }
  else {
    layout = annotation_layout(*region, annotation_preview(tool));
  }
  draw_lines(layout.lines, style.annotation_color, style.annotation_width);
}

static void update_annotation_status(bContext *C, const AnnotationTool &tool)
{
  const Scene &scene = *CTX_data_scene(C);
  const Annotation &annotation = tool.annotation;
  const bool show_measurements = annotation_style(annotation.kind).show_measurements;
  const bool show_keys = global_preferences().show_hotkeys;
  WorkspaceStatus status(C);
  Vector<std::string, 4> fields;
  if (annotation.kind == AnnotationKind::Guide) {
    fields.append("Construction Line");
    if (tool.numeric && !hasNumInput(&tool.input)) {
      fields.append("Offset: Type a value");
    }
    else if (show_measurements || tool.numeric) {
      fields.append("Offset: " + format_scene_length(scene, std::abs(annotation.offset)));
    }
    add_status_readout(C, status, fields);
    if (show_keys) {
      status.item("", ICON_MOUSE_LMB);
      status.item("Place Guide", ICON_MOUSE_RMB, ICON_EVENT_RETURN);
      status.item("Offset", ICON_EVENT_L);
      status.item("Free Placement", ICON_EVENT_SHIFT);
      status.item("Cancel", ICON_EVENT_ESC);
    }
    return;
  }

  const bool angular = annotation.kind == AnnotationKind::Angular;
  fields.append(angular ? "Angular Dimension" : "Linear Dimension");
  if (tool.stage == 1) {
    fields.append(angular ? "Place First Ray" : "Place Second Point");
    if (!angular && show_measurements) {
      fields.append("Length: " + format_scene_length(
          scene, math::distance(annotation.points[0].position, tool.hover.anchor.position)));
    }
  }
  else {
    if (show_measurements) {
      const AnnotationLayout layout = annotation_layout(*tool.region, annotation_preview(tool));
      if (layout.has_label) {
        fields.append(std::string(angular ? "Angle: " : "Length: ") +
                      format_measurement(scene, annotation.kind, layout.measurement));
      }
    }
    fields.append(angular ? "Place Second Ray" : "Place Dimension");
  }
  add_status_readout(C, status, fields);
  if (show_keys) {
    status.item("", ICON_MOUSE_LMB);
    status.item("Confirm", ICON_MOUSE_RMB, ICON_EVENT_RETURN);
    status.item("Cancel", ICON_EVENT_ESC);
    if (tool.stage == 2) {
      status.item("Undo Point", ICON_EVENT_BACKSPACE);
      status.item(angular ? "Hold Arc Radius" : "Cycle Offset Direction",
                  angular ? ICON_EVENT_ALT : ICON_EVENT_N);
    }
    else if (angular) {
      status.item("", ICON_EVENT_X);
      status.item("Plane", ICON_EVENT_Y, ICON_EVENT_Z);
    }
    else {
      status.item("Free Placement", ICON_EVENT_SHIFT);
    }
  }
}

static IDProperty *annotation_at(Scene &scene,
                                 const ARegion &region,
                                 const float2 &mouse,
                                 const bool guide)
{
  IDProperty *root = annotations(scene);
  IDProperty *best = nullptr;
  float nearest = math::square(pick_size * U.pixelsize);
  if (!root || (guide && !guides_visible(scene))) {
    return nullptr;
  }
  for (IDProperty &record : root->data.group) {
    if (const auto annotation = read_annotation(record)) {
      if ((annotation->kind == AnnotationKind::Guide) != guide) {
        continue;
      }
      const AnnotationLayout layout = annotation_layout(region, *annotation);
      float distance = layout.has_label ? math::distance_squared(mouse, layout.label) :
                                          std::numeric_limits<float>::infinity();
      for (const ScreenLine &line : layout.lines) {
        distance = std::min(distance, dist_squared_to_line_segment_v2(mouse, line[0], line[1]));
      }
      if (distance < nearest) {
        nearest = distance;
        best = &record;
      }
    }
  }
  return best;
}

static void select_annotation(Scene &scene, IDProperty &target, const bool extend)
{
  IDProperty *root = annotations(scene);
  for (IDProperty &record : root->data.group) {
    IDProperty *selected = record.type == IDP_GROUP ?
                               IDP_GetPropertyTypeFromGroup(&record, "selected", IDP_BOOLEAN) :
                               nullptr;
    if (!selected) {
      continue;
    }
    if (&record == &target) {
      IDP_bool_set(selected, !extend || !IDP_bool_get(selected));
    }
    else if (!extend) {
      IDP_bool_set(selected, false);
    }
  }
}

static bool guide_operator(const wmOperator &op)
{
  return STREQ(op.type->idname, "VIEW3D_OT_mesh_sketch_guide");
}

static void annotation_exit(bContext *C, wmOperator *op)
{
  auto *tool = static_cast<AnnotationTool *>(op->customdata);
  if (!tool) {
    return;
  }
  ED_region_draw_cb_exit(tool->region->runtime->type, tool->draw_handle);
  ED_view3d_navigation_free(C, tool->navigation);
  snap::snap_object_context_destroy(tool->snap_context);
  ED_region_tag_redraw(tool->region);
  clear_status(C);
  MEM_delete(tool);
  op->customdata = nullptr;
}

static wmOperatorStatus annotation_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  ARegion *region = CTX_wm_region(C);
  const RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (!region || !rv3d || region->regiontype != RGN_TYPE_WINDOW) {
    return OPERATOR_CANCELLED;
  }
  Scene &scene = *CTX_data_scene(C);
  const bool guide = guide_operator(*op);
  if (event->modifier & KM_ALT) {
    if (IDProperty *record = annotation_at(scene, *region, float2(event->mval), guide)) {
      select_annotation(scene, *record, event->modifier & KM_SHIFT);
      WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
      return OPERATOR_FINISHED;
    }
    return OPERATOR_CANCELLED;
  }

  auto *tool = MEM_new<AnnotationTool>(__func__);
  op->customdata = tool;
  tool->region = region;
  tool->tool_id = active_tool_id(C);
  tool->snap_context = snap::snap_object_context_create();
  tool->navigation = ED_view3d_navigation_init(C, nullptr);
  tool->draw_handle = ED_region_draw_cb_activate(
      region->runtime->type, draw_tool_preview, tool, REGION_DRAW_POST_PIXEL);
  if (!exact_drawing::mesh_edit_poll(C)) {
    std::string error;
    tool->native = exact_drawing::Source::begin(C, &error);
    if (!tool->native) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      annotation_exit(C, op);
      return OPERATOR_CANCELLED;
    }
  }
  tool->annotation.kind = guide ? AnnotationKind::Guide :
                          tool->native ? AnnotationKind::Linear :
                                         AnnotationKind(RNA_enum_get(op->ptr, "mode"));
  tool->plane_normal = math::normalize(float3(rv3d->viewinv[2]));
  if (guide) {
    update_guide(C, *tool, *event);
    if (!tool->hover.edge && !tool->hover.anchor.native_edge) {
      BKE_report(op->reports, RPT_INFO, tool->native ? "Pick an edge" :
                                                       "Pick a mesh edge that belongs to a face");
      annotation_exit(C, op);
      return OPERATOR_CANCELLED;
    }
    if (tool->hover.edge) {
      const auto endpoints = edge_coordinates(*tool->hover.anchor.object, *tool->hover.edge);
      tool->annotation.direction = math::normalize(endpoints[1] - endpoints[0]);
    }
    else {
      tool->annotation.direction = tool->hover.native_direction;
      if (math::length_squared(math::cross(tool->plane_normal, tool->annotation.direction)) <
          1e-12f)
      {
        BKE_report(op->reports, RPT_INFO, "Orbit the view before offsetting this edge");
        annotation_exit(C, op);
        return OPERATOR_CANCELLED;
      }
    }
    tool->annotation.points[0].position = tool->hover.anchor.position;
    tool->dragging_guide = true;
    tool->press_position = int2(event->mval);
    initNumInput(&tool->input);
    tool->input.idx_max = 0;
    tool->input.unit_sys = scene.unit.system;
    tool->input.unit_type[0] = B_UNIT_LENGTH;
  }
  else {
    tool->hover = dimension_pick(C, *tool, *event);
    tool->annotation.points[0] = tool->hover.anchor;
    tool->first_faces = tool->hover.faces;
    if (tool->annotation.kind == AnnotationKind::Angular &&
        math::length_squared(tool->hover.normal) > min_span * min_span)
    {
      tool->plane_normal = math::normalize(tool->hover.normal);
    }
    tool->annotation.direction = tool->plane_normal;
  }
  tool->stage = 1;
  update_annotation_status(C, *tool);
  ED_region_tag_redraw(region);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus save_and_exit(bContext *C, wmOperator *op)
{
  auto &tool = *static_cast<AnnotationTool *>(op->customdata);
  Annotation &annotation = tool.annotation;
  Scene &scene = *CTX_data_scene(C);
  if (annotation.kind != AnnotationKind::Guide) {
    assign_anchor_ids(scene, annotation);
  }
  Object *object = annotation.points[0].object;
  if (annotation.kind != AnnotationKind::Guide && object &&
      annotation.points[1].object == object &&
      (annotation.kind != AnnotationKind::Angular || annotation.points[2].object == object))
  {
    annotation.direction = math::normalize(
        annotation.kind == AnnotationKind::Angular ?
            math::transpose(float3x3(object->object_to_world())) * annotation.direction :
            float3x3(object->world_to_object()) * annotation.direction);
    annotation.local_direction = true;
  }
  store_annotation(scene, annotation);
  if (annotation.kind == AnnotationKind::Guide && !guides_visible(scene)) {
    IDP_ReplaceInGroup(IDP_EnsureProperties(&scene.id),
                       idprop::create_bool(hidden_guides_name, false).release());
  }
  annotation_exit(C, op);
  WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  return OPERATOR_FINISHED;
}

static void annotation_sync_tool_mode(bContext *C, wmOperator *op, AnnotationTool &tool)
{
  if (tool.native || tool.annotation.kind == AnnotationKind::Guide) {
    return;
  }
  bToolRef *active_tool = WM_toolsystem_ref_from_context(C);
  PointerRNA tool_properties;
  if (!active_tool || !WM_toolsystem_ref_properties_get_from_operator(
                          active_tool, op->type, &tool_properties) ||
      !RNA_struct_find_property(&tool_properties, "mode"))
  {
    return;
  }
  const AnnotationKind mode = AnnotationKind(RNA_enum_get(&tool_properties, "mode"));
  if (mode == tool.annotation.kind || mode == AnnotationKind::Guide) {
    return;
  }

  RNA_enum_set(op->ptr, "mode", int(mode));
  tool.annotation.kind = mode;
  tool.annotation.points[1] = Anchor{};
  tool.annotation.points[2] = Anchor{};
  tool.annotation.offset = 0;
  tool.offset_mode = 0;
  tool.stage = 1;
  tool.numeric = false;
  tool.annotation.direction = tool.plane_normal;
  if (mode == AnnotationKind::Angular &&
      math::length_squared(tool.hover.normal) > min_span * min_span)
  {
    tool.plane_normal = math::normalize(tool.hover.normal);
    tool.annotation.direction = tool.plane_normal;
  }
  initNumInput(&tool.input);
  tool.input.idx_max = 0;
  tool.input.unit_sys = CTX_data_scene(C)->unit.system;
  tool.input.unit_type[0] = B_UNIT_LENGTH;
}

static wmOperatorStatus annotation_modal_event(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &tool = *static_cast<AnnotationTool *>(op->customdata);
  Annotation &annotation = tool.annotation;
  const bool press = event->val == KM_PRESS;
  if (!exact_drawing::edit_poll(C) || tool.tool_id != active_tool_id(C) ||
      (tool.native && CTX_data_edit_object(C) != &tool.native->object())) {
    annotation_exit(C, op);
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  if (press && event->type == EVT_ESCKEY) {
    annotation_exit(C, op);
    return OPERATOR_CANCELLED;
  }
  if (ED_area_find_region_xy_visual(CTX_wm_area(C), RGN_TYPE_ANY, event->xy) != tool.region) {
    return OPERATOR_PASS_THROUGH;
  }
  annotation_sync_tool_mode(C, op, tool);
  if (ED_view3d_navigation_do(C, tool.navigation, event, nullptr)) {
    return OPERATOR_RUNNING_MODAL;
  }

  const bool confirm = press && ELEM(event->type, LEFTMOUSE, RIGHTMOUSE, EVT_RETKEY, EVT_PADENTER);
  if (annotation.kind == AnnotationKind::Guide) {
    const bool release = tool.dragging_guide && event->type == LEFTMOUSE &&
                         event->val == KM_RELEASE;
    const bool dragged = release && math::distance_squared(float2(event->mval),
                                                           float2(tool.press_position)) >= 9;
    if (release) {
      tool.dragging_guide = false;
    }
    if (press && event->type == EVT_LKEY) {
      tool.numeric = true;
      ED_region_tag_redraw(tool.region);
    }
    if (confirm || event->type == MOUSEMOVE || dragged ||
        (press && handleNumInput(C, &tool.input, event)))
    {
      if (hasNumInput(&tool.input)) {
        tool.numeric = true;
      }
      update_guide(C, tool, *event);
      if ((confirm || dragged) && std::abs(annotation.offset) > min_span) {
        return save_and_exit(C, op);
      }
      ED_region_tag_redraw(tool.region);
    }
    return OPERATOR_RUNNING_MODAL;
  }

  if (press && event->type == EVT_BACKSPACEKEY) {
    if (tool.stage == 1) {
      annotation_exit(C, op);
      return OPERATOR_CANCELLED;
    }
    tool.stage = 1;
  }
  if (annotation.kind == AnnotationKind::Linear && tool.stage == 2 && press &&
      event->type == EVT_NKEY)
  {
    tool.offset_mode = (tool.offset_mode + 1) % tool.offset_directions.size();
  }
  if (annotation.kind == AnnotationKind::Angular && tool.stage == 1 && press &&
      ELEM(event->type, EVT_XKEY, EVT_YKEY, EVT_ZKEY))
  {
    tool.plane_normal = float3(0);
    tool.plane_normal[event->type == EVT_XKEY ? 0 : event->type == EVT_YKEY ? 1 : 2] = 1;
    annotation.direction = tool.plane_normal;
  }
  if (event->type == MOUSEMOVE || press) {
    update_dimension(C, tool, *event);
    ED_region_tag_redraw(tool.region);
  }
  if (!confirm) {
    return OPERATOR_RUNNING_MODAL;
  }
  if (tool.stage == 1) {
    if (math::distance_squared(tool.hover.anchor.position, annotation.points[0].position) <
        min_span * min_span)
    {
      BKE_report(op->reports, RPT_INFO, "Pick a point away from the first point");
      return OPERATOR_RUNNING_MODAL;
    }
    annotation.points[1] = tool.hover.anchor;
    if (annotation.kind == AnnotationKind::Angular) {
      annotation.offset = math::distance(annotation.points[0].position,
                                         annotation.points[1].position);
    }
    else {
      linear_directions(tool);
      const float3 span = math::normalize(annotation.points[1].position -
                                          annotation.points[0].position);
      /* An extrusion seen edge-on has no usable placement plane. Begin with the first visible
       * offset and keep the other choices available through N. */
      for (const int i : tool.offset_directions.index_range()) {
        if (std::abs(math::dot(math::cross(span, tool.offset_directions[i]), tool.plane_normal)) >
            1e-4f)
        {
          tool.offset_mode = i;
          annotation.direction = tool.offset_directions[i];
          break;
        }
      }
      annotation.offset = math::distance(annotation.points[0].position,
                                         annotation.points[1].position) *
                          0.25f;
    }
    tool.stage = 2;
    return OPERATOR_RUNNING_MODAL;
  }
  if (annotation.kind == AnnotationKind::Angular) {
    annotation.points[2] = tool.hover.anchor;
    if (annotation_layout(*tool.region, annotation).measurement < min_span) {
      BKE_report(op->reports, RPT_INFO, "Pick a point that defines a non-zero angle");
      return OPERATOR_RUNNING_MODAL;
    }
  }
  else if (std::abs(annotation.offset) < min_span) {
    BKE_report(op->reports, RPT_INFO, "Move away from the measured points to place the dimension");
    return OPERATOR_RUNNING_MODAL;
  }
  return save_and_exit(C, op);
}

static wmOperatorStatus annotation_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  const wmOperatorStatus result = annotation_modal_event(C, op, event);
  if (result & OPERATOR_RUNNING_MODAL) {
    update_annotation_status(C, *static_cast<const AnnotationTool *>(op->customdata));
  }
  return result;
}

static void draw_erase_stroke(const bContext *C, ARegion *region, void *arg)
{
  const auto &stroke = *static_cast<const EraseStroke *>(arg);
  if (stroke.region != region || stroke.tool_id != active_tool_id(C)) {
    return;
  }
  const auto &style = tool_preferences(Tool::Erase, 0);
  AnnotationLayout layout;
  for (const StrokeEdge &edge : stroke.edges) {
    add_world_polyline(layout, *region, edge.points);
  }
  draw_lines(layout.lines, style.annotation_color, style.annotation_width);
}

static void update_erase_status(bContext *C, const EraseStroke &stroke)
{
  WorkspaceStatus status(C);
  const Vector<std::string, 2> fields{"Erase", "Edges: " + std::to_string(stroke.edges.size())};
  add_status_readout(C, status, fields);
  if (global_preferences().show_hotkeys) {
    status.item("Drag Across Edges", ICON_MOUSE_LMB_DRAG);
    status.item("Erase", ICON_MOUSE_RMB, ICON_EVENT_RETURN);
    status.item("Cancel Stroke", ICON_EVENT_ESC);
  }
}

static void sample_stroke(bContext *C, EraseStroke &stroke, const float2 &mouse)
{
  const auto &style = tool_preferences(Tool::Erase, 0);
  const int steps = std::max(
      1,
      int(std::ceil(math::distance(stroke.previous, mouse) /
                    std::max(1.0f, style.pick_radius * U.pixelsize * 0.5f))));
  for (int step = 1; step <= steps; step++) {
    const float2 position = math::interpolate(stroke.previous, mouse, float(step) / steps);
    const float radius = style.pick_radius * U.pixelsize;
    const auto pick = stroke.native ? pick_native(*stroke.native, *stroke.region, position,
                                                   SCE_SNAP_TO_EDGE, radius) :
                                      pick_mesh(C, stroke.snap_context, position, SCE_SNAP_TO_EDGE,
                                                radius);
    if (!pick || (!pick->edge && !pick->anchor.native_edge)) {
      continue;
    }
    if (std::none_of(stroke.edges.begin(), stroke.edges.end(), [&](const StrokeEdge &entry) {
          return entry.edge == pick->edge && entry.native_edge == pick->anchor.native_edge;
        }))
    {
      Object &object = *pick->anchor.object;
      if (pick->anchor.native_edge) {
        stroke.edges.append({&object,
                             nullptr,
                             pick->anchor.native_edge,
                             native_edge_points(*stroke.native, pick->anchor.native_edge)});
      }
      else {
        const auto endpoints = edge_coordinates(object, *pick->edge);
        stroke.edges.append({&object, pick->edge, 0, {endpoints[0], endpoints[1]}});
      }
    }
  }
  stroke.previous = mouse;
  ED_region_tag_redraw(stroke.region);
}

static void erase_exit(bContext *C, wmOperator *op)
{
  auto *stroke = static_cast<EraseStroke *>(op->customdata);
  if (!stroke) {
    return;
  }
  ED_region_draw_cb_exit(stroke->region->runtime->type, stroke->draw_handle);
  snap::snap_object_context_destroy(stroke->snap_context);
  ED_region_tag_redraw(stroke->region);
  clear_status(C);
  MEM_delete(stroke);
  op->customdata = nullptr;
}

static wmOperatorStatus erase_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (!CTX_wm_region_view3d(C)) {
    return OPERATOR_CANCELLED;
  }
  auto *stroke = MEM_new<EraseStroke>(__func__);
  op->customdata = stroke;
  stroke->region = CTX_wm_region(C);
  stroke->tool_id = active_tool_id(C);
  stroke->snap_context = snap::snap_object_context_create();
  stroke->previous = float2(event->mval);
  stroke->draw_handle = ED_region_draw_cb_activate(
      stroke->region->runtime->type, draw_erase_stroke, stroke, REGION_DRAW_POST_PIXEL);
  if (!exact_drawing::mesh_edit_poll(C)) {
    std::string error;
    stroke->native = exact_drawing::Source::begin(C, &error);
    if (!stroke->native) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      erase_exit(C, op);
      return OPERATOR_CANCELLED;
    }
  }
  sample_stroke(C, *stroke, stroke->previous);
  update_erase_status(C, *stroke);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus erase_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &stroke = *static_cast<EraseStroke *>(op->customdata);
  if (!exact_drawing::edit_poll(C) || stroke.tool_id != active_tool_id(C) ||
      (stroke.native && CTX_data_edit_object(C) != &stroke.native->object())) {
    erase_exit(C, op);
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  if (event->val == KM_PRESS && event->type == EVT_ESCKEY) {
    erase_exit(C, op);
    return OPERATOR_CANCELLED;
  }
  const bool in_region = ED_area_find_region_xy_visual(CTX_wm_area(C), RGN_TYPE_ANY, event->xy) ==
                         stroke.region;
  if (event->type == MOUSEMOVE && in_region) {
    sample_stroke(C, stroke, float2(event->mval));
    update_erase_status(C, stroke);
  }
  const bool release = event->type == LEFTMOUSE && event->val == KM_RELEASE;
  const bool confirm = in_region && event->val == KM_PRESS &&
                       ELEM(event->type, RIGHTMOUSE, EVT_RETKEY, EVT_PADENTER);
  if (!release && !confirm) {
    return in_region ? OPERATOR_RUNNING_MODAL : OPERATOR_PASS_THROUGH;
  }
  if (in_region) {
    sample_stroke(C, stroke, float2(event->mval));
  }
  if (stroke.native) {
    Vector<int64_t> ids;
    for (const StrokeEdge &edge : stroke.edges) {
      ids.append(edge.native_edge);
    }
    std::string error;
    const bool changed = !ids.is_empty() && stroke.native->erase_edges(C, ids, error);
    if (!changed && !error.empty()) {
      BKE_report(op->reports, RPT_WARNING, error.c_str());
    }
    erase_exit(C, op);
    return changed ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  Map<Object *, Vector<BMHeader *>> targets;
  for (const StrokeEdge &edge : stroke.edges) {
    targets.lookup_or_add_default(edge.object).append(&edge.edge->head);
  }
  for (const auto &[object, edges] : targets.items()) {
    BMEditMesh *edit = BKE_editmesh_from_object(object);
    BMOperator deletion;
    BMO_op_initf(edit->bm, &deletion, BMO_FLAG_DEFAULTS, "delete context=%i", DEL_EDGES);
    BMO_slot_buffer_from_array(
        &deletion, BMO_slot_get(deletion.slots_in, "geom"), edges.data(), edges.size());
    BMO_op_exec(edit->bm, &deletion);
    BMO_op_finish(edit->bm, &deletion);
    EDBMUpdate_Params update{};
    update.calc_looptris = true;
    update.calc_normals = true;
    update.is_destructive = true;
    EDBM_update(id_cast<Mesh *>(object->data), &update);
  }
  erase_exit(C, op);
  return targets.is_empty() ? OPERATOR_CANCELLED : OPERATOR_FINISHED;
}

static wmOperatorStatus delete_annotations(bContext *C, wmOperator *op)
{
  Scene &scene = *CTX_data_scene(C);
  IDProperty *root = annotations(scene);
  if (!root) {
    return OPERATOR_CANCELLED;
  }
  const bool guides = RNA_boolean_get(op->ptr, "guides");
  const bool all = RNA_boolean_get(op->ptr, "all");
  bool changed = false;
  for (IDProperty &record : root->data.group.items_mutable()) {
    if (const auto annotation = read_annotation(record)) {
      if ((annotation->kind == AnnotationKind::Guide) == guides && (all || annotation->selected)) {
        IDP_FreeFromGroup(root, &record);
        changed = true;
      }
    }
  }
  if (changed) {
    WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  }
  return changed ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
}

static wmOperatorStatus toggle_guides(bContext *C, wmOperator *)
{
  Scene &scene = *CTX_data_scene(C);
  IDP_ReplaceInGroup(IDP_EnsureProperties(&scene.id),
                     idprop::create_bool(hidden_guides_name, guides_visible(scene)).release());
  WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  return OPERATOR_FINISHED;
}

static void dimension_operator(wmOperatorType *ot)
{
  ot->name = "Dimension";
  ot->idname = "VIEW3D_OT_mesh_sketch_dimension";
  ot->description = "Place an associative linear or angular viewport dimension";
  ot->poll = exact_drawing::edit_poll;
  ot->invoke = annotation_invoke;
  ot->modal = annotation_modal;
  ot->cancel = annotation_exit;
  ot->flag = OPTYPE_UNDO;
  static const EnumPropertyItem modes[] = {
      {0, "LINEAR", 0, "Linear", "Pick two points and place their dimension"},
      {1, "ANGULAR", 0, "Angular", "Pick an angle vertex and two rays"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "mode", modes, 0, "Dimension", "Measurement type");
}

static void guide_operator(wmOperatorType *ot)
{
  ot->name = "Construction Line";
  ot->idname = "VIEW3D_OT_mesh_sketch_guide";
  ot->description = "Place a parallel construction guide from an edge on a face";
  ot->poll = exact_drawing::edit_poll;
  ot->invoke = annotation_invoke;
  ot->modal = annotation_modal;
  ot->cancel = annotation_exit;
  ot->flag = OPTYPE_UNDO;
}

static void erase_operator(wmOperatorType *ot)
{
  ot->name = "Sketch Erase";
  ot->idname = "VIEW3D_OT_mesh_sketch_erase";
  ot->description = "Click or drag across edges to erase them";
  ot->poll = exact_drawing::edit_poll;
  ot->invoke = erase_invoke;
  ot->modal = erase_modal;
  ot->cancel = erase_exit;
  ot->flag = OPTYPE_UNDO;
}

static void delete_operator(wmOperatorType *ot)
{
  ot->name = "Delete Sketch Annotations";
  ot->idname = "VIEW3D_OT_mesh_sketch_annotation_delete";
  ot->description = "Delete selected dimensions or construction guides";
  ot->poll = exact_drawing::edit_poll;
  ot->exec = delete_annotations;
  ot->flag = OPTYPE_UNDO;
  RNA_def_boolean(ot->srna, "guides", false, "Construction Lines", "Delete construction lines");
  RNA_def_boolean(ot->srna, "all", false, "All", "Delete all annotations of the chosen type");
}

static void guides_visibility_operator(wmOperatorType *ot)
{
  ot->name = "Toggle Construction Lines";
  ot->idname = "VIEW3D_OT_mesh_sketch_guides_visibility";
  ot->description = "Show or hide the scene's construction lines";
  ot->poll = exact_drawing::edit_poll;
  ot->exec = toggle_guides;
  ot->flag = OPTYPE_UNDO;
}

static wmOperatorStatus exit_sketch_tool(bContext *C, wmOperator *)
{
  WM_toolsystem_ref_set_by_id(C, "builtin.select_box");
  return OPERATOR_FINISHED;
}

static void exit_operator(wmOperatorType *ot)
{
  ot->name = "Exit Mesh Sketch Tool";
  ot->idname = "VIEW3D_OT_mesh_sketch_exit";
  ot->description = "Return from the active mesh sketch tool to Select Box";
  ot->poll = exact_drawing::edit_poll;
  ot->exec = exit_sketch_tool;
  ot->flag = OPTYPE_INTERNAL;
}

}  // namespace

bool snap_construction_line(const Scene &scene,
                            const ARegion &region,
                            const float2 &cursor,
                            float &distance,
                            float3 &position)
{
  const IDProperty *props = scene.id.properties;
  const IDProperty *root = props ?
                               IDP_GetPropertyTypeFromGroup(props, annotations_name, IDP_GROUP) :
                               nullptr;
  if (!root || !guides_visible(scene)) {
    return false;
  }
  struct NearbyGuide {
    float3 anchor;
    float3 direction;
  };
  Vector<NearbyGuide, 8> nearby;
  float point_distance = distance;
  float line_distance = distance;
  float3 point_target, line_target;
  auto try_point = [&](const float3 &point) {
    if (const auto screen = project(region, point)) {
      const float separation = math::distance(cursor, *screen);
      if (separation < point_distance) {
        point_distance = separation;
        point_target = point;
      }
    }
  };
  for (const IDProperty &record : root->data.group) {
    const auto annotation = read_annotation(record);
    if (!annotation || annotation->kind != AnnotationKind::Guide) {
      continue;
    }
    const float3 anchor = annotation->points[0].position;
    const float3 direction = annotation->direction;
    if (const auto line = guide_screen_line(region, anchor, direction)) {
      const float separation = std::sqrt(
          dist_squared_to_line_segment_v2(cursor, (*line)[0], (*line)[1]));
      if (separation >= distance) {
        continue;
      }
      try_point(anchor);
      nearby.append({anchor, direction});
      if (separation < line_distance) {
        if (const auto parameter = line_parameter_from_cursor(region, cursor, anchor, direction)) {
          line_distance = separation;
          line_target = anchor + direction * *parameter;
        }
      }
    }
  }
  for (const int i : nearby.index_range()) {
    const auto &[a, u] = nearby[i];
    for (const auto &[b, v] : nearby.as_span().take_front(i)) {
      const float uv = math::dot(u, v);
      const float denominator = 1 - uv * uv;
      if (denominator < 1e-6f) {
        continue;
      }
      const float3 ab = b - a;
      const float t = (math::dot(ab, u) - uv * math::dot(ab, v)) / denominator;
      const float3 p = a + t * u;
      const float3 q = b + math::dot(p - b, v) * v;
      if (math::distance_squared(p, q) < math::square(1e-5f)) {
        try_point((p + q) / 2);
      }
    }
  }
  if (point_distance < distance) {
    distance = point_distance;
    position = point_target;
    return true;
  }
  if (line_distance < distance) {
    distance = line_distance;
    position = line_target;
    return true;
  }
  return false;
}

void draw_edge_hover(bContext *C,
                     snap::SnapObjectContext *snap_context,
                     const float2 &mouse,
                     const bool guide)
{
  const char *operator_id = guide ? "VIEW3D_OT_mesh_sketch_guide" : "VIEW3D_OT_mesh_sketch_erase";
  if (!exact_drawing::edit_poll(C) ||
      WM_operator_find_modal_by_type(CTX_wm_window(C), WM_operatortype_find(operator_id, false)))
  {
    return;
  }
  const ToolPreferences &style = tool_preferences(guide ? Tool::Guide : Tool::Erase, 0);
  Vector<float3, 2> points;
  const float radius = style.pick_radius * U.pixelsize;
  if (exact_drawing::mesh_edit_poll(C)) {
    const auto pick = pick_mesh(C, snap_context, mouse, SCE_SNAP_TO_EDGE, radius);
    if (pick && pick->edge && (!guide || !pick->faces.is_empty())) {
      const auto endpoints = edge_coordinates(*pick->anchor.object, *pick->edge);
      points = {endpoints[0], endpoints[1]};
    }
  }
  else if (const auto source = exact_drawing::Source::begin(C)) {
    if (const auto pick = pick_native(*source, *CTX_wm_region(C), mouse, SCE_SNAP_TO_EDGE, radius)) {
      points = native_edge_points(*source, pick->anchor.native_edge);
    }
  }
  if (points.size() < 2) {
    return;
  }
  const auto blend = GPU_blend_get();
  const auto depth = GPU_depth_test_get();
  const bool depth_write = GPU_depth_mask_get();
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_depth_mask(false);
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_UNIFORM_COLOR);
  float viewport[4];
  GPU_viewport_size_get_f(viewport);
  immUniform2fv("viewportSize", &viewport[2]);
  immUniform1f("lineWidth", style.annotation_width * U.pixelsize);
  immUniformColor4fv(style.annotation_color);
  immBegin(GPU_PRIM_LINE_STRIP, points.size());
  for (const float3 &point : points) {
    immVertex3fv(pos, point);
  }
  immEnd();
  immUnbindProgram();
  GPU_depth_mask(depth_write);
  GPU_depth_test(depth);
  GPU_blend(blend);
}

void draw_dimension_hover(bContext *C, snap::SnapObjectContext *snap_context, const wmEvent &event)
{
  if ((event.modifier & KM_ALT) || !exact_drawing::edit_poll(C) ||
      WM_operator_find_modal_by_type(
          CTX_wm_window(C), WM_operatortype_find("VIEW3D_OT_mesh_sketch_dimension", false)))
  {
    return;
  }
  ARegion *region = CTX_wm_region(C);
  const auto *rv3d = CTX_wm_region_view3d(C);
  AnnotationTool tool;
  tool.region = region;
  tool.snap_context = snap_context;
  if (!exact_drawing::mesh_edit_poll(C)) {
    tool.native = exact_drawing::Source::begin(C);
    if (!tool.native) {
      return;
    }
  }
  tool.plane_normal = math::normalize(float3(rv3d->viewinv[2]));
  const Pick pick = dimension_pick(C, tool, event);

  const auto depth = GPU_depth_test_get();
  const bool depth_write = GPU_depth_mask_get();
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_depth_mask(false);
  GPU_matrix_push_projection();
  GPU_matrix_push();
  GPU_matrix_identity_set();
  wmOrtho2_region_pixelspace(region);
  draw_dimension_target(*region, pick);
  GPU_matrix_pop();
  GPU_matrix_pop_projection();
  GPU_depth_mask(depth_write);
  GPU_depth_test(depth);
}

void register_annotation_tools()
{
  WM_operatortype_append(dimension_operator);
  WM_operatortype_append(guide_operator);
  WM_operatortype_append(erase_operator);
  WM_operatortype_append(delete_operator);
  WM_operatortype_append(guides_visibility_operator);
  WM_operatortype_append(exit_operator);
  ARegionType *region_type = BKE_regiontype_from_id(BKE_spacetype_from_id(SPACE_VIEW3D),
                                                    RGN_TYPE_WINDOW);
  ED_region_draw_cb_activate(region_type, draw_saved_annotations, nullptr, REGION_DRAW_POST_PIXEL);
}

}  // namespace blender::ed::mesh_sketch
