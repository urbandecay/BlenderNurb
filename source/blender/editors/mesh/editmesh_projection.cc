/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>

#include "BLI_array.hh"
#include "BLI_disjoint_set.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_listbase.h"
#include "BLI_map.hh"
#include "BLI_math_geom.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.h"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_string_utf8.h"
#include "BLI_vector.hh"
#include "BLT_translation.hh"

#include "BKE_callbacks.hh"
#include "BKE_context.hh"
#include "BKE_editmesh.hh"
#include "BKE_layer.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_scene.hh"
#include "BKE_screen.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"

#include "DNA_layer_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"

#include "ED_mesh.hh"
#include "ED_object.hh"
#include "ED_screen.hh"

#include "MEM_guardedalloc.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface_c.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

constexpr char panel_id[] = "VIEW3D_PT_mesh_projection";
constexpr float direction_epsilon = 1e-12f;
constexpr float ray_epsilon = 1e-7f;
using OwnedTree = std::unique_ptr<BVHTree, decltype(&BLI_bvhtree_free)>;

enum Direction { Normal, Horizontal, Vertical };
enum PanelAction { Open, StoreSource, StoreTarget, Close };
const EnumPropertyItem direction_items[] = {
    {Normal, "NORMAL", 0, "Face Normal", "Project along the target surface normal"},
    {Horizontal, "HORIZONTAL", 0, "Horizontal", "Project toward the target in the world XY plane"},
    {Vertical, "VERTICAL", 0, "Vertical", "Project along world Z"},
    {0, nullptr, 0, nullptr, nullptr},
};

struct ObjectKey {
  uint object_id;
  uint mesh_id;

  explicit ObjectKey(const Object &object)
      : object_id(object.id.session_uid), mesh_id(object.data->session_uid)
  {
  }

  bool operator==(const ObjectKey &other) const = default;
};

struct IndexedElement {
  char type;
  int index;
};

struct Source {
  ObjectKey key;
  uint64_t topology;
  Vector<int> vertices;
  Vector<int> edges;
  Vector<int> faces;
  Vector<IndexedElement> history;
};

struct Target {
  ObjectKey key;
  uint64_t topology;
  /* An empty list means a whole-object target. */
  Vector<int> faces;
};

struct ProjectionSession {
  uint scene_id = 0;
  uint active_object_id = 0;
  Vector<Source> sources;
  std::optional<Target> target;
  Direction direction = Normal;
  bool weld = false;
};

static ProjectionSession session;

static void clear_session(Main *, PointerRNA **, int, void *)
{
  session = {};
}

static void sync_session(const bContext *C)
{
  const uint scene_id = CTX_data_scene(C)->id.session_uid;
  if (session.scene_id != scene_id) {
    session = {};
    session.scene_id = scene_id;
  }
}

static Vector<Object *> edit_objects(const bContext *C)
{
  return BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
      *CTX_data_main(C), CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C));
}

static BMesh &edit_mesh(Object &object)
{
  return *BKE_editmesh_from_object(&object)->bm;
}

/** Hash connectivity in index order, without depending on coordinates or selection. */
static uint64_t topology_signature(Object &object)
{
  uint64_t hash = 14695981039346656037ull;
  const auto add = [&](const int value) {
    hash = (hash ^ uint64_t(uint32_t(value))) * 1099511628211ull;
  };
  const auto add_edge = [&](const int a, const int b) {
    add(std::min(a, b));
    add(std::max(a, b));
  };
  if (object.mode & OB_MODE_EDIT) {
    BMesh &bm = edit_mesh(object);
    BM_mesh_elem_index_ensure(&bm, BM_VERT | BM_EDGE | BM_FACE);
    add(bm.totvert);
    add(bm.totedge);
    add(bm.totface);
    BMIter iter;
    BMEdge *edge;
    BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
      add_edge(BM_elem_index_get(edge->v1), BM_elem_index_get(edge->v2));
    }
    BMFace *face;
    BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
      add(face->len);
      BMLoop *loop;
      BMIter loop_iter;
      BM_ITER_ELEM (loop, &loop_iter, face, BM_LOOPS_OF_FACE) {
        add(BM_elem_index_get(loop->v));
      }
    }
  }
  else {
    const Mesh &mesh = *id_cast<Mesh *>(object.data);
    add(mesh.verts_num);
    add(mesh.edges_num);
    add(mesh.faces_num);
    for (const int2 &edge : mesh.edges()) {
      add_edge(edge[0], edge[1]);
    }
    const Span<int> corners = mesh.corner_verts();
    const OffsetIndices faces = mesh.faces();
    for (const int index : faces.index_range()) {
      const IndexRange face = faces[index];
      add(face.size());
      for (const int vertex : corners.slice(face)) {
        add(vertex);
      }
    }
  }
  return hash;
}

static bool selected_visible(const BMElem *elem)
{
  return BM_elem_flag_test(elem, BM_ELEM_SELECT) && !BM_elem_flag_test(elem, BM_ELEM_HIDDEN);
}

static void update_selection(bContext *C, Object &object)
{
  DEG_id_tag_update(object.data, ID_RECALC_SELECT);
  WM_event_add_notifier(C, NC_GEOM | ND_SELECT, object.data);
}

static Object *find_object(const bContext *C, const ObjectKey &key)
{
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*CTX_data_main(C), CTX_data_scene(C), view_layer);
  for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
    if (base.object->type == OB_MESH && ObjectKey(*base.object) == key) {
      return base.object;
    }
  }
  return nullptr;
}

static bool store_source(bContext *C, ReportList *reports)
{
  Vector<Source> sources;
  const Vector<Object *> objects = edit_objects(C);
  int vertices_num = 0;
  for (Object *object : objects) {
    BMesh &bm = edit_mesh(*object);
    if (!bm.totvertsel) {
      continue;
    }
    if (id_cast<Mesh *>(object->data)->solid_storage) {
      BKE_report(reports, RPT_WARNING, "Projection needs a regular mesh source");
      return false;
    }
    Source source{ObjectKey(*object), topology_signature(*object), {}, {}, {}, {}};
    BMIter iter;
    BMVert *vert;
    BM_ITER_MESH (vert, &iter, &bm, BM_VERTS_OF_MESH) {
      if (selected_visible(reinterpret_cast<BMElem *>(vert))) {
        source.vertices.append(BM_elem_index_get(vert));
      }
    }
    if (source.vertices.is_empty()) {
      continue;
    }
    BMEdge *edge;
    BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
      if (selected_visible(reinterpret_cast<BMElem *>(edge))) {
        source.edges.append(BM_elem_index_get(edge));
      }
    }
    BMFace *face;
    BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
      if (selected_visible(reinterpret_cast<BMElem *>(face))) {
        source.faces.append(BM_elem_index_get(face));
      }
    }
    for (const BMEditSelection &item : bm.selected) {
      if (selected_visible(item.ele)) {
        source.history.append({item.htype, BM_elem_index_get(item.ele)});
      }
    }
    vertices_num += source.vertices.size();
    sources.append(std::move(source));
  }
  if (sources.is_empty()) {
    BKE_report(reports, RPT_INFO, "Select the source geometry in Mesh Edit Mode");
    return false;
  }

  Object *active = CTX_data_edit_object(C);
  session.active_object_id = sources.first().key.object_id;
  for (const Source &source : sources) {
    if (active && source.key == ObjectKey(*active)) {
      session.active_object_id = source.key.object_id;
    }
  }
  session.sources = std::move(sources);
  session.target.reset();
  for (Object *object : objects) {
    EDBM_flag_disable_all(BKE_editmesh_from_object(object), BM_ELEM_SELECT);
    BM_select_history_clear(&edit_mesh(*object));
    update_selection(C, *object);
  }
  BKE_reportf(reports, RPT_INFO, "Stored %d source vertices", vertices_num);
  return true;
}

static bool return_to_source_edit_mode(bContext *C)
{
  Scene &scene = *CTX_data_scene(C);
  ViewLayer &view_layer = *CTX_data_view_layer(C);
  Vector<Object *> sources;
  Object *active = nullptr;
  bool already_editing = true;
  for (const Source &source : session.sources) {
    Object *object = find_object(C, source.key);
    if (!object) {
      return false;
    }
    sources.append(object);
    already_editing &= bool(object->mode & OB_MODE_EDIT);
    if (object->id.session_uid == session.active_object_id) {
      active = object;
    }
  }
  if (!active) {
    active = sources.first();
  }
  if (!already_editing && CTX_data_edit_object(C)) {
    if (!ed::object::editmode_exit_multi_ex(
            CTX_data_main(C), &scene, &view_layer, ed::object::EM_FREEDATA))
    {
      return false;
    }
  }
  for (Base &base : *BKE_view_layer_object_bases_get(&view_layer)) {
    if (!already_editing) {
      SET_FLAG_FROM_TEST(base.flag, sources.contains(base.object), BASE_SELECTED);
      BKE_scene_object_base_flag_sync_from_base(&base);
    }
    if (base.object == active) {
      view_layer.basact = &base;
    }
  }
  if (!already_editing) {
    PointerRNA props = WM_operator_properties_create("OBJECT_OT_mode_set");
    RNA_enum_set(&props, "mode", OB_MODE_EDIT);
    const wmOperatorStatus status = WM_operator_name_call(
        C, "OBJECT_OT_mode_set", wm::OpCallContext::ExecDefault, &props, nullptr);
    WM_operator_properties_free(&props);
    if (!(status & OPERATOR_FINISHED)) {
      return false;
    }
  }
  return true;
}

struct FaceSelection {
  Object *object;
  Vector<int> faces;
};

static Vector<FaceSelection> selected_target_faces(const bContext *C)
{
  Vector<FaceSelection> targets;
  for (Object *object : edit_objects(C)) {
    BMesh &bm = edit_mesh(*object);
    if (!bm.totfacesel) {
      continue;
    }
    BM_mesh_elem_index_ensure(&bm, BM_FACE);
    FaceSelection selection{object, {}};
    BMIter iter;
    BMFace *face;
    BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
      if (selected_visible(reinterpret_cast<BMElem *>(face))) {
        selection.faces.append(BM_elem_index_get(face));
      }
    }
    if (!selection.faces.is_empty()) {
      targets.append(std::move(selection));
    }
  }
  return targets;
}

static bool store_target(bContext *C, ReportList *reports)
{
  if (session.sources.is_empty()) {
    BKE_report(reports, RPT_WARNING, "Store source geometry first");
    return false;
  }
  Object *target = nullptr;
  Vector<int> faces;
  if (CTX_data_edit_object(C)) {
    Vector<FaceSelection> selections = selected_target_faces(C);
    if (selections.size() == 1) {
      target = selections.first().object;
      faces = std::move(selections.first().faces);
    }
  }
  else {
    bool multiple_or_non_mesh = false;
    CTX_DATA_BEGIN (C, Object *, object, selected_objects) {
      if (target || object->type != OB_MESH) {
        multiple_or_non_mesh = true;
        break;
      }
      target = object;
    }
    CTX_DATA_END;
    if (multiple_or_non_mesh) {
      BKE_report(reports, RPT_WARNING, "Select exactly one target mesh object");
      return false;
    }
    if (target) {
      for (const Source &source : session.sources) {
        if (source.key == ObjectKey(*target)) {
          BKE_report(
              reports, RPT_WARNING, "Select the target faces when source and target share a mesh");
          return false;
        }
      }
    }
  }
  if (!target) {
    BKE_report(reports, RPT_WARNING, "Select target faces on one mesh or a target object");
    return false;
  }
  session.target.emplace(
      Target{ObjectKey(*target), topology_signature(*target), std::move(faces)});
  for (Object *object : edit_objects(C)) {
    EDBM_flag_disable_all(BKE_editmesh_from_object(object), BM_ELEM_SELECT);
    BM_select_history_clear(&edit_mesh(*object));
    update_selection(C, *object);
  }
  if (!return_to_source_edit_mode(C)) {
    BKE_report(reports, RPT_INFO, "Target stored. Return the source to Edit Mode to project");
  }
  return true;
}

struct SurfaceFace {
  IndexRange corners;
  int triangle_start;
  float3 normal;
  BMFace *edit_face;
};

struct Component {
  Vector<int> faces;
  OwnedTree tree{nullptr, BLI_bvhtree_free};
};

struct Surface {
  Vector<float3> vertices;
  Vector<int> corners;
  Vector<SurfaceFace> faces;
  Vector<int3> triangles;
  Vector<int> triangle_faces;
  Vector<Component> components;
  float3 area_normal{0.0f};

  void add_face(const Span<int> polygon,
                const Span<int3> corner_triangles,
                BMFace *edit_face = nullptr)
  {
    if (corner_triangles.is_empty()) {
      return;
    }
    float3 normal(0.0f);
    float total_area = 0.0f;
    const int triangle_start = triangles.size();
    for (const int3 &tri : corner_triangles) {
      const int3 indices(polygon[tri[0]], polygon[tri[1]], polygon[tri[2]]);
      const float3 cross = math::cross(vertices[indices[1]] - vertices[indices[0]],
                                       vertices[indices[2]] - vertices[indices[0]]);
      const float area = math::length(cross);
      if (std::isfinite(area) && area > 1e-18f) {
        total_area += area;
        normal += cross;
        triangles.append(indices);
        triangle_faces.append(faces.size());
      }
    }
    if (total_area <= 1e-18f) {
      return;
    }
    area_normal += normal;
    faces.append({IndexRange(corners.size(), polygon.size()),
                  triangle_start,
                  math::normalize(normal),
                  edit_face});
    corners.extend(polygon);
  }

  IndexRange face_triangles(const int face) const
  {
    const int start = faces[face].triangle_start;
    const int end = face + 1 < faces.size() ? faces[face + 1].triangle_start : triangles.size();
    return IndexRange(start, end - start);
  }

  void build_components()
  {
    {
      DisjointSet<int> connections(faces.size());
      Map<int2, int> edge_owner;
      for (const int index : faces.index_range()) {
        const Span<int> polygon = corners.as_span().slice(faces[index].corners);
        for (const int i : polygon.index_range()) {
          const int a = polygon[i], b = polygon[(i + 1) % polygon.size()];
          const int other = edge_owner.lookup_or_add(int2(std::min(a, b), std::max(a, b)), index);
          connections.join(index, other);
        }
      }
      Map<int, int> component_indices;
      for (const int index : faces.index_range()) {
        const int component = component_indices.lookup_or_add_cb(
            connections.find_root(index),
            [&]() { return int(components.append_and_get_index({})); });
        components[component].faces.append(index);
      }
    }
    for (Component &component : components) {
      int triangles_num = 0;
      for (const int face : component.faces) {
        triangles_num += face_triangles(face).size();
      }
      component.tree.reset(BLI_bvhtree_new(triangles_num, 0.0f, 4, 6));
      for (const int face : component.faces) {
        for (const int index : face_triangles(face)) {
          const int3 tri = triangles[index];
          const float3 coords[] = {vertices[tri[0]], vertices[tri[1]], vertices[tri[2]]};
          BLI_bvhtree_insert(component.tree.get(), index, coords[0], 3);
        }
      }
      BLI_bvhtree_balance(component.tree.get());
    }
  }
};

static void add_edit_faces(Surface &surface,
                           Object &object,
                           const Span<int> selected,
                           const Set<BMVert *> *exclude = nullptr)
{
  BMesh &bm = edit_mesh(object);
  BM_mesh_elem_index_ensure(&bm, BM_VERT | BM_FACE);
  BM_mesh_elem_table_ensure(&bm, BM_FACE);
  Array<int> indices(bm.totvert, -1);
  Vector<int, 8> polygon;
  Vector<BMLoop *, 8> loops;
  Vector<uint3, 8> tris;
  const auto append = [&](BMFace &face) {
    if (face.len < 3 || BM_elem_flag_test(&face, BM_ELEM_HIDDEN)) {
      return;
    }
    if (exclude) {
      BMIter iter;
      BMVert *vert;
      BM_ITER_ELEM (vert, &iter, &face, BM_VERTS_OF_FACE) {
        if (exclude->contains(vert)) {
          return;
        }
      }
    }
    loops.resize(face.len);
    tris.resize(face.len - 2);
    BM_face_calc_tessellation(
        &face, false, loops.data(), reinterpret_cast<uint(*)[3]>(tris.data()));
    polygon.clear();
    for (BMLoop *loop : loops) {
      int &index = indices[BM_elem_index_get(loop->v)];
      if (index == -1) {
        index = surface.vertices.append_and_get_index(
            math::transform_point(object.object_to_world(), float3(loop->v->co)));
      }
      polygon.append(index);
    }
    surface.add_face(polygon, tris.as_span().cast<int3>(), &face);
  };

  if (!selected.is_empty()) {
    for (const int index : selected) {
      append(*BM_face_at_index(&bm, index));
    }
  }
  else {
    BMIter iter;
    BMFace *face;
    BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
      append(*face);
    }
  }
}

static void add_mesh_faces(Surface &surface,
                           const Mesh &mesh,
                           const float4x4 &matrix,
                           const Span<int> selected = {})
{
  const OffsetIndices faces = mesh.faces();
  const Span<float3> positions = mesh.vert_positions();
  const Span<int> face_vertices = mesh.corner_verts();
  const Span<int3> corner_tris = mesh.corner_tris();
  Array<int> remap(positions.size(), -1);
  Vector<int, 8> polygon;
  Vector<int3, 8> local_triangles;
  const auto append = [&](const int index) {
    const IndexRange face = faces[index];
    polygon.clear();
    local_triangles.clear();
    for (const int vert : face_vertices.slice(face)) {
      int &mapped = remap[vert];
      if (mapped == -1) {
        mapped = surface.vertices.append_and_get_index(
            math::transform_point(matrix, positions[vert]));
      }
      polygon.append(mapped);
    }
    for (const int3 &tri : corner_tris.slice(bke::mesh::face_triangles_range(faces, index))) {
      local_triangles.append(tri - int3(face.start()));
    }
    surface.add_face(polygon, local_triangles);
  };
  if (selected.is_empty()) {
    for (const int index : faces.index_range()) {
      append(index);
    }
  }
  else {
    for (const int index : selected) {
      append(index);
    }
  }
}

static void add_evaluated_object(Surface &surface, Depsgraph &depsgraph, Object &object)
{
  Object *evaluated = DEG_get_evaluated(&depsgraph, &object);
  const Mesh *mesh = BKE_object_get_evaluated_mesh(evaluated);
  const bool temporary = mesh == nullptr;
  if (temporary) {
    mesh = BKE_object_to_mesh(&depsgraph, evaluated, false);
  }
  if (!mesh) {
    return;
  }
  if (mesh->faces_num != 0) {
    add_mesh_faces(surface, *mesh, evaluated->object_to_world());
  }
  if (temporary) {
    BKE_object_to_mesh_clear(evaluated);
  }
}

struct Hit {
  float3 location{0.0f};
  float distance_squared = FLT_MAX;
  int face = -1;
};

static void ray_triangle(void *userdata,
                         const int index,
                         const BVHTreeRay *ray,
                         BVHTreeRayHit *hit)
{
  const Surface &surface = *static_cast<const Surface *>(userdata);
  const int3 tri = surface.triangles[index];
  float distance;
  if (isect_ray_tri_watertight_v3_simple(ray->origin,
                                         ray->direction,
                                         surface.vertices[tri[0]],
                                         surface.vertices[tri[1]],
                                         surface.vertices[tri[2]],
                                         &distance,
                                         nullptr) &&
      distance < hit->dist)
  {
    hit->index = index;
    hit->dist = distance;
  }
}

static Hit ray_hit(Surface &surface, const Component &component, float3 point, float3 direction)
{
  Hit best;
  for (const float sign : {1.0f, -1.0f}) {
    const float3 ray = direction * sign;
    BVHTreeRayHit hit{};
    hit.index = -1;
    hit.dist = BVH_RAYCAST_DIST_MAX;
    BLI_bvhtree_ray_cast(component.tree.get(), point, ray, 0.0f, &hit, ray_triangle, &surface);
    if (hit.index != -1 && hit.dist * hit.dist < best.distance_squared) {
      best = {point + ray * hit.dist, hit.dist * hit.dist, surface.triangle_faces[hit.index]};
    }
  }
  return best;
}

static void nearest_triangle(void *userdata, int index, const float co[3], BVHTreeNearest *nearest)
{
  const Surface &surface = *static_cast<const Surface *>(userdata);
  const int3 tri = surface.triangles[index];
  const float3 a = surface.vertices[tri[0]], b = surface.vertices[tri[1]],
               c = surface.vertices[tri[2]];
  float3 location;
  closest_on_tri_to_point_v3(location, co, a, b, c);
  const float distance = math::distance_squared(location, float3(co));
  if (distance < nearest->dist_sq) {
    nearest->dist_sq = distance;
    nearest->index = index;
    copy_v3_v3(nearest->co, location);
    copy_v3_v3(nearest->no, math::normalize(math::cross(b - a, c - a)));
  }
}

static float3 centroid(const Span<float3> points)
{
  double3 sum(0.0);
  for (const float3 &point : points) {
    sum += double3(point);
  }
  return float3(sum / double(points.size()));
}

static float3 projection_direction(Surface &surface,
                                   Span<float3> points,
                                   const Direction direction,
                                   const bool explicit_faces)
{
  if (direction == Vertical) {
    return {0.0f, 0.0f, 1.0f};
  }
  const float3 center = centroid(points);
  if (direction == Horizontal) {
    float3 delta = centroid(surface.vertices) - center;
    delta.z = 0.0f;
    return math::length(delta) > direction_epsilon ? math::normalize(delta) : float3(0.0f);
  }
  if (explicit_faces && math::length(surface.area_normal) > direction_epsilon) {
    return math::normalize(surface.area_normal);
  }
  BVHTreeNearest nearest{};
  nearest.index = -1;
  nearest.dist_sq = FLT_MAX;
  for (const Component &component : surface.components) {
    BLI_bvhtree_find_nearest(component.tree.get(), center, &nearest, nearest_triangle, &surface);
  }
  return float3(nearest.no);
}

static bool project_points(Surface &surface,
                           const Span<float3> points,
                           const float3 direction,
                           MutableSpan<Hit> result)
{
  Array<Hit> candidate(points.size());
  double best_score = std::numeric_limits<double>::infinity();

  /* Try entire connected surfaces first, keeping only the best complete result. */
  for (const Component &component : surface.components) {
    double score = 0.0;
    for (const int i : points.index_range()) {
      const Hit hit = ray_hit(surface, component, points[i], direction);
      if (hit.distance_squared == FLT_MAX) {
        score = best_score;
        break;
      }
      candidate[i] = hit;
      score += hit.distance_squared;
      if (score >= best_score) {
        break;
      }
    }
    if (score < best_score) {
      best_score = score;
      result.copy_from(candidate);
    }
  }
  if (std::isfinite(best_score)) {
    return true;
  }

  /* Where no island receives the entire selection, keep each nearest ray/edge hit. */
  for (const int i : points.index_range()) {
    const float3 point = points[i];
    Hit best;
    for (const Component &component : surface.components) {
      const Hit hit = ray_hit(surface, component, point, direction);
      if (hit.distance_squared < best.distance_squared) {
        best = hit;
      }
      for (const int index : component.faces) {
        const SurfaceFace &face = surface.faces[index];
        const float denominator = math::dot(direction, face.normal);
        if (std::abs(denominator) <= ray_epsilon) {
          continue;
        }
        const Span<int> polygon = surface.corners.as_span().slice(face.corners);
        const float3 origin = surface.vertices[polygon.first()];
        const float travel = math::dot(origin - point, face.normal) / denominator;
        const float3 on_plane = point + direction * travel;
        for (const int j : polygon.index_range()) {
          const float3 a = surface.vertices[polygon[j]];
          const float3 b = surface.vertices[polygon[(j + 1) % polygon.size()]];
          if (dist_squared_to_line_segment_v3(point, a, b) >= best.distance_squared) {
            continue;
          }
          float3 location;
          closest_to_line_segment_v3(location, on_plane, a, b);
          const float distance = math::distance_squared(location, point);
          if (distance < best.distance_squared) {
            best = {location, distance, index};
          }
        }
      }
    }
    if (best.distance_squared == FLT_MAX) {
      return false;
    }
    result[i] = best;
  }
  return true;
}

struct LiveSource {
  const Source *saved;
  Object *object;
  float4x4 inverse;
  Set<BMVert *> vertices;
};

static void restore_source_selection(BMesh &bm, const Source &source)
{
  for (const int index : source.vertices) {
    BM_vert_select_set(&bm, BM_vert_at_index(&bm, index), true);
  }
  for (const int index : source.edges) {
    BM_edge_select_set(&bm, BM_edge_at_index(&bm, index), true);
  }
  for (const int index : source.faces) {
    BM_face_select_set(&bm, BM_face_at_index(&bm, index), true);
  }
  for (const IndexedElement &item : source.history) {
    BMElem *element = nullptr;
    switch (item.type) {
      case BM_VERT:
        element = reinterpret_cast<BMElem *>(BM_vert_at_index(&bm, item.index));
        break;
      case BM_EDGE:
        element = reinterpret_cast<BMElem *>(BM_edge_at_index(&bm, item.index));
        break;
      case BM_FACE:
        element = reinterpret_cast<BMElem *>(BM_face_at_index(&bm, item.index));
        break;
    }
    if (element && BM_elem_flag_test(element, BM_ELEM_SELECT)) {
      BM_select_history_store(&bm, element);
    }
  }
}

static void select_source_island(BMesh &bm, const Set<BMVert *> &seeds)
{
  Set<BMVert *> visited;
  Vector<BMVert *> pending;
  for (BMVert *seed : seeds) {
    visited.add(seed);
    pending.append(seed);
  }
  while (!pending.is_empty()) {
    BMVert *vert = pending.pop_last();
    BM_vert_select_set(&bm, vert, true);
    BMIter iter;
    BMEdge *edge;
    BM_ITER_ELEM (edge, &iter, vert, BM_EDGES_OF_VERT) {
      if (BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
        continue;
      }
      BM_edge_select_set(&bm, edge, true);
      BMVert *other = BM_edge_other_vert(edge, vert);
      if (!BM_elem_flag_test(other, BM_ELEM_HIDDEN) && visited.add(other)) {
        pending.append(other);
      }
    }
    BMFace *face;
    BM_ITER_ELEM (face, &iter, vert, BM_FACES_OF_VERT) {
      if (!BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
        BM_face_select_set(&bm, face, true);
      }
    }
  }
}

static bool projection_poll(bContext *C)
{
  return ED_operator_editmesh(C) && !id_cast<Mesh *>(CTX_data_edit_object(C)->data)->solid_storage;
}

static wmOperatorStatus project_exec(bContext *C, wmOperator *op)
{
  sync_session(C);
  if (!RNA_struct_property_is_set(op->ptr, "direction")) {
    RNA_enum_set(op->ptr, "direction", session.direction);
  }
  if (!RNA_struct_property_is_set(op->ptr, "weld")) {
    RNA_boolean_set(op->ptr, "weld", session.weld);
  }
  const Direction direction_setting = Direction(RNA_enum_get(op->ptr, "direction"));
  const bool weld = RNA_boolean_get(op->ptr, "weld");
  if (session.sources.is_empty()) {
    BKE_report(op->reports, RPT_WARNING, "Store the source geometry first");
    return OPERATOR_CANCELLED;
  }
  const Vector<Object *> objects = edit_objects(C);
  Vector<LiveSource> sources;
  Vector<float3> points;
  for (const Source &source : session.sources) {
    Object *object = find_object(C, source.key);
    if (!object || !objects.contains(object) || topology_signature(*object) != source.topology) {
      BKE_report(
          op->reports, RPT_WARNING, "The stored source changed or left Edit Mode. Store it again");
      return OPERATOR_CANCELLED;
    }
    bool invertible;
    const float4x4 inverse = math::invert(object->object_to_world(), invertible);
    if (!invertible) {
      BKE_report(op->reports, RPT_WARNING, "Projection needs a source with nonzero object scale");
      return OPERATOR_CANCELLED;
    }
    sources.append({&source, object, inverse, {}});
    LiveSource &live = sources.last();
    BMesh &bm = edit_mesh(*object);
    BM_mesh_elem_table_ensure(&bm, BM_VERT | BM_EDGE | BM_FACE);
    for (const int index : source.vertices) {
      BMVert *vert = BM_vert_at_index(&bm, index);
      live.vertices.add(vert);
      points.append(math::transform_point(object->object_to_world(), float3(vert->co)));
    }
  }
  if (std::any_of(
          points.begin(), points.end(), [](const float3 &point) { return !is_finite_v3(point); }))
  {
    BKE_report(op->reports, RPT_WARNING, "The source contains non-finite coordinates");
    return OPERATOR_CANCELLED;
  }

  Vector<FaceSelection> targets = selected_target_faces(C);
  const bool use_view = targets.is_empty() && !session.target;
  bool explicit_faces = !targets.is_empty();
  Object *whole_target = nullptr;
  if (targets.is_empty() && session.target) {
    Object *object = find_object(C, session.target->key);
    if (!object || topology_signature(*object) != session.target->topology) {
      BKE_report(op->reports, RPT_WARNING, "The stored target changed. Store it again");
      return OPERATOR_CANCELLED;
    }
    if (session.target->faces.is_empty()) {
      whole_target = object;
    }
    else {
      explicit_faces = true;
      targets.append({object, session.target->faces});
    }
  }

  Surface surface;
  float3 direction(0.0f);
  Depsgraph &depsgraph = *CTX_data_ensure_evaluated_depsgraph(C);
  if (use_view) {
    const ScrArea *area = CTX_wm_area(C);
    const ARegion *region = CTX_wm_region(C);
    if (area && region && region->regiontype == RGN_TYPE_HUD) {
      region = ui::ED_area_type_hud_redo_region_find(area, region);
    }
    const auto *rv3d = region && region->regiontype == RGN_TYPE_WINDOW && area &&
                               area->spacetype == SPACE_VIEW3D ?
                           static_cast<const RegionView3D *>(region->regiondata) :
                           nullptr;
    if (!rv3d || rv3d->is_persp) {
      BKE_report(op->reports, RPT_WARNING, "Select target faces or use an orthographic view");
      return OPERATOR_CANCELLED;
    }
    direction = -math::normalize(float3(rv3d->viewinv[2]));
    ViewLayer *view_layer = CTX_data_view_layer(C);
    BKE_view_layer_synced_ensure(*CTX_data_main(C), CTX_data_scene(C), view_layer);
    for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
      Object &object = *base.object;
      if (!BKE_base_is_visible(CTX_wm_view3d(C), &base) ||
          !ELEM(object.type, OB_MESH, OB_CURVES_LEGACY, OB_SURF, OB_FONT, OB_CURVES))
      {
        continue;
      }
      const Set<BMVert *> *exclude = nullptr;
      for (const LiveSource &source : sources) {
        if (source.object == &object) {
          exclude = &source.vertices;
          break;
        }
      }
      if (object.mode & OB_MODE_EDIT && object.type == OB_MESH) {
        add_edit_faces(surface, object, {}, exclude);
      }
      else {
        add_evaluated_object(surface, depsgraph, object);
      }
    }
  }
  else if (whole_target) {
    if (whole_target->mode & OB_MODE_EDIT) {
      add_edit_faces(surface, *whole_target, {});
    }
    else {
      add_evaluated_object(surface, depsgraph, *whole_target);
    }
  }
  else {
    for (const FaceSelection &target : targets) {
      if (target.object->mode & OB_MODE_EDIT) {
        add_edit_faces(surface, *target.object, target.faces);
      }
      else {
        /* A stored face selection can belong to another object that has left Edit Mode. */
        add_mesh_faces(surface,
                       *id_cast<Mesh *>(target.object->data),
                       target.object->object_to_world(),
                       target.faces);
      }
    }
  }

  if (surface.faces.is_empty() ||
      std::any_of(surface.vertices.begin(), surface.vertices.end(), [](const float3 &point) {
        return !is_finite_v3(point);
      }))
  {
    BKE_report(op->reports, RPT_WARNING, "The target has no usable surface");
    return OPERATOR_CANCELLED;
  }
  surface.build_components();
  if (!use_view) {
    direction = projection_direction(surface, points, direction_setting, explicit_faces);
  }
  Array<Hit> result(points.size());
  if (math::length_squared(direction) <= direction_epsilon ||
      !project_points(surface, points, direction, result))
  {
    BKE_report(
        op->reports, RPT_WARNING, "The chosen direction cannot project every source vertex");
    return OPERATOR_CANCELLED;
  }

  /* Resolve the entire projection before modifying any edit mesh. */
  int offset = 0;
  for (const LiveSource &source : sources) {
    for (const int64_t i : IndexRange(offset, source.saved->vertices.size())) {
      points[i] = math::transform_point(source.inverse, result[i].location);
      if (!is_finite_v3(points[i])) {
        BKE_report(op->reports, RPT_WARNING, "The projected coordinates exceed the source scale");
        return OPERATOR_CANCELLED;
      }
    }
    offset += source.saved->vertices.size();
  }
  for (Object *object : objects) {
    EDBM_flag_disable_all(BKE_editmesh_from_object(object), BM_ELEM_SELECT);
    BM_select_history_clear(&edit_mesh(*object));
    update_selection(C, *object);
  }
  offset = 0;
  for (LiveSource &source : sources) {
    BMesh &bm = edit_mesh(*source.object);
    for (const int index : source.saved->vertices) {
      BMVert *vert = BM_vert_at_index(&bm, index);
      copy_v3_v3(vert->co, points[offset++]);
    }
    restore_source_selection(bm, *source.saved);
    EDBMUpdate_Params update{};
    update.calc_looptris = update.calc_normals = true;
    EDBM_update(id_cast<Mesh *>(source.object->data), &update);
  }
  for (const LiveSource &source : sources) {
    if (source.object->id.session_uid == session.active_object_id &&
        source.object != CTX_data_edit_object(C))
    {
      ViewLayer *view_layer = CTX_data_view_layer(C);
      BKE_view_layer_synced_ensure(*CTX_data_main(C), CTX_data_scene(C), view_layer);
      ed::object::base_activate(C, BKE_view_layer_base_find(view_layer, source.object));
      break;
    }
  }

  if (weld) {
    /* Face Weld needs a receiving face and cutters on the same active mesh. */
    Object *active = CTX_data_edit_object(C);
    Set<BMFace *> receivers;
    if (sources.size() == 1 && sources.first().object == active) {
      if (use_view) {
        for (const Hit &hit : result) {
          if (BMFace *face = surface.faces[hit.face].edit_face) {
            receivers.add(face);
          }
        }
      }
      else if (targets.size() == 1 && targets.first().object == active) {
        BMesh &bm = edit_mesh(*active);
        for (const int index : targets.first().faces) {
          receivers.add(BM_face_at_index(&bm, index));
        }
      }
    }

    for (LiveSource &source : sources) {
      BMesh &bm = edit_mesh(*source.object);
      select_source_island(bm, source.vertices);
      edbm_projection_weld_edges(*source.object);
    }
    if (!receivers.is_empty()) {
      BMesh &bm = edit_mesh(*active);
      BMIter iter;
      BMFace *face;
      bool receiver_selected = false;
      BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
        if (receivers.contains(face)) {
          BM_face_select_set(&bm, face, true);
          receiver_selected = true;
        }
      }
      if (receiver_selected) {
        WM_operator_name_call(
            C, "MESH_OT_face_weld", wm::OpCallContext::ExecDefault, nullptr, nullptr);
      }
    }
  }

  BKE_reportf(op->reports, RPT_INFO, "Projected %d vertices", int(points.size()));
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

static bool panel_operator_poll(bContext *C)
{
  return ED_operator_view3d_active(C) &&
         (projection_poll(C) || ui::ED_area_type_hud_panel_is_open(C, panel_id) ||
          (CTX_data_scene(C)->id.session_uid == session.scene_id && !session.sources.is_empty()));
}

static wmOperatorStatus panel_exec(bContext *C, wmOperator *op)
{
  sync_session(C);
  ScrArea *area = CTX_wm_area(C);
  switch (RNA_enum_get(op->ptr, "action")) {
    case Open:
      if (!projection_poll(C)) {
        return OPERATOR_CANCELLED;
      }
      ui::ED_area_type_hud_panel_show(C, area, panel_id);
      break;
    case StoreSource:
      if (!projection_poll(C) || !store_source(C, op->reports)) {
        return OPERATOR_CANCELLED;
      }
      break;
    case StoreTarget:
      if (!store_target(C, op->reports)) {
        return OPERATOR_CANCELLED;
      }
      break;
    case Close:
      ui::ED_area_type_hud_panel_hide(area);
      break;
  }
  ED_area_tag_redraw(area);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus settings_exec(bContext *C, wmOperator *op)
{
  sync_session(C);
  if (RNA_boolean_get(op->ptr, "toggle_weld")) {
    session.weld = !session.weld;
  }
  else {
    session.direction = Direction(RNA_enum_get(op->ptr, "direction"));
  }
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

static void panel_button(ui::Layout &layout, const PanelAction action, const char *text, int icon)
{
  PointerRNA props = layout.op("MESH_OT_projection", text, icon);
  RNA_enum_set(&props, "action", action);
}

static bool panel_poll(const bContext *C, PanelType * /*type*/)
{
  return ui::ED_area_type_hud_panel_is_open(C, panel_id);
}

static void panel_header_preset(const bContext * /*C*/, Panel *panel)
{
  PointerRNA &props = ui::ED_area_type_hud_panel_close_button(*panel, "MESH_OT_projection");
  RNA_enum_set(&props, "action", Close);
}

static void panel_draw(const bContext *C, Panel *panel)
{
  sync_session(C);
  const eContextObjectMode mode = CTX_data_mode_enum(C);
  const bool edit_mesh = mode == CTX_MODE_EDIT_MESH;
  const bool has_source = !session.sources.is_empty();
  const bool store_object_target = mode == CTX_MODE_OBJECT && has_source;
  ui::Layout &layout = panel->layout->box();
  ui::Layout &store = layout.split(0.5f, true);
  store.enabled_set(edit_mesh || store_object_target);
  store.label(store_object_target ? IFACE_("Target:") : IFACE_("Source:"), ICON_NONE);
  panel_button(store, store_object_target ? StoreTarget : StoreSource, IFACE_("Store"), ICON_NONE);

  ui::Layout &apply = layout.row(false);
  apply.enabled_set(has_source && edit_mesh);
  apply.operator_context_set(wm::OpCallContext::ExecRegionWin);
  PointerRNA project = apply.op("MESH_OT_project_geometry", std::nullopt, ICON_NONE);
  RNA_enum_set(&project, "direction", session.direction);
  RNA_boolean_set(&project, "weld", session.weld);

  ui::Layout &direction = layout.split(0.5f, true);
  direction.label(IFACE_("Direction:"), ICON_NONE);
  direction.op_menu_enum(C,
                         "MESH_OT_projection_settings",
                         "direction",
                         IFACE_(direction_items[session.direction].name),
                         ICON_NONE);

  ui::Layout &weld = layout.row(false);
  ui::Button *checkbox = ui::uiDefButV(weld.block(),
                                       ui::ButtonType::Checkbox,
                                       IFACE_("Weld"),
                                       0,
                                       0,
                                       4 * UI_UNIT_X,
                                       UI_UNIT_Y,
                                       &session.weld,
                                       0,
                                       1,
                                       TIP_("Weld the geometry after projecting"));
  ui::button_flag_disable(checkbox, ui::BUT_UNDO);
}

}  // namespace

void MESH_OT_projection(wmOperatorType *ot)
{
  static bCallbackFuncStore load_callback{};
  static bCallbackFuncStore exit_callback{};
  load_callback.func = clear_session;
  exit_callback.func = clear_session;
  BKE_callback_add(&load_callback, BKE_CB_EVT_LOAD_PRE);
  BKE_callback_add(&exit_callback, BKE_CB_EVT_EXIT_PRE);

  static const EnumPropertyItem actions[] = {
      {Open, "OPEN", 0, "Open", "Open the Projection panel"},
      {StoreSource, "STORE_SOURCE", 0, "Store Source", "Store selected geometry for projection"},
      {StoreTarget, "STORE_TARGET", 0, "Store Target", "Store selected faces or a target object"},
      {Close, "CLOSE", 0, "Close", "Close the Projection panel"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Projection";
  ot->idname = "MESH_OT_projection";
  ot->description = "Open the Projection panel to project mesh geometry onto a surface";
  ot->exec = panel_exec;
  ot->poll = panel_operator_poll;
  PropertyRNA *action = RNA_def_enum(ot->srna, "action", actions, Open, "Action", "");
  RNA_def_property_flag(action, PROP_SKIP_SAVE);
}

void MESH_OT_project_geometry(wmOperatorType *ot)
{
  ot->name = "Project";
  ot->idname = "MESH_OT_project_geometry";
  ot->description =
      "Project the stored source onto selected faces, a stored target, or the orthographic view";
  ot->exec = project_exec;
  ot->poll = projection_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *direction = RNA_def_enum(
      ot->srna, "direction", direction_items, Normal, "Direction", "Projection direction");
  RNA_def_property_flag(direction, PROP_SKIP_SAVE);
  PropertyRNA *weld = RNA_def_boolean(
      ot->srna, "weld", false, "Weld", "Weld the geometry after projecting");
  RNA_def_property_flag(weld, PROP_SKIP_SAVE);
}

void MESH_OT_projection_settings(wmOperatorType *ot)
{
  ot->name = "Projection Settings";
  ot->idname = "MESH_OT_projection_settings";
  ot->exec = settings_exec;
  ot->poll = panel_operator_poll;
  ot->flag = OPTYPE_INTERNAL;
  RNA_def_enum(ot->srna, "direction", direction_items, Normal, "Direction", "");
  PropertyRNA *toggle = RNA_def_boolean(ot->srna, "toggle_weld", false, "Weld", "");
  RNA_def_property_flag(toggle, PROP_SKIP_SAVE);
}

void ED_mesh_projection_hud_register(ARegionType *region_type)
{
  PanelType *panel = MEM_new_zeroed<PanelType>(__func__);
  STRNCPY_UTF8(panel->idname, panel_id);
  STRNCPY_UTF8(panel->label, N_("Projection"));
  panel->space_type = SPACE_VIEW3D;
  panel->region_type = RGN_TYPE_HUD;
  panel->poll = panel_poll;
  panel->draw_header_preset = panel_header_preset;
  panel->draw = panel_draw;
  BLI_addtail(&region_type->paneltypes, panel);
}

}  // namespace blender
