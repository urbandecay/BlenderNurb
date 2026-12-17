/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 */

#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_scene_types.h"
#include "DNA_userdef_types.h"
#include "DNA_windowmanager_types.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "BLI_array.hh"
#include "BLI_function_ref.hh"
#include "BLI_listbase.h"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_rect.h"

#include "DNA_object_types.h"
#include "DNA_view3d_types.h"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_nurbs_construct.hh"
#include "BKE_nurbs_edit.hh"
#include "BKE_nurbs_legacy_edit.hh"
#include "BKE_nurbs_mesh.hh"
#include "BKE_nurbs_refine.hh"
#include "BKE_nurbs_topology.hh"
#include "BKE_nurbs_topology_edit.hh"
#include "BKE_nurbs_transform.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"

#include "ED_nurbs.hh"
#include "ED_object.hh"
#include "ED_outliner.hh"
#include "ED_screen.hh"
#include "ED_select_utils.hh"
#include "ED_solid.hh"
#include "ED_view3d.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "bmesh.hh"

namespace blender::ed::nurbs {

std::optional<Vector<float3>> view_selection_positions(const bke::nurbs::ReadSnapshot &source,
                                                       const float4x4 &transform,
                                                       std::string *r_error)
{
  const auto positions = bke::nurbs::selection_positions(
      source.geometry(), source.selection(), r_error);
  if (!positions) {
    return std::nullopt;
  }
  Vector<float3> proxies;
  proxies.reserve(positions->size());
  const double4x4 matrix(transform);
  for (const double3 &position : *positions) {
    const double3 point = math::transform_point(matrix, position);
    for (int axis = 0; axis < 3; axis++) {
      const double value = point[axis];
      if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
        if (r_error) {
          *r_error = "NURBS selection exceeds the viewport coordinate range";
        }
        return std::nullopt;
      }
    }
    proxies.append(float3(point));
  }
  return proxies;
}

static void edit_notify(Main &bmain, Curve &curve)
{
  curve.editnurb->needs_flush_to_id = true;
  bmain.is_memfile_undo_flush_needed = true;
  DEG_id_tag_update_ex(
      &bmain, &curve.id, ID_RECALC_GEOMETRY | ID_RECALC_SELECT | ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier_ex(
      static_cast<wmWindowManager *>(bmain.wm.first), nullptr, NC_GEOM | ND_DATA, &curve.id);
}

template<typename ExpectedState>
static bool edit_commit_impl(Main &bmain,
                             Curve &curve,
                             bke::nurbs::EditSnapshot candidate,
                             const ExpectedState &expected_state,
                             std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  if (curve.editnurb == nullptr || curve.editnurb->nurbs_edit == nullptr) {
    if (r_error != nullptr) {
      *r_error = "Curve has no native NURBS edit source";
    }
    return false;
  }
  if (!bke::nurbs::curve_validate_source(curve, r_error) ||
      !curve.editnurb->nurbs_edit->commit(std::move(candidate), expected_state, r_error))
  {
    return false;
  }

  edit_notify(bmain, curve);
  return true;
}

bool edit_commit(Main &bmain,
                 Curve &curve,
                 bke::nurbs::EditSnapshot candidate,
                 const uint64_t expected_revision,
                 std::string *r_error)
{
  return edit_commit_impl(bmain, curve, std::move(candidate), expected_revision, r_error);
}

bool edit_commit(Main &bmain,
                 Curve &curve,
                 bke::nurbs::EditSnapshot candidate,
                 const bke::nurbs::ReadSnapshot &expected_state,
                 std::string *r_error)
{
  return edit_commit_impl(bmain, curve, std::move(candidate), expected_state, r_error);
}

static bool commit_selection(Main &bmain,
                             Curve &curve,
                             bke::nurbs::SelectionState selection,
                             const bke::nurbs::ReadSnapshot &expected,
                             std::string *r_error)
{
  if (!bke::nurbs::curve_validate_source(curve, r_error) || !curve.editnurb ||
      !curve.editnurb->nurbs_edit ||
      !curve.editnurb->nurbs_edit->commit_selection(std::move(selection), expected, r_error))
  {
    return false;
  }
  /* Picking needs the new read lease even when the display itself can be shared. */
  edit_notify(bmain, curve);
  return true;
}

bool select_components(Main &bmain,
                       Curve &curve,
                       const bke::nurbs::ReadSnapshot &expected,
                       const Span<bke::nurbs::ElementRef> hits,
                       const bke::nurbs::SelectionAction action,
                       const std::optional<bke::nurbs::ElementRef> active,
                       std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  if (!bke::nurbs::curve_validate_source(curve, r_error)) {
    return false;
  }
  if (curve.editnurb == nullptr || curve.editnurb->nurbs_edit == nullptr ||
      curve.editnurb->nurbs_edit->read_snapshot() != expected)
  {
    if (r_error != nullptr) {
      *r_error = "NURBS selection hits refer to a stale or different edit source";
    }
    return false;
  }
  auto selection = bke::nurbs::selection_apply(
      expected.geometry(), expected.selection(), hits, action, active, r_error);
  if (!selection) {
    return false;
  }
  const auto &previous = expected.selection();
  if (selection->mode == previous.mode && selection->vertices == previous.vertices &&
      selection->edges == previous.edges && selection->faces == previous.faces &&
      selection->active == previous.active &&
      selection->control_points.as_span() == previous.control_points.as_span() &&
      selection->active_control_point == previous.active_control_point &&
      selection->history.as_span() == previous.history.as_span())
  {
    return false;
  }
  return commit_selection(bmain, curve, std::move(*selection), expected, r_error);
}

bool select_vertices(Main &bmain,
                     Curve &curve,
                     const bke::nurbs::ReadSnapshot &expected,
                     const Span<int64_t> hits,
                     const bke::nurbs::SelectionAction action,
                     const std::optional<int64_t> active_vertex,
                     std::string *r_error)
{
  Vector<bke::nurbs::ElementRef> elements;
  for (const int64_t id : hits) {
    elements.append({bke::nurbs::ElementDomain::Vertex, id});
  }
  return select_components(bmain,
                           curve,
                           expected,
                           elements,
                           action,
                           active_vertex ?
                               std::optional(bke::nurbs::ElementRef{
                                   bke::nurbs::ElementDomain::Vertex, *active_vertex}) :
                               std::nullopt,
                           r_error);
}

static bke::nurbs::SelectionAction selection_action(const eSelectOp operation)
{
  using bke::nurbs::SelectionAction;
  switch (operation) {
    case SEL_OP_ADD:
      return SelectionAction::Add;
    case SEL_OP_SUB:
      return SelectionAction::Subtract;
    case SEL_OP_SET:
      return SelectionAction::Set;
    case SEL_OP_AND:
      return SelectionAction::Intersect;
    case SEL_OP_XOR:
      return SelectionAction::Invert;
  }
  BLI_assert_unreachable();
  return SelectionAction::Set;
}

struct SelectionTarget {
  Object *object;
  bke::nurbs::ReadSnapshot source;
};

/** Prepare a source lease without changing a live owner. Extrude, Split and Separate can also
 * enter the exact tagged prototype; other component edits require an already native owner.
 */
static std::optional<SelectionTarget> component_edit_target(
    Main &bmain,
    Object &object,
    const bool allow_tagged,
    std::optional<bke::nurbs::PreparedCurveSource> &r_promotion,
    std::string &r_error,
    const bool allow_regular_surfaces = false)
{
  Curve &curve = *id_cast<Curve *>(object.data);
  if (curve.editnurb->nurbs_edit != nullptr) {
    if (!bke::nurbs::curve_validate_source(curve, &r_error)) {
      return std::nullopt;
    }
    return SelectionTarget{&object, curve.editnurb->nurbs_edit->read_snapshot()};
  }
  if (!allow_tagged) {
    r_error = "Mixed native and legacy NURBS component editing is unsupported";
    return std::nullopt;
  }
  for (const Object &user : bmain.objects) {
    if (user.data == &curve.id && !user.modifiers.is_empty()) {
      r_error = "NURBS component editing cannot yet preserve modifiers on this source";
      return std::nullopt;
    }
  }
  r_promotion = bke::nurbs::curve_edit_prepare_tagged(
      curve, bke::nurbs::SelectionMode::Vertex, &r_error, allow_regular_surfaces);
  if (!r_promotion) {
    return std::nullopt;
  }
  return SelectionTarget{&object, r_promotion->edit->read_snapshot()};
}

/** Pixel/depth proxies only. Source positions and coefficients are never written from these. */
static std::optional<float3> project_position(const ViewContext &vc,
                                              const double3 &position,
                                              std::string &error)
{
  for (int axis = 0; axis < 3; axis++) {
    const double value = position[axis];
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
      error = "Source position exceeds the viewport coordinate range";
      return std::nullopt;
    }
  }
  const float3 co(position);
  float2 screen;
  if (ED_view3d_project_float_object(
          vc.region, co, screen, V3D_PROJ_TEST_CLIP_NEAR | V3D_PROJ_TEST_CLIP_BB) !=
      V3D_PROJ_RET_OK)
  {
    return std::nullopt;
  }
  float4 clip;
  mul_v4_m4v3(clip, vc.rv3d->persmatob, co);
  if (clip.w == 0 || !std::isfinite(clip.w) || !std::isfinite(screen.x) ||
      !std::isfinite(screen.y))
  {
    return std::nullopt;
  }
  if (std::abs(screen.x) > 1.0e9f || std::abs(screen.y) > 1.0e9f) {
    error = "Picking exceeds finite screen-coordinate arithmetic";
    return std::nullopt;
  }
  const float depth = (clip.z / clip.w + 1.0f) * 0.5f;
  if (!std::isfinite(depth)) {
    return std::nullopt;
  }
  return float3(screen.x, screen.y, depth);
}

/** Use the viewport's scene depth, including occluders outside the native edit owners. */
struct SelectionDepth {
  ViewDepths *depths = nullptr;
  bool required = false;

  explicit SelectionDepth(const ViewContext &vc)
  {
    required = !XRAY_FLAG_ENABLED(vc.v3d);
    if (required) {
      ED_view3d_depth_override(
          vc.depsgraph, vc.region, vc.v3d, vc.obact, V3D_DEPTH_ALL, false, &depths);
    }
  }
  ~SelectionDepth()
  {
    if (depths != nullptr) {
      ED_view3d_depths_free(depths);
    }
  }
  bool visible(const float3 &point) const
  {
    if (depths == nullptr) {
      return true;
    }
    const int pixel[2] = {int(std::floor(point.x)), int(std::floor(point.y))};
    if (pixel[0] < 0 || pixel[1] < 0 || pixel[0] >= depths->w || pixel[1] >= depths->h) {
      return false;
    }
    float scene_depth;
    // UI depth-buffer quantization slack. This is never a source geometry tolerance.
    return !ED_view3d_depth_read_cached(depths, pixel, 0, &scene_depth) ||
           point.z <= scene_depth + 2.0e-5f;
  }
};

static std::shared_ptr<const bke::nurbs::ObjectEvaluation> selection_evaluation(
    const ViewContext &vc, const SelectionTarget &target, std::string &error)
{
  const Object *evaluated = DEG_get_evaluated(vc.depsgraph, target.object);
  const auto result = evaluated->runtime->nurbs_evaluation;
  if (result == nullptr || !result->result) {
    error = result != nullptr ? result->error :
                                "NURBS component picking has no evaluated source preview";
    return nullptr;
  }
  if (result->result->source != target.source) {
    error = "NURBS component picking preview refers to a stale source; redraw and try again";
    return nullptr;
  }
  return result;
}

static bool triangle_depth(
    const float2 &point, const float3 &a, const float3 &b, const float3 &c, float &r_depth)
{
  const float2 ab = float2(b.x - a.x, b.y - a.y), ac = float2(c.x - a.x, c.y - a.y);
  const float2 ap = point - float2(a.x, a.y);
  const float determinant = ab.x * ac.y - ab.y * ac.x;
  if (determinant == 0) {
    return false;
  }
  const float u = (ap.x * ac.y - ap.y * ac.x) / determinant;
  const float v = (ab.x * ap.y - ab.y * ap.x) / determinant;
  if (u < 0 || v < 0 || u + v > 1) {
    return false;
  }
  r_depth = a.z + u * (b.z - a.z) + v * (c.z - a.z);
  return true;
}

/** Canonical samples retain the source edge ID; subdivisions are never selectable edges. */
static void project_edge_segments(const ViewContext &vc,
                                  const bke::nurbs::SurfacePreview &preview,
                                  FunctionRef<void(int64_t, float3, float3)> callback,
                                  std::string &error)
{
  for (const auto &edge : preview.boundary.edges) {
    std::optional<float3> previous;
    for (const auto &sample : edge.samples) {
      const auto point = project_position(
          vc, preview.boundary.positions[sample.point_index], error);
      if (previous && point) {
        callback(edge.edge_id, *previous, *point);
      }
      previous = point;
    }
  }
}

static void project_face_triangles(const ViewContext &vc,
                                   const bke::nurbs::SurfacePreview &preview,
                                   FunctionRef<void(int64_t, float3, float3, float3)> callback,
                                   std::string &error)
{
  struct ProjectedPoint {
    bool visited = false;
    std::optional<float3> screen;
  };
  Array<ProjectedPoint> projected(preview.points_num());
  const auto screen_position = [&](int index) -> const std::optional<float3> & {
    ProjectedPoint &point = projected[index];
    if (!point.visited) {
      point.visited = true;
      point.screen = project_position(vc, preview.position(index), error);
    }
    return point.screen;
  };
  for (const auto &triangle : preview.triangles) {
    const auto &a = screen_position(triangle.points.x);
    const auto &b = screen_position(triangle.points.y);
    const auto &c = screen_position(triangle.points.z);
    if (a && b && c) {
      callback(triangle.face_id, *a, *b, *c);
    }
  }
}

template<typename Id, typename Project>
static std::optional<Id> pick_preview_face(
    bContext *C,
    Object &object,
    Project &&project,
    const int mval[2],
    std::string &error)
{
  ViewContext vc = ED_view3d_viewcontext_init(C, CTX_data_ensure_evaluated_depsgraph(C));
  SelectionDepth depth(vc);
  if (depth.required && !depth.depths) {
    error = "Could not read the viewport depth to pick a trim piece";
    return {};
  }
  ED_view3d_init_mats_rv3d(&object, vc.rv3d);
  ED_view3d_clipping_local(vc.rv3d, object.object_to_world().ptr());
  const float2 mouse(mval[0], mval[1]);
  std::optional<Id> hit;
  float nearest = std::numeric_limits<float>::infinity();
  project(
      vc,
      [&](const Id id, const float3 a, const float3 b, const float3 c) {
        float value;
        if (triangle_depth(mouse, a, b, c, value) && value < nearest &&
            depth.visible(float3(mouse.x, mouse.y, value)))
        {
          nearest = value;
          hit = id;
        }
      },
      error);
  return error.empty() ? hit : std::nullopt;
}

std::optional<int64_t> topology_preview_face_under_cursor(
    bContext *C,
    Object &object,
    const bke::nurbs::SurfacePreview &preview,
    const Set<int64_t> &eligible_faces,
    const int mval[2],
    std::string &error)
{
  const auto project = [&](const ViewContext &vc, auto report, std::string &error) {
    project_face_triangles(
        vc,
        preview,
        [&](const int64_t id, const float3 a, const float3 b, const float3 c) {
          if (eligible_faces.contains(id)) {
            report(id, a, b, c);
          }
        },
        error);
  };
  return pick_preview_face<int64_t>(C, object, project, mval, error);
}

/** Retain every source lease before resolving a click/linked hit. */
static bool find_component(const ViewContext &vc,
                           const SelectionDepth &depth,
                           const int mval[2],
                           const int distance,
                           Vector<SelectionTarget> &targets,
                           Object *&hit_object,
                           bke::nurbs::ElementRef &hit,
                           std::string &error)
{
  using namespace bke::nurbs;
  if (depth.required && depth.depths == nullptr) {
    error = "NURBS component selection could not acquire viewport scene depth";
    return false;
  }
  int closest_domain = 3;
  double closest = double(distance) * distance;
  float closest_depth = std::numeric_limits<float>::infinity();
  auto consider = [&](Object *object,
                      const ElementRef element,
                      const float3 &screen,
                      const double distance_squared) {
    if (distance_squared > double(distance) * distance || !depth.visible(screen)) {
      return;
    }
    const int domain = int(element.domain);
    if (domain < closest_domain ||
        (domain == closest_domain && (distance_squared < closest ||
                                      (distance_squared == closest && screen.z < closest_depth))))
    {
      closest_domain = domain;
      closest = distance_squared;
      closest_depth = screen.z;
      hit_object = object;
      hit = element;
    }
  };
  for (Object *object : BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
           *vc.bmain, vc.scene, vc.view_layer, vc.v3d))
  {
    Curve &curve = *id_cast<Curve *>(object->data);
    if (curve.editnurb->nurbs_edit == nullptr || !curve_validate_source(curve, &error)) {
      if (error.empty()) {
        error = "Mixed native and legacy NURBS selection is unsupported";
      }
      return false;
    }
    targets.append({object, curve.editnurb->nurbs_edit->read_snapshot()});
    const auto &target = targets.last();
    const auto &geometry = target.source.geometry();
    const auto mode = target.source.selection().mode;
    const auto index = TopologyIndex::build(geometry, &error);
    if (!index) {
      return false;
    }
    const auto faces = face_patch_groups(geometry, *index);
    const auto edges = mode == SelectionMode::Face ? EdgePatchGroups{} :
                                                     edge_patch_groups(geometry, *index, faces);
    ED_view3d_init_mats_rv3d(object, vc.rv3d);
    ED_view3d_clipping_local(vc.rv3d, object->object_to_world().ptr());
    if (flag_is_set(mode, SelectionMode::Vertex)) {
      for (const NurbsTopologyVertex &vertex : geometry.vertices) {
        if (edges.hidden_vertex(vertex.id)) {
          continue;
        }
        if (const auto point = project_position(vc, double3(vertex.position), error)) {
          const float2 delta = float2(point->x - mval[0], point->y - mval[1]);
          consider(
              object, {ElementDomain::Vertex, vertex.id}, *point, math::length_squared(delta));
        }
      }
    }
    if (flag_is_set(mode, SelectionMode::Edge) || flag_is_set(mode, SelectionMode::Face)) {
      const auto evaluated = selection_evaluation(vc, target, error);
      if (!evaluated) {
        return false;
      }
      const auto &preview = *evaluated->result->preview;
      if (flag_is_set(mode, SelectionMode::Edge)) {
        project_edge_segments(
            vc,
            preview,
            [&](int64_t id, const float3 a, const float3 b) {
              if (faces.seams.contains(id)) {
                return;
              }
              const float2 delta(b.x - a.x, b.y - a.y);
              const float length_squared = math::length_squared(delta);
              const float factor = length_squared == 0 ?
                                       0 :
                                       std::clamp(
                                           math::dot(float2(mval[0] - a.x, mval[1] - a.y), delta) /
                                               length_squared,
                                           0.0f,
                                           1.0f);
              const float3 point = a + factor * (b - a);
              consider(object,
                       {ElementDomain::Edge, edges.edge_id(id)},
                       point,
                       math::length_squared(float2(point.x - mval[0], point.y - mval[1])));
            },
            error);
      }
      if (flag_is_set(mode, SelectionMode::Face)) {
        project_face_triangles(
            vc,
            preview,
            [&](int64_t id, const float3 a, const float3 b, const float3 c) {
              float value;
              if (triangle_depth(float2(mval[0], mval[1]), a, b, c, value)) {
                consider(object, {ElementDomain::Face, id}, float3(mval[0], mval[1], value), 0);
              }
            },
            error);
      }
    }
    if (!error.empty()) {
      return false;
    }
  }
  return true;
}

static std::optional<bool> select_control_point_pick(bContext *C,
                                                     const ViewContext &vc,
                                                     const SelectionDepth &depth,
                                                     const int mval[2],
                                                     const int distance,
                                                     const SelectPick_Params &params)
{
  using namespace bke::nurbs;
  if (depth.required && !depth.depths) {
    return std::nullopt;
  }
  Vector<SelectionTarget> targets;
  Object *hit_object = nullptr;
  std::optional<CurveControlCage> hit_cage;
  int hit_index = -1;
  double closest = double(distance) * distance;
  float closest_depth = std::numeric_limits<float>::infinity();
  std::string error;
  for (Object *object : BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
           *vc.bmain, vc.scene, vc.view_layer, vc.v3d))
  {
    const Curve &curve = *id_cast<Curve *>(object->data);
    if (!curve.editnurb->nurbs_edit) {
      continue;
    }
    targets.append({object, curve.editnurb->nurbs_edit->read_snapshot()});
    if (!(curve.flag & CU_SHOW_NURBS_CONTROL_POINTS)) {
      continue;
    }
    auto cages = curve_control_cages(targets.last().source.geometry(), 1e-9, &error);
    if (!cages) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    ED_view3d_init_mats_rv3d(object, vc.rv3d);
    ED_view3d_clipping_local(vc.rv3d, object->object_to_world().ptr());
    for (auto &cage : *cages) {
      int best = -1;
      for (int i = 0; i < cage.curve->points_num; i++) {
        const auto screen = project_position(vc, double3(cage.curve->points[i].position), error);
        if (!screen || !depth.visible(*screen)) {
          continue;
        }
        const double d = math::length_squared(float2(screen->x - mval[0], screen->y - mval[1]));
        if (d < closest || (d == closest && screen->z < closest_depth)) {
          closest = d;
          closest_depth = screen->z;
          best = i;
        }
      }
      if (best != -1) {
        hit_object = object;
        hit_index = best;
        hit_cage = std::move(cage);
      }
    }
  }
  if (!hit_object) {
    return std::nullopt;
  }
  bool changed = false;
  for (const auto &target : targets) {
    const bool is_hit = target.object == hit_object;
    if (!is_hit && params.sel_op != SEL_OP_SET) {
      continue;
    }
    auto candidate = target.source.copy_for_edit();
    const auto mode = candidate.selection.mode;
    if (!is_hit) {
      candidate.selection = {};
      candidate.selection.mode = mode;
    }
    else {
      CurveControlPointRef point{hit_cage->source_curve_id, hit_index};
      const bool selected = hit_cage->uses_source_points &&
                            candidate.selection.control_points.contains(point);
      if (params.sel_op == SEL_OP_SET && params.select_passthrough && selected) {
        return false;
      }
      if (params.sel_op == SEL_OP_SUB && !selected) {
        return false;
      }
      /* A displayed restriction needs an independent, clamped support before its
       * coefficients can be edited. Preserve edge parameters and untouched intervals. */
      if (!hit_cage->uses_source_points) {
        if (candidate.geometry->next_id == std::numeric_limits<int64_t>::max()) {
          return false;
        }
        point.curve_id = candidate.geometry->next_id++;
        hit_cage->curve->id = point.curve_id;
        BLI_addtail(&candidate.geometry->curves, hit_cage->curve.release());
        for (auto &edge : candidate.geometry->edges) {
          if (hit_cage->edges.contains(edge.id)) {
            edge.curve_id = point.curve_id;
            edge.tolerance = std::max(edge.tolerance, 2 * hit_cage->geometry_error_bound);
          }
        }
      }
      SelectionState selection;
      selection.mode = mode;
      if (params.sel_op != SEL_OP_SET) {
        /* Restricted display cages have new coefficient indices. Retain only selected
         * controls that still correspond to a displayed, complete source support. */
        auto cages = curve_control_cages(target.source.geometry(), 1e-9, &error);
        if (!cages) {
          BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
          return false;
        }
        for (const auto &ref : candidate.selection.control_points) {
          for (const auto &cage : *cages) {
            if (cage.uses_source_points && cage.source_curve_id == ref.curve_id) {
              selection.control_points.append(ref);
              break;
            }
          }
        }
      }
      if (params.sel_op == SEL_OP_SUB || (params.sel_op == SEL_OP_XOR && selected)) {
        selection.control_points.remove_if([&](const auto &ref) { return ref == point; });
      }
      else if (!selection.control_points.contains(point)) {
        selection.control_points.append(point);
      }
      if (!selection.control_points.is_empty()) {
        selection.active_control_point = selection.control_points.last();
      }
      candidate.selection = std::move(selection);
    }
    changed |= edit_commit(*vc.bmain,
                           *id_cast<Curve *>(target.object->data),
                           std::move(candidate),
                           target.source,
                           &error);
    if (!error.empty()) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
  }
  ed::object::base_activate(C, BKE_view_layer_base_find(vc.view_layer, hit_object));
  return changed;
}

bool select_pick(bContext *C,
                 const int mval[2],
                 const int distance,
                 const SelectPick_Params &params)
{
  using namespace bke::nurbs;
  ViewContext vc = ED_view3d_viewcontext_init(C, CTX_data_ensure_evaluated_depsgraph(C));
  const SelectionDepth depth(vc);
  if (const auto control_hit = select_control_point_pick(C, vc, depth, mval, distance, params)) {
    return *control_hit;
  }
  Vector<SelectionTarget> targets;
  Object *hit_object = nullptr;
  ElementRef hit{ElementDomain::Vertex, 0};
  std::string error;
  if (!find_component(vc, depth, mval, distance, targets, hit_object, hit, error)) {
    BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
    return false;
  }
  if (hit_object == nullptr && !(params.sel_op == SEL_OP_SET && params.deselect_all)) {
    return false;
  }
  if (hit_object != nullptr && params.sel_op == SEL_OP_SET && params.select_passthrough) {
    for (const SelectionTarget &target : targets) {
      if (target.object == hit_object && selection_contains(target.source.selection(), hit)) {
        return false;
      }
    }
  }
  bool changed = false;
  for (const SelectionTarget &target : targets) {
    const bool is_hit = target.object == hit_object;
    if (params.sel_op != SEL_OP_SET && !is_hit) {
      continue;
    }
    changed |= select_components(*vc.bmain,
                                 *id_cast<Curve *>(target.object->data),
                                 target.source,
                                 is_hit ? Span<ElementRef>(&hit, 1) : Span<ElementRef>(),
                                 selection_action(params.sel_op),
                                 is_hit ? std::optional(hit) : std::nullopt,
                                 &error);
    if (!error.empty()) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
  }
  if (hit_object != nullptr) {
    ed::object::base_activate(C, BKE_view_layer_base_find(vc.view_layer, hit_object));
  }
  return changed;
}

static bool select_control_points_matching(Main &bmain,
                                           Curve &curve,
                                           const bke::nurbs::SelectionAction action,
                                           FunctionRef<bool(const double3 &)> inside,
                                           std::string *r_error)
{
  using namespace bke::nurbs;
  const auto expected = curve.editnurb->nurbs_edit->read_snapshot();
  auto cages = curve_control_cages(expected.geometry(), 1e-9, r_error);
  if (!cages) {
    return false;
  }
  auto candidate = expected.copy_for_edit();
  SelectionState selected;
  selected.mode = expected.selection().mode;
  for (auto &cage : *cages) {
    Vector<int> hits;
    for (int i = 0; i < cage.curve->points_num; i++) {
      const bool hit = inside(double3(cage.curve->points[i].position));
      const bool was_selected = cage.uses_source_points &&
                                expected.selection().control_points.contains(
                                    {cage.source_curve_id, i});
      const bool keep = action == SelectionAction::Set       ? hit :
                        action == SelectionAction::Add       ? hit || was_selected :
                        action == SelectionAction::Subtract  ? was_selected && !hit :
                        action == SelectionAction::Intersect ? was_selected && hit :
                                                               was_selected != hit;
      if (keep) {
        hits.append(i);
      }
    }
    if (hits.is_empty()) {
      continue;
    }
    int64_t support_id = cage.source_curve_id;
    for (const auto &support : expected.geometry().curves) {
      if (support.id == support_id && !cage.uses_source_points) {
        if (candidate.geometry->next_id == std::numeric_limits<int64_t>::max()) {
          if (r_error) {
            *r_error = "NURBS control selection exhausted source identities";
          }
          return false;
        }
        support_id = candidate.geometry->next_id++;
        cage.curve->id = support_id;
        BLI_addtail(&candidate.geometry->curves, cage.curve.release());
        for (auto &edge : candidate.geometry->edges) {
          if (cage.edges.contains(edge.id)) {
            edge.curve_id = support_id;
            edge.tolerance = std::max(edge.tolerance, 2 * cage.geometry_error_bound);
          }
        }
        break;
      }
    }
    for (const int i : hits) {
      selected.control_points.append({support_id, i});
    }
  }
  if (r_error && !r_error->empty()) {
    return false;
  }
  if (!selected.control_points.is_empty()) {
    const auto active = expected.selection().active_control_point;
    selected.active_control_point = active && selected.control_points.contains(*active) ?
                                        active :
                                        std::optional(selected.control_points.last());
  }
  if (selected.control_points.as_span() == expected.selection().control_points.as_span() &&
      selected.active_control_point == expected.selection().active_control_point &&
      expected.selection().vertices.is_empty() && expected.selection().edges.is_empty() &&
      expected.selection().faces.is_empty())
  {
    return false;
  }
  candidate.selection = std::move(selected);
  return edit_commit(bmain, curve, std::move(candidate), expected, r_error);
}

bool select_control_points_from_components(Main &bmain, Curve &curve, std::string *r_error)
{
  using namespace bke::nurbs;
  if (!curve.editnurb || !curve.editnurb->nurbs_edit) {
    return true;
  }
  const auto expected = curve.editnurb->nurbs_edit->read_snapshot();
  const auto &selection = expected.selection();
  auto candidate = expected.copy_for_edit();
  candidate.geometry = compact_circle_extrusion_controls(expected.geometry(), 1e-9, r_error);
  if (!candidate.geometry) {
    return false;
  }
  if (selection.vertices.is_empty() && selection.edges.is_empty() && selection.faces.is_empty()) {
    /* Existing files may already have selected, cropped extrusion controls. Keep
     * endpoint selection and transfer redundant interior handles to the compact handle. */
    const auto old_index = TopologyIndex::build(expected.geometry(), r_error);
    if (!old_index) {
      return false;
    }
    Map<int64_t, int> counts;
    for (const auto &support : expected.geometry().curves) {
      counts.add_new(support.id, support.points_num);
    }
    candidate.selection.control_points.clear();
    candidate.selection.active_control_point.reset();
    for (const auto &point : selection.control_points) {
      bool replaced = false;
      for (const auto &edge : candidate.geometry->edges) {
        const auto &before = *old_index->edge(edge.id);
        if (before.curve_id != point.curve_id || before.curve_id == edge.curve_id) {
          continue;
        }
        replaced = true;
        const CurveControlPointRef mapped{
            edge.curve_id, point.point_index == 0 ? 0 :
                           point.point_index == counts.lookup(point.curve_id) - 1 ? 2 : 1};
        if (!candidate.selection.control_points.contains(mapped)) {
          candidate.selection.control_points.append(mapped);
        }
        if (selection.active_control_point == point) {
          candidate.selection.active_control_point = mapped;
        }
      }
      if (!replaced) {
        candidate.selection.control_points.append(point);
        if (selection.active_control_point == point) {
          candidate.selection.active_control_point = point;
        }
      }
    }
    return edit_commit(bmain, curve, std::move(candidate), expected, r_error);
  }
  const auto index = TopologyIndex::build(*candidate.geometry, r_error);
  auto cages = curve_control_cages(*candidate.geometry, 1e-9, r_error);
  if (!index || !cages) {
    return false;
  }
  candidate.selection.control_points.clear();
  candidate.selection.active_control_point.reset();
  for (auto &cage : *cages) {
    const auto &edge = *index->edge(cage.edges[0]);
    bool whole_edge = selection.edges.contains(edge.id);
    for (const auto &use : index->uses_for_edge(edge.id)) {
      whole_edge |= selection.faces.contains(use.face_id);
    }
    Vector<int> points;
    for (int i = 0; i < cage.curve->points_num; i++) {
      if (whole_edge || (i == 0 && selection.vertices.contains(edge.vertex_ids[0])) ||
          (i == cage.curve->points_num - 1 && selection.vertices.contains(edge.vertex_ids[1])))
      {
        points.append(i);
      }
    }
    if (points.is_empty()) {
      continue;
    }
    int64_t support_id = cage.source_curve_id;
    if (!cage.uses_source_points) {
      if (candidate.geometry->next_id == std::numeric_limits<int64_t>::max()) {
        if (r_error) {
          *r_error = "NURBS control selection exhausted source identities";
        }
        return false;
      }
      support_id = candidate.geometry->next_id++;
      cage.curve->id = support_id;
      BLI_addtail(&candidate.geometry->curves, cage.curve.release());
      for (auto &part : candidate.geometry->edges) {
        if (cage.edges.contains(part.id)) {
          part.curve_id = support_id;
          part.tolerance = std::max(part.tolerance, 2 * cage.geometry_error_bound);
        }
      }
    }
    for (const int i : points) {
      const CurveControlPointRef point{support_id, i};
      if (!candidate.selection.control_points.contains(point)) {
        candidate.selection.control_points.append(point);
      }
      if (selection.active &&
          ((selection.active->domain == ElementDomain::Vertex &&
            ((i == 0 && selection.active->id == edge.vertex_ids[0]) ||
             (i == points.last() && selection.active->id == edge.vertex_ids[1]))) ||
           (selection.active->domain == ElementDomain::Edge && selection.active->id == edge.id &&
            i == points[points.size() / 2])))
      {
        candidate.selection.active_control_point = point;
      }
    }
  }
  if (!candidate.selection.active_control_point && !candidate.selection.control_points.is_empty())
  {
    candidate.selection.active_control_point = candidate.selection.control_points.last();
  }
  return edit_commit(bmain, curve, std::move(candidate), expected, r_error);
}

bool select_all_control_points(Main &bmain,
                               Curve &curve,
                               const bke::nurbs::SelectionAction action,
                               std::string *r_error)
{
  return select_control_points_matching(
      bmain, curve, action, [](const double3 &) { return true; }, r_error);
}

bool select_control_points_region(const ViewContext &vc,
                                  const eSelectOp operation,
                                  FunctionRef<bool(const float2 &)> inside)
{
  SelectionDepth depth(vc);
  if (depth.required && !depth.depths) {
    WM_global_report(RPT_ERROR, "NURBS control selection could not acquire viewport depth");
    return false;
  }
  ED_view3d_init_mats_rv3d(vc.obedit, vc.rv3d);
  ED_view3d_clipping_local(vc.rv3d, vc.obedit->object_to_world().ptr());
  std::string error;
  const bool changed = select_control_points_matching(
      *vc.bmain,
      *id_cast<Curve *>(vc.obedit->data),
      selection_action(operation),
      [&](const double3 &position) {
        const auto point = project_position(vc, position, error);
        return point && depth.visible(*point) && inside(float2(point->x, point->y));
      },
      &error);
  if (!error.empty()) {
    WM_global_report(RPT_ERROR, error.c_str());
  }
  return changed;
}

bool select_box(const ViewContext &vc, const rcti &rect, const eSelectOp operation)
{
  using namespace bke::nurbs;
  Curve &curve = *id_cast<Curve *>(vc.obedit->data);
  if (curve.flag & CU_SHOW_NURBS_CONTROL_POINTS) {
    return select_control_points_region(vc, operation, [&](const float2 &point) {
      return point.x >= rect.xmin && point.x <= rect.xmax && point.y >= rect.ymin &&
             point.y <= rect.ymax;
    });
  }
  const SelectionTarget target{vc.obedit, curve.editnurb->nurbs_edit->read_snapshot()};
  const auto &geometry = target.source.geometry();
  const auto mode = target.source.selection().mode;
  std::string error;
  const auto index = TopologyIndex::build(geometry, &error);
  if (!index) {
    WM_global_report(RPT_ERROR, error.c_str());
    return false;
  }
  const auto faces = face_patch_groups(geometry, *index);
  const auto edges = mode == SelectionMode::Face ? EdgePatchGroups{} :
                                                   edge_patch_groups(geometry, *index, faces);
  SelectionDepth depth(vc);
  if (depth.required && depth.depths == nullptr) {
    WM_global_report(RPT_ERROR,
                     "NURBS component selection could not acquire viewport scene depth");
    return false;
  }
  ED_view3d_init_mats_rv3d(vc.obedit, vc.rv3d);
  ED_view3d_clipping_local(vc.rv3d, vc.obedit->object_to_world().ptr());
  Vector<ElementRef> hits;
  const rctf box{float(rect.xmin), float(rect.xmax), float(rect.ymin), float(rect.ymax)};
  auto inside = [&](const float3 &point) { return BLI_rctf_isect_pt(&box, point.x, point.y); };
  if (flag_is_set(mode, SelectionMode::Vertex)) {
    for (const NurbsTopologyVertex &vertex : geometry.vertices) {
      if (edges.hidden_vertex(vertex.id)) {
        continue;
      }
      if (const auto point = project_position(vc, double3(vertex.position), error)) {
        if (inside(*point) && depth.visible(*point)) {
          hits.append({ElementDomain::Vertex, vertex.id});
        }
      }
    }
  }
  if (flag_is_set(mode, SelectionMode::Edge) || flag_is_set(mode, SelectionMode::Face)) {
    const auto evaluated = selection_evaluation(vc, target, error);
    if (!evaluated) {
      WM_global_report(RPT_ERROR, error.c_str());
      return false;
    }
    const auto &preview = *evaluated->result->preview;
    if (flag_is_set(mode, SelectionMode::Edge)) {
      Set<int64_t> intersecting, not_fully_inside;
      project_edge_segments(
          vc,
          preview,
          [&](int64_t segment, const float3 a, const float3 b) {
            if (faces.seams.contains(segment)) {
              return;
            }
            const int64_t id = edges.edge_id(segment);
            if (!inside(a) || !inside(b)) {
              not_fully_inside.add(id);
            }
            if (!BLI_rctf_isect_segment(&box, a, b)) {
              return;
            }
            // Sample the clipped screen segment at pixel spacing for visibility. No source
            // fitting.
            float low = 0, high = 1;
            for (int axis = 0; axis < 2; axis++) {
              const float delta = b[axis] - a[axis];
              const float minimum = axis == 0 ? box.xmin : box.ymin;
              const float maximum = axis == 0 ? box.xmax : box.ymax;
              if (delta != 0) {
                const float first = (minimum - a[axis]) / delta;
                const float last = (maximum - a[axis]) / delta;
                low = std::max(low, std::min(first, last));
                high = std::min(high, std::max(first, last));
              }
            }
            if (low > high) {
              return;
            }
            const float3 start = a + low * (b - a), end = a + high * (b - a);
            const int steps = std::max(
                1, int(std::ceil(std::max(std::abs(end.x - start.x), std::abs(end.y - start.y)))));
            for (int i = 0; i <= steps; i++) {
              if (depth.visible(start + (float(i) / steps) * (end - start))) {
                intersecting.add(id);
                break;
              }
            }
          },
          error);
      bool fully_inside = false;
      for (const int64_t id : intersecting) {
        fully_inside |= !not_fully_inside.contains(id);
      }
      for (const auto &edge : preview.boundary.edges) {
        if (intersecting.contains(edge.edge_id) &&
            (!fully_inside || !not_fully_inside.contains(edge.edge_id)))
        {
          hits.append({ElementDomain::Edge, edge.edge_id});
        }
      }
    }
    if (flag_is_set(mode, SelectionMode::Face)) {
      if (depth.depths == nullptr) {
        const auto centers = face_display_centers(geometry, preview, faces);
        for (const NurbsTopologyFace &face : geometry.faces) {
          if (const auto *center = centers.lookup_ptr(face.id)) {
            if (const auto point = project_position(vc, *center, error)) {
              if (inside(*point)) {
                hits.append({ElementDomain::Face, face.id});
              }
            }
          }
        }
      }
      else {
        Set<int64_t> visible_faces;
        int probes = 0;
        project_face_triangles(
            vc,
            preview,
            [&](int64_t id, const float3 a, const float3 b, const float3 c) {
              if (visible_faces.contains(id) || !error.empty()) {
                return;
              }
              const int xmin = std::max(rect.xmin, int(std::floor(std::min({a.x, b.x, c.x}))));
              const int xmax = std::min(rect.xmax, int(std::ceil(std::max({a.x, b.x, c.x}))));
              const int ymin = std::max(rect.ymin, int(std::floor(std::min({a.y, b.y, c.y}))));
              const int ymax = std::min(rect.ymax, int(std::ceil(std::max({a.y, b.y, c.y}))));
              for (int y = ymin; y <= ymax; y++) {
                for (int x = xmin; x <= xmax; x++) {
                  if (++probes > (1 << 22)) {
                    error = "NURBS face box selection exceeded its viewport probe budget";
                    return;
                  }
                  float value;
                  if (triangle_depth(float2(x + 0.5f, y + 0.5f), a, b, c, value) &&
                      depth.visible(float3(x + 0.5f, y + 0.5f, value)))
                  {
                    visible_faces.add(id);
                    return;
                  }
                }
              }
            },
            error);
        for (const NurbsTopologyFace &face : target.source.geometry().faces) {
          if (visible_faces.contains(face.id)) {
            hits.append({ElementDomain::Face, face.id});
          }
        }
      }
    }
  }
  if (!error.empty()) {
    WM_global_report(RPT_ERROR, error.c_str());
    return false;
  }
  const bool changed = select_components(
      *vc.bmain, curve, target.source, hits, selection_action(operation), std::nullopt, &error);
  if (!error.empty()) {
    WM_global_report(RPT_ERROR, error.c_str());
  }
  return changed;
}

bool select_mode(bContext *C,
                 const bke::nurbs::SelectionMode mode,
                 const bool extend,
                 bool *r_changed)
{
  using namespace bke::nurbs;
  if (r_changed != nullptr) {
    *r_changed = false;
  }
  const Curve &active = *id_cast<Curve *>(CTX_data_edit_object(C)->data);
  const auto current = active.editnurb->nurbs_edit ?
                           active.editnurb->nurbs_edit->selection().mode :
                           SelectionMode::Vertex;
  const SelectionMode requested = extend ? SelectionMode(int(current) ^ int(mode)) : mode;
  if (int(requested) == 0) {
    return true;
  }
  Main &bmain = *CTX_data_main(C);
  const auto objects = BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
      bmain, CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C));
  Vector<std::optional<ReadSnapshot>> expected;
  Vector<std::optional<SelectionState>> candidates;
  Vector<std::optional<PreparedCurveSource>> promotions;
  std::string error;
  // Preflight every owner, including source-kind transitions, before any mutation.
  for (Object *object : objects) {
    Curve &curve = *id_cast<Curve *>(object->data);
    expected.append(std::nullopt);
    candidates.append(std::nullopt);
    promotions.append(std::nullopt);
    if (curve.editnurb->nurbs_edit == nullptr) {
      // Shared Curve data affects every object user, not just the active edit owner.
      for (const Object &user : bmain.objects) {
        if (user.data == &curve.id && !user.modifiers.is_empty()) {
          BKE_report(CTX_wm_reports(C),
                     RPT_ERROR,
                     "NURBS component modes cannot yet preserve modifiers on this source");
          return false;
        }
      }
      promotions.last() = curve_edit_prepare_tagged(
          curve, requested, &error, /*allow_regular_surfaces=*/true);
      if (!promotions.last()) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      continue;
    }
    if (!curve_validate_source(curve, &error)) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    expected.last() = curve.editnurb->nurbs_edit->read_snapshot();
    const auto selected = selection_change_mode(
        expected.last()->geometry(), expected.last()->selection(), requested, &error);
    if (!selected) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    candidates.last() = *selected;
  }
  bool changed = false;
  for (const int i : objects.index_range()) {
    Curve &curve = *id_cast<Curve *>(objects[i]->data);
    if (promotions[i]) {
      if (!curve_edit_commit_tagged(curve, std::move(*promotions[i]), &error)) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      curve.editnurb->needs_flush_to_id = true;
      bmain.is_memfile_undo_flush_needed = true;
      DEG_id_tag_update_ex(
          &bmain, &curve.id, ID_RECALC_GEOMETRY | ID_RECALC_SELECT | ID_RECALC_SYNC_TO_EVAL);
      WM_event_add_notifier(C, NC_GEOM | ND_DATA, &curve.id);
      changed = true;
    }
    else if (expected[i]->selection().mode != requested) {
      if (!commit_selection(bmain, curve, std::move(*candidates[i]), *expected[i], &error)) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      changed = true;
    }
  }
  if (r_changed != nullptr) {
    *r_changed = changed;
  }
  return true;
}

static Vector<bke::nurbs::ElementRef> linked_hits(const bke::nurbs::LinkedComponents &linked,
                                                  const bke::nurbs::SelectionMode mode)
{
  using namespace bke::nurbs;
  Vector<ElementRef> result;
  if (flag_is_set(mode, SelectionMode::Vertex)) {
    for (const int64_t id : linked.vertices) {
      result.append({ElementDomain::Vertex, id});
    }
  }
  if (flag_is_set(mode, SelectionMode::Edge)) {
    for (const int64_t id : linked.edges) {
      result.append({ElementDomain::Edge, id});
    }
  }
  if (flag_is_set(mode, SelectionMode::Face)) {
    for (const int64_t id : linked.faces) {
      result.append({ElementDomain::Face, id});
    }
  }
  return result;
}

static std::optional<bke::nurbs::LinkedComponents> linked_from_selection(
    const bke::nurbs::ReadSnapshot &expected, std::string *r_error)
{
  const auto &selection = expected.selection();
  const Vector<int64_t> vertices(selection.vertices.begin(), selection.vertices.end());
  const Vector<int64_t> edges(selection.edges.begin(), selection.edges.end());
  const Vector<int64_t> faces(selection.faces.begin(), selection.faces.end());
  return bke::nurbs::find_linked_components(expected.geometry(),
                                            {vertices, edges, faces},
                                            bke::nurbs::LinkedConnectivity::RequireAgreement,
                                            r_error);
}

bool select_linked(Main &bmain, Curve &curve, std::string *r_error)
{
  if (curve.editnurb == nullptr || curve.editnurb->nurbs_edit == nullptr) {
    if (r_error != nullptr) {
      *r_error = "Curve has no native NURBS edit source";
    }
    return false;
  }
  const auto expected = curve.editnurb->nurbs_edit->read_snapshot();
  const auto linked = linked_from_selection(expected, r_error);
  return linked && select_components(bmain,
                                     curve,
                                     expected,
                                     linked_hits(*linked, expected.selection().mode),
                                     bke::nurbs::SelectionAction::Add,
                                     std::nullopt,
                                     r_error);
}

bool select_linked(bContext *C)
{
  Main &bmain = *CTX_data_main(C);
  Vector<SelectionTarget> targets;
  Vector<bke::nurbs::LinkedComponents> components;
  std::string error;
  // Resolve every owner's request before making any selection changes. A rejected connectivity
  // policy in one owner must not leave another owner changed without a finished undo operation.
  for (Object *object : BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
           bmain, CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C)))
  {
    Curve &curve = *id_cast<Curve *>(object->data);
    if (curve.editnurb->nurbs_edit == nullptr) {
      BKE_report(
          CTX_wm_reports(C), RPT_ERROR, "Mixed native and legacy NURBS selection is unsupported");
      return false;
    }
    if (!bke::nurbs::curve_validate_source(curve, &error)) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    targets.append({object, curve.editnurb->nurbs_edit->read_snapshot()});
    auto linked = linked_from_selection(targets.last().source, &error);
    if (!linked) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    components.append(std::move(*linked));
  }
  bool changed = false;
  for (const int i : targets.index_range()) {
    changed |= select_components(bmain,
                                 *id_cast<Curve *>(targets[i].object->data),
                                 targets[i].source,
                                 linked_hits(components[i], targets[i].source.selection().mode),
                                 bke::nurbs::SelectionAction::Add,
                                 std::nullopt,
                                 &error);
    if (!error.empty()) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
  }
  return changed;
}

enum class ComponentEdit { Duplicate, Split, Extrude, Delete, Fill };

/** Resolve a complete kernel candidate before any owner mutation or notification. */
static std::optional<bke::nurbs::EditSnapshot> component_edit_candidate(
    const bke::nurbs::ReadSnapshot &expected,
    const ComponentEdit operation,
    const bke::nurbs::DeleteMode delete_mode,
    double &r_endpoint_deviation,
    std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  r_endpoint_deviation = 0;
  const auto &selection = expected.selection();
  if (selection.vertices.is_empty() && selection.edges.is_empty() && selection.faces.is_empty()) {
    return std::nullopt;
  }
  const auto normalized = bke::nurbs::selection_flush(
      expected.geometry(), selection, selection.mode, r_error);
  if (!normalized) {
    return std::nullopt;
  }
  if (normalized->vertices != selection.vertices || normalized->edges != selection.edges ||
      normalized->faces != selection.faces)
  {
    if (r_error != nullptr) {
      *r_error = "Native NURBS component editing requires a normalized component-mode selection";
    }
    return std::nullopt;
  }
  const Vector<int64_t> vertices(selection.vertices.begin(), selection.vertices.end());
  const Vector<int64_t> edges(selection.edges.begin(), selection.edges.end());
  const Vector<int64_t> faces(selection.faces.begin(), selection.faces.end());
  const bke::nurbs::ComponentSelection components{vertices, edges, faces};
  bke::nurbs::OwnedGeometry geometry;
  Map<int64_t, int64_t> id_map;
  if (operation == ComponentEdit::Delete) {
    auto deleted = bke::nurbs::delete_components(
        expected.geometry(), components, delete_mode, r_error);
    if (!deleted || (deleted->removed.vertices.is_empty() && deleted->removed.edges.is_empty() &&
                     deleted->removed.faces.is_empty()))
    {
      return std::nullopt;
    }
    Set<int64_t> removed = std::move(deleted->removed.vertices);
    for (const int64_t id : deleted->removed.edges) {
      removed.add(id);
    }
    for (const int64_t id : deleted->removed.faces) {
      removed.add(id);
    }
    auto selected = bke::nurbs::selection_flush(
        *deleted->geometry,
        bke::nurbs::selection_remove_ids(selection, removed),
        selection.mode,
        r_error);
    if (!selected) {
      return std::nullopt;
    }
    return bke::nurbs::EditSnapshot{std::move(deleted->geometry), std::move(*selected)};
  }
  if (operation == ComponentEdit::Fill) {
    auto filled = bke::nurbs::fill_components(expected.geometry(), components, r_error);
    if (!filled || (filled->created_edges.is_empty() && filled->created_faces.is_empty())) {
      return std::nullopt;
    }
    Set<int64_t> removed = std::move(filled->removed.vertices);
    for (const int64_t id : filled->removed.edges) {
      removed.add(id);
    }
    for (const int64_t id : filled->removed.faces) {
      removed.add(id);
    }
    auto selected = bke::nurbs::selection_remove_ids(selection, removed);
    const auto created = bke::nurbs::component_closure(
        *filled->geometry, {{}, filled->created_edges, filled->created_faces}, r_error);
    if (!created) {
      return std::nullopt;
    }
    for (const int64_t id : created->vertices) {
      selected.vertices.add(id);
    }
    for (const int64_t id : created->edges) {
      selected.edges.add(id);
    }
    for (const int64_t id : created->faces) {
      selected.faces.add(id);
    }
    if (selection.mode == bke::nurbs::SelectionMode::Face && !filled->created_faces.is_empty()) {
      selected.active = bke::nurbs::ElementRef{bke::nurbs::ElementDomain::Face,
                                               filled->created_faces.last()};
      selected.history.append(*selected.active);
    }
    else if (selection.mode == bke::nurbs::SelectionMode::Edge &&
             !filled->created_edges.is_empty())
    {
      selected.active = bke::nurbs::ElementRef{bke::nurbs::ElementDomain::Edge,
                                               filled->created_edges.last()};
      selected.history.append(*selected.active);
    }
    auto normalized_fill = bke::nurbs::selection_flush(
        *filled->geometry, selected, selection.mode, r_error);
    if (!normalized_fill) {
      return std::nullopt;
    }
    return bke::nurbs::EditSnapshot{std::move(filled->geometry), std::move(*normalized_fill)};
  }
  if (ELEM(operation, ComponentEdit::Duplicate, ComponentEdit::Split)) {
    auto copy = operation == ComponentEdit::Split ?
                    bke::nurbs::split_components(expected.geometry(), components, r_error) :
                    bke::nurbs::duplicate_components(expected.geometry(), components, r_error);
    if (!copy) {
      return std::nullopt;
    }
    geometry = std::move(copy->geometry);
    id_map = std::move(copy->source_to_copy);
  }
  else {
    auto swept = bke::nurbs::extrude_components(
        expected.geometry(), components, {0, 0, 0}, 0, r_error);
    if (!swept) {
      return std::nullopt;
    }
    r_endpoint_deviation = swept->max_source_endpoint_deviation;
    geometry = std::move(swept->geometry);
    id_map = std::move(swept->source_to_cap);
  }
  auto selected =
      ELEM(operation, ComponentEdit::Duplicate, ComponentEdit::Split) ?
          bke::nurbs::selection_remap_closure(
              expected.geometry(), *geometry, selection, id_map, selection.mode, r_error) :
          bke::nurbs::selection_remap(
              expected.geometry(), *geometry, selection, id_map, selection.mode, r_error);
  if (!selected) {
    return std::nullopt;
  }
  return bke::nurbs::EditSnapshot{std::move(geometry), std::move(*selected)};
}

static bool component_edit(Main &bmain,
                           Curve &curve,
                           const ComponentEdit operation,
                           const bke::nurbs::DeleteMode mode,
                           std::string *r_error,
                           double *r_endpoint_deviation = nullptr)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  if (r_endpoint_deviation != nullptr) {
    *r_endpoint_deviation = 0;
  }
  if (!bke::nurbs::curve_validate_source(curve, r_error)) {
    return false;
  }
  if (curve.editnurb == nullptr || curve.editnurb->nurbs_edit == nullptr) {
    if (r_error != nullptr) {
      *r_error = "Curve has no native NURBS edit source";
    }
    return false;
  }
  const auto expected = curve.editnurb->nurbs_edit->read_snapshot();
  double deviation;
  auto candidate = component_edit_candidate(expected, operation, mode, deviation, r_error);
  if (!candidate || !edit_commit(bmain, curve, std::move(*candidate), expected, r_error)) {
    return false;
  }
  if (r_endpoint_deviation != nullptr) {
    *r_endpoint_deviation = deviation;
  }
  return true;
}

bool duplicate(Main &bmain, Curve &curve, std::string *r_error)
{
  return component_edit(
      bmain, curve, ComponentEdit::Duplicate, bke::nurbs::DeleteMode::Vertices, r_error);
}

bool split(Main &bmain, Curve &curve, std::string *r_error)
{
  return component_edit(
      bmain, curve, ComponentEdit::Split, bke::nurbs::DeleteMode::Vertices, r_error);
}

bool fill(Main &bmain, Curve &curve, std::string *r_error)
{
  return component_edit(
      bmain, curve, ComponentEdit::Fill, bke::nurbs::DeleteMode::Vertices, r_error);
}

bool extrude(Main &bmain, Curve &curve, std::string *r_error, double *r_source_endpoint_deviation)
{
  return component_edit(bmain,
                        curve,
                        ComponentEdit::Extrude,
                        bke::nurbs::DeleteMode::Vertices,
                        r_error,
                        r_source_endpoint_deviation);
}

bool delete_components(Main &bmain,
                       Curve &curve,
                       const bke::nurbs::DeleteMode mode,
                       std::string *r_error)
{
  return component_edit(bmain, curve, ComponentEdit::Delete, mode, r_error);
}

static bool component_edit(bContext *C,
                           const ComponentEdit operation,
                           const bke::nurbs::DeleteMode mode)
{
  Main &bmain = *CTX_data_main(C);
  const Vector<Object *> objects = BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
      bmain, CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C));
  if (ELEM(operation, ComponentEdit::Duplicate, ComponentEdit::Extrude) && objects.size() != 1) {
    BKE_report(
        CTX_wm_reports(C),
        RPT_ERROR,
        "Native NURBS duplication, extrusion and movement currently require a single edit object");
    return false;
  }
  Vector<SelectionTarget> targets;
  Vector<std::optional<bke::nurbs::EditSnapshot>> candidates;
  Vector<std::optional<bke::nurbs::PreparedCurveSource>> promotions;
  double max_endpoint_deviation = 0;
  std::string error;
  // Resolve every owner before changing any of them, including mixed native/legacy rejection.
  for (Object *object : objects) {
    promotions.append(std::nullopt);
    auto target = component_edit_target(
        bmain,
        *object,
        ELEM(operation, ComponentEdit::Split, ComponentEdit::Extrude),
        promotions.last(),
        error);
    if (!target) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    targets.append(std::move(*target));
    double deviation;
    candidates.append(
        component_edit_candidate(targets.last().source, operation, mode, deviation, &error));
    if (!error.empty()) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    if (promotions.last()) {
      if (!candidates.last()) {
        promotions.last().reset();
      }
      else {
        // Finish the edit on the temporary source before replacing any live owner.
        if (!promotions.last()->edit->commit(
                std::move(*candidates.last()), targets.last().source, &error))
        {
          BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
          return false;
        }
        candidates.last().reset();
      }
    }
    max_endpoint_deviation = std::max(max_endpoint_deviation, deviation);
  }
  bool changed = false;
  for (const int i : targets.index_range()) {
    if (promotions[i]) {
      Curve &curve = *id_cast<Curve *>(targets[i].object->data);
      if (!bke::nurbs::curve_edit_commit_tagged(curve, std::move(*promotions[i]), &error)) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      edit_notify(bmain, curve);
      changed = true;
      continue;
    }
    if (!candidates[i]) {
      continue;
    }
    if (!edit_commit(bmain,
                     *id_cast<Curve *>(targets[i].object->data),
                     std::move(*candidates[i]),
                     targets[i].source,
                     &error))
    {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    changed = true;
  }
  if (changed && max_endpoint_deviation != 0) {
    BKE_reportf(CTX_wm_reports(C),
                RPT_INFO,
                "NURBS source endpoint deviation %.17g is within its declared source tolerance",
                max_endpoint_deviation);
  }
  return changed;
}

bool duplicate(bContext *C)
{
  return component_edit(C, ComponentEdit::Duplicate, bke::nurbs::DeleteMode::Vertices);
}

bool split(bContext *C)
{
  return component_edit(C, ComponentEdit::Split, bke::nurbs::DeleteMode::Vertices);
}

bool separate(bContext *C)
{
  Main &bmain = *CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  const Vector<Base *> bases = BKE_view_layer_array_from_bases_in_edit_mode_unique_data(
      bmain, scene, view_layer, CTX_wm_view3d(C));
  struct SeparateTarget {
    Base *base;
    bke::nurbs::ReadSnapshot expected;
    std::optional<bke::nurbs::PreparedCurveSource> promotion;
    bke::nurbs::EditSnapshot remainder;
    bke::nurbs::OwnedGeometry extracted;
  };
  Vector<SeparateTarget> targets;
  std::string error;
  for (Base *base : bases) {
    std::optional<bke::nurbs::PreparedCurveSource> promotion;
    auto target = component_edit_target(bmain, *base->object, true, promotion, error);
    if (!target) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    auto extraction = bke::nurbs::extract_edit_selection(target->source, &error);
    if (!extraction) {
      if (!error.empty()) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      continue;
    }
    auto persistent = bke::nurbs::geometry_from_edit_snapshot(extraction->extracted, &error);
    if (!persistent) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    if (promotion &&
        !promotion->edit->commit(std::move(extraction->remainder), target->source, &error))
    {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    targets.append({base,
                    std::move(target->source),
                    std::move(promotion),
                    std::move(extraction->remainder),
                    std::move(persistent)});
  }
  if (targets.is_empty()) {
    BKE_report(CTX_wm_reports(C), RPT_ERROR, "Nothing selected");
    return false;
  }

  /* Use Blender's object/data duplication path, as mesh Separate does, retaining collections,
   * transforms, parenting and material slots. Always make the separated source independent.
   * All geometry/selection validation has completed before allocating scene IDs.
   */
  Vector<Base *> new_bases;
  const eDupli_ID_Flags dupflag = eDupli_ID_Flags(USER_DUP_CURVE | USER_DUP_SURF |
                                                  (U.dupflag & USER_DUP_ACT));
  for (SeparateTarget &target : targets) {
    Base *new_base = ed::object::add_duplicate(&bmain, scene, view_layer, target.base, dupflag);
    if (new_base == nullptr) {
      for (Base *created : new_bases) {
        ID *data = created->object->data;
        BKE_id_delete(&bmain, created->object);
        BKE_id_delete(&bmain, data);
      }
      DEG_relations_tag_update(&bmain);
      BKE_report(CTX_wm_reports(C), RPT_ERROR, "Unable to create separated NURBS object");
      return false;
    }
    Curve &new_curve = *id_cast<Curve *>(new_base->object->data);
    BLI_assert(new_curve.editnurb == nullptr);
    BKE_nurbList_free(&new_curve.nurb);
    bke::nurbs::geometry_free(new_curve.nurbs_geometry);
    new_curve.nurbs_geometry = target.extracted.release();
    new_curve.actnu = new_curve.actvert = CU_ACT_NONE;
    new_bases.append(new_base);
  }
  for (const int i : targets.index_range()) {
    SeparateTarget &target = targets[i];
    Curve &curve = *id_cast<Curve *>(target.base->object->data);
    if (target.promotion) {
      if (!bke::nurbs::curve_edit_commit_tagged(curve, std::move(*target.promotion), &error)) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      edit_notify(bmain, curve);
    }
    else if (!edit_commit(bmain, curve, std::move(target.remainder), target.expected, &error)) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    Base *new_base = new_bases[i];
    ed::object::base_select(new_base, ed::object::BA_SELECT);
    DEG_id_tag_update(new_base->object->data, ID_RECALC_GEOMETRY);
    DEG_id_tag_update(&new_base->object->id, ID_RECALC_GEOMETRY | ID_RECALC_TRANSFORM);
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, new_base->object);
  }
  DEG_relations_tag_update(&bmain);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_SELECT, scene);
  ED_outliner_select_sync_from_object_tag(C);
  return true;
}

bool fill(bContext *C)
{
  return component_edit(C, ComponentEdit::Fill, bke::nurbs::DeleteMode::Vertices);
}

bool extrude(bContext *C)
{
  return component_edit(C, ComponentEdit::Extrude, bke::nurbs::DeleteMode::Vertices);
}

bool manifold_extrusion_can_extend_faces(const Curve &curve)
{
  using namespace bke::nurbs;
  if (!curve.editnurb || !curve.editnurb->nurbs_edit) {
    return false;
  }
  const auto source = curve.editnurb->nurbs_edit->read_snapshot();
  Vector<int64_t> faces(source.selection().faces.begin(), source.selection().faces.end());
  if (faces.is_empty()) {
    return false;
  }
  const auto plan = plan_face_region_extrusion(source.geometry(), faces);
  const auto index = TopologyIndex::build(source.geometry());
  if (!plan || !index) {
    return false;
  }
  Map<int64_t, const NurbsSurfaceGeometry *> surfaces;
  for (const auto &surface : source.geometry().surfaces) {
    surfaces.add_new(surface.id, &surface);
  }
  double3 normal(0);
  for (const int64_t id : faces) {
    const auto &face = *index->face(id);
    const auto &surface = *surfaces.lookup(face.surface_id);
    const double2 uv(
        (surface.knots_u[surface.order_u - 1] + surface.knots_u[surface.points_u]) / 2,
        (surface.knots_v[surface.order_v - 1] + surface.knots_v[surface.points_v]) / 2);
    const auto frame = evaluate_surface_differential(surface, uv);
    if (!frame || !frame->normal) {
      return false;
    }
    normal += double(face.orientation) * *frame->normal;
  }
  normal = math::normalize(normal);
  if (normal == double3(0)) {
    return false;
  }
  for (const int64_t edge : plan->boundary_edges) {
    bool found = false;
    for (const auto &use : index->uses_for_edge(edge)) {
      if (source.selection().faces.contains(use.face_id)) {
        continue;
      }
      found = true;
      const auto &surface = *surfaces.lookup(index->face(use.face_id)->surface_id);
      bool extends = false;
      for (int axis = 0; axis < 2; axis++) {
        if ((axis == 0 ? surface.order_u : surface.order_v) != 2 ||
            (axis == 0 ? surface.points_u : surface.points_v) != 2)
        {
          continue;
        }
        bool parallel = true;
        for (int i = 0; i < (axis == 0 ? surface.points_v : surface.points_u); i++) {
          const int low = axis == 0 ? i * surface.points_u : i;
          const int high = axis == 0 ? low + 1 : low + surface.points_u;
          const auto &a = surface.points[low], &b = surface.points[high];
          const double3 delta = double3(b.position) - double3(a.position);
          parallel &= a.weight == b.weight && math::length_squared(delta) > 0 &&
                      math::length(math::cross(math::normalize(delta), normal)) < 1e-10;
        }
        extends |= parallel;
      }
      if (!extends) {
        return false;
      }
    }
    if (!found) {
      return false;
    }
  }
  return !plan->boundary_edges.is_empty();
}

bool finish_manifold_extrusion(Main &bmain,
                               Curve &curve,
                               const double merge_distance,
                               const double3 &travel,
                               std::string *r_error)
{
  using namespace bke::nurbs;
  const auto expected = curve.editnurb->nurbs_edit->read_snapshot();
  if (expected.selection().faces.is_empty()) {
    return true;
  }
  auto candidate = expected.copy_for_edit();
  if (candidate.selection.faces.size() == 1) {
    const int64_t cap = *candidate.selection.faces.begin();
    auto opened = open_planar_extrusion_exit(*candidate.geometry, cap, travel, 1e-9, r_error);
    if (!opened) {
      return false;
    }
    const auto opened_index = TopologyIndex::build(**opened, r_error);
    if (!opened_index) {
      return false;
    }
    if (!opened_index->face(cap)) {
      SelectionState walls;
      walls.mode = candidate.selection.mode;
      const auto previous_index = bke::nurbs::TopologyIndex::build(*candidate.geometry);
      for (const int64_t edge : candidate.selection.edges) {
        for (const auto &use : previous_index->uses_for_edge(edge)) {
          if (use.face_id == cap) {
            continue;
          }
          walls.faces.add(use.face_id);
        }
      }
      auto selected = selection_flush(**opened, walls, walls.mode, r_error);
      if (!selected) {
        return false;
      }
      candidate = {std::move(*opened), std::move(*selected)};
      return edit_commit(bmain, curve, std::move(candidate), expected, r_error);
    }
  }
  auto apply = [&](TopologyEditResult result) {
    Map<int64_t, int64_t> mapping;
    const auto target = TopologyIndex::build(*result.geometry, r_error);
    if (!target) {
      return false;
    }
    for (const auto &vertex : candidate.geometry->vertices) {
      mapping.add(vertex.id, target->vertex(vertex.id) ? vertex.id : 0);
    }
    for (const auto &edge : candidate.geometry->edges) {
      mapping.add(edge.id, target->edge(edge.id) ? edge.id : 0);
    }
    for (const auto &face : candidate.geometry->faces) {
      mapping.add(face.id, target->face(face.id) ? face.id : 0);
    }
    for (const auto item : result.source_to_result.items()) {
      mapping.add_overwrite(item.key, item.value);
    }
    auto selected = selection_remap(*candidate.geometry,
                                    *result.geometry,
                                    candidate.selection,
                                    mapping,
                                    candidate.selection.mode,
                                    r_error);
    if (!selected) {
      return false;
    }
    candidate = {std::move(result.geometry), std::move(*selected)};
    return true;
  };
  /* Mesh's auto-merge splits stationary edges when an extruded vertex lands on
   * them. Use source edge parameters so all incident NURBS uses split together. */
  auto index = TopologyIndex::build(*candidate.geometry, r_error);
  if (!index) {
    return false;
  }
  Map<int64_t, const NurbsCurveGeometry *> curves;
  for (const auto &support : candidate.geometry->curves) {
    curves.add_new(support.id, &support);
  }
  TopologyCutPlan plan;
  for (const auto &edge : candidate.geometry->edges) {
    if (candidate.selection.edges.contains(edge.id) ||
        candidate.selection.vertices.contains(edge.vertex_ids[0]) ||
        candidate.selection.vertices.contains(edge.vertex_ids[1]))
    {
      continue;
    }
    const auto &support = *curves.lookup(edge.curve_id);
    if (support.order != 2 || support.points_num != 2 ||
        support.points[0].weight != support.points[1].weight)
    {
      continue;
    }
    const double3 a(index->vertex(edge.vertex_ids[0])->position);
    const double3 delta = double3(index->vertex(edge.vertex_ids[1])->position) - a;
    const double length_squared = math::length_squared(delta);
    if (length_squared == 0) {
      continue;
    }
    EdgePartitionRequest request{edge.id, {}};
    for (const int64_t vertex : candidate.selection.vertices) {
      const double3 position(index->vertex(vertex)->position);
      const double factor = math::dot(position - a, delta) / length_squared;
      if (factor > 0 && factor < 1 &&
          math::distance(position, a + factor * delta) <= merge_distance)
      {
        const double parameter = std::lerp(
            edge.parameter_range[0], edge.parameter_range[1], factor);
        if (!request.parameters.contains(parameter)) {
          request.parameters.append(parameter);
        }
      }
    }
    if (!request.parameters.is_empty()) {
      std::sort(request.parameters.begin(), request.parameters.end());
      plan.edges.append(std::move(request));
    }
  }
  auto add_cut = [&](const NurbsTopologyEdge &edge, const double factor) {
    if (!(factor > 0 && factor < 1)) {
      return;
    }
    const double parameter = std::lerp(edge.parameter_range[0], edge.parameter_range[1], factor);
    for (auto &request : plan.edges) {
      if (request.edge_id == edge.id) {
        if (!request.parameters.contains(parameter)) {
          request.parameters.append(parameter);
        }
        return;
      }
    }
    plan.edges.append({edge.id, {parameter}});
  };
  for (const auto &moving : candidate.geometry->edges) {
    if (!candidate.selection.edges.contains(moving.id)) {
      continue;
    }
    const auto &moving_curve = *curves.lookup(moving.curve_id);
    if (moving_curve.order != 2 || moving_curve.points_num != 2 ||
        moving_curve.points[0].weight != moving_curve.points[1].weight)
    {
      continue;
    }
    const double3 a(index->vertex(moving.vertex_ids[0])->position);
    const double3 u = double3(index->vertex(moving.vertex_ids[1])->position) - a;
    const double uu = math::dot(u, u);
    if (uu == 0) {
      continue;
    }
    for (const auto &target : candidate.geometry->edges) {
      if (candidate.selection.vertices.contains(target.vertex_ids[0]) ||
          candidate.selection.vertices.contains(target.vertex_ids[1]))
      {
        continue;
      }
      const auto &target_curve = *curves.lookup(target.curve_id);
      if (target_curve.order != 2 || target_curve.points_num != 2 ||
          target_curve.points[0].weight != target_curve.points[1].weight)
      {
        continue;
      }
      const double3 b(index->vertex(target.vertex_ids[0])->position);
      const double3 v = double3(index->vertex(target.vertex_ids[1])->position) - b;
      const double3 w = a - b;
      const double vv = math::dot(v, v), uv = math::dot(u, v);
      const double denominator = uu * vv - uv * uv;
      for (const int64_t vertex : target.vertex_ids) {
        const double3 position(index->vertex(vertex)->position);
        const double factor = math::dot(position - a, u) / uu;
        if (math::distance(position, a + factor * u) <= merge_distance) {
          add_cut(moving, factor);
        }
      }
      if (denominator <= 64 * std::numeric_limits<double>::epsilon() * uu * vv) {
        continue;
      }
      const double uw = math::dot(u, w), vw = math::dot(v, w);
      const double first = (uv * vw - vv * uw) / denominator;
      const double second = (uu * vw - uv * uw) / denominator;
      if (first >= 0 && first <= 1 && second >= 0 && second <= 1 &&
          math::distance(a + first * u, b + second * v) <= merge_distance)
      {
        add_cut(moving, first);
        add_cut(target, second);
      }
    }
  }
  for (auto &request : plan.edges) {
    std::sort(request.parameters.begin(), request.parameters.end());
  }
  if (!plan.edges.is_empty()) {
    auto split = partition_components(*candidate.geometry, plan, 1e-9, r_error);
    if (!split || !apply(std::move(split->edit))) {
      return false;
    }
  }
  auto merged = merge_by_distance(
      *candidate.geometry, candidate.selection, merge_distance, false, true, 1e-9, r_error);
  if (!merged || !apply(std::move(*merged))) {
    return false;
  }
  index = TopologyIndex::build(*candidate.geometry, r_error);
  if (!index) {
    return false;
  }
  Set<int64_t> walls;
  for (const int64_t edge : candidate.selection.edges) {
    for (const auto &use : index->uses_for_edge(edge)) {
      if (!candidate.selection.faces.contains(use.face_id)) {
        walls.add(use.face_id);
      }
    }
  }
  curves.clear();
  Map<int64_t, const NurbsSurfaceGeometry *> surfaces;
  for (const auto &support : candidate.geometry->curves) {
    curves.add_new(support.id, &support);
  }
  for (const auto &support : candidate.geometry->surfaces) {
    surfaces.add_new(support.id, &support);
  }
  auto tangent_seam = [&](const int64_t edge_id) {
    const auto uses = index->uses_for_edge(edge_id);
    if (uses.size() != 2) {
      return false;
    }
    double3 normals[2];
    const auto &edge = *index->edge(edge_id);
    for (int i = 0; i < 2; i++) {
      const auto &use = *uses[i].use;
      const auto uv = evaluate_curve(*curves.lookup(use.pcurve_id),
                                     (edge.parameter_range[0] + edge.parameter_range[1]) / 2);
      if (!uv) {
        return false;
      }
      const auto &face = *index->face(uses[i].face_id);
      const auto frame = evaluate_surface_differential(*surfaces.lookup(face.surface_id),
                                                       double2(uv->position));
      if (!frame || !frame->normal) {
        return false;
      }
      normals[i] = double(face.orientation) * *frame->normal;
    }
    return math::dot(normals[0], normals[1]) >= std::cos(1e-6);
  };
  SelectionState seams;
  seams.mode = SelectionMode::Edge;
  for (const int64_t wall : walls) {
    for (const auto &loop : index->face(wall)->loops) {
      for (const auto &use : loop.edge_uses) {
        if (!candidate.selection.edges.contains(use.edge_id) && tangent_seam(use.edge_id)) {
          seams.edges.add(use.edge_id);
          const auto &edge = *index->edge(use.edge_id);
          seams.vertices.add(edge.vertex_ids[0]);
          seams.vertices.add(edge.vertex_ids[1]);
        }
      }
    }
  }
  if (!seams.edges.is_empty()) {
    auto dissolved = bke::nurbs::dissolve_limited(*candidate.geometry, seams, 1e-6, r_error);
    if (!dissolved) {
      if (r_error && !r_error->empty()) {
        return false;
      }
    }
    else if (!apply(std::move(*dissolved))) {
      return false;
    }
  }
  return edit_commit(bmain, curve, std::move(candidate), expected, r_error);
}

bool delete_components(bContext *C, const bke::nurbs::DeleteMode mode)
{
  return component_edit(C, ComponentEdit::Delete, mode);
}

bool topology_edit_poll(bContext *C)
{
  if (!ED_operator_editsurfcurve_or_nurbs(C)) {
    return false;
  }
  const Curve &curve = *id_cast<Curve *>(CTX_data_edit_object(C)->data);
  return curve.editnurb && (curve.editnurb->nurbs_edit ||
                            bke::nurbs::legacy_topology_source_check(curve.editnurb->nurbs));
}

/** Shared preflight, source entry, result selection and commit for topology mutation tools. */
static bool topology_edit(bContext *C,
                          const bool single_owner,
                          const std::optional<bke::nurbs::SelectionMode> mode,
                          FunctionRef<std::optional<bke::nurbs::TopologyEditResult>(
                              const SelectionTarget &, std::string &)> operation)
{
  using namespace bke::nurbs;
  Main &bmain = *CTX_data_main(C);
  const auto objects = BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
      bmain, CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C));
  if (single_owner && objects.size() != 1) {
    BKE_report(CTX_wm_reports(C), RPT_ERROR, "This NURBS modal tool requires one edit object");
    return false;
  }
  Vector<SelectionTarget> targets;
  Vector<std::optional<PreparedCurveSource>> promotions;
  Vector<std::optional<EditSnapshot>> candidates;
  std::string error;
  double error_bound = 0;
  for (Object *object : objects) {
    promotions.append(std::nullopt);
    auto target = component_edit_target(bmain, *object, true, promotions.last(), error);
    if (!target) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    targets.append(std::move(*target));
    auto result = operation(targets.last(), error);
    candidates.append(std::nullopt);
    if (!result) {
      if (!error.empty()) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      promotions.last().reset();
      continue;
    }
    error_bound = std::max(error_bound, result->geometry_error_bound);
    candidates.last() = edit_snapshot_from_topology_result(
        std::move(*result),
        targets.last().source.selection(),
        mode.value_or(targets.last().source.selection().mode),
        &error);
    if (!candidates.last()) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return false;
    }
    if (promotions.last()) {
      if (!promotions.last()->edit->commit(
              std::move(*candidates.last()), targets.last().source, &error))
      {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      candidates.last().reset();
    }
  }
  bool changed = false;
  for (const int i : targets.index_range()) {
    Curve &curve = *id_cast<Curve *>(targets[i].object->data);
    if (promotions[i]) {
      if (!curve_edit_commit_tagged(curve, std::move(*promotions[i]), &error)) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      edit_notify(bmain, curve);
      changed = true;
    }
    else if (candidates[i]) {
      if (!edit_commit(bmain, curve, std::move(*candidates[i]), targets[i].source, &error)) {
        BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
        return false;
      }
      changed = true;
    }
  }
  if (changed && error_bound != 0) {
    BKE_reportf(CTX_wm_reports(C),
                RPT_INFO,
                "NURBS construction roundoff bound %.17g; source tolerances include this bound",
                error_bound);
  }
  return changed;
}

/** Source sampling is only a cursor proxy. The returned IDs always name original topology. */
static std::pair<int64_t, int64_t> rip_side(ViewContext &vc,
                                            const SelectionTarget &target,
                                            const int mval[2],
                                            std::string &error)
{
  using namespace bke::nurbs;
  const auto &source = target.source.geometry();
  const auto &selection = target.source.selection();
  const auto index = TopologyIndex::build(source, &error);
  ED_view3d_init_mats_rv3d(target.object, vc.rv3d);
  Map<int64_t, const NurbsCurveGeometry *> curves;
  for (const auto &curve : source.curves) {
    curves.add_new(curve.id, &curve);
  }
  Set<int64_t> eligible;
  if (!selection.edges.is_empty()) {
    eligible = selection.edges;
  }
  else if (selection.vertices.size() == 1) {
    bool has_faces = false;
    for (const int64_t id : index->edges_for_vertex(*selection.vertices.begin())) {
      has_faces |= !index->uses_for_edge(id).is_empty();
    }
    for (const int64_t id : index->edges_for_vertex(*selection.vertices.begin())) {
      if (!has_faces || index->uses_for_edge(id).size() == 2) {
        eligible.add(id);
      }
    }
  }
  int64_t edge_id = 0, face_id = 0;
  float best = std::numeric_limits<float>::infinity();
  for (const auto &edge : source.edges) {
    if (!eligible.contains(edge.id)) {
      continue;
    }
    std::optional<float3> previous;
    for (int sample = 0; sample <= 32; sample++) {
      const double parameter = edge.parameter_range[0] +
                               (edge.parameter_range[1] - edge.parameter_range[0]) *
                                   (sample / 32.0);
      const auto point = evaluate_curve(*curves.lookup(edge.curve_id), parameter, &error);
      if (!point) {
        return {};
      }
      const auto screen = project_position(vc, point->position, error);
      if (screen && previous) {
        const float2 a(previous->x, previous->y), b(screen->x, screen->y);
        const float2 delta = b - a, mouse(mval[0], mval[1]);
        const float length = math::length_squared(delta);
        const float factor = length ?
                                 std::clamp(math::dot(mouse - a, delta) / length, 0.0f, 1.0f) :
                                 0;
        const float distance = math::length_squared(mouse - (a + factor * delta));
        if (distance <= best) {
          edge_id = edge.id;
          best = distance;
        }
      }
      previous = screen;
    }
  }
  best = std::numeric_limits<float>::infinity();
  if (edge_id) {
    for (const auto &use : index->uses_for_edge(edge_id)) {
      const ElementRef element{ElementDomain::Face, use.face_id};
      const auto centers = element_centers(source, {&element, 1}, &error);
      if (!centers) {
        return {};
      }
      if (const auto screen = project_position(vc, (*centers)[0], error)) {
        const float distance = math::length_squared(
            float2(screen->x - mval[0], screen->y - mval[1]));
        if (distance < best) {
          face_id = use.face_id;
          best = distance;
        }
      }
    }
  }
  return {face_id, edge_id};
}

bool rip(bContext *C, const int mval[2])
{
  ViewContext vc = ED_view3d_viewcontext_init(C, CTX_data_ensure_evaluated_depsgraph(C));
  return topology_edit(
      C, true, std::nullopt, [&](const SelectionTarget &target, std::string &error) {
        const auto [face, edge] = rip_side(vc, target, mval, error);
        if (!error.empty()) {
          return std::optional<bke::nurbs::TopologyEditResult>();
        }
        const auto &selection = target.source.selection();
        const Vector<int64_t> vertices(selection.vertices.begin(), selection.vertices.end());
        const Vector<int64_t> edges(selection.edges.begin(), selection.edges.end());
        const Vector<int64_t> faces(selection.faces.begin(), selection.faces.end());
        auto result = bke::nurbs::rip_components(
            target.source.geometry(), {vertices, edges, faces}, face, edge, &error);
        // The V macro immediately enters Move. Reject unsupported partial deformation before
        // committing a coincident tear that the current transform adapter cannot move.
        if (result && !bke::nurbs::translate_vertices(*result->geometry,
                                                      result->vertices,
                                                      {1, 0, 0},
                                                      std::numeric_limits<double>::max(),
                                                      &error))
        {
          return std::optional<bke::nurbs::TopologyEditResult>();
        }
        return result;
      });
}

bool merge(bContext *C, const bke::nurbs::VertexMergeMode mode, const double max_position_error)
{
  using namespace bke::nurbs;
  Object *active = CTX_data_edit_object(C);
  return topology_edit(
      C,
      false,
      std::nullopt,
      [&](const SelectionTarget &target, std::string &error) -> std::optional<TopologyEditResult> {
        if (ELEM(mode, VertexMergeMode::First, VertexMergeMode::Last) && target.object != active) {
          return std::nullopt;
        }
        double3 cursor(0);
        if (mode == VertexMergeMode::Cursor) {
          bool invertible;
          const auto inverse = math::invert(double4x4(target.object->object_to_world()),
                                            invertible);
          if (!invertible) {
            error = "NURBS Merge cannot invert this object's scale for the cursor target";
            return std::nullopt;
          }
          cursor = math::transform_point(inverse, double3(CTX_data_scene(C)->cursor.location));
        }
        return merge_selected_vertices(target.source.geometry(),
                                       target.source.selection(),
                                       mode,
                                       cursor,
                                       max_position_error,
                                       &error);
      });
}

bool subdivide(bContext *C, const int cuts, const double max_error)
{
  return topology_edit(
      C,
      false,
      std::nullopt,
      [&](const SelectionTarget &target,
          std::string &error) -> std::optional<bke::nurbs::TopologyEditResult> {
        const auto &selection = target.source.selection();
        if (selection.vertices.is_empty() && selection.edges.is_empty() &&
            selection.faces.is_empty()) {
          return std::nullopt;
        }
        const Vector<int64_t> vertices(selection.vertices.begin(), selection.vertices.end());
        const Vector<int64_t> edges(selection.edges.begin(), selection.edges.end());
        const Vector<int64_t> faces(selection.faces.begin(), selection.faces.end());
        return bke::nurbs::subdivide_components(
            target.source.geometry(), {vertices, edges, faces}, cuts, max_error, &error);
      });
}

bool merge_by_distance(bContext *C,
                       const double distance,
                       const bool use_centroid,
                       const bool use_unselected,
                       const double max_position_error)
{
  int removed = 0;
  const bool changed = topology_edit(
      C,
      false,
      std::nullopt,
      [&](const SelectionTarget &target,
          std::string &error) -> std::optional<bke::nurbs::TopologyEditResult> {
        auto result = bke::nurbs::merge_by_distance(target.source.geometry(),
                                                    target.source.selection(),
                                                    distance,
                                                    use_centroid,
                                                    use_unselected,
                                                    max_position_error,
                                                    &error);
        if (result) {
          removed += target.source.geometry().vertices.count() -
                     result->geometry->vertices.count();
        }
        return result;
      });
  if (changed) {
    BKE_reportf(CTX_wm_reports(C), RPT_INFO, "Removed %d vertices", removed);
  }
  return changed;
}

bool dissolve_limited(bContext *C, const double angle_limit)
{
  return topology_edit(C,
                       false,
                       std::nullopt,
                       [&](const SelectionTarget &target,
                           std::string &error) -> std::optional<bke::nurbs::TopologyEditResult> {
                         return bke::nurbs::dissolve_limited(target.source.geometry(),
                                                             target.source.selection(),
                                                             angle_limit,
                                                             &error);
                       });
}

struct TopologyPreview::State {
  SelectionTarget target;
  std::optional<bke::nurbs::PreparedCurveSource> promotion;
  std::optional<bke::nurbs::ReadSnapshot> live_state;
  int original_needs_flush = 0;
};

TopologyPreview::TopologyPreview(std::unique_ptr<State> state) : state_(std::move(state)) {}
TopologyPreview::~TopologyPreview() = default;

std::unique_ptr<TopologyPreview> TopologyPreview::begin(bContext *C,
                                                        std::string *r_error,
                                                        const bool allow_regular_surfaces)
{
  if (r_error) {
    r_error->clear();
  }
  Main &bmain = *CTX_data_main(C);
  const auto objects = BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
      bmain, CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C));
  if (objects.size() != 1) {
    if (r_error) {
      *r_error = "This NURBS preview tool requires one edit object";
    }
    return nullptr;
  }
  std::string error;
  std::optional<bke::nurbs::PreparedCurveSource> promotion;
  Object *object = objects[0];
  if (Object *active = CTX_data_edit_object(C)) {
    if (active->data == object->data) {
      object = active;
    }
  }
  auto target = component_edit_target(bmain, *object, true, promotion, error,
                                      allow_regular_surfaces);
  if (!target) {
    if (r_error) {
      *r_error = error;
    }
    return nullptr;
  }
  auto state = std::make_unique<State>(State{std::move(*target), std::move(promotion)});
  state->original_needs_flush = id_cast<Curve *>(object->data)->editnurb->needs_flush_to_id;
  return std::unique_ptr<TopologyPreview>(new TopologyPreview(std::move(state)));
}

const bke::nurbs::ReadSnapshot &TopologyPreview::source() const
{
  return state_->target.source;
}
Object &TopologyPreview::object() const
{
  return *state_->target.object;
}

bool TopologyPreview::update_preview(bContext *C,
                                     bke::nurbs::TopologyEditResult result,
                                     std::string *r_error)
{
  if (state_->promotion || CTX_data_edit_object(C) != state_->target.object) {
    if (r_error) {
      *r_error = "Enter native NURBS component mode before previewing a topology edit";
    }
    return false;
  }
  auto candidate = bke::nurbs::edit_snapshot_from_topology_result(
      std::move(result), source().selection(), source().selection().mode, r_error);
  Curve &curve = *id_cast<Curve *>(object().data);
  if (!candidate || !edit_commit(*CTX_data_main(C),
                                 curve,
                                 std::move(*candidate),
                                 state_->live_state.value_or(source()),
                                 r_error))
  {
    return false;
  }
  state_->live_state = curve.editnurb->nurbs_edit->read_snapshot();
  return true;
}

bool TopologyPreview::cancel_preview(bContext *C, std::string *r_error)
{
  if (!state_->live_state) {
    return true;
  }
  if (CTX_data_edit_object(C) != state_->target.object) {
    if (r_error) {
      *r_error = "NURBS preview owner changed before cancellation";
    }
    return false;
  }
  Curve &curve = *id_cast<Curve *>(object().data);
  if (!edit_commit(
          *CTX_data_main(C), curve, source().copy_for_edit(), *state_->live_state, r_error))
  {
    return false;
  }
  state_->live_state = curve.editnurb->nurbs_edit->read_snapshot();
  curve.editnurb->needs_flush_to_id = state_->original_needs_flush;
  return true;
}

bool edit_commit_evaluated(Main &bmain,
                           Curve &curve,
                           std::shared_ptr<const bke::nurbs::ObjectEvaluation> candidate,
                           const bke::nurbs::ReadSnapshot &expected,
                           std::string *r_error)
{
  if (!curve.editnurb || !curve.editnurb->nurbs_edit ||
      !bke::nurbs::curve_validate_source(curve, r_error) ||
      !curve.editnurb->nurbs_edit->commit_evaluated(std::move(candidate), expected, r_error))
  {
    return false;
  }
  edit_notify(bmain, curve);
  return true;
}

bool TopologyPreview::update_evaluated_preview(
    bContext *C,
    std::shared_ptr<const bke::nurbs::ObjectEvaluation> candidate,
    std::string *r_error)
{
  if (state_->promotion || CTX_data_edit_object(C) != state_->target.object) {
    if (r_error) {
      *r_error = "Enter native NURBS component mode before previewing a topology edit";
    }
    return false;
  }
  Curve &curve = *id_cast<Curve *>(object().data);
  if (!edit_commit_evaluated(*CTX_data_main(C),
                             curve,
                             std::move(candidate),
                             state_->live_state.value_or(source()),
                             r_error))
  {
    return false;
  }
  state_->live_state = curve.editnurb->nurbs_edit->read_snapshot();
  return true;
}

bool TopologyPreview::commit_evaluated(
    bContext *C,
    std::shared_ptr<const bke::nurbs::ObjectEvaluation> candidate,
    const double geometry_error_bound,
    std::string *r_error)
{
  if (CTX_data_edit_object(C) != state_->target.object) {
    if (r_error) {
      *r_error = "NURBS preview source owner changed before confirmation";
    }
    return false;
  }
  Curve &curve = *id_cast<Curve *>(object().data);
  Main &bmain = *CTX_data_main(C);
  if (state_->promotion) {
    if (!state_->promotion->edit->commit_evaluated(std::move(candidate), source(), r_error) ||
        !bke::nurbs::curve_edit_commit_tagged(curve, std::move(*state_->promotion), r_error))
    {
      return false;
    }
    edit_notify(bmain, curve);
  }
  else if (!edit_commit_evaluated(
               bmain, curve, std::move(candidate), state_->live_state.value_or(source()), r_error))
  {
    return false;
  }
  if (geometry_error_bound != 0) {
    BKE_reportf(CTX_wm_reports(C),
                RPT_INFO,
                "NURBS construction roundoff bound %.17g; source tolerances include this bound",
                geometry_error_bound);
  }
  return true;
}

bool TopologyPreview::commit(bContext *C,
                             bke::nurbs::TopologyEditResult result,
                             const bke::nurbs::SelectionMode mode,
                             std::string *r_error)
{
  if (CTX_data_edit_object(C) != state_->target.object) {
    if (r_error) {
      *r_error = "NURBS preview source owner changed before confirmation";
    }
    return false;
  }
  const double bound = result.geometry_error_bound;
  auto candidate = bke::nurbs::edit_snapshot_from_topology_result(
      std::move(result), source().selection(), mode, r_error);
  if (!candidate) {
    return false;
  }
  Curve &curve = *id_cast<Curve *>(object().data);
  Main &bmain = *CTX_data_main(C);
  if (state_->promotion) {
    if (!state_->promotion->edit->commit(std::move(*candidate), source(), r_error) ||
        !bke::nurbs::curve_edit_commit_tagged(curve, std::move(*state_->promotion), r_error))
    {
      return false;
    }
    edit_notify(bmain, curve);
  }
  else if (!edit_commit(bmain,
                        curve,
                        std::move(*candidate),
                        state_->live_state.value_or(source()),
                        r_error))
  {
    return false;
  }
  if (bound != 0) {
    BKE_reportf(CTX_wm_reports(C),
                RPT_INFO,
                "NURBS construction roundoff bound %.17g; source tolerances include this bound",
                bound);
  }
  return true;
}

static bool source_edge_screen_samples(const ViewContext &vc,
                                       const NurbsTopologyEdge &edge,
                                       const NurbsCurveGeometry &curve,
                                       FunctionRef<void(float3, float3)> segment,
                                       std::string &error)
{
  Vector<double> parameters{edge.parameter_range[0]};
  for (int i = 0; i < curve.knots_num; i++) {
    const double t = curve.knots[i];
    if (t > parameters.last() && t < edge.parameter_range[1]) {
      parameters.append(t);
    }
  }
  parameters.append(edge.parameter_range[1]);
  std::optional<float3> previous;
  for (int span = 0; span < parameters.size() - 1; span++) {
    for (int i = span == 0 ? 0 : 1; i <= 16; i++) {
      const double t = parameters[span] + (parameters[span + 1] - parameters[span]) * (i / 16.0);
      const auto point = bke::nurbs::evaluate_curve(curve, t, &error);
      if (!point) {
        return false;
      }
      const auto screen = project_position(vc, point->position, error);
      if (previous && screen) {
        segment(*previous, *screen);
      }
      previous = screen;
    }
  }
  return error.empty();
}

std::optional<int64_t> topology_edge_under_cursor(bContext *C,
                                                  const TopologyPreview &preview,
                                                  const int mval[2],
                                                  std::string *r_error)
{
  ViewContext vc = ED_view3d_viewcontext_init(C, CTX_data_ensure_evaluated_depsgraph(C));
  ED_view3d_init_mats_rv3d(&preview.object(), vc.rv3d);
  Map<int64_t, const NurbsCurveGeometry *> curves;
  for (const auto &curve : preview.source().geometry().curves) {
    curves.add_new(curve.id, &curve);
  }
  std::optional<int64_t> hit;
  float best = 48 * 48;
  std::string error;
  for (const auto &edge : preview.source().geometry().edges) {
    if (!source_edge_screen_samples(
            vc,
            edge,
            *curves.lookup(edge.curve_id),
            [&](const float3 a, const float3 b) {
              const float2 delta(b.x - a.x, b.y - a.y), mouse(mval[0], mval[1]);
              const float length = math::length_squared(delta);
              const float factor =
                  length ?
                      std::clamp(math::dot(mouse - float2(a.x, a.y), delta) / length, 0.0f, 1.0f) :
                      0;
              const float2 point(a.x + factor * delta.x, a.y + factor * delta.y);
              const float distance = math::length_squared(mouse - point);
              if (distance < best) {
                best = distance;
                hit = edge.id;
              }
            },
            error))
    {
      if (r_error) {
        *r_error = error;
      }
      return std::nullopt;
    }
  }
  if (r_error) {
    r_error->clear();
  }
  return hit;
}

std::optional<std::array<float2, 2>> topology_edge_screen(bContext *C,
                                                          const TopologyPreview &preview,
                                                          const int64_t edge_id,
                                                          std::string *r_error)
{
  ViewContext vc = ED_view3d_viewcontext_init(C, CTX_data_ensure_evaluated_depsgraph(C));
  ED_view3d_init_mats_rv3d(&preview.object(), vc.rv3d);
  const auto index = bke::nurbs::TopologyIndex::build(preview.source().geometry(), r_error);
  const auto *edge = index ? index->edge(edge_id) : nullptr;
  if (!edge) {
    return std::nullopt;
  }
  for (const auto &curve : preview.source().geometry().curves) {
    if (curve.id != edge->curve_id) {
      continue;
    }
    std::array<float2, 2> result;
    std::string error;
    const bool closed = edge->vertex_ids[0] == edge->vertex_ids[1];
    for (int end = 0; end < 2; end++) {
      const double fraction = closed ? (end ? 0.625 : 0.375) : end;
      const auto point = bke::nurbs::evaluate_curve(
          curve,
          edge->parameter_range[0] +
              (edge->parameter_range[1] - edge->parameter_range[0]) * fraction,
          &error);
      if (!point) {
        if (r_error) {
          *r_error = error;
        }
        return std::nullopt;
      }
      const auto screen = project_position(vc, point->position, error);
      if (!screen) {
        if (r_error) {
          *r_error = error;
        }
        return std::nullopt;
      }
      result[end] = float2(screen->x, screen->y);
    }
    return result;
  }
  return std::nullopt;
}

bool select_linked_pick(bContext *C, const int mval[2], const int distance, const bool deselect)
{
  view3d_operator_needs_gpu(C);
  ViewContext vc = ED_view3d_viewcontext_init(C, CTX_data_ensure_evaluated_depsgraph(C));
  Vector<SelectionTarget> targets;
  Object *hit_object = nullptr;
  using namespace bke::nurbs;
  ElementRef hit{ElementDomain::Vertex, 0};
  std::string error;
  const SelectionDepth depth(vc);
  if (!find_component(vc, depth, mval, distance, targets, hit_object, hit, error)) {
    BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
    return false;
  }
  for (const SelectionTarget &target : targets) {
    if (target.object != hit_object) {
      continue;
    }
    const ComponentSelection seeds{
        hit.domain == ElementDomain::Vertex ? Span<int64_t>(&hit.id, 1) : Span<int64_t>(),
        hit.domain == ElementDomain::Edge ? Span<int64_t>(&hit.id, 1) : Span<int64_t>(),
        hit.domain == ElementDomain::Face ? Span<int64_t>(&hit.id, 1) : Span<int64_t>()};
    const auto linked = find_linked_components(
        target.source.geometry(), seeds, LinkedConnectivity::RequireAgreement, &error);
    const bool changed = linked && select_components(
                                       *vc.bmain,
                                       *id_cast<Curve *>(target.object->data),
                                       target.source,
                                       linked_hits(*linked, target.source.selection().mode),
                                       deselect ? SelectionAction::Subtract : SelectionAction::Add,
                                       std::nullopt,
                                       &error);
    if (!error.empty()) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
    }
    return changed;
  }
  return false;
}

}  // namespace blender::ed::nurbs

namespace blender::ed::solid_editor {

std::optional<solid::Id> preview_face_under_cursor(bContext *C,
                                                   Object &object,
                                                   FunctionRef<bool(solid::Id)> eligible,
                                                   const int mval[2],
                                                   std::string &error)
{
  const auto project = [&](const ViewContext &vc, auto report, std::string &error) {
    const Mesh &mesh = *id_cast<const Mesh *>(object.data);
    const BMEditMesh *edit = mesh.runtime->edit_mesh.get();
    if (!edit) {
      error = "Solid trim preview has no live edit mesh";
      return;
    }
    const int id_offset = CustomData_get_offset_named(
        &edit->bm->pdata, CD_PROP_INT32_2D, ".solid_face_id");
    if (id_offset < 0) {
      error = "Solid trim preview is missing native face identities";
      return;
    }
    // Solid Edit Mode draws the live BMesh, which may not have materialized
    // Mesh arrays in the dependency graph. The edit triangles keep face IDs.
    for (const auto &tri : edit->looptris) {
      const BMFace *face = tri[0]->f;
      const auto &packed = *static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(face, id_offset));
      const solid::Id id = uint64_t(uint32_t(packed.x)) | (uint64_t(uint32_t(packed.y)) << 32);
      if (!eligible(id) || BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
        continue;
      }
      const auto project_vertex = [&](const BMLoop *loop) {
        const float3 position(loop->v->co);
        return nurbs::project_position(vc, double3(position), error);
      };
      const auto a = project_vertex(tri[0]);
      const auto b = project_vertex(tri[1]);
      const auto c = project_vertex(tri[2]);
      if (a && b && c) {
        report(id, *a, *b, *c);
      }
    }
  };
  return nurbs::pick_preview_face<solid::Id>(C, object, project, mval, error);
}

}  // namespace blender::ed::solid_editor
