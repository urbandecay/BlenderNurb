/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "exact_drawing.hh"

#include "BKE_context.hh"
#include "BKE_editmesh.hh"
#include "BKE_nurbs_edit.hh"
#include "BKE_nurbs_tessellate.hh"
#include "BKE_nurbs_topology.hh"
#include "BKE_nurbs_topology_edit.hh"
#include "BKE_nurbs_transform.hh"
#include "BKE_object.hh"
#include "BLI_listbase_iterator.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_memarena.h"
#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "ED_mesh.hh"
#include "ED_nurbs.hh"
#include "ED_transform_snap_object_context.hh"
#include "ED_view3d.hh"
#include "MEM_guardedalloc.h"
#include "bmesh.hh"
#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <limits>

namespace blender::ed::exact_drawing {

static eSnapTargetOP snap_target_select_from_tool_settings(const ToolSettings &tool_settings)
{
  eSnapTargetOP target_select = SCE_SNAP_TARGET_ALL;
  if (tool_settings.snap_flag & SCE_SNAP_NOT_TO_ACTIVE) {
    target_select |= SCE_SNAP_TARGET_NOT_ACTIVE;
  }
  if (!(tool_settings.snap_flag & SCE_SNAP_TO_INCLUDE_EDITED)) {
    target_select |= SCE_SNAP_TARGET_NOT_EDITED;
  }
  if (!(tool_settings.snap_flag & SCE_SNAP_TO_INCLUDE_NONEDITED)) {
    target_select |= SCE_SNAP_TARGET_NOT_NONEDITED;
  }
  if (tool_settings.snap_flag & SCE_SNAP_TO_ONLY_SELECTABLE) {
    target_select |= SCE_SNAP_TARGET_ONLY_SELECTABLE;
  }
  return target_select;
}

ed::transform::SnapObjectParams snap_params_from_tool_settings(const ToolSettings &tool_settings)
{
  ed::transform::SnapObjectParams params{};
  params.snap_target_select = snap_target_select_from_tool_settings(tool_settings);
  params.edit_mode_type = ed::transform::SNAP_GEOM_EDIT;
  params.occlusion_test = ed::transform::SNAP_OCCLUSION_AS_SEEM;
  params.face_nearest_steps = tool_settings.snap_face_nearest_steps;
  params.use_backface_culling = (tool_settings.snap_flag & SCE_SNAP_BACKFACE_CULLING) != 0;
  params.keep_on_same_target = (tool_settings.snap_flag & SCE_SNAP_KEEP_ON_SAME_OBJECT) != 0;
  return params;
}

void snap_incremental(const Scene &scene,
                      const View3D &v3d,
                      const ARegion &region,
                      const ToolSettings &tool_settings,
                      const Span<double3> points,
                      float3 &position)
{
  const float grid_size = ED_view3d_grid_view_scale(&scene, &v3d, &region, nullptr);
  if (grid_size <= 0.0f) {
    return;
  }

  const bool absolute = (tool_settings.snap_flag & SCE_SNAP_ABS_GRID) || points.is_empty();
  const float3 origin = absolute ? float3(0.0f) : float3(points.last());
  for (int axis = 0; axis < 3; axis++) {
    position[axis] = origin[axis] +
                     std::round((position[axis] - origin[axis]) / grid_size) * grid_size;
  }
}

bool snap_to_volume(ed::transform::SnapObjectContext *snap_context,
                    Depsgraph *depsgraph,
                    const ARegion *region,
                    const View3D *v3d,
                    const ToolSettings &tool_settings,
                    const ed::transform::SnapObjectParams &params,
                    const float2 &mouse,
                    float3 &position)
{
  ListBaseT<ed::transform::SnapObjectHitDepth> hits = {nullptr};
  const bool has_hits = ed::transform::object_project_all_view3d_ex(
      snap_context, depsgraph, region, v3d, &params, mouse, -1.0f, false, &hits);

  ed::transform::SnapObjectHitDepth *near = nullptr;
  for (ed::transform::SnapObjectHitDepth &hit : hits) {
    if (near == nullptr || hit.depth < near->depth) {
      near = &hit;
    }
  }
  ed::transform::SnapObjectHitDepth *far = nullptr;
  if (near) {
    for (ed::transform::SnapObjectHitDepth &hit : hits) {
      if (&hit == near || hit.ob_uuid != near->ob_uuid) {
        continue;
      }
      if (far == nullptr ||
          ((tool_settings.snap_flag & SCE_SNAP_PEEL_OBJECT) ? hit.depth > far->depth :
                                                              hit.depth < far->depth))
      {
        far = &hit;
      }
    }
    if (far == nullptr) {
      far = near;
    }
    position = (float3(near->co) + float3(far->co)) * 0.5f;
  }
  const bool found = near != nullptr;
  for (ed::transform::SnapObjectHitDepth &hit : hits.items_mutable()) {
    MEM_delete(&hit);
  }
  return has_hits && found;
}

const Vertex *Index::vertex(int64_t id) const
{
  for (const auto &v : geometry->vertices)
    if (v.id == id)
      return &v;
  return nullptr;
}
const Edge *Index::edge(int64_t id) const
{
  for (const auto &e : geometry->edges)
    if (e.id == id)
      return &e;
  return nullptr;
}
std::optional<Point> evaluate_curve(const Curve &curve, double t, std::string *)
{
  return curve.sample(t);
}
Source::~Source() = default;

bool mesh_edit_poll(bContext *C)
{
  Object *object = CTX_data_edit_object(C);
  return object && object->type == OB_MESH && !solid_editor::edit_poll(C) &&
         BKE_editmesh_from_object(object);
}

bool edit_poll(bContext *C)
{
  return mesh_edit_poll(C) || solid_editor::edit_poll(C) || nurbs::topology_edit_poll(C);
}

std::optional<double3> annotation_anchor(const Object &object,
                                         const int64_t vertex_id,
                                         const int64_t edge_id,
                                         const double parameter)
{
  if (object.type == OB_MESH) {
    const auto snapshot = bke::solid_host::read(*id_cast<const Mesh *>(object.data));
    if (!snapshot) {
      return std::nullopt;
    }
    if (vertex_id) {
      if (const auto *vertex = solid::vertex(*snapshot->model, solid::Id(vertex_id))) {
        return double3(vertex->position.x, vertex->position.y, vertex->position.z);
      }
    }
    else if (const auto *edge = solid::edge(*snapshot->model, solid::Id(edge_id))) {
      if (const auto *curve = solid::curve(*snapshot->model, edge->curve)) {
        const auto point = solid::evaluate(*curve, std::clamp(parameter,
                                                             std::min(edge->start, edge->end),
                                                             std::max(edge->start, edge->end)));
        return double3(point.x, point.y, point.z);
      }
    }
  }
  else if (ELEM(object.type, OB_CURVES_LEGACY, OB_SURF)) {
    const blender::Curve &curve = *id_cast<const blender::Curve *>(object.data);
    const auto snapshot = curve.editnurb && curve.editnurb->nurbs_edit ?
                              std::optional(curve.editnurb->nurbs_edit->read_snapshot()) :
                              std::nullopt;
    const NurbsGeometry *geometry = snapshot ? &snapshot->geometry() : curve.nurbs_geometry;
    if (geometry) {
      if (vertex_id) {
        for (const auto &vertex : geometry->vertices) {
          if (vertex.id == vertex_id) {
            return double3(vertex.position);
          }
        }
      }
      else {
        for (const auto &edge : geometry->edges) {
          if (edge.id != edge_id) {
            continue;
          }
          for (const auto &support : geometry->curves) {
            if (support.id == edge.curve_id) {
              const auto point = bke::nurbs::evaluate_curve(
                  support, std::clamp(parameter, edge.parameter_range[0], edge.parameter_range[1]));
              return point ? std::optional(point->position) : std::nullopt;
            }
          }
          break;
        }
      }
    }
  }
  return std::nullopt;
}

static double3 mesh_chain_neighbor(BMVert *end, BMEdge *segment, const double3 &ghost)
{
  BMIter iter;
  BMEdge *edge;
  BMVert *neighbor = nullptr;
  BM_ITER_ELEM (edge, &iter, end, BM_EDGES_OF_VERT) {
    if (edge == segment || !BM_elem_flag_test(edge, BM_ELEM_SELECT) ||
        BM_elem_flag_test(edge, BM_ELEM_HIDDEN))
    {
      continue;
    }
    if (neighbor) {
      return ghost;
    }
    neighbor = BM_edge_other_vert(edge, end);
  }
  return neighbor ? double3(neighbor->co) : ghost;
}

static void mesh_tangent_snapshot(Object &object,
                                  bool uniform,
                                  Geometry &geometry,
                                  Selection &selection)
{
  BMesh *bm = BKE_editmesh_from_object(&object)->bm;
  BM_mesh_elem_index_ensure(bm, BM_VERT | BM_EDGE);
  const double4x4 transform(object.object_to_world());
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!BM_elem_flag_test(edge, BM_ELEM_SELECT) || BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
      continue;
    }
    const double3 a(edge->v1->co), b(edge->v2->co);
    const std::array<double3, 4> points = {mesh_chain_neighbor(edge->v1, edge, 2 * a - b),
                                           a,
                                           b,
                                           mesh_chain_neighbor(edge->v2, edge, 2 * b - a)};
    /* The three-chain tool uses uniform Catmull-Rom. For the two-chain tool, compute
     * centripetal knots in world units to handle nonuniform object scale. */
    std::array<double, 4> knots{0, 1, 2, 3};
    if (!uniform) {
      for (int i = 1; i < 4; i++) {
        const double3 step = math::transform_direction(transform, points[i] - points[i - 1]);
        knots[i] = knots[i - 1] + std::max(1e-8, std::sqrt(math::length(step)));
      }
    }
    const int64_t id = int64_t(BM_elem_index_get(edge)) + 1;
    geometry.curves.append({id, [points, knots](double u) -> std::optional<Point> {
                              const double t = math::interpolate(knots[1], knots[2], u);
                              auto blend = [&](const double3 &p, const double3 &q, int i, int j) {
                                return math::interpolate(
                                    p, q, (t - knots[i]) / (knots[j] - knots[i]));
                              };
                              const double3 a = blend(points[0], points[1], 0, 1);
                              const double3 b = blend(points[1], points[2], 1, 2);
                              const double3 c = blend(points[2], points[3], 2, 3);
                              return Point{blend(blend(a, b, 0, 2), blend(b, c, 1, 3), 1, 2)};
                            }});
    geometry.edges.append(
        {id,
         id,
         {int64_t(BM_elem_index_get(edge->v1)) + 1, int64_t(BM_elem_index_get(edge->v2)) + 1},
         {0, 1}});
    selection.edges.add(id);
  }
}

std::unique_ptr<Source> Source::begin(bContext *C, std::string *error, int mesh_tangent_chains)
{
  auto result = std::make_unique<Source>();
  auto &view = result->source_;
  if (solid_editor::edit_poll(C)) {
    result->analytic_ = solid_editor::Session::begin(C, error);
    if (!result->analytic_)
      return {};
    const auto &snapshot = result->analytic_->source();
    for (const auto &v : snapshot.model->vertices)
      view.geometry_.vertices.append({int64_t(v.id), {v.position.x, v.position.y, v.position.z}});
    for (const auto &e : snapshot.model->edges)
      view.geometry_.edges.append({int64_t(e.id),
                                   int64_t(e.curve),
                                   {int64_t(e.vertices[0]), int64_t(e.vertices[1])},
                                   {std::min(e.start, e.end), std::max(e.start, e.end)}});
    for (const auto &c : snapshot.model->curves) {
      view.geometry_.curves.append({int64_t(c.id), [c](double t) -> std::optional<Point> {
                                      const auto p = solid::evaluate(c, t);
                                      return Point{{p.x, p.y, p.z}};
                                    }});
    }
    for (solid::Id id : snapshot.selection.edges)
      view.selection_.edges.add(int64_t(id));
  }
  else if (mesh_edit_poll(C)) {
    result->mesh_object_ = CTX_data_edit_object(C);
    if (mesh_tangent_chains) {
      mesh_tangent_snapshot(
          *result->mesh_object_, mesh_tangent_chains == 3, view.geometry_, view.selection_);
    }
  }
  else {
    result->legacy_ = nurbs::TopologyPreview::begin(C, error);
    if (!result->legacy_)
      return {};
    const auto &snapshot = result->legacy_->source();
    for (const auto &v : snapshot.geometry().vertices)
      view.geometry_.vertices.append({v.id, double3(v.position)});
    for (const auto &e : snapshot.geometry().edges)
      view.geometry_.edges.append({e.id,
                                   e.curve_id,
                                   {e.vertex_ids[0], e.vertex_ids[1]},
                                   {e.parameter_range[0], e.parameter_range[1]}});
    for (const auto &c : snapshot.geometry().curves) {
      view.geometry_.curves.append({c.id, [curve = &c](double t) -> std::optional<Point> {
                                      const auto p = bke::nurbs::evaluate_curve(*curve, t);
                                      return p ? std::optional<Point>(Point{p->position}) :
                                                 std::nullopt;
                                    }});
    }
    view.selection_.edges = snapshot.selection().edges;
  }
  return result;
}
Object &Source::object() const
{
  if (mesh_object_) {
    return *mesh_object_;
  }
  return analytic_ ? analytic_->object() : legacy_->object();
}
const NurbsGeometry *Source::legacy_geometry() const
{
  return legacy_ ? &legacy_->source().geometry() : nullptr;
}

bool Source::erase_edges(bContext *C, const Span<int64_t> edges, std::string &error)
{
  if (analytic_) {
    const auto &snapshot = analytic_->source();
    solid::Selection erase;
    erase.mode = SCE_SELECT_EDGE;
    erase.edges.assign(edges.begin(), edges.end());
    auto result = solid::delete_elements(*snapshot.model, std::move(erase), solid::DeleteMode::Edges,
                                         &error);
    if (!result) {
      return false;
    }
    result->selection = solid::normalize_selection(result->model, snapshot.selection);
    return analytic_->apply(C, std::move(*result), &error);
  }
  const auto &snapshot = legacy_->source();
  auto result = bke::nurbs::delete_components(snapshot.geometry(), {{}, edges, {}},
                                               bke::nurbs::DeleteMode::Edges, &error);
  if (!result) {
    return false;
  }
  bke::nurbs::TopologyEditResult edit;
  edit.geometry = std::move(result->geometry);
  const auto &selected = snapshot.selection();
  const auto keep = [](const auto &ids, const auto &removed, Vector<int64_t> &surviving) {
    for (const int64_t id : ids) {
      if (!removed.contains(id)) {
        surviving.append(id);
      }
    }
  };
  keep(selected.vertices, result->removed.vertices, edit.vertices);
  keep(selected.edges, result->removed.edges, edit.edges);
  keep(selected.faces, result->removed.faces, edit.faces);
  return legacy_->commit(C, std::move(edit), selected.mode, &error);
}

bool Source::has_transform_selection() const
{
  return analytic_ ? !analytic_->source().selection.vertices.empty() :
                     legacy_ && !legacy_->source().selection().vertices.is_empty();
}

bool Source::supports_transform_preview() const
{
  return analytic_ || id_cast<const blender::Curve *>(object().data)->editnurb->nurbs_edit;
}

bool Source::transform_selection(bContext *C,
                                 const double4x4 &matrix,
                                 const bool preview,
                                 std::string &error)
{
  if (analytic_) {
    solid::Affine affine;
    for (int i = 0; i < 3; i++) {
      affine.columns[i] = {matrix[i].x, matrix[i].y, matrix[i].z};
    }
    affine.translation = {matrix[3].x, matrix[3].y, matrix[3].z};
    const auto &snapshot = analytic_->source();
    auto result = solid::transform_selected(*snapshot.model, snapshot.selection, affine, &error);
    return result && analytic_->apply(C, std::move(*result), &error, true, &affine);
  }
  const auto &snapshot = legacy_->source();
  const auto &selection = snapshot.selection();
  Vector<bke::nurbs::VertexTransform> transforms;
  for (const int64_t id : selection.vertices) {
    transforms.append({id, matrix});
  }
  auto result = bke::nurbs::transform_vertices(snapshot.geometry(), transforms,
                                                std::numeric_limits<double>::max(), &error);
  if (!result) {
    return false;
  }
  bke::nurbs::TopologyEditResult edit;
  edit.geometry = std::move(result->geometry);
  edit.vertices.extend(selection.vertices.begin(), selection.vertices.end());
  edit.edges.extend(selection.edges.begin(), selection.edges.end());
  edit.faces.extend(selection.faces.begin(), selection.faces.end());
  return preview ? legacy_->update_preview(C, std::move(edit), &error) :
                   legacy_->commit(C, std::move(edit), selection.mode, &error);
}

void Source::restore_transform(bContext *C)
{
  if (analytic_) {
    analytic_->restore(C);
  }
  else {
    legacy_->cancel_preview(C, nullptr);
  }
}
std::optional<int64_t> Source::edge_under_cursor(bContext *C, const int mval[2]) const
{
  if (legacy_)
    return nurbs::topology_edge_under_cursor(C, *legacy_, mval, nullptr);
  if (mesh()) {
    return std::nullopt;
  }
  float best = 12;
  std::optional<int64_t> hit;
  const double4x4 transform(object().object_to_world());
  ARegion *region = CTX_wm_region(C);
  for (const Edge &edge : source_.geometry_.edges) {
    const Curve *curve = nullptr;
    for (const Curve &c : source_.geometry_.curves)
      if (c.id == edge.curve_id) {
        curve = &c;
        break;
      }
    if (!curve)
      continue;
    float2 previous;
    bool previous_valid = false;
    for (int i = 0; i <= 64; ++i) {
      const auto p = evaluate_curve(*curve,
                                    edge.parameter_range[0] +
                                        (edge.parameter_range[1] - edge.parameter_range[0]) * i /
                                            64.0);
      float2 screen;
      const bool valid = p && ED_view3d_project_float_global(
                                  region,
                                  float3(math::transform_point(transform, p->position)),
                                  screen,
                                  V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK;
      if (valid && previous_valid) {
        const float2 delta = screen - previous;
        const float t = math::length_squared(delta) > 0 ?
                            std::clamp(math::dot(float2(mval) - previous, delta) /
                                           math::length_squared(delta),
                                       0.0f,
                                       1.0f) :
                            0;
        const float distance = math::distance(float2(mval), previous + delta * t);
        if (distance < best) {
          best = distance;
          hit = edge.id;
        }
      }
      previous = screen;
      previous_valid = valid;
    }
  }
  return hit;
}

static void mesh_cut_enclosed_wire(BMesh *bm, const Span<BMEdge *> wire, const float tolerance)
{
  /* Auto Merge & Split handles boundary intersections. A closed wire contained within
   * one face has no boundary junction, so connect the island before splitting the face. */
  BMFace *target = nullptr;
  float best_distance = tolerance;
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    if (BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
      continue;
    }
    const float3 normal(face->no);
    if (math::length_squared(normal) == 0) {
      continue;
    }
    const float3 origin(BM_FACE_FIRST_LOOP(face)->v->co);
    float distance = 0;
    for (const BMEdge *edge : wire) {
      distance = std::max(distance, std::abs(math::dot(float3(edge->v1->co) - origin, normal)));
      if (distance >= best_distance || !BM_face_point_inside_test(face, edge->v1->co)) {
        break;
      }
      if (edge == wire.last()) {
        target = face;
        best_distance = distance;
      }
    }
  }
  if (!target) {
    return;
  }

  MemArena *arena = BLI_memarena_new(BLI_MEMARENA_STD_BUFSIZE, __func__);
  Vector<BMEdge *> network(wire);
  BMEdge **connected;
  uint connected_size;
  if (BM_face_split_edgenet_connect_islands(
          bm, target, network.data(), network.size(), false, arena, &connected, &connected_size))
  {
    BM_face_split_edgenet(bm, target, connected, connected_size, nullptr);
  }
  BLI_memarena_free(arena);
}

bool mesh_commit(Object &object,
                 Span<double3> points,
                 bool closed,
                 Span<double3> loose_points,
                 Span<MeshContact> contacts,
                 bool weld,
                 bool split_faces,
                 float weld_distance,
                 std::string &error)
{
  if (points.size() < (closed ? 3 : 2)) {
    error = "Place enough distinct points to draw the mesh wire";
    return false;
  }
  const auto valid = [](const double3 &point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
           math::reduce_max(math::abs(point)) <= FLT_MAX;
  };
  for (const int i : points.index_range()) {
    if (!valid(points[i]) ||
        ((i > 0 || closed) &&
         float3(points[i]) == float3(points[(i + points.size() - 1) % points.size()])))
    {
      error = "Adjacent drawing points must be finite and distinct in the mesh";
      return false;
    }
  }
  if (!std::all_of(loose_points.begin(), loose_points.end(), valid)) {
    error = "Invalid ellipse focus coordinates";
    return false;
  }

  BMesh *bm = BKE_editmesh_from_object(&object)->bm;
  Vector<BMEdge *, 3> contact_edges;
  if (!contacts.is_empty()) {
    BM_mesh_elem_table_ensure(bm, BM_EDGE);
    for (const MeshContact &contact : contacts) {
      if (!valid(contact.position) || !std::isfinite(contact.parameter) || contact.parameter < 0 ||
          contact.parameter > 1 || contact.edge_index < 0 || contact.edge_index >= bm->totedge)
      {
        error = "Invalid mesh tangency contact";
        return false;
      }
      BMEdge *edge = BM_edge_at_index(bm, contact.edge_index);
      if (!BM_elem_flag_test(edge, BM_ELEM_SELECT) || BM_elem_flag_test(edge, BM_ELEM_HIDDEN) ||
          contact_edges.contains(edge))
      {
        error = "The tangent source edges changed during drawing";
        return false;
      }
      contact_edges.append(edge);
    }
  }

  BM_mesh_elem_hflag_disable_all(bm, BM_VERT | BM_EDGE | BM_FACE, BM_ELEM_SELECT, false);
  BM_select_history_clear(bm);
  BM_mesh_active_face_set(bm, nullptr);
  for (const int i : contacts.index_range()) {
    BMEdge *edge = contact_edges[i];
    const MeshContact &contact = contacts[i];
    if (contact.parameter > 1e-7 && contact.parameter < 1.0 - 1e-7) {
      /* Keep the source segments and their custom data, adding a vertex at the
       * calculated smooth contact. Auto Weld can then join it to the circle. */
      BMEdge *split_edge;
      BMVert *vertex = BM_edge_split(bm, edge, edge->v1, &split_edge, float(contact.parameter));
      const float3 position(contact.position);
      std::copy_n(&position.x, 3, vertex->co);
    }
  }
  auto add_point = [&](const double3 &point) {
    const float3 position(point);
    BMVert *vertex = BM_vert_create(bm, position, nullptr, BM_CREATE_NOP);
    BM_vert_select_set(bm, vertex, true);
    return vertex;
  };
  BMVert *first = add_point(points.first()), *prev = first;
  Vector<BMEdge *> wire;
  auto add_edge = [&](BMVert *a, BMVert *b) {
    BMEdge *edge = BM_edge_create(bm, a, b, nullptr, BM_CREATE_NOP);
    BM_edge_select_set(bm, edge, true);
    wire.append(edge);
  };
  for (const double3 &point : points.drop_front(1)) {
    BMVert *vertex = add_point(point);
    add_edge(prev, vertex);
    prev = vertex;
  }
  if (closed) {
    add_edge(prev, first);
  }
  if (weld) {
    const bool joined = EDBM_automerge_and_split(
        &object, true, split_faces, false, BM_ELEM_SELECT, weld_distance);
    if (!joined && split_faces && closed) {
      mesh_cut_enclosed_wire(bm, wire, weld_distance);
    }
  }
  for (const double3 &point : loose_points) {
    add_point(point);
  }
  BM_mesh_elem_hflag_disable_all(bm, BM_VERT | BM_EDGE | BM_FACE, BM_ELEM_SELECT, false);

  EDBMUpdate_Params update{};
  update.calc_looptris = true;
  update.calc_normals = true;
  update.is_destructive = true;
  EDBM_update(id_cast<Mesh *>(object.data), &update);
  return true;
}
}  // namespace blender::ed::exact_drawing
