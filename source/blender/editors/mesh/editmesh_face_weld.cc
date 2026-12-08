/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <memory>

#include "BLI_delaunay_2d.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix.hh"
#include "BLI_memarena.h"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"

#include "BKE_context.hh"
#include "BKE_editmesh.hh"
#include "BKE_report.hh"

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"

#include "ED_mesh.hh"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

using meshintersect::CDT_input;
using meshintersect::CDT_result;
using OwnedBMesh = std::unique_ptr<BMesh, decltype(&BM_mesh_free)>;

struct Plane {
  double3 origin;
  double3 normal;
  double3 x;
  double3 y;
  double3x3 world;
  double3x3 inverse;
  Vector<BMVert *> verts;
  Vector<BMEdge *> edges;
  Vector<double2> boundary;
  double epsilon;

  double3 coordinates(const BMVert &vert) const
  {
    const double3 delta = world * double3(float3(vert.co)) - origin;
    return {math::dot(delta, x), math::dot(delta, y), math::dot(delta, normal)};
  }

  float3 local(const double2 point) const
  {
    return float3(inverse * (origin + x * point.x + y * point.y));
  }
};

static double cross_2d(const double2 a, const double2 b)
{
  return a.x * b.y - a.y * b.x;
}

static double segment_factor(const double2 point, const double2 a, const double2 b)
{
  return math::dot(point - a, b - a) / math::length_squared(b - a);
}

static bool receiver_plane(BMFace &face,
                           const double3x3 &world,
                           const double3x3 &inverse,
                           const double radius,
                           Plane &plane)
{
  plane.world = world;
  plane.inverse = inverse;
  plane.origin = world * double3(float3(BM_FACE_FIRST_LOOP(&face)->v->co));
  Vector<double3> points;
  BMIter iter;
  BMLoop *loop;
  BM_ITER_ELEM (loop, &iter, &face, BM_LOOPS_OF_FACE) {
    plane.verts.append(loop->v);
    plane.edges.append(loop->e);
    points.append(world * double3(float3(loop->v->co)) - plane.origin);
  }

  double3 normal(0);
  double extent = 0;
  for (const int i : points.index_range()) {
    normal += math::cross(points[i], points[(i + 1) % points.size()]);
    extent = std::max(extent, math::length(points[i]));
  }
  plane.epsilon = std::max(1e-10, extent * 1e-8);
  if (math::length(normal) <= plane.epsilon * extent) {
    return false;
  }
  plane.normal = math::normalize(normal);
  plane.x = math::normalize(points[1] - plane.normal * math::dot(points[1], plane.normal));
  plane.y = math::cross(plane.normal, plane.x);
  if (math::length_squared(plane.x) == 0) {
    return false;
  }
  for (const double3 &point : points) {
    if (std::abs(math::dot(point, plane.normal)) >
        std::max(plane.epsilon, std::min(radius, extent * 1e-6)))
    {
      return false;
    }
    plane.boundary.append({math::dot(point, plane.x), math::dot(point, plane.y)});
  }
  for (const int i : plane.boundary.index_range()) {
    if (math::distance(plane.boundary[i], plane.boundary[(i + 1) % plane.boundary.size()]) <=
        plane.epsilon)
    {
      return false;
    }
  }
  return true;
}

/** Project onto the receiver, snapping to its boundary only within the world-space radius. */
static double2 project_source(const Plane &plane, const double3 point, const double radius)
{
  const double2 projected(point.x, point.y);
  double distance = radius * radius - point.z * point.z;
  double2 best = projected;
  for (const int i : plane.boundary.index_range()) {
    const double2 a = plane.boundary[i];
    const double2 b = plane.boundary[(i + 1) % plane.boundary.size()];
    const double t = std::clamp(segment_factor(projected, a, b), 0.0, 1.0);
    const double2 candidate = math::interpolate(a, b, t);
    const double d = math::distance_squared(projected, candidate);
    if (d < distance) {
      best = candidate;
      distance = d;
    }
  }
  return best;
}

static bool inside_boundary(const Plane &plane, const double2 point)
{
  bool inside = false;
  for (const int i : plane.boundary.index_range()) {
    const double2 a = plane.boundary[i];
    const double2 b = plane.boundary[(i + 1) % plane.boundary.size()];
    const double t = std::clamp(segment_factor(point, a, b), 0.0, 1.0);
    if (math::distance(point, math::interpolate(a, b, t)) <= plane.epsilon) {
      return true;
    }
    if ((a.y > point.y) != (b.y > point.y) &&
        point.x < a.x + (point.y - a.y) * (b.x - a.x) / (b.y - a.y))
    {
      inside = !inside;
    }
  }
  return inside;
}

static bool contains_face(const Plane &plane, BMFace &face, const double radius)
{
  Vector<double2> points;
  BMIter iter;
  BMVert *vert;
  BM_ITER_ELEM (vert, &iter, &face, BM_VERTS_OF_FACE) {
    const double3 co = plane.coordinates(*vert);
    if (std::abs(co.z) > std::max(radius, plane.epsilon)) {
      return false;
    }
    const double2 p = project_source(plane, co, radius);
    if (!inside_boundary(plane, p)) {
      return false;
    }
    points.append(p);
  }

  double area = 0;
  for (const int i : points.index_range()) {
    const double2 a = points[i];
    const double2 b = points[(i + 1) % points.size()];
    area += cross_2d(a, b);
    Vector<double> parameters{0.0, 1.0};
    /* On a concave face, endpoints inside the border do not imply the whole edge is inside. */
    for (const int j : plane.boundary.index_range()) {
      const double2 c = plane.boundary[j];
      const double2 d = plane.boundary[(j + 1) % plane.boundary.size()];
      const double denominator = cross_2d(b - a, d - c);
      if (std::abs(denominator) <= plane.epsilon * plane.epsilon) {
        continue;
      }
      const double t = cross_2d(c - a, d - c) / denominator;
      const double u = cross_2d(c - a, b - a) / denominator;
      if (t > 0 && t < 1 && u >= 0 && u <= 1) {
        parameters.append(t);
      }
    }
    std::sort(parameters.begin(), parameters.end());
    for (int j = 1; j < parameters.size(); j++) {
      if (!inside_boundary(plane,
                           math::interpolate(a, b, (parameters[j - 1] + parameters[j]) * 0.5)))
      {
        return false;
      }
    }
  }
  return std::abs(area) > plane.epsilon * plane.epsilon;
}

struct Imprint {
  Plane plane;
  Vector<BMFace *> sources;
  Vector<BMEdge *> cutters;
};

struct Interval {
  int a;
  int b;
};

static void join_weld_vertices(BMesh &bm, const Map<BMVert *, BMVert *> &targets)
{
  if (targets.is_empty()) {
    return;
  }
  BMOperator weld;
  BMO_op_init(&bm, &weld, BMO_FLAG_DEFAULTS, "weld_verts");
  BMOpSlot *slot = BMO_slot_get(weld.slots_in, "targetmap");
  for (auto item : targets.items()) {
    if (item.key != item.value) {
      BMO_slot_map_elem_insert(&weld, slot, item.key, item.value);
    }
  }
  BMO_op_exec(&bm, &weld);
  BMO_op_finish(&bm, &weld);
}

/** Shard the original cutter at the imprint vertices. Keep its portions outside the receiver. */
static void consume_cutter(BMesh &bm,
                           BMEdge &edge,
                           const double2 a,
                           const double2 b,
                           const Span<Interval> intervals,
                           const CDT_result<double> &cdt,
                           const Span<BMVert *> result_verts,
                           const Set<BMVert *> &receiving,
                           Map<BMVert *, BMVert *> &targets)
{
  struct Event {
    double t;
    int vertex;
    int enter;
  };
  Vector<Event> events;
  for (const Interval interval : intervals) {
    const double a_t = std::clamp(segment_factor(cdt.vert[interval.a], a, b), 0.0, 1.0);
    const double b_t = std::clamp(segment_factor(cdt.vert[interval.b], a, b), 0.0, 1.0);
    const bool reversed = b_t < a_t;
    events.append({std::min(a_t, b_t), reversed ? interval.b : interval.a, 1});
    events.append({std::max(a_t, b_t), reversed ? interval.a : interval.b, -1});
  }
  std::sort(
      events.begin(), events.end(), [](const Event &a, const Event &b) { return a.t < b.t; });
  BMVert *left = edge.v1;
  BMVert *right = edge.v2;
  double previous = 0;
  int covered = 0;
  Vector<BMEdge *> obsolete;
  for (int i = 0; i < events.size();) {
    const Event event = events[i];
    BMVert *vert = left;
    if (event.t >= 1.0 - 1e-8) {
      vert = right;
      if (covered) {
        obsolete.append(&edge);
      }
    }
    else if (event.t > previous + 1e-8) {
      BMEdge *fragment = nullptr;
      vert = BM_edge_split(
          &bm, &edge, left, &fragment, float((event.t - previous) / (1 - previous)));
      if (covered) {
        obsolete.append(fragment);
      }
      left = vert;
      previous = event.t;
    }
    if (!receiving.contains(vert)) {
      targets.add(vert, result_verts[event.vertex]);
    }
    do {
      covered += events[i++].enter;
    } while (i < events.size() && events[i].t - event.t < 1e-8);
  }
  for (BMEdge *fragment : obsolete) {
    if (BM_edge_is_wire(fragment)) {
      BM_edge_kill(&bm, fragment);
    }
  }
}

static bool imprint_face(
    BMesh &bm, BMFace &face, const Imprint &job, const double radius, const bool use_triangles)
{
  const Plane &plane = job.plane;
  Vector<double2> points = plane.boundary;
  Vector<std::pair<int, int>> edges;
  for (const int i : plane.boundary.index_range()) {
    edges.append({i, int((i + 1) % plane.boundary.size())});
  }
  const int border_size = edges.size();
  Map<BMVert *, int> vertex_ids;
  for (const int i : plane.verts.index_range()) {
    vertex_ids.add_new(plane.verts[i], i);
  }
  const auto vertex_id = [&](BMVert *vert) {
    return vertex_ids.lookup_or_add_cb(vert, [&] {
      const int id = points.size();
      points.append(project_source(plane, plane.coordinates(*vert), radius));
      return id;
    });
  };
  for (BMEdge *edge : job.cutters) {
    edges.append({vertex_id(edge->v1), vertex_id(edge->v2)});
  }

  CDT_input<double> input;
  input.vert = Array<double2>(points.as_span());
  input.edge = Array<std::pair<int, int>>(edges.as_span());
  input.face.reinitialize(1);
  for (const int i : plane.verts.index_range()) {
    input.face[0].append(i);
  }
  input.epsilon = plane.epsilon;
  const CDT_result<double> cdt = meshintersect::delaunay_2d_calc(input, CDT_INSIDE);

  Set<OrderedEdge> inside;
  for (const int i : cdt.face.index_range()) {
    if (!cdt.face_orig[i].as_span().contains(0)) {
      continue;
    }
    const Vector<int> &polygon = cdt.face[i];
    for (const int corner : polygon.index_range()) {
      inside.add(OrderedEdge(polygon[corner], polygon[(corner + 1) % polygon.size()]));
    }
  }

  Array<Vector<Interval>> used(job.cutters.size());
  Array<int> boundary(cdt.vert.size(), -1);
  Vector<std::pair<int, int>> net_plan;
  Array<bool> needed(cdt.vert.size(), false);
  int constraint_count = 0;
  for (const int i : cdt.edge.index_range()) {
    const auto [a, b] = cdt.edge[i];
    if (!inside.contains(OrderedEdge(a, b))) {
      continue;
    }
    bool on_boundary = false;
    bool cutter = false;
    for (const uint32_t id : cdt.edge_orig[i]) {
      if (id < uint32_t(border_size)) {
        boundary[a] = boundary[b] = int(id);
        on_boundary = true;
      }
      else if (id < uint32_t(edges.size())) {
        used[id - border_size].append({a, b});
        cutter = true;
      }
    }
    if (cutter) {
      constraint_count++;
    }
    if (cutter || use_triangles || on_boundary) {
      needed[a] = needed[b] = true;
    }
    if (!on_boundary && (cutter || use_triangles)) {
      net_plan.append({a, b});
    }
  }
  if (!constraint_count) {
    return false;
  }

  Array<BMVert *> verts(cdt.vert.size(), nullptr);
  Array<Vector<std::pair<double, int>>> splits(border_size);
  for (const int i : needed.index_range()) {
    if (!needed[i]) {
      continue;
    }
    for (const uint32_t id : cdt.vert_orig[i]) {
      if (id < uint32_t(border_size)) {
        if (verts[i] && verts[i] != plane.verts[id]) {
          return false;
        }
        verts[i] = plane.verts[id];
      }
    }
    if (!verts[i] && boundary[i] >= 0) {
      const int edge = boundary[i];
      const double t = segment_factor(
          cdt.vert[i], plane.boundary[edge], plane.boundary[(edge + 1) % border_size]);
      splits[edge].append({t, i});
    }
  }

  for (const int i : splits.index_range()) {
    BMVert *left = plane.verts[i];
    double previous = 0;
    std::sort(splits[i].begin(), splits[i].end());
    for (const auto &[factor, index] : splits[i]) {
      if (factor <= previous || factor >= 1) {
        return false;
      }
      left = BM_edge_split(
          &bm, plane.edges[i], left, nullptr, float((factor - previous) / (1 - previous)));
      verts[index] = left;
      previous = factor;
    }
  }
  for (const int i : needed.index_range()) {
    if (needed[i] && !verts[i]) {
      verts[i] = BM_vert_create(&bm, plane.local(cdt.vert[i]), nullptr, BM_CREATE_NOP);
      BM_vert_interp_from_face(&bm, verts[i], &face);
    }
  }

  Vector<BMEdge *> net;
  Set<BMEdge *> boundary_edges;
  for (BMEdge *edge : plane.edges) {
    boundary_edges.add(edge);
  }
  for (const auto &[a, b] : net_plan) {
    if (verts[a] == verts[b]) {
      return false;
    }
    BMEdge *edge = BM_edge_create(&bm, verts[a], verts[b], nullptr, BM_CREATE_NO_DOUBLE);
    net.append(edge);
  }

  Vector<BMFace *> result;
  if (net.is_empty()) {
    result.append(&face);
  }
  else {
    const auto free_arena = [](MemArena *arena) { BLI_memarena_free(arena); };
    std::unique_ptr<MemArena, decltype(free_arena)> arena(
        BLI_memarena_new(BLI_MEMARENA_STD_BUFSIZE, __func__), free_arena);
    BMEdge **connected = net.data();
    uint count = uint(net.size());
    BMEdge **additional = nullptr;
    uint additional_count = 0;
    if (!use_triangles &&
        BM_face_split_edgenet_connect_islands(
            &bm, &face, connected, count, true, arena.get(), &additional, &additional_count))
    {
      connected = additional;
      count = additional_count;
    }
    const float target_area = BM_face_calc_area(&face);
    if (!BM_face_split_edgenet(&bm, &face, connected, count, &result) || result.is_empty()) {
      return false;
    }
    double area = 0;
    for (BMFace *piece : result) {
      area += BM_face_calc_area(piece);
    }
    if (std::abs(area - target_area) > std::max(1e-12, double(target_area) * 1e-5)) {
      return false;
    }
  }

  const Set<BMFace *> result_faces(result.as_span());
  Set<BMEdge *> imprint_edges;
  for (const Vector<Interval> &segments : used) {
    for (const Interval interval : segments) {
      BMEdge *edge = BM_edge_exists(verts[interval.a], verts[interval.b]);
      if (!edge) {
        return false;
      }
      BMIter iter;
      BMFace *adjacent;
      bool attached = false;
      BM_ITER_ELEM (adjacent, &iter, edge, BM_FACES_OF_EDGE) {
        if (result_faces.contains(adjacent)) {
          attached = true;
          break;
        }
      }
      if (!attached) {
        return false;
      }
      imprint_edges.add(edge);
    }
  }

  for (BMFace *source : job.sources) {
    BM_face_kill(&bm, source);
  }
  Set<BMVert *> receiving;
  for (BMVert *vert : verts) {
    if (vert) {
      receiving.add(vert);
    }
  }
  Map<BMVert *, BMVert *> targets;
  for (const int i : job.cutters.index_range()) {
    BMEdge *edge = job.cutters[i];
    if (!used[i].is_empty() && !boundary_edges.contains(edge) && !imprint_edges.contains(edge)) {
      const auto [a, b] = edges[border_size + i];
      consume_cutter(bm, *edge, points[a], points[b], used[i], cdt, verts, receiving, targets);
    }
  }
  join_weld_vertices(bm, targets);
  return true;
}

static bool run_imprints(BMesh &bm,
                         const double3x3 &world,
                         const double3x3 &inverse,
                         const double radius,
                         const bool use_triangles)
{
  Vector<BMFace *> faces;
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    if (BM_elem_flag_test(face, BM_ELEM_SELECT) && !BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
      faces.append(face);
    }
  }
  if (faces.is_empty()) {
    return false;
  }

  /* Keep the add-on's largest-face preference, but assign only sources contained by a receiver. */
  std::stable_sort(faces.begin(), faces.end(), [](BMFace *a, BMFace *b) {
    return BM_face_calc_area(a) > BM_face_calc_area(b);
  });
  Set<BMFace *> consumed;
  bool changed = false;
  for (const int i : faces.index_range()) {
    BMFace *target = faces[i];
    if (consumed.contains(target)) {
      continue;
    }
    Imprint job;
    if (!receiver_plane(*target, world, inverse, radius, job.plane)) {
      continue;
    }
    Set<BMEdge *> cutters;
    if (faces.size() == 1) {
      BMEdge *edge;
      BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
        if (BM_elem_flag_test(edge, BM_ELEM_SELECT) && !BM_elem_flag_test(edge, BM_ELEM_HIDDEN) &&
            !BM_edge_in_face(edge, target) &&
            std::max(std::abs(job.plane.coordinates(*edge->v1).z),
                     std::abs(job.plane.coordinates(*edge->v2).z)) <=
                std::max(radius, job.plane.epsilon))
        {
          cutters.add(edge);
        }
      }
    }
    else {
      for (BMFace *source : faces.as_span().drop_front(i + 1)) {
        if (!consumed.contains(source) && contains_face(job.plane, *source, radius)) {
          job.sources.append(source);
          consumed.add(source);
          BMEdge *edge;
          BM_ITER_ELEM (edge, &iter, source, BM_EDGES_OF_FACE) {
            cutters.add(edge);
          }
        }
      }
    }
    if (cutters.is_empty()) {
      continue;
    }
    for (BMEdge *edge : cutters) {
      job.cutters.append(edge);
    }
    if (!imprint_face(bm, *target, job, radius, use_triangles)) {
      return false;
    }
    changed = true;
  }
  return changed;
}

}  // namespace

wmOperatorStatus edbm_face_weld_exec(bContext *C, wmOperator *op)
{
  Object &object = *CTX_data_edit_object(C);
  Mesh *mesh = id_cast<Mesh *>(object.data);
  BMEditMesh *em = BKE_editmesh_from_object(&object);
  const double3x3 world(float3x3(object.object_to_world()));
  bool invertible;
  const double3x3 inverse = math::invert(world, invertible);
  if (!invertible) {
    BKE_report(op->reports, RPT_WARNING, "Face Weld needs a mesh with nonzero object scale");
    return OPERATOR_CANCELLED;
  }
  const double radius = RNA_float_get(op->ptr, "search_radius");
  OwnedBMesh staged(BM_mesh_copy(em->bm), BM_mesh_free);
  if (!run_imprints(*staged, world, inverse, radius, false)) {
    /* Interior open lines may need extra edges before the cut forms valid faces. */
    staged.reset(BM_mesh_copy(em->bm));
    if (!run_imprints(*staged, world, inverse, radius, true)) {
      BKE_report(op->reports, RPT_WARNING, "Select a flat face and overlapping edges or faces");
      return OPERATOR_CANCELLED;
    }
  }

  BM_mesh_free(em->bm);
  em->bm = staged.release();
  BM_select_history_validate(em->bm);
  EDBM_selectmode_flush(em);
  EDBMUpdate_Params update{};
  update.calc_normals = update.calc_looptris = update.is_destructive = true;
  EDBM_update(mesh, &update);
  return OPERATOR_FINISHED;
}

void MESH_OT_face_weld(wmOperatorType *ot)
{
  ot->name = "Face Weld";
  ot->description = "Weld the prepared edges or enclosed faces into the receiving face";
  ot->idname = "MESH_OT_face_weld";
  ot->poll = edbm_weld_tools_poll;
  ot->exec = edbm_face_weld_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_distance(ot->srna,
                         "search_radius",
                         0.0001f,
                         0.0f,
                         FLT_MAX,
                         "Search Radius",
                         "Maximum world-space distance for a weld",
                         0.0f,
                         0.01f);
}

}  // namespace blender
