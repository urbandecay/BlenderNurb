/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "MEM_guardedalloc.h"

#include "BLI_disjoint_set.hh"
#include "BLI_listbase.h"
#include "BLI_math_boolean.hh"

#include "BKE_nurbs_geometry.hh"
#include "BKE_nurbs_selection.hh"
#include "SOL_unify.hh"
#include "exact_predicates.hh"
#include "nurbs_solid_geometry.hh"
#include "spline_sweep.hh"

namespace blender::bke::nurbs {

static Map<int64_t, int64_t> patch_representatives(const Span<int64_t> ids,
                                                   const Span<std::pair<int, int>> joins)
{
  DisjointSet<int> patches(ids.size());
  for (const auto &[a, b] : joins) {
    patches.join(a, b);
  }
  Vector<int64_t> first(ids.size(), std::numeric_limits<int64_t>::max());
  for (const int i : ids.index_range()) {
    auto &representative = first[patches.find_root(i)];
    representative = std::min(representative, ids[i]);
  }
  Map<int64_t, int64_t> result;
  for (const int i : ids.index_range()) {
    result.add_new(ids[i], first[patches.find_root(i)]);
  }
  return result;
}

/** Collinearity on every coordinate projection, with the station strictly inside the run. */
static bool straight_station(const double3 first, const double3 center, const double3 last)
{
  bool between = false;
  for (int i = 0; i < 3; i++) {
    const int j = (i + 1) % 3;
    between |= std::min(first[i], last[i]) < center[i] && center[i] < std::max(first[i], last[i]);
    if (orient2d({first[i], first[j]}, {center[i], center[j]}, {last[i], last[j]}) != 0) {
      return false;
    }
  }
  return between;
}

/** Accept a generated strip join only when both supports extend the same conic in opposite
 * axial directions, using the full profile row as their shared trim. */
static bool same_swept_bevel(const NurbsSurfaceGeometry &a,
                             const NurbsSurfaceGeometry &b,
                             const NurbsCurveGeometry &a_trim,
                             const NurbsCurveGeometry &b_trim)
{
  const auto boundary = [](const NurbsSurfaceGeometry &surface,
                           const NurbsCurveGeometry &trim) -> std::optional<std::pair<int, bool>> {
    if (surface.order_u != 3 || surface.points_u != 3 || surface.order_v != 2 ||
        surface.points_v != 2 || surface.knots_u_num != 6 || surface.knots_v_num != 4 ||
        trim.order != 2 || trim.points_num != 2 || trim.points[0].weight <= 0 ||
        trim.points[0].weight != trim.points[1].weight)
    {
      return std::nullopt;
    }
    const double u0 = surface.knots_u[0], u1 = surface.knots_u[5];
    const double v0 = surface.knots_v[0], v1 = surface.knots_v[3];
    const double first = trim.points[0].position[0], last = trim.points[1].position[0];
    const double v = trim.points[0].position[1];
    if (surface.knots_u[1] != u0 || surface.knots_u[2] != u0 || surface.knots_u[3] != u1 ||
        surface.knots_u[4] != u1 || surface.knots_v[1] != v0 || surface.knots_v[2] != v1 ||
        v != trim.points[1].position[1] || (v != v0 && v != v1) || std::min(first, last) != u0 ||
        std::max(first, last) != u1)
    {
      return std::nullopt;
    }
    return std::pair{v == v0 ? 0 : 3, first > last};
  };
  const auto a_row = boundary(a, a_trim), b_row = boundary(b, b_trim);
  if (!a_row || !b_row) {
    return false;
  }
  const auto [a_start, a_reverse] = *a_row;
  const auto [b_start, b_reverse] = *b_row;
  const double3 center(a.points[a_start + (a_reverse ? 2 : 0)].position);
  const double3 first(a.points[3 - a_start + (a_reverse ? 2 : 0)].position);
  const double3 last(b.points[3 - b_start + (b_reverse ? 2 : 0)].position);
  if (!straight_station(first, center, last)) {
    return false;
  }
  bool regular = false;
  for (int i = 0; i < 3; i++) {
    const int ai = a_reverse ? 2 - i : i, bi = b_reverse ? 2 - i : i;
    const auto &ap = a.points[a_start + ai], &bp = b.points[b_start + bi];
    const auto &aq = a.points[3 - a_start + ai], &bq = b.points[3 - b_start + bi];
    if (ap.weight <= 0 || ap.weight != bp.weight || ap.weight != aq.weight ||
        ap.weight != bq.weight || double3(ap.position) != double3(bp.position))
    {
      return false;
    }
    for (int axis = 0; axis < 3; axis++) {
      using solid::detail::exact::product_sum_sign;
      if (product_sum_sign(
              {{aq.position[axis]}, {-ap.position[axis]}, {-first[axis]}, {center[axis]}}) != 0 ||
          product_sum_sign(
              {{bq.position[axis]}, {-bp.position[axis]}, {-last[axis]}, {center[axis]}}) != 0)
      {
        return false;
      }
      const int other = (axis + 1) % 3;
      regular |= orient2d({first[axis], first[other]},
                          {center[axis], center[other]},
                          {ap.position[axis], ap.position[other]}) != 0;
    }
  }
  return regular;
}

FacePatchGroups face_patch_groups(const NurbsGeometry &geometry, const TopologyIndex &index)
{
  FacePatchGroups groups;
  Map<int64_t, const NurbsSurfaceGeometry *> supports;
  Map<int64_t, const NurbsCurveGeometry *> trims;
  Map<int64_t, std::optional<solid::Surface>> surfaces;
  Map<int64_t, int> slots;
  Vector<int64_t> faces;
  Vector<std::pair<int, int>> joins;
  const auto support = [&](const int64_t id) -> const NurbsSurfaceGeometry & {
    if (supports.is_empty()) {
      for (const NurbsSurfaceGeometry &surface : geometry.surfaces) {
        supports.add_new(surface.id, &surface);
      }
    }
    return *supports.lookup(id);
  };
  const auto native_support = [&](const int64_t id) -> std::optional<solid::Surface> {
    return surfaces.lookup_or_add_cb(id, [&]() -> std::optional<solid::Surface> {
      try {
        return detail::solid_surface(support(id));
      }
      catch (const std::runtime_error &) {
        return std::nullopt;
      }
    });
  };
  const auto trim = [&](const int64_t id) -> const NurbsCurveGeometry & {
    if (trims.is_empty()) {
      for (const NurbsCurveGeometry &curve : geometry.curves) {
        if (curve.dimension == 2) {
          trims.add_new(curve.id, &curve);
        }
      }
    }
    return *trims.lookup(id);
  };
  const auto slot = [&](const int64_t id) {
    return slots.lookup_or_add_cb(id, [&]() { return int(faces.append_and_get_index(id)); });
  };
  for (const NurbsTopologyEdge &edge : geometry.edges) {
    const auto uses = index.uses_for_edge(edge.id);
    if (uses.size() != 2 || uses[0].face_id == uses[1].face_id) {
      continue;
    }
    const int flag = uses[0].use->flag & uses[1].use->flag;
    if (!(flag & (NURBS_EDGE_USE_BOOLEAN_PATCH_SEAM | NURBS_EDGE_USE_BOOLEAN_BEVEL_SEAM))) {
      continue;
    }
    const auto &a = *index.face(uses[0].face_id);
    const auto &b = *index.face(uses[1].face_id);
    if (a.material_index != b.material_index ||
        a.orientation * (uses[0].use->reversed ? -1 : 1) ==
            b.orientation * (uses[1].use->reversed ? -1 : 1))
    {
      continue;
    }
    if (flag & NURBS_EDGE_USE_BOOLEAN_BEVEL_SEAM) {
      if (same_swept_bevel(support(a.surface_id),
                           support(b.surface_id),
                           trim(uses[0].use->pcurve_id),
                           trim(uses[1].use->pcurve_id)))
      {
        joins.append({slot(a.id), slot(b.id)});
        groups.seams.add(edge.id);
      }
      continue;
    }
    const auto sa = native_support(a.surface_id), sb = native_support(b.surface_id);
    if (!sa || !sb) {
      continue;
    }
    const bool planar = solid::boolean_same_planar_support(*sa, *sb) &&
                        dot(cross(sa->u, sa->v) * a.orientation,
                            cross(sb->u, sb->v) * b.orientation) > 0;
    const bool swept = sa->kind == solid::SurfaceKind::BSpline &&
                       sb->kind == solid::SurfaceKind::BSpline && a.orientation == b.orientation &&
                       solid::detail::same_spline_sweep_station(
                           *sa, detail::solid_curve(trim(uses[0].use->pcurve_id)),
                           *sb, detail::solid_curve(trim(uses[1].use->pcurve_id)));
    if (planar || swept) {
      joins.append({slot(a.id), slot(b.id)});
      groups.seams.add(edge.id);
    }
  }
  groups.representative = patch_representatives(faces, joins);
  return groups;
}

EdgePatchGroups edge_patch_groups(const NurbsGeometry &geometry,
                                  const TopologyIndex &index,
                                  const FacePatchGroups &faces)
{
  EdgePatchGroups groups;
  if (faces.seams.is_empty()) {
    return groups;
  }
  Map<int64_t, const NurbsCurveGeometry *> curves;
  for (const NurbsCurveGeometry &curve : geometry.curves) {
    curves.add_new(curve.id, &curve);
  }
  Set<int64_t> candidates;
  for (const int64_t id : faces.seams) {
    candidates.add_multiple(Span(index.edge(id)->vertex_ids, 2));
  }
  Map<int64_t, int> slots;
  Vector<int64_t> edges;
  Vector<std::pair<int, int>> joins;
  const auto slot = [&](const int64_t id) {
    return slots.lookup_or_add_cb(id, [&]() { return int(edges.append_and_get_index(id)); });
  };
  const auto sides = [&](const int64_t edge) -> std::array<int64_t, 2> {
    const auto uses = index.uses_for_edge(edge);
    if (uses.size() != 2) {
      return {};
    }
    auto pair = std::array{faces.face_id(uses[0].face_id), faces.face_id(uses[1].face_id)};
    std::ranges::sort(pair);
    return pair[0] != pair[1] ? pair : std::array<int64_t, 2>{};
  };
  for (const int64_t vertex : candidates) {
    Vector<int64_t, 2> boundaries;
    for (const int64_t edge : index.edges_for_vertex(vertex)) {
      if (!faces.seams.contains(edge)) {
        boundaries.append(edge);
      }
    }
    if (boundaries.is_empty()) {
      groups.interior_vertices.add(vertex);
    }
    if (boundaries.size() != 2) {
      continue;
    }
    const auto pair = sides(boundaries[0]);
    if (!pair[0] || pair != sides(boundaries[1])) {
      continue;
    }
    const auto endpoint = [&](const int64_t id) -> std::optional<double3> {
      const auto &edge = *index.edge(id);
      const auto &curve = *curves.lookup(edge.curve_id);
      if (curve.order != 2 || curve.points_num != 2 || curve.knots_num != 4 ||
          curve.points[0].weight <= 0 || curve.points[0].weight != curve.points[1].weight ||
          curve.knots[0] != edge.parameter_range[0] || curve.knots[1] != edge.parameter_range[0] ||
          curve.knots[2] != edge.parameter_range[1] || curve.knots[3] != edge.parameter_range[1] ||
          double3(curve.points[0].position) !=
              double3(index.vertex(edge.vertex_ids[0])->position) ||
          double3(curve.points[1].position) != double3(index.vertex(edge.vertex_ids[1])->position))
      {
        return std::nullopt;
      }
      return double3(
          index.vertex(edge.vertex_ids[edge.vertex_ids[0] == vertex ? 1 : 0])->position);
    };
    const auto first = endpoint(boundaries[0]), last = endpoint(boundaries[1]);
    if (!first || !last) {
      continue;
    }
    if (straight_station(*first, double3(index.vertex(vertex)->position), *last)) {
      groups.junctions.add(vertex);
      joins.append({slot(boundaries[0]), slot(boundaries[1])});
    }
  }
  groups.representative = patch_representatives(edges, joins);
  for (const auto item : groups.representative.items()) {
    for (const int64_t vertex : index.edge(item.key)->vertex_ids) {
      if (!groups.junctions.contains(vertex)) {
        groups.endpoints.lookup_or_add_default(item.value).append(vertex);
      }
    }
  }
  return groups;
}

bool control_point_selection_validate(const NurbsGeometry &geometry,
                                      const SelectionState &selection,
                                      std::string *r_error)
{
  Map<int64_t, const NurbsCurveGeometry *> supports;
  if (selection.control_points.size() > 1) {
    for (const auto &curve : geometry.curves) {
      supports.lookup_or_add(curve.id, &curve);
    }
  }
  for (const auto &point : selection.control_points) {
    const NurbsCurveGeometry *support = nullptr;
    if (selection.control_points.size() > 1) {
      support = supports.lookup_default(point.curve_id, nullptr);
    }
    else {
      for (const auto &curve : geometry.curves) {
        if (curve.id == point.curve_id) {
          support = &curve;
          break;
        }
      }
    }
    if (!support || support->dimension != 3 || point.point_index < 0 ||
        point.point_index >= support->points_num)
    {
      if (r_error) {
        *r_error = "NURBS selection references an unavailable control point";
      }
      return false;
    }
  }
  if (selection.active_control_point &&
      !selection.control_points.contains(*selection.active_control_point))
  {
    if (r_error) {
      *r_error = "The active NURBS control point is not selected";
    }
    return false;
  }
  return true;
}

std::optional<Vector<double3>> selection_positions(const NurbsGeometry &geometry,
                                                   const SelectionState &selection,
                                                   std::string *r_error)
{
  const auto selected = selection_flush(geometry, selection, selection.mode, r_error);
  if (!selected) {
    return std::nullopt;
  }
  Vector<double3> positions;
  for (const auto &point : selected->control_points) {
    for (const auto &curve : geometry.curves) {
      if (curve.id == point.curve_id) {
        positions.append(double3(curve.points[point.point_index].position));
        break;
      }
    }
  }
  positions.reserve(selected->vertices.size());
  for (const NurbsTopologyVertex &vertex : geometry.vertices) {
    if (selected->vertices.contains(vertex.id)) {
      positions.append(double3(vertex.position));
    }
  }
  return positions;
}

std::optional<Vector<SelectionTransformGroup>> selection_transform_groups(
    const NurbsGeometry &geometry,
    const SelectionState &selection,
    const SelectionPivot pivot,
    std::string *r_error)
{
  const auto selected = selection_flush(geometry, selection, selection.mode, r_error);
  const auto index = TopologyIndex::build(geometry, r_error);
  if (!selected || !index) {
    return std::nullopt;
  }
  Vector<int64_t> vertices;
  for (const NurbsTopologyVertex &vertex : geometry.vertices) {
    if (selected->vertices.contains(vertex.id)) {
      vertices.append(vertex.id);
    }
  }
  Vector<SelectionTransformGroup> groups;
  if (vertices.is_empty()) {
    return groups;
  }
  if (pivot != SelectionPivot::Individual) {
    double3 center(0), low(index->vertex(vertices[0])->position), high = low;
    for (const int64_t id : vertices) {
      const double3 position(index->vertex(id)->position);
      center += position / double(vertices.size());
      for (int axis = 0; axis < 3; axis++) {
        low[axis] = std::min(low[axis], position[axis]);
        high[axis] = std::max(high[axis], position[axis]);
      }
    }
    if (pivot == SelectionPivot::Bounds) {
      center = low * 0.5 + high * 0.5;
    }
    else if (pivot == SelectionPivot::Active && selected->active) {
      const auto active = element_centers(geometry, {*selected->active}, r_error);
      if (!active) {
        return std::nullopt;
      }
      center = (*active)[0];
    }
    groups.append({std::move(vertices), center});
    return groups;
  }
  Map<int64_t, int> slots;
  for (const int i : vertices.index_range()) {
    slots.add_new(vertices[i], i);
  }
  DisjointSet<int> islands(vertices.size());
  Vector<ElementRef> elements;
  Vector<int> seeds;
  const bool use_edges = bool(selection.mode & (SelectionMode::Vertex | SelectionMode::Edge));
  if (use_edges) {
    for (const NurbsTopologyEdge &edge : geometry.edges) {
      if (selected->edges.contains(edge.id)) {
        const int a = slots.lookup(edge.vertex_ids[0]), b = slots.lookup(edge.vertex_ids[1]);
        islands.join(a, b);
        elements.append({ElementDomain::Edge, edge.id});
        seeds.append(a);
      }
    }
  }
  else {
    for (const NurbsTopologyFace &face : geometry.faces) {
      if (!selected->faces.contains(face.id)) {
        continue;
      }
      int first = -1;
      for (const NurbsTopologyLoop &loop : face.loops) {
        for (const NurbsTopologyEdgeUse &use : loop.edge_uses) {
          for (const int64_t id : index->edge(use.edge_id)->vertex_ids) {
            const int slot = slots.lookup(id);
            if (first == -1) {
              first = slot;
            }
            islands.join(first, slot);
          }
        }
      }
      if (first != -1) {
        elements.append({ElementDomain::Face, face.id});
        seeds.append(first);
      }
    }
  }
  const auto centers = element_centers(geometry, elements, r_error);
  if (!centers) {
    return std::nullopt;
  }
  Map<int, int> group_indices;
  Vector<int> counts;
  for (const int i : vertices.index_range()) {
    const int root = islands.find_root(i);
    int *group = group_indices.lookup_ptr(root);
    if (!group) {
      group_indices.add_new(root, groups.size());
      groups.append({{}, double3(0)});
      counts.append(0);
      group = group_indices.lookup_ptr(root);
    }
    groups[*group].vertices.append(vertices[i]);
  }
  for (const int i : elements.index_range()) {
    const int group = group_indices.lookup(islands.find_root(seeds[i]));
    groups[group].center += (*centers)[i];
    counts[group]++;
  }
  for (const int i : groups.index_range()) {
    groups[i].center = counts[i] ? groups[i].center / double(counts[i]) :
                                   double3(index->vertex(groups[i].vertices[0])->position);
  }
  return groups;
}

bool selection_contains(const SelectionState &selection, const ElementRef element)
{
  switch (element.domain) {
    case ElementDomain::Vertex:
      return selection.vertices.contains(element.id);
    case ElementDomain::Edge:
      return selection.edges.contains(element.id);
    case ElementDomain::Face:
      return selection.faces.contains(element.id);
  }
  return false;
}

static bool element_exists(const TopologyIndex &index, const ElementRef element)
{
  switch (element.domain) {
    case ElementDomain::Vertex:
      return index.vertex(element.id) != nullptr;
    case ElementDomain::Edge:
      return index.edge(element.id) != nullptr;
    case ElementDomain::Face:
      return index.face(element.id) != nullptr;
  }
  return false;
}

static void selection_history_prune(SelectionState &selection)
{
  selection.history.remove_if(
      [&](const ElementRef element) { return !selection_contains(selection, element); });
  if (selection.active && !selection_contains(selection, *selection.active)) {
    selection.active.reset();
  }
}

bool selection_validate(const SelectionState &selection,
                        FunctionRef<bool(ElementRef)> exists,
                        std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  auto fail = [&](const char *message) {
    if (r_error != nullptr) {
      *r_error = message;
    }
    return false;
  };
  if (int(selection.mode) == 0 || (int(selection.mode) & ~7) != 0) {
    return fail("Invalid NURBS component selection mode");
  }
  for (const int64_t id : selection.vertices) {
    if (!exists({ElementDomain::Vertex, id})) {
      return fail("NURBS selection references an unknown vertex");
    }
  }
  for (const int64_t id : selection.edges) {
    if (!exists({ElementDomain::Edge, id})) {
      return fail("NURBS selection references an unknown edge");
    }
  }
  for (const int64_t id : selection.faces) {
    if (!exists({ElementDomain::Face, id})) {
      return fail("NURBS selection references an unknown face");
    }
  }
  if (selection.active && !selection_contains(selection, *selection.active)) {
    return fail("The active NURBS element is not selected in its source domain");
  }
  Set<int64_t> history_ids;
  for (const ElementRef element : selection.history) {
    if (!selection_contains(selection, element) || !history_ids.add(element.id)) {
      return fail("NURBS selection history has an unselected or repeated element");
    }
  }
  return true;
}

static bool valid_flush_mode(const SelectionMode mode, std::string *r_error)
{
  if (r_error) {
    r_error->clear();
  }
  if (int(mode) == 0 || (int(mode) & ~7) != 0) {
    if (r_error) {
      *r_error = "Invalid NURBS component selection mode";
    }
    return false;
  }
  return true;
}

/* The topology and patch groups are immutable for a selection operation. The
 * selection itself must still be validated on every pass, including the second
 * flush after changing domains. */
static std::optional<SelectionState> selection_flush_indexed(const NurbsGeometry &geometry,
                                                              const SelectionState &selection,
                                                              const SelectionMode mode,
                                                              const TopologyIndex &index,
                                                              const FacePatchGroups &face_groups,
                                                              const EdgePatchGroups &edge_groups,
                                                              std::string *r_error)
{
  if (!control_point_selection_validate(geometry, selection, r_error) ||
      !selection_validate(
          selection,
          [&](const ElementRef element) { return element_exists(index, element); },
          r_error))
  {
    return std::nullopt;
  }
  SelectionState result = selection;
  result.mode = mode;
  auto set_vertex = [&](const int64_t id, const bool select) {
    if (select) {
      result.vertices.add(id);
    }
    else {
      result.vertices.remove(id);
    }
  };
  auto set_edge = [&](const NurbsTopologyEdge &edge, const bool select) {
    set_vertex(edge.vertex_ids[0], select);
    set_vertex(edge.vertex_ids[1], select);
  };
  auto set_face = [&](const NurbsTopologyFace &face, const bool select) {
    for (const NurbsTopologyLoop &loop : face.loops) {
      for (const NurbsTopologyEdgeUse &use : loop.edge_uses) {
        if (select) {
          result.edges.add(use.edge_id);
        }
        else {
          result.edges.remove(use.edge_id);
        }
        set_edge(*index.edge(use.edge_id), select);
      }
    }
  };
  const bool vertex_mode = flag_is_set(mode, SelectionMode::Vertex);
  const bool edge_mode = flag_is_set(mode, SelectionMode::Edge);
  if (!vertex_mode && !edge_mode && !result.faces.is_empty()) {
    Set<int64_t> selected_groups;
    for (const int64_t id : result.faces) {
      selected_groups.add(face_groups.face_id(id));
    }
    for (const auto item : face_groups.representative.items()) {
      if (selected_groups.contains(item.value)) {
        result.faces.add(item.key);
      }
    }
  }
  if (edge_mode && !vertex_mode) {
    for (const int64_t id : face_groups.seams) {
      result.edges.remove(id);
    }
    Set<int64_t> selected_groups;
    for (const auto item : edge_groups.representative.items()) {
      if (result.edges.contains(item.key)) {
        selected_groups.add(item.value);
      }
    }
    for (const auto item : edge_groups.representative.items()) {
      if (selected_groups.contains(item.value)) {
        result.edges.add(item.key);
      }
    }
  }
  if (!vertex_mode) {
    /* Deselect first, then restore the selected closure. A shared component is selected when
     * any selected incident component requires it, independently of storage traversal order. */
    if (edge_mode) {
      for (const bool select : {false, true}) {
        for (const NurbsTopologyEdge &edge : geometry.edges) {
          if (result.edges.contains(edge.id) == select) {
            set_edge(edge, select);
          }
        }
      }
    }
    else {
      for (const bool select : {false, true}) {
        for (const NurbsTopologyFace &face : geometry.faces) {
          if (result.faces.contains(face.id) == select) {
            set_face(face, select);
          }
        }
      }
    }
  }
  if (vertex_mode) {
    for (const int64_t id : edge_groups.interior_vertices) {
      result.vertices.remove(id);
    }
    for (const int64_t id : edge_groups.junctions) {
      result.vertices.remove(id);
    }
    for (const NurbsTopologyEdge &edge : geometry.edges) {
      const auto *ends = edge_groups.endpoints.lookup_ptr(edge_groups.edge_id(edge.id));
      const bool selected = ends ? ends->size() == 2 && result.vertices.contains((*ends)[0]) &&
                                       result.vertices.contains((*ends)[1]) :
                                   result.vertices.contains(edge.vertex_ids[0]) &&
                                       result.vertices.contains(edge.vertex_ids[1]);
      if (selected && !face_groups.seams.contains(edge.id)) {
        result.edges.add(edge.id);
      }
      else {
        result.edges.remove(edge.id);
      }
    }
    for (const auto item : edge_groups.representative.items()) {
      if (result.edges.contains(item.key)) {
        set_edge(*index.edge(item.key), true);
      }
    }
  }
  if (vertex_mode || edge_mode) {
    Set<int64_t> incomplete;
    for (const NurbsTopologyFace &face : geometry.faces) {
      for (const NurbsTopologyLoop &loop : face.loops) {
        for (const NurbsTopologyEdgeUse &use : loop.edge_uses) {
          if (!face_groups.seams.contains(use.edge_id) && !result.edges.contains(use.edge_id)) {
            incomplete.add(face_groups.face_id(face.id));
          }
        }
      }
    }
    for (const NurbsTopologyFace &face : geometry.faces) {
      if (!incomplete.contains(face_groups.face_id(face.id))) {
        result.faces.add(face.id);
      }
      else {
        result.faces.remove(face.id);
      }
    }
  }
  selection_history_prune(result);
  return result;
}

std::optional<SelectionState> selection_flush(const NurbsGeometry &geometry,
                                              const SelectionState &selection,
                                              const SelectionMode mode,
                                              std::string *r_error)
{
  if (!valid_flush_mode(mode, r_error)) {
    return std::nullopt;
  }
  const auto index = TopologyIndex::build(geometry, r_error);
  if (!index) {
    return std::nullopt;
  }
  const auto faces = face_patch_groups(geometry, *index);
  const auto edges = mode == SelectionMode::Face ? EdgePatchGroups{} :
                                                      edge_patch_groups(geometry, *index, faces);
  return selection_flush_indexed(geometry, selection, mode, *index, faces, edges, r_error);
}

std::optional<Vector<double3>> element_centers(const NurbsGeometry &geometry,
                                               const Span<ElementRef> elements,
                                               std::string *r_error)
{
  const auto index = TopologyIndex::build(geometry, r_error);
  if (!index) {
    return std::nullopt;
  }
  Map<int64_t, const NurbsCurveGeometry *> curves;
  for (const NurbsCurveGeometry &curve : geometry.curves) {
    curves.add_new(curve.id, &curve);
  }
  Vector<double3> result;
  for (const ElementRef element : elements) {
    if (!element_exists(*index, element)) {
      if (r_error != nullptr) {
        *r_error = "NURBS center references an unknown component";
      }
      return std::nullopt;
    }
    double3 center(0);
    switch (element.domain) {
      case ElementDomain::Vertex:
        center = double3(index->vertex(element.id)->position);
        break;
      case ElementDomain::Edge: {
        const auto &edge = *index->edge(element.id);
        const auto evaluated = evaluate_curve(
            *curves.lookup(edge.curve_id),
            std::midpoint(edge.parameter_range[0], edge.parameter_range[1]),
            r_error);
        if (!evaluated) {
          return std::nullopt;
        }
        center = evaluated->position;
        break;
      }
      case ElementDomain::Face: {
        Set<int64_t> vertices;
        for (const NurbsTopologyLoop &loop : index->face(element.id)->loops) {
          for (const NurbsTopologyEdgeUse &use : loop.edge_uses) {
            const auto &edge = *index->edge(use.edge_id);
            vertices.add(edge.vertex_ids[0]);
            vertices.add(edge.vertex_ids[1]);
          }
        }
        // Source order makes UI rounding deterministic, independent of hash traversal order.
        for (const NurbsTopologyVertex &vertex : geometry.vertices) {
          if (vertices.contains(vertex.id)) {
            center += double3(vertex.position) / double(vertices.size());
          }
        }
        break;
      }
    }
    if (!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z)) {
      if (r_error != nullptr) {
        *r_error = "NURBS component center exceeds finite viewport arithmetic";
      }
      return std::nullopt;
    }
    result.append(center);
  }
  return result;
}

static SelectionMode domain_mode(const ElementDomain domain)
{
  return SelectionMode(1 << int(domain));
}

std::optional<SelectionState> selection_change_mode(const NurbsGeometry &geometry,
                                                    const SelectionState &selection,
                                                    const SelectionMode mode,
                                                    std::string *r_error)
{
  if (!valid_flush_mode(selection.mode, r_error)) {
    return std::nullopt;
  }
  const auto index = TopologyIndex::build(geometry, r_error);
  if (!index) {
    return std::nullopt;
  }
  const auto faces = face_patch_groups(geometry, *index);
  const auto edges = selection.mode == SelectionMode::Face && mode == SelectionMode::Face ?
                         EdgePatchGroups{} :
                         edge_patch_groups(geometry, *index, faces);
  auto normalized = selection_flush_indexed(
      geometry, selection, selection.mode, *index, faces, edges, r_error);
  if (!normalized) {
    return std::nullopt;
  }
  SelectionState result = std::move(*normalized);
  if (!flag_is_set(mode, SelectionMode::Vertex)) {
    result.vertices.clear();
    if (!flag_is_set(mode, SelectionMode::Edge)) {
      result.edges.clear();
    }
  }
  result.history.remove_if(
      [&](const ElementRef element) { return !flag_is_set(mode, domain_mode(element.domain)); });
  if (result.active && !flag_is_set(mode, domain_mode(result.active->domain))) {
    result.active.reset();
  }
  // Flush validates references before rebuilding lower domains. Preserve selected primary
  // history until afterward, but remove references to deliberately cleared lower domains.
  selection_history_prune(result);
  if (!valid_flush_mode(mode, r_error)) {
    return std::nullopt;
  }
  auto changed = selection_flush_indexed(geometry, result, mode, *index, faces, edges, r_error);
  if (changed && !changed->active && !changed->history.is_empty()) {
    changed->active = changed->history.last();
  }
  return changed;
}

std::optional<SelectionState> selection_apply(const NurbsGeometry &geometry,
                                              const SelectionState &selection,
                                              const Span<ElementRef> hits,
                                              const SelectionAction action,
                                              const std::optional<ElementRef> active,
                                              std::string *r_error)
{
  const auto index = TopologyIndex::build(geometry, r_error);
  auto fail = [&](const char *message) -> std::optional<SelectionState> {
    if (r_error != nullptr) {
      *r_error = message;
    }
    return std::nullopt;
  };
  if (!index || !selection_validate(
                    selection,
                    [&](const ElementRef element) { return element_exists(*index, element); },
                    r_error))
  {
    return std::nullopt;
  }
  const auto faces = face_patch_groups(geometry, *index);
  const auto edges = selection.mode == SelectionMode::Face ?
                         EdgePatchGroups{} :
                         edge_patch_groups(geometry, *index, faces);
  const auto visible = [&](const ElementRef element) {
    return element.domain == ElementDomain::Vertex ? !edges.hidden_vertex(element.id) :
           element.domain == ElementDomain::Edge   ? !faces.seams.contains(element.id) :
                                                     true;
  };
  const auto element_id = [&](const ElementRef element) {
    return element.domain == ElementDomain::Face ? faces.face_id(element.id) :
           element.domain == ElementDomain::Edge ? edges.edge_id(element.id) :
                                                   element.id;
  };
  Set<int64_t> selected_groups;
  for (const auto item : faces.representative.items()) {
    if (selection.faces.contains(item.key)) {
      selected_groups.add(item.value);
    }
  }
  for (const auto item : edges.representative.items()) {
    if (selection.edges.contains(item.key)) {
      selected_groups.add(item.value);
    }
  }
  Set<int64_t> unique_hits;
  for (const ElementRef element : hits) {
    if (!element_exists(*index, element) ||
        !flag_is_set(selection.mode, domain_mode(element.domain)))
    {
      return fail("NURBS selection hit has an unknown identity or inactive component domain");
    }
    if (visible(element)) {
      unique_hits.add(element_id(element));
    }
  }
  if (active && (!element_exists(*index, *active) ||
                 !flag_is_set(selection.mode, domain_mode(active->domain))))
  {
    return fail("NURBS active selection hit has an unknown identity or inactive component domain");
  }
  SelectionState result = action == SelectionAction::Set ? SelectionState{} : selection;
  result.mode = selection.mode;
  result.control_points.clear();
  result.active_control_point.reset();
  auto set_vertex = [&](const int64_t id, const bool select) {
    if (select) {
      result.vertices.add(id);
    }
    else {
      result.vertices.remove(id);
    }
  };
  auto set_edge = [&](const NurbsTopologyEdge &edge, const bool select) {
    if (select) {
      result.edges.add(edge.id);
    }
    else {
      result.edges.remove(edge.id);
    }
    // Edge-only flushing reconciles endpoints using all remaining selected incident edges.
    if (select || flag_is_set(result.mode, SelectionMode::Vertex)) {
      set_vertex(edge.vertex_ids[0], select);
      set_vertex(edge.vertex_ids[1], select);
    }
  };
  auto apply = [&](const ElementRef element) {
    if (!visible(element)) {
      return;
    }
    const int64_t id = element_id(element);
    const bool hit = unique_hits.contains(id);
    const bool selected = selected_groups.contains(id) || selection_contains(selection, element);
    bool value;
    switch (action) {
      case SelectionAction::Set:
      case SelectionAction::Add:
        value = true;
        break;
      case SelectionAction::Subtract:
        value = false;
        break;
      case SelectionAction::Invert:
        value = !selected;
        break;
      case SelectionAction::Intersect:
        value = selected && hit;
        break;
      default:
        return;
    }
    if (!hit && action != SelectionAction::Intersect) {
      return;
    }
    switch (element.domain) {
      case ElementDomain::Vertex:
        set_vertex(element.id, value);
        break;
      case ElementDomain::Edge:
        set_edge(*index->edge(element.id), value);
        break;
      case ElementDomain::Face:
        if (value) {
          result.faces.add(element.id);
        }
        else {
          result.faces.remove(element.id);
        }
        if (value || flag_is_set(result.mode, SelectionMode::Vertex) ||
            flag_is_set(result.mode, SelectionMode::Edge))
        {
          for (const NurbsTopologyLoop &loop : index->face(element.id)->loops) {
            for (const NurbsTopologyEdgeUse &use : loop.edge_uses) {
              set_edge(*index->edge(use.edge_id), value);
            }
          }
        }
        break;
    }
  };
  if (int(action) < int(SelectionAction::Set) || int(action) > int(SelectionAction::Intersect)) {
    return fail("Invalid NURBS component selection action");
  }
  if (flag_is_set(selection.mode, SelectionMode::Vertex)) {
    for (const NurbsTopologyVertex &vertex : geometry.vertices) {
      apply({ElementDomain::Vertex, vertex.id});
    }
  }
  if (flag_is_set(selection.mode, SelectionMode::Edge)) {
    for (const NurbsTopologyEdge &edge : geometry.edges) {
      apply({ElementDomain::Edge, edge.id});
    }
  }
  if (flag_is_set(selection.mode, SelectionMode::Face)) {
    for (const NurbsTopologyFace &face : geometry.faces) {
      apply({ElementDomain::Face, face.id});
    }
  }
  selection_history_prune(result);
  if (active && selection_contains(result, *active)) {
    result.history.remove_if([&](const ElementRef element) { return element == *active; });
    result.history.append(*active);
    result.active = active;
  }
  if (!valid_flush_mode(selection.mode, r_error)) {
    return std::nullopt;
  }
  auto normalized = selection_flush_indexed(
      geometry, result, selection.mode, *index, faces, edges, r_error);
  if (normalized && !normalized->active && !normalized->history.is_empty()) {
    normalized->active = normalized->history.last();
  }
  return normalized;
}

std::optional<SelectionState> selection_apply_vertices(const NurbsGeometry &geometry,
                                                       const SelectionState &selection,
                                                       const Span<int64_t> hits,
                                                       const SelectionAction action,
                                                       const std::optional<int64_t> active_vertex,
                                                       std::string *r_error)
{
  Vector<ElementRef> elements;
  for (const int64_t id : hits) {
    elements.append({ElementDomain::Vertex, id});
  }
  return selection_apply(geometry,
                         selection,
                         elements,
                         action,
                         active_vertex ?
                             std::optional(ElementRef{ElementDomain::Vertex, *active_vertex}) :
                             std::nullopt,
                         r_error);
}

std::optional<SelectionState> selection_remap(const NurbsGeometry &source,
                                              const NurbsGeometry &target,
                                              const SelectionState &selection,
                                              const Map<int64_t, int64_t> &id_map,
                                              const SelectionMode mode,
                                              std::string *r_error)
{
  const auto index = TopologyIndex::build(source, r_error);
  if (!index || !selection_validate(
                    selection,
                    [&](const ElementRef element) { return element_exists(*index, element); },
                    r_error))
  {
    return std::nullopt;
  }
  SelectionState result;
  auto remap_domain = [&](const Set<int64_t> &input, Set<int64_t> &output) {
    for (const int64_t id : input) {
      if (const int64_t *mapped = id_map.lookup_ptr(id)) {
        output.add(*mapped);
      }
    }
  };
  remap_domain(selection.vertices, result.vertices);
  remap_domain(selection.edges, result.edges);
  remap_domain(selection.faces, result.faces);
  if (selection.active) {
    if (const int64_t *mapped = id_map.lookup_ptr(selection.active->id)) {
      result.active = ElementRef{selection.active->domain, *mapped};
    }
  }
  for (const ElementRef element : selection.history) {
    if (const int64_t *mapped = id_map.lookup_ptr(element.id)) {
      const ElementRef remapped{element.domain, *mapped};
      result.history.remove_if([&](const ElementRef other) { return other == remapped; });
      result.history.append(remapped);
    }
  }
  auto normalized = selection_flush(target, result, mode, r_error);
  if (normalized && !normalized->active && !normalized->history.is_empty()) {
    normalized->active = normalized->history.last();
  }
  return normalized;
}

std::optional<SelectionState> selection_remap_closure(const NurbsGeometry &source,
                                                      const NurbsGeometry &target,
                                                      const SelectionState &selection,
                                                      const Map<int64_t, int64_t> &id_map,
                                                      const SelectionMode mode,
                                                      std::string *r_error)
{
  const auto index = TopologyIndex::build(source, r_error);
  if (!index || !selection_validate(
                    selection,
                    [&](const ElementRef element) { return element_exists(*index, element); },
                    r_error))
  {
    return std::nullopt;
  }
  const Vector<int64_t> vertices(selection.vertices.begin(), selection.vertices.end());
  const Vector<int64_t> edges(selection.edges.begin(), selection.edges.end());
  const Vector<int64_t> faces(selection.faces.begin(), selection.faces.end());
  const auto closure = component_closure(source, {vertices, edges, faces}, r_error);
  if (!closure) {
    return std::nullopt;
  }
  SelectionState expanded = selection;
  expanded.vertices = closure->vertices;
  expanded.edges = closure->edges;
  expanded.faces = closure->faces;
  return selection_remap(source, target, expanded, id_map, mode, r_error);
}

SelectionState selection_remove_ids(const SelectionState &selection, const Set<int64_t> &ids)
{
  SelectionState result = selection;
  for (Set<int64_t> *domain : {&result.vertices, &result.edges, &result.faces}) {
    domain->remove_if([&](const int64_t id) { return ids.contains(id); });
  }
  selection_history_prune(result);
  if (selection.active && !result.active && !result.history.is_empty()) {
    result.active = result.history.last();
  }
  return result;
}

template<typename T> static bool storage_array_is_valid(const T *data, const int size)
{
  return size >= 0 &&
         (size == 0 || (data != nullptr && uint64_t(size) * sizeof(T) <= MEM_allocN_len(data)));
}

std::optional<SelectionState> selection_from_storage(const NurbsStoredSelection *storage,
                                                     std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  auto fail = [&](const char *message) -> std::optional<SelectionState> {
    if (r_error != nullptr) {
      *r_error = message;
    }
    return std::nullopt;
  };
  SelectionState selection;
  if (storage == nullptr) {
    return selection;
  }
  selection.mode = storage->mode == 0 ? SelectionMode::Vertex : SelectionMode(storage->mode);
  if (int(selection.mode) == 0 || (int(selection.mode) & ~7) != 0) {
    return fail("Invalid NURBS stored component selection mode");
  }
  if (!storage_array_is_valid(storage->elements, storage->elements_num) ||
      !storage_array_is_valid(storage->history, storage->history_num))
  {
    return fail("Invalid NURBS stored selection array size");
  }
  for (int i = 0; i < storage->elements_num; i++) {
    const NurbsSelectionElement &element = storage->elements[i];
    if (element.domain == 3) {
      const CurveControlPointRef point{element.id, element._pad};
      if (point.curve_id <= 0 || point.point_index < 0 ||
          selection.control_points.contains(point))
      {
        return fail("Invalid or repeated NURBS stored control point");
      }
      selection.control_points.append(point);
      continue;
    }
    Set<int64_t> *domain = nullptr;
    switch (ElementDomain(element.domain)) {
      case ElementDomain::Vertex:
        domain = &selection.vertices;
        break;
      case ElementDomain::Edge:
        domain = &selection.edges;
        break;
      case ElementDomain::Face:
        domain = &selection.faces;
        break;
    }
    if (domain == nullptr || element.id <= 0 || !domain->add(element.id)) {
      return fail("Invalid or repeated NURBS stored selected element");
    }
  }
  if (storage->active.id != 0) {
    if (storage->active.domain == 3) {
      selection.active_control_point = CurveControlPointRef{storage->active.id, storage->active._pad};
    }
    else {
      selection.active = ElementRef{ElementDomain(storage->active.domain), storage->active.id};
    }
  }
  else if (storage->active.domain != 0) {
    return fail("Invalid NURBS stored active-element domain");
  }
  selection.history.reserve(storage->history_num);
  for (int i = 0; i < storage->history_num; i++) {
    const NurbsSelectionElement &element = storage->history[i];
    selection.history.append({ElementDomain(element.domain), element.id});
  }
  return selection;
}

NurbsStoredSelection *selection_to_storage(const SelectionState &selection, std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  if (int(selection.mode) == 0 || (int(selection.mode) & ~7) != 0) {
    if (r_error != nullptr) {
      *r_error = "Invalid NURBS component selection mode";
    }
    return nullptr;
  }
  const int64_t elements_num = selection.vertices.size() + selection.edges.size() +
                               selection.faces.size() + selection.control_points.size();
  if (elements_num > std::numeric_limits<int>::max() ||
      selection.history.size() > std::numeric_limits<int>::max())
  {
    if (r_error != nullptr) {
      *r_error = "NURBS selection exceeds persistent array limits";
    }
    return nullptr;
  }
  NurbsStoredSelection *storage = MEM_new<NurbsStoredSelection>(__func__);
  storage->mode = int(selection.mode);
  storage->elements_num = int(elements_num);
  storage->history_num = int(selection.history.size());
  if (elements_num != 0) {
    storage->elements = MEM_new_array<NurbsSelectionElement>(elements_num, __func__);
    int i = 0;
    auto append_domain = [&](const Set<int64_t> &ids, const ElementDomain domain) {
      for (const int64_t id : ids) {
        storage->elements[i].id = id;
        storage->elements[i].domain = int(domain);
        i++;
      }
    };
    append_domain(selection.vertices, ElementDomain::Vertex);
    append_domain(selection.edges, ElementDomain::Edge);
    append_domain(selection.faces, ElementDomain::Face);
    for (const auto &point : selection.control_points) {
      storage->elements[i].id = point.curve_id;
      storage->elements[i].domain = 3;
      storage->elements[i]._pad = point.point_index;
      i++;
    }
    std::sort(storage->elements,
              storage->elements + elements_num,
              [](const NurbsSelectionElement &a, const NurbsSelectionElement &b) {
                return a.domain != b.domain ? a.domain < b.domain :
                       a.id != b.id ? a.id < b.id : a._pad < b._pad;
              });
  }
  if (selection.active) {
    storage->active.id = selection.active->id;
    storage->active.domain = int(selection.active->domain);
  }
  if (selection.active_control_point) {
    storage->active.id = selection.active_control_point->curve_id;
    storage->active.domain = 3;
    storage->active._pad = selection.active_control_point->point_index;
  }
  if (!selection.history.is_empty()) {
    storage->history = MEM_new_array<NurbsSelectionElement>(selection.history.size(), __func__);
    for (const int64_t i : selection.history.index_range()) {
      storage->history[i].id = selection.history[i].id;
      storage->history[i].domain = int(selection.history[i].domain);
    }
  }
  return storage;
}

NurbsStoredSelection *selection_storage_copy(const NurbsStoredSelection *storage)
{
  if (storage == nullptr) {
    return nullptr;
  }
  NurbsStoredSelection *copy = MEM_dupalloc(storage);
  copy->elements = MEM_dupalloc(storage->elements);
  copy->history = MEM_dupalloc(storage->history);
  return copy;
}

void selection_storage_free(NurbsStoredSelection *storage)
{
  if (storage != nullptr) {
    MEM_SAFE_DELETE(storage->elements);
    MEM_SAFE_DELETE(storage->history);
    MEM_delete(storage);
  }
}

}  // namespace blender::bke::nurbs
