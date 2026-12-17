/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
#include <type_traits>

#include "DNA_curve_types.h"

#include "BLI_array.hh"
#include "BLI_disjoint_set.hh"
#include "BLI_listbase.h"
#include "BLI_math_boolean.hh"
#include "BLI_math_matrix.hh"
#include "BLI_set.hh"
#include "BLI_task.hh"
#include "BLI_time.h"

#include "BKE_attribute.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_types.hh"
#include "BKE_nurbs_debug.hh"
#include "BKE_nurbs_mesh.hh"
#include "BKE_nurbs_selection.hh"

#include "display_mesh_edges.hh"
#include "nurbs_math.hh"

namespace blender::bke::nurbs {

/** Test the positions exactly. An area epsilon would discard thin real faces. */
template<typename Vector3>
static bool triangle_has_area(const Vector3 &a, const Vector3 &b, const Vector3 &c)
{
  if constexpr (std::is_same_v<Vector3, float3>) {
    /* A binary32 coordinate difference and its product cannot overflow or underflow
     * binary64. Certify the common nonzero case with a conservative bound larger than
     * orient2d's first error filter. Ambiguous projections still use the exact predicate. */
    const auto nonzero = [&](const int x, const int y) {
      const double left = (double(a[x]) - c[x]) * (double(b[y]) - c[y]);
      const double right = (double(a[y]) - c[y]) * (double(b[x]) - c[x]);
      return std::abs(left - right) > 4 * std::numeric_limits<double>::epsilon() *
                                         (std::abs(left) + std::abs(right));
    };
    if (nonzero(0, 1) || nonzero(1, 2) || nonzero(2, 0)) {
      return true;
    }
  }
  for (const int axis : IndexRange(3)) {
    const int other = (axis + 1) % 3;
    if (orient2d(double2(a[axis], a[other]),
                 double2(b[axis], b[other]),
                 double2(c[axis], c[other])) != 0)
    {
      return true;
    }
  }
  return false;
}

static bool triangle_has_distinct_points(const Span<float3> positions, const int3 points)
{
  return positions[points[0]] != positions[points[1]] &&
         positions[points[1]] != positions[points[2]] &&
         positions[points[2]] != positions[points[0]];
}

/** Retain triangles whose samples still connect the visible mesh after float rounding.
 * Zero-area triangles contribute no shading, but their edge incidence can close the shell. */
static void retain_connected_slivers(const SurfacePreview &preview,
                                     const Span<float3> positions,
                                     const Map<int, int> &aliases,
                                     const Span<int> collapsed,
                                     Vector<int> &displayed)
{
  if (displayed.is_empty()) {
    return;
  }
  const auto display_points = [&](const int index) {
    int3 points = preview.triangles[index].points;
    for (const int corner : IndexRange(3)) {
      points[corner] = aliases.lookup_default(points[corner], points[corner]);
    }
    return points;
  };
  Map<int2, Vector<int, 2>> sliver_edges;
  for (const int index : collapsed) {
    const int3 points = display_points(index);
    if (points.x == points.y || points.y == points.z || points.z == points.x ||
        triangle_has_area(positions[points[0]], positions[points[1]], positions[points[2]]))
    {
      continue;
    }
    if (!triangle_has_distinct_points(positions, points)) {
      // Samples on separate source edges can round to the same point.
      // Keep their incidence only if the double triangle actually has area.
      const int3 source = preview.triangles[index].points;
      if (!triangle_has_area(preview.position(source.x), preview.position(source.y),
                             preview.position(source.z)))
      {
        continue;
      }
    }
    for (const int corner : IndexRange(3)) {
      sliver_edges.lookup_or_add_default({points[corner], points[(corner + 1) % 3]}).append(index);
    }
  }
  if (sliver_edges.is_empty()) {
    return;
  }
  const int visible = displayed.size();
  Set<int> retained;
  for (int i = 0; i < displayed.size(); ++i) {
    const int3 points = display_points(displayed[i]);
    for (const int corner : IndexRange(3)) {
      const auto *joined = sliver_edges.lookup_ptr({points[(corner + 1) % 3], points[corner]});
      if (joined && joined->size() == 1 && retained.add(joined->first())) {
        displayed.append(joined->first());
      }
    }
  }
  if (displayed.size() != visible) {
    std::sort(displayed.begin(), displayed.end());
  }
}

/** A run of coincident display samples on one source edge can share one mesh point.
 * A shared surface edge that fully collapses to a float point joins its end samples too.
 * The double preview retains every sample and native vertex identity. */
static Map<int, int> coincident_display_samples(const BoundaryEvaluation &boundary,
                                               const Span<float3> positions)
{
  Map<int, int> aliases;
  if (boundary.uses.is_empty()) {
    return aliases;
  }
  Array<int> surface_uses(boundary.edges.size(), 0);
  for (const EvaluatedBoundaryUse &use : boundary.uses) {
    ++surface_uses[use.edge_index];
  }
  std::optional<DisjointSet<int>> collapsed_vertices;
  Vector<int> joined_vertices;
  for (const int edge_index : boundary.edges.index_range()) {
    if (!surface_uses[edge_index]) {
      continue;
    }
    const auto &samples = boundary.edges[edge_index].samples;
    for (int first = 0; first < samples.size();) {
      int representative = samples[first].point_index;
      bool distinct_vertices = false;
      int end = first + 1;
      for (; end < samples.size(); ++end) {
        const int point = samples[end].point_index;
        if (positions[point] != positions[representative]) {
          break;
        }
        if (boundary.vertex_ids[point]) {
          distinct_vertices |= boundary.vertex_ids[representative] != 0 && point != representative;
          representative = point;
        }
      }
      const bool fully_collapsed = first == 0 && end == samples.size() &&
                                   surface_uses[edge_index] == 2;
      if (!distinct_vertices || fully_collapsed) {
        for (int i = first; i < end; ++i) {
          const int point = samples[i].point_index;
          if (point != representative) {
            if (boundary.vertex_ids[point]) {
              if (!collapsed_vertices) {
                collapsed_vertices.emplace(boundary.vertex_ids.size());
              }
              collapsed_vertices->join(representative, point);
              joined_vertices.append(point);
              joined_vertices.append(representative);
            }
            else {
              aliases.add_new(point, representative);
            }
          }
        }
      }
      first = end;
    }
  }
  if (collapsed_vertices) {
    for (int &point : aliases.values()) {
      point = collapsed_vertices->find_root(point);
    }
    for (const int point : joined_vertices) {
      const int representative = collapsed_vertices->find_root(point);
      if (point != representative) {
        aliases.add_overwrite(point, representative);
      }
    }
  }
  return aliases;
}

/** Preserve skinny trim strips whose display samples are distinct but become collinear after
 * float conversion. Flip an interior diagonal of the same face only when both replacements
 * have display area and partition the same UV quadrilateral with the original orientation. */
static bool retessellate_display_slivers(SurfacePreview &preview,
                                         const Span<float3> positions,
                                         const Span<int> collapsed)
{
  if (collapsed.is_empty()) {
    return false;
  }
  const auto has_area = [&](const int3 points) {
    return triangle_has_area(positions[points[0]], positions[points[1]], positions[points[2]]);
  };
  Map<int64_t, Vector<int>> pending_by_face;
  for (const int i : collapsed) {
    pending_by_face.lookup_or_add_default(preview.triangles[i].face_id).append(i);
  }

  Map<int64_t, Vector<int>> triangles_by_face;
  for (const int i : preview.triangles.index_range()) {
    const int64_t face = preview.triangles[i].face_id;
    if (pending_by_face.contains(face)) {
      triangles_by_face.lookup_or_add_default(face).append(i);
    }
  }
  const auto edge_key = [](const int a, const int b) { return int2(std::min(a, b), std::max(a, b)); };
  bool changed = false;
  for (auto item : pending_by_face.items()) {
    Vector<int> &pending = item.value;
    const Vector<int> &triangles = triangles_by_face.lookup(item.key);
    if (pending.size() == triangles.size()) {
      continue;
    }
    Map<int2, Vector<int, 2>> uses;
    for (const int index : triangles) {
      const int3 points = preview.triangles[index].points;
      for (const int corner : IndexRange(3)) {
        uses.lookup_or_add_default(edge_key(points[corner], points[(corner + 1) % 3]))
            .append(index);
      }
    }
    while (!pending.is_empty()) {
      const int index = pending.pop_last();
      SurfacePreviewTriangle &sliver = preview.triangles.for_write()[index];
      if (has_area(sliver.points)) {
        continue;
      }
      // The longest side spans the middle point of a collinear triangle.
      int start = 0;
      double longest = -1;
      for (const int corner : IndexRange(3)) {
        const double3 delta = double3(positions[sliver.points[corner]]) -
                              double3(positions[sliver.points[(corner + 1) % 3]]);
        const double length = delta.x * delta.x + delta.y * delta.y + delta.z * delta.z;
        if (length > longest) {
          longest = length;
          start = corner;
        }
      }
      const int end = (start + 1) % 3, middle = (start + 2) % 3;
      const int a = sliver.points[start], b = sliver.points[middle], c = sliver.points[end];
      const int2 old_diagonal = edge_key(a, c);
      const Vector<int, 2> &diagonal_uses = uses.lookup(old_diagonal);
      if (diagonal_uses.size() != 2 || sliver.display_edges[start]) {
        continue;
      }
      const int neighbor = diagonal_uses[0] == index ? diagonal_uses[1] : diagonal_uses[0];
      SurfacePreviewTriangle &adjacent = preview.triangles.for_write()[neighbor];
      int across = 0;
      while (across < 3 &&
             !(adjacent.points[across] == c && adjacent.points[(across + 1) % 3] == a))
      {
        across++;
      }
      if (across == 3 || adjacent.display_edges[across] || !has_area(adjacent.points)) {
        continue;
      }
      const int opposite = (across + 2) % 3, shared = (across + 1) % 3;
      const int d = adjacent.points[opposite];
      const int2 new_diagonal = edge_key(b, d);
      if (uses.contains(new_diagonal) || !has_area(int3(a, d, b)) || !has_area(int3(c, b, d))) {
        continue;
      }
      const double2 uv_a = sliver.parameters[start], uv_b = sliver.parameters[middle];
      const double2 uv_c = sliver.parameters[end], uv_d = adjacent.parameters[opposite];
      const int orientation = orient2d(uv_a, uv_c, uv_b);
      if (uv_a != adjacent.parameters[shared] || uv_c != adjacent.parameters[across] ||
          orientation == 0 || orient2d(uv_c, uv_a, uv_d) != orientation ||
          orient2d(uv_a, uv_d, uv_b) != orientation || orient2d(uv_c, uv_b, uv_d) != orientation)
      {
        continue;
      }
      const int64_t face = sliver.face_id;
      const auto sliver_edges = sliver.display_edges, adjacent_edges = adjacent.display_edges;
      sliver = {{a, d, b}, face, {uv_a, uv_d, uv_b},
                {adjacent_edges[shared], false, sliver_edges[middle]}};
      adjacent = {{c, b, d}, face, {uv_c, uv_b, uv_d},
                  {sliver_edges[end], false, adjacent_edges[opposite]}};
      uses.remove(old_diagonal);
      uses.add_new(new_diagonal, {index, neighbor});
      const auto transfer = [&](const int2 key, const int from, const int to) {
        auto &edge_uses = uses.lookup(key);
        *std::find(edge_uses.begin(), edge_uses.end(), from) = to;
      };
      transfer(edge_key(a, d), neighbor, index);
      transfer(edge_key(b, c), index, neighbor);
      for (const int2 key : {edge_key(a, d), edge_key(b, a), edge_key(c, b), edge_key(d, c)}) {
        for (const int candidate : uses.lookup(key)) {
          if (!has_area(preview.triangles[candidate].points)) {
            pending.append(candidate);
          }
        }
      }
      changed = true;
    }
  }
  return changed;
}

/** A uniform translation leaves every support derivative and oriented normal unchanged. */
static bool supports_differ_only_by_translation(const NurbsGeometry &source,
                                                const NurbsGeometry &previous_source,
                                                const char **r_reason)
{
  /* Refinement can leave unreferenced parent supports in the source resource collection.
   * They do not contribute display normals and need not move with the active topology. */
  Set<int64_t> used_surfaces;
  for (const auto &face : source.faces) {
    used_surfaces.add(face.surface_id);
  }
  Map<int64_t, const NurbsSurfaceGeometry *> previous_surfaces;
  for (const NurbsSurfaceGeometry &surface : previous_source.surfaces) {
    previous_surfaces.add_new(surface.id, &surface);
  }
  bool have_translation = false;
  double3 translation(0), translation_residual(0);
  for (const NurbsSurfaceGeometry &surface : source.surfaces) {
    if (!used_surfaces.contains(surface.id)) {
      continue;
    }
    const NurbsSurfaceGeometry *const *previous_ptr = previous_surfaces.lookup_ptr(surface.id);
    const NurbsSurfaceGeometry *previous = previous_ptr ? *previous_ptr : nullptr;
    if (!previous || surface.points_num != previous->points_num ||
        surface.points_u != previous->points_u || surface.points_v != previous->points_v ||
        surface.order_u != previous->order_u || surface.order_v != previous->order_v ||
        surface.knots_u_num != previous->knots_u_num ||
        surface.knots_v_num != previous->knots_v_num ||
        !std::equal(surface.knots_u, surface.knots_u + surface.knots_u_num, previous->knots_u) ||
        !std::equal(surface.knots_v, surface.knots_v + surface.knots_v_num, previous->knots_v))
    {
      *r_reason = "surface basis, knots, or identities changed";
      return false;
    }
    for (const int i : IndexRange(surface.points_num)) {
      if (surface.points[i].weight != previous->points[i].weight) {
        *r_reason = "control point weight changed";
        return false;
      }
      for (const int axis : IndexRange(3)) {
        const double old_position = previous->points[i].position[axis];
        const double new_position = surface.points[i].position[axis];
        double change, residual;
        if (!detail::sum_with_error(new_position, -old_position, change, residual)) {
          *r_reason = "control point displacement exceeds double precision range";
          return false;
        }
        if (!have_translation) {
          translation[axis] = change;
          translation_residual[axis] = residual;
        }
        else {
          if (change != translation[axis] || residual != translation_residual[axis]) {
            *r_reason = "control point displacement is not an exact uniform translation";
            return false;
          }
        }
      }
      have_translation = true;
    }
  }
  if (!have_translation) {
    *r_reason = "no support control points";
  }
  return have_translation;
}

MutableSpan<float3> PreviewNormals::reinitialize(const int64_t size)
{
  BLI_assert(size > 0);
  float3 *data = MEM_new_array_uninitialized<float3>(size, __func__);
  owner_ = ImplicitSharingPtr<>(implicit_sharing::info_for_mem_free(data));
  values_ = Span<float3>(data, size);
  return MutableSpan<float3>(data, size);
}

void MeshDeleter::operator()(Mesh *mesh) const
{
  if (mesh != nullptr) {
    BKE_id_free(nullptr, mesh);
  }
}

SurfacePreviewOptions curve_preview_options(const Curve &curve, const bool for_render)
{
  const int resolution_u = for_render && curve.resolu_ren > 0 ? curve.resolu_ren : curve.resolu;
  const int resolution_v = for_render && curve.resolv_ren > 0 ? curve.resolv_ren : curve.resolv;
  SurfacePreviewOptions options;
  options.boundary.segments_per_span = 2 * std::max(resolution_u, resolution_v) - 1;
  options.interior_subdivisions = options.boundary.segments_per_span;
  if (curve.id.system_properties) {
    const IDProperty *density = IDP_GetPropertyFromGroup(curve.id.system_properties,
                                                        "nurbs_isocurve_density");
    if (density && density->type == IDP_INT) {
      options.isocurve_subdivisions = std::clamp(IDP_int_get(density), 1, 64) + 1;
    }
  }
  NURBS_DEBUG_LOG("wire display '%s': %d isocurve subdivisions, system properties %p",
                  curve.id.name + 2, options.isocurve_subdivisions,
                  static_cast<void *>(curve.id.system_properties));
  /* Exact zero source tolerances still need a small numerical allowance for evaluating the same
   * NURBS boundary through its 3D curve and surface support. Without it, round-off at double
   * precision (for example, ~2e-16 in unit-scale geometry) rejects the whole display mesh. */
  options.boundary.evaluation_allowance = 1.0e-12;
  return options;
}

/* Match the coefficients produced by the native transform, whose accumulator starts at
 * the translation and adds one product per axis. A mismatch falls back to source evaluation. */
static double3 transport_point(const double4x4 &transform, const double3 &source)
{
  double3 point = transform.location();
  for (const int column : IndexRange(3)) {
    for (const int row : IndexRange(3)) {
      point[row] += transform[column][row] * source[column];
    }
  }
  return point;
}

struct TransportedComponents {
  Map<int64_t, bool> vertices;
  Map<int64_t, bool> edges;
  Map<int64_t, bool> faces;
  Map<int64_t, bool> curves;
  Map<int64_t, bool> surfaces;
};

/** Compare active source records. Each independent display surface or edge curve must be either
 * unchanged or transformed as a whole; a partial control-net deformation falls back to sampling.
 * Unused parent supports left by refinement do not contribute to the display. */
static bool source_matches_component_transform(const NurbsGeometry &source,
                                                 const NurbsGeometry &original,
                                                 const double4x4 &transform,
                                                 TransportedComponents &r_components)
{
  if (source.next_id != original.next_id || source.vertices.count() != original.vertices.count() ||
      source.edges.count() != original.edges.count() ||
      source.faces.count() != original.faces.count() ||
      source.curves.count() != original.curves.count() ||
      source.surfaces.count() != original.surfaces.count())
  {
    return false;
  }
  auto same_or_transformed = [&](const auto positions,
                                 const auto old_positions,
                                 const int count,
                                 bool &r_moved) {
    bool unchanged = true;
    bool transformed = true;
    for (const int i : IndexRange(count)) {
      const double3 old(old_positions(i));
      const double3 current(positions(i));
      const double3 expected = transport_point(transform, old);
      for (const int axis : IndexRange(3)) {
        if (!std::isfinite(current[axis]) || !std::isfinite(old[axis])) {
          return false;
        }
        unchanged &= current[axis] == old[axis];
        transformed &= current[axis] == expected[axis];
      }
    }
    r_moved = !unchanged && transformed;
    return unchanged || transformed;
  };
  const auto *old_vertex = static_cast<const NurbsTopologyVertex *>(original.vertices.first);
  for (const auto &vertex : source.vertices) {
    bool vertex_moved = false;
    if (vertex.id != old_vertex->id || vertex.tolerance < old_vertex->tolerance ||
        !same_or_transformed([&](const int) { return vertex.position; },
                               [&](const int) { return old_vertex->position; },
                               1,
                               vertex_moved))
    {
      return false;
    }
    r_components.vertices.add_new(vertex.id, vertex_moved);
    old_vertex = old_vertex->next;
  }
  Set<int64_t> active_curves, active_surfaces;
  const auto *old_edge = static_cast<const NurbsTopologyEdge *>(original.edges.first);
  for (const auto &edge : source.edges) {
    if (edge.id != old_edge->id || edge.curve_id != old_edge->curve_id ||
        !std::equal(edge.vertex_ids, edge.vertex_ids + 2, old_edge->vertex_ids) ||
        !std::equal(edge.parameter_range, edge.parameter_range + 2, old_edge->parameter_range) ||
        edge.tolerance < old_edge->tolerance)
    {
      return false;
    }
    active_curves.add(edge.curve_id);
    old_edge = old_edge->next;
  }
  const auto *old_face = static_cast<const NurbsTopologyFace *>(original.faces.first);
  for (const auto &face : source.faces) {
    if (face.id != old_face->id || face.surface_id != old_face->surface_id ||
        face.orientation != old_face->orientation ||
        face.material_index != old_face->material_index || face.tolerance < old_face->tolerance ||
        face.loops.count() != old_face->loops.count())
    {
      return false;
    }
    active_surfaces.add(face.surface_id);
    const auto *old_loop = static_cast<const NurbsTopologyLoop *>(old_face->loops.first);
    for (const auto &loop : face.loops) {
      if (loop.id != old_loop->id || loop.is_inner != old_loop->is_inner ||
          loop.edge_uses.count() != old_loop->edge_uses.count())
      {
        return false;
      }
      const auto *old_use = static_cast<const NurbsTopologyEdgeUse *>(old_loop->edge_uses.first);
      for (const auto &use : loop.edge_uses) {
        if (use.id != old_use->id || use.edge_id != old_use->edge_id ||
            use.pcurve_id != old_use->pcurve_id || use.reversed != old_use->reversed ||
            use.flag != old_use->flag || use.tolerance < old_use->tolerance)
        {
          return false;
        }
        active_curves.add(use.pcurve_id);
        old_use = old_use->next;
      }
      old_loop = old_loop->next;
    }
    old_face = old_face->next;
  }
  auto coefficients_unchanged =
      [&](const NurbsControlPoint *a, const NurbsControlPoint *b, const int count) {
        for (const int i : IndexRange(count)) {
          if (a[i].weight != b[i].weight ||
              !std::equal(a[i].position, a[i].position + 3, b[i].position))
          {
            return false;
          }
        }
        return true;
      };
  const auto *old_curve = static_cast<const NurbsCurveGeometry *>(original.curves.first);
  for (const auto &curve : source.curves) {
    if (curve.id != old_curve->id) {
      return false;
    }
    if (active_curves.contains(curve.id)) {
      if (curve.dimension != old_curve->dimension || curve.order != old_curve->order ||
          curve.points_num != old_curve->points_num || curve.knots_num != old_curve->knots_num ||
          !std::equal(curve.knots, curve.knots + curve.knots_num, old_curve->knots))
      {
        return false;
      }
      bool curve_moved = false;
      if (curve.dimension == 3) {
        if (!same_or_transformed([&](const int i) { return curve.points[i].position; },
                                   [&](const int i) { return old_curve->points[i].position; },
                                   curve.points_num,
                                   curve_moved))
        {
          return false;
        }
      }
      else if (!coefficients_unchanged(curve.points, old_curve->points, curve.points_num)) {
        return false;
      }
      for (const int i : IndexRange(curve.points_num)) {
        if (curve.points[i].weight != old_curve->points[i].weight) {
          return false;
        }
      }
      r_components.curves.add_new(curve.id, curve_moved);
    }
    old_curve = old_curve->next;
  }
  const auto *old_surface = static_cast<const NurbsSurfaceGeometry *>(original.surfaces.first);
  for (const auto &surface : source.surfaces) {
    if (surface.id != old_surface->id) {
      return false;
    }
    if (active_surfaces.contains(surface.id)) {
      if (surface.points_u != old_surface->points_u || surface.points_v != old_surface->points_v ||
          surface.order_u != old_surface->order_u || surface.order_v != old_surface->order_v ||
          surface.points_num != old_surface->points_num ||
          surface.knots_u_num != old_surface->knots_u_num ||
          surface.knots_v_num != old_surface->knots_v_num ||
          !std::equal(
              surface.knots_u, surface.knots_u + surface.knots_u_num, old_surface->knots_u) ||
          !std::equal(
              surface.knots_v, surface.knots_v + surface.knots_v_num, old_surface->knots_v) ||
          surface.texture_projection != old_surface->texture_projection ||
          surface_texture_domain(surface) != surface_texture_domain(*old_surface))
      {
        return false;
      }
      bool surface_moved = false;
      if (!same_or_transformed([&](const int i) { return surface.points[i].position; },
                                 [&](const int i) { return old_surface->points[i].position; },
                                 surface.points_num,
                                 surface_moved))
      {
        return false;
      }
      for (const int i : IndexRange(surface.points_num)) {
        if (surface.points[i].weight != old_surface->points[i].weight) {
          return false;
        }
      }
      r_components.surfaces.add_new(surface.id, surface_moved);
    }
    old_surface = old_surface->next;
  }
  for (const auto &edge : source.edges) {
    r_components.edges.add_new(edge.id, r_components.curves.lookup(edge.curve_id));
  }
  for (const auto &face : source.faces) {
    r_components.faces.add_new(face.id, r_components.surfaces.lookup(face.surface_id));
  }
  return true;
}

enum class DisplayLayoutReuse {
  None,
  Evaluated,
  Translated,
};

static std::optional<MeshEvaluation> assemble_display_mesh(const ReadSnapshot &source,
                                                            SurfacePreview &&preview,
                                                            const MeshEvaluation *previous,
                                                            DisplayLayoutReuse reuse,
                                                            double evaluation_start,
                                                            std::string *r_error,
                                                            Span<std::optional<double3>> interior_normals = {});

static std::optional<MeshEvaluation> transport_mesh_preview(const ReadSnapshot &source,
                                                     const ObjectEvaluation &previous,
                                                     const Mesh &display_mesh,
                                                     const double4x4 &transform)
{
  const double start = BLI_time_now_seconds();
  if (!previous.result || previous.result->is_transform_preview ||
      previous.result->undefined_normal_corners != 0 ||
      display_mesh.verts_num != previous.result->preview->points_num() ||
      display_mesh.faces_num != previous.result->mesh_to_preview_triangle.size())
  {
    return std::nullopt;
  }
  const auto &original = *previous.result;
  const double3x3 linear(transform);
  const bool translation = linear == double3x3::identity();
  bool invertible = true;
  const double3x3 normal_transform = translation ? linear :
      math::transpose(math::invert(linear, invertible));
  const auto gram = math::transpose(linear) * linear;
  double orthogonal_error = 0;
  for (const int i : IndexRange(3)) {
    for (const int j : IndexRange(3)) {
      orthogonal_error += std::abs(gram[i][j] - double(i == j));
    }
  }
  if (!invertible || !(math::determinant(linear) > 0) || !(orthogonal_error < 1e-6)) {
    return std::nullopt;
  }
  TransportedComponents components;
  if (!source_matches_component_transform(
          source.geometry(), original.source.geometry(), transform, components))
  {
    return std::nullopt;
  }
  auto preview = std::make_shared<SurfacePreview>(*original.preview);
  MeshEvaluation result{source, preview, nullptr, original.mesh_to_preview_triangle};
  const auto all_moved = [](const auto &map) {
    for (const bool moved : map.values()) {
      if (!moved) {
        return false;
      }
    }
    return true;
  };
  const bool whole = all_moved(components.faces) && all_moved(components.edges) &&
                     all_moved(components.vertices);
  Array<int8_t> movement(whole ? 0 : preview->boundary.positions.size(), -1);
  const auto assign_movement = [&](const int point, const bool moved) {
    if (point < 0 || point >= movement.size()) {
      return false;
    }
    if (movement[point] == -1) {
      movement[point] = int8_t(moved);
    }
    return movement[point] == int8_t(moved) ||
           transport_point(transform, preview->position(point)) == preview->position(point);
  };
  if (!whole) {
    /* Interior points can only belong to one face. Reconcile shared boundary vertices
     * with every incident face and curve before moving any of their samples. */
    for (const SurfacePreviewTriangle &triangle : preview->triangles) {
      const bool moved = components.faces.lookup(triangle.face_id);
      for (const int corner : IndexRange(3)) {
        const int point = triangle.points[corner];
        if (point < preview->boundary.positions.size() && !assign_movement(point, moved)) {
          return std::nullopt;
        }
      }
    }
    for (const int i : preview->boundary.positions.index_range()) {
      const int64_t vertex_id = preview->boundary.vertex_ids[i];
      if (vertex_id != 0 && !assign_movement(i, components.vertices.lookup(vertex_id))) {
        return std::nullopt;
      }
    }
    for (const EvaluatedBoundaryEdge &edge : preview->boundary.edges) {
      const bool moved = components.edges.lookup(edge.edge_id);
      for (const BoundarySample &sample : edge.samples) {
        if (!assign_movement(sample.point_index, moved)) {
          return std::nullopt;
        }
      }
    }
  }
  for (const int i : preview->boundary.positions.index_range()) {
    if (whole || movement[i] == 1) {
      preview->boundary.positions[i] = transport_point(transform, preview->boundary.positions[i]);
    }
  }
  for (auto &edge : preview->boundary.edges) {
    const bool moved = components.edges.lookup(edge.edge_id);
    for (auto &sample : edge.samples) {
      if (moved) {
        sample.curve_position = transport_point(transform, sample.curve_position);
      }
      for (const int axis : IndexRange(3)) {
        if (!std::isfinite(sample.curve_position[axis])) {
          return std::nullopt;
        }
      }
    }
  }
  for (auto &point : preview->interior) {
    if (whole || components.faces.lookup(point.face_id)) {
      point.position = transport_point(transform, point.position);
    }
  }
  result.mesh.reset(BKE_mesh_copy_for_eval(display_mesh));
  /* The object evaluator attaches its current material slots after this derived evaluation. */
  MEM_SAFE_DELETE(result.mesh->mat);
  result.mesh->totcol = 0;
  /* These arrays were shared by the mesh copy. Every position is replaced, so
   * detach without copying stale values. Tag the completed positions below. */
  MutableAttributeAccessor attributes = result.mesh->attributes_for_write();
  if (!attributes.assign_data("position", AttributeInitConstruct())) {
    return std::nullopt;
  }
  MutableSpan<float3> positions = result.mesh->vert_positions_for_write();
  if (positions.size() != preview->points_num()) {
    return std::nullopt;
  }
  for (const int i : positions.index_range()) {
    const double3 &position = preview->position_ref(i);
    for (const int axis : IndexRange(3)) {
      if (!std::isfinite(position[axis]) ||
          std::abs(position[axis]) > std::numeric_limits<float>::max())
      {
        return std::nullopt;
      }
      positions[i][axis] = float(position[axis]);
    }
    const double3 difference = position - double3(positions[i]);
    result.max_float_position_deviation = std::max(
        result.max_float_position_deviation, std::hypot(difference.x, difference.y, difference.z));
  }
  const Span<float3> old_positions = display_mesh.vert_positions();
  const auto rebuild_display = [&]() -> std::optional<MeshEvaluation> {
    if (!translation) {
      return std::nullopt;
    }
    /* Coordinate rounding can weld or separate nearby samples within an edge. Keep the proved
     * source translation and rebuild just the rounded mesh connectivity. If an entire edge
     * collapses, let ordinary evaluation choose a new sample layout from the original charts. */
    for (const EvaluatedBoundaryEdge &edge : preview->boundary.edges) {
      const int first = edge.samples.first().point_index;
      const int last = edge.samples.last().point_index;
      if (first != last && old_positions[first] != old_positions[last] &&
          positions[first] == positions[last])
      {
        return std::nullopt;
      }
    }
    preview->reused_faces = source.geometry().faces.count();
    return assemble_display_mesh(
        source, std::move(*preview), &original, DisplayLayoutReuse::Translated, start, nullptr);
  };
  result.display_edge_sample_aliases = coincident_display_samples(preview->boundary, positions);
  if (result.display_edge_sample_aliases.size() != original.display_edge_sample_aliases.size()) {
    return rebuild_display();
  }
  for (const auto alias : result.display_edge_sample_aliases.items()) {
    if (original.display_edge_sample_aliases.lookup_default(alias.key, -1) != alias.value) {
      return rebuild_display();
    }
  }
  /* Translation at large coordinates can collapse or recover float triangles. Retain the
   * cached connectivity only when the complete visibility map stays identical. */
  /* When every source triangle is displayed without aliases, the retained mesh's
   * corner indices are exactly the preview triples in order. Read those 12 bytes
   * per triangle without streaming the UVs and edge flags on each mouse move. */
  const Span<int> corners = display_mesh.corner_verts();
  const bool direct = result.display_edge_sample_aliases.is_empty() &&
                      preview->triangles.size() == result.mesh_to_preview_triangle.size() &&
                      corners.size() == preview->triangles.size() * 3;
  const auto triangle_points = [&](const int index) -> int3 {
    if (direct) {
      return int3(corners[3 * index], corners[3 * index + 1], corners[3 * index + 2]);
    }
    return preview->triangles[index].points;
  };
  int displayed = 0;
  for (const int i : preview->triangles.index_range()) {
    const int3 triangle = triangle_points(i);
    const bool visible = triangle_has_area(
        positions[triangle.x], positions[triangle.y], positions[triangle.z]);
    if (!visible && triangle_has_distinct_points(positions, triangle) !=
                        triangle_has_distinct_points(old_positions, triangle))
    {
      return std::nullopt;
    }
    const bool was_visible = displayed < result.mesh_to_preview_triangle.size() &&
                             result.mesh_to_preview_triangle[displayed] == i;
    if (visible != was_visible) {
      const bool retained_sliver = was_visible &&
                                   triangle_has_distinct_points(positions, triangle) &&
                                   !triangle_has_area(old_positions[triangle.x],
                                                      old_positions[triangle.y],
                                                      old_positions[triangle.z]);
      if (!retained_sliver) {
        return std::nullopt;
      }
    }
    displayed += was_visible;
  }
  result.corner_normals = original.corner_normals;
  if (translation) {
    result.mesh->tag_positions_changed_uniformly();
  }
  else {
    const auto meta = attributes.lookup_meta_data("custom_normal");
    if (!meta || meta->domain != AttrDomain::Corner || meta->data_type != AttrType::Float3 ||
        result.corner_normals.size() != result.mesh->corners_num)
    {
      return std::nullopt;
    }
    /* When every component moves, no old normal survives. Partial transforms
     * still detach a complete copy to retain all untouched corners. */
    MutableSpan<float3> rotated = result.corner_normals.reinitialize(result.mesh->corners_num);
    if (!whole) {
      std::copy(original.corner_normals.begin(), original.corner_normals.end(), rotated.begin());
    }
    /* Incident triangles usually share a source normal. Only reuse the
     * transform for identical input bits, respecting seams and hard edges. */
    Array<int> rotated_at(positions.size(), -1);
    for (const int i : result.mesh_to_preview_triangle.index_range()) {
      const int tri = result.mesh_to_preview_triangle[i];
      if (whole || components.faces.lookup(preview->triangles[tri].face_id)) {
        const int3 points = triangle_points(tri);
        for (const int corner : IndexRange(3)) {
          const int index = 3 * i + corner;
          int &prior = rotated_at[points[corner]];
          const float3 &normal = original.corner_normals[index];
          if (prior >= 0 &&
              std::memcmp(&original.corner_normals[prior], &normal, sizeof(float3)) == 0)
          {
            rotated[index] = rotated[prior];
          }
          else {
            rotated[index] = float3(math::normalize(normal_transform * double3(normal)));
            prior = index;
          }
        }
      }
    }
    if (!attributes.assign_data("custom_normal",
                                AttributeInitShared(rotated.data(), result.corner_normals.sharing_info())))
    {
      return std::nullopt;
    }
    result.mesh->tag_positions_changed();
  }
  result.skipped_degenerate_float_triangles = original.skipped_degenerate_float_triangles;
  result.skipped_repeated_point_segments = original.skipped_repeated_point_segments;
  preview->reused_faces = source.geometry().faces.count();
  result.reused_tessellation = result.reused_normals = result.is_transform_preview = true;
  NURBS_DEBUG_LOG(
      "rigid display preview: %.3f ms; %d points, %d triangles; "
      "component display transported, no source sampling",
      (BLI_time_now_seconds() - start) * 1000.0,
      int(positions.size()),
      result.mesh->faces_num);
  return result;
}

std::optional<MeshEvaluation> translate_mesh_preview(const ReadSnapshot &source,
                                                     const ObjectEvaluation &previous,
                                                     const Mesh &display_mesh,
                                                     const double3 &translation)
{
  double4x4 transform = double4x4::identity();
  transform.location() = translation;
  return transport_mesh_preview(source, previous, display_mesh, transform);
}

std::optional<MeshEvaluation> rotate_mesh_preview(const ReadSnapshot &source,
                                                  const ObjectEvaluation &previous,
                                                  const Mesh &display_mesh,
                                                  const double4x4 &transform)
{
  return transport_mesh_preview(source, previous, display_mesh, transform);
}

std::optional<MeshEvaluation> evaluate_mesh(const ReadSnapshot &source,
                                            const SurfacePreviewOptions &options,
                                            std::string *r_error,
                                            const ObjectEvaluation *previous)
{
  const double evaluation_start = BLI_time_now_seconds();
  /* A temporary transported display is never the starting point of another source edit or
   * final evaluation. Only the identical prepared candidate can hand it to the renderer. */
  if (previous && previous->result && previous->result->is_transform_preview &&
      &previous->result->source.geometry() != &source.geometry())
  {
    previous = nullptr;
  }
  /* A preflighted edit can hand its exact immutable source and owned display mesh to the
   * depsgraph. Copy the derived Mesh for independent renderer ownership, without sampling or
   * calculating source normals a second time. Share the immutable preview, while retaining the
   * current source lease for picking and stale-state checks. Released renderer meshes cannot
   * take this path. */
  if (previous && previous->result && previous->result->mesh && previous->options == options &&
      &previous->result->source.geometry() == &source.geometry())
  {
    const MeshEvaluation &cached = *previous->result;
    MeshEvaluation result{source,
                          cached.preview,
                          OwnedMesh(BKE_mesh_copy_for_eval(*cached.mesh)),
                          cached.mesh_to_preview_triangle};
    result.corner_normals = cached.corner_normals;
    result.skipped_degenerate_float_triangles = cached.skipped_degenerate_float_triangles;
    result.max_float_position_deviation = cached.max_float_position_deviation;
    result.skipped_repeated_point_segments = cached.skipped_repeated_point_segments;
    result.display_edge_sample_aliases = cached.display_edge_sample_aliases;
    result.undefined_normal_corners = cached.undefined_normal_corners;
    result.reused_tessellation = result.reused_normals = result.reused_evaluation = true;
    result.is_transform_preview = cached.is_transform_preview;
    if (r_error) {
      r_error->clear();
    }
    NURBS_DEBUG_LOG("mesh eval prepared preview hit: %.3f ms total; %d faces, %d triangles",
                    (BLI_time_now_seconds() - evaluation_start) * 1000.0,
                    source.geometry().faces.count(),
                    int(result.preview->triangles.size()));
    return result;
  }
  Vector<std::optional<double3>> interior_normals;
  const char *reason = nullptr;
  const bool prepare_normals = previous && previous->result &&
                               !supports_differ_only_by_translation(
                                   source.geometry(), previous->result->source.geometry(), &reason);
  bool reused = false;
  auto preview = previous && previous->result ?
                     refresh_surface_preview(source.geometry(),
                                             options,
                                             previous->result->source.geometry(),
                                             previous->options,
                                             *previous->result->preview,
                                             reused,
                                             r_error,
                                             prepare_normals ? &interior_normals : nullptr) :
                     tessellate_surfaces_for_display(
                         source.geometry(), options, r_error, &interior_normals);
  if (!preview) {
    NURBS_DEBUG_LOG("preview failed after %.3f ms: %s",
                    (BLI_time_now_seconds() - evaluation_start) * 1000.0,
                    r_error ? r_error->c_str() : "no diagnostic");
    return std::nullopt;
  }
  const MeshEvaluation *cached = previous && previous->result ? &*previous->result : nullptr;
  return assemble_display_mesh(source,
                               std::move(*preview),
                               cached,
                               reused ? DisplayLayoutReuse::Evaluated : DisplayLayoutReuse::None,
                               evaluation_start,
                               r_error,
                               interior_normals);
}

static std::optional<MeshEvaluation> assemble_display_mesh(const ReadSnapshot &source,
                                                            SurfacePreview &&preview,
                                                            const MeshEvaluation *previous,
                                                            DisplayLayoutReuse reuse,
                                                            double evaluation_start,
                                                            std::string *r_error,
                                                            Span<std::optional<double3>> interior_normals)
{
  const bool transported = reuse == DisplayLayoutReuse::Translated;
  bool reused = reuse != DisplayLayoutReuse::None;
  double position_ms = 0.0, triangle_filter_ms = 0.0, edge_build_ms = 0.0;
  double mesh_build_ms = 0.0, normal_ms = 0.0;
  int normal_evaluations = 0;
  auto fail = [&](const char *message) -> std::optional<MeshEvaluation> {
    if (r_error != nullptr) {
      *r_error = message;
    }
    return std::nullopt;
  };
  if (preview.triangles.size() > std::numeric_limits<int>::max() / 3) {
    return fail("NURBS display mesh exceeds the corner index range");
  }
  Array<float3> positions(preview.points_num());
  double max_float_position_deviation = 0.0;
  const double position_start = BLI_time_now_seconds();
  for (const int i : positions.index_range()) {
    const double3 position = preview.position(i);
    for (const int axis : IndexRange(3)) {
      if (!std::isfinite(position[axis]) ||
          std::abs(position[axis]) > std::numeric_limits<float>::max())
      {
        return fail("NURBS source exceeds the float display coordinate range");
      }
      positions[i][axis] = float(position[axis]);
    }
    const double3 difference = position - double3(positions[i]);
    max_float_position_deviation = std::max(
        max_float_position_deviation, std::hypot(difference.x, difference.y, difference.z));
  }
  position_ms = (BLI_time_now_seconds() - position_start) * 1000.0;
  const double triangle_filter_start = BLI_time_now_seconds();
  const auto visible = [&](const int index) {
    const int3 points = preview.triangles[index].points;
    return triangle_has_area(positions[points[0]], positions[points[1]], positions[points[2]]);
  };
  Vector<int> display_triangles, collapsed;
  display_triangles.reserve(preview.triangles.size());
  for (const int i : preview.triangles.index_range()) {
    if (visible(i)) {
      display_triangles.append(i);
    }
    else {
      collapsed.append(i);
    }
  }
  const bool retessellated = retessellate_display_slivers(preview, positions, collapsed);
  if (retessellated) {
    reused = false;
    for (const int i : collapsed) {
      if (visible(i)) {
        display_triangles.append(i);
      }
    }
    std::sort(display_triangles.begin(), display_triangles.end());
  }
  auto aliases = coincident_display_samples(preview.boundary, positions);
  if (transported) {
    /* Losing a whole native face may require different samples on the exact source. Keep
     * the original fallback for that situation, even if other components are still visible. */
    Set<int64_t> visible_faces;
    for (const int triangle : display_triangles) {
      visible_faces.add(preview.triangles[triangle].face_id);
    }
    for (const int triangle : previous->mesh_to_preview_triangle) {
      if (!visible_faces.contains(previous->preview->triangles[triangle].face_id)) {
        return std::nullopt;
      }
    }
  }
  retain_connected_slivers(preview, positions, aliases, collapsed, display_triangles);
  MeshEvaluation result{source,
                        std::make_shared<const SurfacePreview>(std::move(preview)),
                        nullptr,
                        SharedPreviewArray<int>(std::move(display_triangles))};
  result.reused_tessellation = reused || transported;
  result.is_transform_preview = transported;
  result.max_float_position_deviation = max_float_position_deviation;
  result.skipped_degenerate_float_triangles = result.preview->triangles.size() -
                                              result.mesh_to_preview_triangle.size();
  triangle_filter_ms = (BLI_time_now_seconds() - triangle_filter_start) * 1000.0;
  const double edge_build_start = BLI_time_now_seconds();
  result.display_edge_sample_aliases = std::move(aliases);
  const bool has_aliases = !result.display_edge_sample_aliases.is_empty();
  const auto display_point = [&](const int point) {
    return has_aliases ? result.display_edge_sample_aliases.lookup_default(point, point) : point;
  };
  /* Interior samples of a loose wire have private indices, even on a reused edge.
   * With at least one such sample per edge and distinct ends no unordered pair can
   * occur twice. Short, closed or aliased edges still use the deduplication set. */
  bool direct_wires = source.geometry().faces.is_empty() && !has_aliases &&
                      result.preview->boundary.uses.is_empty();
  int64_t segments = 0;
  for (const EvaluatedBoundaryEdge &edge : result.preview->boundary.edges) {
    segments += edge.samples.size() - 1;
    direct_wires &= edge.samples.size() >= 3 &&
                    edge.samples.first().point_index != edge.samples.last().point_index;
  }
  Vector<int2> edges;
  edges.reserve(segments);
  Set<int2> edge_keys;
  for (const EvaluatedBoundaryEdge &edge : result.preview->boundary.edges) {
    for (const int i : IndexRange(edge.samples.size() - 1)) {
      const int a = display_point(edge.samples[i].point_index);
      const int b = display_point(edge.samples[i + 1].point_index);
      if (a == b) {
        result.skipped_repeated_point_segments++;
        continue;
      }
      /* Deduplicate by derived indices. Native edges retain their own identities and parameters
       * in the preview, including when a shared surface edge collapses to one display point.
       */
      if (direct_wires || edge_keys.add(int2(std::min(a, b), std::max(a, b)))) {
        edges.append({a, b});
      }
    }
  }
  edge_build_ms = (BLI_time_now_seconds() - edge_build_start) * 1000.0;
  const int faces_num = int(result.mesh_to_preview_triangle.size());
  /* The layout can survive deformation, while float quantization can still collapse
   * triangles. Check the actual corner indices and the boundary prefix (including
   * loose wires), independent of the preview reuse flag. */
  const Mesh *prior_mesh = previous && previous->mesh && previous->preview ?
                               previous->mesh.get() :
                               nullptr;
  const auto same_connectivity = [&]() {
    if (!prior_mesh || faces_num == 0 || prior_mesh->faces_num != faces_num ||
        prior_mesh->verts_num != positions.size() || prior_mesh->edges_num < edges.size() ||
        !std::equal(edges.begin(), edges.end(), prior_mesh->edges().begin()) ||
        prior_mesh->corner_edges().size() != faces_num * 3)
    {
      return false;
    }
    /* A disappeared loose wire must not survive just because the prefix got shorter. */
    if (previous->preview->boundary.edges.size() != result.preview->boundary.edges.size() ||
        previous->skipped_repeated_point_segments != result.skipped_repeated_point_segments ||
        !previous->display_edge_sample_aliases.is_empty() || has_aliases)
    {
      return false;
    }
    for (const int i : result.preview->boundary.edges.index_range()) {
      const auto &a = previous->preview->boundary.edges[i].samples;
      const auto &b = result.preview->boundary.edges[i].samples;
      if (a.size() != b.size()) {
        return false;
      }
      for (const int j : a.index_range()) {
        if (a[j].point_index != b[j].point_index) {
          return false;
        }
      }
    }
    const Span<int> corners = prior_mesh->corner_verts();
    for (const int i : result.mesh_to_preview_triangle.index_range()) {
      const auto &triangle = result.preview->triangles[result.mesh_to_preview_triangle[i]];
      for (const int j : IndexRange(3)) {
        if (corners[i * 3 + j] != triangle.points[j]) {
          return false;
        }
      }
    }
    return true;
  };
  const bool reuse_edges = same_connectivity();
  const int boundary_count = int(edges.size());
  Array<int> triangle_edges;
  const auto foreach_corner = [&](const auto &add) {
    for (const int index : result.mesh_to_preview_triangle) {
      const int3 tri = result.preview->triangles[index].points;
      for (const int j : IndexRange(3)) {
        if (!add(display_point(tri[j]), display_point(tri[(j + 1) % 3]))) {
          return false;
        }
      }
    }
    return true;
  };
  if (!reuse_edges) {
    /* Interior edges normally occur twice, and the boundary prefix is already stored. */
    edges.reserve(edges.size() + 3LL * faces_num / 2);
  }
  const bool built_edges = !reuse_edges && build_display_edges(
      positions.size(), 3 * faces_num, edges, triangle_edges, foreach_corner);
  const double mesh_build_start = BLI_time_now_seconds();
  const bool same_display_triangles = previous &&
                                      previous->mesh_to_preview_triangle ==
                                          result.mesh_to_preview_triangle;
  /* Reuse topology and face attributes only for the same immutable UV triangles,
   * display mask, seam samples, face assignments and support texture domains.
   * New positions and source normals are still evaluated on the edited surface. */
  const auto can_copy_layout = [&]() {
    if (!reuse_edges || !same_display_triangles || !reused ||
        previous->undefined_normal_corners != 0 ||
        previous->preview->triangles.begin() != result.preview->triangles.begin() ||
        previous->preview->isocurves.begin() != result.preview->isocurves.begin() ||
        previous->preview->isocurves.size() != result.preview->isocurves.size())
    {
      return false;
    }
    const NurbsGeometry &old = previous->source.geometry();
    const auto *old_face = static_cast<const NurbsTopologyFace *>(old.faces.first);
    for (const auto &face : source.geometry().faces) {
      if (!old_face || old_face->id != face.id || old_face->surface_id != face.surface_id ||
          old_face->material_index != face.material_index)
      {
        return false;
      }
      old_face = old_face->next;
    }
    const auto *old_surface = static_cast<const NurbsSurfaceGeometry *>(old.surfaces.first);
    for (const auto &surface : source.geometry().surfaces) {
      if (!old_surface || old_surface->id != surface.id ||
          old_surface->texture_projection != surface.texture_projection ||
          surface_texture_domain(*old_surface) != surface_texture_domain(surface))
      {
        return false;
      }
      old_surface = old_surface->next;
    }
    return !old_face && !old_surface;
  };
  const bool copy_layout = can_copy_layout();
  MutableSpan<int> corner_verts;
  if (copy_layout) {
    result.mesh.reset(BKE_mesh_copy_for_eval(*prior_mesh));
    MEM_SAFE_DELETE(result.mesh->mat);
    result.mesh->totcol = 0;
    result.mesh->tag_positions_changed();
    if (!result.mesh->attributes_for_write().assign_data("position", AttributeInitConstruct())) {
      if (r_error) {
        *r_error = "Could not replace NURBS display positions";
      }
      return std::nullopt;
    }
    result.mesh_to_preview_triangle = previous->mesh_to_preview_triangle;
  }
  else {
    result.mesh.reset(BKE_mesh_new_nomain(positions.size(),
                                         reuse_edges ? prior_mesh->edges_num : edges.size(),
                                         faces_num,
                                         faces_num * 3));
  }
  Mesh &mesh = *result.mesh;
  mesh.vert_positions_for_write().copy_from(positions);
  if (!copy_layout) {
    mesh.edges_for_write().copy_from(reuse_edges ? prior_mesh->edges() : edges.as_span());
    if (!result.preview->isocurves.is_empty()) {
      auto next = mesh.attributes_for_write().lookup_or_add_for_write_span<int>(
          ".nurbs_isocurve_next", bke::AttrDomain::Point);
      next.span.fill(-1);
      for (const auto &segment : result.preview->isocurves) {
        next.span[segment.points.x] = segment.points.y;
      }
      next.finish();
    }
    MutableSpan<int> offsets = mesh.face_offsets_for_write();
    corner_verts = mesh.corner_verts_for_write();
    for (const int i : offsets.index_range()) {
      offsets[i] = i * 3;
    }
  }
  if (faces_num > 0) {
    const double normal_start = BLI_time_now_seconds();
    const auto index = TopologyIndex::build(source.geometry(), r_error);
    if (!index) {
      return std::nullopt;
    }
    Map<int64_t, const NurbsSurfaceGeometry *> surfaces;
    for (const NurbsSurfaceGeometry &surface : source.geometry().surfaces) {
      surfaces.add_new(surface.id, &surface);
    }
    const char *normal_reuse_reason = nullptr;
    const bool support_translation = transported ||
                                     (previous && same_display_triangles &&
                                      previous->corner_normals.size() == mesh.corners_num &&
                                      supports_differ_only_by_translation(source.geometry(),
                                                                          previous->source.geometry(),
                                                                          &normal_reuse_reason));
    const bool reuse_normals = reused && same_display_triangles && previous &&
                               previous->corner_normals.size() == mesh.corners_num &&
                               support_translation;
    const bool share_normals = copy_layout && reuse_normals;
    MutableSpan<float3> normals;
    if (!share_normals) {
      normals = result.corner_normals.reinitialize(mesh.corners_num);
    }
    Array<int> prior_normal_triangle;
    int reused_normal_triangles = reuse_normals ? faces_num : 0;
    if (transported && !reuse_normals) {
      prior_normal_triangle = Array<int>(faces_num, -1);
      /* Matching triangles keep the original source normals, even when a differently rounded
       * neighbor enters or leaves the float mesh. A flipped display diagonal has new knot-side
       * choices and must use ordinary source evaluation for its corners. */
      int old = 0;
      for (const int i : result.mesh_to_preview_triangle.index_range()) {
        const int current = result.mesh_to_preview_triangle[i];
        while (old < previous->mesh_to_preview_triangle.size() &&
               previous->mesh_to_preview_triangle[old] < current)
        {
          old++;
        }
        if (old == previous->mesh_to_preview_triangle.size()) {
          break;
        }
        if (previous->mesh_to_preview_triangle[old] != current) {
          continue;
        }
        const auto &triangle = result.preview->triangles[current];
        const auto &original = previous->preview->triangles[current];
        if (triangle.points == original.points &&
            std::equal(triangle.parameters, triangle.parameters + 3, original.parameters))
        {
          prior_normal_triangle[i] = old;
          reused_normal_triangles++;
        }
      }
    }
    else if (!reuse_normals && previous && !previous->is_transform_preview &&
        previous->preview && previous->undefined_normal_corners == 0 &&
        previous->corner_normals.size() == previous->mesh_to_preview_triangle.size() * 3)
    {
      /* A topology edit can add or remove other faces. A prior triangle
       * only needs its own three normals and an identical UV neighborhood. */
      Map<int64_t, const NurbsTopologyFace *> previous_faces;
      Map<int64_t, const NurbsSurfaceGeometry *> previous_surfaces;
      for (const NurbsTopologyFace &face : previous->source.geometry().faces) {
        previous_faces.add_new(face.id, &face);
      }
      for (const NurbsSurfaceGeometry &surface : previous->source.geometry().surfaces) {
        previous_surfaces.add_new(surface.id, &surface);
      }
      Set<int64_t> unchanged_faces;
      for (const NurbsTopologyFace &face : source.geometry().faces) {
        const NurbsTopologyFace *const *old_face = previous_faces.lookup_ptr(face.id);
        const NurbsSurfaceGeometry *const *old_surface =
            previous_surfaces.lookup_ptr(face.surface_id);
        const NurbsSurfaceGeometry *const *surface = surfaces.lookup_ptr(face.surface_id);
        if (old_face && old_surface && surface && (*old_face)->surface_id == face.surface_id &&
            (*old_face)->orientation == face.orientation &&
            surface_coefficients_identical(**surface, **old_surface))
        {
          unchanged_faces.add(face.id);
        }
      }
      if (!unchanged_faces.is_empty()) {
        prior_normal_triangle = Array<int>(faces_num, -1);
        /* On a topology change, the same face can move to a different range
         * of display triangles. Match locally, checking all three UVs so even
         * one-sided knot limits remain identical. */
        const bool aligned = reused && same_display_triangles;
        Map<int64_t, int> next_triangle;
        if (!aligned) {
          int64_t last_face = 0;
          for (const int i : previous->mesh_to_preview_triangle.index_range()) {
            const auto &old = previous->preview->triangles[previous->mesh_to_preview_triangle[i]];
            if (i == 0 || last_face != old.face_id) {
              next_triangle.add(old.face_id, i);
              last_face = old.face_id;
            }
          }
        }
        int64_t last_face = 0;
        bool unchanged = false;
        int *next = nullptr;
        for (const int i : result.mesh_to_preview_triangle.index_range()) {
          const int current_index = result.mesh_to_preview_triangle[i];
          const auto face_id = result.preview->triangles[current_index].face_id;
          if (i == 0 || face_id != last_face) {
            last_face = face_id;
            unchanged = unchanged_faces.contains(face_id);
            next = !aligned && unchanged ? next_triangle.lookup_ptr(face_id) : nullptr;
          }
          if (!unchanged) {
            continue;
          }
          int prior = i;
          if (!aligned) {
            if (!next || *next >= previous->mesh_to_preview_triangle.size()) {
              continue;
            }
            prior = (*next)++;
          }
          const int previous_index = previous->mesh_to_preview_triangle[prior];
          const SurfacePreviewTriangle &current = result.preview->triangles[current_index];
          const SurfacePreviewTriangle &old = previous->preview->triangles[previous_index];
          if (current.face_id == old.face_id &&
              std::equal(current.parameters,
                         current.parameters + 3,
                         old.parameters,
                         [](const double2 &a, const double2 &b) { return a == b; }))
          {
            prior_normal_triangle[i] = prior;
            reused_normal_triangles++;
          }
        }
      }
    }
    if (transported) {
      normal_reuse_reason = "float connectivity changed during translation";
    }
    else if (!reused) {
      normal_reuse_reason = "preview layout was rebuilt";
    }
    else if (!same_display_triangles) {
      normal_reuse_reason = "display triangle map changed";
    }
    else if (!previous) {
      normal_reuse_reason = "no previous object evaluation";
    }
    else if (previous->corner_normals.size() != mesh.corners_num) {
      normal_reuse_reason = "previous normal array size changed";
    }
    result.reused_normals = reuse_normals;
    if (reuse_normals) {
      NURBS_DEBUG_LOG("normal cache reused for all %d display triangles: uniform support translation",
                      faces_num);
    }
    else if (reused_normal_triangles > 0) {
      NURBS_DEBUG_LOG("normal cache partially reused for %d/%d display triangles; %s",
                      reused_normal_triangles,
                      faces_num,
                      normal_reuse_reason ? normal_reuse_reason : "changed face normals recalculated");
    }
    else {
      NURBS_DEBUG_LOG("normal cache not reused: %s", normal_reuse_reason);
    }
    if (share_normals) {
      result.corner_normals = previous->corner_normals;
    }
    else if (reuse_normals) {
      std::copy(previous->corner_normals.begin(),
                previous->corner_normals.end(),
                normals.begin());
      result.undefined_normal_corners = previous->undefined_normal_corners;
    }
    /* A face usually occupies one run. Keep disjoint runs in emission order for
     * repaired layouts without storing another index for every display triangle. */
    using TriangleRuns = Vector<IndexRange, 1>;
    Map<int64_t, TriangleRuns> face_triangles;
    if (!share_normals) {
      int run_start = 0;
      int64_t run_face = 0;
      for (const int i : result.mesh_to_preview_triangle.index_range()) {
        const auto &triangle = result.preview->triangles[result.mesh_to_preview_triangle[i]];
        if (!copy_layout) {
          for (const int j : IndexRange(3)) {
            corner_verts[i * 3 + j] = display_point(triangle.points[j]);
          }
        }
        if (!reuse_normals && (i == 0 || run_face != triangle.face_id)) {
          if (i != 0) {
            face_triangles.lookup_or_add_default(run_face).append(IndexRange(run_start, i - run_start));
          }
          run_face = triangle.face_id;
          run_start = i;
        }
      }
      if (!reuse_normals) {
        face_triangles.lookup_or_add_default(run_face).append(IndexRange(run_start, faces_num - run_start));
      }
    }
    if (!reuse_normals) {
      /* Interior sample indices are private to one face. Unlike boundary indices,
       * they cannot refer to two chart seams. Keep the exact UV check for repaired
       * diagonals. A multi-span chart still needs distinct one-sided derivatives. */
      Array<int> interior_samples(result.preview->interior.size(), -1);
      const int boundary_count = result.preview->boundary.positions.size();
      struct FaceNormalWork {
        const NurbsTopologyFace *face;
        const TriangleRuns *triangles;
        int evaluations = 0;
        int undefined_corners = 0;
        bool failed = false;
        std::string error;
      };
      int64_t covered = 0;
      Vector<FaceNormalWork> work;
      for (const NurbsTopologyFace &face : source.geometry().faces) {
        if (const auto *triangles = std::as_const(face_triangles).lookup_ptr(face.id)) {
          for (const IndexRange run : *triangles) {
            covered += run.size();
          }
          work.append({&face, triangles, 0, 0, false, {}});
        }
      }
      if (covered != faces_num) {
        if (r_error) {
          *r_error = "Display triangle refers to a missing source face";
        }
        return std::nullopt;
      }
      const auto evaluate_face = [&](FaceNormalWork &job) {
        const NurbsTopologyFace &face = *job.face;
        const NurbsSurfaceGeometry &surface = *std::as_const(surfaces).lookup(face.surface_id);
        Map<std::pair<double2, int>, int> sample_indices;
        Vector<SurfaceDifferentialSample> samples;
        const bool single_span = surface.points_u == surface.order_u &&
                                 surface.points_v == surface.order_v;
        /* On a single-span face, fused interior normals are already complete.
         * Retain only the corners which still need a differential lookup. */
        Vector<int2> pending_corners;
        const bool fused = single_span && !interior_normals.is_empty();
        if (!fused) {
          const int64_t count = job.triangles->first().size();
          samples.reserve(count / 2);
          pending_corners.reserve(count * 3);
        }
        bool evaluated_any = false;
        for (const IndexRange run : *job.triangles) {
          for (const int i : run) {
            if (reused_normal_triangles != 0 && prior_normal_triangle[i] >= 0) {
              const int prior = prior_normal_triangle[i];
              for (const int corner : IndexRange(3)) {
                normals[i * 3 + corner] = previous->corner_normals[prior * 3 + corner];
              }
              continue;
            }
            evaluated_any = true;
            const auto &triangle = result.preview->triangles[result.mesh_to_preview_triangle[i]];
            if (single_span) {
              /* There are no interior knots at which a left and right limit
               * differ. Domain endpoints already use the one available span. */
              for (const int j : IndexRange(3)) {
                const double2 parameter = triangle.parameters[j];
                const int index = triangle.points[j] - boundary_count;
                int sample;
                if (index >= 0 && result.preview->interior[index].face_id == face.id &&
                    result.preview->interior[index].parameter == parameter)
                {
                  if (!interior_normals.is_empty() && interior_normals[index]) {
                    normals[i * 3 + j] = float3(*interior_normals[index] * face.orientation);
                    continue;
                  }
                  int &slot = interior_samples[index];
                  if (slot == -1) {
                    slot = samples.size();
                  }
                  sample = slot;
                }
                else {
                  sample = sample_indices.lookup_or_add({parameter, 0}, samples.size());
                }
                if (sample == samples.size()) {
                  samples.append({parameter, {KnotSide::Right, KnotSide::Right}});
                }
                pending_corners.append({i * 3 + j, sample});
              }
              continue;
            }
            double2 center;
            for (const int axis : IndexRange(2)) {
              center[axis] = std::lerp(
                  std::midpoint(triangle.parameters[0][axis], triangle.parameters[1][axis]),
                  triangle.parameters[2][axis],
                  1.0 / 3.0);
            }
            for (const int j : IndexRange(3)) {
              const double2 parameter = triangle.parameters[j];
              const SurfaceLimits limits{center.x < parameter.x ? KnotSide::Left : KnotSide::Right,
                                         center.y < parameter.y ? KnotSide::Left : KnotSide::Right};
              /* Adjacent triangles share one source normal unless a meaningful knot side differs. */
              const bool left_u = limits.u == KnotSide::Left &&
                                  std::binary_search(surface.knots_u + surface.order_u,
                                                     surface.knots_u + surface.points_u,
                                                     parameter.x);
              const bool left_v = limits.v == KnotSide::Left &&
                                  std::binary_search(surface.knots_v + surface.order_v,
                                                     surface.knots_v + surface.points_v,
                                                     parameter.y);
              const std::pair<double2, int> key{parameter, int(left_u) | (int(left_v) << 1)};
              const int sample = sample_indices.lookup_or_add(key, samples.size());
              if (sample == samples.size()) {
                samples.append({parameter, limits});
              }
              pending_corners.append({i * 3 + j, sample});
            }
          }
        }
        if (!evaluated_any) {
          return;
        }
        /* Validate once per support and reuse basis and derivative weights across its grid. */
        const auto differentials = evaluate_surface_differentials(surface, samples, &job.error);
        if (!differentials) {
          job.failed = true;
          return;
        }
        job.evaluations = samples.size();
        Vector<std::optional<float3>> source_normals;
        source_normals.reserve(samples.size());
        for (const int sample : samples.index_range()) {
          const auto &differential = (*differentials)[sample];
          const auto normal = differential.normal ?
                                  differential.normal :
                                  evaluate_surface_pole_normal(
                                      surface, samples[sample].parameter, samples[sample].limits);
          source_normals.append(normal ? std::optional(float3(*normal * face.orientation)) :
                                         std::nullopt);
        }
        for (const int2 corner_sample : pending_corners) {
          const auto &normal = source_normals[corner_sample.y];
          normals[corner_sample.x] = normal.value_or(float3(0));
          if (!normal) {
            job.undefined_corners++;
          }
        }
      };
      /* Each native face owns disjoint display corners, even along a shared edge. */
      const int64_t grain_size = faces_num >= 8192 ? 1 : std::max<int64_t>(work.size(), 1);
      threading::parallel_for(work.index_range(), grain_size, [&](const IndexRange range) {
        for (const int i : range) {
          evaluate_face(work[i]);
        }
      });
      for (const FaceNormalWork &job : work) {
        if (job.failed) {
          if (r_error) {
            *r_error = job.error;
          }
          return std::nullopt;
        }
        normal_evaluations += job.evaluations;
        result.undefined_normal_corners += job.undefined_corners;
      }
    }
    auto attributes = mesh.attributes_for_write();
    if (!copy_layout) {
      auto materials = attributes.lookup_or_add_for_write_span<int>("material_index",
                                                                    AttrDomain::Face);
      auto sharp_faces = attributes.lookup_or_add_for_write_span<bool>("sharp_face",
                                                                       AttrDomain::Face);
      constexpr StringRefNull uv_name = "UVMap";
      auto uv_map = attributes.lookup_or_add_for_write_only_span<float2>(uv_name,
                                                                        AttrDomain::Corner);
      struct FaceAppearance {
        int material_index;
        NurbsTextureProjection projection;
        double2 minimum;
        double2 extent;
      };
      Map<int64_t, FaceAppearance> appearance;
      for (const NurbsTopologyFace &face : source.geometry().faces) {
        const NurbsSurfaceGeometry &surface = *surfaces.lookup(face.surface_id);
        const auto [minimum, maximum] = surface_texture_domain(surface);
        appearance.add_new(face.id,
                           {face.material_index, surface.texture_projection, minimum, maximum - minimum});
      }
      for (const int i : result.mesh_to_preview_triangle.index_range()) {
        const auto &triangle = result.preview->triangles[result.mesh_to_preview_triangle[i]];
        const FaceAppearance &face = appearance.lookup(triangle.face_id);
        materials.span[i] = face.material_index;
        sharp_faces.span[i] = false;
        /* The same position can have separate coordinates at a shared edge or a collapsed pole.
         * Normalize in the support's full domain so a new trim does not stretch the texture. */
        const double2 interior = face.projection == NURBS_TEXTURE_SUPPORT ?
                                     double2(0) :
                                     (triangle.parameters[0] + triangle.parameters[1] +
                                      triangle.parameters[2]) / 3.0;
        for (const int corner : IndexRange(3)) {
          const double2 parameter = triangle.parameters[corner];
          const double2 uv = face.projection == NURBS_TEXTURE_SUPPORT ?
                                parameter :
                                surface_texture_parameter(face.projection, parameter, interior);
          const double2 local = uv - face.minimum;
          uv_map.span[i * 3 + corner] = {float(local.x / face.extent.x),
                                         float(local.y / face.extent.y)};
        }
      }
      materials.finish();
      sharp_faces.finish();
      uv_map.finish();
      mesh.uv_maps_active_set(uv_name);
      mesh.uv_maps_default_set(uv_name);
      if (reuse_edges) {
        mesh.corner_edges_for_write().copy_from(prior_mesh->corner_edges());
      }
      else if (built_edges) {
        mesh.corner_edges_for_write().copy_from(triangle_edges);
      }
      else {
        mesh_calc_edges(mesh, true, false);
      }
    }
    if (copy_layout && !share_normals) {
      attributes.remove("custom_normal");
    }
    if (!share_normals && result.undefined_normal_corners == 0) {
      /* Blender's free corner normals accept these already normalized source vectors directly.
       * Encoding corner-fan spaces would calculate mesh normals, split fans, and quantize the
       * values only for the renderer to decode them again. */
      if (!attributes.add<float3>("custom_normal",
                                  AttrDomain::Corner,
                                  AttributeInitShared(normals.data(), result.corner_normals.sharing_info())))
      {
        if (r_error) {
          *r_error = "Could not attach source normals to the NURBS display mesh";
        }
        return std::nullopt;
      }
    }
    else if (!share_normals) {
      /* Zero source frames retain Blender's existing automatic-normal fallback semantics. */
      mesh_set_custom_normals_normalized(mesh, normals);
    }
    normal_ms = (BLI_time_now_seconds() - normal_start) * 1000.0;

    /* Use the mesh renderer's existing optimal-display pipeline, also used by subdivision.
     * The evaluated mesh remains triangulated for shading/picking; its wire display follows
     * each source face's preview grid. Boundary and loose source edges stay visible. */
    mesh.runtime->subsurf_optimal_display_edges.clear();
    mesh.runtime->subsurf_optimal_display_edges.resize(mesh.edges_num, false);
    /* Both builders preserve the distinct boundary prefix, including loose wires. */
    for (const int i : IndexRange(boundary_count)) {
      mesh.runtime->subsurf_optimal_display_edges[i].set();
    }
    const Span<int> corner_edges = mesh.corner_edges();
    for (const int i : result.mesh_to_preview_triangle.index_range()) {
      for (const int corner : IndexRange(3)) {
        if (result.preview->triangles[result.mesh_to_preview_triangle[i]].display_edges[corner]) {
          mesh.runtime->subsurf_optimal_display_edges[corner_edges[3 * i + corner]].set();
        }
      }
    }
    const auto groups = face_patch_groups(source.geometry(), *index);
    if (!groups.seams.is_empty()) {
      Set<int2> hidden;
      for (const auto &edge : result.preview->boundary.edges) {
        if (groups.seams.contains(edge.edge_id)) {
          for (const int i : IndexRange(edge.samples.size() - 1)) {
            const int a = display_point(edge.samples[i].point_index);
            const int b = display_point(edge.samples[i + 1].point_index);
            hidden.add(int2(std::min(a, b), std::max(a, b)));
          }
        }
      }
      for (const int i : IndexRange(boundary_count)) {
        const int2 edge = mesh.edges()[i];
        if (hidden.contains(int2(std::min(edge.x, edge.y), std::max(edge.x, edge.y)))) {
          mesh.runtime->subsurf_optimal_display_edges[i].reset();
        }
      }
    }
  }
  mesh_build_ms = (BLI_time_now_seconds() - mesh_build_start) * 1000.0;
  NURBS_DEBUG_LOG(
      "mesh eval %s: %.3f ms total; %.3f preview, %.3f positions, %.3f triangle filter, "
      "%.3f edges, %.3f mesh build, %.3f normals; %d faces, %d boundaries, %d preview "
      "points, %d triangles, %d display triangles, %d source normal evaluations, normals "
      "%s, %d degenerate triangles",
      transported ? "transported layout" : reused ? "cache hit" : "cache miss",
      (BLI_time_now_seconds() - evaluation_start) * 1000.0,
      (mesh_build_start - evaluation_start) * 1000.0,
      position_ms,
      triangle_filter_ms,
      edge_build_ms,
      mesh_build_ms,
      normal_ms,
      source.geometry().faces.count(),
      int(result.preview->boundary.edges.size()),
      result.preview->points_num(),
      int(result.preview->triangles.size()),
      faces_num,
      normal_evaluations,
      result.reused_normals ? "reused" : "recalculated",
      result.skipped_degenerate_float_triangles);
  return result;
}

}  // namespace blender::bke::nurbs
