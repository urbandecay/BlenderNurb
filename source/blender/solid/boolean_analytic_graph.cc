/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_face_regions.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "SOL_spline.hh"
#include "SOL_surface_search.hh"
#include "affine_rim_recovery.hh"
#include "analytic_classification_policy.hh"
#include "analytic_operand_internal.hh"
#include "boundary_interface.hh"
#include "cone_chart.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "line_plane_root.hh"
#include "regular_surface_cuts.hh"
#include "spline_identity.hh"
#include "spline_sweep.hh"
#include "shared_planar_regions.hh"
#include "shared_spline_regions.hh"
#include "boolean_selection_internal.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>
#include <utility>

namespace blender::solid {
namespace detail {
struct PreparedAnalyticRegions {
  Model model;
  FaceMaterialWalks material_walks;
  std::map<Id, Id> sources;
  std::vector<ClassifiedFaceRegion> classified;
  std::vector<SharedPlanarRegionPair> shared_pairs;
  std::set<std::pair<Id, Id>> boundary_endpoints;
};
}  // namespace detail

namespace {
enum class Coverage { SuppliedGraph, CompleteOperandPairs };

struct CoplanarRim {
  Id edge;
  std::array<Vec3, 2> ends;
  bool exact_line_endpoints = true;
};

struct SupportPlaneFaceOutline {
  Id face;
  std::vector<CoplanarRim> rims;
  std::vector<Vec3> controls;
  bool has_conics = false;
  bool has_rounded_endpoints = false;
};

struct NativeRimMatch {
  Id first;
  bool reversed;
};

bool rebind_native_rims(Model &joined,
                         std::span<const Id> receiving_faces,
                         Id skipped_face,
                         const std::map<Id, NativeRimMatch> &edge_matches,
                         int expected_uses,
                         double tolerance,
                         size_t &work)
{
  const IdIndex<Edge> edges(joined.edges);
  const IdIndex<Curve> curves(joined.curves);
  const IdIndex<Surface> surfaces(joined.surfaces);
  const std::set<Id> receiving(receiving_faces.begin(), receiving_faces.end());
  std::map<Id, int> replaced;
  for (Face &owner : joined.faces) {
    if (!receiving.contains(owner.id) || owner.id == skipped_face) {
      continue;
    }
    const Surface &support = *surfaces.at(owner.surface);
    const auto update_loop = [&](std::vector<Coedge> &loop) {
      for (Coedge &use : loop) {
        if (!work) {
          return false;
        }
        --work;
        const auto it = edge_matches.find(use.edge);
        if (it == edge_matches.end()) {
          continue;
        }
        if (++replaced[use.edge] > expected_uses) {
          return false;
        }
        const Edge &old = *edges.at(use.edge);
        const Edge &shared = *edges.at(it->second.first);
        const Curve &carrier = *curves.at(shared.curve);
        const bool reverse = it->second.reversed;
        if (shared.vertices[0] != old.vertices[reverse ? 1 : 0] ||
            shared.vertices[1] != old.vertices[reverse ? 0 : 1])
        {
          return false;
        }
        std::optional<Curve> map;
        if (use.parameter_curve && shared.start == (reverse ? old.end : old.start) &&
            shared.end == (reverse ? old.start : old.end) &&
            detail::same_curve_coefficients(carrier, *curves.at(old.curve), work))
        {
          map = *use.parameter_curve;
        }
        else if (support.kind == SurfaceKind::Plane) {
          map = planar_parameter_curve(carrier, shared, support, tolerance);
        }
        else if (carrier.kind == CurveKind::Line && use.parameter_curve &&
                 use.parameter_curve->kind == CurveKind::Line)
        {
          const Curve &original = *use.parameter_curve;
          const Vec3 begin = evaluate(original, reverse ? old.end : old.start);
          const Vec3 end = evaluate(original, reverse ? old.start : old.end);
          RationalBSplineCurve data{1,
                                    {shared.start, shared.start, shared.end, shared.end},
                                    {begin, end},
                                    {1, 1}};
          if (shared.end < shared.start) {
            std::reverse(data.knots.begin(), data.knots.end());
            std::reverse(data.poles.begin(), data.poles.end());
          }
          map = bspline_curve(std::move(data));
        }
        if (!map ||
            check_parameter_curve(carrier, *map, support, shared, tolerance).status !=
                ParameterCurveStatus::Verified)
        {
          return false;
        }
        use.edge = shared.id;
        use.reversed = use.reversed != reverse;
        use.parameter_curve = std::make_shared<const Curve>(std::move(*map));
      }
      return true;
    };
    if (!update_loop(owner.outer) || !std::ranges::all_of(owner.holes, update_loop)) {
      return false;
    }
  }
  return replaced.size() == edge_matches.size() &&
         std::ranges::all_of(replaced, [&](const auto &entry) {
           return entry.second == expected_uses;
         });
}

/** Join opposite-side bodies at two complete planar faces with matching native rims. */
std::optional<NativeFaceAssembly> join_bodies_at_matched_plane_faces(
    const Model &source,
    const std::array<std::vector<Id>, 2> &body_faces,
    const SupportPlaneFaceOutline &first,
    const SupportPlaneFaceOutline &second,
    double tolerance,
    size_t &work)
{
  const Face &a_face = *face(source, first.face), &b_face = *face(source, second.face);
  const bool straight_rims = !first.has_conics && !second.has_conics;
  if (a_face.outer.size() != b_face.outer.size() || a_face.outer.empty() ||
      !a_face.holes.empty() || !b_face.holes.empty() ||
      (straight_rims &&
       (first.rims.size() != second.rims.size() || first.rims.size() < 3 ||
        first.controls.size() != 2 * first.rims.size() ||
        second.controls.size() != 2 * second.rims.size())))
  {
    return {};
  }
  std::map<Id, NativeRimMatch> edge_matches;
  std::vector<IntersectionEvent> events;
  for (const auto &a : a_face.outer) {
    const Edge &a_edge = *edge(source, a.edge);
    const Curve &a_curve = *curve(source, a_edge.curve);
    const std::array a_ends{vertex(source, a_edge.vertices[0])->position,
                            vertex(source, a_edge.vertices[1])->position};
    bool matched = false;
    for (const auto &b : b_face.outer) {
      if (!work) {
        return {};
      }
      --work;
      const Edge &b_edge = *edge(source, b.edge);
      const Curve &b_curve = *curve(source, b_edge.curve);
      if (a_curve.kind != b_curve.kind) {
        continue;
      }
      const std::array b_ends{vertex(source, b_edge.vertices[0])->position,
                              vertex(source, b_edge.vertices[1])->position};
      bool reverse = a_ends == std::array{b_ends[1], b_ends[0]} && a_ends != b_ends;
      if (a_curve.kind == CurveKind::Conic) {
        reverse = a_edge.start == b_edge.end && a_edge.end == b_edge.start;
        if (!detail::same_curve_geometry(a_curve, b_curve) ||
            a_edge.start != (reverse ? b_edge.end : b_edge.start) ||
            a_edge.end != (reverse ? b_edge.start : b_edge.end))
        {
          continue;
        }
      }
      else if (a_curve.kind != CurveKind::Line) {
        continue;
      }
      if (a_ends != (reverse ? std::array{b_ends[1], b_ends[0]} : b_ends)) {
        continue;
      }
      if (matched || a.edge == b.edge ||
          !edge_matches.emplace(b.edge, NativeRimMatch{a.edge, reverse}).second)
      {
        return {};
      }
      matched = true;
      for (int i = 0; i < 2; ++i) {
        const int j = reverse ? 1 - i : i;
        events.push_back({Id(events.size() + 1),
                          a_ends[i],
                          {{a.edge, i == 0 ? a_edge.start : a_edge.end},
                           {b.edge, j == 0 ? b_edge.start : b_edge.end}}});
      }
    }
    if (!matched) {
      return {};
    }
  }
  auto reconciled = reconcile_intersection_events(source, events, tolerance);
  if (!reconciled) {
    return {};
  }
  Model &joined = reconciled->model;
  if (!rebind_native_rims(joined, body_faces[1], second.face, edge_matches, 1, tolerance, work)) {
    return {};
  }
  std::vector<Id> kept;
  for (const auto &operand : body_faces) {
    for (Id id : operand) {
      if (id != first.face && id != second.face) {
        kept.push_back(id);
      }
    }
  }
  return assemble_native_faces(joined, kept, true);
}

std::optional<int> coplanar_line_side(const std::array<int, 2> &projection,
                                      Vec3 p,
                                      Vec3 q,
                                      Vec3 r)
{
  const auto [x, y] = projection;
  return detail::exact::product_sum_sign(
      {{p[x], q[y]}, {q[x], r[y]}, {r[x], p[y]}, {-p[y], q[x]}, {-q[y], r[x]}, {-r[y], p[x]}});
}

/** A stored axial endpoint can round in its world coordinate when t is 1.
 * Reconstruct that exact rounding from the original line, with no distance
 * search. The other two coordinates still identify the same carrier. */
bool represented_axial_line_end(const Curve &line, double t, Vec3 position)
{
  const int dimensions = int(line.u.x != 0) + int(line.u.y != 0) + int(line.u.z != 0);
  return dimensions == 1 && (t == 0 || t == 1) && evaluate(line, t) == position;
}

std::optional<EdgeIntersectionParameter> exact_coplanar_line_attachment(
    const Model &source, const CoplanarRim &segment, Vec3 point, double tolerance)
{
  const Edge &border = *edge(source, segment.edge);
  const auto hit = detail::exact_line_point_parameter(
      *curve(source, border.curve), border, point, tolerance);
  if (hit) {
    return EdgeIntersectionParameter{border.id, hit->parameter, hit->rounded};
  }
  const Curve &line = *curve(source, border.curve);
  for (int i : {0, 1}) {
    const double parameter = i ? border.end : border.start;
    if (segment.ends[i] == point &&
        (detail::matches_rounded_line_endpoint(line, point, parameter, tolerance) ||
         represented_axial_line_end(line, parameter, point)))
    {
      return EdgeIntersectionParameter{border.id, parameter};
    }
  }
  return {};
}

std::optional<Model> prepare_overlapping_rims(
    const Model &source,
    const std::array<std::vector<SupportPlaneFaceOutline>, 2> &caps,
    std::optional<std::array<int, 2>> projection,
    std::span<const Id> receiving_faces,
    double tolerance,
    size_t &work)
{
  std::vector<IntersectionEvent> events;
  std::vector<std::array<Id, 2>> overlapping;
  for (const auto &first : caps[0]) {
    for (const auto &second : caps[1]) {
      for (const CoplanarRim &a : first.rims) {
        for (const CoplanarRim &b : second.rims) {
          if (!work) {
            return {};
          }
          --work;
          if (a.edge == b.edge) {
            continue;
          }
          const Edge &first_edge = *edge(source, a.edge), &second_edge = *edge(source, b.edge);
          const Curve &carrier = *curve(source, first_edge.curve);
          // Two saved trims of the same curve already have one parameterization.
          // Comparing their independently rounded endpoints can hide that overlap.
          if (detail::same_curve_coefficients(carrier, *curve(source, second_edge.curve), work)) {
            const auto [alow, ahigh] = std::minmax(first_edge.start, first_edge.end);
            const auto [blow, bhigh] = std::minmax(second_edge.start, second_edge.end);
            const double low = std::max(alow, blow), high = std::min(ahigh, bhigh);
            if (low < high) {
              const Vec3 begin = evaluate(carrier, low), end = evaluate(carrier, high);
              if (length(end - begin) > tolerance) {
                events.push_back({Id(events.size() + 1), begin, {{a.edge, low}, {b.edge, low}}});
                events.push_back({Id(events.size() + 1), end, {{a.edge, high}, {b.edge, high}}});
                overlapping.push_back({a.edge, b.edge});
                continue;
              }
            }
          }
          if (!projection || !a.exact_line_endpoints || !b.exact_line_endpoints ||
              coplanar_line_side(*projection, a.ends[0], a.ends[1], b.ends[0]) != 0 ||
              coplanar_line_side(*projection, a.ends[0], a.ends[1], b.ends[1]) != 0)
          {
            continue;
          }
          const auto [x, y] = *projection;
          const int axis = a.ends[0][x] != a.ends[1][x] ? x : y;
          const auto before = [&](Vec3 p, Vec3 q) { return p[axis] < q[axis]; };
          const auto [a_low, a_high] = std::minmax(a.ends[0], a.ends[1], before);
          const auto [b_low, b_high] = std::minmax(b.ends[0], b.ends[1], before);
          const Vec3 low = std::max(a_low, b_low, before);
          const Vec3 high = std::min(a_high, b_high, before);
          if (!before(low, high)) {
            continue;
          }
          for (const Vec3 point : {low, high}) {
            const auto x = exact_coplanar_line_attachment(source, a, point, tolerance);
            const auto y = exact_coplanar_line_attachment(source, b, point, tolerance);
            if (!x || !y) {
              return {};
            }
            events.push_back({Id(events.size() + 1), point, {*x, *y}});
          }
          overlapping.push_back({a.edge, b.edge});
        }
      }
    }
  }
  if (overlapping.empty()) {
    return {};
  }
  auto graph = reconcile_intersection_events(source, events, tolerance);
  if (!graph) {
    return {};
  }
  std::map<Id, std::span<const Id>> partitions;
  for (const EdgePartition &partition : graph->partitions) {
    partitions.emplace(partition.source, partition.edges);
  }
  const auto fragments = [&](const Id &original) -> std::span<const Id> {
    const auto it = partitions.find(original);
    return it == partitions.end() ? std::span(&original, 1) : it->second;
  };
  const IdIndex<Edge> edges(graph->model.edges);
  std::map<Id, NativeRimMatch> matches;
  std::set<Id> matched_first;
  for (const auto &[a, b] : overlapping) {
    bool matched = false;
    for (const Id first : fragments(a)) {
      for (const Id second : fragments(b)) {
        if (!work) {
          return {};
        }
        --work;
        const auto &x = *edges.at(first), &y = *edges.at(second);
        const bool reversed = x.vertices[0] == y.vertices[1] && x.vertices[1] == y.vertices[0];
        if (x.vertices != y.vertices && !reversed) {
          continue;
        }
        if (!matches.emplace(second, NativeRimMatch{first, reversed}).second ||
            !matched_first.insert(first).second)
        {
          return {};
        }
        matched = true;
      }
    }
    if (!matched) {
      return {};
    }
  }
  if (!rebind_native_rims(graph->model, receiving_faces, 0, matches, 2, tolerance, work)) {
    return {};
  }
  return std::move(graph->model);
}

std::optional<std::array<int, 2>> planar_projection(const Surface &plane)
{
  for (int axis = 0; axis < 3; ++axis) {
    const int x = (axis + 1) % 3, y = (axis + 2) % 3;
    const auto determinant = detail::exact::product_sum_sign(
        {{plane.u[x], plane.v[y]}, {-plane.u[y], plane.v[x]}});
    if (determinant && *determinant != 0) {
      return std::array{x, y};
    }
  }
  return {};
}

std::optional<std::array<int, 2>> common_planar_projection(const Surface &plane,
                                                           const Surface &other)
{
  using detail::exact::line_plane_sign;
  if (plane.kind != SurfaceKind::Plane || other.kind != SurfaceKind::Plane ||
      line_plane_sign(plane, {0, CurveKind::Line, other.origin, other.u}, 0) != 0 ||
      line_plane_sign(plane, {0, CurveKind::Line, other.origin, other.u}, 1) != 0 ||
      line_plane_sign(plane, {0, CurveKind::Line, other.origin, other.v}, 1) != 0)
  {
    return {};
  }
  return planar_projection(plane);
}

bool has_affine_curve_parameterization(const Curve &curve)
{
  return curve.kind == CurveKind::Line ||
         (curve.kind == CurveKind::BSpline && curve.spline && curve.spline->degree == 1 &&
          curve.spline->poles.size() == 2 && curve.spline->weights.size() == 2 &&
          curve.spline->weights[0] == curve.spline->weights[1] && curve.spline->weights[0] > 0);
}

/** A complete positive, equally weighted linear spline span is exactly the
 * segment between its stored poles. Use a local [0, 1] line parameter so
 * that original knots do not get in the way of exact overlap subdivision. */
std::optional<Model> normalize_affine_planar_rims(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    double tolerance,
    size_t &work)
{
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Vertex> vertices(source.vertices);
  std::map<Id, Curve> lines;
  for (const auto operand : operands) {
    for (const auto &region : operand) {
      const Face &boundary = *face(source, region.face);
      const Surface &plane = *surface(source, boundary.surface);
      if (plane.kind != SurfaceKind::Plane) {
        continue;
      }
      const auto collect = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          if (!work) {
            return false;
          }
          --work;
          const Edge &edge = *edges.at(use.edge);
          const Curve &old = *curves.at(edge.curve);
          if (old.kind != CurveKind::BSpline || !has_affine_curve_parameterization(old) || lines.contains(edge.id)) {
            continue;
          }
          const auto &spline = *old.spline;
          const auto [low, high] = std::minmax(edge.start, edge.end);
          const Vec3 begin = vertices.at(edge.vertices[0])->position;
          const Vec3 end = vertices.at(edge.vertices[1])->position;
          const bool reversed = edge.start > edge.end;
          if (begin == end) {
            continue;
          }
          if (std::ranges::equal(spline.knots, std::array{low, low, high, high})) {
            if (begin != spline.poles[reversed ? 1 : 0] || end != spline.poles[reversed ? 0 : 1]) {
              continue;
            }
          }
          else {
            // A saved split can keep the original [0, 1] spline and its
            // rounded trim parameter. Prove the stored vertex on that same
            // exact affine line before reparameterizing the shorter edge.
            if (!std::ranges::equal(spline.knots, std::array{0., 0., 1., 1.})) {
              continue;
            }
            const Curve original{0, CurveKind::Line, spline.poles[0], spline.poles[1] - spline.poles[0]};
            bool exact_line = true;
            for (int axis = 0; axis < 3; ++axis) {
              exact_line &= detail::exact::product_sum_sign(
                  {{original.origin[axis]}, {original.u[axis]}, {-spline.poles[1][axis]}}) == 0;
            }
            if (!exact_line) {
              continue;
            }
            const Edge full{0, 0, {}, 0, 1};
            const auto first = detail::exact_line_point_parameter(original, full, begin, tolerance);
            const auto last = detail::exact_line_point_parameter(original, full, end, tolerance);
            if (!first || !last || first->parameter != edge.start || last->parameter != edge.end) {
              continue;
            }
          }
          const Curve line{0, CurveKind::Line, begin, end - begin};
          bool exact = true;
          for (int axis = 0; axis < 3; ++axis) {
            exact &= detail::exact::product_sum_sign(
                         {{line.origin[axis]}, {line.u[axis]}, {-end[axis]}}) == 0;
          }
          if (exact && detail::exact::line_plane_sign(plane, line, 0) == 0 &&
              detail::exact::line_plane_sign(plane, line, 1) == 0)
          {
            lines.emplace(edge.id, line);
          }
        }
        return true;
      };
      if (!collect(boundary.outer) || !std::ranges::all_of(boundary.holes, collect)) {
        return {};
      }
    }
  }
  if (lines.empty()) {
    return {};
  }

  Model normalized = source;
  normalized.affine_source.reset();
  for (Face &boundary : normalized.faces) {
    const auto replace = [&](std::vector<Coedge> &loop) {
      for (auto &use : loop) {
        if (!work) {
          return false;
        }
        --work;
        if (!lines.contains(use.edge) || !use.parameter_curve) {
          continue;
        }
        const Edge &edge = *edges.at(use.edge);
        if (!has_affine_curve_parameterization(*use.parameter_curve)) {
          return false;
        }
        const Vec3 start = evaluate(*use.parameter_curve, edge.start);
        const Vec3 end = evaluate(*use.parameter_curve, edge.end);
        use.parameter_curve = std::make_shared<const Curve>(
            Curve{0, CurveKind::Line, start, end - start});
      }
      return true;
    };
    if (!replace(boundary.outer) || !std::ranges::all_of(boundary.holes, replace)) {
      return {};
    }
  }
  for (Edge &edge : normalized.edges) {
    if (const auto at = lines.find(edge.id); at != lines.end()) {
      if (normalized.next_id == std::numeric_limits<Id>::max()) {
        return {};
      }
      Curve line = at->second;
      line.id = normalized.next_id++;
      edge.curve = line.id;
      edge.start = 0;
      edge.end = 1;
      normalized.curves.push_back(line);
    }
  }
  if (!validate_source(normalized)) {
    return {};
  }
  return normalized;
}

/** Rebind longitudinal borders to the swept face's coordinates at the
 * shared vertices. Preserve the endpoint of a neighboring trim that keeps its
 * map. Its stored chart coordinate can differ from the rounded inverse of the
 * shared spatial vertex. */
bool rebind_linear_sweep_rim_maps(Model &model, double tolerance, size_t &work)
{
  const IdIndex<Edge> edges(model.edges);
  const IdIndex<Curve> curves(model.curves);
  const IdIndex<Surface> supports(model.surfaces);
  const IdIndex<Vertex> vertices(model.vertices);
  for (Face &face : model.faces) {
    const Surface &surface = *supports.at(face.surface);
    const auto sweep = detail::axis_aligned_spline_ruling(surface);
    if (!sweep) {
      continue;
    }
    const auto &patch = *surface.spline;
    const auto coordinate = [&](Vec3 point) -> std::optional<Vec3> {
      const int axis = *sweep;
      const int j = (axis + 1) % 3, k = (axis + 2) % 3;
      for (int side = 0; side < 2; ++side) {
        const size_t index = side ? patch.u_count - 1 : 0;
        const Vec3 pole = patch.poles[index];
        if (point[j] != pole[j] || point[k] != pole[k]) {
          continue;
        }
        const double end = patch.poles[patch.u_count + index][axis];
        const auto span = detail::exact::product_sum({{end}, {-pole[axis]}});
        const auto offset = detail::exact::product_sum({{point[axis]}, {-pole[axis]}});
        const auto v = offset && span ? detail::exact::rounded_ratio(*offset, *span) : std::nullopt;
        if (v && 0 <= *v && *v <= 1) {
          return Vec3{side ? patch.u_knots.back() : patch.u_knots.front(), *v, 0};
        }
      }
      return {};
    };
    const auto convert = [&](std::vector<Coedge> &loop) {
      std::vector<std::optional<std::array<Vec3, 2>>> replacements(loop.size());
      for (size_t i = 0; i < loop.size(); ++i) {
        if (!work) {
          return false;
        }
        --work;
        const Coedge &use = loop[i];
        const Edge &edge = *edges.at(use.edge);
        const Curve &curve = *curves.at(edge.curve);
        if (curve.kind != CurveKind::Line || !use.parameter_curve ||
            !has_affine_curve_parameterization(*use.parameter_curve))
        {
          continue;
        }
        const auto start = coordinate(vertices.at(edge.vertices[0])->position);
        const auto end = coordinate(vertices.at(edge.vertices[1])->position);
        if (!start || !end || start->x != end->x || start->y == end->y) {
          continue;
        }
        replacements[i] = std::array{*start, *end};
      }
      for (size_t i = 0; i < loop.size(); ++i) {
        if (!replacements[i]) {
          continue;
        }
        Coedge &use = loop[i];
        const Edge &edge = *edges.at(use.edge);
        const Curve &curve = *curves.at(edge.curve);
        auto ends = *replacements[i];
        const auto retain_join = [&](int endpoint, size_t neighbor, bool neighbor_end) {
          if (replacements[neighbor]) {
            return;
          }
          const Coedge &adjacent = loop[neighbor];
          const Edge &adjacent_edge = *edges.at(adjacent.edge);
          const bool at_end = neighbor_end != adjacent.reversed;
          if (!adjacent.parameter_curve || adjacent_edge.vertices[at_end] != edge.vertices[endpoint]) {
            return;
          }
          const Vec3 uv = evaluate(*adjacent.parameter_curve,
                                   at_end ? adjacent_edge.end : adjacent_edge.start);
          if (uv.x == ends[endpoint].x && 0 <= uv.y && uv.y <= 1 && uv.z == 0) {
            ends[endpoint] = uv;
          }
        };
        retain_join(use.reversed ? 1 : 0, (i + loop.size() - 1) % loop.size(), true);
        retain_join(use.reversed ? 0 : 1, (i + 1) % loop.size(), false);
        const bool reverse = edge.end < edge.start;
        const auto [low, high] = std::minmax(edge.start, edge.end);
        auto map = bspline_curve(
            {1, {low, low, high, high}, {ends[reverse ? 1 : 0], ends[reverse ? 0 : 1]}, {1, 1}});
        if (!map || !work) {
          return false;
        }
        const auto proof = check_parameter_curve(
            curve, *map, surface, edge, tolerance, nullptr, nullptr, std::min(work, size_t(8192)));
        work -= std::min(work, proof.visited);
        if (proof.status != ParameterCurveStatus::Verified) {
          return false;
        }
        use.parameter_curve = std::make_shared<const Curve>(std::move(*map));
      }
      return true;
    };
    if (!convert(face.outer) || !std::ranges::all_of(face.holes, convert)) {
      return false;
    }
  }
  return true;
}

/** Saved pieces can have separate native IDs for a whole common rim. Only
 * rebind unique matches with equal curve coefficients and trims. */
std::optional<Model> rebind_identical_rims(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    double tolerance,
    size_t &work,
    bool require_matched_spline_outline = false)
{
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Vertex> vertices(source.vertices);
  using Endpoints = std::array<std::array<double, 3>, 2>;
  const auto endpoints = [&](const Edge &e) {
    Endpoints result;
    for (int i = 0; i < 2; ++i) {
      const Vec3 p = vertices.at(e.vertices[i])->position;
      result[i] = {p.x, p.y, p.z};
    }
    return result;
  };
  std::array<std::map<Endpoints, std::set<Id>>, 2> candidates;
  std::vector<Id> receiving;
  for (const int side : {0, 1}) {
    for (const AnalyticFaceRegion &region : operands[side]) {
      const Face &f = *face(source, region.face);
      if (side == 1) {
        receiving.push_back(f.id);
      }
      const auto collect = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          if (!work) {
            return false;
          }
          --work;
          const Edge &e = *edges.at(use.edge);
          auto key = endpoints(e);
          if (key[0] != key[1]) {
            std::sort(key.begin(), key.end());
            candidates[side][key].insert(e.id);
          }
        }
        return true;
      };
      if (!collect(f.outer) || !std::ranges::all_of(f.holes, collect)) {
        return {};
      }
    }
  }
  std::map<Id, NativeRimMatch> matches;
  std::vector<IntersectionEvent> events;
  for (const auto &[key, ids] : candidates[0]) {
    if (!work) {
      return {};
    }
    --work;
    const auto other = candidates[1].find(key);
    if (ids.size() != 1 || other == candidates[1].end() || other->second.size() != 1) {
      continue;
    }
    const Edge &a = *edges.at(*ids.begin()), &b = *edges.at(*other->second.begin());
    const bool reversed = endpoints(a)[0] != endpoints(b)[0];
    if (a.id == b.id || a.start != (reversed ? b.end : b.start) ||
        a.end != (reversed ? b.start : b.end) ||
        !detail::same_curve_coefficients(*curves.at(a.curve), *curves.at(b.curve), work))
    {
      continue;
    }
    matches.emplace(b.id, NativeRimMatch{a.id, reversed});
    for (int i = 0; i < 2; ++i) {
      const int j = reversed ? 1 - i : i;
      events.push_back({Id(events.size() + 1), vertices.at(a.vertices[i])->position,
                        {{a.id, i == 0 ? a.start : a.end}, {b.id, j == 0 ? b.start : b.end}}});
    }
  }
  if (matches.empty()) {
    return {};
  }
  if (require_matched_spline_outline &&
      !std::ranges::any_of(operands[1], [&](const AnalyticFaceRegion &region) {
        const Face &f = *face(source, region.face);
        return surface(source, f.surface)->kind == SurfaceKind::BSpline && !f.outer.empty() &&
               std::ranges::all_of(f.outer, [&](const Coedge &use) {
                 return matches.contains(use.edge);
               });
      }))
  {
    return {};
  }
  auto joined = reconcile_intersection_events(source, events, tolerance);
  if (!joined || !rebind_native_rims(joined->model, receiving, 0, matches, 2, tolerance, work) ||
      !validate_source(joined->model))
  {
    return {};
  }
  return std::move(joined->model);
}

std::optional<Model> align_source_rims(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    double tolerance,
    size_t work,
    bool normalize_affine)
{
  std::vector<Id> receiving;
  for (const AnalyticFaceRegion &region : operands[1]) {
    receiving.push_back(region.face);
  }
  auto aligned = normalize_affine ? normalize_affine_planar_rims(source, operands, tolerance, work) :
                                    std::nullopt;
  bool shared_rims = false;
  for (const AnalyticFaceRegion &left : operands[0]) {
    for (const AnalyticFaceRegion &right : operands[1]) {
      if (!work) {
        return {};
      }
      --work;
      const Model &working = aligned ? *aligned : source;
      const std::array faces{face(working, left.face), face(working, right.face)};
      const std::array supports{surface(working, faces[0]->surface),
                                surface(working, faces[1]->surface)};
      const bool same_chart = detail::same_spline_chart_coefficients(*supports[0], *supports[1], work);
      if (!same_chart &&
          (supports[0]->kind != SurfaceKind::Plane || supports[1]->kind != SurfaceKind::Plane))
      {
        continue;
      }
      const auto projection = same_chart ? std::nullopt : planar_projection(*supports[0]);
      if (!same_chart && !projection) {
        continue;
      }
      const bool same_plane = !same_chart &&
                              common_planar_projection(*supports[0], *supports[1]).has_value();
      std::array<std::vector<SupportPlaneFaceOutline>, 2> outlines;
      for (int side = 0; side < 2; ++side) {
        SupportPlaneFaceOutline outline{faces[side]->id, {}, {}};
        const auto collect = [&](const std::vector<Coedge> &loop) {
          for (const Coedge &use : loop) {
            if (!work) {
              return false;
            }
            --work;
            const Edge &edge = *solid::edge(working, use.edge);
            const Curve &line = *curve(working, edge.curve);
            if (!same_chart && line.kind != CurveKind::Line &&
                !(same_plane && line.kind == CurveKind::BSpline))
            {
              continue;
            }
            const std::array ends{vertex(working, edge.vertices[0])->position,
                                  vertex(working, edge.vertices[1])->position};
            if (same_chart) {
              if (length(evaluate(line, edge.start) - ends[0]) <= tolerance / 16 &&
                  length(evaluate(line, edge.end) - ends[1]) <= tolerance / 16)
              {
                outline.rims.push_back({edge.id, ends, false});
              }
              continue;
            }
            bool exact = line.kind == CurveKind::Line;
            for (int end = 0; exact && end < 2; ++end) {
              const double t = end == 0 ? edge.start : edge.end;
              exact &= detail::exact::line_plane_sign(*supports[side], line, t) == 0;
              if (side == 1) {
                exact &= detail::exact::line_plane_sign(*supports[0], line, t) == 0;
              }
              exact &= detail::exact_curve_point(line, t, ends[end], [] {}) ||
                       detail::matches_rounded_line_endpoint(line, ends[end], t, tolerance) ||
                       represented_axial_line_end(line, t, ends[end]);
            }
            if (exact) {
              outline.rims.push_back({edge.id, ends});
              continue;
            }
            if (same_plane) {
              if (line.spline) {
                const size_t cost = line.spline->knots.size() + line.spline->poles.size();
                if (cost > work) {
                  return false;
                }
                work -= cost;
              }
              if (length(evaluate(line, edge.start) - ends[0]) <= tolerance / 16 &&
                  length(evaluate(line, edge.end) - ends[1]) <= tolerance / 16 &&
                  planar_parameter_curve(line, edge, *supports[0], tolerance))
              {
                outline.rims.push_back({edge.id, ends, false});
              }
            }
          }
          return true;
        };
        if (!collect(faces[side]->outer) || !std::ranges::all_of(faces[side]->holes, collect)) {
          return {};
        }
        outlines[side].push_back(std::move(outline));
      }
      if (auto candidate = prepare_overlapping_rims(
              working, outlines, projection, receiving, tolerance, work))
      {
        shared_rims |= !same_chart;
        aligned = std::move(candidate);
      }
    }
  }
  if (normalize_affine) {
    if (auto joined = rebind_identical_rims(aligned ? *aligned : source, operands, tolerance, work)) {
      aligned = std::move(joined);
    }
    if (shared_rims && !rebind_linear_sweep_rim_maps(*aligned, tolerance, work)) {
      return {};
    }
  }
  return aligned;
}

struct ProjectedSplineOperands {
  Model model;
  std::array<std::vector<AnalyticFaceRegion>, 2> operands;
  std::vector<Id> faces;
  std::map<Id, Id> source_supports;
  size_t visits;
  bool has_nonlinear_trim = false;
};

bool has_polynomial_bilinear_chart(const RationalBSplineSurface &spline)
{
  const auto clamped = [](const std::vector<double> &knots) {
    return knots.size() == 4 && knots[0] == knots[1] && knots[2] == knots[3];
  };
  return spline.u_degree == 1 && spline.v_degree == 1 && spline.u_count == 2 &&
         spline.v_count == 2 && clamped(spline.u_knots) && clamped(spline.v_knots) &&
         std::ranges::all_of(spline.weights, [&](double w) { return w == spline.weights.front(); });
}

/** Prepare exact planar support charts for physically flat splines. A
 * transactional solve uses only the charts with an available native inverse. */
std::optional<ProjectedSplineOperands> project_planar_spline_operands(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    const PlanarQuadricBatchOptions &options,
    bool require_bilinear)
{
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Surface> surfaces(source.surfaces);
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const size_t projection_budget = std::min(size_t(262144),
                                            options.discovery.max_junction_visits / 4);
  size_t work = projection_budget;
  std::optional<Model> candidate;
  std::array<std::vector<AnalyticFaceRegion>, 2> projected;
  for (int side = 0; side < 2; ++side) {
    projected[side].assign(operands[side].begin(), operands[side].end());
  }
  std::vector<Id> projected_faces;
  std::map<Id, Id> source_supports;
  bool has_nonlinear_trim = false;
  for (auto &operand : projected) {
    for (auto &region : operand) {
      const Face &original = *faces.at(region.face);
      const Surface &support = *surfaces.at(original.surface);
      if (!region.domain || support.kind != SurfaceKind::BSpline || !support.spline) {
        continue;
      }
      const auto &spline = *support.spline;
      const auto &poles = spline.poles;
      if (poles.size() > work || spline.u_count < 2 || spline.v_count < 2 ||
          (require_bilinear && !has_polynomial_bilinear_chart(spline)))
      {
        continue;
      }
      SurfaceDomain chart = *region.domain;
      if (require_bilinear) {
        // Certify the chart all the way to the corner used to orient its plane.
        chart = {{spline.u_knots.front(), spline.v_knots.front()},
                 {spline.u_knots.back(), spline.v_knots.back()}};
      }
      Surface plane{0, SurfaceKind::Plane, poles.front(),
                    poles[1] - poles.front(), poles[spline.u_count] - poles.front()};
      work -= poles.size();
      const auto incident = [&](Vec3 p) {
        return detail::exact::line_plane_sign(plane, {0, CurveKind::Line, p}, 0) == 0;
      };
      if (!planar_projection(plane) || !std::ranges::all_of(poles, incident) ||
          !prove_regular_spline_projection(spline, chart, work))
      {
        continue;
      }
      Face remapped = original;
      bool nonlinear_trim = false;
      const auto project_loop = [&](std::vector<Coedge> &loop) {
        for (Coedge &use : loop) {
          if (!work) {
            return false;
          }
          --work;
          const Edge &trim = *edges.at(use.edge);
          const Curve &carrier = *curves.at(trim.curve);
          double scale = std::max({1., length(plane.origin), length(carrier.origin),
                                   length(carrier.u)});
          if (carrier.kind == CurveKind::BSpline && carrier.spline) {
            if (carrier.spline->poles.size() > work) {
              return false;
            }
            work -= carrier.spline->poles.size();
            nonlinear_trim |= !has_affine_curve_parameterization(carrier);
            for (const Vec3 p : carrier.spline->poles) {
              scale = std::max(scale, length(p));
            }
          }
          else if (carrier.kind != CurveKind::Line) {
            return false;
          }
          // A fitted spatial rim can round off the exact plane. Certify its
          // whole projection within the same roundoff allowance as clipping.
          const double roundoff = 128 * std::numeric_limits<double>::epsilon() * scale;
          if (!std::isfinite(roundoff)) {
            return false;
          }
          auto map = planar_parameter_curve(
              carrier, trim, plane, std::min(roundoff, options.discovery.tolerance.distance));
          if (!map) {
            return false;
          }
          use.parameter_curve = std::make_shared<const Curve>(std::move(*map));
        }
        return true;
      };
      if (!project_loop(remapped.outer) || !std::ranges::all_of(remapped.holes, project_loop)) {
        continue;
      }
      if (!candidate) {
        candidate = source;
        candidate->affine_source.reset();
      }
      if (candidate->next_id == std::numeric_limits<Id>::max()) {
        return {};
      }
      plane.id = candidate->next_id++;
      source_supports.emplace(plane.id, support.id);
      remapped.surface = plane.id;
      candidate->faces[&original - source.faces.data()] = std::move(remapped);
      candidate->surfaces.push_back(std::move(plane));
      region.domain.reset();
      projected_faces.push_back(region.face);
      has_nonlinear_trim |= nonlinear_trim;
    }
  }
  if (!candidate || !work) {
    return {};
  }
  std::ranges::sort(projected_faces);
  return ProjectedSplineOperands{std::move(*candidate), std::move(projected),
                                 std::move(projected_faces), std::move(source_supports),
                                 projection_budget - work, has_nonlinear_trim};
}

/** A complete discovery can report the original rims as intersections.
 * These records require no reconstruction of the existing face loops. */
bool graph_only_reports_native_rims(const IntersectionGraphResult &proof, const Model &source)
{
  if (!proof.aliases.empty() || !proof.partitions.empty() ||
      proof.model.vertices.size() != source.vertices.size() ||
      proof.model.edges.size() != source.edges.size())
  {
    return false;
  }
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Edge> edges(source.edges);
  return std::ranges::all_of(proof.cuts, [&](const IntersectionCut &cut) {
    return edges.contains(cut.edge) &&
           std::ranges::all_of(cut.uses, [&](const IntersectionFaceArc &use) {
             if (!use.source_boundary || use.use.edge != cut.edge || !faces.contains(use.face)) {
               return false;
             }
             const Face &face = *faces.at(use.face);
             const auto contains = [&](const std::vector<Coedge> &loop) {
               return std::ranges::any_of(loop,
                                          [&](const Coedge &arc) { return arc.edge == cut.edge; });
             };
             return contains(face.outer) || std::ranges::any_of(face.holes, contains);
           });
  });
}

/** Try the planar discovery rules without replacing the authored charts.
 * Only accept contacts already represented by native topology. */
bool prove_contact_with_planar_spline_charts(
    const Model &source,
    const std::array<std::vector<AnalyticFaceRegion>, 2> &operands,
    PlanarQuadricBatchOptions policy)
{
  /* A saved split can retain a planar support with a fitted spatial trim.
   * Apply the same bounded projection proof as for temporary planar charts.
   * Never publish the projected model or accept a new vertex, split or cut. */
  const auto prove = [&](const Model &working, const auto &regions) {
    std::vector<Id> planar;
    const IdIndex<Face> faces(working.faces);
    const IdIndex<Surface> supports(working.surfaces);
    for (const auto &side : regions) {
      for (const auto &region : side) {
        if (supports.at(faces.at(region.face)->surface)->kind == SurfaceKind::Plane) {
          planar.push_back(region.face);
        }
      }
    }
    if (planar.empty()) {
      return false;
    }
    std::ranges::sort(planar);
    auto contact = policy;
    contact.planar_contact_projections = planar;
    const auto proof = build_analytic_operand_graph(working, regions[0], regions[1], contact);
    return proof && graph_only_reports_native_rims(*proof, source);
  };
  if (prove(source, operands)) {
    return true;
  }
  const auto projected = project_planar_spline_operands(
      source, {operands[0], operands[1]}, policy, false);
  if (!projected) {
    return false;
  }
  policy.discovery.max_junction_visits -= projected->visits;
  return prove(projected->model, projected->operands);
}

struct TrimBezierSpan {
  double end;
  std::array<Vec3, detail::max_exact_spline_degree + 1> poles;
  std::array<double, detail::max_exact_spline_degree + 1> weights;
};

std::optional<std::vector<TrimBezierSpan>> trim_bezier_spans(const RationalBSplineCurve &curve,
                                                           double start,
                                                           double end,
                                                           size_t &work)
{
  using namespace detail::exact;
  if (curve.degree < 2 || curve.degree > detail::max_exact_spline_degree) {
    return {};
  }
  const auto &knots = curve.knots;
  size_t span = std::upper_bound(knots.begin(), knots.end(), start) - knots.begin() - 1;
  const auto visit = [&]() {
    if (!work) {
      throw std::runtime_error("Planar spline trim extraction exhausted its work");
    }
    --work;
  };
  std::vector<TrimBezierSpan> spans;
  while (start < end) {
    visit();
    if (spans.size() == 512 || span >= curve.poles.size()) {
      return {};
    }
    TrimBezierSpan piece{std::min(end, knots[span + 1]), {}, {}};
    if (piece.end <= start) {
      ++span;
      continue;
    }
    for (int index = 0; index <= curve.degree; ++index) {
      std::array<double, detail::max_exact_spline_degree> parameters;
      std::fill_n(parameters.begin(), curve.degree - index, start);
      std::fill_n(parameters.begin() + curve.degree - index, index, piece.end);
      Expansion common;
      const auto h = detail::exact_spline_blossom(
          curve, span, std::span(parameters).first(curve.degree), visit, &common);
      const auto weight = rounded_ratio(h[3], common);
      if (!weight || *weight <= 0) {
        return {};
      }
      for (int axis = 0; axis < 3; ++axis) {
        const auto coordinate = rounded_ratio(h[axis], h[3]);
        if (!coordinate) {
          return {};
        }
        piece.poles[index][axis] = *coordinate;
      }
      piece.weights[index] = *weight;
    }
    start = piece.end;
    spans.push_back(piece);
    ++span;
  }
  return spans;
}

/** Inverse coordinates have the forms U/W and N/D. Multiply in Bernstein
 * form to give both coordinates one positive denominator W*D. */
std::optional<Curve> inverse_curved_planar_trim(std::span<const TrimBezierSpan> spans,
                                                int degree,
                                                double first,
                                                double last,
                                                int axis,
                                                const auto &inverse_coordinates,
                                                size_t &work)
{
  const auto binomial = [](int n, int k) {
    long double value = 1;
    for (int i = 1; i <= k; ++i) {
      value = value * (n - i + 1) / i;
    }
    return value;
  };
  RationalBSplineCurve inverse;
  inverse.degree = 2 * degree;
  inverse.knots.assign(inverse.degree + 1, first);
  for (const TrimBezierSpan &span : spans) {
    const size_t cost = size_t(degree + 1) * (degree + 2);
    if (work < cost) {
      return {};
    }
    work -= cost;
    std::array<std::array<double, 3>, detail::max_exact_spline_degree + 1> values;
    for (int i = 0; i <= degree; ++i) {
      values[i] = inverse_coordinates(span.poles[i]);
    }
    for (int i = 0; i <= inverse.degree; ++i) {
      std::array<long double, 3> sum{};
      for (int k = std::max(0, i - degree); k <= std::min(i, degree); ++k) {
        const int j = i - k;
        const long double factor = binomial(degree, k) * binomial(degree, j) *
                                   span.weights[k] * span.weights[j];
        sum[0] += factor * values[k][0] * values[j][2];
        sum[1] += factor * values[j][1];
        sum[2] += factor * values[j][2];
      }
      if (!(sum[2] > 0)) {
        return {};
      }
      Vec3 pole{};
      pole[axis] = double(sum[0] / sum[2]);
      pole[1 - axis] = double(sum[1] / sum[2]);
      const double weight = double(sum[2] / binomial(inverse.degree, i));
      if (i == 0 && !inverse.poles.empty()) {
        if (pole != inverse.poles.back() || weight != inverse.weights.back()) {
          return {};
        }
      }
      else {
        inverse.poles.push_back(pole);
        inverse.weights.push_back(weight);
      }
    }
    inverse.knots.insert(inverse.knots.end(), inverse.degree + int(span.end == last), span.end);
  }
  return bspline_curve(std::move(inverse));
}

/** Propose the inverse of a trim in the original planar bilinear chart
 * and verify its entire lift against the unchanged spatial edge. */
std::optional<Curve> inverse_planar_bilinear_trim(const Surface &support,
                                                  const Curve &curve,
                                                  const Edge &edge,
                                                  double tolerance,
                                                  size_t &work)
{
  const auto &spline = *support.spline;
  const auto &poles = spline.poles;
  const auto domain = spline_domain(spline);
  if (!domain) {
    return {};
  }

  const auto [first, last] = std::minmax(edge.start, edge.end);
  const bool straight = has_affine_curve_parameterization(curve);
  std::optional<std::vector<TrimBezierSpan>> spans;
  if (!straight) {
    if (curve.kind != CurveKind::BSpline || !curve.spline) {
      return {};
    }
    spans = trim_bezier_spans(*curve.spline, first, last, work);
    if (!spans) {
      return {};
    }
  }

  for (int axis = 0; axis < 2; ++axis) {
    if (!work) {
      return {};
    }
    --work;
    const int across = 1 - axis;
    const int stride = axis == 0 ? 1 : 2;
    const int other = 3 - stride;
    const Vec3 along = poles[stride] - poles[0], transverse = poles[other] - poles[0];
    const Vec3 normal = cross(along, transverse);
    const double norm = dot(normal, normal);
    if (!(norm > 0) || !std::isfinite(norm)) {
      continue;
    }
    const auto inverse_coordinates = [&](Vec3 point) {
      const double fraction = dot(cross(point - poles[0], transverse), normal) / norm;
      const Vec3 low = poles[0] + along * fraction;
      const Vec3 high = poles[other] + (poles[3] - poles[other]) * fraction;
      const double denominator = dot(high - low, transverse);
      const double numerator = dot(point - low, transverse) *
                                   ((*domain)[across].max - (*domain)[across].min) +
                               (*domain)[across].min * denominator;
      return std::array{std::lerp((*domain)[axis].min, (*domain)[axis].max, fraction),
                        numerator,
                        denominator};
    };

    std::optional<Curve> map;
    if (straight) {
      const auto [u0, n0, d0] = inverse_coordinates(evaluate(curve, first));
      const auto [u1, n1, d1] = inverse_coordinates(evaluate(curve, last));
      if (!(d0 > 0 && d1 > 0)) {
        continue;
      }
      const double weight = std::midpoint(d0, d1);
      Vec3 begin{}, middle{}, end{};
      begin[axis] = u0;
      begin[across] = n0 / d0;
      middle[axis] = std::lerp(u0, u1, d0 / (2 * weight));
      middle[across] = std::midpoint(n0, n1) / weight;
      end[axis] = u1;
      end[across] = n1 / d1;
      map = bspline_curve({2, {first, first, first, last, last, last},
                           {begin, middle, end}, {d0, weight, d1}});
    }
    else {
      map = inverse_curved_planar_trim(
          *spans, curve.spline->degree, first, last, axis, inverse_coordinates, work);
    }
    if (!map) {
      continue;
    }
    const auto check = check_parameter_curve(curve, *map, support, edge, tolerance, nullptr,
                                              nullptr, std::min(work, size_t(8192)));
    work -= check.visited;
    if (check.status == ParameterCurveStatus::Verified) {
      return map;
    }
  }
  return {};
}

bool restore_projected_spline_faces(const Model &source,
                                     const std::map<Id, Id> &source_supports,
                                     Model &result,
                                     double tolerance,
                                     size_t work,
                                     std::span<const BooleanFaceSource> face_sources = {})
{
  const IdIndex<Surface> authored(source.surfaces);
  const IdIndex<Edge> edges(result.edges);
  const IdIndex<Curve> curves(result.curves);
  const IdIndex<Face> source_faces(source.faces);
  const IdIndex<Edge> source_edges(source.edges);
  const IdIndex<Curve> source_curves(source.curves);
  std::map<Id, Id> parent;
  for (const auto &origin : face_sources) {
    parent.emplace(origin.face, origin.source);
  }
  struct ChartVertex {
    Vec3 uv;
    bool authored;
  };
  std::set<Id> restored;
  std::map<std::pair<Id, Id>, ChartVertex> chart_vertices;
  std::map<const Coedge *, const Coedge *> inherited;

  // Establish chart endpoints from the authored trims before inverting any
  // newly generated edge. Traversal order must not replace a known UV point
  // with the rounded inverse of an incident cut.
  for (const Face &face : result.faces) {
    const auto found = source_supports.find(face.surface);
    const auto origin = parent.find(face.id);
    if (found == source_supports.end() || origin == parent.end() ||
        !source_faces.contains(origin->second))
    {
      continue;
    }
    const Face &original_face = *source_faces.at(origin->second);
    if (original_face.surface != found->second) {
      continue;
    }
    const auto retain = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        const Edge &edge = *edges.at(use.edge);
        const Curve &spatial = *curves.at(edge.curve);
        const auto [low, high] = std::minmax(edge.start, edge.end);
        const Coedge *original_use = nullptr;
        const auto scan = [&](const std::vector<Coedge> &border) {
          for (const Coedge &candidate : border) {
            if (!work) {
              return false;
            }
            --work;
            const Edge &old = *source_edges.at(candidate.edge);
            const auto [start, end] = std::minmax(old.start, old.end);
            if (candidate.parameter_curve && old.curve == spatial.id && start <= low &&
                high <= end && detail::same_curve_geometry(*source_curves.at(old.curve), spatial))
            {
              if (original_use) {
                return false;
              }
              original_use = &candidate;
            }
          }
          return true;
        };
        if (!scan(original_face.outer) || !std::ranges::all_of(original_face.holes, scan)) {
          return false;
        }
        if (!original_use) {
          continue;
        }
        inherited.emplace(&use, original_use);
        for (int end = 0; end < 2; ++end) {
          const double parameter = end == 0 ? edge.start : edge.end;
          const Vec3 uv = evaluate(*original_use->parameter_curve, parameter);
          const auto [pos, inserted] = chart_vertices.try_emplace(
              std::pair{original_face.surface, edge.vertices[end]}, ChartVertex{uv, true});
          if (!inserted && pos->second.uv != uv) {
            return false;
          }
        }
      }
      return true;
    };
    if (!retain(face.outer) || !std::ranges::all_of(face.holes, retain)) {
      return false;
    }
  }

  for (Face &face : result.faces) {
    const auto found = source_supports.find(face.surface);
    if (found == source_supports.end()) {
      continue;
    }
    const Surface &support = *authored.at(found->second);
    const auto restore = [&](std::vector<Coedge> &loop) {
      for (Coedge &use : loop) {
        const Edge &edge = *edges.at(use.edge);
        const Curve &spatial = *curves.at(edge.curve);
        const auto [low, high] = std::minmax(edge.start, edge.end);
        const auto retained = inherited.find(&use);
        if (retained != inherited.end()) {
          use.parameter_curve = retained->second->parameter_curve;
          use.parameter_tolerance = retained->second->parameter_tolerance;
          continue;
        }
        auto map = inverse_planar_bilinear_trim(support, spatial, edge, tolerance, work);
        if (!map) {
          return false;
        }
        const std::array original{evaluate(*map, low), evaluate(*map, high)};
        auto anchors = original;
        for (int end = 0; end < 2; ++end) {
          const Id vertex = edge.vertices[edge.start < edge.end ? end : 1 - end];
          const auto [pos, inserted] = chart_vertices.try_emplace(
              std::pair{support.id, vertex}, ChartVertex{original[end], false});
          if (!inserted) {
            const Vec3 anchor = pos->second.uv;
            const double roundoff = 64 * std::numeric_limits<double>::epsilon() *
                                    std::max({1., length(anchor), length(original[end])});
            // Independently rounded inverses need to agree close to roundoff.
            // An authored anchor comes from this same native vertex and may
            // be trusted after the adjusted map passes full correspondence.
            if (!pos->second.authored && length(anchor - original[end]) > roundoff) {
              return false;
            }
            anchors[end] = anchor;
          }
        }
        if (anchors != original) {
          // These ends already share a native vertex. Independently inverted
          // coedges can round differently, so give them one chart coordinate
          // and verify the entire adjusted map against the same spatial edge.
          auto data = *map->spline;
          data.poles.front() = anchors.front();
          data.poles.back() = anchors.back();
          map = bspline_curve(std::move(data));
          if (!map || evaluate(*map, low) != anchors.front() ||
              evaluate(*map, high) != anchors.back() || !work)
          {
            return false;
          }
          const auto check = check_parameter_curve(spatial, *map, support, edge, tolerance,
                                                    nullptr, nullptr, std::min(work, size_t(8192)));
          work -= check.visited;
          if (check.status != ParameterCurveStatus::Verified) {
            return false;
          }
        }
        use.parameter_curve = std::make_shared<const Curve>(std::move(*map));
        use.parameter_tolerance = tolerance;
      }
      return true;
    };
    if (!restore(face.outer) || !std::ranges::all_of(face.holes, restore)) {
      return false;
    }
    face.surface = support.id;
    restored.insert(support.id);
  }
  const IdIndex<Surface> existing(result.surfaces);
  std::vector<Id> missing;
  for (const Id id : restored) {
    if (!existing.contains(id)) {
      missing.push_back(id);
    }
  }
  for (const Id id : missing) {
    result.surfaces.push_back(*authored.at(id));
  }
  std::erase_if(result.surfaces, [&](const Surface &support) {
    return source_supports.contains(support.id);
  });
  return validate_source(result);
}

/** A shared supporting plane can separate the complete material volumes
 * even when their boundaries touch. Union may keep both shells only when
 * any coplanar face overlap has zero area. */
template<typename SolvePlanarContact>
std::optional<NativeFaceAssembly> prove_support_plane_contact(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    BooleanOperation operation,
    double tolerance,
    size_t work,
    const SolvePlanarContact &solve_planar_contact)
{
  if (!work || work > 16777216 ||
      (operation != BooleanOperation::Union && operation != BooleanOperation::Subtract &&
       operation != BooleanOperation::Intersect))
  {
    return {};
  }
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Surface> supports(source.surfaces);
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Vertex> vertices(source.vertices);
  const auto has_work = [&]() {
    if (!work) {
      return false;
    }
    --work;
    return true;
  };
  const auto support_for = [&](Id id) { return supports.at(faces.at(id)->surface); };
  const auto incidence = [&](const Surface &plane, Vec3 p) {
    return detail::exact::line_plane_sign(plane, {0, CurveKind::Line, p}, 0);
  };
  const auto bezier_axis = [](const std::vector<double> &knots, int degree, size_t count) {
    return count == size_t(degree + 1) && knots[degree] == knots.front() &&
           knots[count] == knots.back();
  };
  const auto prove_operand_side = [&](std::span<const AnalyticFaceRegion> regions,
                                      const Surface &plane,
                                      std::vector<SupportPlaneFaceOutline> &caps) {
    int side = 0;
    for (const AnalyticFaceRegion &region : regions) {
      const Face &f = *faces.at(region.face);
      const Surface &support = *supports.at(f.surface);
      int face_side = 0;
      const auto accept_side = [&](const std::optional<int> sign) {
        if (!sign || (*sign && side && *sign != side)) {
          return false;
        }
        if (*sign) {
          side = face_side = *sign;
        }
        return true;
      };
      const auto on_one_side = [&](Vec3 point) {
        return has_work() && accept_side(incidence(plane, point));
      };
      const auto plane_axis = [&](const Surface &plane, Vec3 axis) {
        Surface directions = plane;
        directions.origin = {};
        return has_work() && incidence(directions, axis) == 0;
      };
      if (support.kind == SurfaceKind::Cylinder) {
        if (plane_axis(plane, support.w)) {
          const Curve radial{0, CurveKind::Conic, support.origin, support.u, support.v};
          if (!has_work() || !accept_side(conic_plane_support_side(radial, plane)) || !face_side) {
            return 0;
          }
          continue;
        }
        // In a transverse plane, every point of this finite chart has a
        // height between the two certified original rim coordinates.
        if (!plane_axis(plane, support.u) || !plane_axis(plane, support.v) ||
            f.outer.size() > work)
        {
          return 0;
        }
        work -= f.outer.size();
        const auto domain = detail::exact_cylinder_height_domain(source, f);
        const Curve axis{0, CurveKind::Line, support.origin, support.w};
        if (!domain || !has_work() || !accept_side(detail::exact::line_plane_sign(
                                         plane, axis, domain->min[1])) ||
            !has_work() || !accept_side(detail::exact::line_plane_sign(plane, axis, domain->max[1])) ||
            !face_side)
        {
          return 0;
        }
        continue;
      }
      if (support.kind == SurfaceKind::BSpline && support.spline) {
        const auto &spline = *support.spline;
        if (bezier_axis(spline.u_knots, spline.u_degree, spline.u_count) &&
            bezier_axis(spline.v_knots, spline.v_degree, spline.v_count))
        {
          if (!std::ranges::all_of(spline.poles, on_one_side) || !face_side) {
            return 0;
          }
          continue;
        }
        if (spline.poles.size() > work) {
          return 0;
        }
        std::vector<uint8_t> off_plane;
        off_plane.reserve(spline.poles.size());
        for (const Vec3 pole : spline.poles) {
          --work;
          const auto sign = incidence(plane, pole);
          if (!accept_side(sign)) {
            return 0;
          }
          off_plane.push_back(*sign != 0);
        }
        // In the interior of each nonempty knot rectangle the active
        // rational basis functions are positive. One strict height in each
        // rectangle rules out a coplanar area, including on periodic nets.
        for (size_t v = spline.v_degree; v < spline.v_count; ++v) {
          if (spline.v_knots[v] == spline.v_knots[v + 1]) {
            continue;
          }
          for (size_t u = spline.u_degree; u < spline.u_count; ++u) {
            if (spline.u_knots[u] == spline.u_knots[u + 1]) {
              continue;
            }
            bool strict = false;
            for (size_t j = v - spline.v_degree; j <= v && !strict; ++j) {
              for (size_t i = u - spline.u_degree; i <= u; ++i) {
                if (!has_work()) {
                  return 0;
                }
                if (off_plane[j * spline.u_count + i]) {
                  strict = true;
                  break;
                }
              }
            }
            if (!strict) {
              return 0;
            }
          }
        }
        continue;
      }
      if (support.kind != SurfaceKind::Plane || f.outer.empty()) {
        return 0;
      }
      SupportPlaneFaceOutline border{f.id, {}, {}};
      const auto include_control = [&](Vec3 point) {
        if (!has_work() || incidence(support, point) != 0 || !on_one_side(point)) {
          return false;
        }
        if (!face_side) {
          border.controls.push_back(point);
        }
        return true;
      };
      const auto check_loop = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          const Edge &edge = *edges.at(use.edge);
          const Curve &curve = *curves.at(edge.curve);
          if (curve.kind == CurveKind::BSpline && curve.spline) {
            if (!std::ranges::all_of(curve.spline->poles, include_control)) {
              return false;
            }
            continue;
          }
          if (curve.kind == CurveKind::RationalQuadratic) {
            const std::array poles{curve.origin, curve.u, curve.v};
            if (curve.w.x <= 0 || curve.w.y <= 0 || curve.w.z <= 0 ||
                !std::ranges::all_of(poles, include_control))
            {
              return false;
            }
            continue;
          }
          if (curve.kind == CurveKind::Conic) {
            if (!plane_axis(support, curve.u) || !plane_axis(support, curve.v) ||
                !has_work() || incidence(support, curve.origin) != 0)
            {
              return false;
            }
            const bool constant_height = plane_axis(plane, curve.u) && plane_axis(plane, curve.v);
            const auto sign = !has_work() ? std::nullopt :
                              constant_height ? incidence(plane, curve.origin) :
                                                conic_plane_support_side(curve, plane);
            if ((!constant_height && sign == 0) || !accept_side(sign)) {
              return false;
            }
            border.has_conics = true;
            continue;
          }
          if (curve.kind != CurveKind::Line) {
            return false;
          }
          const std::array ends{vertices.at(edge.vertices[0])->position,
                                vertices.at(edge.vertices[1])->position};
          for (int end = 0; end < 2; ++end) {
            const Vec3 point = ends[end];
            const double t = end == 0 ? edge.start : edge.end;
            for (int axis = 0; axis < 3; ++axis) {
              if (!has_work()) {
                return false;
              }
              const auto offset = detail::exact::product_sum_sign(
                  {{point[axis]}, {-curve.origin[axis]}, {-curve.u[axis], t}});
              if (!offset) {
                return false;
              }
              if (*offset) {
                const double neighbor = std::nextafter(point[axis], *offset > 0 ? -INFINITY : INFINITY);
                const auto midpoint = detail::exact::product_sum_sign(
                    {{2, curve.origin[axis]}, {2, curve.u[axis], t}, {-point[axis]}, {-neighbor}});
                if (!midpoint || *midpoint * *offset < 0) {
                  return false;
                }
                border.has_rounded_endpoints = true;
              }
            }
            // Use the original line for the half-space proof, even when the
            // stored vertex rounded to the nearest Cartesian coordinate.
            if (!has_work() || detail::exact::line_plane_sign(support, curve, t) != 0 ||
                !accept_side(detail::exact::line_plane_sign(plane, curve, t)))
            {
              return false;
            }
            if (!face_side) {
              border.controls.push_back(point);
            }
          }
          if (!face_side) {
            border.rims.push_back({edge.id, ends});
          }
        }
        return true;
      };
      if (!check_loop(f.outer) || !std::ranges::all_of(f.holes, check_loop)) {
        return 0;
      }
      if (!face_side) {
        caps.push_back(std::move(border));
      }
    }
    return side;
  };
  const auto try_plane = [&](const Surface &plane, const std::array<int, 2> &projection)
      -> std::optional<NativeFaceAssembly> {
    std::array<std::vector<SupportPlaneFaceOutline>, 2> caps;
    const int side = prove_operand_side(operands[0], plane, caps[0]);
    if (!side || prove_operand_side(operands[1], plane, caps[1]) != -side) {
      return {};
    }
    bool separate = true;
    if (operation == BooleanOperation::Union) {
      const auto on_opposite_sides = [&](const SupportPlaneFaceOutline &first,
                                         const SupportPlaneFaceOutline &second) {
        if (first.has_conics || second.has_conics || first.has_rounded_endpoints ||
            second.has_rounded_endpoints)
        {
          return false;
        }
        // The endpoints of one original edge define a plane projection
        // direction with an exact sign test. A supporting line of either
        // finite outline can separate the two regions, including a shared
        // edge at an arbitrary angle in their common plane.
        for (const auto &line : first.rims) {
          const auto &[p, q] = line.ends;
          if (!has_work()) {
            return false;
          }
          int side = 0;
          const auto test_outline = [&](const SupportPlaneFaceOutline &outline, int sense) {
            for (const Vec3 r : outline.controls) {
              if (!has_work()) {
                return false;
              }
              const auto sign = coplanar_line_side(projection, p, q, r);
              if (!sign || (*sign && side && side != sense * *sign)) {
                return false;
              }
              if (*sign) {
                side = sense * *sign;
              }
            }
            return true;
          };
          if (test_outline(first, 1) && side && test_outline(second, -1)) {
            return true;
          }
        }
        return false;
      };
      const auto zero_area_overlap = [&](const SupportPlaneFaceOutline &first) {
        return std::ranges::all_of(caps[1], [&](const SupportPlaneFaceOutline &second) {
          return on_opposite_sides(first, second) || on_opposite_sides(second, first);
        });
      };
      separate = std::ranges::all_of(caps[0], zero_area_overlap);
    }
    std::array<std::vector<Id>, 2> body_faces;
    for (size_t i = 0; i < operands.size(); ++i) {
      for (const AnalyticFaceRegion &region : operands[i]) {
        body_faces[i].push_back(region.face);
      }
      if (!assemble_native_faces(source, body_faces[i], true)) {
        return {};
      }
    }
    if (operation == BooleanOperation::Intersect) {
      return assemble_native_faces(source, {}, true);
    }
    if (operation == BooleanOperation::Union) {
      if (!separate) {
        if (caps[0].size() == 1 && caps[1].size() == 1 &&
            !caps[0].front().has_rounded_endpoints && !caps[1].front().has_rounded_endpoints)
        {
          if (auto joined = join_bodies_at_matched_plane_faces(
                  source, body_faces, caps[0].front(), caps[1].front(), tolerance, work))
          {
            return joined;
          }
        }
        const auto straight = [](const SupportPlaneFaceOutline &outline) {
          return !outline.has_conics && !outline.has_rounded_endpoints;
        };
        std::optional<Model> aligned;
        if (std::ranges::all_of(caps[0], straight) && std::ranges::all_of(caps[1], straight)) {
          aligned = prepare_overlapping_rims(
              source, caps, projection, body_faces[1], tolerance, work);
        }
        if (work) {
          if (auto joined = solve_planar_contact(aligned ? *aligned : source, caps)) {
            return joined;
          }
        }
        return {};
      }
      body_faces[0].insert(body_faces[0].end(), body_faces[1].begin(), body_faces[1].end());
    }
    return assemble_native_faces(source, body_faces[0], true);
  };
  std::set<Id> tried_planes;
  for (const AnalyticFaceRegion &a : operands[0]) {
    const Surface &plane = *support_for(a.face);
    if (plane.kind != SurfaceKind::Plane) {
      continue;
    }
    for (const AnalyticFaceRegion &b : operands[1]) {
      if (!has_work()) {
        return {};
      }
      const Surface &other = *support_for(b.face);
      if (const auto projection = common_planar_projection(plane, other)) {
        tried_planes.insert(other.id);
        if (!tried_planes.insert(plane.id).second) {
          break;
        }
        if (auto result = try_plane(plane, *projection)) {
          return result;
        }
        break;
      }
    }
  }

  // A curved contact can have a separating plane even when neither body
  // has a face on it. Verify the proposed plane against both entire bodies.
  std::array<std::set<Id>, 2> cylinders;
  for (size_t operand = 0; operand < operands.size(); ++operand) {
    for (const AnalyticFaceRegion &region : operands[operand]) {
      if (!has_work()) {
        return {};
      }
      const Surface &support = *support_for(region.face);
      if (support.kind == SurfaceKind::Cylinder) {
        cylinders[operand].insert(support.id);
      }
    }
  }
  for (const Id first : cylinders[0]) {
    for (const Id second : cylinders[1]) {
      if (!has_work()) {
        return {};
      }
      if (const auto plane = parallel_cylinder_radical_plane(*supports.at(first),
                                                            *supports.at(second)))
      {
        if (const auto projection = planar_projection(*plane)) {
          if (auto result = try_plane(*plane, *projection)) {
            return result;
          }
        }
      }
    }
  }
  // A plane from either body can also support a curved face on the other
  // body. Prove the whole-body contact even when only one side has a cap.
  for (const auto operand : operands) {
    for (const AnalyticFaceRegion &region : operand) {
      if (!has_work()) {
        return {};
      }
      const Surface &plane = *support_for(region.face);
      if (plane.kind != SurfaceKind::Plane || !tried_planes.insert(plane.id).second) {
        continue;
      }
      if (const auto projection = planar_projection(plane)) {
        if (auto result = try_plane(plane, *projection)) {
          return result;
        }
      }
    }
  }
  return {};
}

void require_reconstructed_cut_coverage(const AnalyticOperandRegions &partition)
{
  const auto &model = partition.partition.regions.model;
  struct Uses { size_t count = 0; int sense = 0; };
  std::map<std::pair<Id,Id>,Uses> boundary;
  std::map<Id,size_t> owners;
  size_t occurrences = 0;
  for (size_t operand = 0; operand < 2; ++operand) for (const auto &piece : partition.operands[operand]) {
    const auto [owner,fresh] = owners.emplace(piece.source,operand);
    if (!fresh && owner->second != operand)
      throw std::runtime_error("Complete-discovery cut coverage has conflicting operand ownership");
    const Face &f = *face(model,piece.region.face);
    auto collect = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        if (++occurrences > 1048576)
          throw std::runtime_error("Complete-discovery rebuilt border coverage exceeds its work limit");
        auto &uses = boundary[{piece.source,use.edge}];
        ++uses.count; uses.sense += f.orientation*(use.reversed ? -1 : 1);
      }
    };
    collect(f.outer); for (const auto &hole : f.holes) collect(hole);
  }
  size_t boundary_visits = 0;
  for (const auto &cut : partition.partition.cuts) {
    std::array<size_t,2> expected{};
    std::set<Id> faces;
    for (const auto &use : cut.uses) {
      if (!owners.contains(use.face) || !faces.insert(use.face).second)
        throw std::runtime_error("Complete-discovery cut lost unique operand ownership");
      const size_t count = use.source_boundary ? 1 : 2;
      expected[owners.at(use.face)] += count;
      const Face &original = *face(model,use.face);
      detail::require_boundary_role(original,use,boundary_visits);
      const int sense = use.source_boundary ? original.orientation*(use.use.reversed ? -1 : 1) : 0;
      const auto found = boundary.find({use.face,cut.edge});
      if (found == boundary.end() || found->second.count != count || found->second.sense != sense)
        throw std::runtime_error("Complete-discovery cut lost its reconstructed border coverage");
    }
    if (expected[0] != 2 || expected[1] != 2)
      throw std::runtime_error("Complete-discovery cut requires two border uses in each operand");
  }
}

std::set<std::pair<Id, Id>> certified_boundary_cut_endpoints(
    const IntersectionGraphResult &graph,
    const AnalyticOperandRegions &partition,
    Id first_generated_id)
{
  std::set<std::pair<Id, Id>> endpoints;
  if (partition.boundary_changes.partitions.empty()) {
    return endpoints;
  }
  const IdIndex<Edge> boundary_edges(graph.model.edges);
  std::set<Id> boundary_roots;
  for (const EdgePartition &split : partition.boundary_changes.partitions) {
    for (size_t i = 1; i < split.edges.size(); ++i) {
      const Edge &before = *boundary_edges.at(split.edges[i - 1]);
      const Edge &after = *boundary_edges.at(split.edges[i]);
      const Id vertex = before.vertices[1];
      if (vertex >= first_generated_id && after.vertices[0] == vertex) {
        // This vertex was generated by complete discovery within an original
        // trim. Both edge fragments retain the certified root's parameter.
        boundary_roots.insert(vertex);
        endpoints.emplace(before.id, vertex);
        endpoints.emplace(after.id, vertex);
      }
    }
  }
  const IdIndex<Edge> reconstructed_edges(partition.partition.regions.model.edges);
  for (const auto &cut : partition.partition.cuts) {
    const Edge &edge = *reconstructed_edges.at(cut.edge);
    for (const Id vertex : edge.vertices) {
      if (boundary_roots.contains(vertex)) {
        endpoints.emplace(edge.id, vertex);
      }
    }
  }
  return endpoints;
}

struct CompleteRegionClassification {
  std::vector<ClassifiedFaceRegion> ordinary;
  std::vector<detail::SharedPlanarRegionPair> shared;
};

bool resolved_membership(PointClassification state)
{
  return state == PointClassification::Inside || state == PointClassification::Outside;
}

/** An interior cut between two regular supports changes the opposite body's
 * membership across the cut. Re-prove this for nonparallel planes and simple
 * exact isolines. An intersection edge by itself can also represent contact. */
bool crosses_material(const Model &model, const IntersectionCut &cut, size_t &remaining)
{
  if (cut.uses.size() != 2 || cut.uses[0].source_boundary || cut.uses[1].source_boundary ||
      remaining < 2)
  {
    return false;
  }
  const auto support = [&](size_t i) -> const Surface & {
    return *surface(model, face(model, cut.uses[i].face)->surface);
  };
  const size_t spline_side = support(0).kind == SurfaceKind::BSpline ? 0 : 1;
  const Surface &first = support(spline_side), &plane = support(1 - spline_side);
  if (plane.kind != SurfaceKind::Plane) return false;
  if (first.kind == SurfaceKind::Plane) {
    remaining -= 2;
    Curve probe;
    probe.origin = plane.origin;
    for (Vec3 direction : {first.u, first.v}) {
      probe.u = direction;
      const auto sign = detail::exact::line_plane_sign(plane, probe, 1);
      if (sign && *sign != 0) return true;
    }
    return false;
  }
  const auto &map = cut.uses[spline_side].use.parameter_curve;
  if (!first.spline || !map || map->kind != CurveKind::Line) return false;
  const auto domain = spline_domain(*first.spline);
  if (!domain) return false;
  const SurfaceDomain chart{{(*domain)[0].min, (*domain)[1].min},
                            {(*domain)[0].max, (*domain)[1].max}};
  SplinePlaneOptions policy;
  policy.distance_tolerance = 0;
  policy.max_visits = std::min(policy.max_visits, remaining / 2);
  policy.max_coefficient_updates = std::min(policy.max_coefficient_updates, remaining / 2);
  const auto sections = intersect_spline_surface_plane(first, chart, plane, policy);
  remaining -= sections.visited + sections.coefficient_updates;
  if (sections.status != SplinePlaneStatus::Complete ||
      sections.state != SplinePlaneSectionState::Isolines)
  {
    return false;
  }
  return std::any_of(sections.isolines.begin(), sections.isolines.end(), [&](const auto &isoline) {
    const auto &root = isoline.root;
    const int axis = isoline.fixed_axis;
    return !root.tangent && root.lower == root.upper && chart.min[axis] < root.lower &&
           root.upper < chart.max[axis] && map->u[axis] == 0 && map->u[1-axis] != 0 &&
           map->origin[axis] == root.parameter;
  });
}

void classify_from_adjacent_regions(const Model &model,
                                   std::span<const IntersectionCut> cuts,
                                   const std::map<Id, Id> &sources,
                                   std::span<const FaceRegionRequest> requests,
                                   std::span<const size_t> queried,
                                   std::span<PointClassification> states,
                                   size_t &remaining)
{
  if (std::all_of(states.begin(), states.end(), resolved_membership)) return;
  std::map<Id, std::vector<size_t>> occurrences;
  for (const auto &cut : cuts) {
    if (cut.uses.size() == 2 && !cut.uses[0].source_boundary && !cut.uses[1].source_boundary) {
      occurrences.try_emplace(cut.edge);
    }
  }
  for (size_t i = 0; i < queried.size(); ++i) {
    const Face &region = *face(model, requests[queried[i]].source_face);
    const auto collect = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        const auto found = occurrences.find(use.edge);
        if (found != occurrences.end()) found->second.push_back(i);
      }
    };
    collect(region.outer);
    for (const auto &hole : region.holes) collect(hole);
  }
  std::vector<std::vector<size_t>> adjacent(states.size());
  for (const auto &cut : cuts) {
    const auto found = occurrences.find(cut.edge);
    if (found == occurrences.end() || found->second.size() != 2) continue;
    const size_t a = found->second[0], b = found->second[1];
    if (a == b || (resolved_membership(states[a]) && resolved_membership(states[b]))) continue;
    const Id parent = sources.at(requests[queried[a]].source_face);
    if (parent != sources.at(requests[queried[b]].source_face) ||
        (parent != cut.uses[0].face && parent != cut.uses[1].face) ||
        !crosses_material(model, cut, remaining))
    {
      continue;
    }
    adjacent[a].push_back(b);
    adjacent[b].push_back(a);
  }
  std::vector<size_t> known;
  for (size_t i = 0; i < states.size(); ++i) {
    if (resolved_membership(states[i]) && !adjacent[i].empty()) known.push_back(i);
  }
  for (size_t i = 0; i < known.size(); ++i) {
    const auto flipped = states[known[i]] == PointClassification::Inside ?
                             PointClassification::Outside : PointClassification::Inside;
    for (size_t neighbor : adjacent[known[i]]) {
      if (!resolved_membership(states[neighbor])) {
        states[neighbor] = flipped;
        known.push_back(neighbor);
      }
      else if (states[neighbor] != flipped) {
        throw std::runtime_error("Transverse cut neighbors have contradictory material membership");
      }
    }
  }
}

std::vector<detail::SharedPlanarRegionPair> match_shared_native_regions(
    const Model &model,
    const std::array<std::vector<Id>, 2> &ids,
    double tolerance,
    size_t max_shared_visits,
    bool allow_spline_sweeps)
{
  auto matches = detail::match_shared_planar_regions(
      model, ids, tolerance, max_shared_visits, allow_spline_sweeps);
  std::set<Id> shared;
  for (const auto &pair : matches.pairs) {
    shared.insert(pair.first);
    shared.insert(pair.second);
  }
  size_t shared_work = max_shared_visits - matches.visits;
  const auto first_edge = [&](const Face &f) {
    if (f.outer.empty() || f.outer.size() > shared_work) {
      throw std::runtime_error("Shared mapped face comparison exceeded its boundary work");
    }
    shared_work -= f.outer.size();
    return std::ranges::min(f.outer, {}, &Coedge::edge).edge;
  };
  std::map<Id, std::vector<const Face *>> mapped_faces;
  for (const Id id : ids[1]) {
    const Face &f = *face(model, id);
    if (!shared.contains(id) &&
        detail::supports_shared_mapped_region(surface(model, f.surface)->kind))
    {
      mapped_faces[first_edge(f)].push_back(&f);
    }
  }
  if (!mapped_faces.empty()) {
    for (const Id id : ids[0]) {
      const Face &f = *face(model, id);
      const Surface &s = *surface(model, f.surface);
      if (shared.contains(id) || !detail::supports_shared_mapped_region(s.kind)) {
        continue;
      }
      const auto candidates = mapped_faces.find(first_edge(f));
      if (candidates == mapped_faces.end()) {
        continue;
      }
      for (const Face *other : candidates->second) {
        if (!shared_work) {
          throw std::runtime_error("Shared mapped face comparison exceeded its work limit");
        }
        --shared_work;
        const auto same_sense = detail::shared_mapped_region(
            f, s, *other, *surface(model, other->surface), shared_work, &model);
        if (same_sense) {
          matches.pairs.push_back({id, other->id, *same_sense});
        }
      }
    }
  }
  return std::move(matches.pairs);
}

/** A complete shared face bounds opposite material sides. In a Union it
 * cancels, and only its native seams can meet the remaining faces. Keep both
 * complete operands for classification after discovering exterior crossings. */
std::optional<IntersectionGraphResult> build_union_exterior_graph(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    const PlanarQuadricBatchOptions &policy,
    size_t max_shared_visits,
    std::string *message)
{
  std::array<std::vector<Id>, 2> ids;
  for (size_t side = 0; side < operands.size(); ++side) {
    for (const auto &region : operands[side]) {
      ids[side].push_back(region.face);
    }
  }
  std::set<Id> internal;
  for (const auto &match : match_shared_native_regions(
           source, ids, policy.discovery.tolerance.distance, max_shared_visits, false))
  {
    if (!match.same_sense &&
        (!internal.insert(match.first).second || !internal.insert(match.second).second))
    {
      return {};
    }
  }
  if (internal.empty()) {
    return {};
  }
  std::array<std::vector<AnalyticFaceRegion>, 2> exterior;
  for (size_t side = 0; side < operands.size(); ++side) {
    for (const auto &region : operands[side]) {
      if (!internal.contains(region.face)) {
        exterior[side].push_back(region);
      }
    }
  }
  if (exterior[0].empty() || exterior[1].empty()) {
    return IntersectionGraphResult{source, {}, {}, {}};
  }
  auto graph = build_analytic_operand_graph(source, exterior[0], exterior[1], policy, message);
  if (graph && graph_only_reports_native_rims(*graph, source)) {
    return IntersectionGraphResult{source, {}, {}, {}};
  }
  if (!graph && prove_contact_with_planar_spline_charts(source, exterior, policy)) {
    return IntersectionGraphResult{source, {}, {}, {}};
  }
  return graph;
}

CompleteRegionClassification classify_complete_operand_regions(const Model &model,
    const std::array<std::vector<AnalyticFaceRegion>,2> &operands,
    const Model &original_model, const std::array<std::span<const AnalyticFaceRegion>,2> &originals,
    const AnalyticRegionClassificationOptions &options,
    const std::map<Id,Id> &sources, std::span<const IntersectionCut> cuts, size_t max_shared_visits)
{
  // Complete automatic discovery resolves the opposing source-face pairs
  // that can affect the result, and closed reconstruction puts their
  // crossings on region borders.
  // Strict membership of a connected region cannot change across a proved
  // external tangent contact in its interior.
  // Supplied graphs must establish that property with independent clearance.
  for (size_t i = 0; i < 2; ++i)
    if (!detail::valid_analytic_classification_policy(operands[i].size(),operands[1-i].size(),
        i == 0 ? BooleanOperand::First : BooleanOperand::Second,options))
      throw std::runtime_error("Invalid complete-discovery classification policy");
  const size_t count = operands[0].size()+operands[1].size();
  std::vector<std::vector<std::vector<Coedge>>> borders(count);
  std::vector<FaceRegionRequest> requests;
  std::array<std::vector<Id>,2> ids;
  size_t index = 0;
  for (size_t i = 0; i < 2; ++i) for (const auto &region : operands[i]) {
    const Face &f = *face(model,region.face);
    auto &loops = borders[index++]; loops.push_back(f.outer);
    loops.insert(loops.end(),f.holes.begin(),f.holes.end());
    FaceRegionOptions policy; policy.orientation = f.orientation;
    policy.tolerance = options.tolerance.distance; policy.max_visits = options.max_region_visits;
    policy.generate_witnesses = true;
    policy.allow_narrow_witness = true;
    requests.push_back({f.surface,loops,policy,region.domain,true,f.id}); ids[i].push_back(f.id);
  }
  std::string message;
  const auto prepare_witnesses = [&](std::span<const FaceRegionRequest> batch) {
    std::vector<Vec3> positions(batch.size());
    std::vector<FaceRegionRequest> charted;
    std::vector<size_t> destinations;
    for (size_t i = 0; i < batch.size(); ++i) {
      const auto &request = batch[i];
      const Surface &s = *surface(model, request.surface);
      if (s.kind != SurfaceKind::Cone || request.domain) {
        charted.push_back(request);
        destinations.push_back(i);
        continue;
      }
      const Face &f = *face(model, request.source_face);
      if (!detail::conical_tip_domain(model, f)) {
        throw std::runtime_error("Uncharted cone region has no verified tip domain");
      }
      // Pair collection has proved this whole sector separated. Use a point
      // between its original rim and apex, away from all three boundaries.
      const Curve &carrier = *curve(model, s.curve);
      const Curve &rim = *curve(model, edge(model, f.outer.front().edge)->curve);
      const auto [origin, normal] = detail::cone_rim_plane(rim);
      const double fraction = request.options.witness_index ? .375 : .5;
      const double angle = std::lerp(s.start, s.end, fraction);
      const Vec3 ray = evaluate(carrier, angle) - s.origin;
      const double height = dot(origin - s.origin, normal) / dot(ray, normal);
      const Vec3 p = s.origin + ray * (height * fraction);
      if (!(height > 0) || classify_face_trim_point(model, f, p, {}, &message) !=
                              PointClassification::Inside)
      {
        throw std::runtime_error("Could not verify the interior cone tip witness: " + message);
      }
      positions[i] = p;
    }
    if (!charted.empty()) {
      const auto prepared = build_face_regions_batch(model, charted, &message);
      if (!prepared || prepared->witnesses.size() != charted.size()) {
        throw std::runtime_error("Complete-discovery region witness preparation: " + message);
      }
      for (size_t i = 0; i < charted.size(); ++i) {
        if (prepared->offsets[i + 1] - prepared->offsets[i] != 1) {
          throw std::runtime_error("Complete-discovery classification needs connected regions");
        }
        positions[destinations[i]] = prepared->witnesses[i].position;
      }
    }
    return positions;
  };
  const auto witnesses = prepare_witnesses(requests);
  CompleteRegionClassification result;
  std::set<Id> shared;
  for (const auto &pair : match_shared_native_regions(
           model, ids, options.tolerance.distance, max_shared_visits, true))
  {
    if (!shared.insert(pair.first).second || !shared.insert(pair.second).second) {
      throw std::runtime_error("Shared face region has ambiguous operand ownership");
    }
    result.shared.push_back(pair);
  }
  index = 0;
  size_t crossing_work = options.max_halfspace_visits;
  for (size_t i = 0; i < 2; ++i) {
    std::vector<Vec3> points;
    std::vector<size_t> queried;
    for (size_t j = 0; j < operands[i].size(); ++j) {
      const size_t request = index++;
      if (shared.contains(operands[i][j].face)) continue;
      points.push_back(witnesses[request]);
      queried.push_back(request);
    }
    // Query the simpler source trims for cones and avoid added seams on
    // spline operands, whose classification rays can be constrained by their charts.
    std::vector<Id> original_ids;
    original_ids.reserve(originals[1 - i].size());
    bool use_source_shell = false;
    for (const auto &region : originals[1-i]) {
      original_ids.push_back(region.face);
      const Face &f = *face(original_model, region.face);
      const SurfaceKind kind = surface(original_model, f.surface)->kind;
      use_source_shell |= kind == SurfaceKind::Cone || kind == SurfaceKind::BSpline;
    }
    const auto classify = [&](const std::vector<Vec3> &positions) {
      return classify_body_points(use_source_shell ? original_model : model,
                                  use_source_shell ? original_ids : ids[1 - i],
                                  positions, options.tolerance, &message);
    };
    auto states = classify(points);
    if (!states || states->size() != points.size())
      throw std::runtime_error("Complete-discovery body query: "+message);
    classify_from_adjacent_regions(model, cuts, sources, requests, queried, *states, crossing_work);
    std::vector<FaceRegionRequest> retry;
    std::vector<size_t> retry_results;
    for (size_t j = 0; j < states->size(); ++j) {
      if (!resolved_membership((*states)[j])) {
        auto &request = retry.emplace_back(requests[queried[j]]);
        request.options.witness_index = 1;
        retry_results.push_back(j);
      }
    }
    if (!retry.empty()) {
      // A verified interior point can land directly on an externally
      // tangent contact. An alternate must still prove strict membership.
      const auto retry_states = classify(prepare_witnesses(retry));
      if (!retry_states || retry_states->size() != retry.size()) {
        throw std::runtime_error("Complete-discovery alternate body query: " + message);
      }
      for (size_t j = 0; j < retry.size(); ++j) (*states)[retry_results[j]] = (*retry_states)[j];
      classify_from_adjacent_regions(model, cuts, sources, requests, queried, *states, crossing_work);
    }
    for (size_t j = 0; j < states->size(); ++j) {
      const auto state = (*states)[j];
      const Id face_id = requests[queried[j]].source_face;
      if (!resolved_membership(state))
        throw std::runtime_error("Complete-discovery witness has unresolved body membership for face "+std::to_string(face_id));
      result.ordinary.push_back({face_id,i == 0 ? BooleanOperand::First : BooleanOperand::Second,
          state == PointClassification::Inside ? FaceRegionMembership::Inside : FaceRegionMembership::Outside});
    }
  }
  return result;
}

/** Sew already identified native straight endpoints only after material
 * selection. Each remaining open edge must have exactly one opposite use. */
std::optional<NativeFaceAssembly> assemble_matching_straight_boundaries(
    const Model &source,
    std::span<const Id> selected,
    double tolerance,
    const std::set<std::pair<Id, Id>> &certified_endpoints,
    const FaceMaterialWalks &material_walks,
    std::string &message)
{
  struct Use {
    Id face = 0;
    int sense = 0;
    size_t count = 0;
  };
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Vertex> vertices(source.vertices);
  const IdIndex<Surface> surfaces(source.surfaces);
  std::map<Id, Use> uses;
  size_t work = 1048576;
  for (Id id : selected) {
    const Face &f = *faces.at(id);
    const auto collect = [&](const std::vector<Coedge> &loop) {
      if (loop.size() > work) {
        return false;
      }
      work -= loop.size();
      for (const Coedge &use : loop) {
        auto &state = uses[use.edge];
        state.face = id;
        state.sense = f.orientation * (use.reversed ? -1 : 1);
        ++state.count;
      }
      return true;
    };
    if (!collect(f.outer) || !std::ranges::all_of(f.holes, collect)) {
      return {};
    }
  }
  std::map<std::pair<Id, Id>, std::vector<Id>> open;
  for (const auto &[id, use] : uses) {
    if (use.count != 1) {
      continue;
    }
    const Edge &rim = *edges.at(id);
    const Curve &line = *curves.at(rim.curve);
    if (line.kind != CurveKind::Line || rim.vertices[0] == rim.vertices[1]) {
      return {};
    }
    for (int end = 0; end < 2; ++end) {
      const Vec3 point = vertices.at(rim.vertices[end])->position;
      const double parameter = end ? rim.end : rim.start;
      if (!detail::exact_curve_point(line, parameter, point, [] {}) &&
          !detail::matches_rounded_line_endpoint(line, point, parameter, tolerance))
      {
        return {};
      }
    }
    open[std::minmax(rim.vertices[0], rim.vertices[1])].push_back(id);
  }
  if (open.empty()) {
    return {};
  }
  std::map<Id, NativeRimMatch> matches;
  for (const auto &[key, candidates] : open) {
    if (candidates.size() != 2) {
      return {};
    }
    Id first = candidates[0], second = candidates[1];
    const auto is_planar = [&](Id edge) {
      return surfaces.at(faces.at(uses.at(edge).face)->surface)->kind == SurfaceKind::Plane;
    };
    // Preserve the original map of a curved face when the other face can
    // project the shared Line directly to its plane.
    if (is_planar(first) && !is_planar(second)) {
      std::swap(first, second);
    }
    const bool reverse = edges.at(first)->vertices != edges.at(second)->vertices;
    if (uses.at(first).face == uses.at(second).face ||
        uses.at(first).sense == uses.at(second).sense * (reverse ? -1 : 1))
    {
      return {};
    }
    matches.emplace(second, NativeRimMatch{first, reverse});
  }
  Model joined = source;
  if (!rebind_native_rims(joined, selected, 0, matches, 1, tolerance, work)) {
    return {};
  }
  FaceMaterialWalks walks = material_walks;
  for (auto &[id, loops] : walks) {
    for (auto &loop : loops) {
      for (UVArcUse &use : loop) {
        if (const auto match = matches.find(use.arc); match != matches.end()) {
          use.arc = match->second.first;
          use.reversed = use.reversed != match->second.reversed;
        }
      }
    }
  }
  return detail::assemble_complete_boolean_faces(
      joined, selected, &message, certified_endpoints, walks);
}

std::optional<NativeFaceAssembly> assemble_analytic_boolean(
    const detail::PreparedAnalyticRegions &prepared,
    BooleanOperation operation,
    double tolerance,
    Coverage coverage,
    std::string *error)
try {
  std::vector<detail::SharedFaceDecision> shared;
  shared.reserve(prepared.shared_pairs.size() * 2);
  for (const detail::SharedPlanarRegionPair &pair : prepared.shared_pairs) {
    // The coincidence and orientation are properties of the two operands.
    // The material owner still depends on the requested set operation.
    Id owner = 0;
    if (operation == BooleanOperation::Subtract) {
      if (!pair.same_sense) {
        owner = pair.first;
      }
    }
    else if (pair.same_sense) {
      owner = prepared.sources.at(pair.first) < prepared.sources.at(pair.second) ? pair.first :
                                                                                   pair.second;
    }
    shared.push_back({pair.first, owner == pair.first});
    shared.push_back({pair.second, owner == pair.second});
  }

  std::string message;
  const auto selected = detail::select_resolved_boolean_faces(
      prepared.model, prepared.classified, operation, shared, &message);
  if (!selected) {
    throw std::runtime_error("Analytic graph Boolean selection: " + message);
  }
  auto assembled = coverage == Coverage::CompleteOperandPairs ?
                       detail::assemble_complete_boolean_faces(selected->model,
                                                               selected->kept,
                                                               &message,
                                                               prepared.boundary_endpoints,
                                                               prepared.material_walks) :
                       assemble_native_faces(selected->model, selected->kept, true, &message);
  if (!assembled && coverage == Coverage::CompleteOperandPairs &&
      message == "Native face assembly has an open or nonmanifold edge")
  {
    assembled = assemble_matching_straight_boundaries(selected->model,
                                                      selected->kept,
                                                      tolerance,
                                                      prepared.boundary_endpoints,
                                                      prepared.material_walks,
                                                      message);
  }
  if (!assembled) {
    throw std::runtime_error("Analytic graph Boolean assembly: " + message);
  }
  assembled->face_sources.reserve(assembled->model.faces.size());
  for (const Face &face : assembled->model.faces) {
    assembled->face_sources.push_back({face.id, prepared.sources.at(face.id)});
  }
  return assembled;
}
catch (const std::exception &failure) {
  if (error) {
    *error = failure.what();
  }
  return {};
}

std::optional<NativeFaceAssembly> finish_analytic_graph_boolean(
    const IntersectionGraphResult &graph,
    std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,
    BooleanOperation operation,
    AnalyticGraphBooleanOptions options,
    Coverage coverage,
    Id first_generated_id,
    std::string *error,
    bool align_planar_endpoints = false,
    std::shared_ptr<const detail::PreparedAnalyticRegions> *split_regions = nullptr)
try {
  if (options.partition.cuts.junctions_already_resolved)
    throw std::runtime_error(
        "Resolved-junction mode is for face reconstruction, not Boolean classification");
  if (operation != BooleanOperation::Union && operation != BooleanOperation::Intersect &&
      operation != BooleanOperation::Subtract)
    throw std::runtime_error("Invalid analytic graph Boolean operation");
  if (options.classification.tolerance.distance != options.partition.regions.tolerance)
    throw std::runtime_error(
        "Analytic graph Boolean classification and reconstruction tolerances must match");
  if (!options.max_shared_region_visits || options.max_shared_region_visits > 16777216)
    throw std::runtime_error("Invalid analytic shared-region proof budget");
  options.partition.require_closed_operands = true;
  options.classification.allow_boundary_contact = true;
  std::string message;
  auto partition = detail::prepare_operand_regions(graph,
                                                   first,
                                                   second,
                                                   options.partition,
                                                   coverage == Coverage::CompleteOperandPairs,
                                                   &message,
                                                   align_planar_endpoints);
  if (!partition)
    throw std::runtime_error("Analytic graph Boolean reconstruction: " + message);
  std::array<std::vector<AnalyticFaceRegion>, 2> operands;
  detail::PreparedAnalyticRegions prepared;
  for (size_t i = 0; i < 2; ++i) {
    for (const auto &piece : partition->operands[i]) {
      operands[i].push_back(piece.region);
      prepared.sources.emplace(piece.region.face, piece.source);
    }
  }
  if (operands[0].size() + operands[1].size() > 4096)
    throw std::runtime_error("Analytic graph Boolean exceeds whole-region preparation face limit");
  const auto &model = partition->partition.regions.model;
  if (coverage == Coverage::CompleteOperandPairs) {
    require_reconstructed_cut_coverage(*partition);
    auto states = classify_complete_operand_regions(model,
                                                    operands,
                                                    graph.model,
                                                    {first, second},
                                                    options.classification,
                                                    prepared.sources,
                                                    partition->partition.cuts,
                                                    options.max_shared_region_visits);
    prepared.classified = std::move(states.ordinary);
    prepared.shared_pairs = std::move(states.shared);
    prepared.boundary_endpoints = certified_boundary_cut_endpoints(
        graph, *partition, first_generated_id);
  }
  else
    for (size_t i = 0; i < 2; ++i) {
      const auto states = classify_separated_analytic_regions(model,
                                                              operands[i],
                                                              operands[1 - i],
                                                              i == 0 ? BooleanOperand::First :
                                                                       BooleanOperand::Second,
                                                              options.classification,
                                                              &message);
      if (!states)
        throw std::runtime_error("Analytic graph Boolean classification: " + message);
      for (const auto &state : *states) {
        if (state.membership != FaceRegionMembership::Inside &&
            state.membership != FaceRegionMembership::Outside)
          throw std::runtime_error(
              "Analytic graph Boolean has unresolved whole-region membership for face " +
              std::to_string(state.face));
        prepared.classified.push_back(state);
      }
    }
  prepared.model = std::move(partition->partition.regions.model);
  prepared.material_walks = std::move(partition->partition.regions.material_walks);
  auto assembled = assemble_analytic_boolean(
      prepared, operation, options.classification.tolerance.distance, coverage, error);
  if (assembled && split_regions) {
    *split_regions = std::make_shared<const detail::PreparedAnalyticRegions>(std::move(prepared));
  }
  return assembled;
}
catch (const std::exception &failure) {
  if (error)
    *error = failure.what();
  return {};
}
}  // namespace

std::optional<NativeFaceAssembly> boolean_analytic_cut_graph(
    const IntersectionGraphResult &graph,
    std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,
    BooleanOperation operation,
    AnalyticGraphBooleanOptions options,
    std::string *error)
{
  return finish_analytic_graph_boolean(
      graph, first, second, operation, options, Coverage::SuppliedGraph, 0, error);
}
std::optional<NativeFaceAssembly> detail::boolean_analytic_face_groups_reusing_regions(
    const Model &source,
    std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,
    BooleanOperation operation,
    AnalyticFaceGroupBooleanOptions options,
    std::string *error,
    std::shared_ptr<const PreparedAnalyticRegions> *split_regions)
try {
  if (options.boolean.partition.cuts.junctions_already_resolved)
    throw std::runtime_error("Automatic analytic discovery must resolve cut junctions");
  if (options.collection.discovery.tolerance.distance !=
      options.boolean.partition.regions.tolerance)
    throw std::runtime_error("Analytic group collection and Boolean tolerances must match");
  const auto needs_planar_endpoint_alignment = [](const std::string &message) {
    return message.find("Analytic spline crossings: Spline cut contacts need additional junction "
                        "resolution") != std::string::npos;
  };
  std::optional<std::pair<IntersectionGraphResult, Id>> planar_retry;
  const auto solve = [&](const Model &working,
                         std::string &message,
                         bool cancel_interfaces = false) -> std::optional<NativeFaceAssembly> {
    const bool reuse = split_regions && &working == &source && !cancel_interfaces;
    if (reuse && *split_regions) {
      const auto prepared = std::move(*split_regions);
      return assemble_analytic_boolean(*prepared,
                                       operation,
                                       options.boolean.classification.tolerance.distance,
                                       Coverage::CompleteOperandPairs,
                                       &message);
    }
    auto collection = options.collection;
    bool used_parallel = false;
    if (&working == &source && !cancel_interfaces) {
      collection.used_parallel_spline_pairs = &used_parallel;
    }
    auto graph = cancel_interfaces ?
                     build_union_exterior_graph(working,
                                                {first, second},
                                                collection,
                                                options.boolean.max_shared_region_visits,
                                                &message) :
                     build_analytic_operand_graph(working, first, second, collection, &message);
    if (!graph) {
      message = "Analytic group Boolean discovery: " + message;
      return {};
    }
    const auto finish = [&](const IntersectionGraphResult &result,
                            std::string &failure,
                            bool align_planar_endpoints = false) {
      return finish_analytic_graph_boolean(result,
                                           first,
                                           second,
                                           operation,
                                           options.boolean,
                                           Coverage::CompleteOperandPairs,
                                           working.next_id,
                                           &failure,
                                           align_planar_endpoints,
                                           reuse ? split_regions : nullptr);
    };
    auto result = finish(*graph, message);
    if (!result && used_parallel && needs_planar_endpoint_alignment(message)) {
      // Reconcile the planar endpoint coordinates on the complete cut graph
      // before repeating face-pair discovery with the serial collector.
      std::string alignment_failure;
      result = finish(*graph, alignment_failure, true);
    }
    if (!result && used_parallel) {
      // A proof within smaller per-pair budgets can produce different
      // enclosures. Let the original collector resolve the same source
      // before applying the ordinary chart and junction retries.
      graph = build_analytic_operand_graph(working, first, second, options.collection, &message);
      if (!graph) {
        message = "Analytic group Boolean discovery: " + message;
        return {};
      }
      result = finish(*graph, message);
    }
    if (!result && !planar_retry && needs_planar_endpoint_alignment(message)) {
      planar_retry.emplace(std::move(*graph), working.next_id);
    }
    return result;
  };
  bool tried_projected_source = false;
  const auto solve_in_projected_charts = [&](const Model &input,
                                             bool require_nonlinear_trim = false)
      -> std::optional<NativeFaceAssembly> {
    auto projected = project_planar_spline_operands(input, {first, second}, options.collection, true);
    if (!projected || (require_nonlinear_trim && !projected->has_nonlinear_trim)) {
      return {};
    }
    tried_projected_source |= &input == &source;
    auto policy = options.collection;
    policy.discovery.max_junction_visits -= projected->visits;
    policy.planar_contact_projections = projected->faces;
    const std::array<std::span<const AnalyticFaceRegion>, 2> operands{projected->operands[0],
                                                                   projected->operands[1]};
    const auto solve_projected = [&](const Model &working,
                                     bool cancel_interfaces = false) -> std::optional<NativeFaceAssembly> {
      const auto graph = cancel_interfaces ?
                             build_union_exterior_graph(working, operands, policy,
                                                        options.boolean.max_shared_region_visits, nullptr) :
                             build_analytic_operand_graph(working, operands[0], operands[1], policy);
      if (!graph) {
        return {};
      }
      auto result = finish_analytic_graph_boolean(*graph, operands[0], operands[1], operation,
                                                   options.boolean, Coverage::CompleteOperandPairs,
                                                   working.next_id, nullptr);
      if (!result) {
        return {};
      }
      Model restored = result->model;
      if (restore_projected_spline_faces(source,
                                         projected->source_supports,
                                         restored,
                                         policy.discovery.tolerance.distance,
                                         options.boolean.max_shared_region_visits))
      {
        result->model = std::move(restored);
        return result;
      }
      if (restore_projected_spline_faces(source,
                                         projected->source_supports,
                                         result->model,
                                         policy.discovery.tolerance.distance,
                                         options.boolean.max_shared_region_visits,
                                         result->face_sources))
      {
        return result;
      }
      return {};
    };
    if (auto result = solve_projected(projected->model)) {
      return result;
    }
    if (auto aligned = align_source_rims(projected->model, operands,
                                                policy.discovery.tolerance.distance,
                                                options.boolean.max_shared_region_visits / 4, true))
    {
      if (auto result = solve_projected(*aligned)) {
        return result;
      }
      if (operation == BooleanOperation::Union) {
        try {
          if (auto result = solve_projected(*aligned, true)) {
            return result;
          }
        }
        catch (const std::runtime_error &) {
          // An unproved interface cannot supply an exterior-only graph.
        }
      }
    }
    return {};
  };
  // A planar cutter can intersect a geometrically planar spline wall
  // directly in world space. Prefer that verified chart for nonlinear trims
  // so the ordinary route need not trace its inverse as a curved section.
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Surface> supports(source.surfaces);
  const auto planar_operand = [&](std::span<const AnalyticFaceRegion> regions) {
    return !regions.empty() && std::ranges::all_of(regions, [&](const AnalyticFaceRegion &region) {
      return supports.at(faces.at(region.face)->surface)->kind == SurfaceKind::Plane;
    });
  };
  if (planar_operand(first) || planar_operand(second)) {
    if (auto result = solve_in_projected_charts(source, true)) {
      return result;
    }
  }
  const auto has_fitted_cap = [&](std::span<const AnalyticFaceRegion> regions) {
    const Face *cap = nullptr;
    for (const AnalyticFaceRegion &region : regions) {
      const Face *face = faces.at(region.face);
      const auto kind = supports.at(face->surface)->kind;
      if (kind == SurfaceKind::Plane && !cap) {
        cap = face;
      }
      else if (kind != SurfaceKind::BSpline) {
        return false;
      }
    }
    if (!cap || cap->holes.empty()) {
      return false;
    }
    const auto fitted = [&](const Coedge &use) {
      const Curve &rim = *curve(source, edge(source, use.edge)->curve);
      return rim.kind == CurveKind::BSpline && rim.spline->degree == 3 && rim.spline->poles.size() > 4;
    };
    return std::ranges::any_of(cap->outer, fitted);
  };
  bool tried_split_rejoin = false;
  if (operation == BooleanOperation::Union && has_fitted_cap(first) && has_fitted_cap(second)) {
    // Opposite saved caps with fitted rings can require expensive curved
    // pair searches. Try the independent resection proof before that search.
    if (const auto aligned = align_source_rims(
            source, {first, second}, options.boolean.classification.tolerance.distance,
            options.boolean.max_shared_region_visits / 4, true))
    {
      tried_split_rejoin = true;
      if (auto result = detail::rejoin_capped_spline_split(
              *aligned, {first, second}, options.collection.discovery.tolerance.distance,
              options.boolean.max_shared_region_visits))
      {
        return result;
      }
    }
  }
  std::string message;
  if (operation == BooleanOperation::Union) {
    // Saved Split pieces can have duplicated copies of a curved interface.
    // Resolve its exact native edge identities before rediscovering all
    // face pairs, then prove the exterior and classify both closed bodies.
    try {
      size_t work = options.boolean.max_shared_region_visits / 4;
      if (const auto aligned = rebind_identical_rims(source,
                                                     {first, second},
                                                     options.collection.discovery.tolerance.distance,
                                                     work,
                                                     true))
      {
        if (auto result = solve(*aligned, message, true)) {
          return result;
        }
      }
    }
    catch (const std::runtime_error &) {
      // The ordinary solve can discover other interfaces or intersections.
    }
  }
  if (auto result = solve(source, message)) {
    return result;
  }
  if (message.starts_with("Analytic group Boolean discovery: Complete analytic pair collection: ")) {
    const auto solve_planar_contact = [&](const Model &working, const auto &caps) {
      std::array<std::vector<AnalyticFaceRegion>, 2> contact;
      for (size_t i = 0; i < caps.size(); ++i) {
        for (const auto &cap : caps[i]) {
          contact[i].push_back({cap.face, std::nullopt});
        }
      }
      std::string failure;
      const auto graph = build_analytic_operand_graph(
          working, contact[0], contact[1], options.collection, &failure);
      if (!graph) {
        return std::optional<NativeFaceAssembly>();
      }
      // The support plane separates the complete operands. Only coplanar
      // face regions can share material, and their boundaries carry the
      // splits into the adjoining curved faces.
      return finish_analytic_graph_boolean(*graph,
                                           first,
                                           second,
                                           operation,
                                           options.boolean,
                                           Coverage::CompleteOperandPairs,
                                           working.next_id,
                                           &failure);
    };
    if (auto result = prove_support_plane_contact(
            source,
            {first, second},
            operation,
            options.boolean.classification.tolerance.distance,
            options.boolean.max_shared_region_visits,
            solve_planar_contact))
    {
      return result;
    }
    // Try the original trim parameterizations first. Reparameterization is
    // needed when a saved edit encoded a straight rim on a spline or left
    // a rounded coordinate at a newly shared sweep vertex.
    for (const bool normalize_affine : {false, true}) {
      if (const auto aligned = align_source_rims(
              source,
              {first, second},
              options.boolean.classification.tolerance.distance,
              options.boolean.max_shared_region_visits / 4,
              normalize_affine))
      {
        if (operation == BooleanOperation::Union && normalize_affine && !tried_split_rejoin) {
          if (auto result = detail::rejoin_capped_spline_split(
                  *aligned, {first, second}, options.collection.discovery.tolerance.distance,
                  options.boolean.max_shared_region_visits))
          {
            return result;
          }
        }
        std::string failure;
        if (auto result = solve(*aligned, failure)) {
          return result;
        }
        if (operation == BooleanOperation::Union) {
          try {
            if (auto result = solve(*aligned, failure, true)) {
              return result;
            }
          }
          catch (const std::runtime_error &) {
            // A rejected shared-interface proof leaves the ordinary retries available.
          }
        }
      }
    }
  }
  // Rounded shared rims can fail during discovery or later, when independently
  // fitted cuts must be assembled on the same face. Recover original junctions
  // in a private source and re-run all verification before publishing anything.
  if (message.starts_with("Analytic group Boolean discovery: Complete analytic pair collection: ") ||
      (message.starts_with("Analytic graph Boolean reconstruction: ") &&
       message.find("Analytic spline crossings: ") != std::string::npos))
  {
    for (SurfaceKind constraint : {SurfaceKind::Plane, SurfaceKind::Cylinder}) {
      if (const auto retry = detail::refit_mapped_junctions(
              source, {first, second}, constraint, options.collection.discovery.tolerance.distance))
      {
        std::string retry_message;
        if (auto result = solve(*retry, retry_message)) {
          return result;
        }
        message = std::move(retry_message);
      }
    }
  }
  if (planar_retry) {
    // A shared native vertex can still need one consistent plane chart
    // coordinate. Keep the ordinary source and rim recovery paths first.
    const auto &[graph, first_generated_id] = *planar_retry;
    if (auto result = finish_analytic_graph_boolean(graph, first, second, operation, options.boolean,
                                                    Coverage::CompleteOperandPairs,
                                                    first_generated_id, &message, true))
    {
      return result;
    }
  }
  if (!tried_projected_source) {
    if (auto result = solve_in_projected_charts(source)) {
      return result;
    }
  }
  if (message.starts_with("Analytic group Boolean discovery: Complete analytic pair collection: ")) {
    const std::array operands{first, second};
    if (auto recovered = detail::recover_affine_source_rims(
            source, operands, options.collection.discovery.tolerance.distance,
            options.boolean.max_shared_region_visits / 4))
    {
      std::string failure;
      if (auto result = solve(*recovered, failure)) {
        return result;
      }
      if (auto aligned = align_source_rims(*recovered, operands,
                                                  options.collection.discovery.tolerance.distance,
                                                  options.boolean.max_shared_region_visits / 4,
                                                  true))
      {
        if (auto result = solve(*aligned, failure)) {
          return result;
        }
      }
      if (auto result = solve_in_projected_charts(*recovered)) {
        return result;
      }
    }
  }
  if (error) {
    *error = std::move(message);
  }
  return {};
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

std::optional<NativeFaceAssembly> boolean_analytic_face_groups(
    const Model &source,
    std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,
    BooleanOperation operation,
    AnalyticFaceGroupBooleanOptions options,
    std::string *error)
{
  return detail::boolean_analytic_face_groups_reusing_regions(
      source, first, second, operation, options, error, nullptr);
}
}  // namespace blender::solid
