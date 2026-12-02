/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "SOL_surface_search.hh"
#include "SOL_unify.hh"
#include "boundary_interface.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "line_plane_root.hh"
#include "native_endpoint_jet.hh"
#include "spline_identity.hh"
#include "spline_plane_internal.hh"
#include "straight_trim_crossing.hh"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {
struct Failure {
  BoundaryPlaneStatus status;
  std::string message;
};
bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
}  // namespace

std::optional<Vec3> detail::original_line_plane_position(const Curve &line, const Surface &plane)
{
  using namespace detail::exact;
  if (line.kind != CurveKind::Line || plane.kind != SurfaceKind::Plane) {
    return {};
  }
  const auto intercept = line_plane_value(plane, line, 0);
  auto slope = line_plane_value(plane, line, 1);
  if (!intercept || !slope || !accumulate_scaled(*slope, *intercept, -1) || slope->back() == 0) {
    return {};
  }
  Vec3 point;
  for (int axis = 0; axis < 3; ++axis) {
    Expansion numerator;
    if (!accumulate_scaled(numerator, *slope, line.origin[axis]) ||
        !accumulate_scaled(numerator, *intercept, -line.u[axis]))
    {
      return {};
    }
    const auto coordinate = rounded_ratio(numerator, *slope);
    if (!coordinate) {
      return {};
    }
    point[axis] = *coordinate;
  }
  return point;
}

/** A Cartesian crossing can be exactly representable even when its line
 * parameter is not. Construct that point from the original plane equation
 * and require exact incidence on both carriers before assigning its key. */
std::optional<std::pair<double, Vec3>> detail::represented_line_plane_crossing(
    const Curve &line, const Edge &edge, const Surface &plane, double estimate, double tolerance)
{
  using namespace detail::exact;
  const auto sign = line_plane_sign(plane, line, estimate);
  if (!sign || *sign == 0) {
    return {};
  }
  const auto point = original_line_plane_position(line, plane);
  if (!point) {
    return {};
  }
  Curve probe;
  probe.origin = *point;
  if (line_plane_sign(plane, probe, 0) != 0) {
    return {};
  }
  const auto parameter = detail::rounded_line_point_parameter(line, edge, *point, tolerance);
  if (!parameter || (*parameter != estimate && std::nextafter(estimate, *parameter) != *parameter)) {
    return {};
  }
  return std::pair{*parameter, *point};
}

namespace {
struct PlanarRimProof {
  std::set<Id> &rims;
  size_t &visits;
};

struct RimOwners {
  std::array<std::pair<const Face *, const Coedge *>, 4> uses{};
  size_t count = 0;
};

/** A previously split spline still uses the original knots. Solving only a
 * child trim can miss a root whose nearest parameter is its endpoint. Prove
 * the root on the original span before using the existing vertex. */
std::optional<double> represented_spline_split(const Model &source,
                                               const Edge &edge,
                                               const Curve &curve,
                                               const Surface &plane,
                                               const EdgePlaneIntersection &hits,
                                               const BoundaryPlaneOptions &options,
                                               BoundaryPlaneIntersections &work)
{
  if (options.tolerance.distance <= 0 || hits.state == EdgePlaneState::Coincident || hits.tangent ||
      hits.parameters.size() > 1 || curve.spline->degree > detail::max_exact_spline_degree)
  {
    return {};
  }
  const auto &spline = *curve.spline;
  const auto domain = *spline_domain(spline);
  for (int end : {0, 1}) {
    const double parameter = end ? edge.end : edge.start;
    if (!(domain.min < parameter && parameter < domain.max) ||
        (!hits.parameters.empty() && hits.parameters.front() == parameter))
    {
      continue;
    }
    const Vec3 point = vertex(source, edge.vertices[end])->position;
    if (detail::exact::line_plane_sign(plane, {0, CurveKind::Line, point}, 0) != 0 ||
        evaluate(curve, parameter) != point)
    {
      continue;
    }
    const auto upper = std::upper_bound(spline.knots.begin(), spline.knots.end(), parameter);
    const double low = *std::prev(upper), high = *upper;
    if (low == parameter ||
        (!hits.parameters.empty() &&
         !(low < hits.parameters.front() && hits.parameters.front() < high)) ||
        work.spline_visits >= options.max_spline_visits ||
        work.spline_coefficient_updates >= options.max_spline_coefficient_updates)
    {
      continue;
    }
    const Edge span{0, 0, {}, low, high};
    const auto original = intersect_spline_plane(
        curve,
        span,
        plane,
        {options.tolerance.distance,
         std::min(options.max_spline_visits - work.spline_visits, size_t(2048)),
         std::min(options.max_spline_coefficient_updates - work.spline_coefficient_updates,
                  size_t(65536)),
         true});
    work.spline_visits += original.visited;
    work.spline_coefficient_updates += original.coefficient_updates;
    if (original.status == SplinePlaneStatus::Complete && original.roots.size() == 1 &&
        !original.roots.front().tangent && original.roots.front().parameter == parameter)
    {
      return parameter;
    }
  }
  return {};
}

/** A saved edge can have rounded spatial coefficients even though both
 * original coedges agree on its support. Keep those native end identities. */
bool mapped_planar_rim(const Model &source,
                       const Edge &edge,
                       const Curve &curve,
                       const Surface &plane,
                       const RimOwners &owners,
                       double tolerance)
{
  if (owners.count < 2 || owners.count > owners.uses.size()) {
    return false;
  }
  // After coincident borders are shared, both operands can reference this
  // edge. Every use must still belong to the same pair of planar supports.
  const Surface *cutter = nullptr, *neighbor = nullptr;
  const auto proves_map = [&](const Coedge &use, const Surface &support) {
    return use.parameter_curve ?
               validate_planar_parameter_curve(curve, *use.parameter_curve, support, edge, tolerance) :
               planar_parameter_curve(curve, edge, support, tolerance).has_value();
  };
  for (const auto &[face, use] : std::span(owners.uses).first(owners.count)) {
    const Surface &support = *surface(source, face->surface);
    if (support.kind != SurfaceKind::Plane || !proves_map(*use, support)) {
      return false;
    }
    const Surface *&side = boolean_same_planar_support(support, plane) ? cutter : neighbor;
    if (side && !boolean_same_planar_support(*side, support)) {
      return false;
    }
    side = &support;
  }
  return cutter && neighbor &&
         length(vertex(source, edge.vertices[0])->position - evaluate(curve, edge.start)) <=
             tolerance &&
         length(vertex(source, edge.vertices[1])->position - evaluate(curve, edge.end)) <=
             tolerance;
}
}  // namespace

std::optional<std::vector<IntersectionEvent>> detail::saved_planar_rim_conic_contacts(
    const Model &source, Id rim, Id conic_id, IntersectionTolerance tolerance, size_t &work)
{
  const Edge *line_edge = edge(source, rim), *conic_edge = edge(source, conic_id);
  const Curve *line = line_edge ? curve(source, line_edge->curve) : nullptr;
  const Curve *conic = conic_edge ? curve(source, conic_edge->curve) : nullptr;
  if (!line || line->kind != CurveKind::Line || !conic || conic->kind != CurveKind::Conic ||
      !std::isfinite(tolerance.distance) || tolerance.distance <= 0)
  {
    return {};
  }
  RimOwners owners;
  for (const Face &face : source.faces) {
    const auto scan = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        if (!work) return false;
        --work;
        if (use.edge == rim) {
          if (owners.count == 2) return false;
          owners.uses[owners.count++] = {&face, &use};
        }
      }
      return true;
    };
    if (!scan(face.outer) || !std::all_of(face.holes.begin(), face.holes.end(), scan)) {
      return {};
    }
  }
  if (work < 16) {
    return {};
  }
  work -= 16;
  using detail::exact::line_plane_sign;
  const Surface *in_plane = nullptr, *crossing_plane = nullptr;
  for (const auto &[owner, use] : std::span(owners.uses).first(owners.count)) {
    const Surface &plane = *surface(source, owner->surface);
    Surface directions = plane;
    directions.origin = {};
    const auto incident = [&](const Surface &surface, Vec3 p) {
      return line_plane_sign(surface, {0, CurveKind::Line, p}, 0) == 0;
    };
    if (plane.kind != SurfaceKind::Plane || !incident(directions, line->u)) {
      in_plane = crossing_plane = nullptr;
      break;
    }
    const bool coplanar = incident(plane, conic->origin) && incident(directions, conic->u) &&
                          incident(directions, conic->v);
    const Surface *&slot = coplanar ? in_plane : crossing_plane;
    if (slot) {
      in_plane = crossing_plane = nullptr;
      break;
    }
    slot = &plane;
  }
  const Surface conic_plane{0, SurfaceKind::Plane, conic->origin, conic->u, conic->v};
  Surface exact_fence{0, SurfaceKind::Plane, line->origin, line->u};
  if (!in_plane || !crossing_plane) {
    // The two authored planes can recover an inexact stored line. For an
    // exact coplanar line, a transverse coordinate direction defines the
    // same finite section without needing two planar neighbors.
    if (line_plane_sign(conic_plane, *line, 0) != 0 ||
        line_plane_sign(conic_plane, *line, 1) != 0)
    {
      return {};
    }
    for (int axis = 0; axis < 3; ++axis) {
      Vec3 direction;
      direction[axis] = 1;
      const auto sign = line_plane_sign(
          {0, SurfaceKind::Plane, {}, conic->u, conic->v}, {0, CurveKind::Line, direction}, 0);
      if (sign && *sign) {
        exact_fence.v = direction;
        in_plane = &conic_plane;
        crossing_plane = &exact_fence;
        break;
      }
    }
    if (!crossing_plane) {
      return {};
    }
  }
  const bool exact_line = line_plane_sign(*in_plane, *line, 0) == 0 &&
                          line_plane_sign(*crossing_plane, *line, 0) == 0;
  if (!exact_line && !mapped_planar_rim(source, *line_edge, *line, *in_plane, owners,
                                        tolerance.distance / 16)) {
    return {};
  }
  const auto original = intersect_edge_plane(source, *conic_edge, *crossing_plane, tolerance, nullptr, true);
  const auto roots = detail::bounded_conic_plane_roots(
      *conic, *conic_edge, *crossing_plane, tolerance.distance / 16, work);
  if (!original || !roots || original->tangent || original->parameters.size() != roots->size() ||
      (original->state != EdgePlaneState::Points && original->state != EdgePlaneState::Separated))
  {
    return {};
  }
  auto comparison_roots = *roots;
  if (!exact_line && !roots->empty() && line_plane_sign(*in_plane, *line, 0) == 0) {
    // The raw line also has an exact representation in the common plane.
    // Independently isolate its crossings by using the same cutting-plane
    // directions through its stored origin. Pair the two complete lists in
    // native trim order so each crossing still identifies only one branch.
    Surface stored_plane = *crossing_plane;
    stored_plane.origin = line->origin;
    const auto stored_roots = detail::bounded_conic_plane_roots(
        *conic, *conic_edge, stored_plane, tolerance.distance / 16, work);
    if (stored_roots && stored_roots->size() == roots->size()) {
      for (size_t i = 0; i < stored_roots->size(); ++i) {
        comparison_roots[i].lower = std::min((*roots)[i].lower, (*stored_roots)[i].lower);
        comparison_roots[i].upper = std::max((*roots)[i].upper, (*stored_roots)[i].upper);
      }
      for (size_t i = 1; i < comparison_roots.size(); ++i) {
        const auto &previous = comparison_roots[i - 1];
        const auto &current = comparison_roots[i];
        if (previous.upper >= current.lower && current.upper >= previous.lower) {
          comparison_roots = *roots;
          break;
        }
      }
    }
  }
  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(line->u[i]) > std::abs(line->u[axis])) axis = i;
  }
  const auto parameter_on_rim = [&](double ordinate) -> std::optional<double> {
    const auto numerator = exact::product_sum({{ordinate}, {-line->origin[axis]}});
    return numerator ? exact::rounded_ratio(*numerator, {line->u[axis]}) : std::nullopt;
  };
  std::vector<IntersectionEvent> result;
  const auto [start, end] = std::minmax(line_edge->start, line_edge->end);
  for (size_t i = 0; i < roots->size(); ++i) {
    if (!work) return {};
    --work;
    const auto &root = (*roots)[i];
    const double conic_t = original->parameters[i];
    if (conic_t < root.lower || conic_t > root.upper) {
      return {};
    }
    const auto &comparison = comparison_roots[i];
    const auto bounds = bound_curve(*conic, comparison.lower, comparison.upper);
    if (!bounds) return {};
    const auto first = parameter_on_rim(bounds->min[axis]), last = parameter_on_rim(bounds->max[axis]);
    if (!first || !last) return {};
    const double low = std::nextafter(std::min(*first, *last), -INFINITY);
    const double high = std::nextafter(std::max(*first, *last), INFINITY);
    if (high < start || end < low) continue;
    if (!(start < low && high < end)) return {};
    const Vec3 position = evaluate(*conic, conic_t);
    const auto t = parameter_on_rim(position[axis]);
    if (!t || *t < low || high < *t ||
        std::any_of(result.begin(), result.end(), [&](const IntersectionEvent &event) {
          return event.attachments.front().parameter == *t;
        }))
    {
      return {};
    }
    const Vec3 on_rim = evaluate(*line, *t);
    Vec3 error;
    for (int i = 0; i < 3; ++i) {
      error[i] = std::max(on_rim[i] - bounds->min[i], bounds->max[i] - on_rim[i]);
    }
    if (!(length(error) <= tolerance.distance / 16)) return {};
    EdgeIntersectionParameter hit{rim, *t, true};
    hit.rounded_line_conic = RoundedLineConicPoint{
        conic_id, conic_t, low, high, comparison.lower, comparison.upper};
    result.push_back({Id(result.size() + 1), position, {hit, {conic_id, conic_t}}});
  }
  return result;
}

static BoundaryPlaneIntersections intersect_face_boundaries_support(
    const Model &source, std::span<const Id> faces, const Surface &plane,
    BoundaryPlaneOptions options, bool quadric, PlanarRimProof *rims = nullptr,
    bool shared_spline_roots = false, bool allow_conic_tangencies = false)
{
  BoundaryPlaneIntersections result;
  try {
    const auto &t = options.tolerance;
    if (!std::isfinite(t.distance) || t.distance < 0 || !std::isfinite(t.angle) ||
        t.angle < 0 || t.angle >= 1 || !options.max_edges || options.max_edges > 131072 ||
        !options.max_events || options.max_events > 1000000 ||
        options.max_spline_visits > 1048576 ||
        options.max_spline_coefficient_updates > 16777216 || options.max_junction_visits > 16777216 ||
        options.max_conic_visits > 1048576)
    {
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid native boundary/plane work policy"};
    }
    const Curve *cone_profile = quadric && plane.kind == SurfaceKind::Cone ?
                                    curve(source, plane.curve) : nullptr;
    if (cone_profile) {
      if (!point_cone_support_sign(*cone_profile, plane.origin, plane.origin)) {
        throw Failure{BoundaryPlaneStatus::InvalidInput, "Singular native boundary cone frame"};
      }
    }
    else if (quadric) {
      if ((plane.kind != SurfaceKind::Sphere && plane.kind != SurfaceKind::Cylinder) ||
          !finite(plane.origin) || !finite(plane.u) || !finite(plane.v) || !finite(plane.w))
        throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid native boundary cutting quadric"};
      const auto &u = plane.u, &v = plane.v, &w = plane.w;
      const auto determinant = detail::exact::product_sum_sign({
          {u.x,v.y,w.z},{u.y,v.z,w.x},{u.z,v.x,w.y},
          {-u.x,v.z,w.y},{-u.y,v.x,w.z},{-u.z,v.y,w.x}});
      if (!determinant)
        throw Failure{BoundaryPlaneStatus::Unresolved,"Quadric frame predicate exceeded its range"};
      if (!*determinant)
        throw Failure{BoundaryPlaneStatus::InvalidInput,"Singular native boundary quadric frame"};
    }
    else {
      const double lu = std::hypot(plane.u.x,plane.u.y,plane.u.z);
      const double lv = std::hypot(plane.v.x,plane.v.y,plane.v.z);
      if (plane.kind != SurfaceKind::Plane || !finite(plane.origin) || !finite(plane.u) ||
          !finite(plane.v) || !(lu > 0) || !(lv > 0) || !std::isfinite(lu) ||
          !std::isfinite(lv) || !(length(cross(plane.u/lu,plane.v/lv)) > 0))
      {
        throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid native boundary cutting plane"};
      }
    }
    if (faces.size() > 4096) {
      throw Failure{BoundaryPlaneStatus::Limit,"Native boundary query exceeds its face limit"};
    }
    std::string error;
    if (!validate_source(source,&error)) {
      throw Failure{BoundaryPlaneStatus::InvalidInput,error};
    }
    const IdIndex<Face> face_index(source.faces);
    const IdIndex<Edge> edge_index(source.edges);
    const IdIndex<Curve> curve_index(source.curves);
    std::set<Id> face_ids, edge_ids;
    size_t occurrences = 0;
    auto include = [&](const std::vector<Coedge> &loop) {
      for (const auto &use : loop) {
        if (++occurrences > 1048576) {
          throw Failure{BoundaryPlaneStatus::Limit,"Native boundary query exceeds its occurrence limit"};
        }
        edge_ids.insert(use.edge);
        if (edge_ids.size() > options.max_edges) {
          throw Failure{BoundaryPlaneStatus::Limit,"Native boundary query exceeds its unique edge limit"};
        }
      }
    };
    for (Id id : faces) {
      if (!face_index.contains(id) || !face_ids.insert(id).second) {
        throw Failure{BoundaryPlaneStatus::InvalidInput,"Missing or repeated native boundary face"};
      }
      const Face &f = *face_index.at(id);
      include(f.outer);
      for (const auto &hole : f.holes) include(hole);
    }
    std::optional<std::map<Id, RimOwners>> rim_owners;
    const auto visit_rim = [&]() {
      if (rims->visits == options.max_junction_visits) {
        throw Failure{BoundaryPlaneStatus::Limit, "Native mapped planar rim work exceeded"};
      }
      ++rims->visits;
    };
    for (Id id : edge_ids) {
      const Edge &e = *edge_index.at(id);
      const Curve &c = *curve_index.at(e.curve);
      EdgePlaneIntersection hits;
      std::vector<std::array<double, 2>> tangent_intervals;
      std::vector<std::array<double, 2>> conic_intervals;
      std::vector<SplinePlaneRoot> certified_spline_roots;
      std::vector<Vec3> certified_spline_points;
      std::vector<bool> canonical_spline_points;
      if (quadric) {
        std::optional<std::vector<detail::SpatialQuadricRoot>> regular_roots;
        const bool higher_degree = c.kind == CurveKind::BSpline && c.spline && c.spline->degree > 3;
        if ((cone_profile && c.kind != CurveKind::Line) || higher_degree ||
            (shared_spline_roots && c.kind == CurveKind::BSpline))
        {
          size_t work = options.max_conic_visits - result.conic_visits;
          regular_roots = detail::bound_spatial_quadric_roots(c, e, plane, work, cone_profile);
          result.conic_visits = options.max_conic_visits - work;
          if (!regular_roots && (cone_profile || higher_degree || !work)) {
            throw Failure{work ? BoundaryPlaneStatus::Unresolved : BoundaryPlaneStatus::Limit,
                          "Could not isolate the native trim roots on the quadric"};
          }
        }
        if (c.kind == CurveKind::Line) {
          const auto analytic = cone_profile ?
              intersect_line_cone(c, e, *cone_profile, plane.origin, &error) :
              intersect_line_quadric(c, e, plane, &error);
          if (!analytic) throw Failure{BoundaryPlaneStatus::Unresolved,error};
          hits = *analytic;
        }
        else if (regular_roots) {
          for (const auto &root : *regular_roots) {
            const auto [lo, hi] = root.parameter;
            const double parameter = root.representative;
            const Vec3 point = evaluate(c, parameter);
            const auto bounds = bound_curve(c, lo, hi);
            Vec3 error;
            if (bounds && finite(point)) {
              for (int axis = 0; axis < 3; ++axis) {
                error[axis] = std::max(std::abs(bounds->min[axis] - point[axis]),
                                       std::abs(bounds->max[axis] - point[axis]));
              }
            }
            if (!bounds || !finite(point) || std::hypot(error.x, error.y, error.z) > t.distance / 2)
            {
              throw Failure{BoundaryPlaneStatus::Unresolved,
                            "Spline root exceeds its spatial attachment tolerance"};
            }
            hits.parameters.push_back(parameter);
          }
          if (e.end < e.start) {
            std::reverse(hits.parameters.begin(), hits.parameters.end());
          }
          hits.state = hits.parameters.empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
        }
        else if (c.kind == CurveKind::Conic || c.kind == CurveKind::RationalQuadratic || c.kind == CurveKind::BSpline) {
          if (result.conic_visits == options.max_conic_visits)
            throw Failure{BoundaryPlaneStatus::Limit,"Quadric boundary query exhausted shared Conic work"};
          const ConicQuadricOptions remaining{t.distance,options.max_conic_visits-result.conic_visits,4};
          const auto analytic = c.kind == CurveKind::Conic ? intersect_conic_quadric(c,e,plane,remaining,&error) :
              c.kind == CurveKind::RationalQuadratic ? intersect_rational_quadratic_quadric(c,e,plane,remaining,&error) :
              intersect_bspline_quadric(c,e,plane,{t.distance,remaining.max_visits,
                  std::min(size_t(131072),std::max(size_t(1),options.max_events-result.events.size())),4096},&error);
          if (!analytic) throw Failure{BoundaryPlaneStatus::Unresolved,error};
          result.conic_visits += analytic->visited;
          if (analytic->limited) throw Failure{BoundaryPlaneStatus::Limit,error};
          hits = analytic->intersection;
          for (const auto &root : analytic->conic_brackets) {
            conic_intervals.push_back({root.lower, root.upper});
          }
          if (allow_conic_tangencies && c.kind == CurveKind::Conic &&
              hits.state == EdgePlaneState::Uncertain)
          {
            size_t work = options.max_conic_visits - result.conic_visits;
            const auto roots = detail::bounded_conic_cylinder_tangencies(c, e, plane, t.distance, work);
            result.conic_visits = options.max_conic_visits - work;
            if (roots) {
              hits.state = roots->empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
              hits.tangent = !roots->empty();
              for (const auto &[parameter, lower, upper] : *roots) {
                hits.parameters.push_back(parameter);
                tangent_intervals.push_back({lower, upper});
              }
            }
          }
        }
        else
          throw Failure{BoundaryPlaneStatus::Unresolved,
                        "Quadric boundary discovery requires native Line, Conic or rational quadratic edges"};
      }
      else if (c.kind == CurveKind::BSpline) {
        if (result.spline_visits >= options.max_spline_visits ||
            result.spline_coefficient_updates >= options.max_spline_coefficient_updates)
        {
          throw Failure{BoundaryPlaneStatus::Limit,"Native boundary query exhausted its shared spline budget"};
        }
        const SplinePlaneOptions remaining{t.distance,
            options.max_spline_visits-result.spline_visits,
            options.max_spline_coefficient_updates-result.spline_coefficient_updates};
        const auto spline = intersect_spline_plane(c,e,plane,remaining);
        result.spline_visits += spline.visited;
        result.spline_coefficient_updates += spline.coefficient_updates;
        if (spline.status != SplinePlaneStatus::Complete) {
          const auto state = spline.status == SplinePlaneStatus::Limit ? BoundaryPlaneStatus::Limit :
              spline.status == SplinePlaneStatus::InvalidInput ? BoundaryPlaneStatus::InvalidInput :
                                                               BoundaryPlaneStatus::Unresolved;
          throw Failure{state,spline.message};
        }
        hits = spline.intersection;
        if (const auto endpoint = represented_spline_split(
                source, e, c, plane, hits, options, result))
        {
          hits.state = EdgePlaneState::Points;
          hits.parameters = {*endpoint};
        }
        else if (plane.id && surface(source, plane.id) == &plane &&
            c.spline->degree <= detail::max_exact_spline_degree &&
            std::any_of(spline.roots.begin(), spline.roots.end(),
                        [](const SplinePlaneRoot &root) { return root.lower != root.upper; }) &&
            result.spline_visits < options.max_spline_visits &&
            result.spline_coefficient_updates < options.max_spline_coefficient_updates)
        {
          const auto nearest = intersect_spline_plane(
              c, e, plane, {t.distance, options.max_spline_visits - result.spline_visits,
                            options.max_spline_coefficient_updates - result.spline_coefficient_updates,
                            true});
          result.spline_visits += nearest.visited;
          result.spline_coefficient_updates += nearest.coefficient_updates;
          if (nearest.status == SplinePlaneStatus::Complete) {
            for (const auto &root : nearest.roots) {
              auto point = root.lower == root.upper ?
                  std::optional(evaluate(c, root.parameter)) :
                  detail::represented_spline_plane_root(c, plane, root, t.distance);
              const bool canonical = !point;
              if (canonical) {
                size_t remaining = options.max_spline_coefficient_updates - result.spline_coefficient_updates;
                point = detail::canonical_affine_spline_plane_root(c, plane, root, t.distance, remaining);
                result.spline_coefficient_updates = options.max_spline_coefficient_updates - remaining;
              }
              if (!point) break;
              certified_spline_points.push_back(*point);
              canonical_spline_points.push_back(canonical);
            }
            if (certified_spline_points.size() == nearest.roots.size()) {
              hits = nearest.intersection;
              certified_spline_roots = nearest.roots;
            }
          }
        }
      }
      else {
        // The analytic intersector needs this one support only. Avoid rescanning
        // the entire source curve table for each already indexed boundary edge.
        Model lookup;
        lookup.curves.push_back(c);
        const auto analytic = intersect_edge_plane(lookup,e,plane,t,&error,true);
        if (!analytic) throw Failure{BoundaryPlaneStatus::Unresolved,error};
        hits = *analytic;
      }
      const auto needs_mapped_endpoints = [&]() {
        const Surface &support = *surface(source, face_index.at(faces.front())->surface);
        for (int end = 0; end < 2; ++end) {
          const double parameter = end == 0 ? e.start : e.end;
          Curve point;
          point.origin = vertex(source, e.vertices[end])->position;
          if (!detail::exact_curve_point(c, parameter, point.origin, [] {}) ||
              detail::exact::line_plane_sign(support, point, 0) != 0 ||
              detail::exact::line_plane_sign(plane, point, 0) != 0)
          {
            return true;
          }
        }
        return false;
      };
      if (rims && c.kind == CurveKind::Line && t.distance > 0 && options.max_junction_visits &&
          (hits.state == EdgePlaneState::Uncertain ||
           (hits.state == EdgePlaneState::Coincident && needs_mapped_endpoints())))
      {
        if (!rim_owners) {
          rim_owners.emplace();
          for (const Face &f : source.faces) {
            visit_rim();
            const auto collect = [&](const std::vector<Coedge> &loop) {
              for (const Coedge &use : loop) {
                visit_rim();
                if (edge_ids.contains(use.edge)) {
                  RimOwners &entry = (*rim_owners)[use.edge];
                  if (entry.count < entry.uses.size()) {
                    entry.uses[entry.count] = {&f, &use};
                  }
                  ++entry.count;
                }
              }
            };
            collect(f.outer);
            for (const auto &hole : f.holes) {
              collect(hole);
            }
          }
        }
        visit_rim();
        if (mapped_planar_rim(source, e, c, plane, rim_owners->at(id), t.distance / 16)) {
          hits = {};
          hits.state = EdgePlaneState::Coincident;
          rims->rims.insert(id);
        }
      }
      if (hits.state == EdgePlaneState::Uncertain) {
        throw Failure{BoundaryPlaneStatus::Unresolved,"Native face boundary has an unresolved support contact"};
      }
      if (hits.state == EdgePlaneState::Coincident) result.coincident_edges.push_back(id);
      std::optional<Vec3> affine_corner;
      if (!quadric && c.spline && hits.state != EdgePlaneState::Coincident &&
          hits.parameters.size() <= 1 && !hits.tangent)
      {
        if (rims) {
          visit_rim();
        }
        if (const auto carrier = detail::affine_spline_carrier(c)) {
          const auto point = detail::original_line_plane_position(*carrier, plane);
          const Edge unit_trim{0, 0, {}, 0, 1};
          if (point && detail::exact::line_plane_sign(plane, {0, CurveKind::Line, *point}, 0) == 0 &&
              detail::exact_line_point_parameter(*carrier, unit_trim, *point, t.distance))
          {
            // An earlier split can store the exact affine crossing as a vertex
            // even though converting the spline root back to a double shifts t.
            for (int end : {0, 1}) {
              const double parameter = end ? e.end : e.start;
              if (vertex(source, e.vertices[end])->position != *point) {
                continue;
              }
              const auto bounds = bound_curve(
                  c, parameter, hits.parameters.empty() ? parameter : hits.parameters.front());
              const double roundoff = 256 * std::numeric_limits<double>::epsilon() *
                                      std::max(1., length(*point));
              if (bounds && length(bounds->min - *point) + length(bounds->max - *point) <=
                                std::min(roundoff, t.distance / 16))
              {
                hits.state = EdgePlaneState::Points;
                hits.parameters = {parameter};
                affine_corner = point;
                certified_spline_roots.clear();
              }
              break;
            }
          }
        }
      }
      std::optional<std::pair<double, Vec3>> represented;
      if (rims && c.kind == CurveKind::Line && hits.parameters.size() == 1) {
        const double estimate = hits.parameters.front();
        if (std::min(e.start, e.end) < estimate && estimate < std::max(e.start, e.end)) {
          represented = detail::represented_line_plane_crossing(c, e, plane, estimate, t.distance);
          if (represented) {
            hits.parameters.front() = represented->first;
          }
        }
      }
      for (size_t i = 0; i < hits.parameters.size(); ++i) {
        const double parameter = hits.parameters[i];
        if (result.events.size() == options.max_events) {
          throw Failure{BoundaryPlaneStatus::Limit,"Native boundary query exhausted its event budget"};
        }
        const Vec3 position = affine_corner ? *affine_corner : represented ? represented->second :
                              certified_spline_roots.empty() ? evaluate(c, parameter) :
                                                               certified_spline_points[i];
        if (!finite(position)) {
          throw Failure{BoundaryPlaneStatus::Unresolved,"Native boundary root position exceeded coordinate range"};
        }
        const Id vertex = parameter == e.start ? e.vertices[0] :
                          parameter == e.end ? e.vertices[1] : 0;
        EdgeIntersectionParameter attachment{id, parameter, bool(represented)};
        if (!certified_spline_roots.empty()) {
          const auto &root = certified_spline_roots[i];
          if (root.lower != root.upper) {
            attachment.rounded_spline_root = RoundedSplinePlaneRoot{
                plane.id, root.lower, root.upper, canonical_spline_points[i]};
          }
        }
        result.events.push_back({Id(result.events.size()+1),position,{attachment},vertex});
      }
      result.edges.push_back(
          {id, std::move(hits), std::move(tangent_intervals), std::move(conic_intervals)});
    }
    result.status = BoundaryPlaneStatus::Resolved;
    return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &exception) { result.status = BoundaryPlaneStatus::Unresolved; result.message = exception.what(); }
  result.edges.clear(); result.events.clear(); result.coincident_edges.clear();
  return result;
}
BoundaryPlaneIntersections intersect_face_boundaries_plane(
    const Model &source, std::span<const Id> faces, const Surface &plane,
    BoundaryPlaneOptions options)
{
  return intersect_face_boundaries_support(source,faces,plane,options,false);
}
BoundaryPlaneIntersections intersect_face_boundaries_quadric(
    const Model &source, std::span<const Id> faces, const Surface &quadric,
    BoundaryPlaneOptions options)
{
  return intersect_face_boundaries_support(source,faces,quadric,options,true);
}

BoundaryPlaneIntersections detail::intersect_regular_quadric_boundaries(
    const Model &source, Id face, const Surface &quadric, BoundaryPlaneOptions options,
    bool allow_conic_tangencies)
{
  return intersect_face_boundaries_support(
      source, std::array{face}, quadric, options, true, nullptr, true, allow_conic_tangencies);
}

BoundaryPlaneIntersections detail::intersect_planar_section_boundaries(
    const Model &source,
    Id face_id,
    const Surface &plane,
    BoundaryPlaneOptions options,
    std::set<Id> &mapped_rims,
    size_t &junction_visits)
{
  PlanarRimProof proof{mapped_rims, junction_visits};
  auto result = intersect_face_boundaries_support(
      source, std::array{face_id}, plane, options, false, &proof);
  if (result.status != BoundaryPlaneStatus::Resolved) {
    mapped_rims.clear();
  }
  return result;
}
}  // namespace blender::solid
