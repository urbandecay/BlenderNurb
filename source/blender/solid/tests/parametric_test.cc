/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parametric.hh"
#include "SOL_surface_search.hh"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>

using namespace blender::solid;
namespace {
void require(bool value, const char *message)
{
  if (!value) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}
void near(Vec3 a, Vec3 b, double tolerance = 1e-8)
{
  require(length(a - b) <= tolerance, "Geometry differs from independently expected value");
}
ParametricSurface native(Surface s, SurfaceDomain d = {{-2, -2}, {2, 2}},
                         std::vector<Curve> curves = {})
{
  s.id = 3;
  Model model;
  model.next_id = 4;
  model.surfaces.push_back(s);
  model.curves = std::move(curves);
  std::string error;
  auto result = parametric_surface(model, 3, d, &error);
  if (!result)
    std::cerr << error << '\n';
  require(bool(result), "Native surface adapter failed");
  // Factories must own the geometry, not retain dangling references to this model.
  model.surfaces.front().origin = {100, 200, 300};
  return *result;
}
void derivatives(const ParametricSurface &s, SurfaceUV uv)
{
  constexpr double h = 1e-6;
  const auto p = s.evaluate(uv);
  require(bool(p), "Surface evaluation failed");
  require(bool(s.bounds), "Surface is missing support bounds");
  SurfaceDomain region{{uv[0] - .05, uv[1] - .05}, {uv[0] + .05, uv[1] + .05}};
  const auto box = s.bounds(region);
  require(bool(box), "Surface subchart bounds failed");
  for (int i = 0; i <= 10; ++i)
    for (int j = 0; j <= 10; ++j) {
      const auto sample = s.evaluate({std::lerp(region.min[0], region.max[0], i / 10.),
                                      std::lerp(region.min[1], region.max[1], j / 10.)});
      require(bool(sample), "Bounds check sample failed");
      for (int k = 0; k < 3; ++k)
        require(sample->position[k] >= box->min[k] && sample->position[k] <= box->max[k],
                "A surface sample escaped its claimed conservative box");
    }
  for (int axis = 0; axis < 2; ++axis) {
    auto low = uv, high = uv;
    low[axis] -= h;
    high[axis] += h;
    const auto a = s.evaluate(low), b = s.evaluate(high);
    require(a && b, "Derivative finite difference evaluation failed");
    near((b->position - a->position) / (2 * h),
         axis == 0 ? p->u_derivative : p->v_derivative, 2e-8);
  }
  const auto inversion = invert_surface_point(s, p->position, {uv[0] + .01, uv[1] - .01});
  require(inversion.status == SurfaceSolveStatus::Converged,
          "General local inversion failed for a native or NURBS surface");
  near(s.evaluate(inversion.uv)->position, p->position, 1e-9);
}
void check_trace(const ParametricSurface &a, const ParametricSurface &b,
                 const SurfaceIntersectionTrace &trace, const SurfaceTraceOptions &o)
{
  require(trace.points.size() > 2, "Intersection branch was not traced");
  require(trace.points.size() <= o.max_points, "Trace exceeded its work budget");
  require(trace.max_residual <= o.distance_tolerance, "Trace exceeded residual budget");
  require(trace.max_midpoint_deviation <= o.chord_tolerance, "Trace exceeded midpoint budget");
  for (const auto &p : trace.points) {
    const auto av = a.evaluate(p.first), bv = b.evaluate(p.second);
    require(av && bv, "Trace point left one of its parameter domains");
    near(av->position, bv->position, o.distance_tolerance);
    near(p.position, av->position, 0);
  }
}
Surface plane(Vec3 origin = {}, Vec3 u = {1, 0, 0}, Vec3 v = {0, 1, 0})
{
  Surface s;
  s.origin = origin;
  s.u = u;
  s.v = v;
  return s;
}
}  // namespace

int main()
{
  constexpr double pi = std::numbers::pi;
  Surface s = plane({.1, -.2, .3}, {2, .3, .1}, {.2, 1, .4});
  derivatives(native(s), {.3, .2});
  Curve c{1, CurveKind::Conic, {}, {1, 0, 0}, {.3, 2, .1}};
  s = {};
  s.kind = SurfaceKind::Extrusion;
  s.curve = 1;
  s.start = .2;
  s.end = 2;
  s.u = {.1, .2, 3};
  derivatives(native(s, {{0, 0}, {1, 1}}, {c}), {.3, .4});
  s.kind = SurfaceKind::Cone;
  s.origin = {.2, .3, 4};
  derivatives(native(s, {{0, 0}, {2, 1}}, {c}), {.7, .4});
  s = {};
  s.kind = SurfaceKind::Cylinder;
  s.origin = {.2, -.1, .4};
  s.u = {1, .2, .1};
  s.v = {.3, 2, .2};
  s.w = {.2, .1, 3};
  derivatives(native(s), {.6, .7});
  s.kind = SurfaceKind::Sphere;
  derivatives(native(s), {.6, .7});
  s = {};
  s.kind = SurfaceKind::Blend;
  s.u = {1, 0, 0};
  s.v = {0, 1, 0};
  s.blend = {{{0, .1, .2}, {.1, .2, .4}, {0, .3, -.2}, {.1, .2, .1}}};
  s.blend_cot = .3;
  derivatives(native(s), {.6, .7});
  Curve d{2, CurveKind::Cubic, {0, 0, 2}, {1, .1, .2}, {.1, .3, .4}, {.1, 0, 0}};
  s = {};
  s.kind = SurfaceKind::Ruled;
  s.curve = 1;
  s.other_curve = 2;
  s.reverse_first = true;
  derivatives(native(s, {{0, 0}, {1, 1}}, {c, d}), {.4, .7});

  SurfaceTraceOptions o;
  const auto xy = native(plane(), {{-1, -1}, {1, 1}});
  const auto yz = native(plane({}, {0, 1, 0}, {0, 0, 1}), {{-1, -1}, {1, 1}});
  SurfaceSearchOptions search_options;
  search_options.parameter_resolution = .25;
  auto automatic = search_surface_intersections(xy, yz, search_options);
  require(automatic.status == SurfaceSearchStatus::Partial && !automatic.seeds.empty() &&
          !automatic.traces.empty(), "Automatic regular-cut search found no plane intersection");
  require(automatic.processed_candidates == automatic.cover.pairs.size(),
          "Automatic plane search left candidates unprocessed without reporting a limit");
  for (const auto &seed : automatic.seeds)
    require(seed.candidate < automatic.cover.pairs.size() &&
            std::abs(seed.point.position.x) <= 1e-9 &&
            std::abs(seed.point.position.z) <= 1e-9,
            "Automatic search seed lost provenance or left its known intersection");
  const auto proposal = detail::find_surface_intersection_proposal(xy, yz, search_options);
  require(proposal.status == SurfaceSearchStatus::Partial && proposal.traces.size() == 1 &&
              proposal.processed_candidates < automatic.processed_candidates &&
              proposal.cover.status == SurfaceCandidateStatus::Unresolved &&
              proposal.cover.visited < automatic.cover.visited &&
              proposal.seeds.front().candidate == automatic.seeds.front().candidate &&
              proposal.traces.front().points.front().position ==
                  automatic.traces.front().points.front().position,
          "First proposal changed the original trace or finished the candidate cover");
  const auto far_plane = native(plane({0, 0, 5}), {{-1, -1}, {1, 1}});
  require(search_surface_intersections(xy, far_plane, search_options).status ==
              SurfaceSearchStatus::Separated, "Automatic search did not prove separated charts");
  const auto coincident = search_surface_intersections(xy, xy, search_options);
  require(coincident.status == SurfaceSearchStatus::Unresolved && coincident.seeds.empty() &&
          !coincident.unresolved.empty(), "Coincident charts were falsely solved or excluded");
  search_options.max_corrections = 1;
  require(search_surface_intersections(xy, yz, search_options).status == SurfaceSearchStatus::Limit,
          "Automatic correction budget was not enforced");
  search_options.max_corrections = 32768;
  const auto separated = surface_candidates(xy, far_plane);
  require(separated.status == SurfaceCandidateStatus::Complete && separated.pairs.empty() &&
              separated.visited == 1, "Broad phase did not exclude separated supports");
  const auto candidates = surface_candidates(xy, yz, .25);
  require(candidates.status == SurfaceCandidateStatus::Complete && !candidates.pairs.empty(),
          "Broad phase discarded a true plane intersection");
  const auto touching = native(plane({2, 0, 0}), {{-1, -1}, {1, 1}});
  const auto contact = surface_candidates(xy, touching, 1);
  require(contact.status == SurfaceCandidateStatus::Complete && !contact.pairs.empty(),
          "Touching chart boundaries were incorrectly pruned");
  // Every known intersection occurrence must survive in the parameter-pair cover.
  for (double y : {-1., -.731, -.1, 0., .31, .99, 1.}) {
    bool covered = false;
    for (const auto &pair : candidates.pairs)
      covered |= pair.first.min[0] <= 0 && pair.first.max[0] >= 0 &&
                 pair.first.min[1] <= y && pair.first.max[1] >= y &&
                 pair.second.min[0] <= y && pair.second.max[0] >= y &&
                 pair.second.min[1] <= 0 && pair.second.max[1] >= 0;
    require(covered, "Conservative candidate cover missed a known intersection");
  }
  require(surface_candidates(xy, yz, .01, 1e-9, 1).status == SurfaceCandidateStatus::Limit,
          "Candidate work exhaustion was mistaken for separation");
  auto unbounded = xy;
  unbounded.bounds = {};
  require(surface_candidates(unbounded, yz).status == SurfaceCandidateStatus::InvalidInput,
          "Missing bounds were mistaken for separation");
  auto failing_bounds = xy;
  failing_bounds.bounds = [](SurfaceDomain) -> std::optional<SurfaceBounds> { return {}; };
  require(surface_candidates(failing_bounds, yz).status == SurfaceCandidateStatus::Unresolved,
          "Failed bounds were mistaken for separation");
  const auto corrected = correct_surface_intersection(xy, yz, {.03, .1}, {.2, -.02}, o);
  require(corrected.status == SurfaceSolveStatus::Converged && corrected.point,
          "General seed correction failed for two planes");
  require(std::abs(corrected.point->position.x) < 1e-9 &&
          std::abs(corrected.point->position.z) < 1e-9,
          "Corrected plane intersection left its known line");
  const auto straight = trace_surface_intersection(xy, yz, {.03, .1}, {.2, -.02}, o);
  require(straight.end == SurfaceTraceEnd::Boundary, "Plane branch did not reach both boundaries");
  check_trace(xy, yz, straight, o);
  require(std::abs(straight.points.front().position.y +
                   straight.points.back().position.y) < 1e-9 &&
          std::abs(std::abs(straight.points.front().position.y) - 1) < 1e-9,
          "Plane boundary endpoints are incorrect");

  s = {};
  s.kind = SurfaceKind::Sphere;
  s.u = {1, 0, 0}; s.v = {0, 1, 0}; s.w = {0, 0, 1};
  const auto sphere = native(s, {{-pi, -pi / 2}, {pi, pi / 2}});
  require(invert_surface_point(sphere, {0, 0, 1}, {0, pi / 2}).status ==
              SurfaceSolveStatus::Singular,
          "Singular pole chart incorrectly certified as unique UV coordinates");
  const auto section_plane = native(plane({.2, 0, 0}, {0, 1, 0}, {0, 0, 1}));
  const auto circle = trace_surface_intersection(
      sphere, section_plane, {0, std::acos(.2)}, {0, std::sqrt(.96)}, o);
  automatic = search_surface_intersections(sphere, section_plane, search_options);
  require(automatic.status == SurfaceSearchStatus::Partial && !automatic.seeds.empty(),
          "Automatic search failed to find an interior closed sphere section");
  bool found_loop = false;
  for (const auto &trace : automatic.traces)
    found_loop |= trace.end == SurfaceTraceEnd::Closed;
  require(found_loop, "Automatic search never traced its closed regular branch");
  require(circle.end == SurfaceTraceEnd::Closed, "Sphere section did not close its regular loop");
  check_trace(sphere, section_plane, circle, o);
  near(circle.points.front().position, circle.points.back().position, 0);
  for (const auto &p : circle.points) {
    require(std::abs(p.position.x - .2) <= 1e-9, "Sphere section left its cutting plane");
    require(std::abs(dot(p.position, p.position) - 1) <= 1e-9, "Section left its sphere");
  }
  // A loop smaller than max_step must close once rather than tracing several laps.
  const double small_x = .9998, small_radius = std::sqrt(1 - small_x * small_x);
  const auto small_plane = native(plane({small_x, 0, 0}, {0, 1, 0}, {0, 0, 1}));
  const auto small_loop = trace_surface_intersection(
      sphere, small_plane, {0, std::acos(small_x)}, {0, small_radius}, o);
  require(small_loop.end == SurfaceTraceEnd::Closed, "Small regular loop did not close");
  check_trace(sphere, small_plane, small_loop, o);
  double perimeter = 0;
  for (size_t i = 1; i < small_loop.points.size(); ++i)
    perimeter += length(small_loop.points[i].position - small_loop.points[i - 1].position);
  require(perimeter > .98 * 2 * pi * small_radius && perimeter < 1.01 * 2 * pi * small_radius,
          "Closed tracing missed or duplicated a lap");
  const auto tangent_plane = native(plane({1, 0, 0}, {0, 1, 0}, {0, 0, 1}));
  require(trace_surface_intersection(sphere, tangent_plane, {0, 0}, {0, 0}, o).end ==
              SurfaceTraceEnd::Singular, "Tangency falsely reported as a regular branch");

  s.kind = SurfaceKind::Cylinder;
  const auto cylinder = native(s, {{.1, -2}, {3, 2}});
  s.origin = {0, 0, .3};
  s.u = {0, 1.3, 0}; s.v = {0, 0, 1.3}; s.w = {1, 0, 0};
  const auto transverse = native(s, {{0, -2}, {pi, 2}});
  const double cy = std::sin(.5), cz = std::sqrt(1.69 - cy * cy);
  const auto curved = trace_surface_intersection(
      cylinder, transverse, {.5, .3 + cz}, {std::atan2(cz, cy), std::cos(.5)}, o);
  require(curved.end == SurfaceTraceEnd::Boundary,
          "General tracer failed for nonparallel curved supports");
  check_trace(cylinder, transverse, curved, o);
  for (const auto &p : curved.points)
    require(std::abs(p.position.x * p.position.x + p.position.y * p.position.y - 1) < 1e-9 &&
            std::abs(p.position.y * p.position.y +
                     (p.position.z - .3) * (p.position.z - .3) - 1.69) < 3e-9,
            "Curved intersection left independently known implicit surfaces");

  RationalBSplineSurface saddle{1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
      {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 1}}, {1, 1, 1, 1}};
  RationalBSplineSurface flat = saddle;
  for (Vec3 &p : flat.poles)
    p.z = .2;
  auto nurbs = parametric_surface(saddle), nurbs_flat = parametric_surface(flat);
  require(nurbs && nurbs_flat, "NURBS adapters failed");
  derivatives(*nurbs, {.4, .6});
  saddle.poles.clear();
  const auto hyperbola = trace_surface_intersection(*nurbs, *nurbs_flat, {.5, .4}, {.5, .4}, o);
  require(hyperbola.end == SurfaceTraceEnd::Boundary, "NURBS/NURBS branch failed");
  check_trace(*nurbs, *nurbs_flat, hyperbola, o);
  for (const auto &p : hyperbola.points)
    require(std::abs(p.position.x * p.position.y - .2) <= 1e-9,
            "NURBS intersection disagrees with known hyperbola");
  require(std::abs(std::max(hyperbola.points.front().position.x,
                           hyperbola.points.front().position.y) - 1) < 1e-9 &&
          std::abs(std::max(hyperbola.points.back().position.x,
                           hyperbola.points.back().position.y) - 1) < 1e-9,
          "NURBS branch endpoints did not reach chart boundaries");

  // Large unequal knot domains must not affect geometric correction/tracing.
  flat.u_knots = {1000, 1000, 1002, 1002};
  flat.v_knots = {-20000, -20000, -10000, -10000};
  const auto rescaled = parametric_surface(flat);
  require(bool(rescaled), "Rescaled knot domain failed");
  const auto scale_trace = trace_surface_intersection(*nurbs, *rescaled,
                                                     {.5, .4}, {1001, -16000}, o);
  require(scale_trace.end == SurfaceTraceEnd::Boundary, "Knot scaling changed trace termination");
  check_trace(*nurbs, *rescaled, scale_trace, o);
  require(scale_trace.points.size() == hyperbola.points.size(), "Knot scaling changed tracing");

  // A genuinely rational (nonunit weights) cylindrical NURBS patch, not a polygonal fit.
  const double root_half = std::sqrt(.5);
  RationalBSplineSurface rational{2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
      {{1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {1, 0, 2}, {1, 1, 2}, {0, 1, 2}},
      {1, root_half, 1, 1, root_half, 1}};
  const auto rational_patch = parametric_surface(rational);
  require(bool(rational_patch), "Rational patch adapter failed");
  derivatives(*rational_patch, {.4, .6});
  const auto rational_plane = native(plane({.5, 0, 0}, {0, 1, 0}, {0, 0, 1}), {{0, 0}, {1, 2}});
  const auto rational_trace = trace_surface_intersection(
      *rational_patch, rational_plane, {.66, .5}, {std::sqrt(.75), 1}, o);
  require(rational_trace.end == SurfaceTraceEnd::Boundary, "Rational NURBS/plane trace failed");
  check_trace(*rational_patch, rational_plane, rational_trace, o);
  for (const auto &p : rational_trace.points)
    near({p.position.x, p.position.y, 0}, {.5, std::sqrt(.75), 0}, 2e-9);

  const auto support = bspline_surface(rational);
  require(bool(support), "Could not store rational patch for automatic search");
  const auto recorded_patch = native(*support, {{0,0},{1,1}});
  const auto found = search_surface_intersections(recorded_patch, rational_plane, search_options);
  require(found.status == SurfaceSearchStatus::Partial && !found.seeds.empty(),
          "Automatic search could not find the stored spline/plane intersection");
  bool traced = false;
  for (const auto &branch : found.traces) {
    if (branch.end == SurfaceTraceEnd::Boundary) {
      traced = true;
      check_trace(recorded_patch, rational_plane, branch, search_options.tracing);
      for (const auto &p : branch.points) {
        near({p.position.x,p.position.y,0}, {.5,std::sqrt(.75),0}, 2e-9);
      }
    }
  }
  require(traced, "Automatic search did not trace the regular spline branch");

  // The whole quarter-cylinder control net overlaps x=.5. This narrow
  // chart lies entirely to its right even though the active poles are unchanged.
  const auto subchart = native(*support, {{0,.25},{.125,.75}});
  const auto narrow = subchart.bounds(subchart.domain);
  require(narrow && narrow->min.x > .5 && narrow->min.z > 0 && narrow->max.z < 2,
          "Bounds stayed at the whole control net inside one spline span");
  RationalBSplineSurface rescaled_rational = rational;
  rescaled_rational.u_knots = {-5, -5, -5, -1, -1, -1};
  rescaled_rational.v_knots = {2, 2, 18, 18};
  const SurfaceDomain narrow_rational{{-4.25, 6}, {-4, 10}};
  const auto restricted = detail::bound_small_bezier_patch_hull(rescaled_rational,
                                                                narrow_rational);
  require(restricted && restricted->min.x > .5 && restricted->max.x < 1 &&
              restricted->min.z > 0 && restricted->max.z < 2,
          "Restricted rational control net did not tighten the original patch bounds");
  for (int u = 0; u <= 8; ++u) {
    for (int v = 0; v <= 8; ++v) {
      const auto p = evaluate_spline(
          rescaled_rational,
          std::lerp(narrow_rational.min[0], narrow_rational.max[0], u / 8.),
          std::lerp(narrow_rational.min[1], narrow_rational.max[1], v / 8.));
      require(bool(p), "Could not sample the rescaled rational patch");
      for (int axis = 0; axis < 3; ++axis) {
        require(restricted->min[axis] <= p->position[axis] &&
                    p->position[axis] <= restricted->max[axis],
                "Sample escaped the restricted rational control net");
      }
    }
  }
  auto one_box = search_options;
  one_box.max_box_visits = 1;
  const auto rejected = search_surface_intersections(subchart, rational_plane, one_box);
  require(rejected.status == SurfaceSearchStatus::Separated && rejected.cover.visited == 1 &&
              rejected.corrections == 0,
          "Search could not exclude disjoint spline subcharts before seed trials");
  const auto quarter_cylinder_contact = native(plane({1,0,0},{0,1,0},{0,0,1}), {{0,0},{1,2}});
  require(search_surface_intersections(subchart, quarter_cylinder_contact, one_box).status ==
              SurfaceSearchStatus::Limit,
          "Refined bounds excluded a boundary contact");

  // A nonclamped surface with a repeated active endpoint and two interior
  // spans must enclose samples before, at and after the internal knot.
  const RationalBSplineSurface stretched{2,1,{-2,-1,0,1,2,2,3},{-2,-2,3,3},4,2,
      {{0,0,0},{1,0,.25},{1,2,.5},{0,2,1},
       {0,0,2},{1,0,2.5},{1,2,3},{0,2,3.5}},
      {1,.4,2,1,.5,1,.8,2}};
  for (const SurfaceDomain d : {SurfaceDomain{{0,-2},{1,3}},
                                SurfaceDomain{{1,-2},{2,3}},
                                SurfaceDomain{{.75,-.5},{1.25,2}},
                                SurfaceDomain{{1.75,0},{2,1.5}}}) {
    const auto box = bound_surface(stretched,d);
    require(bool(box), "Multi-span rational chart could not be bounded");
    for (int i = 0; i <= 12; ++i) {
      for (int j = 0; j <= 12; ++j) {
        const auto p = evaluate_spline(
            stretched,std::lerp(d.min[0],d.max[0],i/12.),std::lerp(d.min[1],d.max[1],j/12.));
        require(bool(p), "Failed to evaluate bounded rational chart");
        for (int axis = 0; axis < 3; ++axis) {
          require(p->position[axis] >= box->min[axis] && p->position[axis] <= box->max[axis],
                  "Multi-span rational sample escaped its bounds");
        }
      }
    }
  }

  require(correct_surface_intersection(xy, xy, {0, 0}, {0, 0}).status ==
              SurfaceSolveStatus::Singular, "Coincident supports falsely accepted as a curve");
  require(invert_surface_point(xy, {0, 0, .1}, {0, 0}).status ==
              SurfaceSolveStatus::NoConvergence,
          "Off-surface stationary point incorrectly certified as on the support");
  require(trace_surface_intersection(xy, yz, {2, 0}, {0, 0}).end ==
              SurfaceTraceEnd::InvalidInput, "Out-of-domain seed accepted");
  ParametricSurface invalid = xy;
  invalid.domain.max[0] = invalid.domain.min[0];
  require(trace_surface_intersection(invalid, yz, {0, 0}, {0, 0}).end ==
              SurfaceTraceEnd::InvalidInput, "Degenerate chart accepted");
  o.max_points = 3;
  const auto limited = trace_surface_intersection(xy, yz, {0, 0}, {0, 0}, o);
  require(limited.end == SurfaceTraceEnd::Limit && limited.points.size() <= 3,
          "Trace point budget did not stop work explicitly");
  o.distance_tolerance = std::numeric_limits<double>::quiet_NaN();
  require(trace_surface_intersection(xy, yz, {0, 0}, {0, 0}, o).end ==
              SurfaceTraceEnd::InvalidInput, "Nonfinite tolerance accepted");
  std::cout << "General parametric surface intersection tests passed\n";
}
