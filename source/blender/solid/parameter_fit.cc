/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parameter_curves.hh"
#include "cone_chart.hh"
#include "id_index.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <stdexcept>

namespace blender::solid {
namespace {
struct Failure { ParameterCurveStatus status; const char *message; };
struct Sample { Vec3 point, derivative; };
bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
double chart_rounding(const SurfaceDomain &chart, int axis)
{
  return 128 * std::numeric_limits<double>::epsilon() *
         std::max({1., std::abs(chart.min[axis]), std::abs(chart.max[axis])});
}

bool in_chart(const Curve &c, double a, double b, SurfaceDomain chart)
{
  const auto bounds = bound_curve(c,a,b);
  if (!bounds) return false;
  for (int axis = 0; axis < 2; ++axis) {
    const double margin = chart_rounding(chart, axis);
    if (bounds->min[axis] < chart.min[axis]-margin || bounds->max[axis] > chart.max[axis]+margin)
      return false;
  }
  return true;
}

bool prove_projected_chart(const Curve &map,
                           const Edge &edge,
                           const SurfaceDomain &chart,
                           size_t max_visits,
                           size_t &visits)
{
  const auto [low, high] = std::minmax(edge.start, edge.end);
  std::vector<std::array<double, 2>> pending{{low, high}};
  while (!pending.empty()) {
    if (visits == max_visits) {
      throw Failure{ParameterCurveStatus::Limit, "Projected chart verification exhausted its work"};
    }
    ++visits;
    const auto [a, b] = pending.back();
    pending.pop_back();
    const auto bounds = bound_curve(map, a, b);
    if (!bounds) {
      return false;
    }
    bool inside = true;
    for (int axis = 0; axis < 2; ++axis) {
      const double margin = chart_rounding(chart, axis);
      const double lower = chart.min[axis] - margin, upper = chart.max[axis] + margin;
      if (bounds->max[axis] < lower || bounds->min[axis] > upper) {
        return false;
      }
      inside &= bounds->min[axis] >= lower && bounds->max[axis] <= upper;
    }
    if (!inside) {
      const double middle = std::midpoint(a, b);
      if (!(a < middle && middle < b)) {
        return false;
      }
      pending.push_back({middle, b});
      pending.push_back({a, middle});
    }
  }
  return true;
}

Curve bezier_curve(double a, double b, const Sample &first, const Sample &last)
{
  const double step = (b-a)/3;
  const auto curve = bspline_curve({3,{a,a,a,a,b,b,b,b},
      {first.point,first.point+first.derivative*step,
       last.point-last.derivative*step,last.point},{1,1,1,1}});
  if (!curve) throw Failure{ParameterCurveStatus::Unresolved,"Invalid UV candidate span"};
  return *curve;
}
}  // namespace

ParameterCurveFit fit_parameter_curve(const Curve &spatial, const Edge &edge,
                                      const Surface &surface, SurfaceDomain chart,
                                      ParameterCurveFitOptions options,
                                      const Curve *profile)
{
  ParameterCurveFit result;
  try {
    if (!std::isfinite(options.tolerance) || options.tolerance <= 0 ||
        !options.max_segments || options.max_segments > 4096 || !options.max_visits ||
        options.max_visits > 1048576)
      throw Failure{ParameterCurveStatus::InvalidInput,"Invalid UV fitting policy"};
    for (int axis = 0; axis < 2; ++axis)
      if (!std::isfinite(chart.min[axis]) || !std::isfinite(chart.max[axis]) ||
          !std::isfinite(chart.max[axis]-chart.min[axis]) || chart.min[axis] >= chart.max[axis])
        throw Failure{ParameterCurveStatus::InvalidInput,"Invalid UV fitting chart"};
    const bool conical = surface.kind == SurfaceKind::Cone;
    if (surface.kind != SurfaceKind::Plane && surface.kind != SurfaceKind::Cylinder &&
        surface.kind != SurfaceKind::Sphere && !conical)
      throw Failure{ParameterCurveStatus::Unresolved,"UV fitting does not support this surface family"};
    if (conical && (!profile || profile->kind != CurveKind::Conic)) {
      throw Failure{ParameterCurveStatus::InvalidInput, "Cone UV fitting requires its elliptic carrier"};
    }
    const bool planar = surface.kind == SurfaceKind::Plane;
    constexpr double pi = std::numbers::pi;
    if (!planar && (chart.max[0]-chart.min[0] >= 2*pi-1e-10 ||
        std::max(std::abs(chart.min[0]),std::abs(chart.max[0])) > 1000000 ||
        (conical && chart.max[1] >= 1) ||
        (surface.kind == SurfaceKind::Sphere &&
         (chart.min[1] <= -pi/2+1e-10 || chart.max[1] >= pi/2-1e-10))))
      throw Failure{ParameterCurveStatus::Unresolved,"UV fitting requires a regular bounded chart"};
    // Validate support/domain definitions without requiring existing face UV data.
    Model check; check.next_id = 6;
    Curve c = spatial; c.id = 1;
    Surface s = surface; s.id = 4; s.curve = 0; s.other_curve = 0;
    check.curves = {c}; check.surfaces = {s};
    if (conical) {
      Curve carrier = *profile;
      carrier.id = check.next_id++;
      check.curves.push_back(carrier);
      s.curve = check.surfaces.front().curve = carrier.id;
    }
    check.vertices = {{2,evaluate(c,edge.start)},{3,evaluate(c,edge.end)}};
    check.edges = {{5,1,{2,3},edge.start,edge.end}};
    std::string message;
    if (!validate_source(check,&message))
      throw Failure{ParameterCurveStatus::InvalidInput,"Invalid spatial curve, support or parameter domain"};
    if (planar) {
      auto uv = planar_parameter_curve(c,edge,s,options.tolerance,&message);
      if (!uv || !prove_projected_chart(*uv, edge, chart, options.max_visits, result.visited))
        throw Failure{ParameterCurveStatus::Unresolved,"Planar edge cannot be projected inside the requested chart"};
      result.status = ParameterCurveStatus::Verified; result.curve = std::move(uv);
      result.segments = 1;
      return result;
    }
    Vec3 x, y, z;
    if (conical) {
      const auto frame = detail::ConeFrame::from(*profile, s.origin);
      if (!frame) {
        throw Failure{ParameterCurveStatus::Unresolved, "UV fitting cannot invert the cone frame"};
      }
      x = frame->x;
      y = frame->y;
      z = frame->z;
    }
    else {
      const double determinant = dot(s.u,cross(s.v,s.w));
      if (!std::isfinite(determinant) || std::abs(determinant) <=
          64*std::numeric_limits<double>::epsilon()*length(s.u)*length(s.v)*length(s.w))
        throw Failure{ParameterCurveStatus::Unresolved,"UV fitting cannot invert the surface frame"};
      x = cross(s.v,s.w)/determinant;
      y = cross(s.w,s.u)/determinant;
      z = cross(s.u,s.v)/determinant;
    }
    const double angle_center = chart.min[0]+(chart.max[0]-chart.min[0])/2;
    auto sample = [&](double t, double toward) {
      const Vec3 p = evaluate(c,t), delta = p-s.origin;
      const Vec3 q{dot(delta,x),dot(delta,y),dot(delta,z)};
      // One-sided samples respect original spline knots with unequal derivatives.
      const double derivative_parameter = c.kind == CurveKind::BSpline ? std::nextafter(t,toward) : t;
      const Vec3 tangent_world = tangent(c,derivative_parameter);
      const Vec3 d{dot(tangent_world,x),dot(tangent_world,y),dot(tangent_world,z)};
      const double radial = std::hypot(q.x,q.y);
      if (!finite(q) || !finite(d) || radial <= 64*std::numeric_limits<double>::epsilon()*
                                                    std::max(1.,length(q)))
        throw Failure{ParameterCurveStatus::Unresolved,"UV fitting reached an unresolved angular coordinate"};
      double u = std::atan2(q.y,q.x);
      u += 2*pi*std::round((angle_center-u)/(2*pi));
      double v = q.z, dv = d.z;
      const double du = (q.x*d.y-q.y*d.x)/(radial*radial);
      if (conical) {
        v = 1 - q.z;
        dv = -d.z;
      }
      else if (s.kind == SurfaceKind::Sphere) {
        v = std::atan2(q.z,radial);
        const double dr = (q.x*d.x+q.y*d.y)/radial;
        dv = (radial*d.z-q.z*dr)/(radial*radial+q.z*q.z);
      }
      const Vec3 reconstructed = conical ? evaluate_cone(s, *profile, u, v) :
          s.kind == SurfaceKind::Cylinder ?
              s.origin+s.u*std::cos(u)+s.v*std::sin(u)+s.w*v :
              evaluate_sphere_chart(s, {u, v}).position;
      const Sample value{{u,v,0},{du,dv,0}};
      if (!finite(value.point) || !finite(value.derivative) ||
          length(p-reconstructed) > options.tolerance)
        throw Failure{ParameterCurveStatus::Unresolved,"Spatial edge cannot be mapped at the requested tolerance"};
      for (int axis = 0; axis < 2; ++axis) {
        const double margin = 128*std::numeric_limits<double>::epsilon()*
            std::max({1.,std::abs(chart.min[axis]),std::abs(chart.max[axis])});
        if (value.point[axis] < chart.min[axis]-margin || value.point[axis] > chart.max[axis]+margin)
          throw Failure{ParameterCurveStatus::Unresolved,"Spatial edge leaves the requested UV chart"};
      }
      return value;
    };
    const double low = std::min(edge.start,edge.end), high = std::max(edge.start,edge.end);
    std::vector<double> breaks{low,high};
    if (c.kind == CurveKind::BSpline) {
      double previous = low;
      for (double knot : c.spline->knots)
        if (knot > low && knot < high && knot != previous) {
          if (breaks.size() >= options.max_segments+1)
            throw Failure{ParameterCurveStatus::Limit,"Source knots exceed the UV fitting span budget"};
          breaks.push_back(knot); previous = knot;
        }
    }
    std::sort(breaks.begin(),breaks.end());
    breaks.erase(std::unique(breaks.begin(),breaks.end()),breaks.end());
    if (breaks.size()-1 > options.max_segments)
      throw Failure{ParameterCurveStatus::Limit,"Source knot spans exceed the UV fitting budget"};
    struct Span { double a,b; Curve curve; };
    std::vector<std::pair<double,double>> pending;
    std::vector<Span> accepted;
    for (size_t i = 1; i < breaks.size(); ++i) pending.emplace_back(breaks[i-1],breaks[i]);
    auto verify = [&](const Curve &uv, double a, double b, size_t maximum) {
      if (result.visited == options.max_visits)
        throw Failure{ParameterCurveStatus::Limit,"UV fitting exhausted its verification budget"};
      Edge interval = edge; interval.start = a; interval.end = b;
      const auto checked = check_parameter_curve(c,uv,s,interval,options.tolerance,
          conical ? profile : nullptr,nullptr,
          std::min(maximum,options.max_visits-result.visited));
      result.visited += checked.visited;
      return checked;
    };
    const Sample first = sample(low,high), last = sample(high,low);
    const Vec3 slope = (last.point-first.point)*(1/(high-low));
    if (finite(slope) && length(slope) > 0) {
      const Curve linear{0,CurveKind::Line,first.point-slope*low,slope};
      if (in_chart(linear,low,high,chart)) {
        const auto checked = verify(linear,low,high,128);
        if (checked.status == ParameterCurveStatus::Verified) {
          result.status = ParameterCurveStatus::Verified; result.curve = linear;
          result.segments = 1; result.max_bound = checked.max_bound;
          return result;
        }
      }
    }
    while (!pending.empty()) {
      const auto [a,b] = pending.back(); pending.pop_back();
      const Curve candidate = bezier_curve(a,b,sample(a,b),sample(b,a));
      if (in_chart(candidate,a,b,chart)) {
        const auto checked = verify(candidate,a,b,128);
        if (checked.status == ParameterCurveStatus::Verified) {
          accepted.push_back({a,b,candidate});
          continue;
        }
        if (checked.status == ParameterCurveStatus::InvalidInput)
          throw Failure{checked.status,"Invalid UV fitting candidate data"};
      }
      if (accepted.size()+pending.size()+2 > options.max_segments)
        throw Failure{ParameterCurveStatus::Limit,"UV fitting exhausted its segment budget"};
      const double middle = a+(b-a)/2;
      if (middle == a || middle == b)
        throw Failure{ParameterCurveStatus::Unresolved,"UV fitting reached parameter precision limits"};
      pending.emplace_back(middle,b); pending.emplace_back(a,middle);
    }
    std::sort(accepted.begin(),accepted.end(),[](const Span &a, const Span &b) { return a.a < b.a; });
    RationalBSplineCurve spline; spline.degree = 3; spline.knots.assign(4,low);
    for (size_t i = 0; i < accepted.size(); ++i) {
      const auto &poles = accepted[i].curve.spline->poles;
      spline.poles.insert(spline.poles.end(),poles.begin()+(i ? 1 : 0),poles.end());
      spline.knots.insert(spline.knots.end(),i+1 == accepted.size() ? 4 : 3,accepted[i].b);
    }
    spline.weights.assign(spline.poles.size(),1);
    auto fitted = bspline_curve(spline,&message);
    if (!fitted) throw Failure{ParameterCurveStatus::Unresolved,"UV fitting could not construct a valid spline"};
    const auto final = verify(*fitted,low,high,options.max_visits);
    if (final.status != ParameterCurveStatus::Verified || !in_chart(*fitted,low,high,chart))
      throw Failure{final.status == ParameterCurveStatus::Verified ? ParameterCurveStatus::Unresolved :
                   final.status,"Final UV curve could not be verified"};
    result.status = ParameterCurveStatus::Verified; result.curve = std::move(fitted);
    result.segments = accepted.size(); result.max_bound = final.max_bound;
    return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &exception) { result.status = ParameterCurveStatus::Unresolved; result.message = exception.what(); }
  result.curve.reset(); result.segments = 0; result.max_bound = 0;
  return result;
}

std::optional<SurfaceDomain> complete_conical_trim_maps(Face &face,
                                                        const Surface &support,
                                                        const IdIndex<Edge> &edges,
                                                        const IdIndex<Curve> &curves,
                                                        size_t &work,
                                                        std::string *error) try
{
  if (const auto chart = conical_trim_domain(face, edges)) {
    return chart;
  }
  const Curve &carrier = *curves.at(support.curve);
  const auto frame = detail::ConeFrame::from(carrier, support.origin);
  const auto is_rim = [&](Id id) {
    return detail::cone_rim_kind(curves.at(edges.at(id)->curve)->kind);
  };
  Face prepared = face;
  const auto band = detail::cone_band_border(prepared, is_rim);
  if (!band || !frame || carrier.kind != CurveKind::Conic || !face.holes.empty()) {
    throw std::runtime_error("Cone chart preparation needs a band clear of the tip");
  }
  constexpr double period = 2 * std::numbers::pi;
  constexpr double epsilon = std::numeric_limits<double>::epsilon();
  double start = support.start, end = support.end;
  const double width = std::abs(end - start);
  if (!(width > 0 && width < period - 1e-8)) {
    throw std::runtime_error("Cone chart preparation needs a sector shorter than a full turn");
  }
  for (const Coedge &use : prepared.outer) {
    if (use.parameter_curve) {
      const Edge &e = *edges.at(use.edge);
      const double u = evaluate(*use.parameter_curve, std::midpoint(e.start, e.end)).x;
      const double shift = period * std::round((u - std::midpoint(start, end)) / period);
      start += shift;
      end += shift;
      break;
    }
  }
  double min_v = 0;
  for (const Coedge &use : prepared.outer) {
    if (!work) {
      throw std::runtime_error("Cone chart preparation exhausted its border budget");
    }
    --work;
    const Edge &e = *edges.at(use.edge);
    const auto world = bound_curve(*curves.at(e.curve), e.start, e.end);
    if (!world) {
      throw std::runtime_error("Cannot bound a cone border");
    }
    Vec3 highest;
    for (int axis = 0; axis < 3; ++axis) {
      highest[axis] = frame->z[axis] >= 0 ? world->max[axis] : world->min[axis];
    }
    const double low = dot(carrier.origin - highest, frame->z);
    const double padding = 512 * epsilon *
                           (1 + length(frame->z) * (length(highest) + length(carrier.origin)));
    min_v = std::min(min_v, low - padding);
  }
  const double margin = std::min(1e-6, (period - width) / 4);
  const SurfaceDomain proposal{{std::min(start, end) - margin, min_v - margin},
                               {std::max(start, end) + margin, std::nextafter(1., 0.)}};
  const auto height = [&](Vec3 p) { return dot(carrier.origin - p, frame->z); };
  const auto simple_map = [&](const Coedge &use, const Edge &e,
                              const Curve &spatial) -> std::optional<Curve> {
    if (spatial.kind == CurveKind::Line && (&use == band->left || &use == band->right)) {
      const double angle = &use == band->left ? start : end;
      return Curve{0, CurveKind::Line, {angle, height(spatial.origin), 0},
                   {0, -dot(spatial.u, frame->z), 0}};
    }
    const bool upper = &use == &band->top;
    if (spatial.kind == CurveKind::Conic && (upper || &use == &prepared.outer.front()) &&
        std::hypot(dot(spatial.u, frame->z), dot(spatial.v, frame->z)) <=
            128 * epsilon * length(frame->z) * (length(spatial.u) + length(spatial.v)))
    {
      const bool reverse = use.reversed != upper;
      const double first = reverse ? e.end : e.start, last = reverse ? e.start : e.end;
      const double sense = (last > first) == (end > start) ? 1 : -1;
      return Curve{0, CurveKind::Line, {start - sense * first, height(spatial.origin), 0},
                   {sense, 0, 0}};
    }
    return {};
  };
  for (Coedge &use : prepared.outer) {
    if (use.parameter_curve) {
      continue;
    }
    const Edge &e = *edges.at(use.edge);
    const Curve &spatial = *curves.at(e.curve);
    auto map = simple_map(use, e, spatial);
    ParameterCurveFitOptions options;
    if (map && work && in_chart(*map, e.start, e.end, proposal)) {
      const auto proof = check_parameter_curve(spatial, *map, support, e, options.tolerance,
                                               &carrier, nullptr, std::min(work, size_t(8192)));
      work -= std::max(size_t(1), proof.visited);
      if (proof.status != ParameterCurveStatus::Verified) {
        map.reset();
      }
    }
    else {
      map.reset();
    }
    if (!map) {
      if (!work) {
        throw std::runtime_error("Cone chart preparation exhausted its fitting budget");
      }
      options.max_visits = std::min(options.max_visits, work);
      auto fitted = fit_parameter_curve(spatial, e, support, proposal, options, &carrier);
      work -= std::max(size_t(1), fitted.visited);
      if (fitted.status != ParameterCurveStatus::Verified || !fitted.curve) {
        throw std::runtime_error("Cone border fitting: " + fitted.message);
      }
      map = std::move(fitted.curve);
    }
    use.parameter_curve = std::make_shared<const Curve>(std::move(*map));
    use.parameter_tolerance = options.tolerance;
  }
  const auto chart = conical_trim_domain(prepared, edges);
  if (!chart || !detail::prepare_mapped_cone_trim(prepared, edges, *frame, *chart, error)) {
    throw std::runtime_error("Cone borders do not form a regular chart clear of the tip");
  }
  face = std::move(prepared);
  return chart;
}
catch (const std::exception &exception) {
  if (error) {
    *error = exception.what();
  }
  return {};
}

std::optional<SurfaceDomain> complete_spherical_trim_maps(Face &face,
                                                         const Surface &support,
                                                         const IdIndex<Edge> &edges,
                                                         const IdIndex<Curve> &curves,
                                                         size_t &work,
                                                         std::string *error) try
{
  constexpr double pi = std::numbers::pi, turn = 2 * pi;
  const double determinant = dot(support.u, cross(support.v, support.w));
  if (!std::isfinite(determinant) || determinant == 0) {
    throw std::runtime_error("Spherical trim fitting requires an invertible surface frame");
  }
  const Vec3 x = cross(support.v, support.w) / determinant;
  const Vec3 y = cross(support.w, support.u) / determinant;
  std::vector<double> angles;
  std::vector<Coedge *> uses;
  std::optional<double> original_lift;
  const auto collect = [&](std::vector<Coedge> &loop) {
    for (Coedge &use : loop) {
      const Edge &edge = *edges.at(use.edge);
      const Curve &spatial = *curves.at(edge.curve);
      uses.push_back(&use);
      if (use.parameter_curve && !original_lift) {
        original_lift = evaluate(*use.parameter_curve, std::midpoint(edge.start, edge.end)).x;
      }
      for (double fraction : {0., .25, .5, .75, 1.}) {
        if (!work) {
          throw std::runtime_error("Spherical trim fitting exhausted its chart budget");
        }
        --work;
        const Vec3 delta = evaluate(spatial, std::lerp(edge.start, edge.end, fraction)) -
                           support.origin;
        const double u = dot(delta, x), v = dot(delta, y);
        if (!std::isfinite(u) || !std::isfinite(v) || std::hypot(u, v) < 1e-10) {
          throw std::runtime_error("Spherical trim fitting reached a pole");
        }
        angles.push_back(std::atan2(v, u));
      }
    }
  };
  collect(face.outer);
  for (auto &hole : face.holes) {
    collect(hole);
  }
  if (angles.empty()) {
    throw std::runtime_error("Spherical trim fitting needs a face boundary");
  }
  std::sort(angles.begin(), angles.end());
  // The largest gap proposes a longitude branch. Each entire edge must
  // then pass the fit and chart checks, including between these samples.
  double gap = angles.front() + turn - angles.back();
  double start = angles.front();
  for (size_t i = 1; i < angles.size(); ++i) {
    const double interval = angles[i] - angles[i - 1];
    if (interval > gap) {
      gap = interval;
      start = angles[i];
    }
  }
  const double width = turn - gap;
  if (original_lift) {
    start += turn * std::round((*original_lift - (start + width / 2)) / turn);
  }
  constexpr double pole_margin = 1e-7;
  const SurfaceDomain proposal{{start - gap / 4, -pi / 2 + pole_margin},
                               {start + width + gap / 4, pi / 2 - pole_margin}};
  ParameterCurveFitOptions fit_options;
  const size_t max_edge_visits = fit_options.max_visits;
  for (Coedge *use : uses) {
    const Edge &edge = *edges.at(use->edge);
    if (use->parameter_curve) {
      if (!in_chart(*use->parameter_curve, edge.start, edge.end, proposal)) {
        throw std::runtime_error("Stored spherical trim maps use a different chart branch");
      }
      continue;
    }
    if (!work) {
      throw std::runtime_error("Spherical trim fitting exhausted its verification budget");
    }
    fit_options.max_visits = std::min(max_edge_visits, work);
    auto fitted = fit_parameter_curve(*curves.at(edge.curve), edge, support, proposal, fit_options);
    work -= fitted.visited;
    if (fitted.status != ParameterCurveStatus::Verified || !fitted.curve) {
      throw std::runtime_error("Spherical trim fitting: " + fitted.message);
    }
    use->parameter_curve = std::make_shared<const Curve>(std::move(*fitted.curve));
    use->parameter_tolerance = fit_options.tolerance;
  }
  const auto domain = spherical_trim_domain(face, edges);
  if (!domain) {
    throw std::runtime_error("Spherical trim fitting could not verify a regular chart");
  }
  return domain;
}
catch (const std::exception &failure) {
  if (error) {
    *error = failure.what();
  }
  return {};
}
}  // namespace blender::solid
