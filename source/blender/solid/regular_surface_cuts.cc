/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "regular_surface_cuts.hh"

#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "affine_rim_recovery.hh"
#include "cone_chart.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "line_plane_root.hh"
#include "native_endpoint_jet.hh"
#include "planar_projection.hh"
#include "spline_chart_boundary.hh"
#include "spline_plane_face.hh"
#include "straight_trim_crossing.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>

namespace blender::solid::detail {

namespace {
using Point = std::array<double, 4>;
using Box = std::array<SurfaceDomain, 2>;
using Patches = std::array<SurfacePatch, 2>;
using Supports = std::array<ParametricSurface, 2>;

SurfacePatch native_chart(const Model &source, const Surface &support, SurfaceDomain domain)
{
  return {support, domain, curve(source, support.curve), curve(source, support.other_curve)};
}

Point coordinates(const SurfaceIntersectionPoint &p)
{
  return {p.first[0], p.first[1], p.second[0], p.second[1]};
}

std::array<SurfaceSample, 2> sample(const Supports &surfaces, Point p)
{
  return {surfaces[0].evaluate({p[0], p[1]}).value(), surfaces[1].evaluate({p[2], p[3]}).value()};
}
Point solve(const std::array<SurfaceSample, 2> &data, int free, Vec3 residual)
{
  const std::array columns{data[0].u_derivative,
                           data[0].v_derivative,
                           data[1].u_derivative * -1,
                           data[1].v_derivative * -1};
  std::array<int, 3> dependent;
  for (int k = 0, j = 0; k < 4; ++k)
    if (k != free)
      dependent[j++] = k;
  const Vec3 a = columns[dependent[0]], b = columns[dependent[1]], c = columns[dependent[2]];
  const Vec3 bc = cross(b, c), ca = cross(c, a), ab = cross(a, b);
  const double determinant = dot(a, bc);
  if (!std::isfinite(determinant) || std::abs(determinant) < 1e-12)
    throw std::runtime_error("Singular regular intersection correction");
  Point result{};
  result[dependent[0]] = dot(residual, bc) / determinant;
  result[dependent[1]] = dot(residual, ca) / determinant;
  result[dependent[2]] = dot(residual, ab) / determinant;
  return result;
}
Point derivative(const std::array<SurfaceSample, 2> &data, int free)
{
  const auto &s = data[free / 2];
  const Vec3 column = free % 2 == 0 ? s.u_derivative : s.v_derivative;
  Point result = solve(data, free, column * (free < 2 ? -1 : 1));
  result[free] = 1;
  return result;
}
Point midpoint(const Supports &surfaces, Point a, Point b, int free)
{
  Point p;
  for (int k = 0; k < 4; ++k)
    p[k] = std::midpoint(a[k], b[k]);
  for (int i = 0; i < 16; ++i) {
    const auto data = sample(surfaces, p);
    const Vec3 residual = data[1].position - data[0].position;
    if (length(residual) < 2e-15)
      return p;
    const Point fix = solve(data, free, residual);
    for (int k = 0; k < 4; ++k)
      p[k] += fix[k];
  }
  throw std::runtime_error("Regular intersection midpoint did not converge");
}
Curve hermite(Vec3 a, Vec3 b, Vec3 da, Vec3 db)
{
  Curve result;
  result.kind = CurveKind::Cubic;
  result.origin = a;
  result.u = da;
  const Vec3 secant = b - a;
  const Vec3 start_delta = secant - da, end_delta = db - secant;
  result.v = start_delta * 2 - end_delta;
  result.w = end_delta - start_delta;
  return result;
}
struct Fit {
  Curve spatial;
  std::array<Curve, 2> maps;
};

std::optional<Fit> fit(Point a,
                       Point b,
                       const std::array<SurfacePatch, 2> &patches,
                       const Supports &parametric,
                       int free,
                       double tolerance,
                       size_t &work)
{
  const auto sa = sample(parametric, a), sb = sample(parametric, b);
  const Point da = derivative(sa, free), db = derivative(sb, free);
  const double dt = b[free] - a[free];
  std::array<Curve, 2> maps;
  for (int i = 0; i < 2; ++i) {
    const int j = 2 * i;
    maps[i] = hermite({a[j], a[j + 1], 0},
                      {b[j], b[j + 1], 0},
                      {dt * da[j], dt * da[j + 1], 0},
                      {dt * db[j], dt * db[j + 1], 0});
  }
  maps[free / 2].v[free % 2] = 0;
  maps[free / 2].w[free % 2] = 0;
  const auto tangent = [](const auto &s, const Point &d) {
    return (s[0].u_derivative * d[0] + s[0].v_derivative * d[1] + s[1].u_derivative * d[2] +
            s[1].v_derivative * d[3]) *
           .5;
  };
  const Curve spatial = hermite((sa[0].position + sa[1].position) * .5,
                                (sb[0].position + sb[1].position) * .5,
                                tangent(sa, da) * dt,
                                tangent(sb, db) * dt);
  const auto proof = bound_surface_intersection_fit(patches, spatial, maps, free, tolerance, work);
  if (!proof)
    return {};
  return Fit{spatial, maps};
}

bool append_fitted_arc(Point start,
                       Point end,
                       const Patches &patches,
                       const Supports &supports,
                       int coordinate,
                       double tolerance,
                       size_t max_segments,
                       size_t &chart_work,
                       size_t &fitting_work,
                       std::vector<Fit> &fits,
                       int depth = 0)
{
  if (fits.size() == max_segments || !chart_work || !fitting_work) {
    return false;
  }
  --chart_work;
  if (auto segment = fit(start, end, patches, supports, coordinate, tolerance, fitting_work)) {
    fits.push_back(std::move(*segment));
    return true;
  }
  if (depth == 6) {
    return false;
  }
  const Point split = midpoint(supports, start, end, coordinate);
  return append_fitted_arc(start,
                           split,
                           patches,
                           supports,
                           coordinate,
                           tolerance,
                           max_segments,
                           chart_work,
                           fitting_work,
                           fits,
                           depth + 1) &&
         append_fitted_arc(split,
                           end,
                           patches,
                           supports,
                           coordinate,
                           tolerance,
                           max_segments,
                           chart_work,
                           fitting_work,
                           fits,
                           depth + 1);
}

Curve join_fitted_segments(std::span<const Fit> segments,
                           int field,
                           std::optional<Vec3> terminal = std::nullopt)
{
  RationalBSplineCurve data;
  data.degree = 3;
  data.knots.insert(data.knots.end(), 4, 0);
  const auto curve_for = [&](size_t i) -> const Curve & {
    return field < 0 ? segments[i].spatial : segments[i].maps[field];
  };
  data.poles.push_back(curve_for(0).origin);
  for (size_t i = 0; i < segments.size(); ++i) {
    const auto &c = curve_for(i);
    data.poles.push_back(c.origin + c.u / 3);
    data.poles.push_back(c.origin + (c.u * 2 + c.v) / 3);
    if (i + 1 == segments.size()) {
      data.poles.push_back(terminal.value_or(evaluate(c, 1)));
    }
    else {
      data.knots.insert(data.knots.end(), 3, double(i + 1));
      data.poles.push_back(curve_for(i + 1).origin);
    }
  }
  data.knots.insert(data.knots.end(), 4, double(segments.size()));
  data.weights.assign(data.poles.size(), 1);
  return bspline_curve(data).value();
}

struct Rectangle {
  Id face;
  SurfaceDomain domain;
  /** The two original edges at the lower and upper level of each coordinate. */
  std::array<std::array<const Coedge *, 2>, 2> sides{};
};

double chart_roundoff(double a, double b)
{
  return 128 * std::numeric_limits<double>::epsilon() * std::max({1.0, std::abs(a), std::abs(b)});
}

bool affine_value_within(
    double origin, double coefficient, double parameter, double value, double allowance)
{
  const auto low = exact::product_sum_sign(
      {{origin}, {coefficient, parameter}, {-value}, {allowance}});
  const auto high = exact::product_sum_sign(
      {{origin}, {coefficient, parameter}, {-value}, {-allowance}});
  return low && high && *low >= 0 && *high <= 0;
}

std::optional<Rectangle> rectangular_trim(const Model &source,
                                          const Face &face,
                                          bool allow_collapsed_side = false)
{
  if ((face.outer.size() != 4 && !(allow_collapsed_side && face.outer.size() == 3)) ||
      !face.holes.empty())
  {
    return {};
  }
  Rectangle rectangle{.face = face.id};
  std::array<int, 2> count{};
  for (const Coedge &use : face.outer) {
    if (!use.parameter_curve || use.parameter_curve->kind != CurveKind::Line) {
      return {};
    }
    const Vec3 direction = use.parameter_curve->u;
    if ((direction.x == 0) == (direction.y == 0)) {
      return {};
    }
    const int fixed = direction.x == 0 ? 0 : 1;
    if (count[fixed] == 2) {
      return {};
    }
    rectangle.sides[fixed][count[fixed]++] = &use;
  }
  for (int axis = 0; axis < 2; ++axis) {
    auto &sides = rectangle.sides[axis];
    const auto level = [axis](const Coedge *use) { return use->parameter_curve->origin[axis]; };
    if (count[axis] == 2) {
      if (level(sides[0]) > level(sides[1])) {
        std::swap(sides[0], sides[1]);
      }
      rectangle.domain.min[axis] = level(sides[0]);
      rectangle.domain.max[axis] = level(sides[1]);
    }
    else if (allow_collapsed_side && count[axis] == 1 && count[1 - axis] == 2) {
      // The missing side has one spatial vertex and no native edge.
      const auto &support = *surface(source, face.surface);
      if (!support.spline) {
        return {};
      }
      const auto domain = spline_domain(*support.spline);
      if (!domain) {
        return {};
      }
      const Coedge *rim = sides[0];
      bool found = false;
      for (const bool upper : {false, true}) {
        const double parameter = upper ? (*domain)[axis].max : (*domain)[axis].min;
        const auto pole = collapsed_spline_boundary(*support.spline, axis, upper);
        if (!pole || (upper ? level(rim) >= parameter : parameter >= level(rim))) {
          continue;
        }
        Id shared = 0;
        for (const Coedge *radial : rectangle.sides[1 - axis]) {
          const Curve &map = *radial->parameter_curve;
          const Edge &trim = *edge(source, radial->edge);
          Id endpoint = 0;
          for (int end = 0; end < 2; ++end) {
            const double t = end ? trim.end : trim.start;
            if (affine_value_within(map.origin[axis], map.u[axis], t, parameter, 0) &&
                vertex(source, trim.vertices[end])->position == *pole)
            {
              endpoint = trim.vertices[end];
            }
          }
          if (!endpoint || (shared && shared != endpoint)) {
            shared = 0;
            break;
          }
          shared = endpoint;
        }
        if (shared) {
          if (found) {
            return {};
          }
          found = true;
          rectangle.domain.min[axis] = upper ? level(rim) : parameter;
          rectangle.domain.max[axis] = upper ? parameter : level(rim);
          sides = upper ? std::array<const Coedge *, 2>{rim, nullptr} :
                          std::array<const Coedge *, 2>{nullptr, rim};
        }
      }
      if (!found) {
        return {};
      }
    }
    else {
      return {};
    }
    if (!(rectangle.domain.min[axis] < rectangle.domain.max[axis])) {
      return {};
    }
  }
  for (int axis = 0; axis < 2; ++axis) {
    const int varying = 1 - axis;
    for (const Coedge *side : rectangle.sides[axis]) {
      if (!side) {
        continue;
      }
      const Curve &map = *side->parameter_curve;
      const Edge &trim = *edge(source, side->edge);
      double first = trim.start, last = trim.end;
      if ((last > first) != (map.u[varying] > 0)) {
        std::swap(first, last);
      }
      const double low = rectangle.domain.min[varying], high = rectangle.domain.max[varying];
      const double rounding = face.outer.size() == 3 ? 0 : chart_roundoff(low, high);
      if (!affine_value_within(map.origin[varying], map.u[varying], first, low, rounding) ||
          !affine_value_within(map.origin[varying], map.u[varying], last, high, rounding))
      {
        return {};
      }
    }
  }
  return rectangle;
}

std::optional<SurfaceDomain> closed_trim_domain(const Model &source, const Face &face)
{
  const Surface &support = *surface(source, face.surface);
  if (support.kind != SurfaceKind::Plane) {
    const auto rectangle = rectangular_trim(source, face, true);
    return rectangle ? std::optional(rectangle->domain) : std::nullopt;
  }
  if (face.outer.size() != 4 || !face.holes.empty()) {
    return {};
  }
  const auto projection = planar_projection(support);
  if (!projection) {
    return {};
  }
  Surface vector_frame = support;
  vector_frame.origin = {};
  Face mapped = face;
  for (Coedge &use : mapped.outer) {
    const Curve &border = *curve(source, edge(source, use.edge)->curve);
    if (border.kind != CurveKind::Line) {
      return {};
    }
    const auto to_uv = [&](Vec3 position, const Surface &frame) -> std::optional<Vec3> {
      const Vec3 p = projection->project(position);
      const auto uv = projection->native_uv(frame, {p.x, p.y});
      for (int axis = 0; axis < 3; ++axis) {
        if (exact::product_sum_sign({{frame.origin[axis]},
                                     {frame.u[axis], uv[0]},
                                     {frame.v[axis], uv[1]},
                                     {-position[axis]}}) != 0)
        {
          return {};
        }
      }
      return Vec3{uv[0], uv[1], 0};
    };
    const auto origin = to_uv(border.origin, support), direction = to_uv(border.u, vector_frame);
    if (!origin || !direction) {
      return {};
    }
    Curve map;
    map.origin = *origin;
    map.u = *direction;
    use.parameter_curve = std::make_shared<const Curve>(map);
  }
  return rectangular_native_trim_domain(source, mapped);
}

Patches with_domains(Patches patches, const Box &box)
{
  patches[0].domain = box[0];
  patches[1].domain = box[1];
  return patches;
}

struct Boundary {
  int coordinate, end;
};

std::vector<Boundary> crossing_sides(const Patches &patches, const Point &point)
{
  std::vector<Boundary> sides;
  for (int k = 0; k < 4; ++k) {
    const auto &d = patches[k / 2].domain;
    // The tracer converts its held normalized coordinate back to the
    // native chart. That conversion can round the endpoint. This only
    // proposes the side. find_rim_root proves incidence at the stored level.
    const double rounding = 64 * std::numeric_limits<double>::epsilon() *
                            std::max({1.0, std::abs(d.min[k % 2]), std::abs(d.max[k % 2])});
    const bool low = std::abs(point[k] - d.min[k % 2]) <= rounding;
    const bool high = std::abs(point[k] - d.max[k % 2]) <= rounding;
    if (low || high) {
      if (low && high) {
        return {};
      }
      sides.push_back({k, high ? 1 : 0});
    }
  }
  return sides;
}

struct Branch {
  std::vector<Box> boxes;
  std::vector<Point> points;
  std::array<std::vector<Boundary>, 2> ends;
};

std::optional<Branch> prove_branch(const Patches &charts,
                                   const Supports &supports,
                                   const SurfaceIntersectionTrace &trace,
                                   int coordinate,
                                   size_t &work)
{
  const Point first = coordinates(trace.points.front()), last = coordinates(trace.points.back());
  auto entry = crossing_sides(charts, first), exit = crossing_sides(charts, last);
  const auto regular_end = [](const std::vector<Boundary> &sides) {
    return sides.size() == 1 || (sides.size() == 2 && sides[0].coordinate == 0 &&
                                sides[1].coordinate == 2);
  };
  if (!regular_end(entry) || !regular_end(exit) || first[coordinate] == last[coordinate]) {
    return {};
  }
  const bool increasing = last[coordinate] > first[coordinate];
  const auto follows_direction = [&](Point a, Point b) {
    return increasing ? a[coordinate] < b[coordinate] : b[coordinate] < a[coordinate];
  };
  if (std::adjacent_find(trace.points.begin(), trace.points.end(), [&](const auto &a, const auto &b) {
        return !follows_direction(coordinates(a), coordinates(b));
      }) != trace.points.end())
  {
    return {};
  }

  Branch branch{{}, {first}, {std::move(entry), std::move(exit)}};
  const auto crosses_expected_boundaries = [&](const SurfacePatchIntersection &proof,
                                               const std::array<std::array<double, 2>, 4> &slopes) {
    for (int k = 0; k < 4; ++k) {
      const SurfaceDomain &domain = charts[k / 2].domain, &uv = proof.enclosure[k / 2];
      for (int end = 0; end < 2; ++end) {
        const bool touches = end == 0 ? uv.min[k % 2] <= domain.min[k % 2] :
                                        uv.max[k % 2] >= domain.max[k % 2];
        if (!touches) {
          continue;
        }
        const auto crosses = [&](const std::vector<Boundary> &expected, bool entering) {
          const bool positive = (entering != bool(end)) == increasing;
          return std::any_of(expected.begin(), expected.end(), [&](Boundary boundary) {
                   return boundary.coordinate == k && boundary.end == end;
                 }) &&
                 (positive ? slopes[k][0] > 0 : slopes[k][1] < 0);
        };
        if (!crosses(branch.ends[0], true) && !crosses(branch.ends[1], false)) {
          return false;
        }
      }
    }
    return true;
  };
  const auto append_span = [&](auto &&self, Point a, Point b, int depth) -> bool {
    Box box;
    bool proved = false;
    for (double margin : {.004, .016, .064, .128, .001, .00025, .0000625}) {
      for (int k = 0; k < 4; ++k) {
        const int side = k / 2, axis = k % 2;
        const SurfaceDomain &chart = charts[side].domain;
        const auto [low, high] = std::minmax(a[k], b[k]);
        const double width = chart.max[axis] - chart.min[axis];
        const double padding = k == coordinate ? std::max((high - low) / 10, width * 1e-5) :
                                                 (high - low) / 2 + width * margin;
        box[side].min[axis] = low - padding;
        box[side].max[axis] = high + padding;
      }
      if (!work) {
        return false;
      }
      --work;
      std::array<std::array<double, 2>, 4> slopes;
      const auto proof = bound_surface_intersection_patch(
          with_domains(charts, box), coordinate, &slopes);
      // The enclosure must prove a regular span and rule out every unexpected
      // chart boundary contact. A wide box may only prove the first condition.
      if (proof.status == SurfacePatchStatus::RegularArc &&
          crosses_expected_boundaries(proof, slopes))
      {
        proved = true;
        break;
      }
    }
    if (!proved) {
      if (!work || depth == 6) {
        return false;
      }
      // A trace step can be too wide for the derivative bounds. Correct its
      // midpoint at the same free coordinate and prove each half separately.
      --work;
      Point middle;
      try {
        middle = midpoint(supports, a, b, coordinate);
      }
      catch (const std::exception &) {
        return false;
      }
      return follows_direction(a, middle) && follows_direction(middle, b) &&
             self(self, a, middle, depth + 1) && self(self, middle, b, depth + 1);
    }

    if (!branch.boxes.empty()) {
      const Box &previous = branch.boxes.back();
      Box overlap;
      for (int side = 0; side < 2; ++side) {
        for (int axis = 0; axis < 2; ++axis) {
          overlap[side].min[axis] = std::max(box[side].min[axis], previous[side].min[axis]);
          overlap[side].max[axis] = std::min(box[side].max[axis], previous[side].max[axis]);
        }
      }
      overlap[coordinate / 2].min[coordinate % 2] = a[coordinate];
      overlap[coordinate / 2].max[coordinate % 2] = a[coordinate];
      if (!work) {
        return false;
      }
      --work;
      if (bound_surface_intersection_patch(with_domains(charts, overlap), coordinate).status !=
          SurfacePatchStatus::UniqueRoot)
      {
        return false;
      }
    }
    branch.boxes.push_back(box);
    branch.points.push_back(b);
    return true;
  };
  for (size_t i = 1; i < trace.points.size(); ++i) {
    if (!append_span(append_span, coordinates(trace.points[i - 1]), coordinates(trace.points[i]), 0)) {
      return {};
    }
  }
  return branch;
}

struct TraceSpan {
  Box box;
  int coordinate;
};

struct OpenContact {
  IntersectionEvent event;
  Point coordinates;
};

/** The traced endpoint touches two chart borders. The original source
 * trims, not the rounded trace, supply the common point. */
struct PairedSplineContact {
  std::vector<Boundary> dependent;
  OpenContact contact;
};

std::optional<Surface> enclosing_spline_span(const SurfacePatch &patch)
{
  if (patch.support.kind != SurfaceKind::BSpline || !patch.support.spline) {
    return {};
  }
  auto data = enclosing_bezier_patch(*patch.support.spline, patch.domain);
  if (!data || data->u_knots.front() != patch.domain.min[0] ||
      data->u_knots.back() != patch.domain.max[0] ||
      data->v_knots.front() != patch.domain.min[1] || data->v_knots.back() != patch.domain.max[1])
  {
    return {};
  }
  Surface span = patch.support;
  span.spline = std::make_shared<const RationalBSplineSurface>(std::move(*data));
  return span;
}

std::optional<std::vector<TraceSpan>> prove_regular_trace(
    const Patches &charts,
    const SurfaceIntersectionTrace &trace,
    const Supports &parametric,
    const std::optional<std::array<Boundary, 2>> &ends,
    size_t &work,
    const std::array<std::optional<PairedSplineContact>, 2> &paired = {},
    std::vector<Point> *refined = nullptr,
    size_t max_spans = 0)
{
  if (ends ? trace.points.size() < 3 :
             (trace.end != SurfaceTraceEnd::Closed || trace.points.size() < 4 ||
              coordinates(trace.points.front()) != coordinates(trace.points.back())))
  {
    return {};
  }
  struct Margin {
    double fraction;
    bool world_scale;
  };
  constexpr Margin margins[] = {{.15, true}, {.35, true}, {.7, true}, {1.5, true}, {3., true},
                                {.003, false}, {.007, false}, {.015, false}, {.025, false},
                                {.05, false}, {.08, false}, {.001, false}};
  const bool use_world_margins = charts[0].support.kind == SurfaceKind::Cone ||
                                 charts[1].support.kind == SurfaceKind::Cone ||
                                 (charts[0].support.kind == SurfaceKind::BSpline &&
                                  charts[1].support.kind == SurfaceKind::BSpline);
  std::array<std::optional<Surface>, 2> continued;
  const auto continue_chart = [&](Boundary boundary) {
    const int side = boundary.coordinate / 2;
    if (!continued[side]) {
      continued[side] = enclosing_spline_span(charts[side]);
    }
  };
  for (const auto &contact : paired) {
    if (contact) {
      for (Boundary boundary : contact->dependent) {
        continue_chart(boundary);
      }
    }
  }
  std::vector<TraceSpan> spans;
  std::vector<Point> points;
  spans.reserve(trace.points.size() - 1);
  points.reserve(trace.points.size());
  points.push_back(paired[0] ? paired[0]->contact.coordinates :
                               coordinates(trace.points.front()));
  const auto prove_span = [&](Point start,
                              Point end,
                              const Boundary *terminal,
                              const PairedSplineContact *shared) -> std::optional<TraceSpan> {
    std::array<const Boundary *, 4> dependent{};
    if (shared) {
      for (const Boundary &boundary : shared->dependent) {
        dependent[boundary.coordinate] = &boundary;
      }
    }
    std::array axes{0, 1, 2, 3};
    const auto width = [&](int k) {
      const SurfaceDomain &domain = charts[k / 2].domain;
      return domain.max[k % 2] - domain.min[k % 2];
    };
    std::sort(axes.begin(), axes.end(), [&](int a, int b) {
      return std::abs(end[a] - start[a]) / width(a) > std::abs(end[b] - start[b]) / width(b);
    });
    std::array<double, 4> speeds{};
    bool regular_scale = false;
    if (use_world_margins) {
      const auto samples = sample(parametric, start);
      speeds = {length(samples[0].u_derivative),
                length(samples[0].v_derivative),
                length(samples[1].u_derivative),
                length(samples[1].v_derivative)};
      regular_scale = std::all_of(speeds.begin(), speeds.end(), [](double speed) {
        return std::isfinite(speed) && speed > 0;
      });
    }
    for (int free : axes) {
      // On a finite rim, take the boundary coordinate as the free axis
      // so the proof can stay on the authored side of the knot domain.
      if ((terminal && free != terminal->coordinate) || start[free] == end[free]) {
        continue;
      }
      // Angular and linear parameters can cover very different distances in
      // space. Propose the first boxes at the scale of this traced segment.
      // The interval proof checks every proposal over the full box.
      const double world_step = std::abs(end[free] - start[free]) * speeds[free];
      for (const Margin margin : margins) {
        if (margin.world_scale && (!regular_scale || !std::isfinite(world_step))) {
          continue;
        }
        if (!work) {
          return {};
        }
        --work;
        Box box;
        for (int k = 0; k < 4; ++k) {
          const auto [low, high] = std::minmax(start[k], end[k]);
          const auto &domain = charts[k / 2].domain;
          const double delta = high - low;
          const double scale = margin.world_scale ? world_step / speeds[k] : width(k);
          const double padding = k == free ? std::max(delta * .1, width(k) * 1e-7) :
                                             delta * .5 + scale * margin.fraction;
          const Boundary *dependent_border = dependent[k];
          const double lower = dependent_border && !dependent_border->end ?
                                   domain.min[k % 2] - padding : domain.min[k % 2];
          const double upper = dependent_border && dependent_border->end ?
                                   domain.max[k % 2] + padding : domain.max[k % 2];
          box[k / 2].min[k % 2] = std::max(lower, low - padding);
          box[k / 2].max[k % 2] = std::min(upper, high + padding);
          if (k == free && !terminal) {
            // Keep interior proof boxes away from the chart limits while
            // leaving room on both sides of each traced sample.
            if (box[k / 2].min[k % 2] == domain.min[k % 2]) {
              box[k / 2].min[k % 2] = std::midpoint(domain.min[k % 2], low);
            }
            if (box[k / 2].max[k % 2] == domain.max[k % 2]) {
              box[k / 2].max[k % 2] = std::midpoint(high, domain.max[k % 2]);
            }
          }
        }
        std::array<std::array<double, 2>, 4> derivatives;
        const auto proof_chart = [&](int side) {
          if ((dependent[2 * side] || dependent[2 * side + 1]) && continued[side]) {
            return SurfacePatch{*continued[side], box[side], nullptr, nullptr, true};
          }
          return SurfacePatch{charts[side].support,
                              box[side],
                              charts[side].profile,
                              charts[side].other_profile,
                              charts[side].continue_boundary_spans};
        };
        const auto proof = bound_surface_intersection_patch(
            {proof_chart(0), proof_chart(1)}, free, shared ? &derivatives : nullptr);
        if (proof.status != SurfacePatchStatus::RegularArc) {
          continue;
        }
        bool interior = true;
        for (int k = 0; k < 4; ++k) {
          const auto &domain = charts[k / 2].domain, &roots = proof.enclosure[k / 2];
          const Boundary *border = terminal && terminal->coordinate == k ? terminal :
                                                                                 dependent[k];
          interior &= ((border && border->end == 0) ||
                       domain.min[k % 2] < roots.min[k % 2]) &&
                      ((border && border->end == 1) ||
                       roots.max[k % 2] < domain.max[k % 2]);
        }
        if (shared) {
          // The exact common point is the unique root in its slice.
          // The strict derivative makes the second trim open inward
          // everywhere along the continued interval.
          for (int k = 0; k < 4; ++k) {
            if (k == terminal->coordinate) {
              continue;
            }
            if (const Boundary *border = dependent[k]) {
              const bool positive = terminal->end == border->end;
              const auto slope = derivatives[k];
              interior &= positive ? slope[0] > 0 : slope[1] < 0;
              continue;
            }
            const double anchor = shared->contact.coordinates[k];
            interior &= box[k / 2].min[k % 2] < std::nextafter(anchor, -INFINITY) &&
                        std::nextafter(anchor, INFINITY) < box[k / 2].max[k % 2];
          }
        }
        if (interior) {
          return TraceSpan{box, free};
        }
      }
    }
    return {};
  };
  // Smaller intervals tighten the same derivative proof around curved
  // spans. Only subdivide the span that failed, and keep the original
  // contact attached to the half that reaches the authored rim.
  const auto append = [&](const auto &self,
                          Point a,
                          Point b,
                          const Boundary *terminal,
                          const PairedSplineContact *shared,
                          bool first,
                          int depth) -> bool {
    if (refined && spans.size() >= max_spans) {
      return false;
    }
    if (const auto span = prove_span(a, b, terminal, shared)) {
      spans.push_back(*span);
      points.push_back(b);
      return true;
    }
    if (!refined || depth == 6 || !work) {
      return false;
    }
    int axis = terminal ? terminal->coordinate : 0;
    if (!terminal) {
      const auto relative_step = [&](int k) {
        const auto &domain = charts[k / 2].domain;
        return std::abs(b[k] - a[k]) / (domain.max[k % 2] - domain.min[k % 2]);
      };
      for (int k = 1; k < 4; ++k) {
        if (relative_step(k) > relative_step(axis)) {
          axis = k;
        }
      }
    }
    if (a[axis] == b[axis]) {
      return false;
    }
    --work;
    Point center;
    try {
      center = midpoint(parametric, a, b, axis);
    }
    catch (const std::exception &) {
      return false;
    }
    if (!(std::min(a[axis], b[axis]) < center[axis] &&
          center[axis] < std::max(a[axis], b[axis])))
    {
      return false;
    }
    return self(self,
                a,
                center,
                first ? terminal : nullptr,
                first ? shared : nullptr,
                first,
                depth + 1) &&
           self(self,
                center,
                b,
                first ? nullptr : terminal,
                first ? nullptr : shared,
                first,
                depth + 1);
  };
  for (size_t i = 1; i < trace.points.size(); ++i) {
    const bool first = i == 1;
    const bool last = i + 1 == trace.points.size();
    const Boundary *terminal = ends && (first || last) ? &(*ends)[last] : nullptr;
    const auto *shared = terminal && paired[last] ? &*paired[last] : nullptr;
    const Point start = points.back();
    const Point end = shared && last ? shared->contact.coordinates :
                                      coordinates(trace.points[i]);
    if (!append(append, start, end, terminal, shared, first, 0)) {
      return {};
    }
  }
  const size_t join_count = ends ? spans.size() - 1 : spans.size();
  for (size_t i = 0; i < join_count; ++i) {
    const TraceSpan &a = spans[i], &b = spans[(i + 1) % spans.size()];
    const Point &sample = points[i + 1];
    Box overlap;
    for (int k = 0; k < 4; ++k) {
      overlap[k / 2].min[k % 2] = std::max(a.box[k / 2].min[k % 2], b.box[k / 2].min[k % 2]);
      overlap[k / 2].max[k % 2] = std::min(a.box[k / 2].max[k % 2], b.box[k / 2].max[k % 2]);
    }
    // A single fixed-coordinate root in the overlap certifies that both
    // arcs belong to the same component, including when the free axis changes.
    const auto joined = [&]() {
      for (int free : {a.coordinate, b.coordinate}) {
        if (!(overlap[free / 2].min[free % 2] < sample[free] &&
              sample[free] < overlap[free / 2].max[free % 2]))
        {
          continue;
        }
        double room = std::numeric_limits<double>::infinity();
        for (int k = 0; k < 4; ++k) {
          if (k != free) {
            room = std::min({room,
                             sample[k] - overlap[k / 2].min[k % 2],
                             overlap[k / 2].max[k % 2] - sample[k]});
          }
        }
        for (double fraction : {.9, .1, .01}) {
          if (!(room > 0) || !work) {
            break;
          }
          --work;
          Box section = overlap;
          for (int k = 0; k < 4; ++k) {
            const double radius = k == free ? 0 : fraction * room;
            section[k / 2].min[k % 2] = sample[k] - radius;
            section[k / 2].max[k % 2] = sample[k] + radius;
          }
          if (bound_surface_intersection_patch(with_domains(charts, section), free).status ==
              SurfacePatchStatus::UniqueRoot)
          {
            return true;
          }
        }
      }
      return false;
    };
    if (!joined()) {
      return {};
    }
  }
  if (refined) {
    *refined = std::move(points);
  }
  return spans;
}

std::optional<SurfaceUV> quadric_contact_coordinates(const SurfacePatch &chart,
                                                     Vec3 position,
                                                     const SurfaceDomain &root_bounds)
{
  const SurfaceBounds point_bounds{position, position};
  const auto uv = chart.support.kind == SurfaceKind::Cone ?
                      enclose_cone_chart(chart.support, *chart.profile, point_bounds, chart.domain) :
                      enclose_quadric_chart(chart.support, point_bounds, chart.domain);
  if (!uv) {
    return {};
  }
  const SurfaceUV point{std::midpoint(uv->min[0], uv->max[0]),
                        std::midpoint(uv->min[1], uv->max[1])};
  if (point[0] < root_bounds.min[0] || point[0] > root_bounds.max[0] ||
      point[1] < root_bounds.min[1] || point[1] > root_bounds.max[1])
  {
    return {};
  }
  return point;
}

using FacePair = std::array<Id, 2>;
struct PlanarNeighbors {
  std::map<FacePair, SplinePlaneFaceCuts> splines;
  std::map<FacePair, PlanarQuadricSection> cones;
  const SplinePlanePairCache *previous_splines = nullptr;
};

std::optional<OpenContact> reuse_cone_neighbor_contact(
    const Model &source,
    FacePair key,
    const SurfacePatch &cone_chart,
    int side,
    const Coedge &use,
    const CurveSurfaceRootBounds &root,
    BoundaryPlaneOptions &discovery,
    size_t max_cuts,
    size_t &chart_work,
    size_t &fitting_work,
    std::map<FacePair, PlanarQuadricSection> &neighbors)
{
  auto neighbor = neighbors.find(key);
  if (neighbor == neighbors.end()) {
    auto section = section_planar_cone_faces(
        source, key[1], key[0], cone_chart.domain, discovery, max_cuts, fitting_work);
    fitting_work -= std::min(fitting_work, section.trim_visits);
    discovery.max_conic_visits -= std::min(discovery.max_conic_visits, section.conic_visits);
    discovery.max_junction_visits -= std::min(discovery.max_junction_visits, section.junction_visits);
    discovery.max_spline_visits -= std::min(discovery.max_spline_visits, section.spline_visits);
    discovery.max_spline_coefficient_updates -= std::min(discovery.max_spline_coefficient_updates,
                                                         section.spline_coefficient_updates);
    if (section.status != BoundaryPlaneStatus::Resolved) {
      return {};
    }
    neighbor = neighbors.emplace(key, std::move(section)).first;
  }
  const auto &section = neighbor->second;
  const size_t spans = section.segments.size() + section.open_spans.size();
  if (spans + section.events.size() > chart_work) {
    return {};
  }
  chart_work -= spans + section.events.size();
  std::set<Id> endpoints;
  const auto add = [&](const PlanarSectionSegment &span) {
    endpoints.insert(span.first_event);
    endpoints.insert(span.last_event);
  };
  for (const auto &span : section.segments) {
    add(span);
  }
  for (const auto &span : section.open_spans) {
    add(span.second);
  }
  std::optional<OpenContact> result;
  for (const auto &event : section.events) {
    if (event.vertex || event.attachments.size() != 1 || !endpoints.contains(event.id)) {
      continue;
    }
    const auto &hit = event.attachments.front();
    if (hit.edge != use.edge || hit.parameter < root.parameter[0] ||
        root.parameter[1] < hit.parameter)
    {
      continue;
    }
    const auto uv = quadric_contact_coordinates(cone_chart, event.position, root.chart);
    if (!uv || result) {
      return {};
    }
    const Vec3 spline_uv = evaluate(*use.parameter_curve, hit.parameter);
    Point parameters{};
    parameters[2 * side] = spline_uv.x;
    parameters[2 * side + 1] = spline_uv.y;
    parameters[2 * (1 - side)] = (*uv)[0];
    parameters[2 * (1 - side) + 1] = (*uv)[1];
    result = OpenContact{event, parameters};
  }
  return result;
}

/** A neighboring planar cut can store parameters outside the mapped trim's
 * isolated root. A fitted spline rim can differ from its lift by more than
 * parameter roundoff. Require a small world-space enclosure and prove one
 * crossing for the whole family between the spatial edge and its lift. */
std::optional<CurveSurfaceRootBounds> certify_rounded_neighbor_contact(
    const Model &source,
    const Coedge &use,
    const SurfacePatch &owner,
    const SurfacePatch &opposite,
    const CurveSurfaceRootBounds &root,
    const IntersectionEvent &event,
    Vec3 uv,
    double tolerance,
    size_t &chart_work)
{
  const auto &hit = event.attachments.front();
  const Edge &rim = *edge(source, use.edge);
  const Curve &carrier = *curve(source, rim.curve);
  if (!chart_work || !use.parameter_curve || hit.rounded_line_spline || hit.rounded_line_conic)
  {
    return {};
  }
  const bool spline_rim = carrier.kind == CurveKind::BSpline;
  if (carrier.kind == CurveKind::Line) {
    /* The UV representative can differ from the isolated root even when discovery stored
     * the ordinary line evaluation. Keep either native representation only after proving
     * the common crossing below. */
    const bool on_carrier = hit.rounded_line_point ?
                                rounded_line_point_parameter(carrier, rim, event.position,
                                                             tolerance) == hit.parameter :
                                evaluate(carrier, hit.parameter) == event.position;
    if (!on_carrier) {
      return {};
    }
  }
  else if (!spline_rim || hit.rounded_line_point || !opposite.support.spline) {
    return {};
  }
  const auto roundoff = [](double low, double high) {
    return 256 * std::numeric_limits<double>::epsilon() *
           std::max({1., std::abs(low), std::abs(high)});
  };
  const auto enclose = [&](double low, double high, double representative, double growth) {
    const double a = std::min(low, representative), b = std::max(high, representative);
    const double margin = std::max(roundoff(low, high), growth * (b - a));
    return std::array{std::nextafter(a - margin, -INFINITY),
                      std::nextafter(b + margin, INFINITY)};
  };
  const auto close = [&](const SurfaceBounds &bounds, long double limit) {
    for (int axis = 0; axis < 3; ++axis) {
      const long double position = event.position[axis];
      if (!std::isfinite(position) ||
          std::max(position - bounds.min[axis], bounds.max[axis] - position) > limit)
      {
        return false;
      }
    }
    return true;
  };
  const auto nearby = [&](double low, double high, double representative) {
    const double margin = roundoff(low, high);
    return low - margin <= representative && representative <= high + margin;
  };
  const double t = hit.parameter;
  if (!spline_rim && (!nearby(root.parameter[0], root.parameter[1], t) ||
                     !nearby(root.chart.min[0], root.chart.max[0], uv.x) ||
                     !nearby(root.chart.min[1], root.chart.max[1], uv.y)))
  {
    return {};
  }

  // The proof bounds the parameters independently, so the minimal box
  // enclosing the two representatives may be too tight for contraction.
  // Try a little more room while both enclosures stay small in world space.
  const auto limits = std::minmax(rim.start, rim.end);
  for (const double growth : {0., 1., 4., 8.}) {
    if (!chart_work || (!spline_rim && growth > 0)) {
      break;
    }
    --chart_work;
    const auto band = enclose(root.parameter[0], root.parameter[1], t, growth);
    if (!(limits.first < band[0] && band[1] < limits.second)) {
      break;
    }
    const auto world = bound_curve(carrier, band[0], band[1]);
    if (!world || !close(*world, tolerance / (spline_rim ? 4.L : 64.L))) {
      break;
    }
    SurfacePatch target = opposite;
    for (int axis = 0; axis < 2; ++axis) {
      const auto box = enclose(root.chart.min[axis], root.chart.max[axis], uv[axis], growth);
      target.domain.min[axis] = box[0];
      target.domain.max[axis] = box[1];
    }
    if (target.domain.min[0] < opposite.domain.min[0] ||
        target.domain.min[1] < opposite.domain.min[1] ||
        opposite.domain.max[0] < target.domain.max[0] ||
        opposite.domain.max[1] < target.domain.max[1])
    {
      break;
    }
    if (spline_rim) {
      const auto target_bounds = bound_surface(*opposite.support.spline, target.domain);
      if (!target_bounds || !close(*target_bounds, tolerance / 4.L)) {
        break;
      }
    }
    if (prove_common_trim_surface_root(carrier, *use.parameter_curve, owner.support, band, target)) {
      return CurveSurfaceRootBounds{band, target.domain};
    }
  }
  return {};
}

std::array<double, 2> expanded_root_interval(const std::array<double, 2> &a,
                                             const std::array<double, 2> &b,
                                             double padding = 0)
{
  const double low = std::min(a[0], b[0]), high = std::max(a[1], b[1]);
  const double roundoff = 512 * std::numeric_limits<double>::epsilon() *
                          std::max({1., std::abs(low), std::abs(high)});
  const double margin = std::max(roundoff, padding * (high - low));
  return {std::nextafter(low - margin, -INFINITY), std::nextafter(high + margin, INFINITY)};
}

std::optional<OpenContact> certify_spline_rim_contact(
    const Model &source,
    const Patches &charts,
    int side,
    const Coedge &use,
    const CurveSurfaceRootBounds &lifted,
    double tolerance,
    size_t &work,
    CurveSurfaceRootBounds &r_enclosure)
{
  // Isolate the spatial edge and the lifted trim independently against
  // the cutter, then prove they have the same crossing. Every incident
  // face uses the same original edge parameter.
  const int other = 1 - side;
  const Edge &rim = *edge(source, use.edge);
  const Curve &carrier = *curve(source, rim.curve);
  const auto limits = std::minmax(rim.start, rim.end);
  const auto roots = bound_curve_surface_roots(
      carrier, {limits.first, limits.second}, charts[other], work);
  if (!roots) {
    return {};
  }
  const auto near_event = [&](const SurfaceBounds &bounds, Vec3 point) {
    for (int axis = 0; axis < 3; ++axis) {
      const long double p = point[axis];
      if (!std::isfinite(p) ||
          std::max(p - bounds.min[axis], bounds.max[axis] - p) > tolerance / 8.L)
      {
        return false;
      }
    }
    return true;
  };
  std::optional<OpenContact> result;
  for (auto root : *roots) {
    for (int i = 0; i < 8 && work; ++i) {
      --work;
      SurfacePatch target = charts[other];
      target.domain = root.chart;
      const auto proof = bound_trim_surface_patch(carrier, root.parameter, target, nullptr);
      if (proof.status != SurfacePatchStatus::UniqueRoot) {
        break;
      }
      root = {{proof.enclosure[0].min[0], proof.enclosure[0].max[0]}, proof.enclosure[1]};
    }
    const double t = std::midpoint(root.parameter[0], root.parameter[1]);
    const Vec3 position = evaluate(carrier, t);
    const auto support_box = bound_surface(*charts[other].support.spline, root.chart);
    const auto lifted_box = bound_surface(*charts[other].support.spline, lifted.chart);
    const auto carrier_box = bound_curve(carrier, root.parameter[0], root.parameter[1]);
    if (!support_box || !near_event(*support_box, position) ||
        !lifted_box || !near_event(*lifted_box, position) ||
        !carrier_box || !near_event(*carrier_box, position))
    {
      continue;
    }
    bool common = false;
    // The two isolated roots meet the spatial bound above. The uniqueness
    // proof can use extra room around their enclosures within the edge range.
    for (const double padding : {0., 4.}) {
      if (!work) {
        break;
      }
      --work;
      const auto band = expanded_root_interval(root.parameter, lifted.parameter, padding);
      if (!(limits.first < band[0] && band[1] < limits.second)) {
        break;
      }
      SurfacePatch target = charts[other];
      for (int axis = 0; axis < 2; ++axis) {
        const auto interval = expanded_root_interval({root.chart.min[axis], root.chart.max[axis]},
                                                     {lifted.chart.min[axis], lifted.chart.max[axis]},
                                                     padding);
        target.domain.min[axis] = std::max(interval[0], target.domain.min[axis]);
        target.domain.max[axis] = std::min(interval[1], target.domain.max[axis]);
      }
      common = prove_common_trim_surface_root(
          carrier, *use.parameter_curve, charts[side].support, band, target);
      if (common) {
        break;
      }
    }
    if (!common) {
      continue;
    }
    if (result) {
      return {};
    }
    const Vec3 uv = evaluate(*use.parameter_curve, t);
    if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) {
      return {};
    }
    Point maps{};
    maps[2 * side] = uv.x;
    maps[2 * side + 1] = uv.y;
    r_enclosure = {{std::min(root.parameter[0], lifted.parameter[0]),
                    std::max(root.parameter[1], lifted.parameter[1])}, root.chart};
    for (int axis = 0; axis < 2; ++axis) {
      maps[2 * other + axis] = std::midpoint(root.chart.min[axis], root.chart.max[axis]);
      r_enclosure.chart.min[axis] = std::min(root.chart.min[axis], lifted.chart.min[axis]);
      r_enclosure.chart.max[axis] = std::max(root.chart.max[axis], lifted.chart.max[axis]);
    }
    result = OpenContact{{0, position, {{rim.id, t}}}, maps};
  }
  return result;
}

std::optional<OpenContact> reuse_neighbor_contact(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const Patches &charts,
    int side,
    const Coedge &use,
    const CurveSurfaceRootBounds &root,
    BoundaryPlaneOptions &discovery,
    size_t max_cuts,
    size_t &chart_work,
    size_t &fitting_work,
    PlanarNeighbors &neighbors,
    size_t max_fit_segments = 0,
    CurveSurfaceRootBounds *r_enclosure = nullptr)
{
  const int opposite = 1 - side;
  const Face *adjacent = nullptr;
  const bool spline_neighbor_allowed = r_enclosure && use.parameter_curve &&
                                       charts[opposite].support.kind == SurfaceKind::BSpline;
  const auto owns = [&](const std::vector<Coedge> &loop, const Coedge *ignore = nullptr) {
    if (loop.size() > chart_work) {
      throw std::runtime_error("Spline rim neighbor search reached its work limit");
    }
    chart_work -= loop.size();
    return std::any_of(loop.begin(), loop.end(), [&](const Coedge &coedge) {
      return coedge.edge == use.edge && &coedge != ignore;
    });
  };
  for (const Face &face : source.faces) {
    if (!chart_work) {
      return {};
    }
    --chart_work;
    if (face.id == faces[side]->id) {
      continue;
    }
    const SurfaceKind kind = surface(source, face.surface)->kind;
    if (kind != SurfaceKind::Plane && !(spline_neighbor_allowed && kind == SurfaceKind::BSpline)) {
      continue;
    }
    if (owns(face.outer) || std::any_of(face.holes.begin(), face.holes.end(), owns)) {
      if (adjacent) {
        return {};
      }
      adjacent = &face;
    }
  }
  if (!adjacent && spline_neighbor_allowed && discovery.prefer_trimmed_spline_contours &&
      charts[side].support.kind == SurfaceKind::BSpline && fitting_work)
  {
    // An actual open rim can provide its own shared-root proof. Check every
    // coedge use, including a possible second use on the same face.
    const auto other_use = [&](const std::vector<Coedge> &loop) { return owns(loop, &use); };
    const bool open_rim = std::ranges::none_of(source.faces, [&](const Face &face) {
      return other_use(face.outer) || std::ranges::any_of(face.holes, other_use);
    });
    if (open_rim) {
      return certify_spline_rim_contact(
          source, charts, side, use, root, discovery.tolerance.distance, chart_work, *r_enclosure);
    }
  }
  if (!adjacent || !fitting_work) {
    return {};
  }

  if (surface(source, adjacent->surface)->kind == SurfaceKind::BSpline) {
    return certify_spline_rim_contact(
        source, charts, side, use, root, discovery.tolerance.distance, chart_work, *r_enclosure);
  }

  // Reuse the same native edge parameter and UV point the planar neighbor
  // finds. The independent rim contraction certifies which crossing it is.
  const std::array key{faces[opposite]->id, adjacent->id};
  if (charts[opposite].support.kind == SurfaceKind::Cone && charts[opposite].profile) {
    return reuse_cone_neighbor_contact(source, key, charts[opposite], side, use, root, discovery,
                                        max_cuts, chart_work, fitting_work, neighbors.cones);
  }
  const auto match_contact = [&](const SplinePlaneFaceCuts &counterpart)
      -> std::optional<OpenContact> {
    std::optional<OpenContact> result;
    std::optional<CurveSurfaceRootBounds> shared_enclosure;
    for (const auto &event : counterpart.events) {
      if (!chart_work) {
        return {};
      }
      --chart_work;
      if (event.attachments.size() != 1 || event.vertex) {
        continue;
      }
      const auto &hit = event.attachments.front();
      const bool within_root = root.parameter[0] <= hit.parameter &&
                               hit.parameter <= root.parameter[1];
      if (hit.edge != use.edge || (!within_root && !r_enclosure)) {
        continue;
      }
      for (const auto &cut : counterpart.cuts) {
        if (!chart_work) {
          return {};
        }
        --chart_work;
        const bool first = cut.first_event == event.id;
        if (!first && cut.last_event != event.id) {
          continue;
        }
        const auto other = std::find_if(cut.uses.begin(), cut.uses.end(), [&](const auto &use) {
          return use.face == faces[opposite]->id;
        });
        if (other == cut.uses.end() || !other->parameter_curve) {
          return {};
        }
        const Vec3 uv = evaluate(*other->parameter_curve, first ? cut.start : cut.end);
        std::optional<CurveSurfaceRootBounds> enclosure;
        if (!within_root || uv.x < root.chart.min[0] || root.chart.max[0] < uv.x ||
            uv.y < root.chart.min[1] || root.chart.max[1] < uv.y)
        {
          if (!r_enclosure) {
            return {};
          }
          enclosure = certify_rounded_neighbor_contact(
              source, use, charts[side], charts[opposite], root, event, uv,
              discovery.tolerance.distance, chart_work);
          if (!enclosure) {
            continue;
          }
        }
        if (result) {
          return {};
        }
        shared_enclosure = std::move(enclosure);
        const Vec3 local = evaluate(*use.parameter_curve, hit.parameter);
        Point coordinates{};
        coordinates[2 * side] = local.x;
        coordinates[2 * side + 1] = local.y;
        coordinates[2 * opposite] = uv.x;
        coordinates[2 * opposite + 1] = uv.y;
        result = OpenContact{event, coordinates};
      }
    }
    if (r_enclosure && shared_enclosure) {
      *r_enclosure = *shared_enclosure;
    }
    return result;
  };
  if (neighbors.previous_splines && !neighbors.splines.contains(key)) {
    const auto &pairs = neighbors.previous_splines->pairs;
    const auto reused = pairs.find(key);
    // Match only this independently isolated crossing. The earlier cut can
    // have used a different finite window on the same supporting chart.
    if (reused != pairs.end()) {
      if (auto contact = match_contact(reused->second)) {
        return contact;
      }
    }
  }
  auto neighbor = neighbors.splines.find(key);
  if (neighbor == neighbors.splines.end()) {
    if (!discovery.max_junction_visits) {
      return {};
    }
    auto cuts = collect_spline_plane_face_cuts(source,
                                              key[0],
                                              key[1],
                                              charts[opposite].domain,
                                              discovery,
                                              fitting_work,
                                              max_cuts,
                                              max_fit_segments ? &chart_work : nullptr,
                                              max_fit_segments);
    fitting_work -= cuts.verification_visits;
    discovery.max_spline_visits -= cuts.spline_visits;
    discovery.max_spline_coefficient_updates -= cuts.spline_coefficient_updates;
    discovery.max_junction_visits -= cuts.junction_visits;
    neighbor = neighbors.splines.emplace(key, std::move(cuts)).first;
  }
  return match_contact(neighbor->second);
}

std::optional<OpenContact> quadric_rim_contact(
    const Patches &charts,
    const Coedge &use,
    const Edge &rim,
    const Curve &carrier,
    const TraceSpan &span,
    int side,
    int along,
    BoundaryPlaneOptions &discovery,
    size_t &chart_work,
    size_t &fitting_work)
{
  const int other = 1 - side;
  const auto &owner = charts[side], &target = charts[other];
  const Curve &map = *use.parameter_curve;
  const bool spherical_rim = owner.support.kind == SurfaceKind::Sphere;
  const Curve *cone_profile = spherical_rim ? target.profile : owner.profile;
  const CurveKind rim_kind = spherical_rim || along == 0 ? CurveKind::Conic : CurveKind::Line;
  if (carrier.kind != rim_kind || !cone_profile || !chart_work || !fitting_work ||
      !discovery.max_conic_visits || map.u[along] == 0)
  {
    return {};
  }
  const auto verified = check_parameter_curve(
      carrier, map, owner.support, rim,
      std::min(use.parameter_tolerance, discovery.tolerance.distance), owner.profile, nullptr,
      std::min(fitting_work, size_t(8192)));
  fitting_work -= std::min(fitting_work, std::max(size_t(1), verified.visited));
  if (verified.status != ParameterCurveStatus::Verified) {
    return {};
  }
  const auto native_parameter = [&](double value) {
    return (value - map.origin[along]) / map.u[along];
  };
  const auto [start, end] = std::minmax(rim.start, rim.end);
  const double a = native_parameter(span.box[side].min[along]);
  const double b = native_parameter(span.box[side].max[along]);
  const std::array interval{std::max(start, std::nextafter(std::min(a, b), -INFINITY)),
                            std::min(end, std::nextafter(std::max(a, b), INFINITY))};
  --chart_work;
  const auto root = bound_curve_surface_root(carrier, interval, with_domains(charts, span.box)[other]);
  if (!root || !(start < root->parameter[0] && root->parameter[1] < end)) {
    return {};
  }
  std::optional<std::vector<SpatialQuadricRoot>> candidates;
  if (!spherical_rim && rim_kind == CurveKind::Conic) {
    // The planar cap discovers its attachment with this same conic solver.
    // Reuse its representative for the isolated root on the original rim.
    const auto roots = intersect_conic_quadric(
        carrier, rim, target.support,
        {discovery.tolerance.distance, std::min(discovery.max_conic_visits, size_t(131072)), 4});
    if (!roots || roots->intersection.state != EdgePlaneState::Points ||
        roots->conic_brackets.size() != roots->intersection.parameters.size())
    {
      return {};
    }
    discovery.max_conic_visits -= std::min(discovery.max_conic_visits, roots->visited);
    candidates.emplace();
    for (size_t i = 0; i < roots->conic_brackets.size(); ++i) {
      const auto &bracket = roots->conic_brackets[i];
      candidates->push_back({{bracket.lower, bracket.upper}, roots->intersection.parameters[i]});
    }
  }
  else {
    candidates = bound_spatial_quadric_roots(
        carrier, rim, target.support, discovery.max_conic_visits, target.profile);
  }
  if (!candidates) {
    return {};
  }
  std::optional<OpenContact> result;
  for (const auto &candidate : *candidates) {
    if (candidate.parameter[1] < root->parameter[0] || root->parameter[1] < candidate.parameter[0]) {
      continue;
    }
    if (result || candidate.parameter[0] < interval[0] || candidate.parameter[1] > interval[1]) {
      return {};
    }
    const Vec3 position = evaluate(carrier, candidate.representative);
    const auto uv = quadric_contact_coordinates(target, position, root->chart);
    if (!uv) {
      return {};
    }
    const Vec3 authored = evaluate(map, candidate.representative);
    Point coordinates{};
    coordinates[2 * side] = authored.x;
    coordinates[2 * side + 1] = authored.y;
    coordinates[2 * other] = (*uv)[0];
    coordinates[2 * other + 1] = (*uv)[1];
    result = OpenContact{{0, position, {{rim.id, candidate.representative}}}, coordinates};
  }
  return result;
}

/** Prove an affine UV rim is a straight line over the whole source chart row. */
std::optional<Curve> exact_mapped_spline_line(const Surface &support,
                                              const Curve *spatial,
                                              const Curve &uv,
                                              int axis,
                                              double fixed)
{
  const int along = 1 - axis;
  if (support.kind != SurfaceKind::BSpline || uv.kind != CurveKind::Line ||
      uv.origin[axis] != fixed || uv.u[axis] != 0 || uv.u[along] == 0)
  {
    return {};
  }
  const auto &spline = *support.spline;
  const auto &knots = axis == 0 ? spline.u_knots : spline.v_knots;
  const int degree = axis == 0 ? spline.u_degree : spline.v_degree;
  const size_t count = axis == 0 ? spline.u_count : spline.v_count;
  const auto &rim_knots = axis == 0 ? spline.v_knots : spline.u_knots;
  const int rim_degree = axis == 0 ? spline.v_degree : spline.u_degree;
  if (rim_degree != 1 || rim_knots.size() != 4) {
    return {};
  }
  size_t row;
  if (fixed == knots.front() && fixed == knots[degree]) {
    row = 0;
  }
  else if (fixed == knots.back() && fixed == knots[count]) {
    row = count - 1;
  }
  else {
    const auto copies = std::equal_range(knots.begin(), knots.end(), fixed);
    if (!(knots[degree] < fixed && fixed < knots[count]) || copies.second - copies.first != degree) {
      return {};
    }
    // Both adjacent spans share this original control row at a full knot.
    row = size_t(copies.second - knots.begin()) - degree - 1;
  }
  const size_t first = axis == 0 ? row : row * spline.u_count;
  const size_t last = first + (axis == 0 ? spline.u_count : 1);
  const double low = rim_knots[1], high = rim_knots[2];
  if (!(low < high) || rim_knots[0] != low || rim_knots[3] != high ||
      spline.weights[first] != spline.weights[last])
  {
    return {};
  }
  if (spatial && spatial->kind != CurveKind::Line && !affine_spline_carrier(*spatial)) {
    return {};
  }
  const bool check_line = spatial && spatial->kind == CurveKind::Line;
  Curve line = check_line ? *spatial : Curve{0, CurveKind::Line};
  const auto scale = exact::product_sum({{high}, {-low}});
  if (!scale) return {};
  for (int k = 0; k < 3; ++k) {
    const double a = spline.poles[first][k], b = spline.poles[last][k];
    const double o = uv.origin[along], d = uv.u[along];
    for (auto [component, numerator] : {
             std::pair{&line.origin[k], exact::product_sum({{a, high}, {-b, low}, {b, o}, {-a, o}})},
             std::pair{&line.u[k], exact::product_sum({{b, d}, {-a, d}})}})
    {
      auto value = check_line ? std::optional(*component) :
                               numerator ? exact::rounded_ratio(*numerator, *scale) : std::nullopt;
      if (!value || !numerator || !exact::accumulate_scaled(*numerator, *scale, -*value) ||
          numerator->back() != 0)
      {
        return {};
      }
      *component = *value;
    }
  }
  return line;
}

const Curve *exact_spline_line_rim(const SurfacePatch &chart,
                                  const Curve &line,
                                  const Coedge &use,
                                  Boundary border)
{
  if (line.kind != CurveKind::Line || !use.parameter_curve) {
    return nullptr;
  }
  const int axis = border.coordinate % 2;
  const double fixed = (border.end ? chart.domain.max : chart.domain.min)[axis];
  return exact_mapped_spline_line(chart.support, &line, *use.parameter_curve, axis, fixed) ?
             use.parameter_curve.get() : nullptr;
}

/** Verify that a stored trim is the original control row at a fully repeated knot. */
bool is_exact_spline_knot_rim(
    const Surface &support, const Curve &curve, const Curve &map, int fixed, size_t &work)
{
  if (!support.spline || !curve.spline || map.kind != CurveKind::Line) {
    return false;
  }
  const auto &surface = *support.spline;
  const auto &rim = *curve.spline;
  const int along = 1 - fixed;
  if (map.origin[along] != 0 || map.u[along] != 1 || map.u[fixed] != 0 ||
      rim.poles.size() + rim.knots.size() > work)
  {
    return false;
  }
  work -= rim.poles.size() + rim.knots.size();
  const std::array degrees{surface.u_degree, surface.v_degree};
  const std::array counts{surface.u_count, surface.v_count};
  const std::array knots{&surface.u_knots, &surface.v_knots};
  const auto &fixed_knots = *knots[fixed];
  const std::array active{fixed_knots[degrees[fixed]], fixed_knots[counts[fixed]]};
  const double parameter = map.origin[fixed];
  const auto [first, last] = std::equal_range(fixed_knots.begin(), fixed_knots.end(), parameter);
  if (parameter < active[0] || active[1] < parameter || last - first < degrees[fixed] ||
      rim.degree != degrees[along] || rim.knots != *knots[along] ||
      rim.poles.size() != counts[along])
  {
    return false;
  }
  // At the upper active knot use the polynomial from the left.
  const size_t row = parameter == active[1] ? first - fixed_knots.begin() - 1 :
                                              last - fixed_knots.begin() - degrees[fixed] - 1;
  if (row >= counts[fixed]) {
    return false;
  }
  const auto index = [&](size_t i) {
    return fixed == 0 ? i * surface.u_count + row : row * surface.u_count + i;
  };
  for (size_t i = 0; i < counts[along]; ++i) {
    if (rim.poles[i] != surface.poles[index(i)] ||
        exact::product_sum_sign({{rim.weights[i], surface.weights[index(0)]},
                                 {-surface.weights[index(i)], rim.weights[0]}}) != 0)
    {
      return false;
    }
  }
  return true;
}

struct ProjectedSplineRims {
  Surface plane;
  std::array<Curve, 2> curves;
};

std::optional<ProjectedSplineRims> project_coplanar_spline_rims(
    const std::array<const Curve *, 2> &curves, size_t &work)
{
  const auto &first = curves[0]->spline->poles;
  const auto &second = curves[1]->spline->poles;
  if (first.size() + second.size() > work / 4) {
    return {};
  }
  work -= first.size() + second.size();
  const auto project =
      [&](const Surface &plane,
          const PlanarProjection &projection) -> std::optional<ProjectedSplineRims> {
    ProjectedSplineRims result{plane, {}};
    size_t used = 0;
    const bool verified =
        project_planar_arc(*curves[0], plane, projection, result.curves[0], used, work) &&
        project_planar_arc(*curves[1], plane, projection, result.curves[1], used, work);
    work -= used;
    return verified ? std::optional(std::move(result)) : std::nullopt;
  };
  for (int axis = 0; axis < 3; ++axis) {
    const double level = first.front()[axis];
    const auto on_plane = [&](Vec3 p) { return p[axis] == level; };
    if (!std::ranges::all_of(first, on_plane) || !std::ranges::all_of(second, on_plane)) {
      continue;
    }
    Surface plane{0, SurfaceKind::Plane, first.front()};
    const PlanarProjection projection{(axis + 1) % 3, (axis + 2) % 3};
    plane.u[projection.x] = plane.v[projection.y] = 1;
    return project(plane, projection);
  }

  // Propose a basis from the original control points. The differences must
  // be exact, and every control from both carriers must lie on the plane.
  Surface plane{0, SurfaceKind::Plane, first.front()};
  for (const auto poles : {std::span(first), std::span(second)}) {
    for (Vec3 point : poles) {
      const Vec3 direction = point - plane.origin;
      if (direction == Vec3{}) {
        continue;
      }
      bool exact_direction = true;
      for (int axis = 0; axis < 3; ++axis) {
        exact_direction &= exact::product_sum_sign(
                               {{point[axis]}, {-plane.origin[axis]}, {-direction[axis]}}) == 0;
      }
      if (!exact_direction) {
        continue;
      }
      if (plane.u == Vec3{}) {
        plane.u = direction;
        continue;
      }
      plane.v = direction;
      if (const auto projection = planar_projection(plane)) {
        return project(plane, *projection);
      }
    }
  }
  return {};
}

}  // namespace

Surface lift_projected_spline_rim(const Curve &curve)
{
  const auto &spline = *curve.spline;
  RationalBSplineSurface data{
      spline.degree, 1, spline.knots, {0, 0, 1, 1}, spline.poles.size(), 2, {}, {}};
  for (double height : {-1., 1.}) {
    for (size_t i = 0; i < spline.poles.size(); ++i) {
      Vec3 p = spline.poles[i];
      p.z = height;
      data.poles.push_back(p);
      data.weights.push_back(spline.weights[i]);
    }
  }
  Surface result;
  result.kind = SurfaceKind::BSpline;
  result.spline = std::make_shared<const RationalBSplineSurface>(std::move(data));
  return result;
}

namespace {

using RimParameterBounds = std::array<std::array<double, 2>, 2>;

std::optional<std::vector<CurveSurfaceRootBounds>> projected_spline_rim_roots(
    const ProjectedSplineRims &rims,
    const std::array<const Edge *, 2> &edges,
    const Surface &lift,
    size_t &work)
{
  const auto [a_min, a_max] = std::minmax(edges[0]->start, edges[0]->end);
  const auto [b_min, b_max] = std::minmax(edges[1]->start, edges[1]->end);
  const size_t budget = std::min(work, size_t(4096));
  size_t remaining = budget;
  auto roots = bound_curve_surface_roots(
      rims.curves[0], {a_min, a_max}, {lift, {{b_min, 0}, {b_max, 1}}}, remaining);
  work -= budget - remaining;
  return roots;
}

RimParameterBounds rim_parameter_bounds(const CurveSurfaceRootBounds &root)
{
  return {root.parameter, std::array{root.chart.min[0], root.chart.max[0]}};
}

std::optional<OpenContact> paired_coplanar_spline_rim_contact(
    const Patches &charts,
    const std::array<Boundary, 2> &borders,
    std::array<const Edge *, 2> edges,
    std::array<const Curve *, 2> curves,
    const std::array<const Curve *, 2> &maps,
    const Point &traced,
    double tolerance,
    size_t &work,
    RimParameterBounds *r_brackets = nullptr)
{
  std::array<double, 2> seed;
  for (int side = 0; side < 2; ++side) {
    const int fixed = borders[side].coordinate % 2;
    if (!is_exact_spline_knot_rim(charts[side].support, *curves[side], *maps[side], fixed, work)) {
      return {};
    }
    seed[side] = traced[2 * side + 1 - fixed];
  }
  // Use the same order and original intervals on both incident face pairs.
  // That gives both cuts the same rounded parameters on the native rims.
  const bool swapped = edges[1]->id < edges[0]->id;
  if (swapped) {
    std::swap(edges[0], edges[1]);
    std::swap(curves[0], curves[1]);
    std::swap(seed[0], seed[1]);
  }
  const auto projected = project_coplanar_spline_rims(curves, work);
  if (!projected) {
    return {};
  }
  const Surface lift = lift_projected_spline_rim(projected->curves[1]);
  const auto roots = projected_spline_rim_roots(*projected, edges, lift, work);
  if (!roots) {
    return {};
  }
  std::optional<CurveSurfaceRootBounds> selected;
  for (const auto &root : *roots) {
    const auto limits = rim_parameter_bounds(root);
    bool nearby = true;
    for (int side = 0; side < 2; ++side) {
      const double width = std::abs(edges[side]->end - edges[side]->start) / 256;
      nearby &= seed[side] - width <= limits[side][1] && limits[side][0] <= seed[side] + width;
    }
    if (nearby) {
      if (selected) {
        return {};
      }
      selected = root;
    }
  }
  if (!selected) {
    return {};
  }
  for (int i = 0; i < 7 && work; ++i) {
    --work;
    const auto root = bound_curve_surface_root(
        projected->curves[0], selected->parameter, {lift, selected->chart});
    if (!root) {
      break;
    }
    selected = root;
  }
  auto limits = rim_parameter_bounds(*selected);
  std::array<double, 2> parameters;
  std::array<Vec3, 2> points;
  for (int side = 0; side < 2; ++side) {
    const auto bounds = bound_curve(*curves[side], limits[side][0], limits[side][1]);
    if (!bounds || length(bounds->max - bounds->min) > tolerance / 64) {
      return {};
    }
    parameters[side] = std::midpoint(limits[side][0], limits[side][1]);
    points[side] = evaluate(*curves[side], parameters[side]);
  }
  if (length(points[0] - points[1]) > tolerance / 32) {
    return {};
  }
  OpenContact contact{
      {0, points[0], {{edges[0]->id, parameters[0]}, {edges[1]->id, parameters[1]}}}, {}};
  if (swapped) {
    std::swap(parameters[0], parameters[1]);
    std::swap(limits[0], limits[1]);
  }
  if (r_brackets) {
    *r_brackets = limits;
  }
  for (int side = 0; side < 2; ++side) {
    const int fixed = borders[side].coordinate % 2;
    contact.coordinates[2 * side + fixed] = maps[side]->origin[fixed];
    contact.coordinates[2 * side + 1 - fixed] = parameters[side];
  }
  return contact;
}

std::optional<OpenContact> paired_spline_rim_contact(
    const Model &source,
    const Patches &charts,
    const std::array<std::optional<Rectangle>, 2> &rectangles,
    const std::array<Boundary, 2> &borders,
    const Point &traced,
    double tolerance,
    size_t &work)
{
  if (!rectangles[0] || !rectangles[1] || borders[0].coordinate >= 2 || borders[1].coordinate < 2)
  {
    return {};
  }
  std::array<const Edge *, 2> edges;
  std::array<const Curve *, 2> curves, maps;
  for (int side = 0; side < 2; ++side) {
    const Boundary border = borders[side];
    const Coedge *rim = rectangles[side]->sides[border.coordinate % 2][border.end];
    if (!rim) {
      return {};
    }
    const Coedge &use = *rim;
    edges[side] = edge(source, use.edge);
    curves[side] = curve(source, edges[side]->curve);
    maps[side] = use.parameter_curve.get();
    if (!maps[side])
      return {};
  }
  if (curves[0]->kind == CurveKind::BSpline && curves[1]->kind == CurveKind::BSpline) {
    return paired_coplanar_spline_rim_contact(
        charts, borders, edges, curves, maps, traced, tolerance, work);
  }
  for (int side = 0; side < 2; ++side) {
    const Coedge &use = *rectangles[side]->sides[borders[side].coordinate % 2][borders[side].end];
    if (!exact_spline_line_rim(charts[side], *curves[side], use, borders[side]))
      return {};
  }
  const auto root = certify_straight_trim_crossing(
      *curves[0], *edges[0], *curves[1], *edges[1], tolerance);
  if (!root) {
    return {};
  }
  OpenContact result{{0, root->position, {}}, {}};
  for (int side = 0; side < 2; ++side) {
    const int axis = borders[side].coordinate % 2, along = 1 - axis;
    const Curve &uv = *maps[side];
    exact::Expansion numerator;
    if (!exact::accumulate_scaled(numerator, root->denominator, uv.origin[along]) ||
        !exact::accumulate_scaled(numerator, root->numerators[side], uv.u[along]))
    {
      return {};
    }
    const auto value = exact::rounded_ratio(numerator, root->denominator);
    const auto &chart = charts[side].domain;
    if (!value ||
        !(chart.min[along] < std::nextafter(*value, -INFINITY) &&
          std::nextafter(*value, INFINITY) < chart.max[along]) ||
        std::abs(*value - traced[2 * side + along]) >
            chart_roundoff(chart.min[along], chart.max[along]))
    {
      return {};
    }
    result.coordinates[2 * side + axis] = uv.origin[axis];
    result.coordinates[2 * side + along] = *value;
    EdgeIntersectionParameter attachment{edges[side]->id, root->parameters[side], true};
    attachment.crossing_line = edges[1 - side]->id;
    result.event.attachments.push_back(std::move(attachment));
  }
  return result;
}

CurveSurfaceRootBounds refine_contour_rim_root(const Curve &carrier,
                                               SurfacePatch target,
                                               CurveSurfaceRootBounds root,
                                               size_t &work)
{
  for (int step = 0; step < 8 && work; ++step) {
    --work;
    target.domain = root.chart;
    const auto narrowed = bound_curve_surface_root(carrier, root.parameter, target);
    if (!narrowed) {
      break;
    }
    root = *narrowed;
  }
  return root;
}

std::optional<OpenContact> open_contour_contact(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const Patches &charts,
    const std::array<std::optional<Rectangle>, 2> &rectangles,
    const TraceSpan &span,
    Boundary boundary,
    BoundaryPlaneOptions &discovery,
    size_t max_cuts,
    size_t max_fit_segments,
    size_t &chart_work,
    size_t &fitting_work,
    PlanarNeighbors &neighbors,
    const std::array<SurfaceDomain, 2> &neighbor_domains)
{
  const int side = boundary.coordinate / 2, axis = boundary.coordinate % 2;
  const int along = 1 - axis, opposite = 1 - side;
  if (!rectangles[side] || !chart_work || !fitting_work) {
    return {};
  }
  const Coedge *rim_use = rectangles[side]->sides[axis][boundary.end];
  if (!rim_use) {
    return {};
  }
  const Coedge &use = *rim_use;
  const Edge &rim = *edge(source, use.edge);
  const Curve &carrier = *curve(source, rim.curve);
  if (cone_sphere_pair(charts[side].support.kind, charts[opposite].support.kind)) {
    return quadric_rim_contact(
        charts, use, rim, carrier, span, side, along, discovery, chart_work, fitting_work);
  }
  if (charts[side].support.kind != SurfaceKind::BSpline) {
    return {};
  }
  const Curve &map = *use.parameter_curve;
  if (carrier.kind == CurveKind::Line) {
    if (!exact_spline_line_rim(charts[side], carrier, use, boundary)) {
      return {};
    }
    const auto inverse = [&](double value) -> std::optional<double> {
      const auto numerator = exact::product_sum({{value}, {-map.origin[along]}});
      return numerator ? exact::rounded_ratio(*numerator, {map.u[along]}) : std::nullopt;
    };
    const auto a = inverse(span.box[side].min[along]);
    const auto b = inverse(span.box[side].max[along]);
    if (!a || !b) {
      return {};
    }
    const auto [low, high] = std::minmax(rim.start, rim.end);
    const std::array interval{std::max(low, std::nextafter(std::min(*a, *b), -INFINITY)),
                              std::min(high, std::nextafter(std::max(*a, *b), INFINITY))};
    const auto target = with_domains(charts, span.box)[opposite];
    --chart_work;
    auto root = bound_curve_surface_root(carrier, interval, target);
    if (!root) {
      const auto roots = bound_curve_surface_roots(carrier, interval, target, chart_work);
      if (!roots || roots->size() != 1) {
        return {};
      }
      root = roots->front();
    }
    if (!(low < root->parameter[0] && root->parameter[1] < high)) {
      return {};
    }
    const auto refined = refine_contour_rim_root(carrier, target, *root, chart_work);
    auto enclosure = refined;
    return reuse_neighbor_contact(source,
                                  faces,
                                  charts,
                                  side,
                                  use,
                                  refined,
                                  discovery,
                                  max_cuts,
                                  chart_work,
                                  fitting_work,
                                  neighbors,
                                  max_fit_segments,
                                  &enclosure);
  }
  if (carrier.kind != CurveKind::BSpline ||
      !is_exact_spline_knot_rim(charts[side].support, carrier, map, axis, fitting_work))
  {
    return {};
  }
  --chart_work;
  const auto [low, high] = std::minmax(rim.start, rim.end);
  const std::array interval{std::max(low, span.box[side].min[along]),
                            std::min(high, span.box[side].max[along])};
  const auto target = with_domains(charts, span.box)[opposite];
  auto root = bound_curve_surface_root(carrier, interval, target);
  if (!root) {
    // The exact control row also lets the root search evaluate the rim in its
    // original chart when the stored carrier's first interval is too wide.
    const auto roots = bound_mapped_spline_surface_roots(
        map, interval, charts[side].support, target, chart_work);
    if (roots && roots->size() == 1) {
      root = roots->front();
    }
  }
  if (!root || !(low < root->parameter[0] && root->parameter[1] < high)) {
    return {};
  }

  Patches neighbor_charts = charts;
  if (charts[opposite].support.kind == SurfaceKind::Cone) {
    // The planar section bounds the whole source trim, including its border
    // maps. The root certificate above uses only the local contour box.
    neighbor_charts[opposite].domain = neighbor_domains[opposite];
  }
  if (charts[opposite].support.kind == SurfaceKind::BSpline) {
    const auto refined = refine_contour_rim_root(carrier, target, *root, chart_work);
    auto enclosure = refined;
    return reuse_neighbor_contact(source,
                                  faces,
                                  neighbor_charts,
                                  side,
                                  use,
                                  refined,
                                  discovery,
                                  max_cuts,
                                  chart_work,
                                  fitting_work,
                                  neighbors,
                                  max_fit_segments,
                                  &enclosure);
  }
  return reuse_neighbor_contact(source,
                                faces,
                                neighbor_charts,
                                side,
                                use,
                                *root,
                                discovery,
                                max_cuts,
                                chart_work,
                                fitting_work,
                                neighbors);
}

std::optional<RegularRimRoot> find_rim_root(const Model &source,
                                            const Patches &charts,
                                            const std::array<Rectangle, 2> &rectangles,
                                            Box box,
                                            Boundary boundary,
                                            Id event,
                                            double tolerance,
                                            size_t &chart_work,
                                            size_t &conic_work)
{
  const int side = boundary.coordinate / 2, axis = boundary.coordinate % 2;
  const Surface &own = charts[side].support, &other = charts[1 - side].support;
  const Coedge &use = *rectangles[side].sides[axis][boundary.end];
  const Edge &trim = *edge(source, use.edge);
  const Curve &rim = *curve(source, trim.curve);
  const Curve &map = *use.parameter_curve;
  if ((own.kind != SurfaceKind::Cylinder && own.kind != SurfaceKind::Cone) || !chart_work) {
    return {};
  }
  auto other_patch = charts[1 - side];
  other_patch.domain = box[1 - side];
  if (axis == 0 && rim.kind == CurveKind::Line) {
    // A constant-angle chart boundary is a generator on the original support.
    // Isolate the root on the original line so both incident charts pick
    // the same native parameter even when their angular coordinates differ.
    const double speed = map.u.y;
    const Curve radial{0, CurveKind::Conic, own.origin, own.u, own.v};
    const Curve *profile = charts[side].profile;
    if (own.kind == SurfaceKind::Cone && !profile) {
      return {};
    }
    const Vec3 base = evaluate(own.kind == SurfaceKind::Cone ? *profile : radial, map.origin.x);
    const Vec3 generator = own.kind == SurfaceKind::Cone ? own.origin - base : own.w;
    const double rounding = 128 * std::numeric_limits<double>::epsilon() *
                            std::max({1.0, length(base), length(rim.origin), length(generator)});
    const double allowance = std::min(rounding, tolerance) / 6;
    const double parameter_scale = std::max({1.0, std::abs(trim.start), std::abs(trim.end)});
    if (speed == 0) {
      return {};
    }
    for (int k = 0; k < 3; ++k) {
      if (!affine_value_within(base[k], generator[k], map.origin.y, rim.origin[k], allowance) ||
          !affine_value_within(0, generator[k], speed, rim.u[k], allowance / parameter_scale))
      {
        return {};
      }
    }
    const auto native_parameter = [&](double v) { return (v - map.origin.y) / speed; };
    const double a = native_parameter(box[side].min[1]);
    const double b = native_parameter(box[side].max[1]);
    const double edge_low = std::min(trim.start, trim.end),
                 edge_high = std::max(trim.start, trim.end);
    const std::array interval{std::max(edge_low, std::nextafter(std::min(a, b), -INFINITY)),
                              std::min(edge_high, std::nextafter(std::max(a, b), INFINITY))};
    --chart_work;
    const auto root = bound_curve_surface_root(rim, interval, other_patch);
    if (!root || !(edge_low < root->parameter[0] && root->parameter[1] < edge_high)) {
      return {};
    }
    const auto roots = other.kind == SurfaceKind::Cone ?
                           (other_patch.profile ? intersect_line_cone(
                                rim, trim, *other_patch.profile, other.origin) : std::nullopt) :
                           intersect_line_quadric(rim, trim, other);
    if (!roots || roots->state != EdgePlaneState::Points || roots->tangent) {
      return {};
    }
    std::optional<RegularRimRoot> result;
    for (double t : roots->parameters) {
      if (root->parameter[0] <= t && t <= root->parameter[1]) {
        if (result) {
          return {};
        }
        result = RegularRimRoot{event, trim.id, rectangles[side].face, other.id, t};
      }
    }
    return result;
  }
  if (axis != 1 || own.kind != SurfaceKind::Cylinder || other.kind == SurfaceKind::Cone ||
      rim.kind != CurveKind::Conic || rim.u != own.u || rim.v != own.v ||
      map.origin.x != 0 || map.u.x != 1 || !chart_work || !conic_work)
  {
    return {};
  }
  // Equal angular coefficients make the deviation a constant translation
  // over the entire original rim. Bound its components before resolving the
  // endpoint against the actual carrier on that rim.
  const double rounding = 128 * std::numeric_limits<double>::epsilon() *
                          std::max({1.0, length(own.origin), length(own.w), length(rim.origin)});
  const double allowance = std::min(rounding, tolerance) / 3;
  for (int k = 0; k < 3; ++k) {
    if (!affine_value_within(own.origin[k], own.w[k], map.origin.y, rim.origin[k], allowance)) {
      return {};
    }
  }
  --chart_work;
  const auto root = bound_curve_surface_root(
      rim, {box[side].min[0], box[side].max[0]}, other_patch);
  if (!root) {
    return {};
  }
  const auto [low, high] = root->parameter;
  if (!(low > std::min(trim.start, trim.end) && high < std::max(trim.start, trim.end))) {
    return {};
  }
  const auto roots = intersect_conic_quadric(
      rim, trim, other, {tolerance, std::min<size_t>(conic_work, 131072), 4});
  if (!roots) {
    return {};
  }
  conic_work -= std::min(conic_work, roots->visited);
  if (roots->intersection.state != EdgePlaneState::Points ||
      roots->conic_brackets.size() != roots->intersection.parameters.size())
  {
    return {};
  }
  std::optional<RegularRimRoot> result;
  for (size_t i = 0; i < roots->conic_brackets.size(); ++i) {
    const auto [a, b] = roots->conic_brackets[i];
    if (b < low || high < a) {
      continue;
    }
    if (result || !(low < a && b < high)) {
      return {};
    }
    result = RegularRimRoot{
        event, trim.id, rectangles[side].face, other.id, roots->intersection.parameters[i]};
  }
  return result;
}

struct GeneratorJunction {
  Point uv;
  Vec3 position;
  std::optional<SurfaceCandidate> contact_cover;
};

std::optional<GeneratorJunction> generator_junction(const Patches &charts,
                                                     std::array<int, 2> side_ends,
                                                     size_t &work)
{
  using exact::Expansion;
  using Vector = std::array<Expansion, 3>;
  std::array<Vector, 2> origin, direction;
  Point uv{};
  for (int side = 0; side < 2; ++side) {
    const SurfacePatch &patch = charts[side];
    const Surface &s = patch.support;
    const Curve radial{0, CurveKind::Conic, s.origin, s.u, s.v};
    const bool cone = s.kind == SurfaceKind::Cone;
    if ((cone && !patch.profile) || (!cone && s.kind != SurfaceKind::Cylinder)) {
      return {};
    }
    uv[2 * side] = (side_ends[side] ? patch.domain.max : patch.domain.min)[0];
    const double angle = std::remainder(uv[2 * side], 2 * std::numbers::pi);
    const auto generator = native_endpoint_jet(cone ? *patch.profile : radial, angle, 1);
    if (!generator) {
      return {};
    }
    for (int axis = 0; axis < 3; ++axis) {
      origin[side][axis] = {0};
      direction[side][axis] = {cone ? s.origin[axis] : s.w[axis]};
      if (!exact::add_exact(origin[side][axis], generator->origin[axis]) ||
          !exact::add_exact(origin[side][axis], generator->offset[axis]) ||
          (cone && !exact::accumulate_scaled(direction[side][axis], origin[side][axis], -1)))
      {
        return {};
      }
    }
  }
  const auto add_product = [](Expansion &sum, const Expansion &a, const Expansion &b, int sign) {
    return std::all_of(b.begin(), b.end(), [&](long double factor) {
      return exact::accumulate_scaled(sum, a, sign * factor);
    });
  };
  const auto minor = [&](const Vector &a, const Vector &b, int i, int j)
      -> std::optional<Expansion> {
    Expansion value{0};
    if (!add_product(value, a[i], b[j], 1) || !add_product(value, a[j], b[i], -1)) {
      return {};
    }
    return value;
  };
  Vector difference = origin[1];
  for (int axis = 0; axis < 3; ++axis) {
    if (!exact::accumulate_scaled(difference[axis], origin[0][axis], -1)) {
      return {};
    }
  }
  for (int k = 0; k < 3; ++k) {
    const int i = (k + 1) % 3, j = (k + 2) % 3;
    const auto det = minor(direction[0], direction[1], i, j);
    if (!det || det->back() == 0) {
      continue;
    }
    const auto a = minor(difference, direction[1], i, j);
    const auto b = minor(difference, direction[0], i, j);
    Expansion residual{0};
    if (!a || !b || !add_product(residual, direction[0][k], *a, 1) ||
        !add_product(residual, direction[1][k], *b, -1) ||
        !add_product(residual, difference[k], *det, -1) || residual.back() != 0)
    {
      return {};
    }
    const std::array heights{exact::rounded_ratio(*a, *det), exact::rounded_ratio(*b, *det)};
    GeneratorJunction junction;
    for (int side = 0; side < 2; ++side) {
      const auto &height = heights[side];
      if (!height || !(charts[side].domain.min[1] < std::nextafter(*height, -INFINITY) &&
                       std::nextafter(*height, INFINITY) < charts[side].domain.max[1]))
      {
        return {};
      }
      uv[2 * side + 1] = *height;
    }
    for (int axis = 0; axis < 3; ++axis) {
      Expansion position{0};
      if (!add_product(position, origin[0][axis], *det, 1) ||
          !add_product(position, direction[0][axis], *a, 1))
      {
        return {};
      }
      const auto rounded = exact::rounded_ratio(position, *det);
      if (!rounded) {
        return {};
      }
      junction.position[axis] = *rounded;
    }
    junction.uv = uv;
    // At the exact common generator point, a strict derivative on the
    // whole arc box determines whether the two angular trims open to
    // opposite sides of the branch. Such a pair owns only the contact.
    for (double fraction : {.02, .005, .001}) {
      if (!work) {
        return {};
      }
      --work;
      Box box;
      for (int h = 0; h < 4; ++h) {
        const auto &domain = charts[h / 2].domain;
        const double radius = fraction * (domain.max[h % 2] - domain.min[h % 2]) *
                              (h == 0 ? .125 : 1);
        box[h / 2].min[h % 2] = uv[h] - radius;
        box[h / 2].max[h % 2] = uv[h] + radius;
      }
      std::array<std::array<double, 2>, 4> slopes;
      const auto proof = bound_surface_intersection_patch(with_domains(charts, box), 0, &slopes);
      if (proof.status != SurfacePatchStatus::RegularArc ||
          !(slopes[2][0] > 0 || slopes[2][1] < 0))
      {
        continue;
      }
      if ((side_ends[0] == side_ends[1]) != (slopes[2][0] > 0)) {
        junction.contact_cover = SurfaceCandidate{box[0], box[1]};
      }
      return junction;
    }
    return {};
  }
  return {};
}
}  // namespace

std::optional<Curve> exact_affine_spline_rim_lift(const Surface &support, const Curve &map)
{
  if ((map.u.x == 0) == (map.u.y == 0)) {
    return {};
  }
  const int axis = map.u.x == 0 ? 0 : 1;
  return exact_mapped_spline_line(support, nullptr, map, axis, map.origin[axis]);
}

std::optional<SurfaceDomain> rectangular_native_trim_domain(const Model &source, const Face &face)
{
  const auto rectangle = rectangular_trim(source, face);
  return rectangle ? std::optional(rectangle->domain) : std::nullopt;
}

std::optional<double> exact_cylinder_rim_height(const Curve &rim,
                                                const Curve &map,
                                                const Surface &cylinder)
{
  const auto offset = cylinder_rim_translation(rim, map, cylinder);
  return offset && std::all_of(offset->begin(), offset->end(), [](const auto &axis) {
           return axis.back() == 0;
         }) ?
             std::optional(map.origin.y) :
             std::nullopt;
}

std::optional<SurfaceDomain> exact_cylinder_height_domain(const Model &source, const Face &face)
{
  const auto rectangle = rectangular_trim(source, face);
  if (!rectangle) return {};
  const Surface &cylinder = *surface(source, face.surface);
  for (const Coedge *rim : rectangle->sides[1]) {
    const Curve &carrier = *curve(source, edge(source, rim->edge)->curve);
    if (!exact_cylinder_rim_height(carrier, *rim->parameter_curve, cylinder)) {
      return {};
    }
  }
  return rectangle->domain;
}

bool conic_root_outside_cylinder_height(const Curve &conic,
                                       const Surface &cylinder,
                                       const SurfaceDomain &domain,
                                       std::array<double, 2> bracket,
                                       size_t &work)
{
  if (bracket[0] >= bracket[1] || !work) {
    return false;
  }
  const auto bounds = bound_curve(conic, bracket[0], bracket[1]);
  const auto chart = bounds ? enclose_quadric_chart(cylinder, *bounds, domain) : std::nullopt;
  if (!chart) {
    return false;
  }
  if (chart->max[1] < domain.min[1] || chart->min[1] > domain.max[1]) {
    return true;
  }
  for (const bool upper : {false, true}) {
    const double height = (upper ? domain.max : domain.min)[1];
    if (chart->min[1] <= height && height <= chart->max[1] &&
        conic_cylinder_root_height_sign(conic, cylinder, height, bracket, work) ==
            (upper ? 1 : -1))
    {
      return true;
    }
  }
  return false;
}

static std::optional<RegularSurfaceCuts> collect_regular_surface_cuts_in_order(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work,
    size_t &conic_work)
try {
  const std::array faces{face(source, ids[0]), face(source, ids[1])};
  const auto first = rectangular_trim(source, *faces[0]),
             second = rectangular_trim(source, *faces[1]);
  if (!first || !second || !chart_work) {
    return {};
  }
  const Patches charts{native_chart(source, *surface(source, faces[0]->surface), first->domain),
                       native_chart(source, *surface(source, faces[1]->surface), second->domain)};
  Patches cover_charts = charts;
  for (SurfacePatch &patch : cover_charts) {
    for (int axis = 0; axis < 2; ++axis) {
      double &lo = patch.domain.min[axis], &hi = patch.domain.max[axis];
      const double rounding = chart_roundoff(lo, hi);
      lo = std::nextafter(lo - rounding, -std::numeric_limits<double>::infinity());
      hi = std::nextafter(hi + rounding, std::numeric_limits<double>::infinity());
    }
  }
  const auto certify_cover = [&](std::span<const SurfaceCandidate> boxes) {
    if (!chart_work) {
      return false;
    }
    SurfacePatchCoverageOptions limits;
    limits.max_boxes = chart_work;
    const auto proof = certify_surface_patch_coverage(cover_charts, boxes, limits);
    chart_work -= std::min(chart_work, proof.visited);
    return proof.status == SurfacePatchCoverageStatus::Complete;
  };
  if (certify_cover({})) {
    return RegularSurfaceCuts{};
  }
  const std::array rectangles{*first, *second};
  std::array<std::optional<GeneratorJunction>, 4> junctions;
  std::vector<SurfaceCandidate> accepted_cover;
  if (conical_generator_pair(charts[0].support.kind, charts[1].support.kind)) {
    for (int a = 0; a < 2; ++a) {
      for (int b = 0; b < 2; ++b) {
        auto &junction = junctions[2 * a + b];
        junction = generator_junction(charts, {a, b}, chart_work);
        if (junction && junction->contact_cover) {
          accepted_cover.push_back(*junction->contact_cover);
        }
      }
    }
    if (!accepted_cover.empty() && certify_cover(accepted_cover)) {
      return RegularSurfaceCuts{};
    }
  }
  const auto a = parametric_surface(source, charts[0].support.id, first->domain);
  const auto b = parametric_surface(source, charts[1].support.id, second->domain);
  if (!a || !b || !chart_work) {
    return {};
  }
  const Supports parametric{*a, *b};
  const double tolerance = options.discovery.tolerance.distance;
  SurfaceSearchOptions search_options;
  search_options.tracing.distance_tolerance = tolerance / 5000;
  search_options.tracing.max_step = .025;
  search_options.max_traces = 16;
  search_options.max_box_visits = chart_work;
  search_options.max_corrections = std::min<size_t>(chart_work, 4096);
  search_options.max_trace_points = options.max_map_segments;
  const auto search = search_surface_intersections(*a, *b, search_options);
  chart_work -= std::min(chart_work, search.cover.visited);
  RegularSurfaceCuts result;
  using BoundaryIdentity = std::pair<Id, double>;
  std::set<std::pair<BoundaryIdentity, BoundaryIdentity>> accepted_boundaries;
  std::set<BoundaryIdentity> used_roots;
  for (const SurfaceIntersectionTrace &trace : search.traces) {
    if (trace.end != SurfaceTraceEnd::Boundary || trace.points.size() < 2 || !chart_work) {
      continue;
    }
    for (int coordinate = 0; coordinate < 4; ++coordinate) {
      const auto branch = prove_branch(charts, parametric, trace, coordinate, chart_work);
      if (!branch) {
        continue;
      }
      const auto endpoint = [&](const Box &span,
                                const SurfaceIntersectionPoint &sample,
                                Boundary boundary,
                                Id event) -> std::optional<RegularRimRoot> {
        const auto certify = [&](Box box) {
          return find_rim_root(
              source, charts, rectangles, box, boundary, event, tolerance, chart_work, conic_work);
        };
        if (auto root = certify(span)) {
          return root;
        }
        // The tube was sized for tracing along the arc. The fixed-border
        // solve may need a smaller, balanced box around its endpoint.
        // Keep it within the proved tube and retain the original carrier.
        const Point point = coordinates(sample);
        for (double fraction : {1e-3, 1e-5, 1e-7}) {
          Box box = span;
          for (int k = 0; k < 4; ++k) {
            const int side = k / 2, axis = k % 2;
            const SurfaceDomain &domain = charts[side].domain;
            const double radius = (domain.max[axis] - domain.min[axis]) * fraction;
            box[side].min[axis] = std::max(box[side].min[axis], point[k] - radius);
            box[side].max[axis] = std::min(box[side].max[axis], point[k] + radius);
          }
          if (auto root = certify(box)) {
            return root;
          }
        }
        return {};
      };
      std::array<std::vector<RegularRimRoot>, 2> ends;
      std::array<const GeneratorJunction *, 2> shared{};
      for (size_t i = 0; i < ends.size(); ++i) {
        const auto &sides = branch->ends[i];
        const Box &box = i ? branch->boxes.back() : branch->boxes.front();
        if (sides.size() == 2) {
          const auto &junction = junctions[2 * sides[0].end + sides[1].end];
          if (!junction || junction->contact_cover) {
            break;
          }
          bool inside = true;
          for (int k = 0; k < 4; ++k) {
            inside &= box[k / 2].min[k % 2] < junction->uv[k] &&
                      junction->uv[k] < box[k / 2].max[k % 2];
          }
          if (!inside) {
            break;
          }
          shared[i] = &*junction;
        }
        for (Boundary boundary : sides) {
          const auto root = endpoint(box, i ? trace.points.back() : trace.points.front(), boundary,
                                     Id(result.events.size() + i + 1));
          if (!root) {
            ends[i].clear();
            break;
          }
          ends[i].push_back(*root);
        }
      }
      if (ends[0].empty() || ends[1].empty()) {
        continue;
      }

      // The original curve/support proof provides the same endpoint
      // identities even when the numerical search traces a branch twice.
      const BoundaryIdentity start{ends[0].front().edge, ends[0].front().parameter};
      const BoundaryIdentity end{ends[1].front().edge, ends[1].front().parameter};
      const auto [low, high] = std::minmax(start, end);
      const std::pair identity{low, high};
      if (start == end || accepted_boundaries.contains(identity)) {
        break;
      }
      if (result.cuts.size() == options.max_intervals || used_roots.contains(start) ||
          used_roots.contains(end))
      {
        return {};
      }
      std::vector<Fit> fitted;
      for (size_t i = 1; i < branch->points.size(); ++i) {
        const auto patch = with_domains(charts, branch->boxes[i - 1]);
        if (!append_fitted_arc(branch->points[i - 1],
                               branch->points[i],
                               patch,
                               parametric,
                               coordinate,
                               10 * tolerance,
                               options.max_map_segments - result.segments,
                               chart_work,
                               fitting_work,
                               fitted))
        {
          fitted.clear();
          break;
        }
      }
      if (fitted.empty()) {
        continue;
      }
      result.segments += fitted.size();
      Curve spatial = join_fitted_segments(fitted, -1);
      std::array<std::optional<Vec3>, 2> endpoint_updates;
      std::array<std::array<std::optional<Vec3>, 2>, 2> map_updates;
      for (size_t end = 0; end < endpoint_updates.size(); ++end) {
        const RegularRimRoot &first = ends[end].front();
        const Edge &edge = *blender::solid::edge(source, first.edge);
        const Vec3 position = shared[end] ? shared[end]->position :
                                            evaluate(*curve(source, edge.curve), first.parameter);
        const Vec3 fitted_end = evaluate(spatial, end == 0 ? 0 : double(fitted.size()));
        const double error = length(position - fitted_end);
        const double rounding = 128 * std::numeric_limits<double>::epsilon() *
                                std::max({1.0, length(position), length(fitted_end)});
        if (error > rounding || shared[end]) {
          // The numerical trace may end a few more rounding steps from the
          // proved root. Keep the exact same original edge identity that the
          // adjacent chart will use, then recheck the complete fitted maps.
          if (!(error <= tolerance / 16)) {
            return {};
          }
          endpoint_updates[end] = position;
        }
        IntersectionEvent event{first.event, position, {}};
        for (size_t i = 0; i < ends[end].size(); ++i) {
          const RegularRimRoot &root = ends[end][i];
          const Edge &original = *blender::solid::edge(source, root.edge);
          if (shared[end] && length(evaluate(*curve(source, original.curve), root.parameter) -
                                    position) > std::min(rounding, tolerance / 16))
          {
            return {};
          }
          if (endpoint_updates[end]) {
            const Boundary boundary = branch->ends[end][i];
            const size_t side = boundary.coordinate / 2;
            const Coedge &rim = *rectangles[side].sides[boundary.coordinate % 2][boundary.end];
            map_updates[side][end] = evaluate(*rim.parameter_curve, root.parameter);
          }
          event.attachments.push_back({root.edge, root.parameter});
          result.rims.push_back(root);
        }
        result.events.push_back(std::move(event));
      }
      const auto attach = [](const Curve &curve, const auto &points) {
        auto spline = *curve.spline;
        if (points[0]) {
          spline.poles.front() = *points[0];
        }
        if (points[1]) {
          spline.poles.back() = *points[1];
        }
        return *bspline_curve(spline);
      };
      const bool adjusted = endpoint_updates[0] || endpoint_updates[1];
      if (adjusted) {
        spatial = attach(spatial, endpoint_updates);
      }
      IntersectionCurve cut{Id(result.cuts.size() + 1),
                            std::move(spatial),
                            0,
                            double(fitted.size()),
                            ends[0].front().event,
                            ends[1].front().event,
                            {}};
      for (int side = 0; side < 2; ++side) {
        Curve map = join_fitted_segments(fitted, side);
        if (adjusted) {
          if (map_updates[side][0] || map_updates[side][1]) {
            map = attach(map, map_updates[side]);
          }
          if (!fitting_work) {
            return {};
          }
          const auto proof = check_parameter_curve(cut.curve, map, charts[side].support,
              {0, 0, {}, cut.start, cut.end}, tolerance, charts[side].profile,
              charts[side].other_profile, fitting_work);
          fitting_work -= std::min(fitting_work, std::max(size_t(1), proof.visited));
          if (proof.status != ParameterCurveStatus::Verified) {
            return {};
          }
        }
        cut.uses.push_back({ids[side], false, std::make_shared<const Curve>(map), tolerance});
      }
      result.cuts.push_back(std::move(cut));
      accepted_boundaries.insert(identity);
      used_roots.insert(start);
      used_roots.insert(end);
      for (const Box &box : branch->boxes)
        accepted_cover.push_back({box[0], box[1]});
      // Publish the batch only after every root on the complete finite
      // charts is accounted for by one of these independently joined arcs.
      if (certify_cover(accepted_cover)) {
        return result;
      }
      break;
    }
  }
  return {};
}
catch (const std::exception &) {
  return {};
}

std::optional<RegularSurfaceCuts> collect_regular_surface_cuts(const Model &source,
                                                               const std::array<Id, 2> &ids,
                                                               PlanarQuadricGraphOptions options,
                                                               size_t &chart_work,
                                                               size_t &fitting_work,
                                                               size_t &conic_work)
{
  if (auto result = collect_regular_surface_cuts_in_order(
          source, ids, options, chart_work, fitting_work, conic_work))
  {
    return result;
  }
  if (!chart_work || !fitting_work || !conic_work) {
    return {};
  }
  // The numerical seed search and tube construction can favor one chart.
  // Try the other ordering with the same shared work and proof requirements.
  std::swap(options.charts[0], options.charts[1]);
  return collect_regular_surface_cuts_in_order(
      source, {ids[1], ids[0]}, options, chart_work, fitting_work, conic_work);
}

struct SplineKnotRim {
  const Edge *edge;
  const Curve *curve;
  int fixed;
  bool upper;
};

/** A positive-weight patch stays strictly on one side of the given plane
 * except at its one planar rim. A collapsed transverse row may also lie on
 * the plane, since its whole image is already an endpoint of that rim. */
static int spline_patch_rim_side(const RationalBSplineSurface &patch,
                          const SplineKnotRim &rim,
                          const Surface &plane,
                          size_t &work)
{
  if (patch.poles.size() > work) {
    return 0;
  }
  work -= patch.poles.size();
  const int along = 1 - rim.fixed;
  const std::array count{patch.u_count, patch.v_count};
  const size_t boundary = rim.upper ? count[rim.fixed] - 1 : 0;
  const bool collapsed_start = collapsed_spline_boundary(patch, along, false).has_value();
  const bool collapsed_end = collapsed_spline_boundary(patch, along, true).has_value();
  int side = 0;
  for (size_t j = 0; j < patch.v_count; ++j) {
    for (size_t i = 0; i < patch.u_count; ++i) {
      const std::array coordinate{i, j};
      const Curve p{0, CurveKind::Line, patch.poles[j * patch.u_count + i]};
      const auto sign = exact::line_plane_sign(plane, p, 0);
      if (!sign) {
        return 0;
      }
      if (coordinate[rim.fixed] == boundary) {
        if (*sign) {
          return 0;
        }
        continue;
      }
      if (!*sign && ((collapsed_start && coordinate[along] == 0) ||
                     (collapsed_end && coordinate[along] + 1 == count[along])))
      {
        continue;
      }
      if (!*sign || (side && side != *sign)) {
        return 0;
      }
      side = *sign;
    }
  }
  return side;
}

static bool prove_isolated_spline_rim_contacts(const Model &source,
                                        const std::array<const Face *, 2> &faces,
                                        const Patches &charts,
                                        size_t &work)
{
  const std::array patches{enclosing_spline_span(charts[0]), enclosing_spline_span(charts[1])};
  if (!patches[0] || !patches[1] || !work) {
    return false;
  }
  std::array<std::vector<SplineKnotRim>, 2> rims;
  for (int side = 0; side < 2; ++side) {
    const auto rectangle = rectangular_trim(source, *faces[side], true);
    if (!rectangle || !std::ranges::all_of(faces[side]->outer, [&](const Coedge &use) {
          return spline_trim_in_chart(
              *use.parameter_curve, *edge(source, use.edge), charts[side].domain);
        }))
    {
      return false;
    }
    for (int fixed = 0; fixed < 2; ++fixed) {
      for (bool upper : {false, true}) {
        const Coedge *use = rectangle->sides[fixed][upper];
        if (!use) {
          continue;
        }
        const Edge &e = *edge(source, use->edge);
        const Curve &c = *curve(source, e.curve);
        if (c.kind == CurveKind::BSpline &&
            is_exact_spline_knot_rim(charts[side].support, c, *use->parameter_curve, fixed, work))
        {
          rims[side].push_back({&e, &c, fixed, upper});
        }
      }
    }
  }
  for (const SplineKnotRim &first : rims[0]) {
    for (const SplineKnotRim &second : rims[1]) {
      const auto projected = project_coplanar_spline_rims({first.curve, second.curve}, work);
      if (!projected) {
        continue;
      }
      const int side = spline_patch_rim_side(*patches[0]->spline, first, projected->plane, work);
      if (!side ||
          side != -spline_patch_rim_side(*patches[1]->spline, second, projected->plane, work))
      {
        continue;
      }
      const auto lift = lift_projected_spline_rim(projected->curves[1]);
      if (projected_spline_rim_roots(*projected, {first.edge, second.edge}, lift, work)) {
        // Complete, transverse rim roots are isolated points. The incident
        // face pairs that produce a cut independently attach its endpoints.
        return true;
      }
    }
  }
  return false;
}

static std::optional<RegularSurfaceCuts> collect_surface_contours_with_step(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work,
    const std::array<SurfaceDomain, 2> *chart_limits,
    double step,
    double chord_tolerance,
    bool &found_contour,
    BoundaryPlaneOptions &remaining,
    std::optional<int> trim_without_crossings = std::nullopt)
try {
  const std::array faces{face(source, ids[0]), face(source, ids[1])};
  const std::array supports{surface(source, faces[0]->surface), surface(source, faces[1]->surface)};
  std::array<std::optional<MappedConeTrim>, 2> trims;
  const auto domain = [&](int side) -> std::optional<SurfaceDomain> {
    if (auto rectangle = closed_trim_domain(source, *faces[side])) {
      return rectangle;
    }
    const auto &support = *supports[side];
    if (!chart_limits || support.kind != SurfaceKind::Cone ||
        supports[1 - side]->kind != SurfaceKind::Sphere)
    {
      return {};
    }
    const Curve &profile = *curve(source, support.curve);
    const auto frame = ConeFrame::from(profile, support.origin);
    const IdIndex<Edge> edges(source.edges);
    if (frame) {
      if (auto cone = conical_trim_domain(*faces[side], edges)) {
        trims[side] = prepare_mapped_cone_trim(*faces[side], edges, *frame, *cone, nullptr);
        if (trims[side]) {
          return cone;
        }
      }
    }
    return {};
  };
  const auto first = domain(0), second = domain(1);

  if (!first || !second || !options.max_intervals || !options.max_map_segments || !chart_work ||
      !fitting_work)
  {
    return {};
  }
  if (chart_limits) {
    const std::array domains{*first, *second};
    for (size_t side = 0; side < domains.size(); ++side) {
      for (int axis = 0; axis < 2; ++axis) {
        if (!((*chart_limits)[side].min[axis] <= domains[side].min[axis] &&
              domains[side].max[axis] <= (*chart_limits)[side].max[axis]))
        {
          return {};
        }
      }
    }
  }
  Patches charts{native_chart(source, *surface(source, faces[0]->surface), *first),
                 native_chart(source, *surface(source, faces[1]->surface), *second)};
  if (supports[0]->kind == SurfaceKind::BSpline && supports[1]->kind == SurfaceKind::BSpline) {
    const size_t allowance = std::min(chart_work / 8, size_t(8192));
    size_t remaining = allowance;
    const bool isolated = prove_isolated_spline_rim_contacts(source, faces, charts, remaining);
    chart_work -= allowance - remaining;
    if (isolated) {
      return RegularSurfaceCuts{};
    }
  }
  const auto a = parametric_surface(source, charts[0].support.id, *first);
  const auto b = parametric_surface(source, charts[1].support.id, *second);
  if (!a || !b) {
    return {};
  }
  const Supports parametric{*a, *b};
  const double tolerance = options.discovery.tolerance.distance;
  SurfaceSearchOptions search_options;
  search_options.tracing.distance_tolerance = tolerance / 5000;
  search_options.tracing.chord_tolerance = chord_tolerance;
  search_options.tracing.max_step = step;
  search_options.max_traces = 16;
  search_options.max_box_visits = chart_work;
  search_options.max_corrections = std::min<size_t>(chart_work, 4096);
  search_options.max_trace_points = options.max_map_segments;
  auto search = search_surface_intersections(*a, *b, search_options);
  chart_work -= std::min(chart_work,
                         search.cover.visited + search.corrections + search.trace_points);

  const auto admits_clamped_rim = [](SurfaceKind kind) {
    return kind == SurfaceKind::BSpline || kind == SurfaceKind::Cone;
  };
  const auto first_kind = charts[0].support.kind, second_kind = charts[1].support.kind;
  const bool cone_sphere = cone_sphere_pair(first_kind, second_kind);
  const bool clamped_rim = admits_clamped_rim(first_kind) && admits_clamped_rim(second_kind) &&
                           (first_kind == SurfaceKind::BSpline || second_kind == SurfaceKind::BSpline);
  const bool allow_open = chart_limits && (clamped_rim || cone_sphere);
  const std::array rectangles{allow_open ? rectangular_trim(source, *faces[0], true) : std::nullopt,
                              allow_open ? rectangular_trim(source, *faces[1], true) : std::nullopt};
  struct Contour {
    const SurfaceIntersectionTrace *trace;
    std::vector<TraceSpan> spans;
    Box extent;
    std::optional<std::array<Boundary, 2>> ends;
    std::array<std::optional<PairedSplineContact>, 2> paired;
  };
  std::vector<Contour> contours;
  std::vector<SurfaceCandidate> boxes;
  for (auto &trace : search.traces) {
    std::optional<std::array<Boundary, 2>> ends;
    std::array<std::optional<PairedSplineContact>, 2> paired;
    if (allow_open && trace.end == SurfaceTraceEnd::Boundary && trace.points.size() >= 3) {
      ends.emplace();
      bool located = true;
      for (int end = 0; end < 2; ++end) {
        const Point point = coordinates(end == 0 ? trace.points.front() : trace.points.back());
        const auto borders = crossing_sides(charts, point);
        if (borders.size() == 2 && chart_work) {
          --chart_work;
          if (auto contact = paired_spline_rim_contact(
                  source, charts, rectangles, {borders[0], borders[1]}, point, tolerance, chart_work))
          {
            paired[end] = PairedSplineContact{{borders[1]}, std::move(*contact)};
            // Only the interval proof extends the original polynomial span.
            // The trace and the stored coedges use the actual chart.
            charts[1].continue_boundary_spans = true;
          }
        }
        if (borders.size() != 1 && !paired[end]) {
          located = false;
          break;
        }
        (*ends)[end] = borders[0];
      }
      if (!located) {
        continue;
      }
    }
    found_contour |= trace.end == SurfaceTraceEnd::Closed || ends.has_value();

    auto spans = prove_regular_trace(charts, trace, parametric, ends, chart_work, paired);
    if (!spans && ends && trace.points.size() > 4) {
      // A tiny terminal step can leave the preceding proof box too close
      // to the second rim. Retry with one terminal span covering both steps.
      bool shortened = false;
      for (int end = 0; end < 2; ++end) {
        if (!paired[end]) {
          continue;
        }
        const size_t count = trace.points.size();
        const size_t anchor = end ? count - 1 : 0;
        const size_t nearby = end ? count - 2 : 1;
        const size_t interior = end ? count - 3 : 2;
        const double terminal_step = length(trace.points[anchor].position -
                                            trace.points[nearby].position);
        const double previous_step = length(trace.points[nearby].position -
                                            trace.points[interior].position);
        if (terminal_step < previous_step / 8) {
          trace.points.erase(trace.points.begin() + nearby);
          shortened = true;
        }
      }
      if (shortened) {
        spans = prove_regular_trace(charts, trace, parametric, ends, chart_work, paired);
      }
    }
    if (!spans) {
      continue;
    }
    Box extent = spans->front().box;
    for (const auto &span : *spans) {
      for (int side = 0; side < 2; ++side) {
        for (int axis = 0; axis < 2; ++axis) {
          extent[side].min[axis] = std::min(extent[side].min[axis], span.box[side].min[axis]);
          extent[side].max[axis] = std::max(extent[side].max[axis], span.box[side].max[axis]);
        }
      }
    }
    // Each accepted contour is separate in both maps. A repeated trace
    // need not be counted twice, and the complete cover below rejects any
    // additional component that these boxes do not account for.
    const auto separate = [&](const Contour &contour) {
      for (int side = 0; side < 2; ++side) {
        bool disjoint = false;
        for (int axis = 0; axis < 2; ++axis) {
          disjoint |= extent[side].max[axis] < contour.extent[side].min[axis] ||
                      contour.extent[side].max[axis] < extent[side].min[axis];
        }
        if (!disjoint) {
          return false;
        }
      }
      return true;
    };
    if (!std::all_of(contours.begin(), contours.end(), separate)) {
      continue;
    }
    if (contours.size() == options.max_intervals) {
      break;
    }
    for (const auto &span : *spans) {
      boxes.push_back({span.box[0], span.box[1]});
    }
    contours.push_back({&trace, std::move(*spans), extent, ends, std::move(paired)});
  }
  // A complete cover can certify that a candidate pair has no finite arc.
  const bool spline_pair = first_kind == SurfaceKind::BSpline && second_kind == SurfaceKind::BSpline;
  if ((!cone_sphere && !spline_pair && contours.empty()) || !chart_work) {
    return {};
  }
  std::array<std::optional<Surface>, 2> continued;
  for (int side = 0; side < 2; ++side) {
    if (charts[side].continue_boundary_spans) {
      continued[side] = enclosing_spline_span(charts[side]);
    }
  }
  const auto for_proof = [&](int side) {
    if (continued[side]) {
      return SurfacePatch{*continued[side], charts[side].domain, nullptr, nullptr, true};
    }
    return charts[side];
  };
  const Patches proof_charts{for_proof(0), for_proof(1)};
  const auto cover = certify_surface_patch_coverage(
      proof_charts, boxes, {chart_work, std::min<size_t>(16000000, chart_work * 512), 64});
  chart_work -= std::min(chart_work, cover.visited + (cover.comparisons + 511) / 512);

  if (cover.status != SurfacePatchCoverageStatus::Complete) {
    return {};
  }

  const auto membership = [&](int side, const SurfaceDomain &box) -> std::optional<bool> {
    if (!remaining.max_junction_visits) {
      return {};
    }
    const auto location = trims[side]->region.classify_enclosure(
        box.min, box.max, remaining.max_junction_visits);
    remaining.max_junction_visits -= std::min(remaining.max_junction_visits, location.visited);
    return location.status == UVArrangementStatus::Success ? std::optional(location.inside) :
                                                             std::nullopt;
  };
  RegularSurfaceCuts result;
  PlanarNeighbors neighbors;

  for (const Contour &contour : contours) {
    // The search covers the enclosing charts. Prove the whole contour's
    // membership in each curved trim before keeping or discarding it.
    bool inside = true;
    for (int side = 0; side < 2; ++side) {
      if (!trims[side]) {
        continue;
      }
      if (trim_without_crossings == side) {
        // A complete boundary search excluded crossings. One point on the
        // connected contour therefore determines its membership in the trim.
        const size_t i = contour.spans.size() / 2;
        const TraceSpan &span = contour.spans[i];
        const int axis = span.coordinate;
        Box slice = span.box;
        const double value = std::midpoint(coordinates(contour.trace->points[i])[axis],
                                           coordinates(contour.trace->points[i + 1])[axis]);
        slice[axis / 2].min[axis % 2] = slice[axis / 2].max[axis % 2] = value;
        if (!chart_work) {
          return {};
        }
        --chart_work;
        const auto root = bound_surface_intersection_patch(with_domains(charts, slice), axis);
        if (root.status != SurfacePatchStatus::UniqueRoot) {
          return {};
        }
        const auto witness = membership(side, root.enclosure[side]);
        if (!witness) {
          return {};
        }
        inside &= *witness;
        continue;
      }
      const auto expected = membership(side, contour.spans.front().box[side]);
      if (!expected) {
        return {};
      }
      for (const auto &span : std::span(contour.spans).subspan(1)) {
        if (membership(side, span.box[side]) != expected) {
          return {};
        }
      }
      inside &= *expected;
    }
    if (!inside) {
      continue;
    }
    const auto &trace = *contour.trace;
    std::optional<OpenContact> start, end;
    if (contour.ends) {
      const auto locate = [&](int terminal, const TraceSpan &span) -> std::optional<OpenContact> {
        if (const auto &paired = contour.paired[terminal]) {
          return paired->contact;
        }
        return open_contour_contact(source, faces, charts, rectangles, span,
                                     (*contour.ends)[terminal], remaining, options.max_intervals,
                                     options.max_map_segments, chart_work, fitting_work, neighbors,
                                     *chart_limits);
      };
      start = locate(0, contour.spans.front());
      end = locate(1, contour.spans.back());
      if (!start || !end) {
        return {};
      }
    }
    std::vector<Fit> fitted;
    for (size_t i = 0; i < contour.spans.size(); ++i) {
      const auto &span = contour.spans[i];
      const Patches patches = with_domains(proof_charts, span.box);
      const Point a = start && i == 0 ? start->coordinates : coordinates(trace.points[i]);
      const Point b = end && i + 1 == contour.spans.size() ? end->coordinates :
                                                            coordinates(trace.points[i + 1]);
      if (!append_fitted_arc(a,
                             b,
                             patches,
                             parametric,
                             span.coordinate,
                             10 * tolerance,
                             options.max_map_segments - result.segments,
                             chart_work,
                             fitting_work,
                             fitted))
      {
        return {};
      }
    }

    const Id event = result.events.size() + 1;
    auto spatial = join_fitted_segments(
        fitted, -1, end ? end->event.position : fitted.front().spatial.origin);
    if (start) {
      auto data = *spatial.spline;
      data.poles.front() = start->event.position;
      spatial = *bspline_curve(data);
    }
    IntersectionCurve cut{Id(result.cuts.size() + 1),
                          std::move(spatial),
                          0,
                          double(fitted.size()),
                          event,
                          end ? event + 1 : event,
                          {}};
    for (int side = 0; side < 2; ++side) {
      struct Arc {
        Curve map;
        Edge edge;
        SurfaceBounds bounds;
      };
      std::vector<Arc> arcs;
      for (size_t i = 0; i < fitted.size(); ++i) {
        if (!fitting_work) {
          return {};
        }
        --fitting_work;
        const size_t next = (i + 1) % fitted.size();
        const bool last = i + 1 == fitted.size();
        const Vec3 terminal = end && last ?
                                  Vec3{end->coordinates[2 * side], end->coordinates[2 * side + 1], 0} :
                                  fitted[next].maps[side].origin;
        Curve map = join_fitted_segments(
            std::span<const Fit>(fitted).subspan(i, 1), side, terminal);
        const Edge use{0, 0, {Id(i + 1), Id(last && !end ? 1 : i + 2)}, 0, 1};
        const auto bounds = bound_curve(map, 0, 1);
        const auto &domain = charts[side].domain;
        if (!bounds || !monotone_fitted_uv(map, use)) {
          return {};
        }
        if (contour.ends) {
          // Positive Bernstein weights keep the interior of the fitted map
          // inside the face when its only boundary control is an endpoint.
          for (size_t pole = 0; pole < map.spline->poles.size(); ++pole) {
            const Vec3 uv = map.spline->poles[pole];
            std::optional<int> terminal;
            if (i == 0 && pole == 0) {
              terminal = 0;
            }
            else if (last && pole + 1 == map.spline->poles.size()) {
              terminal = 1;
            }
            for (int axis = 0; axis < 2; ++axis) {
              const Boundary *border = nullptr;
              if (terminal) {
                const auto &primary = (*contour.ends)[*terminal];
                const auto &paired = contour.paired[*terminal];
                const int coordinate = 2 * side + axis;
                if (primary.coordinate == coordinate) {
                  border = &primary;
                }
                else if (paired) {
                  const auto found = std::ranges::find(
                      paired->dependent, coordinate, &Boundary::coordinate);
                  if (found != paired->dependent.end()) {
                    border = &*found;
                  }
                }
              }
              if (border && border->coordinate == 2 * side + axis) {
                if (uv[axis] != (border->end ? domain.max[axis] : domain.min[axis])) {
                  return {};
                }
              }
              else if (!(domain.min[axis] < uv[axis] && uv[axis] < domain.max[axis])) {
                return {};
              }
            }
          }
        }
        else if (domain.min[0] >= bounds->min.x || bounds->max.x >= domain.max[0] ||
                 domain.min[1] >= bounds->min.y || bounds->max.y >= domain.max[1])
        {
          return {};
        }
        if (trims[side]) {
          // Check the stored map independently of the trace. A long section
          // near the rim may need smaller enclosures to establish membership.
          const auto verify_trim = [&](const auto &visit,
                                       const SurfaceBounds &box,
                                       double low,
                                       double high,
                                       int depth) -> bool {
            const auto location = membership(side,
                                             {{box.min.x, box.min.y}, {box.max.x, box.max.y}});
            if (location) {
              return *location;
            }
            const double middle = std::midpoint(low, high);
            if (!fitting_work || !remaining.max_junction_visits || depth == 16 ||
                !(low < middle && middle < high))
            {
              return false;
            }
            --fitting_work;
            const auto left = bound_curve(map, low, middle);
            const auto right = bound_curve(map, middle, high);
            return left && right && visit(visit, *left, low, middle, depth + 1) &&
                   visit(visit, *right, middle, high, depth + 1);
          };
          if (!verify_trim(verify_trim, *bounds, 0, 1, 0)) {
            return {};
          }
        }
        arcs.push_back({std::move(map), use, *bounds});
      }
      // Check the actual stored pieces for a simple cut in both charts,
      // including the cyclic join for a closed contour.
      for (size_t i = 0; i < arcs.size(); ++i) {
        for (size_t j = i + 1; j < arcs.size(); ++j) {
          if (!fitting_work) {
            return {};
          }
          --fitting_work;
          const auto &x = arcs[i], &y = arcs[j];
          const bool disjoint = x.bounds.max.x < y.bounds.min.x ||
                                y.bounds.max.x < x.bounds.min.x ||
                                x.bounds.max.y < y.bounds.min.y || y.bounds.max.y < x.bounds.min.y;
          if (!disjoint &&
              !fitted_uv_interiors_separate(x.map, x.edge, y.map, y.edge, fitting_work))
          {
            return {};
          }
        }
      }
      const Vec3 terminal = end ?
          Vec3{end->coordinates[2 * side], end->coordinates[2 * side + 1], 0} :
          fitted.front().maps[side].origin;
      Curve map = join_fitted_segments(fitted, side, terminal);
      cut.uses.push_back(
          {ids[side], false, std::make_shared<const Curve>(std::move(map)), tolerance});
    }
    if (start) {
      start->event.id = event;
      end->event.id = event + 1;
      result.events.push_back(std::move(start->event));
      result.events.push_back(std::move(end->event));
    }
    else {
      result.events.push_back({event, evaluate(cut.curve, 0), {}});
    }
    result.cuts.push_back(std::move(cut));
    result.segments += fitted.size();
  }
  result.spline_visits = options.discovery.max_spline_visits - remaining.max_spline_visits;
  result.conic_visits = options.discovery.max_conic_visits - remaining.max_conic_visits;
  result.spline_coefficient_updates = options.discovery.max_spline_coefficient_updates -
                                      remaining.max_spline_coefficient_updates;
  result.junction_visits = options.discovery.max_junction_visits - remaining.max_junction_visits;
  return result;
}
catch (const std::exception &) {
  return {};
}

static std::optional<RegularSurfaceCuts> collect_cone_contour_crossings(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work,
    BoundaryPlaneOptions &remaining);

std::optional<RegularSurfaceCuts> collect_surface_contours(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work,
    const std::array<SurfaceDomain, 2> *chart_limits)
{
  bool found_contour = false;
  auto remaining = options.discovery;
  auto result = collect_surface_contours_with_step(
      source, ids, options, chart_work, fitting_work, chart_limits, .01, 1e-5, found_contour,
      remaining);
  if (result || !found_contour || !chart_work || !fitting_work) {
    return result;
  }
  if (std::none_of(ids.begin(), ids.end(), [&](Id id) {
        return surface(source, face(source, id)->surface)->kind == SurfaceKind::Cone;
      }))
  {
    return {};
  }
  // A traced contour can turn too far within one proposal for a regular arc
  // proof. Repeat with shorter steps while charging the same shared budgets.
  result = collect_surface_contours_with_step(
      source, ids, options, chart_work, fitting_work, chart_limits, .0025, 4e-6, found_contour,
      remaining);
  if (!result && chart_limits && chart_work && fitting_work) {
    return collect_cone_contour_crossings(source, ids, options, chart_work, fitting_work, remaining);
  }
  return result;
}

static std::optional<RegularSurfaceCuts> collect_trimmed_regular_branches_with_step(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    std::span<const RegularTrimContact> contacts,
    const std::array<const UVTrimClassifier *, 2> &trims,
    size_t &chart_work,
    size_t &fitting_work,
    size_t &trim_work,
    const std::array<int, 2> *plane_trim_axes,
    double step,
    double chord_tolerance = 1e-5,
    bool allow_closed = false,
    bool first_proposal = false)
try {
  const size_t crossings = std::count_if(contacts.begin(), contacts.end(), [](const auto &contact) {
    return contact.toggles_overlap();
  });
  const bool has_nontoggling_contacts = crossings != contacts.size();
  const bool has_common_rim = std::ranges::any_of(contacts, &RegularTrimContact::common_rim_contact);
  if ((!has_common_rim && crossings % 2) || crossings / 2 > options.max_intervals || !chart_work ||
      !fitting_work || !trim_work)
  {
    return {};
  }
  const Surface &first_support = *surface(source, face(source, ids[0])->surface);
  const Surface &second_support = *surface(source, face(source, ids[1])->surface);
  Patches charts{native_chart(source, first_support, options.charts[0]),
                  native_chart(source, second_support, options.charts[1])};
  const auto first = parametric_surface(source, first_support.id, charts[0].domain);
  const auto second = parametric_surface(source, second_support.id, charts[1].domain);
  if (!first || !second) {
    return {};
  }
  const Supports parametric{*first, *second};
  const double tolerance = options.discovery.tolerance.distance;
  SurfaceSearchOptions search_options;
  search_options.tracing.distance_tolerance = tolerance / 5000;
  search_options.tracing.chord_tolerance = chord_tolerance;
  search_options.tracing.max_step = step;
  search_options.max_traces = 16;
  search_options.max_box_visits = chart_work;
  search_options.max_corrections = std::min<size_t>(4096, chart_work);
  search_options.max_trace_points = std::min(chart_work, options.max_map_segments);
  const auto trace_from_rims = [&]() -> std::optional<SurfaceIntersectionTrace> {
    if (contacts.size() != 2 || chart_work < 4) {
      return {};
    }
    // An interior guess between verified rim points can seed the trace.
    // Its eventual coverage proof still accounts for every finite branch.
    std::array<SurfaceUV, 2> seed;
    for (int side = 0; side < 2; ++side) {
      for (int axis = 0; axis < 2; ++axis) {
        seed[side][axis] = std::lerp(contacts[0].maps[side][axis], contacts[1].maps[side][axis], .125);
      }
    }
    auto tracing = search_options.tracing;
    tracing.max_points = std::min({tracing.max_points, chart_work - 1,
                                   options.max_map_segments});
    auto trace = trace_surface_intersection(*first, *second, seed[0], seed[1], tracing);
    chart_work -= 1 + trace.points.size();
    if (trace.end == SurfaceTraceEnd::Boundary ||
        (allow_closed && trace.end == SurfaceTraceEnd::Closed))
    {
      return trace;
    }
    return {};
  };
  const bool seed_from_rims = options.discovery.prefer_trimmed_spline_contours && has_common_rim;
  auto rim_trace = seed_from_rims ? trace_from_rims() : std::nullopt;
  search_options.max_box_visits = chart_work;
  search_options.max_corrections = std::min(search_options.max_corrections, chart_work);
  search_options.max_trace_points = std::min(search_options.max_trace_points, chart_work);
  auto search = first_proposal ? find_surface_intersection_proposal(*first, *second, search_options) :
                                 search_surface_intersections(*first, *second, search_options);
  chart_work -= std::min(chart_work,
                         search.cover.visited + search.corrections + search.trace_points);
  if (rim_trace) {
    // Keep looking for loops even when the verified rim seed proposes an
    // open branch. A finite pair can have both types at the same time.
    std::erase_if(search.traces, [](const auto &trace) {
      return trace.end != SurfaceTraceEnd::Closed;
    });
    search.traces.insert(search.traces.begin(), std::move(*rim_trace));
  }
  else if (search.traces.empty() && !seed_from_rims && !has_nontoggling_contacts) {
    if (auto trace = trace_from_rims()) {
      search.traces.push_back(std::move(*trace));
    }
  }
  struct TrimmedBranch {
    std::vector<Point> points;
    std::vector<TraceSpan> spans;
    std::vector<const RegularTrimContact *> ordered;
    std::vector<size_t> contact_spans;
    std::vector<const RegularTrimContact *> located;
    bool closed_in_trim = false;
  };
  std::vector<TrimmedBranch> branches;
  std::vector<bool> assigned(contacts.size());
  std::vector<SurfaceCandidate> boxes;
  const auto contains = [](const Box &outer, const Box &inner) {
    for (int side = 0; side < 2; ++side) {
      for (int axis = 0; axis < 2; ++axis) {
        if (!(outer[side].min[axis] < inner[side].min[axis] &&
              inner[side].max[axis] < outer[side].max[axis]))
        {
          return false;
        }
      }
    }
    return true;
  };
  const auto disjoint = [](const Box &a, const Box &b) {
    for (int side = 0; side < 2; ++side) {
      for (int axis = 0; axis < 2; ++axis) {
        if (a[side].max[axis] < b[side].min[axis] || b[side].max[axis] < a[side].min[axis]) {
          return true;
        }
      }
    }
    return false;
  };
  std::vector<Box> enclosures;
  struct ContactBoundaries {
    std::optional<Boundary> primary;
    std::vector<Boundary> dependent;
  };
  std::vector<ContactBoundaries> contact_boundaries;
  bool needs_terminal_contact = false;
  for (const auto &contact : contacts) {
    Box extent = contact.enclosure;
    ContactBoundaries terminal;
    for (int side = 0; side < 2; ++side) {
      const auto &domain = options.charts[side];
      for (int axis = 0; axis < 2; ++axis) {
        extent[side].min[axis] = std::min(extent[side].min[axis], contact.maps[side][axis]);
        extent[side].max[axis] = std::max(extent[side].max[axis], contact.maps[side][axis]);
        if (domain.min[axis] < extent[side].min[axis] &&
            extent[side].max[axis] < domain.max[axis])
        {
          continue;
        }
        const bool high = extent[side].max[axis] >= domain.max[axis];
        const double fixed = high ? domain.max[axis] : domain.min[axis];
        const bool can_pair = contact.corner_contact ||
                              (contact.common_rim_contact && terminal.dependent.empty() &&
                               (!terminal.primary || terminal.primary->coordinate / 2 != side));
        if ((terminal.primary && !can_pair) || charts[side].support.kind != SurfaceKind::BSpline ||
            contact.maps[side][axis] != fixed ||
            (contact.event.attachments.size() != 1 && !contact.common_rim_contact &&
             !contact.corner_contact))
        {
          return {};
        }
        const auto &spline = *charts[side].support.spline;
        const auto &knots = axis == 0 ? spline.u_knots : spline.v_knots;
        const int degree = axis == 0 ? spline.u_degree : spline.v_degree;
        const size_t count = axis == 0 ? spline.u_count : spline.v_count;
        const double limit = high ? knots[count] : knots[degree];
        const auto [first, last] = std::equal_range(knots.begin(), knots.end(), fixed);
        // A terminal trace can end on an original trim at a continuous
        // internal knot, or at the active endpoint of an unclamped spline.
        // This proof fixes the coordinate in the chart and contracts the
        // crossing on its retained side. A paired dependent continuation
        // still needs the existing clamped boundary rule.
        if ((terminal.primary && fixed != (high ? knots.back() : knots.front())) ||
            (fixed != limit && last - first > degree))
        {
          return {};
        }
        const Face &owner = *face(source, ids[side]);
        const auto has_fixed_trim = [&](const auto &loop) {
          if (loop.size() > chart_work) {
            throw std::runtime_error("Clamped contact proof exhausted its edge budget");
          }
          chart_work -= loop.size();
          return std::any_of(loop.begin(), loop.end(), [&](const Coedge &use) {
            if (!use.parameter_curve || std::ranges::none_of(contact.event.attachments,
                [&](const EdgeIntersectionParameter &hit) { return use.edge == hit.edge; })) {
              return false;
            }
            const Curve &map = *use.parameter_curve;
            if (map.kind == CurveKind::Line) {
              return map.origin[axis] == fixed && map.u[axis] == 0;
            }
            if (map.kind != CurveKind::BSpline || !map.spline) {
              return false;
            }
            if (map.spline->poles.size() > chart_work) {
              throw std::runtime_error("Clamped contact proof exhausted its control budget");
            }
            chart_work -= map.spline->poles.size();
            // With positive weights, a constant control coordinate stays
            // on this knot limit over the whole original trim.
            return std::all_of(map.spline->poles.begin(), map.spline->poles.end(), [&](Vec3 pole) {
              return pole[axis] == fixed;
            });
          });
        };
        if (!has_fixed_trim(owner.outer) &&
            !std::any_of(owner.holes.begin(), owner.holes.end(), has_fixed_trim))
        {
          return {};
        }
        // This original trim is identically on the requested chart limit.
        // Its rounded root enclosure can be held to that exact coordinate.
        const Boundary boundary{2 * side + axis, int(high)};
        if (!terminal.primary) {
          terminal.primary = boundary;
        }
        else {
          terminal.dependent.push_back(boundary);
        }
        extent[side].min[axis] = extent[side].max[axis] = fixed;
      }
    }
    needs_terminal_contact |= terminal.primary.has_value();
    // Use the first limit as the free coordinate. The remaining sides
    // can need local continuation so their root enclosures can contract.
    for (Boundary boundary : terminal.dependent) {
      charts[boundary.coordinate / 2].continue_boundary_spans = true;
    }
    contact_boundaries.push_back(terminal);
    enclosures.push_back(extent);
  }
  const auto interval_inside = [&](const Box &box, int axis, double value) -> std::optional<bool> {
    const int side = axis / 2, coordinate = axis % 2;
    if (!chart_work || !trim_work) {
      return {};
    }
    Box slice = box;
    slice[side].min[coordinate] = slice[side].max[coordinate] = value;
    --chart_work;
    auto root = bound_surface_intersection_patch(with_domains(charts, slice), axis);
    if (root.status != SurfacePatchStatus::UniqueRoot) {
      return {};
    }
    for (int refine = 0; refine < 2 && chart_work; ++refine) {
      --chart_work;
      const auto narrowed = bound_surface_intersection_patch(
          with_domains(charts, root.enclosure), axis);
      if (narrowed.status != SurfacePatchStatus::UniqueRoot) {
        break;
      }
      root = narrowed;
    }
    bool inside = true;
    for (size_t s = 0; s < trims.size(); ++s) {
      if (!trims[s]) {
        continue;
      }
      SurfaceDomain enclosure = root.enclosure[s];
      if (s == 0 && plane_trim_axes) {
        // The planar trim uses the exact projection of the original
        // boundary. Project the native-chart enclosure into that frame.
        for (int k = 0; k < 2; ++k) {
          const int world = (*plane_trim_axes)[k];
          const double du = first_support.u[world], dv = first_support.v[world];
          for (bool upper : {false, true}) {
            const double u = (upper == (du >= 0) ? root.enclosure[s].max :
                                                   root.enclosure[s].min)[0];
            const double v = (upper == (dv >= 0) ? root.enclosure[s].max :
                                                   root.enclosure[s].min)[1];
            const auto value = exact::product_sum({{first_support.origin[world]},
                                                   {du, u},
                                                   {dv, v}});
            const auto stored = value ? exact::rounded_ratio(*value, {1}) : std::nullopt;
            if (!stored) {
              return {};
            }
            (upper ? enclosure.max : enclosure.min)[k] = std::nextafter(
                *stored, upper ? INFINITY : -INFINITY);
          }
        }
      }
      const auto location = trims[s]->classify_enclosure(enclosure.min, enclosure.max, trim_work);
      trim_work -= std::min(trim_work, location.visited);
      if (location.status != UVArrangementStatus::Success) {
        return {};
      }
      inside &= location.inside;
    }
    return inside;
  };
  const auto piecewise = [&](const SurfaceIntersectionTrace &trace)
      -> std::optional<TrimmedBranch> {
    const bool closed = trace.end == SurfaceTraceEnd::Closed;
    std::optional<std::array<Boundary, 2>> ends;
    std::array<std::optional<PairedSplineContact>, 2> paired;
    if (!closed) {
      ends.emplace();
      for (int end = 0; end < 2; ++end) {
        const Point traced = coordinates(end ? trace.points.back() : trace.points.front());
        const auto borders = crossing_sides(charts, traced);
        if (borders.empty()) {
          return {};
        }
        if (borders.size() == 1 &&
            std::ranges::none_of(contacts, &RegularTrimContact::corner_contact))
        {
          (*ends)[end] = borders.front();
          continue;
        }
        const Point neighbor = coordinates(end ? trace.points[trace.points.size() - 2] :
                                                 trace.points[1]);
        const auto matches = [](Boundary a, Boundary b) {
          return a.coordinate == b.coordinate && a.end == b.end;
        };
        for (size_t i = 0; i < contacts.size(); ++i) {
          if (!chart_work) {
            return {};
          }
          --chart_work;
          const auto &boundary = contact_boundaries[i];
          if (boundary.dependent.empty()) {
            continue;
          }
          const auto contains_border = [&](Boundary border) {
            return matches(border, *boundary.primary) ||
                   std::ranges::any_of(boundary.dependent, [&](Boundary dependent) {
                     return matches(border, dependent);
                   });
          };
          if ((!contacts[i].corner_contact && borders.size() != 2) ||
              !std::ranges::all_of(borders, contains_border))
          {
            continue;
          }
          const auto &contact = contacts[i];
          const Point point{contact.maps[0][0], contact.maps[0][1],
                            contact.maps[1][0], contact.maps[1][1]};
          bool near = true;
          for (int k = 0; k < 4; ++k) {
            const auto &domain = charts[k / 2].domain;
            // This proposes an authored endpoint. The terminal span then
            // proves the curve with that exact contact included in its box.
            const double margin = std::max(chart_roundoff(domain.min[k % 2], domain.max[k % 2]),
                                           .125 * std::abs(neighbor[k] - traced[k]));
            near &= std::abs(point[k] - traced[k]) <= margin;
          }
          if (!near) {
            continue;
          }
          if (paired[end]) {
            return {};
          }
          (*ends)[end] = *boundary.primary;
          paired[end] = PairedSplineContact{boundary.dependent, {contact.event, point}};
        }
        if (!paired[end]) {
          if (borders.size() != 1) {
            return {};
          }
          (*ends)[end] = borders.front();
        }
      }
    }
    TrimmedBranch branch;
    const bool can_refine = paired[0] || paired[1] || (closed && seed_from_rims);
    auto spans = prove_regular_trace(charts,
                                     trace,
                                     parametric,
                                     ends,
                                     chart_work,
                                     paired,
                                     can_refine ? &branch.points : nullptr,
                                     options.max_map_segments);
    if (!spans) {
      return {};
    }
    branch.spans = std::move(*spans);
    if (!can_refine) {
      branch.points.reserve(trace.points.size());
      for (const auto &point : trace.points) {
        branch.points.push_back(coordinates(point));
      }
    }
    struct Location {
      const RegularTrimContact *contact;
      size_t span;
      double order;
      bool terminal = false;
    };
    std::vector<Location> locations;
    // Position original trim contacts in the ordered trace, even where no
    // single chart coordinate increases along the entire contour.
    for (size_t index = 0; index < contacts.size(); ++index) {
      const Box &bounds = enclosures[index];
      std::optional<Location> location;
      if (contact_boundaries[index].primary) {
        if (!ends) {
          continue;
        }
        const Boundary &limit = *contact_boundaries[index].primary;
        const int k = limit.coordinate, side = k / 2, axis = k % 2;
        // The numerical trace identifies the side it reached. Verify the
        // contact at the stored boundary coordinate of the certified span.
        const auto &domain = charts[side].domain;
        const double fixed = (limit.end ? domain.max : domain.min)[axis];
        for (size_t end = 0; end < ends->size(); ++end) {
          if ((*ends)[end].coordinate != k || (*ends)[end].end != limit.end) {
            continue;
          }
          const size_t i = end == 0 ? 0 : branch.spans.size() - 1;
          const auto &span = branch.spans[i];
          const auto &span_domain = span.box[side];
          const double span_limit = (limit.end ? span_domain.max : span_domain.min)[axis];
          if (span.coordinate != k || span_limit != fixed || bounds[side].min[axis] != fixed ||
              bounds[side].max[axis] != fixed)
          {
            continue;
          }
          bool contained = true;
          for (int other = 0; other < 4; ++other) {
            if (other != k) {
              contained &= span.box[other / 2].min[other % 2] < bounds[other / 2].min[other % 2] &&
                           bounds[other / 2].max[other % 2] < span.box[other / 2].max[other % 2];
            }
          }
          if (contained) {
            if (assigned[index] || location) {
              return {};
            }
            // The terminal span proves a unique root with this coordinate
            // held fixed. The independently bounded contact lies in that box.
            const bool increasing = branch.points[i][k] < branch.points[i + 1][k];
            location = Location{&contacts[index], i, increasing ? fixed : -fixed, true};
          }
        }
        if (location) {
          locations.push_back(*location);
        }
        continue;
      }
      bool overlaps = false;
      for (size_t i = 0; i < branch.spans.size(); ++i) {
        if (!trim_work) {
          return {};
        }
        --trim_work;
        const auto &span = branch.spans[i];
        const int k = span.coordinate;
        const double a = branch.points[i][k], b = branch.points[i + 1][k];
        const auto [lo, hi] = std::minmax(a, b);
        if (!(lo < bounds[k / 2].max[k % 2] && bounds[k / 2].min[k % 2] < hi)) {
          continue;
        }
        if (contains(span.box, bounds) && lo < bounds[k / 2].min[k % 2] &&
            bounds[k / 2].max[k % 2] < hi)
        {
          if (location || assigned[index]) {
            return {};
          }
          const auto &along = bounds[k / 2];
          const double order = a < b ? along.min[k % 2] : -along.max[k % 2];
          location = Location{&contacts[index], i, order};
        }
        else {
          overlaps |= !disjoint(span.box, bounds);
        }
      }
      if (location) {
        locations.push_back(*location);
      }
      else if (overlaps) {
        // An ambiguous contact cannot be skipped when clipping a trace.
        return {};
      }
    }
    const bool common_rim = std::ranges::any_of(locations, [](const Location &location) {
      return location.contact->common_rim_contact;
    });
    if (!common_rim && std::count_if(locations.begin(), locations.end(), [](const Location &location) {
          return location.contact->toggles_overlap();
        }) % 2)
    {
      return {};
    }
    std::sort(locations.begin(), locations.end(), [](const Location &a, const Location &b) {
      return std::pair{a.span, a.order} < std::pair{b.span, b.order};
    });
    bool inside_at_start = false, expected_inside = false;
    for (size_t i = 0; i <= locations.size(); ++i) {
      const Location *before = i ? &locations[i - 1] : nullptr;
      const Location *after = i < locations.size() ? &locations[i] : nullptr;
      if (before && before->contact->toggles_overlap()) {
        expected_inside = !expected_inside;
      }
      if ((!before && after && after->terminal) || (!after && before && before->terminal)) {
        // No part of this trace lies beyond its authored chart limit.
        continue;
      }
      const size_t span = std::midpoint(before ? before->span : 0,
                                       after ? after->span : branch.spans.size() - 1);
      const int k = branch.spans[span].coordinate;
      double a = branch.points[span][k], b = branch.points[span + 1][k];
      const bool increasing = a < b;
      const auto bound = [&](const Location &root, bool tail) {
        const auto &r = enclosures[root.contact - contacts.data()][k / 2];
        return (tail == increasing ? r.max : r.min)[k % 2];
      };
      if (before && before->span == span) {
        a = bound(*before, true);
      }
      if (after && after->span == span) {
        b = bound(*after, false);
      }
      const double mid = std::midpoint(a, b);
      const bool interior = increasing ? a < mid && mid < b : b < mid && mid < a;
      if (!interior) {
        return {};
      }
      const auto inside = interval_inside(branch.spans[span].box, k, mid);
      if (inside && closed && i == 0) {
        inside_at_start = expected_inside = *inside;
      }
      if (inside && before && before->contact->common_rim_contact) {
        // Both trims can change at once. The bounded material sample on
        // this interval sets the initial state for the next ordinary rim.
        expected_inside = *inside;
      }
      if (!inside || *inside != expected_inside || (*inside && !closed && (!before || !after))) {
        return {};
      }
      if (*inside && before && after) {
        branch.ordered.insert(branch.ordered.end(), {before->contact, after->contact});
        branch.contact_spans.insert(branch.contact_spans.end(), {before->span, after->span});
      }
    }
    if (inside_at_start && locations.empty()) {
      if (!seed_from_rims) {
        return {};
      }
      // The complete rim inventory and this certified interior sample
      // place the entire joined contour inside both trims.
      branch.closed_in_trim = true;
      return branch;
    }
    if (inside_at_start) {
      // Retain the interval that wraps across the beginning of a closed trace.
      branch.ordered.insert(branch.ordered.end(),
                            {locations.back().contact, locations.front().contact});
      branch.contact_spans.insert(branch.contact_spans.end(),
                                  {locations.back().span, locations.front().span + branch.spans.size()});
    }
    for (const Location &location : locations) {
      branch.located.push_back(location.contact);
    }
    return branch;
  };
  for (SurfaceIntersectionTrace trace : search.traces) {
    const bool closed = trace.end == SurfaceTraceEnd::Closed;
    const bool retain_closed = allow_closed || has_nontoggling_contacts || seed_from_rims;
    if ((trace.end != SurfaceTraceEnd::Boundary && !(retain_closed && closed)) ||
        trace.points.size() < 2)
    {
      continue;
    }
    bool accepted = false;
    for (int axis = 0; !closed && !needs_terminal_contact && !has_nontoggling_contacts && axis < 4 && chart_work;
         ++axis)
    {
      if (coordinates(trace.points.front())[axis] > coordinates(trace.points.back())[axis]) {
        std::reverse(trace.points.begin(), trace.points.end());
      }
      auto branch = prove_branch(charts, parametric, trace, axis, chart_work);
      if (!branch || !chart_work) {
        continue;
      }
      const int side = axis / 2, coordinate = axis % 2;
      const auto range = [&](const RegularTrimContact &contact) {
        const auto &bounds = enclosures[&contact - contacts.data()][side];
        return std::array{bounds.min[coordinate], bounds.max[coordinate]};
      };
      std::vector<const RegularTrimContact *> ordered;
      bool uncertain_contact = false;
      for (size_t i = 0; i < contacts.size(); ++i) {
        bool attached = false, overlaps = false;
        for (const Box &box : branch->boxes) {
          if (!trim_work) {
            return {};
          }
          --trim_work;
          if (contains(box, enclosures[i])) {
            attached = true;
            break;
          }
          overlaps |= !disjoint(box, enclosures[i]);
        }
        if (attached) {
          ordered.push_back(&contacts[i]);
        }
        else if (overlaps) {
          // A crossing near a span boundary cannot be ignored when deciding
          // which intervals lie inside the original trims.
          uncertain_contact = true;
          break;
        }
      }
      if (uncertain_contact || ordered.size() % 2 ||
          std::any_of(ordered.begin(), ordered.end(), [&](const auto *contact) {
            return assigned[contact - contacts.data()];
          }))
      {
        continue;
      }
      std::sort(ordered.begin(), ordered.end(), [&](const auto *a, const auto *b) {
        return range(*a)[0] < range(*b)[0];
      });
      bool joined = true;
      // A strict witness between complete, ordered crossings identifies which
      // portions of the branch are inside all of the original trims.
      for (size_t i = 0; i <= ordered.size() && joined; ++i) {
        const double lo = i ? range(*ordered[i - 1])[1] : coordinates(trace.points.front())[axis];
        const double hi = i < ordered.size() ? range(*ordered[i])[0] :
                                               coordinates(trace.points.back())[axis];
        const double value = std::midpoint(lo, hi);
        if (!(lo < value && value < hi)) {
          joined = false;
          break;
        }
        const auto box = std::find_if(
            branch->boxes.begin(), branch->boxes.end(), [&](const Box &b) {
              return b[side].min[coordinate] < value && value < b[side].max[coordinate];
            });
        joined = box != branch->boxes.end() &&
                 interval_inside(*box, axis, value) == std::optional(bool(i % 2));
      }
      if (!joined) {
        continue;
      }

      for (const auto *contact : ordered) {
        assigned[contact - contacts.data()] = true;
      }
      std::vector<TraceSpan> spans;
      spans.reserve(branch->boxes.size());
      for (const Box &box : branch->boxes) {
        boxes.push_back({box[0], box[1]});
        spans.push_back({box, axis});
      }
      branches.push_back({std::move(branch->points), std::move(spans), std::move(ordered), {}, {}});
      accepted = true;
      break;
    }
    if (!accepted && chart_work && trim_work) {
      if (auto branch = piecewise(trace)) {
        for (const auto *contact : branch->located) {
          assigned[contact - contacts.data()] = true;
        }
        for (const auto &span : branch->spans) {
          boxes.push_back({span.box[0], span.box[1]});
        }
        branches.push_back(std::move(*branch));
      }
    }
  }
  if (!chart_work || !std::all_of(assigned.begin(), assigned.end(), [](bool found) { return found; })) {
    return {};
  }
  // Prove completeness against the accepted branches and the retained trims.
  // Another branch of the supports can only be omitted with strict clearance
  // from at least one finite face.
  const auto coverage = certify_trimmed_surface_coverage(
      charts, boxes, trims, {chart_work, std::min<size_t>(16000000, chart_work * 512), 64},
      trim_work);
  chart_work -= std::min(chart_work, coverage.visited + (coverage.comparisons + 511) / 512);
  if (coverage.status != SurfacePatchCoverageStatus::Complete) {
    return {};
  }

  RegularSurfaceCuts result;
  const auto attach_map = [&](IntersectionCurve &cut, const Edge &interval, int side, Curve map) {
    if (!simple_fitted_uv(map, interval, fitting_work) || !fitting_work) {
      return false;
    }
    const auto proof = check_parameter_curve(cut.curve,
                                             map,
                                             charts[side].support,
                                             interval,
                                             tolerance,
                                             charts[side].profile,
                                             charts[side].other_profile,
                                             fitting_work);
    fitting_work -= std::min(fitting_work, std::max<size_t>(1, proof.visited));
    if (proof.status != ParameterCurveStatus::Verified) {
      return false;
    }
    cut.uses.push_back({ids[side], false, std::make_shared<const Curve>(std::move(map)), tolerance});
    return true;
  };
  for (const auto &[points, spans, ordered, contact_spans, located, closed_in_trim] : branches) {
    if (closed_in_trim) {
      if (result.cuts.size() == options.max_intervals) {
        return {};
      }
      std::vector<Fit> fitted;
      for (size_t i = 0; i < spans.size(); ++i) {
        if (!append_fitted_arc(points[i],
                               points[i + 1],
                               with_domains(charts, spans[i].box),
                               parametric,
                               spans[i].coordinate,
                               10 * tolerance,
                               options.max_map_segments - result.segments,
                               chart_work,
                               fitting_work,
                               fitted))
        {
          return {};
        }
      }
      if (fitted.empty()) {
        return {};
      }
      const Id event = result.events.size() + 1;
      const Edge interval{0, 0, {event, event}, 0, double(fitted.size())};
      auto spatial = join_fitted_segments(fitted, -1, fitted.front().spatial.origin);
      IntersectionCurve cut{Id(result.cuts.size() + 1),
                            std::move(spatial),
                            interval.start,
                            interval.end,
                            event,
                            event,
                            {}};
      for (int side = 0; side < 2; ++side) {
        Curve map = join_fitted_segments(fitted, side, fitted.front().maps[side].origin);
        if (trims[side]) {
          // Check the stored fit independently of the certified source arc.
          for (size_t i = 0; i < fitted.size(); ++i) {
            if (!trim_work) {
              return {};
            }
            const auto box = bound_curve(map, double(i), double(i + 1));
            if (!box) {
              return {};
            }
            const auto location = trims[side]->classify_enclosure(
                {box->min.x, box->min.y}, {box->max.x, box->max.y}, trim_work);
            trim_work -= std::min(trim_work, std::max(size_t(1), location.visited));
            if (location.status != UVArrangementStatus::Success || !location.inside) {
              return {};
            }
          }
        }
        if (!attach_map(cut, interval, side, std::move(map))) {
          return {};
        }
      }
      result.events.push_back({event, fitted.front().spatial.origin, {}});
      result.cuts.push_back(std::move(cut));
      result.segments += fitted.size();
      continue;
    }
    for (size_t i = 0; i < ordered.size(); i += 2) {
      if (result.cuts.size() == options.max_intervals) {
        return {};
      }
      const auto &start = *ordered[i], &end = *ordered[i + 1];
      const auto coords = [](const RegularTrimContact &point) {
        const auto &maps = point.fit_maps ? *point.fit_maps : point.maps;
        return Point{maps[0][0], maps[0][1], maps[1][0], maps[1][1]};
      };
      const Point begin = coords(start), finish = coords(end);
      std::vector<Fit> fits;
      const bool local = !contact_spans.empty();
      const size_t first = local ? contact_spans[i] : 0;
      const size_t last = local ? contact_spans[i + 1] : spans.size() - 1;
      for (size_t span = first; span <= last; ++span) {
        const size_t index = span % spans.size();
        const int axis = spans[index].coordinate;
        Point a = points[index], b = points[index + 1];
        if (!local && (b[axis] <= begin[axis] || a[axis] >= finish[axis])) {
          continue;
        }
        if ((local && span == first) || (!local && a[axis] <= begin[axis])) {
          a = begin;
        }
        if ((local && span == last) || (!local && b[axis] >= finish[axis])) {
          b = finish;
        }
        if (!append_fitted_arc(a,
                               b,
                               with_domains(charts, spans[index].box),
                               parametric,
                               axis,
                               10 * tolerance,
                               options.max_map_segments - result.segments,
                               chart_work,
                               fitting_work,
                               fits))
        {
          return {};
        }
      }
      if (fits.empty()) {
        return {};
      }
      auto spatial = *join_fitted_segments(fits, -1, end.event.position).spline;
      spatial.poles.front() = start.event.position;
      if (first_support.kind == SurfaceKind::Plane) {
        for (Vec3 &pole : spatial.poles) {
          if (!fitting_work) {
            return {};
          }
          --fitting_work;
          const auto point = exact_plane_point(pole, first_support, tolerance / 64, [] {});
          if (point) {
            pole = *point;
          }
          // The chart map below verifies every control against the plane,
          // including poles whose exact Cartesian coordinates cannot be stored.
        }
      }
      const Id event = result.events.size() + 1;
      const Edge interval{0, 0, {}, 0, double(fits.size())};
      IntersectionCurve cut{Id(result.cuts.size() + 1),
                            *bspline_curve(spatial),
                            interval.start,
                            interval.end,
                            event,
                            event + 1,
                            {}};
      for (int s = 0; s < 2; ++s) {
        const auto uv = [s](const RegularTrimContact &point) {
          return Vec3{point.maps[s][0], point.maps[s][1], 0};
        };
        auto map = *join_fitted_segments(fits, s, uv(end)).spline;
        map.poles.front() = uv(start);
        // The regular contour and the rim have the same first derivative
        // direction on the rim's chart. Preserve the exact fixed coordinate
        // in the clamped fit so roundoff cannot introduce a crossing.
        if (start.grazing_rim_side == s) {
          map.poles[1].y = map.poles.front().y;
        }
        if (end.grazing_rim_side == s) {
          map.poles[map.poles.size() - 2].y = map.poles.back().y;
        }
        if (!attach_map(cut, interval, s, *bspline_curve(map))) {
          return {};
        }
      }
      const auto publish_contact = [&](const RegularTrimContact &contact, Id id, double parameter) {
        IntersectionEvent endpoint = contact.event;
        endpoint.id = id;
        if (contact.exact_line_contact_side) {
          const int side = *contact.exact_line_contact_side;
          const auto uv = contact.maps[side];
          endpoint.attachments.front().rounded_line_spline = RoundedLineSplinePoint{
              cut.curve.spline, parameter, charts[side].support.id, {uv[0], uv[1], 0}};
        }
        result.events.push_back(std::move(endpoint));
      };
      publish_contact(start, event, interval.start);
      publish_contact(end, event + 1, interval.end);
      result.cuts.push_back(std::move(cut));
      result.segments += fits.size();
    }
  }
  return result;
}
catch (const std::exception &) {
  return {};
}

std::optional<RegularSurfaceCuts> collect_trimmed_regular_branches(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    std::span<const RegularTrimContact> contacts,
    const std::array<const UVTrimClassifier *, 2> &trims,
    size_t &chart_work,
    size_t &fitting_work,
    size_t &trim_work,
    const std::array<int, 2> *plane_trim_axes)
{
  const Surface &first = *surface(source, face(source, ids[0])->surface);
  const Surface &second = *surface(source, face(source, ids[1])->surface);
  const Surface &plane = first.kind == SurfaceKind::Plane ? first : second;
  const Surface &wall = first.kind == SurfaceKind::Plane ? second : first;
  const bool has_nontoggling_contacts = std::any_of(contacts.begin(), contacts.end(), [](const auto &contact) {
    return !contact.toggles_overlap();
  });
  const bool has_common_rim = std::ranges::any_of(contacts, &RegularTrimContact::common_rim_contact);
  const bool small_ruled_chart = contacts.size() == 2 && plane.kind == SurfaceKind::Plane &&
                                 wall.spline && wall.spline->v_degree == 1 &&
                                 wall.spline->v_count == 2 && wall.spline->u_count <= 6;
  const bool refine_paired_rims = has_common_rim && options.discovery.prefer_trimmed_spline_contours;
  const bool prefer_first_proposal = contacts.size() <= 2 && wall.kind == SurfaceKind::BSpline &&
                                    wall.spline->u_count <= 6 && wall.spline->v_count <= 4 &&
                                    (plane.kind == SurfaceKind::Plane ||
                                     plane.kind == SurfaceKind::BSpline);
  const auto attempt = [&](double step, double chord, bool one, const auto &share) {
    const size_t chart_budget = share(chart_work), fit_budget = share(fitting_work);
    const size_t trim_budget = share(trim_work);
    size_t chart_left = chart_budget, fit_left = fit_budget, trim_left = trim_budget;
    auto result = collect_trimmed_regular_branches_with_step(
        source, ids, options, contacts, trims, chart_left, fit_left, trim_left, plane_trim_axes,
        step, chord, false, one);
    chart_work -= chart_budget - chart_left;
    fitting_work -= fit_budget - fit_left;
    trim_work -= trim_budget - trim_left;
    return result;
  };
  if (!refine_paired_rims && (has_nontoggling_contacts || small_ruled_chart)) {
    // Try a sparser trace while retaining the same fitting and coverage proofs.
    // Keep a separate portion of the work budget for the tighter fallback.
    const auto share = [has_nontoggling_contacts](size_t budget) {
      return has_nontoggling_contacts ? budget - budget / 4 : budget / 4;
    };
    const double step = has_nontoggling_contacts ? .02 : .04;
    const double chord = has_nontoggling_contacts ? 1e-4 : 1e-5;
    if (prefer_first_proposal) {
      if (auto result = attempt(step, chord, true, share)) {
        return result;
      }
    }
    if (auto result = attempt(step, chord, false, share)) {
      return result;
    }
  }
  const double chord = refine_paired_rims ? 1e-6 : 1e-5;
  if (prefer_first_proposal && chart_work >= 8192 && fitting_work >= 4096 && trim_work >= 4096) {
    // Accept the first proposal only after proving all contacts and chart coverage.
    // Keep part of the work budget for the full search if another trace is needed.
    if (auto result = attempt(.01, chord, true, [](size_t work) { return work - work / 4; })) {
      return result;
    }
  }
  auto result = collect_trimmed_regular_branches_with_step(
      source, ids, options, contacts, trims, chart_work, fitting_work, trim_work,
      plane_trim_axes, .01, chord);
  if (result || wall.kind != SurfaceKind::BSpline ||
      (plane.kind != SurfaceKind::Plane && plane.kind != SurfaceKind::BSpline) ||
      !chart_work || !fitting_work || !trim_work)
  {
    return result;
  }
  // A contour can approach a spline knot limit at a shallow angle. Shorter
  // spans leave room for the same interval proof around the original trims.
  return collect_trimmed_regular_branches_with_step(
      source, ids, options, contacts, trims, chart_work, fitting_work, trim_work,
      plane_trim_axes, .00125, 1e-6);
}

static std::optional<RegularSurfaceCuts> collect_cone_contour_crossings(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work,
    BoundaryPlaneOptions &remaining)
{
  const std::array faces{face(source, ids[0]), face(source, ids[1])};
  const std::array supports{surface(source, faces[0]->surface), surface(source, faces[1]->surface)};
  if (!cone_sphere_pair(supports[0]->kind, supports[1]->kind)) {
    return {};
  }
  const int side = supports[0]->kind == SurfaceKind::Cone ? 0 : 1, other = 1 - side;
  if (rectangular_trim(source, *faces[side])) {
    return {};
  }
  const auto sphere = rectangular_trim(source, *faces[other]);
  if (!sphere) {
    return {};
  }
  options.charts[other] = sphere->domain;
  const Patches charts{native_chart(source, *supports[0], options.charts[0]),
                       native_chart(source, *supports[1], options.charts[1])};
  const IdIndex<Edge> edges(source.edges);
  const auto domain = conical_trim_domain(*faces[side], edges);
  const auto frame = ConeFrame::from(*charts[side].profile, supports[side]->origin);
  const auto cone = domain && frame ?
                        prepare_mapped_cone_trim(*faces[side], edges, *frame, *domain, nullptr) :
                        std::nullopt;
  if (!cone) {
    return {};
  }

  const auto tighten = [&](const Curve &curve,
                           const SurfacePatch *owner,
                           CurveSurfaceRootBounds root) {
    for (int i = 0; i < 12 && chart_work; ++i) {
      --chart_work;
      auto target = charts[other];
      target.domain = root.chart;
      const auto proof = bound_trim_surface_patch(curve, root.parameter, target, owner);
      if (proof.status != SurfacePatchStatus::UniqueRoot) {
        break;
      }
      const auto bounds = std::array{proof.enclosure[0].min[0], proof.enclosure[0].max[0]};
      root = {bounds, proof.enclosure[1]};
    }
    return root;
  };
  std::vector<RegularTrimContact> contacts;
  const auto collect = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      const Edge &rim = *edges.at(use.edge);
      const Curve &carrier = *curve(source, rim.curve), &map = *use.parameter_curve;
      const auto [lo, hi] = std::minmax(rim.start, rim.end);
      const auto lifted = bound_mapped_trim_surface_roots(
          map, {lo, hi}, charts[side], charts[other], chart_work);
      const auto spatial = bound_curve_surface_roots(carrier, {lo, hi}, charts[other], chart_work);
      if (!lifted || !spatial || lifted->size() != spatial->size()) {
        return false;
      }
      if (lifted->empty()) {
        continue;
      }
      if (carrier.kind != CurveKind::Conic || !remaining.max_conic_visits) {
        return false;
      }
      // Match the original rim parameter the plane/sphere pair publishes.
      const auto native = intersect_conic_quadric(
          carrier, rim, *supports[other],
          {remaining.tolerance.distance, std::min(remaining.max_conic_visits, size_t(131072)), 4});
      if (!native || native->intersection.state != EdgePlaneState::Points ||
          native->conic_brackets.size() != native->intersection.parameters.size())
      {
        return false;
      }
      remaining.max_conic_visits -= std::min(remaining.max_conic_visits, native->visited);
      for (size_t i = 0; i < lifted->size(); ++i) {
        const auto &lifted_root = (*lifted)[i], &spatial_root = (*spatial)[i];
        if (lifted_root.parameter[1] < spatial_root.parameter[0] ||
            spatial_root.parameter[1] < lifted_root.parameter[0]) {
          return false;
        }
        const auto a = tighten(map, &charts[side], lifted_root);
        const auto b = tighten(carrier, nullptr, spatial_root);
        std::optional<double> parameter;
        for (size_t j = 0; j < native->intersection.parameters.size(); ++j) {
          const auto &bracket = native->conic_brackets[j];
          if (bracket.upper < b.parameter[0] || b.parameter[1] < bracket.lower) {
            continue;
          }
          if (parameter) {
            return false;
          }
          parameter = native->intersection.parameters[j];
        }
        if (!parameter || !(lo < *parameter && *parameter < hi) ||
            contacts.size() == options.discovery.max_events)
        {
          return false;
        }
        const auto position = evaluate(carrier, *parameter);
        const auto authored = evaluate(map, *parameter);
        const auto mapped = bound_curve(
            map, std::min(a.parameter[0], *parameter), std::max(a.parameter[1], *parameter));
        const auto world = bound_curve(
            carrier, std::min(b.parameter[0], *parameter), std::max(b.parameter[1], *parameter));
        const auto inverse = world ? enclose_quadric_chart(*supports[other], *world,
                                                           charts[other].domain) : std::nullopt;
        if (!mapped || !inverse) {
          return false;
        }
        RegularTrimContact contact;
        contact.event = {0, position, {{rim.id, *parameter}}};
        contact.enclosure[side] = {{mapped->min.x, mapped->min.y}, {mapped->max.x, mapped->max.y}};
        auto &bounds = contact.enclosure[other];
        for (int axis = 0; axis < 2; ++axis) {
          bounds.min[axis] = std::min({a.chart.min[axis], b.chart.min[axis], inverse->min[axis]});
          bounds.max[axis] = std::max({a.chart.max[axis], b.chart.max[axis], inverse->max[axis]});
        }
        // The lifted and stored trims can round differently. Certify that
        // the same transverse root persists between the two representations.
        const std::array shared{std::min({a.parameter[0], b.parameter[0], *parameter}),
                                std::max({a.parameter[1], b.parameter[1], *parameter})};
        const auto padded = [](double low, double high, double start, double end, double scale) {
          const double roundoff = 512 * std::numeric_limits<double>::epsilon() *
                                  std::max({1., std::abs(low), std::abs(high)});
          const double margin = std::max(roundoff, (high - low) * scale);
          return std::array{std::max(start, low - margin), std::min(end, high + margin)};
        };
        bool proves_root = false;
        for (double scale : {4., 16., 64.}) {
          if (!chart_work) {
            return false;
          }
          --chart_work;
          SurfacePatch target = charts[other];
          for (int axis = 0; axis < 2; ++axis) {
            const auto range = padded(bounds.min[axis], bounds.max[axis],
                                      target.domain.min[axis], target.domain.max[axis], scale);
            target.domain.min[axis] = range[0];
            target.domain.max[axis] = range[1];
          }
          if (prove_common_trim_surface_root(carrier, map, *supports[side],
                                             padded(shared[0], shared[1], lo, hi, scale),
                                             target, charts[side].profile)) {
            proves_root = true;
            break;
          }
        }
        if (!proves_root) {
          return false;
        }
        const auto point = quadric_contact_coordinates(charts[other], position, bounds);
        if (!point) {
          return false;
        }
        contact.maps[side] = {authored.x, authored.y};
        contact.maps[other] = *point;
        // Fit from the contact on the lifted trim. Publication still uses the
        // stored rim point and verifies both complete maps after moving the endpoint.
        auto &fit_maps = contact.fit_maps.emplace();
        const Vec3 lifted_point = evaluate(map, std::midpoint(a.parameter[0], a.parameter[1]));
        fit_maps[side] = {lifted_point.x, lifted_point.y};
        for (int axis = 0; axis < 2; ++axis) {
          fit_maps[other][axis] = std::midpoint(a.chart.min[axis], a.chart.max[axis]);
        }
        contacts.push_back(std::move(contact));
      }
    }
    return true;
  };
  if (!collect(faces[side]->outer) ||
      !std::all_of(faces[side]->holes.begin(), faces[side]->holes.end(), collect))
  {
    return {};
  }
  if (contacts.empty()) {
    bool found_contour = false;
    return collect_surface_contours_with_step(source,
                                              ids,
                                              options,
                                              chart_work,
                                              fitting_work,
                                              &options.charts,
                                              .0025,
                                              4e-6,
                                              found_contour,
                                              remaining,
                                              /*trim_without_crossings=*/side);
  }
  std::array<const UVTrimClassifier *, 2> trims{};
  trims[side] = &cone->region;
  auto result = collect_trimmed_regular_branches_with_step(
      source, ids, options, contacts, trims, chart_work, fitting_work,
      remaining.max_junction_visits, nullptr, .0025, 1e-5, /*allow_closed=*/true);
  if (result) {
    result->conic_visits = options.discovery.max_conic_visits - remaining.max_conic_visits;
    result->junction_visits = options.discovery.max_junction_visits - remaining.max_junction_visits;
  }
  return result;
}

/** A rounded affine carrier can meet the other original line in the same
 * stored world point. Keep its exact native parameter and the line's exact
 * parameter at that world point, even if the spatial root on the line rounded
 * to the next parameter before the Cartesian coordinates were rounded. */
static bool same_affine_spline_contact(const Model &source,
                                        const Edge &spline_rim,
                                        const Edge &line_rim,
                                        const StraightTrimCrossing &lifted,
                                        int spline_side,
                                        double tolerance)
{
  const Curve &original = *curve(source, spline_rim.curve);
  const Curve &line = *curve(source, line_rim.curve);
  const auto carrier = affine_spline_carrier(original);
  if (!carrier || line.kind != CurveKind::Line) {
    return false;
  }
  const auto spatial = certify_straight_trim_crossing(*carrier, Edge{}, line, line_rim, tolerance);
  if (!spatial || spatial->position != lifted.position) {
    return false;
  }
  const double parameter = lifted.parameters[spline_side];
  auto numerator = affine_spline_crossing_parameter(*original.spline, *spatial, 0);
  const auto line_parameter = exact_line_point_parameter(line, line_rim, lifted.position, tolerance);
  return numerator && exact::accumulate_scaled(*numerator, spatial->denominator, -parameter) &&
         numerator->back() == 0 && line_parameter && !line_parameter->rounded &&
         line_parameter->parameter == lifted.parameters[1 - spline_side] &&
         evaluate(original, parameter) == lifted.position;
}

static std::optional<RegularTrimContact> shared_spline_rim_crossing(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const Patches &charts,
    int side,
    const Coedge &use,
    const CurveSurfaceRootBounds &root,
    double tolerance,
    size_t &work)
{
  using exact::Expansion;
  const auto lifted_line = [&](int owner, const Coedge &coedge) -> std::optional<Curve> {
    const Curve *map = coedge.parameter_curve.get();
    if (!map || map->kind != CurveKind::Line || !work) {
      return {};
    }
    --work;
    const Curve &spatial = *curve(source, edge(source, coedge.edge)->curve);
    const int axis = map->u.x == 0 ? 0 : 1;
    return exact_mapped_spline_line(charts[owner].support, &spatial, *map, axis, map->origin[axis]);
  };
  const auto line = lifted_line(side, use);
  if (!line) {
    return {};
  }
  const int other = 1 - side;
  const Edge &rim = *edge(source, use.edge);
  std::optional<RegularTrimContact> found;
  const auto within = [](const Expansion &numerator, const Expansion &denominator,
                         double low, double high) {
    auto left = numerator, right = numerator;
    if (!exact::accumulate_scaled(left, denominator, -low) ||
        !exact::accumulate_scaled(right, denominator, -high))
    {
      return false;
    }
    return denominator.back() > 0 ? left.back() >= 0 && right.back() <= 0 :
                                    left.back() <= 0 && right.back() >= 0;
  };
  const auto match = [&](const auto &loop) {
    for (const Coedge &opposing_use : loop) {
      if (!work) {
        return false;
      }
      --work;
      const auto opposing_line = lifted_line(other, opposing_use);
      if (!opposing_line) {
        continue;
      }
      const Edge &opposing_rim = *edge(source, opposing_use.edge);
      const auto crossing = certify_straight_trim_crossing(*line, rim, *opposing_line, opposing_rim,
                                                          tolerance);
      if (!crossing || !within(crossing->numerators[0], crossing->denominator,
                                root.parameter[0], root.parameter[1]))
      {
        continue;
      }
      RegularTrimContact point;
      const std::array maps{use.parameter_curve.get(), opposing_use.parameter_curve.get()};
      bool in_root = true;
      for (int i = 0; i < 2; ++i) {
        const int owner = i == 0 ? side : other;
        for (int axis = 0; axis < 2; ++axis) {
          Expansion numerator;
          if (!exact::accumulate_scaled(numerator, crossing->denominator, maps[i]->origin[axis]) ||
              !exact::accumulate_scaled(numerator, crossing->numerators[i], maps[i]->u[axis]))
          {
            return false;
          }
          const auto value = exact::rounded_ratio(numerator, crossing->denominator);
          if (!value) {
            return false;
          }
          point.maps[owner][axis] = *value;
          point.enclosure[owner].min[axis] = std::nextafter(*value, -INFINITY);
          point.enclosure[owner].max[axis] = std::nextafter(*value, INFINITY);
          in_root &= i == 0 || within(numerator, crossing->denominator,
                                       root.chart.min[axis], root.chart.max[axis]);
        }
      }
      if (!in_root) {
        continue;
      }
      const bool two_lines = curve(source, rim.curve)->kind == CurveKind::Line &&
                             curve(source, opposing_rim.curve)->kind == CurveKind::Line;
      if (!two_lines && !same_affine_spline_contact(source, rim, opposing_rim, *crossing, 0, tolerance) &&
          !same_affine_spline_contact(source, opposing_rim, rim, *crossing, 1, tolerance))
      {
        continue;
      }
      if (found) {
        return false;
      }
      point.event.position = crossing->position;
      point.event.attachments.resize(2);
      point.event.attachments[side] = {rim.id, crossing->parameters[0], two_lines};
      point.event.attachments[other] = {opposing_rim.id, crossing->parameters[1], two_lines};
      if (two_lines) {
        point.event.attachments[side].crossing_line = opposing_rim.id;
        point.event.attachments[other].crossing_line = rim.id;
      }
      point.enclosure[other] = root.chart;
      point.common_rim_contact = true;
      found = std::move(point);
    }
    return true;
  };
  return match(faces[other]->outer) && std::ranges::all_of(faces[other]->holes, match) ?
             found : std::nullopt;
}

static std::optional<RegularTrimContact> shared_coplanar_spline_rim_crossing(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const Patches &charts,
    int side,
    const Coedge &use,
    const CurveSurfaceRootBounds &root,
    double tolerance,
    size_t &work)
{
  const Edge &rim = *edge(source, use.edge);
  const Curve &carrier = *curve(source, rim.curve);
  if (carrier.kind != CurveKind::BSpline) {
    return {};
  }
  const auto map = exact_affine_rim_map(*use.parameter_curve);
  if (!map || (map->u.x == 0) == (map->u.y == 0)) {
    return {};
  }

  const int other = 1 - side;
  const int fixed = map->u.x == 0 ? 0 : 1;
  std::optional<RegularTrimContact> found;
  const auto match = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &candidate : loop) {
      if (!work) {
        return false;
      }
      --work;
      const Edge &candidate_rim = *edge(source, candidate.edge);
      const Curve &candidate_carrier = *curve(source, candidate_rim.curve);
      if (!candidate.parameter_curve || candidate_carrier.kind != CurveKind::BSpline) {
        continue;
      }
      const auto candidate_map = exact_affine_rim_map(*candidate.parameter_curve);
      if (!candidate_map || (candidate_map->u.x == 0) == (candidate_map->u.y == 0)) {
        continue;
      }
      const int opposite_fixed = candidate_map->u.x == 0 ? 0 : 1;
      const int along = 1 - opposite_fixed;
      const double station = candidate_map->origin[opposite_fixed];
      if (station < root.chart.min[opposite_fixed] || root.chart.max[opposite_fixed] < station) {
        continue;
      }

      std::array<Boundary, 2> borders;
      borders[side] = {2 * side + fixed, 0};
      borders[other] = {2 * other + opposite_fixed, 0};
      Point seed{};
      seed[2 * side + 1 - fixed] = std::midpoint(root.parameter[0], root.parameter[1]);
      seed[2 * other + along] = std::midpoint(root.chart.min[along], root.chart.max[along]);
      std::array<const Edge *, 2> edges;
      std::array<const Curve *, 2> curves, maps;
      edges[side] = &rim;
      edges[other] = &candidate_rim;
      curves[side] = &carrier;
      curves[other] = &candidate_carrier;
      maps[side] = &*map;
      maps[other] = &*candidate_map;
      RimParameterBounds brackets;
      auto contact = paired_coplanar_spline_rim_contact(
          charts, borders, edges, curves, maps, seed, tolerance, work, &brackets);
      if (!contact || root.parameter[1] < brackets[side][0] ||
          brackets[side][1] < root.parameter[0] || root.chart.max[along] < brackets[other][0] ||
          brackets[other][1] < root.chart.min[along])
      {
        continue;
      }

      // The two control rows certify a real common rim point. Recheck that
      // its bracket and the lifted root lie in a single transverse root box.
      if (!work) {
        return false;
      }
      --work;
      const auto band = expanded_root_interval(root.parameter, brackets[side]);
      SurfacePatch target = charts[other];
      if (station == target.domain.min[opposite_fixed] ||
          station == target.domain.max[opposite_fixed] ||
          brackets[other][0] <= target.domain.min[along] ||
          target.domain.max[along] <= brackets[other][1])
      {
        pad_spline_boundary_for_roots(target);
      }
      const SurfaceDomain range = target.domain;
      for (int axis = 0; axis < 2; ++axis) {
        const auto limits = expanded_root_interval(
            {root.chart.min[axis], root.chart.max[axis]},
            axis == along ? brackets[other] : std::array{station, station});
        target.domain.min[axis] = std::max(range.min[axis], limits[0]);
        target.domain.max[axis] = std::min(range.max[axis], limits[1]);
      }
      const auto [start, end] = std::minmax(rim.start, rim.end);
      if (!(start < band[0] && band[1] < end &&
            target.domain.min[along] <= brackets[other][0] &&
            brackets[other][1] <= target.domain.max[along] &&
            target.domain.min[opposite_fixed] <= station &&
            station <= target.domain.max[opposite_fixed]) ||
          bound_trim_surface_patch(*map, band, target, &charts[side]).status !=
              SurfacePatchStatus::UniqueRoot)
      {
        continue;
      }
      if (found) {
        return false;
      }
      if (contact->event.attachments[side].edge != use.edge) {
        std::swap(contact->event.attachments[0], contact->event.attachments[1]);
      }
      RegularTrimContact point;
      point.event = std::move(contact->event);
      point.common_rim_contact = true;
      for (int owner = 0; owner < 2; ++owner) {
        point.maps[owner] = {contact->coordinates[2 * owner], contact->coordinates[2 * owner + 1]};
      }
      point.enclosure[side].min[fixed] = point.enclosure[side].max[fixed] = map->origin[fixed];
      point.enclosure[side].min[1 - fixed] = brackets[side][0];
      point.enclosure[side].max[1 - fixed] = brackets[side][1];
      point.enclosure[other] = root.chart;
      found = std::move(point);
    }
    return true;
  };
  return match(faces[other]->outer) && std::ranges::all_of(faces[other]->holes, match) ?
             found : std::nullopt;
}

/** Extend only the authored outer knot spans for root isolation. The native
 * trim still decides which roots are on the actual face. */
bool pad_spline_boundary_for_roots(SurfacePatch &patch)
{
  const auto &spline = *patch.support.spline;
  const std::array lower{spline.u_knots[spline.u_degree], spline.v_knots[spline.v_degree]};
  const std::array upper{spline.u_knots[spline.u_count], spline.v_knots[spline.v_count]};
  for (int axis = 0; axis < 2; ++axis) {
    const double width = patch.domain.max[axis] - patch.domain.min[axis];
    const double padding = 1e-8 * width;
    if (patch.domain.min[axis] == lower[axis]) {
      patch.domain.min[axis] = std::nextafter(lower[axis] - padding, -INFINITY);
      patch.continue_boundary_spans = true;
    }
    if (patch.domain.max[axis] == upper[axis]) {
      patch.domain.max[axis] = std::nextafter(upper[axis] + padding, INFINITY);
      patch.continue_boundary_spans = true;
    }
  }
  return patch.continue_boundary_spans;
}

struct SplineCornerContact {
  std::array<Id, 2> vertices;
  RegularTrimContact contact;
};

/** An exact corner root can be found through either of its two rims.
 * Keep their original edge endpoints together in the intersection graph. */
static std::optional<SplineCornerContact> attach_spline_corner(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    int side,
    const Coedge &use,
    const CurveSurfaceRootBounds &root,
    bool both_faces,
    size_t &work)
{
  const Edge &rim = *edge(source, use.edge);
  const double t = root.parameter[0];
  if (t != root.parameter[1] || (t != rim.start && t != rim.end) || root.chart.min != root.chart.max)
  {
    return {};
  }
  const Id vertex_id = rim.vertices[t == rim.end];
  const Vec3 position = vertex(source, vertex_id)->position;
  const Vec3 uv = evaluate(*use.parameter_curve, t);
  SplineCornerContact result{};
  auto &contact = result.contact;
  result.vertices[side] = vertex_id;
  contact.event.position = position;
  contact.maps[side] = {uv.x, uv.y};
  contact.maps[1 - side] = root.chart.min;
  contact.enclosure[side] = {contact.maps[side], contact.maps[side]};
  contact.enclosure[1 - side] = root.chart;
  contact.common_rim_contact = both_faces;
  contact.corner_contact = true;
  for (int face_index = 0; face_index < 2; ++face_index) {
    if (!both_faces && face_index != side) {
      continue;
    }
    const auto scan = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &other : loop) {
        if (!work) {
          return false;
        }
        --work;
        if (!other.parameter_curve) {
          continue;
        }
        const Edge &other_edge = *edge(source, other.edge);
        for (int end = 0; end < 2; ++end) {
          const double parameter = end ? other_edge.end : other_edge.start;
          const Vec3 mapped = evaluate(*other.parameter_curve, parameter);
          const Id other_vertex = other_edge.vertices[end];
          if (mapped.x != contact.maps[face_index][0] || mapped.y != contact.maps[face_index][1] ||
              vertex(source, other_vertex)->position != position)
          {
            continue;
          }
          Id &id = result.vertices[face_index];
          if (id && id != other_vertex) {
            return false;
          }
          id = other_vertex;
          if (std::ranges::none_of(contact.event.attachments, [&](const auto &hit) {
                return hit.edge == other_edge.id && hit.parameter == parameter;
              }))
          {
            contact.event.attachments.push_back({other_edge.id, parameter});
          }
        }
      }
      return true;
    };
    if (!scan(faces[face_index]->outer) || !std::ranges::all_of(faces[face_index]->holes, scan) ||
        !result.vertices[face_index])
    {
      return {};
    }
  }
  return result;
}

std::optional<RegularSurfaceCuts> collect_trimmed_spline_section(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    const std::array<const UVTrimClassifier *, 2> &trims,
    size_t &chart_work,
    size_t &fitting_work,
    size_t &trim_work,
    const SplinePlanePairCache *plane_cache)
try {
  const std::array faces{face(source, ids[0]), face(source, ids[1])};
  const Patches charts{
      native_chart(source, *surface(source, faces[0]->surface), options.charts[0]),
      native_chart(source, *surface(source, faces[1]->surface), options.charts[1])};
  auto discovery = options.discovery;
  discovery.max_junction_visits = std::min(discovery.max_junction_visits, trim_work);
  PlanarNeighbors neighbors;
  neighbors.previous_splines = plane_cache;
  std::vector<RegularTrimContact> contacts;
  struct PairedRoot {
    size_t contact;
    std::array<bool, 2> confirmed{};
  };
  std::map<std::pair<std::array<Id, 2>, std::array<double, 2>>, PairedRoot> paired_roots;
  std::map<std::array<Id, 2>, PairedRoot> paired_corners;
  std::map<std::pair<Id, SurfaceUV>, size_t> interior_corners;
  for (int side = 0; side < 2; ++side) {
    const int opposite = 1 - side;
    const Surface &owner = charts[side].support;
    const auto collect = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        if (!use.parameter_curve || !chart_work || !fitting_work ||
            !discovery.max_junction_visits)
        {
          return false;
        }
        const Curve &map = *use.parameter_curve;
        const Edge &rim = *edge(source, use.edge);
        const auto [low, high] = std::minmax(rim.start, rim.end);
        auto proof_target = charts[opposite];
        auto roots = bound_mapped_spline_surface_roots(
            map, {low, high}, owner, proof_target, chart_work, trims[opposite]);
        if (!roots && chart_work && pad_spline_boundary_for_roots(proof_target)) {
          const size_t budget = std::min(chart_work / 8, size_t(4096));
          size_t remaining = budget;
          roots = bound_mapped_spline_surface_roots(
              map, {low, high}, owner, proof_target, remaining, trims[opposite]);
          chart_work -= budget - remaining;
        }
        if (!roots) {
          return false;
        }
        for (auto root : *roots) {
          for (int refine = 0; refine < 8 && chart_work; ++refine) {
            --chart_work;
            auto target = proof_target;
            target.domain = root.chart;
            const auto proof = bound_trim_surface_patch(map, root.parameter, target, &charts[side]);
            if (proof.status != SurfacePatchStatus::UniqueRoot) {
              break;
            }
            root = {{proof.enclosure[0].min[0], proof.enclosure[0].max[0]}, proof.enclosure[1]};
          }
          const auto location = trims[opposite]->classify_enclosure(
              root.chart.min, root.chart.max, discovery.max_junction_visits);
          discovery.max_junction_visits -= std::min(discovery.max_junction_visits,
                                                     location.visited);
          if (location.status == UVArrangementStatus::Uncertain) {
            if (auto corner = attach_spline_corner(
                    source, faces, side, use, root, /*both_faces=*/true, chart_work))
            {
              const auto [match, fresh] = paired_corners.try_emplace(
                  corner->vertices, PairedRoot{contacts.size()});
              if (fresh) {
                if (contacts.size() == options.discovery.max_events) {
                  return false;
                }
                contacts.push_back(std::move(corner->contact));
              }
              else if (contacts[match->second.contact].maps != corner->contact.maps) {
                return false;
              }
              match->second.confirmed[side] = true;
              continue;
            }
            auto point = shared_spline_rim_crossing(
                source, faces, charts, side, use, root, options.discovery.tolerance.distance,
                chart_work);
            if (!point) {
              point = shared_coplanar_spline_rim_crossing(
                  source, faces, charts, side, use, root, options.discovery.tolerance.distance,
                  chart_work);
            }
            if (!point) {
              return false;
            }
            const auto &attached = point->event.attachments;
            // The same rims can meet at several individually isolated roots.
            const auto [pair, fresh] = paired_roots.try_emplace(
                std::pair{std::array{attached[0].edge, attached[1].edge},
                          std::array{attached[0].parameter, attached[1].parameter}},
                PairedRoot{contacts.size()});
            if (pair->second.confirmed[side]) {
              return false;
            }
            pair->second.confirmed[side] = true;
            if (fresh) {
              if (contacts.size() == options.discovery.max_events) {
                return false;
              }
              contacts.push_back(std::move(*point));
            }
            else {
              auto &original = contacts[pair->second.contact];
              if (original.event.position != point->event.position || original.maps != point->maps ||
                  original.event.attachments[0].parameter != attached[0].parameter ||
                  original.event.attachments[1].parameter != attached[1].parameter)
              {
                return false;
              }
              original.enclosure[opposite] = root.chart;
            }
            continue;
          }
          if (location.status != UVArrangementStatus::Success) {
            return false;
          }
          if (!location.inside) {
            continue;
          }
          if (auto corner = attach_spline_corner(
                  source, faces, side, use, root, /*both_faces=*/false, chart_work))
          {
            const auto [entry, fresh] = interior_corners.try_emplace(
                std::pair{corner->vertices[side], corner->contact.maps[opposite]}, contacts.size());
            if (fresh) {
              if (contacts.size() == options.discovery.max_events) {
                return false;
              }
              contacts.push_back(std::move(corner->contact));
            }
            else if (contacts[entry->second].maps != corner->contact.maps) {
              return false;
            }
            continue;
          }
          if (contacts.size() == options.discovery.max_events || !chart_work) {
            return false;
          }
          CurveSurfaceRootBounds shared = root;
          const auto event = reuse_neighbor_contact(source,
                                                           faces,
                                                           charts,
                                                           side,
                                                           use,
                                                           root,
                                                           discovery,
                                                           options.max_intervals,
                                                           chart_work,
                                                           fitting_work,
                                                           neighbors,
                                                           options.max_map_segments,
                                                           &shared);
          if (!event || !chart_work) {
            return false;
          }
          if (shared.parameter != root.parameter || shared.chart.min != root.chart.min ||
              shared.chart.max != root.chart.max)
          {
            const auto widened = trims[opposite]->classify_enclosure(
                shared.chart.min, shared.chart.max, discovery.max_junction_visits);
            discovery.max_junction_visits -= std::min(discovery.max_junction_visits,
                                                       widened.visited);
            if (widened.status != UVArrangementStatus::Success || !widened.inside) {
              return false;
            }
          }
          --chart_work;
          const auto uv = bound_curve(map, shared.parameter[0], shared.parameter[1]);
          if (!uv) {
            return false;
          }
          RegularTrimContact contact;
          contact.event = event->event;
          for (int s = 0; s < 2; ++s) {
            contact.maps[s] = {event->coordinates[2 * s], event->coordinates[2 * s + 1]};
          }
          contact.enclosure[side] = {{uv->min.x, uv->min.y}, {uv->max.x, uv->max.y}};
          contact.enclosure[opposite] = shared.chart;
          contacts.push_back(std::move(contact));
        }
      }
      return true;
    };
    if (!collect(faces[side]->outer) ||
        !std::all_of(faces[side]->holes.begin(), faces[side]->holes.end(), collect))
    {
      trim_work = discovery.max_junction_visits;
      return {};
    }
  }
  trim_work = discovery.max_junction_visits;
  const auto confirmed = [](const auto &entry) {
    return entry.second.confirmed[0] && entry.second.confirmed[1];
  };
  if (!std::ranges::all_of(paired_roots, confirmed) ||
      !std::ranges::all_of(paired_corners, confirmed))
  {
    return {};
  }
  if (contacts.empty() && trims[0] && trims[1] && chart_work >= 3 && trim_work >= 4) {
    // The complete border inventory allows a cheap separation attempt, but
    // a closed section can still lie inside both trims. Keep the remaining
    // budget for contour discovery when the finite faces cannot be cleared.
    const size_t box_limit = std::min(chart_work / 3, size_t(16384));
    const size_t trim_limit = trim_work / 4;
    size_t remaining_trim = trim_limit;
    const auto clearance = detail::certify_trimmed_surface_clearance(
        charts, trims, {box_limit, 1, 64}, remaining_trim);
    chart_work -= clearance.visited;
    trim_work -= trim_limit - remaining_trim;
    if (clearance.status == SurfacePatchCoverageStatus::Complete) {
      return RegularSurfaceCuts{};
    }
  }
  auto result = collect_trimmed_regular_branches(
      source, ids, options, contacts, trims, chart_work, fitting_work, trim_work);
  if (result) {
    result->spline_visits = options.discovery.max_spline_visits - discovery.max_spline_visits;
    result->spline_coefficient_updates = options.discovery.max_spline_coefficient_updates -
                                         discovery.max_spline_coefficient_updates;
  }
  return result;
}
catch (const std::exception &) {
  return {};
}

}  // namespace blender::solid::detail
