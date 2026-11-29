/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_spline.hh"
#include "exact_predicates.hh"

#include <algorithm>
#include <cmath>
#include <span>
#include <stdexcept>
#include <utility>

namespace blender::solid {
struct RoundedIsolineRoot;
}

namespace blender::solid::detail {
inline constexpr int max_exact_spline_degree = 4;
using ExactHomogeneousPoint = std::array<exact::Expansion, 4>;

struct ExactAffineFraction {
  /** Positive contributions from the lower and upper Bernstein endpoints. */
  exact::Expansion lower_weight, upper_weight;
};

/** A sign change in an exactly affine Bernstein numerator has one simple
 * root. Keep its rational interpolation weights for the geometry proof. */
inline std::optional<ExactAffineFraction> affine_bernstein_fraction(
    std::span<const exact::Expansion> heights, const auto &visit)
{
  using namespace exact;
  if (heights.size() < 2 || !heights.front().back() || !heights.back().back() ||
      (heights.front().back() > 0) == (heights.back().back() > 0))
  {
    return {};
  }
  const int degree = int(heights.size()) - 1;
  for (int i = 1; i < degree; ++i) {
    visit();
    Expansion residual{0};
    if (!accumulate_scaled(residual, heights[i], degree) ||
        !accumulate_scaled(residual, heights.front(), i - degree) ||
        !accumulate_scaled(residual, heights.back(), -i) || residual.back() != 0)
    {
      return {};
    }
  }
  ExactAffineFraction fraction{heights.back(), heights.front()};
  for (auto *value : {&fraction.lower_weight, &fraction.upper_weight}) {
    if (value->back() < 0) {
      for (long double &term : *value) {
        term = -term;
      }
    }
  }
  return fraction;
}

struct RoundedAffineParameter {
  double parameter, lower, upper;
};

inline std::optional<RoundedAffineParameter> rounded_affine_parameter(
    const ExactAffineFraction &fraction, double lower, double upper)
{
  using namespace exact;
  Expansion numerator{0};
  auto denominator = fraction.lower_weight;
  if (!accumulate_scaled(numerator, fraction.lower_weight, lower) ||
      !accumulate_scaled(numerator, fraction.upper_weight, upper) ||
      !accumulate_scaled(denominator, fraction.upper_weight, 1))
  {
    return {};
  }
  const auto value = rounded_ratio(numerator, denominator);
  if (!value || *value < lower || *value > upper ||
      !accumulate_scaled(numerator, denominator, -*value)) {
    return {};
  }
  const double other = numerator.back() == 0 ? *value :
      std::nextafter(*value, numerator.back() > 0 ? INFINITY : -INFINITY);
  const auto [lo, hi] = std::minmax(*value, other);
  if (!(lower <= lo && hi <= upper)) {
    return {};
  }
  return RoundedAffineParameter{*value, lo, hi};
}

/** Original homogeneous blossom for a validated spline span of bounded degree.
 * Repeating a single parameter evaluates the curve. Mixing two parameters
 * at the ends of a restricted interval yields its Bézier control points.
 * The common rational denominator is retained until it cancels in Cartesian
 * coordinates. Arithmetic failure throws; caller visit exceptions propagate. */
template<typename Control, typename Visit>
ExactHomogeneousPoint exact_homogeneous_blossom(std::span<const double> knots,
                                                size_t span,
                                                std::span<const double> parameters,
                                                Control &&control,
                                                Visit &&visit,
                                                exact::Expansion *denominator = nullptr)
{
  using E = exact::Expansion;
  auto require = [](bool ok) {
    if (!ok) throw std::runtime_error("Spline identity exceeded exact arithmetic range");
  };
  const size_t degree = parameters.size();
  require(degree >= 1 && degree <= max_exact_spline_degree && knots.size() > degree + 1 &&
          span >= degree && span < knots.size() - degree - 1);
  for (double t : parameters) {
    require(std::isfinite(t) && t >= knots[span] && t <= knots[span+1]);
  }
  auto add = [&](const E &a,const E &b,long double factor = 1) {
    visit(); E result = a; require(exact::accumulate_scaled(result,b,factor)); return result;
  };
  auto product = [&](const E &a,const E &b) {
    E result{0};
    for (long double factor : b) { visit(); require(exact::accumulate_scaled(result,a,factor)); }
    return result;
  };
  auto difference = [&](double a,double b) {
    visit(); const auto value = exact::product_sum({{a},{-b}}); require(bool(value)); return *value;
  };
  struct Node { ExactHomogeneousPoint numerator; E denominator{1}; };
  std::array<Node, max_exact_spline_degree + 1> nodes;
  for (size_t j = 0; j <= degree; ++j) {
    nodes[j].numerator = control(span - degree + j);
  }
  for (size_t r = 1; r <= degree; ++r) for (size_t j = degree; j >= r; --j) {
    const size_t i = span-degree+j;
    const E denominator = difference(knots[i+degree-r+1],knots[i]);
    require(denominator.back() > 0);
    const E numerator = difference(parameters[r-1],knots[i]);
    const E left = product(add(denominator,numerator,-1),nodes[j].denominator);
    const E right = product(numerator,nodes[j-1].denominator);
    Node next;
    for (int axis = 0; axis < 4; ++axis)
      next.numerator[axis] = add(product(left,nodes[j-1].numerator[axis]),product(right,nodes[j].numerator[axis]));
    next.denominator = product(product(denominator,nodes[j-1].denominator),nodes[j].denominator);
    nodes[j] = std::move(next);
  }
  require(nodes[degree].numerator[3].back() > 0);
  if (denominator) *denominator = std::move(nodes[degree].denominator);
  return std::move(nodes[degree].numerator);
}

template<typename Visit>
ExactHomogeneousPoint exact_spline_control(Vec3 pole, double weight, Visit &&visit)
{
  ExactHomogeneousPoint point;
  for (int axis = 0; axis < 3; ++axis) {
    visit();
    auto value = exact::product_sum({{pole[axis], weight}});
    if (!value) {
      throw std::runtime_error("Spline identity exceeded exact arithmetic range");
    }
    point[axis] = std::move(*value);
  }
  point[3] = {weight};
  return point;
}

template<typename Visit>
ExactHomogeneousPoint exact_spline_blossom(
    const RationalBSplineCurve &s, size_t span, std::span<const double> parameters, Visit &&visit,
    exact::Expansion *denominator = nullptr)
{
  if (parameters.size() != size_t(s.degree) || span >= s.poles.size() ||
      s.weights.size() != s.poles.size() || s.knots.size() != s.poles.size() + s.degree + 1)
  {
    throw std::runtime_error("Spline identity needs a valid curve span");
  }
  return exact_homogeneous_blossom(s.knots, span, parameters, [&](size_t i) {
    return exact_spline_control(s.poles[i], s.weights[i], visit);
  }, visit, denominator);
}

template<typename Visit>
std::array<exact::Expansion,4> exact_spline_homogeneous(
    const RationalBSplineCurve &s,size_t span,double t,Visit &&visit)
{
  std::array<double, max_exact_spline_degree> parameters;
  parameters.fill(t);
  if (s.degree < 1 || s.degree > max_exact_spline_degree) {
    throw std::runtime_error("Spline identity exceeds its exact degree limit");
  }
  return exact_spline_blossom(s,span,std::span(parameters).first(s.degree),
                              std::forward<Visit>(visit));
}
/** Prove a validated native rational curve equals a represented point at the
 * original parameter. No rounded evaluation, fitting, snapping or source writes.
 * Degree and pole count are bounded. False is unproved;
 * arithmetic failure throws and work exhaustion propagates from visit. */
template<typename Visit>
bool exact_rational_point(const Curve &c,double t,Vec3 point,Visit &&visit)
{
  if (!std::isfinite(t) || !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
    return false;
  auto equals = [&](const RationalBSplineCurve &s,size_t span) {
    auto h = exact_spline_homogeneous(s,span,t,visit);
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      if (!exact::accumulate_scaled(h[axis],h[3],-point[axis]))
        throw std::runtime_error("Rational point identity exceeded exact arithmetic range");
      if (h[axis].back() != 0) return false;
    }
    return true;
  };
  if (c.kind == CurveKind::RationalQuadratic) {
    if (t < 0 || t > 1) return false;
    const RationalBSplineCurve s{2,{0,0,0,1,1,1},{c.origin,c.u,c.v},{c.w.x,c.w.y,c.w.z}};
    return equals(s,2);
  }
  if (c.kind != CurveKind::BSpline || !c.spline) return false;
  const auto &s = *c.spline;
  if (s.degree < 1 || s.degree > max_exact_spline_degree) return false;
  const size_t degree = size_t(s.degree),n = s.poles.size();
  if (n < degree+1 || n > max_exact_spline_degree*4096+1 ||
      s.weights.size() != n || s.knots.size() != n+degree+1 ||
      t < s.knots[degree] || t > s.knots[n]) return false;
  const auto begin = s.knots.begin() + degree, end = s.knots.begin() + n + 1;
  const auto compare = [&](double a, double b) {
    visit();
    return a < b;
  };
  // At the high limit use the left span. An unclamped active domain can
  // end on a repeated knot, with an empty span at n - 1.
  const auto knot = t == s.knots[n] ? std::lower_bound(begin, end, t, compare) :
                                     std::upper_bound(begin, end, t, compare);
  const size_t span = size_t(knot - s.knots.begin() - 1);
  return equals(s,span);
}
inline bool exact_curve_point(const Curve &curve, double t, Vec3 point, auto &&visit)
{
  using exact::product_sum_sign;
  if (curve.kind == CurveKind::Line) {
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      if (product_sum_sign({{curve.origin[axis]}, {curve.u[axis], t}, {-point[axis]}}) != 0) {
        return false;
      }
    }
    return true;
  }
  if (curve.kind == CurveKind::Cubic) {
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      if (product_sum_sign({{curve.origin[axis]},
                            {curve.u[axis], t},
                            {curve.v[axis], t, t},
                            {curve.w[axis], t, t, t},
                            {-point[axis]}}) != 0)
      {
        return false;
      }
    }
    return true;
  }
  return exact_rational_point(curve, t, point, visit);
}

struct LineSplineContact {
  // The exact parameter on the original line, prior to rounding.
  exact::Expansion numerator, denominator;
  Vec3 position;
  double parameter;
};

/** Exact evaluation on a validated tensor-product support. Only the active
 * knot rectangle is needed, including at the high end of either axis. */
inline std::optional<ExactHomogeneousPoint> exact_spline_chart_point(
    const RationalBSplineSurface &surface, Vec3 uv, const auto &visit)
{
  const std::array degrees{surface.u_degree, surface.v_degree};
  const std::array counts{surface.u_count, surface.v_count};
  const std::array knots{&surface.u_knots, &surface.v_knots};
  std::array<size_t, 2> spans;
  std::array<std::array<double, max_exact_spline_degree>, 2> parameters;
  for (int axis = 0; axis < 2; ++axis) {
    const auto &k = *knots[axis];
    const int degree = degrees[axis];
    const size_t count = counts[axis];
    const double t = uv[axis];
    if (degree < 1 || degree > max_exact_spline_degree ||
        !(k[degree] <= t && t <= k[count]))
    {
      return {};
    }
    const auto begin = k.begin() + degree;
    const auto end = k.begin() + count + 1;
    visit();
    const auto knot = t == k[count] ? std::lower_bound(begin, end, t) :
                                      std::upper_bound(begin, end, t);
    spans[axis] = size_t(knot - k.begin() - 1);
    parameters[axis].fill(t);
  }
  return exact_homogeneous_blossom(
      *knots[1], spans[1], std::span(parameters[1]).first(degrees[1]), [&](size_t row) {
        return exact_homogeneous_blossom(
            *knots[0], spans[0], std::span(parameters[0]).first(degrees[0]), [&](size_t column) {
              const size_t index = row * surface.u_count + column;
              return exact_spline_control(surface.poles[index], surface.weights[index], visit);
            }, visit);
      }, visit);
}

/** Homogeneous Bernstein controls over one span of an original isoline.
 * All controls share the same positive knot denominator. */
inline std::optional<std::vector<ExactHomogeneousPoint>> exact_isoline_span_controls(
    const RationalBSplineSurface &surface,
    int varying,
    double fixed_value,
    double lower,
    double upper,
    const auto &visit)
{
  const int fixed = 1 - varying;
  const std::array knots{&surface.u_knots, &surface.v_knots};
  const std::array degrees{surface.u_degree, surface.v_degree};
  const std::array counts{surface.u_count, surface.v_count};
  std::array<size_t, 2> spans;
  for (int axis = 0; axis < 2; ++axis) {
    const int degree = degrees[axis];
    const size_t count = counts[axis];
    const auto &k = *knots[axis];
    const double t = axis == varying ? lower : fixed_value;
    if (degree < 1 || degree > max_exact_spline_degree ||
        !(k[degree] <= t && t <= k[count]))
    {
      return {};
    }
    const auto begin = k.begin() + degree, end = k.begin() + count + 1;
    visit();
    const auto knot = t == k[count] ? std::lower_bound(begin, end, t) :
                                      std::upper_bound(begin, end, t);
    spans[axis] = size_t(knot - k.begin() - 1);
  }
  if (!(lower < upper && upper <= (*knots[varying])[spans[varying] + 1])) {
    return {};
  }
  std::array<std::array<double, max_exact_spline_degree>, 2> parameters;
  parameters[fixed].fill(fixed_value);
  std::vector<ExactHomogeneousPoint> controls;
  const int degree = degrees[varying];
  controls.reserve(degree + 1);
  for (int i = 0; i <= degree; ++i) {
    std::fill_n(parameters[varying].begin(), degree - i, lower);
    std::fill_n(parameters[varying].begin() + degree - i, i, upper);
    controls.push_back(exact_homogeneous_blossom(
        *knots[1], spans[1], std::span(parameters[1]).first(degrees[1]), [&](size_t row) {
          return exact_homogeneous_blossom(
              *knots[0], spans[0], std::span(parameters[0]).first(degrees[0]), [&](size_t col) {
                const size_t j = row * surface.u_count + col;
                return exact_spline_control(surface.poles[j], surface.weights[j], visit);
              }, visit);
        }, visit));
  }
  return controls;
}

inline auto exact_plane_height(const Surface &plane, const auto &visit)
{
  using namespace exact;
  std::array<Expansion, 3> normal;
  for (int i = 0; i < 3; ++i) {
    const int j = (i + 1) % 3, k = (i + 2) % 3;
    visit();
    auto n = product_sum({{plane.u[j], plane.v[k]}, {-plane.u[k], plane.v[j]}});
    if (!n) {
      throw std::runtime_error("Unproved line-plane normal");
    }
    normal[i] = std::move(*n);
  }
  return [normal = std::move(normal), origin = plane.origin, visit](
             const ExactHomogeneousPoint &point) {
    Expansion result{0};
    for (int i = 0; i < 3; ++i) {
      Expansion offset = point[i];
      visit();
      if (!accumulate_scaled(offset, point[3], -origin[i])) {
        throw std::runtime_error("Original trim height overflow");
      }
      for (const long double n : normal[i]) {
        visit();
        if (!accumulate_scaled(result, offset, n)) {
          throw std::runtime_error("Original trim normal overflow");
        }
      }
    }
    return result;
  };
}

inline std::optional<ExactHomogeneousPoint> exact_spline_at_affine_fraction(
    std::vector<ExactHomogeneousPoint> controls,
    const ExactAffineFraction &fraction,
    const auto &visit)
{
  using namespace exact;
  // De Casteljau evaluation at a rational parameter. The common positive
  // denominator cancels in Cartesian coordinates.
  for (size_t count = controls.size(); count > 1; --count) {
    for (size_t i = 0; i + 1 < count; ++i) {
      for (int axis = 0; axis < 4; ++axis) {
        Expansion value{0};
        for (long double term : fraction.lower_weight) {
          visit();
          if (!accumulate_scaled(value, controls[i][axis], term)) {
            return {};
          }
        }
        for (long double term : fraction.upper_weight) {
          visit();
          if (!accumulate_scaled(value, controls[i + 1][axis], term)) {
            return {};
          }
        }
        controls[i][axis] = std::move(value);
      }
    }
  }
  return std::move(controls.front());
}

/** Exact homogeneous Bernstein controls for one interval in a native span. */
inline std::vector<ExactHomogeneousPoint> exact_curve_interval_controls(
    const RationalBSplineCurve &spline, double lower, double upper, const auto &visit)
{
  const int degree = spline.degree;
  const size_t count = spline.poles.size();
  if (degree < 1 || degree > max_exact_spline_degree || count <= size_t(degree) ||
      spline.knots.size() != count + degree + 1 || spline.weights.size() != count ||
      !(spline.knots[degree] <= lower && lower < upper && upper <= spline.knots[count]))
  {
    return {};
  }
  const auto next = std::upper_bound(
      spline.knots.begin() + degree, spline.knots.begin() + count + 1, lower);
  if (upper > *next) {
    return {};
  }
  const size_t span = size_t(next - spline.knots.begin() - 1);
  std::vector<ExactHomogeneousPoint> controls;
  for (int i = 0; i <= degree; ++i) {
    std::array<double, max_exact_spline_degree> arguments;
    std::fill_n(arguments.begin(), degree - i, lower);
    std::fill_n(arguments.begin() + degree - i, i, upper);
    controls.push_back(
        exact_spline_blossom(spline, span, std::span(arguments).first(degree), visit));
  }
  return controls;
}

inline std::optional<ExactAffineFraction> exact_affine_plane_fraction(
    std::span<const ExactHomogeneousPoint> controls,
    const Surface &plane,
    double lower,
    double upper,
    double parameter,
    const auto &visit)
{
  using namespace exact;
  if (controls.empty() || !(lower < upper) || std::nextafter(lower, INFINITY) != upper) {
    return {};
  }
  const auto height = exact_plane_height(plane, visit);
  std::vector<Expansion> heights;
  for (const auto &point : controls) {
    auto weight = point[3];
    visit();
    if (!accumulate_scaled(weight, controls.front()[3], -1) || weight.back() != 0) {
      return {};
    }
    heights.push_back(height(point));
  }
  const auto fraction = affine_bernstein_fraction(heights, visit);
  const auto nearest = fraction ? rounded_affine_parameter(*fraction, lower, upper) : std::nullopt;
  if (!nearest || nearest->parameter != parameter || nearest->lower != lower ||
      nearest->upper != upper)
  {
    return {};
  }
  return fraction;
}

/** Evaluate the exact point of an already isolated affine curve-plane root. */
inline std::optional<ExactHomogeneousPoint> exact_affine_curve_plane_point(
    const RationalBSplineCurve &spline,
    double lower,
    double upper,
    double parameter,
    const Surface &plane,
    const auto &visit)
{
  auto controls = exact_curve_interval_controls(spline, lower, upper, visit);
  const auto fraction = exact_affine_plane_fraction(
      controls, plane, lower, upper, parameter, visit);
  return fraction ? exact_spline_at_affine_fraction(std::move(controls), *fraction, visit) :
                    std::nullopt;
}

/** Independently prove a rounded section parameter and evaluate the original
 * homogeneous section at the exact rational root inside its double bracket. */
inline std::optional<ExactHomogeneousPoint> exact_affine_isoline_point(
    const RationalBSplineSurface &surface,
    double fixed_value,
    int varying,
    double lower,
    double upper,
    double parameter,
    const Surface &plane,
    const auto &visit)
{
  using namespace exact;
  if (!(0 <= varying && varying < 2 && lower < upper &&
        std::nextafter(lower, upper) == upper && (parameter == lower || parameter == upper)))
  {
    return {};
  }
  auto controls = exact_isoline_span_controls(surface, varying, fixed_value, lower, upper, visit);
  if (!controls) {
    return {};
  }
  const auto height = exact_plane_height(plane, visit);
  std::vector<Expansion> heights;
  for (const auto &control : *controls) {
    heights.push_back(height(control));
  }
  const auto fraction = affine_bernstein_fraction(heights, visit);
  const auto rounded = fraction ? rounded_affine_parameter(*fraction, lower, upper) : std::nullopt;
  if (!rounded || rounded->parameter != parameter || rounded->lower != lower ||
      rounded->upper != upper)
  {
    return {};
  }

  return exact_spline_at_affine_fraction(std::move(*controls), *fraction, visit);
}

/** Prove that the exact homogeneous sample lies on the original line and that
 * rounding the coordinates and line parameter leaves a bounded interior split. */
inline std::optional<LineSplineContact> interior_line_spline_contact(
    const Curve &line, const Edge &trim, const ExactHomogeneousPoint &point,
    double tolerance, const auto &visit)
{
  using namespace exact;
  if (line.kind != CurveKind::Line || !(tolerance > 0 && std::isfinite(tolerance))) {
    return {};
  }
  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(line.u[i]) > std::abs(line.u[axis])) {
      axis = i;
    }
  }
  const double slope = line.u[axis];
  if (slope == 0) {
    return {};
  }
  auto offsets = point;
  for (int i = 0; i < 3; ++i) {
    visit();
    if (!accumulate_scaled(offsets[i], point[3], -line.origin[i])) {
      return {};
    }
  }
  for (int i = 0; i < 3; ++i) {
    visit();
    Expansion cross{0};
    if (!accumulate_scaled(cross, offsets[i], slope) ||
        !accumulate_scaled(cross, offsets[axis], -line.u[i]) || cross.back() != 0)
    {
      return {};
    }
  }
  Expansion denominator{0};
  if (!accumulate_scaled(denominator, point[3], slope)) {
    return {};
  }
  const auto parameter = rounded_ratio(offsets[axis], denominator);
  auto residual = offsets[axis];
  if (!parameter || !accumulate_scaled(residual, denominator, -*parameter)) {
    return {};
  }
  const double other = residual.back() == 0 ? *parameter :
      std::nextafter(*parameter, (residual.back() > 0) == (slope > 0) ? INFINITY : -INFINITY);
  const auto [lo, hi] = std::minmax(*parameter, other);
  if (!(lo > std::min(trim.start, trim.end) && hi < std::max(trim.start, trim.end)) ||
      ((long double)hi - lo) * std::abs(slope) > tolerance / 8)
  {
    return {};
  }
  Vec3 position;
  for (int i = 0; i < 3; ++i) {
    visit();
    const auto coordinate = rounded_ratio(point[i], point[3]);
    if (!coordinate) {
      return {};
    }
    position[i] = *coordinate;
  }
  const Vec3 stored = evaluate(line, *parameter);
  const long double error = std::hypot((long double)stored.x - position.x,
                                       (long double)stored.y - position.y,
                                       (long double)stored.z - position.z);
  if (!(error <= tolerance / 4)) {
    return {};
  }
  return LineSplineContact{std::move(offsets[axis]), std::move(denominator), position, *parameter};
}

inline bool same_line_spline_contact(const LineSplineContact &a, const LineSplineContact &b)
{
  exact::Expansion residual{0};
  for (long double term : b.denominator) {
    if (!exact::accumulate_scaled(residual, a.numerator, term)) {
      return false;
    }
  }
  for (long double term : a.denominator) {
    if (!exact::accumulate_scaled(residual, b.numerator, -term)) {
      return false;
    }
  }
  return residual.back() == 0;
}

/** Invert a straight native carrier at a represented point, then prove the
 * returned parameter in all coordinates. Interior values are never snapped. */
inline std::optional<double> exact_straight_edge_parameter(
    const Curve &curve, const Edge &edge, Vec3 point, auto &&visit)
{
  using namespace exact;
  std::optional<Expansion> numerator, denominator;
  if (curve.kind == CurveKind::Line) {
    for (int axis = 0; axis < 3; ++axis) {
      if (curve.u[axis] == 0) continue;
      visit();
      numerator = product_sum({{point[axis]}, {-curve.origin[axis]}});
      denominator = Expansion{curve.u[axis]};
      break;
    }
  }
  else if (curve.kind == CurveKind::BSpline && curve.spline->degree == 1 &&
           curve.spline->poles.size() == 2)
  {
    const auto &s = *curve.spline;
    for (int axis = 0; axis < 3; ++axis) {
      const double a = s.poles[0][axis], b = s.poles[1][axis], p = point[axis];
      if (a == b) continue;
      visit();
      // The distance to each pole gives the opposite homogeneous basis value.
      const double w0 = s.weights[0], w1 = s.weights[1];
      const double u0 = s.knots[1], u1 = s.knots[2];
      numerator = product_sum({{p, w0, u1}, {-a, w0, u1}, {b, w1, u0}, {-p, w1, u0}});
      denominator = product_sum({{p, w0}, {-a, w0}, {b, w1}, {-p, w1}});
      break;
    }
  }
  const auto t = numerator && denominator ? rounded_ratio(*numerator, *denominator) : std::nullopt;
  if (!t || *t < std::min(edge.start, edge.end) || *t > std::max(edge.start, edge.end) ||
      !exact_curve_point(curve, *t, point, visit))
  {
    return {};
  }
  return t;
}

/** Re-prove the finite line contact when both coordinates of an affine
 * section's chart corner require rounding. */
std::optional<LineSplineContact> affine_isoline_line_contact(
    const RationalBSplineSurface &spline,
    const Surface &plane,
    const RoundedIsolineRoot &root,
    Vec3 uv,
    const Curve &rim,
    const Edge &trim,
    double tolerance,
    size_t &work);

}  // namespace blender::solid::detail
