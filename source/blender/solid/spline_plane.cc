/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersections.hh"
#include "SOL_parametric.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "exact_predicates.hh"
#include "line_plane_root.hh"
#include "spline_identity.hh"
#include "spline_plane_internal.hh"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <stdexcept>

namespace blender::solid {
namespace {
struct Failure {
  SplinePlaneStatus status;
  const char *message;
};
constexpr long double inf = std::numeric_limits<long double>::infinity();
const long double exact_product_floor = std::ldexp(std::numeric_limits<long double>::min(),
    2*std::numeric_limits<long double>::digits+4);
struct Interval {
  long double lo = 0, hi = 0;
  Interval() = default;
  Interval(long double x) : lo(x), hi(x) {}
  Interval(long double a, long double b) : lo(a), hi(b) {}
  bool point() const { return lo == hi; }
  bool zero() const { return lo == 0 && hi == 0; }
};
Interval outward(long double lo, long double hi)
{
  if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi) {
    throw Failure{SplinePlaneStatus::Unresolved,"Spline/plane arithmetic exceeded its range"};
  }
  return {std::nextafter(lo,-inf),std::nextafter(hi,inf)};
}
Interval operator+(Interval a, Interval b)
{
  if (a.zero()) return b;
  if (b.zero()) return a;
  if (a.point() && b.point()) {
    const long double sum = a.lo+b.lo, virtual_b = sum-a.lo;
    const long double remainder = (a.lo-(sum-virtual_b))+(b.lo-virtual_b);
    if (std::isfinite(sum) && remainder == 0) return Interval(sum);
  }
  return outward(a.lo+b.lo,a.hi+b.hi);
}
Interval operator-(Interval a, Interval b) { return a+Interval(-b.hi,-b.lo); }
Interval product(long double a, long double b)
{
  if (a == 0 || b == 0) return Interval(0);
  if (a == 1) return Interval(b);
  if (b == 1) return Interval(a);
  const long double value = a*b;
  if (std::isfinite(value) && std::abs(value) >= exact_product_floor &&
      detail::exact::fused_product_sum(a, b, -value) == 0 &&
      (value != 0 || a == 0 || b == 0))
  {
    return Interval(value);
  }
  return outward(value,value);
}
Interval operator*(Interval a, Interval b)
{
  if (a.zero() || b.zero()) return Interval(0);
  if (a.point() && b.point()) return product(a.lo, b.lo);
  // On each fixed-sign quadrant only two corner products can be extrema.
  const auto bounds = [](long double al, long double bl, long double ah, long double bh) {
    return Interval(product(al, bl).lo, product(ah, bh).hi);
  };
  if (a.lo >= 0) {
    if (b.lo >= 0) return bounds(a.lo, b.lo, a.hi, b.hi);
    if (b.hi <= 0) return bounds(a.hi, b.lo, a.lo, b.hi);
    return bounds(a.hi, b.lo, a.hi, b.hi);
  }
  if (a.hi <= 0) {
    if (b.lo >= 0) return bounds(a.lo, b.hi, a.hi, b.lo);
    if (b.hi <= 0) return bounds(a.hi, b.hi, a.lo, b.lo);
    return bounds(a.lo, b.hi, a.lo, b.lo);
  }
  if (b.lo >= 0) return bounds(a.lo, b.hi, a.hi, b.hi);
  if (b.hi <= 0) return bounds(a.hi, b.lo, a.lo, b.lo);
  return {std::min(product(a.lo, b.hi).lo, product(a.hi, b.lo).lo),
          std::max(product(a.lo, b.lo).hi, product(a.hi, b.hi).hi)};
}
Interval quotient(long double a, long double b)
{
  if (a == 0) return Interval(0);
  if (b == 1) return Interval(a);
  if (a == b) return Interval(1);
  const long double value = a/b;
  if (std::isfinite(value) && std::abs(a) >= exact_product_floor &&
      std::abs(value) >= exact_product_floor && detail::exact::fused_product_sum(-value, b, a) == 0 &&
      (value != 0 || a == 0))
  {
    return Interval(value);
  }
  return outward(value,value);
}
Interval operator/(Interval a, Interval b)
{
  if (b.lo <= 0 && b.hi >= 0) {
    throw Failure{SplinePlaneStatus::Unresolved,"Spline/plane interval denominator is unresolved"};
  }
  if (a.point() && b.point()) return quotient(a.lo, b.lo);
  if (b.hi < 0) {
    a = {-a.hi, -a.lo};
    b = {-b.hi, -b.lo};
  }
  return {quotient(a.lo, a.lo < 0 ? b.lo : b.hi).lo,
          quotient(a.hi, a.hi < 0 ? b.hi : b.lo).hi};
}
Interval mix(Interval a, Interval b, Interval fraction)
{
  // This identity is safe only for the same exact scalar, not merely two
  // overlapping/equal interval enclosures of independently uncertain values.
  if (a.point() && b.point() && a.lo == b.lo) return a;
  return (Interval(1)-fraction)*a+fraction*b;
}
int sign(Interval a) { return a.lo > 0 ? 1 : a.hi < 0 ? -1 : 0; }
using Point = std::array<Interval,3>;
using Polynomial = std::vector<Interval>;
bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
Point vector(Vec3 p) { return {Interval(p.x),Interval(p.y),Interval(p.z)}; }
Point cross_interval(Point a, Point b)
{
  return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};
}
Interval height(Vec3 p, Vec3 origin, const Point &normal)
{
  Interval result;
  for (int i = 0; i < 3; ++i) {
    result = result+(Interval(p[i])-Interval(origin[i]))*normal[i];
  }
  return result;
}
long double magnitude(Interval a) { return std::max(std::abs(a.lo),std::abs(a.hi)); }
struct Budget {
  const SplinePlaneOptions &options;
  SplinePlaneIntersection &result;
  size_t *aggregate_work = nullptr;

  void charge_aggregate()
  {
    if (aggregate_work) {
      if (!*aggregate_work) {
        throw Failure{SplinePlaneStatus::Limit, "Spline intersection exhausted its aggregate work"};
      }
      --*aggregate_work;
    }
  }

  void update()
  {
    if (result.coefficient_updates == options.max_coefficient_updates) {
      throw Failure{SplinePlaneStatus::Limit,"Spline/plane coefficient budget exhausted"};
    }
    charge_aggregate();
    ++result.coefficient_updates;
  }
  void visit()
  {
    if (result.visited == options.max_visits) {
      throw Failure{SplinePlaneStatus::Limit,"Spline/plane subdivision budget exhausted"};
    }
    charge_aggregate();
    ++result.visited;
  }
};

Polynomial span_polynomial(const RationalBSplineCurve &s, size_t span, double a, double b,
                           const Surface &plane, const Point &normal,
                           Interval &minimum_weight, Budget &budget)
{
  const size_t p = size_t(s.degree);
  double weight_scale = 0;
  for (size_t j = 0; j <= p; ++j) {
    weight_scale = std::max(weight_scale,s.weights[span-p+j]);
  }
  minimum_weight = Interval(1);
  std::vector<Polynomial> values(p+1);
  for (size_t j = 0; j <= p; ++j) {
    budget.update();
    const size_t i = span-p+j;
    const Interval weight = Interval(s.weights[i])/Interval(weight_scale);
    minimum_weight.lo = std::min(minimum_weight.lo,weight.lo);
    values[j] = {height(s.poles[i],plane.origin,normal)*weight};
  }
  if (!(minimum_weight.lo > 0)) {
    throw Failure{SplinePlaneStatus::Unresolved,"Spline/plane weights exceeded arithmetic range"};
  }
  // Scalar homogeneous de Boor, retaining each intermediate polynomial in
  // Bernstein form over [a,b]. Multiplication by the linear alpha raises degree.
  for (size_t r = 1; r <= p; ++r) {
    for (size_t j = p; j >= r; --j) {
      const size_t i = span-p+j;
      const Interval denominator = Interval(s.knots[i+p-r+1])-Interval(s.knots[i]);
      const Interval alpha0 = (Interval(a)-Interval(s.knots[i]))/denominator;
      const Interval alpha1 = (Interval(b)-Interval(s.knots[i]))/denominator;
      Polynomial next(r+1);
      for (size_t k = 0; k <= r; ++k) {
        budget.update();
        const Interval fraction = Interval(static_cast<long double>(k))/Interval(static_cast<long double>(r));
        Interval first, last;
        if (k < r) {
          first = mix(values[j-1][k],values[j][k],alpha0);
        }
        if (k > 0) {
          last = mix(values[j-1][k-1],values[j][k-1],alpha1);
        }
        next[k] = k == 0 ? first : k == r ? last : mix(first,last,fraction);
      }
      values[j] = std::move(next);
    }
  }
  return std::move(values.back());
}

Interval parameter_height(const RationalBSplineCurve &s, size_t span, double parameter,
                            const Surface &plane, const Point &normal, Budget &budget)
{
  const size_t p = size_t(s.degree);
  double weight_scale = 0;
  for (size_t j = 0; j <= p; ++j) {
    weight_scale = std::max(weight_scale,s.weights[span-p+j]);
  }
  std::vector<Point> values(p+1);
  for (size_t j = 0; j <= p; ++j) {
    const size_t i = span-p+j;
    const Interval weight = Interval(s.weights[i])/Interval(weight_scale);
    for (int axis = 0; axis < 3; ++axis) {
      budget.update();
      values[j][axis] = (Interval(s.poles[i][axis])-Interval(plane.origin[axis]))*weight;
    }
  }
  for (size_t r = 1; r <= p; ++r) {
    for (size_t j = p; j >= r; --j) {
      const size_t i = span-p+j;
      const Interval alpha = (Interval(parameter)-Interval(s.knots[i]))/
          (Interval(s.knots[i+p-r+1])-Interval(s.knots[i]));
      for (int axis = 0; axis < 3; ++axis) {
        budget.update();
        values[j][axis] = mix(values[j-1][axis],values[j][axis],alpha);
      }
    }
  }
  // Project after evaluating the homogeneous point. A shared uncertain normal
  // coefficient must not obscure an exactly zero coordinate by being distributed
  // independently across every pole before cancellation.
  Interval result;
  for (int axis = 0; axis < 3; ++axis) result = result+values.back()[axis]*normal[axis];
  return result;
}

std::optional<detail::exact::Expansion> exact_plane_height(
    const detail::ExactHomogeneousPoint &point, const Surface &plane, Budget &budget)
{
  using namespace detail::exact;
  Expansion height;
  for (int axis = 0; axis < 3; ++axis) {
    const int j = (axis + 1) % 3, k = (axis + 2) % 3;
    budget.update();
    const auto coefficient = product_sum(
        {{plane.u[j], plane.v[k]}, {-plane.u[k], plane.v[j]}});
    Expansion relative = point[axis];
    if (!coefficient || !accumulate_scaled(relative, point[3], -plane.origin[axis])) {
      return {};
    }
    for (long double term : *coefficient) {
      budget.update();
      if (!accumulate_scaled(height, relative, term)) return {};
    }
  }
  return height;
}

bool parameter_on_plane(const RationalBSplineCurve &s,
                        size_t span,
                        double parameter,
                        const Surface &plane,
                        const Point &normal,
                        Budget &budget)
{
  const Interval bounded = parameter_height(s, span, parameter, plane, normal, budget);
  if (bounded.zero()) {
    return true;
  }
  if (sign(bounded) || s.degree > detail::max_exact_spline_degree) {
    return false;
  }
  // A represented root can use nonrepresentable interpolation fractions.
  // Keep their common denominator and prove the plane equation before division.
  try {
    const auto point = detail::exact_spline_homogeneous(s, span, parameter,
                                                       [&]() { budget.update(); });
    const auto height = exact_plane_height(point, plane, budget);
    return height && height->back() == 0;
  }
  catch (const std::runtime_error &) {
    return false;
  }
}

Interval enclose_expansion(const detail::exact::Expansion &terms)
{
  Interval bound;
  if (terms.back() != 0) {
    for (long double term : terms) bound = bound + Interval(term);
  }
  return bound;
}

/** Recompute the original homogeneous Bernstein coefficients on a short
 * interval where repeated outward rounding can hide contact order or signs. */
std::optional<Polynomial> exact_plane_restriction(const RationalBSplineCurve &s,
                                                  size_t span,
                                                  double a,
                                                  double b,
                                                  const Surface &plane,
                                                  Budget &budget)
{
  if (s.degree > detail::max_exact_spline_degree) return {};
  try {
    const double weight_scale = *std::max_element(s.weights.begin() + span - s.degree,
                                                   s.weights.begin() + span + 1);
    std::array<double, detail::max_exact_spline_degree> parameters;
    parameters.fill(a);
    const auto used = std::span(parameters).first(s.degree);
    Polynomial coefficients;
    coefficients.reserve(s.degree + 1);
    for (int i = 0; i <= s.degree; ++i) {
      detail::exact::Expansion denominator;
      const auto point = detail::exact_spline_blossom(
          s, span, used, [&]() { budget.update(); }, &denominator);
      const auto height = exact_plane_height(point, plane, budget);
      if (!height) return {};
      const Interval scaled_weight = enclose_expansion(denominator) * Interval(weight_scale);
      if (scaled_weight.lo <= 0) return {};
      coefficients.push_back(enclose_expansion(*height) / scaled_weight);
      if (i < s.degree) parameters[s.degree - i - 1] = b;
    }
    return coefficients;
  }
  catch (const std::runtime_error &) {
    return {};
  }
}

std::pair<Polynomial,Polynomial> subdivide(const Polynomial &p, double a, double middle, double b,
                                          Budget &budget)
{
  const Interval alpha = (Interval(middle)-Interval(a))/(Interval(b)-Interval(a));
  Polynomial values = p, left(p.size()), right(p.size());
  left.front() = p.front(); right.back() = p.back();
  for (size_t r = 1; r < p.size(); ++r) {
    for (size_t i = 0; i < p.size()-r; ++i) {
      budget.update();
      values[i] = mix(values[i],values[i+1],alpha);
    }
    left[r] = values.front(); right[p.size()-r-1] = values[p.size()-r-1];
  }
  return {std::move(left),std::move(right)};
}

long double binomial(size_t n, size_t k)
{
  // n <= 32: all these integer products/results fit exactly in long double on
  // the supported arithmetic path. Interval division below still encloses ratios.
  uint64_t value = 1;
  for (size_t i = 1; i <= std::min(k,n-k); ++i) {
    value = value*(n-i+1)/i;
  }
  return static_cast<long double>(value);
}

uint64_t binomial_common_scale(int degree)
{
  uint64_t scale = 1;
  for (int i = 0; i <= degree; ++i) {
    scale = std::lcm(scale, uint64_t(binomial(degree, i)));
  }
  return scale;
}

struct Root {
  SplinePlaneRoot value;
  int left_sign = 0, right_sign = 0;
};

/** The plane numerator of one rational quadratic span has Bernstein
 * ordinates b0, b1, b2. Its discriminant is 4(b1*b1 - b0*b2). Prove a
 * double root before interval subdivision can obscure its contact order. */
std::optional<double> rational_quadratic_double_root(const RationalBSplineCurve &curve,
                                                     const Surface &plane,
                                                     Budget &budget)
{
  using namespace detail::exact;
  if (curve.degree != 2 || curve.poles.size() != 3 ||
      curve.knots.front() != curve.knots[2] || curve.knots.back() != curve.knots[3] ||
      (curve.weights[0] == curve.weights[1] && curve.weights[1] == curve.weights[2]))
  {
    return {};
  }
  std::array<Expansion, 3> height;
  for (size_t i = 0; i < height.size(); ++i) {
    budget.update();
    Curve pole;
    pole.origin = curve.poles[i];
    const auto value = line_plane_value(plane, pole, 0);
    if (!value || !accumulate_scaled(height[i], *value, curve.weights[i])) return {};
  }
  Expansion discriminant;
  for (long double term : height[1]) {
    budget.update();
    if (!accumulate_scaled(discriminant, height[1], term)) return {};
  }
  for (long double term : height[0]) {
    budget.update();
    if (!accumulate_scaled(discriminant, height[2], -term)) return {};
  }
  if (discriminant.back() != 0) return {};
  Expansion left = height[0], right = height[2];
  budget.update();
  if (!accumulate_scaled(left, height[1], -1) || !accumulate_scaled(right, height[1], -1)) {
    return {};
  }
  Expansion denominator = left, numerator;
  budget.update();
  if (!accumulate_scaled(denominator, right, 1) || denominator.back() == 0 ||
      !accumulate_scaled(numerator, left, curve.knots[3]) ||
      !accumulate_scaled(numerator, right, curve.knots[2]))
  {
    return {};
  }
  const auto root = rounded_ratio(numerator, denominator);
  if (!root || *root < curve.knots[2] || *root > curve.knots[3] ||
      !accumulate_scaled(numerator, denominator, -*root) || numerator.back() != 0)
  {
    return {};
  }
  return root;
}

void endpoint_root(std::map<double,Root> &roots, double parameter, size_t multiplicity,
                   int side_sign, bool start)
{
  auto [entry,inserted] = roots.try_emplace(parameter,
      Root{{parameter,parameter,parameter,multiplicity > 1}});
  Root &root = entry->second;
  if (!inserted && root.value.lower != root.value.upper) {
    throw Failure{SplinePlaneStatus::Unresolved,"Distinct spline roots share a double parameter"};
  }
  int &side = start ? root.right_sign : root.left_sign;
  if (side && side != side_sign) {
    throw Failure{SplinePlaneStatus::Unresolved,"Spline knot contact has inconsistent side signs"};
  }
  side = side_sign;
  root.value.tangent |= multiplicity > 1;
  if (root.left_sign && root.right_sign && root.left_sign == root.right_sign) {
    root.value.tangent = true;
  }
}
bool remove_endpoint_roots(Polynomial &p, double a, double b,
                            std::map<double,Root> &roots, Budget &budget)
{
  const size_t degree = p.size()-1;
  size_t first = 0, last = p.size();
  while (first < last && p[first].zero()) ++first;
  if (first == last) return false;
  while (p[last-1].zero()) --last;
  const size_t trailing = p.size()-last;
  if ((first && !sign(p[first])) || (trailing && !sign(p[last-1]))) {
    throw Failure{SplinePlaneStatus::Unresolved,"Spline endpoint contact order is ambiguous"};
  }
  if (first) endpoint_root(roots,a,first,sign(p[first]),true);
  if (trailing) endpoint_root(roots,b,trailing,sign(p[last-1]),false);
  if (first || trailing) {
    // Divide by x^first (1-x)^trailing. These factors are positive and <= 1
    // inside the interval: roots/signs are retained and |original| <= |quotient|.
    Polynomial reduced(last-first);
    for (size_t i = 0; i < reduced.size(); ++i) {
      budget.update();
      reduced[i] = p[i+first]*(Interval(binomial(degree,i+first))/
                               Interval(binomial(reduced.size()-1,i)));
    }
    p = std::move(reduced);
  }
  return true;
}

std::optional<double> nearest_root_parameter(const Polynomial &polynomial, double low, double high,
                                             Budget &budget)
{
  Polynomial values = polynomial;
  for (size_t count = values.size(); count > 1; --count) {
    for (size_t i = 1; i < count; ++i) {
      budget.update();
      values[i - 1] = mix(values[i - 1], values[i], Interval(.5L));
    }
  }
  // The unique root lies on the side whose endpoint has the opposite
  // sign to the midpoint. Exact midpoint ties choose the lower double.
  const Interval midpoint = values.front();
  if (midpoint.zero()) return low;
  if (!sign(midpoint)) return {};
  return sign(midpoint) == sign(polynomial.front()) ? high : low;
}

void isolate_span_roots(Polynomial polynomial,
                        double a,
                        double b,
                        const std::array<double, 2> &trim,
                        Interval minimum_weight,
                        long double normal_lower,
                        const auto &is_root,
                        const auto &refine_coefficients,
                        std::map<double, Root> &roots,
                        Budget &budget,
                        bool allow_rounded_trim_endpoints = false)
{
  struct Node {
    Polynomial polynomial;
    double a, b;
    bool source_start = true, source_end = true;
  };
  std::vector<Node> pending{{std::move(polynomial),a,b}};
  const long double parameter_scale = std::max({std::abs(static_cast<long double>(a)),
      std::abs(static_cast<long double>(b)),static_cast<long double>(b)-a});
  const long double parameter_accuracy = 64*std::numeric_limits<double>::epsilon()*parameter_scale;
  while (!pending.empty()) {
    budget.visit();
    Node node = std::move(pending.back()); pending.pop_back();
    const long double width = static_cast<long double>(node.b) - node.a;
    const double middle = std::midpoint(node.a, node.b);
    const bool can_split = node.a < middle && middle < node.b;
    const bool tightly_rounded = budget.options.nearest_parameter && !can_split;
    if (tightly_rounded ||
        ((!can_split || width <= std::sqrt(std::numeric_limits<double>::epsilon()) * parameter_scale) &&
         std::any_of(node.polynomial.begin(), node.polynomial.end(), [](Interval coefficient) {
          return !coefficient.zero() && !sign(coefficient);
        })))
    {
      if (auto refined = refine_coefficients(node.a, node.b)) {
        node.polynomial = std::move(*refined);
      }
    }
    // A direct evaluation check can establish an exact knot/dyadic
    // contact obscured by polynomial conversion roundoff. Once an endpoint
    // factor has been removed, do not reintroduce that source root into its
    // quotient; newly created interior subdivision endpoints remain eligible.
    if (node.source_start && !node.polynomial.front().zero() &&
        !sign(node.polynomial.front()) &&
        is_root(node.a))
    {
      node.polynomial.front() = Interval(0);
    }
    if (node.source_end && !node.polynomial.back().zero() &&
        !sign(node.polynomial.back()) &&
        is_root(node.b))
    {
      node.polynomial.back() = Interval(0);
    }
    const bool start_removed = node.polynomial.front().zero();
    const bool end_removed = node.polynomial.back().zero();
    if (!remove_endpoint_roots(node.polynomial,node.a,node.b,roots,budget)) {
      throw Failure{SplinePlaneStatus::Unresolved,"Spline root isolation reached an unresolved zero interval"};
    }
    int previous_sign = 0, variations = 0;
    bool resolved = true;
    long double maximum = 0;
    for (Interval coefficient : node.polynomial) {
      maximum = std::max(maximum,magnitude(coefficient));
      if (coefficient.zero()) continue;
      const int current_sign = sign(coefficient);
      if (!current_sign) {
        resolved = false;
        continue;
      }
      variations += previous_sign != 0 && previous_sign != current_sign;
      previous_sign = current_sign;
    }
    if (resolved && variations == 0) continue;
    // A single sign variation certifies one simple open-interval root.
    // Bound the entire bracket's world plane residual before choosing a
    // representative, and keep distinct native parameters instead of welding.
    const Interval residual = Interval(maximum)/minimum_weight/Interval(normal_lower);
    if (resolved && variations == 1 && width <= parameter_accuracy)
    {
      // Trim-relative bisection can miss a simple dyadic parameter such as
      // 3/4 in [1/4,1]. Try a binary grid point from the isolated bracket and
      // prove it on the original curve before using it as a topology key.
      double candidate = middle;
      bool exact = false;
      if (can_split) {
        const int exponent = std::ilogb(width) + 1;
        candidate = std::scalbn(std::round(std::scalbn(middle, -exponent)), exponent);
        exact = node.a < candidate && candidate < node.b && is_root(candidate);
      }
      // Keep the isolating bracket even if the nearest parameter rounds to
      // a trim endpoint. Only callers checking an existing junction can
      // request such candidates.
      std::optional<double> representative;
      if (budget.options.nearest_parameter) {
        if (!can_split) {
          representative = nearest_root_parameter(node.polynomial, node.a, node.b, budget);
        }
      }
      else {
        representative = can_split ? middle : node.a > trim[0] ? node.a : node.b;
      }
      const bool in_trim = representative &&
          ((trim[0] < *representative && *representative < trim[1]) ||
           (allow_rounded_trim_endpoints && tightly_rounded &&
            (*representative == trim[0] || *representative == trim[1])));
      if (exact || (in_trim && budget.options.distance_tolerance > 0 &&
                    residual.hi <= budget.options.distance_tolerance))
      {
        const SplinePlaneRoot root = exact ?
            SplinePlaneRoot{candidate, candidate, candidate, false} :
            SplinePlaneRoot{*representative, node.a, node.b, false};
        if (!roots.emplace(root.parameter, Root{root}).second) {
          throw Failure{SplinePlaneStatus::Unresolved,"Distinct spline roots share a double parameter"};
        }
        continue;
      }
    }
    if (!can_split) {
      throw Failure{SplinePlaneStatus::Unresolved,"Spline/plane root exceeded double parameter precision"};
    }
    auto halves = subdivide(node.polynomial,node.a,middle,node.b,budget);
    pending.push_back({std::move(halves.second),middle,node.b,true,
                        node.source_end && !end_removed});
    pending.push_back({std::move(halves.first),node.a,middle,
                        node.source_start && !start_removed,true});
  }
}
}  // namespace

SplinePlaneIntersection detail::isolate_exact_spline_roots(
    std::span<const double> breaks,
    const std::function<std::vector<ExactSplineCoefficient>(double, double)> &bernstein_span,
    const std::function<bool(double)> &is_root,
    SplinePlaneOptions options,
    size_t *aggregate_work,
    bool allow_affine_rounding)
{
  SplinePlaneIntersection result;
  try {
    if (!options.nearest_parameter) {
      options.distance_tolerance = 0;
    }
    Budget budget{options, result, aggregate_work};
    std::map<double, Root> roots;
    bool coincident = false, noncoincident = false;
    for (size_t i = 1; i < breaks.size(); ++i) {
      const double a = breaks[i - 1], b = breaks[i];
      const auto enclose = [&](std::span<const ExactSplineCoefficient> coefficients) {
        Polynomial polynomial;
        polynomial.reserve(coefficients.size());
        for (const auto &coefficient : coefficients) {
          budget.update();
          polynomial.push_back(enclose_expansion(coefficient.numerator) /
                               enclose_expansion(coefficient.denominator));
        }
        return polynomial;
      };
      const auto coefficients = bernstein_span(a, b);
      Polynomial polynomial = enclose(coefficients);
      const bool flat = std::all_of(polynomial.begin(), polynomial.end(),
                                    [](Interval value) { return value.zero(); });
      coincident |= flat;
      noncoincident |= !flat;
      if (coincident && noncoincident) {
        throw Failure{SplinePlaneStatus::Unresolved, "Spline borders partly coincide"};
      }
      if (!flat) {
        if (allow_affine_rounding &&
            std::all_of(coefficients.begin(), coefficients.end(), [](const auto &coefficient) {
              return coefficient.denominator.size() == 1 && coefficient.denominator.front() == 1;
            }))
        {
          std::vector<detail::exact::Expansion> heights;
          heights.reserve(coefficients.size());
          for (const auto &coefficient : coefficients) {
            budget.update();
            heights.push_back(coefficient.numerator);
          }
          const auto fraction = detail::affine_bernstein_fraction(heights, [&]() {
            budget.update();
          });
          const auto rounded = fraction ? detail::rounded_affine_parameter(*fraction, a, b) :
                                          std::nullopt;
          if (rounded && rounded->lower < rounded->upper) {
            budget.visit();
            const SplinePlaneRoot root{rounded->parameter, rounded->lower, rounded->upper, false};
            if (!roots.emplace(root.parameter, Root{root}).second) {
              throw Failure{SplinePlaneStatus::Unresolved,
                            "Distinct spline roots share a double parameter"};
            }
            continue;
          }
        }
        isolate_span_roots(std::move(polynomial), a, b, {a, b}, Interval(1), 1, is_root,
                           [&](double lower, double upper) -> std::optional<Polynomial> {
                             if (!options.nearest_parameter) {
                               return {};
                             }
                             // At double precision, rebuild the original
                             // coefficients rather than using accumulated
                             // subdivision rounding to pick a parameter.
                             return enclose(bernstein_span(lower, upper));
                           },
                           roots, budget);
      }
    }
    result.intersection.state = coincident ? EdgePlaneState::Coincident :
        roots.empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
    for (const auto &[parameter, root] : roots) {
      result.roots.push_back(root.value);
      result.intersection.parameters.push_back(parameter);
      result.intersection.tangent |= root.value.tangent;
    }
    result.status = SplinePlaneStatus::Complete;
    return result;
  }
  catch (const Failure &failure) {
    result.status = failure.status;
    result.message = failure.message;
  }
  catch (const std::exception &exception) {
    result.status = SplinePlaneStatus::Unresolved;
    result.message = exception.what();
  }
  result.intersection.state = EdgePlaneState::Uncertain;
  return result;
}

SplinePlaneIntersection detail::intersect_spline_plane_with_work(const Curve &support,
                                                                 const Edge &edge,
                                                                 const Surface &plane,
                                                                 SplinePlaneOptions options,
                                                                 size_t *aggregate_work,
                                                                 bool allow_rounded_trim_endpoints)
{
  SplinePlaneIntersection result;
  try {
    if (support.kind != CurveKind::BSpline || !support.spline || !finite(support.origin) ||
        !finite(support.u) || !finite(support.v) || !finite(support.w) ||
        !std::isfinite(edge.start) || !std::isfinite(edge.end) || edge.start == edge.end ||
        plane.kind != SurfaceKind::Plane || !finite(plane.origin) || !finite(plane.u) ||
        !finite(plane.v) || !std::isfinite(options.distance_tolerance) ||
        options.distance_tolerance < 0 || !options.max_visits || options.max_visits > 1048576 ||
        !options.max_coefficient_updates || options.max_coefficient_updates > 16777216)
    {
      throw Failure{SplinePlaneStatus::InvalidInput,"Invalid spline/plane input or work policy"};
    }
    const auto &s = *support.spline;
    std::string error;
    if (s.degree > 32 || !validate_spline(s,&error)) {
      throw Failure{SplinePlaneStatus::InvalidInput,"Invalid native spline/plane curve data"};
    }
    const double low = std::min(edge.start,edge.end), high = std::max(edge.start,edge.end);
    const size_t degree = size_t(s.degree);
    if (low < s.knots[degree] || high > s.knots[s.poles.size()]) {
      throw Failure{SplinePlaneStatus::InvalidInput,"Spline/plane edge exceeds its original knot domain"};
    }
    if (s.poles.size() > 131072) {
      throw Failure{SplinePlaneStatus::Limit,"Spline/plane source exceeds its pole limit"};
    }
    const Point normal = cross_interval(vector(plane.u),vector(plane.v));
    long double normal_lower_squared = 0;
    for (Interval coordinate : normal) {
      const long double nearest = sign(coordinate) ?
          std::min(std::abs(coordinate.lo),std::abs(coordinate.hi)) : 0;
      normal_lower_squared = std::nextafter(normal_lower_squared+
          std::nextafter(nearest*nearest,-inf),-inf);
    }
    const long double normal_lower = std::nextafter(std::sqrt(normal_lower_squared),-inf);
    if (!(normal_lower > 0) || !std::isfinite(normal_lower)) {
      throw Failure{SplinePlaneStatus::InvalidInput,"Spline/plane support frame is singular or unresolved"};
    }
    Budget budget{options, result, aggregate_work};
    std::map<double,Root> roots;
    bool coincident = false, noncoincident = false;
    const auto contact = rational_quadratic_double_root(s, plane, budget);
    if (contact) {
      budget.visit();
      if (low <= *contact && *contact <= high) {
        roots.emplace(*contact, Root{{*contact,*contact,*contact,true}});
      }
    }
    const size_t first_span = size_t(std::upper_bound(s.knots.begin()+degree,
        s.knots.begin()+s.poles.size()+1,low)-s.knots.begin()-1);
    for (size_t span = first_span; !contact && span < s.poles.size() && s.knots[span] < high;
         ++span)
    {
      const double a = std::max(low,s.knots[span]), b = std::min(high,s.knots[span+1]);
      if (!(a < b)) continue;
      Interval minimum_weight;
      Polynomial polynomial = span_polynomial(s,span,a,b,plane,normal,minimum_weight,budget);
      const bool flat = std::all_of(polynomial.begin(),polynomial.end(),
                                    [](Interval value) { return value.zero(); });
      coincident |= flat; noncoincident |= !flat;
      if (coincident && noncoincident) {
        throw Failure{SplinePlaneStatus::Unresolved,"Spline edge has a partly coplanar interval"};
      }
      if (flat) continue;
      if (degree == 1 && options.distance_tolerance > 0 &&
          (options.nearest_parameter || sign(polynomial.front()) != sign(polynomial.back())))
      {
        // Solve a transverse affine root from its original homogeneous heights.
        // Nearly coplanar spans otherwise subdivide to overcome cancellation.
        const auto visit = [&]() { budget.update(); };
        const auto height = detail::exact_plane_height(plane, visit);
        const std::array heights{
            height(detail::exact_spline_blossom(s, span, std::array{a}, visit)),
            height(detail::exact_spline_blossom(s, span, std::array{b}, visit))};
        const auto fraction = detail::affine_bernstein_fraction(heights, visit);
        const auto rounded = fraction ? detail::rounded_affine_parameter(*fraction, a, b) :
                                        std::nullopt;
        if (rounded &&
            ((low < rounded->parameter && rounded->parameter < high) ||
             allow_rounded_trim_endpoints))
        {
          bool bounded = rounded->lower == rounded->upper;
          if (!bounded) {
            Interval weight;
            const auto restricted = span_polynomial(
                s, span, rounded->lower, rounded->upper, plane, normal, weight, budget);
            const long double maximum = std::max(magnitude(restricted.front()),
                                                 magnitude(restricted.back()));
            bounded = (Interval(maximum) / weight / Interval(normal_lower)).hi <=
                      options.distance_tolerance;
          }
          if (bounded) {
            budget.visit();
            const SplinePlaneRoot root{rounded->parameter, rounded->lower, rounded->upper, false};
            if (!roots.emplace(root.parameter, Root{root}).second) {
              throw Failure{SplinePlaneStatus::Unresolved, "Distinct spline roots share a double parameter"};
            }
            continue;
          }
        }
      }
      isolate_span_roots(std::move(polynomial), a, b, {low, high}, minimum_weight, normal_lower,
                         [&](double t) { return parameter_on_plane(s, span, t, plane, normal, budget); },
                         [&](double from, double to) {
                           return exact_plane_restriction(s, span, from, to, plane, budget);
                         },
                         roots, budget, allow_rounded_trim_endpoints);
    }
    result.intersection.state = coincident ? EdgePlaneState::Coincident :
        roots.empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
    for (const auto &[parameter,root] : roots) {
      const auto sample = evaluate_spline(s,parameter);
      if (!sample || !finite(sample->position)) {
        throw Failure{SplinePlaneStatus::Unresolved,"Spline root cannot be evaluated in native coordinate range"};
      }
      result.roots.push_back(root.value);
      result.intersection.parameters.push_back(parameter);
      result.intersection.tangent |= root.value.tangent;
    }
    if (edge.start > edge.end) {
      std::reverse(result.roots.begin(),result.roots.end());
      std::reverse(result.intersection.parameters.begin(),result.intersection.parameters.end());
    }
    result.status = SplinePlaneStatus::Complete;
    return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &exception) { result.status = SplinePlaneStatus::Unresolved; result.message = exception.what(); }
  result.intersection = {EdgePlaneState::Uncertain,{},false};
  result.roots.clear();
  return result;
}

SplinePlaneIntersection intersect_spline_plane(const Curve &support, const Edge &edge,
                                               const Surface &plane, SplinePlaneOptions options)
{
  return detail::intersect_spline_plane_with_work(support, edge, plane, options, nullptr);
}

std::optional<Vec3> detail::represented_spline_plane_root(const Curve &c,
                                                        const Surface &plane,
                                                        const SplinePlaneRoot &root,
                                                        double tolerance)
{
  if (c.kind != CurveKind::BSpline || plane.kind != SurfaceKind::Plane || root.tangent ||
      !std::isfinite(tolerance) || !(tolerance > 0) || !(root.lower < root.upper) ||
      std::nextafter(root.lower, INFINITY) != root.upper ||
      (root.parameter != root.lower && root.parameter != root.upper))
    return {};
  const Vec3 evaluated = evaluate(c, root.parameter);
  const double displacement = tolerance / 16;
  const auto point = exact_plane_point(evaluated, plane, displacement, []() {});
  if (!point || *point == evaluated) return point;

  // Recheck the projected case on the original coefficients. Merely having
  // a nearby point on the plane does not prove a root in this bracket.
  const Edge bracket{0, 0, {}, root.lower, root.upper};
  const auto isolated = intersect_spline_plane_with_work(
      c, bracket, plane, {displacement, 512, 8192, true}, nullptr, true);
  if (isolated.status != SplinePlaneStatus::Complete || isolated.roots.size() != 1 ||
      isolated.roots.front().tangent || isolated.roots.front().parameter != root.parameter ||
      isolated.roots.front().lower != root.lower || isolated.roots.front().upper != root.upper)
    return {};
  const auto bounds = bound_curve(c, root.lower, root.upper);
  if (!bounds) return {};
  for (int axis = 0; axis < 3; ++axis) {
    if (std::max((long double)(*point)[axis] - bounds->min[axis],
                 (long double)bounds->max[axis] - (*point)[axis]) > displacement)
      return {};
  }
  return point;
}

std::optional<Vec3> detail::canonical_affine_spline_plane_root(const Curve &curve,
                                                               const Surface &plane,
                                                               const SplinePlaneRoot &root,
                                                               double tolerance,
                                                               size_t &work,
                                                               const Curve *paired) try
{
  using namespace exact;
  if (plane.kind != SurfaceKind::Plane || root.tangent || !std::isfinite(tolerance) ||
      !(tolerance > 0) || !(root.lower < root.upper) ||
      std::nextafter(root.lower, INFINITY) != root.upper ||
      (root.parameter != root.lower && root.parameter != root.upper))
    return {};
  const auto visit = [&]() {
    if (!work) throw std::runtime_error("Affine root proof exhausted its work");
    --work;
  };
  const auto add = [&](Expansion &sum, const Expansion &value, long double factor) {
    visit();
    if (!accumulate_scaled(sum, value, factor))
      throw std::runtime_error("Affine root exceeded exact arithmetic range");
  };
  const auto multiply_add = [&](Expansion &sum, const Expansion &a, const Expansion &b, int sign) {
    for (long double component : b) add(sum, a, sign * component);
  };
  const auto controls = [&](const Curve &c) {
    if (c.kind != CurveKind::BSpline || !c.spline) {
      return std::vector<ExactHomogeneousPoint>();
    }
    return exact_curve_interval_controls(*c.spline, root.lower, root.upper, visit);
  };
  auto control = controls(curve);
  const auto fraction = exact_affine_plane_fraction(
      control, plane, root.lower, root.upper, root.parameter, visit);
  if (!fraction) {
    return {};
  }
  const auto point = exact_spline_at_affine_fraction(std::move(control), *fraction, visit);
  if (!point) return {};
  if (paired) {
    auto other_controls = controls(*paired);
    if (other_controls.empty()) return {};
    const auto other = exact_spline_at_affine_fraction(std::move(other_controls), *fraction, visit);
    if (!other) return {};
    for (int axis = 0; axis < 3; ++axis) {
      Expansion difference;
      multiply_add(difference, (*point)[axis], (*other)[3], 1);
      multiply_add(difference, (*other)[axis], (*point)[3], -1);
      if (difference.back() != 0) return {};
    }
  }
  Vec3 stored;
  for (int axis = 0; axis < 3; ++axis) {
    visit();
    const auto rounded = rounded_ratio((*point)[axis], (*point)[3]);
    if (!rounded) return {};
    stored[axis] = *rounded;
  }
  for (const Curve *c : {&curve, paired}) {
    if (!c) continue;
    const auto bounds = bound_curve(*c, root.lower, root.upper);
    if (!bounds) return {};
    for (int axis = 0; axis < 3; ++axis) {
      if (std::max((long double)stored[axis] - bounds->min[axis],
                   (long double)bounds->max[axis] - stored[axis]) > tolerance / 16.L)
        return {};
    }
  }
  return stored;
}
catch (const std::runtime_error &) {
  return {};
}

SplineSurfacePlaneSections intersect_spline_surface_plane(const Surface &support,
                                                          const SurfaceDomain &chart,
                                                          const Surface &plane,
                                                          SplinePlaneOptions options)
{
  using namespace detail::exact;
  SplineSurfacePlaneSections result;
  try {
    if (support.kind != SurfaceKind::BSpline || !support.spline ||
        support.spline->u_degree > 32 || support.spline->v_degree > 32 ||
        plane.kind != SurfaceKind::Plane || !finite(plane.origin) ||
        !finite(plane.u) || !finite(plane.v) || !std::isfinite(length(cross(plane.u, plane.v))) ||
        length(cross(plane.u, plane.v)) == 0 ||
        !std::isfinite(options.distance_tolerance) || options.distance_tolerance < 0 ||
        !options.max_visits || options.max_visits > 1048576 ||
        !options.max_coefficient_updates || options.max_coefficient_updates > 16777216)
    {
      throw Failure{SplinePlaneStatus::InvalidInput, "Invalid spline surface or plane section policy"};
    }
    const auto &s = *support.spline;
    const auto domain = spline_domain(s);
    if (!domain) {
      throw Failure{SplinePlaneStatus::InvalidInput, "Invalid spline surface control net"};
    }
    const std::array axes{&s.u_knots, &s.v_knots};
    const std::array counts{s.u_count, s.v_count};
    const std::array degrees{s.u_degree, s.v_degree};
    std::array<size_t, 2> first, last, active_count;
    for (int axis = 0; axis < 2; ++axis) {
      if (!std::isfinite(chart.min[axis]) || !std::isfinite(chart.max[axis]) ||
          chart.min[axis] >= chart.max[axis] ||
          chart.min[axis] < (*domain)[axis].min || chart.max[axis] > (*domain)[axis].max)
      {
        throw Failure{SplinePlaneStatus::InvalidInput, "Spline section chart exceeds its knot domain"};
      }
      const auto &knots = *axes[axis];
      first[axis] = size_t(std::upper_bound(knots.begin() + degrees[axis],
                                           knots.begin() + counts[axis] + 1,
                                           chart.min[axis]) - knots.begin() - 1 - degrees[axis]);
      last[axis] = size_t(std::lower_bound(knots.begin() + degrees[axis],
                                          knots.begin() + counts[axis] + 1,
                                          chart.max[axis]) - knots.begin() - 1);
      active_count[axis] = last[axis] - first[axis] + 1;
    }
    constexpr size_t max_poles = 131072;
    if (active_count[0] > max_poles / active_count[1] ||
        active_count[0] > options.max_coefficient_updates / active_count[1])
    {
      throw Failure{SplinePlaneStatus::Limit, "Spline plane section exceeds its control-net budget"};
    }
    auto update = [&]() {
      if (result.coefficient_updates == options.max_coefficient_updates) {
        throw Failure{SplinePlaneStatus::Limit, "Spline plane section exhausted coefficient work"};
      }
      ++result.coefficient_updates;
    };
    auto pole_index = [&](size_t u, size_t v) {
      return (first[1] + v) * s.u_count + first[0] + u;
    };
    std::vector<Expansion> heights;
    heights.reserve(active_count[0] * active_count[1]);
    size_t pivot = 0;
    size_t negative = 0, positive = 0;
    for (size_t v = 0; v < active_count[1]; ++v) {
      for (size_t u = 0; u < active_count[0]; ++u) {
        update();
        const size_t index = pole_index(u, v);
        Curve point;
        point.origin = s.poles[index];
        const auto height = line_plane_value(plane, point, 0);
        Expansion weighted;
        if (!height || !accumulate_scaled(weighted, *height, s.weights[index])) {
          throw Failure{SplinePlaneStatus::Unresolved, "Could not prove spline pole plane height"};
        }
        if (weighted.back() != 0) {
          if (negative + positive == 0) {
            pivot = heights.size();
          }
          negative += weighted.back() < 0;
          positive += weighted.back() > 0;
        }
        heights.push_back(std::move(weighted));
      }
    }
    if (negative + positive == 0 || negative == heights.size() || positive == heights.size()) {
      result.status = SplinePlaneStatus::Complete;
      result.state = negative + positive == 0 ? SplinePlaneSectionState::Coincident :
                                               SplinePlaneSectionState::Separated;
      return result;
    }

    const auto is_full_bezier_axis = [&](int axis) {
      return counts[axis] == size_t(degrees[axis] + 1) &&
             chart.min[axis] == axes[axis]->front() &&
             chart.min[axis] == (*axes[axis])[degrees[axis]] &&
             chart.max[axis] == (*axes[axis])[counts[axis]] &&
             chart.max[axis] == axes[axis]->back();
    };
    if ((negative == 0 || positive == 0) && is_full_bezier_axis(0) && is_full_bezier_axis(1)) {
      // Interior Bernstein basis functions are strictly positive. On an open
      // chart edge only its boundary row contributes, with the same property.
      // With at least one nonzero height on each row, zeros can only occur at
      // corner poles, where exactly one basis function remains.
      const size_t last_u = counts[0] - 1, last_v = counts[1] - 1;
      const auto nonzero = [&](size_t u, size_t v) {
        return heights[v * counts[0] + u].back() != 0;
      };
      const auto nonzero_edge = [&](int fixed_axis, size_t fixed_index) {
        for (size_t i = 0; i < counts[1 - fixed_axis]; ++i) {
          if (fixed_axis == 0 ? nonzero(fixed_index, i) : nonzero(i, fixed_index)) {
            return true;
          }
        }
        return false;
      };
      if (nonzero_edge(0, 0) && nonzero_edge(0, last_u) &&
          nonzero_edge(1, 0) && nonzero_edge(1, last_v))
      {
        for (const size_t v : {size_t(0), last_v}) {
          for (const size_t u : {size_t(0), last_u}) {
            if (!nonzero(u, v)) {
              result.point_contacts.push_back(
                  {u == 0 ? chart.min[0] : chart.max[0], v == 0 ? chart.min[1] : chart.max[1]});
            }
          }
        }
        result.status = SplinePlaneStatus::Complete;
        result.state = result.point_contacts.empty() ? SplinePlaneSectionState::Separated :
                                                       SplinePlaneSectionState::PointContacts;
        return result;
      }
    }

    if ((negative == 0 || positive == 0) &&
        !(is_full_bezier_axis(0) && is_full_bezier_axis(1)))
    {
      struct BasisSite {
        std::optional<double> point;
        size_t first_pole, last_pole;
      };
      const auto sites_for_axis = [&](int axis) {
        const auto &knots = *axes[axis];
        const size_t degree = degrees[axis], count = counts[axis];
        const auto point_site = [&](double t) -> BasisSite {
          const auto [first_knot, after_knot] = std::equal_range(knots.begin(), knots.end(), t);
          if (size_t(after_knot - first_knot) == degree + 1) {
            // A clamped active endpoint has one positive basis on its
            // interior side, even if exterior knots precede or follow it.
            const size_t pole = first_knot - knots.begin() - (t == (*domain)[axis].max);
            return {t, pole, pole};
          }
          // The continuous basis is positive strictly inside its knot support.
          return {t, size_t(after_knot - knots.begin() - degree - 1),
                  size_t(first_knot - knots.begin() - 1)};
        };
        std::vector<BasisSite> sites{point_site(chart.min[axis])};
        const auto stop = knots.begin() + count + 1;
        for (double lo = chart.min[axis]; lo < chart.max[axis];) {
          const auto next = std::upper_bound(knots.begin() + degree, stop, lo);
          const size_t span = next - knots.begin() - 1;
          sites.push_back({std::nullopt, span - degree, span});
          lo = std::min(*next, chart.max[axis]);
          sites.push_back(point_site(lo));
        }
        return sites;
      };
      const auto point_contacts = [&]() -> std::optional<std::vector<SurfaceUV>> {
        size_t work = std::min((options.max_coefficient_updates - result.coefficient_updates) / 4,
                               size_t(65536));
        if (active_count[0] + active_count[1] > work) {
          return {};
        }
        const auto u_sites = sites_for_axis(0), v_sites = sites_for_axis(1);
        std::vector<SurfaceUV> points;
        for (const auto &v : v_sites) {
          for (const auto &u : u_sites) {
            bool strict = false;
            for (size_t j = v.first_pole; j <= v.last_pole && !strict; ++j) {
              for (size_t i = u.first_pole; i <= u.last_pole; ++i) {
                if (!work) {
                  return {};
                }
                --work;
                update();
                if (heights[(j - first[1]) * active_count[0] + (i - first[0])].back() != 0) {
                  strict = true;
                  break;
                }
              }
            }
            if (!strict) {
              if (!u.point || !v.point) {
                // The zeros include a curve or a patch. Keep the standard
                // section discovery path for positive-dimensional contacts.
                return {};
              }
              points.push_back({*u.point, *v.point});
            }
          }
        }
        return points;
      };
      if (auto points = point_contacts()) {
        result.point_contacts = std::move(*points);
        result.status = SplinePlaneStatus::Complete;
        result.state = result.point_contacts.empty() ? SplinePlaneSectionState::Separated :
                                                       SplinePlaneSectionState::PointContacts;
        return result;
      }
    }

    const std::array pivot_uv{pivot % active_count[0], pivot / active_count[0]};
    const Expansion &pivot_height = heights[pivot];
    auto separable = [&](int fixed) {
      auto ordinate = [&](size_t along, size_t across) -> const Expansion & {
        return fixed == 0 ? heights[across * active_count[0] + along] :
                            heights[along * active_count[0] + across];
      };
      for (size_t across = 0; across < active_count[1-fixed]; ++across) {
        const auto &factor = ordinate(pivot_uv[fixed], across);
        if (factor.back() == 0 || (factor.back() > 0) != (pivot_height.back() > 0)) {
          return false;
        }
        if (across == pivot_uv[1-fixed]) {
          continue;
        }
        for (size_t along = 0; along < active_count[fixed]; ++along) {
          const auto &actual = ordinate(along, across);
          const auto &reference = ordinate(along, pivot_uv[1-fixed]);
          // Compare products instead of rounding the positive row ratio.
          Expansion difference;
          for (long double term : pivot_height) {
            update();
            if (!accumulate_scaled(difference, actual, term)) return false;
          }
          for (long double term : factor) {
            update();
            if (!accumulate_scaled(difference, reference, -term)) return false;
          }
          if (difference.back() != 0) return false;
        }
      }
      return true;
    };

    const int fixed = separable(0) ? 0 : separable(1) ? 1 : -1;
    if (fixed < 0) {
      const auto exact_knot_sections =
          [&](int axis) -> std::optional<std::vector<SplinePlaneIsoline>> {
        struct KnotContact {
          double station;
          int before;
        };
        std::vector<KnotContact> contacts;
        int side = 0;
        const auto &knots = *axes[axis];
        const int transverse = 1 - axis;
        for (size_t row = 0; row < active_count[axis]; ++row) {
          const auto sign_at = [&](size_t across) {
            update();
            const size_t index = axis == 0 ? across * active_count[0] + row :
                                             row * active_count[0] + across;
            const auto height = heights[index].back();
            return int(height > 0) - int(height < 0);
          };
          int sign = 0;
          bool strict = true;
          double covered = chart.min[transverse];
          for (size_t across = 0; across < active_count[transverse]; ++across) {
            const int value = sign_at(across);
            if (!value) {
              strict = false;
              continue;
            }
            if (sign && sign != value) {
              return {};
            }
            sign = value;
            const size_t pole = first[transverse] + across;
            const auto &knots = *axes[transverse];
            // The B-spline basis is positive in the open support of each
            // nonzero coefficient. Overlap these supports to prove the
            // row has its strict sign throughout the requested chart.
            if (knots[pole] < covered) {
              covered = std::max(covered, knots[pole + degrees[transverse] + 1]);
            }
          }
          if (!sign) {
            const size_t pole = first[axis] + row, degree = degrees[axis];
            const double station = knots[pole + 1];
            if (station != knots[pole + degree] ||
                (knots[pole] == station && station != (*domain)[axis].min) ||
                (knots[pole + degree + 1] == station && station != (*domain)[axis].max) ||
                (!contacts.empty() && (!side || contacts.back().station >= station)))
            {
              return {};
            }
            // At this repeated knot only the zero row contributes. Between
            // two such rows all remaining controls must have the same sign.
            contacts.push_back({station, side});
            side = 0;
          }
          else {
            if ((!strict && covered <= chart.max[transverse]) || (side && side != sign)) {
              return {};
            }
            side = sign;
          }
        }
        if (contacts.empty()) {
          return {};
        }

        std::vector<SplinePlaneIsoline> sections;
        for (size_t i = 0; i < contacts.size(); ++i) {
          update();
          const auto [station, before] = contacts[i];
          if (chart.min[axis] <= station && station <= chart.max[axis]) {
            const int after = i + 1 < contacts.size() ? contacts[i + 1].before : side;
            sections.push_back({axis,
                                {station, station, station, before != 0 && before == after},
                                {chart.min[transverse], chart.max[transverse]}});
          }
        }
        return sections;
      };
      if (negative + positive < heights.size()) {
        for (int axis = 0; axis < 2; ++axis) {
          if (auto sections = exact_knot_sections(axis)) {
            result.isolines = std::move(*sections);
            result.status = SplinePlaneStatus::Complete;
            result.state = result.isolines.empty() ? SplinePlaneSectionState::Separated :
                                                     SplinePlaneSectionState::Isolines;
            return result;
          }
        }
      }
      throw Failure{SplinePlaneStatus::Unresolved,
                    "Spline plane section lacks a proved positive transverse factor"};
    }
    if (counts[fixed] > max_poles ||
        result.coefficient_updates == options.max_coefficient_updates)
    {
      throw Failure{SplinePlaneStatus::Limit, "Spline plane section exhausted reference curve work"};
    }
    auto data = std::make_shared<RationalBSplineCurve>();
    data->degree = degrees[fixed];
    data->knots = *axes[fixed];
    data->poles.reserve(counts[fixed]);
    data->weights.reserve(counts[fixed]);
    const size_t across = first[1-fixed] + pivot_uv[1-fixed];
    for (size_t i = 0; i < counts[fixed]; ++i) {
      const size_t index = fixed == 0 ? across * s.u_count + i : i * s.u_count + across;
      data->poles.push_back(s.poles[index]);
      data->weights.push_back(s.weights[index]);
    }
    Curve reference;
    reference.kind = CurveKind::BSpline;
    reference.spline = std::move(data);
    options.max_coefficient_updates -= result.coefficient_updates;
    const Edge interval{0,0,{},chart.min[fixed],chart.max[fixed]};
    const auto roots = intersect_spline_plane(reference, interval, plane, options);
    result.visited = roots.visited;
    result.coefficient_updates += roots.coefficient_updates;
    if (roots.status != SplinePlaneStatus::Complete) {
      result.status = roots.status;
      result.message = roots.message;
      return result;
    }
    for (const auto &root : roots.roots) {
      result.isolines.push_back({fixed, root, {chart.min[1-fixed], chart.max[1-fixed]}});
    }
    result.status = SplinePlaneStatus::Complete;
    result.state = roots.intersection.state == EdgePlaneState::Coincident ?
                       SplinePlaneSectionState::Coincident :
                       result.isolines.empty() ? SplinePlaneSectionState::Separated :
                                                SplinePlaneSectionState::Isolines;
    return result;
  }
  catch (const Failure &failure) {
    result.status = failure.status;
    result.message = failure.message;
  }
  catch (const std::exception &exception) {
    result.status = SplinePlaneStatus::Unresolved;
    result.message = exception.what();
  }
  result.isolines.clear();
  return result;
}
namespace {
constexpr size_t max_common_chart_controls = 131072;
constexpr int max_common_chart_degree = 32;

bool uniform_weights(const RationalBSplineSurface &surface)
{
  return std::all_of(surface.weights.begin(), surface.weights.end(), [&](double weight) {
    return weight == surface.weights.front();
  });
}

std::optional<double> exact_control_coordinate(detail::exact::Expansion numerator,
                                               const detail::exact::Expansion &denominator)
{
  using namespace detail::exact;
  const auto value = rounded_ratio(numerator, denominator);
  if (!value || !accumulate_scaled(numerator, denominator, -*value) || numerator.back() != 0) {
    return {};
  }
  return value;
}

struct SplineChartTransform {
  /** For each common axis, the corresponding axis and affine map in the second chart. */
  std::array<int, 2> axes{0, 1};
  std::array<double, 2> offsets{0, 0}, scales{1, 1};

  bool is_identity() const
  {
    return axes == std::array{0, 1} && offsets == std::array{0., 0.} &&
           scales == std::array{1., 1.};
  }
};

std::optional<SplineChartTransform> spline_chart_transform(
    const std::array<SplineDomain, 2> &common,
    const std::array<SplineDomain, 2> &original,
    int swap_axes,
    int reversed_axes)
{
  using namespace detail::exact;
  SplineChartTransform transform;
  for (int axis = 0; axis < 2; ++axis) {
    transform.axes[axis] = axis ^ swap_axes;
    const SplineDomain &from = common[axis], &to = original[transform.axes[axis]];
    const bool reverse = reversed_axes & (1 << axis);
    const double start = reverse ? to.max : to.min, end = reverse ? to.min : to.max;
    if (from.min == start && from.max == end) {
      continue;
    }
    const auto width = product_sum({{from.max}, {-from.min}});
    auto delta = product_sum({{end}, {-start}});
    const auto scale = width && delta ? exact_control_coordinate(std::move(*delta), *width) :
                                        std::nullopt;
    if (!scale || *scale == 0) {
      return {};
    }
    auto sum = product_sum({{start}, {-*scale, from.min}});
    const auto offset = sum ? exact_control_coordinate(std::move(*sum), {1}) : std::nullopt;
    if (!offset) {
      return {};
    }
    transform.scales[axis] = *scale;
    transform.offsets[axis] = *offset;
  }
  return transform;
}

/** Reindex the second surface on the first chart without modifying its geometry.
 * A reversal reverses both its knot vector and the associated control rows. */
RationalBSplineSurface spline_in_common_chart(const RationalBSplineSurface &source,
                                              const SplineChartTransform &transform,
                                              size_t &remaining_work)
{
  using namespace detail::exact;
  const size_t work = source.poles.size() + 24 * (source.u_knots.size() + source.v_knots.size());
  if (work >= remaining_work) {
    throw Failure{SplinePlaneStatus::Limit, "Spline pair exhausted its chart alignment work"};
  }
  remaining_work -= work;
  RationalBSplineSurface result;
  const std::array degrees{source.u_degree, source.v_degree};
  const std::array counts{source.u_count, source.v_count};
  const std::array knots{&source.u_knots, &source.v_knots};
  for (int axis = 0; axis < 2; ++axis) {
    const int original = transform.axes[axis];
    (axis == 0 ? result.u_degree : result.v_degree) = degrees[original];
    (axis == 0 ? result.u_count : result.v_count) = counts[original];
    auto &out = axis == 0 ? result.u_knots : result.v_knots;
    out.reserve(knots[original]->size());
    for (double knot : *knots[original]) {
      auto numerator = product_sum({{knot}, {-transform.offsets[axis]}});
      const auto value = numerator ? exact_control_coordinate(std::move(*numerator),
                                                               {transform.scales[axis]}) :
                                     std::nullopt;
      if (!value) {
        throw Failure{SplinePlaneStatus::Unresolved,
                      "Spline pair needs exactly representable chart knots"};
      }
      out.push_back(*value);
    }
    if (transform.scales[axis] < 0) {
      std::reverse(out.begin(), out.end());
    }
  }
  result.poles.reserve(source.poles.size());
  result.weights.reserve(source.weights.size());
  for (size_t v = 0; v < result.v_count; ++v) {
    for (size_t u = 0; u < result.u_count; ++u) {
      std::array<size_t, 2> index;
      index[transform.axes[0]] = transform.scales[0] < 0 ? result.u_count - 1 - u : u;
      index[transform.axes[1]] = transform.scales[1] < 0 ? result.v_count - 1 - v : v;
      const size_t previous = index[1] * source.u_count + index[0];
      result.poles.push_back(source.poles[previous]);
      result.weights.push_back(source.weights[previous]);
    }
  }
  return result;
}

Curve remap_section_line(const Curve &line, const SplineChartTransform &transform)
{
  using namespace detail::exact;
  Curve mapped;
  for (int axis = 0; axis < 2; ++axis) {
    const int original = transform.axes[axis];
    const double scale = transform.scales[axis];
    auto origin_sum = product_sum({{transform.offsets[axis]}, {scale, line.origin[axis]}});
    auto direction_product = product_sum({{scale, line.u[axis]}});
    const auto origin = origin_sum ? exact_control_coordinate(std::move(*origin_sum), {1}) :
                                     std::nullopt;
    const auto direction = direction_product ?
                               exact_control_coordinate(std::move(*direction_product), {1}) :
                               std::nullopt;
    if (!origin || !direction) {
      throw Failure{SplinePlaneStatus::Unresolved,
                    "Spline section needs an exactly representable map to the second chart"};
    }
    mapped.origin[original] = *origin;
    mapped.u[original] = *direction;
  }
  return mapped;
}

/** Insert one interior knot in homogeneous coordinates. Store the new poles
 * and weights only when they represent the original geometry exactly. */
void insert_common_chart_knot(RationalBSplineSurface &spline,
                              int axis,
                              double knot,
                              size_t &remaining_work)
{
  using namespace detail::exact;
  auto &knots = axis == 0 ? spline.u_knots : spline.v_knots;
  auto &count = axis == 0 ? spline.u_count : spline.v_count;
  const size_t degree = axis == 0 ? spline.u_degree : spline.v_degree;
  const size_t rows = axis == 0 ? spline.v_count : spline.u_count;
  if (!(knot > knots[degree] && knot < knots[count])) {
    throw Failure{SplinePlaneStatus::Unresolved, "Spline pair needs matching basis endpoints"};
  }
  const auto range = std::equal_range(knots.begin(), knots.end(), knot);
  const size_t multiplicity = size_t(range.second - range.first);
  const size_t span = size_t(range.second - knots.begin() - 1);
  const size_t blends = degree - multiplicity;
  const size_t new_size = spline.poles.size() + rows;
  // Account for copying the net and evaluating the blended poles.
  const size_t work = 2 * new_size + knots.size() + 48 * blends * rows;
  if (new_size > max_common_chart_controls || work >= remaining_work) {
    throw Failure{SplinePlaneStatus::Limit, "Spline pair exhausted its knot alignment work"};
  }
  remaining_work -= work;
  std::vector<Vec3> poles(new_size);
  std::vector<double> weights(new_size);
  const auto index = [axis, rows](size_t i, size_t row, size_t width) {
    return axis == 0 ? row * width + i : i * rows + row;
  };
  const auto copy_control = [&](size_t source, size_t target) {
    poles[target] = spline.poles[source];
    weights[target] = spline.weights[source];
  };
  for (size_t row = 0; row < rows; ++row) {
    for (size_t i = 0; i <= span - degree; ++i) {
      copy_control(index(i, row, count), index(i, row, count + 1));
    }
    for (size_t i = span - multiplicity; i < count; ++i) {
      copy_control(index(i, row, count), index(i + 1, row, count + 1));
    }
  }
  for (size_t i = span - degree + 1; i <= span - multiplicity; ++i) {
    const double low = knots[i], high = knots[i + degree];
    const auto denominator = product_sum({{high}, {-low}});
    if (!denominator || denominator->back() <= 0) {
      throw Failure{SplinePlaneStatus::Unresolved, "Could not prove spline knot insertion span"};
    }
    for (size_t row = 0; row < rows; ++row) {
      const size_t a = index(i - 1, row, count), b = index(i, row, count);
      const size_t target = index(i, row, count + 1);
      const double wa = spline.weights[a], wb = spline.weights[b];
      // A common weight cancels before the coordinate calculation.
      const bool common_weight = wa == wb;
      const double left = common_weight ? 1 : wa, right = common_weight ? 1 : wb;
      const auto total = common_weight ? denominator :
                         product_sum({{high, left}, {-knot, left}, {knot, right}, {-low, right}});
      const auto weight = common_weight ? std::optional(wa) :
                          total ? exact_control_coordinate(*total, *denominator) : std::nullopt;
      if (!weight || *weight <= 0) {
        throw Failure{SplinePlaneStatus::Unresolved,
                      "Spline pair needs exactly representable knot insertion weights"};
      }
      weights[target] = *weight;
      for (int coordinate = 0; coordinate < 3; ++coordinate) {
        const double x = spline.poles[a][coordinate], y = spline.poles[b][coordinate];
        auto numerator = product_sum(
            {{high, left, x}, {-knot, left, x}, {knot, right, y}, {-low, right, y}});
        const auto value = numerator ? exact_control_coordinate(std::move(*numerator), *total) :
                                       std::nullopt;
        if (!value) {
          throw Failure{SplinePlaneStatus::Unresolved,
                        "Spline pair needs exactly representable knot insertion controls"};
        }
        poles[target][coordinate] = *value;
      }
    }
  }
  knots.insert(knots.begin() + span + 1, knot);
  ++count;
  spline.poles = std::move(poles);
  spline.weights = std::move(weights);
}

/** Elevate an axis of a clamped surface in homogeneous coordinates. Insert
 * knots to expose its Bezier spans and retain their boundaries at full
 * interior multiplicity, which preserves any original creases. */
void elevate_common_chart_degree(RationalBSplineSurface &spline,
                                 int axis,
                                 int target,
                                 size_t &remaining_work)
{
  using namespace detail::exact;
  auto &degree = axis == 0 ? spline.u_degree : spline.v_degree;
  if (degree == target) {
    return;
  }
  auto &knots = axis == 0 ? spline.u_knots : spline.v_knots;
  auto &count = axis == 0 ? spline.u_count : spline.v_count;
  const size_t rows = axis == 0 ? spline.v_count : spline.u_count;
  if (knots.front() != knots[degree] || knots.back() != knots[count]) {
    throw Failure{SplinePlaneStatus::Unresolved,
                  "Spline degree alignment needs clamped basis endpoints"};
  }
  std::vector<double> breaks{knots.front()};
  for (size_t i = degree + 1; i < count;) {
    const double knot = knots[i];
    const size_t after = size_t(std::upper_bound(knots.begin() + i, knots.end(), knot) -
                                knots.begin());
    const size_t missing = size_t(degree) - (after - i);
    for (size_t j = 0; j < missing; ++j) {
      insert_common_chart_knot(spline, axis, knot, remaining_work);
    }
    breaks.push_back(knot);
    i = after + missing;
  }
  breaks.push_back(knots.back());
  const size_t spans = breaks.size() - 1;
  const size_t new_count = spans * target + 1;
  const bool uniform = uniform_weights(spline);
  const size_t work_per_pole = (uniform ? 3 : 8) * (degree + 3);
  if (new_count > max_common_chart_controls / rows ||
      new_count * rows >= remaining_work / work_per_pole)
  {
    throw Failure{SplinePlaneStatus::Limit, "Spline pair exhausted its degree alignment work"};
  }
  remaining_work -= new_count * rows * work_per_pole;
  std::vector<Vec3> poles(new_count * rows);
  std::vector<double> weights(poles.size(), spline.weights.front());
  std::vector<Expansion> weight_numerators(uniform ? 0 : poles.size());
  const auto index = [axis, rows](size_t i, size_t row, size_t width) {
    return axis == 0 ? row * width + i : i * rows + row;
  };
  for (int k = 0; k <= target; ++k) {
    const int first = std::max(0, k - (target - degree));
    const int last = std::min(k, degree);
    const Expansion denominator{binomial(target, k)};
    std::array<long double, max_common_chart_degree + 1> factors{};
    for (int j = first; j <= last; ++j) {
      factors[j] = binomial(degree, j) * binomial(target - degree, k - j);
    }
    for (size_t span = 0; span < spans; ++span) {
      for (size_t row = 0; row < rows; ++row) {
        const size_t output = index(span * target + k, row, new_count);
        Expansion weight = denominator;
        if (!uniform) {
          weight = {0};
          for (int j = first; j <= last; ++j) {
            const size_t source = index(span * degree + j, row, count);
            if (!accumulate_scaled(weight, Expansion{spline.weights[source]}, factors[j])) {
              throw Failure{SplinePlaneStatus::Unresolved, "Could not prove spline degree elevation"};
            }
          }
          weight_numerators[output] = weight;
        }
        for (int coordinate = 0; coordinate < 3; ++coordinate) {
          Expansion numerator{0};
          for (int j = first; j <= last; ++j) {
            const size_t source = index(span * degree + j, row, count);
            const double coordinate_value = spline.poles[source][coordinate];
            const auto original = uniform ? std::optional(Expansion{coordinate_value}) :
                                            product_sum({{coordinate_value, spline.weights[source]}});
            if (!original || !accumulate_scaled(numerator, *original, factors[j])) {
              throw Failure{SplinePlaneStatus::Unresolved, "Could not prove spline degree elevation"};
            }
          }
          const auto value = exact_control_coordinate(std::move(numerator), weight);
          if (!value) {
            throw Failure{SplinePlaneStatus::Unresolved,
                          "Spline pair needs exactly representable degree elevation controls"};
          }
          poles[output][coordinate] = *value;
        }
      }
    }
  }
  if (!uniform) {
    const auto store_weights = [&](uint64_t common_scale) {
      const bool scaled = common_scale != 1;
      for (size_t i = 0; i < new_count; ++i) {
        const auto divisor = uint64_t(binomial(target, i % target));
        const Expansion denominator{scaled ? 1.L : static_cast<long double>(divisor)};
        for (size_t row = 0; row < rows; ++row) {
          const size_t output = index(i, row, new_count);
          const auto &original = weight_numerators[output];
          Expansion numerator = scaled ? Expansion{0} : original;
          if (scaled && !accumulate_scaled(numerator, original, common_scale / divisor)) {
            return false;
          }
          const auto value = exact_control_coordinate(std::move(numerator), denominator);
          if (!value || *value <= 0) return false;
          weights[output] = *value;
        }
      }
      return true;
    };
    if (!store_weights(1)) {
      // One scale for the whole surface clears every binomial denominator.
      // With target <= 32 the LCM has at most 43 bits.
      if (!store_weights(binomial_common_scale(target))) {
        throw Failure{SplinePlaneStatus::Unresolved,
                      "Spline pair needs exactly representable degree elevation weights"};
      }
    }
  }
  knots.assign(target + 1, breaks.front());
  for (size_t i = 1; i < breaks.size(); ++i) {
    knots.insert(knots.end(), target + (i == spans), breaks[i]);
  }
  degree = target;
  count = new_count;
  spline.poles = std::move(poles);
  spline.weights = std::move(weights);
}

void align_common_chart_basis(RationalBSplineSurface &a,
                              RationalBSplineSurface &b,
                              size_t &remaining_work)
{
  for (int axis = 0; axis < 2; ++axis) {
    const int degree = axis == 0 ? std::max(a.u_degree, b.u_degree) :
                                   std::max(a.v_degree, b.v_degree);
    elevate_common_chart_degree(a, axis, degree, remaining_work);
    elevate_common_chart_degree(b, axis, degree, remaining_work);
    const auto &a_knots = axis == 0 ? a.u_knots : a.v_knots;
    const auto &b_knots = axis == 0 ? b.u_knots : b.v_knots;
    const size_t order = degree + 1;
    if (!std::equal(a_knots.begin(), a_knots.begin() + order, b_knots.begin()) ||
        !std::equal(a_knots.rbegin(), a_knots.rbegin() + order, b_knots.rbegin()))
    {
      throw Failure{SplinePlaneStatus::Unresolved, "Spline pair needs matching basis endpoints"};
    }
    // Match the greater multiplicity for each knot without changing its UV.
    std::vector<double> missing_a, missing_b;
    std::set_difference(b_knots.begin(), b_knots.end(), a_knots.begin(), a_knots.end(),
                        std::back_inserter(missing_a));
    std::set_difference(a_knots.begin(), a_knots.end(), b_knots.begin(), b_knots.end(),
                        std::back_inserter(missing_b));
    for (double knot : missing_a) {
      insert_common_chart_knot(a, axis, knot, remaining_work);
    }
    for (double knot : missing_b) {
      insert_common_chart_knot(b, axis, knot, remaining_work);
    }
  }
}

void verify_section_maps(SplinePlaneSectionCurve &built,
                         const Surface &support,
                         const Surface &other,
                         double tolerance,
                         size_t max_visits,
                         size_t &visits,
                         const SplineChartTransform *second_chart)
{
  const Edge edge{0, 0, {}, built.interval[0], built.interval[1]};
  auto verify = [&](const Curve &map, const Surface &surface, const char *message) {
    if (visits == max_visits) {
      throw Failure{SplinePlaneStatus::Limit, "Section curves exhausted their correspondence budget"};
    }
    const auto checked = check_parameter_curve(built.spatial, map, surface, edge, tolerance,
                                               nullptr, nullptr, max_visits - visits);
    visits += checked.visited;
    if (checked.status != ParameterCurveStatus::Verified) {
      throw Failure{checked.status == ParameterCurveStatus::Limit ? SplinePlaneStatus::Limit :
                                                                   SplinePlaneStatus::Unresolved,
                    message};
    }
  };
  verify(built.parameter_curves[0], support,
         "Spatial section could not be verified along the original spline support");
  if (other.kind == SurfaceKind::BSpline) {
    built.parameter_curves[1] = second_chart ? remap_section_line(built.parameter_curves[0],
                                                                 *second_chart) :
                                               built.parameter_curves[0];
    verify(built.parameter_curves[1], other,
           "Spatial section could not be verified on the second spline support");
  }
  else {
    const auto map = planar_parameter_curve(built.spatial, edge, other, tolerance);
    if (!map) {
      throw Failure{SplinePlaneStatus::Unresolved, "Spatial section could not be verified on the plane"};
    }
    built.parameter_curves[1] = *map;
  }
}

using DiagonalControlNet = std::array<detail::ExactHomogeneousPoint,
                                      detail::max_exact_spline_degree + 1>;

/** Restrict one knot rectangle to a straight UV segment in homogeneous coordinates.
 * For rational surfaces, return the common scale contributed by the two knot spans. */
DiagonalControlNet diagonal_span_controls(const RationalBSplineSurface &s,
                                           Vec3 start,
                                           Vec3 end,
                                           auto &&visit,
                                           detail::exact::Expansion *span_denominator = nullptr)
{
  using namespace detail::exact;
  const int p = s.u_degree, q = s.v_degree;
  const auto span = [&](const auto &knots, size_t count, int degree, int axis) {
    visit();
    const double low = std::min(start[axis], end[axis]);
    const double high = std::max(start[axis], end[axis]);
    const auto it = std::upper_bound(knots.begin() + degree, knots.begin() + count + 1, low);
    const size_t index = size_t(it - knots.begin() - 1);
    if (index >= count || !(knots[index] <= low && low < high && high <= knots[index + 1])) {
      throw Failure{SplinePlaneStatus::Unresolved, "Diagonal spline piece exceeds its knot span"};
    }
    return index;
  };
  const size_t u_span = span(s.u_knots, s.u_count, p, 0);
  const size_t v_span = span(s.v_knots, s.v_count, q, 1);
  DiagonalControlNet controls;
  Expansion du, dv;
  for (int i = 0; i <= p; ++i) {
    for (int j = 0; j <= q; ++j) {
      std::array<double, detail::max_exact_spline_degree> u, v;
      std::fill_n(u.begin(), p - i, start.x);
      std::fill_n(u.begin() + p - i, i, end.x);
      std::fill_n(v.begin(), q - j, start.y);
      std::fill_n(v.begin() + q - j, j, end.y);
      const auto value = detail::exact_homogeneous_blossom(
          s.v_knots, v_span, std::span(v).first(q), [&](size_t row) {
            return detail::exact_homogeneous_blossom(
                s.u_knots, u_span, std::span(u).first(p), [&](size_t column) {
                  const size_t index = row * s.u_count + column;
                  return detail::exact_spline_control(
                      s.poles[index], span_denominator ? s.weights[index] : 1, visit);
                }, visit, span_denominator ? &du : nullptr);
          }, visit, span_denominator ? &dv : nullptr);
      // Group blossom terms with the same number of end arguments. Their
      // homogeneous scale depends only on the knot spans, so the accumulated
      // weight also supplies the binomial normalization for each pole.
      for (int axis = 0; axis < 4; ++axis) {
        visit();
        if (!accumulate_scaled(controls[i + j][axis], value[axis],
                               binomial(p, i) * binomial(q, j)))
        {
          throw Failure{SplinePlaneStatus::Unresolved, "Diagonal spline controls exceed exact arithmetic"};
        }
      }
    }
  }
  if (span_denominator) {
    *span_denominator = {0};
    for (long double term : dv) {
      visit();
      if (!accumulate_scaled(*span_denominator, du, term)) {
        throw Failure{SplinePlaneStatus::Unresolved,
                      "Diagonal spline knot normalization exceeds exact arithmetic"};
      }
    }
  }
  return controls;
}

/** Partition the diagonal at every original knot it crosses. Each piece
 * can then be extracted exactly using the controls of a single rectangle. */
std::vector<double> diagonal_span_stops(const RationalBSplineSurface &s,
                                        const Curve &map,
                                        auto &&visit)
{
  using namespace detail::exact;
  std::vector<double> stops{0, 1};
  const Vec3 end = evaluate(map, 1);
  for (int axis = 0; axis < 2; ++axis) {
    const auto &knots = axis == 0 ? s.u_knots : s.v_knots;
    const size_t degree = axis == 0 ? s.u_degree : s.v_degree;
    const size_t count = axis == 0 ? s.u_count : s.v_count;
    const auto first = knots.begin() + degree, last = knots.begin() + count;
    const double origin = map.origin[axis], slope = map.u[axis], stop = end[axis];
    const auto [low, high] = std::minmax(origin, stop);
    auto knot = std::upper_bound(first, last, low);
    const auto finish = std::lower_bound(knot, last, high);
    while (knot != finish) {
      visit();
      const auto numerator = product_sum({{*knot}, {-origin}});
      const auto t = numerator ? rounded_ratio(*numerator, {slope}) : std::nullopt;
      if (!t || *t <= 0 || *t >= 1 ||
          product_sum_sign({{origin}, {slope, *t}, {-*knot}}) != 0)
      {
        throw Failure{SplinePlaneStatus::Unresolved,
                      "Diagonal spline cut needs an exact parameter at each crossed knot"};
      }
      stops.push_back(*t);
      if (stops.size() > max_common_chart_controls) {
        throw Failure{SplinePlaneStatus::Limit, "Diagonal spline cut exceeds its span budget"};
      }
      knot = std::upper_bound(knot, finish, *knot);
    }
  }
  std::sort(stops.begin(), stops.end());
  stops.erase(std::unique(stops.begin(), stops.end()), stops.end());
  return stops;
}

Curve build_diagonal_curve(const RationalBSplineSurface &s, const Curve &map, auto &&visit)
{
  using namespace detail::exact;
  const bool weighted = !uniform_weights(s);
  const auto stops = diagonal_span_stops(s, map, visit);
  const int max_degree = s.u_degree + s.v_degree;
  if ((stops.size() - 1) * max_degree + 1 > max_common_chart_controls) {
    throw Failure{SplinePlaneStatus::Limit, "Diagonal spline cut exceeds its control point budget"};
  }
  auto uv_at = [&](double t) {
    const Vec3 point = evaluate(map, t);
    for (int axis = 0; axis < 2; ++axis) {
      visit();
      if (product_sum_sign({{map.origin[axis]}, {map.u[axis], t}, {-point[axis]}}) != 0) {
        throw Failure{SplinePlaneStatus::Unresolved,
                      "Diagonal spline cut needs an exact UV point at each crossed knot"};
      }
    }
    return point;
  };
  auto exact_poles = [&](const DiagonalControlNet &net,
                         int degree) -> std::optional<std::vector<Vec3>> {
    std::vector<Vec3> poles;
    poles.reserve(degree + 1);
    for (int i = 0; i <= degree; ++i) {
      Vec3 pole;
      for (int axis = 0; axis < 3; ++axis) {
        visit();
        auto residual = net[i][axis];
        const auto value = rounded_ratio(residual, net[i][3]);
        if (!value || !accumulate_scaled(residual, net[i][3], -*value) ||
            residual.back() != 0)
        {
          return {};
        }
        pole[axis] = *value;
      }
      poles.push_back(pole);
    }
    return poles;
  };
  const auto append_weights = [&](std::optional<std::vector<double>> &weights,
                                  const DiagonalControlNet &net,
                                  const Expansion &span_denominator,
                                  int degree,
                                  uint64_t scale) {
    if (!weights) {
      return;
    }
    const bool continued = !weights->empty();
    for (int k = 0; k <= degree; ++k) {
      const auto divisor = uint64_t(binomial(degree, k));
      const bool scaled = scale > 1;
      Expansion adjusted{0};
      visit();
      const bool normalized = scaled ? accumulate_scaled(adjusted, net[k][3], scale / divisor) :
                                       accumulate_scaled(adjusted, span_denominator, divisor);
      const auto weight = normalized ?
                              exact_control_coordinate(scaled ? std::move(adjusted) : net[k][3],
                                                       scaled ? span_denominator : adjusted) :
                              std::nullopt;
      if (!weight || *weight <= 0) {
        weights.reset();
        return;
      }
      if (continued && k == 0) {
        if (weights->back() != *weight) {
          throw Failure{SplinePlaneStatus::Unresolved, "Diagonal spline weights disagree at a knot"};
        }
      }
      else {
        weights->push_back(*weight);
      }
    }
  };
  auto unclamped_cubic = [&](const DiagonalControlNet &controls) {
    // Invert the cubic Bernstein extraction matrix for the uniform,
    // unclamped span [0,1]. Its Greville points are -1,0,1,2. The table
    // includes the factors that clear the Bernstein blossom weights 1,3,3,1.
    constexpr int inverse[4][4] = {{18, -7, 2, 0}, {0, 2, -1, 0},
                                   {0, -1, 2, 0}, {0, 2, -7, 18}};
    DiagonalControlNet uniform;
    for (int i = 0; i < 4; ++i) {
      if (!accumulate_scaled(uniform[i][3], controls[0][3], 3)) {
        throw Failure{SplinePlaneStatus::Unresolved, "Diagonal spline controls exceed exact arithmetic"};
      }
      for (int j = 0; j < 4; ++j) {
        if (inverse[i][j] == 0) {
          continue;
        }
        for (int axis = 0; axis < 3; ++axis) {
          visit();
          if (!accumulate_scaled(uniform[i][axis], controls[j][axis], inverse[i][j])) {
            throw Failure{SplinePlaneStatus::Unresolved,
                          "Diagonal spline controls exceed exact arithmetic"};
          }
        }
      }
    }
    return exact_poles(uniform, 3);
  };
  auto lower_degree = [&](DiagonalControlNet &net, int degree) {
    // The controls include their binomial factors. By Pascal's identity,
    // elevation into this basis adds consecutive lower-degree controls.
    // Undo those sums and require the remaining endpoint to agree exactly.
    for (int i = 1; i <= degree; ++i) {
      for (int axis = 0; axis < 4; ++axis) {
        visit();
        if (!accumulate_scaled(net[i][axis], net[i - 1][axis], -1)) {
          throw Failure{SplinePlaneStatus::Unresolved,
                        "Diagonal spline degree reduction exceeds exact arithmetic"};
        }
        if (i == degree && net[i][axis].back() != 0) {
          return false;
        }
      }
    }
    return true;
  };
  for (int degree = max_degree; degree >= 1; --degree) {
    RationalBSplineCurve data;
    data.degree = degree;
    const size_t count = (stops.size() - 1) * degree + 1;
    data.knots.assign(degree + 1, stops.front());
    for (size_t i = 1; i < stops.size(); ++i) {
      data.knots.insert(data.knots.end(), degree + (i == stops.size() - 1), stops[i]);
    }
    data.poles.reserve(count);
    std::optional<std::vector<double>> weights, scaled_weights;
    const uint64_t scale = weighted ? binomial_common_scale(degree) : 1;
    if (weighted) {
      weights.emplace().reserve(count);
      if (scale > 1) {
        scaled_weights.emplace().reserve(count);
      }
    }
    Vec3 start = uv_at(stops.front());
    for (size_t i = 1; i < stops.size(); ++i) {
      const Vec3 end = uv_at(stops[i]);
      Expansion span_denominator;
      auto controls = diagonal_span_controls(s, start, end, visit,
                                             weighted ? &span_denominator : nullptr);
      bool exact_degree = true;
      for (int high = max_degree; high > degree && exact_degree; --high) {
        exact_degree = lower_degree(controls, high);
      }
      if (!exact_degree) {
        // The requested reduction failed a polynomial identity. Any
        // further degree reduction would also require that identity.
        throw Failure{SplinePlaneStatus::Unresolved,
                      "Diagonal spline section needs exactly representable controls"};
      }
      auto poles = exact_poles(controls, degree);
      if (!poles && !weighted && degree == 3 && stops.size() == 2) {
        poles = unclamped_cubic(controls);
        data.knots = {-3, -2, -1, 0, 1, 2, 3, 4};
      }
      if (!poles) {
        break;
      }
      // The seam is a knot in one curve. Its shared control must agree
      // exactly; no extra topology vertex is inserted at the knot.
      if (i > 1 && data.poles.back() != poles->front()) {
        throw Failure{SplinePlaneStatus::Unresolved, "Diagonal spline pieces disagree at a knot"};
      }
      if (weighted) {
        // A single global scale can clear binomial denominators without
        // changing the curve or its two UV maps. Never rescale spans separately.
        append_weights(weights, controls, span_denominator, degree, 1);
        append_weights(scaled_weights, controls, span_denominator, degree, scale);
        if (!weights && !scaled_weights) {
          break;
        }
      }
      data.poles.insert(data.poles.end(), poles->begin() + (i > 1), poles->end());
      start = end;
    }
    if (data.poles.size() == count) {
      if (weighted) {
        data.weights = std::move(weights ? *weights : *scaled_weights);
      }
      else {
        data.weights.assign(count, 1);
      }
      const auto spatial = bspline_curve(data);
      if (!spatial) {
        throw Failure{SplinePlaneStatus::Unresolved, "Could not store the diagonal spline curve"};
      }
      return *spatial;
    }
  }
  throw Failure{SplinePlaneStatus::Unresolved,
                "Diagonal spline section needs exactly representable controls"};
}

bool can_build_diagonal(const RationalBSplineSurface &surface)
{
  return surface.u_degree + surface.v_degree <= detail::max_exact_spline_degree;
}

bool proportional_weights(const RationalBSplineSurface &a, const RationalBSplineSurface &b)
{
  if (a.weights.size() != b.weights.size()) return false;
  if (a.weights == b.weights) return true;
  for (size_t i = 1; i < a.weights.size(); ++i) {
    if (detail::exact::product_sum_sign(
            {{a.weights[i], b.weights.front()}, {-b.weights[i], a.weights.front()}}) != 0)
      return false;
  }
  return true;
}

struct SectionCurveLimits {
  double tolerance;
  size_t verification_visits, control_points;
};

SplinePlaneSectionCurves build_diagonal_sections(
    const Surface &first,
    const Surface &second,
    SplineSurfacePlaneSections discovery,
    std::span<const Curve> maps,
    size_t max_coefficient_updates,
    SectionCurveLimits limits,
    const RationalBSplineSurface *alternate = nullptr,
    const SplineChartTransform *chart = nullptr)
{
  SplinePlaneSectionCurves result;
  result.discovery = std::move(discovery);
  auto visit = [&]() {
    if (result.discovery.coefficient_updates == max_coefficient_updates) {
      throw Failure{SplinePlaneStatus::Limit, "Diagonal sections exhausted coefficient work"};
    }
    ++result.discovery.coefficient_updates;
  };
  try {
    const auto *support = first.spline.get();
    if (alternate && (!can_build_diagonal(*support) ||
                      (can_build_diagonal(*alternate) &&
                       support->poles.size() > alternate->poles.size())))
    {
      std::swap(support, alternate);
    }
    std::vector<SplinePlaneSectionCurve> pending;
    pending.reserve(maps.size());
    for (const Curve &map : maps) {
      SplinePlaneSectionCurve built;
      built.interval = {0, 1};
      built.parameter_curves[0] = map;
      try {
        built.spatial = build_diagonal_curve(*support, map, visit);
      }
      catch (const Failure &failure) {
        if (failure.status != SplinePlaneStatus::Unresolved || !alternate ||
            !can_build_diagonal(*alternate) ||
            (support->u_knots == alternate->u_knots && support->v_knots == alternate->v_knots &&
             (support->weights == alternate->weights ||
              (uniform_weights(*support) && uniform_weights(*alternate)))))
        {
          throw;
        }
        // Both faces prove the same spatial curve. The other knot layout
        // can sometimes express it with exact controls.
        built.spatial = build_diagonal_curve(*alternate, map, visit);
      }
      const size_t controls = built.spatial.spline->poles.size();
      if (controls > limits.control_points - result.control_points) {
        throw Failure{SplinePlaneStatus::Limit, "Diagonal sections exceed their control point budget"};
      }
      verify_section_maps(built, first, second, limits.tolerance, limits.verification_visits,
                          result.verification_visits, chart);
      result.control_points += controls;
      pending.push_back(std::move(built));
    }
    result.curves = std::move(pending);
    result.discovery.status = SplinePlaneStatus::Complete;
    result.discovery.state = SplinePlaneSectionState::Diagonal;
    result.discovery.message.clear();
  }
  catch (const Failure &failure) {
    result.discovery.status = failure.status;
    result.discovery.message = failure.message;
  }
  catch (const std::runtime_error &failure) {
    result.discovery.status = SplinePlaneStatus::Unresolved;
    result.discovery.message = failure.what();
  }
  return result;
}

/** Plane height is affine in each pole. Retaining the original weights gives
 * a height field with the same zero set as the spatial surface. */
RationalBSplineSurface plane_height_field(const RationalBSplineSurface &source, const Surface &plane)
{
  RationalBSplineSurface field = source;
  for (Vec3 &pole : field.poles) {
    Curve point;
    point.origin = pole;
    auto height = detail::exact::line_plane_value(plane, point, 0);
    const auto value = height ? exact_control_coordinate(std::move(*height), {1}) : std::nullopt;
    if (!value) {
      throw Failure{SplinePlaneStatus::Unresolved, "Spline plane needs exact height coefficients"};
    }
    pole = {0, 0, *value};
  }
  return field;
}

/** Prove that a clamped Bézier surface is pointwise identical to the bilinear
 * patch through its corners, in the original chart. For numerator N, positive
 * weight W, and corner patch B, compare the coefficients of N - W B exactly. */
std::optional<RationalBSplineSurface> exact_bilinear_representation(
    const RationalBSplineSurface &source, const auto &visit)
{
  using namespace detail::exact;
  const size_t columns = source.u_count, rows = source.v_count;
  if (columns != size_t(source.u_degree) + 1 || rows != size_t(source.v_degree) + 1 ||
      (columns == 2 && rows == 2))
  {
    return {};
  }
  for (const auto *knots : {&source.u_knots, &source.v_knots}) {
    const size_t order = knots->size() / 2;
    for (size_t i = 0; i < order; ++i) {
      visit();
      if ((*knots)[i] != knots->front() || (*knots)[order + i] != knots->back()) {
        return {};
      }
    }
  }
  const std::array corners{source.poles.front(), source.poles[columns - 1],
                           source.poles[(rows - 1) * columns], source.poles.back()};
  for (size_t v = 0; v <= rows; ++v) {
    for (size_t u = 0; u <= columns; ++u) {
      for (int axis = 0; axis < 3; ++axis) {
        Expansion difference{0};
        for (size_t j = 0; j < 2; ++j) {
          for (size_t i = 0; i < 2; ++i) {
            // Bernstein degree elevation contributes these factors once the
            // common positive denominator (columns * rows) is removed.
            const size_t factor = (i ? u : columns - u) * (j ? v : rows - v);
            if (factor == 0) {
              continue;
            }
            visit();
            const size_t pole = (v - j) * columns + u - i;
            const auto offset = product_sum(
                {{source.poles[pole][axis]}, {-corners[2 * j + i][axis]}});
            Expansion weighted{0};
            if (!offset || !accumulate_scaled(weighted, *offset, source.weights[pole]) ||
                !accumulate_scaled(difference, weighted, factor))
            {
              return {};
            }
          }
        }
        if (difference.back() != 0) {
          return {};
        }
      }
    }
  }
  const auto &u = source.u_knots;
  const auto &v = source.v_knots;
  return RationalBSplineSurface{1,
                               1,
                               {u.front(), u.front(), u.back(), u.back()},
                               {v.front(), v.front(), v.back(), v.back()},
                               2,
                               2,
                               {corners.begin(), corners.end()},
                               {1, 1, 1, 1}};
}

/** Follow an exact plane section through piecewise linear rulings. Parallel
 * translated rows with strictly ordered heights give one crossing per ruling.
 * Affine height along each row makes the original chart map piecewise linear,
 * even when its speed changes at a surface knot. The spatial curve remains
 * one projection of the entire profile, with no cut endpoint at that knot. */
std::optional<SplinePlaneSectionCurve> build_piecewise_ruled_plane_section(
    const RationalBSplineSurface &source,
    const RationalBSplineSurface &height_field,
    const SurfaceDomain &chart,
    int across)
{
  using namespace detail::exact;
  const int along = 1 - across;
  const std::array degrees{source.u_degree, source.v_degree};
  const std::array counts{source.u_count, source.v_count};
  const std::array knots{&source.u_knots, &source.v_knots};
  const size_t rows = counts[across], columns = counts[along];
  if (degrees[across] != 1 || rows < 3) return {};
  for (int axis = 0; axis < 2; ++axis) {
    const auto &k = *knots[axis];
    if (k.front() != chart.min[axis] || k.back() != chart.max[axis] ||
        k[degrees[axis]] != k.front() || k[counts[axis]] != k.back())
      return {};
  }
  const auto index = [&](size_t row, size_t column) {
    return across == 0 ? column * source.u_count + row : row * source.u_count + column;
  };
  const auto h = [&](size_t row, size_t column) { return height_field.poles[index(row, column)].z; };
  const auto p = [&](size_t row, size_t column) { return source.poles[index(row, column)]; };
  const double first = chart.min[along], last = chart.max[along];
  const auto run = product_sum({{last}, {-first}});
  const auto rise = product_sum({{h(0, columns - 1)}, {-h(0, 0)}});
  const auto transverse = product_sum({{h(rows - 1, 0)}, {-h(0, 0)}});
  if (!run || !rise || rise->back() == 0 || !transverse || transverse->back() == 0) return {};
  const auto sign = [](double value) { return (value > 0) - (value < 0); };
  const int direction = transverse->back() > 0 ? 1 : -1;
  for (size_t column : {size_t(0), columns - 1}) {
    if (sign(h(0, column)) != -direction || sign(h(rows - 1, column)) != direction) return {};
  }
  std::array<Expansion, 3> offset;
  for (int axis = 0; axis < 3; ++axis) {
    const auto delta = product_sum({{p(rows - 1, 0)[axis]}, {-p(0, 0)[axis]}});
    if (!delta) return {};
    offset[axis] = *delta;
  }
  const int degree = degrees[along];
  const auto &along_knots = *knots[along];
  const auto &across_knots = *knots[across];
  for (size_t column = 0; column < columns; ++column) {
    // The Greville abscissae are the coefficients of the identity function
    // in the original spline basis. Compare without rounding their averages.
    Expansion affine;
    for (int i = 1; i <= degree; ++i) {
      if (!accumulate_scaled(affine, *run, h(0, column)) ||
          !accumulate_scaled(affine, *run, -h(0, 0)) ||
          !accumulate_scaled(affine, *rise, -along_knots[column + i]) ||
          !accumulate_scaled(affine, *rise, first))
        return {};
    }
    if (affine.back() != 0) return {};
  }
  for (size_t row = 1; row < rows; ++row) {
    const double before = h(row - 1, 0), after = h(row, 0);
    if (!(across_knots[row] < across_knots[row + 1]) ||
        (direction > 0 ? after <= before : after >= before))
      return {};
    for (size_t column = 0; column < columns; ++column) {
      for (int axis = 0; axis < 3; ++axis) {
        Expansion displacement;
        if (!accumulate_scaled(displacement, *transverse, p(row, column)[axis]) ||
            !accumulate_scaled(displacement, *transverse, -p(0, column)[axis]) ||
            !accumulate_scaled(displacement, offset[axis], -h(row, 0)) ||
            !accumulate_scaled(displacement, offset[axis], h(0, 0)) || displacement.back() != 0)
          return {};
      }
    }
  }
  const auto end_crossing = [&](size_t column) -> std::optional<double> {
    for (size_t row = 1; row < rows; ++row) {
      const double high = h(row, column), low = h(row - 1, column);
      if (sign(high) == -direction) continue;
      if (high == 0) return across_knots[row + 1];
      auto numerator = product_sum({{across_knots[row], high}, {-across_knots[row + 1], low}});
      const auto denominator = product_sum({{high}, {-low}});
      return numerator && denominator ? exact_control_coordinate(std::move(*numerator), *denominator) :
                                       std::nullopt;
    }
    return {};
  };
  const auto first_across = end_crossing(0), last_across = end_crossing(columns - 1);
  if (!first_across || !last_across) return {};
  std::vector<std::pair<double, double>> stops{{first, *first_across}, {last, *last_across}};
  double max_rounding = 0;
  for (size_t row = 1; row + 1 < rows; ++row) {
    const double a = h(row, 0), b = h(row, columns - 1);
    if (sign(a) * sign(b) != -1) continue;
    auto numerator = product_sum({{first, b}, {-last, a}});
    const auto crossing = numerator ? rounded_ratio(*numerator, *rise) : std::nullopt;
    if (!crossing || !(first < *crossing && *crossing < last)) return {};
    if (!accumulate_scaled(*numerator, *rise, -*crossing)) return {};
    if (numerator->back() != 0) {
      const bool root_above = (numerator->back() > 0) == (rise->back() > 0);
      const double neighbor = std::nextafter(*crossing, root_above ? INFINITY : -INFINITY);
      max_rounding = std::max(max_rounding, std::abs(neighbor - *crossing));
    }
    stops.emplace_back(*crossing, across_knots[row + 1]);
  }
  if (stops.size() == 2) return {};
  std::sort(stops.begin(), stops.end());
  for (size_t i = 1; i < stops.size(); ++i) {
    if (!(stops[i - 1].first < stops[i].first)) return {};
  }
  double uv_error = 0;
  if (max_rounding) {
    const auto upper_abs_ratio = [](const Expansion &a, const Expansion &b) {
      const auto ratio = rounded_ratio(a, b);
      return ratio ? std::nextafter(std::abs(*ratio), INFINITY) : double(INFINITY);
    };
    const auto slope_bound = [&](double a, double b, double c, double d) {
      const auto increase = product_sum({{b}, {-a}}), width = product_sum({{d}, {-c}});
      return increase && width ? upper_abs_ratio(*increase, *width) : double(INFINITY);
    };
    const double height_slope = upper_abs_ratio(*rise, *run);
    double max_slope = 0;
    for (size_t row = 1; row < rows; ++row) {
      const double inverse_slope = slope_bound(
          across_knots[row], across_knots[row + 1], h(row - 1, 0), h(row, 0));
      max_slope = std::max(max_slope, std::nextafter(height_slope * inverse_slope, INFINITY));
    }
    for (size_t i = 1; i < stops.size(); ++i) {
      const auto [a, u] = stops[i - 1];
      const auto [b, v] = stops[i];
      max_slope = std::max(max_slope, slope_bound(u, v, a, b));
    }
    // The difference is linear between consecutive breakpoints of either
    // map. At each breakpoint the other map moves at most max_slope times
    // the adjacent-double bracket width from their common across value.
    uv_error = std::nextafter(max_slope * max_rounding, INFINITY);
    if (!std::isfinite(uv_error)) return {};
  }
  RationalBSplineCurve map;
  map.degree = 1;
  map.knots.push_back(first);
  for (const auto &[t, v] : stops) {
    Vec3 uv;
    uv[along] = t;
    uv[across] = v;
    map.knots.push_back(t);
    map.poles.push_back(uv);
  }
  map.knots.push_back(last);
  map.weights.assign(map.poles.size(), 1);

  RationalBSplineCurve spatial{degree, along_knots, {}, std::vector<double>(columns, 1)};
  for (size_t column = 0; column < columns; ++column) {
    Vec3 point;
    for (int axis = 0; axis < 3; ++axis) {
      Expansion numerator;
      if (!accumulate_scaled(numerator, *transverse, p(0, column)[axis]) ||
          !accumulate_scaled(numerator, offset[axis], -h(0, column)))
        return {};
      const auto coordinate = exact_control_coordinate(std::move(numerator), *transverse);
      if (!coordinate) return {};
      point[axis] = *coordinate;
    }
    spatial.poles.push_back(point);
  }
  const auto curve = bspline_curve(std::move(spatial)), uv = bspline_curve(std::move(map));
  if (!curve || !uv) return {};
  SplinePlaneSectionCurve result;
  result.interval = {first, last};
  result.spatial = *curve;
  result.parameter_curves[0] = *uv;
  result.spline_uv_error = uv_error;
  return result;
}

std::array<detail::exact::Expansion, 3> quadratic_power(const std::array<double, 3> &poles)
{
  using namespace detail::exact;
  auto linear = product_sum({{2, poles[1]}, {-2, poles[0]}});
  auto quadratic = product_sum({{poles[0]}, {-2, poles[1]}, {poles[2]}});
  if (!linear || !quadratic) {
    throw Failure{SplinePlaneStatus::Unresolved, "Quadratic section exceeded exact arithmetic"};
  }
  return {Expansion{poles[0]}, std::move(*linear), std::move(*quadratic)};
}

/** Compose the surface with the quadratic graph, in exact power coefficients.
 * Reducing the actual degree before conversion avoids artificial Bernstein
 * fractions from elevating a lower-degree spatial curve. */
std::optional<Curve> compose_quadratic_section(const RationalBSplineSurface &source,
                                              int independent,
                                              const std::array<double, 3> &fraction)
{
  using namespace detail::exact;
  constexpr int max_degree = 4;
  const auto ratio = quadratic_power(fraction);
  std::array<std::array<Expansion, max_degree + 1>, 3> powers;
  int degree = 0;
  for (int axis = 0; axis < 3; ++axis) {
    auto row = [&](int side) {
      std::array<double, 3> poles;
      for (int i = 0; i < 3; ++i) {
        poles[i] = source.poles[independent == 0 ? 3 * side + i : 2 * i + side][axis];
      }
      return quadratic_power(poles);
    };
    const auto bottom = row(0);
    auto delta = row(1);
    auto &power = powers[axis];
    std::fill(power.begin(), power.end(), Expansion{0});
    for (int i = 0; i <= 2; ++i) {
      if (!accumulate_scaled(delta[i], bottom[i], -1) ||
          !accumulate_scaled(power[i], bottom[i], 1))
      {
        return {};
      }
      for (int j = 0; j <= 2; ++j) {
        for (long double factor : ratio[j]) {
          if (!accumulate_scaled(power[i + j], delta[i], factor)) {
            return {};
          }
        }
      }
    }
    for (int i = max_degree; i > degree; --i) {
      if (power[i].back() != 0) {
        degree = i;
        break;
      }
    }
  }
  if (degree == 0) {
    return {};
  }
  RationalBSplineCurve spatial;
  spatial.degree = degree;
  spatial.knots.assign(degree + 1, 0);
  spatial.knots.insert(spatial.knots.end(), degree + 1, 1);
  spatial.weights.assign(degree + 1, 1);
  for (int i = 0; i <= degree; ++i) {
    Vec3 p;
    for (int axis = 0; axis < 3; ++axis) {
      Expansion sum{0};
      for (int j = 0; j <= i; ++j) {
        // 24 clears all Bernstein conversion denominators through degree four.
        if (!accumulate_scaled(sum, powers[axis][j], 24 * binomial(i, j) / binomial(degree, j))) {
          return {};
        }
      }
      const auto value = exact_control_coordinate(std::move(sum), {24});
      if (!value) {
        return {};
      }
      p[axis] = *value;
    }
    spatial.poles.push_back(p);
  }
  return bspline_curve(std::move(spatial));
}

std::optional<SplinePlaneSectionCurve> build_quadratic_plane_section(
    const RationalBSplineSurface &source,
    const RationalBSplineSurface &heights,
    const SurfaceDomain &chart,
    bool weighted)
{
  using namespace detail::exact;
  const std::array degrees{source.u_degree, source.v_degree};
  const std::array counts{source.u_count, source.v_count};
  const std::array knots{&source.u_knots, &source.v_knots};
  const int independent = source.u_degree == 2 ? 0 : 1;
  const int dependent = 1 - independent;
  if (degrees[independent] != 2 || degrees[dependent] != 1) {
    return {};
  }
  for (int axis = 0; axis < 2; ++axis) {
    if (counts[axis] != size_t(degrees[axis] + 1) ||
        knots[axis]->front() != (*knots[axis])[degrees[axis]] ||
        knots[axis]->back() != (*knots[axis])[counts[axis]] ||
        knots[axis]->front() != chart.min[axis] || knots[axis]->back() != chart.max[axis])
    {
      return {};
    }
  }
  const auto index = [&](int along, int across) {
    return independent == 0 ? 3 * across + along : 2 * along + across;
  };
  const auto height = [&](int along, int across) {
    return heights.poles[index(along, across)].z;
  };
  const auto width = product_sum({{height(0, 1)}, {-height(0, 0)}});
  if (!width || width->back() == 0) {
    return {};
  }
  std::array<double, 3> fractions;
  for (int i = 0; i < 3; ++i) {
    if (product_sum_sign({{height(i, 1)}, {-height(i, 0)}, {-height(0, 1)}, {height(0, 0)}}) != 0) {
      return {};
    }
    const auto fraction = exact_control_coordinate({-height(i, 0)}, *width);
    // The entire zero graph stays inside the transverse chart range.
    if (!fraction || !(*fraction > 0 && *fraction < 1)) {
      return {};
    }
    fractions[i] = *fraction;
  }
  if (!weighted &&
      product_sum_sign({{fractions[0]}, {-2, fractions[1]}, {fractions[2]}}) == 0)
  {
    return {};
  }

  RationalBSplineCurve uv{2, {0, 0, 0, 1, 1, 1}, {}, {1, 1, 1}};
  if (weighted) {
    // Two translated copies of the same rational curve make a ruled surface.
    // Moving each pole along the translation by its plane-root fraction
    // gives the section with the same denominator as the original curve.
    for (int i = 0; i < 3; ++i) {
      uv.weights[i] = source.weights[index(i, 0)];
      if (uv.weights[i] != source.weights[index(i, 1)]) return {};
      for (int axis = 0; axis < 3; ++axis) {
        if (product_sum_sign({{source.poles[index(i, 1)][axis]},
                              {-source.poles[index(i, 0)][axis]},
                              {-source.poles[index(0, 1)][axis]},
                              {source.poles[index(0, 0)][axis]}}) != 0)
        {
          return {};
        }
      }
    }
    // An affine denominator keeps the homogeneous independent coordinate
    // quadratic as well: its numerator is the denominator times the parameter.
    if (product_sum_sign({{uv.weights[0]}, {-2, uv.weights[1]}, {uv.weights[2]}}) != 0) {
      return {};
    }
  }
  std::vector<Vec3> spatial_poles;
  for (int i = 0; i < 3; ++i) {
    std::optional<double> u = i == 0 ? chart.min[independent] : chart.max[independent];
    if (i == 1) {
      auto numerator = product_sum({{chart.min[independent], uv.weights[2]},
                                    {chart.max[independent], uv.weights[0]}});
      const auto denominator = product_sum({{2, uv.weights[1]}});
      u = numerator && denominator ? exact_control_coordinate(std::move(*numerator), *denominator) :
                                     std::nullopt;
    }
    auto across = product_sum({{chart.min[dependent]}, {fractions[i], chart.max[dependent]},
                               {-fractions[i], chart.min[dependent]}});
    const auto v = across ? exact_control_coordinate(std::move(*across), {1}) : std::nullopt;
    if (!u || !v) {
      return {};
    }
    Vec3 p;
    p[independent] = *u;
    p[dependent] = *v;
    uv.poles.push_back(p);
    if (weighted) {
      const Vec3 a = source.poles[index(i, 0)], b = source.poles[index(i, 1)];
      for (int axis = 0; axis < 3; ++axis) {
        auto coordinate = product_sum({{a[axis]}, {fractions[i], b[axis]},
                                       {-fractions[i], a[axis]}});
        const auto value = coordinate ? exact_control_coordinate(std::move(*coordinate), {1}) :
                                        std::nullopt;
        if (!value) return {};
        p[axis] = *value;
      }
      spatial_poles.push_back(p);
    }
  }
  const auto spatial = weighted ?
                           bspline_curve({2, uv.knots, std::move(spatial_poles), uv.weights}) :
                           compose_quadratic_section(source, independent, fractions);
  const auto parameter = bspline_curve(std::move(uv));
  if (!parameter || !spatial) {
    return {};
  }
  SplinePlaneSectionCurve result;
  result.interval = {0, 1};
  result.spatial = *spatial;
  result.parameter_curves[0] = *parameter;
  return result;
}

/** A rounded pole may need two coordinates adjusted to land exactly on the
 * plane. Look for a nearby representable point and keep the displacement
 * inside the construction allowance. */
std::optional<Vec3> exact_section_pole(Vec3 pole,
                                       const Surface &plane,
                                       double allowance,
                                       const auto &visit)
{
  if (const auto point = detail::exact_plane_point(pole, plane, allowance, visit)) {
    return point;
  }
  for (int axis = 0; axis < 3; ++axis) {
    for (const double toward : {-INFINITY, INFINITY}) {
      Vec3 candidate = pole;
      for (int step = 0; step < 32; ++step) {
        candidate[axis] = std::nextafter(candidate[axis], toward);
        if (std::abs(candidate[axis] - pole[axis]) > allowance) {
          break;
        }
        const auto point = detail::exact_plane_point(candidate, plane, allowance, visit);
        if (point && length(*point - pole) <= allowance) {
          return point;
        }
      }
    }
  }
  return {};
}

SplinePlaneSectionCurves build_isoline_curves(
    const Surface &support,
    const Surface &other,
    SplineSurfacePlaneSections discovery,
    double correspondence_tolerance,
    size_t max_verification_visits,
    size_t max_control_points,
    const SplineChartTransform *second_chart = nullptr,
    bool rounded_plane_sections = false)
{
  SplinePlaneSectionCurves result;
  result.discovery = std::move(discovery);
  if (result.discovery.status != SplinePlaneStatus::Complete) {
    return result;
  }
  auto fail = [&](SplinePlaneStatus status, const char *message) {
    result.discovery.status = status;
    result.discovery.message = message;
    result.curves.clear();
  };
  std::vector<SplinePlaneSectionCurve> pending;
  for (const auto &section : result.discovery.isolines) {
    if (section.root.lower != section.root.upper &&
        !(rounded_plane_sections && !section.root.tangent && other.kind == SurfaceKind::Plane))
    {
      fail(SplinePlaneStatus::Unresolved, "Section curve needs an exact fixed-parameter root");
      return result;
    }
    const size_t count = section.fixed_axis == 0 ? support.spline->v_count : support.spline->u_count;
    if (count > max_control_points - result.control_points) {
      fail(SplinePlaneStatus::Limit, "Section curves exhausted their control point budget");
      return result;
    }
    result.control_points += count;
    auto data = spline_isocurve(*support.spline, section.fixed_axis, section.root.parameter);
    if (data && rounded_plane_sections && section.root.lower != section.root.upper) {
      const auto visit = [&]() {
        if (result.verification_visits == max_verification_visits) {
          throw Failure{SplinePlaneStatus::Limit, "Rounded section exhausted its control work"};
        }
        ++result.verification_visits;
      };
      try {
        for (Vec3 &pole : data->poles) {
          const auto point = exact_section_pole(pole, other, correspondence_tolerance / 16, visit);
          if (!point) {
            fail(SplinePlaneStatus::Unresolved,
                 "Rounded section control cannot be placed on the plane");
            return result;
          }
          pole = *point;
        }
      }
      catch (const Failure &failure) {
        fail(failure.status, failure.message);
        return result;
      }
    }
    const auto spatial = data ? bspline_curve(std::move(*data)) : std::nullopt;
    if (!spatial) {
      fail(SplinePlaneStatus::Unresolved, "Could not construct native section controls");
      return result;
    }
    SplinePlaneSectionCurve built;
    built.interval = section.varying_interval;
    built.tangent = section.root.tangent;
    built.spatial = *spatial;
    built.parameter_curves[0].origin[section.fixed_axis] = section.root.parameter;
    built.parameter_curves[0].u[1-section.fixed_axis] = 1;
    try {
      verify_section_maps(built, support, other, correspondence_tolerance,
                          max_verification_visits, result.verification_visits, second_chart);
    }
    catch (const Failure &failure) {
      fail(failure.status, failure.message);
      return result;
    }
    pending.push_back(std::move(built));
  }
  result.curves = std::move(pending);
  return result;
}
}  // namespace

SplinePlaneSectionCurves detail::build_spline_plane_isolines(const Surface &support,
                                                            const Surface &plane,
                                                            SplineSurfacePlaneSections roots,
                                                            double tolerance,
                                                            size_t max_verification_visits)
{
  return build_isoline_curves(support, plane, std::move(roots), tolerance,
                              max_verification_visits, 131072, nullptr, true);
}

bool detail::spline_plane_crosses_chart_segment(const RationalBSplineSurface &s,
                                                Vec3 start,
                                                Vec3 end,
                                                const Surface &plane,
                                                size_t &work) try
{
  using namespace exact;
  const int degree = s.u_degree + s.v_degree;
  if (plane.kind != SurfaceKind::Plane || degree > max_exact_spline_degree ||
      start.x == end.x || start.y == end.y || !uniform_weights(s))
    return false;
  const auto visit = [&]() {
    if (!work) throw Failure{SplinePlaneStatus::Limit, "Spline trim exhausted coefficient work"};
    --work;
  };
  std::array<Expansion, 3> normal;
  for (int i = 0; i < 3; ++i) {
    visit();
    const int j = (i + 1) % 3, k = (i + 2) % 3;
    const auto value = product_sum({{plane.u[j], plane.v[k]}, {-plane.u[k], plane.v[j]}});
    if (!value) return false;
    normal[i] = *value;
  }
  const auto controls = diagonal_span_controls(s, start, end, visit);
  int previous_sign = 0, variations = 0;
  for (int k = 0; k <= degree; ++k) {
    const auto &control = controls[k];
    Expansion signed_height;
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      auto relative = control[axis];
      if (!accumulate_scaled(relative, control[3], -plane.origin[axis])) return false;
      for (const long double normal_part : normal[axis]) {
        visit();
        if (!accumulate_scaled(signed_height, relative, normal_part)) return false;
      }
    }
    const int sign = signed_height.back() > 0 ? 1 : signed_height.back() < 0 ? -1 : 0;
    if (!sign) {
      if (k == 0 || k == degree) return false;
      continue;
    }
    if (previous_sign && previous_sign != sign) ++variations;
    previous_sign = sign;
  }
  // The Bernstein controls include positive binomial factors. One sign
  // variation with nonzero endpoint values proves a single simple root.
  return variations == 1;
}
catch (const Failure &) {
  return false;
}
catch (const std::runtime_error &) {
  return false;
}

SplinePlaneSectionCurves build_spline_plane_section_curves(
    const Surface &support,
    const SurfaceDomain &chart,
    const Surface &plane,
    SplinePlaneOptions options,
    double correspondence_tolerance,
    size_t max_verification_visits,
    size_t max_control_points)
{
  if (!std::isfinite(correspondence_tolerance) || correspondence_tolerance <= 0 ||
      !max_verification_visits || max_verification_visits > 1048576 ||
      !max_control_points || max_control_points > 131072)
  {
    SplinePlaneSectionCurves result;
    result.discovery.message = "Invalid spline section curve verification policy";
    return result;
  }
  auto discovery = intersect_spline_surface_plane(support, chart, plane, options);
  if (discovery.status == SplinePlaneStatus::Unresolved && support.spline &&
      can_build_diagonal(*support.spline) &&
      (support.spline->poles.size() == 6 || uniform_weights(*support.spline)))
  {
    try {
      const auto &source = *support.spline;
      constexpr size_t work_per_pole = 48;
      if (source.poles.size() > max_common_chart_controls ||
          source.poles.size() >=
              (options.max_coefficient_updates - discovery.coefficient_updates) / work_per_pole)
      {
        throw Failure{SplinePlaneStatus::Limit, "Spline plane exhausted its diagonal section work"};
      }
      discovery.coefficient_updates += work_per_pole * source.poles.size();
      const bool weighted = !uniform_weights(source);
      const auto field = plane_height_field(source, plane);
      const auto verified_section = [&](SplinePlaneSectionCurve section) {
        SplinePlaneSectionCurves result;
        result.control_points = section.spatial.spline->poles.size() +
                                section.parameter_curves[0].spline->poles.size();
        if (result.control_points > max_control_points) {
          throw Failure{SplinePlaneStatus::Limit, "Curved section exceeds its control budget"};
        }
        verify_section_maps(section, support, plane, correspondence_tolerance,
                            max_verification_visits, result.verification_visits, nullptr);
        result.discovery = std::move(discovery);
        result.discovery.status = SplinePlaneStatus::Complete;
        result.discovery.state = SplinePlaneSectionState::Curved;
        result.discovery.message.clear();
        result.curves.push_back(std::move(section));
        return result;
      };
      if (!weighted) {
        // An affine height gives a straight zero line in the original chart.
        if (const auto map = detail::exact_affine_spline_diagonal(field, chart)) {
          return build_diagonal_sections(
              support, plane, std::move(discovery), std::span(&*map, 1),
              options.max_coefficient_updates,
              {correspondence_tolerance, max_verification_visits, max_control_points});
        }
        const std::array degrees{source.u_degree, source.v_degree};
        const std::array counts{source.u_count, source.v_count};
        for (int axis = 0; axis < 2; ++axis) {
          if (degrees[axis] != 1 || counts[axis] < 3) continue;
          constexpr size_t ruled_work_per_pole = 64;
          if (source.poles.size() >=
              (options.max_coefficient_updates - discovery.coefficient_updates) /
                  ruled_work_per_pole)
          {
            throw Failure{SplinePlaneStatus::Limit, "Spline plane exhausted its ruled section work"};
          }
          discovery.coefficient_updates += ruled_work_per_pole * source.poles.size();
          if (auto section = build_piecewise_ruled_plane_section(source, field, chart, axis)) {
            return verified_section(std::move(*section));
          }
        }
      }
      constexpr size_t quadratic_work = 1024;
      if (source.poles.size() == 6) {
        if (quadratic_work >= options.max_coefficient_updates - discovery.coefficient_updates) {
          throw Failure{SplinePlaneStatus::Limit, "Spline plane exhausted quadratic section work"};
        }
        discovery.coefficient_updates += quadratic_work;
        if (auto section = build_quadratic_plane_section(source, field, chart, weighted)) {
          return verified_section(std::move(*section));
        }
      }
    }
    catch (const Failure &failure) {
      discovery.status = failure.status;
      discovery.message = failure.message;
    }
  }
  if (discovery.status == SplinePlaneStatus::Unresolved && support.spline) {
    try {
      const auto visit = [&]() {
        if (discovery.coefficient_updates == options.max_coefficient_updates) {
          throw Failure{SplinePlaneStatus::Limit, "Spline plane exhausted bilinear reduction work"};
        }
        ++discovery.coefficient_updates;
      };
      if (const auto reduced = exact_bilinear_representation(*support.spline, visit)) {
        for (int i = 0; i < 4; ++i) {
          visit();
        }
        const auto field = plane_height_field(*reduced, plane);
        if (const auto map = detail::exact_affine_spline_diagonal(field, chart)) {
          return build_diagonal_sections(
              support, plane, std::move(discovery), std::span(&*map, 1),
              options.max_coefficient_updates,
              {correspondence_tolerance, max_verification_visits, max_control_points}, &*reduced);
        }
      }
      const auto &source = *support.spline;
      if (can_build_diagonal(source) && !uniform_weights(source)) {
        // Only the signed height must be affine. The cut can still be
        // curved in space, so compose its line in UV with the original support.
        constexpr size_t work_per_pole = 48;
        if (source.poles.size() > max_common_chart_controls ||
            source.poles.size() >=
                (options.max_coefficient_updates - discovery.coefficient_updates) / work_per_pole)
        {
          throw Failure{SplinePlaneStatus::Limit, "Spline plane exhausted its affine height work"};
        }
        discovery.coefficient_updates += work_per_pole * source.poles.size();
        const auto field = plane_height_field(source, plane);
        const size_t budget = options.max_coefficient_updates - discovery.coefficient_updates;
        size_t available = budget;
        const auto map = detail::exact_affine_spline_diagonal(field, chart, &available);
        discovery.coefficient_updates += budget - available;
        if (available == 0) {
          throw Failure{SplinePlaneStatus::Limit, "Spline plane exhausted its affine height work"};
        }
        if (map) {
          return build_diagonal_sections(
              support, plane, std::move(discovery), std::span(&*map, 1),
              options.max_coefficient_updates,
              {correspondence_tolerance, max_verification_visits, max_control_points});
        }
      }
    }
    catch (const Failure &failure) {
      discovery.status = failure.status;
      discovery.message = failure.message;
    }
  }
  return build_isoline_curves(support, plane, std::move(discovery),
                              correspondence_tolerance, max_verification_visits, max_control_points);
}

namespace {

struct SplineProductSpan {
  double start, end;
  std::array<size_t, 2> pieces;
};

/** For positive weights, the height difference has the sign of Na*Wb - Nb*Wa.
 * Extract both homogeneous surfaces on the union of their knot rectangles
 * and construct that numerator as a polynomial spline. Every coefficient,
 * including the shared controls at rectangle boundaries, must be exact. */
std::optional<RationalBSplineSurface> rational_height_difference(
    const RationalBSplineSurface &a, const RationalBSplineSurface &b, int height, size_t &remaining)
try {
  using namespace detail::exact;
  using Point = detail::ExactHomogeneousPoint;
  constexpr int max_degree = detail::max_exact_spline_degree;
  if (std::max({a.u_degree, a.v_degree, b.u_degree, b.v_degree}) > max_degree) return {};

  const auto visit = [&](size_t count = 1) {
    if (count >= remaining) {
      throw Failure{SplinePlaneStatus::Limit, "Spline pair exhausted its rational height work"};
    }
    remaining -= count;
  };
  const auto spans = [&](const auto &ak, size_t ad, size_t ac,
                         const auto &bk, size_t bd, size_t bc) {
    visit(ac + bc);
    std::vector<double> breaks;
    std::set_union(ak.begin() + ad, ak.begin() + ac + 1,
                   bk.begin() + bd, bk.begin() + bc + 1, std::back_inserter(breaks));
    breaks.erase(std::unique(breaks.begin(), breaks.end()), breaks.end());
    std::vector<SplineProductSpan> result;
    const auto containing_span = [&](const auto &knots, size_t degree, size_t count, double t) {
      return size_t(std::upper_bound(knots.begin() + degree, knots.begin() + count, t) -
                    knots.begin() - 1);
    };
    for (size_t i = 1; i < breaks.size(); ++i) {
      const double start = breaks[i - 1];
      result.push_back({start, breaks[i], {containing_span(ak, ad, ac, start),
                                           containing_span(bk, bd, bc, start)}});
    }
    return result;
  };
  const auto u_spans = spans(a.u_knots, a.u_degree, a.u_count,
                             b.u_knots, b.u_degree, b.u_count);
  const auto v_spans = spans(a.v_knots, a.v_degree, a.v_count,
                             b.v_knots, b.v_degree, b.v_count);
  const int u_degree = a.u_degree + b.u_degree, v_degree = a.v_degree + b.v_degree;
  RationalBSplineSurface product;
  product.u_degree = u_degree;
  product.v_degree = v_degree;
  product.u_count = u_spans.size() * u_degree + 1;
  product.v_count = v_spans.size() * v_degree + 1;
  if (product.u_count > max_common_chart_controls / product.v_count) {
    throw Failure{SplinePlaneStatus::Limit, "Rational height field exceeds its control limit"};
  }
  const size_t count = product.u_count * product.v_count;
  visit(count);
  const auto knots = [](const auto &pieces, int degree) {
    std::vector<double> result(degree + 1, pieces.front().start);
    for (size_t i = 1; i < pieces.size(); ++i) {
      result.insert(result.end(), degree, pieces[i].start);
    }
    result.insert(result.end(), degree + 1, pieces.back().end);
    return result;
  };
  product.u_knots = knots(u_spans, u_degree);
  product.v_knots = knots(v_spans, v_degree);
  product.poles.resize(count);
  product.weights.assign(count, 1);
  std::vector<bool> stored(count);

  const auto add_product = [&](Expansion &sum, const Expansion &x, const Expansion &y, int sign) {
    for (long double component : y) {
      visit(x.size());
      if (!accumulate_scaled(sum, x, sign * component)) {
        throw Failure{SplinePlaneStatus::Unresolved, "Rational height product exceeded exact arithmetic"};
      }
    }
  };
  struct Patch {
    std::vector<Point> points;
    Expansion denominator{0};
  };
  const auto extract = [&](const RationalBSplineSurface &surface,
                           const SplineProductSpan &u_span,
                           const SplineProductSpan &v_span,
                           int source) {
    Patch patch;
    Expansion du, dv;
    const int p = surface.u_degree, q = surface.v_degree;
    for (int y = 0; y <= q; ++y) {
      for (int x = 0; x <= p; ++x) {
        std::array<double, max_degree> u, v;
        std::fill_n(u.begin(), p - x, u_span.start);
        std::fill_n(u.begin() + p - x, x, u_span.end);
        std::fill_n(v.begin(), q - y, v_span.start);
        std::fill_n(v.begin() + q - y, y, v_span.end);
        patch.points.push_back(detail::exact_homogeneous_blossom(
            surface.v_knots, v_span.pieces[source], std::span(v).first(q), [&](size_t row) {
              return detail::exact_homogeneous_blossom(
                  surface.u_knots, u_span.pieces[source], std::span(u).first(p), [&](size_t column) {
                    const size_t i = row * surface.u_count + column;
                    return detail::exact_spline_control(surface.poles[i], surface.weights[i], visit);
                  }, visit, &du);
            }, visit, &dv));
      }
    }
    // The blossom's denominator depends only on the active knots. It is
    // shared across the whole extracted control net of this surface.
    add_product(patch.denominator, du, dv, 1);
    return patch;
  };

  // Clear the Bernstein product's binomial denominators with one positive
  // factor across all patches so the stored numerator is continuous.
  const uint64_t u_scale = binomial_common_scale(u_degree);
  const uint64_t v_scale = binomial_common_scale(v_degree);
  for (size_t v = 0; v < v_spans.size(); ++v) {
    for (size_t u = 0; u < u_spans.size(); ++u) {
      const auto first = extract(a, u_spans[u], v_spans[v], 0);
      const auto second = extract(b, u_spans[u], v_spans[v], 1);
      Expansion denominator{0};
      add_product(denominator, first.denominator, second.denominator, 1);
      const int width = u_degree + 1;
      std::vector<Expansion> coefficients(width * (v_degree + 1), Expansion{0});
      for (int ay = 0; ay <= a.v_degree; ++ay) {
        for (int ax = 0; ax <= a.u_degree; ++ax) {
          const auto &left = first.points[ay * (a.u_degree + 1) + ax];
          for (int by = 0; by <= b.v_degree; ++by) {
            for (int bx = 0; bx <= b.u_degree; ++bx) {
              const auto &right = second.points[by * (b.u_degree + 1) + bx];
              Expansion delta{0};
              add_product(delta, left[height], right[3], 1);
              add_product(delta, right[height], left[3], -1);
              const long double factor = binomial(a.u_degree, ax) * binomial(b.u_degree, bx) *
                                         binomial(a.v_degree, ay) * binomial(b.v_degree, by);
              visit(delta.size());
              if (!accumulate_scaled(coefficients[(ay + by) * width + ax + bx], delta, factor))
                return {};
            }
          }
        }
      }
      for (int y = 0; y <= v_degree; ++y) {
        for (int x = 0; x <= u_degree; ++x) {
          const uint64_t scale = (u_scale / uint64_t(binomial(u_degree, x))) *
                                 (v_scale / uint64_t(binomial(v_degree, y)));
          const auto &coefficient = coefficients[y * width + x];
          Expansion numerator{0};
          visit(coefficient.size());
          if (!accumulate_scaled(numerator, coefficient, scale)) return {};
          const auto coordinate = exact_control_coordinate(std::move(numerator), denominator);
          const size_t output = (v * v_degree + y) * product.u_count + u * u_degree + x;
          if (!coordinate || (stored[output] && product.poles[output].z != *coordinate)) return {};
          product.poles[output].z = *coordinate;
          stored[output] = true;
        }
      }
    }
  }
  return product;
}
catch (const std::runtime_error &) {
  return {};
}

/** Find the zero set of a bilinear height difference with a zero border.
 * The opposite border fixes the linear factor in the other direction. */
std::optional<std::vector<SplinePlaneIsoline>> bilinear_zero_border_sections(
    const std::array<double, 4> &heights, const SurfaceDomain &domain)
{
  using namespace detail::exact;
  for (int fixed = 0; fixed < 2; ++fixed) {
    const int stride = fixed == 0 ? 1 : 2;
    const int along = 3 - stride;
    for (int end = 0; end < 2; ++end) {
      const int border = end * stride, opposite = (1 - end) * stride;
      const double first = heights[opposite], last = heights[opposite + along];
      if (heights[border] != 0 || heights[border + along] != 0 || (first == 0 && last == 0)) {
        continue;
      }
      std::vector<SplinePlaneIsoline> sections;
      const auto append = [&](int axis, double root) {
        SplinePlaneIsoline cut;
        cut.fixed_axis = axis;
        cut.root.parameter = cut.root.lower = cut.root.upper = root;
        cut.varying_interval = {domain.min[1 - axis], domain.max[1 - axis]};
        sections.push_back(cut);
      };
      append(fixed, end == 0 ? domain.min[fixed] : domain.max[fixed]);
      if (first == 0 || last == 0 || (first < 0) != (last < 0)) {
        const int axis = 1 - fixed;
        const auto numerator = product_sum({{domain.min[axis], last}, {-domain.max[axis], first}});
        const auto denominator = product_sum({{last}, {-first}});
        const auto root = numerator && denominator ? exact_control_coordinate(*numerator, *denominator) :
                                                     std::nullopt;
        if (!root) {
          return {};
        }
        append(axis, *root);
      }
      return sections;
    }
  }
  return {};
}

/** Compare polynomial bilinear patches on the overlap of their two chart
 * domains. Use Cartesian coordinates only to propose the chart transform.
 * Exact restriction and the common projection proof establish its validity. */
std::optional<SplinePlaneSectionCurves> shifted_bilinear_sections(
    const Surface &first,
    const Surface &second,
    const std::array<SplineDomain, 2> &da,
    const std::array<SplineDomain, 2> &db,
    SplinePlaneOptions options,
    size_t &work,
    double tolerance,
    size_t max_verification_visits)
{
  const auto &a = *first.spline, &b = *second.spline;
  const auto bilinear = [](const RationalBSplineSurface &s) {
    return s.u_degree == 1 && s.v_degree == 1 && s.u_count == 2 && s.v_count == 2 &&
           s.poles.size() == 4 && s.weights.size() == 4 && s.u_knots.size() == 4 && s.v_knots.size() == 4 && s.u_knots[0] == s.u_knots[1] &&
           s.u_knots[2] == s.u_knots[3] && s.v_knots[0] == s.v_knots[1] &&
           s.v_knots[2] == s.v_knots[3] && uniform_weights(s);
  };
  if (!bilinear(a) || !bilinear(b)) {
    return {};
  }
  const auto visit = [&]() {
    if (!work) {
      throw Failure{SplinePlaneStatus::Limit, "Shifted spline comparison exhausted exact work"};
    }
    --work;
  };
  const auto crop = [&](RationalBSplineSurface &s, const SurfaceDomain &domain) {
    std::vector<Vec3> poles;
    for (double v : {domain.min[1], domain.max[1]}) {
      for (double u : {domain.min[0], domain.max[0]}) {
        const auto point = detail::exact_spline_chart_point(s, {u, v, 0}, visit);
        if (!point) {
          return false;
        }
        Vec3 p;
        for (int axis = 0; axis < 3; ++axis) {
          const auto coordinate = exact_control_coordinate((*point)[axis], (*point)[3]);
          if (!coordinate) {
            return false;
          }
          p[axis] = *coordinate;
        }
        poles.push_back(p);
      }
    }
    s.poles = std::move(poles);
    s.u_knots = {domain.min[0], domain.min[0], domain.max[0], domain.max[0]};
    s.v_knots = {domain.min[1], domain.min[1], domain.max[1], domain.max[1]};
    return true;
  };
  using namespace detail::exact;
  const auto mixed_terms = [](const RationalBSplineSurface &s)
      -> std::optional<std::array<Expansion, 3>> {
    std::array<Expansion, 3> mixed;
    for (int axis = 0; axis < 3; ++axis) {
      auto value = product_sum(
          {{s.poles[3][axis]}, {-s.poles[2][axis]}, {-s.poles[1][axis]}, {s.poles[0][axis]}});
      if (!value) {
        return {};
      }
      mixed[axis] = std::move(*value);
    }
    return mixed;
  };
  if (work < 6) {
    return {};
  }
  work -= 6;
  const auto mix_a = mixed_terms(a), mix_b = mixed_terms(b);
  if (!mix_a || !mix_b) {
    return {};
  }
  const auto nonzero = [](const Expansion &term) { return term.back() != 0; };

  // Removing the common mixed term makes both projected charts affine.
  // The separation along the remaining direction is a scalar bilinear
  // function, whose zero set gives the entire section on their overlap.
  const auto compare = [&](Vec3 direction) -> std::optional<SplinePlaneSectionCurves> {
    int height = 0;
    for (int axis = 1; axis < 3; ++axis) {
      if (std::abs(direction[axis]) > std::abs(direction[height])) {
        height = axis;
      }
    }
    for (const auto *mixed : {&*mix_a, &*mix_b}) {
      for (int k = 1; k < 3; ++k) {
        const int axis = (height + k) % 3;
        visit();
        Expansion residual;
        if (!accumulate_scaled(residual, (*mixed)[axis], direction[height]) ||
            !accumulate_scaled(residual, (*mixed)[height], -direction[axis]) ||
            residual.back() != 0)
        {
          return {};
        }
      }
    }
    const auto same_projection = [&](Vec3 p, Vec3 q) {
      for (int k = 1; k < 3; ++k) {
        const int axis = (height + k) % 3;
        visit();
        if (product_sum_sign({{p[axis], direction[height]},
                              {-q[axis], direction[height]},
                              {-p[height], direction[axis]},
                              {q[height], direction[axis]}}) != 0)
        {
          return false;
        }
      }
      return true;
    };
    // Certify nonzero projected area independently of the floating-point chart proposal.
    Expansion area;
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      const int j = (axis + 1) % 3, k = (axis + 2) % 3;
      const Vec3 p = b.poles[0], u = b.poles[1], v = b.poles[2];
      const auto minor = product_sum({{u[j], v[k]}, {-u[j], p[k]}, {-p[j], v[k]},
                                      {-u[k], v[j]}, {u[k], p[j]}, {p[k], v[j]}});
      if (!minor || !accumulate_scaled(area, *minor, direction[axis])) {
        return {};
      }
    }
    if (area.back() == 0) {
      return {};
    }
    // Propose a transform in two projected coordinates. The exact
    // comparison of restricted control nets below verifies the proposal.
    const auto projection = [&](Vec3 p, Vec3 q) {
      std::array<long double, 2> result;
      for (int k = 0; k < 2; ++k) {
        const int axis = (height + 1 + k) % 3;
        result[k] = ((long double)p[axis] - q[axis]) * direction[height] -
                    ((long double)p[height] - q[height]) * direction[axis];
      }
      return result;
    };
    const auto determinant = [](const auto &u, const auto &v) {
      return u[0] * v[1] - u[1] * v[0];
    };
    const std::array span_a{projection(a.poles[1], a.poles[0]), projection(a.poles[2], a.poles[0])};
    const std::array span_b{projection(b.poles[1], b.poles[0]), projection(b.poles[2], b.poles[0])};
    const auto translated = projection(a.poles[0], b.poles[0]);
    for (int swap : {0, 1}) {
      try {
        SplineChartTransform transform;
        bool proposed = true;
        for (int axis = 0; axis < 2; ++axis) {
          const int other = axis ^ swap;
          const auto &orthogonal = span_b[1 - other];
          const long double denominator = determinant(span_b[other], orthogonal);
          if (denominator == 0 || !std::isfinite(denominator)) {
            proposed = false;
            break;
          }
          const long double a_width = (long double)da[axis].max - da[axis].min;
          const long double b_width = (long double)db[other].max - db[other].min;
          const long double scale =
              determinant(span_a[axis], orthogonal) / denominator * b_width / a_width;
          const long double offset = db[other].min +
                                     determinant(translated, orthogonal) / denominator * b_width -
                                     da[axis].min * scale;
          if (!std::isfinite(double(scale)) || double(scale) == 0 || !std::isfinite(double(offset))) {
            proposed = false;
            break;
          }
          transform.axes[axis] = other;
          transform.scales[axis] = double(scale);
          transform.offsets[axis] = double(offset);
        }
        if (!proposed) {
          continue;
        }
        auto cropped_b = spline_in_common_chart(b, transform, work);
        const auto dw = spline_domain(cropped_b);
        if (!dw) {
          continue;
        }
        const SurfaceDomain common{
            {std::max(da[0].min, (*dw)[0].min), std::max(da[1].min, (*dw)[1].min)},
            {std::min(da[0].max, (*dw)[0].max), std::min(da[1].max, (*dw)[1].max)}};
        auto cropped_a = a;
        if (!(common.min[0] < common.max[0] && common.min[1] < common.max[1]) ||
            !crop(cropped_a, common) || !crop(cropped_b, common))
        {
          continue;
        }
        std::array<double, 4> heights;
        bool same_chart = true;
        for (int i = 0; i < 4; ++i) {
          const Vec3 p = cropped_a.poles[i], q = cropped_b.poles[i];
          if (!same_projection(p, q)) {
            same_chart = false;
            break;
          }
          const double delta = p[height] - q[height];
          if (product_sum_sign({{p[height]}, {-q[height]}, {-delta}}) != 0) {
            return {};
          }
          heights[i] = delta;
          cropped_a.poles[i] = {0, 0, delta};
        }
        if (!same_chart) {
          continue;
        }
        Surface scalar = first;
        scalar.spline = std::make_shared<const RationalBSplineSurface>(std::move(cropped_a));
        Surface zero;
        zero.u.x = 1;
        zero.v.y = 1;
        auto discovery = intersect_spline_surface_plane(
            scalar, common, zero, {0, options.max_visits, work});
        work -= discovery.coefficient_updates;
        if (discovery.status == SplinePlaneStatus::Unresolved && work >= 16) {
          work -= 16;
          if (auto borders = bilinear_zero_border_sections(heights, common)) {
            discovery.isolines = std::move(*borders);
            discovery.status = SplinePlaneStatus::Complete;
            discovery.state = SplinePlaneSectionState::Isolines;
            discovery.message.clear();
          }
        }
        if (discovery.status != SplinePlaneStatus::Complete ||
            discovery.state == SplinePlaneSectionState::Coincident)
        {
          continue;
        }
        discovery.coefficient_updates = options.max_coefficient_updates - work;
        return build_isoline_curves(first,
                                    second,
                                    std::move(discovery),
                                    tolerance,
                                    max_verification_visits,
                                    max_common_chart_controls,
                                    &transform);
      }
      catch (const Failure &failure) {
        if (failure.status == SplinePlaneStatus::Limit) {
          return {};
        }
      }
    }
    return {};
  };

  const auto &mixed = std::ranges::any_of(*mix_a, nonzero) ? *mix_a : *mix_b;
  const auto component_count = std::ranges::count_if(mixed, nonzero);
  try {
    if (component_count == 0) {
      // Both charts are affine. Any common regular projection suffices.
      for (int axis = 0; axis < 3; ++axis) {
        Vec3 direction{};
        direction[axis] = 1;
        if (auto section = compare(direction)) {
          return section;
        }
      }
      return {};
    }
    Vec3 direction{};
    for (int axis = 0; axis < 3; ++axis) {
      if (!nonzero(mixed[axis])) {
        continue;
      }
      // The direction of a single nonzero component is representable
      // even when the magnitude of the component is not.
      const auto value = component_count == 1 ? std::optional(1.) :
                                               exact_control_coordinate(mixed[axis], {1});
      if (!value) {
        return {};
      }
      direction[axis] = *value;
    }
    return compare(direction);
  }
  catch (const Failure &) {
    return {};
  }
}

}  // namespace

SplinePlaneSectionCurves detail::build_common_chart_spline_sections(
    const Surface &first,
    const Surface &second,
    SplinePlaneOptions options,
    double tolerance,
    size_t max_verification_visits)
{
  auto fail = [](const char *message, SplinePlaneStatus status = SplinePlaneStatus::Unresolved) {
    SplinePlaneSectionCurves result;
    result.discovery.status = status;
    result.discovery.message = message;
    return result;
  };
  const auto &original_a = *first.spline;
  const auto &original_b = *second.spline;
  const auto domain = spline_domain(original_a);
  const auto second_domain = spline_domain(original_b);
  if (!domain || !second_domain ||
      std::max(original_a.u_degree, original_b.u_degree) > max_common_chart_degree ||
      std::max(original_a.v_degree, original_b.v_degree) > max_common_chart_degree)
  {
    return fail("Spline pair needs valid control nets within the supported degree limit");
  }
  const bool weighted = !uniform_weights(original_a) || !uniform_weights(original_b);
  if (std::max(original_a.poles.size(), original_b.poles.size()) > max_common_chart_controls) {
    return fail("Spline pair exceeds its common chart control limit", SplinePlaneStatus::Limit);
  }
  size_t remaining_work = options.max_coefficient_updates;
  std::optional<SplineChartTransform> second_chart;
  std::optional<RationalBSplineSurface> normalized;
  std::optional<std::array<RationalBSplineSurface, 2>> aligned;
  std::optional<int> height;
  std::optional<RationalBSplineSurface> independent_difference;
  constexpr size_t work_per_pole = 24;
  const char *unproved = "Spline pair needs curved surface cuts beyond a shared affine chart";
  // Every candidate must prove the same injective projection on the entire
  // control net. Axis order/ranges suggest candidates, never geometric matches.
  for (int candidate = 0; candidate < 8; ++candidate) {
    const auto transform = spline_chart_transform(*domain, *second_domain, candidate / 4,
                                                  candidate % 4);
    if (!transform) {
      if (candidate == 0) unproved = "Spline pair needs an exactly representable chart transform";
      continue;
    }
    normalized.reset();
    aligned.reset();
    try {
      if (!transform->is_identity()) {
        normalized.emplace(spline_in_common_chart(original_b, *transform, remaining_work));
      }
      const auto &common_b = normalized ? *normalized : original_b;
      bool matching_basis = true;
      if (original_a.u_degree != common_b.u_degree || original_a.v_degree != common_b.v_degree ||
          original_a.u_knots != common_b.u_knots || original_a.v_knots != common_b.v_knots)
      {
        aligned.emplace(std::array{original_a, common_b});
        try {
          align_common_chart_basis((*aligned)[0], (*aligned)[1], remaining_work);
        }
        catch (const Failure &failure) {
          if (!weighted || failure.status != SplinePlaneStatus::Unresolved) throw;
          aligned.reset();
          matching_basis = false;
        }
      }
      const auto &a = aligned ? (*aligned)[0] : original_a;
      const auto &b = aligned ? (*aligned)[1] : common_b;
      if (a.poles.size() >= remaining_work / work_per_pole) {
        return fail("Spline pair exhausted its common chart work", SplinePlaneStatus::Limit);
      }
      remaining_work -= a.poles.size() * work_per_pole;
      if (weighted && (!matching_basis || !proportional_weights(a, b))) {
        // Work on the original bases. Exact insertion or elevation can fail
        // to store a new Cartesian control even when the product is exact.
        const auto axis = independent_spline_projection_height(original_a, common_b, remaining_work);
        if (!remaining_work) {
          return fail("Spline pair exhausted its projection work", SplinePlaneStatus::Limit);
        }
        if (axis) {
          independent_difference = rational_height_difference(original_a, common_b, *axis, remaining_work);
          if (independent_difference) {
            if (!transform->is_identity()) second_chart = *transform;
            break;
          }
        }
        if (candidate == 0) unproved = "Spline pair needs a proved rational height difference";
        continue;
      }
      if (a.poles == b.poles) {
        return fail("Spline pair needs curved surface cuts for coincident supports");
      }
      height = common_spline_projection_height(a, b, remaining_work);
      if (!remaining_work) {
        return fail("Spline pair exhausted its projection work", SplinePlaneStatus::Limit);
      }
      if (height) {
        if (!transform->is_identity()) second_chart = *transform;
        break;
      }
    }
    catch (const Failure &failure) {
      if (failure.status == SplinePlaneStatus::Limit) {
        return fail(failure.message, failure.status);
      }
      if (candidate == 0) unproved = failure.message;
    }
  }
  if (!height && !independent_difference) {
    if (auto shifted = shifted_bilinear_sections(first, second, *domain, *second_domain, options,
                                                  remaining_work, tolerance, max_verification_visits))
    {
      return std::move(*shifted);
    }
    return fail(unproved);
  }
  const auto &common_b = normalized ? *normalized : original_b;
  const auto &a = aligned ? (*aligned)[0] : original_a;
  const auto &b = aligned ? (*aligned)[1] : common_b;
  const size_t work = options.max_coefficient_updates - remaining_work;
  options.max_coefficient_updates = remaining_work;
  const auto *chart = second_chart ? &*second_chart : nullptr;

  Surface scalar = first;
  if (independent_difference) {
    scalar.spline = std::make_shared<RationalBSplineSurface>(std::move(*independent_difference));
  }
  else {
    auto difference = std::make_shared<RationalBSplineSurface>(a);
    for (size_t i = 0; i < a.poles.size(); ++i) {
      const double delta = a.poles[i][*height] - b.poles[i][*height];
      if (detail::exact::product_sum_sign(
              {{a.poles[i][*height]}, {-b.poles[i][*height]}, {-delta}}) != 0)
      {
        return fail("Spline pair needs an exactly represented height difference");
      }
      difference->poles[i] = {0, 0, delta};
    }
    scalar.spline = std::move(difference);
  }
  Surface zero_plane;
  zero_plane.u.x = 1;
  zero_plane.v.y = 1;
  const SurfaceDomain full{{(*domain)[0].min, (*domain)[1].min},
                           {(*domain)[0].max, (*domain)[1].max}};
  auto sections = intersect_spline_surface_plane(scalar, full, zero_plane, options);
  if (sections.status == SplinePlaneStatus::Unresolved &&
      (can_build_diagonal(original_a) || can_build_diagonal(original_b)))
  {
    const size_t affine_work = scalar.spline->poles.size() * work_per_pole;
    if (affine_work >= remaining_work - sections.coefficient_updates) {
      return fail("Spline pair exhausted its diagonal section work", SplinePlaneStatus::Limit);
    }
    sections.coefficient_updates += affine_work;
    std::vector<Curve> maps;
    const size_t affine_budget = remaining_work - sections.coefficient_updates;
    size_t available = affine_budget;
    const auto map = exact_affine_spline_diagonal(*scalar.spline, full, &available);
    sections.coefficient_updates += affine_budget - available;
    if (!available) {
      return fail("Spline pair exhausted its diagonal section work", SplinePlaneStatus::Limit);
    }
    if (map) {
      maps.push_back(*map);
    }
    else if (scalar.spline->u_degree == 2 && scalar.spline->v_degree == 2 &&
             uniform_weights(*scalar.spline))
    {
      const size_t quadratic_work = 72 * scalar.spline->poles.size() + 4096;
      if (quadratic_work >= remaining_work - sections.coefficient_updates) {
        return fail("Spline pair exhausted its quadratic cut work", SplinePlaneStatus::Limit);
      }
      sections.coefficient_updates += quadratic_work;
      if (const auto diagonals = exact_quadratic_spline_diagonals(*scalar.spline, full)) {
        maps.assign(diagonals->begin(), diagonals->end());
      }
    }
    if (!maps.empty()) {
      sections.coefficient_updates += work;
      return build_diagonal_sections(
          first, second, std::move(sections), maps, work + remaining_work,
          {tolerance, max_verification_visits, max_common_chart_controls}, &common_b, chart);
    }
  }
  sections.coefficient_updates += work;
  return build_isoline_curves(first, second, std::move(sections), tolerance,
                              max_verification_visits, max_common_chart_controls, chart);
}

}  // namespace blender::solid
