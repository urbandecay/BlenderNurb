/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parameter_curves.hh"
#include "affine_source_internal.hh"
#include "SOL_spline.hh"
#include "SOL_surface_search.hh"
#include "affine_rim_recovery.hh"
#include "cone_chart.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "regular_surface_cuts.hh"
#include "spline_chart_boundary.hh"
#include "spline_identity.hh"
#include "spline_plane_face.hh"

#include "BLI_task.h"
#include "BLI_task.hh"

#include <algorithm>
#include <array>
#include <bit>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

#if defined(__x86_64__) || defined(_M_X64)
#  include <xmmintrin.h>
#endif

namespace blender::solid {
namespace {
constexpr int order = 6;
constexpr long double infinity = std::numeric_limits<long double>::infinity();
struct Unresolved {};
struct WorkLimit {};
struct I {
  long double lo = 0, hi = 0;
  I() = default;
  I(long double value) : lo(value), hi(value) {}
  I(long double a, long double b) : lo(a), hi(b) {}
};

/** Round outward by exactly one representable value. For normal x87 values, step the
 * significand directly to avoid a libm call on every interval operation. */
static long double outward_step(long double value, const bool up)
{
#if defined(__x86_64__) && LDBL_MANT_DIG == 64 && LDBL_MAX_EXP == 16384 && \
    defined(__BYTE_ORDER__) && \
    __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
  uint64_t mantissa;
  uint16_t sign_exponent;
  std::memcpy(&mantissa, &value, sizeof(mantissa));
  std::memcpy(&sign_exponent, reinterpret_cast<const char *>(&value) + sizeof(mantissa),
              sizeof(sign_exponent));
  const unsigned exponent = sign_exponent & 0x7fff;
  constexpr uint64_t integer_bit = uint64_t(1) << 63;
  if (exponent > 1 && exponent < 0x7ffe && (mantissa & integer_bit)) {
    const bool negative = (sign_exponent >> 15) != 0;
    if (up != negative) {
      ++mantissa;
      if (!mantissa) {
        mantissa = integer_bit;
        ++sign_exponent;
      }
    }
    else if (mantissa == integer_bit) {
      mantissa = UINT64_MAX;
      --sign_exponent;
    }
    else {
      --mantissa;
    }
    std::memcpy(&value, &mantissa, sizeof(mantissa));
    std::memcpy(reinterpret_cast<char *>(&value) + sizeof(mantissa), &sign_exponent,
                sizeof(sign_exponent));
    return value;
  }
#endif
  return std::nextafter(value, up ? infinity : -infinity);
}

I outward(long double a, long double b)
{
  if (std::isnan(a) || std::isnan(b)) throw Unresolved{};
  return {outward_step(a, false), outward_step(b, true)};
}
bool zero(I a) { return a.lo == 0 && a.hi == 0; }
I operator+(I a, I b)
{
  // These are exact interval identities, including for already rounded bounds.
  // Keep structural zero derivatives exact instead of widening them repeatedly.
  if (zero(a)) return b;
  if (zero(b)) return a;
  return outward(a.lo+b.lo,a.hi+b.hi);
}
I operator-(I a, I b)
{
  if (zero(b)) return a;
  if (zero(a)) return {-b.hi,-b.lo};
  if (a.lo == a.hi && a.lo == b.lo && b.lo == b.hi && std::isfinite(a.lo)) {
    return I(0);
  }
  return outward(a.lo-b.hi,a.hi-b.lo);
}
I operator*(const I &a, const I &b)
{
  // Test the exact scalar identities only for singleton intervals.
  const bool point_a = a.lo == a.hi;
  const bool point_b = b.lo == b.hi;
  if ((point_a && a.lo == 0 && std::isfinite(b.lo) && std::isfinite(b.hi)) ||
      (point_b && b.lo == 0 && std::isfinite(a.lo) && std::isfinite(a.hi))) return I(0);
  if (point_a && a.lo == 1) return b;
  if (point_b && b.lo == 1) return a;
  if (point_a && a.lo == -1) return {-b.hi, -b.lo};
  if (point_b && b.lo == -1) return {-a.hi, -a.lo};
  // For intervals strictly on one side of zero, monotonicity chooses the
  // two extrema. Keep the full check for intervals that can contain zero.
  if (a.lo > 0 && a.lo <= a.hi) {
    if (b.lo > 0 && b.lo <= b.hi) {
      return outward(a.lo * b.lo, a.hi * b.hi);
    }
    if (b.hi < 0 && b.lo <= b.hi) {
      return outward(a.hi * b.lo, a.lo * b.hi);
    }
  }
  else if (a.hi < 0 && a.lo <= a.hi) {
    if (b.lo > 0 && b.lo <= b.hi) {
      return outward(a.lo * b.hi, a.hi * b.lo);
    }
    if (b.hi < 0 && b.lo <= b.hi) {
      return outward(a.hi * b.hi, a.lo * b.lo);
    }
  }
  const std::array<long double,4> values{a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};
  for (auto v : values) if (std::isnan(v)) throw Unresolved{};
  return outward(*std::min_element(values.begin(),values.end()),
                 *std::max_element(values.begin(),values.end()));
}
I divide(I a, I b)
{
  if (b.lo <= 0 && b.hi >= 0) throw Unresolved{};
  // Check the denominator before simplifying zero: 0/0 stays unresolved.
  if (zero(a)) return I(0);
  if (b.lo == 1 && b.hi == 1) return a;
  if (b.lo == -1 && b.hi == -1) return {-a.hi,-a.lo};
  return a*outward(1/b.hi,1/b.lo);
}
long double magnitude(I a) { return std::max(std::abs(a.lo),std::abs(a.hi)); }
long double minimum(I a) { return a.lo > 0 ? a.lo : a.hi < 0 ? -a.hi : 0; }
I trig(I a, bool cosine)
{
  constexpr long double pi = std::numbers::pi_v<long double>;
  if (!std::isfinite(a.lo) || !std::isfinite(a.hi) ||
      std::max(std::abs(a.lo),std::abs(a.hi)) > 1000000) throw Unresolved{};
  if (a.hi-a.lo >= 2*pi) return {-1,1};
  auto f = [cosine](long double v) { return cosine ? std::cos(v) : std::sin(v); };
  long double lo = std::min(f(a.lo),f(a.hi)), hi = std::max(f(a.lo),f(a.hi));
  const long double margin = 64*std::numeric_limits<double>::epsilon();
  const long double shift = cosine ? 0 : pi/2;
  const auto first = (long long)std::ceil((a.lo-shift-margin)/pi);
  const auto last = (long long)std::floor((a.hi-shift+margin)/pi);
  for (auto k = first; k <= last; ++k) {
    if (k%2 == 0) hi = 1; else lo = -1;
  }
  return {std::max(-1.L,lo-margin),std::min(1.L,hi+margin)};
}
/** Normalized derivatives f^(k)/k!, evaluated at a point or over an interval. */
struct J {
  std::array<I,order+1> c{};
  int derivative_order = order;
  J() = default;
  J(long double value) { c[0] = I(value); }
};
J operator+(const J &a, const J &b)
{
  J result;
  result.derivative_order = std::min(a.derivative_order, b.derivative_order);
  for (int i = 0; i <= result.derivative_order; ++i) {
    result.c[i] = a.c[i] + b.c[i];
  }
  return result;
}
J operator-(const J &a, const J &b)
{
  J result;
  result.derivative_order = std::min(a.derivative_order, b.derivative_order);
  for (int i = 0; i <= result.derivative_order; ++i) {
    result.c[i] = a.c[i] - b.c[i];
  }
  return result;
}
bool finite(const J &a)
{
  return std::all_of(a.c.begin(), a.c.begin() + a.derivative_order + 1, [](I x) {
    return std::isfinite(x.lo) && std::isfinite(x.hi) && x.lo <= x.hi;
  });
}
J operator*(const J &a, const J &b)
{
  J r;
  r.derivative_order = std::min(a.derivative_order, b.derivative_order);
  // Patch enclosure only needs position or one first derivative. The direct
  // convolution retains both interval products, including unresolved 0 * infinity.
  if (r.derivative_order <= 1) {
    r.c[0] = a.c[0] * b.c[0];
    if (r.derivative_order == 1) {
      r.c[1] = a.c[0] * b.c[1] + a.c[1] * b.c[0];
    }
    return r;
  }
  if (finite(a) && finite(b)) {
    int da = -1, db = -1;
    for (int i = 0; i <= r.derivative_order; ++i) {
      if (!zero(a.c[i])) da = i;
      if (!zero(b.c[i])) db = i;
    }
    // Exact zero coefficients contribute zero under the finite-input interval
    // identities above. Keep every surviving product/addition in original order.
    for (int i = 0; i <= std::min(r.derivative_order, da + db) && da >= 0 && db >= 0; ++i)
      for (int j = std::max(0,i-db); j <= std::min(i,da); ++j)
        r.c[i] = r.c[i]+a.c[j]*b.c[i-j];
    return r;
  }
  // Preserve 0*infinity failures and other nonfinite behavior of the full path.
  for (int i = 0; i <= r.derivative_order; ++i)
    for (int j = 0; j <= i; ++j) r.c[i] = r.c[i]+a.c[j]*b.c[i-j];
  return r;
}
J quotient(const J &a, const J &b)
{
  const int derivative_order = std::min(a.derivative_order, b.derivative_order);
  if (b.c[0].lo > b.c[0].hi) throw Unresolved{};
  if (finite(a) && finite(b) &&
      std::all_of(b.c.begin() + 1, b.c.begin() + derivative_order + 1, [](I x) {
        return zero(x);
      })) {
    J direct;
    direct.derivative_order = derivative_order;
    for (int i = 0; i <= derivative_order; ++i) {
      direct.c[i] = divide(a.c[i], b.c[0]);
    }
    // A nonfinite quotient retains the original recursive failure behavior.
    if (finite(direct)) return direct;
  }
  J r;
  r.derivative_order = derivative_order;
  for (int i = 0; i <= derivative_order; ++i) {
    I numerator = a.c[i];
    for (int j = 1; j <= i; ++j) numerator = numerator-b.c[j]*r.c[i-j];
    r.c[i] = divide(numerator,b.c[0]);
  }
  return r;
}
std::array<J,2> sin_cos(const J &a)
{
  J s, c;
  s.derivative_order = c.derivative_order = a.derivative_order;
  s.c[0] = trig(a.c[0], false);
  c.c[0] = trig(a.c[0], true);
  for (int k = 1; k <= a.derivative_order; ++k) {
    for (int i = 1; i <= k; ++i) {
      s.c[k] = s.c[k]+I(i)*a.c[i]*c.c[k-i];
      c.c[k] = c.c[k]-I(i)*a.c[i]*s.c[k-i];
    }
    s.c[k] = divide(s.c[k],I(k)); c.c[k] = divide(c.c[k],I(k));
  }
  return {s,c};
}
using P = std::array<J,3>;
P point(Vec3 v) { return {J(v.x),J(v.y),J(v.z)}; }
P operator+(const P &a, const P &b)
{
  return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};
}
P operator-(const P &a, const P &b)
{
  return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};
}
P operator*(const P &a, const J &b) { return {a[0]*b,a[1]*b,a[2]*b}; }

long double bound_taylor_residual(const P &center, const P &range, long double radius)
{
  long double upper = 0;
  constexpr long double rounding = 64 * std::numeric_limits<long double>::epsilon();
  for (int axis = 0; axis < 3; ++axis) {
    for (int k = 0; k <= order; ++k) {
      if (!std::isfinite(magnitude(center[axis].c[k])) ||
          !std::isfinite(magnitude(range[axis].c[k])))
      {
        throw Unresolved{};
      }
    }
    long double bound = magnitude(range[axis].c[order]);
    for (int k = order - 1; k >= 0; --k) {
      bound = std::nextafter(std::nextafter(bound * radius, infinity) +
                                 magnitude(center[axis].c[k]),
                             infinity);
    }
    upper = std::nextafter(std::hypot(upper, bound) * (1 + rounding), infinity);
  }
  return upper;
}

using HomogeneousJet = std::array<J, 4>;

J spline_blend_weight(const std::vector<double> &knots,
                      size_t span,
                      int degree,
                      const J &parameter,
                      int level,
                      int index)
{
  const size_t first = span - size_t(degree) + size_t(index);
  J denominator;
  denominator.c[0] = I(knots[first + size_t(degree - level) + 1]) - I(knots[first]);
  return quotient(parameter - J(knots[first]), denominator);
}

HomogeneousJet de_boor_jet(std::span<HomogeneousJet> values,
                           const std::vector<double> &knots,
                           size_t span,
                           int degree,
                           const J &parameter,
                           bool center_differences = false,
                           std::span<const J> weights = {})
{
  size_t weight_index = 0;
  for (int r = 1; r <= degree; ++r) {
    for (int j = degree; j >= r; --j) {
      const J alpha = weights.empty() ? spline_blend_weight(knots, span, degree, parameter, r, j) :
                                       weights[weight_index++];
      if (!center_differences) {
        const J complement = J(1) - alpha;
        for (int axis = 0; axis < 4; ++axis) {
          values[j][axis] = values[j - 1][axis] * complement + values[j][axis] * alpha;
        }
        continue;
      }
      const I fraction = alpha.c[0], complement = I(1) - fraction;
      for (int axis = 0; axis < 4; ++axis) {
        const J &left = values[j - 1][axis], &right = values[j][axis];
        J blended;
        blended.derivative_order = std::min(
            {alpha.derivative_order, left.derivative_order, right.derivative_order});
        for (int order = 0; order <= blended.derivative_order; ++order) {
          // Both forms enclose the same coefficient. The centered form preserves
          // constant controls, and the weighted form can be tighter for wide inputs.
          const I difference = right.c[order] - left.c[order];
          if (zero(difference) && std::isfinite(fraction.lo) && std::isfinite(fraction.hi)) {
            blended.c[order] = left.c[order];
          }
          else if (0 <= fraction.lo && fraction.hi <= 1 && std::isfinite(difference.lo) &&
                   std::isfinite(difference.hi) &&
                   std::isfinite(left.c[order].lo) && std::isfinite(left.c[order].hi) &&
                   std::isfinite(right.c[order].lo) && std::isfinite(right.c[order].hi))
          {
            // For a factor in [0,1], both endpoint coefficients are nonnegative.
            // Its extremes come from interpolating the lower or upper control bounds.
            const I a = left.c[order], b = right.c[order];
            const long double lower_factor = b.lo < a.lo ? fraction.hi : fraction.lo;
            const long double upper_factor = b.hi < a.hi ? fraction.lo : fraction.hi;
            const auto lower_difference = outward_step(b.lo - a.lo, false);
            const auto upper_difference = outward_step(b.hi - a.hi, true);
            blended.c[order] = {
                outward_step(a.lo + outward_step(lower_factor * lower_difference, false), false),
                outward_step(a.hi + outward_step(upper_factor * upper_difference, true), true)};
          }
          else {
            const I centered = left.c[order] + difference * fraction;
            const I weighted = left.c[order] * complement + right.c[order] * fraction;
            blended.c[order] = {std::max(centered.lo, weighted.lo),
                                std::min(centered.hi, weighted.hi)};
          }
          for (int derivative = 1; derivative <= order; ++derivative) {
            // Take the control difference before multiplying by a weight derivative.
            blended.c[order] = blended.c[order] +
                               (right.c[order - derivative] - left.c[order - derivative]) *
                                   alpha.c[derivative];
          }
        }
        values[j][axis] = blended;
      }
    }
  }
  return values.back();
}

size_t spline_span(const std::vector<double> &knots, size_t count, int degree, I range)
{
  if (!std::isfinite(range.lo) || !std::isfinite(range.hi) || range.lo > range.hi ||
      range.lo < knots[degree] || range.hi > knots[count])
    throw Unresolved{};
  const auto begin = knots.begin() + degree;
  const auto end = knots.begin() + count + 1;
  const auto boundary = range.lo == knots[count] ?
                            std::lower_bound(begin, end, range.lo) :
                            std::upper_bound(begin, end, range.lo);
  const size_t span = size_t(boundary - knots.begin() - 1);
  if (range.hi > knots[span + 1]) {
    throw Unresolved{};
  }
  return span;
}

P spline_surface_jet(const RationalBSplineSurface &s,
                     const J &u,
                     const J &v,
                     bool center_differences = false,
                     bool center_rational_origin = false,
                     bool continue_boundary_spans = false)
{
  bool continued = false;
  const auto span = [&](const auto &knots, size_t count, int degree, I range) {
    if (continue_boundary_spans &&
        (range.lo < knots[degree] || range.hi > knots[count]))
    {
      if (!std::isfinite(range.lo) || !std::isfinite(range.hi) || range.lo > range.hi) {
        throw Unresolved{};
      }
      continued = true;
      const long double low = knots[degree], high = knots[count];
      range = {std::clamp(range.lo, low, high), std::clamp(range.hi, low, high)};
    }
    return spline_span(knots, count, degree, range);
  };
  const size_t u_span = span(s.u_knots, s.u_count, s.u_degree, u.c[0]);
  const size_t v_span = span(s.v_knots, s.v_count, s.v_degree, v.c[0]);
  const size_t first = (v_span - s.v_degree) * s.u_count + u_span - s.u_degree;
  const auto fixed_clamped_index = [](const J &coordinate,
                                      const std::vector<double> &knots,
                                      size_t count,
                                      int degree) -> std::optional<int> {
    const long double value = coordinate.c[0].lo;
    if (value != coordinate.c[0].hi ||
        !((value == knots[degree] && value == knots.front()) ||
          (value == knots[count] && value == knots.back())))
    {
      return std::nullopt;
    }
    // A constant clamped coordinate selects one original control row or column.
    for (int i = 1; i <= coordinate.derivative_order; ++i) {
      if (!zero(coordinate.c[i])) {
        return std::nullopt;
      }
    }
    return value == knots[degree] ? 0 : degree;
  };
  const auto fixed_u = fixed_clamped_index(u, s.u_knots, s.u_count, s.u_degree);
  const auto fixed_v = fixed_clamped_index(v, s.v_knots, s.v_count, s.v_degree);
  const bool fixed_coordinate = fixed_u || fixed_v;
  const int derivative_order = std::min(u.derivative_order, v.derivative_order);
  double min_weight = infinity, max_weight = 0;
  for (int j = 0; j <= s.v_degree; ++j) {
    for (int i = 0; i <= s.u_degree; ++i) {
      const double w = s.weights[first + j * s.u_count + i];
      min_weight = std::min(min_weight, w);
      max_weight = std::max(max_weight, w);
    }
  }
  const bool polynomial = min_weight == max_weight;
  // Rational derivatives cancel a multiple of the weighted position. Work
  // relative to an active pole so the intervals do not widen with translation.
  const bool local = center_rational_origin && !polynomial;
  const Vec3 reference = local ? s.poles[first] : Vec3{};
  std::array<HomogeneousJet, 4> inline_row, inline_rows;
  std::vector<HomogeneousJet> wide_row, wide_rows;
  const auto storage = [](std::span<HomogeneousJet> inline_storage,
                          std::vector<HomogeneousJet> &wide_storage,
                          size_t count) -> std::span<HomogeneousJet> {
    if (count <= inline_storage.size()) {
      return inline_storage.first(count);
    }
    wide_storage.resize(count);
    return wide_storage;
  };
  auto row = storage(inline_row, wide_row, s.u_degree + 1);
  auto rows = storage(inline_rows, wide_rows, s.v_degree + 1);
  // Every row uses the same U knot blends for this interval.
  std::array<J, 6> u_weights;
  size_t u_weight_count = 0;
  if (!fixed_u && s.u_degree <= 3) {
    for (int level = 1; level <= s.u_degree; ++level) {
      for (int i = s.u_degree; i >= level; --i) {
        u_weights[u_weight_count++] = spline_blend_weight(
            s.u_knots, u_span, s.u_degree, u, level, i);
      }
    }
  }
  for (int j = fixed_v.value_or(0); j <= fixed_v.value_or(s.v_degree); ++j) {
    for (int i = fixed_u.value_or(0); i <= fixed_u.value_or(s.u_degree); ++i) {
      const size_t index = first + j * s.u_count + i;
      const I weight = s.weights[index] == max_weight ? I(1) :
                                                        divide(I(s.weights[index]), I(max_weight));
      if (!std::isfinite(weight.lo) || !std::isfinite(weight.hi)) {
        throw Unresolved{};
      }
      // Control coefficients are constants. Only knot interpolation creates
      // derivatives, so compute each weighted pole as a scalar interval.
      HomogeneousJet control;
      if (fixed_coordinate || u.derivative_order == v.derivative_order) {
        for (J &coefficient : control) {
          coefficient.derivative_order = derivative_order;
        }
      }
      control[3].c[0] = weight;
      for (int axis = 0; axis < 3; ++axis) {
        const I pole(s.poles[index][axis]);
        control[axis].c[0] = (local ? pole - I(reference[axis]) : pole) * weight;
      }
      row[i] = control;
    }
    rows[j] = fixed_u ?
                  row[*fixed_u] :
                  de_boor_jet(row, s.u_knots, u_span, s.u_degree, u,
                              center_differences || local, std::span(u_weights).first(u_weight_count));
  }
  auto value = fixed_v ? rows[*fixed_v] :
                         de_boor_jet(rows, s.v_knots, v_span, s.v_degree, v,
                                     center_differences || local);
  if (polynomial) {
    return {value[0], value[1], value[2]};
  }
  J &weight = value[3];
  if (continued) {
    // The positive control hull applies inside the span. Outside it, prove
    // a positive denominator directly before dividing the homogeneous jet.
    if (!(weight.c[0].lo > 0)) {
      throw Unresolved{};
    }
  }
  else {
    weight.c[0].lo = std::max(weight.c[0].lo, divide(I(min_weight), I(max_weight)).lo);
    weight.c[0].hi = std::min(weight.c[0].hi, 1.L);
  }
  P result{quotient(value[0], weight), quotient(value[1], weight), quotient(value[2], weight)};
  if (local) {
    for (int axis = 0; axis < 3; ++axis) {
      result[axis] = result[axis] + J(reference[axis]);
    }
  }
  return result;
}

/** Cubic fitting stores adjacent Bezier pieces with triple interior knots. Use
 * pole differences to keep derivative bounds tight even for short spans. */
std::optional<P> cubic_bezier_jet(const RationalBSplineCurve &spline, size_t span, const J &t)
{
  if (spline.degree != 3 || spline.knots[span - 2] != spline.knots[span] ||
      spline.knots[span + 1] != spline.knots[span + 3])
  {
    return {};
  }
  const size_t first = span - 3;
  const double weight = spline.weights[first];
  if (spline.weights[first + 1] != weight || spline.weights[first + 2] != weight ||
      spline.weights[first + 3] != weight)
  {
    return {};
  }
  J duration;
  duration.c[0] = I(spline.knots[span + 1]) - I(spline.knots[span]);
  const J parameter = quotient(t - J(spline.knots[span]), duration);
  P result;
  for (int axis = 0; axis < 3; ++axis) {
    const J p0(spline.poles[first][axis]);
    const J p1(spline.poles[first + 1][axis]);
    const J p2(spline.poles[first + 2][axis]);
    const J p3(spline.poles[first + 3][axis]);
    const J d0 = p1 - p0, d1 = p2 - p1, d2 = p3 - p2;
    const J dd0 = d1 - d0, dd1 = d2 - d1;
    result[axis] = p0 + (J(3) * d0 + (J(3) * dd0 + (dd1 - dd0) * parameter) * parameter) *
                            parameter;
  }
  return result;
}

P curve_jet(const Curve &c, const J &t)
{
  switch (c.kind) {
    case CurveKind::Line: return point(c.origin)+point(c.u)*t;
    case CurveKind::Conic: {
      const auto sc = sin_cos(t);
      return point(c.origin)+point(c.u)*sc[1]+point(c.v)*sc[0];
    }
    case CurveKind::Cubic:
      return point(c.origin)+(point(c.u)+(point(c.v)+point(c.w)*t)*t)*t;
    case CurveKind::RationalQuadratic: {
      const long double scale = std::max({c.w.x,c.w.y,c.w.z});
      J wa,wb,wd;
      wa.c[0] = divide(I(c.w.x),I(scale)); wb.c[0] = divide(I(c.w.y),I(scale));
      wd.c[0] = divide(I(c.w.z),I(scale));
      const J a = (J(1)-t)*(J(1)-t)*wa;
      const J b = J(2)*t*(J(1)-t)*wb;
      const J d = t*t*wd;
      J denominator = a+b+d;
      if (t.c[0].lo >= 0 && t.c[0].hi <= 1) {
        denominator.c[0].lo = std::max(denominator.c[0].lo,
            std::min({wa.c[0].lo,wb.c[0].lo,wd.c[0].lo}));
        denominator.c[0].hi = std::min(denominator.c[0].hi,1.L);
      }
      const P numerator = point(c.origin)*a+point(c.u)*b+point(c.v)*d;
      return {quotient(numerator[0],denominator),quotient(numerator[1],denominator),
              quotient(numerator[2],denominator)};
    }
    case CurveKind::BSpline: {
      if (!c.spline) throw Unresolved{};
      const auto &s = *c.spline;
      const size_t span = spline_span(s.knots, s.poles.size(), s.degree, t.c[0]);
      if (const auto bezier = cubic_bezier_jet(s, span, t)) {
        return *bezier;
      }
      std::vector<std::array<J,4>> values(size_t(s.degree)+1);
      double scale = 0;
      for (int j = 0; j <= s.degree; ++j)
        scale = std::max(scale,s.weights[span-size_t(s.degree)+size_t(j)]);
      long double min_weight = infinity;
      bool polynomial = true;
      for (int j = 0; j <= s.degree; ++j) {
        const size_t index = span-size_t(s.degree)+size_t(j);
        J weight;
        if (s.weights[index] == scale) weight = J(1);
        else { polynomial = false; weight.c[0] = divide(I(s.weights[index]),I(scale)); }
        min_weight = std::min(min_weight,weight.c[0].lo);
        for (int axis = 0; axis < 3; ++axis)
          values[size_t(j)][axis] = J(s.poles[index][axis])*weight;
        values[size_t(j)][3] = weight;
      }
      const auto value = de_boor_jet(values, s.knots, span, s.degree, t);
      if (polynomial) {
        // Equal active weights give a denominator identically one on this span.
        // Preserve that identity instead of differentiating interval dependency.
        P result{value[0],value[1],value[2]};
        bool linear_parameter = true;
        for (int k = 2; k <= order; ++k)
          linear_parameter &= t.c[k].lo == 0 && t.c[k].hi == 0;
        if (linear_parameter)
          for (int axis = 0; axis < 3; ++axis)
            for (int k = s.degree+1; k <= order; ++k) result[axis].c[k] = I(0);
        return result;
      }
      J weight = value[3];
      weight.c[0].lo = std::max(weight.c[0].lo,min_weight);
      weight.c[0].hi = std::min(weight.c[0].hi,1.L);
      return {quotient(value[0],weight),quotient(value[1],weight),quotient(value[2],weight)};
    }
  }
  throw Unresolved{};
}

/** Bound an affine UV coordinate directly at both endpoints. Rounding the
 * multiply and add separately can make a trim appear to leave its knot span. */
I affine_uv_bounds(double origin, double slope, long double low, long double high)
{
  if (slope == 0) {
    return I(origin);
  }
  if (origin == 0 && (slope == 1 || slope == -1)) {
    return slope == 1 ? I(low, high) : I(-high, -low);
  }
  if (slope < 0) {
    std::swap(low, high);
  }
  auto endpoint = [&](long double parameter, int outward_direction) {
    const long double rounded = detail::exact::fused_product_sum(slope, parameter, origin);
    if (!std::isfinite(rounded)) {
      throw Unresolved{};
    }
    const auto residual = detail::exact::product_sum_sign(
        {{slope, parameter}, {origin}, {-rounded}});
    if (!residual || *residual == outward_direction) {
      return std::nextafter(rounded, outward_direction < 0 ? -infinity : infinity);
    }
    return rounded;
  };
  return {endpoint(low, -1), endpoint(high, 1)};
}

P spline_line_uv_jet(const Curve &uv, long double low, long double high)
{
  P result;
  for (int axis = 0; axis < 2; ++axis) {
    result[axis].c[0] = affine_uv_bounds(uv.origin[axis], uv.u[axis], low, high);
    result[axis].c[1] = I(uv.u[axis]);
  }
  return result;
}

/** Split at exact knot crossings, or at both ends of the adjacent-double
 * bracket when a knot crossing cannot be represented as one double. */
bool add_spline_line_knot_parameters(const RationalBSplineSurface &spline,
                                    const Curve &uv,
                                    double low,
                                    double high,
                                    size_t max_visits,
                                    std::vector<double> &parameters,
                                    std::vector<std::pair<double, double>> &brackets)
{
  for (int axis = 0; axis < 2; ++axis) {
    const double origin = uv.origin[axis], slope = uv.u[axis];
    if (slope == 0) {
      continue;
    }
    const auto &knots = axis == 0 ? spline.u_knots : spline.v_knots;
    const size_t degree = axis == 0 ? spline.u_degree : spline.v_degree;
    const size_t count = axis == 0 ? spline.u_count : spline.v_count;
    if (count == degree + 1) {
      continue;
    }
    const I range = affine_uv_bounds(origin, slope, low, high);
    const auto begin = knots.begin() + degree;
    const auto end = knots.begin() + count;
    auto knot = std::upper_bound(begin, end, std::max(range.lo, (long double)*begin));
    const auto last = std::lower_bound(knot, end, std::min(range.hi, (long double)*end));
    const detail::exact::Expansion denominator{slope};
    size_t candidates = 0;
    while (knot != last) {
      if (++candidates > max_visits) {
        return false;
      }
      const double value = *knot;
      const auto numerator = detail::exact::product_sum({{value}, {-origin}});
      if (numerator) {
        const auto t = detail::exact::rounded_ratio(*numerator, denominator);
        const auto sign = t ? detail::exact::product_sum_sign({{origin}, {slope, *t}, {-value}}) :
                              std::nullopt;
        if (sign == 0 && *t > low && *t < high) {
          parameters.push_back(*t);
        }
        else if (sign && *sign != 0) {
          const bool root_above = (*sign < 0) == (slope > 0);
          const double adjacent = std::nextafter(
              *t, root_above ? double(infinity) : -double(infinity));
          const auto [a, b] = std::minmax(*t, adjacent);
          if (a >= low && b <= high) {
            if (a > low) parameters.push_back(a);
            if (b < high) parameters.push_back(b);
            brackets.emplace_back(a,b);
          }
        }
      }
      knot = std::upper_bound(knot, last, value);
    }
  }
  return true;
}

template<typename Visit>
void visit_spline_spans(const std::vector<double> &knots,
                        size_t count,
                        int degree,
                        I range,
                        Visit &&visit)
{
  if (!(range.lo <= range.hi && range.hi <= knots[count])) {
    throw Unresolved{};
  }
  long double low = range.lo;
  while (true) {
    const size_t span = spline_span(knots, count, degree, I(low));
    const long double high = std::min(range.hi, (long double)knots[span + 1]);
    visit(I(low, high));
    if (high == range.hi) {
      return;
    }
    low = high;
  }
}

/** Native splines are continuous at their interior knots. A derivative hull
 * over both sides therefore bounds differences across a knot as well. Keep
 * this local so wide boxes still subdivide before evaluating many spans. */
P spline_patch_jet(const RationalBSplineSurface &spline,
                   const P &uv,
                   bool center_differences,
                   bool center_origin)
{
  std::optional<P> bounds;
  int u_cells = 0;
  visit_spline_spans(spline.u_knots, spline.u_count, spline.u_degree, uv[0].c[0], [&](I u) {
    if (++u_cells > 2) {
      throw Unresolved{};
    }
    int v_cells = 0;
    visit_spline_spans(spline.v_knots, spline.v_count, spline.v_degree, uv[1].c[0], [&](I v) {
      if (++v_cells > 2) {
        throw Unresolved{};
      }
      J local_u = uv[0], local_v = uv[1];
      local_u.c[0] = u;
      local_v.c[0] = v;
      const P piece = spline_surface_jet(spline, local_u, local_v, center_differences, center_origin);
      if (!bounds) {
        bounds = piece;
        return;
      }
      for (int axis = 0; axis < 3; ++axis) {
        for (int i = 0; i <= piece[axis].derivative_order; ++i) {
          I &bound = (*bounds)[axis].c[i];
          bound = {std::min(bound.lo, piece[axis].c[i].lo), std::max(bound.hi, piece[axis].c[i].hi)};
        }
      }
    });
  });
  return *bounds;
}

/** Cover the whole bracket with position bounds on each intersected knot
 * cell. No Taylor expansion can assume one set of derivatives here. */
long double bound_spline_knot_bracket(const Curve &c,
                                     const Curve &uv,
                                     const RationalBSplineSurface &spline,
                                     double low,
                                     double high,
                                     size_t &visited,
                                     size_t max_visits,
                                     const std::array<I, 2> *hull = nullptr)
{
  J t;
  t.c[0] = I(low, high);
  const P spatial = curve_jet(c, t);
  std::array<I, 2> bounds;
  if (uv.kind == CurveKind::Line) {
    bounds = {affine_uv_bounds(uv.origin.x, uv.u.x, low, high),
              affine_uv_bounds(uv.origin.y, uv.u.y, low, high)};
  }
  else {
    const P position = curve_jet(uv, t);
    for (int axis = 0; axis < 2; ++axis) {
      bounds[axis] = {std::max(position[axis].c[0].lo, (*hull)[axis].lo),
                      std::min(position[axis].c[0].hi, (*hull)[axis].hi)};
    }
  }
  long double upper = 0;
  size_t cells = 0;
  visit_spline_spans(spline.u_knots, spline.u_count, spline.u_degree, bounds[0], [&](I u_span) {
    visit_spline_spans(spline.v_knots, spline.v_count, spline.v_degree, bounds[1], [&](I v_span) {
      // Nonlinear UV intervals are refined lazily; a wide interval can
      // cover many cells and should be subdivided before evaluating them.
      if (hull && cells == 4) throw Unresolved{};
      if (cells++) {
        if (visited == max_visits) {
          throw WorkLimit{};
        }
        ++visited;
      }
      J u_position, v_position;
      u_position.c[0] = u_span;
      v_position.c[0] = v_span;
      const P surface = spline_surface_jet(spline, u_position, v_position);
      long double bound = 0;
      for (int axis = 0; axis < 3; ++axis) {
        const long double difference = magnitude(spatial[axis].c[0] - surface[axis].c[0]);
        if (!std::isfinite(difference)) {
          throw Unresolved{};
        }
        const long double rounding = 64 * std::numeric_limits<long double>::epsilon();
        bound = std::nextafter(std::hypot(bound, difference) * (1 + rounding), infinity);
      }
      upper = std::max(upper, bound);
    });
  });
  return upper;
}

P surface_jet(const Surface &s,
              const P &uv,
              const Curve *a,
              const Curve *b,
              bool center_spline_differences = false,
              bool center_rational_origin = false,
              bool continue_boundary_spans = false)
{
  const J &u = uv[0], &v = uv[1];
  switch (s.kind) {
    case SurfaceKind::BSpline:
      return spline_surface_jet(*s.spline, u, v, center_spline_differences, center_rational_origin,
                                continue_boundary_spans);
    case SurfaceKind::Plane: return point(s.origin)+point(s.u)*u+point(s.v)*v;
    case SurfaceKind::Cylinder: {
      const auto sc = sin_cos(u);
      return point(s.origin)+point(s.u)*sc[1]+point(s.v)*sc[0]+point(s.w)*v;
    }
    case SurfaceKind::Sphere: {
      const auto sc = sin_cos(u), latitude = sin_cos(v);
      return point(s.origin)+(point(s.u)*sc[1]+point(s.v)*sc[0])*latitude[1]+
             point(s.w)*latitude[0];
    }
    case SurfaceKind::Extrusion:
      if (!a) throw Unresolved{};
      return curve_jet(*a,J(s.start)+(J(s.end)-J(s.start))*u)+point(s.u)*v;
    case SurfaceKind::Cone:
      if (!a || a->kind == CurveKind::BSpline) throw Unresolved{};
      return curve_jet(*a,u)*(J(1)-v)+point(s.origin)*v;
    case SurfaceKind::Ruled:
      if (!a || !b || a->kind == CurveKind::BSpline || b->kind == CurveKind::BSpline)
        throw Unresolved{};
      return curve_jet(*a,s.reverse_first ? J(1)-u : u)*(J(1)-v)+
             curve_jet(*b,s.reverse_second ? J(1)-u : u)*v;
    case SurfaceKind::Blend: {
      const auto sc = sin_cos(u);
      const P polynomial = point(s.blend[0])+(point(s.blend[1])+
          (point(s.blend[2])+point(s.blend[3])*v)*v)*v;
      return point(s.origin)+point(s.u)*sc[1]+point(s.v)*sc[0]+
             polynomial*(sc[1]-J(s.blend_cot)*sc[0]);
    }
  }
  throw Unresolved{};
}
bool flat(const Curve &c)
{
  if (c.kind == CurveKind::BSpline)
    return c.spline && std::all_of(c.spline->poles.begin(),c.spline->poles.end(),
                                  [](Vec3 p) { return p.z == 0; });
  return c.origin.z == 0 && c.u.z == 0 &&
         (c.kind == CurveKind::Line || c.v.z == 0) &&
         (c.kind != CurveKind::Cubic || c.w.z == 0);
}
}  // namespace

static std::array<I, 3> cofactor(Vec3 a, Vec3 b)
{
  return {I(a.y) * I(b.z) - I(a.z) * I(b.y),
          I(a.z) * I(b.x) - I(a.x) * I(b.z),
          I(a.x) * I(b.y) - I(a.y) * I(b.x)};
}

namespace {
struct ImplicitField {
  Vec3 origin;
  std::array<std::array<I, 3>, 3> rows;
  int dimensions;
  I constant;
  bool cone = false;

  std::array<I, 2> evaluate(const P &point) const
  {
    I value = constant, derivative;
    for (int row = 0; row < dimensions; ++row) {
      I coordinate, rate;
      for (int axis = 0; axis < 3; ++axis) {
        coordinate = coordinate + rows[row][axis] * (point[axis].c[0] - I(origin[axis]));
        rate = rate + rows[row][axis] * point[axis].c[1];
      }
      if (dimensions == 1) {
        return {coordinate, rate};
      }
      const long double low = minimum(coordinate), high = magnitude(coordinate);
      const I sign(row == 2 && cone ? -1 : 1);
      value = value + sign * outward(low * low, high * high);
      derivative = derivative + sign * I(2) * coordinate * rate;
    }
    return {value, derivative};
  }
};

std::optional<ImplicitField> make_implicit_field(const Surface &support, const Curve *profile = nullptr)
{
  const auto [u, v, w] = std::array{support.u, support.v, support.w};
  if (support.kind == SurfaceKind::Plane) {
    return ImplicitField{support.origin, {cofactor(u, v), {}, {}}, 1, {}};
  }
  if (support.kind == SurfaceKind::Cone && profile && profile->kind == CurveKind::Conic) {
    // Keep the difference between the original profile center and apex in
    // interval arithmetic before forming the inverse frame's cofactors.
    std::array<std::array<I, 3>, 3> rows;
    rows[2] = cofactor(profile->u, profile->v);
    I determinant;
    for (int axis = 0; axis < 3; ++axis) {
      const int j = (axis + 1) % 3, k = (axis + 2) % 3;
      const I d = I(profile->origin[axis]) - I(support.origin[axis]);
      const I dj = I(profile->origin[j]) - I(support.origin[j]);
      const I dk = I(profile->origin[k]) - I(support.origin[k]);
      rows[0][axis] = I(profile->v[j]) * dk - I(profile->v[k]) * dj;
      rows[1][axis] = dj * I(profile->u[k]) - dk * I(profile->u[j]);
      determinant = determinant + d * rows[2][axis];
    }
    if (minimum(determinant) == 0 || !std::isfinite(magnitude(determinant))) {
      return {};
    }
    return ImplicitField{support.origin, rows, 3, {}, true};
  }
  if (support.kind != SurfaceKind::Cylinder && support.kind != SurfaceKind::Sphere) {
    return {};
  }
  const std::array rows{cofactor(v, w), cofactor(w, u), cofactor(u, v)};
  I determinant;
  for (int axis = 0; axis < 3; ++axis) {
    determinant = determinant + rows[0][axis] * I(u[axis]);
  }
  if (minimum(determinant) == 0 || !std::isfinite(magnitude(determinant))) {
    return {};
  }
  // Evaluate the implicit equation in cofactor coordinates without
  // dividing by the frame determinant.
  return ImplicitField{support.origin,
                       rows,
                       support.kind == SurfaceKind::Cylinder ? 2 : 3,
                       I(0) - determinant * determinant};
}
}  // namespace

bool detail::prove_planar_quadric_section_rim(const Curve &curve,
                                             const Edge &trim,
                                             const Surface &plane,
                                             const Surface &quadric,
                                             double distance,
                                             size_t &work)
try {
  if (curve.kind != CurveKind::BSpline || !curve.spline || plane.kind != SurfaceKind::Plane ||
      !detail::regular_quadric_kind(quadric.kind) || !(distance > 0) || !std::isfinite(distance))
  {
    return false;
  }
  const RationalBSplineCurve &spline = *curve.spline;
  const int degree = spline.degree;
  const auto domain = spline_domain(spline);
  const auto field = make_implicit_field(quadric);
  const auto [start, end] = std::minmax(trim.start, trim.end);
  if (!field || !domain || !(domain->min <= start && start < end && end <= domain->max) ||
      degree < 1 || degree > 8)
  {
    return false;
  }
  const size_t count = size_t(degree + 1);
  if (spline.poles.size() != count || spline.weights.size() != count ||
      spline.knots.size() != 2 * count ||
      !std::all_of(spline.knots.begin(), spline.knots.begin() + count,
                   [&](double t) { return t == domain->min; }) ||
      !std::all_of(spline.knots.begin() + count, spline.knots.end(),
                   [&](double t) { return t == domain->max; }) ||
      work < count + count * count)
  {
    return false;
  }
  work -= count + count * count;

  // Take the convex hull of the homogeneous Bernstein residual coefficients.
  // This preserves the cancellation in the original rational section instead
  // of subtracting two loose, separately evaluated radial ranges.
  std::array<std::array<I, 3>, 9> controls{};
  long double smallest_weight = infinity;
  for (size_t i = 0; i < count; ++i) {
    const double weight = spline.weights[i];
    if (!(weight > 0) || !std::isfinite(weight) ||
        detail::exact::line_plane_sign(plane, {0, CurveKind::Line, spline.poles[i]}, 0) != 0)
    {
      return false;
    }
    smallest_weight = std::min(smallest_weight, (long double)weight);
    for (int row = 0; row < field->dimensions; ++row) {
      for (int axis = 0; axis < 3; ++axis) {
        controls[i][row] = controls[i][row] +
                           field->rows[row][axis] *
                               (I(spline.poles[i][axis]) - I(quadric.origin[axis]));
      }
      controls[i][row] = controls[i][row] * I(weight);
    }
  }
  const auto binomial = [](int n, int k) {
    int result = 1;
    for (int i = 1; i <= k; ++i) {
      result = result * (n - k + i) / i;
    }
    return result;
  };
  std::array<I, 17> residual{};
  for (int i = 0; i <= degree; ++i) {
    for (int j = 0; j <= degree; ++j) {
      I product = field->constant * I(spline.weights[i]) * I(spline.weights[j]);
      for (int row = 0; row < field->dimensions; ++row) {
        product = product + controls[i][row] * controls[j][row];
      }
      const I factor = divide(I(binomial(degree, i) * binomial(degree, j)),
                              I(binomial(2 * degree, i + j)));
      residual[i + j] = residual[i + j] + factor * product;
    }
  }
  long double largest = 0;
  for (int i = 0; i <= 2 * degree; ++i) {
    largest = std::max(largest, magnitude(residual[i]));
  }
  const long double error = divide(I(largest), I(smallest_weight) * I(smallest_weight)).hi;

  auto directions = std::array{plane.u, plane.v};
  const Vec3 middle = evaluate(curve, std::midpoint(start, end));
  const auto rate = [&](Vec3 direction) {
    P sample = point(middle);
    for (int axis = 0; axis < 3; ++axis) {
      sample[axis].c[1] = I(direction[axis]);
    }
    return minimum(field->evaluate(sample)[1]) / length(direction);
  };
  if (rate(directions[0]) < rate(directions[1])) {
    std::swap(directions[0], directions[1]);
  }
  const auto normal = cofactor(plane.u, plane.v);
  for (const Vec3 direction : directions) {
    const double width = distance / (2 * length(direction));
    if (!(width > 0) || !std::isfinite(width)) {
      continue;
    }
    std::array<I, 3> transverse;
    for (int axis = 0; axis < 3; ++axis) {
      const int j = (axis + 1) % 3, k = (axis + 2) % 3;
      transverse[axis] = normal[j] * I(direction[k]) - normal[k] * I(direction[j]);
    }
    int orientation = 0;
    bool complete = true;
    std::vector<std::array<double, 2>> pending{{start, end}};
    size_t attempts = std::min<size_t>(1024, work);
    while (!pending.empty()) {
      if (!attempts) {
        complete = false;
        break;
      }
      --work;
      --attempts;
      const auto [lo, hi] = pending.back();
      pending.pop_back();
      try {
        J t;
        t.derivative_order = 1;
        t.c[0] = I(lo, hi);
        t.c[1] = I(1);
        const P rim = curve_jet(curve, t);
        I progress;
        P fiber = rim;
        for (int axis = 0; axis < 3; ++axis) {
          fiber[axis].c[0] = fiber[axis].c[0] + I(-width, width) * I(direction[axis]);
          fiber[axis].c[1] = I(direction[axis]);
          progress = progress + transverse[axis] * rim[axis].c[1];
        }
        const I slope = field->evaluate(fiber)[1];
        // The two fiber endpoints lie on opposite sides of the quadric,
        // and a strict slope gives one continuously ordered root between them.
        if (minimum(progress) > 0 && error < (I(minimum(slope)) * I(width)).lo) {
          const int sign = progress.lo > 0 ? 1 : -1;
          if (orientation && orientation != sign) {
            complete = false;
            break;
          }
          orientation = sign;
          continue;
        }
      }
      catch (const Unresolved &) {
        // Bisect when a wider rational interval loses its positive weight bound.
      }
      const double mid = std::midpoint(lo, hi);
      if (!(lo < mid && mid < hi)) {
        complete = false;
        break;
      }
      pending.push_back({mid, hi});
      pending.push_back({lo, mid});
    }
    if (complete) {
      return true;
    }
  }
  return false;
}
catch (const Unresolved &) {
  return false;
}

bool detail::prove_cylinder_section_endpoint(const Surface &plane,
                                             const Surface &cylinder,
                                             Vec3 anchor,
                                             double angle,
                                             double tolerance)
try {
  if (plane.kind != SurfaceKind::Plane || cylinder.kind != SurfaceKind::Cylinder ||
      !(tolerance > 0) || !std::isfinite(tolerance) || !std::isfinite(angle))
  {
    return false;
  }
  const auto chart = enclose_quadric_chart(
      cylinder, {anchor, anchor}, {{angle - .125, -1}, {angle + .125, 1}});
  if (!chart || angle < chart->min[0] || chart->max[0] < angle) {
    return false;
  }
  // Move from the native endpoint to the original cylinder at its own
  // radial phase, then along that generator to the plane. Bounding a small
  // displacement avoids subtracting the large coefficients of the section.
  const std::array frame{cylinder.u, cylinder.v, cylinder.w};
  const std::array rows{cofactor(frame[1], frame[2]), cofactor(frame[2], frame[0])};
  std::array<I, 2> radial;
  I determinant;
  for (int axis = 0; axis < 3; ++axis) {
    determinant = determinant + rows[0][axis] * I(frame[0][axis]);
    const I offset = I(anchor[axis]) - I(cylinder.origin[axis]);
    for (int component = 0; component < 2; ++component) {
      radial[component] = radial[component] + rows[component][axis] * offset;
    }
  }
  I squared;
  for (I &coordinate : radial) {
    coordinate = divide(coordinate, determinant);
    const long double low = minimum(coordinate), high = magnitude(coordinate);
    squared = squared + outward(low * low, high * high);
  }
  if (!(squared.lo > 0)) {
    return false;
  }
  const I scale = divide(I(1), outward(std::sqrt(squared.lo), std::sqrt(squared.hi))) - I(1);
  const auto normal = cofactor(plane.u, plane.v);
  std::array<I, 3> movement;
  I plane_value, along_axis;
  for (int axis = 0; axis < 3; ++axis) {
    movement[axis] = scale * (I(frame[0][axis]) * radial[0] + I(frame[1][axis]) * radial[1]);
    plane_value = plane_value +
                  normal[axis] * (I(anchor[axis]) - I(plane.origin[axis]) + movement[axis]);
    along_axis = along_axis + normal[axis] * I(frame[2][axis]);
  }
  const I travel = divide(I(0) - plane_value, along_axis);
  I distance_squared;
  for (int axis = 0; axis < 3; ++axis) {
    const long double width = magnitude(movement[axis] + I(frame[2][axis]) * travel);
    distance_squared = distance_squared + I(width) * I(width);
  }
  return distance_squared.hi <= (I(tolerance) * I(tolerance)).lo;
}
catch (const Unresolved &) {
  return false;
}

/** Cancel homogeneous terms before enclosing the residual at the box center.
 * Small residuals through a shallow junction can be lost when independently
 * rounded positions are subtracted and then multiplied by the inverse Jacobian. */
static std::optional<std::array<I, 4>> exact_spline_plane_junction_residual(
    const std::array<SurfacePatch, 2> &patches,
    const Surface &plane,
    const std::array<long double, 4> &center)
try {
  if (plane.kind != SurfaceKind::Plane || patches[0].support.kind != SurfaceKind::BSpline ||
      patches[1].support.kind != SurfaceKind::BSpline ||
      std::ranges::any_of(center, [](long double value) { return double(value) != value; }))
  {
    return {};
  }
  using namespace detail::exact;
  const auto visit = [] {};
  const auto a = detail::exact_spline_chart_point(
      *patches[0].support.spline, {double(center[0]), double(center[1]), 0}, visit);
  const auto b = detail::exact_spline_chart_point(
      *patches[1].support.spline, {double(center[2]), double(center[3]), 0}, visit);
  if (!a || !b) {
    return {};
  }
  const auto interval = [](const Expansion &terms) {
    I value;
    for (const long double term : terms) {
      value = value + I(term);
    }
    return value;
  };
  const I weight_a = interval((*a)[3]), weight_b = interval((*b)[3]);
  if (!(weight_a.lo > 0 && weight_b.lo > 0)) {
    return {};
  }
  std::array<I, 4> result;
  for (int axis = 0; axis < 3; ++axis) {
    Expansion difference{0};
    for (const long double term : (*b)[3]) {
      if (!accumulate_scaled(difference, (*a)[axis], term)) {
        return {};
      }
    }
    for (const long double term : (*a)[3]) {
      if (!accumulate_scaled(difference, (*b)[axis], -term)) {
        return {};
      }
    }
    result[axis] = divide(interval(difference), weight_a * weight_b);
  }
  result[3] = divide(interval(detail::exact_plane_height(plane, visit)(*a)), weight_a);
  return result;
}
catch (const std::runtime_error &) {
  return {};
}

using JunctionJacobian = std::array<std::array<I, 4>, 4>;
using JunctionMatrix = std::array<std::array<long double, 4>, 4>;

static std::optional<JunctionMatrix> junction_midpoint_inverse(const JunctionJacobian &gradient)
{
  std::array<std::array<long double, 8>, 4> augmented{};
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      augmented[row][col] = std::midpoint(gradient[row][col].lo, gradient[row][col].hi);
    }
    augmented[row][row + 4] = 1;
  }
  for (int col = 0; col < 4; ++col) {
    int pivot = col;
    for (int row = col + 1; row < 4; ++row) {
      if (std::abs(augmented[row][col]) > std::abs(augmented[pivot][col])) {
        pivot = row;
      }
    }
    if (!std::isfinite(augmented[pivot][col]) || augmented[pivot][col] == 0) {
      return {};
    }
    std::swap(augmented[col], augmented[pivot]);
    const long double diagonal = augmented[col][col];
    for (long double &value : augmented[col]) {
      value /= diagonal;
    }
    for (int row = 0; row < 4; ++row) {
      if (row == col) {
        continue;
      }
      const long double multiplier = augmented[row][col];
      for (int k = 0; k < 8; ++k) {
        augmented[row][k] -= multiplier * augmented[col][k];
      }
    }
  }
  JunctionMatrix inverse;
  for (int row = 0; row < 4; ++row) {
    std::copy(augmented[row].begin() + 4, augmented[row].end(), inverse[row].begin());
  }
  return inverse;
}

std::optional<SurfaceJunction> bound_surface_junction(
    const std::array<SurfacePatch, 2> &patches, const Surface &constraint)
try {
  const auto implicit = make_implicit_field(constraint);
  if (!implicit) {
    return {};
  }
  for (const SurfacePatch &patch : patches) {
    const Surface &support = patch.support;
    if (support.kind == SurfaceKind::BSpline &&
        (!support.spline || support.spline->u_degree > 32 || support.spline->v_degree > 32))
    {
      return {};
    }
  }

  using Vector = std::array<I, 4>;
  const bool spline_plane = constraint.kind == SurfaceKind::Plane &&
                            patches[0].support.kind == SurfaceKind::BSpline &&
                            patches[1].support.kind == SurfaceKind::BSpline;
  Vector ranges, offsets;
  std::array<long double, 4> centers, radii;
  for (int axis = 0; axis < 4; ++axis) {
    const SurfaceDomain &domain = patches[axis / 2].domain;
    const long double lo = domain.min[axis % 2], hi = domain.max[axis % 2];
    if (!std::isfinite(lo) || !std::isfinite(hi) || !(lo < hi)) {
      return {};
    }
    ranges[axis] = {lo, hi};
    centers[axis] = std::midpoint(lo, hi);
    if (spline_plane) {
      const double center = double(centers[axis]);
      if (lo < center && center < hi) {
        centers[axis] = center;
      }
    }
    offsets[axis] = ranges[axis] - I(centers[axis]);
    radii[axis] = std::min((I(centers[axis]) - I(lo)).lo, (I(hi) - I(centers[axis])).lo);
  }
  const auto jet = [&](int side, int derivative) {
    P uv;
    for (int axis = 0; axis < 2; ++axis) {
      const int coordinate = 2 * side + axis;
      uv[axis].derivative_order = derivative < 0 ? 0 : 1;
      uv[axis].c[0] = derivative < 0 ? I(centers[coordinate]) : ranges[coordinate];
      if (coordinate == derivative) {
        uv[axis].c[1] = I(1);
      }
    }
    const SurfacePatch &patch = patches[side];
    return surface_jet(patch.support, uv, patch.profile, patch.other_profile,
                       spline_plane, spline_plane);
  };
  Vector residual;
  if (const auto exact = exact_spline_plane_junction_residual(patches, constraint, centers)) {
    residual = *exact;
  }
  else {
    const P first = jet(0, -1), second = jet(1, -1);
    for (int axis = 0; axis < 3; ++axis) {
      residual[axis] = first[axis].c[0] - second[axis].c[0];
    }
    residual[3] = implicit->evaluate(first)[0];
  }
  JunctionJacobian gradient;
  for (int col = 0; col < 4; ++col) {
    const P derivative = jet(col / 2, col);
    for (int row = 0; row < 3; ++row) {
      gradient[row][col] = col < 2 ? derivative[row].c[1] : I(0) - derivative[row].c[1];
    }
    gradient[3][col] = col < 2 ? implicit->evaluate(derivative)[1] : I(0);
  }
  // The midpoint inverse is just a preconditioner. The interval contraction
  // below checks it against the complete Jacobian over both chart boxes.
  const auto inverse = junction_midpoint_inverse(gradient);
  if (!inverse) {
    return {};
  }

  SurfaceJunction result;
  P enclosed_uv;
  for (int row = 0; row < 4; ++row) {
    I image(centers[row]), derivative_bound;
    for (int col = 0; col < 4; ++col) {
      image = image - I((*inverse)[row][col]) * residual[col];
      I factor(row == col ? 1 : 0);
      for (int k = 0; k < 4; ++k) {
        factor = factor - I((*inverse)[row][k]) * gradient[k][col];
      }
      image = image + factor * offsets[col];
      derivative_bound = derivative_bound + I(magnitude(factor)) * I(magnitude(offsets[col]));
    }
    if (!(ranges[row].lo < image.lo && image.hi < ranges[row].hi &&
          derivative_bound.hi < radii[row]))
    {
      return {};
    }
    result.enclosure[row / 2].min[row % 2] = std::nextafter(double(image.lo), -double(infinity));
    result.enclosure[row / 2].max[row % 2] = std::nextafter(double(image.hi), double(infinity));
    if (row < 2) {
      enclosed_uv[row].derivative_order = 0;
      enclosed_uv[row].c[0] = image;
    }
  }
  const SurfacePatch &patch = patches[0];
  const P position = surface_jet(patch.support, enclosed_uv, patch.profile, patch.other_profile,
                                 spline_plane, spline_plane);
  I radius;
  for (int axis = 0; axis < 3; ++axis) {
    const I range = position[axis].c[0];
    result.position[axis] = double(std::midpoint(range.lo, range.hi));
    radius = radius + I(magnitude(range - I(result.position[axis])));
  }
  result.radius = std::nextafter(double(radius.hi), double(infinity));
  if (!std::isfinite(result.radius)) {
    return {};
  }
  return result;
}
catch (const Unresolved &) {
  return {};
}

std::optional<SurfaceJunction> detail::locate_spline_plane_junction(
    const std::array<SurfacePatch, 2> &patches,
    const Surface &plane,
    const std::array<SurfaceUV, 2> &seeds,
    const double max_radius,
    size_t &work)
try {
  if (plane.kind != SurfaceKind::Plane || !std::isfinite(max_radius) || max_radius <= 0) {
    return {};
  }
  for (const auto &patch : patches) {
    if (patch.support.kind != SurfaceKind::BSpline || !patch.support.spline ||
        patch.support.spline->u_degree > 32 || patch.support.spline->v_degree > 32)
    {
      return {};
    }
  }
  const size_t cost = 1 + patches[0].support.spline->poles.size() +
                      patches[1].support.spline->poles.size();
  std::array<long double, 4> center{seeds[0][0], seeds[0][1], seeds[1][0], seeds[1][1]};
  const Vec3 normal = cross(plane.u, plane.v);
  for (int step = 0; step < 8; ++step) {
    for (int axis = 0; axis < 4; ++axis) {
      const auto &domain = patches[axis / 2].domain;
      if (!(domain.min[axis % 2] < center[axis] && center[axis] < domain.max[axis % 2])) {
        return {};
      }
    }
    if (work < cost) {
      return {};
    }
    work -= cost;
    const auto residual = exact_spline_plane_junction_residual(patches, plane, center);
    const auto first = evaluate_spline(*patches[0].support.spline, center[0], center[1]);
    const auto second = evaluate_spline(*patches[1].support.spline, center[2], center[3]);
    if (!residual || !first || !second) {
      return {};
    }
    const std::array columns{
        first->u_derivative, first->v_derivative, second->u_derivative, second->v_derivative};
    JunctionJacobian gradient;
    for (int col = 0; col < 4; ++col) {
      for (int row = 0; row < 3; ++row) {
        gradient[row][col] = I(col < 2 ? columns[col][row] : -columns[col][row]);
      }
      gradient[3][col] = I(col < 2 ? dot(normal, columns[col]) : 0);
    }
    const auto inverse = junction_midpoint_inverse(gradient);
    if (!inverse) {
      return {};
    }
    std::array<long double, 4> next;
    for (int row = 0; row < 4; ++row) {
      long double correction = 0;
      for (int col = 0; col < 4; ++col) {
        const I interval = (*residual)[col];
        correction += (*inverse)[row][col] * std::midpoint(interval.lo, interval.hi);
      }
      next[row] = double(center[row] - correction);
    }
    if (next != center && step < 2) {
      center = next;
      continue;
    }

    // The iteration only supplies a seed. Accept it only after a proof on
    // the original supports with a strict interval contraction.
    for (const int ulps : {256, 4096, 16384}) {
      if (work < cost) {
        return {};
      }
      auto local = patches;
      bool interior = true;
      for (int axis = 0; axis < 4; ++axis) {
        const double x = next[axis];
        const double padding = ulps * std::numeric_limits<double>::epsilon() *
                               std::max(1., std::abs(x));
        auto &domain = local[axis / 2].domain;
        domain.min[axis % 2] = std::max(domain.min[axis % 2], x - padding);
        domain.max[axis % 2] = std::min(domain.max[axis % 2], x + padding);
        interior &= domain.min[axis % 2] < x && x < domain.max[axis % 2];
      }
      if (!interior) {
        return {};
      }
      work -= cost;
      const auto junction = bound_surface_junction(local, plane);
      if (junction && junction->radius <= max_radius) {
        return junction;
      }
    }
    if (next == center) {
      return {};
    }
    center = next;
  }
  return {};
}
catch (const Unresolved &) {
  return {};
}

namespace {
using PatchField = std::array<I, 3>;

struct SplineJetKey {
  std::shared_ptr<const RationalBSplineSurface> spline;
  std::array<double, 4> domain;
  int derivative, side;
  bool center_differences, center_origin, continue_spans;
  bool operator==(const SplineJetKey &) const = default;
};
struct SplineJetHash {
  size_t operator()(const SplineJetKey &key) const
  {
    size_t hash = std::hash<const RationalBSplineSurface *>{}(key.spline.get());
    const auto add = [&](size_t value) {
      hash ^= value + size_t(0x9e3779b97f4a7c15ULL) + (hash << 6) + (hash >> 2);
    };
    for (const double limit : key.domain) {
      add(std::hash<double>{}(limit));
    }
    add(key.derivative + 1);
    add(key.side);
    add(key.center_differences);
    add(key.center_origin);
    add(key.continue_spans);
    return hash;
  }
};
// Sibling search boxes often share the same rectangle on one operand.
// Reuse complete interval fields only within the same native solve.
using SplineJetCache = std::unordered_map<SplineJetKey, PatchField, SplineJetHash>;
thread_local SplineJetCache *spline_jet_cache = nullptr;
constexpr size_t max_spline_jet_entries = 32768;

struct ArcFitScale {
  int coordinate;
  I residual_to_position;
  std::array<I, 4> derivatives;
  bool bound_fit_error = false;
};
SurfacePatchIntersection bound_surface_patch(const std::array<SurfacePatch, 2> &patches,
                                             ArcFitScale *fit_scale = nullptr,
                                             const Curve *trim_map = nullptr,
                                             const Curve *spatial_trim = nullptr,
                                             const Surface *projection_plane = nullptr,
                                             int dropped_axis = -1,
                                             bool anchored_root = false)
{
  // Preserve exact constant coordinates on saved affine trims. An interval
  // spline evaluation can otherwise widen them across an owner knot.
  std::optional<Curve> affine_map;
  if (trim_map && trim_map->kind == CurveKind::BSpline) {
    affine_map = detail::exact_affine_rim_map(*trim_map);
    if (affine_map) {
      trim_map = &*affine_map;
    }
  }
  const std::array domains{patches[0].domain, patches[1].domain};
  SurfacePatchIntersection result{SurfacePatchStatus::Unresolved, domains, std::nullopt};
  std::array<I, 4> ranges, displacements;
  std::array<long double, 4> centers, inner_radii;
  int fixed = -1;
  for (int k = 0; k < 4; ++k) {
    const double lower = domains[k / 2].min[k % 2], upper = domains[k / 2].max[k % 2];
    if (!std::isfinite(lower) || !std::isfinite(upper) || lower > upper) {
      return result;
    }
    if (lower == upper) {
      if (fixed >= 0) {
        return result;
      }
      fixed = k;
    }
    ranges[k] = {lower, upper};
    centers[k] = std::midpoint((long double)lower, (long double)upper);
    displacements[k] = lower == upper ? I(0) : ranges[k] - I(centers[k]);
    inner_radii[k] = std::min((I(centers[k]) - I(lower)).lo, (I(upper) - I(centers[k])).lo);
  }
  for (const SurfacePatch &patch : patches) {
    const auto &s = patch.support;
    if (s.kind == SurfaceKind::BSpline &&
        (!s.spline || s.spline->u_degree > 32 || s.spline->v_degree > 32))
    {
      return result;
    }
  }

  const bool support_pair = !trim_map && !spatial_trim;
  const SurfaceKind first_kind = patches[0].support.kind, second_kind = patches[1].support.kind;
  const bool two_splines = first_kind == SurfaceKind::BSpline && second_kind == SurfaceKind::BSpline;
  const bool spline_and_plane = (first_kind == SurfaceKind::BSpline &&
                                 second_kind == SurfaceKind::Plane) ||
                                (first_kind == SurfaceKind::Plane &&
                                 second_kind == SurfaceKind::BSpline);
  const bool spline_and_line = first_kind == SurfaceKind::Extrusion &&
                               second_kind == SurfaceKind::BSpline && patches[0].profile &&
                               patches[0].profile->kind == CurveKind::Line && fixed == 1;
  const bool center_rational_origin = two_splines || spline_and_plane || spline_and_line;
  const bool center_spline_differences = two_splines || spline_and_plane ||
                                        (support_pair &&
                                         (first_kind == SurfaceKind::Cone ||
                                          second_kind == SurfaceKind::Cone));
  try {
    std::optional<PatchField> stored_trim_center;
    const auto jet = [&](int side, int derivative) {
      const auto &patch = patches[side];
      std::optional<SplineJetKey> key;
      // A trim or projection changes only the first operand. Sibling root
      // boxes can reuse the unchanged spline field on the target chart.
      if ((side == 1 || (support_pair && !projection_plane)) && spline_jet_cache &&
          patch.support.kind == SurfaceKind::BSpline && patch.support.spline)
      {
        key.emplace(SplineJetKey{patch.support.spline,
                                 {patch.domain.min[0], patch.domain.min[1],
                                  patch.domain.max[0], patch.domain.max[1]},
                                 derivative, side, center_spline_differences,
                                 center_rational_origin, patch.continue_boundary_spans});
        const auto found = spline_jet_cache->find(*key);
        if (found != spline_jet_cache->end()) {
          return found->second;
        }
      }
      P uv;
      for (int j = 0; j < 2; ++j) {
        const int k = 2 * side + j;
        /* Patch bounds use only the center position and first partial derivatives. */
        uv[j].derivative_order = derivative < 0 ? 0 : 1;
        uv[j].c[0] = derivative < 0 ? I(centers[k]) : ranges[k];
        if (k == derivative) {
          uv[j].c[1] = I(1);
        }
      }
      const auto original = spatial_trim && side == 0 ?
                                std::optional(curve_jet(*spatial_trim, uv[0])) :
                                std::nullopt;
      if (trim_map && side == 0) {
        const I parameter = uv[0].c[0];
        uv = curve_jet(*trim_map, uv[0]);
        if (trim_map->kind == CurveKind::Line) {
          for (int j = 0; j < 2; ++j) {
            uv[j].c[0] = affine_uv_bounds(
                trim_map->origin[j], trim_map->u[j], parameter.lo, parameter.hi);
          }
        }
        // The caller has proved trim containment over the whole interval.
        // Intersect with those bounds before choosing a span at a chart edge.
        if (patch.support.kind == SurfaceKind::BSpline) {
          const auto &spline = *patch.support.spline;
          uv[0].c[0].lo = std::max(uv[0].c[0].lo, (long double)spline.u_knots[spline.u_degree]);
          uv[0].c[0].hi = std::min(uv[0].c[0].hi, (long double)spline.u_knots[spline.u_count]);
          uv[1].c[0].lo = std::max(uv[1].c[0].lo, (long double)spline.v_knots[spline.v_degree]);
          uv[1].c[0].hi = std::min(uv[1].c[0].hi, (long double)spline.v_knots[spline.v_count]);
        }
      }
      P value = derivative >= 0 && !patch.continue_boundary_spans &&
                        patch.support.kind == SurfaceKind::BSpline ?
                    spline_patch_jet(*patch.support.spline, uv, center_spline_differences,
                                     center_rational_origin) :
                    surface_jet(patch.support, uv, patch.profile, patch.other_profile,
                                center_spline_differences, center_rational_origin,
                                patch.continue_boundary_spans);
      if (projection_plane && side == 0) {
        const Surface &plane = *projection_plane;
        const auto normal = cofactor(plane.u, plane.v);
        const int order = derivative < 0 ? 0 : 1;
        I height;
        for (int axis = 0; axis < 3; ++axis) {
          if (axis != dropped_axis) {
            height = height + normal[axis] *
                                (value[axis].c[order] - I(order == 0 ? plane.origin[axis] : 0));
          }
        }
        const I lifted = I(order == 0 ? plane.origin[dropped_axis] : 0) -
                         divide(height, normal[dropped_axis]);
        I &original = value[dropped_axis].c[order];
        original = {std::min(original.lo, lifted.lo), std::max(original.hi, lifted.hi)};
      }
      PatchField field;
      if (original && derivative < 0) {
        stored_trim_center.emplace();
      }
      for (int j = 0; j < 3; ++j) {
        const int order = derivative < 0 ? 0 : 1;
        I v = value[j].c[order];
        if (original) {
          const I spatial = (*original)[j].c[order];
          if (!std::isfinite(spatial.lo) || !std::isfinite(spatial.hi) || spatial.lo > spatial.hi) {
            throw Unresolved{};
          }
          if (derivative < 0) {
            (*stored_trim_center)[j] = spatial;
          }
          else {
            // Derivatives of every interpolation stay in this hull.
            v = {std::min(v.lo, spatial.lo), std::max(v.hi, spatial.hi)};
          }
        }
        if (!std::isfinite(v.lo) || !std::isfinite(v.hi) || v.lo > v.hi) {
          throw Unresolved{};
        }
        field[j] = side == 0 ? v : I(0) - v;
      }
      if (key && spline_jet_cache->size() < max_spline_jet_entries) {
        spline_jet_cache->emplace(std::move(*key), field);
      }
      return field;
    };
    const PatchField a = jet(0, -1), b = jet(1, -1);
    const PatchField residual{a[0] + b[0], a[1] + b[1], a[2] + b[2]};
    std::optional<PatchField> stored_trim_residual;
    if (stored_trim_center) {
      stored_trim_residual = PatchField{(*stored_trim_center)[0] + b[0],
                                       (*stored_trim_center)[1] + b[1],
                                       (*stored_trim_center)[2] + b[2]};
    }
    const auto partial = [&](int coordinate) {
      // For a fixed-coordinate root, this column has zero displacement and
      // is excluded from the correction matrix. Arc fitting can still use it.
      return coordinate == fixed && !fit_scale ? PatchField{} : jet(coordinate / 2, coordinate);
    };
    const std::array derivatives{partial(0), partial(1), partial(2), partial(3)};
    for (int row = 0; row < 3; ++row) {
      I field = residual[row];
      if (stored_trim_residual) {
        const I stored = (*stored_trim_residual)[row];
        field = {std::min(field.lo, stored.lo), std::max(field.hi, stored.hi)};
      }
      for (int k = 0; k < 4; ++k) {
        field = field + derivatives[k][row] * displacements[k];
      }
      if (!std::isfinite(field.lo) || !std::isfinite(field.hi)) {
        throw Unresolved{};
      }
      if (minimum(field) > 0) {
        result.status = SurfacePatchStatus::Empty;
        return result;
      }
    }

    for (int free = 0; free < 4; ++free) {
      if ((fixed >= 0 && free != fixed) || (fit_scale && free != fit_scale->coordinate)) {
        continue;
      }
      std::array<int, 3> dependent;
      std::array<Vec3, 3> columns;
      for (int k = 0, j = 0; k < 4; ++k) {
        if (k == free) {
          continue;
        }
        dependent[j] = k;
        for (int row = 0; row < 3; ++row) {
          const I gradient = derivatives[k][row];
          columns[j][row] = double(std::midpoint(gradient.lo, gradient.hi));
        }
        ++j;
      }
      const std::array rows{cross(columns[1], columns[2]),
                            cross(columns[2], columns[0]),
                            cross(columns[0], columns[1])};
      const double determinant = dot(columns[0], rows[0]);
      if (!std::isfinite(determinant) || determinant == 0) {
        continue;
      }
      bool enclosed = true, contractive = true;
      I residual_scale, contraction_norm;
      std::array<I, 3> forcing, residual_norms;
      std::array<std::array<I, 3>, 3> jacobian;
      for (int row = 0; row < 3; ++row) {
        const int output = dependent[row];
        const Vec3 inverse = rows[row] / determinant;
        const auto correction = [&](const PatchField &value) {
          return I(0) - I(inverse[0]) * value[0] - I(inverse[1]) * value[1] -
                 I(inverse[2]) * value[2];
        };
        I image = correction(residual);
        if (stored_trim_residual) {
          // One interpolation weight applies to the whole displacement vector.
          // Transform both endpoints before enclosing all their interpolations.
          const I stored = correction(*stored_trim_residual);
          image = {std::min(image.lo, stored.lo), std::max(image.hi, stored.hi)};
        }
        I free_rate, contraction;
        for (int j = 0; j < 3; ++j) {
          free_rate = free_rate - I(inverse[j]) * derivatives[free][j];
        }
        image = image + free_rate * displacements[free];
        forcing[row] = free_rate;
        for (int j = 0; j < 3; ++j) {
          const int input = dependent[j];
          I factor(row == j ? 1 : 0);
          for (int k = 0; k < 3; ++k) {
            factor = factor - I(inverse[k]) * derivatives[input][k];
          }
          image = image + factor * displacements[input];
          jacobian[row][j] = factor;
          contraction = contraction + I(magnitude(factor)) * I(magnitude(displacements[input]));
        }

        // All roots are fixed points of this correction. An image strictly
        // inside the original box and a scaled derivative norm below one
        // give existence and uniqueness in every fixed-parameter slice.
        auto &domain = result.enclosure[output / 2];
        const int axis = output % 2;
        const I position = I(centers[output]) + image;
        if (!std::isfinite(position.lo) || !std::isfinite(position.hi)) {
          throw Unresolved{};
        }
        if (position.lo > domain.max[axis] || position.hi < domain.min[axis]) {
          result.status = SurfacePatchStatus::Empty;
          return result;
        }
        const double lower = std::max(domain.min[axis],
                                      std::nextafter(double(position.lo), -INFINITY));
        const double upper = std::min(domain.max[axis],
                                      std::nextafter(double(position.hi), INFINITY));
        if (lower < upper) {
          domain.min[axis] = lower;
          domain.max[axis] = upper;
        }
        contractive &= contraction.hi < inner_radii[output];
        enclosed &= position.lo > ranges[output].lo && position.hi < ranges[output].hi &&
                    contraction.hi < inner_radii[output];

        if (fit_scale && enclosed) {
          if (fit_scale->bound_fit_error) {
            for (int j = 0; j < 3; ++j) {
              residual_norms[row] = residual_norms[row] + I(std::abs(inverse[j]));
            }
            residual_scale.hi = std::max(
                residual_scale.hi, divide(residual_norms[row], I(inner_radii[output])).hi);
          }
          contraction_norm.hi = std::max(contraction_norm.hi,
                                         divide(contraction, I(inner_radii[output])).hi);
        }
      }
      if (anchored_root && fixed >= 0 && contractive) {
        // Existence is already proved. The strict derivative contraction
        // excludes another root, even if the known point is on the rim.
        result.status = SurfacePatchStatus::UniqueRoot;
        return result;
      }
      if (enclosed) {
        if (fit_scale) {
          const I contraction_gap = I(1) - I(contraction_norm.hi);
          if (fit_scale->bound_fit_error) {
            // For a unit spatial residual, start with the scaled contraction
            // bound. Tighten each coordinate using its own correction row.
            // A very thin chart direction should not inflate error wherever
            // the correction in that direction cannot affect world position.
            const I initial = divide(I(residual_scale.hi), contraction_gap);
            std::array<I, 3> error;
            for (int row = 0; row < 3; ++row) {
              error[row] = I((initial * I(inner_radii[dependent[row]])).hi);
            }
            for (int iteration = 0; iteration < 6; ++iteration) {
              auto next = error;
              for (int row = 0; row < 3; ++row) {
                I bound = residual_norms[row];
                for (int col = 0; col < 3; ++col) {
                  bound = bound + I(magnitude(jacobian[row][col])) * error[col];
                }
                next[row] = I(std::min(error[row].hi, bound.hi));
              }
              error = next;
            }
            I position_error;
            for (int row = 0; row < 3; ++row) {
              const int axis = dependent[row];
              if (axis >= 2) {
                continue;
              }
              for (I derivative : derivatives[axis]) {
                position_error = position_error + I(magnitude(derivative)) * error[row];
              }
            }
            fit_scale->residual_to_position = position_error;
          }
          I forcing_scale;
          for (int row = 0; row < 3; ++row) {
            forcing_scale.hi = std::max(
                forcing_scale.hi,
                divide(I(magnitude(forcing[row])), I(inner_radii[dependent[row]])).hi);
          }
          const I velocity_norm = divide(I(forcing_scale.hi), contraction_gap);
          std::array<I, 3> velocity;
          for (int row = 0; row < 3; ++row) {
            const long double cap = (velocity_norm * I(inner_radii[dependent[row]])).hi;
            velocity[row] = {-cap, cap};
          }
          for (int iteration = 0; iteration < 12; ++iteration) {
            auto updated = velocity;
            for (int row = 0; row < 3; ++row) {
              I image = forcing[row];
              for (int col = 0; col < 3; ++col) {
                image = image + jacobian[row][col] * velocity[col];
              }
              updated[row] = {std::max(image.lo, velocity[row].lo),
                              std::min(image.hi, velocity[row].hi)};
              if (updated[row].lo > updated[row].hi)
                throw Unresolved{};
            }
            velocity = updated;
          }
          fit_scale->derivatives[free] = I(1);
          for (int row = 0; row < 3; ++row) {
            fit_scale->derivatives[dependent[row]] = velocity[row];
          }
        }
        result.status = fixed < 0 ? SurfacePatchStatus::RegularArc :
                                    SurfacePatchStatus::UniqueRoot;
        result.coordinate = free;
        return result;
      }
    }
  }
  catch (const Unresolved &) {
  }
  return result;
}

/* Exact signs of the cubic's Bernstein controls relative to the interval.
 * The two interior controls are multiplied by three to avoid rounding the
 * division before testing chart containment. */
bool cubic_controls_in_interval(const Curve &curve, int axis, double low, double high)
{
  using detail::exact::product_sum_sign;
  const auto inside = [&](double bound, int sign) {
    const double a = curve.origin[axis], b = curve.u[axis], c = curve.v[axis], d = curve.w[axis];
    const std::array values{product_sum_sign({{a}, {-bound}}),
                            product_sum_sign({{3, a}, {b}, {-3, bound}}),
                            product_sum_sign({{3, a}, {2, b}, {c}, {-3, bound}}),
                            product_sum_sign({{a}, {b}, {c}, {d}, {-bound}})};
    return std::all_of(values.begin(), values.end(), [sign](const auto &value) {
      return value && sign * *value >= 0;
    });
  };
  return inside(low, 1) && inside(high, -1);
}

I bound_planar_cubic_residual(const Curve &spatial, const Curve &map, const Surface &plane)
{
  const std::array spatial_coefficients{spatial.origin, spatial.u, spatial.v, spatial.w};
  const std::array map_coefficients{map.origin, map.u, map.v, map.w};
  I bound;
  // On [0,1] every power of the parameter is at most one. Sum the
  // absolute residual coefficients to enclose the entire lifted cubic.
  for (int axis = 0; axis < 3; ++axis) {
    for (size_t i = 0; i < spatial_coefficients.size(); ++i) {
      const Vec3 uv = map_coefficients[i];
      const I offset(i == 0 ? plane.origin[axis] : 0.0);
      const I lifted = offset + I(plane.u[axis]) * I(uv.x) + I(plane.v[axis]) * I(uv.y);
      bound = bound + I(magnitude(lifted - I(spatial_coefficients[i][axis])));
    }
  }
  return bound;
}

}  // namespace

bool detail::planar_conic_residual_within(const Curve &spatial,
                                         const Curve &map,
                                         const Surface &plane,
                                         const Edge &trim,
                                         double tolerance)
try {
  const I interval{std::min(trim.start, trim.end), std::max(trim.start, trim.end)};
  const std::array basis{I(1), trig(interval, true), trig(interval, false)};
  const std::array spatial_coefficients{spatial.origin, spatial.u, spatial.v};
  const std::array map_coefficients{map.origin, map.u, map.v};
  I distance_squared;
  for (int axis = 0; axis < 3; ++axis) {
    I residual;
    for (size_t i = 0; i < basis.size(); ++i) {
      const Vec3 uv = map_coefficients[i];
      const I lifted = I(i == 0 ? plane.origin[axis] : 0) + I(plane.u[axis]) * I(uv.x) +
                       I(plane.v[axis]) * I(uv.y);
      residual = residual + (lifted - I(spatial_coefficients[i][axis])) * basis[i];
    }
    const I extent(magnitude(residual));
    distance_squared = distance_squared + extent * extent;
  }
  return distance_squared.hi <= (I(tolerance) * I(tolerance)).lo;
}
catch (const Unresolved &) {
  return false;
}

std::optional<SurfaceDomain> detail::bound_spline_height_band(
    const RationalBSplineSurface &spline, SurfaceDomain chart, double error)
try {
  if (!(error >= 0) || !std::isfinite(error) || spline.u_degree > 32 ||
      spline.v_degree > 32)
  {
    return chart;
  }
  const I accepted(-error, error);
  std::array<long double, 2> centers;
  std::array<I, 2> ranges, displacement;
  P sample;
  for (int axis = 0; axis < 2; ++axis) {
    const double low = chart.min[axis], high = chart.max[axis];
    centers[axis] = std::midpoint((long double)low, (long double)high);
    ranges[axis] = I(low, high);
    displacement[axis] = ranges[axis] - I(centers[axis]);
    sample[axis].derivative_order = 0;
    sample[axis].c[0] = I(centers[axis]);
  }
  const I center = spline_surface_jet(spline, sample[0], sample[1], true, true)[0].c[0];
  std::array<I, 2> rate;
  for (int axis = 0; axis < 2; ++axis) {
    P field;
    for (int k = 0; k < 2; ++k) {
      field[k].derivative_order = 1;
      field[k].c[0] = ranges[k];
      field[k].c[1] = I(k == axis ? 1 : 0);
    }
    rate[axis] = spline_patch_jet(spline, field, true, true)[0].c[1];
  }
  // The derivative enclosure bounds the height difference from the
  // chart center. Solve for either coordinate whose slope excludes zero.
  for (int axis = 0; axis < 2; ++axis) {
    if (minimum(rate[axis]) == 0) {
      continue;
    }
    const I rest = center + rate[1 - axis] * displacement[1 - axis];
    const I contracted = divide(accepted - rest, rate[axis]);
    const long double low = std::max(displacement[axis].lo, contracted.lo);
    const long double high = std::min(displacement[axis].hi, contracted.hi);
    if (low > high) {
      return {};
    }
    displacement[axis] = {low, high};
  }
  for (int axis = 0; axis < 2; ++axis) {
    const I bound = I(centers[axis]) + displacement[axis];
    const double low = std::max(chart.min[axis], std::nextafter(double(bound.lo), -INFINITY));
    const double high = std::min(chart.max[axis], std::nextafter(double(bound.hi), INFINITY));
    if (low < high) {
      chart.min[axis] = low;
      chart.max[axis] = high;
    }
  }
  return chart;
}
catch (const Unresolved &) {
  return chart;
}

SurfacePatchIntersection bound_surface_intersection_patch(
    const std::array<SurfacePatch, 2> &patches)
{
  return bound_surface_patch(patches);
}

std::optional<double> bound_surface_intersection_fit(const std::array<SurfacePatch, 2> &patches,
                                                     const Curve &spatial,
                                                     const std::array<Curve, 2> &maps,
                                                     int coordinate,
                                                     double tolerance,
                                                     size_t &work)
try {
  if (!(tolerance > 0 && std::isfinite(tolerance)) || coordinate < 0 || coordinate >= 4 ||
      spatial.kind != CurveKind::Cubic)
  {
    return {};
  }
  const Curve &free = maps[coordinate / 2];
  const int axis = coordinate % 2;
  if (free.u[axis] == 0 || free.v[axis] != 0 || free.w[axis] != 0) {
    return {};
  }
  for (size_t side = 0; side < patches.size(); ++side) {
    const Curve &map = maps[side];
    if (map.kind != CurveKind::Cubic || !flat(map)) {
      return {};
    }
    const SurfaceDomain &domain = patches[side].domain;
    for (int axis = 0; axis < 2; ++axis) {
      const I a(map.origin[axis]), b(map.u[axis]), c(map.v[axis]), d(map.w[axis]);
      const std::array controls{
          a, a + divide(b, I(3)), a + divide(I(2) * b + c, I(3)), a + b + c + d};
      const auto within = [&](I control) {
        return domain.min[axis] <= control.lo && control.hi <= domain.max[axis];
      };
      if (!std::all_of(controls.begin(), controls.end(), within) &&
          !cubic_controls_in_interval(map, axis, domain.min[axis], domain.max[axis]))
      {
        return {};
      }
    }
  }
  ArcFitScale scale{coordinate, {}, {}, true};
  if (bound_surface_patch(patches, &scale).status != SurfacePatchStatus::RegularArc)
    return {};

  const double map_tolerance = tolerance / 64;
  std::array<I, 2> errors;
  for (size_t side = 0; side < patches.size(); ++side) {
    const SurfacePatch &patch = patches[side];
    if (!work)
      return {};
    if (patch.support.kind == SurfaceKind::Plane) {
      --work;
      errors[side] = bound_planar_cubic_residual(spatial, maps[side], patch.support);
      if (!(errors[side].hi <= map_tolerance))
        return {};
      continue;
    }
    const auto check = check_parameter_curve(spatial,
                                             maps[side],
                                             patch.support,
                                             Edge{},
                                             map_tolerance,
                                             patch.profile,
                                             patch.other_profile,
                                             std::min<size_t>(8192, work));
    work -= std::min(work, std::max<size_t>(1, check.visited));
    if (check.status != ParameterCurveStatus::Verified)
      return {};
    errors[side] = I(std::nextafter(check.max_bound, double(infinity)));
  }
  I error = errors[0] + scale.residual_to_position * (errors[0] + errors[1]);
  if (error.hi > tolerance && work) {
    // Measure the difference of the two lifts at the same parameter.
    // An error shared by both fitted maps does not drive the correction
    // that puts the two surface points on their common intersection.
    --work;
    const auto difference = [&](const J &parameter) {
      const auto lift = [&](int side) {
        const SurfacePatch &patch = patches[side];
        return surface_jet(
            patch.support, curve_jet(maps[side], parameter), patch.profile, patch.other_profile);
      };
      return lift(0) - lift(1);
    };
    J center;
    center.c[0] = I(.5);
    center.c[1] = I(1);
    J range = center;
    range.c[0] = I(0, 1);
    const I residual(bound_taylor_residual(difference(center), difference(range), .5L));
    error = errors[0] + scale.residual_to_position * residual;
  }
  const double upper = std::nextafter(double(error.hi), double(infinity));
  return upper <= tolerance ? std::optional(upper) : std::nullopt;
}
catch (const Unresolved &) {
  return {};
}

namespace {
std::vector<double> uv_spans(const Curve &map, const Edge &edge)
{
  std::vector<double> breaks{std::min(edge.start, edge.end), std::max(edge.start, edge.end)};
  if (map.kind == CurveKind::BSpline) {
    for (double knot : map.spline->knots) {
      if (knot > std::min(edge.start, edge.end) && knot < std::max(edge.start, edge.end))
        breaks.push_back(knot);
    }
  }
  std::sort(breaks.begin(), breaks.end());
  breaks.erase(std::unique(breaks.begin(), breaks.end()), breaks.end());
  return breaks;
}

I projected_uv_derivative(const Curve &map, double lo, double hi, Vec3 axis)
{
  J t;
  t.c[0] = I(lo, hi);
  t.c[1] = I(1);
  const auto p = curve_jet(map, t);
  return I(axis.x) * p[0].c[1] + I(axis.y) * p[1].c[1];
}

bool single_clamped_span(const std::vector<double> &knots,
                         size_t count,
                         int degree,
                         int max_degree = 8);

/** Opposing control hulls certify both open arcs using the same native endpoint. */
bool bezier_endpoint_cones_separate(const Curve &a, const Edge &ea, double t,
                                   const Curve &b, const Edge &eb, double u, size_t &work)
{
  const auto clamped = [](const Curve &curve, const Edge &edge) {
    const auto *spline = curve.spline.get();
    if (curve.kind != CurveKind::BSpline || !spline ||
        !single_clamped_span(spline->knots, spline->poles.size(), spline->degree) ||
        spline->knots.front() != std::min(edge.start, edge.end) ||
        spline->knots.back() != std::max(edge.start, edge.end) || !validate_spline(*spline))
    {
      return static_cast<const RationalBSplineCurve *>(nullptr);
    }
    return spline;
  };
  const auto *first = clamped(a, ea), *second = clamped(b, eb);
  if (!first || !second) {
    return false;
  }
  const size_t ia = t == first->knots.front() ? 0 : first->poles.size() - 1;
  const size_t ib = u == second->knots.front() ? 0 : second->poles.size() - 1;
  const Vec3 joint = first->poles[ia];
  if (joint != second->poles[ib]) {
    return false;
  }

  size_t allowance = std::min(work / 4, size_t(256));
  const auto poles_on_side = [&](const RationalBSplineCurve &spline, size_t endpoint,
                                  Vec3 normal, int expected) {
    for (size_t i = 0; i < spline.poles.size(); ++i) {
      if (i == endpoint) {
        continue;
      }
      if (!work || !allowance) {
        return false;
      }
      --work;
      --allowance;
      const Vec3 p = spline.poles[i];
      const auto sign = detail::exact::product_sum_sign(
          {{normal.x, p.x}, {-normal.x, joint.x}, {normal.y, p.y}, {-normal.y, joint.y}});
      if (sign != expected) {
        return false;
      }
    }
    return true;
  };
  for (size_t i = 0; i < first->poles.size() && allowance; ++i) {
    if (i == ia) {
      continue;
    }
    const Vec3 da = first->poles[i] - joint;
    const double la = length(da);
    if (!(la > 0 && std::isfinite(la))) {
      continue;
    }
    for (size_t j = 0; j < second->poles.size() && allowance; ++j) {
      if (j == ib) {
        continue;
      }
      const Vec3 db = second->poles[j] - joint;
      const double lb = length(db);
      if (!(lb > 0 && std::isfinite(lb))) {
        continue;
      }
      const Vec3 normal = da / la - db / lb;
      if (poles_on_side(*first, ia, normal, 1) && poles_on_side(*second, ib, normal, -1)) {
        return true;
      }
    }
  }
  return false;
}

/** Positive spline weights keep every open span on the same side of a
 * straight border when all of its control points lie strictly on that side.
 * The two clamped ends may instead lie on the border at known shared vertices. */
bool spline_on_one_side_of_uv_line(const Curve &line,
                                   const Edge &line_edge,
                                   const Curve &curve,
                                   const Edge &curve_edge,
                                   size_t &work)
{
  using detail::exact::product_sum_sign;
  if (!curve.spline || curve.spline->poles.empty() ||
      curve.spline->poles.size() > work ||
      curve.spline->poles.size() != curve.spline->weights.size())
  {
    return false;
  }
  const auto &spline = *curve.spline;
  const auto domain = spline_domain(spline);
  const auto [low, high] = std::minmax(curve_edge.start, curve_edge.end);
  const bool clamped_trim = domain && low == domain->min && high == domain->max &&
                            low == spline.knots.front() && high == spline.knots.back();
  const auto known_end = [&](size_t index) {
    if (!clamped_trim || (index != 0 && index + 1 != spline.poles.size())) {
      return false;
    }
    const int end = (index != 0) != (curve_edge.start > curve_edge.end);
    const Id vertex = curve_edge.vertices[end];
    for (int line_end = 0; vertex && line_end < 2; ++line_end) {
      if (line_edge.vertices[line_end] != vertex) {
        continue;
      }
      const double parameter = line_end ? line_edge.end : line_edge.start;
      const Vec3 pole = spline.poles[index];
      return product_sum_sign(
                 {{line.origin.x}, {line.u.x, parameter}, {-pole.x}}) == 0 &&
             product_sum_sign(
                 {{line.origin.y}, {line.u.y, parameter}, {-pole.y}}) == 0 &&
             product_sum_sign(
                 {{line.origin.z}, {line.u.z, parameter}, {-pole.z}}) == 0;
    }
    return false;
  };
  int side = 0;
  for (size_t i = 0; i < spline.poles.size(); ++i) {
    --work;
    const Vec3 point = spline.poles[i];
    const auto sign = product_sum_sign({{line.u.x, point.y},
                                       {-line.u.x, line.origin.y},
                                       {-line.u.y, point.x},
                                       {line.u.y, line.origin.x}});
    if (!(spline.weights[i] > 0) || !std::isfinite(spline.weights[i]) || !sign) {
      return false;
    }
    if (*sign == 0) {
      if (!known_end(i)) {
        return false;
      }
      continue;
    }
    if (side && side != *sign) {
      return false;
    }
    side = *sign;
  }
  return side != 0;
}

bool unequal_uv_ends_separate(const Curve &a,
                              const Edge &ea,
                              int end_a,
                              const Curve &b,
                              const Edge &eb,
                              int end_b,
                              size_t &work) try
{
  const auto visit = [&]() {
    if (!work) throw WorkLimit{};
    --work;
  };
  const auto position = [&](const Curve &curve, double t) -> std::optional<detail::ExactHomogeneousPoint> {
    if (curve.kind != CurveKind::BSpline || !curve.spline) {
      return {};
    }
    const auto &spline = *curve.spline;
    const auto domain = spline_domain(spline);
    if (!domain || t < domain->min || t > domain->max || spline.degree > detail::max_exact_spline_degree) {
      return {};
    }
    const auto first = spline.knots.begin() + spline.degree;
    const auto last = spline.knots.begin() + spline.poles.size() + 1;
    const auto knot = t == domain->max ? std::lower_bound(first, last, t) :
                                        std::upper_bound(first, last, t);
    auto value = detail::exact_spline_homogeneous(spline, knot - spline.knots.begin() - 1, t, visit);
    return value[3].back() > 0 ? std::optional(std::move(value)) : std::nullopt;
  };
  const auto first = position(a, end_a ? ea.end : ea.start);
  const auto second = position(b, end_b ? eb.end : eb.start);
  if (!first || !second) {
    return false;
  }
  const auto goes_away = [&](const Curve &map, const Edge &edge, int endpoint, Vec3 direction) {
    if ((edge.end < edge.start) != (endpoint == 1)) {
      direction = direction * -1;
    }
    const auto &spline = *map.spline;
    const auto &knots = spline.knots;
    const size_t degree = spline.degree, count = spline.poles.size();
    bool ordered = knots[degree] == knots.front() && knots[count] == knots.back();
    for (size_t knot = degree + 1; ordered && knot < count;) {
      visit();
      const size_t first = knot++;
      while (knot < count && knots[first] == knots[knot]) {
        visit();
        ++knot;
      }
      ordered = knot - first == degree;
    }
    // A clamped chain with these knot multiplicities keeps one Bézier
    // control polygon per span. Positive weights preserve strict order.
    for (size_t i = 1; ordered && i < count; ++i) {
      visit();
      const Vec3 p = spline.poles[i - 1], q = spline.poles[i];
      const I delta = I(direction.x) * (I(q.x) - I(p.x)) +
                      I(direction.y) * (I(q.y) - I(p.y));
      ordered = delta.lo > 0;
    }
    if (ordered) {
      return true;
    }
    const auto spans = uv_spans(map, edge);
    for (size_t i = 1; i < spans.size(); ++i) {
      visit();
      if (projected_uv_derivative(map, spans[i - 1], spans[i], direction).lo <= 0) {
        return false;
      }
    }
    return spans.size() > 1;
  };
  for (int axis = 0; axis < 2; ++axis) {
    detail::exact::Expansion gap{0};
    for (long double factor : (*second)[3]) {
      visit();
      if (!detail::exact::accumulate_scaled(gap, (*first)[axis], factor)) return false;
    }
    for (long double factor : (*first)[3]) {
      visit();
      if (!detail::exact::accumulate_scaled(gap, (*second)[axis], -factor)) return false;
    }
    for (double sign : {1., -1.}) {
      if (sign * gap.back() < 0) {
        continue;
      }
      Vec3 axis_direction;
      axis_direction[axis] = sign;
      if (goes_away(a, ea, end_a, axis_direction) && goes_away(b, eb, end_b, axis_direction * -1)) {
        // Opposed monotone arcs occupy disjoint open intervals on this
        // coordinate, with at most their endpoints on a common fence.
        return true;
      }
    }
  }
  return false;
}
catch (const WorkLimit &) {
  return false;
}
catch (const std::runtime_error &) {
  return false;
}

}  // namespace

bool detail::monotone_fitted_uv(const Curve &map, const Edge &edge)
try {
  const auto spans = uv_spans(map, edge);
  const auto *spline = map.kind == CurveKind::BSpline ? map.spline.get() : nullptr;
  bool clamped_bezier = false;
  if (spline && spline->degree > 0 && spline->poles.size() == size_t(spline->degree) + 1) {
    const auto domain = spline_domain(*spline);
    clamped_bezier = domain && domain->min == spline->knots.front() &&
                     domain->max == spline->knots.back() && domain->min <= spans.front() &&
                     spans.back() <= domain->max;
  }
  Vec3 chord = evaluate(map, edge.end) - evaluate(map, edge.start);
  const double scale = std::max(std::abs(chord.x), std::abs(chord.y));
  if (scale > 0 && std::isfinite(scale)) {
    chord = chord / scale;
  }
  // A short arc can turn in both chart coordinates while remaining strictly
  // ordered along its chord. Any fixed projection with a strict derivative
  // sign certifies that the map cannot cross itself.
  for (Vec3 axis : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, chord}) {
    if (clamped_bezier) {
      // For a positive-weight rational Bezier, the projected derivative's
      // numerator is a sum over pole pairs. Each coefficient is a positive
      // multiple of the difference between their projected coordinates.
      // Strict order of adjacent poles therefore proves strict order of the
      // whole curve, independently of a large common offset in its chart.
      bool increasing = true, decreasing = true;
      for (size_t i = 1; i < spline->poles.size(); ++i) {
        const Vec3 a = spline->poles[i - 1], b = spline->poles[i];
        const I step = I(axis.x) * (I(b.x) - I(a.x)) + I(axis.y) * (I(b.y) - I(a.y));
        increasing &= step.lo > 0;
        decreasing &= step.hi < 0;
      }
      if (increasing || decreasing) {
        return true;
      }
    }
    bool positive = true, negative = true;
    for (size_t i = 1; i < spans.size(); ++i) {
      const I slope = projected_uv_derivative(map, spans[i - 1], spans[i], axis);
      positive &= slope.lo > 0;
      negative &= slope.hi < 0;
    }
    if (positive || negative)
      return true;
  }
  return false;
}
catch (const Unresolved &) {
  return false;
}

namespace {

struct ProjectedCurveSpan {
  I parameter, station;
};

using ProjectedCurveJet = std::array<J, 4>;

struct CurveGraphProjection {
  static constexpr int oblique_axis = 3;

  int axis;
  Vec3 direction{};
};

struct ProjectedCurve {
  std::vector<ProjectedCurveSpan> spans;
  std::array<ProjectedCurveJet, 2> ends;
  long double speed = 1;
};

ProjectedCurveJet graph_curve_jet(const Curve &curve,
                                  I parameter,
                                  int degree,
                                  const CurveGraphProjection &projection,
                                  size_t &work)
{
  if (!work) {
    throw WorkLimit{};
  }
  --work;
  J t;
  t.c[0] = parameter;
  t.derivative_order = degree;
  if (degree) {
    t.c[1] = I(1);
  }
  const P jet = curve_jet(curve, t);
  ProjectedCurveJet result{jet[0], jet[1], jet[2], J()};
  if (projection.axis == CurveGraphProjection::oblique_axis) {
    // Project with interval arithmetic without rounding the spline control
    // points into a different coordinate frame.
    J &projected = result.back();
    projected.derivative_order = degree;
    for (int k = 0; k <= degree; ++k) {
      projected.c[k] = I(projection.direction.x) * jet[0].c[k] +
                       I(projection.direction.y) * jet[1].c[k] +
                       I(projection.direction.z) * jet[2].c[k];
    }
  }
  return result;
}

long double graph_distance(const std::array<I, 3> &residual)
{
  I squared;
  for (I component : residual) {
    const I bound(magnitude(component));
    squared = squared + bound * bound;
  }
  return std::nextafter(std::sqrt(squared.hi), infinity);
}

ProjectedCurveSpan curve_graph_span(const Curve &curve,
                                    I parameter,
                                    const CurveGraphProjection &projection,
                                    size_t &work)
{
  const int axis = projection.axis;
  const I a = graph_curve_jet(curve, I(parameter.lo), 0, projection, work)[axis].c[0];
  const I b = graph_curve_jet(curve, I(parameter.hi), 0, projection, work)[axis].c[0];
  return {parameter, {std::min(a.lo, b.lo), std::max(a.hi, b.hi)}};
}

std::optional<ProjectedCurve> project_curve_graph(const Curve &curve,
                                                  const Edge &trim,
                                                  const CurveGraphProjection &projection,
                                                  size_t &work)
{
  const int axis = projection.axis;
  const auto parameters = uv_spans(curve, trim);
  ProjectedCurve projected;
  int direction = 0;
  const auto append = [&](const auto &self, I band, int depth) -> bool {
    const ProjectedCurveJet derivatives = graph_curve_jet(curve, band, 1, projection, work);
    const I d = derivatives[axis].c[1];
    if (minimum(d) == 0) {
      const long double mid = std::midpoint(band.lo, band.hi);
      return !zero(d) && depth < 16 && band.lo < mid && mid < band.hi &&
             self(self, I(band.lo, mid), depth + 1) && self(self, I(mid, band.hi), depth + 1);
    }
    const int sign = d.lo > 0 ? 1 : -1;
    if (direction && direction != sign) {
      return false;
    }
    direction = sign;
    const ProjectedCurveJet begin = graph_curve_jet(curve, I(band.lo), 0, projection, work);
    const ProjectedCurveJet end = graph_curve_jet(curve, I(band.hi), 0, projection, work);
    const I p = begin[axis].c[0], q = end[axis].c[0];
    projected.spans.push_back({band, {std::min(p.lo, q.lo), std::max(p.hi, q.hi)}});
    std::array<I, 3> slopes;
    for (int k = 0; k < 3; ++k) {
      slopes[k] = k == axis ? I(1) : divide(derivatives[k].c[1], d);
    }
    projected.speed = std::max(projected.speed, graph_distance(slopes));
    return true;
  };
  for (size_t i = 1; i < parameters.size(); ++i) {
    if (!append(append, I(parameters[i - 1], parameters[i]), 0)) {
      return {};
    }
  }
  projected.ends[direction > 0 ? 0 : 1] = graph_curve_jet(
      curve, I(parameters.front()), 0, projection, work);
  projected.ends[direction > 0 ? 1 : 0] = graph_curve_jet(
      curve, I(parameters.back()), 0, projection, work);
  std::ranges::sort(projected.spans,
                    [](const auto &a, const auto &b) { return a.station.lo < b.station.lo; });
  return projected;
}

I squared_interval(I value)
{
  return outward(minimum(value) * minimum(value), magnitude(value) * magnitude(value));
}

bool curve_graph_cells_match(const Curve &first,
                             const Curve &second,
                             ProjectedCurveSpan a,
                             ProjectedCurveSpan b,
                             const CurveGraphProjection &projection,
                             double tolerance,
                             size_t &work,
                             int depth)
{
  const int axis = projection.axis;
  const I station(std::max(a.station.lo, b.station.lo), std::min(a.station.hi, b.station.hi));
  if (station.lo > station.hi) {
    return true;
  }
  const auto narrow = [&](const Curve &curve, I &parameter) {
    const I center(std::midpoint(parameter.lo, parameter.hi));
    const I derivative = graph_curve_jet(curve, parameter, 1, projection, work)[axis].c[1];
    const I position = graph_curve_jet(curve, center, 0, projection, work)[axis].c[0];
    // By the mean-value theorem, this retains every parameter that can
    // map into the overlapping station interval.
    const I narrowed = center + divide(station - position, derivative);
    parameter.lo = std::max(parameter.lo, narrowed.lo);
    parameter.hi = std::min(parameter.hi, narrowed.hi);
    return parameter.lo <= parameter.hi;
  };
  if (!narrow(first, a.parameter) || !narrow(second, b.parameter)) {
    return true;
  }
  const ProjectedCurveJet da = graph_curve_jet(first, a.parameter, 3, projection, work);
  const ProjectedCurveJet db = graph_curve_jet(second, b.parameter, 3, projection, work);
  const long double ma = std::midpoint(a.parameter.lo, a.parameter.hi);
  const long double mb = std::midpoint(b.parameter.lo, b.parameter.hi);
  const ProjectedCurveJet pa = graph_curve_jet(first, I(ma), 2, projection, work);
  const ProjectedCurveJet pb = graph_curve_jet(second, I(mb), 2, projection, work);
  const I delta = station - pa[axis].c[0];
  const I offset = pa[axis].c[0] - pb[axis].c[0];
  const I square = squared_interval(delta), offset_squared = squared_interval(offset);
  const I square_change = I(2) * delta * offset + offset_squared;
  const I cube_change = I(3) * (square * offset + delta * offset_squared) +
                        offset_squared * offset;

  // Compare Taylor graphs in one common spatial coordinate. Subtract the
  // coefficients before bounding their contribution, so common curvature
  // does not require two independent chord approximations.
  std::array<I, 3> residual;
  for (int k = 0; k < 3; ++k) {
    if (k == axis) {
      continue;
    }
    const auto quadratic = [&](const ProjectedCurveJet &derivatives) {
      const auto &u = derivatives[axis].c, &v = derivatives[k].c;
      return divide(v[2] * u[1] - v[1] * u[2], u[1] * u[1] * u[1]);
    };
    const auto cubic = [&](const ProjectedCurveJet &derivatives) {
      const auto &u = derivatives[axis].c, &v = derivatives[k].c;
      const I d = u[1], d2 = d * d;
      return divide(v[3] * d2 - I(2) * v[2] * d * u[2] + I(2) * v[1] * u[2] * u[2] -
                        v[1] * d * u[3],
                    d2 * d2 * d);
    };
    const I first_slope = divide(pa[k].c[1], pa[axis].c[1]);
    const I second_slope = divide(pb[k].c[1], pb[axis].c[1]);
    const I first_quad = quadratic(pa), second_quad = quadratic(pb);
    const I first_cubic = cubic(da), second_cubic = cubic(db);
    residual[k] = pa[k].c[0] - pb[k].c[0] - second_slope * offset +
                  (first_slope - second_slope) * delta + (first_quad - second_quad) * square -
                  second_quad * square_change + (first_cubic - second_cubic) * square * delta -
                  second_cubic * cube_change;
  }
  if (graph_distance(residual) <= tolerance) {
    return true;
  }
  if (depth == 24) {
    return false;
  }
  const long double aw = (a.parameter.hi - a.parameter.lo) * magnitude(da[axis].c[1]);
  const long double bw = (b.parameter.hi - b.parameter.lo) * magnitude(db[axis].c[1]);
  if (aw >= bw) {
    return a.parameter.lo < ma && ma < a.parameter.hi &&
           curve_graph_cells_match(first,
                                   second,
                                   curve_graph_span(first, {a.parameter.lo, ma}, projection, work),
                                   b,
                                   projection,
                                   tolerance,
                                   work,
                                   depth + 1) &&
           curve_graph_cells_match(first,
                                   second,
                                   curve_graph_span(first, {ma, a.parameter.hi}, projection, work),
                                   b,
                                   projection,
                                   tolerance,
                                   work,
                                   depth + 1);
  }
  return b.parameter.lo < mb && mb < b.parameter.hi &&
         curve_graph_cells_match(first,
                                 second,
                                 a,
                                 curve_graph_span(second, {b.parameter.lo, mb}, projection, work),
                                 projection,
                                 tolerance,
                                 work,
                                 depth + 1) &&
         curve_graph_cells_match(first,
                                 second,
                                 a,
                                 curve_graph_span(second, {mb, b.parameter.hi}, projection, work),
                                 projection,
                                 tolerance,
                                 work,
                                 depth + 1);
}

bool curve_graphs_match_projection(const Curve &first,
                                   const Edge &first_trim,
                                   const Curve &second,
                                   const Edge &second_trim,
                                   const CurveGraphProjection &projection,
                                   double tolerance,
                                   size_t &work)
try {
  const int axis = projection.axis;
  const auto a = project_curve_graph(first, first_trim, projection, work);
  const auto b = project_curve_graph(second, second_trim, projection, work);
  if (!a || !b) {
    return false;
  }
  for (int end = 0; end < 2; ++end) {
    std::array<I, 3> residual;
    for (int k = 0; k < 3; ++k) {
      residual[k] = a->ends[end][k].c[0] - b->ends[end][k].c[0];
    }
    // The longer projected interval can have a tail at either endpoint.
    // Bound it against the shorter interval's original endpoint.
    const I projected_offset = a->ends[end][axis].c[0] - b->ends[end][axis].c[0];
    const I tail = I(magnitude(projected_offset)) * I(std::max(a->speed, b->speed));
    if ((I(graph_distance(residual)) + tail).hi > tolerance) {
      return false;
    }
  }

  size_t first_possible = 0;
  for (const auto &span : a->spans) {
    while (first_possible < b->spans.size() &&
           b->spans[first_possible].station.hi < span.station.lo)
    {
      ++first_possible;
    }
    for (size_t i = first_possible;
         i < b->spans.size() && b->spans[i].station.lo <= span.station.hi;
         ++i)
    {
      if (!curve_graph_cells_match(
              first, second, span, b->spans[i], projection, tolerance, work, 0))
      {
        return false;
      }
    }
  }
  return true;
}
catch (const Unresolved &) {
  return false;
}
catch (const WorkLimit &) {
  return false;
}

}  // namespace

bool detail::prove_curve_graphs_match(const Curve &first,
                                      const Edge &first_trim,
                                      const Curve &second,
                                      const Edge &second_trim,
                                      double tolerance,
                                      size_t &work)
{
  if (!(tolerance > 0 && std::isfinite(tolerance))) {
    return false;
  }
  for (const auto &[curve, trim] :
       {std::pair{&first, &first_trim}, std::pair{&second, &second_trim}})
  {
    if (curve->kind != CurveKind::BSpline || !curve->spline || curve->spline->degree > 32 ||
        curve->spline->knots.size() > work)
    {
      return false;
    }
    work -= curve->spline->knots.size();
    const auto domain = spline_domain(*curve->spline);
    const auto [low, high] = std::minmax(trim->start, trim->end);
    if (!domain || !(domain->min <= low && low < high && high <= domain->max)) {
      return false;
    }
  }
  const Vec3 chord = evaluate(first, first_trim.end) - evaluate(first, first_trim.start);
  std::array axes{0, 1, 2};
  std::ranges::sort(axes, [&](int a, int b) { return std::abs(chord[a]) > std::abs(chord[b]); });
  const auto compare = [&](const CurveGraphProjection &projection) {
    const size_t allowance = std::min(work, size_t(65536));
    size_t remaining = allowance;
    const bool matches = curve_graphs_match_projection(
        first, first_trim, second, second_trim, projection, tolerance, remaining);
    work -= allowance - remaining;
    return matches;
  };
  for (const int axis : axes) {
    if (compare({axis})) {
      return true;
    }
    if (!work) {
      return false;
    }
  }
  // An arc can turn back on every coordinate axis while still progressing
  // along its chord. The proof still compares its full Euclidean distance.
  const double chord_length = length(chord);
  return chord_length > 0 && std::isfinite(chord_length) &&
         compare({CurveGraphProjection::oblique_axis, chord / chord_length});
}

bool detail::affine_uv_border_separates(
    const Curve &a, const Edge &ea, const Curve &b, const Edge &eb, size_t &work)
{
  if (a.kind == CurveKind::Line && b.kind == CurveKind::BSpline &&
      spline_on_one_side_of_uv_line(a, ea, b, eb, work))
  {
    return true;
  }
  if (b.kind == CurveKind::Line && a.kind == CurveKind::BSpline &&
      spline_on_one_side_of_uv_line(b, eb, a, ea, work))
  {
    return true;
  }
  return false;
}

namespace {
/** Compare two monotone UV graphs over their common axis. Subtract their
 * Taylor enclosures in that shared coordinate, keeping the common movement
 * correlated even when ordinary rectangular bounds overlap. */
bool monotone_uv_graphs_clear(
    const Curve &a, const Curve &b, I ta, I tb, int axis,
    const SurfaceBounds &ab, const SurfaceBounds &bb,
    std::optional<std::pair<double, double>> shared, size_t &work)
try {
  if (a.kind != CurveKind::BSpline || b.kind != CurveKind::BSpline) {
    return false;
  }
  const auto jet = [](const Curve &curve, I range, int degree) {
    J t;
    t.derivative_order = degree;
    t.c[0] = range;
    if (degree) {
      t.c[1] = I(1);
    }
    return curve_jet(curve, t);
  };
  const I along{std::max(ab.min[axis], bb.min[axis]), std::min(ab.max[axis], bb.max[axis])};
  const int other = 1 - axis;
  const auto da = jet(a, ta, 1), db = jet(b, tb, 1);
  const I dx_a = da[axis].c[1], dx_b = db[axis].c[1];
  if (minimum(dx_a) == 0 || minimum(dx_b) == 0) {
    return false;
  }
  const I ma = divide(da[other].c[1], dx_a), mb = divide(db[other].c[1], dx_b);
  const I pa = shared ? I(shared->first) : I(std::midpoint(ta.lo, ta.hi));
  const I pb = shared ? I(shared->second) : I(std::midpoint(tb.lo, tb.hi));
  const auto qa = jet(a, pa, 0), qb = jet(b, pb, 0);
  const I anchor = qa[other].c[0] - qb[other].c[0] + mb * (qb[axis].c[0] - qa[axis].c[0]);
  const I slopes = ma - mb;
  const I gap = anchor + slopes * (along - qa[axis].c[0]);
  if (minimum(gap) != 0) {
    return true;
  }
  if (!shared) {
    // Use a common tangent coordinate in the second order graphs. This
    // retains the correlation between the two curve displacements.
    const auto ja = jet(a, pa, 1), jb = jet(b, pb, 1);
    if (minimum(ja[axis].c[1]) == 0 || minimum(jb[axis].c[1]) == 0) {
      return false;
    }
    const I sa = divide(ja[other].c[1], ja[axis].c[1]);
    const I sb = divide(jb[other].c[1], jb[axis].c[1]);
    const auto curvature = [axis, other](const P &j) {
      const I d = j[axis].c[1];
      return divide(j[other].c[2] * d - j[other].c[1] * j[axis].c[2], d * d * d);
    };
    const I ca = curvature(jet(a, ta, 2)), cb = curvature(jet(b, tb, 2));
    const I x = along - qa[axis].c[0], offset = qa[axis].c[0] - qb[axis].c[0];
    const auto square = [](I v) {
      return outward(minimum(v) * minimum(v), magnitude(v) * magnitude(v));
    };
    const I residual = qa[other].c[0] - qb[other].c[0] - sb * offset + (sa - sb) * x +
                       (ca - cb) * square(x) - cb * (I(2) * x * offset + square(offset));
    return minimum(residual) != 0;
  }
  if (minimum(slopes) == 0) {
    return false;
  }
  // If the exact endpoints coincide, a strict difference of graph slopes
  // excludes any other point on either side of that common endpoint.
  const auto endpoint = [&](const RationalBSplineCurve &s, double t)
      -> std::optional<detail::ExactHomogeneousPoint> {
    if (s.degree > detail::max_exact_spline_degree) {
      return {};
    }
    const size_t span = spline_span(s.knots, s.poles.size(), s.degree, I(t));
    return detail::exact_spline_homogeneous(s, span, t, [&]() {
      if (!work) {
        throw WorkLimit{};
      }
      --work;
    });
  };
  const auto ap = endpoint(*a.spline, double(pa.lo));
  const auto bp = endpoint(*b.spline, double(pb.lo));
  if (!ap || !bp) {
    return false;
  }
  for (int i = 0; i < 2; ++i) {
    detail::exact::Expansion difference{0};
    for (const long double w : (*bp)[3]) {
      if (!detail::exact::accumulate_scaled(difference, (*ap)[i], w)) {
        return false;
      }
    }
    for (const long double w : (*ap)[3]) {
      if (!detail::exact::accumulate_scaled(difference, (*bp)[i], -w)) {
        return false;
      }
    }
    if (difference.back() != 0) {
      return false;
    }
  }
  return true;
}
catch (const WorkLimit &) {
  return false;
}
catch (const Unresolved &) {
  return false;
}
catch (const std::runtime_error &) {
  return false;
}
}  // namespace

bool detail::fitted_uv_interiors_separate(
    const Curve &a, const Edge &ea, const Curve &b, const Edge &eb, size_t &work,
    bool compare_monotone_graphs)
try {
  struct EndpointFence {
    double first, second;
    Vec3 first_direction, second_direction;
  };
  std::array<EndpointFence, 2> fences;
  size_t fence_count = 0;
  for (int i = 0; i < 2; ++i)
    for (int j = 0; j < 2; ++j) {
      if (ea.vertices[i] != eb.vertices[j])
        continue;
      if (fence_count == fences.size())
        return false;
      const double t = i ? ea.end : ea.start, u = j ? eb.end : eb.start;
      if (evaluate(a, t) != evaluate(b, u)) {
        if (unequal_uv_ends_separate(a, ea, i, b, eb, j, work)) {
          return true;
        }
        if (!compare_monotone_graphs) {
          return false;
        }
        // The two stored evaluations can still have a strict gap. Use
        // the interval search without assuming an exact endpoint fence.
        continue;
      }
      if (ea.vertices[i] && bezier_endpoint_cones_separate(a, ea, t, b, eb, u, work)) {
        return true;
      }
      const double direction_a = (i ? ea.start : ea.end) > t ? 1 : -1;
      const double direction_b = (j ? eb.start : eb.end) > u ? 1 : -1;
      const Vec3 da = tangent(a, t) * direction_a, db = tangent(b, u) * direction_b;
      if (!(length(da) > 0 && length(db) > 0))
        return false;
      const Vec3 fence = da / length(da) - db / length(db);
      fences[fence_count++] = {t, u, fence * direction_a, fence * direction_b};
    }
  if (!fence_count && affine_uv_border_separates(a, ea, b, eb, work)) {
    return true;
  }
  const auto aa = uv_spans(a, ea), bb = uv_spans(b, eb);
  const size_t first_spans = aa.size() - 1, second_spans = bb.size() - 1;
  constexpr size_t max_visits = 65536;
  const size_t limit = std::min(work, max_visits);
  if (!first_spans || !second_spans || first_spans > limit ||
      second_spans > limit - first_spans)
  {
    return false;
  }
  size_t visits = first_spans + second_spans;
  work -= visits;
  struct Cell {
    double al, ah, bl, bh;
    int depth;
  };
  const auto span_bounds = [](const Curve &curve, const std::vector<double> &knots) {
    std::vector<SurfaceBounds> bounds;
    bounds.reserve(knots.size() - 1);
    for (size_t i = 1; i < knots.size(); ++i) {
      const auto box = bound_curve(curve, knots[i - 1], knots[i]);
      if (!box) {
        throw Unresolved{};
      }
      bounds.push_back(*box);
    }
    return bounds;
  };
  const auto disjoint = [](const SurfaceBounds &first, const SurfaceBounds &second) {
    return first.max.x < second.min.x || second.max.x < first.min.x ||
           first.max.y < second.min.y || second.max.y < first.min.y;
  };
  // Reject disjoint span boxes before taking the cross product. Detailed
  // contours may have hundreds of spans while only a few can touch.
  const std::array bounds{span_bounds(a, aa), span_bounds(b, bb)};
  Vec3 lower = bounds[0].front().min, upper = bounds[0].front().max;
  for (const auto &side : bounds) {
    for (const SurfaceBounds &box : side) {
      for (int k = 0; k < 2; ++k) {
        lower[k] = std::min(lower[k], box.min[k]);
        upper[k] = std::max(upper[k], box.max[k]);
      }
    }
  }
  const int axis = upper.x - lower.x >= upper.y - lower.y ? 0 : 1;
  struct Endpoint {
    double position;
    bool end;
    int side;
    size_t span;
  };
  std::vector<Endpoint> events;
  events.reserve(2 * visits);
  for (int side = 0; side < 2; ++side) {
    for (size_t i = 0; i < bounds[side].size(); ++i) {
      events.push_back({bounds[side][i].min[axis], false, side, i});
      events.push_back({bounds[side][i].max[axis], true, side, i});
    }
  }
  std::sort(events.begin(), events.end(), [](const Endpoint &a, const Endpoint &b) {
    // Closed bounds can touch, so process entrances before exits.
    return std::tie(a.position, a.end, a.side, a.span) <
           std::tie(b.position, b.end, b.side, b.span);
  });
  std::array<std::set<size_t>, 2> active;
  std::vector<Cell> pending;
  for (const Endpoint &event : events) {
    if (event.end) {
      active[event.side].erase(event.span);
      continue;
    }
    for (size_t other : active[1 - event.side]) {
      if (!work || visits++ == max_visits) {
        return false;
      }
      --work;
      const size_t i = event.side == 0 ? event.span : other;
      const size_t j = event.side == 1 ? event.span : other;
      if (!disjoint(bounds[0][i], bounds[1][j])) {
        pending.push_back({aa[i], aa[i + 1], bb[j], bb[j + 1], 0});
      }
    }
    active[event.side].insert(event.span);
  }
  while (!pending.empty()) {
    const Cell c = pending.back();
    pending.pop_back();
    std::optional<SurfaceBounds> ab, ba;
    if (c.depth) {
      if (!work || visits++ == max_visits) {
        return false;
      }
      --work;
      ab = bound_curve(a, c.al, c.ah);
      ba = bound_curve(b, c.bl, c.bh);
      if (!ab || !ba) {
        return false;
      }
      if (disjoint(*ab, *ba)) {
        continue;
      }
    }
    const auto separates = [&](const EndpointFence &fence) {
      return (c.al == fence.first || c.ah == fence.first) &&
             (c.bl == fence.second || c.bh == fence.second) &&
             projected_uv_derivative(a, c.al, c.ah, fence.first_direction).lo > 0 &&
             projected_uv_derivative(b, c.bl, c.bh, fence.second_direction).hi < 0;
    };
    if (std::any_of(fences.begin(), fences.begin() + fence_count, separates))
      continue;
    const bool graph_bounds = compare_monotone_graphs && a.kind == CurveKind::BSpline &&
                              b.kind == CurveKind::BSpline;
    if (graph_bounds) {
      if (!c.depth) {
        ab = bound_curve(a, c.al, c.ah);
        ba = bound_curve(b, c.bl, c.bh);
        if (!ab || !ba) {
          return false;
        }
      }
      std::optional<std::pair<double, double>> shared;
      for (size_t i = 0; i < fence_count; ++i) {
        const auto &fence = fences[i];
        if ((c.al == fence.first || c.ah == fence.first) &&
            (c.bl == fence.second || c.bh == fence.second))
        {
          shared = {fence.first, fence.second};
          break;
        }
      }
      if (monotone_uv_graphs_clear(
              a, b, I(c.al, c.ah), I(c.bl, c.bh), axis, *ab, *ba, shared, work))
      {
        continue;
      }
    }
    if (c.depth == (graph_bounds ? 80 : 36)) {
      return false;
    }
    const bool split_a = graph_bounds ?
                             ab->max[axis] - ab->min[axis] >= ba->max[axis] - ba->min[axis] :
                             (c.ah - c.al) / (aa.back() - aa.front()) >=
                                 (c.bh - c.bl) / (bb.back() - bb.front());
    if (split_a) {
      const double m = std::midpoint(c.al, c.ah);
      if (!(c.al < m && m < c.ah))
        return false;
      pending.push_back({c.al, m, c.bl, c.bh, c.depth + 1});
      pending.push_back({m, c.ah, c.bl, c.bh, c.depth + 1});
    }
    else {
      const double m = std::midpoint(c.bl, c.bh);
      if (!(c.bl < m && m < c.bh))
        return false;
      pending.push_back({c.al, c.ah, c.bl, m, c.depth + 1});
      pending.push_back({c.al, c.ah, m, c.bh, c.depth + 1});
    }
  }
  return true;
}
catch (const Unresolved &) {
  return false;
}

bool detail::simple_fitted_uv(const Curve &map, const Edge &edge, size_t &work)
try {
  if (!work || !std::isfinite(edge.start) || !std::isfinite(edge.end) || edge.start == edge.end) {
    return false;
  }
  --work;
  const bool closed = edge.vertices[0] && edge.vertices[0] == edge.vertices[1];
  const bool same_point = evaluate(map, edge.start) == evaluate(map, edge.end);
  if (closed != same_point) {
    return false;
  }
  if (!closed && monotone_fitted_uv(map, edge)) {
    return true;
  }
  if (!map.spline) {
    return false;
  }
  // A regular open cut can turn in both chart axes. Certify each knot span
  // separately and prove that distinct spans meet only at their shared ends.
  struct Span {
    Edge range;
    SurfaceBounds bounds;
  };
  auto parameters = uv_spans(map, edge);
  // A closed loop's first and last spans are neighbors. Use at least three
  // spans so a pair of spans cannot share both of their ends.
  while (closed && parameters.size() < 4) {
    size_t widest = 1;
    for (size_t i = 2; i < parameters.size(); ++i) {
      if (parameters[i] - parameters[i - 1] > parameters[widest] - parameters[widest - 1]) {
        widest = i;
      }
    }
    const double middle = std::midpoint(parameters[widest - 1], parameters[widest]);
    if (!(parameters[widest - 1] < middle && middle < parameters[widest])) {
      return false;
    }
    parameters.insert(parameters.begin() + widest, middle);
  }
  std::vector<Span> spans;
  const auto append = [&](const auto &self, double low, double high, int depth) -> bool {
    if (!work) {
      return false;
    }
    --work;
    const Edge range{0, 0, {Id(spans.size() + 1), Id(spans.size() + 2)}, low, high};
    if (!monotone_fitted_uv(map, range)) {
      const double middle = std::midpoint(low, high);
      return depth < 8 && low < middle && middle < high &&
             self(self, low, middle, depth + 1) && self(self, middle, high, depth + 1);
    }
    const auto bounds = bound_curve(map, low, high);
    if (!bounds) {
      return false;
    }
    spans.push_back({range, *bounds});
    return true;
  };
  for (size_t i = 1; i < parameters.size(); ++i) {
    if (!append(append, parameters[i - 1], parameters[i], 0)) {
      return false;
    }
  }
  if (closed) {
    spans.back().range.vertices[1] = spans.front().range.vertices[0];
  }
  Vec3 low = spans.front().bounds.min, high = spans.front().bounds.max;
  for (const Span &span : spans) {
    for (int axis = 0; axis < 2; ++axis) {
      low[axis] = std::min(low[axis], span.bounds.min[axis]);
      high[axis] = std::max(high[axis], span.bounds.max[axis]);
    }
  }
  const int axis = high.x - low.x >= high.y - low.y ? 0 : 1;
  const int other = 1 - axis;
  // Disjoint conservative bounds need no span-pair test. Sweep along the
  // longer chart axis, including touching bounds and the two cyclic ends.
  std::sort(spans.begin(), spans.end(), [axis](const Span &a, const Span &b) {
    return a.bounds.min[axis] < b.bounds.min[axis];
  });
  for (size_t i = 0; i < spans.size(); ++i) {
    const Span &a = spans[i];
    for (size_t j = i + 1; j < spans.size(); ++j) {
      const Span &b = spans[j];
      if (a.bounds.max[axis] < b.bounds.min[axis]) {
        break;
      }
      if (!work) {
        return false;
      }
      --work;
      if (a.bounds.max[other] < b.bounds.min[other] || b.bounds.max[other] < a.bounds.min[other]) {
        continue;
      }
      const bool chronological = a.range.start < b.range.start;
      if (!fitted_uv_interiors_separate(map,
                                      chronological ? a.range : b.range,
                                      map,
                                      chronological ? b.range : a.range,
                                      work))
      {
        return false;
      }
    }
  }
  return true;
}
catch (const Unresolved &) {
  return false;
}

SurfacePatchIntersection bound_surface_intersection_patch(
    const std::array<SurfacePatch, 2> &patches,
    int coordinate,
    std::array<std::array<double, 2>, 4> *derivatives)
{
  ArcFitScale scale{coordinate, {}, {}};
  auto result = bound_surface_patch(patches, &scale);
  if (derivatives && result.status == SurfacePatchStatus::RegularArc) {
    for (int k = 0; k < 4; ++k) {
      (*derivatives)[k] = {std::nextafter(double(scale.derivatives[k].lo), -double(infinity)),
                           std::nextafter(double(scale.derivatives[k].hi), double(infinity))};
    }
  }
  return result;
}

SurfacePatchIntersection detail::bound_trim_surface_patch(const Curve &curve,
                                                           std::array<double, 2> interval,
                                                           const SurfacePatch &surface,
                                                           const SurfacePatch *owner)
{
  const SurfaceDomain domain{{interval[0], 0}, {interval[1], 0}};
  if (owner) {
    SurfacePatch trim = *owner;
    trim.domain = domain;
    return bound_surface_patch({trim, surface}, nullptr, &curve);
  }
  // A fixed zero sweep evaluates exactly the original carrier, with its
  // native parameter. Holding this coordinate reduces the same interval
  // system to three unknowns without constructing any new topology.
  Surface sweep;
  sweep.kind = SurfaceKind::Extrusion;
  return bound_surface_patch({SurfacePatch{sweep, domain, &curve}, surface});
}

bool detail::prove_unique_anchored_trim_root(const Curve &map,
                                            const std::array<double, 2> &interval,
                                            const SurfacePatch &target,
                                            SurfacePatch owner)
{
  owner.domain = {{interval[0], 0}, {interval[1], 0}};
  return bound_surface_patch({owner, target}, nullptr, &map, nullptr, nullptr, -1, true).status ==
         SurfacePatchStatus::UniqueRoot;
}

SurfacePatchIntersection detail::bound_projected_planar_trim_patch(
    const Curve &trim,
    std::array<double, 2> interval,
    const Surface &plane,
    int dropped_axis,
    const SurfacePatch &spline)
{
  const SurfaceDomain domain{{interval[0], 0}, {interval[1], 0}};
  if ((trim.kind != CurveKind::Line && trim.kind != CurveKind::BSpline) ||
      plane.kind != SurfaceKind::Plane ||
      spline.support.kind != SurfaceKind::BSpline || dropped_axis < 0 || dropped_axis >= 3)
  {
    return {SurfacePatchStatus::Unresolved, {domain, spline.domain}, std::nullopt};
  }
  // Keep both coordinates used by the planar trim classifier unchanged.
  // The interval system sees the original and the exact lift along the third.
  Surface sweep;
  sweep.kind = SurfaceKind::Extrusion;
  return bound_surface_patch(
      {SurfacePatch{sweep, domain, &trim}, spline}, nullptr, nullptr, nullptr, &plane, dropped_axis);
}

bool detail::prove_common_trim_surface_root(const Curve &spatial,
                                           const Curve &map,
                                           const Surface &owner,
                                           std::array<double, 2> interval,
                                           const SurfacePatch &target,
                                           const Curve *owner_profile,
                                           const Surface *boundary_plane)
try
{
  const SurfaceDomain domain{{interval[0], 0}, {interval[1], 0}};
  if (!boundary_plane &&
      bound_surface_patch({SurfacePatch{owner, domain, owner_profile}, target},
                          nullptr, &map, &spatial).status == SurfacePatchStatus::UniqueRoot)
  {
    return true;
  }
  if (!regular_quadric_kind(owner.kind) || !regular_quadric_kind(target.support.kind) ||
      !(interval[0] < interval[1]))
  {
    return false;
  }
  const auto implicit = make_implicit_field(target.support);
  if (!implicit) {
    return false;
  }
  std::optional<ImplicitField> plane;
  I axial_rate;
  if (boundary_plane) {
    if (owner.kind != SurfaceKind::Cylinder || boundary_plane->kind != SurfaceKind::Plane) {
      return false;
    }
    plane = make_implicit_field(*boundary_plane);
    for (int axis = 0; axis < 3; ++axis) {
      axial_rate = axial_rate + plane->rows[0][axis] * I(owner.w[axis]);
    }
    if (minimum(axial_rate) == 0) {
      return false;
    }
  }
  const auto family = [&](I span) {
    J t;
    t.derivative_order = 1;
    t.c[0] = span;
    t.c[1] = I(1);
    P stored = curve_jet(spatial, t);
    const P lifted = surface_jet(owner, curve_jet(map, t), nullptr, nullptr);
    const auto include = [&](const P &curve) {
      for (int axis = 0; axis < 3; ++axis) {
        for (int derivative = 0; derivative <= 1; ++derivative) {
          I &bound = stored[axis].c[derivative];
          const I other = curve[axis].c[derivative];
          bound = {std::min(bound.lo, other.lo), std::max(bound.hi, other.hi)};
        }
      }
    };
    include(lifted);
    if (plane) {
      // Moving only along the cylinder generator preserves its support and
      // angular coordinate. Solve the neighboring plane equation there.
      const auto [value, rate] = plane->evaluate(lifted);
      J travel;
      travel.derivative_order = 1;
      travel.c[0] = divide(value, axial_rate);
      travel.c[1] = divide(rate, axial_rate);
      include(lifted - point(owner.w) * travel);
    }
    return stored;
  };
  const I span(interval[0], interval[1]);
  const I slope = implicit->evaluate(family(span))[1];
  const I low = implicit->evaluate(family(I(span.lo)))[0];
  const I high = implicit->evaluate(family(I(span.hi)))[0];
  if (!((low.hi < 0 && high.lo > 0 && slope.lo > 0) ||
        (low.lo > 0 && high.hi < 0 && slope.hi < 0)))
  {
    return false;
  }
  // Every interpolation has one root of the implicit equation. An
  // interval Newton step encloses all of them before checking the chart box.
  const I center(std::midpoint(span.lo, span.hi));
  const I roots = center - divide(implicit->evaluate(family(center))[0], slope);
  const P enclosure = family({std::max(span.lo, roots.lo), std::min(span.hi, roots.hi)});
  SurfaceBounds world;
  for (int axis = 0; axis < 3; ++axis) {
    world.min[axis] = std::nextafter(double(enclosure[axis].c[0].lo), -INFINITY);
    world.max[axis] = std::nextafter(double(enclosure[axis].c[0].hi), INFINITY);
  }
  const auto chart = enclose_quadric_chart(target.support, world, target.domain);
  return chart && target.domain.min[0] <= chart->min[0] && chart->max[0] <= target.domain.max[0] &&
         target.domain.min[1] <= chart->min[1] && chart->max[1] <= target.domain.max[1];
}
catch (const Unresolved &) {
  return false;
}

std::optional<CurveSurfaceRootBounds> bound_curve_surface_root(
    const Curve &curve, std::array<double, 2> interval, const SurfacePatch &surface)
{
  if (curve.kind == CurveKind::BSpline && (!curve.spline || curve.spline->degree > 32)) {
    return {};
  }
  const auto root = detail::bound_trim_surface_patch(curve, interval, surface, nullptr);
  if (root.status != SurfacePatchStatus::UniqueRoot) {
    return {};
  }
  return CurveSurfaceRootBounds{{root.enclosure[0].min[0], root.enclosure[0].max[0]},
                                root.enclosure[1]};
}

std::optional<int> detail::spline_patch_normal_sign(const RationalBSplineSurface &spline,
                                                   const SurfaceDomain domain,
                                                   const Vec3 direction)
try {
  if (spline.u_degree > 32 || spline.v_degree > 32 ||
      !std::isfinite(direction.x) || !std::isfinite(direction.y) || !std::isfinite(direction.z))
  {
    return {};
  }
  const auto partial = [&](const int derivative) {
    P uv;
    for (int axis = 0; axis < 2; ++axis) {
      uv[axis].derivative_order = 1;
      uv[axis].c[0] = {domain.min[axis], domain.max[axis]};
      uv[axis].c[1] = I(axis == derivative ? 1 : 0);
    }
    return spline_patch_jet(spline, uv, true, true);
  };
  const P u = partial(0), v = partial(1);
  I projection;
  for (int axis = 0; axis < 3; ++axis) {
    const int a = (axis + 1) % 3, b = (axis + 2) % 3;
    projection = projection + I(direction[axis]) * (u[a].c[1] * v[b].c[1] -
                                                    u[b].c[1] * v[a].c[1]);
  }
  if (!std::isfinite(projection.lo) || !std::isfinite(projection.hi)) {
    return {};
  }
  return projection.lo > 0 ? std::optional(1) :
         projection.hi < 0 ? std::optional(-1) : std::nullopt;
}
catch (const Unresolved &) {
  return {};
}

static std::optional<SurfaceDomain> enclose_angular_chart(const std::array<I, 3> &local,
                                                          const SurfaceDomain &chart,
                                                          const SurfaceKind kind)
{
  constexpr long double period = 2 * std::numbers::pi_v<long double>;
  const long double center = std::midpoint((long double)chart.min[0],
                                           (long double)chart.max[0]);
  const long double angle = std::atan2(std::midpoint(local[1].lo, local[1].hi),
                                       std::midpoint(local[0].lo, local[0].hi));
  const long double representative = center + std::remainder(angle - center, period);
  const I sine = trig(I(representative), false), cosine = trig(I(representative), true);
  const I forward = local[0] * cosine + local[1] * sine;
  if (!(forward.lo > 0)) {
    return {};
  }
  // Bound the distance in angle without relying on inverse trig rounding.
  // On the forward half-plane |atan(across/forward)| <= |across/forward|.
  const long double radius = magnitude(
      divide(local[1] * cosine - local[0] * sine, forward));
  const long double half_width = magnitude(
      (I(chart.max[0]) - I(chart.min[0])) * I(.5));
  // The adjacent representatives must both miss this chart, including at a
  // wrap boundary. The small allowance covers rounding of the full period.
  if (!(std::abs(representative - center) + radius + half_width + 1e-12L < period)) {
    return {};
  }
  const I angular = I(representative) + I(-radius, radius);
  I height = local[2];
  if (kind == SurfaceKind::Cone) {
    height = I(1) - height;
  }
  else if (kind == SurfaceKind::Sphere) {
    const I x(minimum(local[0]), magnitude(local[0]));
    const I y(minimum(local[1]), magnitude(local[1]));
    const I squared = x * x + y * y;
    const I horizontal = outward(std::sqrt(std::max(0.L, squared.lo)), std::sqrt(squared.hi));
    const long double latitude = std::atan2(std::midpoint(height.lo, height.hi),
                                            std::midpoint(horizontal.lo, horizontal.hi));
    const I latitude_sine = trig(I(latitude), false), latitude_cosine = trig(I(latitude), true);
    const I aligned = horizontal * latitude_cosine + height * latitude_sine;
    if (!(horizontal.lo > 0 && aligned.lo > 0)) {
      return {};
    }
    const long double spread = magnitude(
        divide(height * latitude_cosine - horizontal * latitude_sine, aligned));
    height = I(latitude) + I(-spread, spread);
  }
  return SurfaceDomain{{std::nextafter(double(angular.lo), -INFINITY),
                        std::nextafter(double(height.lo), -INFINITY)},
                       {std::nextafter(double(angular.hi), INFINITY),
                        std::nextafter(double(height.hi), INFINITY)}};
}

std::optional<SurfaceDomain> detail::enclose_quadric_chart(const Surface &quadric,
                                                          const SurfaceBounds &bounds,
                                                          const SurfaceDomain &chart)
try {
  const auto [u, v, w] = std::array{quadric.u, quadric.v, quadric.w};
  const std::array rows{cofactor(v, w), cofactor(w, u), cofactor(u, v)};
  I determinant;
  std::array<I, 3> local;
  for (int axis = 0; axis < 3; ++axis) {
    const I offset = I(bounds.min[axis], bounds.max[axis]) - I(quadric.origin[axis]);
    determinant = determinant + rows[0][axis] * I(u[axis]);
    for (int row = 0; row < 3; ++row) {
      local[row] = local[row] + rows[row][axis] * offset;
    }
  }
  for (I &axis : local) {
    axis = divide(axis, determinant);
  }

  return enclose_angular_chart(local, chart, quadric.kind);
}
catch (const Unresolved &) {
  return {};
}

std::optional<SurfaceDomain> detail::enclose_cone_chart(const Surface &cone,
                                                       const Curve &profile,
                                                       const SurfaceBounds &bounds,
                                                       const SurfaceDomain &chart)
try {
  const auto field = make_implicit_field(cone, &profile);
  if (!field || !field->cone) {
    return {};
  }
  I determinant;
  std::array<I, 3> local;
  for (int axis = 0; axis < 3; ++axis) {
    const I offset = I(bounds.min[axis], bounds.max[axis]) - I(cone.origin[axis]);
    determinant = determinant + field->rows[2][axis] *
                                    (I(profile.origin[axis]) - I(cone.origin[axis]));
    for (int row = 0; row < 3; ++row) {
      local[row] = local[row] + field->rows[row][axis] * offset;
    }
  }
  for (I &axis : local) {
    axis = divide(axis, determinant);
  }
  return enclose_angular_chart(local, chart, SurfaceKind::Cone);
}
catch (const Unresolved &) {
  return {};
}

std::optional<SurfaceDomain> detail::bound_cone_plane_witness(const Surface &plane,
                                                         const Curve &profile,
                                                         Vec3 apex,
                                                         double angle,
                                                         const SurfaceDomain &chart,
                                                         bool &outside)
try {
  outside = false;
  const auto field = make_implicit_field(plane);
  if (!field || plane.kind != SurfaceKind::Plane || profile.kind != CurveKind::Conic) return {};
  const I at_apex = field->evaluate(point(apex))[0];
  const I at_profile = field->evaluate(curve_jet(profile, J(angle)))[0];
  const I denominator = at_apex - at_profile;
  const I scale = I(1) - I(chart.min[1], chart.max[1]);
  outside = minimum(denominator * scale - at_apex) > 0;
  if (outside) return {};
  const I v = divide(I(0) - at_profile, denominator);
  const double lo = std::nextafter(double(v.lo), -INFINITY);
  const double hi = std::nextafter(double(v.hi), INFINITY);
  if (!std::isfinite(lo) || !std::isfinite(hi)) return {};
  return SurfaceDomain{{angle, lo}, {angle, hi}};
}
catch (const Unresolved &) { return {}; }

namespace {
P trim_root_curve_jet(const Curve &curve, const J &parameter);
}

static std::optional<std::vector<CurveSurfaceRootBounds>> bound_trim_implicit_roots(
    const Curve &curve,
    const Edge &edge,
    const Surface *owner,
    const Surface &support,
    size_t &work,
    std::vector<double> *representatives = nullptr,
    const Curve *profile = nullptr,
    std::array<bool, 2> known_ends = {})
try {
  const RationalBSplineSurface *spline = owner && owner->kind == SurfaceKind::BSpline ?
                                           owner->spline.get() : nullptr;
  if ((curve.kind == CurveKind::BSpline && (!curve.spline || curve.spline->degree > 32)) ||
      (spline && (spline->u_degree > 32 || spline->v_degree > 32)) ||
      (owner && ((!spline && !detail::regular_quadric_kind(owner->kind)) ||
                 (curve.kind != CurveKind::Line && curve.kind != CurveKind::BSpline))))
  {
    return {};
  }
  const auto [start, end] = std::minmax(edge.start, edge.end);
  if (!(start < end)) {
    return {};
  }
  const auto implicit = make_implicit_field(support, profile);
  if (!implicit) {
    return {};
  }
  const auto visit = [&]() {
    if (!work) {
      throw WorkLimit{};
    }
    --work;
  };
  struct Field {
    I height, slope;
    std::array<I, 2> uv;
  };
  SurfaceDomain authored_chart;
  if (spline) {
    authored_chart = {{spline->u_knots[spline->u_degree], spline->v_knots[spline->v_degree]},
                      {spline->u_knots[spline->u_count], spline->v_knots[spline->v_count]}};
  }
  std::optional<bool> map_inside_chart;
  const auto field = [&](double low, double high) -> std::optional<Field> {
    const auto extend = [](I &a, I b) {
      a.lo = std::min(a.lo, b.lo);
      a.hi = std::max(a.hi, b.hi);
    };
    try {
      std::optional<Field> result;
      const auto accumulate = [&](const P &point, I u, I v) {
        const auto [height, slope] = implicit->evaluate(point);
        const Field part{height, slope, {u, v}};
        if (result) {
          extend(result->height, part.height);
          extend(result->slope, part.slope);
          extend(result->uv[0], u);
          extend(result->uv[1], v);
        }
        else {
          result = part;
        }
      };
      const auto evaluate_span = [&](I span) {
        J t;
        // Root isolation uses only the implicit value and its first derivative.
        t.derivative_order = 1;
        t.c[0] = span;
        t.c[1] = I(1);
        if (!owner) {
          visit();
          accumulate(trim_root_curve_jet(curve, t), {}, {});
          return;
        }
        P uv = curve.kind == CurveKind::Line ? spline_line_uv_jet(curve, span.lo, span.hi) :
                                               trim_root_curve_jet(curve, t);
        for (J &component : uv) {
          component.derivative_order = 1;
        }
        if (!spline) {
          visit();
          accumulate(surface_jet(*owner, uv, nullptr, nullptr), uv[0].c[0], uv[1].c[0]);
          return;
        }
        std::array range{uv[0].c[0], uv[1].c[0]};
        for (int axis = 0; axis < 2; ++axis) {
          if (range[axis].lo < authored_chart.min[axis] ||
              range[axis].hi > authored_chart.max[axis])
          {
            // Once the original trim is proved inside the knot domain,
            // intersect its outward UV bounds with that same domain.
            if (!map_inside_chart) {
              map_inside_chart = detail::spline_trim_in_chart(curve, edge, authored_chart);
            }
            if (!*map_inside_chart) {
              throw Unresolved{};
            }
            range[axis].lo = std::max(range[axis].lo, (long double)authored_chart.min[axis]);
            range[axis].hi = std::min(range[axis].hi, (long double)authored_chart.max[axis]);
          }
        }
        visit_spline_spans(spline->u_knots, spline->u_count, spline->u_degree, range[0], [&](I u) {
          visit_spline_spans(spline->v_knots, spline->v_count, spline->v_degree, range[1], [&](I v) {
            visit();
            J su = uv[0], sv = uv[1];
            su.c[0] = u;
            sv.c[0] = v;
            accumulate(spline_surface_jet(*spline, su, sv), u, v);
          });
        });
      };
      visit();
      if (curve.kind == CurveKind::BSpline) {
        const auto &data = *curve.spline;
        visit_spline_spans(data.knots, data.poles.size(), data.degree, I(low, high), evaluate_span);
      }
      else {
        evaluate_span(I(low, high));
      }
      return result;
    }
    catch (const Unresolved &) {
      return {};
    }
  };

  std::vector<double> knots{start};
  if (curve.kind == CurveKind::BSpline) {
    for (double knot : curve.spline->knots) {
      visit();
      if (knots.back() < knot && knot < end) {
        knots.push_back(knot);
      }
    }
  }
  knots.push_back(end);
  std::vector<double> stops{start};
  // Bisect a small neighborhood of each knot as one continuous curve.
  // This can certify a root at a join using both one-sided derivatives.
  for (size_t i = 1; i + 1 < knots.size(); ++i) {
    stops.push_back(std::lerp(knots[i], knots[i - 1], .125));
    stops.push_back(std::lerp(knots[i], knots[i + 1], .125));
  }
  stops.push_back(end);
  struct Cell {
    double low, high;
    int depth;
  };
  std::vector<Cell> pending;
  for (size_t i = stops.size() - 1; i > 0; --i) {
    pending.push_back({stops[i - 1], stops[i], 0});
  }
  std::vector<CurveSurfaceRootBounds> roots;
  while (!pending.empty()) {
    const Cell cell = pending.back();
    pending.pop_back();
    const auto range = field(cell.low, cell.high);
    if (range && minimum(range->height) > 0) {
      continue;
    }
    if (range && minimum(range->slope) > 0) {
      const auto left = field(cell.low, cell.low), right = field(cell.high, cell.high);
      if (left && right && minimum(left->height) > 0 && minimum(right->height) > 0) {
        const bool sign = left->height.lo > 0;
        if (sign != (right->height.lo > 0)) {
          double low = cell.low, high = cell.high;
          const auto tighten = [&](double resolution, int steps) {
            for (int step = 0; step < steps; ++step) {
              const double mid = std::midpoint(low, high);
              if (high - low <= resolution * std::numeric_limits<double>::epsilon() *
                                    std::max(1.0, std::abs(mid)) ||
                  !(low < mid && mid < high))
              {
                break;
              }
              const auto test = field(mid, mid);
              if (!test || minimum(test->height) == 0) {
                // A root at the midpoint can have an interval sign of zero.
                // Tighten around it using two strictly signed interior points.
                const double a = std::midpoint(low, mid), b = std::midpoint(mid, high);
                const auto before = field(a, a), after = field(b, b);
                if (!(low < a && b < high) || !before || !after ||
                    minimum(before->height) == 0 || minimum(after->height) == 0 ||
                    (before->height.lo > 0) != sign || (after->height.lo > 0) == sign)
                {
                  break;
                }
                low = a;
                high = b;
                continue;
              }
              if (sign == (test->height.lo > 0)) {
                low = mid;
              }
              else {
                high = mid;
              }
            }
          };
          tighten(1024, 48);
          const auto narrow = field(low, high);
          if (!narrow || (low == start && !known_ends[0]) ||
              (high == end && !known_ends[1]))
          {
            return {};
          }
          SurfaceDomain uv;
          for (int axis = 0; axis < 2; ++axis) {
            uv.min[axis] = std::nextafter(double(narrow->uv[axis].lo), -INFINITY);
            uv.max[axis] = std::nextafter(double(narrow->uv[axis].hi), INFINITY);
          }
          roots.push_back({{low, high}, uv});
          if (representatives) {
            tighten(8, 16);
            representatives->push_back(std::midpoint(low, high));
          }
        }
        continue;
      }
    }
    double mid = std::midpoint(cell.low, cell.high);
    if (cell.depth == 56 || !(cell.low < mid && mid < cell.high)) {
      return {};
    }
    const auto at_split = field(mid, mid);
    if (spline && support.kind == SurfaceKind::Plane && range && at_split) {
      // A lifted trim may follow the plane closely over many knot spans.
      // Its height at the midpoint and the derivative over the whole cell
      // give a second enclosure that preserves the small normal separation.
      const I centered = at_split->height + range->slope * (I(cell.low, cell.high) - I(mid));
      if (minimum(centered) > 0) {
        continue;
      }
    }
    if (at_split && minimum(at_split->height) == 0) {
      // Prefer a strictly signed split so a possible root does not become
      // the shared endpoint of two closed cells.
      for (double fraction : {.4375, .5625}) {
        const double candidate = std::lerp(cell.low, cell.high, fraction);
        if (!(cell.low < candidate && candidate < cell.high)) {
          continue;
        }
        const auto value = field(candidate, candidate);
        if (value && minimum(value->height) > 0) {
          mid = candidate;
          break;
        }
      }
    }
    pending.push_back({mid, cell.high, cell.depth + 1});
    pending.push_back({cell.low, mid, cell.depth + 1});
  }
  return roots;
}
catch (const WorkLimit &) {
  return {};
}

namespace {
std::optional<std::vector<CurveSurfaceRootBounds>> bound_clamped_trim_plane_roots(
    const Curve &map, const Edge &edge, const Surface &spline, const Surface &plane, size_t &work,
    bool keep_isolated_bracket = false);
std::optional<std::vector<CurveSurfaceRootBounds>> bound_piecewise_bezier_trim_plane_roots(
    const Curve &map, const Edge &edge, const Surface &spline, const Surface &plane, size_t &work);
}

std::optional<std::vector<CurveSurfaceRootBounds>> bound_mapped_spline_plane_roots(
    const Curve &map, const Edge &edge, const Surface &spline, const Surface &plane, size_t &work)
{
  if (plane.kind != SurfaceKind::Plane || spline.kind != SurfaceKind::BSpline || !spline.spline) {
    return {};
  }
  if (auto roots = bound_clamped_trim_plane_roots(map, edge, spline, plane, work)) {
    return roots;
  }
  const size_t allowance = std::min(work / 2, size_t(65536));
  size_t remaining = allowance;
  auto piecewise = bound_piecewise_bezier_trim_plane_roots(map, edge, spline, plane, remaining);
  work -= allowance - remaining;
  if (piecewise) {
    return piecewise;
  }
  return bound_trim_implicit_roots(map, edge, &spline, plane, work);
}

std::optional<std::vector<CurveSurfaceRootBounds>> detail::bound_vertex_trim_plane_roots(
    const Curve &map, const Edge &edge, const Surface &spline, const Surface &plane,
    std::array<bool, 2> known_ends, size_t &work)
{
  if (plane.kind != SurfaceKind::Plane || spline.kind != SurfaceKind::BSpline || !spline.spline) {
    return {};
  }
  return bound_trim_implicit_roots(map, edge, &spline, plane, work, nullptr, nullptr, known_ends);
}

std::optional<std::vector<CurveSurfaceRootBounds>> bound_mapped_quadric_roots(
    const Curve &map, const Edge &edge, const Surface &owner, const Surface &quadric, size_t &work,
    const Curve *profile)
{
  if (!detail::regular_quadric_kind(quadric.kind) &&
      (quadric.kind != SurfaceKind::Cone || !profile))
  {
    return {};
  }
  return bound_trim_implicit_roots(map, edge, &owner, quadric, work, nullptr, profile);
}

std::optional<std::vector<detail::SpatialQuadricRoot>> detail::bound_spatial_quadric_roots(
    const Curve &curve, const Edge &edge, const Surface &quadric, size_t &work, const Curve *profile)
{
  if (quadric.kind != SurfaceKind::Cylinder && quadric.kind != SurfaceKind::Sphere &&
      quadric.kind != SurfaceKind::Cone)
  {
    return {};
  }
  std::vector<double> representatives;
  const auto roots = bound_trim_implicit_roots(
      curve, edge, nullptr, quadric, work, &representatives, profile);
  if (!roots) {
    return {};
  }
  std::vector<SpatialQuadricRoot> result;
  result.reserve(roots->size());
  for (size_t i = 0; i < roots->size(); ++i) {
    result.push_back({(*roots)[i].parameter, representatives[i]});
  }
  return result;
}

namespace {
using ProjectedControl = std::array<I, 3>;

using ProjectionJacobian = std::array<std::array<I, 2>, 2>;

struct BezierProjectionCell {
  std::vector<ProjectedControl> net;
  std::array<int, 2> depth{};
  SurfaceUV first_axis_range{0, 1};
};

void include_coefficient(I &range, I value)
{
  range = {std::min(range.lo, value.lo), std::max(range.hi, value.hi)};
}

ProjectedControl coefficient_hull(const BezierProjectionCell &cell)
{
  ProjectedControl hull = cell.net.front();
  for (const ProjectedControl &point : cell.net) {
    for (int component = 0; component < 3; ++component) {
      include_coefficient(hull[component], point[component]);
    }
  }
  return hull;
}

ProjectedControl derivative_hull(const BezierProjectionCell &cell,
                                 size_t count,
                                 size_t stride,
                                 int depth)
{
  const I empty(infinity, -infinity);
  ProjectedControl derivative{empty, empty, empty};
  const I scale(std::ldexp(double(count - 1), depth));
  for (size_t i = 0; i < cell.net.size(); ++i) {
    if ((i / stride) % count + 1 == count) {
      continue;
    }
    for (int component = 0; component < 3; ++component) {
      include_coefficient(derivative[component],
                          (cell.net[i + stride][component] - cell.net[i][component]) * scale);
    }
  }
  return derivative;
}

bool positive_symmetric_part(const ProjectionJacobian &jacobian)
{
  const I a = jacobian[0][0], c = jacobian[1][1];
  const I b(magnitude(jacobian[0][1] + jacobian[1][0]) * 0.5L);
  return a.lo > 0 && c.lo > 0 && (a * c - b * b).lo > 0;
}

template<typename ProveCell>
bool prove_projection_cells(BezierProjectionCell begin,
                            std::array<size_t, 2> count,
                            int max_depth,
                            size_t &work,
                            ProveCell prove_cell)
{
  const std::array stride{size_t(1), count[0]};
  std::vector<BezierProjectionCell> pending;
  pending.push_back(std::move(begin));
  while (!pending.empty()) {
    if (!work) {
      return false;
    }
    --work;
    BezierProjectionCell left = std::move(pending.back());
    pending.pop_back();
    if (prove_cell(left, stride)) {
      continue;
    }
    const int axis = left.depth[0] <= left.depth[1] ? 0 : 1;
    if (left.depth[axis] == max_depth) {
      return false;
    }
    ++left.depth[axis];
    BezierProjectionCell right{
        std::vector<ProjectedControl>(left.net.size()), left.depth, left.first_axis_range};
    if (axis == 0) {
      left.first_axis_range[1] = right.first_axis_range[0] = std::midpoint(
          left.first_axis_range[0], left.first_axis_range[1]);
    }
    std::vector<ProjectedControl> row(count[axis]);
    for (size_t i = 0; i < left.net.size(); ++i) {
      if ((i / stride[axis]) % count[axis] != 0) {
        continue;
      }
      for (size_t j = 0; j < row.size(); ++j) {
        row[j] = left.net[i + j * stride[axis]];
      }
      right.net[i + (row.size() - 1) * stride[axis]] = row.back();
      for (size_t level = 1; level < row.size(); ++level) {
        for (size_t j = 0; j + level < row.size(); ++j) {
          for (int component = 0; component < 3; ++component) {
            row[j][component] = (row[j][component] + row[j + 1][component]) * I(0.5);
          }
        }
        left.net[i + level * stride[axis]] = row.front();
        right.net[i + (row.size() - 1 - level) * stride[axis]] = row[row.size() - 1 - level];
      }
    }
    pending.push_back(std::move(right));
    pending.push_back(std::move(left));
  }
  return true;
}

bool single_clamped_span(const std::vector<double> &knots,
                         size_t count,
                         int degree,
                         int max_degree)
{
  if (degree < 1 || degree > max_degree || count != size_t(degree + 1) || knots.size() != 2 * count) {
    return false;
  }
  return std::all_of(knots.begin(),
                     knots.begin() + count,
                     [&](double value) { return value == knots.front(); }) &&
         std::all_of(knots.begin() + count, knots.end(), [&](double value) {
           return value == knots.back();
         });
}

std::optional<size_t> enclosing_bezier_span(
    const std::vector<double> &knots, size_t count, int degree, double low, double high)
{
  if (degree < 1 || degree > 8 || !(knots[degree] <= low && low < high && high <= knots[count])) {
    return std::nullopt;
  }
  const size_t span = std::upper_bound(knots.begin(), knots.begin() + count, low) - knots.begin() -
                      1;
  // With at least degree copies of both endpoint knots, the active controls
  // already form a Bernstein span. Clamping only adds an endpoint knot.
  if (high > knots[span + 1] || knots[span - degree + 1] != knots[span] ||
      knots[span + degree] != knots[span + 1])
  {
    return std::nullopt;
  }
  return span;
}

bool prove_bezier_projection(const RationalBSplineSurface &spline,
                             const SplineSurfaceSample &center,
                             Vec3 u,
                             Vec3 v,
                             Vec3 direction,
                             size_t &work)
{
  const double det = dot(cross(u, v), direction);
  if (det == 0 || !std::isfinite(det)) {
    return false;
  }
  const std::array projection{cross(v, direction) / det, cross(direction, u) / det};
  if (std::any_of(projection.begin(), projection.end(), [](Vec3 row) {
        return !std::isfinite(row.x) || !std::isfinite(row.y) || !std::isfinite(row.z);
      }))
  {
    return false;
  }

  // A clamped single span is a Bernstein patch in normalized [0, 1] coordinates.
  // Subdivide its homogeneous control net directly so the derivative bounds
  // retain the convex-hull property even on highly curved rational patches.
  BezierProjectionCell begin;
  begin.net.resize(spline.poles.size());
  for (size_t i = 0; i < begin.net.size(); ++i) {
    ProjectedControl &point = begin.net[i];
    point[2] = I(spline.weights[i]);
    for (int row = 0; row < 2; ++row) {
      for (int axis = 0; axis < 3; ++axis) {
        point[row] = point[row] + I(projection[row][axis]) *
                                      (I(spline.poles[i][axis]) - I(center.position[axis]));
      }
      point[row] = point[row] * point[2];
    }
  }
  const std::array count{spline.u_count, spline.v_count};
  const auto regular = [&](const BezierProjectionCell &cell, const std::array<size_t, 2> &stride) {
    const ProjectedControl projected = coefficient_hull(cell);
    // The Jacobian has a common positive denominator W^2. Test the symmetric
    // part of its numerator to avoid dividing by a wide interval for W.
    ProjectionJacobian numerator;
    for (int axis = 0; axis < 2; ++axis) {
      const ProjectedControl derivative = derivative_hull(
          cell, count[axis], stride[axis], cell.depth[axis]);
      for (int row = 0; row < 2; ++row) {
        numerator[row][axis] = derivative[row] * projected[2] - projected[row] * derivative[2];
      }
    }
    // A positive definite symmetric part along each straight segment makes
    // (project(S(b)) - project(S(a))) dot (b - a) positive for a != b.
    // The same fixed projection is used on every cell.
    return positive_symmetric_part(numerator);
  };
  return prove_projection_cells(std::move(begin), count, 12, work, regular);
}

/** At the exactly collapsed row r = 0, both projected homogeneous numerators vanish.
 * Write them as rX and rY, with W the original weight polynomial. The map
 * (rX/W, Y/X) extends smoothly across that row when X and W are positive.
 * Its injectivity and full rank imply the same for the surface off the pole,
 * where it is a smooth function of the two original spatial projections. */
bool prove_bezier_pole_projection(const RationalBSplineSurface &patch,
                                  const SplineSurfaceSample &center,
                                  int radial_axis,
                                  bool upper,
                                  Vec3 pole,
                                  Vec3 x_axis,
                                  Vec3 y_axis,
                                  size_t &work)
{
  const std::array source_count{patch.u_count, patch.v_count};
  const std::array count{source_count[radial_axis], source_count[1 - radial_axis]};
  const auto source_index = [&](size_t radial, size_t angular) {
    if (upper) {
      radial = count[0] - 1 - radial;
    }
    return radial_axis == 0 ? angular * patch.u_count + radial : radial * patch.u_count + angular;
  };
  const std::array derivative{center.u_derivative * (patch.u_knots.back() - patch.u_knots.front()),
                              center.v_derivative *
                                  (patch.v_knots.back() - patch.v_knots.front())};
  const std::array tangent{derivative[radial_axis] * (upper ? -1 : 1),
                           derivative[1 - radial_axis]};
  const Vec3 displacement = center.position - pole;
  const double x = dot(x_axis, displacement), y = dot(y_axis, displacement);
  if (!(x > 0) || !std::isfinite(x) || !std::isfinite(y)) {
    return false;
  }
  const std::array first{dot(x_axis, tangent[0]), dot(x_axis, tangent[1])};
  const std::array second{(dot(y_axis, tangent[0]) - (y / x) * first[0]) / x,
                          (dot(y_axis, tangent[1]) - (y / x) * first[1]) / x};
  const double determinant = first[0] * second[1] - first[1] * second[0];
  if (determinant == 0 || !std::isfinite(determinant)) {
    return false;
  }
  const std::array precondition{std::array{second[1] / determinant, -first[1] / determinant},
                                std::array{-second[0] / determinant, first[0] / determinant}};
  if (std::any_of(precondition.begin(), precondition.end(), [](const auto &row) {
        return !std::isfinite(row[0]) || !std::isfinite(row[1]);
      }))
  {
    return false;
  }

  BezierProjectionCell begin{std::vector<ProjectedControl>(patch.poles.size())};
  const std::array projection{x_axis, y_axis};
  for (size_t angular = 0; angular < count[1]; ++angular) {
    ProjectedControl *row = begin.net.data() + angular * count[0];
    row[0][2] = I(patch.weights[source_index(0, angular)]);
    for (size_t radial = 1; radial < count[0]; ++radial) {
      const size_t index = source_index(radial, angular);
      row[radial][2] = I(patch.weights[index]);
      for (int component = 0; component < 2; ++component) {
        I projected;
        for (int axis = 0; axis < 3; ++axis) {
          projected = projected + I(projection[component][axis]) *
                                      (I(patch.poles[index][axis]) - I(pole[axis]));
        }
        projected = projected * row[radial][2];
        // Divide by r in Bernstein form and elevate back to the original degree.
        // The elevated coefficient i is c_i + (p - i)/(i + 1) c_(i + 1).
        row[radial - 1][component] = row[radial - 1][component] +
                                     projected * divide(I(count[0] - radial), I(radial));
        row[radial][component] = projected;
      }
    }
  }

  const auto regular = [&](const BezierProjectionCell &cell, const std::array<size_t, 2> &stride) {
    const auto [factor_x, factor_y, weight] = coefficient_hull(cell);
    if (!(factor_x.lo > 0 && weight.lo > 0)) {
      return false;
    }
    const I radial(cell.first_axis_range[0], cell.first_axis_range[1]);
    const I numerator_x = radial * factor_x;
    ProjectionJacobian normalized;
    for (int axis = 0; axis < 2; ++axis) {
      const auto [dx, dy, dw] = derivative_hull(cell, count[axis], stride[axis], cell.depth[axis]);
      const I numerator_dx = radial * dx + (axis == 0 ? factor_x : I(0));
      const I coordinate = divide(numerator_dx * weight - numerator_x * dw, weight * weight);
      const I angle = divide(dy * factor_x - factor_y * dx, factor_x * factor_x);
      for (int row = 0; row < 2; ++row) {
        normalized[row][axis] = I(precondition[row][0]) * coordinate +
                                I(precondition[row][1]) * angle;
      }
    }
    return positive_symmetric_part(normalized);
  };
  return prove_projection_cells(std::move(begin), count, 11, work, regular);
}

bool prove_enclosing_bezier_projection(const RationalBSplineSurface &spline,
                                       SurfaceDomain domain,
                                       size_t &work)
{
  const auto candidate = detail::enclosing_bezier_patch(spline, domain);
  if (!candidate) {
    return false;
  }
  const RationalBSplineSurface &patch = *candidate;
  const double u_min = patch.u_knots.front(), u_max = patch.u_knots.back();
  const double v_min = patch.v_knots.front(), v_max = patch.v_knots.back();
  const auto center = evaluate_spline(
      patch, std::midpoint(u_min, u_max), std::midpoint(v_min, v_max));
  if (!center) {
    return false;
  }
  const Vec3 u = center->u_derivative * (u_max - u_min);
  const Vec3 v = center->v_derivative * (v_max - v_min);
  const auto prove = [&](Vec3 direction) {
    const size_t budget = std::min<size_t>(work, 2048);
    size_t remaining = budget;
    bool proved = false;
    try {
      proved = prove_bezier_projection(patch, *center, u, v, direction, remaining);
    }
    catch (const Unresolved &) {
      // A different projection may give sharper interval bounds.
    }
    work -= budget - remaining;
    return proved;
  };
  if (prove(cross(u, v))) {
    return true;
  }
  // The vector from the mean of the four corners to the chart center
  // transforms with the patch under scaling, shearing and reflection.
  Vec3 bend;
  const size_t row = (patch.v_count - 1) * patch.u_count;
  for (size_t corner : {size_t(0), patch.u_count - 1, row, patch.poles.size() - 1}) {
    bend = bend + (center->position - patch.poles[corner]);
  }
  return prove(bend / 4);
}
}  // namespace

std::optional<RationalBSplineSurface> detail::enclosing_bezier_patch(
    const RationalBSplineSurface &spline, SurfaceDomain domain)
{
  const auto u_span = enclosing_bezier_span(
      spline.u_knots, spline.u_count, spline.u_degree, domain.min[0], domain.max[0]);
  const auto v_span = enclosing_bezier_span(
      spline.v_knots, spline.v_count, spline.v_degree, domain.min[1], domain.max[1]);
  if (!u_span || !v_span) {
    return std::nullopt;
  }

  RationalBSplineSurface patch;
  patch.u_degree = spline.u_degree;
  patch.v_degree = spline.v_degree;
  patch.u_count = patch.u_degree + 1;
  patch.v_count = patch.v_degree + 1;
  const double u_min = spline.u_knots[*u_span], u_max = spline.u_knots[*u_span + 1];
  const double v_min = spline.v_knots[*v_span], v_max = spline.v_knots[*v_span + 1];
  patch.u_knots.assign(patch.u_count, u_min);
  patch.u_knots.insert(patch.u_knots.end(), patch.u_count, u_max);
  patch.v_knots.assign(patch.v_count, v_min);
  patch.v_knots.insert(patch.v_knots.end(), patch.v_count, v_max);
  const size_t first_u = *u_span - spline.u_degree, first_v = *v_span - spline.v_degree;
  for (size_t row = 0; row < patch.v_count; ++row) {
    const size_t first = (first_v + row) * spline.u_count + first_u;
    patch.poles.insert(patch.poles.end(),
                       spline.poles.begin() + first,
                       spline.poles.begin() + first + patch.u_count);
    patch.weights.insert(patch.weights.end(),
                         spline.weights.begin() + first,
                         spline.weights.begin() + first + patch.u_count);
  }
  return patch;
}

namespace {
bool prove_enclosing_polar_projection(const RationalBSplineSurface &spline,
                                      SurfaceDomain domain,
                                      bool allow_collapsed_boundary,
                                      size_t &work)
{
  const auto candidate = detail::enclosing_bezier_patch(spline, domain);
  if (!candidate) {
    return false;
  }
  const RationalBSplineSurface &patch = *candidate;
  const auto center = evaluate_spline(patch,
                                      std::midpoint(patch.u_knots.front(), patch.u_knots.back()),
                                      std::midpoint(patch.v_knots.front(), patch.v_knots.back()));
  if (!center) {
    return false;
  }
  const std::array knots{&patch.u_knots, &patch.v_knots};
  for (int axis = 0; axis < 2; ++axis) {
    for (bool upper : {false, true}) {
      const bool includes_edge = upper ? domain.max[axis] == knots[axis]->back() :
                                         domain.min[axis] == knots[axis]->front();
      if (includes_edge && !allow_collapsed_boundary) {
        continue;
      }
      const auto pole = collapsed_spline_boundary(patch, axis, upper);
      if (!pole) {
        continue;
      }
      const Vec3 angular = axis == 0 ? center->v_derivative : center->u_derivative;
      const Vec3 inward = (axis == 0 ? center->u_derivative : center->v_derivative) *
                          (upper ? -1 : 1);
      const auto prove = [&](Vec3 forward, Vec3 across) {
        const size_t budget = std::min<size_t>(work, 8192);
        size_t remaining = budget;
        bool proved = false;
        try {
          proved = prove_bezier_pole_projection(
              patch, *center, axis, upper, *pole, forward, across, remaining);
        }
        catch (const Unresolved &) {
          // Another projection may have tighter bounds.
        }
        work -= budget - remaining;
        return proved;
      };
      if (prove(center->position - *pole, angular) || prove(inward, angular)) {
        return true;
      }

      // Construct a dual frame from the original net. Unlike Euclidean
      // dot products with the tangents, this choice follows affine changes
      // to the chart. The two first inward controls span the corner fan.
      const std::array count{patch.u_count, patch.v_count};
      const auto pole_at = [&](size_t radial, size_t around) {
        const size_t step = upper ? count[axis] - 1 - radial : radial;
        return patch
            .poles[axis == 0 ? around * patch.u_count + step : step * patch.u_count + around];
      };
      const size_t last = count[1 - axis] - 1;
      const Vec3 a = pole_at(1, 0) - *pole, b = pole_at(1, last) - *pole;
      const Vec3 normal = cross(a, b);
      for (size_t side : {size_t(0), last}) {
        const Vec3 bend = pole_at(count[axis] - 1, side) - pole_at(1, side);
        const double det = dot(bend, normal);
        if (!det || !std::isfinite(det)) {
          continue;
        }
        const Vec3 left = cross(b, bend) / det, right = cross(bend, a) / det;
        for (double weight : {.25, .5, 1.}) {
          if (prove(left + right + normal * (weight / det), right - left)) {
            return true;
          }
        }
      }
    }
  }
  return false;
}
}  // namespace

bool detail::prove_collapsed_spline_projection(const RationalBSplineSurface &spline,
                                               SurfaceDomain domain,
                                               size_t &work)
{
  return prove_enclosing_polar_projection(spline, domain, true, work);
}

bool prove_regular_spline_projection(const RationalBSplineSurface &spline,
                                     SurfaceDomain domain,
                                     size_t &work)
{
  const auto center = evaluate_spline(spline,
                                      std::midpoint(domain.min[0], domain.max[0]),
                                      std::midpoint(domain.min[1], domain.max[1]));
  if (!center) {
    return false;
  }
  const SurfaceUV width{domain.max[0] - domain.min[0], domain.max[1] - domain.min[1]};
  const Vec3 u = center->u_derivative * width[0], v = center->v_derivative * width[1];
  if (prove_enclosing_bezier_projection(spline, domain, work)) {
    return true;
  }
  // A trim can lie in a span that collapses at a pole outside the occupied
  // region. The polar proof gives a regular planar projection everywhere
  // off that edge, including the entire requested chart in this case.
  if (prove_enclosing_polar_projection(spline, domain, false, work)) {
    return true;
  }
  const Vec3 normal = cross(u, v);
  int omitted = 0;
  for (int axis = 1; axis < 3; ++axis) {
    if (std::abs(normal[axis]) > std::abs(normal[omitted])) {
      omitted = axis;
    }
  }
  const int x = (omitted + 1) % 3, y = (omitted + 2) % 3;
  const double det = normal[omitted];
  if (!(width[0] > 0 && width[1] > 0) || !std::isfinite(det) || det == 0) {
    return false;
  }
  const std::array inverse{std::array{v[y] / det, -v[x] / det},
                           std::array{-u[y] / det, u[x] / det}};
  const auto prove_projection = [&](const std::array<Vec3, 2> &rows) {
    long double min_weight = 0, max_weight = infinity;
    const auto regular = [&](SurfaceDomain cell) {
      try {
        std::array<std::array<I, 2>, 2> bounds;
        for (int axis = 0; axis < 2; ++axis) {
          std::array<J, 2> uv;
          for (int k = 0; k < 2; ++k) {
            uv[k].derivative_order = 1;
            uv[k].c[0] = I(cell.min[k], cell.max[k]);
          }
          uv[axis].c[1] = I(width[axis]);
          const P sample = spline_surface_jet(spline, uv[0], uv[1], true);
          for (int row = 0; row < 2; ++row) {
            I derivative(0);
            for (int k = 0; k < 3; ++k) {
              if (rows[row][k] != 0) {
                derivative = derivative + I(rows[row][k]) * sample[k].c[1];
              }
            }
            bounds[row][axis] = I(row == axis ? 1 : 0) - derivative;
          }
        }
        // Bound one common weighted infinity norm of I - M * D(project(S))
        // throughout the chart. A long thin UV range can amplify a harmless
        // shear in the normalized chart. Keep the interval of weight ratios
        // that makes both rows contract and intersect it across all cells.
        const I gap0 = I(1) - I(magnitude(bounds[0][0]));
        const I gap1 = I(1) - I(magnitude(bounds[1][1]));
        if (!(gap0.lo > 0 && gap1.lo > 0)) {
          return false;
        }
        const I across0(magnitude(bounds[0][1])), across1(magnitude(bounds[1][0]));
        const long double lower = std::max(min_weight, divide(across1, gap1).hi);
        const long double upper = zero(across0) ? max_weight :
                                  std::min(max_weight, divide(gap0, across0).lo);
        if (!(lower < upper)) {
          return false;
        }
        min_weight = lower;
        max_weight = upper;
        return true;
      }
      catch (const Unresolved &) {
        return false;
      }
    };
    struct Cell {
      SurfaceDomain box;
      int depth;
    };
    std::vector<Cell> pending{{domain, 0}};
    while (!pending.empty()) {
      if (!work) {
        return false;
      }
      --work;
      const Cell cell = pending.back();
      pending.pop_back();
      if (regular(cell.box)) {
        continue;
      }
      const auto &box = cell.box;
      const double u_span = (box.max[0] - box.min[0]) / width[0];
      const double v_span = (box.max[1] - box.min[1]) / width[1];
      int axis = u_span >= v_span ? 0 : 1;
      double location = std::midpoint(box.min[axis], box.max[axis]);
      for (int k = 0; k < 2; ++k) {
        const auto &knots = k == 0 ? spline.u_knots : spline.v_knots;
        const auto next = std::upper_bound(knots.begin(), knots.end(), box.min[k]);
        if (next != knots.end() && *next < box.max[k]) {
          axis = k;
          location = *next;
          break;
        }
      }
      if (cell.depth == 32 || !(box.min[axis] < location && location < box.max[axis])) {
        return false;
      }
      Cell left{box, cell.depth + 1}, right = left;
      left.box.max[axis] = right.box.min[axis] = location;
      pending.push_back(right);
      pending.push_back(left);
    }
    return true;
  };
  std::array<Vec3, 2> axis_rows{};
  for (int row = 0; row < 2; ++row) {
    axis_rows[row][x] = inverse[row][0];
    axis_rows[row][y] = inverse[row][1];
  }
  if (prove_projection(axis_rows)) {
    return true;
  }
  // A retained curved strip can be edge-on to every axial projection at
  // some point. The local tangent plane supplies two independent directions
  // for the same global derivative proof on its finite UV domain.
  const double normal_squared = dot(normal, normal);
  return normal_squared > 0 && std::isfinite(normal_squared) &&
         prove_projection({cross(v, normal) / normal_squared, cross(normal, u) / normal_squared});
}

namespace {
constexpr size_t max_product_degree = 24;
constexpr auto binomial_coefficients = [] {
  std::array<std::array<int, max_product_degree + 1>, max_product_degree + 1> result{};
  for (size_t n = 0; n <= max_product_degree; ++n) {
    result[n][0] = result[n][n] = 1;
    for (size_t k = 1; k < n; ++k) {
      result[n][k] = result[n - 1][k - 1] + result[n - 1][k];
    }
  }
  return result;
}();
struct Binary64Interval {
  double lo = 0, hi = 0;
  Binary64Interval() = default;
  Binary64Interval(double value) : lo(value), hi(value) {}
  Binary64Interval(double lower, double upper) : lo(lower), hi(upper) {}
};

bool binary64_enclosure_available()
{
#if (defined(__x86_64__) || defined(_M_X64)) && FLT_EVAL_METHOD == 0 && !defined(__FAST_MATH__)
  // The bit step assumes gradual underflow. Keep the existing proof when
  // the thread is configured to flush results or operands to zero.
  constexpr unsigned flush_to_zero = 1u << 15;
  constexpr unsigned denormals_are_zero = 1u << 6;
  return std::numeric_limits<double>::is_iec559 && std::numeric_limits<double>::digits == 53 &&
         (_mm_getcsr() & (flush_to_zero | denormals_are_zero)) == 0;
#else
  return false;
#endif
}

double step_bernstein_endpoint(double value, bool up)
{
  // The caller uses a finite value. In IEEE binary64, adjacent finite
  // values of one sign have adjacent encodings in magnitude order.
  constexpr uint64_t sign = uint64_t(1) << 63;
  if (value == 0) {
    return std::bit_cast<double>(up ? uint64_t(1) : sign | 1);
  }
  uint64_t bits = std::bit_cast<uint64_t>(value);
  bits = up == (value > 0) ? bits + 1 : bits - 1;
  return std::bit_cast<double>(bits);
}

long double step_bernstein_endpoint(long double value, bool up)
{
  return outward_step(value, up);
}

Binary64Interval round_bernstein_interval(double a, double b)
{
  constexpr double max = std::numeric_limits<double>::max();
  if (!(-max < a && a <= b && b < max)) {
    throw Unresolved{};
  }
  return {step_bernstein_endpoint(a, false), step_bernstein_endpoint(b, true)};
}

I round_bernstein_interval(long double a, long double b)
{
  return outward(a, b);
}

bool zero(Binary64Interval a)
{
  return a.lo == 0 && a.hi == 0;
}

Binary64Interval operator+(Binary64Interval a, Binary64Interval b)
{
  if (zero(a)) {
    return b;
  }
  if (zero(b)) {
    return a;
  }
  return round_bernstein_interval(a.lo + b.lo, a.hi + b.hi);
}

Binary64Interval operator-(Binary64Interval a, Binary64Interval b)
{
  if (zero(b)) {
    return a;
  }
  if (zero(a)) {
    return {-b.hi, -b.lo};
  }
  if (a.lo == a.hi && a.lo == b.lo && b.lo == b.hi) {
    return {};
  }
  return round_bernstein_interval(a.lo - b.hi, a.hi - b.lo);
}

Binary64Interval operator*(Binary64Interval a, Binary64Interval b)
{
  if (zero(a) || zero(b)) {
    return {};
  }
  if (a.lo == 1 && a.hi == 1) {
    return b;
  }
  if (b.lo == 1 && b.hi == 1) {
    return a;
  }
  if (a.lo >= 0 && b.lo >= 0) {
    return round_bernstein_interval(a.lo * b.lo, a.hi * b.hi);
  }
  const auto bounds = std::minmax({a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi});
  return round_bernstein_interval(bounds.first, bounds.second);
}

Binary64Interval divide(Binary64Interval a, Binary64Interval b)
{
  if (b.lo <= 0 && b.hi >= 0) {
    throw Unresolved{};
  }
  if (zero(a) || (b.lo == 1 && b.hi == 1)) {
    return a;
  }
  return a * round_bernstein_interval(1 / b.hi, 1 / b.lo);
}

double magnitude(Binary64Interval a)
{
  return std::max(std::abs(a.lo), std::abs(a.hi));
}

using BernsteinPolynomial = std::vector<I>;

// Binomial coefficients are exact positive integers. Scaling and division
// preserve endpoint order, so round only the two actual extrema.
template<typename Bounds>
Bounds scale_bernstein_coefficient(Bounds coefficient, int factor)
{
  if (factor == 1 || zero(coefficient)) {
    return coefficient;
  }
  return round_bernstein_interval(coefficient.lo * factor, coefficient.hi * factor);
}

BernsteinPolynomial bernstein_product(const BernsteinPolynomial &a,
                                     const BernsteinPolynomial &b)
{
  const size_t m = a.size() - 1, n = b.size() - 1;
  // The product of the two basis functions contributes to coefficient i + j.
  // Each integer factor product is bounded by the corresponding degree-(m+n)
  // binomial coefficient, so it fits in int under the degree cap.
  BernsteinPolynomial result(m + n + 1);
  for (size_t i = 0; i <= m; ++i) {
    for (size_t j = 0; j <= n; ++j) {
      const int factor = binomial_coefficients[m][i] * binomial_coefficients[n][j];
      result[i + j] = result[i + j] + scale_bernstein_coefficient(a[i] * b[j], factor);
    }
  }
  for (size_t i = 0; i <= m + n; ++i) {
    const int divisor = binomial_coefficients[m + n][i];
    if (divisor != 1 && !zero(result[i])) {
      result[i] = outward(result[i].lo / divisor, result[i].hi / divisor);
    }
  }
  return result;
}

// Store coefficient i scaled by C(degree, i). Products then need only
// an interval convolution, with no intermediate normalization.
template<typename Bounds> void scale_bernstein_coordinates(std::vector<Bounds> &values)
{
  const auto &factors = binomial_coefficients[values.size() - 1];
  for (size_t i = 0; i < values.size(); ++i) {
    values[i] = scale_bernstein_coefficient(values[i], factors[i]);
  }
}

template<bool Scaled, typename Bounds>
std::vector<Bounds> multiply_bernstein_coordinates(const std::vector<Bounds> &a,
                                                   const std::vector<Bounds> &b)
{
  if constexpr (!Scaled) {
    return bernstein_product(a, b);
  }
  else {
    std::vector<Bounds> result(a.size() + b.size() - 1);
    for (size_t i = 0; i < a.size(); ++i) {
      for (size_t j = 0; j < b.size(); ++j) {
        result[i + j] = result[i + j] + a[i] * b[j];
      }
    }
    return result;
  }
}

template<bool Scaled, typename Bounds>
std::vector<std::vector<Bounds>> compose_bernstein_basis(const std::vector<Bounds> &lower,
                                                         const std::vector<Bounds> &upper,
                                                         int degree)
{
  std::vector<std::vector<Bounds>> basis(degree + 1);
  std::vector<std::vector<Bounds>> powers(degree + 1, {Bounds(1)});
  for (int i = 1; i <= degree; ++i) {
    powers[i] = multiply_bernstein_coordinates<Scaled>(powers[i - 1], upper);
  }
  std::vector<Bounds> complement{Bounds(1)};
  for (int i = degree; i >= 0; --i) {
    basis[i] = multiply_bernstein_coordinates<Scaled>(powers[i], complement);
    const int scale = binomial_coefficients[degree][i];
    for (Bounds &value : basis[i]) {
      value = scale_bernstein_coefficient(value, scale);
    }
    if (i > 0) {
      complement = multiply_bernstein_coordinates<Scaled>(complement, lower);
    }
  }
  return basis;
}

template<bool Scaled = false, typename Bounds = I>
std::optional<std::array<std::vector<std::vector<Bounds>>, 2>> clamped_bezier_map_basis(
    const RationalBSplineCurve &map, const RationalBSplineSurface &spline)
{
  // Compose the surface with the parameter curve in homogeneous coordinates.
  // For a normalized UV coordinate R/W, its two Bernstein factors are R and
  // W - R. Their common denominator cancels when forming the rational lift.
  std::array<std::vector<std::vector<Bounds>>, 2> basis;
  for (int axis = 0; axis < 2; ++axis) {
    const auto &knots = axis == 0 ? spline.u_knots : spline.v_knots;
    std::vector<Bounds> lower(map.poles.size()), upper(map.poles.size());
    const Bounds width = Bounds(knots.back()) - Bounds(knots.front());
    for (size_t i = 0; i < map.poles.size(); ++i) {
      const double p = map.poles[i][axis];
      if (p < knots.front() || p > knots.back()) {
        return {};
      }
      lower[i] = divide(Bounds(knots.back()) - Bounds(p), width) * Bounds(map.weights[i]);
      upper[i] = divide(Bounds(p) - Bounds(knots.front()), width) * Bounds(map.weights[i]);
    }
    if constexpr (Scaled) {
      scale_bernstein_coordinates(lower);
      scale_bernstein_coordinates(upper);
    }
    const int axis_degree = axis == 0 ? spline.u_degree : spline.v_degree;
    basis[axis] = compose_bernstein_basis<Scaled>(lower, upper, axis_degree);
  }
  return basis;
}

std::array<BernsteinPolynomial, 2> split_bernstein(BernsteinPolynomial controls, I fraction)
{
  const size_t degree = controls.size() - 1;
  BernsteinPolynomial left(degree + 1), right(degree + 1);
  left.front() = controls.front();
  right.back() = controls.back();
  const I complement = I(1) - fraction;
  for (size_t step = 1; step <= degree; ++step) {
    for (size_t i = 0; i <= degree - step; ++i) {
      controls[i] = controls[i] * complement + controls[i + 1] * fraction;
    }
    left[step] = controls.front();
    right[degree - step] = controls[degree - step];
  }
  return {std::move(left), std::move(right)};
}

/** Root isolation only needs the value and first derivative. Restrict each
 * homogeneous Bézier span to the queried interval before taking its hull. */
P trim_root_curve_jet(const Curve &curve, const J &parameter)
{
  if (curve.kind != CurveKind::BSpline || !curve.spline || curve.spline->degree < 4 ||
      curve.spline->degree > 8)
  {
    return curve_jet(curve, parameter);
  }
  const auto &spline = *curve.spline;
  const size_t degree = spline.degree;
  const I range = parameter.c[0];
  const size_t span = spline_span(spline.knots, spline.poles.size(), degree, range);
  // A span bounded by knots of multiplicity at least its degree already has
  // Bernstein controls. Other spans still use the general de Boor evaluator.
  if (spline.knots[span - degree + 1] != spline.knots[span] ||
      spline.knots[span + degree] != spline.knots[span + 1])
  {
    return curve_jet(curve, parameter);
  }
  const I start(spline.knots[span]), end(spline.knots[span + 1]);
  const I duration = end - start;
  const auto unit = [](I value) {
    return I(std::max(value.lo, 0.L), std::min(value.hi, 1.L));
  };
  const I stop = unit(divide(I(range.hi) - start, duration));
  // First keep [start, hi], then keep [lo, hi] in the resulting local chart.
  const I begin = stop.lo > 0 ?
                      unit(divide(I(range.lo) - start, I(range.hi) - start)) : I(0);
  const auto restrict_hull = [&](BernsteinPolynomial values) {
    if (range.hi == start.lo) {
      return values.front();
    }
    if (range.hi != end.hi) {
      values = std::move(split_bernstein(std::move(values), stop).front());
    }
    if (range.lo != start.lo && stop.lo > 0) {
      values = std::move(split_bernstein(std::move(values), begin).back());
    }
    I bound = values.front();
    for (const I value : values) {
      bound = I(std::min(bound.lo, value.lo), std::max(bound.hi, value.hi));
    }
    return bound;
  };
  const size_t first = span - degree;
  const auto active = std::span(spline.weights).subspan(first, degree + 1);
  const auto [min_weight, max_weight] = std::ranges::minmax(active);
  const bool polynomial = min_weight == max_weight;
  // Center before forming homogeneous coefficients so a large chart origin
  // does not widen the derivative through cancellation in the quotient.
  const Vec3 reference = spline.poles[first];
  std::array<J, 4> homogeneous;
  for (int axis = 0; axis < (polynomial ? 3 : 4); ++axis) {
    BernsteinPolynomial values(degree + 1), slopes(degree);
    for (size_t i = 0; i <= degree; ++i) {
      const I weight = active[i] == max_weight ? I(1) : divide(I(active[i]), I(max_weight));
      values[i] = axis == 3 ? weight :
                             weight * (I(spline.poles[first + i][axis]) - I(reference[axis]));
    }
    for (size_t i = 0; i < degree; ++i) {
      slopes[i] = divide(I(degree) * (values[i + 1] - values[i]), duration);
    }
    homogeneous[axis].derivative_order = 1;
    homogeneous[axis].c[0] = restrict_hull(std::move(values));
    homogeneous[axis].c[1] = restrict_hull(std::move(slopes));
  }
  J &weight = homogeneous[3];
  if (!polynomial) {
    weight.c[0] = I(std::max(weight.c[0].lo, divide(I(min_weight), I(max_weight)).lo),
                    std::min(weight.c[0].hi, 1.L));
  }
  P result;
  for (int axis = 0; axis < 3; ++axis) {
    result[axis] = polynomial ? homogeneous[axis] : quotient(homogeneous[axis], weight);
    result[axis].c[0] = result[axis].c[0] + I(reference[axis]);
  }
  return result;
}

int interval_sign(I value)
{
  return value.lo > 0 ? 1 : value.hi < 0 ? -1 : 0;
}

std::optional<BernsteinPolynomial> clamped_trim_plane_height(const RationalBSplineCurve &map,
                                                           const RationalBSplineSurface &spline,
                                                           const ImplicitField &plane,
                                                           size_t &work)
{
  const int degree = map.degree * (spline.u_degree + spline.v_degree);
  const size_t composition_work = spline.poles.size() * (degree + 1);
  if (degree > int(max_product_degree) || work <= composition_work) {
    return {};
  }
  work -= composition_work;
  const auto basis = clamped_bezier_map_basis(map, spline);
  if (!basis) {
    return {};
  }
  // The composed denominator is positive. Only the homogeneous numerator is needed for signs.
  BernsteinPolynomial height(degree + 1);
  for (size_t v = 0; v < spline.v_count; ++v) {
    for (size_t u = 0; u < spline.u_count; ++u) {
      const size_t i = v * spline.u_count + u;
      const I coefficient = plane.evaluate(point(spline.poles[i]))[0] * I(spline.weights[i]);
      const BernsteinPolynomial blend = bernstein_product((*basis)[0][u], (*basis)[1][v]);
      for (int j = 0; j <= degree; ++j) {
        height[j] = height[j] + blend[j] * coefficient;
      }
    }
  }
  return height;
}

std::optional<RationalBSplineCurve> copy_trim_bezier_span(const RationalBSplineCurve &curve,
                                                       double low,
                                                       double high)
{
  const auto span = enclosing_bezier_span(
      curve.knots, curve.poles.size(), curve.degree, low, high);
  if (!span) {
    return {};
  }
  // These knot multiplicities make the stored controls one complete
  // Bernstein span. Preserve them even when the active edge crops it.
  const size_t first = *span - curve.degree;
  RationalBSplineCurve piece;
  piece.degree = curve.degree;
  piece.knots.assign(curve.degree + 1, curve.knots[*span]);
  piece.knots.insert(piece.knots.end(), curve.degree + 1, curve.knots[*span + 1]);
  piece.poles.assign(curve.poles.begin() + first, curve.poles.begin() + *span + 1);
  piece.weights.assign(curve.weights.begin() + first, curve.weights.begin() + *span + 1);
  return piece;
}

std::optional<RationalBSplineSurface> copy_trim_bezier_patch(const RationalBSplineSurface &surface,
                                                           const RationalBSplineCurve &map)
{
  const SurfaceUV initial{map.poles.front().x, map.poles.front().y};
  SurfaceDomain occupied{initial, initial};
  for (const Vec3 &pole : map.poles) {
    for (int axis = 0; axis < 2; ++axis) {
      occupied.min[axis] = std::min(occupied.min[axis], pole[axis]);
      occupied.max[axis] = std::max(occupied.max[axis], pole[axis]);
    }
  }
  return detail::enclosing_bezier_patch(surface, occupied);
}

/** On a clamped patch, the lifted plane height has a positive denominator.
 * The composed numerator's control hull excludes roots or isolates transverse
 * crossings without repeatedly evaluating the rational patch and its derivatives. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_clamped_trim_plane_roots(
    const Curve &curve, const Edge &edge, const Surface &surface, const Surface &plane, size_t &work,
    bool keep_isolated_bracket)
try {
  if (curve.kind != CurveKind::BSpline || !curve.spline) {
    return {};
  }
  const auto &map = *curve.spline;
  const auto &spline = *surface.spline;
  if (!single_clamped_span(map.knots, map.poles.size(), map.degree) ||
      !single_clamped_span(spline.u_knots, spline.u_count, spline.u_degree) ||
      !single_clamped_span(spline.v_knots, spline.v_count, spline.v_degree) ||
      !validate_spline(map) || !validate_spline(spline))
  {
    return {};
  }
  const auto [start, end] = std::minmax(edge.start, edge.end);
  if (!(map.knots.front() <= start && start < end && end <= map.knots.back())) {
    return {};
  }
  const auto implicit = make_implicit_field(plane);
  auto height = implicit ? clamped_trim_plane_height(map, spline, *implicit, work) : std::nullopt;
  if (!height) {
    return {};
  }
  struct Cell {
    double low, high;
    BernsteinPolynomial controls;
  };
  std::vector<Cell> pending{{map.knots.front(), map.knots.back(), std::move(*height)}};
  std::vector<CurveSurfaceRootBounds> roots;
  size_t remaining_splits = 128;
  const auto split = [&](const Cell &cell) -> std::optional<std::array<Cell, 2>> {
    for (double weight : {.5, .4375, .5625}) {
      if (!work || !remaining_splits) {
        return {};
      }
      --work;
      --remaining_splits;
      const double middle = std::lerp(cell.low, cell.high, weight);
      if (!(cell.low < middle && middle < cell.high)) {
        continue;
      }
      const I fraction = divide(I(middle) - I(cell.low), I(cell.high) - I(cell.low));
      auto [left, right] = split_bernstein(cell.controls, fraction);
      // Keep subdivision boundaries away from unresolved signs and roots.
      if (interval_sign(left.back())) {
        return std::array{Cell{cell.low, middle, std::move(left)},
                          Cell{middle, cell.high, std::move(right)}};
      }
    }
    return {};
  };
  while (!pending.empty()) {
    if (!work) {
      return {};
    }
    --work;
    Cell cell = std::move(pending.back());
    pending.pop_back();
    if (cell.high < start || end < cell.low) {
      continue;
    }
    const int first = interval_sign(cell.controls.front());
    const int last = interval_sign(cell.controls.back());
    if (first && std::all_of(cell.controls.begin() + 1, cell.controls.end(), [&](I value) {
          return interval_sign(value) == first;
        }))
    {
      continue;
    }
    const int direction = interval_sign(cell.controls[1] - cell.controls[0]);
    bool monotone = direction != 0;
    for (size_t i = 2; monotone && i < cell.controls.size(); ++i) {
      monotone = interval_sign(cell.controls[i] - cell.controls[i - 1]) == direction;
    }
    if (monotone && first && last) {
      if (first == last) {
        continue;
      }
      const auto resolution = [](double low, double high) {
        return 1024 * std::numeric_limits<double>::epsilon() *
               std::max(1.0, std::abs(std::midpoint(low, high)));
      };
      while (cell.high - cell.low > resolution(cell.low, cell.high)) {
        auto halves = split(cell);
        if (!halves) {
          if (keep_isolated_bracket && work) {
            // The strict signs and derivative already proved a unique
            // interior root. Refinement can stop at the arithmetic limit.
            break;
          }
          return {};
        }
        const bool root_on_right = interval_sign(halves->front().controls.back()) == first;
        cell = std::move((*halves)[root_on_right]);
      }
      if (cell.high < start || end < cell.low) {
        continue;
      }
      if (!(start < cell.low && cell.high < end)) {
        return {};
      }
      J parameter;
      parameter.derivative_order = 0;
      parameter.c[0] = I(cell.low, cell.high);
      const auto uv = curve_jet(curve, parameter);
      SurfaceDomain chart;
      for (int axis = 0; axis < 2; ++axis) {
        chart.min[axis] = std::nextafter(double(uv[axis].c[0].lo), -INFINITY);
        chart.max[axis] = std::nextafter(double(uv[axis].c[0].hi), INFINITY);
        if (!std::isfinite(chart.min[axis]) || !std::isfinite(chart.max[axis]) ||
            chart.min[axis] > chart.max[axis])
        {
          return {};
        }
      }
      roots.push_back({{cell.low, cell.high}, chart});
      continue;
    }
    auto halves = split(cell);
    if (!halves) {
      return {};
    }
    pending.push_back(std::move(halves->back()));
    pending.push_back(std::move(halves->front()));
  }
  return roots;
}
catch (const Unresolved &) {
  return {};
}

std::optional<std::vector<CurveSurfaceRootBounds>> bound_piecewise_bezier_trim_plane_roots(
    const Curve &curve, const Edge &edge, const Surface &surface, const Surface &plane, size_t &work)
{
  if (curve.kind != CurveKind::BSpline || !curve.spline || !surface.spline) {
    return {};
  }
  const auto &map = *curve.spline;
  if (map.degree < 1 || map.degree > 8 || map.poles.size() <= size_t(map.degree + 1) ||
      map.knots.size() >= work || !validate_spline(map))
  {
    return {};
  }
  work -= map.knots.size();
  const auto [start, end] = std::minmax(edge.start, edge.end);
  if (!(map.knots[map.degree] <= start && start < end && end <= map.knots[map.poles.size()])) {
    return {};
  }
  std::vector<CurveSurfaceRootBounds> result;
  const auto &knots = map.knots;
  size_t span = std::upper_bound(knots.begin(), knots.end(), start) - knots.begin() - 1;
  for (; knots[span] < end; ++span) {
    const double low = knots[span], high = knots[span + 1];
    if (low == high) {
      continue;
    }
    auto piece = copy_trim_bezier_span(map, low, high);
    auto patch = piece ? copy_trim_bezier_patch(*surface.spline, *piece) : std::nullopt;
    if (!patch) {
      return {};
    }
    Surface local = surface;
    local.spline = std::make_shared<const RationalBSplineSurface>(std::move(*patch));
    const auto arc = bspline_curve(std::move(*piece));
    const Edge interval{0, 0, {}, std::max(start, low), std::min(end, high)};
    const auto roots = arc ? bound_clamped_trim_plane_roots(
                                 *arc, interval, local, plane, work, true) : std::nullopt;
    if (!roots) {
      // A root on a shared knot needs the general solver's proof across
      // both spans. Return only when every root is owned by one piece.
      return {};
    }
    result.insert(result.end(), roots->begin(), roots->end());
  }
  return result;
}

/* An affine chart map along a clamped boundary selects one row or column of the
 * control net. Compare the weighted Bézier curves directly over that interval. */
std::optional<double> bound_bezier_boundary_correspondence(const Curve &curve,
                                                         const Curve &uv,
                                                         const RationalBSplineSurface &surface,
                                                         const Edge &edge,
                                                         const double tolerance)
{
  const bool line = curve.kind == CurveKind::Line;
  if ((!line && curve.kind != CurveKind::RationalQuadratic) || uv.kind != CurveKind::Line ||
      !single_clamped_span(surface.u_knots, surface.u_count, surface.u_degree) ||
      !single_clamped_span(surface.v_knots, surface.v_count, surface.v_degree))
  {
    return {};
  }
  const int varying = uv.u.x != 0 ? 0 : 1;
  const int fixed = 1 - varying;
  const double sense = uv.u[varying];
  if (uv.origin[varying] != 0 || uv.u[fixed] != 0 || std::abs(sense) != 1) {
    return {};
  }
  const auto &knots = varying == 0 ? surface.u_knots : surface.v_knots;
  const auto &fixed_knots = varying == 0 ? surface.v_knots : surface.u_knots;
  const bool upper = uv.origin[fixed] == fixed_knots.back();
  if (!upper && uv.origin[fixed] != fixed_knots.front()) {
    return {};
  }
  const double first = sense * knots.front(), last = sense * knots.back();
  const double start = std::min(first, last), end = std::max(first, last);
  const int count = varying == 0 ? surface.u_count : surface.v_count;
  if (count != (line ? 2 : 3) || std::min(edge.start, edge.end) < start ||
      std::max(edge.start, edge.end) > end || (!line && (start != 0 || end != 1)))
  {
    return {};
  }

  std::array<BernsteinPolynomial, 3> spatial, boundary;
  BernsteinPolynomial spatial_weights(count), boundary_weights(count);
  const std::array<Vec3, 3> poles{curve.origin, curve.u, curve.v};
  for (int i = 0; i < count; ++i) {
    const size_t j = sense > 0 ? i : count - 1 - i;
    const size_t index = varying == 0 ?
                             (upper ? (surface.v_count - 1) * surface.u_count : 0) + j :
                             j * surface.u_count + (upper ? surface.u_count - 1 : 0);
    spatial_weights[i] = I(line ? 1 : curve.w[i]);
    boundary_weights[i] = I(surface.weights[index]);
    for (int axis = 0; axis < 3; ++axis) {
      const I source = line ? I(curve.u[axis]) * I(i == 0 ? start : end) :
                              I(poles[i][axis]) - I(curve.origin[axis]);
      const I target = I(surface.poles[index][axis]) - I(curve.origin[axis]);
      spatial[axis].push_back(source * spatial_weights[i]);
      boundary[axis].push_back(target * boundary_weights[i]);
    }
  }
  const auto min_weight = [](const BernsteinPolynomial &weights) {
    return std::ranges::min_element(weights, {}, &I::lo)->lo;
  };
  const I denominator = I(min_weight(spatial_weights)) * I(min_weight(boundary_weights));
  if (denominator.lo <= 0) {
    return {};
  }
  I square_bound;
  for (int axis = 0; axis < 3; ++axis) {
    const auto a = bernstein_product(spatial[axis], boundary_weights);
    const auto b = bernstein_product(boundary[axis], spatial_weights);
    long double maximum = 0;
    for (size_t i = 0; i < a.size(); ++i) {
      maximum = std::max(maximum, magnitude(a[i] - b[i]));
    }
    const I component = divide(I(maximum), I(denominator.lo));
    square_bound = square_bound + component * component;
  }
  const long double bound = std::nextafter(std::sqrt(square_bound.hi), infinity);
  if (!(bound <= tolerance)) {
    return {};
  }
  const double rounded = double(bound);
  return rounded < bound ? std::nextafter(rounded, tolerance) : rounded;
}

std::optional<double> bound_clamped_bezier_correspondence(const Curve &c,
                                                         const Curve &uv,
                                                         const Surface &support,
                                                         const Edge &edge,
                                                         double tolerance)
{
  if (c.kind != CurveKind::BSpline || !c.spline || uv.kind != CurveKind::BSpline || !uv.spline ||
      support.kind != SurfaceKind::BSpline || !support.spline)
  {
    return {};
  }
  const auto &curve = *c.spline, &map = *uv.spline;
  const auto &spline = *support.spline;
  // The residual degree budget below bounds every convolution. A high-degree
  // spatial carrier does not require subdivision when all inputs are Bézier spans.
  const auto is_bezier = [](const std::vector<double> &knots, size_t count, int degree) {
    return single_clamped_span(knots, count, degree, int(max_product_degree));
  };
  if (!is_bezier(curve.knots, curve.poles.size(), curve.degree) ||
      !is_bezier(map.knots, map.poles.size(), map.degree) ||
      !is_bezier(spline.u_knots, spline.u_count, spline.u_degree) ||
      !is_bezier(spline.v_knots, spline.v_count, spline.v_degree) || !validate_spline(curve))
  {
    return {};
  }
  const auto [low, high] = std::minmax(edge.start, edge.end);
  const int degree = map.degree * (spline.u_degree + spline.v_degree);
  const double curve_start = curve.knots.front(), curve_end = curve.knots.back();
  const double map_start = map.knots.front(), map_end = map.knots.back();
  if (curve_start > map_start || map_start > low || high > map_end || map_end > curve_end ||
      degree + curve.degree > int(max_product_degree))
  {
    return {};
  }
  /* A spatial carrier can keep its original interval when the Boolean cuts out only part of
   * it and stores a clamped UV map on that part. Compare in the map's parameter interval.
   * Restrict homogeneous polynomials with outward interval arithmetic so a rounded cut never
   * depends on storing newly rounded Cartesian poles. */
  const bool restrict_curve = curve_start != map_start || curve_end != map_end;
  const auto enclose = [&]<bool Scaled, typename Bounds = I>() -> std::optional<double> {
    using Scalar = decltype(Bounds{}.lo);
    std::array<Bounds, 2> span{Bounds(0), Bounds(1)};
    if (restrict_curve) {
      const Bounds width = Bounds(curve_end) - Bounds(curve_start);
      span = {divide(Bounds(map_start) - Bounds(curve_start), width),
              divide(Bounds(map_end) - Bounds(curve_start), width)};
      for (Bounds &t : span) {
        t.lo = std::max(Scalar(0), t.lo);
        t.hi = std::min(Scalar(1), t.hi);
      }
    }
    const auto restrict_span = [&](std::vector<Bounds> controls) {
      if (!restrict_curve) {
        return controls;
      }
      std::vector<Bounds> restricted(controls.size());
      const size_t n = controls.size() - 1;
      for (size_t corner = 0; corner <= n; ++corner) {
        auto work = controls;
        for (size_t step = 0; step < n; ++step) {
          const Bounds t = span[step >= n - corner];
          for (size_t i = 0; i < n - step; ++i) {
            work[i] = (Bounds(1) - t) * work[i] + t * work[i + 1];
          }
        }
        restricted[corner] = work.front();
      }
      return restricted;
    };
    const auto basis = clamped_bezier_map_basis<Scaled, Bounds>(map, spline);
    if (!basis) {
      return {};
    }
    const Vec3 origin = curve.poles.front();
    std::array<std::vector<Bounds>, 4> lifted;
    for (auto &poly : lifted) {
      poly.resize(degree + 1);
    }
    for (size_t v = 0; v < spline.v_count; ++v) {
      for (size_t u = 0; u < spline.u_count; ++u) {
        const size_t i = v * spline.u_count + u;
        const std::vector<Bounds> blend = multiply_bernstein_coordinates<Scaled>((*basis)[0][u],
                                                                                 (*basis)[1][v]);
        for (size_t j = 0; j < blend.size(); ++j) {
          const Bounds weight = blend[j] * Bounds(spline.weights[i]);
          lifted[3][j] = lifted[3][j] + weight;
          for (int k = 0; k < 3; ++k) {
            lifted[k][j] = lifted[k][j] +
                           weight * (Bounds(spline.poles[i][k]) - Bounds(origin[k]));
          }
        }
      }
    }
    std::vector<Bounds> weight(curve.poles.size());
    for (size_t i = 0; i < weight.size(); ++i) {
      weight[i] = Bounds(curve.weights[i]);
    }
    std::vector<Bounds> spatial_weight_in_map_span = restrict_span(weight);
    if constexpr (Scaled) {
      scale_bernstein_coordinates(spatial_weight_in_map_span);
    }
    // The spatial/surface denominators are positive convex blends of their
    // weights. The homogeneous lift also contains the UV weight polynomial
    // to the sum of the two surface degrees.
    const Bounds min_map(*std::min_element(map.weights.begin(), map.weights.end()));
    Bounds denominator(*std::min_element(spline.weights.begin(), spline.weights.end()));
    denominator = denominator *
                  Bounds(*std::min_element(curve.weights.begin(), curve.weights.end()));
    for (int i = 0; i < spline.u_degree + spline.v_degree; ++i) {
      denominator = denominator * min_map;
    }
    if (denominator.lo <= 0) {
      return {};
    }
    Bounds square_bound;
    for (int axis = 0; axis < 3; ++axis) {
      std::vector<Bounds> spatial(weight.size());
      for (size_t i = 0; i < weight.size(); ++i) {
        spatial[i] = weight[i] * (Bounds(curve.poles[i][axis]) - Bounds(origin[axis]));
      }
      const auto a = multiply_bernstein_coordinates<Scaled>(lifted[axis],
                                                            spatial_weight_in_map_span);
      spatial = restrict_span(std::move(spatial));
      if constexpr (Scaled) {
        scale_bernstein_coordinates(spatial);
      }
      const auto b = multiply_bernstein_coordinates<Scaled>(spatial, lifted[3]);
      Scalar maximum = 0;
      // Cross-multiply the rational functions and enclose the residual with
      // the Bernstein control hull over the entire edge interval.
      for (size_t i = 0; i < a.size(); ++i) {
        Scalar term = magnitude(a[i] - b[i]);
        if constexpr (Scaled) {
          const int divisor = binomial_coefficients[a.size() - 1][i];
          if (divisor != 1 && term != 0) {
            term = step_bernstein_endpoint(term / divisor, true);
          }
        }
        maximum = std::max(maximum, term);
      }
      const Bounds component = divide(Bounds(maximum), Bounds(denominator.lo));
      square_bound = square_bound + component * component;
    }
    const long double bound = std::nextafter(std::sqrt((long double)square_bound.hi), infinity);
    if (!(bound <= tolerance)) {
      return {};
    }
    const double rounded = double(bound);
    return rounded < bound ? std::nextafter(rounded, tolerance) : rounded;
  };
  // Sub-ULP tolerances across the carrier would generally need a second proof.
  const Vec3 extent = curve.poles.back() - curve.poles.front();
  const double span = std::max({std::abs(extent.x), std::abs(extent.y), std::abs(extent.z)});
  if (tolerance >= span * std::numeric_limits<double>::epsilon() && binary64_enclosure_available())
  {
    try {
      if (const auto bound = enclose.operator()<true, Binary64Interval>()) {
        return bound;
      }
    }
    catch (const Unresolved &) {
      // Use the long-double enclosure when the double range is insufficient.
    }
  }
  try {
    if (const auto bound = enclose.operator()<true>()) {
      return bound;
    }
  }
  catch (const Unresolved &) {
    // Try the ordinary coefficient bounds if scaling exhausts the numeric range.
  }
  return enclose.operator()<false>();
}
/** Bound each complete Bézier span intersected by the active trim. Bounding
 * the containing span also certifies its trimmed portion without rounding
 * the original spline controls at a newly cut endpoint. */
std::optional<double> bound_shared_bezier_spans(const Curve &curve,
                                                const Curve &map,
                                                const Surface &surface,
                                                const Edge &edge,
                                                double tolerance,
                                                size_t max_visits,
                                                size_t &visits)
{
  if (curve.kind != CurveKind::BSpline || map.kind != CurveKind::BSpline ||
      !curve.spline || !map.spline || surface.kind != SurfaceKind::BSpline)
  {
    return {};
  }
  const auto &a = *curve.spline, &b = *map.spline;
  const auto [start, end] = std::minmax(edge.start, edge.end);
  if (a.degree < 1 || b.degree < 1 || !validate_spline(a) || !validate_spline(b) ||
      b.knots.front() > start || end > b.knots.back() ||
      a.knots.front() > b.knots.front() || b.knots.back() > a.knots.back() ||
      b.poles.size() <= size_t(b.degree + 1) || (b.poles.size() - 1) % b.degree != 0)
  {
    return {};
  }
  const size_t count = (b.poles.size() - 1) / b.degree;
  // A Boolean trim can have many cubic UV spans on a single rational edge.
  // Keep the original carrier and restrict it to each map span with the
  // outward-rounded Bernstein enclosure in bound_clamped_bezier_correspondence.
  const bool single_carrier = a.poles.size() == size_t(a.degree + 1);
  if (!single_carrier &&
      (a.knots.front() != b.knots.front() || a.knots.back() != b.knots.back() ||
       a.poles.size() - 1 != count * a.degree))
  {
    return {};
  }
  constexpr size_t max_bezier_spans = 512;
  if (count > max_bezier_spans) {
    return {};
  }
  const auto take = [](const Curve &carrier,
                       size_t index,
                       double low,
                       double high) -> std::optional<Curve> {
    const auto &spline = *carrier.spline;
    const size_t degree = spline.degree, pole = index * degree;
    if (spline.knots[pole + degree] != low ||
        spline.knots[pole + degree + 1] != high ||
        spline.knots[pole + 1] != low || spline.knots[pole + 2 * degree] != high)
    {
      return {};
    }
    RationalBSplineCurve span;
    span.degree = degree;
    span.knots.assign(degree + 1, low);
    span.knots.insert(span.knots.end(), degree + 1, high);
    span.poles.assign(spline.poles.begin() + pole, spline.poles.begin() + pole + degree + 1);
    span.weights.assign(spline.weights.begin() + pole, spline.weights.begin() + pole + degree + 1);
    return bspline_curve(std::move(span));
  };
  double maximum = 0;
  double covered = start;
  for (size_t index = 0; index < count; ++index) {
    const size_t knot = index * b.degree + b.degree;
    const double low = b.knots[knot], high = b.knots[knot + 1];
    if (high <= start) {
      continue;
    }
    if (low > covered || visits == max_visits) {
      return {};
    }
    ++visits;
    const auto piece = single_carrier ? std::nullopt : take(curve, index, low, high);
    const auto uv = take(map, index, low, high);
    if (!(low < high) || (!single_carrier && !piece) || !uv) {
      return {};
    }
    const Edge interval{0, 0, {}, low, high};
    const auto bound = bound_clamped_bezier_correspondence(
        single_carrier ? curve : *piece, *uv, surface, interval, tolerance);
    if (!bound) {
      return {};
    }
    maximum = std::max(maximum, *bound);
    covered = high;
    if (covered >= end) {
      return maximum;
    }
  }
  return {};
}
}  // namespace

bool detail::prove_shared_spline_plane_crossing(const Curve &spatial,
                                              const Curve &map,
                                              const Surface &owner,
                                              const Surface &plane,
                                              const std::array<double, 2> interval,
                                              size_t &work)
try {
  if (spatial.kind != CurveKind::BSpline || map.kind != CurveKind::BSpline ||
      owner.kind != SurfaceKind::BSpline || plane.kind != SurfaceKind::Plane ||
      !spatial.spline || !map.spline || !owner.spline)
  {
    return false;
  }
  const auto rim = copy_trim_bezier_span(*spatial.spline, interval[0], interval[1]);
  const auto uv = copy_trim_bezier_span(*map.spline, interval[0], interval[1]);
  const auto patch = uv ? copy_trim_bezier_patch(*owner.spline, *uv) : std::nullopt;
  const auto field = make_implicit_field(plane);
  if (!rim || !patch || !field || work < rim->poles.size()) {
    return false;
  }
  work -= rim->poles.size();
  BernsteinPolynomial spatial_height;
  for (size_t i = 0; i < rim->poles.size(); ++i) {
    spatial_height.push_back(field->evaluate(point(rim->poles[i]))[0] * I(rim->weights[i]));
  }
  auto mapped_height = clamped_trim_plane_height(*uv, *patch, *field, work);
  if (!mapped_height) {
    return false;
  }
  const auto crossing_direction = [&](BernsteinPolynomial height, const RationalBSplineCurve &piece) {
    double start = piece.knots.front();
    const double end = piece.knots.back();
    if (start < interval[0]) {
      const I fraction = divide(I(interval[0]) - I(start), I(end) - I(start));
      height = split_bernstein(height, fraction)[1];
      start = interval[0];
    }
    if (interval[1] < end) {
      const I fraction = divide(I(interval[1]) - I(start), I(end) - I(start));
      height = split_bernstein(height, fraction)[0];
    }
    const int sign = interval_sign(height.back());
    if (!sign || interval_sign(height.front()) != -sign) {
      return 0;
    }
    for (size_t i = 1; i < height.size(); ++i) {
      if (interval_sign(height[i] - height[i - 1]) != sign) {
        return 0;
      }
    }
    return sign;
  };
  // A positive homogeneous weight leaves every zero unchanged. Each
  // combined numerator keeps the strict derivative and the endpoint signs.
  const int sign = crossing_direction(std::move(spatial_height), *rim);
  return sign && sign == crossing_direction(std::move(*mapped_height), *uv);
}
catch (const Unresolved &) {
  return false;
}

ParameterCurveCheck check_parameter_curve(const Curve &c, const Curve &uv,
                                          const Surface &s, const Edge &e, double tolerance,
                                          const Curve *profile, const Curve *other,
                                          size_t max_visits)
{
  ParameterCurveCheck result;
  if (!std::isfinite(tolerance) || tolerance <= 0 || !max_visits || max_visits > 1048576 ||
      !std::isfinite(e.start) || !std::isfinite(e.end) || e.start == e.end || !flat(uv))
    return result;
  Model check;
  check.next_id = 5;
  Curve support = uv; support.id = 1;
  check.curves = {support};
  check.vertices = {{2,evaluate(uv,e.start)},{3,evaluate(uv,e.end)}};
  check.edges = {{4,1,{2,3},e.start,e.end}};
  if (!validate_source(check)) return result;
  if (s.kind == SurfaceKind::Extrusion && profile && profile->kind == CurveKind::BSpline &&
      profile->spline && c.kind == CurveKind::BSpline && c.spline &&
      uv.kind == CurveKind::Line)
  {
    /* An extrusion wall's two spline rims use the profile's own parameter. Their
     * parameter-space curves are straight lines across the wall chart, so matching
     * the spline's rational control net proves the whole rim at once. This avoids
     * asking the interval solver to rediscover the identity C(t) = C(t) + 0. */
    const double span = s.end - s.start;
    const bool unit_profile_parameter = uv.origin.x == -s.start / span &&
                                        uv.u.x == 1 / span && uv.u.y == 0 &&
                                        uv.origin.y == 0;
    const bool upper_profile_parameter = uv.origin.x == -s.start / span &&
                                         uv.u.x == 1 / span && uv.u.y == 0 &&
                                         uv.origin.y == 1;
    const double level = unit_profile_parameter ? 0.0 : upper_profile_parameter ? 1.0 : -1.0;
    const RationalBSplineCurve &source = *profile->spline, &rim = *c.spline;
    if (level >= 0 && source.degree == rim.degree && source.knots == rim.knots &&
        source.weights == rim.weights && source.poles.size() == rim.poles.size())
    {
      const Vec3 translation = s.u * level;
      const bool matches = std::equal(source.poles.begin(), source.poles.end(), rim.poles.begin(),
                                      [&](Vec3 a, Vec3 b) {
                                        return length((b - a) - translation) <= tolerance;
                                      });
      if (matches) {
        result.status = ParameterCurveStatus::Verified;
        return result;
      }
    }
  }
  if (s.kind == SurfaceKind::Plane) {
    if (validate_planar_parameter_curve(c, uv, s, e, tolerance)) {
      result.status = ParameterCurveStatus::Verified;
      return result;
    }
    // Publishing a native trim can clamp its UV spline without changing
    // the spatial carrier's knots. Prove their complete active interval
    // with the same correspondence check used on curved supports.
    if ((c.kind != CurveKind::Line && c.kind != CurveKind::BSpline) ||
        (uv.kind != CurveKind::Line && uv.kind != CurveKind::BSpline))
    {
      return result;
    }
  }
  if (s.kind == SurfaceKind::BSpline) {
    if (!s.spline || s.spline->u_degree > 32 || s.spline->v_degree > 32 ||
        !validate_spline(*s.spline))
      return result;
    if (const auto bound = bound_bezier_boundary_correspondence(c, uv, *s.spline, e, tolerance)) {
      result.status = ParameterCurveStatus::Verified;
      result.max_bound = *bound;
      result.visited = 1;
      return result;
    }
    const size_t u = s.spline->u_degree, v = s.spline->v_degree;
    // Bound total tensor interpolation effort as degrees and span counts grow.
    const size_t updates = (v + 1) * u * (u + 1) / 2 + v * (v + 1) / 2;
    max_visits = std::min(max_visits, (size_t(1) << 18) / updates);
  }
  try {
    if (const auto bound = bound_clamped_bezier_correspondence(c, uv, s, e, tolerance)) {
      result.status = ParameterCurveStatus::Verified;
      result.max_bound = *bound;
      result.visited = 1;
      return result;
    }
    if (const auto bound = bound_shared_bezier_spans(
            c, uv, s, e, tolerance, max_visits, result.visited))
    {
      result.status = ParameterCurveStatus::Verified;
      result.max_bound = *bound;
      return result;
    }
  }
  catch (const Unresolved &) {
    // Use the existing interval test if the algebraic enclosure is inconclusive.
  }
  if ((s.kind == SurfaceKind::Extrusion || s.kind == SurfaceKind::Cone ||
       s.kind == SurfaceKind::Ruled) &&
      (!profile || profile->kind == CurveKind::BSpline ||
       (s.kind == SurfaceKind::Ruled && (!other || other->kind == CurveKind::BSpline)))) {
    result.status = ParameterCurveStatus::Unresolved;
    return result;
  }
  const double low = std::min(e.start,e.end), high = std::max(e.start,e.end);
  std::vector<double> knots{low,high};
  for (const Curve *curve : {&c,&uv}) {
    if (curve->kind != CurveKind::BSpline) continue;
    if (!curve->spline || !validate_spline(*curve->spline)) return result;
    const auto domain = spline_domain(*curve->spline);
    if (!domain || low < domain->min || high > domain->max) return result;
    const auto &source_knots = curve->spline->knots;
    const auto first = std::upper_bound(source_knots.begin(), source_knots.end(), low);
    const auto last = std::lower_bound(first, source_knots.end(), high);
    const size_t before = knots.size();
    double previous = low;
    for (auto knot = first; knot != last; ++knot) {
      if (*knot == previous) {
        continue;
      }
      // Each distinct knot creates one interval boundary regardless of multiplicity.
      previous = *knot;
      knots.push_back(previous);
      if (knots.size() - before >= max_visits) {
        result.status = ParameterCurveStatus::Limit;
        return result;
      }
    }
  }
  const bool spline_line_uv = s.kind == SurfaceKind::BSpline && uv.kind == CurveKind::Line;
  std::optional<std::array<I, 2>> spline_uv_hull;
  if (s.kind == SurfaceKind::BSpline && uv.kind == CurveKind::BSpline) {
    // Every positive-weight UV spline lies in the convex hull of its poles.
    // Intersect the positional interval with that hull to retain exact chart
    // endpoints that interval de Boor arithmetic can otherwise round past.
    spline_uv_hull.emplace();
    for (int axis = 0; axis < 2; ++axis) {
      const auto [low, high] = std::minmax_element(
          uv.spline->poles.begin(), uv.spline->poles.end(), [&](Vec3 a, Vec3 b) {
            return a[axis] < b[axis];
          });
      (*spline_uv_hull)[axis] = I((*low)[axis], (*high)[axis]);
    }
  }
  if (s.kind == SurfaceKind::BSpline && uv.kind == CurveKind::Cubic && low == 0 && high == 1) {
    const auto &data = *s.spline;
    const SurfaceDomain domain{{data.u_knots[data.u_degree], data.v_knots[data.v_degree]},
                               {data.u_knots[data.u_count], data.v_knots[data.v_count]}};
    // A fit can start or end exactly at a knot domain limit. Strip outward
    // rounding there only after the exact control hull proves containment.
    if (cubic_controls_in_interval(uv, 0, domain.min[0], domain.max[0]) &&
        cubic_controls_in_interval(uv, 1, domain.min[1], domain.max[1]))
    {
      spline_uv_hull = std::array{I(domain.min[0], domain.max[0]), I(domain.min[1], domain.max[1])};
    }
  }
  const bool multispan_spline_uv = spline_uv_hull &&
      (s.spline->u_count > size_t(s.spline->u_degree + 1) ||
       s.spline->v_count > size_t(s.spline->v_degree + 1));
  auto trim_to_hull = [&](P &jet) {
    if (spline_uv_hull) {
      for (int axis = 0; axis < 2; ++axis) {
        I &bounds = jet[axis].c[0];
        bounds.lo = std::max(bounds.lo, (*spline_uv_hull)[axis].lo);
        bounds.hi = std::min(bounds.hi, (*spline_uv_hull)[axis].hi);
      }
    }
  };
  std::vector<std::pair<double, double>> rounded_brackets;
  if (spline_line_uv) {
    try {
      if (!add_spline_line_knot_parameters(*s.spline, uv, low, high, max_visits,
                                          knots, rounded_brackets)) {
        result.status = ParameterCurveStatus::Limit;
        return result;
      }
    }
    catch (const Unresolved &) {
      result.status = ParameterCurveStatus::Unresolved;
      return result;
    }
  }
  std::sort(rounded_brackets.begin(), rounded_brackets.end());
  std::sort(knots.begin(),knots.end());
  knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
  if (knots.size() - 1 > max_visits) {
    result.status = ParameterCurveStatus::Limit;
    return result;
  }
  std::vector<std::pair<double,double>> pending;
  for (size_t i = 1; i < knots.size(); ++i) pending.emplace_back(knots[i-1],knots[i]);
  while (!pending.empty()) {
    if (result.visited == max_visits) { result.status = ParameterCurveStatus::Limit; return result; }
    ++result.visited;
    const auto [a,b] = pending.back(); pending.pop_back();
    if (std::binary_search(rounded_brackets.begin(), rounded_brackets.end(), std::pair{a, b})) {
      try {
        const long double bound = bound_spline_knot_bracket(
            c, uv, *s.spline, a, b, result.visited, max_visits);
        if (!(bound <= tolerance)) {
          throw Unresolved{};
        }
        const double rounded = double(bound);
        result.max_bound = std::max(result.max_bound,
                                    rounded < bound ? std::nextafter(rounded, tolerance) : rounded);
        continue;
      }
      catch (const WorkLimit &) {
        result.status = ParameterCurveStatus::Limit;
        return result;
      }
      catch (const Unresolved &) {
        result.status = ParameterCurveStatus::Unresolved;
        return result;
      }
    }
    const double middle = a+(b-a)/2;
    bool verified = false;
    try {
      J center; center.c[0] = I(middle); center.c[1] = I(1);
      J range; range.c[0] = I(a,b); range.c[1] = I(1);
      // An interior expansion point uses the same knot span as its range.
      // Preserve the previous check for intervals with no interior double.
      const bool use_affine_bounds = spline_line_uv && middle > a && middle < b;
      P uv_center = use_affine_bounds ? spline_line_uv_jet(uv, middle, middle) :
                                       curve_jet(uv, center);
      P uv_range = use_affine_bounds ? spline_line_uv_jet(uv, a, b) : curve_jet(uv, range);
      trim_to_hull(uv_center);
      trim_to_hull(uv_range);
      const P local = curve_jet(c,center)-surface_jet(s,uv_center,profile,other);
      const P whole = curve_jet(c,range)-surface_jet(s,uv_range,profile,other);
      const long double radius = std::nextafter(
          std::max((long double)middle-a,(long double)b-middle),infinity);
      const long double upper = bound_taylor_residual(local, whole, radius);
      long double lower = 0;
      for (int axis = 0; axis < 3; ++axis) {
        const long double rounding = 64*std::numeric_limits<long double>::epsilon();
        lower = std::max(0.L,std::nextafter(
            std::hypot(lower,minimum(local[axis].c[0]))*(1-rounding),-infinity));
      }
      if (lower > tolerance) { result.status = ParameterCurveStatus::Mismatch; return result; }
      verified = std::isfinite(upper) && upper <= tolerance;
      if (verified) result.max_bound = std::max(result.max_bound,double(upper));
    }
    catch (const Unresolved &) {
      if (multispan_spline_uv) {
        // A UV interval across a surface knot cannot use one Taylor jet.
        // Bound positions over the intersected cells before subdividing.
        try {
          const long double bound = bound_spline_knot_bracket(
              c, uv, *s.spline, a, b, result.visited, max_visits, &*spline_uv_hull);
          if (bound <= tolerance) {
            verified = true;
            const double rounded = double(bound);
            result.max_bound = std::max(result.max_bound,
                                        rounded < bound ? std::nextafter(rounded, tolerance) : rounded);
          }
        }
        catch (const WorkLimit &) {
          result.status = ParameterCurveStatus::Limit;
          return result;
        }
        catch (const Unresolved &) {}
      }
    }
    if (verified) continue;
    if (middle == a || middle == b) { result.status = ParameterCurveStatus::Unresolved; return result; }
    pending.emplace_back(middle,b); pending.emplace_back(a,middle);
  }
  result.status = ParameterCurveStatus::Verified;
  return result;
}

struct detail::ParameterCurveProofCache::Storage {
  // Keep both operands and the reconstructed trims through dissolve and publication.
  // Storage grows on demand. A full cache falls back to ordinary verification.
  static constexpr size_t max_proofs = 32768;

  struct Proof {
    Curve spatial, parameter;
    Surface surface;
    double start, end, tolerance;
    double bound = std::numeric_limits<double>::infinity();
  };
  std::vector<Proof> verified;
};

detail::ParameterCurveProofCache::ParameterCurveProofCache()
    : storage_(std::make_unique<Storage>())
{
}

detail::ParameterCurveProofCache::~ParameterCurveProofCache() = default;

struct detail::ScopedParameterCurveProofs::Cache {
  static constexpr size_t max_proofs = ParameterCurveProofCache::Storage::max_proofs;
  explicit Cache(ParameterCurveProofCache *saved)
      : owned_proofs(saved ? nullptr : std::make_unique<ParameterCurveProofCache::Storage>()),
        verified((saved ? saved->storage_.get() : owned_proofs.get())->verified)
  {
  }

  ParameterCurveProofCache::Storage::Proof *find(const Curve &spatial,
                                                const Curve &parameter,
                                                const Surface &surface,
                                                const Edge &edge,
                                                double tolerance,
                                                bool allow_covering_proof = false)
  {
    if (!(tolerance > 0) || !std::isfinite(tolerance) || !std::isfinite(edge.start) ||
        !std::isfinite(edge.end) || edge.start == edge.end)
    {
      return nullptr;
    }
    const auto [low, high] = std::minmax(edge.start, edge.end);
    const auto same_curve = [](const Curve &a, const Curve &b) {
      return a.kind == b.kind && a.spline == b.spline && a.origin == b.origin && a.u == b.u &&
             a.v == b.v && a.w == b.w;
    };
    // Analytic coefficients and edge intervals can change even when native IDs survive.
    const auto matches = [&](const auto &proof) {
      const Surface &saved = proof.surface;
      if (saved.kind != surface.kind || saved.spline != surface.spline) {
        return false;
      }
      // Writers require the same interval before replacing or tightening a bound.
      const bool covers = allow_covering_proof ?
                              std::min(proof.start, proof.end) <= low &&
                                  high <= std::max(proof.start, proof.end) &&
                                  std::min(proof.tolerance, proof.bound) <= tolerance :
                              proof.start == edge.start && proof.end == edge.end &&
                                  proof.tolerance == tolerance;
      return covers && saved.origin == surface.origin &&
             saved.u == surface.u && saved.v == surface.v && saved.w == surface.w &&
             same_curve(proof.spatial, spatial) && same_curve(proof.parameter, parameter);
    };
    // Proofs are appended by several paths, including parallel batches after they join.
    // Index lazily by immutable support, keeping insertion order and the full checks above.
    while (indexed < verified.size()) {
      by_support[verified[indexed].surface.spline.get()].push_back(indexed);
      ++indexed;
    }
    const auto bucket = by_support.find(surface.spline.get());
    if (bucket != by_support.end()) {
      for (const size_t i : bucket->second) {
        if (matches(verified[i])) {
          return &verified[i];
        }
      }
    }
    return nullptr;
  }

  size_t indexed = 0;
  std::unordered_map<const RationalBSplineSurface *, std::vector<size_t>> by_support;
  bool parallel_validation = false;
  std::unique_ptr<ParameterCurveProofCache::Storage> owned_proofs;
  std::vector<ParameterCurveProofCache::Storage::Proof> &verified;
  SplineJetCache jets;
  ScopedSplineCurveBounds curve_bounds;
};

thread_local detail::ScopedParameterCurveProofs::Cache
    *detail::ScopedParameterCurveProofs::current_ = nullptr;

detail::ScopedParameterCurveProofs::ScopedParameterCurveProofs()
    : ScopedParameterCurveProofs(nullptr)
{
}

detail::ScopedParameterCurveProofs::ScopedParameterCurveProofs(ParameterCurveProofCache *saved)
{
  if (!current_) {
    owned_ = std::make_unique<Cache>(saved);
    current_ = owned_.get();
    spline_jet_cache = &owned_->jets;
  }
}

detail::ScopedParameterCurveProofs::ScopedParameterCurveProofs(
    const ParameterCurveProofCache &completed)
    : ScopedParameterCurveProofs()
{
  if (owned_) {
    owned_->verified = completed.storage_->verified;
  }
}

void detail::ScopedParameterCurveProofs::copy_completed_proofs(
    ParameterCurveProofCache &destination) const
{
  destination.storage_->verified = current_->verified;
}

detail::ScopedParameterCurveProofs::~ScopedParameterCurveProofs()
{
  if (owned_) {
    current_ = nullptr;
    spline_jet_cache = nullptr;
  }
}

void detail::ScopedParameterCurveProofs::reuse_verified_spline_trims(const ValidatedModel &source)
{
  auto &proofs = current_->verified;
  const size_t limit = Cache::max_proofs;
  const Model &model = source.model();
  const auto bounds = source.spline_trim_bounds();
  /* Each bound records one validated spline coedge. Reserve the first batch
   * to avoid repeatedly moving all the curve and surface descriptors. */
  if (proofs.empty() && !bounds.empty()) {
    proofs.reserve(std::min(limit, bounds.size()));
  }
  size_t index = 0;
  const IdIndex<Edge> edges(model.edges);
  const IdIndex<Curve> curves(model.curves);
  const IdIndex<Surface> surfaces(model.surfaces);
  for (const Face &face : model.faces) {
    if (proofs.size() == limit) {
      return;
    }
    const Surface &support = *surfaces.at(face.surface);
    if (support.kind != SurfaceKind::BSpline) {
      continue;
    }
    const auto add = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        if (proofs.size() == limit) {
          return;
        }
        const Edge &edge = *edges.at(use.edge);
        const double bound = bounds.empty() ? std::numeric_limits<double>::infinity() :
                                              bounds[index++];
        const Curve &spatial = *curves.at(edge.curve);
        if (auto *proof = current_->find(
                spatial, *use.parameter_curve, support, edge, use.parameter_tolerance))
        {
          proof->bound = std::min(proof->bound, bound);
        }
        else {
          proofs.push_back({spatial, *use.parameter_curve, support, edge.start,
                            edge.end, use.parameter_tolerance, bound});
        }
      }
    };
    add(face.outer);
    for (const auto &hole : face.holes) {
      add(hole);
    }
  }
}

void detail::ScopedParameterCurveProofs::reuse_transformed_spline_trims(
    const ValidatedModel &source, const Model &translated, const Affine &matrix)
{
  const auto bounds = source.spline_trim_bounds();
  const Model &before = source.model();
  if (bounds.empty() || before.faces.size() != translated.faces.size()) {
    return;
  }
  const IdIndex<Surface> old_surfaces(before.surfaces), new_surfaces(translated.surfaces);
  const IdIndex<Curve> old_curves(before.curves), new_curves(translated.curves);
  const IdIndex<Edge> old_edges(before.edges), new_edges(translated.edges);

  // Positive rational weights bound the entire span by the worst pole error.
  // Enclose the exact affine image before comparing with the stored double.
  const bool translation = matrix.columns == Affine{}.columns;
  const double stretch = translation ? 1.0 : maximum_trim_stretch(matrix);
  if (!std::isfinite(stretch)) {
    return;
  }
  const Vec3 offset = matrix.translation;
  const auto rounding = [&](const Vec3 a, const Vec3 b) {
    I error;
    for (int axis = 0; axis < 3; ++axis) {
      if (!std::isfinite(b[axis])) {
        return infinity;
      }
      if (!translation || offset[axis] != 0 || a[axis] != b[axis]) {
        I image(a[axis]);
        if (!translation) {
          image = I(matrix.columns[0][axis]) * I(a.x) + I(matrix.columns[1][axis]) * I(a.y) +
                  I(matrix.columns[2][axis]) * I(a.z);
        }
        const I delta = image + I(offset[axis]) - I(b[axis]);
        error = error + I(std::max(std::abs(delta.lo), std::abs(delta.hi)));
      }
    }
    return error.hi;
  };
  const auto pole_error = [&](const auto &a, const auto &b) {
    if (a.weights != b.weights || a.poles.size() != b.poles.size()) {
      return infinity;
    }
    long double max_error = 0;
    for (size_t i = 0; i < a.poles.size(); ++i) {
      max_error = std::max(max_error, rounding(a.poles[i], b.poles[i]));
    }
    return max_error;
  };
  const auto curve_error = [&](const Curve &a, const Curve &b) {
    if (a.kind != b.kind) {
      return infinity;
    }
    if (a.kind == CurveKind::BSpline) {
      if (!a.spline || !b.spline || a.spline->degree != b.spline->degree ||
          a.spline->knots != b.spline->knots)
      {
        return infinity;
      }
      return pole_error(*a.spline, *b.spline);
    }
    if (a.w != b.w) {
      return infinity;
    }
    if (a.kind == CurveKind::RationalQuadratic) {
      return std::max({rounding(a.origin, b.origin), rounding(a.u, b.u), rounding(a.v, b.v)});
    }
    return translation && a.u == b.u && a.v == b.v ? rounding(a.origin, b.origin) : infinity;
  };

  auto &cache = *current_;
  size_t index = 0;
  for (size_t i = 0; i < before.faces.size(); ++i) {
    const Face &old_face = before.faces[i], &new_face = translated.faces[i];
    const Surface &old_surface = *old_surfaces.at(old_face.surface);
    if (old_surface.kind != SurfaceKind::BSpline) {
      continue;
    }
    const Surface &new_surface = *new_surfaces.at(new_face.surface);
    const auto &a = old_surface.spline;
    const auto &b = new_surface.spline;
    const long double surface_error =
        old_face.id == new_face.id && a && b && a->u_degree == b->u_degree &&
                a->v_degree == b->v_degree && a->u_count == b->u_count &&
                a->v_count == b->v_count && a->u_knots == b->u_knots && a->v_knots == b->v_knots ?
            pole_error(*a, *b) :
            infinity;
    const auto reuse_loop = [&](const std::vector<Coedge> &old_loop,
                                const std::vector<Coedge> &new_loop) {
      for (size_t j = 0; j < old_loop.size(); ++j) {
        const double old_bound = bounds[index++];
        if (!std::isfinite(old_bound) || !std::isfinite(surface_error) ||
            old_loop.size() != new_loop.size() || cache.verified.size() == Cache::max_proofs)
        {
          continue;
        }
        const Coedge &from = old_loop[j], &to = new_loop[j];
        const Edge &old_edge = *old_edges.at(from.edge), &new_edge = *new_edges.at(to.edge);
        if (!to.parameter_curve || from.parameter_curve != to.parameter_curve ||
            old_edge.start != new_edge.start || old_edge.end != new_edge.end)
        {
          continue;
        }
        const Curve &curve = *new_curves.at(new_edge.curve);
        if (cache.find(curve, *to.parameter_curve, new_surface, new_edge, to.parameter_tolerance)) {
          continue;
        }
        const long double spatial_error = curve_error(*old_curves.at(old_edge.curve), curve);
        if (!std::isfinite(spatial_error)) {
          continue;
        }
        const I bound = I(old_bound) * I(stretch) + I(spatial_error) + I(surface_error);
        const double upper = std::nextafter(double(bound.hi),
                                            std::numeric_limits<double>::infinity());
        if (upper <= to.parameter_tolerance) {
          cache.verified.push_back({curve, *to.parameter_curve, new_surface, new_edge.start,
                                    new_edge.end, to.parameter_tolerance, upper});
        }
      }
    };
    reuse_loop(old_face.outer, new_face.outer);
    for (size_t j = 0; j < old_face.holes.size(); ++j) {
      if (j < new_face.holes.size()) {
        reuse_loop(old_face.holes[j], new_face.holes[j]);
      }
      else {
        index += old_face.holes[j].size();
      }
    }
  }
}

void detail::ScopedParameterCurveProofs::enable_parallel_spline_validation()
{
  if (current_ && BLI_task_scheduler_num_threads() > 1) {
    current_->parallel_validation = true;
  }
}

void detail::precheck_source_spline_trims(const Model &model)
{
  auto *cache = ScopedParameterCurveProofs::current_;
  if (!cache || !cache->parallel_validation || model.faces.empty()) {
    return;
  }
  const size_t remaining = cache->max_proofs - cache->verified.size();
  constexpr size_t minimum_batch_size = 8;
  if (remaining < minimum_batch_size) {
    return;
  }

  struct TrimCheck {
    const Curve *spatial, *parameter;
    const Surface *support;
    const Edge *edge;
    double tolerance;
    ParameterCurveCheck proof;
  };
  std::vector<TrimCheck> checks;
  const IdIndex<Edge> edges(model.edges);
  const IdIndex<Curve> curves(model.curves);
  const IdIndex<Surface> surfaces(model.surfaces);
  for (const Face &face : model.faces) {
    if (!surfaces.contains(face.surface)) {
      continue;
    }
    const Surface *support = surfaces.at(face.surface);
    if (support->kind != SurfaceKind::BSpline) {
      continue;
    }
    const auto add_loop = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        if (checks.size() == remaining) {
          return;
        }
        if (!use.parameter_curve || !edges.contains(use.edge)) {
          continue;
        }
        const Edge *edge = edges.at(use.edge);
        const Curve *spatial = curves.at(edge->curve);
        const Curve *parameter = &*use.parameter_curve;
        if (!cache->find(*spatial, *parameter, *support, *edge, use.parameter_tolerance, true)) {
          checks.push_back({spatial, parameter, support, edge, use.parameter_tolerance, {}});
        }
      }
    };
    add_loop(face.outer);
    for (const auto &hole : face.holes) {
      add_loop(hole);
    }
  }
  if (checks.size() < minimum_batch_size) {
    return;
  }

  threading::parallel_for(IndexRange(checks.size()), 1, [&](IndexRange range) {
    ScopedParameterCurveProofs worker_proofs;
    for (const int64_t i : range) {
      TrimCheck &check = checks[i];
      check.proof = check_parameter_curve(
          *check.spatial, *check.parameter, *check.support, *check.edge, check.tolerance);
    }
  });
  // Publish only completed proofs. The ordinary validation still checks every coedge and reports
  // failures in source order.
  for (const TrimCheck &check : checks) {
    if (check.proof.status == ParameterCurveStatus::Verified) {
      cache->verified.push_back({*check.spatial, *check.parameter, *check.support,
                                 check.edge->start, check.edge->end, check.tolerance,
                                 std::nextafter(check.proof.max_bound,
                                                std::numeric_limits<double>::infinity())});
    }
  }
}

bool detail::verify_source_parameter_curve(const Curve &spatial,
                                           const Curve &parameter,
                                           const Surface &surface,
                                           const Edge &edge,
                                           double tolerance,
                                           const Curve *profile,
                                           const Curve *other_profile)
{
  return verify_source_parameter_curve(
      spatial, parameter, surface, edge, tolerance, profile, other_profile, nullptr);
}

bool detail::verify_source_parameter_curve(const Curve &spatial,
                                           const Curve &parameter,
                                           const Surface &surface,
                                           const Edge &edge,
                                           double tolerance,
                                           const Curve *profile,
                                           const Curve *other_profile,
                                           double *r_bound)
{
  const auto proof = check_cached_parameter_curve(
      spatial, parameter, surface, edge, tolerance, profile, other_profile, 8192);
  if (proof.status != ParameterCurveStatus::Verified) {
    return false;
  }
  if (r_bound) {
    *r_bound = proof.max_bound;
  }
  return true;
}

ParameterCurveCheck detail::check_cached_parameter_curve(const Curve &spatial,
                                                         const Curve &parameter,
                                                         const Surface &surface,
                                                         const Edge &edge,
                                                         double tolerance,
                                                         const Curve *profile,
                                                         const Curve *other_profile,
                                                         size_t max_visits)
{
  auto *cache = ScopedParameterCurveProofs::current_;
  const bool use_cache = cache && max_visits && max_visits <= 1048576 && !profile && !other_profile &&
                         (surface.kind == SurfaceKind::Cylinder ||
                          surface.kind == SurfaceKind::Sphere ||
                          surface.kind == SurfaceKind::BSpline);
  if (use_cache) {
    if (const auto *proof = cache->find(spatial, parameter, surface, edge, tolerance, true)) {
      return {ParameterCurveStatus::Verified, 0, proof->bound};
    }
  }
  auto proof = check_parameter_curve(
      spatial, parameter, surface, edge, tolerance, profile, other_profile, max_visits);
  if (proof.status != ParameterCurveStatus::Verified) {
    return proof;
  }
  proof.max_bound = std::nextafter(proof.max_bound, std::numeric_limits<double>::infinity());
  // Detailed operands can have more than 512 distinct authored edge uses.
  // Keep their completed proofs available throughout cut discovery and assembly.
  if (use_cache && cache->verified.size() < cache->max_proofs) {
    cache->verified.push_back(
        {spatial, parameter, surface, edge.start, edge.end, tolerance, proof.max_bound});
  }
  return proof;
}
}  // namespace blender::solid
