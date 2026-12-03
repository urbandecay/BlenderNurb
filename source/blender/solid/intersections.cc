/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_intersections.hh"
#include "SOL_quadric.hh"
#include "cone_chart.hh"
#include "exact_predicates.hh"
#include "line_plane_root.hh"
#include "native_endpoint_jet.hh"

#include <algorithm>
#include <bit>
#include <cfloat>
#include <cfenv>
#include <cstdint>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <utility>

namespace blender::solid {

long double detail::exact::fused_product_sum(long double a, long double b, long double c)
{
#if defined(__x86_64__) && defined(__SIZEOF_INT128__) && LDBL_MANT_DIG == 64 && \
    LDBL_MAX_EXP == 16384 && defined(__BYTE_ORDER__) && \
    __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
  struct Parts {
    uint64_t mantissa;
    uint16_t bits;
    int exponent() const { return bits & 0x7fff; }
    bool normal() const
    {
      return exponent() != 0 && exponent() != 0x7fff && (mantissa >> 63) != 0;
    }
  };
  constexpr int exponent_bias = 16383;
  const auto decode = [](long double value) {
    Parts parts;
    std::memcpy(&parts.mantissa, &value, sizeof(parts.mantissa));
    std::memcpy(&parts.bits, reinterpret_cast<const char *>(&value) + sizeof(parts.mantissa),
                sizeof(parts.bits));
    return parts;
  };
  const auto exact_cancellation = [&](Parts first, Parts second, Parts third)
      -> std::optional<long double> {
    const bool opposite = ((first.bits ^ second.bits ^ third.bits) & 0x8000) != 0;
    if (!opposite || !first.normal() || !second.normal() || !third.normal()) {
      return {};
    }
    const int shift = third.exponent() - first.exponent() - second.exponent() +
                      exponent_bias + 63;
    if (shift < 63 || shift > 65 ||
        (shift == 65 && third.mantissa != (uint64_t(1) << 63))) {
      return {};
    }
    using Wide = unsigned __int128;
    const Wide product = Wide(first.mantissa) * second.mantissa;
    const Wide third_at_scale = Wide(third.mantissa) << shift;
    // The one possible 129-bit value is exactly 2^128.
    const bool subtraction_negative = shift == 65 || product < third_at_scale;
    const Wide magnitude = subtraction_negative ? third_at_scale - product :
                                                  product - third_at_scale;
    if (magnitude == 0) {
      return std::fegetround() == FE_DOWNWARD ? -0.0L : 0.0L;
    }
    if (magnitude > UINT64_MAX) {
      return {};
    }
    const uint64_t residual = uint64_t(magnitude);
    const int leading = std::countl_zero(residual);
    const int exponent = first.exponent() + second.exponent() - exponent_bias - 63 - leading;
    if (exponent <= 0 || exponent >= 0x7fff) {
      return {};
    }
    const bool product_negative = ((first.bits ^ second.bits) & 0x8000) != 0;
    const uint16_t sign_exponent = uint16_t(exponent |
                                          (product_negative != subtraction_negative ? 0x8000 : 0));
    const uint64_t mantissa = residual << leading;
    long double exact = 0;
    std::memcpy(&exact, &mantissa, sizeof(mantissa));
    std::memcpy(reinterpret_cast<char *>(&exact) + sizeof(mantissa), &sign_exponent,
                sizeof(sign_exponent));
    return exact;
  };
  if (const auto exact = exact_cancellation(decode(a), decode(b), decode(c))) {
    return *exact;
  }
#endif
  return std::fma(a, b, c);
}

namespace {

bool finite(const Vec3 p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

std::optional<Vec3> unit(const Vec3 p)
{
  const double size = length(p);
  if (!finite(p) || !std::isfinite(size) || !(size > 0)) {
    return {};
  }
  return p / size;
}

std::optional<Vec3> plane_normal(const Surface &plane)
{
  const auto u = unit(plane.u), v = unit(plane.v);
  return u && v && finite(plane.origin) ? unit(cross(*u, *v)) : std::nullopt;
}

/* Independent polynomial implementation. Products and sums in the sign predicates retain
 * their floating-point remainders, so a small nonzero discriminant is never rounded into
 * tangency. The isolator only partitions scalar parameter space; it does not sample geometry.
 * Unrepresentable products or distinct roots without distinct double parameters are uncertain. */
using Expansion = std::vector<long double>;

bool expansion_add(Expansion &sum, long double value)
{
  Expansion result;
  for (const long double term : sum) {
    const long double next = value + term;
    const long double virtual_term = next - value;
    const long double remainder = (value - (next - virtual_term)) + (term - virtual_term);
    if (!std::isfinite(next)) {
      return false;
    }
    if (remainder != 0) {
      result.push_back(remainder);
    }
    value = next;
  }
  if (value != 0 || result.empty()) {
    result.push_back(value);
  }
  sum = std::move(result);
  return true;
}

bool expansion_scale(Expansion &value, const long double factor)
{
  Expansion result;
  for (const long double term : value) {
    const long double product = term * factor;
    if (!std::isfinite(product) ||
        (term != 0 && factor != 0 &&
         std::abs(product) < std::numeric_limits<long double>::min()))
    {
      return false;
    }
    if (!expansion_add(result, detail::exact::fused_product_sum(term, factor, -product)) ||
        !expansion_add(result, product))
    {
      return false;
    }
  }
  value = std::move(result);
  return true;
}

std::optional<Expansion> sum_products(
    const std::initializer_list<std::initializer_list<long double>> terms)
{
  Expansion sum;
  for (const auto &factors : terms) {
    Expansion product{1};
    for (const long double factor : factors) {
      if (!expansion_scale(product, factor)) {
        return {};
      }
    }
    for (const long double term : product) {
      if (!expansion_add(sum, term)) {
        return {};
      }
    }
  }
  return sum;
}

int expansion_sign(const Expansion &value)
{
  return value.back() > 0 ? 1 : value.back() < 0 ? -1 : 0;
}

long double expansion_estimate(const Expansion &value)
{
  long double result = 0;
  for (const long double term : value) {
    result += term;
  }
  return result;
}

using Polynomial = std::array<long double, 4>;

std::optional<int> polynomial_sign(const Polynomial &p, const long double t)
{
  Expansion value{p[3]};
  for (int i = 2; i >= 0; --i) {
    if (!expansion_scale(value, t) || !expansion_add(value, p[i])) {
      return {};
    }
  }
  return expansion_sign(value);
}

struct PolynomialRoots {
  std::vector<long double> parameters;
  bool tangent = false;
  bool coincident = false;
};

std::optional<PolynomialRoots> polynomial_roots(const Polynomial &p,
                                              const long double low,
                                              const long double high)
{
  for (const long double coefficient : p) {
    if (!std::isfinite(coefficient)) {
      return {};
    }
  }
  PolynomialRoots result;
  const auto first_sign = polynomial_sign(p, low), last_sign = polynomial_sign(p, high);
  if (!first_sign || !last_sign) {
    return {};
  }
  auto append = [&](long double t, const bool tangent = false) {
    /* Retain an exactly represented trim root even if division rounded its
     * computed parameter one long-double step outside the interval. */
    if (*first_sign == 0 && double(t) == low) {
      t = low;
    }
    else if (*last_sign == 0 && double(t) == high) {
      t = high;
    }
    if (std::isfinite(t) && t >= low && t <= high) {
      result.parameters.push_back(t);
      result.tangent |= tangent;
    }
  };
  if (p[3] == 0) {
    if (p[2] == 0) {
      if (p[1] == 0) {
        result.coincident = p[0] == 0;
      }
      else {
        append(-p[0] / p[1]);
      }
      return result;
    }
    const auto discriminant = sum_products({{p[1], p[1]}, {-4, p[2], p[0]}});
    if (!discriminant) {
      return {};
    }
    const int sign = expansion_sign(*discriminant);
    if (sign == 0) {
      append(-p[1] / (2 * p[2]), true);
    }
    else if (sign > 0) {
      const long double square_root = std::sqrt(expansion_estimate(*discriminant));
      const long double q = -.5L * (p[1] + std::copysign(square_root, p[1]));
      append(q / p[2]);
      append(p[0] / q);
    }
    return result;
  }

  const long double a = p[3], b = p[2], c = p[1], d = p[0];
  const auto discriminant = sum_products({{18, a, b, c, d},
                                         {-4, b, b, b, d},
                                         {b, b, c, c},
                                         {-4, a, c, c, c},
                                         {-27, a, a, d, d}});
  if (!discriminant) {
    return {};
  }
  const int discriminant_sign = expansion_sign(*discriminant);
  if (discriminant_sign == 0) {
    const auto delta = sum_products({{b, b}, {-3, a, c}});
    const auto numerator = sum_products({{9, a, d}, {-b, c}});
    if (!delta || !numerator) {
      return {};
    }
    if (expansion_sign(*delta) == 0) {
      append(-b / (3 * a), true);
    }
    else {
      const long double repeated = expansion_estimate(*numerator) /
                                   (2 * expansion_estimate(*delta));
      append(repeated, true);
      append(-b / a - 2 * repeated);
    }
    return result;
  }

  auto critical = polynomial_roots({c, 2 * b, 3 * a, 0},
                                   -std::numeric_limits<double>::max(),
                                   std::numeric_limits<double>::max());
  if (!critical) {
    return {};
  }
  std::sort(critical->parameters.begin(), critical->parameters.end());
  if (critical->parameters.size() == 2) {
    const auto first = polynomial_sign(p, critical->parameters[0]);
    const auto last = polynomial_sign(p, critical->parameters[1]);
    if (!first || !last || *first == 0 || *last == 0 ||
        (discriminant_sign > 0 &&
         (critical->parameters[0] == critical->parameters[1] ||
          *first != (a > 0 ? 1 : -1) || *last != (a > 0 ? -1 : 1))) ||
        (discriminant_sign < 0 && *first != *last))
    {
      return {};
    }
  }
  std::vector<long double> bounds{low, high};
  for (const long double t : critical->parameters) {
    if (t > low && t < high) {
      bounds.push_back(t);
    }
  }
  std::sort(bounds.begin(), bounds.end());
  for (size_t i = 0; i < bounds.size(); ++i) {
    const auto sign = polynomial_sign(p, bounds[i]);
    if (!sign || (*sign == 0 && i != 0 && i + 1 != bounds.size())) {
      /* A simple-root cubic cannot vanish at its derivative root. Its stationary
       * parameter has insufficient precision to separate these intersections. */
      return {};
    }
    if (*sign == 0) {
      append(bounds[i]);
    }
    if (i == 0) {
      continue;
    }
    const auto previous_sign = polynomial_sign(p, bounds[i - 1]);
    if (!previous_sign) {
      return {};
    }
    if (*sign == 0 || *previous_sign == 0 || *sign == *previous_sign) {
      continue;
    }
    long double left = bounds[i - 1], right = bounds[i];
    const int left_sign = *previous_sign;
    /* A finite double trim can span over two thousand binary exponents. */
    for (int iteration = 0; iteration < 2304; ++iteration) {
      const long double middle = left / 2 + right / 2;
      if (middle == left || middle == right) {
        break;
      }
      const auto middle_sign = polynomial_sign(p, middle);
      if (!middle_sign) {
        return {};
      }
      if (*middle_sign == 0) {
        left = right = middle;
        break;
      }
      if (*middle_sign == left_sign) {
        left = middle;
      }
      else {
        right = middle;
      }
    }
    append(left / 2 + right / 2);
  }
  return result;
}

struct CylinderSupport {
  Vec3 origin, u, v, axis;
};

std::optional<CylinderSupport> cylinder_support(const Model &model, const Surface &surface)
{
  CylinderSupport result;
  if (surface.kind == SurfaceKind::Cylinder) {
    result = {surface.origin, surface.u, surface.v, surface.w};
  }
  else if (surface.kind == SurfaceKind::Extrusion) {
    const Curve *profile = curve(model, surface.curve);
    if (!profile || profile->kind != CurveKind::Conic) {
      return {};
    }
    result = {profile->origin, profile->u, profile->v, surface.u};
  }
  else {
    return {};
  }
  const auto u = unit(result.u), v = unit(result.v), w = unit(result.axis);
  if (!finite(result.origin) || !u || !v || !w || dot(*u, cross(*v, *w)) == 0) {
    return {};
  }
  return result;
}

SurfaceIntersection uncertain()
{
  return {SurfaceIntersectionState::Uncertain, {}, false};
}

std::optional<Expansion> determinant(const Vec3 a, const Vec3 b, const Vec3 c)
{
  return sum_products({{a.y, b.z, c.x}, {-a.z, b.y, c.x},
                       {a.z, b.x, c.y}, {-a.x, b.z, c.y},
                       {a.x, b.y, c.z}, {-a.y, b.x, c.z}});
}

bool add_product(Expansion &sum, const Expansion &a, const Expansion &b, const int sign = 1)
{
  for (const long double term : b) {
    Expansion product = a;
    if (!expansion_scale(product, sign * term)) {
      return false;
    }
    for (const long double value : product) {
      if (!expansion_add(sum, value)) {
        return false;
      }
    }
  }
  return true;
}

SurfaceIntersection plane_sphere(const Surface &plane,
                                 const Surface &sphere,
                                 const IntersectionTolerance tolerance)
{
  /* In the sphere's affine frame q.q = 1 and the plane is a.q = d.
   * Keep cross/dot products, origin subtraction and the discriminant in
   * expansions: a nearly tangent section must not round into exact contact. */
  std::array<Expansion, 3> coefficients;
  const std::array<Vec3, 3> frame{sphere.u, sphere.v, sphere.w};
  std::array<Vec3, 3> normalized;
  for (int i = 0; i < 3; ++i) {
    const double size = std::hypot(frame[i].x, frame[i].y, frame[i].z);
    if (!finite(frame[i]) || !std::isfinite(size) || !(size > 0)) {
      return uncertain();
    }
    normalized[i] = frame[i] / size;
    const auto coefficient = determinant(plane.u, plane.v, frame[i]);
    if (!coefficient) {
      return uncertain();
    }
    coefficients[i] = *coefficient;
  }
  if (std::abs(dot(normalized[0], cross(normalized[1], normalized[2]))) <=
      64 * std::numeric_limits<double>::epsilon())
  {
    return uncertain();
  }
  auto offset = determinant(plane.u, plane.v, plane.origin);
  const auto origin_offset = determinant(plane.u, plane.v, sphere.origin);
  if (!offset || !origin_offset) {
    return uncertain();
  }
  for (const long double term : *origin_offset) {
    if (!expansion_add(*offset, -term)) {
      return uncertain();
    }
  }
  Expansion norm_squared;
  for (const auto &coefficient : coefficients) {
    if (!add_product(norm_squared, coefficient, coefficient)) {
      return uncertain();
    }
  }
  Expansion discriminant = norm_squared;
  if (!add_product(discriminant, *offset, *offset, -1)) {
    return uncertain();
  }
  const long double a2 = expansion_estimate(norm_squared);
  const long double d = expansion_estimate(*offset);
  const long double gap = expansion_estimate(discriminant);
  const int sign = expansion_sign(discriminant);
  if (!(a2 > 0) || !std::isfinite(a2) || !std::isfinite(d) || !std::isfinite(gap) ||
      (sign != 0 && !(std::abs(gap) > 0)))
  {
    return uncertain();
  }
  const long double radius = std::sqrt(a2);
  // Convert proximity to the support's extremal plane into world distance.
  // The factored expression avoids cancellation next to exact contact.
  std::array<long double, 3> n;
  for (int i = 0; i < 3; ++i) {
    Vec3 axis;
    axis[i] = 1;
    const auto component = determinant(plane.u, plane.v, axis);
    if (!component) {
      return uncertain();
    }
    n[i] = expansion_estimate(*component);
  }
  const long double normal_size = std::hypot(n[0], n[1], n[2]);
  const long double distance = std::abs(gap) / (radius + std::abs(d)) / normal_size;
  if (!(normal_size > 0) || !std::isfinite(distance) ||
      (sign != 0 && distance <= tolerance.distance))
  {
    return uncertain();
  }
  if (sign < 0) {
    return {};
  }
  std::array<long double, 3> local_normal, local_center;
  for (int i = 0; i < 3; ++i) {
    const long double a = expansion_estimate(coefficients[i]);
    local_normal[i] = a / radius;
    local_center[i] = a * (d / a2);
  }
  auto transform = [&](const std::array<long double, 3> &q, const bool point) {
    Vec3 result;
    for (int i = 0; i < 3; ++i) {
      long double value = point ? sphere.origin[i] : 0;
      for (int j = 0; j < 3; ++j) {
        value += static_cast<long double>(frame[j][i]) * q[j];
      }
      result[i] = double(value);
    }
    return result;
  };
  const Vec3 center = transform(local_center, true);
  if (!finite(center)) {
    return uncertain();
  }
  // Predicate signs use the stored inputs, but constructed coordinates are
  // rounded doubles. Reject a construction lost at this geometry's scale.
  auto checked_construction = [&](const Curve &support) {
    const double frame_size = std::max({std::hypot(sphere.u.x, sphere.u.y, sphere.u.z),
                                        std::hypot(sphere.v.x, sphere.v.y, sphere.v.z),
                                        std::hypot(sphere.w.x, sphere.w.y, sphere.w.z)});
    long double plane_residual = 0;
    for (int component = 0; component < 3; ++component) {
      long double residual = 0;
      for (int i = 0; i < 3; ++i) {
        const long double coordinate = component == 0 ?
            static_cast<long double>(support.origin[i]) - plane.origin[i] :
            component == 1 ? support.u[i] : support.v[i];
        residual += (n[i] / normal_size) * coordinate;
      }
      plane_residual += std::abs(residual);
    }
    constexpr double roundoff = 4096 * std::numeric_limits<double>::epsilon();
    return plane_residual <= tolerance.distance + roundoff * frame_size &&
           curve_on_quadric(support, Edge{0, 0, {}, 0, 2 * std::numbers::pi}, sphere,
                            roundoff + (tolerance.distance / frame_size) / 3);
  };
  if (sign == 0) {
    // A constant support is used only for checking the point, never published
    // as a zero-radius conic or a native topological edge.
    if (!checked_construction(Curve{0, CurveKind::Conic, center})) {
      return uncertain();
    }
    return {SurfaceIntersectionState::Points, {}, true, {center}};
  }
  // Choose the coordinate axis least parallel to the local normal.
  int pivot = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(local_normal[i]) < std::abs(local_normal[pivot])) {
      pivot = i;
    }
  }
  std::array<long double, 3> u{}, v{};
  u[(pivot + 1) % 3] = local_normal[(pivot + 2) % 3];
  u[(pivot + 2) % 3] = -local_normal[(pivot + 1) % 3];
  const long double u_size = std::hypot(u[0], u[1], u[2]);
  for (long double &value : u) {
    value /= u_size;
  }
  for (int i = 0; i < 3; ++i) {
    v[i] = local_normal[(i + 1) % 3] * u[(i + 2) % 3] -
           local_normal[(i + 2) % 3] * u[(i + 1) % 3];
  }
  const long double section_radius = std::sqrt(gap / a2);
  for (int i = 0; i < 3; ++i) {
    u[i] *= section_radius;
    v[i] *= section_radius;
  }
  const Vec3 world_u = transform(u, false), world_v = transform(v, false);
  const auto section = ellipse(center, world_u, world_v);
  if (!section) {
    return uncertain();
  }
  if (!checked_construction(*section)) {
    return uncertain();
  }
  return {SurfaceIntersectionState::Curves, {*section}, false};
}

// Prefer a coordinate-anchored line when its finite double coefficients lie
// EXACTLY on both original planes. Unit-normal construction can introduce
// residuals even when an exact native Line representation is available.
std::optional<Curve> exact_planar_line(const Surface &a, const Surface &b)
{
  auto normal = [](const Surface &s) {
    std::array<long double,3> n;
    for (int i = 0; i < 3; ++i) {
      const int j = (i+1)%3, k = (i+2)%3;
      n[i] = (long double)s.u[j]*s.v[k]-(long double)s.u[k]*s.v[j];
    }
    return n;
  };
  const auto an = normal(a), bn = normal(b);
  std::array<long double,3> direction;
  int axis = 0;
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3, k = (i+2)%3;
    direction[i] = an[j]*bn[k]-an[k]*bn[j];
    if (!std::isfinite(direction[i])) return {};
    if (std::abs(direction[i]) > std::abs(direction[axis])) axis = i;
  }
  if (direction[axis] == 0) return {};
  const int i = (axis+1)%3, j = (axis+2)%3;
  long double ac = 0, bc = 0;
  for (int k = 0; k < 3; ++k) {
    ac += an[k]*a.origin[k]; bc += bn[k]*b.origin[k];
  }
  const long double determinant = an[i]*bn[j]-an[j]*bn[i];
  if (!std::isfinite(determinant) || determinant == 0) return {};
  Curve line;
  line.origin[axis] = 0;
  line.origin[i] = double((ac*bn[j]-bc*an[j])/determinant);
  line.origin[j] = double((an[i]*bc-bn[i]*ac)/determinant);
  for (int k = 0; k < 3; ++k) line.u[k] = double(direction[k]/direction[axis]);
  if (!finite(line.origin) || !finite(line.u)) return {};
  // Exact endpoint-expression signs at two parameters certify the complete
  // affine line; estimates above never serve as incidence certificates.
  for (const Surface *plane : {&a,&b}) for (double parameter : {0.,1.}) {
    const auto sign = detail::exact::line_plane_sign(*plane,line,parameter);
    if (!sign || *sign != 0) return {};
  }
  return line;
}

SurfaceIntersection planes(const Surface &a,
                           const Vec3 an,
                           const Surface &b,
                           const Vec3 bn,
                           const IntersectionTolerance tolerance,
                           const bool prefer_exact_planar)
{
  const Vec3 direction = cross(an, bn);
  const double sine = length(direction);
  const double offset = dot(bn, b.origin - a.origin);
  if (prefer_exact_planar && sine <= tolerance.angle) {
    // Unequal rounded normal lengths can give parallel planes a nonzero
    // cross product. Check the original tangent directions and offset.
    Curve probe;
    probe.origin = b.origin;
    for (Vec3 tangent : {a.u, a.v}) {
      probe.u = tangent;
      if (detail::exact::line_plane_sign(b, probe, 1) != 0) {
        return uncertain();
      }
    }
    probe.origin = a.origin;
    const auto incidence = detail::exact::line_plane_sign(b, probe, 0);
    if (!incidence) {
      return uncertain();
    }
    if (*incidence == 0) {
      return {SurfaceIntersectionState::Coincident, {}, false};
    }
    return std::abs(offset) <= tolerance.distance ? uncertain() : SurfaceIntersection{};
  }
  if (sine == 0) {
    if (offset == 0) {
      return {SurfaceIntersectionState::Coincident, {}, false};
    }
    return std::abs(offset) <= tolerance.distance ? uncertain() : SurfaceIntersection{};
  }
  if (sine <= tolerance.angle) {
    return uncertain();
  }
  if (prefer_exact_planar) {
    if (const auto exact = exact_planar_line(a,b))
      return {SurfaceIntersectionState::Curves,{*exact},false};
  }
  const Vec3 point = a.origin + cross(direction / sine, an) * (offset / sine);
  if (!finite(point)) {
    return uncertain();
  }
  return {SurfaceIntersectionState::Curves,
          {{0, CurveKind::Line, point, direction / sine}},
          false};
}

SurfaceIntersection plane_cylinder(const Surface &plane,
                                   const Vec3 normal,
                                   const CylinderSupport &cylinder,
                                   const IntersectionTolerance tolerance)
{
  /* Substitute the exact swept conic into the plane equation:
   * a*cos(t) + b*sin(t) + c*z + d = 0. */
  const double a = dot(normal, cylinder.u), b = dot(normal, cylinder.v);
  const double c = dot(normal, cylinder.axis);
  const double d = dot(normal, cylinder.origin - plane.origin);
  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || !std::isfinite(d)) {
    return uncertain();
  }
  if (c != 0) {
    if (std::abs(c) <= tolerance.angle * length(cylinder.axis)) {
      return uncertain();
    }
    Curve intersection{0,
                       CurveKind::Conic,
                       cylinder.origin - cylinder.axis * (d / c),
                       cylinder.u - cylinder.axis * (a / c),
                       cylinder.v - cylinder.axis * (b / c)};
    if (!finite(intersection.origin) || !finite(intersection.u) || !finite(intersection.v)) {
      return uncertain();
    }
    return {SurfaceIntersectionState::Curves, {intersection}, false};
  }

  const double radius = std::hypot(a, b);
  if (!(radius > 0) || !std::isfinite(radius)) {
    return uncertain();
  }
  const double gap = std::abs(d) - radius;
  /* A near tangency is not permission to move either input surface or drop a
   * thin region. Exact tangency has one generator; an unresolved nearby case
   * is reported to the topology stage without inventing a curve. */
  if (gap != 0 && std::abs(gap) <= tolerance.distance) {
    return uncertain();
  }
  if (gap > 0) {
    return {};
  }
  const double phase = std::atan2(b, a);
  const double delta = std::acos(std::clamp(-d / radius, -1.0, 1.0));
  SurfaceIntersection result;
  result.state = SurfaceIntersectionState::Curves;
  result.tangent = gap == 0;
  for (const double t : {phase + delta, phase - delta}) {
    const Vec3 origin = cylinder.origin + cylinder.u * std::cos(t) +
                        cylinder.v * std::sin(t);
    result.curves.push_back({0, CurveKind::Line, origin, cylinder.axis});
    if (result.tangent) {
      break;
    }
  }
  return result;
}

}  // namespace

double detail::ConeSectionEllipse::section_angle(double profile_angle) const
{
  if (eccentricity == 0) {
    return profile_angle;
  }
  const Curve unit{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}};
  const Vec3 cs = evaluate(unit, profile_angle);
  return std::atan2(gamma * (cs.y * cosine - cs.x * sine),
                    cs.x * cosine + cs.y * sine + eccentricity);
}

std::optional<detail::ConeSectionEllipse> detail::cone_section_ellipse(const Curve &base,
                                                                    Vec3 apex,
                                                                    const Surface &plane,
                                                                    Vec3 normal)
{
  const auto project = [&](Vec3 direction) {
    return double((long double)direction.x * normal.x + (long double)direction.y * normal.y +
                  (long double)direction.z * normal.z);
  };
  const Vec3 offset = base.origin - apex;
  const double axial = project(offset), b = project(base.u), c = project(base.v);
  const double amplitude = std::hypot(b, c), scale = project(plane.origin - apex) / axial;
  const double k = amplitude / axial, gamma2 = (1 - k) * (1 + k);
  if (!(gamma2 > 0 && scale > 0) || !std::isfinite(scale)) {
    return {};
  }
  if (amplitude == 0) {
    return ConeSectionEllipse{{0, CurveKind::Conic, apex + offset * scale,
                               base.u * scale, base.v * scale}};
  }
  // In the rotated profile frame, the ray fraction is scale/(1 + k*cos(t)).
  // Reparameterize the projected curve as an ordinary ellipse.
  const double cb = b / amplitude, sc = c / amplitude;
  const Vec3 p = base.u * cb + base.v * sc, q = base.v * cb - base.u * sc;
  const double gamma = std::sqrt(gamma2);
  const Curve section{0, CurveKind::Conic, apex + (offset - p * k) * (scale / gamma2),
                      (p - offset * k) * (scale / gamma2), q * (scale / gamma)};
  if (!finite(section.origin) || !finite(section.u) || !finite(section.v)) {
    return {};
  }
  return ConeSectionEllipse{section, cb, sc, k, gamma};
}

std::optional<std::vector<double>> detail::exact_conic_plane_contacts(
    const Curve &curve, const Edge &edge, const Surface &plane, size_t &work)
{
  constexpr double quarter = std::numbers::pi / 2;
  if (curve.kind != CurveKind::Conic || !std::isfinite(edge.start) ||
      !std::isfinite(edge.end) || edge.start == edge.end ||
      std::max(std::abs(edge.start), std::abs(edge.end)) >= 5 * quarter || work < 5)
  {
    return {};
  }
  work -= 5;
  std::array<bool, 4> phases{};
  int count = 0, last = 0;
  for (int phase = 0; phase < 4; ++phase) {
    const auto jet = native_endpoint_jet(curve, phase * quarter, 1);
    if (!jet) return {};
    const Curve ray{0, CurveKind::Line, jet->origin, jet->offset};
    const auto sign = exact::line_plane_sign(plane, ray, jet->parameter);
    if (!sign) return {};
    if (*sign == 0) {
      phases[phase] = true;
      ++count;
      last = phase;
    }
  }
  if (count == 0) {
    const auto side = conic_plane_support_strict_side(curve, plane);
    return side && *side ? std::optional(std::vector<double>{}) : std::nullopt;
  }
  if (count > 2) return {};
  if (count == 1) {
    // A nonconstant conic plane equation has at most two roots. If its
    // derivative vanishes here, this one root has multiplicity two.
    Surface normal_plane = plane;
    normal_plane.origin = {};
    const auto jet = native_endpoint_jet(curve, last * quarter, 1);
    if (exact::line_plane_sign(normal_plane, {0, CurveKind::Line, jet->direction}, 0) != 0) {
      return {};
    }
  }

  const auto [low, high] = std::minmax(edge.start, edge.end);
  std::vector<double> parameters;
  for (int phase = -4; phase <= 4; ++phase) {
    const double parameter = phase * quarter;
    if (phases[(phase + 4) % 4] && low <= parameter && parameter <= high) {
      parameters.push_back(parameter);
    }
  }
  if (edge.end < edge.start) std::reverse(parameters.begin(), parameters.end());
  return parameters;
}

std::optional<Curve> detail::project_rational_cone_arc(
    const Curve &base, Vec3 apex, const Surface &plane, Vec3 normal, double start, double end)
{
  constexpr double roundoff = 64 * std::numeric_limits<double>::epsilon();
  const auto project = [&](Vec3 v) {
    return (long double)v.x * normal.x + (long double)v.y * normal.y + (long double)v.z * normal.z;
  };
  const double half = (end - start) / 2;
  if (!(std::abs(half) <= std::numbers::pi / 4 + roundoff) || start + half == start ||
      start + half == end)
  {
    return {};
  }
  const double middle_weight = std::cos(half);
  const Vec3 offset = base.origin - apex;
  const Curve unit = {0, CurveKind::Conic, {}, base.u, base.v};
  const std::array<Vec3, 3> rays{offset + evaluate(unit, start),
                                offset + evaluate(unit, start + half) / middle_weight,
                                offset + evaluate(unit, end)};
  const long double h = project(plane.origin - apex);
  const long double sense = std::copysign(1.L, h);
  std::array<Vec3, 3> points;
  std::array<long double, 3> weights;
  for (int i = 0; i < 3; ++i) {
    const long double d = project(rays[i]);
    if (!(h != 0 && d * sense > 0)) {
      return {};
    }
    weights[i] = d * sense * (i == 1 ? middle_weight : 1);
    points[i] = apex + rays[i] * double(h / d);
    if (!finite(points[i])) {
      return {};
    }
  }
  const long double scale = *std::max_element(weights.begin(), weights.end());
  const Vec3 w{double(weights[0] / scale), double(weights[1] / scale), double(weights[2] / scale)};
  if (!(w.x > 0 && w.y > 0 && w.z > 0)) {
    return {};
  }
  return Curve{0, CurveKind::RationalQuadratic, points[0], points[1], points[2], w};
}

std::optional<EdgePlaneIntersection> intersect_edge_plane(
    const Model &model,
    const Edge &edge,
    const Surface &plane,
    const IntersectionTolerance tolerance,
    std::string *error,
    const bool prefer_exact_planar)
{
  auto fail = [&](const char *message) -> std::optional<EdgePlaneIntersection> {
    if (error) {
      *error = message;
    }
    return {};
  };
  const Curve *support = curve(model, edge.curve);
  const auto normal = plane_normal(plane);
  if (plane.kind != SurfaceKind::Plane || !normal || !support ||
      !finite(support->origin) || !finite(support->u) || !finite(support->v) ||
      !std::isfinite(edge.start) || !std::isfinite(edge.end) || edge.start == edge.end ||
      !std::isfinite(tolerance.distance) || tolerance.distance < 0 ||
      !std::isfinite(tolerance.angle) || tolerance.angle < 0 || tolerance.angle >= 1)
  {
    return fail("Edge/plane intersection received invalid geometry or tolerance");
  }
  if (support->kind == CurveKind::BSpline) {
    const auto hits = intersect_spline_plane(*support, edge, plane, {tolerance.distance});
    if (hits.status == SplinePlaneStatus::InvalidInput) {
      if (error) {
        *error = hits.message;
      }
      return {};
    }
    return hits.status == SplinePlaneStatus::Complete ? hits.intersection :
        EdgePlaneIntersection{EdgePlaneState::Uncertain, {}, false};
  }
  const double a = dot(*normal, support->u);
  const double b = dot(*normal, support->v);
  const double d = dot(*normal, support->origin - plane.origin);
  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(d)) {
    return fail("Edge/plane intersection overflowed its coordinate range");
  }
  EdgePlaneIntersection result;
  const double low = std::min(edge.start, edge.end);
  const double high = std::max(edge.start, edge.end);
  auto append = [&](const double t) {
    if (std::isfinite(t) && t >= low && t <= high) {
      result.parameters.push_back(t);
    }
  };
  if (support->kind == CurveKind::Line) {
    const double speed = length(support->u);
    if (!(speed > 0)) {
      return fail("Edge/plane intersection received a degenerate line");
    }
    // A normalized floating-point normal can give a nonzero denominator on
    // an exactly incident edge. Keep that edge for the bounded trim solve.
    if (prefer_exact_planar && std::abs(a) <= tolerance.angle * speed &&
        detail::exact::line_plane_sign(plane, *support, edge.start) == 0 &&
        detail::exact::line_plane_sign(plane, *support, edge.end) == 0)
    {
      result.state = EdgePlaneState::Coincident;
      return result;
    }
    if (a == 0) {
      result.state = d == 0 ? EdgePlaneState::Coincident :
                     std::abs(d) <= tolerance.distance ? EdgePlaneState::Uncertain :
                                                        EdgePlaneState::Separated;
      return result;
    }
    if (std::abs(a) <= tolerance.angle * speed) {
      // As in IntAna_IntConicQuad's bounded-line check, angular proximity
      // alone cannot decide whether a long, nearly parallel edge crosses.
      const double first_distance = a * low + d;
      const double last_distance = a * high + d;
      if (!std::isfinite(first_distance) || !std::isfinite(last_distance)) {
        return fail("Edge/plane intersection overflowed its bounded line range");
      }
      if ((first_distance > tolerance.distance && last_distance > tolerance.distance) ||
          (first_distance < -tolerance.distance && last_distance < -tolerance.distance))
      {
        return result;
      }
      if (std::abs(a * (high - low)) <= tolerance.distance) {
        return EdgePlaneIntersection{EdgePlaneState::Uncertain, {}, false};
      }
    }
    double root = -d/a;
    // Prefer a sign-certified root of the ORIGINAL plane equation. A rounded
    // normalized dot product can erase a small but nonzero constant term.
    // The bracket also covers roots that no double parameter can store exactly.
    if (prefer_exact_planar) {
      const auto isolated = detail::isolate_line_plane_root(plane,*support,[]() {});
      if (isolated) root = isolated->parameter;
    }
    append(root);
  }
  else if (support->kind == CurveKind::Conic) {
    if (!unit(cross(support->u, support->v))) {
      return fail("Edge/plane intersection received a degenerate conic");
    }
    const double radius = std::hypot(a, b);
    if (!std::isfinite(radius)) {
      return fail("Edge/plane intersection overflowed its conic coefficients");
    }
    if (radius == 0) {
      result.state = d == 0 ? EdgePlaneState::Coincident :
                     std::abs(d) <= tolerance.distance ? EdgePlaneState::Uncertain :
                                                        EdgePlaneState::Separated;
      return result;
    }
    const double gap = std::abs(d) - radius;
    if (gap != 0 && std::abs(gap) <= tolerance.distance) {
      return EdgePlaneIntersection{EdgePlaneState::Uncertain, {}, false};
    }
    if (gap > 0) {
      return result;
    }
    result.tangent = gap == 0;
    // Preserve the native affine ellipse. Only solve its scalar plane equation:
    // a*cos(t) + b*sin(t) + d = 0; no circular approximation is needed.
    const double phase = std::atan2(b, a);
    const double delta = std::acos(std::clamp(-d / radius, -1.0, 1.0));
    constexpr double period = 2 * std::numbers::pi;
    if (std::max(std::abs(low), std::abs(high)) > 1e12 || high - low > period * 100000) {
      return fail("Conic trim exceeds the supported periodic parameter range");
    }
    const int count = result.tangent ? 1 : 2;
    for (int i = 0; i < count; ++i) {
      const double root = phase + (i == 0 ? delta : -delta);
      const double first = std::ceil((low - root) / period);
      const double last = std::floor((high - root) / period);
      for (double turn = first; turn <= last; ++turn) {
        append(root + turn * period);
      }
    }
  }
  else if (support->kind == CurveKind::Cubic ||
           support->kind == CurveKind::RationalQuadratic)
  {
    if (!finite(support->w)) {
      return fail("Edge/plane intersection received nonfinite polynomial data");
    }
    Polynomial numerator;
    if (support->kind == CurveKind::Cubic) {
      if (support->u == Vec3{} && support->v == Vec3{} && support->w == Vec3{}) {
        return fail("Edge/plane intersection received a degenerate cubic");
      }
      const double c = dot(*normal, support->w);
      if (!std::isfinite(c)) {
        return fail("Edge/plane intersection overflowed its cubic coefficients");
      }
      numerator = {d, a, b, c};
    }
    else {
      if (!(support->w.x > 0) || !(support->w.y > 0) || !(support->w.z > 0) ||
          support->origin == support->v)
      {
        return fail("Edge/plane intersection received an invalid rational quadratic");
      }
      const long double w0 = support->w.x, w1 = support->w.y, w2 = support->w.z;
      const Polynomial denominator{w0, 2 * (w1 - w0), w0 - 2 * w1 + w2, 0};
      const auto poles = polynomial_roots(denominator, low, high);
      if (!poles) {
        return EdgePlaneIntersection{EdgePlaneState::Uncertain, {}, false};
      }
      if (poles->coincident || !poles->parameters.empty()) {
        return fail("Rational quadratic has a denominator pole in its edge trim");
      }
      const double d1 = dot(*normal, support->u - plane.origin);
      const double d2 = dot(*normal, support->v - plane.origin);
      if (!std::isfinite(d1) || !std::isfinite(d2)) {
        return fail("Edge/plane intersection overflowed its rational coefficients");
      }
      /* Homogeneous Bernstein numerator. Its zeros are exactly the plane
       * intersections wherever the separately checked denominator is nonzero. */
      const long double h0 = w0 * d, h1 = w1 * d1, h2 = w2 * d2;
      numerator = {h0, 2 * (h1 - h0), h0 - 2 * h1 + h2, 0};
    }
    const auto roots = polynomial_roots(numerator, low, high);
    if (!roots) {
      return EdgePlaneIntersection{EdgePlaneState::Uncertain, {}, false};
    }
    if (roots->coincident) {
      result.state = EdgePlaneState::Coincident;
      return result;
    }
    result.tangent = roots->tangent;
    for (const long double root : roots->parameters) {
      const double parameter = double(root);
      if (!std::isfinite(parameter) || parameter < low || parameter > high ||
          (parameter == 0 && root != 0) ||
          ((parameter == low || parameter == high) &&
           polynomial_sign(numerator, parameter) != std::optional<int>(0)) ||
          std::find(result.parameters.begin(), result.parameters.end(), parameter) !=
              result.parameters.end())
      {
        /* Do not merge distinct roots, or snap an interior root to a trim endpoint. */
        return EdgePlaneIntersection{EdgePlaneState::Uncertain, {}, false};
      }
      if (!finite(evaluate(*support, parameter))) {
        return fail("Edge/plane intersection overflowed its evaluated polynomial point");
      }
      append(parameter);
    }
  }
  else {
    return fail("This native curve type needs an edge/plane intersection implementation");
  }
  std::sort(result.parameters.begin(), result.parameters.end());
  result.parameters.erase(std::unique(result.parameters.begin(), result.parameters.end()),
                          result.parameters.end());
  if (edge.start > edge.end) {
    std::reverse(result.parameters.begin(), result.parameters.end());
  }
  if (!result.parameters.empty()) {
    result.state = EdgePlaneState::Points;
  }
  else {
    // A tangent point on the supporting curve can lie outside this edge.
    result.tangent = false;
  }
  return result;
}

std::optional<SurfaceIntersection> intersect_surfaces(const Model &model,
                                                     const Surface &first,
                                                     const Surface &second,
                                                     const IntersectionTolerance tolerance,
                                                     std::string *error,
                                                     const bool prefer_exact_planar)
{
  auto fail = [&](const char *message) -> std::optional<SurfaceIntersection> {
    if (error) {
      *error = message;
    }
    return {};
  };
  if (!std::isfinite(tolerance.distance) || tolerance.distance < 0 ||
      !std::isfinite(tolerance.angle) || tolerance.angle < 0 || tolerance.angle >= 1)
  {
    return fail("Surface intersection requires finite nonnegative tolerances");
  }
  if (prefer_exact_planar && first.kind == SurfaceKind::Cylinder &&
      second.kind == SurfaceKind::Cylinder)
  {
    auto parallel = intersect_parallel_cylinders(first, second, error);
    if (!parallel || parallel->state != SurfaceIntersectionState::Uncertain) {
      return parallel;
    }
    const auto factors = factor_cylinder_intersection_planes(first, second);
    if (!factors) return parallel;
    SurfaceIntersection result{SurfaceIntersectionState::Curves};
    for (const Surface &factor : *factors) {
      auto branch = intersect_surfaces(model, factor, first, tolerance, error, true);
      if (!branch || branch->state != SurfaceIntersectionState::Curves ||
          branch->tangent || branch->curves.empty())
      {
        return parallel;
      }
      for (const Curve &c : branch->curves) {
        const Edge probe{0, 0, {}, 0, c.kind == CurveKind::Conic ? 2 * std::numbers::pi : 1};
        if (!curve_on_quadric(c, probe, first) || !curve_on_quadric(c, probe, second)) {
          return parallel;
        }
      }
      result.curves.insert(result.curves.end(), branch->curves.begin(), branch->curves.end());
    }
    return result;
  }
  const Surface *plane = first.kind == SurfaceKind::Plane ? &first :
                         second.kind == SurfaceKind::Plane ? &second : nullptr;
  if (!plane) {
    return fail("This surface pair needs a native intersection implementation");
  }
  const auto normal = plane_normal(*plane);
  if (!normal) {
    return fail("Surface intersection received an invalid plane");
  }
  const Surface &other = plane == &first ? second : first;
  if (other.kind == SurfaceKind::Plane) {
    const auto other_normal = plane_normal(other);
    if (!other_normal) {
      return fail("Surface intersection received an invalid plane");
    }
    return planes(*plane, *normal, other, *other_normal, tolerance, prefer_exact_planar);
  }
  if (other.kind == SurfaceKind::Sphere) {
    const auto valid_axis = [](const Vec3 axis) {
      const double size = std::hypot(axis.x, axis.y, axis.z);
      return finite(axis) && std::isfinite(size) && size > 0;
    };
    if (!finite(other.origin) || !valid_axis(other.u) || !valid_axis(other.v) ||
        !valid_axis(other.w))
    {
      return fail("Surface intersection received an invalid sphere frame");
    }
    return plane_sphere(*plane, other, tolerance);
  }
  if (other.kind == SurfaceKind::Cone) {
    const Curve *base = curve(model, other.curve);
    if (!base || base->kind != CurveKind::Conic) {
      return fail("Cone intersection requires its native elliptic profile");
    }
    Surface through_apex = *plane;
    through_apex.origin = other.origin;
    const auto direction = conic_plane_support_strict_side(*base, through_apex, error);
    const auto apex = detail::exact::line_plane_sign(
        *plane, {0, CurveKind::Line, other.origin}, 0);
    if (!direction || !apex || !*direction || !*apex) {
      return fail("Plane/cone intersection requires a regular elliptic section");
    }
    if (*direction == *apex) {
      return SurfaceIntersection{};
    }
    if (auto section = detail::cone_section_ellipse(*base, other.origin, *plane, *normal)) {
      return SurfaceIntersection{SurfaceIntersectionState::Curves, {section->curve}};
    }
    return fail("Plane/cone section could not represent a regular ellipse");
  }
  if (prefer_exact_planar && other.kind == SurfaceKind::Cylinder) {
    Curve axis; axis.origin = plane->origin; axis.u = other.w;
    const auto axial = detail::exact::line_plane_value(*plane,axis,1);
    if (!axial) return uncertain();
    if (axial->back() == 0) return intersect_plane_cylinder_generators(*plane,other,error);
    // A nonzero original axial term must not become generators because the
    // legacy normalized dot product rounded it to zero.
    if (dot(*normal,other.w) == 0) return uncertain();
  }
  const auto cylinder = cylinder_support(model, other);
  if (!cylinder) {
    return fail("This surface pair needs a native intersection implementation");
  }
  return plane_cylinder(*plane, *normal, *cylinder, tolerance);
}

}  // namespace blender::solid
