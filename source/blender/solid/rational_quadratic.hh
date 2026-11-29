/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_geometry.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace blender::solid::detail {

inline std::array<long double, 2> quadratic_roots(long double a, long double b, long double c)
{
  const long double missing = std::numeric_limits<long double>::quiet_NaN();
  if (a == 0) {
    return {b == 0 ? missing : -c / b, missing};
  }
  const long double discriminant = std::fma(b, b, -4 * a * c);
  if (discriminant < 0) {
    return {missing, missing};
  }
  if (discriminant == 0) {
    return {-b / (2 * a), missing};
  }
  const long double q = -(b + std::copysign(std::sqrt(discriminant), b)) / 2;
  return {q / a, c / q};
}

inline std::array<long double, 3> rational_quadratic_ordinates(const Curve &curve,
                                                              Vec3 origin,
                                                              Vec3 direction)
{
  const auto projection = [&](Vec3 p) {
    return (static_cast<long double>(p.x) - origin.x) * direction.x +
           (static_cast<long double>(p.y) - origin.y) * direction.y +
           (static_cast<long double>(p.z) - origin.z) * direction.z;
  };
  return {projection(curve.origin), projection(curve.u), projection(curve.v)};
}

/** Bernstein coefficients of half the numerator of the projected derivative.
 * The derivative's actual denominator is positive over the Bézier interval. */
inline std::array<long double, 3> rational_quadratic_derivative(
    const Curve &curve, const std::array<long double, 3> &ordinates)
{
  const long double w0 = curve.w.x, w1 = curve.w.y, w2 = curve.w.z;
  return {w0 * w1 * (ordinates[1] - ordinates[0]),
          w0 * w2 * (ordinates[2] - ordinates[0]) / 2,
          w1 * w2 * (ordinates[2] - ordinates[1])};
}

inline std::array<long double, 2> rational_quadratic_extrema(
    const Curve &curve, const std::array<long double, 3> &ordinates)
{
  const auto [d0, d1, d2] = rational_quadratic_derivative(curve, ordinates);
  return quadratic_roots(d0 - 2 * d1 + d2, 2 * (d1 - d0), d0);
}

inline std::array<long double, 3> trim_quadratic_bernstein(
    const std::array<long double, 3> &c, double start, double end)
{
  const long double a = start, b = end;
  const long double u = std::lerp(c[0], c[1], a), v = std::lerp(c[1], c[2], a);
  return {std::lerp(u, v, a), std::lerp(u, v, b),
          std::lerp(std::lerp(c[0], c[1], b), std::lerp(c[1], c[2], b), b)};
}

inline long double rational_quadratic_ordinate(const Curve &curve,
                                               const std::array<long double, 3> &ordinates,
                                               long double t)
{
  const long double s = 1 - t;
  const long double a = curve.w.x * s * s, b = curve.w.y * 2 * s * t, c = curve.w.z * t * t;
  return (a * ordinates[0] + b * ordinates[1] + c * ordinates[2]) / (a + b + c);
}

/** Recover a candidate parameter using the homogeneous barycentric weights.
 * The caller must check the trim interval and evaluate the positional residual. */
inline double rational_quadratic_parameter(const Curve &curve, Vec3 point)
{
  const Vec3 u = curve.u - curve.origin, v = curve.v - curve.origin;
  const Vec3 offset = point - curve.origin;
  const Vec3 normal = cross(u, v);
  const int axis = std::abs(normal.x) >= std::max(std::abs(normal.y), std::abs(normal.z)) ? 0 :
                       std::abs(normal.y) >= std::abs(normal.z) ? 1 : 2;
  const int j = (axis + 1) % 3, k = (axis + 2) % 3;
  const auto determinant = [&](Vec3 a, Vec3 b) {
    return (long double)a[j] * b[k] - (long double)a[k] * b[j];
  };
  const long double denominator = determinant(u, v);
  const long double b = determinant(offset, v) / denominator;
  const long double c = determinant(u, offset) / denominator;
  const long double first = (1 - b - c) / curve.w.x;
  const long double middle = b / curve.w.y;
  const long double last = c / curve.w.z;
  // Choose the better conditioned endpoint coordinate. Neither formula
  // subtracts two parameters near the opposite endpoint.
  return first >= last ? double(middle / (2 * first + middle)) :
                         double(2 * last / (2 * last + middle));
}

}  // namespace blender::solid::detail
