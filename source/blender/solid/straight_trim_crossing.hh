/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_spline.hh"
#include "exact_predicates.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace blender::solid::detail {

struct StraightTrimCrossing {
  Vec3 position;
  bool exact_position = true;
  std::array<double, 2> parameters;
  std::array<exact::Expansion, 2> numerators;
  exact::Expansion denominator;
};

/** Recover the exact straight carrier of a polynomial degree-one span. Its
 * line parameter is normalized to [0, 1] over the original spline domain. */
inline std::optional<Curve> affine_spline_carrier(const Curve &curve)
{
  if (curve.kind != CurveKind::BSpline || !curve.spline) {
    return {};
  }
  const auto &spline = *curve.spline;
  if (spline.degree != 1 || spline.poles.size() != 2 || spline.weights.size() != 2 ||
      spline.weights[0] != spline.weights[1] || spline.knots.size() != 4 ||
      spline.knots[0] != spline.knots[1] || spline.knots[2] != spline.knots[3] ||
      !(spline.knots[1] < spline.knots[2]))
  {
    return {};
  }
  const Vec3 start = spline.poles[0], end = spline.poles[1];
  const Vec3 direction = end - start;
  for (int axis = 0; axis < 3; ++axis) {
    if (exact::product_sum_sign({{end[axis]}, {-start[axis]}, {-direction[axis]}}) != 0) {
      return {};
    }
  }
  return Curve{0, CurveKind::Line, start, direction};
}

/** Transport an exact ratio from a normalized line back to its spline. */
inline std::optional<exact::Expansion> affine_spline_crossing_parameter(
    const RationalBSplineCurve &spline, const StraightTrimCrossing &crossing, int side)
{
  exact::Expansion native;
  const double start = spline.knots[1], end = spline.knots[2];
  const auto &t = crossing.numerators[side];
  if (!exact::accumulate_scaled(native, crossing.denominator, start) ||
      !exact::accumulate_scaled(native, t, end) ||
      !exact::accumulate_scaled(native, t, -start))
  {
    return {};
  }
  return native;
}

/** Prove the two original line trims cross at one transverse, interior point.
 * The doubles are canonical representatives. Keep the exact ratios to detect
 * distinct contacts that round to the same split parameter. */
inline std::optional<StraightTrimCrossing> certify_straight_trim_crossing(
    const Curve &a, const Edge &edge_a, const Curve &b, const Edge &edge_b, double tolerance)
{
  using namespace exact;
  if (a.kind != CurveKind::Line || b.kind != CurveKind::Line || !(tolerance > 0) ||
      !std::isfinite(tolerance))
  {
    return {};
  }
  int axis = -1;
  StraightTrimCrossing result;
  long double magnitude = 0;
  for (int i = 0; i < 3; ++i) {
    const int j = (i + 1) % 3, k = (i + 2) % 3;
    auto candidate = product_sum({{a.u[j], b.u[k]}, {-a.u[k], b.u[j]}});
    if (!candidate) {
      return {};
    }
    if (std::abs(candidate->back()) > magnitude) {
      magnitude = std::abs(candidate->back());
      result.denominator = std::move(*candidate);
      axis = i;
    }
  }
  if (axis < 0) {
    return {};
  }
  const int j = (axis + 1) % 3, k = (axis + 2) % 3;
  const auto numerator_for = [&](Vec3 direction) {
    return product_sum({{b.origin[j], direction[k]},
                        {-a.origin[j], direction[k]},
                        {-b.origin[k], direction[j]},
                        {a.origin[k], direction[j]}});
  };
  auto first = numerator_for(b.u), second = numerator_for(a.u);
  if (!first || !second) {
    return {};
  }
  const auto &denominator = result.denominator;
  for (int i = 0; i < 3; ++i) {
    Expansion coordinate;
    if (!accumulate_scaled(coordinate, denominator, a.origin[i]) ||
        !accumulate_scaled(coordinate, *first, a.u[i]))
    {
      return {};
    }
    auto difference = coordinate;
    if (!accumulate_scaled(difference, denominator, -b.origin[i]) ||
        !accumulate_scaled(difference, *second, -b.u[i]) || difference.back() != 0)
    {
      return {};
    }
    const auto value = rounded_ratio(coordinate, denominator);
    if (!value || !accumulate_scaled(coordinate, denominator, -*value)) {
      return {};
    }
    result.position[i] = *value;
    result.exact_position &= coordinate.back() == 0;
  }
  result.numerators = {std::move(*first), std::move(*second)};
  const std::array curves{&a, &b};
  const std::array trims{&edge_a, &edge_b};
  for (int side = 0; side < 2; ++side) {
    const auto [low, high] = std::minmax(trims[side]->start, trims[side]->end);
    const auto &numerator = result.numerators[side];
    const auto value = rounded_ratio(numerator, denominator);
    if (!value || !(low < *value && *value < high)) {
      return {};
    }
    auto residual = numerator;
    if (!accumulate_scaled(residual, denominator, -*value)) {
      return {};
    }
    const bool above = (residual.back() > 0) == (denominator.back() > 0);
    const double infinity = std::numeric_limits<double>::infinity();
    const double across = residual.back() == 0 ? *value :
                                                   std::nextafter(*value, above ? infinity : -infinity);
    const Curve &curve = *curves[side];
    const long double width = std::abs((long double)across - *value);
    if (!(low < across && across < high &&
          width * std::hypot(curve.u.x, curve.u.y, curve.u.z) <= tolerance / 4 &&
          length(evaluate(curve, *value) - result.position) <= tolerance / 4))
    {
      return {};
    }
    result.parameters[side] = *value;
  }
  return result;
}

inline bool same_straight_trim_parameter(const StraightTrimCrossing &a,
                                         const StraightTrimCrossing &b)
{
  exact::Expansion difference;
  for (long double term : b.denominator) {
    if (!exact::accumulate_scaled(difference, a.numerators[0], term)) {
      return false;
    }
  }
  for (long double term : a.denominator) {
    if (!exact::accumulate_scaled(difference, b.numerators[0], -term)) {
      return false;
    }
  }
  return difference.back() == 0;
}

}  // namespace blender::solid::detail
