/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "exact_predicates.hh"

#include <algorithm>
#include <numbers>

namespace blender::solid::detail {
/** The original conic parameter intervals cover one full loop. */
inline bool complete_conic_parameter_cover(std::vector<std::pair<double, double>> &intervals)
{
  std::ranges::sort(intervals);
  double end = 0;
  for (const auto &[low, high] : intervals) {
    if (low != end || !(high > low)) {
      return false;
    }
    end = high;
  }
  return end == 2 * std::numbers::pi;
}

/** Compare full conic disks in their common plane. A positive definite
 * difference of their two shape matrices gives larger support in every
 * planar direction, proving strict containment even at small separations. */
inline bool strictly_contains_conic_disk(const Curve &outer, const Curve &inner, Vec3 shift = {})
{
  using namespace exact;
  if (outer.kind != CurveKind::Conic || inner.kind != CurveKind::Conic) {
    return false;
  }
  for (int axis = 0; axis < 3; ++axis) {
    if (product_sum_sign({{outer.origin[axis]}, {shift[axis]}, {-inner.origin[axis]}}) != 0) {
      return false;
    }
  }
  const Surface plane{0, SurfaceKind::Plane, {}, outer.u, outer.v};
  if (line_plane_sign(plane, {0, CurveKind::Line, inner.u}, 0) != 0 ||
      line_plane_sign(plane, {0, CurveKind::Line, inner.v}, 0) != 0)
  {
    return false;
  }
  for (int omitted = 0; omitted < 3; ++omitted) {
    const int x = (omitted + 1) % 3, y = (omitted + 2) % 3;
    const auto rank = product_sum_sign({{outer.u[x], outer.v[y]}, {-outer.u[y], outer.v[x]}});
    if (!rank) {
      return false;
    }
    if (*rank == 0) {
      continue;
    }
    const auto difference = [&](int i, int j) {
      return product_sum({{outer.u[i], outer.u[j]}, {outer.v[i], outer.v[j]},
                          {-inner.u[i], inner.u[j]}, {-inner.v[i], inner.v[j]}});
    };
    const auto xx = difference(x, x), yy = difference(y, y), xy = difference(x, y);
    if (!xx || !yy || !xy || xx->back() <= 0 || yy->back() <= 0) {
      return false;
    }
    Expansion determinant{0};
    for (long double term : *xx) {
      if (!accumulate_scaled(determinant, *yy, term)) {
        return false;
      }
    }
    for (long double term : *xy) {
      if (!accumulate_scaled(determinant, *xy, -term)) {
        return false;
      }
    }
    return determinant.back() > 0;
  }
  return false;
}

}  // namespace blender::solid::detail
