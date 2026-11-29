/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_parametric.hh"
#include "exact_predicates.hh"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace blender::solid::detail {
/** Prove that two complete Line/Conic trims are separated in world space,
 * including the contact uncertainty band. Their carriers may differ. */
inline bool bounded_curve_trims_separated(
    const Curve &a, const Edge &ea, const Curve &b, const Edge &eb, double tolerance)
{
  if ((a.kind != CurveKind::Line && a.kind != CurveKind::Conic) ||
      (b.kind != CurveKind::Line && b.kind != CurveKind::Conic))
  {
    return false;
  }
  const auto first = bound_curve(a, ea.start, ea.end);
  const auto second = bound_curve(b, eb.start, eb.end);
  if (!first || !second) {
    return false;
  }
  constexpr double infinity = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis) {
    if (std::nextafter(first->max[axis] + 2 * tolerance, infinity) < second->min[axis] ||
        std::nextafter(second->max[axis] + 2 * tolerance, infinity) < first->min[axis])
    {
      return true;
    }
  }
  return false;
}

/** Root-free interiors of two trims with the same native parameterization.
 * Lines are injective and Conics need a window shorter than one native period.
 * Independently constructed carriers require identical coefficients and a
 * strict gap. Touching trims require one original carrier and the same native
 * endpoint identity. The caller validates the source first. */
template<typename Visit>
bool shared_curve_trims_separated(const Model &source,const Edge &a,const Edge &b,
                                 double tolerance,Visit &&visit)
{
  visit();
  const Curve &c = *curve(source,a.curve);
  if (c.kind != CurveKind::Line && c.kind != CurveKind::Conic) return false;
  const double al = std::min(a.start,a.end),ah = std::max(a.start,a.end),
               bl = std::min(b.start,b.end),bh = std::max(b.start,b.end);
  if (!(ah <= bl || bh <= al)) return false;
  if (a.curve != b.curve) {
    visit();
    const Curve &other = *curve(source, b.curve);
    if (!(ah < bl || bh < al) || c.kind != other.kind || c.origin != other.origin ||
        c.u != other.u || c.v != other.v)
    {
      return false;
    }
  }
  if (c.kind == CurveKind::Conic) {
    visit();
    if (std::max({std::abs(al),std::abs(ah),std::abs(bl),std::abs(bh)}) > 1000000) return false;
    const auto span = exact::product_sum_sign({{2*std::numbers::pi},
        {-std::max(ah,bh)},{std::min(al,bl)}});
    if (!span || *span <= 0) return false;
  }
  for (int ai = 0; ai < 2; ++ai) for (int bi = 0; bi < 2; ++bi) {
    visit();
    const double at = ai ? a.end : a.start,bt = bi ? b.end : b.start;
    const Vec3 pa = evaluate(c,at),pb = evaluate(c,bt);
    if (std::hypot(pa.x-pb.x,pa.y-pb.y,pa.z-pb.z) > 2*tolerance) continue;
    if (at != bt || a.vertices[ai] != b.vertices[bi]) return false;
    const Vec3 point = vertex(source,a.vertices[ai])->position;
    if (length(pa-point) > tolerance || length(pb-point) > tolerance) return false;
  }
  return true;
}
}  // namespace blender::solid::detail
