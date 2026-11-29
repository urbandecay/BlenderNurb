/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_intersections.hh"
#include "exact_predicates.hh"

#include <functional>
#include <span>

namespace blender::solid::detail {

struct ExactSplineCoefficient {
  exact::Expansion numerator;
  exact::Expansion denominator;
};

/** Isolate roots of a continuous scalar spline supplied one Bernstein span
 * at a time. The predicate confirms uncertain endpoint signs as exact zeros.
 * If requested, exactly affine, commonly scaled spans may return a proved
 * rational root in two adjacent doubles. Nearest-parameter mode can also
 * retain a transverse bracket when its scalar residual meets the requested
 * tolerance. Consumers must verify its geometric correspondence. */
SplinePlaneIntersection isolate_exact_spline_roots(
    std::span<const double> breaks,
    const std::function<std::vector<ExactSplineCoefficient>(double, double)> &bernstein_span,
    const std::function<bool(double)> &is_root,
    SplinePlaneOptions options,
    size_t *aggregate_work = nullptr,
    bool allow_affine_rounding = false);

/** Use the ordinary plane root search while sharing its work with a junction batch.
 * A caller checking an already shared vertex can request rounded endpoint candidates.
 * It must verify their attachment separately before using them as topology. */
SplinePlaneIntersection intersect_spline_plane_with_work(const Curve &support,
                                                         const Edge &edge,
                                                         const Surface &plane,
                                                         SplinePlaneOptions options,
                                                         size_t *aggregate_work,
                                                         bool allow_rounded_trim_endpoints = false);

/** Canonical representative for a previously isolated simple rounded root.
 * When the original evaluated point is off-plane, enclose the whole bracket
 * before allowing an exactly incident representative. */
std::optional<Vec3> represented_spline_plane_root(const Curve &curve,
                                                 const Surface &plane,
                                                 const SplinePlaneRoot &root,
                                                 double tolerance);

/** Round the exact Cartesian point of an affine plane-height root. The
 * returned point need not lie on the plane after rounding. When paired is
 * supplied, prove both curves have the same exact point at the root. */
std::optional<Vec3> canonical_affine_spline_plane_root(const Curve &curve,
                                                      const Surface &plane,
                                                      const SplinePlaneRoot &root,
                                                      double tolerance,
                                                      size_t &work,
                                                      const Curve *paired = nullptr);

/** Materialize the sections at the representatives of already isolated roots.
 * Rounded sections still need a separate proof at both finite face trims. */
SplinePlaneSectionCurves build_spline_plane_isolines(const Surface &support,
                                                     const Surface &plane,
                                                     SplineSurfacePlaneSections roots,
                                                     double tolerance,
                                                     size_t max_verification_visits);

/** On a straight trim inside one polynomial knot rectangle, prove exactly
 * one simple crossing of the original plane by the original surface. */
bool spline_plane_crosses_chart_segment(const RationalBSplineSurface &surface,
                                        Vec3 start,
                                        Vec3 end,
                                        const Surface &plane,
                                        size_t &work);

/** Given matching knot bases and proportional positive weights, prove a shared invertible affine
 * projection and return the world coordinate along which to compare heights. */
std::optional<int> common_spline_projection_height(const RationalBSplineSurface &a,
                                                   const RationalBSplineSurface &b,
                                                   size_t &remaining_work);

/** Prove the same invertible affine projection on two independent spline bases.
 * Both surfaces use the same parameter domain. Return the height axis. */
std::optional<int> independent_spline_projection_height(const RationalBSplineSurface &a,
                                                        const RationalBSplineSurface &b,
                                                        size_t &remaining_work);

/** Prove an affine height field and construct its diagonal zero set in the
 * chart. The returned line maps [0,1] to the exact chart boundary endpoints. */
std::optional<Curve> exact_affine_spline_diagonal(const RationalBSplineSurface &height_field,
                                                const SurfaceDomain &chart,
                                                size_t *weighted_work = nullptr);

/** On a uniform biquadratic height field, prove two distinct straight zero
 * lines crossing the full chart. Return both or no supported section. */
std::optional<std::array<Curve, 2>> exact_quadratic_spline_diagonals(
    const RationalBSplineSurface &height_field, const SurfaceDomain &chart);

SplinePlaneSectionCurves build_common_chart_spline_sections(
    const Surface &first,
    const Surface &second,
    SplinePlaneOptions options,
    double correspondence_tolerance,
    size_t max_verification_visits);

}  // namespace blender::solid::detail
