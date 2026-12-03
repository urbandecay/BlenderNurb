/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_spline.hh"

#include <functional>

namespace blender::solid {

using SurfaceUV = std::array<double, 2>;
struct SurfaceDomain {
  SurfaceUV min{0, 0}, max{1, 1};
};
using SurfaceSample = SplineSurfaceSample;
SurfaceSample evaluate_sphere_chart(const Surface &surface, SurfaceUV uv);
struct SurfaceBounds {
  Vec3 min, max;
};
/** Conservative curve interval enclosure. Source curve data must already be valid.
 * Invalid domains, nonfinite bounds and unresolved rational denominators fail. */
std::optional<SurfaceBounds> bound_curve(const Curve &curve, double start, double end);

/** Immutable, owned support geometry and an explicit finite rectangular chart. This chart
 * is NOT a face's trimming region. Periodic seams and holes must be handled by the caller.
 * No geometry from viewport tessellation is involved. */
struct ParametricSurface {
  SurfaceDomain domain;
  std::function<std::optional<SurfaceSample>(SurfaceUV)> evaluate;
  /** Conservative support bounds on a subchart. Missing bounds cannot prove separation. */
  std::function<std::optional<SurfaceBounds>(SurfaceDomain)> bounds = {};
};

/** Native chart conventions:
 * Plane: plane coefficients; Extrusion: normalized profile fraction and sweep fraction;
 * Sphere: longitude and latitude in radians; Cylinder: angle in radians and axial coefficient;
 * Cone: base-curve parameter and fraction from base to apex;
 * Blend: theta and polynomial parameter; Ruled: profile fraction and ruling fraction;
 * BSpline: original active knot domains, without normalization.
 * Affine frames and original curve parameterizations are retained. Both factories own
 * copies, so editing or destroying the source cannot change an in-flight solve. */
std::optional<ParametricSurface> parametric_surface(const Model &model,
                                                   Id surface_id,
                                                   SurfaceDomain domain,
                                                   std::string *error = nullptr);
std::optional<ParametricSurface> parametric_surface(const RationalBSplineSurface &surface,
                                                   std::string *error = nullptr);

std::optional<SurfaceBounds> bound_surface(const Model &model,
                                          Id surface_id,
                                          SurfaceDomain domain);
std::optional<SurfaceBounds> bound_surface(const RationalBSplineSurface &surface,
                                          SurfaceDomain domain);

struct SurfaceCandidate {
  SurfaceDomain first, second;
};
enum class SurfaceCandidateStatus { Complete, InvalidInput, Unresolved, Limit };
struct SurfaceCandidates {
  SurfaceCandidateStatus status = SurfaceCandidateStatus::InvalidInput;
  std::vector<SurfaceCandidate> pairs;
  size_t visited = 0;
};
/** Conservative four-parameter subdivision. Complete means every unexcluded parameter
 * pair is covered by a returned candidate, NOT that intersections have been solved.
 * An empty Complete result proves support separation. Loose/unsupported bounds and
 * exhausted work budgets never imply separation. Candidates need intersection solving,
 * branch reconciliation and face trimming before any Boolean topology is constructed. */
SurfaceCandidates surface_candidates(const ParametricSurface &first,
                                      const ParametricSurface &second,
                                      double parameter_resolution = 1.0 / 16,
                                      double distance_tolerance = 1e-9,
                                      size_t max_visits = 262144);

namespace detail {
/** Visit candidate boxes in subdivision order and stop when the visitor returns false.
 * A stopped walk is unresolved. A complete empty cover alone proves separation. */
SurfaceCandidates visit_surface_candidates_until(
    const ParametricSurface &first,
    const ParametricSurface &second,
    double parameter_resolution,
    double distance_tolerance,
    size_t max_visits,
    const std::function<bool(const SurfaceCandidate &, size_t)> &visit);
}  // namespace detail

struct SurfaceSeparation {
  SurfaceCandidateStatus status;
  size_t visited;
};

/** Complete certifies separation of the two supplied charts. Stop at the
 * first unresolved box; no intersection or contact is inferred from it. */
SurfaceSeparation prove_surface_separation(const ParametricSurface &first,
                                          const ParametricSurface &second,
                                          double parameter_resolution,
                                          double distance_tolerance,
                                          size_t max_visits);

enum class SurfaceSolveStatus { Converged, InvalidInput, Singular, NoConvergence, Limit };
struct SurfaceIntersectionPoint {
  SurfaceUV first, second;
  Vec3 position;
  /** Measured separation of the two evaluated supports, in model units. */
  double residual = 0;
};
struct SurfaceCorrection {
  SurfaceSolveStatus status = SurfaceSolveStatus::InvalidInput;
  std::optional<SurfaceIntersectionPoint> point;
};
struct SurfaceTraceOptions {
  double distance_tolerance = 1e-9;
  double chord_tolerance = 1e-4;
  double max_step = .05;
  double min_step = 1e-8;
  double angle_tolerance = 1e-10;
  size_t max_points = 16384;
  int max_iterations = 32;
};

struct SurfaceInversion {
  SurfaceSolveStatus status = SurfaceSolveStatus::InvalidInput;
  SurfaceUV uv{};
  double residual = 0;
};
/** Recover local chart coordinates for a point on a support from a nearby UV seed.
 * This is bounded local inversion, not global closest-point search: a stationary point
 * farther than distance_tolerance from the target is NoConvergence. Singular charts
 * (including sphere poles/cone apices) require a different chart, not invented UVs. */
SurfaceInversion invert_surface_point(const ParametricSurface &surface,
                                      Vec3 point,
                                      SurfaceUV seed,
                                      SurfaceTraceOptions options = {});

/** Correct a nearby UV/UV seed using a scaled, damped four-variable Newton solve.
 * A local arclength constraint resolves the intersection's free parameter. No global
 * root discovery is implied; a missed seed is not a certificate of separation. Tangent,
 * coincident and singular configurations are explicitly unresolved. */
SurfaceCorrection correct_surface_intersection(const ParametricSurface &first,
                                                const ParametricSurface &second,
                                                SurfaceUV first_seed,
                                                SurfaceUV second_seed,
                                                SurfaceTraceOptions options = {});

enum class SurfaceTraceEnd { Boundary, Closed, Singular, NoConvergence, Limit, InvalidInput };
struct SurfaceIntersectionTrace {
  SurfaceTraceEnd end = SurfaceTraceEnd::InvalidInput;
  std::vector<SurfaceIntersectionPoint> points;
  double max_residual = 0;
  /** Largest measured corrected midpoint deviation from a segment midpoint.
   * This is an adaptive sampling check, NOT a certified global fitting error. */
  double max_midpoint_deviation = 0;
};

/** Trace one regular intersection branch in both directions from a nearby seed.
 * Endpoints remain on both supports. Boundary endpoints solve with the boundary
 * parameter fixed. Work is bounded; failures retain diagnostic samples only.
 * This is support geometry groundwork: it does NOT discover every branch, classify
 * tangencies/overlaps, trim to faces, or create a Boolean result or stored edge. */
SurfaceIntersectionTrace trace_surface_intersection(const ParametricSurface &first,
                                                     const ParametricSurface &second,
                                                     SurfaceUV first_seed,
                                                     SurfaceUV second_seed,
                                                     SurfaceTraceOptions options = {});

}  // namespace blender::solid
