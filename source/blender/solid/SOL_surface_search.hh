/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_parametric.hh"

#include <span>

namespace blender::solid {

/** Validated native support over one finite chart box. Profile curves are
 * supplied for supports whose geometry references them. */
struct SurfacePatch {
  const Surface &support;
  SurfaceDomain domain;
  const Curve *profile = nullptr;
  const Curve *other_profile = nullptr;
  /** Allow a boundary span to continue past its outer knot for a local proof.
   * Require a positive homogeneous weight throughout a rational continuation.
   * The caller still clips to the native trim. */
  bool continue_boundary_spans = false;
};

enum class SurfacePatchStatus { Unresolved, Empty, RegularArc, UniqueRoot };
struct SurfacePatchIntersection {
  SurfacePatchStatus status = SurfacePatchStatus::Unresolved;
  /** Conservative coordinate bounds of all roots inside the input box. */
  std::array<SurfaceDomain, 2> enclosure;
  /** Free coordinate for a regular arc, or held coordinate for a single root.
   * Indices 0 and 1 refer to the first chart, 2 and 3 to the second. */
  std::optional<int> coordinate;
};

/** Bound S(u,v) - T(s,t) on two native chart boxes. A contraction in three
 * coordinates proves either that every slice along the fourth has one regular
 * root, or, for one held coordinate, that its single slice has one root. A
 * disjoint correction image proves exclusion. Inconclusive boxes can still be
 * narrowed conservatively. Spline boxes must lie in single active knot spans.
 * These are outward numerical bounds with the native trigonometric error policy.
 * No trim ownership, branch joining, curve fitting or topology is inferred. */
SurfacePatchIntersection bound_surface_intersection_patch(
    const std::array<SurfacePatch, 2> &patches);

/** Restrict the proof to one chosen free coordinate. For a regular arc,
 * optionally enclose the derivative of every chart coordinate along it. */
SurfacePatchIntersection bound_surface_intersection_patch(
    const std::array<SurfacePatch, 2> &patches,
    int coordinate,
    std::array<std::array<double, 2>, 4> *derivatives = nullptr);

struct CurveSurfaceRootBounds {
  std::array<double, 2> parameter;
  SurfaceDomain chart;
};

class UVTrimClassifier;

/** Prove a unique transverse intersection of an original native curve trim
 * with a surface chart. A spline trim must lie in one active span. */
std::optional<CurveSurfaceRootBounds> bound_curve_surface_root(
    const Curve &curve, std::array<double, 2> interval, const SurfacePatch &surface);

/** Account for every root on a finite native curve trim against a surface chart.
 * Each returned enclosure owns one transverse root strictly inside its
 * subdivision cell. Tangencies and roots that cannot be assigned to one
 * cell leave the entire query unresolved. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_curve_surface_roots(
    const Curve &curve, std::array<double, 2> interval, const SurfacePatch &surface, size_t &work);

/** Use the native surface composed with its stored trim curve. The caller
 * supplies the owner chart, including its carrier curves where applicable. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_mapped_trim_surface_roots(
    const Curve &map,
    std::array<double, 2> interval,
    const SurfacePatch &owner,
    const SurfacePatch &target,
    size_t &work);

/** As above, using the exact native composition owner(map(t)) as the curve.
 * Use a validated UV trim, including when its separately stored spatial edge
 * is only a fitted approximation of the boundary. With a retained target trim,
 * an unresolved root cell may be discarded only when its entire enclosure is
 * proved exterior to that trim. Returned roots still need trim classification. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_mapped_spline_surface_roots(
    const Curve &map,
    std::array<double, 2> interval,
    const Surface &owner,
    const SurfacePatch &surface,
    size_t &work,
    const UVTrimClassifier *target_trim = nullptr);

namespace detail {
/** Enclose chart points whose spline height (x coordinate) can lie in
 * [-error, error]. The spline and requested chart must already be valid.
 * An empty result proves exclusion. An inconclusive bound retains the chart. */
std::optional<SurfaceDomain> bound_spline_height_band(const RationalBSplineSurface &spline,
                                                     SurfaceDomain chart,
                                                     double error);

/** Prove uniqueness of a trim/surface root already established inside the
 * closed box. The caller must prove existence at the supplied trim and chart. */
bool prove_unique_anchored_trim_root(const Curve &map,
                                    const std::array<double, 2> &interval,
                                    const SurfacePatch &target,
                                    SurfacePatch owner);

/** Account for all crossings of a quadric trim lifted through its native
 * chart. The caller has verified the trim and its chart. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_quadric_trim_spline_roots(
    const Curve &map,
    std::array<double, 2> interval,
    const Surface &quadric,
    const SurfacePatch &spline,
    size_t &work,
    const Curve *profile = nullptr);

/** Enclose the inverse image of a world box on a regular cylinder or sphere
 * chart, with longitude chosen for its bounded periodic interval. */
std::optional<SurfaceDomain> enclose_quadric_chart(const Surface &quadric,
                                                  const SurfaceBounds &bounds,
                                                  const SurfaceDomain &chart);

struct SpatialQuadricRoot {
  std::array<double, 2> parameter;
  double representative;
};

/** Isolate all transverse roots on the original carrier. Retain the enclosure
 * for matching lifted trims and refine the parameter used for the shared vertex.
 * A cone requires its original elliptic profile. */
std::optional<std::vector<SpatialQuadricRoot>> bound_spatial_quadric_roots(
    const Curve &curve, const Edge &edge, const Surface &quadric, size_t &work,
    const Curve *profile = nullptr);

/** Contract a single curve/face box. The first box uses (curve parameter, 0).
 * With an owner support, evaluate the curve as a UV trim of that support.
 * The caller has proved that the trim is entirely in the owner's knot domain. */
SurfacePatchIntersection bound_trim_surface_patch(const Curve &curve,
                                                   std::array<double, 2> interval,
                                                   const SurfacePatch &surface,
                                                   const SurfacePatch *owner);

/** Bound a planar Line or B-spline trim and its exact lift along the dropped coordinate,
 * including the family between the two, against a spline patch. */
SurfacePatchIntersection bound_projected_planar_trim_patch(
    const Curve &trim,
    std::array<double, 2> interval,
    const Surface &plane,
    int dropped_axis,
    const SurfacePatch &spline);

/** Find all transverse roots that persist between the native trim and its
 * planar lift. An empty result proves the whole family clears the patch. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_projected_planar_trim_roots(
    const Curve &trim,
    std::array<double, 2> interval,
    const Surface &plane,
    int dropped_axis,
    const SurfacePatch &spline,
    size_t &work);

/** Prove one transverse root in this box throughout the interpolation from
 * the spatial trim to its lift through the original owner chart. The caller
 * encloses both roots in the box and verifies finite trim ownership. For a
 * cylinder with a planar neighbor, also include the lift projected along the
 * cylinder axis to the exact boundary plane, when supplied. */
bool prove_common_trim_surface_root(const Curve &spatial,
                                   const Curve &map,
                                   const Surface &owner,
                                   std::array<double, 2> interval,
                                   const SurfacePatch &target,
                                   const Curve *owner_profile = nullptr,
                                   const Surface *boundary_plane = nullptr);

/** For a verified planar rational Bézier trim, prove a unique nearby point on
 * the original quadric in every in-plane fiber, ordered monotonically across
 * those fibers. A caller separately establishes finite face and rim ownership. */
bool prove_planar_quadric_section_rim(const Curve &curve,
                                    const Edge &trim,
                                    const Surface &plane,
                                    const Surface &quadric,
                                    double distance,
                                    size_t &work);

/** Verify an already-discovered endpoint against the original Plane and
 * Cylinder at its angular enclosure, before localizing a stretched section. */
bool prove_cylinder_section_endpoint(const Surface &plane,
                                     const Surface &cylinder,
                                     Vec3 anchor,
                                     double angle,
                                     double tolerance);
}

/** Account for every transverse root of plane(S(map(t))) along a validated
 * native UV trim. Bounds retain the trim's original parameter and UV chart.
 * Unresolved contacts, endpoint roots, and exhausted work return no result. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_mapped_spline_plane_roots(
    const Curve &map, const Edge &edge, const Surface &spline, const Surface &plane, size_t &work);

namespace detail {
/** Allow a strictly interior root's enclosure to touch a known native vertex's
 * parameter. The caller must reconcile the enclosure with that vertex using
 * the original spatial edge. Flags are in increasing parameter order. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_vertex_trim_plane_roots(
    const Curve &map, const Edge &edge, const Surface &spline, const Surface &plane,
    std::array<bool, 2> known_ends, size_t &work);
}

/** Find transverse intersections of a lifted spline or quadric chart trim
 * against an affine Cylinder, Sphere or Cone. A Cone requires its profile.
 * Bounds use the owner chart. The implicit
 * cutter equation avoids choosing a periodic angular chart during root discovery. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_mapped_quadric_roots(
    const Curve &map, const Edge &edge, const Surface &owner, const Surface &quadric, size_t &work,
    const Curve *profile = nullptr);

/** Prove that a B-spline chart has a regular, one-to-one planar projection.
 * Work exhaustion leaves it unproved. */
bool prove_regular_spline_projection(const RationalBSplineSurface &spline,
                                     SurfaceDomain domain,
                                     size_t &work);

/** Certify a proposed cubic intersection and its two chart maps on [0, 1].
 * Their common free coordinate must be affine and each fit must stay within
 * the certified patch. This bounds distance to the original intersection. */
std::optional<double> bound_surface_intersection_fit(const std::array<SurfacePatch, 2> &patches,
                                                     const Curve &spatial,
                                                     const std::array<Curve, 2> &maps,
                                                     int coordinate,
                                                     double tolerance,
                                                     size_t &work);

struct SurfaceJunction {
  std::array<SurfaceDomain, 2> enclosure;
  Vec3 position;
  /** Upper bound on the world-space distance from position to the root. */
  double radius = 0;
};

/** Prove a unique transverse junction of both charted supports with a
 * Plane, Cylinder or Sphere constraint inside the supplied boxes.
 * Uses the same numerical policy as bound_surface_intersection_patch.
 * The caller still needs to verify finite trim ownership. */
std::optional<SurfaceJunction> bound_surface_junction(
    const std::array<SurfacePatch, 2> &patches, const Surface &constraint);

namespace detail {
/** Locate and prove a local junction of two spline supports with a plane.
 * The seeds guide the search inside the supplied charts. The proof applies
 * to its returned enclosure; it does not establish finite trim ownership. */
std::optional<SurfaceJunction> locate_spline_plane_junction(
    const std::array<SurfacePatch, 2> &patches,
    const Surface &plane,
    const std::array<SurfaceUV, 2> &seeds,
    double max_radius,
    size_t &work);
}  // namespace detail

struct SurfacePatchCoverageOptions {
  size_t max_boxes = 16384, max_comparisons = 1048576;
  int max_depth = 32;
};

enum class SurfacePatchCoverageStatus { InvalidInput, Complete, Unresolved, Limit };
struct SurfacePatchCoverage {
  SurfacePatchCoverageStatus status = SurfacePatchCoverageStatus::InvalidInput;
  size_t visited = 0, comparisons = 0, covered = 0, excluded = 0;
};

/** Prove that all support intersections in the two input charts are covered
 * by the supplied arc boxes. Each supplied box must prove one regular arc.
 * Uncovered candidates are subdivided or contracted only when the interval
 * solver retains all of their roots. An empty list can prove separation.
 * The caller establishes branch joins, finite-trim ownership and curve fits. */
SurfacePatchCoverage certify_surface_patch_coverage(const std::array<SurfacePatch, 2> &charts,
                                                     std::span<const SurfaceCandidate> arc_boxes,
                                                     SurfacePatchCoverageOptions options = {});

namespace detail {
/** Account for every intersection that can reach both retained faces. A root
 * cell must be covered by one supplied regular arc or be proved exterior to
 * a finite trim. The caller resolves ownership along each supplied arc. */
SurfacePatchCoverage certify_trimmed_surface_coverage(
    const std::array<SurfacePatch, 2> &charts,
    std::span<const SurfaceCandidate> arc_boxes,
    const std::array<const UVTrimClassifier *, 2> &trims,
    SurfacePatchCoverageOptions options,
    size_t &trim_work);

/** Ray roots on a finite face. A chart box that strictly clears the
 * retained trim cannot contribute a crossing or an unresolved contact. */
std::optional<std::vector<CurveSurfaceRootBounds>> bound_trimmed_surface_ray_roots(
    const Curve &ray,
    std::array<double, 2> interval,
    const SurfacePatch &surface,
    const UVTrimClassifier &trim,
    size_t &work);

/** Sign of dot(cross(dS/du, dS/dv), direction) throughout a spline chart enclosure. */
std::optional<int> spline_patch_normal_sign(const RationalBSplineSurface &spline,
                                           SurfaceDomain domain,
                                           Vec3 direction);

/** Prove that the finite trimmed faces have no common point. A pair of
 * chart enclosures can also be excluded when an entire enclosure strictly
 * clears the corresponding trim, including its boundary. A null classifier
 * keeps its complete chart. */
SurfacePatchCoverage certify_trimmed_surface_clearance(
    const std::array<SurfacePatch, 2> &charts,
    const std::array<const UVTrimClassifier *, 2> &trims,
    SurfacePatchCoverageOptions options,
    size_t &trim_work);

/** Enclose a small clamped Bézier patch by restricting its homogeneous
 * control net to the requested chart rectangle before bounding the poles. */
std::optional<SurfaceBounds> bound_small_bezier_patch_hull(
    const RationalBSplineSurface &spline, SurfaceDomain domain);

/** Build a conservative exclusion test for trim intervals against a swept rational
 * quadratic. A positive result excludes the complete target chart. */
std::function<bool(double, double)> make_spline_sweep_trim_exclusion(
    const Curve &curve, const SurfacePatch &target, const SurfacePatch *owner,
    const Surface *projection_plane, int dropped_axis);

struct ProjectedPlaneTrim {
  // The trim uses these two unchanged world coordinates.
  std::array<int, 2> axes;
  std::optional<SurfaceDomain> bounds;
  const UVTrimClassifier *region = nullptr;
};

/** Prove disjointness from a finite plane trim using its exact plane equation
 * and native spline interval enclosures. Both budgets decrease on failed trials. */
bool certify_spline_plane_clearance(const RationalBSplineSurface &spline,
                                    SurfaceDomain domain,
                                    const UVTrimClassifier *spline_trim,
                                    const Surface &plane,
                                    const ProjectedPlaneTrim &plane_trim,
                                    size_t &boxes,
                                    size_t &trim_work);
}  // namespace detail

enum class SurfaceSearchStatus { InvalidInput, Separated, Partial, Unresolved, Limit };

struct SurfaceSearchOptions {
  SurfaceTraceOptions tracing;
  double parameter_resolution = 1.0 / 8;
  size_t max_box_visits = 262144;
  size_t max_corrections = 32768;
  size_t max_traces = 128;
  size_t max_trace_points = 131072;
  size_t max_association_checks = 4000000;
  /** A proximity association only, in normalized UV/UV coordinates. It does not
   * certify that nearby seeds belong to the same branch. All seeds are retained. */
  double association_distance = 1e-4;
};

struct SurfaceSearchSeed {
  SurfaceIntersectionPoint point;
  size_t candidate = 0;
  /** An optional nearby trace, not a certified topological branch identity. */
  std::optional<size_t> nearby_trace;
};

struct SurfaceSearchFailure {
  size_t candidate = 0;
  SurfaceSolveStatus last_status = SurfaceSolveStatus::NoConvergence;
  /** Some trial met a singular local Jacobian; this is not a tangency certificate. */
  bool singular_trial = false;
};

struct SurfaceIntersectionSearch {
  SurfaceSearchStatus status = SurfaceSearchStatus::InvalidInput;
  SurfaceCandidates cover;
  std::vector<SurfaceSearchSeed> seeds;
  std::vector<SurfaceIntersectionTrace> traces;
  std::vector<SurfaceSearchFailure> unresolved;
  size_t corrections = 0;
  /** Prefix of cover.pairs whose bounded seed trials have finished. This does
   * not certify root completeness in those cells. Later cells remain unsearched. */
  size_t processed_candidates = 0;
  size_t trace_points = 0;
  size_t association_checks = 0;
};

/** Search conservative support-chart candidates for regular intersection seeds,
 * then trace from automatically found seeds. Retain candidate provenance and
 * unsuccessful cells. No original primitive recognition or viewport mesh is used.
 *
 * Separated is returned ONLY for an empty Complete conservative cover. Partial
 * means regular intersection evidence was found; it does NOT certify all branches.
 * Center/offset seed trials cannot exclude other roots, tiny interior loops,
 * tangencies or coincident regions in the same cell. Proximity associations keep
 * every seed and never certify or delete a topological branch. All these cases
 * need graph reconciliation and completeness checks before Boolean publication.
 * Failed traces contain diagnostic samples, never publishable cut topology. */
SurfaceIntersectionSearch search_surface_intersections(
    const ParametricSurface &first,
    const ParametricSurface &second,
    SurfaceSearchOptions options = {});

namespace detail {
/** Stop the numerical search at the first regular trace in candidate order.
 * The caller still needs a completeness proof or the full search. */
SurfaceIntersectionSearch find_surface_intersection_proposal(const ParametricSurface &first,
                                                             const ParametricSurface &second,
                                                             SurfaceSearchOptions options);
}  // namespace detail

}  // namespace blender::solid
