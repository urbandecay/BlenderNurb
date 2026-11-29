/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_geometry.hh"

namespace blender::solid {

struct IntersectionTolerance {
  double distance = 1e-9;
  double angle = 1e-12;
};

enum class SurfaceIntersectionState { Separated, Curves, Coincident, Uncertain, Points };

struct SurfaceIntersection {
  SurfaceIntersectionState state = SurfaceIntersectionState::Separated;
  /** Unbounded support curves, in the existing Solid parameterization.
   * Face boundaries must trim these before creating topology. */
  std::vector<Curve> curves;
  bool tangent = false;
  /** Isolated support contacts, not zero-radius curves or topology vertices.
   * Positions are rounded constructions; face trims/event identities still need resolving. */
  std::vector<Vec3> points = {};
};

enum class EdgePlaneState { Separated, Points, Coincident, Uncertain };

struct EdgePlaneIntersection {
  EdgePlaneState state = EdgePlaneState::Separated;
  /** Parameters on the original curve, ordered in the edge's traversal direction.
   * Keep both occurrences at a periodic seam; they bound different intervals. */
  std::vector<double> parameters;
  bool tangent = false;
};

enum class SplinePlaneStatus { Complete, InvalidInput, Unresolved, Limit };
struct SplinePlaneOptions {
  /** World-space bound for constructing an approximate root parameter. Zero
   * accepts only parameter roots established exactly by the interval arithmetic. */
  double distance_tolerance = 1e-9;
  size_t max_visits = 65536;
  size_t max_coefficient_updates = 4194304;
  /** Require a proved nearest stored parameter for any approximate root.
   * Exact roots retain their original parameter and equal interval bounds. */
  bool nearest_parameter = false;
};
struct SplinePlaneRoot {
  double parameter = 0;
  /** Isolating interval on the ORIGINAL spline parameter. Equal bounds denote
   * an exact parameter root. A nonzero interval contains one simple root. */
  double lower = 0, upper = 0;
  bool tangent = false;
};
struct SplinePlaneIntersection {
  SplinePlaneStatus status = SplinePlaneStatus::InvalidInput;
  EdgePlaneIntersection intersection;
  /** Same traversal order as intersection.parameters; empty on failure. */
  std::vector<SplinePlaneRoot> roots;
  size_t visited = 0, coefficient_updates = 0;
  std::string message;
};
/** Native positive-weight B-spline edge/plane intersection, degree <= 32.
 * Each active knot span is converted to a bounded homogeneous Bernstein
 * numerator. Sign variation and subdivision account for every root before
 * returning Complete. No polyline, fitted curve or source knot insertion is used.
 * Rounded operations use outward long-double intervals, not exact-rational
 * algebra. Ambiguous signs, unresolved tangencies, precision or work exhaustion
 * return no partial roots. Exact endpoint/knot contacts retain their parameters;
 * distinct approximate roots are never merged by proximity. A partly coplanar
 * edge is unresolved; a wholly coplanar edge is Coincident. Explicit work caps
 * cover coefficient construction and subdivision; input validation is separate.
 * Face trimming, event reconciliation and complete surface cuts remain separate. */
SplinePlaneIntersection intersect_spline_plane(const Curve &support,
                                               const Edge &edge,
                                               const Surface &plane,
                                               SplinePlaneOptions options = {});

struct SurfaceDomain;
enum class SplinePlaneSectionState {
  Separated,
  Isolines,
  Diagonal,
  Curved,
  Coincident,
  Unresolved,
  PointContacts,
};
struct SplinePlaneIsoline {
  /** 0 fixes u, 1 fixes v. The other coordinate spans varying_interval. */
  int fixed_axis = 0;
  SplinePlaneRoot root;
  std::array<double, 2> varying_interval{};
};
struct SplineSurfacePlaneSections {
  SplinePlaneStatus status = SplinePlaneStatus::InvalidInput;
  SplinePlaneSectionState state = SplinePlaneSectionState::Unresolved;
  std::vector<SplinePlaneIsoline> isolines;
  /** Exact native coordinates of a zero set consisting only of isolated points. */
  std::vector<std::array<double, 2>> point_contacts;
  size_t visited = 0, coefficient_updates = 0;
  std::string message;
};
/** Complete plane zero set in a rectangular native spline chart when the
 * weighted plane heights of the active control net separate into a
 * univariate spline times a strictly positive transverse factor. Exact
 * coefficient comparisons also prove separation, coincidence, or isolated
 * contact on knot lines and chart boundaries of a one-sided control net.
 * Root brackets apply to the fixed native parameter of the whole isoline.
 * The root tolerance controls the reference curve's residual only. Results
 * are chart descriptors. Spatial fitting, face trims, embedding and cut
 * topology require their own checks. An unproved family returns no isolines. */
SplineSurfacePlaneSections intersect_spline_surface_plane(
    const Surface &support,
    const SurfaceDomain &chart,
    const Surface &plane,
    SplinePlaneOptions options = {});

struct SplinePlaneSectionCurve {
  std::array<double, 2> interval{};
  bool tangent = false;
  Curve spatial;
  /** Same native parameter as spatial. First map uses spline coordinates. */
  std::array<Curve, 2> parameter_curves;
  /** Bound on chart displacement from rounding an internal knot crossing.
   * Trimming must independently confirm the original spatial border roots. */
  double spline_uv_error = 0;
};
struct SplinePlaneSectionCurves {
  SplineSurfacePlaneSections discovery;
  /** All discovered sections or none if construction/verification fails. */
  std::vector<SplinePlaneSectionCurve> curves;
  size_t verification_visits = 0, control_points = 0;
};
/** Build rational spatial curves and paired UV maps for exact section roots.
 * Whole-interval correspondence checks against both original supports share
 * max_verification_visits. Isolines retain the varying knot parameter and trim.
 * Exact polynomial sections can follow diagonal, quadratic or piecewise UV
 * maps. Rounded internal knot crossings carry a proved chart error bound.
 * This produces support sections. Face clipping and native event allocation
 * are separate. Rounded spatial roots still require their own proof. */
SplinePlaneSectionCurves build_spline_plane_section_curves(
    const Surface &support,
    const SurfaceDomain &chart,
    const Surface &plane,
    SplinePlaneOptions options = {},
    double correspondence_tolerance = 1e-9,
    size_t max_verification_visits = 65536,
    size_t max_control_points = 131072);

/** Native line/conic/cubic/rational-quadratic/B-spline edge against an unbounded plane.
 * Uses analytic equations and bounded root isolation; does not sample or fit
 * geometry. The face intersection stage must still classify these points
 * against the plane face's trimming loops. */
std::optional<EdgePlaneIntersection> intersect_edge_plane(
    const Model &model,
    const Edge &edge,
    const Surface &plane,
    IntersectionTolerance tolerance = {},
    std::string *error = nullptr,
    bool prefer_exact_planar = false);

/** With prefer_exact_planar, planar Line constructions prefer original-equation
 * sign-certified parameters (including adjacent-double root brackets); otherwise
 * retain legacy parameterization. Constructed coordinates remain rounded. */

/** Native support-surface intersection. No display samples or mesh geometry are used.
 * Planes and affine cylinders (including conic extrusion supports) are accepted for
 * plane/plane, plane/cylinder and plane/affine-sphere pairs. A plane/sphere
 * section returns a native conic, or one point at exact tangency. Plane/cone
 * supports regular elliptic sections of the cone's native nappe. Sphere and
 * cone side decisions use expansion predicates on
 * the original stored data; returned coordinates are rounded constructions.
 * With prefer_exact_planar, parallel stored Cylinder pairs with identical radial
 * frames use exact branch decisions and checked generator-Line constructions.
 * Cylinder pairs with a certified two-plane factorization can also return
 * both support sections. These curves still need bounded face clipping and
 * reconstruction at any shared branch points. Other frames remain Uncertain.
 * With prefer_exact_planar, stored Cylinder axial sections also use original
 * coefficient predicates for parallelism, branch count and exact tangency.
 * Their Line coordinates remain rounded and require later bounded clipping.
 * Uncertain denotes a configuration within tolerance which cannot safely be
 * classified as exactly tangent, coincident, or separated. */
std::optional<SurfaceIntersection> intersect_surfaces(
    const Model &model,
    const Surface &first,
    const Surface &second,
    IntersectionTolerance tolerance = {},
    std::string *error = nullptr,
    bool prefer_exact_planar = false);

}  // namespace blender::solid
