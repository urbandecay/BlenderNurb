/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_geometry.hh"
#include "SOL_intersections.hh"

namespace blender::solid {

namespace detail {
struct LineQuadricTangency {
  double parameter;
  Vec3 position;
};

/** Prove a bounded double root, then round its parameter and Cartesian coordinates
 * independently from the original quadratic coefficients. If a plane is supplied,
 * prove the same exact root lies on it before rounding. */
std::optional<LineQuadricTangency> line_quadric_tangency(const Curve &line,
                                                         const Edge &trim,
                                                         const Surface &support,
                                                         const Surface *plane = nullptr);
}  // namespace detail

/** Sign of the homogeneous cone equation on the original elliptic carrier
 * and apex. This tests the infinite double cone, before any nappe or trim test.
 * Invalid geometry or exhausted arithmetic returns nullopt. */
std::optional<int> point_cone_support_sign(const Curve &base, Vec3 apex, Vec3 point);

/** Isolate intersections of a bounded native Line with the cone's support.
 * The signs and trim-end ownership are resolved using the original coefficients.
 * The cone equation covers both nappes. Use the bounded face to select its
 * material side and trim. Coincident generators remain distinct from roots. */
std::optional<EdgePlaneIntersection> intersect_line_cone(const Curve &line,
                                                         const Edge &edge,
                                                         const Curve &base,
                                                         Vec3 apex,
                                                         std::string *error = nullptr);
/** Exact implicit sign at a stored point on an affine Sphere/Cylinder frame:
 * -1 inside, 0 on support, +1 outside. Original double coefficients are used;
 * no tolerance band or rounded inverse frame. Invalid geometry or bounded
 * expansion arithmetic failure returns nullopt, never an invented zero. */
std::optional<int> point_quadric_sign(
    Vec3 point, const Surface &support, std::string *error = nullptr);
/** Prove a native Line trim or entire elliptic Conic support lies in the CLOSED
 * convex affine ball/solid cylinder. Exact homogeneous coefficients, with no
 * rounded endpoint evaluation or sampling. Line uses endpoint convexity; Conic
 * uses a conservative Fourier coefficient rectangle for twice the implicit.
 * False means unproved, including loose bounds and unsupported curve kinds.
 * Invalid supported geometry/arithmetic failure returns nullopt. Contact is
 * accepted here; this primitive alone proves no face or Boolean membership. */
std::optional<bool> curve_in_closed_quadric(
    const Curve &curve,const Edge &trim,const Surface &support,std::string *error = nullptr);
/** Prove a Line trim or an entire Conic support, with a closed axis-aligned padding band,
 * lies strictly inside the convex affine Sphere/Cylinder. Offsets enter the original
 * homogeneous coefficients exactly. Contact and inconclusive bounds return false. */
bool curve_in_open_quadric(
    const Curve &curve, const Edge &trim, const Surface &support, double padding);
/** Weak Plane side of the entire native elliptic Conic support: -1/+1 means
 * every point is on that side or on the plane, with some strictly on that side.
 * Zero means unproved (crossing or coplanar). Exact C^2-A^2-B^2 comparison for
 * C+A*cos(t)+B*sin(t), without trig, rounded roots or tolerance snapping.
 * Invalid geometry or bounded arithmetic failure returns nullopt. This proves
 * only a curve bound, never face membership or strict separation. */
std::optional<int> conic_plane_support_side(
    const Curve &conic,const Surface &plane,std::string *error = nullptr);

/** Like conic_plane_support_side, but a tangent conic also returns zero. */
std::optional<int> conic_plane_support_strict_side(
    const Curve &conic,const Surface &plane,std::string *error = nullptr);
/** Strict Plane side of an entire affine Sphere or unbounded Cylinder.
 * Compares C^2 with the sum of squared frame projections of the plane normal:
 * all three for Sphere, radial two for Cylinder with exact zero axial projection.
 * -1/+1 proves strict support separation; zero is unproved, including tangency
 * or nonzero Cylinder axial projection. Invalid geometry/arithmetic: nullopt. */
std::optional<int> quadric_plane_support_strict_side(
    const Surface &support,const Surface &plane,std::string *error = nullptr);
/** Prove entire affine Sphere/Cylinder supports strictly separated by their
 * projections on a supplied nonzero finite axis. Cylinder axes must project
 * exactly to zero. Compares |D| > sqrt(H1)+sqrt(H2) using exact squared
 * inequalities, without rounded roots, inverse frames or tolerance bands.
 * False is unproved, including touching/crossing or a poor witness direction.
 * Invalid geometry/axis or bounded arithmetic failure returns nullopt. */
std::optional<bool> quadric_supports_separated_on_axis(
    const Surface &first,const Surface &second,Vec3 axis,std::string *error = nullptr);
/** Exact support decision for an axial Plane/affine-Cylinder section.
 * Exactly zero axial projection is required; otherwise returns Uncertain.
 * Exact radial discriminant distinguishes separation, one tangent generator,
 * or two crossing generators. Line coordinates are rounded, not exact topology
 * witnesses. Rounded Lines must pass curve_on_quadric's default dimensionless
 * residual check. Nonfinite/collapsed output fails atomically as Uncertain. Invalid
 * geometry/arithmetic returns nullopt. No bounded-face clipping or publication. */
std::optional<SurfaceIntersection> intersect_plane_cylinder_generators(
    const Surface &plane,const Surface &cylinder,std::string *error = nullptr);
/** Unbounded affine Cylinder/Cylinder supports whose radial axes differ by
 * one exact common scale and whose axial directions are exactly parallel.
 * Original-coefficient
 * predicates decide coincidence, separation, tangency and two generator Lines.
 * Coordinates use rounded construction and must pass both support checks.
 * Other valid frames or collapsed constructions return Uncertain without curves;
 * invalid geometry/arithmetic returns nullopt. Does not clip faces, create
 * topology or publish a Boolean. Operand order gives deterministic coefficients. */
std::optional<SurfaceIntersection> intersect_parallel_cylinders(
    const Surface &first,const Surface &second,std::string *error = nullptr);
/** Recover two exact planar factors of the difference of the original affine
 * Cylinder equations. Their union covers the common support. Unsupported
 * factorizations or unrepresentable plane coefficients return no planes. */
std::optional<std::array<Surface, 2>> factor_cylinder_intersection_planes(const Surface &first,
                                                                         const Surface &second);
/** Construct the radical Plane of distinct matching-radial-frame parallel
 * Cylinders. Original homogeneous coefficients must verify its origin and both
 * axes EXACTLY; rounded midpoint/direction alone never establish the plane.
 * Invalid/unsupported/unrepresentable construction returns nullopt. */
std::optional<Surface> parallel_cylinder_radical_plane(
    const Surface &first,const Surface &second,std::string *error = nullptr);
struct SurfaceBounds;
/** Prove both stationary points of a Plane equation on an affine Sphere are
 * strictly outside a finite box. Uses exact algebraic comparisons of N/sqrt(H)
 * with original box coordinates, without rounded roots or inverse frames.
 * False means unproved (including extrema on the box); invalid data/range
 * failures return nullopt. This alone establishes no trimmed-face membership. */
std::optional<bool> sphere_plane_extrema_outside_box(
    const SurfaceBounds &box,const Surface &sphere,const Surface &plane,std::string *error = nullptr);
/** Prove each stationary point is strictly on the requested Plane side (-1/+1)
 * OR strictly outside the box. Exact C +/- sqrt(H) signs admit safe extrema
 * inside the box; zero/contact extrema still require box exclusion. This is
 * only the stationary-point part of a trimmed-face proof: the caller must
 * establish the complete boundary lies weakly on the same side. */
std::optional<bool> sphere_plane_extrema_on_side_or_outside_box(
    const SurfaceBounds &box,const Surface &sphere,const Surface &plane,int side,
    std::string *error = nullptr);
/** Prove a whole finite box strictly outside an affine Sphere/Cylinder support.
 * A convex-quadratic tangent lower bound at the rounded box midpoint must be
 * positive at all eight corners. Exact original-coefficient arithmetic retains
 * remainders; no rounded inverse, normals, sampled geometry or contact band.
 * False means unproved, including contact/crossing and loose lower bounds.
 * Invalid data or bounded-arithmetic failure returns nullopt. Fixed eight-corner
 * work, independent of source topology; degenerate finite boxes are accepted. */
std::optional<bool> box_outside_quadric(
    const SurfaceBounds &box,const Surface &support,std::string *error = nullptr);
/** Bounded native Line against an unbounded affine Sphere/Cylinder support.
 * Uses exact expansion coefficient/contact predicates and certified adjacent-double
 * root brackets. Returns parameters in edge traversal order. Tangency/coincidence
 * are exact decisions on original coefficients; coordinates remain rounded.
 * No face trimming, topology mutation, point welding or Boolean publication.
 * Unsupported input returns nullopt; arithmetic/root-resolution failure returns
 * Uncertain with no partial parameters. No proximity snapping or distance band. */
std::optional<EdgePlaneIntersection> intersect_line_quadric(
    const Curve &line, const Edge &edge, const Surface &support, std::string *error = nullptr);
struct ConicConicOptions {
  double distance_tolerance = 1e-9;
  size_t max_visits = 131072, max_roots = 4;
};
struct ConicConicRoot {
  double first = 0, second = 0;
  Vec3 position;
  /** Diagnostic isolating bracket, rounded to doubles; not exact topology IDs. */
  double first_low = 0, first_high = 0;
};
struct ConicConicIntersection {
  EdgePlaneState state = EdgePlaneState::Uncertain;
  std::vector<ConicConicRoot> roots;
  size_t visited = 0;
};
/** Bounded native elliptical Conics on a supplied shared Plane. Exact plane
 * incidence is required. Outward arithmetic and numerical trig enclosures search
 * the complete first trim, isolating transverse roots through derivative bounds.
 * Accepted roots retain both original parameters and pass world reconstruction.
 * This uses platform-libm numerical assumptions, not a formal exact certificate.
 * Tangencies, coincidence, unresolved endpoint ownership, insufficient precision
 * and budgets return Uncertain with no roots. Invalid requests return nullopt.
 * No graph identities, source mutation, surface conversion or Boolean publication. */
std::optional<ConicConicIntersection> intersect_coplanar_conics(
    const Curve &first, const Edge &first_trim, const Curve &second, const Edge &second_trim,
    const Surface &plane, ConicConicOptions options = {}, std::string *error = nullptr);
struct ConicQuadricOptions {
  double distance_tolerance = 1e-9;
  size_t max_visits = 131072, max_roots = 4;
};
struct ConicQuadricRootBracket {
  double lower, upper;
};
struct ConicQuadricIntersection {
  EdgePlaneIntersection intersection;
  size_t visited = 0;
  bool limited = false;
  /** Outward-rounded original parameters for native Conic roots, in the same
   * traversal order as intersection.parameters. Equal bounds denote an exact
   * native endpoint. Other curve solvers and failed searches leave this empty. */
  std::vector<ConicQuadricRootBracket> conic_brackets;
};
/** Search a complete native elliptic Conic trim against an affine Sphere or
 * Cylinder. Outward interval arithmetic on the original inverse-frame equation
 * and trig enclosures isolate transverse roots, retaining original parameters
 * in traversal order. No artificial section seam or constructed opposing ellipse.
 * Same platform-libm assumptions as intersect_coplanar_conics; this is numerical
 * isolation, not an exact topology certificate. A transverse native trim endpoint
 * at parameter zero can be retained when original coordinates and quadric
 * predicates prove exact incidence; other endpoint contacts remain unresolved.
 * Tangency, coincidence, unresolved endpoint
 * ownership, ill conditioning or insufficient precision returns Uncertain with
 * no parameters. Budget failure also sets limited. Invalid policy/data: nullopt.
 * Does not clip faces, establish event identity or mutate geometry. */
std::optional<ConicQuadricIntersection> intersect_conic_quadric(
    const Curve &conic,const Edge &trim,const Surface &support,
    ConicQuadricOptions options = {},std::string *error = nullptr);
/** Positive-weight native RationalQuadratic trim within [0,1] against an affine
 * Sphere/Cylinder. Interval homogeneous Bernstein coordinates give a quartic
 * numerator and derivative; no ellipse fitting or stored curve conversion.
 * Uses the same bounded transverse-root isolation/result policy as Conics, with
 * a positive-weight control-hull world-speed bound. Endpoints 0/1 can be retained
 * from original pole incidence. Subtrim endpoints use exact homogeneous curve
 * incidence, including rational points whose Cartesian evaluation rounds.
 * All returned points must also pass the world reconstruction tolerance.
 * Other unresolved contacts, conditioning and limits return no parameters.
 * This handles rational Bezier borders, not general stored NURBS surfaces. */
std::optional<ConicQuadricIntersection> intersect_rational_quadratic_quadric(
    const Curve &curve,const Edge &trim,const Surface &support,
    ConicQuadricOptions options = {},std::string *error = nullptr);
/** Same rational-quadratic isolation for a stored degree-2 B-spline with three
 * poles and one clamped knot span. Works in the original finite knot domain,
 * including descending/subset edge trims. Original-coefficient interval parameter
 * mapping, world-speed scaling and native spline evaluation preserve its data;
 * no stored conversion or knot normalization. Original pole and exactly proved
 * subtrim endpoints retain native identities. Other spline layouts are unsupported (nullopt).
 * This is a limited NURBS curve-border primitive, not NURBS surface Booleans. */
std::optional<ConicQuadricIntersection> intersect_quadratic_bspline_quadric(
    const Curve &curve,const Edge &trim,const Surface &support,
    ConicQuadricOptions options = {},std::string *error = nullptr);
struct SplineQuadricOptions {
  double distance_tolerance = 1e-9;
  size_t max_visits = 131072, max_roots = 4096, max_spans = 4096;
};
/** Clamped positive-weight degree-1..3 stored B-spline against Sphere/Cylinder,
 * including multiple nonuniform/repeated knot spans. Original homogeneous de
 * Boor span extraction uses intervals, without stored knot insertion or fitting.
 * All roots retain original parameters; budgets are shared over the whole curve.
 * Shared knot roots require exact original homogeneous de Boor/quadric incidence
 * (or a proved original pole) and consistent transverse derivatives from both
 * incident spans when interior to the native edge trim. Cartesian reconstruction
 * is checked even for an exactly identified native knot parameter. The same
 * homogeneous proof accepts native edge trim endpoints inside a knot span;
 * these require only their retained incident span, without creating a new knot.
 * Other ambiguous knot/endpoint contacts and limits fail atomically. Higher
 * degrees, unclamped ends and general NURBS surfaces remain unsupported. */
std::optional<ConicQuadricIntersection> intersect_bspline_quadric(
    const Curve &curve,const Edge &trim,const Surface &support,
    SplineQuadricOptions options = {},std::string *error = nullptr);
/** Check a complete native edge interval against an affine sphere/cylinder support.
 * Tolerance bounds the dimensionless implicit residual in the support's local frame,
 * not distance in world units. Uses polynomial/Fourier coefficient bounds, never
 * viewport samples. Clamped rational B-splines use Bezier span extraction with a
 * bounded work policy. Unclamped splines and rational quadratic trims outside [0,1]
 * are unresolved and return false. Conics and splines check their complete support
 * (a stronger condition than the edge trim). This is support membership, not
 * trim-region or shell validation.
 * Geometry is expected to have passed native curve/surface data validation. */
bool curve_on_quadric(const Curve &curve,
                      const Edge &edge,
                      const Surface &surface,
                      double tolerance = 1e-8);
}  // namespace blender::solid
