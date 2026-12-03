/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_geometry.hh"
#include "SOL_parametric.hh"
#include "SOL_uv_arrangement.hh"

namespace blender::solid {
template<typename T> class IdIndex;

/** Bound a spherical face's stored maps in a chart clear of the poles and full wrap. */
std::optional<SurfaceDomain> spherical_trim_domain(const Face &face, const IdIndex<Edge> &edges);
/** Bound a mapped cone face in an injective chart clear of the apex. */
std::optional<SurfaceDomain> conical_trim_domain(const Face &face, const IdIndex<Edge> &edges);

enum class ParameterCurveStatus { Verified, Mismatch, InvalidInput, Unresolved, Limit };
struct ParameterCurveCheck {
  ParameterCurveStatus status = ParameterCurveStatus::InvalidInput;
  size_t visited = 0;
  /** Largest accepted Taylor bound. The planar coefficient fast path reports zero
   * here because it does not expose its bound; zero is not an exactness claim. */
  double max_bound = 0;
};
/** Whole-interval spatial/UV correspondence on any current native support.
 * Uses bounded Taylor arithmetic through order six; knot breaks of spatial/UV
 * splines are partitioned explicitly. Source geometry definitions must already
 * be valid. UV curve/domain validation is performed internally. Plane checks use
 * the existing coefficient/control-point bound. Surface profiles are supplied
 * for extrusion/cone/ruled supports. Tensor-product spline surfaces use their
 * active knot spans. UV intervals that cannot be isolated in spans within the
 * work limit are unresolved.
 * Verification is a numerical enclosure with outward arithmetic and a libm
 * margin, not an exact-arithmetic certificate. No fitting or endpoint-only
 * success is allowed. Reversal does not change the edge parameter mapping. */
ParameterCurveCheck check_parameter_curve(const Curve &spatial,
                                          const Curve &parameter,
                                          const Surface &surface,
                                          const Edge &edge,
                                          double tolerance,
                                          const Curve *profile = nullptr,
                                          const Curve *other_profile = nullptr,
                                          size_t max_visits = 8192);

namespace detail {

/** Compare both complete native spline intervals at a shared monotone world
 * coordinate, allowing different parameterizations and knot partitions.
 * This bounds geometric distance in both directions, including unmatched
 * tails at the endpoints. The caller establishes edge and face ownership. */
bool prove_curve_graphs_match(const Curve &first,
                             const Edge &first_trim,
                             const Curve &second,
                             const Edge &second_trim,
                             double tolerance,
                             size_t &work);

/** Bound the distance between a Conic and its planar lift over the trim. */
bool planar_conic_residual_within(const Curve &spatial,
                                 const Curve &parameter,
                                 const Surface &plane,
                                 const Edge &trim,
                                 double tolerance);

/** Enclose an uncharted native apex sector for separation tests only. */
std::optional<SurfaceDomain> conical_tip_domain(const Model &model, const Face &face);

struct ConeFrame;
struct MappedConeTrim {
  SurfaceDomain domain;
  UVTrimClassifier region;
  double correspondence;
};

/** Use only after the spatial/UV correspondence of every coedge was checked. */
std::optional<MappedConeTrim> prepare_mapped_cone_trim(const Face &face,
                                                     const IdIndex<Edge> &edges,
                                                     const ConeFrame &frame,
                                                     SurfaceDomain domain,
                                                     std::string *error);

/** Reuse exact interval queries on immutable spline curves for one solve. */
class ScopedSplineCurveBounds {
 public:
  ScopedSplineCurveBounds();
  ~ScopedSplineCurveBounds();

  ScopedSplineCurveBounds(const ScopedSplineCurveBounds &) = delete;
  ScopedSplineCurveBounds &operator=(const ScopedSplineCurveBounds &) = delete;

 private:
  struct Cache;
  static thread_local Cache *current_;
  std::unique_ptr<Cache> owned_;

  friend std::optional<SurfaceBounds> blender::solid::bound_curve(const Curve &, double, double);
};

/** Completed proofs can outlive a synchronous validation when an edit preview
 * keeps using the same native geometry. Access the cache within a proof scope. */
class ParameterCurveProofCache {
 public:
  ParameterCurveProofCache();
  ~ParameterCurveProofCache();

 private:
  struct Storage;
  std::unique_ptr<Storage> storage_;
  friend class ScopedParameterCurveProofs;
};

/** Reuse completed coedge proofs within one synchronous operation. Nested
 * calls on the same thread share the outer scope. */
class ScopedParameterCurveProofs {
 public:
  ScopedParameterCurveProofs();
  explicit ScopedParameterCurveProofs(ParameterCurveProofCache *saved);
  /** Start a worker's own cache with a snapshot of the completed proofs. */
  explicit ScopedParameterCurveProofs(const ParameterCurveProofCache &completed);
  ~ScopedParameterCurveProofs();

  void copy_completed_proofs(ParameterCurveProofCache &destination) const;
  /** Seed this operation with the immutable model's completed spline trim proofs. */
  void reuse_verified_spline_trims(const ValidatedModel &source);
  /** Carry proofs through a translation if the bounded pole roundoff fits the old tolerance. */
  void reuse_translated_spline_trims(const ValidatedModel &source,
                                     const Model &translated,
                                     Vec3 offset);

  /** Check independent trim maps on worker threads in the current operation. */
  void enable_parallel_spline_validation();

  ScopedParameterCurveProofs(const ScopedParameterCurveProofs &) = delete;
  ScopedParameterCurveProofs &operator=(const ScopedParameterCurveProofs &) = delete;

 private:
  struct Cache;
  static thread_local Cache *current_;
  std::unique_ptr<Cache> owned_;

  friend void precheck_source_spline_trims(const Model &);
  friend ParameterCurveCheck check_cached_parameter_curve(const Curve &,
                                                          const Curve &,
                                                          const Surface &,
                                                          const Edge &,
                                                          double,
                                                          const Curve *,
                                                          const Curve *,
                                                          size_t);
};

/** Reuse a completed correspondence proof when it covers the requested interval
 * and tolerance. New verification remains bounded by max_visits. */
ParameterCurveCheck check_cached_parameter_curve(const Curve &spatial,
                                                 const Curve &parameter,
                                                 const Surface &surface,
                                                 const Edge &edge,
                                                 double tolerance,
                                                 const Curve *profile,
                                                 const Curve *other_profile,
                                                 size_t max_visits);

/** Populate an opted-in scope's proof cache after checking spatial curve and surface records. */
void precheck_source_spline_trims(const Model &model);

bool verify_source_parameter_curve(const Curve &spatial,
                                   const Curve &parameter,
                                   const Surface &surface,
                                   const Edge &edge,
                                   double tolerance,
                                   const Curve *profile,
                                   const Curve *other_profile);
bool verify_source_parameter_curve(const Curve &spatial,
                                   const Curve &parameter,
                                   const Surface &surface,
                                   const Edge &edge,
                                   double tolerance,
                                   const Curve *profile,
                                   const Curve *other_profile,
                                   double *r_bound);
bool validate_source_spline_bounds(const Model &model,
                                   std::vector<double> &bounds,
                                   std::string *error);
}  // namespace detail

/** Check native 2D support data, edge parameter coverage and a conservative
 * coefficient/control-point correspondence bound on a planar support. Different
 * spline bases are not silently fitted to one another. No endpoint sampling is
 * substituted for the complete-interval correspondence check. The spatial curve
 * and plane support must already be validated native source definitions. */
bool validate_planar_parameter_curve(const Curve &spatial,
                                      const Curve &parameter,
                                      const Surface &plane,
                                      const Edge &edge,
                                      double tolerance);

/** Project a native edge support into a plane's possibly sheared/scaled UV frame.
 * Retains the curve kind, parameterization, degree, knots and weights. Returns a
 * value-owned snapshot; it neither changes source data nor allocates entity IDs. */
std::optional<Curve> planar_parameter_curve(const Model &source,
                                           Id edge_id,
                                           Id plane_id,
                                           double tolerance = 1e-9,
                                           std::string *error = nullptr);
/** Batch-pipeline overload. The spatial support, trim and plane must already be
 * validated source data. Correspondence is still checked before returning. */
std::optional<Curve> planar_parameter_curve(const Curve &curve,
                                           const Edge &edge,
                                           const Surface &plane,
                                           double tolerance = 1e-9,
                                           std::string *error = nullptr);
struct ParameterCurveFitOptions {
  double tolerance = 1e-9;
  size_t max_segments = 512;
  size_t max_visits = 65536;
};
struct ParameterCurveFit {
  ParameterCurveStatus status = ParameterCurveStatus::InvalidInput;
  std::optional<Curve> curve;
  size_t segments = 0, visited = 0;
  /** Reported whole-interval bound; the exact-kind plane path reports zero
   * without exposing its coefficient bound, not as an exactness assertion. */
  double max_bound = 0;
  std::string message;
};
/** Generate an auxiliary UV curve for an unchanged native spatial edge.
 * Plane projection preserves its exact native kind. Cylinder/Sphere fitting uses
 * cubic B-spline Hermite candidates and accepts only whole-interval correspondence
 * checks at the requested world tolerance. Original edge parameters, including
 * descending traversal, are retained. No spatial geometry or entity IDs change.
 * The caller supplies a finite regular chart excluding a full angular wrap and
 * sphere poles. A Cone uses the same fitter with its native elliptic carrier
 * and a chart excluding the apex. Every accepted UV interval must stay in that chart (up to numeric
 * roundoff). Source knots are split before fitting; jumps/seams are not stitched.
 * Global segment/check budgets cover all candidates plus final verification.
 * Unsuccessful results contain no partial curve. This constructs a map, not
 * complete intersections, face trimming, or a general NURBS surface. */
ParameterCurveFit fit_parameter_curve(const Curve &spatial,
                                      const Edge &edge,
                                      const Surface &surface,
                                      SurfaceDomain chart,
                                      ParameterCurveFitOptions options = {},
                                      const Curve *profile = nullptr);

/** Add missing maps on a spherical face in a private working model. Charge chart
 * sampling and fitting to the caller's shared budget. */
std::optional<SurfaceDomain> complete_spherical_trim_maps(Face &face,
                                                         const Surface &support,
                                                         const IdIndex<Edge> &edges,
                                                         const IdIndex<Curve> &curves,
                                                         size_t &work,
                                                         std::string *error);

/** Complete the maps of a validated native cone band on its original angular sector. */
std::optional<SurfaceDomain> complete_conical_trim_maps(Face &face,
                                                        const Surface &support,
                                                        const IdIndex<Edge> &edges,
                                                        const IdIndex<Curve> &curves,
                                                        size_t &work,
                                                        std::string *error);

struct IntersectionCurveMaps {
  ParameterCurveStatus status = ParameterCurveStatus::InvalidInput;
  /** Both maps or neither, in surface operand order, using original edge parameters. */
  std::array<std::optional<Curve>, 2> curves;
  size_t segments = 0, visited = 0;
  /** Maximum reported map bound; the plane path does not expose its bound. */
  double max_bound = 0;
  std::string message;
};
/** Map an ALREADY TRIMMED native intersection edge onto both incident supports.
 * Work/segment limits are shared across both fits. Later failure publishes neither
 * map; the spatial curve/edge and caller's charts are never changed. Plane maps
 * preserve the original native kind; Sphere/Cylinder/Cone maps require whole-interval
 * verification at the supplied world tolerance. This does not discover roots,
 * prove cut completeness, classify source face trims or choose coedge traversal.
 * Returned maps can be passed to build_intersection_graph after those tasks.
 * Cone supports require their native elliptic profiles. Full wraps and poles
 * (including the cone apex) require chart partitioning by the caller. */
IntersectionCurveMaps map_intersection_curve(
    const Curve &spatial,
    const Edge &edge,
    const std::array<Surface, 2> &surfaces,
    const std::array<SurfaceDomain, 2> &charts,
    ParameterCurveFitOptions options = {},
    const std::array<const Curve *, 2> &profiles = {});

}  // namespace blender::solid
