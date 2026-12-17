/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 */

#include <memory>

#include "BLI_array.hh"

#include "BKE_nurbs_geometry.hh"

namespace blender::bke::nurbs {

struct BoundarySample {
  double parameter;
  int point_index;
  /** Source curve evaluation, before using the shared topology vertex at an endpoint. */
  double3 curve_position;
  double weight_condition = 1.0;
};

/** Immutable raw polynomial bases for one edge's exact parameter list. */
struct CurveBasisSamples {
  int order = 0;
  int points_num = 0;
  int dimension = 0;
  int segments_per_span = 0;
  int max_sample_entries = 0;
  double evaluation_allowance = 0.0;
  bool allow_evaluation_roundoff = true;
  double domain_start = 0.0;
  double domain_end = 0.0;
  double edge_parameter_start = 0.0;
  double edge_parameter_end = 0.0;
  Array<double> knots;
  Array<double> parameters;
  Array<int> first_coefficients;
  /** Sample-major, with exactly `order` raw Cox-de Boor coefficients per parameter. */
  Array<double> values;
};

struct EvaluatedBoundaryEdge {
  int64_t edge_id;
  /** Increasing canonical edge parameter, independently of any face's traversal. */
  Vector<BoundarySample> samples;
  double max_endpoint_deviation = 0.0;
  double max_weight_condition = 1.0;
};

struct EvaluatedBoundaryUse {
  int64_t face_id;
  int64_t loop_id;
  int64_t use_id;
  int edge_index;
  bool reversed;
  bool is_inner;
  /** Exact coefficient proof for a straight curve on a bilinear support, independent of sampled
   * floating-point evaluations. Measured discrepancies below remain reported, including when
   * this proof establishes identity at zero modeling tolerance. */
  bool exact_curve_support_identity = false;
  /** Sufficient bound from source polynomial coefficients over the whole edge. Includes the
   * diagonal of a bilinear patch, whose gap to its chord is bounded by its mixed coefficient.
   * General straight trims use a quadratic Bernstein difference with bounded arithmetic.
   * No sampled evaluation error or tolerance widening. Zero also proves exact identity. */
  std::optional<double> curve_support_deviation_bound;
  /** One UV per canonical edge sample, not reversed into loop traversal order. */
  Vector<double2> parameters;
  double max_curve_support_deviation = 0.0;
  double max_display_support_deviation = 0.0;
  double max_weight_condition = 1.0;
};

/** Extra preview samples in increasing native parameter order, keyed by source edge. */
using BoundarySampleParameters = Map<int64_t, Vector<double>>;

struct BoundaryEvaluation {
  /** Shared by source vertex identity and canonical edge sample, never by position equality. */
  Vector<double3> positions;
  /** Parallel to positions; zero for edge-interior samples. Includes isolated source vertices. */
  Vector<int64_t> vertex_ids;
  Vector<EvaluatedBoundaryEdge> edges;
  /** Source face/loop/use order, including holes and repeated seam uses. */
  Vector<EvaluatedBoundaryUse> uses;
  BoundarySampleParameters extra_samples;
  /** Sparse, immutable basis cache for this preview, keyed by source edge ID. */
  Map<int64_t, std::shared_ptr<const CurveBasisSamples>> curve_basis;
  /** Samples whose identical natural support evaluation reused their canonical edge result. */
  int64_t reused_natural_support_samples = 0;
};

struct BoundaryEvaluationOptions {
  /** Uniform subdivision of the union of an edge's 3D curve and incident p-curve knot spans. */
  int segments_per_span = 8;
  /** Limit output entries: source vertices + canonical edge samples + face-use UV samples. */
  int max_sample_entries = 1 << 20;
  /**
   * Explicit allowance added to declared source tolerances for sampled agreement checks.
   * Not an evaluation error bound, fitting tolerance or approximation certificate.
   */
  double evaluation_allowance = 0.0;
  /** Handle floating-point noise per coordinate and incident support by default.
   * Disable only for strict numerical diagnostics. Modeling tolerances are unchanged. */
  bool allow_evaluation_roundoff = true;
  bool operator==(const BoundaryEvaluationOptions &) const = default;
};

/** Previously accepted samples and their immutable inputs. Reuse requires unchanged coefficients,
 * sampling options and incidence; tightened tolerances are evaluated again. */
struct BoundaryEvaluationCache {
  const NurbsGeometry &source;
  const BoundaryEvaluationOptions &options;
  const BoundaryEvaluation &evaluation;
};

namespace detail {
struct CurveBasisCacheView {
  int first_coefficient = 0;
  Span<double> values;
};

struct CurveBasisCacheOutput {
  int first_coefficient = 0;
  MutableSpan<double> values;
};

/** A batch belongs to one immutable edge. Only a full active span shares its
 * centering and weight scale. Endpoints use the ordinary active-point frame. */
struct CurvePointFrame {
  int first_coefficient = -1;
  double3 origin;
  double weight_scale;
  /** For linear through cubic spans with no zero weights, keep the original
   * recentered coordinates and scaled weights until the active span changes. */
  bool has_terms = false;
  double4 terms[4];
};

/** Evaluate an immutable curve after its structure and arithmetic mode have been checked. */
std::optional<PointEvaluation> evaluate_validated_curve(const NurbsCurveGeometry &curve,
                                                        double parameter,
                                                        std::string *r_error = nullptr);
std::optional<PointEvaluation> evaluate_validated_curve(const NurbsCurveGeometry &curve,
                                                        double parameter,
                                                        std::string *r_error,
                                                        const CurveBasisCacheView *cached_basis,
                                                        CurveBasisCacheOutput *r_basis,
                                                        CurvePointFrame *frame = nullptr);
}

/** Sufficient whole-interval bound for a full straight polynomial curve and its linear p-curve
 * on a polynomial bilinear support. Constant-U/V trims also admit matching positive rational
 * endpoint profiles. Zero proves exact geometric agreement independently of
 * rounded samples. A missing bound means the representation/proof is unsupported, not that the
 * geometry disagrees. Requires structurally validated geometry records. No mutation, fitting or
 * tolerance inference. Requires round-to-nearest/subnormal arithmetic. The sufficient bound can
 * be conservative; a nonzero bound is not a measurement or proof of a nonzero gap. Shared by
 * boundary evaluation and topology geometry reconciliation. */
std::optional<double> linear_curve_support_deviation_bound(const NurbsCurveGeometry &curve,
                                                           const NurbsCurveGeometry &pcurve,
                                                           const NurbsSurfaceGeometry &surface);

/** Whole-interval matching-basis positive-rational coefficient bound on an exactly affine
 * polynomial support, independent of rounded evaluator samples. Requires structurally validated
 * records. No source/tolerance changes. */
std::optional<double> affine_curve_support_deviation_bound(const NurbsCurveGeometry &curve,
                                                           const NurbsCurveGeometry &pcurve,
                                                           const NurbsSurfaceGeometry &surface);

/** Matching-basis positive-rational deviation bound on a polynomial bilinear support. Includes
 * the support's bilinear twist and roundoff; unlike the affine certificate, permits a small twist
 * when the returned geometric bound covers it. */
std::optional<double> bilinear_curve_support_deviation_bound(const NurbsCurveGeometry &curve,
                                                             const NurbsCurveGeometry &pcurve,
                                                             const NurbsSurfaceGeometry &surface);

/** Certify a parameter interval on a clamped natural support boundary is exactly one stored
 * point: all boundary coefficients have that position and positive weights. Requires validated
 * records. Used to close a face's parameter chart at a source pole without inventing an editable
 * edge or accepting a general open UV loop. No epsilon, sampling, fitting or source mutation. */
bool collapsed_surface_boundary_interval(const NurbsSurfaceGeometry &surface,
                                         const double2 &first,
                                         const double2 &second,
                                         const double3 &position);

/**
 * Evaluate shared boundaries for a derived preview. Source vertices supply shared endpoint
 * positions; every incident use refers to the same edge samples through its own p-curve.
 * Measured curve/vertex/support discrepancies must fit declared tolerances plus the explicit
 * allowance and are reported in the result. A straight-curve/support coefficient bound
 * can establish agreement independently of rounded samples; its bound and the measured sample
 * discrepancies are retained. Endpoint/vertex checks remain required. No source mutation,
 * fitting or coordinate welding.
 *
 * Initial implementation requires positive weights and continuous curve/support parameterizations.
 * Rejects unsupported arithmetic, unrepresentable subdivisions and failed sampled agreement.
 * Additional parameters can augment the uniform samples on selected edges. This is preview
 * sampling. Triangulation and checks of UV loop closure and intersections happen separately.
 * The caller must keep the source alive and immutable during evaluation (e.g. a ReadSnapshot),
 * and retain its state token separately when using these source IDs for picking or later edits.
 * Results own their values and contain no borrowed source pointers.
 */
std::optional<BoundaryEvaluation> evaluate_boundaries(
    const NurbsGeometry &source,
    const BoundaryEvaluationOptions &options,
    std::string *r_error = nullptr,
    const BoundaryEvaluationCache *cache = nullptr,
    const BoundarySampleParameters *extra_samples = nullptr);

}  // namespace blender::bke::nurbs
