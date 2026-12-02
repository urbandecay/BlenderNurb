/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_intersection_graph.hh"
#include "SOL_parametric.hh"
#include "SOL_uv_arrangement.hh"

#include <map>
#include <memory>
#include <set>

namespace blender::solid::detail {
/** Prove a single transverse plane crossing throughout the interpolation
 * between a stored spatial rim and its chart lift. The caller supplies a
 * single knot span that contains both roots, on validated geometry. */
bool prove_shared_spline_plane_crossing(const Curve &spatial,
                                       const Curve &map,
                                       const Surface &owner,
                                       const Surface &plane,
                                       std::array<double, 2> interval,
                                       size_t &work);

struct NativeProjectedPlaneTrim {
  std::array<int, 2> axes;
  UVTrimClassifier classifier;
};

struct SplineFaceTrimCache;

/** Reuse verified trim preparation for one immutable source model on this thread. */
class ScopedSplineFaceTrims {
 public:
  explicit ScopedSplineFaceTrims(const Model &source);
  ~ScopedSplineFaceTrims();

  ScopedSplineFaceTrims(const ScopedSplineFaceTrims &) = delete;
  ScopedSplineFaceTrims &operator=(const ScopedSplineFaceTrims &) = delete;

 private:
  std::unique_ptr<SplineFaceTrimCache> cache_;
  SplineFaceTrimCache *previous_;
};

/** Prepare the finite plane boundary in two original world coordinates.
 * Verification uses the source edges and can consume part of the work budget. */
std::optional<NativeProjectedPlaneTrim> prepare_projected_plane_trim(
    const Model &source, const Face &face, const Surface &support, double tolerance, size_t &work);

struct SplinePlaneFaceCuts {
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  size_t spline_visits = 0;
  size_t spline_coefficient_updates = 0;
  size_t junction_visits = 0;
  size_t verification_visits = 0;
  size_t fitted_segments = 0;
};

/** Complete sections already collected in the current immutable source graph. */
struct SplinePlanePairCache {
  struct Entry {
    SurfaceDomain chart;
    SplinePlaneFaceCuts section;
  };
  std::map<std::array<Id, 2>, Entry> pairs;
};

/** Retain original border IDs for one shared graph transaction across pairs.
 * A native spline border of the Plane face may be retained when its full
 * interval is proved separate from the new section.
 * Coplanar edges name original borders already processed against this plane
 * face by the same intersection graph transaction.
 * The caller must validate the source before collecting. Throws on failure. */
SplinePlaneFaceCuts collect_spline_plane_face_cuts(
    const Model &source, Id spline_face, Id plane_face, const SurfaceDomain &chart,
    BoundaryPlaneOptions options, size_t max_verification_visits, size_t max_cuts,
    size_t *remaining_surface_boxes = nullptr, size_t max_fit_segments = 0,
    const std::set<Id> *coplanar_edges = nullptr,
    bool allow_rounded_plane_projection = false);

/** Collect shared cuts on spline supports. Use the common chart when available,
 * or prove regular cuts in the two independent charts. */
SplinePlaneFaceCuts collect_spline_spline_face_cuts(
    const Model &source,
    const std::array<Id, 2> &faces,
    const std::array<SurfaceDomain, 2> &charts,
    BoundaryPlaneOptions options,
    size_t max_verification_visits,
    size_t max_cuts,
    size_t &remaining_surface_boxes,
    size_t max_fit_segments,
    const SplinePlanePairCache *plane_cache = nullptr);

/** Prove two spline faces can only meet along rims already processed by one
 * coplanar interface. Both rims name original edges used in that interface. */
bool prove_coplanar_spline_rim_contact(const Model &source,
                                       const std::array<Id, 2> &faces,
                                       const std::array<SurfaceDomain, 2> &charts,
                                       const Surface &plane,
                                       const std::array<Id, 2> &rims,
                                       const BoundaryPlaneOptions &options,
                                       size_t &work);

/** Prove the native UV trim lies within its chart. Lines use exact endpoints.
 * Positive-weight spline trims can use the homogeneous controls of their
 * active subspans when the whole control polygon exceeds the chart. */
bool spline_trim_in_chart(const Curve &map, const Edge &edge, const SurfaceDomain &chart);

/** Recover a planar section's existing corner when a rounded saved spline
 * reports the same contact at a nearby interior parameter. The source must
 * already be validated by boundary discovery. Charges the section work. */
void reconcile_saved_spline_corner_roots(const Model &source,
                                        const Face &planar_face,
                                        const Surface &cutter,
                                        const BoundaryPlaneOptions &options,
                                        BoundaryPlaneIntersections &boundary,
                                        size_t &junction_visits);

/** Recover a separated stored spline edge when its two original face charts
 * prove it is the rounded representation of the current planar section. */
void recover_saved_spline_rims(const Model &source,
                              const Face &planar_face,
                              const Surface &cutter,
                              const BoundaryPlaneOptions &options,
                              BoundaryPlaneIntersections &boundary,
                              std::set<Id> &mapped_rims,
                              size_t &junction_visits);

/** Reconcile the two reports of a crossing on a saved spline/plane border.
 * Uses the original chart root after proving that the stored space curve's
 * rounded root represents the same split. Charges the remaining batch work. */
void reconcile_saved_spline_border_roots(const Model &source,
                                        std::vector<IntersectionEvent> &events,
                                        std::span<const std::array<Id, 2>> supports,
                                        BoundaryPlaneOptions &remaining);

/** Resolve planar line junctions and certify spline incidences in mixed
 * Plane/BSpline graphs, including exact interior crossings of straight UV maps.
 * The caller validates the source before dispatching. */
PlanarCutCrossings discover_spline_planar_cut_crossings(const IntersectionGraphResult &graph,
                                                       PlanarCutCrossingOptions policy);
}  // namespace blender::solid::detail
