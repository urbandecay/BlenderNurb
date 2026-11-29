/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_geometry.hh"

#include <span>

namespace blender::solid {

struct UVVertex {
  Id id = 0;
  std::array<double, 2> position{};
};
struct UVArc {
  Id id = 0;
  Curve curve;
  double start = 0, end = 1;
  Id first = 0, last = 0;
};
struct UVArcUse {
  Id arc = 0;
  bool reversed = false;
};
enum class UVArrangementStatus { Success, InvalidInput, Uncertain, Limit, Failed };
struct UVArrangement {
  UVArrangementStatus status = UVArrangementStatus::Failed;
  /** Boundary cycles with their incident region on the left. Includes exterior
   * cycles; disconnected cycles are NOT yet grouped into faces with holes. */
  std::vector<std::vector<UVArcUse>> cycles;
  std::string message;
};

/** Build oriented boundary cycles of an ALREADY PARTITIONED, noncrossing UV graph.
 * All intersections must be shared vertices, and overlapping arcs must already be
 * reconciled upstream. This function cannot certify that geometric precondition.
 * It preserves native arc identities, curve supports and trim intervals; no sampled
 * polyline replaces source geometry. Every arc occurrence is traversed once on
 * each side, including paired seam/slit uses and full closed native curves.
 *
 * Endpoint correspondence, graph identity and regular outgoing directions are checked.
 * Equal tangents of native Lines and quarter-turn Conic endpoints can be ordered
 * by proved distinct signed second-order separation at their exact shared point.
 * Other ambiguous tangents/singular endpoints return Uncertain. Exterior/material
 * classification, hole ownership, singular
 * charts and periodic chart stitching are separate stages required before publication.
 * The input is immutable; unsuccessful results contain no partial cycles. */
UVArrangement build_uv_cycles(std::span<const UVVertex> vertices,
                              std::span<const UVArc> arcs,
                              double position_tolerance = 1e-9,
                              double angle_tolerance = 1e-12,
                              size_t max_arcs = 131072);

struct UVRegion {
  size_t outer = 0;
  std::vector<size_t> holes;
};
struct UVRegions {
  UVArrangementStatus status = UVArrangementStatus::Failed;
  /** Indices into the caller's oriented boundary loops. Source geometry is retained. */
  std::vector<UVRegion> regions;
  size_t visited = 0;
  std::string message;
};
/** Group ALREADY CLASSIFIED simple material boundaries (material on the left).
 * Input loops must be noncrossing, disjoint, and use every arc exactly once.
 * Shared vertex identities, slits and unresolved witness proximity fail explicitly.
 * Geometric crossings/touches with separate identities must be resolved upstream.
 * Curve interval enclosures support winding classification without replacing native
 * curves by sampled source polygons. Negative loops belong to the innermost positive
 * enclosing loop. Periodic charts, intersecting boundaries and unbounded faces need
 * separate handling. This does not classify material in the opposite Boolean body.
 * Work across orientation, point location and containment is bounded globally.
 * At most 4096 loops participate in containment; unresolved results have no regions. */
UVRegions group_uv_regions(std::span<const UVVertex> vertices,
                            std::span<const UVArc> arcs,
                            std::span<const std::vector<UVArcUse>> loops,
                            double position_tolerance = 1e-9,
                            size_t max_visits = 262144);

struct UVJoinedWalk {
  std::vector<UVArcUse> uses;
  /** Half-open range of simple rings recovered from the original walk. */
  size_t first_ring = 0, end_ring = 0;
};

struct UVPartition : UVRegions {
  /** Both directed sides of the graph, including unused unbounded exterior cycles.
   * Region indices refer to these cycles, not to caller supplied material loops. */
  std::vector<std::vector<UVArcUse>> cycles;
  /** Material border walks whose corner traversal crosses between simple rings. */
  std::vector<UVJoinedWalk> joined_walks;
};
/** Group bounded regions of an already partitioned, noncrossing graph.
 * Adjacent regions may share cut arcs and vertices. Disconnected closed components
 * become holes of the innermost enclosing region, retaining their own interior
 * regions. This performs NO source-trim or other-body material classification.
 * Callers must classify/filter regions before constructing Boolean result faces.
 * All crossings/overlaps must be reconciled upstream as for build_uv_cycles.
 * Touching rings can bound one region with holes. Slits, ambiguous ring
 * ownership and unresolved proximity return Uncertain; periodic
 * stitching and singular charts remain unsupported. No partial result on failure.
 * The global winding budget and 4096-cycle cap bound containment work. */
UVPartition partition_uv_regions(std::span<const UVVertex> vertices,
                                 std::span<const UVArc> arcs,
                                 double position_tolerance = 1e-9,
                                 size_t max_visits = 262144);

/** Partition a resolved graph and retain only regions inside a source face.
 * trims[0] is its simple outer border. Simple loops can share vertices when
 * the arrangement resolves their material sides.
 * Every trim arc must exist in graph exactly once; trim traversal may be reversed.
 * Source borders are barriers in the region adjacency graph. Inside/outside is
 * propagated from the unbounded exterior, toggling across source borders and
 * remaining unchanged across internal cuts. Declared outer/hole sides must agree.
 * This avoids choosing interior samples and rejects contradictory trim topology.
 * Input crossings/overlaps must already be resolved, as for partition_uv_regions.
 * Returned cycles retain both sides, including discarded region borders; regions
 * contains only source material. Other-body classification is still separate.
 * Uses one global winding budget; failure has no partial cycles or regions. */
UVPartition partition_trimmed_uv_regions(
    std::span<const UVVertex> vertices,
    std::span<const UVArc> arcs,
    std::span<const std::vector<UVArcUse>> trims,
    double position_tolerance = 1e-9,
    size_t max_visits = 262144);

struct UVRegionWitnesses {
  UVArrangementStatus status = UVArrangementStatus::Failed;
  /** One point per supplied region, in region order; empty on failure. */
  std::vector<std::array<double,2>> points;
  size_t visited = 0;
  std::string message;
};
/** Find interior points of already resolved/grouped simple bounded regions.
 * Native winding with interval enclosures verifies each point is inside its outer
 * border and outside every hole, clear of those borders by the UV tolerance.
 * Trial offsets follow native curve tangents; unsuccessful trials never classify
 * material. No centroid/polygon approximation replaces the source curves.
 * Regions must already satisfy partition/grouping's noncrossing input contract.
 * This does not prove complete intersections, chart regularity or uniform other-
 * body classification over a face. An explicit narrow-witness request can
 * accept an enclosure-certified interior point with less clearance.
 * Each successive candidate starts from a different border sample. Visits
 * cover all trials globally; failure returns no partial points. */
UVRegionWitnesses find_uv_region_witnesses(
    std::span<const UVVertex> vertices,
    std::span<const UVArc> arcs,
    std::span<const std::vector<UVArcUse>> loops,
    std::span<const UVRegion> regions,
    double position_tolerance = 1e-9,
    size_t max_visits = 262144,
    size_t witness_index = 0,
    bool allow_narrow_witness = false);

struct UVTrimLocation {
  UVArrangementStatus status = UVArrangementStatus::Failed;
  bool inside = false;
  size_t visited = 0;
  std::string message;
  /** Signed outer-loop winding at a point with a resolved query. */
  int outer_winding = 0;
};
/** Immutable prepared source trimming region. Curves retain native supports and
 * parameters. Query contacts/proximity return Uncertain rather than inventing an
 * exact boundary certificate. Preparation checks simple outer-minus-holes topology
 * under the existing resolved, noncrossing input contract. */
class UVTrimClassifier {
  struct Data;
  std::shared_ptr<const Data> data_;
  explicit UVTrimClassifier(std::shared_ptr<const Data> data) : data_(std::move(data)) {}
  UVTrimLocation classify_point(std::array<double, 2>,
                                double,
                                size_t,
                                const std::array<std::array<double, 2>, 2> *enclosure = nullptr) const;
  friend std::optional<UVTrimClassifier> prepare_uv_trim_classifier(
      std::span<const UVVertex>, std::span<const UVArc>,
      std::span<const std::vector<UVArcUse>>, double, std::string *, size_t *);
 public:
  UVTrimClassifier() = default;
  /** Uniform membership of a closed UV rectangle, only after conservative
   * whole-curve bounds exclude EVERY trim border. Contacts or broad overlaps
   * return Uncertain; the center alone never establishes uniform membership.
   * Native border intervals subdivide to depth 24; unresolved leaves retain
   * Uncertain. Visits cover border exclusion and winding together. */
  UVTrimLocation classify_rectangle(std::array<double,2> minimum,
                                    std::array<double,2> maximum,
                                    double tolerance = 1e-9,
                                    size_t max_visits = 262144) const;
  UVTrimLocation classify(std::array<double,2> point,
                          double tolerance = 1e-9,
                          size_t max_visits = 262144) const;
  /** Classify an enclosed point using its rectangular arithmetic bounds. Both the
   * original curves and their connections at canonical endpoints must clear
   * the enclosure before it can establish strict material membership. */
  UVTrimLocation classify_enclosure(std::array<double, 2> minimum,
                                    std::array<double, 2> maximum,
                                    size_t max_visits) const;
};
std::optional<UVTrimClassifier> prepare_uv_trim_classifier(
    std::span<const UVVertex> vertices,
    std::span<const UVArc> arcs,
    std::span<const std::vector<UVArcUse>> trims,
    double tolerance = 1e-9,
    std::string *error = nullptr,
    size_t *remaining_visits = nullptr);

}  // namespace blender::solid
