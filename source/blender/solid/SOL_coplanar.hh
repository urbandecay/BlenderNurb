/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_face_regions.hh"

namespace blender::solid {
struct CoplanarOverlayOptions {
  PlanarCutCrossingOptions crossings;
  size_t max_edges = 4096,max_cells = 4096;
  size_t max_region_visits = 262144,max_trim_visits = 262144;
};
struct CoplanarInterfaceOptions {
  PlanarCutCrossingOptions crossings;
  size_t max_edges = 4096,max_cuts = 4096,max_trim_visits = 262144;
};
struct CoplanarFaceInterfaces {
  /** Original native-edge parameters; the result contains no Model or new native IDs. */
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  size_t compared_pairs = 0,junction_visits = 0,trim_visits = 0;
};
/** Discover reused-edge interfaces between exactly coplanar Line/Conic faces.
 * Complete cross-border discovery partitions each ORIGINAL edge parameter range
 * before classifying its open intervals against the opposing source trim.
 * Every existing adjacent face occurrence is retained as source_boundary, with
 * its original traversal and chart. The opposing face supplies an interior use
 * unless it already owns that same native edge. Separate face pairs can collect
 * these raw instructions before ONE global graph transaction. Query views retain
 * original entity IDs; no new support or vertex IDs are allocated. Unresolved contacts, missing curved
 * charts, repeated seam incidences and work limits fail without partial output.
 * This is bounded pair discovery, not whole-solid completeness or ownership. */
std::optional<CoplanarFaceInterfaces> intersect_coplanar_face_interfaces(
    const Model &source,Id first,Id second,CoplanarInterfaceOptions options = {},
    std::string *error = nullptr);
struct CoplanarOverlayCell {
  Id face = 0;
  /** Bit 1: inside first source face; bit 2: inside second source face. */
  unsigned membership = 0;
  SurfaceUV uv{};
  Vec3 witness;
};
struct CoplanarFaceOverlay {
  Model model;
  std::array<Id,2> source_faces{};
  /** Effective source border/face senses relative to the canonical Plane. */
  std::array<int,2> normal_sense{};
  std::vector<CoplanarOverlayCell> cells;
  std::vector<IntersectionVertex> vertices;
  std::vector<VertexAlias> aliases;
  std::vector<EdgePartition> partitions;
  size_t compared_pairs = 0,junction_visits = 0,trim_visits = 0;
};
struct CoplanarSharedOwnership {
  Id face = 0;
  /** Source face ID supplying this shared boundary, or zero to discard it. */
  Id owner = 0;
};
/** Overlay two exactly coplanar native planar faces with Line/Conic borders.
 * Discover every cross-border intersection, partition the original native edges
 * once (including adjacent faces), and construct connected A-only/B-only/shared
 * cells on a deterministic common Plane. Native supports/parameters are retained.
 * Source holes and existing shared native edges are included. Transverse roots
 * use the existing bounded numerical policies; unknown tangencies, coincident
 * independent edges and unsupported curves fail without a partial model.
 * Cells have neutral common-chart orientation; normal_sense records each source.
 * This is planar region topology, not closed-solid coincidence ownership. */
std::optional<CoplanarFaceOverlay> overlay_coplanar_faces(
    const Model &source,Id first,Id second,CoplanarOverlayOptions options = {},std::string *error = nullptr);
/** Local regularized solid-boundary ownership for SHARED overlay cells only.
 * Requires correctly oriented solid boundary faces. Same-facing Union/Intersect
 * keep one deterministic owner; same-facing Subtract removes the shared area.
 * Opposite-facing Union/Intersect remove the internal/zero-volume interface;
 * opposite-facing Subtract keeps the first operand's boundary. Exclusive cells
 * still require whole-body membership. No geometry or topology is changed. */
std::optional<std::vector<CoplanarSharedOwnership>> resolve_coplanar_shared_ownership(
    const CoplanarFaceOverlay &overlay,BooleanOperation operation,std::string *error = nullptr);
/** Native planar set operation on the overlay's cells. Returns open face patches
 * (or an intentional empty result), inheriting the first face's effective border
 * direction and orientation flag. This does not sew adjacent 3D solid walls. */
std::optional<NativeFaceAssembly> boolean_coplanar_faces(
    const Model &source,Id first,Id second,BooleanOperation operation,
    CoplanarOverlayOptions options = {},std::string *error = nullptr);
}  // namespace blender::solid
