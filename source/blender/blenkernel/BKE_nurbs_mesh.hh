/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 */

#include <memory>

#include "BLI_implicit_sharing_ptr.hh"

#include "BKE_nurbs_edit.hh"
#include "BKE_nurbs_tessellate.hh"

namespace blender {
struct Curve;
struct Mesh;
}  // namespace blender

namespace blender::bke::nurbs {

struct MeshDeleter {
  void operator()(Mesh *mesh) const;
};
using OwnedMesh = std::unique_ptr<Mesh, MeshDeleter>;

/** The mesh attribute and the retained preview hold independent references. Writes to the
 * attribute detach through Blender's normal copy-on-write mechanism. A new preview always
 * allocates its own storage before filling or rotating normals. */
class PreviewNormals {
  ImplicitSharingPtr<> owner_;
  Span<float3> values_;

 public:
  MutableSpan<float3> reinitialize(int64_t size);
  const ImplicitSharingInfo &sharing_info() const
  {
    return *owner_;
  }
  bool operator==(const PreviewNormals &other) const
  {
    return owner_ == other.owner_ || values_ == other.values_;
  }
  int64_t size() const
  {
    return values_.size();
  }
  IndexRange index_range() const
  {
    return values_.index_range();
  }
  const float3 *begin() const
  {
    return values_.begin();
  }
  const float3 *end() const
  {
    return values_.end();
  }
  const float3 &operator[](const int64_t index) const
  {
    return values_[index];
  }
};

/**
 * Derived display data with its retained source state and explicit source provenance. Transferring
 * mesh ownership to a GeometrySet does not transfer the source or make the mesh writable NURBS
 * geometry. Keep this record with the evaluated display cache for later source-hit resolution.
 */
struct MeshEvaluation {
  MEM_CXX_CLASS_ALLOC_FUNCS("NURBS Mesh Evaluation");

  ReadSnapshot source;
  /** Immutable display samples and connectivity can be shared across renderer handoffs.
   * The source lease above remains specific to this evaluation and its selection/revision. */
  std::shared_ptr<const SurfacePreview> preview;
  OwnedMesh mesh;
  /** Display face index -> original double preview triangle. The preview itself is retained,
   * including collapsed editing intermediates and triangles lost to float quantization. */
  SharedPreviewArray<int> mesh_to_preview_triangle;
  /** Source-derived display normals for each mesh corner, retained for rigid translations. */
  PreviewNormals corner_normals;
  /** Exactly collinear float triangles omitted before building Mesh corner-normal spaces. */
  int skipped_degenerate_float_triangles = 0;
  /** Measured double-to-float conversion deviation; not a surface approximation error bound. */
  double max_float_position_deviation = 0.0;
  /** Index-collapsed boundary segments omitted from the display mesh, retained in source data. */
  int skipped_repeated_point_segments = 0;
  /** Coincident consecutive samples on a native edge mapped to their shared display point. */
  Map<int, int> display_edge_sample_aliases;
  /** Computed degenerate source frames; zero custom normals request Blender's display fallback. */
  int undefined_normal_corners = 0;
  /** The UV triangulation came from a matching prior preview; positions were re-evaluated
   * unless this is an explicitly tagged interactive translation preview. */
  bool reused_tessellation = false;
  /** Source derivatives were unchanged by a uniform support translation. */
  bool reused_normals = false;
  /** A completed preview of the identical immutable geometry was shared for this evaluation. */
  bool reused_evaluation = false;
  /** Temporary rigid transform of an existing display. Each frame uses the drag's original
   * preview. Confirmation rebuilds the display from the source coefficients and tolerances. */
  bool is_transform_preview = false;
};

/** Object runtime owns this immutable result; failed evaluation retains its diagnostic. */
struct ObjectEvaluation {
  MEM_CXX_CLASS_ALLOC_FUNCS("NURBS Object Evaluation");

  SurfacePreviewOptions options;
  std::optional<MeshEvaluation> result;
  std::string error;
  /** A modal bevel may use a coarser display while dragging. Confirming the edit
   * replaces it with a full-resolution evaluation of the same exact source. */
  bool interactive_preview = false;
  /** One different completed display for immediate undo or redo. This entry
   * never links to another frame, and never stores a temporary drag preview. */
  std::shared_ptr<const ObjectEvaluation> alternate;
};

/** Shared native/compatibility preview density. A legacy two-by-two patch has 2 * resolution
 * samples, including its endpoints, so use 2 * resolution - 1 intervals per span. Preserve that
 * grid density when entering native editing. The current uniform preview uses the larger U/V
 * setting; render overrides are applied independently before choosing that setting. */
SurfacePreviewOptions curve_preview_options(const Curve &curve, bool for_render = false);

/**
 * Build a derived float Mesh from an immutable NURBS source. Shares boundary samples by source
 * identity and retains per-triangle face/UV provenance in the accompanying preview. Exactly
 * collinear float triangles can be repaired by flipping an interior preview diagonal within the
 * same UV region. Remaining collinear triangles are counted and omitted from the Mesh, with an
 * explicit map back to the double preview. Consecutive samples of one edge can share a display
 * point at the same float position. Distinct source vertices retain their identities. Rejects float
 * overflow; reports measured float quantization. Derived diagonals are not source topology.
 * The mesh renderer's optimal-display mask keeps U/V wires on rectangular charts and triangle
 * wires on other trims, independently for each source face. Boundary and loose source edges
 * remain visible. Source identities, coefficients, tolerances and selection are never changed.
 * Corner normals come from source derivatives and face orientation, with one-sided knot limits
 * toward each triangle. Computed degenerate frames are counted and use Blender's display-normal
 * fallback. Regular frames use Blender's floating-point free corner normals; undefined frames
 * retain its encoded automatic fallback. No continuity or derivative error certificate is implied.
 * A previous successful object evaluation can provide a reusable UV triangulation; it
 * must retain the source and options that generated it. Does not apply modifiers, create texture
 * UVs or make a persistent Mesh ID.
 */
std::optional<MeshEvaluation> evaluate_mesh(const ReadSnapshot &source,
                                            const SurfacePreviewOptions &options,
                                            std::string *r_error = nullptr,
                                            const ObjectEvaluation *previous = nullptr);

/** Transport an unchanged display during a translation of whole independent components. Each
 * active surface and edge curve must be either unchanged or translated uniformly by the requested
 * amount; shared display samples must agree on their displacement. Partial control-net
 * deformations fall back to ordinary evaluation. The caller must use the same preview settings as
 * previous.
 * The independent display_mesh must correspond to previous (its mesh may have been transferred
 * to the renderer). Reassemble display connectivity when rounding changes which samples
 * coincide along an edge. Unsupported changes in display visibility, undefined source normals
 * and overflow fall back to ordinary evaluation. Rounded sample transport is only an interactive
 * preview, not a fresh source evaluation or geometric-error certificate. The editor must discard
 * it on confirmation and cancellation. */
std::optional<MeshEvaluation> translate_mesh_preview(const ReadSnapshot &source,
                                                     const ObjectEvaluation &previous,
                                                     const Mesh &display_mesh,
                                                     const double3 &translation);

/** Transport an interactive rotation using the same coefficient and display checks as Move.
 * The caller discards this temporary preview when the transform ends. */
std::optional<MeshEvaluation> rotate_mesh_preview(const ReadSnapshot &source,
                                                  const ObjectEvaluation &previous,
                                                  const Mesh &display_mesh,
                                                  const double4x4 &transform);

}  // namespace blender::bke::nurbs
