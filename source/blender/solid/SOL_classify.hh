/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_geometry.hh"
#include <span>

namespace blender::solid {

enum class PointClassification { Outside, Inside, Boundary, Uncertain };

struct ClassificationTolerance {
  /** Absolute uncertainty band in model units. Nearby supports are never snapped together.
   * A point in this band which is not on the support returns Uncertain, not Boundary. */
  double distance = 1e-9;
  double angle = 1e-12;
};

/** Classify against the bounded native face, including its holes. Inside means on the
 * support and inside its trims; Boundary means on a trimming edge. Supports accepted:
 * Plane, affine Cylinder/Sphere, Cone, and Extrusion of a Conic. Native cones
 * accept one angular sweep bounded by an elliptic or rational rim and either
 * a second rim or their apex. Planes accept all native curve
 * kinds through a verified/projected simple UV trimming region. General borders
 * on Cylinder supports require explicit checked UV curves on every border and a
 * finite angular chart spanning less than a full wrap. Other cylindrical inputs
 * keep the analytic Line/Conic route. Sphere supports require checked UV curves
 * on all borders in a finite angular chart excluding poles and a full wrap.
 * Equal-weight BSpline faces require exact projection onto the two native
 * parameters along world axes and checked UV curves. Their height is bounded
 * with interval arithmetic and possible support contacts return Uncertain.
 * General trim contacts return Uncertain.
 * No tessellation or fitting is used. Invalid/unsupported input returns nullopt and an error. */
std::optional<PointClassification> classify_face_point(const Model &model,
                                                       const Face &face,
                                                       Vec3 point,
                                                       ClassificationTolerance tolerance = {},
                                                       std::string *error = nullptr);

/** Classify only the native trimming region. The caller must already have certified that
 * point lies on the face support (for example, a vertex produced by analytic intersection).
 * This skips the redundant support residual test without projecting or moving geometry. */
std::optional<PointClassification> classify_face_trim_point(const Model &model,
                                                            const Face &face,
                                                            Vec3 point,
                                                            ClassificationTolerance tolerance = {},
                                                            std::string *error = nullptr);

/** Batch trim-only queries on one stored source face. Prepare its support/UV
 * region once; preserve query order and all four point states. The caller must
 * establish support membership, as for classify_face_trim_point. At most 131072
 * points; invalid later points return no partial states. Empty input still
 * validates the source face, support and policy. This is not whole-face proof. */
std::optional<std::vector<PointClassification>> classify_face_trim_points(
    const Model &model,
    Id face,
    std::span<const Vec3> points,
    ClassificationTolerance tolerance = {},
    std::string *error = nullptr);

/** Ray parity against a closed collection of faces. Multiple closed shells use even/odd
 * material membership, including cavities. Each boundary edge must occur twice.
 * Ray contacts with trim edges, tangencies, and numerically ambiguous intersections discard
 * the entire ray before another direction is attempted. Exhausted retries return Uncertain.
 * When spline faces share a proved projection along one ray direction, parity
 * first tries both signs of that direction. If neither ray gives a crossing
 * count or there is no common projection, bounded root isolation checks the
 * spline intersections on each attempted general ray.
 * Unsupported surface/trim families fail explicitly even if a ray would miss them. */
/** Batch point queries prepare the opposite body's supports and closure once.
 * States preserve Inside/Outside/Boundary/Uncertain individually in input order.
 * At most 131072 points; any invalid point/body or unsupported support/trim returns
 * nullopt with no partial states, even if earlier queries could be classified.
 * Empty queries still validate body support/closure and policy. No input mutation.
 * This classifies points only; whole-face membership needs complete intersections. */
std::optional<std::vector<PointClassification>> classify_body_points(
    const Model &model,
    const std::vector<Id> &faces,
    std::span<const Vec3> points,
    ClassificationTolerance tolerance = {},
    std::string *error = nullptr);

std::optional<PointClassification> classify_body_point(const Model &model,
                                                       const std::vector<Id> &faces,
                                                       Vec3 point,
                                                       ClassificationTolerance tolerance = {},
                                                       std::string *error = nullptr);

std::optional<PointClassification> classify_body_point(const Model &model,
                                                       Vec3 point,
                                                       ClassificationTolerance tolerance = {},
                                                       std::string *error = nullptr);

/** Determine the orientation of one connected closed Plane/BSpline shell.
 * A segment through a bounded planar face must clear every other
 * support and have opposite material membership at its ends. Returns 1 for
 * outward, -1 for inward, and no value when the proof is inconclusive. */
std::optional<int> classify_planar_shell_orientation(const Model &model,
                                                      const std::vector<Id> &faces,
                                                      ClassificationTolerance tolerance = {});

/** Also accepts a certified transverse crossing through an interior spline trim. */
std::optional<int> classify_shell_orientation(const Model &model,
                                              const std::vector<Id> &faces,
                                              ClassificationTolerance tolerance = {});

struct CavityShellOwner {
  size_t index;
  std::optional<int> orientation;
};

/** Identify cavity shells by complete boundary separation, strict containment and opposite
 * orientation. The first `fixed_roots` shells remain separate operands. Unsupported or
 * unclassified shells retain their own index. Input shell faces must come from the same model.
 * Ambiguous ownership returns no grouping. */
std::optional<std::vector<CavityShellOwner>> classify_cavity_shell_owners(
    const Model &model,
    std::span<const std::vector<Id>> shells,
    size_t fixed_roots = 0,
    std::string *error = nullptr);

}  // namespace blender::solid
