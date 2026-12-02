/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_parametric.hh"

#include <set>

namespace blender::solid::detail {

struct AxisAlignedSplineSweep {
  int world_axis;
  std::array<double, 2> interval;
};

/** Recognize a monotone Bézier profile with rulings along one world axis.
 * The positive weights and consistently oriented rulings give an injective
 * chart even when the axial extents vary along the profile. */
std::optional<int> axis_aligned_spline_ruling(const Surface &surface);

bool have_same_spline_ruling_profile(const Surface &first, const Surface &second, int axis);

/** Recognize an injective rational Bézier profile swept linearly along one
 * world axis. U follows the profile and V spans the sweep on [0, 1]. */
std::optional<AxisAlignedSplineSweep> axis_aligned_spline_sweep(const Surface &surface);

/** Recognize the exact linear sweep direction and stations of a spline.
 * The profile can curve back on itself. Prove finite chart contact separately. */
std::optional<AxisAlignedSplineSweep> uniform_axis_aligned_spline_sweep(const Surface &surface);

struct AffineTrimRectangle {
  SurfaceDomain domain;
  /** Indices of U-constant and V-constant coedges, in increasing coordinate order. */
  std::array<std::array<std::vector<size_t>, 2>, 2> sides;
};

std::optional<AffineTrimRectangle> affine_trim_rectangle(const Model &model,
                                                        const Face &face,
                                                        size_t &work);

bool have_same_spline_sweep_profile(const Surface &first,
                                    const AxisAlignedSplineSweep &a,
                                    const Surface &second,
                                    const AxisAlignedSplineSweep &b);

/** Compare two native affine rim maps in the common swept coordinates. */
bool same_swept_parameter_map(const Curve &first,
                              const Curve &second,
                              const std::array<AxisAlignedSplineSweep, 2> &sweeps);

/** Prove that a shared rim lies across, rather than along, the same sweep. */
bool same_spline_sweep_station(const Surface &first,
                               const Curve &first_map,
                               const Surface &second,
                               const Curve &second_map);

/** Prove that contacts between Bézier patches are isolated boundary points
 * or lie entirely along already shared straight native borders. */
bool spline_patches_need_no_boundary_cuts(const Model &source,
                                         const std::array<const Face *, 2> &faces,
                                         const std::array<const Surface *, 2> &surfaces,
                                         double tolerance,
                                         size_t &work);

/** Prove that a Bézier patch and a straight-bordered planar face meet at most
 * at isolated points on their boundaries. */
bool spline_plane_meets_only_at_boundary_points(const Model &source,
                                                const Face &spline_face,
                                                const Surface &spline,
                                                const Face &plane_face,
                                                const Surface &plane,
                                                double tolerance,
                                                size_t &work);

/** Prove a planar trim misses the straight contact of a positive-weight
 * spline with the trim's support. */
bool planar_trim_misses_spline_support_contact(const Model &source,
                                               const Surface &spline,
                                               const Face &plane_face,
                                               const Surface &plane,
                                               double tolerance,
                                               size_t &work);

/** All bounded plane contact along this sweep rim already has shared edges. */
bool shared_spline_sweep_rim_covers_plane_contact(const Model &source,
                                                  const Face &spline_face,
                                                  const Surface &spline,
                                                  const Face &plane_face,
                                                  const Surface &plane,
                                                  double profile_parameter,
                                                  double tolerance,
                                                  size_t &work);

/** A plane meets this patch only along an original side whose complete
 * native edge was already cut into the same planar face. */
bool spline_plane_contact_uses_resolved_rim(const Model &source,
                                           const Face &face,
                                           const Surface &spline,
                                           const Surface &plane,
                                           const std::set<Id> &resolved_edges,
                                           size_t &work);

/** Certify that an original swept conic and a rational patch can meet only
 * at shared source vertices. Returns false for unproved incidences. */
bool spline_sweep_projection_meets_only_at_existing_corners(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &surfaces,
    size_t &work);

}  // namespace blender::solid::detail
