/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_geometry.hh"

namespace blender::solid {

struct BooleanBodyPlaneSplit {
  Model negative, positive;
};

/** Split a closed native body by an infinite plane. The negative/positive bodies include
 * analytic planar caps, with inner loops for cavities. An empty side is an empty Model.
 * Source geometry stays immutable, including on failure. Multiple closed shells are accepted.
 *
 * Supports planes, affine cylinders and conic extrusions. Cone sections
 * can cut across generators or through existing rims. Finite parabolic
 * and hyperbolic arcs are represented as rational quadratic curves.
 * Angular subdivisions follow shared rim edges through adjoining conical faces.
 * Ruled conic lofts support cuts parallel to their rims.
 * assembly_tolerance is an explicit vertex-joining policy; zero preserves distinct positions.
 * No points are projected, no topology is inferred from tessellation, and unsupported or
 * unresolved configurations fail with an error rather than returning a partial solid. */
std::optional<BooleanBodyPlaneSplit> boolean_split_body_by_plane(const Model &source,
                                                                 const Surface &plane,
                                                                 double assembly_tolerance = 0,
                                                                 std::string *error = nullptr);

namespace detail {
/** Split selected cone sectors between their rims and apexes, retaining the
 * original rim-facing IDs and the surrounding native edge maps. */
std::optional<Model> partition_cone_tip_faces(const Model &source,
                                             std::span<const Id> tips,
                                             const Surface &plane,
                                             std::vector<Id> &apex_faces,
                                             std::string *error);
}

}  // namespace blender::solid
