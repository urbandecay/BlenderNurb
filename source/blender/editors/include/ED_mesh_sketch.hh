/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_string_ref.hh"

namespace blender {
struct ARegion;
struct Scene;

namespace ed::mesh_sketch {

/** Scene properties for persistent viewport annotations and construction guides. */
inline constexpr StringRef annotations_name("mesh_sketch_annotations");
inline constexpr StringRef hidden_guides_name("mesh_sketch_guides_hidden");

/** Snap to a visible guide, preferring its anchor and intersections over the line itself. */
bool snap_construction_line(const Scene &scene,
                            const ARegion &region,
                            const float2 &cursor,
                            float &distance,
                            float3 &position);

}  // namespace ed::mesh_sketch
}  // namespace blender
