/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_geometry.hh"
#include <span>

namespace blender::solid {

struct EdgeSplitPoint {
  Id edge = 0;
  double parameter = 0;
  /** Existing shared intersection vertex, or zero to allocate at the curve point. */
  Id vertex = 0;
};
struct EdgePartition {
  Id source = 0;
  /** Replacement edges in source parameter traversal order, including descending trims. */
  std::vector<Id> edges;
};
struct EdgePartitionResult {
  Model model;
  std::vector<EdgePartition> partitions;
};

/** Apply already resolved edge-intersection events in one immutable transaction.
 * Preserve support curves, exact parameters, face identities and each occurrence's
 * parameter curve. Update every outer/hole/seam occurrence, reversing segment order
 * for reversed coedges. Exact duplicate events coalesce; conflicting identities and
 * endpoint/out-of-domain events fail. Nearby events are never silently merged.
 *
 * This does not discover intersections or certify that distinct events are geometrically
 * resolved. The source and output must pass validate_source; surface families whose
 * current validator requires a fixed boundary template can still reject subdivision.
 * Added face occurrences are capped at 16 * max_points, including seam duplicates.
 * Unsuccessful transactions return no partial model. */
std::optional<EdgePartitionResult> partition_edges(
    const Model &source,
    std::span<const EdgeSplitPoint> points,
    std::string *error = nullptr,
    size_t max_points = 131072);

}  // namespace blender::solid
