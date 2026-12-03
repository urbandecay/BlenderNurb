/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_face_regions.hh"

#include <map>

namespace blender::solid::detail {
struct PreparedAnalyticRegions;

/** Count the multi-span trim controls that contribute to bounded chart search work. */
void count_operand_spline_trim_controls(const Face &face, size_t &count);

/** Allocate shared discovery work according to the size of the authored operands. */
void scale_operand_pair_work(PlanarQuadricBatchOptions &options,
                             std::array<size_t, 2> face_counts,
                             std::array<size_t, 2> spline_counts,
                             size_t trim_controls,
                             bool has_spline_support);

/** The two results of a closed-body Split use the same authored operands and
 * proof policy. A private retry can have different geometry and always proves
 * its own regions. */
std::optional<NativeFaceAssembly> boolean_analytic_face_groups_reusing_regions(
    const Model &source,
    std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,
    BooleanOperation operation,
    AnalyticFaceGroupBooleanOptions options,
    std::string *error,
    std::shared_ptr<const PreparedAnalyticRegions> *split_regions);

/** Retain supplied maps and complete original analytic borders in the same chart. */
SurfaceDomain prepare_cylinder_trim_chart(const Model &model, Face &face, size_t &visits);

/** Leave separated tip patches intact and subdivide the remaining cone sectors
 * at a plane whose apex side has been proved clear of the other operand. */
std::optional<Model> partition_separated_cone_tips(const Model &model,
                                                   std::map<Id, size_t> &owners,
                                                   std::map<Id, Id> &face_sources);

bool plane_misses_chart(const Surface &plane,
                        const ParametricSurface &chart,
                        size_t &work,
                        double padding = 0);

/** Prepare a private retry with certified cutting-support junctions on existing mapped
 * seams. Only local spline spans within their original map budgets may change. */
std::optional<Model> refit_mapped_junctions(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &groups,
    SurfaceKind constraint_kind,
    double tolerance);

/** Rejoin saved spline halves with a complete matched planar interface.
 * A private reconstruction must resection into the original material
 * pieces before the unchanged exterior faces can replace the operands. */
std::optional<NativeFaceAssembly> rejoin_capped_spline_split(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    double tolerance,
    size_t work);

/** Complete-pair mode is reserved for the automatic closed-operand Boolean. */
std::optional<AnalyticOperandRegions> prepare_operand_regions(
    const IntersectionGraphResult &graph,
    std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,
    AnalyticOperandRegionOptions options,
    bool complete_pairs,
    std::string *error,
    bool align_planar_endpoints = false);

std::optional<AnalyticCutFaceRegions> resolve_cut_faces(
    const IntersectionGraphResult &graph,
    std::span<const IntersectionFaceRegionRequest> requests,
    AnalyticCutFaceOptions options,
    bool complete_pairs,
    std::string *error,
    bool align_planar_endpoints = false);
}  // namespace blender::solid::detail
