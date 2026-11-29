/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_face_regions.hh"

namespace blender::solid::detail {

/** Recover a line in the original parameter only if its coefficients are exact. */
std::optional<Curve> exact_affine_rim_map(const Curve &map);

/** Recover an exact affine carrier independently from both incident face maps.
 * Copies of a complete native span retain the same coefficients and parameters.
 * The returned model is for a private Boolean retry. */
std::optional<Model> recover_affine_source_rims(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    double tolerance,
    size_t work);

}  // namespace blender::solid::detail
