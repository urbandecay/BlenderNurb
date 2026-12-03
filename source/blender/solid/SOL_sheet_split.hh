/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_boolean.hh"

namespace blender::solid {

struct SheetSplitPiece {
  Model model;
  std::vector<BooleanFaceSource> face_sources;
};

/** Split an open manifold target into independent native pieces along the
 * bounded intersection with a connected cutter. The cutter can be open or closed. */
std::optional<std::vector<SheetSplitPiece>> split_open_sheet(const Model &source,
                                                            std::span<const Id> target,
                                                            std::span<const Id> cutter,
                                                            std::string *error = nullptr);

/** Return editable intersection edges without changing either operand. */
std::optional<Model> section_surface_components(const Model &source,
                                                std::span<const Id> first,
                                                std::span<const Id> second,
                                                std::string *error = nullptr);
std::optional<Model> section_surface_components(const Model &source,
                                                std::span<const Id> first,
                                                std::span<const Id> second,
                                                std::string *error,
                                                BooleanBackend backend,
                                                bool &r_used_smlib);

/** Partition a closed target with a finite open sheet. Each native cut edge
 * must pair with a cap from the cutter, and every result shell is closed.
 * Result models are independent. Face ancestry refers to the authored input,
 * including cutter faces used as caps. The original model stays immutable. */
std::optional<std::vector<SheetSplitPiece>> split_body_with_sheet(
    const Model &source,
    std::span<const Id> target,
    std::span<const Id> cutter,
    std::optional<int> target_orientation = std::nullopt,
    std::string *error = nullptr);

}  // namespace blender::solid
