/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_boolean.hh"

#include <array>

namespace blender::solid::detail {

/** The caller has checked native source geometry and both boundary orientations.
 * Empty optional means the native solver should handle the request. */
std::optional<BooleanResult> try_smlib_boolean(const Model &source,
                                               std::span<const Id> first,
                                               std::span<const Id> second,
                                               BooleanOperation operation,
                                               bool preserve_source_faces,
                                               const BooleanDiagnostics &diagnostics);

/** One imprinted cut graph feeds both closed Split pieces. */
std::optional<std::array<BooleanResult, 2>> try_smlib_split(const Model &source,
                                                           std::span<const Id> first,
                                                           std::span<const Id> second);

/** A regular closed intersection with confirmed correspondence on both operands. */
std::optional<Model> try_smlib_section(const Model &source,
                                       std::span<const Id> first,
                                       std::span<const Id> second);

}  // namespace blender::solid::detail
