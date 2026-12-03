/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_boolean.hh"

namespace blender::solid::detail {

/** Combine aligned native filleted boxes whose straight bands overlap. The result
 * uses the original rounded ends and shares the authored edges at one cross section.
 * Operands must already have passed closed-boundary validation. */
std::optional<Model> boolean_aligned_rounded_boxes(const Model &source,
                                                   std::span<const Id> first,
                                                   std::span<const Id> second,
                                                   BooleanOperation operation);

/** Return the perimeter of the coincident side patches as two original wire rings. */
std::optional<Model> section_aligned_rounded_boxes(const Model &source,
                                                   std::span<const Id> first,
                                                   std::span<const Id> second);

}  // namespace blender::solid::detail
