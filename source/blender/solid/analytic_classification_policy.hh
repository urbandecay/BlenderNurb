/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_face_regions.hh"
#include <cmath>

namespace blender::solid::detail {
inline bool valid_analytic_classification_policy(size_t candidates,size_t opposite,
    BooleanOperand operand,const AnalyticRegionClassificationOptions &options)
{
  const auto &t = options.tolerance;
  return !(opposite == 0 || candidates > 4096 || opposite > 4096 ||
      !(t.distance > 0) || !std::isfinite(t.distance) || t.angle < 0 || t.angle >= 1 ||
      !std::isfinite(t.angle) || !options.max_pairs || options.max_pairs > 1048576 ||
      candidates > options.max_pairs/opposite || !options.max_bound_visits || options.max_bound_visits > 1048576 ||
      !options.max_quadric_visits || options.max_quadric_visits > 16777216 ||
      !options.max_halfspace_visits || options.max_halfspace_visits > 16777216 ||
      !options.max_trim_visits || options.max_trim_visits > 16777216 ||
      options.max_bound_depth > 32 || !options.max_region_visits || options.max_region_visits > 16777216 ||
      (operand != BooleanOperand::First && operand != BooleanOperand::Second));
}
}  // namespace blender::solid::detail
