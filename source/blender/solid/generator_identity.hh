/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_quadric.hh"
#include "exact_predicates.hh"
#include <algorithm>
#include <array>
#include <span>

namespace blender::solid::detail {
/** Bounded fallback for validated parallel Cylinder supports whose radial frames differ.
 * The full native radial section identifies every separated transverse generator. */
std::optional<SurfaceIntersection> parallel_affine_support_generators(
    const Surface &first, const Surface &second, ConicQuadricOptions options,
    size_t &visits, std::string *error = nullptr);

template<typename Visit>
bool generator_section_identity(const Curve &line,const Curve &conic,
    const Surface &shared,std::span<const Surface *const> cylinders,Visit &&visit,
    const SurfaceIntersection *known = nullptr)
{
  if (cylinders.size() != 2 ||
      std::find(cylinders.begin(),cylinders.end(),&shared) == cylinders.end()) return false;
  // Original radial coordinates must agree for the entire Conic. Differences
  // in its center or radial axes may only be axial (including oblique sections).
  const std::array first{conic.origin,conic.u,conic.v};
  const std::array second{shared.origin,shared.u,shared.v};
  for (int part = 0; part < 3; ++part) for (int i = 0; i < 3; ++i) {
    visit(); const int j = (i+1)%3,k = (i+2)%3;
    const auto axial = exact::product_sum_sign({
        {first[part][j],shared.w[k]},{-second[part][j],shared.w[k]},
        {-first[part][k],shared.w[j]},{second[part][k],shared.w[j]}});
    if (!axial || *axial) return false;
  }
  std::optional<SurfaceIntersection> regenerated;
  if (!known) {
    for (int work = 0; work < 64; ++work) visit();
    regenerated = intersect_parallel_cylinders(*cylinders[0],*cylinders[1]);
    if (!regenerated) return false;
    known = &*regenerated;
  }
  if (known->state != SurfaceIntersectionState::Curves || known->tangent ||
      (known->curves.size() != 2 && known->curves.size() != 4)) return false;
  // Require the native generator's original coefficients, rather than proximity
  // to a reconstructed branch. This supplies the underlying root identity even
  // when its radial coordinates cannot be stored exactly.
  for (const auto &branch : known->curves) {
    visit();
    if (branch.origin == line.origin && branch.u == line.u) return true;
  }
  return false;
}
}  // namespace blender::solid::detail
