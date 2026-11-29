/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "exact_predicates.hh"
#include "native_endpoint_jet.hh"

#include <array>

namespace blender::solid::detail {

/** A plane equation n.x * x + n.y * y + n.z * z + d = 0 with exact
 * coefficients, including when it has no native double-precision frame. */
using ExactPlaneEquation = std::array<exact::Expansion, 4>;

std::optional<std::array<ExactPlaneEquation, 2>> factor_cylinder_intersection_equations(
    const Surface &first, const Surface &second);

std::optional<Surface> representable_factor_plane(const ExactPlaneEquation &equation);

/** World-coordinate numerators of the constant, cosine, and sine terms.
 * Their common denominator preserves the source cylinder's angular phase. */
struct CylinderFactorConic {
  std::array<std::array<exact::Expansion, 3>, 3> coefficients;
  exact::Expansion denominator;
};

/** Exact world line implied by a fixed-angle cylinder chart map. */
struct CylinderChartGenerator {
  std::array<exact::Expansion, 3> origin, direction;
};

std::optional<CylinderChartGenerator> cylinder_chart_generator(const Surface &cylinder,
                                                               Vec3 radial,
                                                               double height,
                                                               double speed);
std::optional<std::array<exact::Expansion, 2>> factor_generator_equation(
    const ExactPlaneEquation &factor, const CylinderChartGenerator &generator);

std::optional<CylinderFactorConic> cylinder_factor_conic(const Surface &cylinder,
                                                        const ExactPlaneEquation &factor);
std::optional<Curve> rounded_factor_conic(const CylinderFactorConic &conic);
std::optional<Vec3> factor_conic_cardinal_point(const CylinderFactorConic &conic, int phase);

/** Isolate all transverse contacts of an exact factor conic with a native
 * plane, keeping the cylinder's original angle and bounded edge interval. */
std::optional<std::vector<BoundedConicRoot>> bounded_factor_conic_plane_roots(
    const CylinderFactorConic &conic,
    const Curve &stored,
    const Edge &edge,
    const Surface &plane,
    double tolerance,
    size_t &work);

/** Compare the exact cardinal point to the root of constant + slope * t
 * along an authored line, before either position is rounded for storage. */
bool factor_conic_cardinal_matches_line(const CylinderFactorConic &conic,
                                        int phase,
                                        const Curve &line,
                                        const exact::Expansion &constant,
                                        const exact::Expansion &slope);
bool factor_conic_cardinal_matches_line(const CylinderFactorConic &conic,
                                        int phase,
                                        const CylinderChartGenerator &line,
                                        const exact::Expansion &constant,
                                        const exact::Expansion &slope);

/** Resolve all common branch points when their angles are cardinal. */
std::optional<std::vector<int>> factor_conic_cardinal_contacts(
    const CylinderFactorConic &conic, const ExactPlaneEquation &factor);

/** Isolate transverse roots of one exact factor on a cylinder rim. Verify
 * their identity against the opposite cylinder's original rim intersections.
 * A translation, when supplied, is the exact displacement from the stored
 * rim to the cylinder chart's constant-height lift. */
std::optional<std::vector<BoundedConicRoot>> bounded_factored_rim_roots(
    const Curve &rim,
    const Edge &edge,
    const ExactPlaneEquation &factor,
    const Surface &opposing,
    double tolerance,
    size_t &work,
    const std::array<exact::Expansion, 3> *rim_translation = nullptr);

/** Evaluate a direction when affine is false, or a point when it is true. */
inline std::optional<exact::Expansion> factor_plane_value(const ExactPlaneEquation &equation,
                                                          Vec3 vector,
                                                          bool affine)
{
  exact::Expansion value = affine ? equation[3] : exact::Expansion{0};
  for (int axis = 0; axis < 3; ++axis) {
    if (!exact::accumulate_scaled(value, equation[axis], vector[axis])) {
      return {};
    }
  }
  return value;
}

}  // namespace blender::solid::detail
