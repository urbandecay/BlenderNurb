/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_spline.hh"

namespace blender::solid::detail {

/* Local to a single batch over immutable spline data. Validate the complete
 * knot vectors and pole arrays once. Each sample still checks its parameter,
 * active basis, denominator and finite result. */
class CurveSampler {
  const RationalBSplineCurve *data_;

 public:
  explicit CurveSampler(const RationalBSplineCurve &data, std::string *error = nullptr)
      : data_(validate_spline(data, error) ? &data : nullptr)
  {
  }
  CurveSampler(RationalBSplineCurve &&) = delete;
  std::optional<SplineCurveSample> sample(double parameter, std::string *error = nullptr) const;
};

class SurfaceSampler {
  const RationalBSplineSurface *data_;

 public:
  explicit SurfaceSampler(const RationalBSplineSurface &data, std::string *error = nullptr)
      : data_(validate_spline(data, error) ? &data : nullptr)
  {
  }
  SurfaceSampler(RationalBSplineSurface &&) = delete;
  std::optional<SplineSurfaceSample> sample(double u, double v, std::string *error = nullptr) const;
};

}  // namespace blender::solid::detail
