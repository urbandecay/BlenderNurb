/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parameter_curves.hh"

#include <algorithm>

namespace blender::solid {

IntersectionCurveMaps map_intersection_curve(const Curve &spatial,
                                            const Edge &edge,
                                            const std::array<Surface, 2> &surfaces,
                                            const std::array<SurfaceDomain, 2> &charts,
                                            const ParameterCurveFitOptions options,
                                            const std::array<const Curve *, 2> &profiles)
{
  IntersectionCurveMaps result;
  std::array<std::optional<Curve>, 2> pending;
  for (int i = 0; i < 2; ++i) {
    if (i > 0 && (result.visited >= options.max_visits ||
                  result.segments >= options.max_segments))
    {
      result.status = ParameterCurveStatus::Limit;
      result.message = "Intersection maps exhausted their shared fitting budget";
      return result;
    }
    ParameterCurveFitOptions remaining = options;
    remaining.max_visits -= result.visited;
    remaining.max_segments -= result.segments;
    auto fit = fit_parameter_curve(spatial, edge, surfaces[i], charts[i], remaining, profiles[i]);
    result.visited += fit.visited;
    result.segments += fit.segments;
    result.max_bound = std::max(result.max_bound, fit.max_bound);
    if (fit.status != ParameterCurveStatus::Verified || !fit.curve) {
      result.status = fit.status == ParameterCurveStatus::Verified ?
                          ParameterCurveStatus::Unresolved : fit.status;
      result.message = std::string(i == 0 ? "First" : "Second") + " intersection map: " +
                       fit.message;
      return result;
    }
    pending[i] = std::move(fit.curve);
  }
  result.status = ParameterCurveStatus::Verified;
  result.curves = std::move(pending);
  return result;
}

}  // namespace blender::solid
