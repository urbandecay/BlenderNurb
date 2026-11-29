/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <optional>

namespace blender {
struct NurbsCurveGeometry;
struct NurbsSurfaceGeometry;
struct NurbsTopologyEdge;

namespace solid {
struct Curve;
struct Surface;
}

namespace bke::nurbs::detail {

/** Keep the original NURBS parameters, using analytic carriers only when exact. */
solid::Curve solid_curve(const NurbsCurveGeometry &source);
solid::Surface solid_surface(const NurbsSurfaceGeometry &source);

/** Certify the finite edge on its original surface, including nonlinear trim maps. */
std::optional<double> trimmed_curve_support_deviation_bound(const NurbsCurveGeometry &curve,
                                                            const NurbsCurveGeometry &pcurve,
                                                            const NurbsSurfaceGeometry &surface,
                                                            const NurbsTopologyEdge &edge,
                                                            double tolerance);

}  // namespace bke::nurbs::detail
}  // namespace blender
