/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_parametric.hh"

#include <cmath>
#include <limits>

namespace blender::solid::detail {

/** Coordinates relative to the apex. The base has z = 1 and the cone is
 * x² + y² = z². This also covers sheared and elliptic cones. */
struct ConeFrame {
  Vec3 x, y, z;

  Vec3 local(Vec3 direction) const
  {
    return {dot(x, direction), dot(y, direction), dot(z, direction)};
  }

  static std::optional<ConeFrame> from(const Curve &base, Vec3 apex)
  {
    const Vec3 d = base.origin - apex;
    const double lu = length(base.u), lv = length(base.v), ld = length(d);
    if (!(lu > 0 && lv > 0 && ld > 0) || !std::isfinite(lu + lv + ld)) {
      return {};
    }
    const Vec3 u = base.u / lu, v = base.v / lv, w = d / ld;
    const Vec3 x = cross(v, w), y = cross(w, u), z = cross(u, v);
    const double determinant = dot(u, x);
    if (std::abs(determinant) <= 512 * std::numeric_limits<double>::epsilon()) {
      return {};
    }
    return ConeFrame{x / determinant / lu, y / determinant / lv, z / determinant / ld};
  }
};

/** The finite ellipse obtained by projecting the profile from the apex to a plane. */
struct ConeSectionEllipse {
  Curve curve;
  double cosine = 1, sine = 0, eccentricity = 0, gamma = 1;

  double section_angle(double profile_angle) const;
};

std::optional<ConeSectionEllipse> cone_section_ellipse(const Curve &base,
                                                       Vec3 apex,
                                                       const Surface &plane,
                                                       Vec3 normal);

/** Project up to a quarter turn of the original profile through the apex.
 * Returns a finite rational quadratic on the positive nappe. */
std::optional<Curve> project_rational_cone_arc(
    const Curve &base, Vec3 apex, const Surface &plane, Vec3 normal, double start, double end);

/** Enclose a point's coordinates in the original cone chart. */
std::optional<SurfaceDomain> enclose_cone_chart(const Surface &cone,
                                               const Curve &profile,
                                               const SurfaceBounds &bounds,
                                               const SurfaceDomain &chart);

/** Solve the plane equation along a fixed angular generator. An empty result
 * with `outside` set certifies that the entire axial range misses the plane. */
std::optional<SurfaceDomain> bound_cone_plane_witness(const Surface &plane,
                                                     const Curve &profile,
                                                     Vec3 apex,
                                                     double angle,
                                                     const SurfaceDomain &chart,
                                                     bool &outside);

struct ConeBandBorder {
  const Coedge *right;
  const Coedge &top;
  const Coedge *left;
};

/** A generator disappears when a section reaches the base at that end.
 * Keep just the two rims there. A cone ending at its apex has no top rim. */
inline std::optional<ConeBandBorder> cone_band_border(const Face &face, const auto &is_rim)
{
  if (face.outer.size() < 2 || face.outer.size() > 4) {
    return {};
  }
  const size_t top = is_rim(face.outer[1].edge) ? 1 : 2;
  if (top >= face.outer.size() || top + 2 < face.outer.size() || !is_rim(face.outer[top].edge))
  {
    return {};
  }
  return ConeBandBorder{top == 2 ? &face.outer[1] : nullptr, face.outer[top],
                        top + 1 < face.outer.size() ? &face.outer.back() : nullptr};
}

inline bool cone_rim_kind(CurveKind kind)
{
  return kind == CurveKind::Conic || kind == CurveKind::RationalQuadratic;
}

/** A cone rim lies in a plane that does not contain the apex. */
inline std::pair<Vec3, Vec3> cone_rim_plane(const Curve &rim)
{
  if (rim.kind == CurveKind::RationalQuadratic) {
    return {rim.origin, cross(rim.u - rim.origin, rim.v - rim.origin)};
  }
  return {rim.origin, cross(rim.u, rim.v)};
}

}  // namespace blender::solid::detail
