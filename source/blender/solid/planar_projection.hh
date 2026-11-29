/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_parametric.hh"
#include "SOL_spline.hh"
#include "SOL_uv_arrangement.hh"
#include "exact_predicates.hh"
#include "id_index.hh"

#include <cmath>
#include <set>

namespace blender::solid::detail {
/** A coordinate projection of a plane with the same orientation as its UV chart. */
struct PlanarProjection {
  int x, y;

  Vec3 project(Vec3 point) const
  {
    return {point[x], point[y], 0};
  }

  SurfaceUV native_uv(const Surface &plane, SurfaceUV point) const
  {
    const long double dx = (long double)point[0] - plane.origin[x];
    const long double dy = (long double)point[1] - plane.origin[y];
    const long double determinant = std::fma(
        (long double)plane.u[x], plane.v[y], -(long double)plane.u[y] * plane.v[x]);
    return {double(std::fma(dx, plane.v[y], -dy * plane.v[x]) / determinant),
            double(std::fma((long double)plane.u[x], dy, -plane.u[y] * dx) / determinant)};
  }
};

inline std::optional<PlanarProjection> planar_projection(const Surface &plane)
{
  long double largest = 0;
  std::optional<PlanarProjection> projection;
  for (int axis = 0; axis < 3; ++axis) {
    const int x = (axis + 1) % 3, y = (axis + 2) % 3;
    const auto sign = detail::exact::product_sum({{plane.u[x], plane.v[y]},
                                                 {-plane.u[y], plane.v[x]}});
    if (!sign) return {};
    if (std::abs(sign->back()) > largest) {
      largest = std::abs(sign->back());
      projection = sign->back() > 0 ? PlanarProjection{x, y} : PlanarProjection{y, x};
    }
  }
  return projection;
}

inline bool project_planar_arc(const Curve &source,
                        const Surface &plane,
                        const PlanarProjection &projection,
                        Curve &parameter,
                        size_t &used,
                        size_t budget)
{
  auto incident = [&](Vec3 p, const Surface &support) {
    if (used == budget) return false;
    ++used;
    Curve point;
    point.origin = p;
    return detail::exact::line_plane_sign(support, point, 0) == 0;
  };
  parameter = source;
  if (source.kind == CurveKind::RationalQuadratic) {
    if (!incident(source.origin, plane) || !incident(source.u, plane) ||
        !incident(source.v, plane))
    {
      return false;
    }
    parameter.origin = projection.project(source.origin);
    parameter.u = projection.project(source.u);
    parameter.v = projection.project(source.v);
    return true;
  }
  if (source.kind == CurveKind::Line || source.kind == CurveKind::Conic ||
      source.kind == CurveKind::Cubic)
  {
    Surface direction_plane = plane;
    direction_plane.origin = {};
    if (!incident(source.origin, plane) || !incident(source.u, direction_plane) ||
        (source.kind != CurveKind::Line && !incident(source.v, direction_plane)) ||
        (source.kind == CurveKind::Cubic && !incident(source.w, direction_plane)))
    {
      return false;
    }
    parameter.origin = projection.project(source.origin);
    parameter.u = projection.project(source.u);
    if (source.kind != CurveKind::Line) {
      parameter.v = projection.project(source.v);
    }
    if (source.kind == CurveKind::Cubic) {
      parameter.w = projection.project(source.w);
    }
    return true;
  }
  if (source.kind != CurveKind::BSpline || !source.spline ||
      source.spline->poles.size() > budget - used)
  {
    return false;
  }
  auto data = std::make_shared<RationalBSplineCurve>(*source.spline);
  for (Vec3 &point : data->poles) {
    if (!incident(point, plane)) return false;
    point = projection.project(point);
  }
  parameter.spline = std::move(data);
  return true;
}

std::set<Id> touching_trim_vertices(const Face &face, const IdIndex<Edge> &edges);

/** Walk the material sides of planar borders with exact shared hole vertices.
 * The outer walk is first, followed by ordinary or joined hole walks. */
std::vector<std::vector<UVArcUse>> planar_material_border_walks(
    const Face &face,
    const Surface &support,
    const IdIndex<Edge> &edges,
    const IdIndex<Curve> &curves,
    const IdIndex<Vertex> &points_by_id,
    const std::set<Id> &contacts);

/** Recover the same material walk in a validated native UV chart. The
 * contact uses must share exact endpoints in the stored parameter curves.
 * A validated native Cylinder can also prove a rounded chart join against
 * its original shared point and spatial edges. */
std::optional<std::vector<std::vector<UVArcUse>>> mapped_material_border_walks(
    const Face &face,
    const IdIndex<Edge> &edges,
    const std::set<Id> &contacts,
    const Model *validated_source = nullptr);

}  // namespace blender::solid::detail
