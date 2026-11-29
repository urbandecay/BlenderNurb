/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "nurbs_solid_geometry.hh"

#include "DNA_nurbs_types.h"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "exact_predicates.hh"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace blender::bke::nurbs::detail {
namespace {

using solid::Vec3;
using namespace solid::detail::exact;

Vec3 point(const double (&coordinates)[3])
{
  return {coordinates[0], coordinates[1], coordinates[2]};
}

/** An affine function of a spline parameter has control values at its
 * Greville abscissae. Keep the knot sums exact and leave division by degree
 * out of the identity checks. Rounded affine candidates are only guesses. */
std::optional<std::vector<Expansion>> greville_sums(const std::vector<double> &knots,
                                                     size_t count,
                                                     int degree)
{
  if (degree < 1 || degree > 32 || count > 4096) {
    return {};
  }
  std::vector<Expansion> sums(count);
  for (size_t i = 0; i < count; ++i) {
    for (int step = 1; step <= degree; ++step) {
      if (!add_exact(sums[i], knots[i + step])) {
        return {};
      }
    }
  }
  return sums;
}

double approximate_greville(const Expansion &sum, int degree)
{
  long double value = 0;
  for (const long double term : sum) {
    value += term;
  }
  return double(value / degree);
}

std::optional<solid::Curve> affine_spline_curve(const solid::RationalBSplineCurve &spline)
{
  if (!std::ranges::all_of(spline.weights, [&](double w) { return w == spline.weights[0]; })) {
    return {};
  }
  const int degree = spline.degree;
  const long double scale = degree;
  const auto sums = greville_sums(spline.knots, spline.poles.size(), degree);
  if (!sums) {
    return {};
  }
  const double low = approximate_greville(sums->front(), degree);
  const double high = approximate_greville(sums->back(), degree);
  if (!(low < high)) {
    return {};
  }
  const Vec3 direction = (spline.poles.back() - spline.poles.front()) / (high - low);
  const Vec3 origin = spline.poles.front() - direction * low;
  if (!(length(direction) > 0)) {
    return {};
  }
  for (size_t i = 0; i < spline.poles.size(); ++i) {
    for (int axis = 0; axis < 3; ++axis) {
      auto residual = product_sum({{origin[axis], scale}, {-spline.poles[i][axis], scale}});
      if (!residual || !accumulate_scaled(*residual, (*sums)[i], direction[axis]) ||
          residual->back() != 0)
      {
        return {};
      }
    }
  }
  return solid::Curve{0, solid::CurveKind::Line, origin, direction};
}

std::optional<solid::Surface> affine_spline_surface(const solid::RationalBSplineSurface &spline)
{
  if (spline.poles.size() > 4096 ||
      !std::ranges::all_of(spline.weights, [&](double w) { return w == spline.weights[0]; }))
  {
    return {};
  }
  const int p = spline.u_degree, q = spline.v_degree;
  const long double scale = p * q;
  const auto u_sums = greville_sums(spline.u_knots, spline.u_count, p);
  const auto v_sums = greville_sums(spline.v_knots, spline.v_count, q);
  if (!u_sums || !v_sums) {
    return {};
  }
  const double u_low = approximate_greville(u_sums->front(), p);
  const double u_high = approximate_greville(u_sums->back(), p);
  const double v_low = approximate_greville(v_sums->front(), q);
  const double v_high = approximate_greville(v_sums->back(), q);
  if (!(u_low < u_high && v_low < v_high)) {
    return {};
  }
  const Vec3 u = (spline.poles[spline.u_count - 1] - spline.poles[0]) / (u_high - u_low);
  const Vec3 v = (spline.poles[(spline.v_count - 1) * spline.u_count] - spline.poles[0]) /
                 (v_high - v_low);
  const Vec3 origin = spline.poles[0] - u * u_low - v * v_low;
  if (!(length(cross(u, v)) > 0)) {
    return {};
  }
  for (size_t j = 0; j < spline.v_count; ++j) {
    for (size_t i = 0; i < spline.u_count; ++i) {
      const Vec3 pole = spline.poles[j * spline.u_count + i];
      for (int axis = 0; axis < 3; ++axis) {
        auto residual = product_sum({{origin[axis], scale}, {-pole[axis], scale}});
        Expansion du, dv;
        if (!residual || !accumulate_scaled(du, (*u_sums)[i], u[axis]) ||
            !accumulate_scaled(dv, (*v_sums)[j], v[axis]) ||
            !accumulate_scaled(*residual, du, q) || !accumulate_scaled(*residual, dv, p) ||
            residual->back() != 0)
        {
          return {};
        }
      }
    }
  }
  return solid::Surface{0, solid::SurfaceKind::Plane, origin, u, v};
}

}  // namespace

solid::Curve solid_curve(const NurbsCurveGeometry &source)
{
  solid::RationalBSplineCurve data;
  data.degree = source.order - 1;
  data.knots.assign(source.knots, source.knots + source.knots_num);
  for (int i = 0; i < source.points_num; ++i) {
    data.poles.push_back(point(source.points[i].position));
    data.weights.push_back(source.points[i].weight);
  }
  std::string error;
  auto curve = solid::bspline_curve(data, &error);
  if (!curve) {
    throw std::runtime_error(error);
  }
  if (auto affine = affine_spline_curve(data)) {
    curve = affine;
  }
  curve->id = solid::Id(source.id);
  return std::move(*curve);
}

solid::Surface solid_surface(const NurbsSurfaceGeometry &source)
{
  solid::RationalBSplineSurface data;
  data.u_degree = source.order_u - 1;
  data.v_degree = source.order_v - 1;
  data.u_count = source.points_u;
  data.v_count = source.points_v;
  data.u_knots.assign(source.knots_u, source.knots_u + source.knots_u_num);
  data.v_knots.assign(source.knots_v, source.knots_v + source.knots_v_num);
  for (int i = 0; i < source.points_num; ++i) {
    data.poles.push_back(point(source.points[i].position));
    data.weights.push_back(source.points[i].weight);
  }
  std::string error;
  auto surface = solid::bspline_surface(data, &error);
  if (!surface) {
    throw std::runtime_error(error);
  }
  if (auto affine = affine_spline_surface(data)) {
    surface = affine;
  }
  surface->id = solid::Id(source.id);
  return std::move(*surface);
}

std::optional<double> trimmed_curve_support_deviation_bound(const NurbsCurveGeometry &curve,
                                                            const NurbsCurveGeometry &pcurve,
                                                            const NurbsSurfaceGeometry &surface,
                                                            const NurbsTopologyEdge &edge,
                                                            const double tolerance) try
{
  const solid::Edge trim{0, 0, {}, edge.parameter_range[0], edge.parameter_range[1]};
  const auto proof = solid::check_parameter_curve(solid_curve(curve),
                                                    solid_curve(pcurve),
                                                    solid_surface(surface),
                                                    trim,
                                                    tolerance,
                                                    nullptr,
                                                    nullptr,
                                                    8192);
  if (proof.status != solid::ParameterCurveStatus::Verified) {
    return std::nullopt;
  }
  // The planar fast path does not expose its bound. A reported zero there
  // certifies the requested tolerance, not exact curve-on-surface identity.
  return proof.max_bound > 0 ? proof.max_bound : tolerance;
}
catch (const std::runtime_error &) {
  return std::nullopt;
}

}  // namespace blender::bke::nurbs::detail
