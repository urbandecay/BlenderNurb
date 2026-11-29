/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "exact_predicates.hh"
#include "spline_identity.hh"
#include <array>
#include <numbers>

namespace blender::solid::detail {
struct QuadraticBezierValueSlope {
  exact::Expansion value, half_slope;
};

/** Homogeneous ordinate and half its parameter derivative, with the common
 * squared knot span removed from the denominator. */
inline std::optional<QuadraticBezierValueSlope> quadratic_bezier_value_slope(
    const std::array<double, 3> &p, const std::array<double, 3> &w, double low, double high)
{
  auto value = exact::product_sum({{high, high, w[0], p[0]},
                                  {2, high, low, w[1], p[1]},
                                  {low, low, w[2], p[2]}});
  auto slope = exact::product_sum({{high, w[1], p[1]}, {-high, w[0], p[0]},
                                  {low, w[2], p[2]}, {-low, w[1], p[1]}});
  if (!value || !slope) return {};
  return QuadraticBezierValueSlope{std::move(*value), std::move(*slope)};
}

/** Symbolic point origin + offset*parameter, and outgoing first/second
 * derivatives. Quarter turns follow the native Conic period convention; no
 * nearby parameter is promoted to a quarter turn. */
struct NativeEndpointJet {
  Vec3 origin,offset,direction,acceleration;
  double parameter = 1;
};
inline std::optional<NativeEndpointJet> native_endpoint_jet(const Curve &c,double t,double sense)
{
  if (c.kind == CurveKind::Line)
    return NativeEndpointJet{c.origin,c.u,c.u*sense,{},t};
  if (c.kind == CurveKind::BSpline && c.spline) {
    const auto &s = *c.spline;
    if (s.degree != 2 || s.poles.size() != 3 || s.knots.size() != 6 || s.weights.size() != 3 ||
        s.knots.front() != s.knots[2] || s.knots.back() != s.knots[3] ||
        t < s.knots[2] || t > s.knots[3])
    {
      return {};
    }
    const auto point = evaluate(c, t);
    try {
      if (!exact_rational_point(c, t, point, [] {})) return {};
    }
    catch (const std::runtime_error &) {
      return {};
    }
    const auto width = exact::product_sum({{s.knots[3]}, {-s.knots[2]}});
    if (!width || width->back() <= 0) return {};
    auto represented = [](exact::Expansion numerator, const exact::Expansion &denominator) {
      const auto value = exact::rounded_ratio(numerator, denominator);
      return value && exact::accumulate_scaled(numerator, denominator, -*value) &&
                     numerator.back() == 0 ?
                 value :
                 std::nullopt;
    };
    Vec3 direction, acceleration;
    if (s.weights[0] != s.weights[1] || s.weights[1] != s.weights[2]) {
      const double low = t - s.knots[2], high = s.knots[3] - t;
      if (exact::product_sum_sign({{t}, {-s.knots[2]}, {-low}}) != 0 ||
          exact::product_sum_sign({{s.knots[3]}, {-t}, {-high}}) != 0)
      {
        return {};
      }
      const std::array weights{s.weights[0], s.weights[1], s.weights[2]};
      const auto weight = quadratic_bezier_value_slope({1,1,1}, weights, low, high);
      const auto second_weight = exact::product_sum({{2,weights[0]},{-4,weights[1]},
                                                     {2,weights[2]}});
      if (!weight || !second_weight || weight->value.back() <= 0) return {};
      for (int axis = 0; axis < 3; ++axis) {
        const std::array poles{s.poles[0][axis], s.poles[1][axis], s.poles[2][axis]};
        const auto value = quadratic_bezier_value_slope(poles, weights, low, high);
        auto second = exact::product_sum({{2,weights[0],poles[0]},{-4,weights[1],poles[1]},
                                          {2,weights[2],poles[2]}});
        exact::Expansion first;
        if (!value || !second || !exact::accumulate_scaled(first, value->half_slope, 2) ||
            !exact::accumulate_scaled(first, weight->half_slope, -2.L * point[axis]))
        {
          return {};
        }
        const auto derivative = represented(std::move(first), weight->value);
        // Differentiate the homogeneous quotient twice using the same
        // native parameter for both derivatives.
        if (!derivative || !exact::accumulate_scaled(*second, *second_weight, -point[axis]) ||
            !exact::accumulate_scaled(*second, weight->half_slope, -4.L * *derivative))
        {
          return {};
        }
        const auto bend = represented(std::move(*second), weight->value);
        if (!bend) return {};
        direction[axis] = *derivative * sense;
        acceleration[axis] = *bend;
      }
      if (direction == Vec3{}) return {};
      return NativeEndpointJet{point, {}, direction, acceleration};
    }
    // Derivatives use the normalized Bezier parameter. Outgoing reversal
    // changes the first derivative's sign and leaves the second unchanged.
    for (int axis = 0; axis < 3; ++axis) {
      const double a = s.poles[0][axis], b = s.poles[1][axis], d = s.poles[2][axis];
      // Form 2*((end-t)*(b-a) + (t-start)*(d-b)) before dividing by the span width.
      const auto first = exact::product_sum({{2, s.knots[3], b}, {-2, s.knots[3], a},
          {-2, t, b}, {2, t, a}, {2, t, d}, {-2, t, b},
          {-2, s.knots[2], d}, {2, s.knots[2], b}});
      const auto second = exact::product_sum({{2, a}, {-4, b}, {2, d}});
      const auto tangent = first ? represented(*first, *width) : std::nullopt;
      const auto bend = second ? represented(*second, {1}) : std::nullopt;
      if (!tangent || !bend) return {};
      direction[axis] = *tangent * sense;
      acceleration[axis] = *bend;
    }
    if (direction == Vec3{}) return {};
    return NativeEndpointJet{point, {}, direction, acceleration};
  }
  if (c.kind != CurveKind::Conic) return {};
  constexpr double quarter = std::numbers::pi/2;
  for (int phase = -4; phase <= 4; ++phase) {
    if (t != phase*quarter) continue;
    const int q = (phase%4+4)%4;
    const Vec3 radial = q == 0 ? c.u : q == 1 ? c.v : q == 2 ? c.u*-1 : c.v*-1;
    const Vec3 derivative = q == 0 ? c.v : q == 1 ? c.u*-1 : q == 2 ? c.v*-1 : c.u;
    return NativeEndpointJet{c.origin,radial,derivative*sense,radial*-1,1};
  }
  return {};
}
inline bool same_jet_point(const NativeEndpointJet &a,const NativeEndpointJet &b)
{
  for (int i = 0; i < 3; ++i) {
    const auto sign = exact::product_sum_sign({{a.origin[i]},{a.offset[i],a.parameter},
        {-b.origin[i]},{-b.offset[i],b.parameter}});
    if (!sign || *sign) return false;
  }
  return true;
}

/** A cylinder's constant-height chart lift can share the stored conic's
 * harmonics while having a slightly different exact center. */
inline std::optional<std::array<exact::Expansion, 3>> cylinder_rim_translation(
    const Curve &rim, const Curve &map, const Surface &cylinder)
{
  if (cylinder.kind != SurfaceKind::Cylinder || rim.kind != CurveKind::Conic ||
      map.kind != CurveKind::Line || std::abs(map.u.x) != 1 || map.u.y != 0)
  {
    return {};
  }
  const Curve radial{0, CurveKind::Conic, cylinder.origin, cylinder.u, cylinder.v};
  const auto phase = native_endpoint_jet(radial, map.origin.x, map.u.x);
  if (!phase || phase->offset != rim.u || phase->direction != rim.v) {
    return {};
  }
  std::array<exact::Expansion, 3> translation;
  for (int axis = 0; axis < 3; ++axis) {
    auto offset = exact::product_sum(
        {{cylinder.origin[axis]}, {cylinder.w[axis], map.origin.y}, {-rim.origin[axis]}});
    if (!offset) {
      return {};
    }
    translation[axis] = std::move(*offset);
  }
  return translation;
}

/** Account for every original conic/plane root if all phases are native
 * quarter turns. Exact tangent roots are allowed. Missing proof leaves the
 * entire trim unresolved. */
std::optional<std::vector<double>> exact_conic_plane_contacts(const Curve &curve,
                                                              const Edge &edge,
                                                              const Surface &plane,
                                                              size_t &work);

struct BoundedConicRoot {
  double parameter, lower, upper;
};

/** Classify an already isolated transverse conic/cylinder root relative to a
 * constant axial coordinate using the original coefficients. Zero proves the
 * root lies on that plane. A missing result leaves the side unresolved. */
std::optional<int> conic_cylinder_root_height_sign(const Curve &conic,
                                                  const Surface &cylinder,
                                                  double height,
                                                  std::array<double, 2> bracket,
                                                  size_t &work,
                                                  const std::array<exact::Expansion, 3>
                                                      *origin_offset = nullptr);
/** Classify a transverse conic/plane root against an implicit quadric. The
 * optional exact translation covers a conic lifted from its authored map. */
std::optional<int> conic_plane_root_quadric_sign(
    const Curve &conic,
    const Surface &plane,
    const Surface &quadric,
    std::array<double, 2> bracket,
    size_t &work,
    const std::array<exact::Expansion, 3> *origin_offset = nullptr);
/** Isolate all transverse roots of the original conic/plane equation. Exact
 * cardinal contacts are handled separately by exact_conic_plane_contacts. */
std::optional<std::vector<BoundedConicRoot>> bounded_conic_plane_roots(
    const Curve &conic, const Edge &edge, const Surface &plane, double tolerance, size_t &work);

/** A conic in a proven tangent plane can meet a cylinder only on the tangent
 * generator. Transverse intersections with that line are double cylinder roots. */
std::optional<std::vector<BoundedConicRoot>> bounded_conic_cylinder_tangencies(
    const Curve &conic, const Edge &edge, const Surface &cylinder, double tolerance, size_t &work);

/** Order outgoing planar arcs with EXACTLY the same point and tangent by their
 * signed second-order separation. Zero means higher derivatives are needed.
 * Multiplying by positive squared tangent components avoids normalization and
 * square roots. This is local order, not an intersection-completeness proof. */
inline std::optional<int> planar_jet_order(const NativeEndpointJet &a,const NativeEndpointJet &b)
{
  if (!same_jet_point(a,b)) return {};
  const Vec3 d = a.direction,e = b.direction;
  if (d.z || e.z || a.acceleration.z || b.acceleration.z) return {};
  const auto parallel = exact::product_sum_sign({{d.x,e.y},{-d.y,e.x}});
  const auto forward = exact::product_sum_sign({{d.x,e.x},{d.y,e.y}});
  if (!parallel || *parallel || !forward || *forward <= 0) return {};
  const int k = std::abs(d.x) >= std::abs(d.y) ? 0 : 1;
  return exact::product_sum_sign({
      {d.x,a.acceleration.y,e[k],e[k]}, {-d.y,a.acceleration.x,e[k],e[k]},
      {-d.x,b.acceleration.y,d[k],d[k]}, {d.y,b.acceleration.x,d[k],d[k]}});
}
}  // namespace blender::solid::detail
