/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "exact_predicates.hh"
#include <algorithm>
#include <functional>
#include <limits>
#include <utility>

namespace blender::solid {
struct BoundaryPlaneOptions;
struct IntersectionEvent;
}

namespace blender::solid::detail {
/** Check ordering on a transverse section of two planes when the usual
 * numerical separation test cannot distinguish the ends. The original
 * endpoints must be exact or certified by disjoint native conic root bounds. */
bool midpoint_between_exact_boundary_roots(const Model &source,
                                           const Surface &first,
                                           const Surface &second,
                                           const Curve &section,
                                           const IntersectionEvent &left,
                                           const IntersectionEvent &right,
                                           double middle,
                                           const BoundaryPlaneOptions &options,
                                           const std::function<void()> &visit);

/** Keep exact coordinates when possible, changing at most one coordinate
 * by the supplied distance. The returned point lies on the original plane. */
inline std::optional<Vec3> exact_plane_point(Vec3 point,
                                             const Surface &plane,
                                             double displacement,
                                             const auto &visit)
{
  using namespace exact;
  Curve probe;
  probe.origin = point;
  visit();
  if (line_plane_sign(plane, probe, 0) == 0) return point;
  for (int axis = 0; axis < 3; ++axis) {
    visit();
    const int j = (axis + 1) % 3, k = (axis + 2) % 3;
    const auto normal = product_sum({{plane.u[j], plane.v[k]}, {-plane.u[k], plane.v[j]}});
    if (!normal || normal->back() == 0) continue;
    probe.origin = point;
    probe.origin[axis] = 0;
    const auto offset = line_plane_value(plane, probe, 0);
    Expansion numerator;
    if (!offset || !accumulate_scaled(numerator, *offset, -1)) continue;
    const auto value = rounded_ratio(numerator, *normal);
    if (!value || std::abs((long double)*value - point[axis]) > (long double)displacement)
      continue;
    probe.origin[axis] = *value;
    if (line_plane_sign(plane, probe, 0) == 0) return probe.origin;
  }
  return {};
}

struct LinePlaneRoot {
  double parameter, lower, upper;
};
/** Round the Cartesian coordinates of the unique original Line/Plane root.
 * The returned doubles propose a common root. They do not prove incidence. */
std::optional<Vec3> original_line_plane_position(const Curve &line, const Surface &plane);

/** If the exact Cartesian root is representable, return that point and its
 * canonical rounded native parameter on the original line. */
std::optional<std::pair<double, Vec3>> represented_line_plane_crossing(
    const Curve &line, const Edge &edge, const Surface &plane, double estimate, double tolerance);

/** Isolate the unique root of an original Line/Plane equation between adjacent
 * doubles (or at one exactly represented parameter). The estimate proposes a
 * bracket; original-coefficient expansion signs certify it. This supplies no
 * identity between different curves/planes or finite trim/branch ownership. */
template<typename Visit>
std::optional<LinePlaneRoot> isolate_line_plane_root(const exact::Expansion &constant,
                                                   const exact::Expansion &slope,
                                                   Visit &&visit)
{
  if (slope.empty() || slope.back() == 0) {
    return {};
  }
  const auto estimate = [](const exact::Expansion &value) {
    long double sum = 0;
    for (const long double term : value) sum += term;
    return sum;
  };
  const auto sign_at = [&](double t) -> std::optional<int> {
    visit();
    auto value = constant;
    if (!exact::accumulate_scaled(value, slope, t)) {
      return {};
    }
    return (value.back() > 0) - (value.back() < 0);
  };
  double previous = double(-estimate(constant) / estimate(slope));
  if (!std::isfinite(previous)) return {};
  const auto initial = sign_at(previous);
  if (!initial) return {};
  if (!*initial) return LinePlaneRoot{previous, previous, previous};
  const bool increasing = slope.back() > 0;
  const double toward = (*initial < 0) == increasing ?
      std::numeric_limits<double>::infinity() : -std::numeric_limits<double>::infinity();
  // Never widen a floating estimate into an unbounded or tolerance-based search.
  for (int step = 0; step < 8; ++step) {
    const double next = std::nextafter(previous, toward);
    if (!std::isfinite(next)) return {};
    const auto sign = sign_at(next);
    if (!sign) return {};
    if (!*sign) return LinePlaneRoot{next, next, next};
    if (*sign != *initial) {
      return LinePlaneRoot{previous, std::min(previous, next), std::max(previous, next)};
    }
    previous = next;
  }
  return {};
}

template<typename Visit>
std::optional<LinePlaneRoot> isolate_line_plane_root(
    const Surface &plane, const Curve &line, Visit &&visit)
{
  if (plane.kind != SurfaceKind::Plane || line.kind != CurveKind::Line) return {};
  visit();
  const auto constant = exact::line_plane_value(plane, line, 0);
  Surface directions = plane;
  directions.origin = {};
  visit();
  const auto slope = exact::line_plane_value(directions, {0, CurveKind::Line, line.u}, 0);
  if (!constant || !slope) return {};
  return isolate_line_plane_root(*constant, *slope, visit);
}
/** Match an already stored approximation to this isolated root. Root containment
 * and world-space bracket width are required; proximity alone cannot match it. */
template<typename Visit>
bool isolated_line_plane_parameter(const Surface &plane,const Curve &line,
    double parameter,double tolerance,Visit &&visit)
{
  if (!std::isfinite(parameter) || !(tolerance > 0) || !std::isfinite(tolerance)) return false;
  const auto root = isolate_line_plane_root(plane,line,visit);
  if (!root || parameter < root->lower || parameter > root->upper) return false;
  const long double width = (long double)root->upper-root->lower;
  const long double extent = width*std::hypot(line.u.x,line.u.y,line.u.z);
  return std::isfinite(extent) && extent <= tolerance;
}

/** Prove that a represented point lies on the original line at an interior,
 * nonrepresentable parameter. Return its canonical double only when the
 * complete adjacent-double bracket fits inside the trim and error budget. */
inline std::optional<double> rounded_line_point_parameter(
    const Curve &line, const Edge &edge, Vec3 point, double tolerance)
{
  if (line.kind != CurveKind::Line || !(tolerance > 0) || !std::isfinite(tolerance))
    return {};
  int axis = 0;
  for (int i = 1; i < 3; ++i)
    if (std::abs(line.u[i]) > std::abs(line.u[axis])) axis = i;
  const double direction = line.u[axis];
  if (direction == 0) return {};
  for (int i = 0; i < 3; ++i) {
    if (i == axis) continue;
    const auto sign = exact::product_sum_sign({{point[i],direction},
        {-line.origin[i],direction},{-point[axis],line.u[i]},
        {line.origin[axis],line.u[i]}});
    if (!sign || *sign) return {};
  }
  const auto numerator = exact::product_sum({{point[axis]},{-line.origin[axis]}});
  if (!numerator) return {};
  const exact::Expansion denominator{direction};
  const auto t = exact::rounded_ratio(*numerator,denominator);
  if (!t) return {};
  auto offset = *numerator;
  if (!exact::accumulate_scaled(offset,denominator,-*t) || offset.back() == 0)
    return {};
  const double infinity = std::numeric_limits<double>::infinity();
  const double other = std::nextafter(*t, (offset.back() > 0) == (direction > 0) ?
                                            infinity : -infinity);
  if (!(std::min(*t,other) > std::min(edge.start,edge.end) &&
        std::max(*t,other) < std::max(edge.start,edge.end)))
    return {};
  // The maximum component times three bounds the Euclidean displacement.
  const long double width = std::abs((long double)other-*t);
  const long double extent = std::nextafter(
      width*std::abs(direction),std::numeric_limits<long double>::infinity());
  if (!(extent <= (long double)tolerance/4))
    return {};
  return t;
}

/** Verify a stored Cartesian endpoint after a split rounded its native
 * parameter. The complete root bracket can straddle that endpoint. */
inline bool matches_rounded_line_endpoint(
    const Curve &line, Vec3 position, double parameter, double tolerance)
{
  const double infinity = std::numeric_limits<double>::infinity();
  Edge bracket;
  bracket.start = std::nextafter(std::nextafter(parameter, -infinity), -infinity);
  bracket.end = std::nextafter(std::nextafter(parameter, infinity), infinity);
  return rounded_line_point_parameter(line, bracket, position, tolerance) == parameter;
}

struct LinePointParameter {
  double parameter;
  bool rounded;
};

/** Find the native parameter of an exact represented point on a finite line.
 * Prove all three coordinates together or certify the adjacent-double root. */
inline std::optional<LinePointParameter> exact_line_point_parameter(
    const Curve &line, const Edge &edge, Vec3 point, double tolerance)
{
  if (line.kind != CurveKind::Line) {
    return {};
  }
  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(line.u[i]) > std::abs(line.u[axis])) {
      axis = i;
    }
  }
  const auto numerator = exact::product_sum({{point[axis]}, {-line.origin[axis]}});
  const auto t = numerator ? exact::rounded_ratio(*numerator, exact::Expansion{line.u[axis]}) :
                             std::nullopt;
  if (!t || *t < std::min(edge.start, edge.end) || std::max(edge.start, edge.end) < *t) {
    return {};
  }
  for (int i = 0; i < 3; ++i) {
    if (exact::product_sum_sign({{line.origin[i]}, {line.u[i], *t}, {-point[i]}}) != 0) {
      const auto canonical = rounded_line_point_parameter(line, edge, point, tolerance);
      return canonical ? std::optional(LinePointParameter{*canonical, true}) : std::nullopt;
    }
  }
  return LinePointParameter{*t, false};
}
}  // namespace blender::solid::detail
