/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_geometry.hh"
#include "SOL_spline.hh"
#include "affine_rim_recovery.hh"
#include "exact_predicates.hh"
#include "spline_sweep.hh"

#include <algorithm>
#include <map>
#include <set>

namespace blender::solid::detail {

inline bool same_curve_coefficients(const Curve &a, const Curve &b, size_t &work)
{
  if (a.kind != b.kind || a.origin != b.origin || a.u != b.u || a.v != b.v || a.w != b.w) {
    return false;
  }
  if (a.spline == b.spline) {
    return true;
  }
  if (!a.spline || !b.spline) {
    return false;
  }
  const auto &x = *a.spline, &y = *b.spline;
  const size_t cost = x.knots.size() + x.poles.size() + x.weights.size();
  if (x.degree != y.degree || x.poles.size() != y.poles.size() || cost > work) {
    return false;
  }
  work -= cost;
  return x.knots == y.knots && x.poles == y.poles && x.weights == y.weights;
}

inline bool same_spline_chart_coefficients(const Surface &a, const Surface &b, size_t &work)
{
  if (a.kind != SurfaceKind::BSpline || b.kind != SurfaceKind::BSpline || !a.spline || !b.spline) {
    return false;
  }
  if (a.spline == b.spline) {
    return true;
  }
  const auto &x = *a.spline, &y = *b.spline;
  const size_t cost = x.poles.size() + x.u_knots.size() + x.v_knots.size() + x.weights.size();
  if (x.u_degree != y.u_degree || x.v_degree != y.v_degree || x.u_count != y.u_count ||
      x.v_count != y.v_count || cost > work)
  {
    return false;
  }
  work -= cost;
  return x.u_knots == y.u_knots && x.v_knots == y.v_knots && x.poles == y.poles &&
         x.weights == y.weights;
}

inline bool supports_shared_mapped_region(SurfaceKind kind)
{
  return kind == SurfaceKind::BSpline || kind == SurfaceKind::Cylinder ||
         kind == SurfaceKind::Sphere;
}

inline std::optional<bool> matching_swept_line_edges(const Model &model,
                                                    const Coedge &a,
                                                    const Coedge &b,
                                                    const std::array<AxisAlignedSplineSweep, 2> &sweeps,
                                                    size_t &work)
{
  if (work < 32) {
    return {};
  }
  work -= 32;
  const Edge &x = *edge(model, a.edge), &y = *edge(model, b.edge);
  const bool reverse = x.vertices[0] == y.vertices[1];
  if (x.vertices[0] != y.vertices[reverse] || x.vertices[1] != y.vertices[!reverse] ||
      x.vertices[0] == x.vertices[1] || !a.parameter_curve || !b.parameter_curve)
  {
    return {};
  }
  const Curve &line_a = *curve(model, x.curve), &line_b = *curve(model, y.curve);
  const auto map_a = exact_affine_rim_map(*a.parameter_curve);
  const auto map_b = exact_affine_rim_map(*b.parameter_curve);
  if (line_a.kind != CurveKind::Line || line_b.kind != CurveKind::Line || !map_a || !map_b) {
    return {};
  }
  const auto at = [](const Curve &line, double t, Vec3 position, int axis) {
    return exact::product_sum_sign({{line.origin[axis]}, {t, line.u[axis]}, {-position[axis]}}) == 0;
  };
  for (int i = 0; i < 2; ++i) {
    const double tx = i ? x.end : x.start;
    const double ty = (bool(i) != reverse) ? y.end : y.start;
    const Vec3 position = vertex(model, x.vertices[i])->position;
    const Vec3 uv_a = evaluate(*map_a, tx), uv_b = evaluate(*map_b, ty);
    for (int axis = 0; axis < 3; ++axis) {
      if (!at(line_a, tx, position, axis) || !at(line_b, ty, position, axis) ||
          !at(*map_a, tx, uv_a, axis) || !at(*map_b, ty, uv_b, axis))
      {
        return {};
      }
    }
    const Curve a_start{0, CurveKind::Line, uv_a}, b_start{0, CurveKind::Line, uv_b};
    if (!same_swept_parameter_map(a_start, b_start, sweeps)) {
      return {};
    }
  }
  return reverse;
}

/** Prove exact identity of two finite regions on the same chart using their
 * validated original maps, including exact changes of linear sweep station.
 * The value indicates equal material sense. */
inline std::optional<bool> shared_mapped_region(const Face &a,
                                               const Surface &sa,
                                               const Face &b,
                                               const Surface &sb,
                                               size_t &work,
                                               const Model *model = nullptr)
{
  if (a.holes.size() != b.holes.size() || sa.kind != sb.kind ||
      !supports_shared_mapped_region(sa.kind))
  {
    return {};
  }
  const bool same_chart = sa.kind == SurfaceKind::BSpline ?
      same_spline_chart_coefficients(sa, sb, work) :
      sa.origin == sb.origin && sa.u == sb.u && sa.v == sb.v && sa.w == sb.w;
  std::optional<std::array<AxisAlignedSplineSweep, 2>> sweeps;
  if (!same_chart) {
    if (!model || sa.kind != SurfaceKind::BSpline || !sa.spline || !sb.spline ||
        sa.spline->u_count > 128 || sb.spline->u_count > 128)
    {
      return {};
    }
    const size_t profile_work = 8 * (sa.spline->u_count + sb.spline->u_count);
    if (profile_work > work) {
      return {};
    }
    work -= profile_work;
    const auto x = uniform_axis_aligned_spline_sweep(sa);
    const auto y = uniform_axis_aligned_spline_sweep(sb);
    if (!x || !y ||
        (x->interval[0] < x->interval[1]) != (y->interval[0] < y->interval[1]) ||
        !have_same_spline_sweep_profile(sa, *x, sb, *y))
    {
      return {};
    }
    sweeps = std::array{*x, *y};
  }
  std::set<Id> seen_edges;
  const auto edge_sense = [&](const Coedge &first, const Coedge &second) -> std::optional<bool> {
    if (first.edge == second.edge) {
      if (!first.parameter_curve || !second.parameter_curve) {
        return {};
      }
      const bool equal = sweeps ? same_swept_parameter_map(
                                      *first.parameter_curve, *second.parameter_curve, *sweeps) :
                                  same_curve_coefficients(
                                      *first.parameter_curve, *second.parameter_curve, work);
      return equal ? std::optional(false) : std::nullopt;
    }
    return model && sweeps ? matching_swept_line_edges(*model, first, second, *sweeps, work) :
                            std::nullopt;
  };
  const auto same_loop = [&](const std::vector<Coedge> &first,
                             const std::vector<Coedge> &second) -> std::optional<bool> {
    if (first.empty() || first.size() != second.size() || second.size() > work / 2) {
      return {};
    }
    work -= 2 * second.size();
    std::optional<bool> first_edge_sense;
    const auto begin = std::find_if(second.begin(), second.end(), [&](const Coedge &use) {
      first_edge_sense = edge_sense(first.front(), use);
      return first_edge_sense.has_value();
    });
    if (begin == second.end()) {
      return {};
    }
    const size_t start = size_t(begin - second.begin()), count = second.size();
    const bool reverse = (begin->reversed != *first_edge_sense) != first.front().reversed;
    for (size_t i = 0; i < count; ++i) {
      const Coedge &l = first[i], &r = second[(start + (reverse ? count - i : i)) % count];
      const auto sense = i == 0 ? first_edge_sense : edge_sense(l, r);
      if (!sense || l.reversed != ((r.reversed != *sense) != reverse)) {
        return {};
      }
    }
    return reverse;
  };
  const auto loop_key = [&](const std::vector<Coedge> &loop) -> Id {
    Id key = 0;
    for (const Coedge &use : loop) {
      if (!work || !seen_edges.insert(use.edge).second) {
        return 0;
      }
      --work;
      key = key ? std::min(key, use.edge) : use.edge;
    }
    return key;
  };
  const auto reverse = same_loop(a.outer, b.outer);
  if (!reverse || !loop_key(b.outer)) {
    return {};
  }
  std::map<Id, const std::vector<Coedge> *> holes;
  for (const auto &hole : b.holes) {
    const Id key = loop_key(hole);
    if (!key) {
      return {};
    }
    holes.emplace(key, &hole);
  }
  seen_edges.clear();
  if (!loop_key(a.outer)) {
    return {};
  }
  for (const auto &hole : a.holes) {
    const auto match = holes.find(loop_key(hole));
    if (match == holes.end() || same_loop(hole, *match->second) != reverse) {
      return {};
    }
  }
  return (a.orientation == b.orientation) != *reverse;
}

}  // namespace blender::solid::detail
