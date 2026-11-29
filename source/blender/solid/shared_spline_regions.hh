/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_geometry.hh"
#include "SOL_spline.hh"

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

/** Prove exact identity of two finite regions on the same chart using their
 * validated original maps. The value indicates equal material sense. */
inline std::optional<bool> shared_mapped_region(const Face &a,
                                               const Surface &sa,
                                               const Face &b,
                                               const Surface &sb,
                                               size_t &work)
{
  if (a.holes.size() != b.holes.size() || sa.kind != sb.kind ||
      !supports_shared_mapped_region(sa.kind))
  {
    return {};
  }
  const bool same_chart = sa.kind == SurfaceKind::BSpline ?
      same_spline_chart_coefficients(sa, sb, work) :
      sa.origin == sb.origin && sa.u == sb.u && sa.v == sb.v && sa.w == sb.w;
  if (!same_chart) {
    return {};
  }
  std::set<Id> seen_edges;
  const auto same_loop = [&](const std::vector<Coedge> &first,
                             const std::vector<Coedge> &second) -> std::optional<bool> {
    if (first.empty() || first.size() != second.size() || second.size() > work / 2) {
      return {};
    }
    work -= 2 * second.size();
    const auto begin = std::find_if(second.begin(), second.end(), [&](const Coedge &use) {
      return use.edge == first.front().edge;
    });
    if (begin == second.end()) {
      return {};
    }
    const size_t start = size_t(begin - second.begin()), count = second.size();
    const bool reverse = begin->reversed != first.front().reversed;
    for (size_t i = 0; i < count; ++i) {
      const Coedge &l = first[i], &r = second[(start + (reverse ? count - i : i)) % count];
      if (l.edge != r.edge || l.reversed != (r.reversed != reverse) || !l.parameter_curve ||
          !r.parameter_curve || !same_curve_coefficients(*l.parameter_curve, *r.parameter_curve, work))
      {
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
