/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_parametric.hh"
#include "SOL_spline.hh"
#include "SOL_uv_arrangement.hh"
#include "exact_predicates.hh"

#include <limits>
#include <map>
#include <stdexcept>

namespace blender::solid::detail {

/** Copy the original controls of an enclosing knot span when they already form a Bezier patch.
 * The input is validated and the returned patch keeps the original knot coordinates. */
std::optional<RationalBSplineSurface> enclosing_bezier_patch(const RationalBSplineSurface &spline,
                                                           SurfaceDomain domain);

/** Prove that an enclosing spline patch is one-to-one and regular off its collapsed edge. */
bool prove_collapsed_spline_projection(const RationalBSplineSurface &spline,
                                      SurfaceDomain domain,
                                      size_t &work);

/** Give the corners at a collapsed boundary separate UV identities while
 * keeping their single native vertex. Closing a loop can add chart-only arcs. */
class SplineChartBoundary {
  const Model &source_;
  const RationalBSplineSurface &spline_;
  std::map<Id, UVVertex> &vertices_;
  Id next_vertex_;
  std::map<std::pair<Id, SurfaceUV>, Id> aliases_;
  std::map<Id, Id> originals_;

  Id native(Id chart) const
  {
    const auto found = originals_.find(chart);
    return found == originals_.end() ? chart : found->second;
  }

  bool collapsed(Id id, SurfaceUV a, SurfaceUV b) const
  {
    const Vertex &world = *vertex(source_, id);
    return collapsed_spline_chart_join(
        spline_, {a[0], a[1], 0}, {b[0], b[1], 0}, world.position);
  }

 public:
  SplineChartBoundary(const Model &source,
                      const RationalBSplineSurface &spline,
                      std::map<Id, UVVertex> &vertices)
      : source_(source), spline_(spline), vertices_(vertices), next_vertex_(source.next_id)
  {
  }

  bool has_pole() const
  {
    return !aliases_.empty();
  }

  Id add(Id id, SurfaceUV uv)
  {
    const auto [found, inserted] = vertices_.emplace(id, UVVertex{id, uv});
    if (inserted || found->second.position == uv) {
      return id;
    }
    if (!collapsed(id, found->second.position, uv)) {
      throw std::runtime_error("Native spline face vertex has inconsistent UV coordinates");
    }
    const auto key = std::pair{id, uv};
    if (const auto alias = aliases_.find(key); alias != aliases_.end()) {
      return alias->second;
    }
    if (next_vertex_ == std::numeric_limits<Id>::max()) {
      throw std::runtime_error("Collapsed spline chart exceeds available temporary vertex IDs");
    }
    const Id chart = next_vertex_++;
    aliases_.emplace(key, chart);
    originals_.emplace(chart, id);
    vertices_.emplace(chart, UVVertex{chart, uv});
    return chart;
  }

  void close(std::vector<UVArc> &arcs, std::vector<UVArcUse> &loop) const
  {
    if (aliases_.empty() || loop.empty()) {
      return;
    }
    std::vector<UVArcUse> closed;
    closed.reserve(loop.size());
    for (size_t i = 0; i < loop.size(); ++i) {
      const UVArcUse &use = loop[i], &next = loop[(i + 1) % loop.size()];
      closed.push_back(use);
      const UVArc &a = arcs.at(use.arc - 1), &b = arcs.at(next.arc - 1);
      const Id end = use.reversed ? a.first : a.last;
      const Id begin = next.reversed ? b.last : b.first;
      if (end == begin) {
        continue;
      }
      const auto from = vertices_.at(end).position, to = vertices_.at(begin).position;
      if (native(end) != native(begin) || !collapsed(native(end), from, to) ||
          arcs.size() >= 131072)
      {
        throw std::runtime_error("Unresolved collapsed spline chart boundary");
      }
      Curve bridge{0, CurveKind::Line, {from[0], from[1], 0},
                   {to[0] - from[0], to[1] - from[1], 0}};
      for (int axis = 0; axis < 2; ++axis) {
        if (exact::product_sum_sign({{bridge.origin[axis]}, {bridge.u[axis]}, {-to[axis]}}) != 0) {
          throw std::runtime_error("Collapsed spline chart bridge exceeds coordinate precision");
        }
      }
      const Id id = arcs.size() + 1;
      arcs.push_back({id, bridge, 0, 1, end, begin});
      closed.push_back({id, false});
    }
    loop = std::move(closed);
  }
};

}  // namespace blender::solid::detail
