/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_boolean.hh"
#include "SOL_intersections.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>

namespace blender::solid::detail {

/** The caller has established a shared source corner on the plane. Keep that
 * identity on every incident edge when a root only differs by roundoff.
 * Unrelated close roots and uncertain intersections retain their status. */
inline std::optional<EdgePlaneIntersection> section_edge_intersection(
    const Model &source,
    const Edge &edge,
    const Surface &plane,
    const std::set<Id> &contacts,
    std::string *error)
{
  auto hits = intersect_edge_plane(source, edge, plane, {0, 0}, error);
  if (!hits || hits->state == EdgePlaneState::Uncertain ||
      hits->state == EdgePlaneState::Coincident ||
      (!contacts.contains(edge.vertices[0]) && !contacts.contains(edge.vertices[1])))
  {
    return hits;
  }
  const Curve &c = *curve(source, edge.curve);
  constexpr double eps = 128 * std::numeric_limits<double>::epsilon();
  const auto original = hits->parameters;
  std::optional<size_t> preceding;
  for (const auto &[t, id] : {std::pair{edge.start, edge.vertices[0]},
                              std::pair{edge.end, edge.vertices[1]}}) {
    if (!contacts.contains(id)) {
      continue;
    }
    const Vec3 p = vertex(source, id)->position;
    const double scale = std::max({1., length(p), length(c.origin), length(plane.origin)});
    std::optional<size_t> match;
    for (size_t i = 0; i < original.size(); ++i) {
      const double root = original[i];
      if (std::abs(root - t) <= eps * std::max(1., std::abs(t)) &&
          length(evaluate(c, root) - p) <= eps * scale)
      {
        if (match || preceding == i) {
          return EdgePlaneIntersection{EdgePlaneState::Uncertain, {}, false};
        }
        match = i;
      }
    }
    if (match) {
      hits->parameters[*match] = t;
      preceding = match;
    }
    else {
      hits->parameters.push_back(t);
    }
  }
  std::sort(hits->parameters.begin(), hits->parameters.end());
  hits->parameters.erase(std::unique(hits->parameters.begin(), hits->parameters.end()),
                         hits->parameters.end());
  if (edge.start > edge.end) {
    std::reverse(hits->parameters.begin(), hits->parameters.end());
  }
  if (!hits->parameters.empty()) {
    hits->state = EdgePlaneState::Points;
  }
  return hits;
}

std::optional<BooleanFaceSplit> split_face_by_plane(const Model &source,
                                                   Id face,
                                                   const Surface &plane,
                                                   const std::map<Id, EdgePlaneIntersection> &resolved,
                                                   std::string *error);

}  // namespace blender::solid::detail
