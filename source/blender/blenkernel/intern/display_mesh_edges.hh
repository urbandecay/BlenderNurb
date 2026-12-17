/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include <algorithm>
#include <limits>

#include "BLI_array.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

namespace blender::bke {

/* Derived displays have a distinct boundary prefix, including loose wires, and
 * usually a small vertex fan. Chain edges by lower vertex. Return the prefix
 * unchanged for the general mesh builder on duplicates or unusual valence. */
template<typename ForeachCorner>
bool build_display_edges(const int verts_num,
                         const int corners_num,
                         Vector<int2> &edges,
                         Array<int> &corner_edges,
                         const ForeachCorner &foreach_corner)
{
  if (corners_num == 0 || edges.size() > std::numeric_limits<int>::max() - corners_num) {
    return false;
  }
  const int prefix = int(edges.size());
  Array<int> head(verts_num, -1);
  Vector<int> next;
  next.reserve(edges.size() + corners_num / 2);
  const auto lookup = [&](const int a, const int b, const int index) {
    const int key = std::min(a, b), other = std::max(a, b);
    if (key < 0 || other >= verts_num || key == other) {
      return -1;
    }
    int probes = 0;
    for (int e = head[key]; e != -1; e = next[e]) {
      if (std::max(edges[e].x, edges[e].y) == other) {
        return e;
      }
      if (++probes > 64) {
        return -1;
      }
    }
    next.append(head[key]);
    head[key] = index;
    return index;
  };
  for (const int i : IndexRange(prefix)) {
    if (lookup(edges[i].x, edges[i].y, i) != i) {
      return false;
    }
  }
  corner_edges.reinitialize(corners_num);
  int corner = 0;
  const bool valid = foreach_corner([&](const int a, const int b) {
    const int e = lookup(a, b, int(edges.size()));
    if (e < 0 || corner >= corners_num) {
      return false;
    }
    if (e == edges.size()) {
      edges.append({std::min(a, b), std::max(a, b)});
    }
    corner_edges[corner++] = e;
    return true;
  });
  if (!valid || corner != corners_num) {
    edges.resize(prefix);
    return false;
  }
  return true;
}

}  // namespace blender::bke
