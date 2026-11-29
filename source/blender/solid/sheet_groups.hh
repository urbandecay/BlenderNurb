/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_face_regions.hh"
#include "id_index.hh"

#include <algorithm>
#include <numeric>
#include <set>
#include <stdexcept>

namespace blender::solid::detail {

inline std::vector<BooleanFaceSource> sheet_pieces(
    const AnalyticCutFaceRegions &regions, const std::span<const Id> source_faces)
{
  std::map<Id, size_t> replacements;
  for (size_t i = 0; i < regions.source_faces.size(); ++i) {
    replacements.emplace(regions.source_faces[i], i);
  }
  std::vector<BooleanFaceSource> pieces;
  for (const Id face : source_faces) {
    const auto replaced = replacements.find(face);
    if (replaced == replacements.end()) {
      pieces.push_back({face, face});
      continue;
    }
    const size_t begin = regions.regions.offsets[replaced->second];
    const size_t end = regions.regions.offsets[replaced->second + 1];
    if (begin == end) {
      throw std::runtime_error("Sheet Split lost a target face");
    }
    for (size_t i = begin; i < end; ++i) {
      pieces.push_back({regions.regions.faces[i], face});
    }
  }
  return pieces;
}

inline std::set<Id> sheet_seams(const AnalyticCutFaceRegions &regions)
{
  std::set<Id> seams;
  for (const auto &cut : regions.cuts) {
    seams.insert(cut.edge);
  }
  return seams;
}

struct SheetFaceUse {
  size_t face;
  int sense;
};
using SheetEdgeUses = std::map<Id, std::vector<SheetFaceUse>>;

inline SheetEdgeUses sheet_edge_uses(const Model &model,
                                     std::span<const BooleanFaceSource> pieces)
{
  const IdIndex<Face> faces(model.faces);
  SheetEdgeUses edges;
  for (size_t i = 0; i < pieces.size(); ++i) {
    const Face &face = *faces.at(pieces[i].face);
    const auto collect = [&](const std::vector<Coedge> &loop) {
      for (const auto &use : loop) {
        edges[use.edge].push_back({i, face.orientation * (use.reversed ? -1 : 1)});
      }
    };
    collect(face.outer);
    for (const auto &hole : face.holes) {
      collect(hole);
    }
  }
  return edges;
}

struct SheetGroups {
  std::vector<size_t> parent;

  explicit SheetGroups(const size_t size) : parent(size)
  {
    std::iota(parent.begin(), parent.end(), 0);
  }

  size_t root(size_t i)
  {
    while (parent[i] != i) {
      parent[i] = parent[parent[i]];
      i = parent[i];
    }
    return i;
  }

  void join(size_t a, size_t b)
  {
    a = root(a);
    b = root(b);
    parent[std::max(a, b)] = std::min(a, b);
  }

  void connect_away_from_seams(const SheetEdgeUses &edges, const std::set<Id> &seams)
  {
    for (const auto &[edge, uses] : edges) {
      if (uses.size() == 2 && !seams.contains(edge)) {
        join(uses[0].face, uses[1].face);
      }
    }
  }
};

}  // namespace blender::solid::detail
