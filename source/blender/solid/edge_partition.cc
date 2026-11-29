/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_edge_partition.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace blender::solid {

std::optional<EdgePartitionResult> partition_edges(const Model &source,
                                                  std::span<const EdgeSplitPoint> points,
                                                  std::string *error,
                                                  size_t max_points) try
{
  if (!max_points || max_points > 1000000 || points.size() > max_points)
    throw std::runtime_error("Edge partition exceeds its event budget");
  std::string message;
  if (!validate_source(source, &message))
    throw std::runtime_error(message);
  std::map<Id, const Edge *> edges;
  std::map<Id, const Curve *> curves;
  std::map<Id, const Vertex *> vertices;
  for (const Edge &e : source.edges) edges.emplace(e.id, &e);
  for (const Curve &c : source.curves) curves.emplace(c.id, &c);
  for (const Vertex &v : source.vertices) vertices.emplace(v.id, &v);
  std::map<Id, std::map<double, Id>> events;
  for (const auto &point : points) {
    if (!edges.contains(point.edge) || !std::isfinite(point.parameter))
      throw std::runtime_error("Edge partition references an invalid edge or parameter");
    const Edge &e = *edges.at(point.edge);
    if (point.parameter <= std::min(e.start, e.end) ||
        point.parameter >= std::max(e.start, e.end))
      throw std::runtime_error("Edge split parameter must be strictly inside its trim");
    if (point.vertex && !vertices.contains(point.vertex))
      throw std::runtime_error("Edge split references a missing shared vertex");
    auto [it, inserted] = events[point.edge].emplace(point.parameter, point.vertex);
    if (!inserted) {
      if (it->second && point.vertex && it->second != point.vertex)
        throw std::runtime_error("Duplicate edge events have conflicting vertex identities");
      if (point.vertex) it->second = point.vertex;
    }
  }
  EdgePartitionResult result{source, {}};
  auto allocate = [&]() {
    if (result.model.next_id == std::numeric_limits<Id>::max())
      throw std::runtime_error("Edge partition exhausted source identities");
    return result.model.next_id++;
  };
  std::map<Id, size_t> partition_index;
  for (const auto &[id, cuts] : events) {
    const Edge &old = *edges.at(id);
    const Curve &support = *curves.at(old.curve);
    std::vector<std::pair<double, Id>> ordered(cuts.begin(), cuts.end());
    if (old.start > old.end) std::reverse(ordered.begin(), ordered.end());
    ordered.push_back({old.end, old.vertices[1]});
    EdgePartition partition{id, {}};
    double previous_parameter = old.start;
    Id previous_vertex = old.vertices[0];
    for (auto [parameter, vertex_id] : ordered) {
      if (!vertex_id) {
        vertex_id = allocate();
        result.model.vertices.push_back({vertex_id, evaluate(support, parameter)});
      }
      Edge segment = old;
      segment.id = allocate();
      segment.start = previous_parameter;
      segment.end = parameter;
      segment.vertices = {previous_vertex, vertex_id};
      result.model.edges.push_back(segment);
      partition.edges.push_back(segment.id);
      previous_vertex = vertex_id;
      previous_parameter = parameter;
    }
    partition_index.emplace(id, result.partitions.size());
    result.partitions.push_back(std::move(partition));
  }
  size_t added_occurrences = 0;
  auto remap = [&](std::vector<Coedge> &loop) {
    std::vector<Coedge> changed;
    for (const Coedge &use : loop) {
      const auto found = partition_index.find(use.edge);
      if (found == partition_index.end()) {
        changed.push_back(use);
        continue;
      }
      const auto &parts = result.partitions[found->second].edges;
      if (parts.size() - 1 > 16 * max_points - added_occurrences)
        throw std::runtime_error("Edge partition exceeds its face-occurrence budget");
      added_occurrences += parts.size() - 1;
      for (size_t i = 0; i < parts.size(); ++i) {
        Coedge replacement = use;
        replacement.edge = parts[use.reversed ? parts.size() - 1 - i : i];
        changed.push_back(std::move(replacement));
      }
    }
    loop = std::move(changed);
  };
  for (Face &face : result.model.faces) {
    remap(face.outer);
    for (auto &hole : face.holes) remap(hole);
  }
  std::erase_if(result.model.edges, [&](const Edge &e) { return events.contains(e.id); });
  if (!validate_source(result.model, &message))
    throw std::runtime_error("Edge partition validation failed: " + message);
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}

}  // namespace blender::solid
