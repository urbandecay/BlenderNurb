/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_edge_partition.hh"
#include "line_plane_root.hh"
#include "spline_identity.hh"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {

/** Match opposite boundary walks along an original straight support. A
 * junction is kept only when its exact point belongs to both carriers and
 * the shorter edges cover the complete longer edge. */
std::optional<Model> conform_straight_seams(const Model &source, double tolerance)
{
  std::map<Id, std::vector<int>> uses;
  for (const Face &face : source.faces) {
    const auto collect = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        uses[use.edge].push_back(face.orientation * (use.reversed ? -1 : 1));
      }
    };
    collect(face.outer);
    for (const auto &hole : face.holes) {
      collect(hole);
    }
  }
  struct Border {
    const Edge *edge;
    const Curve *line;
    Id start, end;
  };
  std::vector<Border> borders;
  std::map<Id, std::vector<size_t>> outgoing;
  for (const Edge &edge : source.edges) {
    const auto &incidence = uses.at(edge.id);
    const Curve &line = *curve(source, edge.curve);
    if (incidence.size() != 1 || line.kind != CurveKind::Line) {
      continue;
    }
    const bool forward = incidence.front() > 0;
    const Id start = edge.vertices[forward ? 0 : 1], end = edge.vertices[forward ? 1 : 0];
    outgoing[start].push_back(borders.size());
    borders.push_back({&edge, &line, start, end});
  }
  const auto exact_endpoint = [&](const Border &border, Id id) {
    const Vec3 point = vertex(source, id)->position;
    const double parameter = id == border.edge->vertices[0] ? border.edge->start : border.edge->end;
    return detail::exact_curve_point(*border.line, parameter, point, [] {}) ||
           detail::matches_rounded_line_endpoint(*border.line, point, parameter, tolerance);
  };
  size_t work = 262144;
  std::vector<EdgeSplitPoint> splits;
  for (const Border &rim : borders) {
    if (!exact_endpoint(rim, rim.start) || !exact_endpoint(rim, rim.end)) {
      continue;
    }
    const bool descending = rim.end == rim.edge->vertices[1] ? rim.edge->end > rim.edge->start :
                                                               rim.edge->start > rim.edge->end;
    auto ordered = [&](double before, double after) {
      return descending ? before > after : before < after;
    };
    double parameter = rim.end == rim.edge->vertices[1] ? rim.edge->end : rim.edge->start;
    const double last = rim.start == rim.edge->vertices[0] ? rim.edge->start : rim.edge->end;
    Id current = rim.end;
    std::vector<EdgeSplitPoint> candidate;
    while (current != rim.start) {
      const auto next = outgoing.find(current);
      if (next == outgoing.end()) {
        break;
      }
      const Border *match = nullptr;
      double stop = last;
      for (size_t index : next->second) {
        if (!work) {
          return {};
        }
        --work;
        const Border &part = borders[index];
        if (!exact_endpoint(part, current) || !exact_endpoint(part, part.end)) {
          continue;
        }
        const auto root = part.end == rim.start ?
                              std::optional(detail::LinePointParameter{last, false}) :
                              detail::exact_line_point_parameter(
                                  *rim.line, *rim.edge, vertex(source, part.end)->position, tolerance);
        if (!root || !ordered(parameter, root->parameter) ||
            (part.end != rim.start && !ordered(root->parameter, last)))
        {
          continue;
        }
        if (match) {
          match = nullptr;
          break;
        }
        match = &part;
        stop = root->parameter;
      }
      if (!match) {
        break;
      }
      current = match->end;
      parameter = stop;
      if (current != rim.start) {
        candidate.push_back({rim.edge->id, parameter, current});
      }
    }
    if (current == rim.start) {
      if (splits.size() + candidate.size() > 131072) {
        return {};
      }
      splits.insert(splits.end(), candidate.begin(), candidate.end());
    }
  }
  if (splits.empty()) {
    return {};
  }
  auto partition = partition_edges(source, splits);
  if (!partition) {
    return {};
  }
  return boolean_sew_faces(std::span(&partition->model, 1), tolerance, false);
}

}  // namespace

std::optional<Model> boolean_sew_faces(const std::span<const Model> pieces,
                                       const double tolerance,
                                       const bool require_closed,
                                       std::string *error)
{
  try {
    if (!std::isfinite(tolerance) || tolerance < 0)
      throw std::runtime_error("Native face assembly needs a finite nonnegative tolerance");
    Model result;
    std::map<std::pair<Id, Id>, std::vector<Id>> candidates;
    std::string message;
    auto equal_support = [](const Curve &a, const Curve &b) {
      return a.kind == b.kind && a.origin == b.origin && a.u == b.u && a.v == b.v && a.w == b.w;
    };
    for (const Model &piece : pieces) {
      if (!validate(piece, &message))
        throw std::runtime_error(message);
      // Each piece can carry a snapshot of the complete source. Only weld
      // boundaries of retained faces and the geometry those boundaries use.
      std::set<Id> used_edges, used_vertices, used_surfaces, used_curves;
      for (const Face &f : piece.faces) {
        used_surfaces.insert(f.surface);
        for (const Coedge &use : f.outer) {
          used_edges.insert(use.edge);
        }
        for (const auto &hole : f.holes) {
          for (const Coedge &use : hole) {
            used_edges.insert(use.edge);
          }
        }
      }
      for (const Edge &e : piece.edges) {
        if (used_edges.contains(e.id)) {
          used_vertices.insert(e.vertices.begin(), e.vertices.end());
          used_curves.insert(e.curve);
        }
      }
      for (const Surface &s : piece.surfaces) {
        if (used_surfaces.contains(s.id)) {
          if (s.curve) used_curves.insert(s.curve);
          if (s.other_curve) used_curves.insert(s.other_curve);
        }
      }
      std::map<Id, Id> vertices, curves, surfaces;
      std::map<Id, Coedge> edges;
      for (const Vertex &v : piece.vertices) {
        if (!used_vertices.contains(v.id)) {
          continue;
        }
        auto match = std::find_if(
            result.vertices.begin(), result.vertices.end(), [&](const Vertex &p) {
              return length(p.position - v.position) <= tolerance;
            });
        if (match == result.vertices.end()) {
          const Id id = result.next_id++;
          result.vertices.push_back({id, v.position});
          vertices[v.id] = id;
        }
        else
          vertices[v.id] = match->id;
      }
      for (const Curve &c : piece.curves) {
        if (!used_curves.contains(c.id)) {
          continue;
        }
        auto match = std::find_if(result.curves.begin(), result.curves.end(), [&](const Curve &p) {
          return equal_support(p, c);
        });
        if (match == result.curves.end()) {
          Curve copy = c;
          copy.id = result.next_id++;
          curves[c.id] = copy.id;
          result.curves.push_back(copy);
        }
        else
          curves[c.id] = match->id;
      }
      for (const Surface &s : piece.surfaces) {
        if (!used_surfaces.contains(s.id)) {
          continue;
        }
        Surface copy = s;
        copy.id = result.next_id++;
        if (copy.curve)
          copy.curve = curves.at(copy.curve);
        if (copy.other_curve)
          copy.other_curve = curves.at(copy.other_curve);
        surfaces[s.id] = copy.id;
        result.surfaces.push_back(copy);
      }
      for (const Edge &e : piece.edges) {
        if (!used_edges.contains(e.id)) {
          continue;
        }
        const Id a = vertices.at(e.vertices[0]), b = vertices.at(e.vertices[1]);
        const auto key = std::minmax(a, b);
        const Curve &c = *curve(piece, e.curve);
        if (a == b && c.kind == CurveKind::Line) {
          throw std::runtime_error("Native face assembly would collapse a straight edge");
        }
        Id match = 0;
        bool reversed = false;
        for (Id id : candidates[key]) {
          const Edge &previous = *edge(result, id);
          const Curve &previous_curve = *curve(result, previous.curve);
          if (c.kind != previous_curve.kind)
            continue;
          if (c.kind != CurveKind::Line) {
            if (!equal_support(c, previous_curve))
              continue;
            if (c.kind == CurveKind::Conic) {
              if (std::abs(std::abs(e.end - e.start) - std::abs(previous.end - previous.start)) >
                      1e-12 ||
                  length(evaluate(c, e.start + (e.end - e.start) / 2) -
                         evaluate(previous_curve,
                                  previous.start + (previous.end - previous.start) / 2)) >
                      tolerance)
                continue;
            }
            else if (std::min(e.start, e.end) != std::min(previous.start, previous.end) ||
                     std::max(e.start, e.end) != std::max(previous.start, previous.end))
              continue;
          }
          reversed = a == b ? (e.end - e.start) * (previous.end - previous.start) < 0 :
                              a != previous.vertices[0];
          match = id;
          break;
        }
        if (!match) {
          Edge copy = e;
          copy.id = result.next_id++;
          copy.curve = curves.at(e.curve);
          copy.vertices = {a, b};
          result.edges.push_back(copy);
          match = copy.id;
          candidates[key].push_back(match);
        }
        edges[e.id] = {match, reversed};
      }
      for (const Face &f : piece.faces) {
        Face copy = f;
        copy.id = result.next_id++;
        copy.surface = surfaces.at(f.surface);
        copy.group = 0;
        auto remap = [&](std::vector<Coedge> &loop) {
          for (Coedge &use : loop) {
            const Coedge mapped = edges.at(use.edge);
            use = {mapped.edge, use.reversed != mapped.reversed};
          }
        };
        remap(copy.outer);
        for (auto &hole : copy.holes)
          remap(hole);
        result.faces.push_back(std::move(copy));
      }
    }
    if (!validate(result, &message))
      throw std::runtime_error(message);
    if (require_closed) {
      const auto closed = [&](const Model &candidate) {
        return std::ranges::all_of(candidate.faces, [&](const Face &face) {
          return validate_body(candidate, face.id, &message);
        });
      };
      if (!closed(result)) {
        auto conformed = conform_straight_seams(result, tolerance);
        if (!conformed || !closed(*conformed)) {
          throw std::runtime_error(message);
        }
        result = std::move(*conformed);
      }
    }
    return result;
  }
  catch (const std::exception &exception) {
    if (error)
      *error = exception.what();
    return {};
  }
}

}  // namespace blender::solid
