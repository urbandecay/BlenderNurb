/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "analytic_operand_internal.hh"

#include "SOL_boolean.hh"
#include "SOL_sheet_split.hh"
#include "affine_rim_recovery.hh"
#include "line_plane_root.hh"
#include "shared_planar_regions.hh"
#include "shared_spline_regions.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace blender::solid::detail {
namespace {

using FaceAncestry = std::array<std::map<Id, Id>, 2>;

struct EdgeUse {
  size_t face, coedge;
};

std::optional<Curve> common_affine_map(const Curve &first, const Curve &second, size_t &work)
{
  const auto a = exact_affine_rim_map(first), b = exact_affine_rim_map(second);
  return a && b && same_curve_coefficients(*a, *b, work) ? a : std::nullopt;
}

/** Remove a saved partition on one chart. The two directed walks overlay
 * the same native rim and have opposite senses there. Keep all other maps
 * and the authored surface unchanged in the private reconstruction. */
bool remove_chart_partition(Model &model, Id rim, FaceAncestry &ancestry, size_t &work)
{
  std::vector<EdgeUse> uses;
  for (size_t i = 0; i < model.faces.size(); ++i) {
    const auto &loop = model.faces[i].outer;
    if (loop.size() > work) {
      return false;
    }
    work -= loop.size();
    for (size_t j = 0; j < loop.size(); ++j) {
      if (loop[j].edge == rim) {
        uses.push_back({i, j});
      }
    }
  }
  if (uses.size() != 2 || uses[0].face == uses[1].face) {
    return false;
  }
  const auto &a = uses[0], &b = uses[1];
  Face &first = model.faces[a.face];
  const Face &second = model.faces[b.face];
  const auto &left = first.outer[a.coedge], &right = second.outer[b.coedge];
  if (first.orientation != second.orientation || left.reversed == right.reversed ||
      !left.parameter_curve || !right.parameter_curve ||
      !same_spline_chart_coefficients(
          *surface(model, first.surface), *surface(model, second.surface), work) ||
      !same_curve_coefficients(*left.parameter_curve, *right.parameter_curve, work))
  {
    return false;
  }
  for (auto &side : ancestry) {
    const auto before = side.find(second.id);
    if (before != side.end()) {
      if (!side.emplace(first.id, before->second).second) {
        return false;
      }
      side.erase(before);
    }
  }
  std::vector<Coedge> joined;
  for (const auto &use : uses) {
    const auto &loop = model.faces[use.face].outer;
    for (size_t offset = 1; offset < loop.size(); ++offset) {
      joined.push_back(loop[(use.coedge + offset) % loop.size()]);
    }
  }
  first.outer = std::move(joined);
  model.faces.erase(model.faces.begin() + b.face);
  return true;
}

/** Join two consecutive fragments of one native curve at a split vertex.
 * Both incident charts must retain the original map coefficients. */
bool restore_curve_interval(Model &model, Id junction, size_t &work)
{
  const IdIndex<Edge> edges(model.edges);
  std::set<Id> incident;
  for (const Face &f : model.faces) {
    if (f.outer.size() > work) {
      return false;
    }
    work -= f.outer.size();
    for (const Coedge &use : f.outer) {
      const auto &ends = edges.at(use.edge)->vertices;
      if (ends[0] == junction || ends[1] == junction) {
        incident.insert(use.edge);
      }
    }
  }
  if (incident.size() != 2 || model.next_id == std::numeric_limits<Id>::max()) {
    return false;
  }
  const Edge a = *edges.at(*incident.begin()), b = *edges.at(*incident.rbegin());
  const bool a_end = a.vertices[1] == junction, b_end = b.vertices[1] == junction;
  const double join = a_end ? a.end : a.start;
  const double start = a_end ? a.start : a.end, finish = b_end ? b.start : b.end;
  if (join != (b_end ? b.end : b.start) || (start < join) != (join < finish) ||
      a.vertices[!a_end] == b.vertices[!b_end] ||
      !same_curve_coefficients(*curve(model, a.curve), *curve(model, b.curve), work))
  {
    return false;
  }
  const Edge restored{
      model.next_id++, a.curve, {a.vertices[!a_end], b.vertices[!b_end]}, start, finish};
  size_t changed = 0;
  for (Face &f : model.faces) {
    auto &loop = f.outer;
    if (loop.size() > work) {
      return false;
    }
    work -= loop.size();
    for (size_t i = 0; i < loop.size(); ++i) {
      const auto &first = loop[i], &second = loop[(i + 1) % loop.size()];
      if (!((first.edge == a.id && second.edge == b.id) ||
            (first.edge == b.id && second.edge == a.id)))
      {
        continue;
      }
      const bool forward = first.edge == a.id;
      const auto &incoming = forward ? a : b, &outgoing = forward ? b : a;
      if (incoming.vertices[!first.reversed] != junction ||
          outgoing.vertices[second.reversed] != junction || !first.parameter_curve ||
          !second.parameter_curve)
      {
        return false;
      }
      Coedge use = first;
      if (!same_curve_coefficients(*first.parameter_curve, *second.parameter_curve, work)) {
        // A saved fit can encode an exact affine map as a spline on only one
        // fragment. Restore the common affine map over both trim intervals.
        const auto affine = common_affine_map(
            *first.parameter_curve, *second.parameter_curve, work);
        if (!affine) {
          return false;
        }
        use.parameter_curve = std::make_shared<const Curve>(*affine);
      }
      use.edge = restored.id;
      use.reversed = !forward;
      use.parameter_tolerance = std::min(first.parameter_tolerance, second.parameter_tolerance);
      std::vector<Coedge> joined{std::move(use)};
      for (size_t offset = 2; offset < loop.size(); ++offset) {
        joined.push_back(loop[(i + offset) % loop.size()]);
      }
      loop = std::move(joined);
      ++changed;
      break;
    }
  }
  if (changed != 2) {
    return false;
  }
  model.edges.push_back(restored);
  return true;
}

/** Put an independent bounded cutter on the same exact plane. Dropping one
 * coordinate lets the positive-weight hulls bound every possible section
 * point in the remaining two coordinates. */
std::optional<Id> append_section_sheet(Model &model, const Surface &reference, size_t &work)
{
  const Vec3 normal = cross(reference.u, reference.v);
  int drop = 0;
  for (int axis = 1; axis < 3; ++axis) {
    if (std::abs(normal[axis]) > std::abs(normal[drop])) {
      drop = axis;
    }
  }
  const int x = (drop + 1) % 3, y = (drop + 2) % 3;
  std::array<double, 2> low{INFINITY, INFINITY}, high{-INFINITY, -INFINITY};
  for (const Surface &surface : model.surfaces) {
    if (surface.kind != SurfaceKind::BSpline || !surface.spline ||
        surface.spline->poles.size() > work)
    {
      return {};
    }
    work -= surface.spline->poles.size();
    for (const Vec3 p : surface.spline->poles) {
      low[0] = std::min(low[0], p[x]);
      high[0] = std::max(high[0], p[x]);
      low[1] = std::min(low[1], p[y]);
      high[1] = std::max(high[1], p[y]);
    }
  }
  for (int j = 0; j < 2; ++j) {
    const double span = high[j] - low[j];
    const double outside_low = low[j] - span, outside_high = high[j] + span;
    if (!(outside_low < low[j] && high[j] < outside_high &&
          std::isfinite(outside_low) && std::isfinite(outside_high))) {
      return {};
    }
    low[j] = outside_low;
    high[j] = outside_high;
  }
  if (model.next_id > std::numeric_limits<Id>::max() - 14) {
    return {};
  }
  const auto make_corners = [&]() -> std::optional<std::array<Vec3, 4>> {
    std::array<Vec3, 4> coordinates;
    for (int i = 0; i < 4; ++i) {
      Curve probe;
      probe.origin[x] = i == 1 || i == 2 ? high[0] : low[0];
      probe.origin[y] = i >= 2 ? high[1] : low[1];
      probe.u[drop] = 1;
      const auto root = isolate_line_plane_root(reference, probe, [] {});
      if (!root || root->lower != root->upper) {
        return {};
      }
      coordinates[i] = evaluate(probe, root->parameter);
    }
    return coordinates;
  };
  auto points = make_corners();
  if (!points) {
    // Keep the projected hull strictly enclosed and try dyadic corner
    // coordinates with fewer significant bits on an oblique plane.
    for (int axis = 0; axis < 2; ++axis) {
      const double width = high[axis] - low[axis];
      if (!std::isfinite(width) || !(width > 0)) {
        return {};
      }
      const double step = std::ldexp(1.0, std::ilogb(width));
      const double lower = std::floor(low[axis] / step) * step;
      const double upper = std::ceil(high[axis] / step) * step;
      if (!(lower <= low[axis] && high[axis] <= upper) ||
          !std::isfinite(lower) || !std::isfinite(upper))
      {
        return {};
      }
      low[axis] = lower;
      high[axis] = upper;
    }
    points = make_corners();
    if (!points) {
      return {};
    }
  }
  Surface plane = reference;
  plane.id = model.next_id++;
  model.surfaces.push_back(plane);
  Face sheet{model.next_id++, plane.id};
  std::array<Vertex, 4> corners;
  for (int i = 0; i < 4; ++i) {
    corners[i] = {model.next_id++, (*points)[i]};
  }
  model.vertices.insert(model.vertices.end(), corners.begin(), corners.end());
  for (int i = 0; i < 4; ++i) {
    const auto &a = corners[i], &b = corners[(i + 1) % 4];
    const Curve c{model.next_id++, CurveKind::Line, a.position, b.position - a.position};
    const Edge e{model.next_id++, c.id, {a.id, b.id}, 0, 1};
    if (exact::line_plane_sign(plane, c, 1) != 0) {
      return {};
    }
    model.curves.push_back(c);
    model.edges.push_back(e);
    sheet.outer.push_back({e.id});
  }
  model.faces.push_back(sheet);
  return sheet.id;
}

double directed_parameter(const Edge &edge, const Coedge &use, bool end)
{
  return use.reversed != end ? edge.end : edge.start;
}

/** A new section must recreate complete operand face walks. Original
 * exterior intervals are compared exactly, while independently fitted
 * curves on the same cutting plane use a whole-curve correspondence proof. */
bool matches_resection(const Model &source,
                       const SheetSplitPiece &piece,
                       const std::map<Id, Id> &ancestry,
                       const Face &cap,
                       Id sheet,
                       const std::set<Id> &cap_edges,
                       double tolerance,
                       size_t &work,
                       std::map<Id, Id> &matched_rims)
{
  if (piece.face_sources.size() != ancestry.size() + 1) {
    return false;
  }
  const IdIndex<Face> source_faces(source.faces), new_faces(piece.model.faces);
  const IdIndex<Edge> old_edges(source.edges), new_edges(piece.model.edges);
  const IdIndex<Curve> old_curves(source.curves), new_curves(piece.model.curves);
  const IdIndex<Vertex> vertices(source.vertices), new_vertices(piece.model.vertices);
  const Face *cap_copy = nullptr;
  std::set<Id> parents;
  for (const auto &[id, parent] : piece.face_sources) {
    const Face &after = *new_faces.at(id);
    if (!parents.insert(parent).second) {
      return false;
    }
    if (parent == sheet) {
      cap_copy = &after;
      continue;
    }
    const auto found = ancestry.find(parent);
    if (found == ancestry.end()) {
      return false;
    }
    const Face &before = *source_faces.at(found->second);
    if (!after.holes.empty() || before.orientation != after.orientation ||
        before.outer.size() != after.outer.size() ||
        !same_spline_chart_coefficients(
            *surface(source, before.surface), *surface(piece.model, after.surface), work))
    {
      return false;
    }

    const auto endpoints_match = [&](const Coedge &l, const Coedge &r) {
      const Edge &a = *old_edges.at(l.edge), &b = *new_edges.at(r.edge);
      for (bool end : {false, true}) {
        const Vec3 p = vertices.at(a.vertices[end != l.reversed])->position;
        const Vec3 q = new_vertices.at(b.vertices[end != r.reversed])->position;
        const double roundoff = 128 * std::numeric_limits<double>::epsilon() *
                                std::max({1., length(p), length(q)});
        if (length(p - q) > std::min(roundoff, tolerance / 16)) {
          return false;
        }
      }
      return true;
    };
    const auto same_interval = [&](const Coedge &l, const Coedge &r) {
      const Edge &a = *old_edges.at(l.edge), &b = *new_edges.at(r.edge);
      return directed_parameter(a, l, false) == directed_parameter(b, r, false) &&
             directed_parameter(a, l, true) == directed_parameter(b, r, true) &&
             l.parameter_curve && r.parameter_curve &&
             same_curve_coefficients(*old_curves.at(a.curve), *new_curves.at(b.curve), work) &&
             (same_curve_coefficients(*l.parameter_curve, *r.parameter_curve, work) ||
              common_affine_map(*l.parameter_curve, *r.parameter_curve, work));
    };
    const size_t count = before.outer.size();
    std::optional<size_t> origin;
    for (size_t start = 0; start < count; ++start) {
      if (count > work) {
        return false;
      }
      work -= count;
      bool match = true;
      for (size_t i = 0; i < count && match; ++i) {
        const auto &a = before.outer[i], &b = after.outer[(start + i) % count];
        match = endpoints_match(a, b) &&
                (cap_edges.contains(a.edge) || same_interval(a, b));
      }
      if (match) {
        if (origin) {
          return false;
        }
        origin = start;
      }
    }
    if (!origin) {
      return false;
    }
    for (size_t i = 0; i < count; ++i) {
      const auto &a = before.outer[i], &b = after.outer[(*origin + i) % count];
      if (!cap_edges.contains(a.edge)) {
        continue;
      }
      const Edge &old_edge = *old_edges.at(a.edge), &new_edge = *new_edges.at(b.edge);
      const auto [match, fresh] = matched_rims.emplace(a.edge, b.edge);
      const auto same_rim_curve = [&](const Curve &original, const Curve &regenerated) {
        return (std::minmax(old_edge.start, old_edge.end) ==
                    std::minmax(new_edge.start, new_edge.end) &&
                same_curve_coefficients(original, regenerated, work)) ||
               prove_curve_graphs_match(original, old_edge, regenerated, new_edge, tolerance, work);
      };
      if (match->second != b.edge || !a.parameter_curve || !b.parameter_curve ||
          (fresh && !same_rim_curve(*old_curves.at(old_edge.curve), *new_curves.at(new_edge.curve))) ||
          !same_rim_curve(*a.parameter_curve, *b.parameter_curve))
      {
        return false;
      }
    }
  }

  if (!cap_copy || cap_copy->holes.size() != cap.holes.size()) {
    return false;
  }
  const auto same_rim_loop = [&](const std::vector<Coedge> &original,
                                 const std::vector<Coedge> &regenerated) {
    if (original.size() != regenerated.size() || original.size() > work) {
      return false;
    }
    work -= original.size();
    std::set<Id> cap_uses;
    for (const Coedge &use : regenerated) {
      cap_uses.insert(use.edge);
    }
    return std::ranges::all_of(original, [&](const Coedge &use) {
      const auto found = matched_rims.find(use.edge);
      return found != matched_rims.end() && cap_uses.erase(found->second) == 1;
    });
  };
  if (!same_rim_loop(cap.outer, cap_copy->outer)) {
    return false;
  }
  std::set<size_t> matched_holes;
  for (const auto &hole : cap.holes) {
    std::optional<size_t> match;
    for (size_t i = 0; i < cap_copy->holes.size(); ++i) {
      if (!matched_holes.contains(i) && same_rim_loop(hole, cap_copy->holes[i])) {
        match = i;
        break;
      }
    }
    if (!match) {
      return false;
    }
    matched_holes.insert(*match);
  }
  return true;
}

}  // namespace

std::optional<NativeFaceAssembly> rejoin_capped_spline_split(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    double tolerance,
    size_t work) try
{
  // The independent sheet split uses its native default tolerance.
  if (!(std::isfinite(tolerance) && tolerance >= IntersectionTolerance{}.distance)) {
    return {};
  }
  std::array<std::vector<Id>, 2> ids;
  for (int side = 0; side < 2; ++side) {
    for (const auto &region : operands[side]) {
      ids[side].push_back(region.face);
    }
  }
  const auto shared = match_shared_planar_regions(source, ids, tolerance, work);
  work -= shared.visits;
  if (shared.pairs.size() != 1 || shared.pairs.front().same_sense) {
    return {};
  }
  const auto &pair = shared.pairs.front();
  const std::array caps{face(source, pair.first), face(source, pair.second)};
  std::vector<Id> exposed;
  FaceAncestry ancestry;
  for (int side = 0; side < 2; ++side) {
    for (const Id id : ids[side]) {
      if (id == caps[side]->id) {
        continue;
      }
      const Face &f = *face(source, id);
      if (surface(source, f.surface)->kind != SurfaceKind::BSpline || !f.holes.empty()) {
        return {};
      }
      exposed.push_back(id);
      ancestry[side].emplace(id, id);
    }
  }
  auto exterior = assemble_native_faces(source, exposed, true);
  if (!exterior || exterior->shells.size() != 1) {
    return {};
  }
  Model restored = exterior->model;
  restored.affine_source.reset();
  for (Face &f : restored.faces) {
    f.group = 0;
  }

  std::set<Id> cap_edges, cap_vertices;
  const auto remove_cap_loop = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      cap_edges.insert(use.edge);
      const auto &ends = edge(source, use.edge)->vertices;
      cap_vertices.insert(ends.begin(), ends.end());
      if (!remove_chart_partition(restored, use.edge, ancestry, work)) {
        return false;
      }
    }
    return true;
  };
  if (!remove_cap_loop(caps[0]->outer) || !std::ranges::all_of(caps[0]->holes, remove_cap_loop)) {
    return {};
  }
  for (Id vertex : cap_vertices) {
    if (!restore_curve_interval(restored, vertex, work)) {
      return {};
    }
  }
  std::vector<Id> target;
  for (const Face &f : restored.faces) {
    target.push_back(f.id);
  }
  auto normalized = assemble_native_faces(restored, target, true);
  if (!normalized || normalized->shells.size() != 1) {
    return {};
  }
  const auto sheet = append_section_sheet(normalized->model, *surface(source, caps[0]->surface), work);
  if (!sheet) {
    return {};
  }
  const auto resection = split_body_with_sheet(normalized->model, target, std::array{*sheet});
  if (!resection || resection->size() != 2) {
    return {};
  }
  for (int order = 0; order < 2; ++order) {
    std::map<Id, Id> matched_rims;
    if (matches_resection(source, (*resection)[order], ancestry[0], *caps[0], *sheet,
                          cap_edges, tolerance, work, matched_rims) &&
        matches_resection(source, (*resection)[1 - order], ancestry[1], *caps[1], *sheet,
                          cap_edges, tolerance, work, matched_rims))
    {
      // The two resection pieces reproduce the input material. Publish the
      // original exterior graphs to retain individual authored face ancestry.
      return exterior;
    }
  }
  return {};
}
catch (const std::runtime_error &) {
  return {};
}

}  // namespace blender::solid::detail
