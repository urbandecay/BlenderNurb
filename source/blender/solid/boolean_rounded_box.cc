/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "boolean_rounded_box.hh"
#include "id_index.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <span>
#include <tuple>
#include <vector>

namespace blender::solid::detail {
namespace {
struct Box {
  Vec3 low, high;
  double radius;
  Vec3 band_low{INFINITY, INFINITY, INFINITY}, band_high{-INFINITY, -INFINITY, -INFINITY};
};
struct Index {
  IdIndex<Vertex> vertices;
  IdIndex<Curve> curves;
  IdIndex<Edge> edges;
  IdIndex<Surface> surfaces;
  IdIndex<Face> faces;
  explicit Index(const Model &model)
      : vertices(model.vertices),
        curves(model.curves),
        edges(model.edges),
        surfaces(model.surfaces),
        faces(model.faces)
  {
  }
};

struct RoundedBox {
  Box box;
  std::span<const Id> faces;
};

int coordinate_axis(Vec3 direction)
{
  int axis = -1;
  for (int i = 0; i < 3; ++i) {
    if (direction[i] != 0) {
      if (axis >= 0)
        return -1;
      axis = i;
    }
  }
  return axis;
}

std::optional<RoundedBox> recognize(const Index &index, std::span<const Id> faces)
{
  if (faces.size() < 26 || faces.size() > 8192) {
    return {};
  }
  Box box{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}, 0};
  int planes = 0;
  for (Id id : faces) {
    const Face &f = *index.faces.at(id);
    const Surface &s = *index.surfaces.at(f.surface);
    if (!f.holes.empty() ||
        !std::ranges::all_of(f.outer, [](const Coedge &u) { return !u.parameter_curve; }))
    {
      return {};
    }
    if (s.kind == SurfaceKind::Plane) {
      const int axis = coordinate_axis(cross(s.u, s.v));
      if (axis < 0 || f.outer.size() != 4) {
        return {};
      }
      box.low[axis] = std::min(box.low[axis], s.origin[axis]);
      box.high[axis] = std::max(box.high[axis], s.origin[axis]);
      ++planes;
    }
    else if (s.kind == SurfaceKind::Sphere) {
      if (!box.radius)
        box.radius = length(s.u);
    }
    else if (s.kind != SurfaceKind::Ruled) {
      return {};
    }
  }
  if (planes != 6 || !(box.radius > 0) || !std::isfinite(box.radius)) {
    return {};
  }
  const double magnitude = std::max({1., length(box.low), length(box.high)});
  if (!std::isfinite(magnitude)) {
    return {};
  }
  const double tol = 64 * std::numeric_limits<double>::epsilon() * magnitude;
  if (box.radius <= tol) {
    return {};
  }
  const auto near = [&](double a, double b) { return std::abs(a - b) <= tol; };
  const Vec3 low = box.low + Vec3{box.radius, box.radius, box.radius};
  const Vec3 high = box.high - Vec3{box.radius, box.radius, box.radius};
  for (int axis = 0; axis < 3; ++axis)
    if (!(high[axis] - low[axis] > 2 * tol)) {
      return {};
    }
  std::set<std::pair<int, bool>> flat_faces;
  using Corner = std::array<bool, 3>;
  std::map<Corner, Vec3> corners;
  using Profiles = std::tuple<Id, Id, bool, bool>;
  struct RoundingStrip {
    Profiles profiles;
    std::vector<std::pair<double, double>> spans;
  };
  std::map<std::tuple<int, bool, bool>, RoundingStrip> strips;
  const auto box_side = [&](double p, int axis) -> std::optional<bool> {
    if (near(p, low[axis]))
      return false;
    if (near(p, high[axis]))
      return true;
    return {};
  };
  const auto edge_controls = [&](const Coedge &use) -> std::optional<std::array<Vec3, 3>> {
    const Edge &e = *index.edges.at(use.edge);
    const Curve &c = *index.curves.at(e.curve);
    if (c.kind == CurveKind::RationalQuadratic && std::min(e.start, e.end) >= 0 &&
        std::max(e.start, e.end) <= 1)
    {
      return std::array{c.origin, c.u, c.v};
    }
    const double span = std::abs(e.end - e.start);
    if (c.kind != CurveKind::Conic || !(span > 0) || span > std::numbers::pi / 2)
      return {};
    const double middle = std::midpoint(e.start, e.end);
    const Vec3 control = c.origin + ((evaluate(c, middle) - c.origin) / std::cos(span / 2));
    return std::array{evaluate(c, e.start), control, evaluate(c, e.end)};
  };
  for (Id id : faces) {
    const Face &f = *index.faces.at(id);
    const Surface &s = *index.surfaces.at(f.surface);
    if (s.kind == SurfaceKind::Plane) {
      const Vec3 n = cross(s.u, s.v) * f.orientation;
      const int axis = coordinate_axis(n);
      const bool upper = s.origin[axis] == box.high[axis];
      if ((n[axis] > 0) != upper || !flat_faces.emplace(axis, upper).second) {
        return {};
      }
      std::set<std::pair<bool, bool>> ends;
      const int u = (axis + 1) % 3, v = (axis + 2) % 3;
      for (const Coedge &use : f.outer) {
        const Edge &e = *index.edges.at(use.edge);
        if (index.curves.at(e.curve)->kind != CurveKind::Line) {
          return {};
        }
        const Vec3 p = index.vertices.at(e.vertices[use.reversed])->position;
        const Vec3 q = index.vertices.at(e.vertices[!use.reversed])->position;
        const int direction = coordinate_axis(q - p);
        if (direction != u && direction != v)
          return {};
        const auto a = box_side(p[u], u), b = box_side(p[v], v);
        if (!a || !b || !ends.emplace(*a, *b).second || !near(p[axis], s.origin[axis])) {
          return {};
        }
      }
      continue;
    }
    if (s.kind == SurfaceKind::Sphere) {
      std::array<bool, 3> key;
      std::set<int> axes;
      for (Vec3 direction : {s.u, s.v, s.w}) {
        const int axis = coordinate_axis(direction);
        if (axis < 0 || !axes.insert(axis).second || !near(length(direction), box.radius)) {
          return {};
        }
        const auto side = box_side(s.origin[axis], axis);
        if (!side || (direction[axis] > 0) != *side) {
          return {};
        }
        key[axis] = *side;
      }
      if (!(dot(s.u, cross(s.v, s.w)) * f.orientation > 0)) {
        return {};
      }
      const auto [corner, added] = corners.emplace(key, s.origin);
      if (!added && corner->second != s.origin)
        return {};
      // Every corner trim stays inside the same outward octant. Positive
      // rational weights enclose a short conic span in its control polygon.
      for (const Coedge &use : f.outer) {
        const auto controls = edge_controls(use);
        if (!controls) {
          return {};
        }
        for (Vec3 position : *controls) {
          for (int axis = 0; axis < 3; ++axis) {
            if (key[axis] ? position[axis] < s.origin[axis] - tol :
                            position[axis] > s.origin[axis] + tol)
            {
              return {};
            }
          }
        }
      }
      continue;
    }
    const Curve &a = *index.curves.at(s.curve), &b = *index.curves.at(s.other_curve);
    if (f.outer.size() != 4 || a.kind != CurveKind::RationalQuadratic ||
        b.kind != CurveKind::RationalQuadratic || a.w != b.w || !near(a.w.x, 1) ||
        !near(a.w.y, std::sqrt(.5)) || !near(a.w.z, 1) || s.start < 0 || s.end > 1 ||
        !(s.end > s.start))
      return {};
    const std::array pa{s.reverse_first ? a.v : a.origin, a.u, s.reverse_first ? a.origin : a.v};
    const std::array pb{s.reverse_second ? b.v : b.origin, b.u, s.reverse_second ? b.origin : b.v};
    const int axis = coordinate_axis(pb[0] - pa[0]);
    if (axis < 0) {
      return {};
    }
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    const auto first_side = box_side(pa[0][axis], axis), second_side = box_side(pb[0][axis], axis);
    if (!first_side || !second_side || *first_side == *second_side) {
      return {};
    }
    for (int j = 0; j < 3; ++j) {
      if (pa[j][axis] != pa[0][axis] || pb[j][axis] != pb[0][axis] || !near(pa[j][u], pb[j][u]) ||
          !near(pa[j][v], pb[j][v]))
        return {};
    }
    const bool su = near(pa[1][u], box.high[u]), sv = near(pa[1][v], box.high[v]);
    if (!near(pa[1][u], su ? box.high[u] : box.low[u]) ||
        !near(pa[1][v], sv ? box.high[v] : box.low[v]))
      return {};
    const auto station = [&](Vec3 p, bool along_u) {
      return near(p[u], along_u ? pa[1][u] : (su ? high[u] : low[u])) &&
             near(p[v], along_u ? (sv ? high[v] : low[v]) : pa[1][v]);
    };
    if (!((station(pa[0], true) && station(pa[2], false)) ||
          (station(pa[2], true) && station(pa[0], false))))
      return {};
    const double mid = std::midpoint(s.start, s.end);
    Vec3 outward;
    outward[u] = su ? 1 : -1;
    outward[v] = sv ? 1 : -1;
    if (!(dot(outward, ruled_normal(s, a, b, mid, .5)) * f.orientation > 0)) {
      return {};
    }
    const double begin = std::min(pa[0][axis], pb[0][axis]);
    const double end = std::max(pa[0][axis], pb[0][axis]);
    if ((std::isfinite(box.band_low[axis]) && box.band_low[axis] != begin) ||
        (std::isfinite(box.band_high[axis]) && box.band_high[axis] != end))
    {
      return {};
    }
    box.band_low[axis] = begin;
    box.band_high[axis] = end;
    const Profiles profiles{s.curve, s.other_curve, s.reverse_first, s.reverse_second};
    auto &strip = strips[{axis, su, sv}];
    if (strip.spans.empty())
      strip.profiles = profiles;
    else if (strip.profiles != profiles)
      return {};
    strip.spans.emplace_back(s.start, s.end);
  }
  if (corners.size() != 8 || flat_faces.size() != 6 || strips.size() != 12) {
    return {};
  }
  for (const auto &[side, center] : corners) {
    for (int axis = 0; axis < 3; ++axis) {
      if (center[axis] != (side[axis] ? box.band_high[axis] : box.band_low[axis]))
        return {};
    }
  }
  for (auto &[_, strip] : strips) {
    std::ranges::sort(strip.spans);
    double last = 0;
    for (auto [a, b] : strip.spans) {
      if (a != last) {
        return {};
      }
      last = b;
    }
    if (last != 1) {
      return {};
    }
  }
  return RoundedBox{box, faces};
}

using Coordinate = std::array<double, 3>;
Coordinate coordinates(Vec3 p)
{
  return {p.x, p.y, p.z};
}

std::array<bool, 2> face_sides(const Index &index,
                               const Face &face,
                               int axis,
                               double station,
                               const std::set<Id> *on_seam = nullptr)
{
  std::array<bool, 2> sides{};
  for (const Coedge &use : face.outer) {
    const Edge &edge = *index.edges.at(use.edge);
    const Id start = edge.vertices[use.reversed];
    if (on_seam && on_seam->contains(start)) {
      continue;
    }
    const double position = index.vertices.at(start)->position[axis];
    sides[0] |= position < station;
    sides[1] |= position > station;
  }
  return sides;
}

struct Seam {
  std::map<Coordinate, Id> vertices;
  std::map<std::pair<Id, Id>, const Edge *> edges;
  std::vector<Id> faces;
};

std::optional<Seam> read_seam(
    const Index &index, const RoundedBox &box, int axis, double station, bool upper)
{
  Seam seam;
  std::set<Id> on_seam;
  std::map<Id, unsigned> incident;
  const double roundoff = 64 * std::numeric_limits<double>::epsilon() *
                          std::max(1.0, std::abs(station));
  for (Id id : box.faces) {
    for (const Coedge &use : index.faces.at(id)->outer) {
      const Edge &edge = *index.edges.at(use.edge);
      const Curve &curve = *index.curves.at(edge.curve);
      const bool transverse = curve.origin[axis] == station &&
                              ((curve.kind == CurveKind::Line && curve.u[axis] == 0) ||
                               (curve.kind == CurveKind::RationalQuadratic &&
                                curve.u[axis] == station && curve.v[axis] == station));
      if (!transverse || !incident.try_emplace(edge.id, 0).second) {
        continue;
      }
      // An evaluated arc vertex can round to either side of its plane.
      // Determine seam membership from the constant coordinate of the
      // curve, and leave the original vertex and its identity intact.
      for (Id vertex : edge.vertices) {
        Vec3 point = index.vertices.at(vertex)->position;
        if (std::abs(point[axis] - station) > roundoff) {
          return {};
        }
        point[axis] = station;
        const auto [location, added] = seam.vertices.emplace(coordinates(point), vertex);
        if (!added && location->second != vertex) {
          return {};
        }
        on_seam.insert(vertex);
      }
    }
  }
  for (Id id : box.faces) {
    const Face &face = *index.faces.at(id);
    const auto sides = face_sides(index, face, axis, station, &on_seam);
    if (sides[0] == sides[1]) {
      return {};
    }
    if (sides[upper]) {
      seam.faces.push_back(id);
    }
    for (const Coedge &use : face.outer) {
      const auto item = incident.find(use.edge);
      if (item != incident.end()) {
        item->second |= sides[0] ? 1u : 2u;
      }
    }
  }
  for (const auto &[id, uses] : incident) {
    const Edge &edge = *index.edges.at(id);
    if (uses != 3 ||
        !seam.edges.emplace(std::minmax(edge.vertices[0], edge.vertices[1]), &edge).second)
    {
      return {};
    }
  }
  if (seam.edges.empty())
    return {};
  return seam;
}

Curve moved_rim(Curve c, int axis, double station)
{
  c.origin[axis] = station;
  if (c.kind == CurveKind::RationalQuadratic)
    c.u[axis] = c.v[axis] = station;
  return c;
}

bool same_rim(const Index &index,
              const Edge &old,
              const Edge &shared,
              int axis,
              double station,
              bool reverse)
{
  const Curve a = moved_rim(*index.curves.at(old.curve), axis, station);
  const Curve &b = *index.curves.at(shared.curve);
  if (a.kind != b.kind)
    return false;
  if (a.kind == CurveKind::Line)
    return a.u[axis] == 0 && b.u[axis] == 0;
  if (a.kind != CurveKind::RationalQuadratic)
    return false;
  const bool flipped = reverse != ((old.start < old.end) != (shared.start < shared.end));
  if (!flipped)
    return a.origin == b.origin && a.u == b.u && a.v == b.v && a.w == b.w &&
           std::minmax(old.start, old.end) == std::minmax(shared.start, shared.end);
  return a.origin == b.v && a.u == b.u && a.v == b.origin && a.w == Vec3{b.w.z, b.w.y, b.w.x} &&
         1 - std::max(old.start, old.end) == std::min(shared.start, shared.end) &&
         1 - std::min(old.start, old.end) == std::max(shared.start, shared.end);
}

bool clip_at_seam(Model &out,
                  const Index &index,
                  const RoundedBox &box,
                  int axis,
                  double station,
                  bool upper,
                  const Seam &seam,
                  std::vector<Id> &chosen)
{
  if (out.next_id > std::numeric_limits<Id>::max() - 6 * box.faces.size()) {
    return false;
  }
  std::map<Id, Edge> shortened;
  std::set<Id> used_seam_edges;
  const auto point = [&](Id id) { return index.vertices.at(id)->position; };
  const auto kept = [&](Id id) { return (point(id)[axis] > station) == upper; };
  const auto rail = [&](const Edge &edge) -> const Edge * {
    if (auto f = shortened.find(edge.id); f != shortened.end())
      return &f->second;
    Vec3 a = point(edge.vertices[0]), b = point(edge.vertices[1]);
    if (index.curves.at(edge.curve)->kind != CurveKind::Line || coordinate_axis(b - a) != axis ||
        kept(edge.vertices[0]) == kept(edge.vertices[1]))
      return nullptr;
    const bool keep_first = kept(edge.vertices[0]);
    Vec3 cut = keep_first ? a : b;
    cut[axis] = station;
    const auto match = seam.vertices.find(coordinates(cut));
    if (match == seam.vertices.end())
      return nullptr;
    cut = point(match->second);
    auto ids = edge.vertices;
    ids[keep_first ? 1 : 0] = match->second;
    if (keep_first)
      b = cut;
    else
      a = cut;
    auto c = line(a, b);
    if (!c)
      return nullptr;
    c->id = out.next_id++;
    out.curves.push_back(*c);
    const Id id = out.next_id++;
    const Edge trim{id, c->id, ids, 0, 1};
    out.edges.push_back(trim);
    return &shortened.emplace(edge.id, trim).first->second;
  };
  for (Id id : box.faces) {
    Face f = *index.faces.at(id);
    const auto sides = face_sides(index, f, axis, station);
    if (!sides[upper])
      continue;
    if (!sides[!upper]) {
      chosen.push_back(id);
      continue;
    }
    Surface s = *index.surfaces.at(f.surface);
    if (f.outer.size() != 4 || (s.kind != SurfaceKind::Plane && s.kind != SurfaceKind::Ruled))
      return false;
    std::array<bool, 4> keep;
    for (int i = 0; i < 4; ++i) {
      const Coedge &use = f.outer[i];
      const Id start = index.edges.at(use.edge)->vertices[use.reversed];
      if (point(start)[axis] == station)
        return false;
      keep[i] = kept(start);
    }
    int discard = -1;
    for (int i = 0; i < 4; ++i) {
      if (!keep[i] && !keep[(i + 1) % 4])
        discard = i;
    }
    if (discard < 0 || !keep[(discard + 2) % 4] || !keep[(discard + 3) % 4])
      return false;
    const int pre = (discard + 3) % 4, post = (discard + 1) % 4, opposite = (discard + 2) % 4;
    const Edge *before = rail(*index.edges.at(f.outer[pre].edge));
    const Edge *after = rail(*index.edges.at(f.outer[post].edge));
    if (!before || !after)
      return false;
    const Id start = before->vertices[!f.outer[pre].reversed];
    const Id end = after->vertices[f.outer[post].reversed];
    const auto match = seam.edges.find(std::minmax(start, end));
    if (match == seam.edges.end() || !used_seam_edges.insert(match->second->id).second)
      return false;
    const Edge &shared = *match->second;
    const Edge &old = *index.edges.at(f.outer[opposite].edge);
    const bool reverse = shared.vertices[0] != start;
    // The cut traverses the opposite rim in the reverse direction.
    const bool opposite_rim_reversed = reverse == f.outer[opposite].reversed;
    if (!same_rim(index, old, shared, axis, station, opposite_rim_reversed))
      return false;
    f.outer[discard] = {shared.id, reverse};
    f.outer[pre].edge = before->id;
    f.outer[post].edge = after->id;
    if (s.kind == SurfaceKind::Ruled) {
      if (discard != 0 && discard != 2)
        return false;
      Id &replaced = discard == 0 ? s.curve : s.other_curve;
      Curve copied = moved_rim(*index.curves.at(replaced), axis, station);
      copied.id = out.next_id++;
      out.curves.push_back(copied);
      replaced = copied.id;
      s.id = out.next_id++;
      out.surfaces.push_back(s);
      f.surface = s.id;
    }
    *std::ranges::find(out.faces, id, &Face::id) = std::move(f);
    chosen.push_back(id);
  }
  return used_seam_edges.size() == seam.edges.size();
}
struct AlignedBoxes {
  RoundedBox first, second;
  int axis;
  bool second_above;
  double first_station, second_station;
};

std::optional<AlignedBoxes> aligned_boxes(const Index &index,
                                          std::span<const Id> first,
                                          std::span<const Id> second)
{
  const auto a = recognize(index, first);
  if (!a)
    return {};
  const auto b = recognize(index, second);
  if (!b)
    return {};
  const int axis = coordinate_axis(b->box.low - a->box.low);
  if (axis < 0 || coordinate_axis(b->box.high - a->box.high) != axis)
    return {};
  for (int transverse = 0; transverse < 3; ++transverse) {
    if (transverse != axis && (a->box.band_low[transverse] != b->box.band_low[transverse] ||
                               a->box.band_high[transverse] != b->box.band_high[transverse]))
      return {};
  }
  const Vec3 shift = b->box.low - a->box.low;
  const double roundoff = 64 * std::numeric_limits<double>::epsilon() *
                          std::max({1., length(a->box.high), length(b->box.high)});
  if (std::abs(a->box.radius - b->box.radius) > roundoff ||
      std::abs((b->box.high[axis] - a->box.high[axis]) - shift[axis]) > roundoff)
    return {};
  const bool second_above = shift[axis] > 0;
  const double first_station = second_above ? a->box.band_high[axis] : a->box.band_low[axis];
  const double second_station = second_above ? b->box.band_low[axis] : b->box.band_high[axis];
  if (!(a->box.band_low[axis] < second_station && second_station < a->box.band_high[axis]) ||
      !(b->box.band_low[axis] < first_station && first_station < b->box.band_high[axis]))
  {
    return {};
  }
  return AlignedBoxes{*a, *b, axis, second_above, first_station, second_station};
}
}  // namespace

std::optional<Model> boolean_aligned_rounded_boxes(const Model &source,
                                                   std::span<const Id> first,
                                                   std::span<const Id> second,
                                                   BooleanOperation operation)
{
  if (first.size() < 26 || second.size() < 26) {
    return {};
  }
  const Index index(source);
  const auto pair = aligned_boxes(index, first, second);
  if (!pair) {
    return {};
  }
  const RoundedBox &a = pair->first, &b = pair->second;
  const int axis = pair->axis;
  const bool second_above = pair->second_above;
  const double station = pair->second_station;
  // At the start of the shifted box's straight band, both solids have the
  // same section. Before it the left box contains the right box's sections;
  // afterwards the inclusion reverses. Subtract keeps the target's outer end
  // and the corresponding end of the cutter with its orientation reversed.
  const bool a_upper = operation == BooleanOperation::Intersect ? second_above : !second_above;
  const bool b_upper = operation == BooleanOperation::Subtract ? a_upper : !a_upper;
  const auto seam = read_seam(index, b, axis, station, b_upper);
  if (!seam)
    return {};
  Model work = source;
  work.affine_source.reset();
  auto kept = seam->faces;
  if (operation == BooleanOperation::Subtract) {
    for (Id id : kept) {
      auto f = std::ranges::find(work.faces, id, &Face::id);
      f->orientation = -f->orientation;
    }
  }
  if (!clip_at_seam(work, index, a, axis, station, a_upper, *seam, kept)) {
    return {};
  }
  auto result = assemble_native_faces(work, kept, true);
  if (!result || result->shells.size() != 1)
    return {};
  return std::move(result->model);
}
std::optional<Model> section_aligned_rounded_boxes(const Model &source,
                                                   std::span<const Id> first,
                                                   std::span<const Id> second)
{
  if (first.size() < 26 || second.size() < 26) {
    return {};
  }
  const Index index(source);
  const auto pair = aligned_boxes(index, first, second);
  if (!pair) {
    return {};
  }
  const auto a = assemble_native_faces(source, first, true);
  const auto b = assemble_native_faces(source, second, true);
  if (!a || !b || a->shells.size() != 1 || b->shells.size() != 1) {
    return {};
  }

  // The common side patches extend between the two extreme stations of
  // their overlap. Emit their perimeter rings, retaining the authored arcs.
  const auto first_seam = read_seam(index, pair->first, pair->axis, pair->first_station, false);
  const auto second_seam = read_seam(index, pair->second, pair->axis, pair->second_station, false);
  if (!first_seam || !second_seam) {
    return {};
  }
  Model work = source;
  std::vector<Id> clipped;
  if (!clip_at_seam(work,
                    index,
                    pair->second,
                    pair->axis,
                    pair->first_station,
                    false,
                    *first_seam,
                    clipped) ||
      !clip_at_seam(work,
                    index,
                    pair->first,
                    pair->axis,
                    pair->second_station,
                    false,
                    *second_seam,
                    clipped))
  {
    return {};
  }

  Model wire;
  wire.next_id = source.next_id;
  std::set<Id> vertices, curves;
  for (const Seam *seam : {&*first_seam, &*second_seam}) {
    for (const auto &[_, edge] : seam->edges) {
      wire.edges.push_back(*edge);
      if (curves.insert(edge->curve).second) {
        wire.curves.push_back(*index.curves.at(edge->curve));
      }
      for (Id id : edge->vertices) {
        if (vertices.insert(id).second) {
          wire.vertices.push_back(*index.vertices.at(id));
        }
      }
    }
  }
  return validate_source(wire) ? std::optional(std::move(wire)) : std::nullopt;
}

}  // namespace blender::solid::detail
