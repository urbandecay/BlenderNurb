/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_uv_arrangement.hh"
#include "SOL_spline.hh"
#include "line_plane_root.hh"
#include "native_endpoint_jet.hh"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {
bool flat(const Curve &c)
{
  if (c.kind == CurveKind::BSpline) {
    return c.spline && std::all_of(c.spline->poles.begin(), c.spline->poles.end(),
                                  [](Vec3 p) { return p.z == 0; });
  }
  if (c.origin.z != 0 || c.u.z != 0)
    return false;
  if (c.kind != CurveKind::Line && c.v.z != 0)
    return false;
  return c.kind != CurveKind::Cubic || c.w.z == 0;
}
struct Halfedge {
  size_t arc = 0;
  Id from = 0, to = 0;
  Vec3 direction;
  double angle = 0;
};

std::optional<detail::NativeEndpointJet> straight_spline_ray(
    const Curve &curve, double parameter, double sense, Vec3 position) try
{
  if (curve.kind != CurveKind::BSpline || !curve.spline || curve.spline->degree != 1 ||
      curve.spline->poles.size() != 2 ||
      !detail::exact_rational_point(curve, parameter, position, []() {}))
  {
    return {};
  }
  const Vec3 first = curve.spline->poles[0], last = curve.spline->poles[1];
  const Vec3 direction = last - first;
  for (int axis = 0; axis < 3; ++axis) {
    if (detail::exact::product_sum_sign({{direction[axis]}, {first[axis]}, {-last[axis]}}) != 0) {
      return {};
    }
  }
  // Parameter speed can vary with the weights, but the curve leaves the
  // vertex along this straight ray with zero curvature.
  return detail::NativeEndpointJet{position, {}, direction * sense, {}, 0};
}
catch (const std::runtime_error &) {
  return {};
}

std::optional<int> line_conic_tangent_order(const UVArc &line,
                                            bool at_end,
                                            const detail::NativeEndpointJet &line_jet,
                                            const detail::NativeEndpointJet &conic_jet,
                                            Vec3 vertex,
                                            double tolerance)
{
  const Vec3 contact = conic_jet.origin + conic_jet.offset * conic_jet.parameter;
  if (!detail::same_jet_point(conic_jet, {contact, {}, {}, {}}) ||
      length(contact - vertex) > tolerance / 16)
  {
    return {};
  }
  // The exact conic contact must lie on the original line and its parameter
  // must round to the stored end or an adjacent double. Coordinates that are
  // merely close, or two distinct graph vertices, cannot supply a tangent.
  const double t = at_end ? line.end : line.start;
  const double low = std::nextafter(t, -INFINITY), high = std::nextafter(t, INFINITY);
  const Edge bracket{0, 0, {}, std::nextafter(low, -INFINITY), std::nextafter(high, INFINITY)};
  const auto root = detail::exact_line_point_parameter(line.curve, bracket, contact, tolerance);
  if (!root || root->parameter < low || root->parameter > high) {
    return {};
  }
  detail::NativeEndpointJet anchored = line_jet;
  anchored.origin = conic_jet.origin;
  anchored.offset = conic_jet.offset;
  anchored.parameter = conic_jet.parameter;
  return detail::planar_jet_order(anchored, conic_jet);
}

std::optional<int> line_spline_span_tangent_order(const detail::NativeEndpointJet &line,
                                                  const RationalBSplineCurve &spline,
                                                  double start,
                                                  double end,
                                                  Vec3 position) try
{
  if (!detail::same_jet_point(line, {position, {}, {}, {}})) {
    return {};
  }
  const auto first = spline.knots.begin() + spline.degree;
  const auto last = spline.knots.begin() + spline.poles.size() + 1;
  const bool reverse = end < start;
  const auto next = reverse ? std::lower_bound(first, last, start) :
                              std::upper_bound(first, last, start);
  if ((reverse && next == first) || (!reverse && next == last)) {
    return {};
  }
  const double tip = reverse ? std::max(end, *std::prev(next)) : std::min(end, *next);
  auto controls = detail::exact_curve_interval_controls(
      spline, std::min(start, tip), std::max(start, tip), [] {});
  if (controls.size() < 3) {
    return {};
  }
  if (reverse) {
    std::reverse(controls.begin(), controls.end());
  }
  // Use the outgoing span, including when the trim starts on an internal
  // knot. Positive weights preserve the side of its homogeneous controls.
  using detail::exact::Expansion;
  using detail::exact::accumulate_scaled;
  for (size_t i = 0; i < controls.size(); ++i) {
    auto &p = controls[i];
    if (!accumulate_scaled(p[0], p[3], -position.x) ||
        !accumulate_scaled(p[1], p[3], -position.y))
    {
      return {};
    }
    if (i == 0) {
      if (p[0].back() != 0 || p[1].back() != 0) {
        return {};
      }
      continue;
    }
    Expansion cross{0};
    if (!accumulate_scaled(cross, p[1], line.direction.x) ||
        !accumulate_scaled(cross, p[0], -line.direction.y))
    {
      return {};
    }
    if (i == 1) {
      Expansion forward{0};
      if (cross.back() != 0 || !accumulate_scaled(forward, p[0], line.direction.x) ||
          !accumulate_scaled(forward, p[1], line.direction.y) || forward.back() <= 0)
      {
        return {};
      }
    }
    else if (cross.back() != 0) {
      return cross.back() > 0 ? -1 : 1;
    }
  }
  return {};
}
catch (const std::runtime_error &) {
  return {};
}

std::optional<int> line_spline_tangent_order(const detail::NativeEndpointJet &line,
                                             const UVArc &arc,
                                             const bool from_end,
                                             Vec3 position)
{
  if (arc.curve.kind != CurveKind::BSpline || !arc.curve.spline) {
    return {};
  }
  const auto &spline = *arc.curve.spline;
  const size_t count = spline.poles.size();
  const size_t degree = spline.degree;
  const double start = from_end ? arc.end : arc.start;
  const double end = from_end ? arc.start : arc.end;
  const bool reverse = end < start;
  // Source validation guarantees increasing active spans and positive weights.
  // The original controls give the departure order at a clamped end.
  // Interior trim endpoints need the controls of their active outgoing span.
  for (size_t i = 0; i <= degree; ++i) {
    if (spline.knots[reverse ? spline.knots.size() - 1 - i : i] != start) {
      return line_spline_span_tangent_order(line, spline, start, end, position);
    }
  }
  const auto pole = [&](const size_t i) { return spline.poles[reverse ? count - 1 - i : i]; };
  const Vec3 p = pole(0), q = pole(1), d = line.direction;
  if (!detail::same_jet_point(line, {p, {}, {}, {}})) {
    return {};
  }
  using detail::exact::product_sum_sign;
  const auto side = [&](const Vec3 v) {
    return product_sum_sign({{d.x, v.y}, {-d.x, p.y}, {-d.y, v.x}, {d.y, p.x}});
  };
  const auto forward = product_sum_sign({{d.x, q.x}, {-d.x, p.x}, {d.y, q.y}, {-d.y, p.y}});
  if (side(q) != 0 || !forward || *forward <= 0) {
    return {};
  }
  // On the first span of a clamped spline the i-th basis function vanishes
  // to order i. The first pole off the line decides the side of departure.
  for (size_t i = 2; i <= degree; ++i) {
    const auto departure = side(pole(i));
    if (!departure) {
      return {};
    }
    if (*departure != 0) {
      return -*departure;
    }
  }
  return {};
}

struct UncertainTangency {};
}  // namespace

UVArrangement build_uv_cycles(std::span<const UVVertex> vertices,
                              std::span<const UVArc> arcs,
                              double tolerance,
                              double angular,
                              size_t max_arcs) try
{
  auto fail = [](UVArrangementStatus status, const char *message) {
    return UVArrangement{status, {}, message};
  };
  if (!std::isfinite(tolerance) || tolerance < 0 || !std::isfinite(angular) ||
      angular <= 0 || angular >= 1 || max_arcs == 0 || max_arcs > 1000000)
    return fail(UVArrangementStatus::InvalidInput, "Invalid UV arrangement policy");
  if (arcs.size() > max_arcs || vertices.size() > 2 * max_arcs)
    return fail(UVArrangementStatus::Limit, "UV arrangement exceeds its graph budget");
  if (arcs.empty()) {
    if (!vertices.empty())
      return fail(UVArrangementStatus::InvalidInput, "UV graph contains unused vertices");
    return {UVArrangementStatus::Success, {}, {}};
  }
  std::map<Id, Vec3> positions;
  std::map<Id, std::vector<size_t>> outgoing;
  for (const auto &v : vertices) {
    if (!v.id || !std::isfinite(v.position[0]) || !std::isfinite(v.position[1]) ||
        !positions.emplace(v.id, Vec3{v.position[0], v.position[1], 0}).second)
      return fail(UVArrangementStatus::InvalidInput, "Invalid or repeated UV vertex identity");
    outgoing.emplace(v.id, std::vector<size_t>{});
  }
  std::set<Id> arc_ids;
  std::vector<Halfedge> halves;
  halves.reserve(2 * arcs.size());
  for (size_t i = 0; i < arcs.size(); ++i) {
    const auto &arc = arcs[i];
    if (!arc.id || !arc_ids.insert(arc.id).second || !positions.contains(arc.first) ||
        !positions.contains(arc.last) || !flat(arc.curve))
      return fail(UVArrangementStatus::InvalidInput, "Invalid UV arc, support or endpoint identity");
    // Use native source validation for curve data and domains without imposing the
    // stricter source endpoint roundoff policy on explicitly joined UV graph vertices.
    Model check;
    check.next_id = 5;
    Curve support = arc.curve;
    support.id = 1;
    check.curves.push_back(support);
    const Vec3 start = evaluate(support, arc.start), end = evaluate(support, arc.end);
    check.vertices = {{2, start}, {3, end}};
    check.edges = {{4, 1, {2, 3}, arc.start, arc.end}};
    if (!validate_source(check) || length(start - positions.at(arc.first)) > tolerance ||
        length(end - positions.at(arc.last)) > tolerance)
      return fail(UVArrangementStatus::InvalidInput, "UV arc endpoints disagree with its native trim");
    const double sense = arc.end > arc.start ? 1 : -1;
    for (int side = 0; side < 2; ++side) {
      const double parameter = side == 0 ? arc.start : arc.end, outgoing_sense = side == 0 ? sense : -sense;
      // Splines need the exact derivative proof only when sorting a tangent fan.
      const auto jet = support.kind == CurveKind::BSpline ?
                           std::nullopt :
                           detail::native_endpoint_jet(support, parameter, outgoing_sense);
      Vec3 direction = jet ? jet->direction : tangent(support,parameter)*outgoing_sense;
      const double magnitude = length(direction);
      if (!(magnitude > 0) || !std::isfinite(magnitude) || direction.z != 0)
        return fail(UVArrangementStatus::Uncertain, "UV arc has a singular endpoint direction");
      direction = direction / magnitude;
      const Id from = side == 0 ? arc.first : arc.last;
      const Id to = side == 0 ? arc.last : arc.first;
      outgoing.at(from).push_back(halves.size());
      halves.push_back({i, from, to, direction, std::atan2(direction.y == 0 ? 0 : direction.y, direction.x)});
    }
  }
  std::vector<size_t> slot(halves.size());
  for (auto &[vertex, list] : outgoing) {
    if (list.empty())
      return fail(UVArrangementStatus::InvalidInput, "UV graph contains unused vertices");
    std::sort(list.begin(), list.end(), [&](size_t a, size_t b) {
      return halves[a].angle < halves[b].angle;
    });
    auto nearby = [&](size_t a,size_t b) {
      const Vec3 x = halves[a].direction,y = halves[b].direction;
      return dot(x,y) > 0 && std::abs(cross(x,y).z) <= angular;
    };
    // Start after an angular gap so one tangent fan cannot straddle +/-pi.
    if (list.size() > 1) for (size_t i = 0; i < list.size(); ++i) {
      if (!nearby(list[i],list[(i+1)%list.size()])) {
        std::rotate(list.begin(),list.begin()+(i+1)%list.size(),list.end()); break;
      }
    }
    for (size_t first = 0; first < list.size();) {
      size_t last = first+1;
      while (last < list.size() && nearby(list[last-1],list[last])) ++last;
      if (last-first > 1) {
        std::map<size_t, std::optional<detail::NativeEndpointJet>> jets;
        std::set<size_t> straight;
        const Vec3 position = positions.at(vertex);
        for (size_t i = first; i < last; ++i) {
          const size_t h = list[i];
          const UVArc &arc = arcs[halves[h].arc];
          const double sense = arc.end > arc.start ? 1 : -1;
          const double parameter = h & 1 ? arc.end : arc.start;
          const double direction = h & 1 ? -sense : sense;
          auto jet = detail::native_endpoint_jet(arc.curve, parameter, direction);
          if (arc.curve.kind == CurveKind::Line) {
            straight.insert(h);
          }
          else if (!jet) {
            jet = straight_spline_ray(arc.curve, parameter, direction, position);
            if (jet) {
              straight.insert(h);
            }
          }
          if (jet && arc.curve.kind == CurveKind::Line &&
              detail::matches_rounded_line_endpoint(arc.curve, position, parameter, tolerance))
          {
            // Keep the native direction and use the exact graph vertex as
            // the origin of a line whose trim parameter had to round.
            jet->origin = position;
            jet->offset = {};
            jet->parameter = 0;
          }
          jets.emplace(h, std::move(jet));
        }
        const auto order = [&](const size_t a, const size_t b) -> std::optional<int> {
          if (a == b) {
            return 0;
          }
          const auto &jet_a = jets.at(a), &jet_b = jets.at(b);
          if (jet_a && jet_b) {
            if (const auto bend = detail::planar_jet_order(*jet_a, *jet_b); bend && *bend != 0) {
              return bend;
            }
          }
          const UVArc &arc_a = arcs[halves[a].arc], &arc_b = arcs[halves[b].arc];
          if (jet_a && jet_b) {
            if (arc_a.curve.kind == CurveKind::Line && arc_b.curve.kind == CurveKind::Conic) {
              return line_conic_tangent_order(arc_a, a & 1, *jet_a, *jet_b, position, tolerance);
            }
            if (arc_b.curve.kind == CurveKind::Line && arc_a.curve.kind == CurveKind::Conic) {
              if (const auto bend = line_conic_tangent_order(
                      arc_b, b & 1, *jet_b, *jet_a, position, tolerance))
              {
                return -*bend;
              }
            }
          }
          if (jet_a && straight.contains(a)) {
            return line_spline_tangent_order(*jet_a, arc_b, b & 1, position);
          }
          if (jet_b && straight.contains(b)) {
            if (const auto bend = line_spline_tangent_order(*jet_b, arc_a, a & 1, position)) {
              return -*bend;
            }
          }
          return {};
        };
        // A chain of numerically close directions need not share one tangent.
        for (size_t i = first + 1; i < last; ++i) {
          if (!order(list[first], list[i])) {
            throw UncertainTangency{};
          }
        }
        std::sort(list.begin() + first, list.begin() + last, [&](size_t a, size_t b) {
          const auto relative = order(a, b);
          if (!relative) {
            throw UncertainTangency{};
          }
          return *relative < 0;
        });
        for (size_t i = first+1; i < last; ++i) {
          const auto relative = order(list[i - 1], list[i]);
          if (!relative || *relative >= 0) {
            throw UncertainTangency{};
          }
        }
      }
      first = last;
    }
    for (size_t i = 0; i < list.size(); ++i) slot[list[i]] = i;
  }
  std::vector<size_t> next(halves.size());
  for (size_t h = 0; h < halves.size(); ++h) {
    const auto &list = outgoing.at(halves[h].to);
    const size_t reverse_slot = slot[h ^ 1];
    // Clockwise neighbor of the incoming edge's twin follows the region on the left.
    next[h] = list[(reverse_slot + list.size() - 1) % list.size()];
  }
  UVArrangement result{UVArrangementStatus::Success, {}, {}};
  std::vector<bool> visited(halves.size(), false);
  for (size_t start = 0; start < halves.size(); ++start) {
    if (visited[start])
      continue;
    std::vector<UVArcUse> cycle;
    size_t h = start;
    do {
      if (visited[h])
        return fail(UVArrangementStatus::Failed, "UV boundary walk did not close consistently");
      visited[h] = true;
      cycle.push_back({arcs[halves[h].arc].id, bool(h & 1)});
      h = next[h];
    } while (h != start);
    result.cycles.push_back(std::move(cycle));
  }
  return result;
}
catch (const UncertainTangency &) {
  return {UVArrangementStatus::Uncertain, {}, "UV graph has unresolved coincident outgoing tangents"};
}
catch (const std::exception &e) {
  return {UVArrangementStatus::Failed, {}, e.what()};
}
}  // namespace blender::solid
