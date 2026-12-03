/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_face_regions.hh"
#include "regular_surface_cuts.hh"
#include "SOL_boolean.hh"
#include "SOL_coplanar.hh"
#include "SOL_classify.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_surface_search.hh"
#include "boundary_interface.hh"
#include "id_index.hh"
#include "exact_predicates.hh"
#include "line_plane_root.hh"
#include "native_endpoint_jet.hh"
#include "boundary_root_identity.hh"
#include "quadric_factor.hh"
#include "reused_boundary_roots.hh"
#include "spline_identity.hh"
#include "spline_plane_face.hh"
#include "spline_sweep.hh"
#include "straight_trim_crossing.hh"

#include "BLI_threads.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <type_traits>

namespace blender::solid {
namespace {
struct Failure { BoundaryPlaneStatus status; std::string message; };

bool same_exact_boundary_endpoint(const Model &source,
                                  const IntersectionEvent &a,
                                  const IntersectionEvent &b,
                                  const Surface &first,
                                  const Surface &second,
                                  double tolerance,
                                  auto &&visit)
{
  const Vec3 point = a.position;
  if (point != b.position) {
    return false;
  }
  const auto line_hits = [&](const IntersectionEvent &event) {
    return !event.attachments.empty() && std::ranges::all_of(event.attachments, [&](const auto &hit) {
      return curve(source, edge(source, hit.edge)->curve)->kind == CurveKind::Line;
    });
  };
  const bool a_lines = line_hits(a), b_lines = line_hits(b);
  const bool both_lines = a_lines && b_lines;
  const auto at_original_vertex = [&](const IntersectionEvent &event) {
    return event.vertex && !event.attachments.empty() &&
           std::ranges::all_of(event.attachments, [&](const auto &hit) {
             visit();
             const Edge &rim = *edge(source, hit.edge);
             return (hit.parameter == rim.start && event.vertex == rim.vertices[0]) ||
                    (hit.parameter == rim.end && event.vertex == rim.vertices[1]);
           });
  };
  const bool line_at_vertex = a_lines != b_lines && at_original_vertex(a_lines ? b : a);
  const auto has_spline = [&](const IntersectionEvent &event, bool straight_only = false) {
    return std::any_of(event.attachments.begin(), event.attachments.end(), [&](const auto &hit) {
      const Curve &c = *curve(source, edge(source, hit.edge)->curve);
      return c.kind == CurveKind::BSpline &&
             (!straight_only || (c.spline->degree == 1 && c.spline->poles.size() == 2));
    });
  };
  // An authored vertex can establish a mixed junction if every incident
  // trim certifies its exact point. Curved interior contacts still need a
  // separate root proof.
  if (!both_lines && !line_at_vertex && !(has_spline(a) && has_spline(b)) && !has_spline(a, true) &&
      !has_spline(b, true))
  {
    return false;
  }
  for (const IntersectionEvent *event : {&a, &b}) {
    if (event->vertex && vertex(source, event->vertex)->position != point) {
      return false;
    }
    for (const auto &hit : event->attachments) {
      visit();
      const Edge &e = *edge(source, hit.edge);
      const Curve &c = *curve(source, e.curve);
      if (hit.rounded_line_point) {
        if ((!both_lines && !line_at_vertex) || c.kind != CurveKind::Line ||
            hit.rounded_line_spline || hit.rounded_line_conic || hit.crossing_line ||
            detail::rounded_line_point_parameter(c, e, point, tolerance) != hit.parameter)
        {
          return false;
        }
        continue;
      }
      if (!detail::exact_curve_point(c, hit.parameter, point, visit)) {
        return false;
      }
    }
  }
  Curve probe;
  probe.origin = point;
  visit();
  return detail::exact::line_plane_sign(first, probe, 0) == 0 &&
         detail::exact::line_plane_sign(second, probe, 0) == 0;
}

template<typename Visit>
void certify_shared_rounded_line_hits(const Model &source,
                                      std::vector<IntersectionEvent> &events,
                                      const std::vector<std::array<Id, 2>> &supports,
                                      double tolerance,
                                      Visit &&visit)
{
  std::set<std::pair<Id, double>> rounded;
  for (const IntersectionEvent &event : events) {
    for (const EdgeIntersectionParameter &attachment : event.attachments) {
      visit();
      if (attachment.rounded_line_point) {
        rounded.emplace(attachment.edge, attachment.parameter);
      }
    }
  }
  if (rounded.empty()) {
    return;
  }
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Surface> surfaces(source.surfaces);
  for (size_t i = 0; i < events.size(); ++i) {
    auto &event = events[i];
    const Surface &a = *surfaces.at(supports[i][0]);
    const Surface &b = *surfaces.at(supports[i][1]);
    if (a.kind != SurfaceKind::Plane || b.kind != SurfaceKind::Plane) {
      continue;
    }
    for (auto &attachment : event.attachments) {
      visit();
      if (attachment.rounded_line_point ||
          !rounded.contains({attachment.edge, attachment.parameter}))
      {
        continue;
      }
      const Edge &e = *edges.at(attachment.edge);
      const Curve &line = *curves.at(e.curve);
      Curve point;
      point.origin = event.position;
      point.u = line.u;
      // Prove the original line's unique meeting point with the two planes
      // independently. The shared rounded key only selects a proof candidate.
      if (detail::exact::line_plane_sign(a, point, 0) != 0 ||
          detail::exact::line_plane_sign(b, point, 0) != 0 ||
          detail::rounded_line_point_parameter(line, e, event.position, tolerance) !=
              attachment.parameter)
      {
        continue;
      }
      const auto transverse_a = detail::exact::line_plane_sign(a, point, 1);
      const auto transverse_b = detail::exact::line_plane_sign(b, point, 1);
      if ((transverse_a && *transverse_a != 0) || (transverse_b && *transverse_b != 0)) {
        attachment.rounded_line_point = true;
      }
    }
  }
}

/** Other face pairs may already refer to both trims of a paired crossing.
 * Prove that those reports name the same root before reconciling their keys. */
void certify_paired_line_reports(const Model &source,
                                std::span<IntersectionEvent> events,
                                double tolerance,
                                const auto &visit)
{
  std::set<std::array<Id, 2>> paired;
  const auto key = [](const IntersectionEvent &event) {
    const auto [first, second] = std::minmax(event.attachments[0].edge,
                                           event.attachments[1].edge);
    return std::array{first, second};
  };
  for (const auto &event : events) {
    visit();
    if (event.attachments.size() == 2 && event.attachments[0].crossing_line &&
        event.attachments[1].crossing_line)
    {
      paired.insert(key(event));
    }
  }
  if (paired.empty()) {
    return;
  }
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  for (auto &event : events) {
    visit();
    if (event.vertex || event.attachments.size() != 2 || !paired.contains(key(event)) ||
        std::ranges::any_of(event.attachments, [](const EdgeIntersectionParameter &hit) {
          return hit.crossing_line || hit.rounded_spline_root || hit.rounded_line_conic ||
                 hit.rounded_line_spline;
        }))
    {
      continue;
    }
    auto &a = event.attachments[0], &b = event.attachments[1];
    const Edge &first = *edges.at(a.edge), &second = *edges.at(b.edge);
    const auto root = detail::certify_straight_trim_crossing(
        *curves.at(first.curve), first, *curves.at(second.curve), second, tolerance);
    if (!root || a.parameter != root->parameters[0] || b.parameter != root->parameters[1] ||
        length(event.position - root->position) > tolerance / 4)
    {
      continue;
    }
    event.position = root->position;
    a.rounded_line_point = b.rounded_line_point = true;
    a.crossing_line = b.edge;
    b.crossing_line = a.edge;
  }
}

/** Neighboring planar faces can report the same spline crossing in two
 * different charts. Reuse a represented line point only when both cuts
 * follow the same native spline chart and the original rim has one root
 * in their common enclosure. */
void reconcile_spline_crossings_on_planar_rims(const Model &source,
                                              std::vector<IntersectionEvent> &events,
                                              std::span<IntersectionCurve> cuts,
                                              std::span<const std::array<Id, 2>> supports,
                                              double tolerance,
                                              size_t &map_visits,
                                              const auto &visit)
{
  const IdIndex<Surface> surfaces(source.surfaces);
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  struct Report {
    size_t index;
    Id plane, spline;
  };
  std::vector<Report> candidates;
  for (size_t i = 0; i < events.size(); ++i) {
    visit();
    const auto &event = events[i];
    if (event.vertex || event.attachments.size() != 1) {
      continue;
    }
    const auto &hit = event.attachments.front();
    const Surface *plane = surfaces.at(supports[i][0]), *spline = surfaces.at(supports[i][1]);
    if (plane->kind == SurfaceKind::BSpline) {
      std::swap(plane, spline);
    }
    if (plane->kind == SurfaceKind::Plane && spline->kind == SurfaceKind::BSpline &&
        curves.at(edges.at(hit.edge)->curve)->kind == CurveKind::Line)
    {
      candidates.push_back({i, plane->id, spline->id});
    }
  }
  if (candidates.size() < 2) {
    return;
  }
  std::map<Id, std::pair<IntersectionCurve *, bool>> endpoints;
  for (auto &cut : cuts) {
    visit();
    for (bool first : {true, false}) {
      const Id event = first ? cut.first_event : cut.last_event;
      const auto [found, new_endpoint] = endpoints.try_emplace(event, &cut, first);
      if (!new_endpoint) {
        found->second.first = nullptr;
      }
    }
  }
  const auto contact = [&](const Report &report, Id rim) -> std::optional<std::pair<Id, Vec3>> {
    const auto found = endpoints.find(events[report.index].id);
    if (found == endpoints.end() || !found->second.first) {
      return {};
    }
    const auto &[cut, first] = found->second;
    if (cut->uses.size() != 2) {
      return {};
    }
    const IntersectionCurveUse *spline_use = &cut->uses[0], *plane_use = &cut->uses[1];
    if (faces.at(spline_use->face)->surface == report.plane) {
      std::swap(spline_use, plane_use);
    }
    const Face &plane = *faces.at(plane_use->face);
    const auto owns = [&](const auto &loop) {
      return std::ranges::any_of(loop, [&](const Coedge &use) {
        visit();
        return use.edge == rim;
      });
    };
    if (plane.surface != report.plane || faces.at(spline_use->face)->surface != report.spline ||
        !spline_use->parameter_curve || (!owns(plane.outer) && !std::ranges::any_of(plane.holes, owns)))
    {
      return {};
    }
    return std::pair{spline_use->face,
                     evaluate(*spline_use->parameter_curve, first ? cut->start : cut->end)};
  };
  // Group by the exact shared spline chart point. The native line parameter
  // can round to either end of the adjacent-double bracket.
  std::map<std::tuple<Id, Id, double, double>, std::vector<Report>> reports;
  std::map<std::tuple<Id, Id, double, double, double>, std::vector<std::pair<Report, Vec3>>>
      coincident_positions;
  for (const auto &candidate : candidates) {
    visit();
    const Id rim = events[candidate.index].attachments.front().edge;
    if (const auto point = contact(candidate, rim)) {
      const auto &[face, uv] = *point;
      if (std::isfinite(uv.x) && std::isfinite(uv.y) && uv.z == 0) {
        reports[{rim, face, uv.x, uv.y}].push_back(candidate);
        const Vec3 p = events[candidate.index].position;
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
          coincident_positions[{rim, face, p.x, p.y, p.z}].push_back({candidate, uv});
        }
      }
    }
  }
  const auto plain_line_hit = [](const EdgeIntersectionParameter &hit) {
    return !hit.tangent_quadric && !hit.rounded_line_point && !hit.crossing_line &&
           !hit.rounded_line_spline && !hit.rounded_line_conic && !hit.rounded_spline_root;
  };
  const auto witnessed_line_hit = [](const EdgeIntersectionParameter &hit) {
    return hit.rounded_line_point && hit.rounded_line_spline && !hit.crossing_line &&
           !hit.tangent_quadric && !hit.rounded_line_conic && !hit.rounded_spline_root;
  };
  const auto plane_contains_rim = [&](Id plane_id, const Curve &line, const Edge &rim) {
    const Surface &plane = *surfaces.at(plane_id);
    return detail::exact::line_plane_sign(plane, line, rim.start) == 0 &&
           detail::exact::line_plane_sign(plane, line, rim.end) == 0;
  };
  for (const auto &[key, group] : reports) {
    visit();
    if (group.size() != 2 || group[0].plane == group[1].plane) {
      continue;
    }
    const auto &a = group[0], &b = group[1];
    const auto &hit_a = events[a.index].attachments.front();
    const auto &hit_b = events[b.index].attachments.front();
    if (hit_a.rounded_line_point == hit_b.rounded_line_point) {
      continue;
    }
    const auto &plain_hit = hit_a.rounded_line_point ? hit_b : hit_a;
    const auto &anchor_hit = hit_a.rounded_line_point ? hit_a : hit_b;
    const bool has_witness = witnessed_line_hit(anchor_hit);
    if (!plain_line_hit(plain_hit) ||
        (!has_witness && (anchor_hit.tangent_quadric || anchor_hit.crossing_line ||
                          anchor_hit.rounded_line_spline || anchor_hit.rounded_line_conic ||
                          anchor_hit.rounded_spline_root)))
    {
      continue;
    }
    const auto [first, last] = std::minmax(hit_a.parameter, hit_b.parameter);
    if (std::nextafter(first, INFINITY) < last) {
      continue;
    }
    const SurfaceUV uv{std::get<2>(key), std::get<3>(key)};
    const Edge &rim = *edges.at(std::get<0>(key));
    const Curve &line = *curves.at(rim.curve);
    const Surface &spline = *surfaces.at(a.spline);
    const auto domain = spline_domain(*spline.spline);
    const auto [low, high] = std::minmax(rim.start, rim.end);
    const double epsilon = 128 * std::numeric_limits<double>::epsilon();
    const double padding = epsilon * std::max({1., std::abs(first), std::abs(last), high - low});
    if (!domain || !(low < first - padding && last + padding < high)) {
      continue;
    }
    auto &ordinary = events[hit_a.rounded_line_point ? b.index : a.index];
    const auto &anchor = events[hit_a.rounded_line_point ? a.index : b.index];
    // A spline witness can reconstruct the line point more accurately than
    // evaluating its rounded parameter. The two world positions can differ
    // even though both reports reach the same exact point in the spline chart.
    const bool proved_anchor = has_witness ?
        plane_contains_rim(a.plane, line, rim) && plane_contains_rim(b.plane, line, rim) :
        detail::rounded_line_point_parameter(line, rim, anchor.position, tolerance) ==
            anchor_hit.parameter;
    if (ordinary.position != evaluate(line, ordinary.attachments.front().parameter) ||
        length(ordinary.position - anchor.position) > tolerance / 16 ||
        !proved_anchor)
    {
      continue;
    }
    SurfaceDomain neighborhood;
    for (int axis = 0; axis < 2; ++axis) {
      const auto &limit = (*domain)[axis];
      const double cover = epsilon * std::max({1., std::abs(uv[axis]), limit.max - limit.min});
      neighborhood.min[axis] = std::max(limit.min, uv[axis] - cover);
      neighborhood.max[axis] = std::min(limit.max, uv[axis] + cover);
    }
    const auto root = bound_curve_surface_root(line, {first - padding, last + padding},
                                               {spline, neighborhood});
    if (root) {
      ordinary.position = anchor.position;
      ordinary.attachments.front() = anchor.attachments.front();
    }
  }
  // Neighboring sections can round the trim parameter or UV differently,
  // including when one of them has a witness for its rounded line split.
  // Coincident positions select candidates only.
  for (const auto &[key, group] : coincident_positions) {
    visit();
    if (!map_visits || group.size() != 2 || group[0].first.plane == group[1].first.plane) {
      continue;
    }
    auto &a = events[group[0].first.index], &b = events[group[1].first.index];
    const auto &ah = a.attachments.front(), &bh = b.attachments.front();
    const bool has_witness = (witnessed_line_hit(ah) && plain_line_hit(bh)) ||
                             (witnessed_line_hit(bh) && plain_line_hit(ah));
    if ((!has_witness && !(plain_line_hit(ah) && plain_line_hit(bh))) ||
        a.position != b.position)
    {
      continue;
    }
    const auto [low, high] = std::minmax(ah.parameter, bh.parameter);
    // The rounded witness and the ordinary line evaluation can store
    // adjacent parameters for the same root, even at the same world point.
    const double adjacent = std::nextafter(low, INFINITY);
    if (has_witness ? high > adjacent :
                      low == high || high > std::nextafter(adjacent, INFINITY))
    {
      continue;
    }
    const Edge &rim = *edges.at(std::get<0>(key));
    const Curve &line = *curves.at(rim.curve);
    if (has_witness && !std::ranges::all_of(group, [&](const auto &entry) {
          return plane_contains_rim(entry.first.plane, line, rim);
        }))
    {
      continue;
    }
    const Surface &spline = *surfaces.at(group[0].first.spline);
    const auto chart = spline_domain(*spline.spline);
    const double epsilon = 128 * std::numeric_limits<double>::epsilon();
    const double padding = epsilon * std::max({1., std::abs(low), std::abs(high)});
    if (!chart || std::min(rim.start, rim.end) >= low - padding ||
        high + padding >= std::max(rim.start, rim.end) ||
        evaluate(line, ah.parameter) != a.position || evaluate(line, bh.parameter) != b.position)
    {
      continue;
    }
    SurfaceDomain neighborhood;
    for (int axis = 0; axis < 2; ++axis) {
      const auto &range = (*chart)[axis];
      const double first_uv = group[0].second[axis], last_uv = group[1].second[axis];
      const auto [first, last] = std::minmax(first_uv, last_uv);
      const double cover = epsilon * std::max({1., std::abs(first), std::abs(last),
                                               range.max - range.min});
      neighborhood.min[axis] = std::max(range.min, first - cover);
      neighborhood.max[axis] = std::min(range.max, last + cover);
    }
    if (!bound_curve_surface_root(line, {low - padding, high + padding}, {spline, neighborhood})) {
      continue;
    }
    const auto cut_end = [&](const IntersectionEvent &event) {
      const auto [cut, at_start] = endpoints.at(event.id);
      auto &use = *std::ranges::find(cut->uses, std::get<1>(key), &IntersectionCurveUse::face);
      return std::tuple{cut, &use, at_start ? cut->start : cut->end};
    };
    auto anchor = cut_end(a), fitted = cut_end(b);
    IntersectionEvent *anchor_event = &a, *fitted_event = &b;
    if (has_witness ? witnessed_line_hit(bh) :
                      std::get<1>(anchor)->parameter_curve->kind != CurveKind::Line)
    {
      std::swap(anchor, fitted);
      std::swap(anchor_event, fitted_event);
    }
    const auto [new_cut, new_use, new_t] = fitted;
    const auto &[anchor_cut, anchor_use, anchor_t] = anchor;
    if (anchor_cut == new_cut) {
      continue;
    }
    const Curve &anchor_map = *anchor_use->parameter_curve, &old_map = *new_use->parameter_curve;
    const Vec3 point = evaluate(anchor_map, anchor_t), old_point = evaluate(old_map, new_t);
    if (has_witness && point == old_point) {
      fitted_event->attachments.front() = anchor_event->attachments.front();
      continue;
    }
    if (anchor_map.kind != CurveKind::Line || !old_map.spline || new_cut->source_edge) {
      continue;
    }
    const auto domain = spline_domain(*old_map.spline);
    if (!domain ||
        length(point - old_point) > epsilon * std::max({1., length(point), length(old_point)}) ||
        ((new_t != domain->min || new_t != old_map.spline->knots.front()) &&
         (new_t != domain->max || new_t != old_map.spline->knots.back())))
    {
      continue;
    }
    auto coefficients = *old_map.spline;
    (new_t == domain->min ? coefficients.poles.front() : coefficients.poles.back()) = point;
    auto map = bspline_curve(std::move(coefficients));
    const Edge trim{0, 0, {}, new_cut->start, new_cut->end};
    if (!map || evaluate(*map, new_t) != point) {
      continue;
    }
    const auto checked = check_parameter_curve(new_cut->curve, *map, spline, trim,
                                                new_use->tolerance, nullptr, nullptr,
                                                std::min(map_visits, size_t(8192)));
    map_visits -= checked.visited;
    if (checked.status != ParameterCurveStatus::Verified) {
      continue;
    }
    const size_t allowance = std::min(map_visits, size_t(8192));
    size_t work = allowance;
    const bool simple = detail::simple_fitted_uv(*map, trim, work);
    map_visits -= allowance - work;
    if (!simple) {
      continue;
    }
    new_use->parameter_curve = std::make_shared<const Curve>(std::move(*map));
    fitted_event->attachments.front() = anchor_event->attachments.front();
  }
}
}
PlanarFacePairCuts intersect_planar_faces(const Model &source, Id first, Id second,
                                         BoundaryPlaneOptions options, size_t max_cuts)
{
  PlanarFacePairCuts result;
  try {
    if (!first || first == second || !max_cuts || max_cuts > 4096 ||
        !std::isfinite(options.tolerance.distance) || options.tolerance.distance <= 0)
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid planar face pair or cut policy"};
    if (first > second) std::swap(first,second);
    const Face *first_face = face(source,first), *second_face = face(source,second);
    const Surface *sa = first_face ? surface(source,first_face->surface) : nullptr;
    const Surface *sb = second_face ? surface(source,second_face->surface) : nullptr;
    if (!sa || !sb || sa->kind != SurfaceKind::Plane || sb->kind != SurfaceKind::Plane)
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Face pair cuts require two stored planar faces"};
    std::array<PlanarFaceSection,2> sections;
    for (int i = 0; i < 2; ++i) {
      auto remaining = options;
      remaining.max_spline_visits -= result.spline_visits;
      remaining.max_spline_coefficient_updates -= result.spline_coefficient_updates;
      remaining.max_junction_visits -= result.junction_visits;
      sections[i] = section_planar_face(source, i == 0 ? first : second, i == 0 ? *sb : *sa,
                                        remaining, 4096, i == 0 ? second : first);
      result.spline_visits += sections[i].spline_visits;
      result.spline_coefficient_updates += sections[i].spline_coefficient_updates;
      result.junction_visits += sections[i].junction_visits;
      if (sections[i].status != BoundaryPlaneStatus::Resolved)
        throw Failure{sections[i].status,sections[i].message};
      if (sections[i].segments.empty()) {
        // A point contact in this face supplies no interval for a planar cut.
        // Any incident curved cuts retain the original border split instead.
        result.status = BoundaryPlaneStatus::Resolved;
        return result;
      }
    }
    const Curve line = *sections[0].curve;
    const double squared = dot(line.u,line.u), speed = std::sqrt(squared);
    auto parameter = [&](Vec3 position) {
      const double t = dot(position-line.origin,line.u)/squared;
      const Vec3 p = evaluate(line,t);
      const double scale = std::max(length(position-line.origin),speed);
      if (!std::isfinite(t) || !std::isfinite(length(p-position)) ||
          length(p-position) > options.tolerance.distance+
              256*std::numeric_limits<double>::epsilon()*scale)
        throw Failure{BoundaryPlaneStatus::Unresolved,"Face pair endpoint disagrees with the common line"};
      return t;
    };
    std::vector<IntersectionEvent> events;
    std::vector<double> parameters;
    std::array<std::map<Id,size_t>,2> remap;
    std::map<Id,size_t> vertex_owner;
    std::map<std::array<double, 3>, size_t> point_owner;
    std::multimap<std::array<double, 3>, size_t> line_candidates;
    const auto visit = [&]() {
      if (result.spline_coefficient_updates >= options.max_spline_coefficient_updates) {
        throw Failure{BoundaryPlaneStatus::Limit, "Planar pair exhausted exact spline endpoint work"};
      }
      ++result.spline_coefficient_updates;
    };
    const auto line_key = [&](const IntersectionEvent &event, int side)
        -> std::optional<std::array<double, 3>> {
      if (event.vertex || event.attachments.size() != 1) {
        return {};
      }
      const auto &hit = event.attachments.front();
      if (hit.rounded_line_spline || hit.rounded_line_conic || hit.rounded_spline_root ||
          hit.crossing_line)
      {
        return {};
      }
      const Edge &rim = *edge(source, hit.edge);
      const Curve &line = *curve(source, rim.curve);
      if (line.kind != CurveKind::Line ||
          result.spline_coefficient_updates == options.max_spline_coefficient_updates)
      {
        return {};
      }
      visit();
      const Surface &own = side == 0 ? *sa : *sb;
      const Surface &other = side == 0 ? *sb : *sa;
      if (detail::exact::line_plane_sign(own, line, 0) != 0 ||
          detail::exact::line_plane_sign(own, line, 1) != 0)
      {
        return {};
      }
      const auto root = detail::original_line_plane_position(line, other);
      if (!root || length(*root - event.position) > options.tolerance.distance / 4) {
        return {};
      }
      return std::array{root->x, root->y, root->z};
    };
    const auto adjacent_parameter = [](double existing, double canonical) {
      return existing == canonical || std::nextafter(existing, canonical) == canonical;
    };
    for (int i = 0; i < 2; ++i) {
      for (auto &event : sections[i].events) {
        size_t owner = events.size();
        const std::array key{event.position.x, event.position.y, event.position.z};
        if (event.vertex && vertex_owner.contains(event.vertex)) owner = vertex_owner.at(event.vertex);
        if (owner == events.size()) {
          const auto coincident = point_owner.find(key);
          // Opposing borders can reach the same world-space endpoint with
          // independent source IDs and native split parameters.
          if (coincident != point_owner.end() &&
              same_exact_boundary_endpoint(source, events[coincident->second], event, *sa, *sb,
                                           options.tolerance.distance, visit))
          {
            owner = coincident->second;
          }
        }
        const auto line_root = owner == events.size() ? line_key(event, i) : std::nullopt;
        if (i == 1 && line_root) {
          const auto [first_match, last_match] = line_candidates.equal_range(*line_root);
          std::optional<detail::StraightTrimCrossing> contact;
          for (auto it = first_match; it != last_match; ++it) {
            visit();
            const auto &previous = events[it->second];
            if (previous.attachments.size() != 1) {
              continue;
            }
            const auto &a = previous.attachments.front(), &b = event.attachments.front();
            const Edge &rim_a = *edge(source, a.edge), &rim_b = *edge(source, b.edge);
            auto root = detail::certify_straight_trim_crossing(
                *curve(source, rim_a.curve), rim_a, *curve(source, rim_b.curve), rim_b,
                options.tolerance.distance);
            if (!root || !adjacent_parameter(a.parameter, root->parameters[0]) ||
                !adjacent_parameter(b.parameter, root->parameters[1]))
            {
              continue;
            }
            if (contact) {
              throw Failure{BoundaryPlaneStatus::Unresolved,
                            "Planar section has ambiguous paired line roots"};
            }
            owner = it->second;
            contact = std::move(root);
          }
          if (contact) {
            // Each line lies on its own original support plane. Their exact
            // intersection proves both reports name the same section root.
            auto &previous = events[owner];
            auto &a = previous.attachments.front(), &b = event.attachments.front();
            a.parameter = contact->parameters[0];
            b.parameter = contact->parameters[1];
            a.rounded_line_point = b.rounded_line_point = true;
            a.crossing_line = b.edge;
            b.crossing_line = a.edge;
            previous.position = event.position = contact->position;
            parameters[owner] = parameter(contact->position);
          }
        }
        if (owner < events.size()) {
          if (length(event.position-events[owner].position) > options.tolerance.distance)
            throw Failure{BoundaryPlaneStatus::Unresolved,"Shared face pair endpoint positions disagree"};
          events[owner].attachments.insert(events[owner].attachments.end(),
              event.attachments.begin(),event.attachments.end());
        }
        else {
          if (events.size() == options.max_events)
            throw Failure{BoundaryPlaneStatus::Limit,"Face pair exhausted its shared event budget"};
          parameters.push_back(parameter(event.position));
          events.push_back(event);
          events.back().id = Id(events.size());
          point_owner.try_emplace(key, owner);
          if (i == 0 && line_root) {
            line_candidates.emplace(*line_root, owner);
          }
        }
        if (event.vertex) vertex_owner.try_emplace(event.vertex, owner);
        remap[i].emplace(event.id,owner);
      }
    }
    struct Interval { double a,b; Id source_edge; };
    std::array<std::vector<Interval>,2> material;
    for (int i = 0; i < 2; ++i) {
      for (const auto &span : sections[i].segments) {
        double a = parameters[remap[i].at(span.first_event)];
        double b = parameters[remap[i].at(span.last_event)];
        if (a > b) std::swap(a,b);
        material[i].push_back({a,b,span.source_edge});
      }
      std::sort(material[i].begin(),material[i].end(),[](auto a,auto b) { return a.a < b.a; });
    }
    std::vector<size_t> ordered;
    for (size_t i = 0; i < events.size(); ++i) ordered.push_back(i);
    std::sort(ordered.begin(),ordered.end(),[&](size_t a,size_t b) { return parameters[a] < parameters[b]; });
    std::array<size_t,2> active{};
    std::set<size_t> used;
    std::string error;
    for (size_t j = 1; j < ordered.size(); ++j) {
      const size_t left = ordered[j-1], right = ordered[j];
      const double a = parameters[left], b = parameters[right], middle = a/2+b/2;
      const double band = 8*options.tolerance.distance/speed+
          512*std::numeric_limits<double>::epsilon()*std::max(std::abs(a),std::abs(b));
      if (!(middle > a && middle < b) ||
          (static_cast<long double>(b) - a <= band &&
           !detail::midpoint_between_exact_boundary_roots(
               source, *sa, *sb, line, events[left], events[right], middle, options, visit)))
        throw Failure{BoundaryPlaneStatus::Unresolved,"Face pair endpoint contact or ordering needs resolution"};
      bool inside = true;
      for (int i = 0; i < 2; ++i) {
        while (active[i] < material[i].size() && material[i][active[i]].b <= middle) ++active[i];
        inside &= active[i] < material[i].size() && material[i][active[i]].a < middle &&
                  middle < material[i][active[i]].b;
      }
      if (!inside) continue;
      const std::array spans{material[0][active[0]], material[1][active[1]]};
      if (spans[0].source_edge && spans[0].source_edge == spans[1].source_edge) {
        // A shared native border already partitions both faces here.
        continue;
      }
      if (result.cuts.size() == max_cuts)
        throw Failure{BoundaryPlaneStatus::Limit,"Face pair exhausted its native cut budget"};
      IntersectionCurve cut{Id(result.cuts.size()+1),line,a,b,events[left].id,events[right].id,{}};
      if (spans[0].source_edge || spans[1].source_edge) {
        const auto &boundary = spans[spans[0].source_edge ? 0 : 1];
        if (spans[0].source_edge && spans[1].source_edge) {
          throw Failure{BoundaryPlaneStatus::Unresolved,
                        "Planar pair needs a separate shared border decision"};
        }
        const Edge &native = *edge(source, boundary.source_edge);
        cut.source_edge = native.id;
        cut.curve = *curve(source, native.curve);
        const auto native_trim_parameter = [&](IntersectionEvent &event) {
          for (const auto &attachment : event.attachments) {
            visit();
            if (attachment.edge == native.id) return attachment.parameter;
          }
          if (!event.vertex && event.attachments.size() == 1 && cut.curve.kind == CurveKind::Line) {
            auto &opposing = event.attachments.front();
            const size_t available = options.max_junction_visits - result.junction_visits;
            size_t work = available;
            const auto contacts = detail::saved_planar_rim_conic_contacts(
                source, native.id, opposing.edge, options.tolerance, work);
            result.junction_visits += available - work;
            if (contacts) {
              for (const IntersectionEvent &contact : *contacts) {
                if (contact.attachments.back().parameter == opposing.parameter &&
                    contact.position == event.position)
                {
                  event.attachments.push_back(contact.attachments.front());
                  return contact.attachments.front().parameter;
                }
              }
            }
            const Edge &other = *edge(source, opposing.edge);
            const Curve &other_curve = *curve(source, other.curve);
            if (other_curve.kind == CurveKind::Line && !opposing.rounded_spline_root &&
                !opposing.rounded_line_spline && !opposing.rounded_line_conic &&
                !opposing.crossing_line)
            {
              visit();
              // The original border lies on both planes. Its unique crossing
              // with the opposing trim must therefore be the section endpoint.
              const auto lies_on = [&](const Surface &support) {
                return detail::exact::line_plane_sign(support, cut.curve, 0) == 0 &&
                       detail::exact::line_plane_sign(support, cut.curve, 1) == 0;
              };
              if (lies_on(*sa) && lies_on(*sb)) {
                const auto crossing = detail::certify_straight_trim_crossing(
                    cut.curve, native, other_curve, other, options.tolerance.distance);
                if (crossing &&
                    (!crossing->exact_position || crossing->position != event.position) &&
                    adjacent_parameter(opposing.parameter, crossing->parameters[1]) &&
                    length(event.position - crossing->position) <= options.tolerance.distance / 4)
                {
                  event.position = crossing->position;
                  opposing.parameter = crossing->parameters[1];
                  opposing.rounded_line_point = true;
                  opposing.crossing_line = native.id;
                  EdgeIntersectionParameter attachment{native.id, crossing->parameters[0], true};
                  attachment.crossing_line = other.id;
                  event.attachments.push_back(std::move(attachment));
                  return crossing->parameters[0];
                }
              }
            }
          }
          // The opposing trim crossed the interior of the original border.
          // Prove both original geometries before giving the event a split key.
          for (const auto &attachment : event.attachments) {
            const Edge &e = *edge(source, attachment.edge);
            if (attachment.rounded_spline_root ||
                (!attachment.rounded_line_point &&
                 !detail::exact_curve_point(*curve(source, e.curve), attachment.parameter,
                                            event.position, visit)))
            {
              throw Failure{BoundaryPlaneStatus::Unresolved,
                            "Planar border split needs an exact opposing trim point"};
            }
          }
          const auto t = detail::exact_straight_edge_parameter(cut.curve, native, event.position, visit);
          if (!t && cut.curve.kind == CurveKind::Line) {
            visit();
            if (const auto rounded = detail::rounded_line_point_parameter(
                    cut.curve, native, event.position, options.tolerance.distance))
            {
              event.attachments.push_back({native.id, *rounded, true});
              return *rounded;
            }
          }
          if (!t || *t == native.start || *t == native.end) {
            throw Failure{BoundaryPlaneStatus::Unresolved,
                          "Planar border split needs an exact interior native parameter"};
          }
          event.attachments.push_back({native.id, *t});
          return *t;
        };
        cut.start = native_trim_parameter(events[left]);
        cut.end = native_trim_parameter(events[right]);
        if ((cut.start < cut.end) != (native.start < native.end)) {
          std::swap(cut.first_event, cut.last_event);
          std::swap(cut.start, cut.end);
        }
        if (cut.start == cut.end)
          throw Failure{BoundaryPlaneStatus::Unresolved,"Planar border split has a collapsed native trim"};
      }
      // Clipping can yield exact world endpoints even when projecting them
      // into the common line's chart rounds their parameters. In that case
      // use the endpoints as the chart if they and their difference prove
      // exact incidence. Downstream junction checks can then reuse the
      // original shared vertex without allowing a distance-based match.
      const Vec3 start = events[left].position, end = events[right].position;
      auto reaches = [](const Curve &curve, double t, Vec3 point) {
        for (int axis = 0; axis < 3; ++axis) {
          if (detail::exact::product_sum_sign(
                  {{curve.origin[axis]}, {curve.u[axis], t}, {-point[axis]}}) != 0)
          {
            return false;
          }
        }
        return true;
      };
      if (!cut.source_edge && (!reaches(line, a, start) || !reaches(line, b, end))) {
        const Curve chord{0, CurveKind::Line, start, end - start};
        if (reaches(chord, 1, end) &&
            detail::exact::line_plane_sign(*sa, chord, 0) == 0 &&
            detail::exact::line_plane_sign(*sa, chord, 1) == 0 &&
            detail::exact::line_plane_sign(*sb, chord, 0) == 0 &&
            detail::exact::line_plane_sign(*sb, chord, 1) == 0)
        {
          cut.curve = chord;
          cut.start = 0;
          cut.end = 1;
        }
      }
      for (int i = 0; i < 2; ++i) {
        const Face &incident = *(i == 0 ? first_face : second_face);
        const Coedge *original = nullptr;
        if (spans[i].source_edge) {
          const auto find_border = [&](const auto &loop) {
            for (const Coedge &use : loop) {
              if (result.junction_visits == options.max_junction_visits) {
                throw Failure{BoundaryPlaneStatus::Limit,"Planar pair exhausted border incidence work"};
              }
              ++result.junction_visits;
              if (use.edge != cut.source_edge) continue;
              if (original) {
                throw Failure{BoundaryPlaneStatus::Unresolved,"Planar border has repeated incidence"};
              }
              original = &use;
            }
          };
          find_border(incident.outer);
          for (const auto &hole : incident.holes) find_border(hole);
          if (!original) {
            throw Failure{BoundaryPlaneStatus::Unresolved,"Planar border has no native incidence"};
          }
          if (original->parameter_curve) {
            cut.uses.push_back({incident.id, original->reversed, original->parameter_curve,
                                original->parameter_tolerance, true});
            continue;
          }
        }
        const auto uv = planar_parameter_curve(cut.curve, Edge{0, 0, {}, cut.start, cut.end},
                                               i == 0 ? *sa : *sb,
                                               options.tolerance.distance, &error);
        if (!uv) throw Failure{BoundaryPlaneStatus::Unresolved,error};
        cut.uses.push_back({incident.id,original && original->reversed,
                            std::make_shared<const Curve>(*uv),options.tolerance.distance,
                            original != nullptr});
      }
      result.cuts.push_back(std::move(cut)); used.insert(left); used.insert(right);
    }
    for (size_t i : used) result.events.push_back(std::move(events[i]));
    result.status = BoundaryPlaneStatus::Resolved;
    return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &exception) { result.status = BoundaryPlaneStatus::Unresolved; result.message = exception.what(); }
  result.events.clear(); result.cuts.clear();
  return result;
}

PlanarFacePairBatch intersect_planar_face_pairs(
    const Model &source,
    std::span<const std::array<Id, 2>> face_pairs,
    BoundaryPlaneOptions options,
    size_t max_cuts)
{
  PlanarFacePairBatch result;
  if (face_pairs.empty() || face_pairs.size() > 4096 || !max_cuts || max_cuts > 65536) {
    result.message = "Invalid planar face-pair batch size or cut cap";
    return result;
  }
  std::vector<std::array<Id, 2>> ordered(face_pairs.begin(), face_pairs.end());
  for (auto &pair : ordered) {
    if (!pair[0] || !pair[1] || pair[0] == pair[1]) {
      result.message = "A planar face-pair batch entry has invalid face IDs";
      return result;
    }
    if (pair[0] > pair[1]) std::swap(pair[0], pair[1]);
  }
  std::sort(ordered.begin(), ordered.end());
  if (std::adjacent_find(ordered.begin(), ordered.end()) != ordered.end()) {
    result.message = "A planar face-pair batch repeats a face pair";
    return result;
  }

  for (const auto &pair : ordered) {
    BoundaryPlaneOptions remaining = options;
    remaining.max_spline_visits -= result.spline_visits;
    remaining.max_spline_coefficient_updates -= result.spline_coefficient_updates;
    remaining.max_junction_visits -= result.junction_visits;
    // Discovery needs temporary border events even if this pair contributes no
    // retained cuts. Enforce aggregate OUTPUT caps after resolving the pair;
    // otherwise an exactly full batch rejects a later empty pair incorrectly.
    ++result.compared_pairs;
    const auto pair_result = intersect_planar_faces(
        source, pair[0], pair[1], remaining, 4096);
    result.spline_visits += pair_result.spline_visits;
    result.spline_coefficient_updates += pair_result.spline_coefficient_updates;
    result.junction_visits += pair_result.junction_visits;
    if (pair_result.status != BoundaryPlaneStatus::Resolved) {
      result.status = pair_result.status;
      result.message = pair_result.message;
      break;
    }
    if (pair_result.events.size() > options.max_events - result.events.size()) {
      result.status = BoundaryPlaneStatus::Limit;
      result.message = "Planar face-pair batch exhausted its shared event budget";
      break;
    }
    if (pair_result.cuts.size() > max_cuts - result.cuts.size()) {
      result.status = BoundaryPlaneStatus::Limit;
      result.message = "Planar face-pair batch exhausted its shared cut budget";
      break;
    }
    std::map<Id, Id> event_ids;
    for (const IntersectionEvent &event : pair_result.events) {
      const Id id = Id(result.events.size() + 1);
      event_ids.emplace(event.id, id);
      IntersectionEvent copy = event;
      copy.id = id;
      result.events.push_back(std::move(copy));
    }
    for (const IntersectionCurve &curve : pair_result.cuts) {
      IntersectionCurve copy = curve;
      copy.id = Id(result.cuts.size() + 1);
      const auto first = event_ids.find(curve.first_event);
      const auto last = event_ids.find(curve.last_event);
      if (first == event_ids.end() || last == event_ids.end()) {
        result.status = BoundaryPlaneStatus::Unresolved;
        result.message = "A paired cut refers to an event outside its pair result";
        break;
      }
      copy.first_event = first->second;
      copy.last_event = last->second;
      result.cuts.push_back(std::move(copy));
    }
    if (result.status == BoundaryPlaneStatus::Unresolved) break;
  }
  if (result.status == BoundaryPlaneStatus::InvalidInput && result.message.empty()) {
    result.status = BoundaryPlaneStatus::Resolved;
  }
  if (result.status != BoundaryPlaneStatus::Resolved) {
    result.events.clear();
    result.cuts.clear();
  }
  return result;
}
PlanarFacePairBatch intersect_planar_face_groups(
    const Model &source, std::span<const Id> first, std::span<const Id> second,
    BoundaryPlaneOptions options, size_t max_cuts, size_t max_pairs)
{
  PlanarFacePairBatch result;
  try {
    if (first.empty() || second.empty() || first.size() > 4096 || second.size() > 4096 ||
        !max_pairs || max_pairs > 4096 || !max_cuts || max_cuts > 65536)
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid planar face-group size or budget"};
    if (first.size() > max_pairs/second.size())
      throw Failure{BoundaryPlaneStatus::Limit,"Planar face groups exceed the cross-pair budget"};
    std::string error;
    if (!validate_source(source,&error)) throw Failure{BoundaryPlaneStatus::InvalidInput,error};
    const IdIndex<Face> faces(source.faces);
    const IdIndex<Surface> surfaces(source.surfaces);
    std::set<Id> unique;
    bool planar = true;
    for (const auto group : {first,second}) {
      for (Id id : group) {
        if (!id || !faces.contains(id) || !unique.insert(id).second)
          throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid, repeated or shared face-group identity"};
        planar &= surfaces.at(faces.at(id)->surface)->kind == SurfaceKind::Plane;
      }
    }
    if (!planar)
      throw Failure{BoundaryPlaneStatus::Unresolved,"Face-group discovery needs general curved face intersections"};
    std::vector<std::array<Id,2>> pairs;
    pairs.reserve(first.size()*second.size());
    for (Id a : first)
      for (Id b : second) pairs.push_back({a,b});
    return intersect_planar_face_pairs(source,pairs,options,max_cuts);
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &exception) {
    result.status = BoundaryPlaneStatus::Unresolved; result.message = exception.what();
  }
  return result;
}
std::optional<PlanarFaceGroupRegions> split_planar_face_groups(
    const Model &source, std::span<const Id> first, std::span<const Id> second,
    PlanarFaceGroupRegionOptions options, std::string *error) try
{
  const double tolerance = options.discovery.tolerance.distance;
  if (!std::isfinite(tolerance) || tolerance <= 0 ||
      options.crossings.distance_tolerance != tolerance || options.regions.tolerance != tolerance ||
      !options.regions.max_visits || options.regions.max_visits > 16777216 ||
      !options.max_faces || options.max_faces > 131072)
    throw std::runtime_error("Planar face-group stages require matching positive tolerances and valid work/face budgets");
  const std::array<std::span<const Id>,2> operands{first,second};
  std::array<size_t,2> original_shell_counts{};
  if (options.require_closed_operands) {
    for (size_t i = 0; i < operands.size(); ++i) {
      if (operands[i].empty() || operands[i].size() > 4096)
        throw std::runtime_error("Invalid closed planar operand face count");
      std::string message;
      const auto closed = assemble_native_faces(source,operands[i],true,&message);
      if (!closed) throw std::runtime_error("Planar input operand "+std::to_string(i)+
                                            " is not topologically closed: "+message);
      original_shell_counts[i] = closed->shells.size();
    }
  }
  const auto collected = intersect_planar_face_groups(source,first,second,options.discovery,
                                                      options.max_cuts,options.max_pairs);
  if (collected.status != BoundaryPlaneStatus::Resolved)
    throw std::runtime_error("Planar face-group collection: "+collected.message);
  std::string message;
  auto graph = build_intersection_graph(source,collected.events,collected.cuts,tolerance,&message,
                                         options.discovery.max_events);
  if (!graph) throw std::runtime_error("Planar face-group graph: "+message);
  const auto crossings = discover_planar_cut_crossings(*graph,options.crossings);
  if (crossings.status != PlanarCutCrossings::Status::Resolved)
    throw std::runtime_error("Planar face-group crossings: "+crossings.message);
  PlanarFaceGroupRegions result;
  auto collect_operands = [&]() {
    std::map<Id,size_t> replacements;
    for (size_t i = 0; i < result.source_faces.size(); ++i)
      replacements.emplace(result.source_faces[i],i);
    size_t total = 0;
    const std::array<std::span<const Id>,2> groups{first,second};
    for (size_t operand = 0; operand < groups.size(); ++operand) {
      std::vector<Id> ordered(groups[operand].begin(),groups[operand].end());
      std::sort(ordered.begin(),ordered.end());
      for (Id id : ordered) {
        const auto replacement = replacements.find(id);
        if (replacement == replacements.end()) {
          if (total == options.max_faces)
            throw std::runtime_error("Planar face groups exceed the complete operand face budget");
          result.operands[operand].push_back({id,id}); ++total;
          continue;
        }
        const size_t index = replacement->second;
        const size_t begin = result.regions.offsets[index], end = result.regions.offsets[index+1];
        if (begin == end)
          throw std::runtime_error("Planar reconstruction lost all material of a source face");
        if (end-begin > options.max_faces-total)
          throw std::runtime_error("Planar face groups exceed the complete operand face budget");
        for (size_t j = begin; j < end; ++j)
          result.operands[operand].push_back({result.regions.faces[j],id});
        total += end-begin;
      }
      if (options.require_closed_operands) {
        std::vector<Id> faces;
        for (const auto &piece : result.operands[operand]) faces.push_back(piece.face);
        std::string message;
        auto closed = assemble_native_faces(result.regions.model,faces,true,&message);
        if (!closed) throw std::runtime_error("Planar reconstructed operand "+std::to_string(operand)+
                                              " is not topologically closed: "+message);
        if (closed->shells.size() != original_shell_counts[operand])
          throw std::runtime_error("Planar reconstruction changed an operand's shell component count");
        result.operand_shells[operand] = std::move(closed->shells);
      }
    }
  };
  if (graph->cuts.empty()) {
    result.regions.model = std::move(graph->model);
    result.regions.offsets = {0};
    collect_operands();
    return result;
  }
  auto partition = partition_intersection_graph(*graph,crossings.events,tolerance,&message,
                                                 options.crossings.max_events,options.max_cuts);
  if (!partition) throw std::runtime_error("Planar face-group subdivision: "+message);
  std::set<Id> incident;
  for (const auto &cut : partition->graph.cuts)
    for (const auto &use : cut.uses) incident.insert(use.face);
  std::vector<IntersectionFaceRegionRequest> requests;
  for (Id id : incident) requests.push_back({id,std::nullopt,options.regions});
  auto regions = split_intersection_faces(partition->graph,requests,&message);
  if (!regions) throw std::runtime_error("Planar face-group reconstruction: "+message);
  result.regions = std::move(*regions);
  result.source_faces.assign(incident.begin(),incident.end());
  collect_operands();
  result.cuts = std::move(partition->graph.cuts);
  result.fragments = std::move(partition->fragments);
  result.boundary_changes = {std::move(graph->vertices),std::move(graph->aliases),
                             std::move(graph->partitions)};
  result.junction_changes = {std::move(partition->graph.vertices),std::move(partition->graph.aliases),
                             std::move(partition->graph.partitions)};
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
namespace {
struct MappedQuadricPair {
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  size_t visits = 0, segments = 0;
  size_t conic_visits = 0;
  size_t junction_visits = 0,compared_pairs = 0;
  size_t spline_visits = 0, spline_coefficient_updates = 0;
};

std::optional<MappedQuadricPair> clip_saved_quadric_rims(
    const Model &source,
    Id plane_face,
    const std::set<Id> &saved_edges,
    const PlanarQuadricGraphOptions &options,
    size_t max_border_pairs,
    size_t &proof_visits,
    MappedQuadricPair result)
{
  const Surface &plane = *surface(source, face(source, plane_face)->surface);
  const IdIndex<Surface> surfaces(source.surfaces);
  std::string message;
  const auto visit = [&]() {
    if (result.visits == options.max_map_visits) {
      throw std::runtime_error("Saved quadric rim proof work exceeded");
    }
    ++result.visits;
    ++proof_visits;
  };
  // A native planar neighbor owns the same boundary edge and supplies its
  // complete original trim. No artificial cap or duplicate source edge is made.
  std::map<Id,Id> neighbors;
  for (const Face &f : source.faces) {
    visit(); const Surface *s = surfaces.at(f.surface);
    if (f.id == plane_face || !s || s->kind != SurfaceKind::Plane) continue;
    bool coplanar = true;
    for (Vec3 direction : {s->u,s->v}) {
      Curve a; a.origin = s->origin; a.u = direction;
      for (double t : {0.,1.}) {
        visit(); const auto sign = detail::exact::line_plane_sign(plane,a,t);
        coplanar &= sign && *sign == 0;
      }
    }
    if (!coplanar) continue;
    auto include = [&](const auto &loop) {
      for (const auto &use : loop) {
        visit(); if (!saved_edges.contains(use.edge)) continue;
        const auto [it,fresh] = neighbors.emplace(use.edge,f.id);
        if (!fresh) it->second = std::min(it->second,f.id);
      }
    };
    include(f.outer); for (const auto &hole : f.holes) include(hole);
  }
  if (neighbors.size() != saved_edges.size()) return {};
  std::map<Id,std::set<Id>> caps;
  for (const auto &[edge,id] : neighbors) caps[id].insert(edge);
  for (const auto &[id,allowed] : caps) {
    if (result.visits == options.max_map_visits || result.junction_visits == options.discovery.max_junction_visits)
      throw std::runtime_error("Saved quadric rim clipping exhausted aggregate work");
    CoplanarInterfaceOptions policy;
    policy.crossings.distance_tolerance = options.discovery.tolerance.distance;
    policy.crossings.angle_tolerance = options.discovery.tolerance.angle;
    policy.crossings.max_events = options.discovery.max_events;
    policy.crossings.max_pairs = std::max(size_t(1),max_border_pairs-result.compared_pairs);
    policy.crossings.max_junction_visits = options.discovery.max_junction_visits-result.junction_visits;
    policy.max_edges = options.discovery.max_edges; policy.max_cuts = options.max_intervals;
    policy.max_trim_visits = options.max_map_visits-result.visits;
    const auto raw = intersect_coplanar_face_interfaces(source,plane_face,id,policy,&message);
    if (!raw) throw std::runtime_error("Saved quadric rim border clipping: "+message);
    result.visits += raw->trim_visits; result.junction_visits += raw->junction_visits;
    result.compared_pairs += raw->compared_pairs;
    if (result.compared_pairs > max_border_pairs) throw std::runtime_error("Saved quadric rim border pair work exceeded");
    std::set<Id> retained;
    for (const auto &cut : raw->cuts) if (allowed.contains(cut.source_edge)) {
      retained.insert(cut.first_event); retained.insert(cut.last_event);
    }
    std::map<Id,Id> remap;
    for (const auto &event : raw->events) if (retained.contains(event.id)) {
      if (result.events.size() == options.discovery.max_events) throw std::runtime_error("Saved quadric rim event budget exceeded");
      auto copy = event; copy.id = Id(result.events.size()+1); remap.emplace(event.id,copy.id);
      result.events.push_back(std::move(copy));
    }
    for (const auto &cut : raw->cuts) if (allowed.contains(cut.source_edge)) {
      if (result.cuts.size() == options.max_intervals) throw std::runtime_error("Saved quadric rim interval budget exceeded");
      auto copy = cut; copy.id = Id(result.cuts.size()+1);
      copy.first_event = remap.at(cut.first_event); copy.last_event = remap.at(cut.last_event);
      result.cuts.push_back(std::move(copy));
    }
  }
  return result;
}
/** A coordinate-level Plane can meet a one-sided regular quadric trim ONLY
 * along its original border. Verify the trim's side before using the existing
 * coplanar neighbors for bounded border clipping. */
std::optional<MappedQuadricPair> map_quadric_level_border(
    const Model &source,Id plane_face,Id quadric_face,const PlanarQuadricGraphOptions &options,
    size_t max_border_pairs,size_t &proof_visits)
{
  const Face &flat = *face(source,plane_face), &curved = *face(source,quadric_face);
  const Surface &plane = *surface(source,flat.surface), &q = *surface(source,curved.surface);
  for (Vec3 direction : {q.u,q.v}) {
    Curve axis; axis.origin = plane.origin; axis.u = direction;
    const auto sign = detail::exact::line_plane_sign(plane,axis,1);
    if (!sign || *sign) return {};
  }
  Curve axis; axis.origin = q.origin; axis.u = q.w;
  const auto zero = detail::exact::line_plane_value(plane,axis,0),one = detail::exact::line_plane_value(plane,axis,1);
  if (!zero || !one) return {};
  auto slope = *one;
  if (!detail::exact::accumulate_scaled(slope,*zero,-1) || !slope.back()) return {};
  const IdIndex<Edge> edges(source.edges); const IdIndex<Curve> curves(source.curves);
  const IdIndex<Surface> surfaces(source.surfaces);
  std::vector<const Coedge *> border;
  auto collect = [&](const auto &loop) {
    for (const auto &use : loop) {
      if (border.size() == options.discovery.max_edges)
        throw std::runtime_error("Quadric level border edge budget exceeded");
      border.push_back(&use);
    }
  };
  collect(curved.outer); for (const auto &hole : curved.holes) collect(hole);
  if (border.size() > options.discovery.max_edges) throw std::runtime_error("Quadric level border edge budget exceeded");
  MappedQuadricPair result;
  auto visit = [&]() {
    if (result.visits == options.max_map_visits) throw std::runtime_error("Quadric level border proof work exceeded");
    ++result.visits; ++proof_visits;
  };
  std::optional<double> height;
  for (const auto *use : border) {
    visit(); const auto &map = use->parameter_curve;
    if (!map || (map->kind != CurveKind::Line && map->kind != CurveKind::BSpline)) return {};
    if (map->kind != CurveKind::Line || map->u.y != 0) continue;
    const auto on_plane = detail::exact::line_plane_sign(plane,axis,map->origin.y);
    if (!on_plane || *on_plane) continue;
    if (q.kind == SurfaceKind::Sphere && map->origin.y != 0) return {};
    if (height && *height != map->origin.y) return {};
    height = map->origin.y;
  }
  if (!height) return {};
  const double h = *height;
  // First establish original level-rim vertices. A generator's rounded UV
  // endpoint may straddle h even though its native vertex already belongs to
  // this exact rim. Only original support/branch and isolated-root provenance
  // may establish that incidence; a close UV coordinate is insufficient.
  std::map<Id,const Curve *> level_vertices;
  for (const auto *use : border) {
    visit(); const Edge &e = *edges.at(use->edge); const Curve &c = *curves.at(e.curve);
    const auto &map = use->parameter_curve;
    if (c.kind != CurveKind::Conic || c.u != q.u || c.v != q.v ||
        !map || map->kind != CurveKind::Line || map->u.y || map->origin.y != h) continue;
    bool original = true;
    for (int coordinate = 0; coordinate < 3; ++coordinate) {
      visit(); const auto sign = detail::exact::product_sum_sign({{q.origin[coordinate]},
          {q.kind == SurfaceKind::Sphere ? 0. : q.w[coordinate],h},{-c.origin[coordinate]}});
      original &= sign && *sign == 0;
    }
    if (original) for (Id id : e.vertices) level_vertices.emplace(id,&c);
  }
  auto generator_level_endpoint = [&](const Edge &e,const Curve &c,int end) {
    if (q.kind != SurfaceKind::Cylinder || c.kind != CurveKind::Line ||
        !level_vertices.contains(e.vertices[end])) return false;
    const double t = end ? e.end : e.start;
    if (!detail::isolated_line_plane_parameter(plane,c,t,options.discovery.tolerance.distance,visit) ||
        length(evaluate(c,t)-vertex(source,e.vertices[end])->position) > options.discovery.tolerance.distance)
      return false;
    for (const Face &f : source.faces) {
      visit(); const Surface &s = *surfaces.at(f.surface);
      if (s.id == q.id || s.kind != SurfaceKind::Cylinder) continue;
      bool incident = false;
      auto scan = [&](const auto &loop) {
        for (const auto &use : loop) { visit(); incident |= use.edge == e.id; }
      };
      scan(f.outer); for (const auto &hole : f.holes) scan(hole);
      if (!incident) continue;
      const std::array<const Surface *,2> supports{&q,&s};
      if (detail::generator_section_identity(c,*level_vertices.at(e.vertices[end]),q,supports,visit))
        return true;
    }
    return false;
  };
  bool positive = true,negative = true;
  std::set<Id> at_level,covered_vertices,level_edges;
  std::set<Id> seen;
  std::string message;
  for (const auto *use : border) {
    visit(); const Edge &e = *edges.at(use->edge); const Curve &c = *curves.at(e.curve);
    const Curve &map = *use->parameter_curve;
    if (!seen.insert(e.id).second) return {};
    if (!detail::verify_source_parameter_curve(
            c, map, q, e, options.discovery.tolerance.distance, nullptr, nullptr))
      throw std::runtime_error("Quadric level border has an invalid original map");
    if (map.kind == CurveKind::BSpline) {
      if (!map.spline || q.kind != SurfaceKind::Cylinder) {
        return {};
      }
      // A positive-weight spline is contained in its control hull. Prove
      // clearance in both the stored chart and the original spatial curve.
      // Actual contact at this level must still come from an original rim.
      const auto plane_sign = [&](Vec3 pole) {
        visit();
        Curve point;
        point.origin = pole;
        return detail::exact::line_plane_sign(plane, point, 0);
      };
      std::array<bool, 2> rim_contacts{};
      if (c.spline || c.kind == CurveKind::Conic) {
        for (int end = 0; end < 2; ++end) {
          const int native_end = e.start < e.end ? end : 1 - end;
          const Id endpoint = e.vertices[native_end];
          if (!level_vertices.contains(endpoint)) {
            continue;
          }
          const double t = native_end ? e.end : e.start;
          const auto clamped_at = [&](const RationalBSplineCurve &spline) {
            return end ? t == spline.knots.back() && t == spline.knots[spline.poles.size()] :
                         t == spline.knots.front() && t == spline.knots[spline.degree];
          };
          if (!clamped_at(*map.spline) || (c.spline && !clamped_at(*c.spline)) ||
              plane_sign(vertex(source, endpoint)->position) != 0)
          {
            return {};
          }
          const double y = (end ? map.spline->poles.back() : map.spline->poles.front()).y;
          const double roundoff = 128 * std::numeric_limits<double>::epsilon() *
                                  std::max({1., std::abs(y), std::abs(h)});
          if (std::abs(y - h) > roundoff) {
            return {};
          }
          rim_contacts[end] = true;
          at_level.insert(endpoint);
        }
      }
      const auto is_rim_control = [&](size_t i, const RationalBSplineCurve &spline) {
        return (rim_contacts[0] && i == 0) || (rim_contacts[1] && i + 1 == spline.poles.size());
      };
      int side = 0;
      const auto &chart = options.charts[1];
      for (size_t i = 0; i < map.spline->poles.size(); ++i) {
        visit();
        const Vec3 pole = map.spline->poles[i];
        if (pole.x < chart.min[0] || chart.max[0] < pole.x) {
          return {};
        }
        if (is_rim_control(i, *map.spline)) {
          // A fitted endpoint can round past the level even though its native
          // vertex lies on the exact original rim.
          continue;
        }
        const int sign = pole.y > h ? 1 : pole.y < h ? -1 : 0;
        if (!sign || (side && side != sign) || pole.y < chart.min[1] || chart.max[1] < pole.y)
        {
          return {};
        }
        side = sign;
      }
      if (!side) {
        return {};
      }
      const int spatial_side = slope.back() > 0 ? side : -side;
      const auto bounds_on_side = [&](const SurfaceBounds &box) {
        for (double x : {box.min.x, box.max.x}) {
          for (double y : {box.min.y, box.max.y}) {
            for (double z : {box.min.z, box.max.z}) {
              if (plane_sign({x, y, z}) != spatial_side) {
                return false;
              }
            }
          }
        }
        return true;
      };
      if (c.spline) {
        for (size_t i = 0; i < c.spline->poles.size(); ++i) {
          const auto sign = plane_sign(c.spline->poles[i]);
          if (sign != spatial_side && !(sign == 0 && is_rim_control(i, *c.spline))) {
            return {};
          }
        }
      }
      else if (c.kind == CurveKind::Conic && (rim_contacts[0] || rim_contacts[1])) {
        // The mapped border has an exact level-rim vertex. On the original
        // conic, account for each possible crossing near that same endpoint
        // and prove that the rest of the trim stays on one side of the plane.
        const auto [low, high] = std::minmax(e.start, e.end);
        const double tolerance = options.discovery.tolerance.distance;
        const double speed = length(c.u) + length(c.v);
        const double endpoint_band = tolerance / (32 * speed);
        if (!(endpoint_band > 0 && 2 * endpoint_band < high - low)) {
          return {};
        }
        Edge extended = e;
        extended.start = rim_contacts[0] ? low - endpoint_band : low;
        extended.end = rim_contacts[1] ? high + endpoint_band : high;
        const size_t available = std::min(
            options.discovery.max_conic_visits - result.conic_visits, size_t(4096));
        size_t work = available;
        const auto roots = detail::bounded_conic_plane_roots(c, extended, plane, tolerance, work);
        result.conic_visits += available - work;
        if (!roots || roots->size() != size_t(rim_contacts[0]) + size_t(rim_contacts[1])) {
          return {};
        }
        std::array<bool, 2> matched{};
        for (const auto &root : *roots) {
          const int end = root.upper < low + endpoint_band ? 0 :
                          root.lower > high - endpoint_band ? 1 : -1;
          if (end < 0 || !rim_contacts[end] || matched[end]) {
            return {};
          }
          const int native_end = e.start < e.end ? end : 1 - end;
          const Vec3 position = vertex(source, e.vertices[native_end])->position;
          const auto bounds = bound_curve(c, root.lower, root.upper);
          if (!bounds) {
            return {};
          }
          Vec3 delta;
          for (int axis = 0; axis < 3; ++axis) {
            delta[axis] = std::max(position[axis] - bounds->min[axis],
                                   bounds->max[axis] - position[axis]);
          }
          if (length(delta) > tolerance / 16) {
            return {};
          }
          matched[end] = true;
        }
        const double middle = std::midpoint(low, high);
        const auto sample = bound_curve(c, middle, middle);
        if (!sample || !bounds_on_side(*sample)) {
          return {};
        }
      }
      else {
        const auto box = bound_curve(c, std::min(e.start, e.end), std::max(e.start, e.end));
        if (!box || !bounds_on_side(*box)) {
          return {};
        }
      }
      positive &= side > 0;
      negative &= side < 0;
      continue;
    }
    std::array<int,2> signs{};
    for (int end = 0; end < 2; ++end) {
      const double t = end ? e.end : e.start;
      for (int coordinate = 0; coordinate < 2; ++coordinate) {
        visit(); const auto low = detail::exact::product_sum_sign({{map.origin[coordinate]},
            {map.u[coordinate],t},{-options.charts[1].min[coordinate]}});
        const auto high = detail::exact::product_sum_sign({{map.origin[coordinate]},
            {map.u[coordinate],t},{-options.charts[1].max[coordinate]}});
        if (!low || !high || *low < 0 || *high > 0) return {};
      }
      visit(); const auto sign = detail::exact::product_sum_sign({{map.origin.y},{map.u.y,t},{-h}});
      if (!sign) return {};
      signs[end] = *sign;
      if (*sign && generator_level_endpoint(e,c,end)) signs[end] = 0;
      positive &= signs[end] >= 0; negative &= signs[end] <= 0;
      if (!signs[end]) at_level.insert(e.vertices[end]);
    }
    if (signs[0] || signs[1]) continue;
    // Original radial coefficients and the original height expression must
    // agree exactly, not merely lie within a world reconstruction tolerance.
    if (c.kind != CurveKind::Conic || c.u != q.u || c.v != q.v || map.u.y != 0 || map.origin.y != h)
      return {};
    for (int coordinate = 0; coordinate < 3; ++coordinate) {
      visit(); const auto sign = q.kind == SurfaceKind::Sphere ?
          detail::exact::product_sum_sign({{q.origin[coordinate]},{-c.origin[coordinate]}}) :
          detail::exact::product_sum_sign({{q.origin[coordinate]},
              {q.w[coordinate],h},{-c.origin[coordinate]}});
      if (!sign || *sign) return {};
    }
    level_edges.insert(e.id);
    covered_vertices.insert(e.vertices[0]); covered_vertices.insert(e.vertices[1]);
  }
  if ((!positive && !negative) || level_edges.empty() || at_level != covered_vertices) return {};
  if (!classify_face_trim_points(source,quadric_face,{},
      {options.discovery.tolerance.distance,options.discovery.tolerance.angle},&message))
    throw std::runtime_error("Quadric level original trim: "+message);
  return clip_saved_quadric_rims(
      source, plane_face, level_edges, options, max_border_pairs, proof_visits, std::move(result));
}
std::optional<Curve> section_with_native_endpoints(const Curve &curve,
                                                  const PlanarSectionSegment &span,
                                                  Vec3 first,
                                                  Vec3 last)
{
  if (curve.kind == CurveKind::Line) {
    return bspline_curve({1, {0, 0, 1, 1}, {first, last}, {1, 1}});
  }
  const long double start = span.start, end = span.end;
  const long double width = end - start;
  constexpr long double quarter_turn = std::numbers::pi_v<long double> / 2;
  if (curve.kind != CurveKind::Conic || !(width > 0 && width <= 4 * quarter_turn)) {
    return {};
  }
  // The rational quadratic form preserves a finite ellipse arc without
  // subtracting its long center and axis vectors at every evaluation.
  const int pieces = int(std::ceil(width / quarter_turn));
  RationalBSplineCurve spline;
  spline.degree = 2;
  spline.knots = {0, 0, 0};
  spline.poles.push_back(first);
  spline.weights.push_back(1);
  for (int i = 0; i < pieces; ++i) {
    const long double a = std::lerp(start, end, static_cast<long double>(i) / pieces);
    const long double b = std::lerp(start, end, static_cast<long double>(i + 1) / pieces);
    const long double half_angle = (b - a) / 2;
    const long double tangent = std::tan(half_angle);
    Vec3 endpoint = last, control;
    for (int axis = 0; axis < 3; ++axis) {
      if (i + 1 < pieces) {
        endpoint[axis] = double(curve.origin[axis] + curve.u[axis] * std::cos(b) +
                                curve.v[axis] * std::sin(b));
      }
      const long double middle = ((long double)spline.poles.back()[axis] + endpoint[axis]) / 2;
      control[axis] = double(middle + (middle - curve.origin[axis]) * tangent * tangent);
    }
    spline.poles.insert(spline.poles.end(), {control, endpoint});
    spline.weights.insert(spline.weights.end(), {double(std::cos(half_angle)), 1});
    spline.knots.insert(spline.knots.end(), 2, double(i + 1));
  }
  spline.knots.push_back(pieces);
  return bspline_curve(spline);
}

MappedQuadricPair map_planar_quadric_pair(
    const Model &source, Id plane_face, Id quadric_face, PlanarQuadricGraphOptions options, std::optional<SurfaceKind> required_kind,
    size_t max_border_pairs = 262144)
{
  auto fail = [](const std::string &message) { throw std::runtime_error(message); };
  const double tolerance = options.discovery.tolerance.distance;
  if (!(tolerance > 0) || !std::isfinite(tolerance) || !options.max_map_segments ||
      options.max_map_segments > 4096 || !options.max_map_visits ||
      options.max_map_visits > 1048576)
    fail("Invalid bounded curved graph mapping policy");
  for (const auto &chart : options.charts)
    for (int axis = 0; axis < 2; ++axis)
      if (!std::isfinite(chart.min[axis]) || !std::isfinite(chart.max[axis]) ||
          !std::isfinite(chart.max[axis]-chart.min[axis]) || chart.min[axis] >= chart.max[axis])
        fail("Invalid bounded curved graph chart");
  const Face *curved = face(source,quadric_face);
  const Surface *support = curved ? surface(source,curved->surface) : nullptr;
  if (!support || (required_kind && support->kind != *required_kind) ||
      (!detail::regular_quadric_kind(support->kind) && support->kind != SurfaceKind::Cone))
    fail("Invalid bounded curved graph support kind");
  const SurfaceKind kind = support->kind;
  const auto &chart = options.charts[1];
  const double pi = std::numbers::pi;
  if (chart.max[0]-chart.min[0] >= 2*pi-1e-10 ||
      std::max(std::abs(chart.min[0]),std::abs(chart.max[0])) > 1000000 ||
      (kind == SurfaceKind::Sphere &&
       (chart.min[1] <= -pi/2+1e-10 || chart.max[1] >= pi/2-1e-10)))
    fail("Bounded curved graph requires a regular quadric chart");
  const Face *flat = face(source,plane_face);
  const Surface *plane = flat ? surface(source,flat->surface) : nullptr;
  if (!plane || plane->kind != SurfaceKind::Plane) fail("Curved graph requires a planar face");
  size_t boundary_proof_visits = 0;
  if (detail::regular_quadric_kind(kind)) {
    if (auto boundary = map_quadric_level_border(
            source, plane_face, quadric_face, options, max_border_pairs, boundary_proof_visits))
    {
      return *boundary;
    }
  }
  bool generators = false;
  if (kind == SurfaceKind::Cylinder) {
    Curve axis; axis.origin = plane->origin; axis.u = support->w;
    const auto axial = detail::exact::line_plane_value(*plane,axis,1);
    if (!axial) fail("Curved graph axial predicate exceeded range");
    generators = axial->back() == 0;
  }
  std::vector<IntersectionEvent> events;
  std::vector<std::pair<Curve,PlanarSectionSegment>> intervals;
  std::optional<MappedQuadricPair> saved_overlap;
  size_t conic_visits = 0,junction_visits = 0;
  size_t spline_visits = 0, spline_coefficient_updates = 0;
  if (generators) {
    auto section = section_planar_cylinder_generators(source,plane_face,quadric_face,
        options.charts[1],options.discovery,options.max_intervals);
    conic_visits = section.conic_visits;
    junction_visits = section.junction_visits;
    spline_visits = section.spline_visits;
    spline_coefficient_updates = section.spline_coefficient_updates;
    if (section.status != BoundaryPlaneStatus::Resolved) fail("Generator discovery: "+section.message);
    events = std::move(section.events);
    for (const auto &branch : section.sections)
      for (const auto &span : branch.segments) intervals.emplace_back(branch.curve,span);
  }
  else {
    auto section = kind == SurfaceKind::Cone ?
        section_planar_cone_faces(source, plane_face, quadric_face, chart, options.discovery,
                                 options.max_intervals, options.max_map_visits) :
        (kind == SurfaceKind::Sphere ? section_planar_sphere_faces : section_planar_cylinder_faces)(
            source, plane_face, quadric_face, options.discovery, options.max_intervals);
    conic_visits = section.conic_visits;
    junction_visits = section.junction_visits;
    if (kind == SurfaceKind::Cone) {
      spline_visits = section.spline_visits;
      spline_coefficient_updates = section.spline_coefficient_updates;
    }
    if (kind == SurfaceKind::Cylinder && section.coincident_border) {
      size_t remaining = options.max_map_visits - boundary_proof_visits;
      const auto rims = detail::cylinder_planar_rims_cover_section(
          source, plane_face, quadric_face, options.discovery.tolerance, remaining);
      boundary_proof_visits = options.max_map_visits - remaining;
      if (rims) {
        MappedQuadricPair mapped;
        mapped.visits = boundary_proof_visits;
        mapped.conic_visits = section.conic_visits;
        mapped.junction_visits = section.junction_visits;
        const std::set<Id> edges(rims->begin(), rims->end());
        if (auto boundary = clip_saved_quadric_rims(source,
                                                  plane_face,
                                                  edges,
                                                  options,
                                                  max_border_pairs,
                                                  boundary_proof_visits,
                                                  std::move(mapped)))
        {
          return *boundary;
        }
      }
      auto policy = options.discovery;
      policy.max_conic_visits -= section.conic_visits;
      policy.max_junction_visits -= section.junction_visits;
      policy.max_spline_visits -= section.spline_visits;
      policy.max_spline_coefficient_updates -= section.spline_coefficient_updates;
      std::set<Id> saved_edges;
      auto mixed = detail::section_planar_cylinder_with_saved_rims(
          source, plane_face, quadric_face, policy, options.max_intervals, saved_edges);
      if (mixed.status != BoundaryPlaneStatus::Resolved || saved_edges.empty()) {
        fail("Curved discovery: " + mixed.message);
      }
      MappedQuadricPair mapped;
      mapped.visits = boundary_proof_visits;
      mapped.conic_visits = section.conic_visits + mixed.conic_visits;
      mapped.junction_visits = section.junction_visits + mixed.junction_visits;
      mapped.spline_visits = section.spline_visits + mixed.spline_visits;
      mapped.spline_coefficient_updates = section.spline_coefficient_updates +
                                        mixed.spline_coefficient_updates;
      saved_overlap = clip_saved_quadric_rims(source, plane_face, saved_edges, options,
                                              max_border_pairs, boundary_proof_visits,
                                              std::move(mapped));
      if (!saved_overlap) fail("Mixed section could not verify the original planar rim");
      if (mixed.segments.size() > options.max_intervals - saved_overlap->cuts.size() ||
          mixed.events.size() > options.discovery.max_events - saved_overlap->events.size())
      {
        fail("Mixed section exceeded the combined interval or event budget");
      }
      boundary_proof_visits = saved_overlap->visits;
      conic_visits = saved_overlap->conic_visits;
      junction_visits = saved_overlap->junction_visits;
      spline_visits = saved_overlap->spline_visits;
      spline_coefficient_updates = saved_overlap->spline_coefficient_updates;
      section = std::move(mixed);
    }
    if (section.status != BoundaryPlaneStatus::Resolved) fail("Curved discovery: "+section.message);
    events = std::move(section.events);
    intervals = std::move(section.open_spans);
    boundary_proof_visits += section.trim_visits;
    for (const auto &span : section.segments) intervals.emplace_back(*section.curve,span);
  }
  // Discarded contacts alone must not allocate graph vertices.
  if (intervals.empty()) {
    if (saved_overlap) return std::move(*saved_overlap);
    return {{}, {}, boundary_proof_visits, 0, conic_visits, junction_visits, 0,
            spline_visits, spline_coefficient_updates};
  }
  const std::array<Id,2> ids{plane_face,quadric_face};
  const std::array<Surface,2> supports{*plane,*support};
  const std::array<const Curve *, 2> profiles{nullptr, kind == SurfaceKind::Cone ?
                                                         curve(source, support->curve) : nullptr};
  size_t visits = boundary_proof_visits, segments = 0;
  std::vector<IntersectionCurve> cuts;
  for (const auto &[spatial,span] : intervals) {
    Id first = span.first_event, last = span.last_event;
    if (!first || !last) {
      if (spatial.kind != CurveKind::Conic || first || last || span.start != 0 || span.end != 2*pi)
        fail("Closed section has unresolved endpoint identities");
      if (events.size() >= options.discovery.max_events)
        fail("Closed section seam exceeds the event budget");
      Id seam = 1;
      for (const auto &event : events) seam = std::max(seam,event.id+1);
      events.push_back({seam,evaluate(spatial,span.start),{}});
      first = last = seam;
    }
    if (visits >= options.max_map_visits || segments >= options.max_map_segments)
      fail("Curved maps exhausted their shared fitting budget");
    if (span.source_edge) {
      const Edge &rim = *edge(source, span.source_edge);
      const Curve &original = *curve(source, rim.curve);
      const auto map = planar_parameter_curve(original, rim, *plane, tolerance);
      if (!map) {
        fail("Saved generator lacks an original planar map");
      }
      const Coedge *native = nullptr;
      const auto find_use = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          if (visits == options.max_map_visits) {
            fail("Saved generator map work exhausted");
          }
          ++visits;
          if (use.edge == span.source_edge) {
            if (native) {
              fail("Saved generator requires a single cylindrical border use");
            }
            native = &use;
          }
        }
      };
      const Face &wall = *face(source, quadric_face);
      find_use(wall.outer);
      for (const auto &hole : wall.holes) {
        find_use(hole);
      }
      if (!native || !native->parameter_curve) {
        fail("Saved generator lacks its original wall map");
      }
      const bool opposite = (rim.start < rim.end) != (span.start < span.end);
      IntersectionCurve cut{Id(cuts.size() + 1), original, span.start, span.end, first, last,
                            {}, span.source_edge};
      cut.uses.push_back({plane_face, false, std::make_shared<const Curve>(*map), tolerance});
      cut.uses.push_back({quadric_face, native->reversed != opposite, native->parameter_curve,
                          native->parameter_tolerance, true});
      cuts.push_back(std::move(cut));
      continue;
    }
    Curve carrier = spatial;
    Edge interval{0, 0, {}, span.start, span.end};
    const auto localize = [&](Vec3 a, Vec3 b) {
      const auto section = section_with_native_endpoints(spatial, span, a, b);
      if (!section) return false;
      carrier = *section;
      interval.start = carrier.spline->knots.front();
      interval.end = carrier.spline->knots.back();
      return true;
    };
    bool endpoints_agree = false;
    if (first != last) {
      const Vec3 a = events.at(first - 1).position;
      const Vec3 b = events.at(last - 1).position;
      const Vec3 first_point = evaluate(spatial, span.start);
      const Vec3 last_point = evaluate(spatial, span.end);
      const double first_error = length(a - first_point), last_error = length(b - last_point);
      const auto roundoff = [](Vec3 p, Vec3 q) {
        return 128 * std::numeric_limits<double>::epsilon() *
               std::max({1., length(p), length(q)});
      };
      endpoints_agree = first_error <= tolerance && last_error <= tolerance;
      const bool rounded_endpoints = endpoints_agree &&
          (first_error > roundoff(a, first_point) || last_error > roundoff(b, last_point));
      const bool original_endpoints = !endpoints_agree && spatial.kind == CurveKind::Conic &&
          supports[1].kind == SurfaceKind::Cylinder &&
          detail::prove_cylinder_section_endpoint(supports[0], supports[1], a, span.start, tolerance) &&
          detail::prove_cylinder_section_endpoint(supports[0], supports[1], b, span.end, tolerance);
      endpoints_agree |= original_endpoints;
      if (span.local_conic_parameter || rounded_endpoints || original_endpoints) {
        // A stored fitted rim can put its root slightly off the ideal cut.
        // The original native vertices still own the finite endpoints. The
        // checks below verify the full replacement against both face maps.
        if (!localize(a, b)) {
          fail("Could not represent the curved section at its original endpoints");
        }
      }
    }
    const auto fit = [&]() {
      const ParameterCurveFitOptions remaining{tolerance, options.max_map_segments - segments,
                                               options.max_map_visits - visits};
      auto maps = map_intersection_curve(carrier, interval, supports, options.charts, remaining, profiles);
      visits += maps.visited;
      return maps;
    };
    auto maps = fit();
    // A stretched ellipse can lose chart precision when its large constant
    // and harmonic terms cancel. Retry the same finite arc in local rational
    // coordinates and verify both complete maps under the remaining budget.
    if (maps.status == ParameterCurveStatus::Unresolved && carrier.kind == CurveKind::Conic &&
        endpoints_agree && visits < options.max_map_visits &&
        localize(events.at(first - 1).position, events.at(last - 1).position))
    {
      maps = fit();
    }
    if (maps.status != ParameterCurveStatus::Verified || !maps.curves[0] || !maps.curves[1])
      fail("Curved maps: "+maps.message);
    segments += maps.segments;
    IntersectionCurve cut{Id(cuts.size()+1), carrier, interval.start, interval.end, first, last, {}};
    for (int i = 0; i < 2; ++i)
      cut.uses.push_back({ids[i],false,std::make_shared<const Curve>(*maps.curves[i]),tolerance});
    cuts.push_back(std::move(cut));
  }
  if (saved_overlap) {
    auto &mapped = *saved_overlap;
    const size_t offset = mapped.events.size();
    for (auto &event : events) {
      event.id += offset;
      mapped.events.push_back(std::move(event));
    }
    for (auto &cut : cuts) {
      cut.id = Id(mapped.cuts.size() + 1);
      cut.first_event += offset;
      cut.last_event += offset;
      mapped.cuts.push_back(std::move(cut));
    }
    mapped.visits = visits;
    mapped.segments = segments;
    return std::move(mapped);
  }
  return {std::move(events), std::move(cuts), visits, segments, conic_visits, junction_visits, 0,
          spline_visits, spline_coefficient_updates};
}
MappedQuadricPair map_parallel_cylinder_pair(
    const Model &source,Id first,Id second,PlanarQuadricGraphOptions options)
{
  auto section = section_parallel_cylinder_faces(source,first,second,options.charts,
                                                  options.discovery,options.max_intervals);
  if (section.status != BoundaryPlaneStatus::Resolved)
    throw std::runtime_error("Cylinder pair discovery: "+section.message);
  MappedQuadricPair mapped;
  mapped.conic_visits = section.conic_visits;
  mapped.junction_visits = section.junction_visits;
  const std::array<Id,2> ids{first,second};
  const std::array<Surface,2> supports{*surface(source,face(source,first)->surface),
                                     *surface(source,face(source,second)->surface)};
  for (const auto &branch : section.sections) for (const auto &span : branch.segments) {
    if (!span.first_event || !span.last_event)
      throw std::runtime_error("Cylinder section lost native endpoint ownership");
    if (mapped.visits >= options.max_map_visits || mapped.segments >= options.max_map_segments)
      throw std::runtime_error("Cylinder pair exhausted shared fitting work");
    const auto maps = map_intersection_curve(branch.curve,{0,0,{},span.start,span.end},supports,
        options.charts,{options.discovery.tolerance.distance,options.max_map_segments-mapped.segments,
                        options.max_map_visits-mapped.visits});
    if (maps.status != ParameterCurveStatus::Verified || !maps.curves[0] || !maps.curves[1])
      throw std::runtime_error("Cylinder pair maps: "+maps.message);
    mapped.visits += maps.visited; mapped.segments += maps.segments;
    IntersectionCurve cut{Id(mapped.cuts.size()+1),branch.curve,span.start,span.end,
                          span.first_event,span.last_event,{}};
    for (size_t i = 0; i < 2; ++i)
      cut.uses.push_back({ids[i],false,std::make_shared<Curve>(*maps.curves[i]),options.discovery.tolerance.distance});
    mapped.cuts.push_back(std::move(cut));
  }
  if (!mapped.cuts.empty()) mapped.events = std::move(section.events);
  return mapped;
}

void reconcile_regular_rim_roots(const Model &source,
                                 std::span<IntersectionEvent> events,
                                 std::span<const std::array<Id, 2>> supports,
                                 std::span<const detail::RegularRimRoot> rims,
                                 double tolerance,
                                 const auto &visit)
{
  // A straight native border may be a periodic seam or a crease between
  // distinct supports. Both incident faces must isolate the same root on
  // the original edge against the same cutter support.
  std::map<std::tuple<Id, Id, double>, std::vector<const detail::RegularRimRoot *>> line_roots;
  std::map<std::array<double, 12>, Id> cone_charts;
  const auto chart_key = [&](const Surface &s) {
    if (s.kind != SurfaceKind::Cone) {
      return s.id;
    }
    const Curve &c = *curve(source, s.curve);
    const std::array coefficients{s.origin.x, s.origin.y, s.origin.z,
                                  c.origin.x, c.origin.y, c.origin.z,
                                  c.u.x, c.u.y, c.u.z, c.v.x, c.v.y, c.v.z};
    return cone_charts.try_emplace(coefficients, s.id).first->second;
  };
  for (const auto &rim : rims) {
    visit();
    if (curve(source, edge(source, rim.edge)->curve)->kind == CurveKind::Line) {
      line_roots[{rim.edge, chart_key(*surface(source, rim.opposite_support)), rim.parameter}].push_back(&rim);
    }
  }
  for (const auto &[key, pair] : line_roots) {
    if (pair.size() != 2 || pair[0]->face == pair[1]->face) {
      throw std::runtime_error("A fitted intersection needs a matching straight border root");
    }
    for (const detail::RegularRimRoot *root : pair) {
      const Face &owner = *face(source, root->face);
      const auto occurrences = [&](const std::vector<Coedge> &loop) {
        return std::count_if(loop.begin(), loop.end(), [&](const Coedge &use) {
          visit();
          return use.edge == root->edge;
        });
      };
      size_t incidence = occurrences(owner.outer);
      for (const auto &hole : owner.holes) {
        incidence += occurrences(hole);
      }
      if (incidence != 1) {
        throw std::runtime_error("A fitted straight border root lacks its native face incidence");
      }
    }
  }
  for (const auto &rim : rims) {
    IntersectionEvent *fitted = nullptr;
    const IntersectionEvent *cap = nullptr;
    const Curve &carrier = *curve(source, edge(source, rim.edge)->curve);
    if (carrier.kind == CurveKind::Line) {
      continue;
    }
    for (size_t i = 0; i < events.size(); ++i) {
      visit();
      const auto &event = events[i];
      if (event.id == rim.event) {
        fitted = &events[i];
        continue;
      }
      if (event.vertex || event.attachments.size() != 1 || event.attachments[0].edge != rim.edge ||
          event.attachments[0].parameter != rim.parameter)
      {
        continue;
      }
      auto context = supports[i];
      if (context[0] == rim.opposite_support) {
        std::swap(context[0], context[1]);
      }
      if (context[1] != rim.opposite_support) {
        continue;
      }
      const Surface &plane = *surface(source, context[0]);
      if (plane.kind != SurfaceKind::Plane) {
        continue;
      }
      bool exact_plane = true;
      for (Vec3 axis : {carrier.u, carrier.v}) {
        const Curve line{0, CurveKind::Line, carrier.origin, axis};
        exact_plane &= detail::exact::line_plane_sign(plane, line, 0) == 0 &&
                       detail::exact::line_plane_sign(plane, line, 1) == 0;
      }
      const auto owns_rim = [&](const Face &f) {
        visit();
        return f.surface == plane.id &&
               std::any_of(f.outer.begin(), f.outer.end(), [&](const Coedge &use) {
                 visit();
                 return use.edge == rim.edge;
               });
      };
      // Same original edge and isolated parameter are stronger than
      // proximity. The checked map also admits a cap that rounded in storage.
      const double roundoff = 128 * std::numeric_limits<double>::epsilon() *
                              std::max({1.,
                                        length(plane.origin),
                                        length(carrier.origin),
                                        length(carrier.u),
                                        length(carrier.v)});
      const bool on_cap = exact_plane ||
                          bool(planar_parameter_curve(carrier,
                                                      *edge(source, rim.edge),
                                                      plane,
                                                      std::min(roundoff, tolerance)));
      if (on_cap && std::any_of(source.faces.begin(), source.faces.end(), owns_rim)) {
        if (cap) {
          throw std::runtime_error("Several cap events name one fitted rim root");
        }
        cap = &event;
      }
    }
    if (!fitted || !cap || length(cap->position - fitted->position) > tolerance) {
      throw std::runtime_error("A fitted surface intersection needs its original cap root");
    }
    fitted->position = cap->position;
    fitted->attachments = cap->attachments;
  }
}
}  // namespace

namespace {
bool same_factor_tangent_generator(const detail::CylinderFactorConic &section,
                                   int phase,
                                   const detail::ExactPlaneEquation &factor,
                                   const Surface &opposing,
                                   const Curve &spatial,
                                   const Edge &edge,
                                   const detail::CylinderChartGenerator &mapped,
                                   const auto &visit)
{
  using namespace detail::exact;
  detail::CylinderChartGenerator stored;
  for (int axis = 0; axis < 3; ++axis) {
    stored.origin[axis] = {spatial.origin[axis]};
    stored.direction[axis] = {spatial.u[axis]};
  }
  const auto plane = [&](Vec3 direction, Vec3 radial) -> std::optional<detail::ExactPlaneEquation> {
    detail::ExactPlaneEquation result;
    result[3] = {0};
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      const int j = (axis + 1) % 3, k = (axis + 2) % 3;
      const auto n = product_sum({{direction[j], opposing.w[k]}, {-direction[k], opposing.w[j]}});
      if (!n || !accumulate_scaled(result[3], *n, -opposing.origin[axis]) ||
          !accumulate_scaled(result[3], *n, -radial[axis]))
      {
        return {};
      }
      result[axis] = *n;
    }
    return result;
  };
  constexpr double quarter = std::numbers::pi / 2;
  const Curve radial_curve{0, CurveKind::Conic, opposing.origin, opposing.u, opposing.v};
  for (int angle = 0; angle < 4; ++angle) {
    visit();
    const auto jet = detail::native_endpoint_jet(radial_curve, angle * quarter, 1);
    if (!jet) {
      continue;
    }
    const auto axis = detail::cylinder_chart_generator(opposing, jet->offset, 0, 1);
    const auto meet = axis ? detail::factor_generator_equation(factor, *axis) : std::nullopt;
    if (!meet || !detail::factor_conic_cardinal_matches_line(
                    section, phase, *axis, (*meet)[0], (*meet)[1]))
    {
      continue;
    }
    // The common factor point lies on this opposing cylinder generator.
    // Both lines must stay in its exact tangent plane and cross that
    // generator in the same direction throughout their interpolation.
    const auto tangent = plane(jet->direction, jet->offset);
    const auto across = plane(jet->offset, {});
    if (!tangent || !across) {
      return false;
    }
    const auto signs = [&](const detail::CylinderChartGenerator &line) -> std::array<int, 2> {
      visit();
      const auto t = detail::factor_generator_equation(*tangent, line);
      const auto x = detail::factor_generator_equation(*across, line);
      if (!t || !x || (*t)[0].back() || (*t)[1].back()) {
        return {};
      }
      std::array<int, 2> result{};
      for (int end = 0; end < 2; ++end) {
        auto value = (*x)[0];
        if (!accumulate_scaled(value, (*x)[1], end ? edge.end : edge.start)) {
          return {};
        }
        result[end] = (value.back() > 0) - (value.back() < 0);
      }
      return result;
    };
    const auto a = signs(stored), b = signs(mapped);
    return a[0] != 0 && a[0] == -a[1] && a == b;
  }
  return false;
}

std::optional<MappedQuadricPair> map_factored_cylinder_pair(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    std::vector<detail::RegularRimRoot> &r_rims)
try {
  using namespace detail::exact;
  const std::array supports{*surface(source, face(source, ids[0])->surface),
                            *surface(source, face(source, ids[1])->surface)};
  const int carrier = supports[0].id < supports[1].id ? 0 : 1;
  const auto equations = detail::factor_cylinder_intersection_equations(
      supports[carrier], supports[1 - carrier]);
  if (!equations) return {};
  const std::array planes{detail::representable_factor_plane((*equations)[0]),
                          detail::representable_factor_plane((*equations)[1])};
  const auto require = [](bool proved) {
    if (!proved) throw std::runtime_error("Factored Cylinder section needs exact border ownership");
  };
  constexpr double quarter = std::numbers::pi / 2;
  constexpr double period = 4 * quarter;
  MappedQuadricPair result;
  size_t work = options.discovery.max_junction_visits;
  size_t conic_work = options.discovery.max_conic_visits;
  const auto visit = [&]() {
    require(work != 0);
    --work;
  };
  struct Border {
    int owner;
    const Coedge *use;
    double lift_error = 0;
    std::optional<detail::CylinderChartGenerator> generator;
    bool rounded_generator = false;
  };
  std::map<Id, Border> borders;
  std::array<std::optional<SurfaceDomain>, 2> height_domains;
  for (int side = 0; side < 2; ++side) {
    const Face &f = *face(source, ids[side]);
    const Surface &wall = supports[side];
    height_domains[side] = detail::exact_cylinder_height_domain(source, f);
    const Curve radial{0, CurveKind::Conic, wall.origin, wall.u, wall.v};
    const auto add_loop = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        visit();
        const Edge &e = *edge(source, use.edge);
        const Curve &c = *curve(source, e.curve);
        const auto &map = use.parameter_curve;
        require(map && map->kind == CurveKind::Line);
        const auto jet = detail::native_endpoint_jet(radial, map->origin.x, map->u.x);
        const bool rim = c.kind == CurveKind::Conic;
        require(jet || (c.kind == CurveKind::Line && map->u.x == 0));
        require(rim ? std::abs(map->u.x) == 1 && map->u.y == 0 :
                      c.kind == CurveKind::Line && map->u.x == 0);
        bool exact_lift = jet.has_value();
        for (int axis = 0; jet && axis < 3; ++axis) {
          exact_lift &= product_sum_sign({{wall.origin[axis]},
                                    {wall.w[axis], map->origin.y},
                                    {rim ? 0 : jet->offset[axis]},
                                    {-c.origin[axis]}}) == 0;
          if (rim) {
            require(c.u[axis] == jet->offset[axis] && c.v[axis] == jet->direction[axis]);
          }
          else {
            exact_lift &= product_sum_sign({{wall.w[axis], map->u.y}, {-c.u[axis]}}) == 0;
          }
        }
        Border original{side, &use};
        if (!exact_lift) {
          // Transforms can round the stored border independently of its
          // authored chart. Prove the complete lift before comparing roots.
          original.lift_error = std::min(
              options.discovery.tolerance.distance / 64,
              128 * std::numeric_limits<double>::epsilon() *
                  std::max({1., length(c.origin), length(c.u), length(c.v), length(wall.w)}));
          const auto proof = check_parameter_curve(
              c, *map, wall, e, original.lift_error, nullptr, nullptr, work);
          require(proof.visited <= work);
          work -= proof.visited;
          require(proof.status == ParameterCurveStatus::Verified);
          if (!jet) {
            original.rounded_generator = true;
          }
          else if (!rim) {
            original.generator = detail::cylinder_chart_generator(
                wall, jet->offset, map->origin.y, map->u.y);
            require(original.generator.has_value());
          }
        }
        const auto [at, fresh] = borders.try_emplace(use.edge, std::move(original));
        if (!fresh && at->second.owner != side) {
          require(!at->second.lift_error && exact_lift);
          at->second.owner = -1;
        }
      }
    };
    add_loop(f.outer);
    for (const auto &hole : f.holes) add_loop(hole);
  }
  require(borders.size() <= options.discovery.max_edges);

  std::map<std::pair<int, int>, Id> cardinal_owners;
  std::map<std::pair<Id, double>, Id> border_events;
  std::map<Id, Id> vertex_events;
  struct Stop {
    Id event;
    double lower, upper;
  };
  for (int branch = 0; branch < 2; ++branch) {
    const auto &plane = planes[branch];
    const auto &equation = (*equations)[branch];
    const Surface &cylinder = supports[carrier];
    const auto section = detail::cylinder_factor_conic(cylinder, equation);
    const auto stored = section ? detail::rounded_factor_conic(*section) : std::nullopt;
    if (!stored) {
      return {};
    }
    const Curve &conic = *stored;
    visit();
    const auto singular = detail::factor_conic_cardinal_contacts(
        *section, (*equations)[1 - branch]);
    require(singular.has_value());
    std::map<double, Stop> stops;
    const auto add = [&](IntersectionEvent event,
                         std::optional<int> phase,
                         std::optional<SurfaceDomain> enclosure) {
      bool fresh;
      Id owner;
      double t, lower, upper;
      if (phase) {
        t = lower = upper = *phase * quarter;
        const bool common = std::find(singular->begin(), singular->end(), *phase) != singular->end();
        const auto inserted = cardinal_owners.try_emplace(
            std::pair{common ? -1 : branch, *phase}, result.events.size() + 1);
        owner = inserted.first->second;
        fresh = inserted.second;
        const auto canonical = detail::factor_conic_cardinal_point(*section, *phase);
        require(canonical && length(*canonical - event.position) <=
                                 options.discovery.tolerance.distance / 16);
        event.position = *canonical;
      }
      else {
        require(enclosure && !event.attachments.empty());
        lower = enclosure->min[0];
        upper = enclosure->max[0];
        require(0 < lower && lower < upper && upper < period);
        t = std::midpoint(lower, upper);
        owner = result.events.size() + 1;
        fresh = true;
      }
      // Graph reconciliation uses source attachment and vertex identities.
      // Reject distinct roots that happen to round to the same key.
      for (const auto &attachment : event.attachments) {
        visit();
        const auto [at, inserted] = border_events.try_emplace(
            std::pair{attachment.edge, attachment.parameter}, owner);
        require(inserted || at->second == owner);
      }
      if (event.vertex) {
        const auto [at, inserted] = vertex_events.try_emplace(event.vertex, owner);
        require(inserted || at->second == owner);
      }
      if (fresh) {
        require(result.events.size() < options.discovery.max_events);
        event.id = owner;
        result.events.push_back(std::move(event));
      }
      else {
        auto &existing = result.events[owner - 1];
        require(existing.position == event.position);
        require(!existing.vertex || !event.vertex || existing.vertex == event.vertex);
        if (!existing.vertex) existing.vertex = event.vertex;
        for (const auto &attachment : event.attachments) {
          if (std::none_of(existing.attachments.begin(), existing.attachments.end(),
                           [&](const auto &prior) {
                             visit();
                             return prior.edge == attachment.edge &&
                                    prior.parameter == attachment.parameter;
                           }))
          {
            existing.attachments.push_back(attachment);
          }
        }
      }
      const auto [stop, inserted] = stops.try_emplace(t, Stop{owner, lower, upper});
      require(inserted || stop->second.event == owner);
    };
    for (const int phase : *singular) {
      const auto point = detail::factor_conic_cardinal_point(*section, phase);
      require(point.has_value());
      add({0, *point, {}}, phase, {});
    }
    for (const auto &[id, native] : borders) {
      visit();
      const Edge &border = *edge(source, id);
      const Curve &curve = *blender::solid::curve(source, border.curve);
      const int owner = native.owner;
      const Curve &map = *native.use->parameter_curve;
      std::vector<detail::BoundedConicRoot> roots;
      std::optional<Expansion> line_constant, line_slope;
      std::optional<std::array<Expansion, 2>> authored_line;
      std::optional<std::array<Expansion, 3>> rim_translation;
      if (curve.kind == CurveKind::Conic) {
        const auto exact = plane && !native.lift_error ?
                               detail::exact_conic_plane_contacts(curve, border, *plane, work) :
                               std::nullopt;
        if (exact) {
          for (const double t : *exact) {
            roots.push_back({t, t, t});
          }
        }
        else {
          require(owner >= 0);
          if (native.lift_error) {
            rim_translation = detail::cylinder_rim_translation(curve, map, supports[owner]);
            require(rim_translation.has_value());
          }
          auto bounded = detail::bounded_factored_rim_roots(
              curve, border, equation, supports[1 - owner],
              options.discovery.tolerance.distance, conic_work,
              rim_translation ? &*rim_translation : nullptr);
          require(bounded.has_value());
          roots = std::move(*bounded);
        }
      }
      else if (curve.kind == CurveKind::Line) {
        line_constant = detail::factor_plane_value(equation, curve.origin, true);
        line_slope = detail::factor_plane_value(equation, curve.u, false);
        require(line_constant && line_slope);
        const auto sign_at = [&](const Expansion &constant, const Expansion &slope, double parameter) {
          visit();
          auto value = constant;
          require(accumulate_scaled(value, slope, parameter));
          return (value.back() > 0) - (value.back() < 0);
        };
        const int first = sign_at(*line_constant, *line_slope, border.start);
        const int last = sign_at(*line_constant, *line_slope, border.end);
        if (native.generator) {
          authored_line = detail::factor_generator_equation(equation, *native.generator);
          require(authored_line &&
                  sign_at((*authored_line)[0], (*authored_line)[1], border.start) == first &&
                  sign_at((*authored_line)[0], (*authored_line)[1], border.end) == last);
        }
        const auto lifted_sign = [&](double t) {
          visit();
          const auto world = bound_curve(curve, t, t);
          if (!world) {
            return 0;
          }
          std::array<Vec3, 2> bounds;
          for (int axis = 0; axis < 3; ++axis) {
            bounds[0][axis] = std::nextafter(world->min[axis] - native.lift_error, -INFINITY);
            bounds[1][axis] = std::nextafter(world->max[axis] + native.lift_error, INFINITY);
          }
          int sign = 0;
          for (int corner = 0; corner < 8; ++corner) {
            visit();
            Vec3 position;
            for (int axis = 0; axis < 3; ++axis) {
              position[axis] = bounds[(corner >> axis) & 1][axis];
            }
            const auto value = detail::factor_plane_value(equation, position, true);
            if (!value || !value->back()) {
              return 0;
            }
            const int side = value->back() > 0 ? 1 : -1;
            if (sign && sign != side) {
              return 0;
            }
            sign = side;
          }
          return sign;
        };
        if (native.rounded_generator) {
          // The mapped generator is an affine line at a constant angle.
          // Both ends must keep their sign over the complete lift allowance.
          require(first && last && first == lifted_sign(border.start) &&
                  last == lifted_sign(border.end));
        }
        require(first || last);
        if (!first || first != last) {
          const auto isolated = detail::isolate_line_plane_root(*line_constant, *line_slope, visit);
          require(isolated.has_value());
          std::optional<double> tangent_parameter;
          if (authored_line) {
            const auto authored = detail::isolate_line_plane_root(
                (*authored_line)[0], (*authored_line)[1], visit);
            // Both affine equations cross in the same adjacent-double
            // bracket. Keep the original edge's parameter and attachment.
            require(authored.has_value());
            const bool same_bracket = authored->lower == authored->upper ?
                                          isolated->lower <= authored->lower &&
                                              authored->upper <= isolated->upper :
                                      isolated->lower == isolated->upper ?
                                          authored->lower <= isolated->lower &&
                                              isolated->upper <= authored->upper :
                                          authored->lower == isolated->lower &&
                                              authored->upper == isolated->upper;
            for (const int phase : *singular) {
              visit();
              if (!detail::factor_conic_cardinal_matches_line(
                      *section, phase, *native.generator, (*authored_line)[0], (*authored_line)[1]))
              {
                continue;
              }
              const Surface &opposing = supports[1 - owner];
              const auto tangent = intersect_line_quadric(curve, border, opposing);
              if (!tangent || tangent->state != EdgePlaneState::Points || !tangent->tangent ||
                  tangent->parameters.size() != 1)
              {
                continue;
              }
              const double t = tangent->parameters.front();
              if (t < std::max(isolated->lower, authored->lower) ||
                  std::min(isolated->upper, authored->upper) < t ||
                  !same_factor_tangent_generator(
                      *section, phase, equation, opposing, curve, border, *native.generator, visit))
              {
                continue;
              }
              const auto point = detail::factor_conic_cardinal_point(*section, phase);
              const auto bounds = bound_curve(curve, isolated->lower, isolated->upper);
              if (!point || !bounds) {
                continue;
              }
              Vec3 error;
              for (int axis = 0; axis < 3; ++axis) {
                error[axis] = std::max((*point)[axis] - bounds->min[axis],
                                       bounds->max[axis] - (*point)[axis]);
              }
              if (std::nextafter(length(error), INFINITY) <= options.discovery.tolerance.distance / 16) {
                require(!tangent_parameter);
                tangent_parameter = t;
              }
            }
            // When two exact sections meet at this tangent, the rounded
            // source and mapped brackets may touch at the native tangent
            // parameter. Carry that parameter to both branches.
            require(same_bracket || tangent_parameter.has_value());
          }
          const auto [lo, hi] = std::minmax(border.start, border.end);
          require(lo <= isolated->lower && isolated->upper <= hi);
          double lower = isolated->lower, upper = isolated->upper;
          if (native.rounded_generator) {
            // Enclose both roots in a single interval of stable endpoint
            // signs. Every interpolated generator still crosses just once.
            bool certified = false;
            double margin = 128 * std::numeric_limits<double>::epsilon() *
                            std::max({1., std::abs(lower), std::abs(upper)});
            for (int retry = 0; retry < 8; ++retry, margin *= 2) {
              lower = std::nextafter(isolated->lower - margin, -INFINITY);
              upper = std::nextafter(isolated->upper + margin, INFINITY);
              if (!(lo < lower && upper < hi)) {
                break;
              }
              if (lifted_sign(lower) == (border.start < border.end ? first : last) &&
                  lifted_sign(upper) == (border.start < border.end ? last : first))
              {
                certified = true;
                break;
              }
            }
            require(certified);
          }
          double parameter = tangent_parameter.value_or(isolated->parameter);
          if (native.rounded_generator) {
            // The regular solver on the neighboring face uses the native
            // line/quadric representative for this same original edge.
            visit();
            const auto canonical = intersect_line_quadric(curve, border, supports[1 - owner]);
            require(canonical && canonical->state == EdgePlaneState::Points && !canonical->tangent);
            std::optional<double> match;
            for (double t : canonical->parameters) {
              if (lower <= t && t <= upper) {
                require(!match);
                match = t;
              }
            }
            require(match.has_value());
            parameter = *match;
          }
          roots.push_back({parameter, lower, upper});
        }
      }
      else {
        return {};
      }
      for (const auto &[t, lower, upper] : roots) {
        if (curve.kind == CurveKind::Conic && owner >= 0 &&
            height_domains[1 - owner] &&
            detail::conic_root_outside_cylinder_height(
                curve, supports[1 - owner], *height_domains[1 - owner], {lower, upper}, conic_work))
        {
          const Surface &opposing = supports[1 - owner];
          const SurfaceDomain &domain = *height_domains[1 - owner];
          // A rounded rim has two position equations. Discard the event only
          // after the crossing of each equation is proved outside the wall.
          if (!rim_translation ||
              detail::conic_cylinder_root_height_sign(
                  curve, opposing, domain.min[1], {lower, upper}, conic_work, &*rim_translation) ==
                  -1 ||
              detail::conic_cylinder_root_height_sign(
                  curve, opposing, domain.max[1], {lower, upper}, conic_work, &*rim_translation) ==
                  1)
          {
            continue;
          }
        }
        const Id endpoint = lower != upper ? 0 :
                            t == border.start ? border.vertices[0] :
                            t == border.end   ? border.vertices[1] : 0;
        require(lower == upper ||
                (std::min(border.start, border.end) < lower &&
                 upper < std::max(border.start, border.end)));
        const Vec3 point = endpoint ? vertex(source, endpoint)->position : evaluate(curve, t);
        std::optional<int> phase;
        const auto match_cardinal = [&](const auto &line, const Expansion &constant,
                                        const Expansion &slope) {
          for (int candidate = 0; candidate < 4; ++candidate) {
            visit();
            if (detail::factor_conic_cardinal_matches_line(
                    *section, candidate, line, constant, slope))
            {
              require(!phase);
              phase = candidate;
            }
          }
        };
        if (authored_line) {
          match_cardinal(*native.generator, (*authored_line)[0], (*authored_line)[1]);
        }
        else if (line_constant && line_slope) {
          match_cardinal(curve, *line_constant, *line_slope);
        }
        else if (lower == upper) {
          const auto jet = detail::native_endpoint_jet(curve, t, 1);
          require(jet.has_value());
          match_cardinal(
              Curve{0, CurveKind::Line, jet->origin, jet->offset}, {-jet->parameter}, {1});
        }
        std::optional<SurfaceDomain> enclosure;
        require(!phase || !native.rounded_generator);
        if (!phase) {
          auto bounds = bound_curve(curve, lower, upper);
          if (bounds && native.lift_error) {
            for (int axis = 0; axis < 3; ++axis) {
              bounds->min[axis] = std::nextafter(bounds->min[axis] - native.lift_error, -INFINITY);
              bounds->max[axis] = std::nextafter(bounds->max[axis] + native.lift_error, INFINITY);
            }
          }
          // The exact factor retains the carrier cylinder's radial phase.
          enclosure = bounds ? detail::enclose_quadric_chart(
                                   cylinder, *bounds, SurfaceDomain{{0, 0}, {period, 0}}) :
                               std::nullopt;
          require(enclosure.has_value());
        }
        add({0, point, {{id, t}}, endpoint}, phase, enclosure);
      }
    }

    const std::vector<std::pair<double, Stop>> ordered(stops.begin(), stops.end());
    std::vector<Vec3> witnesses;
    if (ordered.empty()) {
      witnesses.push_back(evaluate(conic, quarter));
    }
    else {
      for (size_t i = 0; i < ordered.size(); ++i) {
        const Stop &left = ordered[i].second, &right = ordered[(i + 1) % ordered.size()].second;
        const double offset = i + 1 == ordered.size() ? period : 0;
        const double witness = std::midpoint(left.upper, right.lower + offset);
        require(left.upper < witness && product_sum_sign({{right.lower}, {offset}, {-witness}}) == 1);
        witnesses.push_back(evaluate(conic, witness));
      }
    }
    const ClassificationTolerance tolerance{options.discovery.tolerance.distance,
                                            options.discovery.tolerance.angle};
    const auto first = classify_face_trim_points(source, ids[0], witnesses, tolerance);
    const auto second = classify_face_trim_points(source, ids[1], witnesses, tolerance);
    require(first && second);
    for (size_t i = 0; i < witnesses.size(); ++i) {
      visit();
      if ((*first)[i] == PointClassification::Outside ||
          (*second)[i] == PointClassification::Outside)
      {
        continue;
      }
      require(!ordered.empty() && (*first)[i] == PointClassification::Inside &&
              (*second)[i] == PointClassification::Inside &&
              result.cuts.size() < options.max_intervals &&
              result.visits < options.max_map_visits &&
              result.segments < options.max_map_segments);
      const auto &[a, start] = ordered[i];
      const auto &[end, finish] = ordered[(i + 1) % ordered.size()];
      const double b = i + 1 == ordered.size() ? end + period : end;
      const auto endpoint_agrees = [&](const Stop &stop, const double t) {
        const Vec3 original = result.events[stop.event - 1].position;
        const Vec3 mapped = evaluate(conic, t);
        return length(mapped - original) <= tolerance.distance / 16;
      };
      require(endpoint_agrees(start, a) && endpoint_agrees(finish, b));
      const Edge range{0, 0, {}, a, b};
      const auto maps = map_intersection_curve(
          conic, range, supports, options.charts,
          {tolerance.distance, options.max_map_segments - result.segments,
           options.max_map_visits - result.visits});
      require(maps.status == ParameterCurveStatus::Verified && maps.curves[0] && maps.curves[1]);
      result.visits += maps.visited;
      result.segments += maps.segments;
      IntersectionCurve cut{Id(result.cuts.size() + 1), conic, a, b, start.event, finish.event, {}};
      for (int side = 0; side < 2; ++side) {
        cut.uses.push_back(
            {ids[side], false, std::make_shared<Curve>(*maps.curves[side]), tolerance.distance});
      }
      result.cuts.push_back(std::move(cut));
    }
  }
  result.junction_visits = options.discovery.max_junction_visits - work;
  std::set<Id> retained;
  for (const auto &cut : result.cuts) {
    visit();
    retained.insert(cut.first_event);
    retained.insert(cut.last_event);
  }
  std::vector<detail::RegularRimRoot> proved_rims;
  for (const auto &event : result.events) {
    if (!retained.contains(event.id)) {
      continue;
    }
    for (const auto &hit : event.attachments) {
      visit();
      const auto &native = borders.at(hit.edge);
      if (native.rounded_generator) {
        const int side = native.owner;
        proved_rims.push_back(
            {event.id, hit.edge, ids[side], supports[1 - side].id, hit.parameter});
      }
    }
  }
  result.conic_visits = options.discovery.max_conic_visits - conic_work;
  r_rims = std::move(proved_rims);
  return result;
}
catch (const std::exception &) {
  return {};
}

std::optional<IntersectionGraphResult> build_planar_quadric_graph(
    const Model &source,
    Id plane_face,
    Id quadric_face,
    PlanarQuadricGraphOptions options,
    SurfaceKind kind,
    std::string *error)
try {
  auto mapped = map_planar_quadric_pair(source, plane_face, quadric_face, options, kind);
  if (mapped.cuts.empty()) return IntersectionGraphResult{source,{},{},{}};
  std::string message;
  auto graph = build_intersection_graph(source,mapped.events,mapped.cuts,
      options.discovery.tolerance.distance,&message,options.discovery.max_events);
  if (!graph) throw std::runtime_error("Curved graph: "+message);
  return graph;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}
}  // namespace
std::optional<IntersectionGraphResult> build_planar_sphere_graph(
    const Model &source, Id plane_face, Id sphere_face,
    PlanarSphereGraphOptions options, std::string *error)
{
  return build_planar_quadric_graph(source,plane_face,sphere_face,options,SurfaceKind::Sphere,error);
}
std::optional<IntersectionGraphResult> build_planar_cylinder_graph(
    const Model &source, Id plane_face, Id cylinder_face,
    PlanarQuadricGraphOptions options, std::string *error)
{
  return build_planar_quadric_graph(source,plane_face,cylinder_face,options,SurfaceKind::Cylinder,error);
}

namespace {
struct IndependentSplinePair {
  detail::SplinePlaneFaceCuts section;
  size_t chart_visits = 0;
};

std::vector<std::optional<IndependentSplinePair>> collect_spline_pairs_in_parallel(
    const Model &source,
    std::span<const PlanarQuadricFacePair> pairs,
    const PlanarQuadricBatchOptions &options,
    const detail::SplinePlanePairCache &plane_cache,
    const std::map<Id, std::set<Id>> *coplanar_edges = nullptr) try
{
  const size_t count = pairs.size();
  const size_t hardware_threads = std::thread::hardware_concurrency();
  const int thread_override = BLI_system_num_threads_override_get();
  const size_t available_threads = thread_override > 0 ?
                                       std::min(hardware_threads, size_t(thread_override)) :
                                       hardware_threads;
  const size_t workers = std::min<size_t>({8, count, available_threads});
  if (count < 4 || workers < 2 || options.max_surface_box_visits / count < 8192) {
    return {};
  }
  // Give each pair a fixed share so the aggregate remains bounded and
  // thread scheduling does not affect discovery or event order. Keep
  // completed proofs even when another pair needs more than its share.
  BoundaryPlaneOptions discovery = options.discovery;
  discovery.max_conic_visits /= count;
  discovery.max_junction_visits /= count;
  discovery.max_spline_visits /= count;
  discovery.max_spline_coefficient_updates /= count;
  discovery.max_events /= count;
  const size_t chart_limit = options.max_surface_box_visits / count;
  const size_t map_limit = options.max_map_visits / count;
  const size_t segment_limit = std::min(size_t(4096), options.max_map_segments / count);
  const size_t cut_limit = std::min(options.max_intervals, options.max_cuts / count);
  if (!discovery.max_junction_visits || !discovery.max_events || !map_limit ||
      !segment_limit || !cut_limit)
  {
    return {};
  }

  // Concurrent native solves can keep using their serial collector if
  // another batch already has workers running.
  static std::mutex worker_pool;
  const std::unique_lock lock(worker_pool, std::try_to_lock);
  if (!lock.owns_lock()) {
    return {};
  }
  const detail::ScopedParameterCurveProofs source_proofs;
  const detail::ScopedSourceValidation validated_source(source);
  if (!validated_source.valid()) {
    return {};
  }
  detail::ParameterCurveProofCache completed_proofs;
  source_proofs.copy_completed_proofs(completed_proofs);
  std::vector<std::optional<IndependentSplinePair>> results(count);
  std::atomic_size_t next = 0;
  std::atomic_bool failed = false;
  const auto collect = [&]() {
    try {
      const detail::ScopedParameterCurveProofs parameter_proofs(completed_proofs);
      const detail::ScopedSourceValidation validation(source, validated_source);
      const detail::ScopedSplineFaceTrims face_trims(source);
      while (!failed.load(std::memory_order_relaxed)) {
        const size_t index = next.fetch_add(1, std::memory_order_relaxed);
        if (index >= count) {
          return;
        }
        const PlanarQuadricFacePair &pair = pairs[index];
        size_t work = chart_limit;
        try {
          // Each speculative pair has its own budget, independent of worker order.
          auto section = [&]() {
            if (!coplanar_edges) {
              return detail::collect_spline_spline_face_cuts(
                  source, {pair.plane_face, pair.quadric_face}, pair.charts, discovery,
                  map_limit, cut_limit, work, segment_limit, &plane_cache);
            }
            const auto edges = coplanar_edges->find(pair.plane_face);
            return detail::collect_spline_plane_face_cuts(
                source, pair.quadric_face, pair.plane_face, pair.charts[1], discovery, map_limit,
                cut_limit, &work, segment_limit,
                edges == coplanar_edges->end() ? nullptr : &edges->second,
                std::ranges::binary_search(options.planar_contact_projections, pair.plane_face));
          }();
          if (work <= chart_limit && section.events.size() <= discovery.max_events &&
              section.cuts.size() <= cut_limit && section.verification_visits <= map_limit &&
              section.fitted_segments <= segment_limit &&
              section.junction_visits <= discovery.max_junction_visits &&
              section.spline_visits <= discovery.max_spline_visits &&
              section.spline_coefficient_updates <= discovery.max_spline_coefficient_updates)
          {
            results[index].emplace(IndependentSplinePair{std::move(section), chart_limit - work});
          }
        }
        catch (const std::runtime_error &) {
          // Retry this pair with the remaining shared work during ordered collection.
        }
      }
    }
    catch (...) {
      failed.store(true, std::memory_order_relaxed);
    }
  };
  {
    std::vector<std::jthread> threads;
    threads.reserve(workers - 1);
    for (size_t index = 1; index < workers; ++index) {
      threads.emplace_back(collect);
    }
    collect();
  }
  if (failed.load(std::memory_order_relaxed)) {
    return {};
  }
  return results;
}
catch (...) {
  // Speculative workers never change the source or publish a partial graph.
  return {};
}

template<typename Pair>
std::optional<IntersectionGraphResult> collect_planar_quadric_graph_batch(
    const Model &source, std::span<const Pair> pairs,
    PlanarQuadricBatchOptions options, std::optional<SurfaceKind> kind, std::string *error,
    bool allow_analytic = false, bool *used_parallel_collection = nullptr) try
{
  if (pairs.empty() || !options.max_pairs || options.max_pairs > 4096 ||
      pairs.size() > options.max_pairs || !options.max_cuts || options.max_cuts > 4096 ||
      !options.max_map_segments ||
      options.max_map_segments > PlanarQuadricBatchOptions::max_total_map_segments ||
      !options.max_map_visits || options.max_map_visits > 1048576)
    throw std::runtime_error("Invalid curved graph batch size or work policy");
  std::vector<Pair> ordered(pairs.begin(),pairs.end());
  auto curved_face = [](const auto &pair) {
    if constexpr (requires { pair.sphere_face; }) return pair.sphere_face;
    else if constexpr (requires { pair.cylinder_face; }) return pair.cylinder_face;
    else return pair.quadric_face;
  };
  auto key = [&](const auto &pair) { return std::pair{pair.plane_face,curved_face(pair)}; };
  std::set<std::pair<Id, Id>> coplanar;
  std::set<std::pair<Id, Id>> plane_sweeps;
  std::set<std::pair<Id, Id>> spline_pairs;
  std::set<std::pair<Id, Id>> matching_sweeps;
  if (allow_analytic) {
    for (const auto &pair : ordered) {
      const Face *a = face(source, pair.plane_face), *b = face(source, curved_face(pair));
      const Surface *first = a ? surface(source, a->surface) : nullptr;
      const Surface *second = b ? surface(source, b->surface) : nullptr;
      if (!first || !second) {
        continue;
      }
      if (first->kind == SurfaceKind::BSpline && second->kind == SurfaceKind::BSpline) {
        spline_pairs.insert(key(pair));
        if (first->spline->u_count > size_t(first->spline->u_degree + 1)) {
          const auto a = detail::uniform_axis_aligned_spline_sweep(*first);
          const auto b = detail::uniform_axis_aligned_spline_sweep(*second);
          if (a && b && detail::have_same_spline_sweep_profile(*first, *a, *second, *b)) {
            matching_sweeps.insert(key(pair));
          }
        }
      }
      if (first->kind != SurfaceKind::Plane) {
        continue;
      }
      if (second->kind != SurfaceKind::Plane) {
        if (detail::axis_aligned_spline_sweep(*second)) {
          plane_sweeps.insert(key(pair));
        }
        continue;
      }
      const Curve u{0, CurveKind::Line, second->origin, second->u};
      const Curve v{0, CurveKind::Line, second->origin, second->v};
      if (detail::exact::line_plane_sign(*first, u, 0) == 0 &&
          detail::exact::line_plane_sign(*first, u, 1) == 0 &&
          detail::exact::line_plane_sign(*first, v, 1) == 0)
      {
        coplanar.insert(key(pair));
      }
    }
  }
  // Discover coplanar interfaces first. Complete the plane/spline pairs
  // before two spline faces need to reuse their boundary crossings.
  std::sort(ordered.begin(), ordered.end(), [&](const auto &a, const auto &b) {
    const auto left = key(a), right = key(b);
    return std::tuple{!coplanar.contains(left), spline_pairs.contains(left),
                      matching_sweeps.contains(left), left.first, !plane_sweeps.contains(left),
                      left.second} <
           std::tuple{!coplanar.contains(right), spline_pairs.contains(right),
                      matching_sweeps.contains(right), right.first, !plane_sweeps.contains(right),
                      right.second};
  });
  for (size_t i = 0; i < ordered.size(); ++i)
    if (!ordered[i].plane_face || !curved_face(ordered[i]) ||
        (i && key(ordered[i]) == key(ordered[i-1])))
      throw std::runtime_error("Missing or repeated curved graph face pair");
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  std::vector<std::array<Id,2>> event_supports;
  std::vector<detail::RegularRimRoot> regular_rims;
  size_t visits = 0, segments = 0, conic_visits = 0;
  size_t regular_chart_work = options.max_surface_box_visits;
  size_t junction_visits = 0,coplanar_pairs = 0;
  size_t spline_visits = 0, spline_coefficients = 0;
  std::map<Id, std::set<Id>> coplanar_edges;
  std::map<Id, std::set<Id>> resolved_plane_rims;
  detail::SplinePlanePairCache plane_cache;
  const detail::ScopedSplineFaceTrims face_trims(source);
  // Keep the cap pair that actually resolved each retained native rim.
  struct CoplanarRim {
    Id cap, other_cap, edge;
    auto operator<=>(const CoplanarRim &) const = default;
  };
  std::map<Id, std::set<CoplanarRim>> coplanar_rims;
  const auto shared_coplanar_rims = [&](const auto &pair,
                                       const BoundaryPlaneOptions &policy,
                                       size_t &proof_work) {
    const std::array ids{pair.plane_face, curved_face(pair)};
    const auto first = coplanar_rims.find(ids[0]), second = coplanar_rims.find(ids[1]);
    if (first == coplanar_rims.end() || second == coplanar_rims.end()) {
      return false;
    }
    for (const auto &a : first->second) {
      if (!proof_work) {
        return false;
      }
      --proof_work;
      for (auto b = second->second.lower_bound({a.other_cap, a.cap, 0});
           b != second->second.end() && b->cap == a.other_cap && b->other_cap == a.cap; ++b)
      {
        if (!proof_work) {
          return false;
        }
        --proof_work;
        const Surface &plane = *surface(source, face(source, a.cap)->surface);
        if (detail::prove_coplanar_spline_rim_contact(
                source, ids, pair.charts, plane, {a.edge, b->edge}, policy, proof_work))
        {
          return true;
        }
      }
    }
    return false;
  };
  std::vector<std::optional<IndependentSplinePair>> parallel_sections;
  size_t parallel_start = 0, parallel_until = 0;
  std::vector<size_t> planar_pair_indices;
  std::vector<std::optional<IndependentSplinePair>> planar_sections;
  size_t planar_batch_end = 0;
  const auto spline_face = [&](Id id) {
    const Face *boundary = face(source, id);
    const Surface *support = boundary ? surface(source, boundary->surface) : nullptr;
    return support && support->kind == SurfaceKind::BSpline;
  };
  const auto independent_spline_pair = [&](const auto &pair) {
    return spline_face(pair.plane_face) && spline_face(curved_face(pair)) &&
           !(coplanar_rims.contains(pair.plane_face) && coplanar_rims.contains(curved_face(pair)));
  };
  bool has_spline_events = false;
  bool has_paired_line_events = false;
  for (const auto &pair : ordered) {
    const Face *other = allow_analytic ? face(source,curved_face(pair)) : nullptr;
    const Surface *support = other ? surface(source,other->surface) : nullptr;
    const bool planar = support && support->kind == SurfaceKind::Plane;
    const bool spline = support && support->kind == SurfaceKind::BSpline;
    const Face *primary = allow_analytic ? face(source,pair.plane_face) : nullptr;
    const Surface *primary_support = primary ? surface(source,primary->surface) : nullptr;
    const bool spline_pair = spline && primary_support && primary_support->kind == SurfaceKind::BSpline;
    const bool mixed_spline_pair = primary_support && support &&
        detail::mixed_spline_contour_pair(primary_support->kind, support->kind);
    const bool cone_sphere = primary_support && support &&
                             detail::cone_sphere_pair(primary_support->kind, support->kind);
    const bool quadric_pair = primary_support && support &&
                              detail::regular_quadric_kind(primary_support->kind) &&
                              detail::regular_quadric_kind(support->kind);
    const bool cylinders = quadric_pair && primary_support->kind == SurfaceKind::Cylinder &&
                           support->kind == SurfaceKind::Cylinder;
    const bool conical_pair = primary_support && support &&
                              detail::conical_generator_pair(primary_support->kind, support->kind);
    if (!planar && (visits >= options.max_map_visits ||
                    (!spline && segments >= options.max_map_segments)))
      throw std::runtime_error("Curved graph batch exhausted its shared fitting budget");
    PlanarQuadricGraphOptions remaining;
    remaining.discovery = options.discovery;
    remaining.discovery.max_conic_visits -= conic_visits;
    remaining.discovery.max_junction_visits -= junction_visits;
    remaining.discovery.max_spline_visits -= spline_visits;
    remaining.discovery.max_spline_coefficient_updates -= spline_coefficients;
    remaining.charts = pair.charts;
    remaining.max_intervals = options.max_intervals;
    remaining.max_map_visits = options.max_map_visits-visits;
    remaining.max_map_segments = std::min(size_t(4096), options.max_map_segments - segments);
    MappedQuadricPair mapped;
    std::vector<detail::RegularRimRoot> rims;
    if (mixed_spline_pair || cone_sphere) {
      size_t fitting_work = remaining.max_map_visits;
      remaining.max_intervals = std::min(options.max_intervals, options.max_cuts - cuts.size());
      auto section = detail::collect_surface_contours(source,
                                                       {pair.plane_face, curved_face(pair)},
                                                       remaining,
                                                       regular_chart_work,
                                                       fitting_work,
                                                       &pair.charts);
      if (!section && mixed_spline_pair) {
        section = detail::collect_trimmed_spline_quadric_section(
            source, {pair.plane_face, curved_face(pair)}, remaining, regular_chart_work, fitting_work);
      }
      if (!section) {
        throw std::runtime_error("Could not prove a complete contour on the two curved faces");
      }
      mapped.events = std::move(section->events);
      mapped.cuts = std::move(section->cuts);
      has_spline_events |= !mapped.events.empty();
      mapped.visits = remaining.max_map_visits - fitting_work;
      mapped.segments = section->segments;
      mapped.junction_visits = section->junction_visits;
      mapped.conic_visits = section->conic_visits;
      mapped.spline_visits = section->spline_visits;
      mapped.spline_coefficient_updates = section->spline_coefficient_updates;
    }
    else if (spline) {
      const size_t cut_limit = std::min(options.max_intervals, options.max_cuts - cuts.size());
      const size_t allowance = std::min(remaining.discovery.max_junction_visits / 8, size_t(4096));
      size_t proof_work = allowance;
      const auto resolved = resolved_plane_rims.find(pair.plane_face);
      const bool on_completed_rims = spline_pair ?
          shared_coplanar_rims(pair, remaining.discovery, proof_work) :
          resolved != resolved_plane_rims.end() && primary_support && other &&
              detail::spline_plane_contact_uses_resolved_rim(
                  source, *other, *support, *primary_support, resolved->second, proof_work);
      mapped.junction_visits = allowance - proof_work;
      remaining.discovery.max_junction_visits -= mapped.junction_visits;
      if (!on_completed_rims) {
        const auto parallel_budget = [&]() {
          auto budget = options;
          budget.discovery = remaining.discovery;
          budget.discovery.max_events -= events.size();
          budget.max_cuts -= cuts.size();
          budget.max_map_visits = remaining.max_map_visits;
          budget.max_map_segments -= segments;
          budget.max_surface_box_visits = regular_chart_work;
          return budget;
        };
        const auto take_parallel_section = [&](std::optional<IndependentSplinePair> &prepared)
            -> std::optional<detail::SplinePlaneFaceCuts> {
          if (!prepared || prepared->chart_visits > regular_chart_work) {
            return {};
          }
          auto &section = prepared->section;
          if (section.events.size() > options.discovery.max_events - events.size() ||
              section.cuts.size() > cut_limit ||
              section.verification_visits > remaining.max_map_visits ||
              section.fitted_segments > remaining.max_map_segments ||
              section.junction_visits > remaining.discovery.max_junction_visits ||
              section.spline_visits > remaining.discovery.max_spline_visits ||
              section.spline_coefficient_updates > remaining.discovery.max_spline_coefficient_updates)
          {
            return {};
          }
          *used_parallel_collection = true;
          regular_chart_work -= prepared->chart_visits;
          return std::move(section);
        };
        auto section = [&]() {
          if (spline_pair) {
            if constexpr (std::is_same_v<Pair, PlanarQuadricFacePair>) {
              const size_t index = &pair - ordered.data();
              if (used_parallel_collection && index >= parallel_until &&
                  independent_spline_pair(pair))
              {
                // These consecutive pairs only read completed planar cuts.
                const auto pending = std::span<const Pair>(ordered).subspan(index);
                // Leave enough of the shared budget per pair for its trim proof.
                const size_t batch_size = std::clamp(
                    regular_chart_work / 8192, size_t(4), size_t(24));
                const auto batch = pending.first(std::min(pending.size(), batch_size));
                const size_t count = std::ranges::find_if_not(batch, independent_spline_pair) -
                                     batch.begin();
                parallel_start = index;
                parallel_until = index + count;
                parallel_sections = collect_spline_pairs_in_parallel(
                    source, pending.first(count), parallel_budget(), plane_cache);
              }
              if (used_parallel_collection && index >= parallel_start &&
                  index - parallel_start < parallel_sections.size())
              {
                if (auto prepared = take_parallel_section(parallel_sections[index - parallel_start])) {
                  return std::move(*prepared);
                }
              }
            }
            return detail::collect_spline_spline_face_cuts(
                source, {pair.plane_face, curved_face(pair)}, pair.charts, remaining.discovery,
                remaining.max_map_visits, cut_limit, regular_chart_work,
                remaining.max_map_segments, &plane_cache);
          }
          if constexpr (std::is_same_v<Pair, PlanarQuadricFacePair>) {
            if (used_parallel_collection) {
              const size_t index = &pair - ordered.data();
              if (index >= planar_batch_end) {
                // The sorted coplanar prefix is complete. Candidate cuts can be discovered
                // independently. An earlier accepted rim can still make a later pair redundant.
                std::vector<Pair> requests;
                planar_pair_indices.clear();
                constexpr size_t batch_size = 24;
                for (planar_batch_end = index;
                     planar_batch_end < ordered.size() && requests.size() < batch_size;
                     ++planar_batch_end)
                {
                  const auto &candidate = ordered[planar_batch_end];
                  if (spline_face(curved_face(candidate)) &&
                      surface(source, face(source, candidate.plane_face)->surface)->kind ==
                          SurfaceKind::Plane)
                  {
                    requests.push_back(candidate);
                    planar_pair_indices.push_back(planar_batch_end);
                  }
                }
                planar_sections = collect_spline_pairs_in_parallel(
                    source, requests, parallel_budget(), plane_cache, &coplanar_edges);
              }
              const auto found = std::ranges::lower_bound(planar_pair_indices, index);
              if (found != planar_pair_indices.end() && *found == index && !planar_sections.empty())
              {
                if (auto prepared = take_parallel_section(
                        planar_sections[found - planar_pair_indices.begin()]))
                {
                  return std::move(*prepared);
                }
              }
            }
          }
          return detail::collect_spline_plane_face_cuts(
              source, curved_face(pair), pair.plane_face, pair.charts[1], remaining.discovery,
              remaining.max_map_visits, cut_limit, &regular_chart_work, remaining.max_map_segments,
              coplanar_edges.contains(pair.plane_face) ? &coplanar_edges.at(pair.plane_face) :
                                                        nullptr,
              std::ranges::binary_search(options.planar_contact_projections, pair.plane_face));
        }();
        if (!spline_pair && !section.events.empty() && !section.cuts.empty()) {
          const std::array key{curved_face(pair), pair.plane_face};
          plane_cache.pairs.emplace(key, section);
        }
        mapped.events = std::move(section.events);
        has_spline_events |= !mapped.events.empty();
        mapped.cuts = std::move(section.cuts);
        mapped.visits = section.verification_visits;
        mapped.segments = section.fitted_segments;
        mapped.junction_visits += section.junction_visits;
        spline_visits += section.spline_visits;
        spline_coefficients += section.spline_coefficient_updates;
        if (!spline_pair) {
          // A later patch can meet this plane at the same complete original
          // rim without requiring a second cut into the planar face.
          for (const IntersectionCurve &cut : mapped.cuts) {
            if (mapped.junction_visits >= options.discovery.max_junction_visits - junction_visits) {
              break;
            }
            ++mapped.junction_visits;
            if (!cut.source_edge) {
              continue;
            }
            const Edge &rim = *edge(source, cut.source_edge);
            if (std::minmax(cut.start, cut.end) == std::minmax(rim.start, rim.end)) {
              resolved_plane_rims[pair.plane_face].insert(rim.id);
            }
          }
        }
      }
    }
    else if (planar) {
      if (coplanar.contains(key(pair))) {
        if (options.discovery.max_junction_visits-junction_visits <= 4 || visits == options.max_map_visits)
          throw std::runtime_error("Analytic coplanar batch exhausted discovery/trim work");
        junction_visits += 4;
        CoplanarInterfaceOptions policy;
        policy.crossings.distance_tolerance = options.discovery.tolerance.distance;
        policy.crossings.angle_tolerance = options.discovery.tolerance.angle;
        policy.crossings.max_events = options.discovery.max_events;
        policy.crossings.max_pairs = std::max(size_t(1),size_t(262144)-coplanar_pairs);
        policy.crossings.max_junction_visits = options.discovery.max_junction_visits-junction_visits;
        policy.max_edges = options.discovery.max_edges;
        policy.max_cuts = options.max_intervals;
        policy.max_trim_visits = options.max_map_visits-visits;
        std::string message;
        auto section = intersect_coplanar_face_interfaces(source,pair.plane_face,curved_face(pair),policy,&message);
        if (!section) throw std::runtime_error("Analytic coplanar pair: "+message);
        junction_visits += section->junction_visits; coplanar_pairs += section->compared_pairs;
        if (coplanar_pairs > 262144) throw std::runtime_error("Analytic coplanar batch exceeded border-pair work");
        mapped.visits = section->trim_visits;
        const std::array caps{pair.plane_face, curved_face(pair)};
        for (int side = 0; side < 2; ++side) {
          const Face &original = *face(source, caps[side]);
          auto &examined = coplanar_edges[caps[1 - side]];
          const auto add_rim = [&](const std::vector<Coedge> &loop) {
            for (const Coedge &use : loop) {
              if (junction_visits == options.discovery.max_junction_visits) {
                throw std::runtime_error("Analytic coplanar rim work exhausted");
              }
              ++junction_visits;
              examined.insert(use.edge);
            }
          };
          add_rim(original.outer);
          for (const auto &hole : original.holes) {
            add_rim(hole);
          }
        }
        for (const IntersectionCurve &cut : section->cuts) {
          if (!cut.source_edge) {
            continue;
          }
          if (cut.curve.kind != CurveKind::Line) {
            continue;
          }
          for (int side = 0; side < 2; ++side) {
            const bool native_cap = std::ranges::any_of(cut.uses, [&](const auto &use) {
              return use.face == caps[side] && use.source_boundary;
            });
            const bool opposite_split = std::ranges::any_of(cut.uses, [&](const auto &use) {
              return use.face == caps[1 - side] && !use.source_boundary;
            });
            if (!native_cap || !opposite_split) {
              continue;
            }
            for (const auto &use : cut.uses) {
              if (use.source_boundary && use.face != caps[side] &&
                  surface(source, face(source, use.face)->surface)->kind == SurfaceKind::BSpline)
              {
                coplanar_rims[use.face].insert({caps[side], caps[1 - side], cut.source_edge});
              }
            }
          }
        }
        mapped.events = std::move(section->events); mapped.cuts = std::move(section->cuts);
      }
      else {
        auto section = intersect_planar_faces(source,pair.plane_face,curved_face(pair),
                                             remaining.discovery,options.max_intervals);
        if (section.status != BoundaryPlaneStatus::Resolved)
          throw std::runtime_error("Analytic planar pair: "+section.message);
        mapped.events = std::move(section.events); mapped.cuts = std::move(section.cuts);
        mapped.junction_visits = section.junction_visits;
        spline_visits += section.spline_visits;
        spline_coefficients += section.spline_coefficient_updates;
      }
    }
    else if (quadric_pair || conical_pair) {
      std::optional<MappedQuadricPair> parallel;
      if (cylinders) {
        try {
          parallel = map_parallel_cylinder_pair(source, pair.plane_face, curved_face(pair), remaining);
        }
        catch (const std::runtime_error &) {
          // A general regular section can still produce a proved finite cut.
        }
        if (!parallel) {
          parallel = map_factored_cylinder_pair(
              source, {pair.plane_face, curved_face(pair)}, remaining, rims);
        }
      }
      if (parallel) {
        mapped = std::move(*parallel);
      }
      else {
        const std::array ids{pair.plane_face, curved_face(pair)};
        size_t fitting_work = remaining.max_map_visits;
        size_t conic_work = remaining.discovery.max_conic_visits;
        std::optional<detail::RegularSurfaceCuts> fitted;
        if (cylinders || conical_pair) {
          fitted = detail::collect_regular_surface_cuts(
              source, ids, remaining, regular_chart_work, fitting_work, conic_work);
        }
        if (!fitted && conical_pair) {
          throw std::runtime_error("Could not prove the complete section at the original cone seams");
        }
        if (!fitted) {
          fitted = detail::collect_trimmed_quadric_section(
              source, ids, remaining, regular_chart_work, fitting_work, conic_work);
        }
        mapped.junction_visits = fitted->junction_visits;
        mapped.events = std::move(fitted->events);
        mapped.cuts = std::move(fitted->cuts);
        mapped.segments = fitted->segments;
        mapped.visits = remaining.max_map_visits - fitting_work;
        mapped.conic_visits = remaining.discovery.max_conic_visits - conic_work;
        rims = std::move(fitted->rims);
      }
    }
    else
      mapped = map_planar_quadric_pair(source,
                                       pair.plane_face,
                                       curved_face(pair),
                                       remaining,
                                       kind,
                                       size_t(262144) - coplanar_pairs);
    if (mapped.events.size() > options.discovery.max_events - events.size() ||
        mapped.cuts.size() > options.max_cuts - cuts.size())
      throw std::runtime_error("Curved graph batch exceeded its shared event/cut budget");
    if (mapped.segments > remaining.max_map_segments)
      throw std::runtime_error("Curved graph batch exceeded its fitted segment budget");
    visits += mapped.visits; segments += mapped.segments;
    conic_visits += mapped.conic_visits;
    junction_visits += mapped.junction_visits; coplanar_pairs += mapped.compared_pairs;
    spline_visits += mapped.spline_visits;
    spline_coefficients += mapped.spline_coefficient_updates;
    has_spline_events |= mapped.spline_visits && !mapped.events.empty();
    std::map<Id,Id> remap;
    for (auto &event : mapped.events) {
      has_paired_line_events |= event.attachments.size() == 2 &&
                                event.attachments[0].crossing_line &&
                                event.attachments[1].crossing_line;
      const Id id = Id(events.size()+1);
      remap.emplace(event.id,id); event.id = id;
      events.push_back(std::move(event));
      event_supports.push_back({face(source,pair.plane_face)->surface,face(source,curved_face(pair))->surface});
    }
    for (auto &rim : rims) {
      rim.event = remap.at(rim.event);
      regular_rims.push_back(rim);
    }
    for (auto &cut : mapped.cuts) {
      cut.id = Id(cuts.size()+1);
      cut.first_event = remap.at(cut.first_event);
      cut.last_event = remap.at(cut.last_event);
      cuts.push_back(std::move(cut));
    }
  }
  if (cuts.empty()) return IntersectionGraphResult{source,{},{},{}};
  if (allow_analytic) {
    // Keep finite cut endpoints and certified overlaps of existing borders.
    // Other discovery candidates must not partition native borders or block
    // identity reconciliation for an actual cut endpoint at the same root.
    auto visit = [&]() {
      if (junction_visits == options.discovery.max_junction_visits)
        throw std::runtime_error("Analytic event incidence work exceeded");
      ++junction_visits;
    };
    std::set<Id> referenced;
    for (const auto &cut : cuts) { visit(); referenced.insert(cut.first_event); referenced.insert(cut.last_event); }
    for (const auto &event : events) {
      if (event.straight_border_contact) {
        visit();
        referenced.insert(event.id);
      }
    }
    if (referenced.size() != events.size()) {
      std::vector<IntersectionEvent> kept;
      std::vector<std::array<Id,2>> supports;
      for (size_t i = 0; i < events.size(); ++i) {
        visit();
        if (!referenced.contains(events[i].id)) continue;
        kept.push_back(std::move(events[i])); supports.push_back(event_supports[i]);
      }
      if (kept.size() != referenced.size()) throw std::runtime_error("Analytic cut endpoint identity is missing");
      events = std::move(kept); event_supports = std::move(supports);
    }

    reconcile_regular_rim_roots(
        source, events, event_supports, regular_rims, options.discovery.tolerance.distance, visit);
    if (has_paired_line_events) {
      certify_paired_line_reports(source, events, options.discovery.tolerance.distance, visit);
    }
    if (has_spline_events) {
      certify_shared_rounded_line_hits(source, events, event_supports,
                                       options.discovery.tolerance.distance, visit);
      size_t fit_work = options.max_map_visits - visits;
      reconcile_spline_crossings_on_planar_rims(
          source, events, cuts, event_supports, options.discovery.tolerance.distance, fit_work, visit);
      visits = options.max_map_visits - fit_work;
    }
    auto remaining = options.discovery;
    remaining.max_junction_visits -= junction_visits;
    remaining.max_spline_visits -= spline_visits;
    remaining.max_spline_coefficient_updates -= spline_coefficients;
    if (has_spline_events) {
      detail::reconcile_saved_spline_border_roots(source, events, event_supports, remaining);
    }
    const size_t reused_work = detail::reconcile_reused_boundary_roots(source,events,cuts,event_supports,remaining);
    remaining.max_junction_visits -= reused_work;
    detail::reconcile_generator_boundary_roots(source,events,cuts,event_supports,remaining);
  }
  std::string message;
  auto graph = build_intersection_graph(source,events,cuts,
      options.discovery.tolerance.distance,&message,options.discovery.max_events);
  if (!graph) throw std::runtime_error("Curved graph batch reconciliation: "+message);
  return graph;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

}  // namespace
std::optional<IntersectionGraphResult> build_planar_sphere_graph_batch(
    const Model &source, std::span<const PlanarSphereFacePair> pairs,
    PlanarSphereBatchOptions options, std::string *error)
{
  return collect_planar_quadric_graph_batch(source,pairs,options,SurfaceKind::Sphere,error);
}
std::optional<IntersectionGraphResult> build_planar_cylinder_graph_batch(
    const Model &source, std::span<const PlanarCylinderFacePair> pairs,
    PlanarQuadricBatchOptions options, std::string *error)
{
  return collect_planar_quadric_graph_batch(source,pairs,options,SurfaceKind::Cylinder,error);
}

std::optional<IntersectionGraphResult> build_planar_quadric_graph_batch(
    const Model &source, std::span<const PlanarQuadricFacePair> pairs,
    PlanarQuadricBatchOptions options, std::string *error)
{
  return collect_planar_quadric_graph_batch(source,pairs,options,std::nullopt,error);
}

std::optional<IntersectionGraphResult> build_analytic_graph_batch(
    const Model &source, std::span<const AnalyticFacePair> pairs,
    PlanarQuadricBatchOptions options, std::string *error) try
{
  if (options.used_parallel_spline_pairs) {
    *options.used_parallel_spline_pairs = false;
  }
  if (pairs.empty() || pairs.size() > 4096 || pairs.size() > options.max_pairs ||
      !options.max_intervals || options.max_intervals > 4096)
    throw std::runtime_error("Invalid analytic graph pair batch or interval budget");
  std::string message;
  const detail::ScopedSourceValidation validation(source, &message);
  if (!validation.valid()) throw std::runtime_error(message);
  std::vector<PlanarQuadricFacePair> normalized;
  for (const auto &pair : pairs) {
    auto ids = pair.faces; auto charts = pair.charts;
    const Face *a = face(source,ids[0]), *b = face(source,ids[1]);
    const Surface *sa = a ? surface(source,a->surface) : nullptr;
    const Surface *sb = b ? surface(source,b->surface) : nullptr;
    if (!sa || !sb || ids[0] == ids[1]) throw std::runtime_error("Invalid analytic graph face identities");
    const bool quadrics = detail::regular_quadric_kind(sa->kind) &&
                          detail::regular_quadric_kind(sb->kind);
    const bool splines = sa->kind == SurfaceKind::BSpline && sb->kind == SurfaceKind::BSpline;
    const bool symmetric = quadrics || splines || detail::conical_generator_pair(sa->kind, sb->kind) ||
                           detail::mixed_spline_contour_pair(sa->kind, sb->kind) ||
                           detail::cone_sphere_pair(sa->kind, sb->kind);
    if ((symmetric && ids[1] < ids[0]) || (!symmetric && (sa->kind != SurfaceKind::Plane ||
        (sb->kind == SurfaceKind::Plane && ids[1] < ids[0])))) {
      std::swap(ids[0],ids[1]); std::swap(charts[0],charts[1]); std::swap(sa,sb);
    }
    if (!symmetric && (sa->kind != SurfaceKind::Plane ||
        (sb->kind != SurfaceKind::Plane && sb->kind != SurfaceKind::Sphere &&
         sb->kind != SurfaceKind::Cylinder && sb->kind != SurfaceKind::Cone &&
         sb->kind != SurfaceKind::BSpline)))
      throw std::runtime_error("Unsupported analytic graph face-pair family");
    normalized.push_back({ids[0],ids[1],charts});
  }
  const std::span<const PlanarQuadricFacePair> requests(normalized);
  if (!options.used_parallel_spline_pairs) {
    return collect_planar_quadric_graph_batch(source, requests, options, std::nullopt, error, true);
  }
  bool used_parallel_collection = false;
  std::string failure;
  auto result = collect_planar_quadric_graph_batch(
      source, requests, options, std::nullopt, &failure, true, &used_parallel_collection);
  if (!result && used_parallel_collection) {
    return collect_planar_quadric_graph_batch(source, requests, options, std::nullopt, error, true);
  }
  *options.used_parallel_spline_pairs = used_parallel_collection;
  if (error && !result) {
    *error = std::move(failure);
  }
  return result;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

}  // namespace blender::solid
