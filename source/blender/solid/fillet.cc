/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_geometry.hh"
#include "SOL_spline.hh"
#include "fillet_intern.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>

namespace blender::solid {
namespace {

/** Recover the circle of a rational quadratic and check its complete homogeneous polynomial. */
std::optional<Curve> rational_circle(const Curve &curve, const Edge &edge, double epsilon)
{
  const auto circle = circle_through(evaluate(curve, edge.start),
                                     evaluate(curve, (edge.start + edge.end) * .5),
                                     evaluate(curve, edge.end));
  if (!circle) {
    return {};
  }
  const double radius = length(circle->u);
  const std::array<Vec3, 3> poles{curve.origin - circle->origin,
                                curve.u - circle->origin,
                                curve.v - circle->origin};
  const double weight_scale = std::max({curve.w.x, curve.w.y, curve.w.z});
  const std::array<double, 3> weights{curve.w.x / weight_scale,
                                      2 * (curve.w.y / weight_scale),
                                      curve.w.z / weight_scale};
  std::array<double, 5> residual{}, scale{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      const double weight = weights[i] * weights[j];
      residual[i + j] += weight * (dot(poles[i], poles[j]) - radius * radius);
      scale[i + j] += weight;
    }
  }
  for (int i = 0; i < 5; ++i) {
    if (!std::isfinite(residual[i]) || std::abs(residual[i]) > epsilon * radius * scale[i]) {
      return {};
    }
  }
  return circle;
}

/** Recover ellipse axes from the homogeneous control triangle of a bounded arc. */
std::optional<std::array<Vec3, 2>> ellipse_axes(const Curve &curve)
{
  if (curve.kind == CurveKind::Conic) {
    return std::array{curve.u, curve.v};
  }
  if (curve.kind != CurveKind::RationalQuadratic) {
    return {};
  }
  const double cosine = curve.w.y / std::sqrt(static_cast<long double>(curve.w.x) * curve.w.z);
  if (!(cosine > 0 && cosine < 1)) {
    return {};
  }
  const double sine_squared = 1 - cosine * cosine;
  return std::array{((curve.u - curve.origin) + (curve.u - curve.v)) *
                        (cosine / (2 * sine_squared)),
                    (curve.v - curve.origin) / (2 * std::sqrt(sine_squared))};
}

/* Offset the end of a straight extrusion whose convex profile mixes lines and circular arcs.
 * A shared affine frame also handles elliptical arcs left by a common planar deformation.
 * Parallel offsets in that frame keep the arc parameters at tangent joins, so each bevel strip
 * has an exact ruled carrier. The straight corners intersect the two offset lines. */
std::optional<EditResult> bevel_mixed_extrusion_cap(const Model &model,
                                                   const Selection &selection,
                                                   const double width,
                                                   const int subdivisions,
                                                   std::string *error,
                                                   bool &handled)
{
  if (selection.faces.size() != 1) {
    return {};
  }
  const Face &cap = *face(model, selection.faces.front());
  const Surface &plane = *surface(model, cap.surface);
  if (plane.kind != SurfaceKind::Plane || !cap.holes.empty() ||
      cap.outer.size() < 2 || selection.edges.size() != cap.outer.size())
  {
    return {};
  }
  const auto kind = [&](const Coedge &use) { return curve(model, edge(model, use.edge)->curve)->kind; };
  if (!std::ranges::any_of(cap.outer, [&](const Coedge &use) {
        return kind(use) == CurveKind::Line;
      }) ||
      !std::ranges::any_of(cap.outer, [&](const Coedge &use) {
        return kind(use) == CurveKind::Conic || kind(use) == CurveKind::RationalQuadratic;
      }))
  {
    return {};
  }
  const Vec3 axis = cross(plane.u, plane.v) / length(cross(plane.u, plane.v));
  const Vec3 inward = axis * -double(cap.orientation);
  const double eps = 1e-9 * std::max({1., length(plane.origin), length(plane.u), length(plane.v)});
  Vec3 chart_u = plane.u / length(plane.u);
  Vec3 chart_v = cross(axis, chart_u);
  for (const Coedge &use : cap.outer) {
    const Curve &curve = *solid::curve(model, edge(model, use.edge)->curve);
    const auto axes = ellipse_axes(curve);
    if (!axes) {
      continue;
    }
    const auto [u, v] = *axes;
    const double lu = length(u), lv = length(v);
    if (std::abs(lu - lv) <= eps && std::abs(dot(u, v)) <= eps * std::max(lu, lv)) {
      continue;
    }
    const double area = dot(cross(u, v), axis);
    if (!(std::abs(area) > eps * eps)) {
      return {};
    }
    const double scale = std::sqrt(std::abs(area));
    chart_u = u / scale;
    chart_v = v / (area < 0 ? -scale : scale);
    break;
  }
  const double area = dot(cross(chart_u, chart_v), axis);
  const Vec3 dual_u = cross(chart_v, axis) / area, dual_v = cross(axis, chart_u) / area;
  const auto chart_vector = [&](const Vec3 v) {
    return Vec3{dot(dual_u, v), dot(dual_v, v), dot(axis, v)};
  };
  const auto chart_point = [&](const Vec3 p) { return chart_vector(p - plane.origin); };
  const auto from_chart = [&](const Vec3 p) {
    return chart_u * p.x + chart_v * p.y + axis * p.z;
  };
  const Vec3 chart_normal{0, 0, 1};
  struct Border {
    const Edge *edge;
    const Curve *curve;
    const Face *wall;
    int wall_slot;
    Vec3 head_inward, tail_inward;
    Vec3 center;
    double radius;
    double angle;
  };
  std::vector<Border> borders;
  std::unordered_map<Id, Id> rails;
  std::unordered_set<Id> wall_ids, cap_edges;
  double height = 0;
  for (const Coedge &use : cap.outer) {
    const Edge &edge = *solid::edge(model, use.edge);
    const Curve &curve = *solid::curve(model, edge.curve);
    const bool rational = curve.kind == CurveKind::RationalQuadratic;
    const bool arc = curve.kind == CurveKind::Conic || rational;
    if ((!arc && curve.kind != CurveKind::Line) || use.parameter_curve ||
        !cap_edges.insert(edge.id).second)
    {
      return {};
    }
    Vec3 center;
    double radius = 0, angle = 0;
    Curve chart = curve;
    chart.origin = chart_point(curve.origin);
    chart.u = rational ? chart_point(curve.u) : chart_vector(curve.u);
    chart.v = rational ? chart_point(curve.v) : chart_vector(curve.v);
    if (rational) {
      const auto circle = rational_circle(chart, edge, eps);
      if (!circle) {
        return {};
      }
      center = circle->origin;
      radius = length(circle->u);
      const Vec3 start = (evaluate(chart, edge.start) - center) / radius;
      const Vec3 end = (evaluate(chart, edge.end) - center) / radius;
      angle = std::atan2(length(cross(start, end)), dot(start, end));
    }
    else if (arc) {
      center = chart.origin;
      radius = length(chart.u);
      angle = std::abs(edge.end - edge.start);
    }
    if (arc && (!(radius > eps) || !(angle > 0) ||
                (!rational && (std::abs(radius - length(chart.v)) > eps ||
                               std::abs(dot(chart.u, chart.v)) > eps * radius)) ||
                angle > std::numbers::pi + 1e-8))
    {
      return {};
    }
    const Face *wall = nullptr;
    int slot = -1;
    for (const Face &f : model.faces) {
      if (f.id == cap.id) {
        continue;
      }
      if (std::ranges::any_of(f.holes, [&](const auto &loop) {
            return std::ranges::find(loop, edge.id, &Coedge::edge) != loop.end();
          }))
      {
        return {};
      }
      const auto found = std::ranges::find(f.outer, edge.id, &Coedge::edge);
      if (found != f.outer.end()) {
        if (wall) {
          return {};
        }
        wall = &f;
        slot = int(found - f.outer.begin());
      }
    }
    if (!wall || !wall_ids.insert(wall->id).second || !wall->holes.empty() ||
        wall->outer.size() != 4 || (slot != 0 && slot != 2) ||
        std::ranges::any_of(wall->outer, [](const Coedge &use) { return bool(use.parameter_curve); }))
    {
      return {};
    }
    const Surface &support = *surface(model, wall->surface);
    if (support.kind != (arc ? SurfaceKind::Extrusion : SurfaceKind::Plane)) {
      return {};
    }
    const Edge &opposite = *solid::edge(model, wall->outer[2 - slot].edge);
    const Curve &opposite_curve = *solid::curve(model, opposite.curve);
    if (opposite_curve.kind != curve.kind || opposite.start != edge.start ||
        opposite.end != edge.end)
    {
      return {};
    }
    for (int i = 0; i < 2; ++i) {
      const Id id = edge.vertices[i], far = opposite.vertices[i];
      const Vec3 direction = vertex(model, far)->position - vertex(model, id)->position;
      if (height == 0) {
        height = dot(direction, inward);
      }
      if (!(height > eps) || length(direction - inward * height) > eps) {
        return {};
      }
      const auto on_rail = [&](const Coedge &use) {
        const Edge &rail = *solid::edge(model, use.edge);
        return ((rail.vertices[0] == id && rail.vertices[1] == far) ||
                (rail.vertices[0] == far && rail.vertices[1] == id)) &&
               solid::curve(model, rail.curve)->kind == CurveKind::Line;
      };
      const int rail_slot = on_rail(wall->outer[1]) ? 1 : on_rail(wall->outer[3]) ? 3 : -1;
      if (rail_slot < 0) {
        return {};
      }
      const Id rail_id = wall->outer[rail_slot].edge;
      if (const auto [entry, inserted] = rails.emplace(id, rail_id);
          !inserted && entry->second != rail_id)
      {
        return {};
      }
    }
    const Vec3 pole_shift = rational ? inward * height : Vec3{};
    if (arc && (length(opposite_curve.origin - curve.origin - inward * height) > eps ||
                length(opposite_curve.u - curve.u - pole_shift) > eps ||
                length(opposite_curve.v - curve.v - pole_shift) > eps ||
                (rational && opposite_curve.w != curve.w) ||
                length(support.u - inward * (slot == 0 ? height : -height)) > eps))
    {
      return {};
    }
    const double sense = (edge.end - edge.start) * (use.reversed ? -1 : 1);
    const auto normal_at = [&](double t) {
      const Vec3 direction = tangent(chart, t) * sense;
      return cross(chart_normal, direction / length(direction));
    };
    const Vec3 head = normal_at(use.reversed ? edge.end : edge.start);
    const Vec3 tail = normal_at(use.reversed ? edge.start : edge.end);
    if (arc) {
      const Vec3 p = evaluate(chart, use.reversed ? edge.end : edge.start);
      if (length((center - p) / radius - head) > 1e-7) {
        return {};
      }
    }
    borders.push_back(
        {&edge, &curve, wall, slot, head, tail, plane.origin + from_chart(center), radius, angle});
  }
  if (std::ranges::any_of(selection.vertices, [&](Id id) { return !rails.contains(id); }))
  {
    return {};
  }
  std::unordered_map<Id, Vec3> offsets;
  double turning = 0;
  for (size_t i = 0; i < borders.size(); ++i) {
    const Border &previous = borders[(i + borders.size() - 1) % borders.size()];
    const Border &next = borders[i];
    const double cosine = dot(previous.tail_inward, next.head_inward);
    const double sine = dot(cross(previous.tail_inward, next.head_inward), chart_normal);
    if (sine < -1e-7 || cosine < -1 + 1e-8 ||
        ((previous.radius || next.radius) &&
         length(previous.tail_inward - next.head_inward) > 1e-7))
    {
      return {};
    }
    turning += std::atan2(sine, cosine);
    turning += next.angle;
    const Coedge &use = cap.outer[i];
    const Id v = next.edge->vertices[use.reversed ? 1 : 0];
    if (!offsets.emplace(v, from_chart((previous.tail_inward + next.head_inward) / (1 + cosine)))
             .second)
    {
      return {};
    }
  }
  if (std::abs(turning - 2 * std::numbers::pi) > 1e-6) {
    return {};
  }
  for (const Edge &edge : model.edges) {
    for (Id v : edge.vertices) {
      if (rails.contains(v) && edge.id != rails.at(v) && !cap_edges.contains(edge.id)) {
        return {};
      }
    }
  }
  handled = true;
  const auto reject = [&](const char *message) -> std::optional<EditResult> {
    if (error) {
      *error = message;
    }
    return {};
  };
  if (width >= height - eps || std::ranges::any_of(borders, [&](const Border &border) {
        return border.radius && width >= border.radius - eps;
      }))
  {
    return reject("Bevel width exceeds the height or radius of the extruded end");
  }
  if (!validate_source_body(model, cap.id, error)) {
    return {};
  }

  EditResult result{model, {}};
  Model &out = result.model;
  out.affine_source.reset();
  const int steps = std::max(subdivisions, 1);
  const bool rounded = subdivisions > 0 &&
                       std::ranges::none_of(borders, [](const Border &border) {
                         return border.curve->kind == CurveKind::Conic ||
                                (border.curve->kind == CurveKind::RationalQuadratic &&
                                 (std::min(border.edge->start, border.edge->end) < 0 ||
                                  std::max(border.edge->start, border.edge->end) > 1));
                       });
  const auto lookup = [](auto &items, Id id) -> auto & {
    return *std::ranges::find(items, id, &std::remove_reference_t<decltype(items.front())>::id);
  };
  struct Station {
    std::unordered_map<Id, Id> vertices;
    std::vector<Id> edges, curves;
  };
  std::vector<Station> stations(steps + 1);
  for (int i = 0; i <= steps; ++i) {
    Station &station = stations[i];
    const double angle = std::numbers::pi * .5 * double(i) / steps;
    const double offset = width * (1 - std::cos(angle));
    const double inset = width * (1 - std::sin(angle));
    /* Generate vertices in boundary order so redo and display sampling retain stable IDs. */
    for (size_t j = 0; j < borders.size(); ++j) {
      const Id v = borders[j].edge->vertices[cap.outer[j].reversed ? 1 : 0];
      const Vec3 p = vertex(model, v)->position + inward * inset + offsets.at(v) * offset;
      const Id id = i == 0 ? v : out.next_id++;
      station.vertices.emplace(v, id);
      if (i == 0) {
        lookup(out.vertices, id).position = p;
      }
      else {
        out.vertices.push_back({id, p});
      }
    }
    for (const Border &border : borders) {
      Edge edge = *border.edge;
      edge.vertices = {station.vertices.at(edge.vertices[0]), station.vertices.at(edge.vertices[1])};
      const Vec3 a = vertex(out, edge.vertices[0])->position;
      const Vec3 b = vertex(out, edge.vertices[1])->position;
      Curve curve = *border.curve;
      curve.id = out.next_id++;
      if (border.radius) {
        const double factor = 1 - offset / border.radius;
        if (curve.kind == CurveKind::RationalQuadratic) {
          const auto point = [&](const Vec3 p) {
            return border.center + (p - border.center) * factor + inward * inset;
          };
          curve.origin = point(curve.origin);
          curve.u = point(curve.u);
          curve.v = point(curve.v);
        }
        else {
          curve.origin = curve.origin + inward * inset;
          curve.u = curve.u * factor;
          curve.v = curve.v * factor;
        }
      }
      else {
        const Vec3 previous = vertex(model, border.edge->vertices[1])->position -
                              vertex(model, border.edge->vertices[0])->position;
        if (dot(b - a, previous) <= eps * length(previous)) {
          return reject("Bevel width collapses a straight edge of the extruded end");
        }
        curve.u = (b - a) / (edge.end - edge.start);
        curve.origin = a - curve.u * edge.start;
      }
      out.curves.push_back(curve);
      edge.curve = curve.id;
      if (i == 0) {
        lookup(out.edges, edge.id) = edge;
        if (border.radius) {
          Face &wall = lookup(out.faces, border.wall->id);
          Surface support = *surface(model, border.wall->surface);
          support.id = out.next_id++;
          support.u = support.u + inward * (border.wall_slot == 2 ? width : -width);
          if (border.wall_slot == 0) {
            support.curve = curve.id;
          }
          wall.surface = support.id;
          out.surfaces.push_back(support);
        }
      }
      else {
        edge.id = out.next_id++;
        out.edges.push_back(edge);
      }
      station.edges.push_back(edge.id);
      station.curves.push_back(curve.id);
    }
  }
  for (const auto &[vertex_id, rail_id] : rails) {
    Edge &rail = lookup(out.edges, rail_id);
    const Vec3 a = vertex(out, rail.vertices[0])->position;
    const Vec3 b = vertex(out, rail.vertices[1])->position;
    const Vec3 direction = (b - a) / (rail.end - rail.start);
    rail.curve = out.next_id++;
    out.curves.push_back({rail.curve, CurveKind::Line, a - direction * rail.start, direction});
  }
  Face &new_cap = lookup(out.faces, cap.id);
  for (size_t i = 0; i < borders.size(); ++i) {
    new_cap.outer[i].edge = stations.back().edges[i];
  }
  for (int i = 0; i < steps; ++i) {
    const Station &lower = stations[i], &upper = stations[i + 1];
    const double half_angle = std::numbers::pi / (4 * steps);
    const double middle = (2 * i + 1) * half_angle;
    const double weight = std::cos(half_angle);
    const double middle_offset = width * (1 - std::cos(middle) / weight);
    const double middle_inset = width * (1 - std::sin(middle) / weight);
    const auto middle_point = [&](Vec3 original, Vec3 offset) {
      return original + offset * middle_offset + inward * middle_inset;
    };
    std::unordered_map<Id, Id> step_rails;
    for (size_t j = 0; j < borders.size(); ++j) {
      const Id v = borders[j].edge->vertices[cap.outer[j].reversed ? 1 : 0];
      const Id a = lower.vertices.at(v), b = upper.vertices.at(v);
      const Vec3 origin = vertex(out, a)->position;
      const Id curve = out.next_id++;
      const Id edge = out.next_id++;
      const Vec3 end = vertex(out, b)->position;
      if (rounded) {
        const Vec3 control = middle_point(vertex(model, v)->position, offsets.at(v));
        out.curves.push_back(
            {curve, CurveKind::RationalQuadratic, origin, control, end, {1, weight, 1}});
      }
      else {
        out.curves.push_back({curve, CurveKind::Line, origin, end - origin});
      }
      out.edges.push_back({edge, curve, {a, b}, 0, 1});
      step_rails.emplace(v, edge);
    }
    for (size_t j = 0; j < borders.size(); ++j) {
      const Border &border = borders[j];
      const auto [a, b] = border.edge->vertices;
      Surface support;
      support.id = out.next_id++;
      std::vector<Coedge> loop{{lower.edges[j], false},
                              {step_rails.at(b), false},
                              {upper.edges[j], true},
                              {step_rails.at(a), true}};
      if (rounded) {
        /* Both the rim and the rounding profile are rational Bézier curves. Their
         * product gives an exact fillet, including the first wheel step. */
        const bool curved = border.curve->kind == CurveKind::RationalQuadratic;
        const double sense = border.edge->end > border.edge->start ? 1 : -1;
        const double u0 = sense * border.edge->start, u1 = sense * border.edge->end;
        RationalBSplineSurface patch;
        patch.u_degree = curved ? 2 : 1;
        patch.u_count = patch.u_degree + 1;
        patch.v_degree = 2;
        patch.v_count = 3;
        patch.v_knots = {0, 0, 0, 1, 1, 1};
        const double first = curved ? std::min(0., sense) : u0;
        const double last = curved ? std::max(0., sense) : u1;
        patch.u_knots.assign(patch.u_count, first);
        patch.u_knots.insert(patch.u_knots.end(), patch.u_count, last);
        if (curved) {
          const Curve &base = *border.curve;
          const Curve &start = *curve(out, lower.curves[j]), &end = *curve(out, upper.curves[j]);
          const auto control = [&](Vec3 p) {
            return middle_point(p, (border.center - p) / border.radius);
          };
          const std::array<std::array<Vec3, 3>, 3> rows{{
              {start.origin, start.u, start.v},
              {control(base.origin), control(base.u), control(base.v)},
              {end.origin, end.u, end.v},
          }};
          for (int row = 0; row < 3; ++row) {
            for (int i = 0; i < 3; ++i) {
              const int column = sense > 0 ? i : 2 - i;
              patch.poles.push_back(rows[row][column]);
              patch.weights.push_back(base.w[column] * (row == 1 ? weight : 1));
            }
          }
        }
        else {
          patch.poles = {vertex(out, lower.vertices.at(a))->position,
                         vertex(out, lower.vertices.at(b))->position,
                         middle_point(vertex(model, a)->position, offsets.at(a)),
                         middle_point(vertex(model, b)->position, offsets.at(b)),
                         vertex(out, upper.vertices.at(a))->position,
                         vertex(out, upper.vertices.at(b))->position};
          patch.weights = {1, 1, weight, weight, 1, 1};
        }
        auto surface = bspline_surface(patch, error);
        if (!surface) {
          return {};
        }
        surface->id = support.id;
        support = std::move(*surface);
        const auto map = [](Vec3 origin, Vec3 direction) {
          return std::make_shared<const Curve>(Curve{0, CurveKind::Line, origin, direction});
        };
        loop[0].parameter_curve = map({}, {sense, 0, 0});
        loop[1].parameter_curve = map({u1, 0, 0}, {0, 1, 0});
        loop[2].parameter_curve = map({0, 1, 0}, {sense, 0, 0});
        loop[3].parameter_curve = map({u0, 0, 0}, {0, 1, 0});
      }
      else if (border.radius) {
        support.kind = SurfaceKind::Ruled;
        support.curve = lower.curves[j];
        support.other_curve = upper.curves[j];
        support.start = border.edge->start;
        support.end = border.edge->end;
      }
      else {
        support.origin = vertex(out, lower.vertices.at(a))->position;
        support.u = vertex(out, lower.vertices.at(b))->position - support.origin;
        support.v = vertex(out, upper.vertices.at(a))->position - support.origin;
      }
      const int orientation = border.wall->orientation *
                              (border.wall->outer[border.wall_slot].reversed ? 1 : -1);
      const Id face = out.next_id++;
      out.surfaces.push_back(support);
      out.faces.push_back({face, support.id, std::move(loop), {}, orientation});
      result.selection.faces.push_back(face);
      result.face_sources.push_back({face, cap.id});
    }
  }
  result.selection.mode = 4;
  result.selection.active = result.selection.faces.front();
  result.selection = normalize_selection(out, std::move(result.selection));
  result.selection.mode = selection.mode;
  if (selection.mode == 1) {
    result.selection.active = result.selection.vertices.front();
  }
  else if (selection.mode == 2) {
    result.selection.active = result.selection.edges.front();
  }
  result.selection = normalize_selection(out, std::move(result.selection));
  if (!validate_source_body(out, cap.id, error)) {
    return {};
  }
  return result;
}

/** Fillet a planar circular end of an analytic extrusion. The ordinary edge fillet works from
 * three planar faces at every selected-edge endpoint; a circular cylinder end has one curved
 * extrusion face instead. Build the same quarter-round profile as a stack of analytic ruled
 * conic strips, and shorten the extrusion wall to meet the first strip. */
std::optional<EditResult> fillet_circular_cap(const Model &model,
                                             const Selection &selection,
                                             const double width,
                                             const int subdivisions,
                                             std::string *error,
                                             bool &handled)
{
  handled = false;
  /* normalize_selection also identifies a fully selected cap in vertex and edge modes.
   * Vertices that split a closed circle are seams, rather than sharp body corners. */
  if (selection.faces.size() != 1)
    return {};

  const Face &cap = *face(model, selection.faces.front());
  if (surface(model, cap.surface)->kind != SurfaceKind::Plane || !cap.holes.empty() ||
      cap.outer.empty())
  {
    return {};
  }
  if (selection.edges.size() != cap.outer.size())
    return {};
  const Edge &first_edge = *edge(model, cap.outer.front().edge);
  const Curve &ring = *curve(model, first_edge.curve);
  if (ring.kind != CurveKind::Conic)
    return {};
  for (const Coedge &use : cap.outer) {
    const Edge &e = *edge(model, use.edge);
    if (e.curve != ring.id || curve(model, e.curve)->kind != CurveKind::Conic)
      return {};
  }

  const double radius_u = length(ring.u), radius_v = length(ring.v);
  const Surface &cap_plane = *surface(model, cap.surface);
  const double scale = std::max({1.0, radius_u, radius_v, length(cap_plane.u), length(cap_plane.v)});
  const double eps = 1e-9 * scale;
  const double angle_eps = 1e-8;
  const double two_pi = 2 * std::numbers::pi;
  double coverage = 0;
  for (const Coedge &use : cap.outer) {
    const Edge &e = *edge(model, use.edge);
    const double span = std::abs(e.end - e.start);
    if (span > two_pi + angle_eps)
      return {};
    coverage += span;
  }
  if (std::abs(radius_u - radius_v) > eps ||
      std::abs(dot(ring.u, ring.v)) > eps * std::max(radius_u, radius_v) ||
      std::abs(coverage - two_pi) > angle_eps)
  {
    return {};
  }
  auto reject = [&](const char *message) -> std::optional<EditResult> {
    if (error)
      *error = message;
    return {};
  };

  const Vec3 plane_normal = cross(cap_plane.u, cap_plane.v);
  if (!(length(plane_normal) > eps))
    return reject("The circular end face has a degenerate plane");
  const Vec3 cap_normal = plane_normal / length(plane_normal) * double(cap.orientation);
  const Vec3 circle_normal = cross(ring.u, ring.v) / length(cross(ring.u, ring.v));
  if (std::abs(dot(cap_normal, circle_normal)) < 1 - 1e-7 ||
      std::abs(dot(ring.origin - cap_plane.origin, cap_normal)) > eps)
  {
    return {};
  }
  const Vec3 inward = cap_normal * -1;

  struct EdgeUse {
    Id face = 0;
  };
  std::unordered_map<Id, std::vector<EdgeUse>> edge_uses;
  for (const Face &f : model.faces) {
    for (const Coedge &use : f.outer)
      edge_uses[use.edge].push_back({f.id});
    for (const auto &hole : f.holes)
      for (const Coedge &use : hole)
        edge_uses[use.edge].push_back({f.id});
  }

  struct AdjacentWall {
    Id face = 0;
    Coedge ring_use;
  };
  std::map<Id, AdjacentWall> walls;
  std::unordered_set<Id> ring_vertices;
  bool top_end = false;
  bool have_end = false;
  Vec3 sweep{};
  Id base_curve_id = 0;
  for (const Coedge &cap_use : cap.outer) {
    const Edge &e = *edge(model, cap_use.edge);
    ring_vertices.insert(e.vertices.begin(), e.vertices.end());
    const auto found = edge_uses.find(e.id);
    if (found == edge_uses.end() || found->second.size() != 2)
      return {};
    const EdgeUse *other = nullptr;
    for (const EdgeUse &use : found->second)
      if (use.face != cap.id)
        other = &use;
    if (!other)
      return {};

    const Face &wall = *face(model, other->face);
    const Surface &wall_surface = *surface(model, wall.surface);
    if (wall_surface.kind != SurfaceKind::Extrusion || !wall.holes.empty() ||
        wall.outer.size() != 4)
    {
      return {};
    }
    size_t slot = 4;
    for (size_t i = 0; i < wall.outer.size(); ++i)
      if (wall.outer[i].edge == e.id) {
        if (slot != 4)
          return {};
        slot = i;
      }
    if (slot != 0 && slot != 2)
      return {};
    const bool this_top = slot == 2;
    if (have_end && this_top != top_end)
      return {};
    have_end = true;
    top_end = this_top;

    const Curve *base_curve = curve(model, wall_surface.curve);
    if (!base_curve || base_curve->kind != CurveKind::Conic)
      return {};
    if (!base_curve_id) {
      base_curve_id = base_curve->id;
      sweep = wall_surface.u;
    }
    else if (base_curve_id != base_curve->id || length(wall_surface.u - sweep) > eps) {
      return {};
    }

    const Vec3 expected_origin = base_curve->origin + (this_top ? wall_surface.u : Vec3{});
    if (length(ring.origin - expected_origin) > eps ||
        length(ring.u - base_curve->u) > eps || length(ring.v - base_curve->v) > eps)
    {
      return {};
    }
    walls.emplace(e.id, AdjacentWall{wall.id, wall.outer[slot]});
  }
  if (walls.size() != cap.outer.size() || !(length(sweep) > eps) ||
      (top_end ? dot(sweep / length(sweep), cap_normal) :
                 -dot(sweep / length(sweep), cap_normal)) < 1 - 1e-7)
  {
    return {};
  }
  for (Id id : selection.vertices)
    if (!ring_vertices.contains(id))
      return {};
  handled = true;
  std::string body_error;
  if (!validate_source_body(model, cap.id, &body_error)) {
    if (error)
      *error = body_error;
    return {};
  }
  const double radius = (radius_u + radius_v) * .5;
  const double height = length(sweep);
  const bool apex_limit = radius + eps < height;
  const bool collapse_to_apex = apex_limit && width >= radius - eps;
  if (!apex_limit && width >= height - eps)
    return reject("Fillet width must be smaller than the cylinder height");
  if (!collapse_to_apex && width >= radius - eps)
    return reject("Fillet width must be smaller than the cylinder radius");
  const double fillet_width = collapse_to_apex ? radius : width;

  std::unordered_set<Id> rail_edges;
  for (const auto &item : walls) {
    const AdjacentWall &adjacent = item.second;
    const Face &wall = *face(model, adjacent.face);
    rail_edges.insert(wall.outer[1].edge);
    rail_edges.insert(wall.outer[3].edge);
  }
  std::unordered_map<Id, std::vector<Id>> incident_edges;
  for (const Edge &e : model.edges) {
    incident_edges[e.vertices[0]].push_back(e.id);
    incident_edges[e.vertices[1]].push_back(e.id);
  }
  for (Id v : ring_vertices)
    for (Id e : incident_edges[v])
      if (!rail_edges.contains(e) &&
          std::none_of(cap.outer.begin(), cap.outer.end(), [&](const Coedge &use) {
            return use.edge == e;
          }))
      {
        return reject("The cylinder end shares vertices with geometry outside its wall");
      }
  for (Id id : rail_edges)
    if (curve(model, edge(model, id)->curve)->kind != CurveKind::Line)
      return reject("The cylinder wall has a non-linear boundary rail");

  EditResult result{model, {}};
  Model &out = result.model;
  const int steps = subdivisions;
  std::vector<Id> station_curves(steps + 1);
  const Curve source_ring = ring;
  for (int i = 0; i <= steps; ++i) {
    if (collapse_to_apex && i == steps)
      continue;
    const double angle = (std::numbers::pi * .5) * double(i) / steps;
    const double station_radius = radius_u - fillet_width + fillet_width * std::cos(angle);
    const double inset = fillet_width * (1 - std::sin(angle));
    Curve station = source_ring;
    station.origin = source_ring.origin + inward * inset;
    station.u = source_ring.u * (station_radius / radius_u);
    station.v = source_ring.v * (station_radius / radius_u);
    if (i == 0) {
      station.id = source_ring.id;
      station_curves[i] = station.id;
      *std::find_if(out.curves.begin(), out.curves.end(), [&](const Curve &c) {
        return c.id == station.id;
      }) = station;
    }
    else {
      station.id = out.next_id++;
      station_curves[i] = station.id;
      out.curves.push_back(station);
    }
  }

  std::vector<std::map<Id, Id>> station_vertices(steps + 1);
  std::vector<std::map<Id, Id>> station_edges(steps + 1);
  Id apex_vertex = 0;
  for (Id v : ring_vertices) {
    const Vec3 radial = vertex(model, v)->position - source_ring.origin;
    for (int i = 0; i <= steps; ++i) {
      if (collapse_to_apex && i == steps) {
        if (!apex_vertex) {
          apex_vertex = out.next_id++;
          out.vertices.push_back({apex_vertex, source_ring.origin});
        }
        station_vertices[i][v] = apex_vertex;
        continue;
      }
      const Curve &station = *curve(out, station_curves[i]);
      const double factor = length(station.u) / radius_u;
      const double inset = dot(station.origin - source_ring.origin, inward);
      const Vec3 position = source_ring.origin + radial * factor + inward * inset;
      if (i == 0) {
        station_vertices[i][v] = v;
        std::find_if(out.vertices.begin(), out.vertices.end(), [&](const Vertex &item) {
          return item.id == v;
        })->position = position;
      }
      else {
        const Id id = out.next_id++;
        out.vertices.push_back({id, position});
        station_vertices[i][v] = id;
      }
    }
  }

  for (const Coedge &use : cap.outer) {
    const Edge &source = *edge(model, use.edge);
    station_edges[0][source.id] = source.id;
    Edge *base = &*std::find_if(out.edges.begin(), out.edges.end(), [&](const Edge &item) {
      return item.id == source.id;
    });
    base->curve = station_curves[0];
    for (int i = 1; i <= steps; ++i) {
      if (collapse_to_apex && i == steps)
        break;
      const Id id = out.next_id++;
      out.edges.push_back({id,
                           station_curves[i],
                           {station_vertices[i].at(source.vertices[0]),
                            station_vertices[i].at(source.vertices[1])},
                           source.start,
                           source.end});
      station_edges[i][source.id] = id;
    }
  }
  if (collapse_to_apex) {
    std::erase_if(out.faces, [&](const Face &f) { return f.id == cap.id; });
  }
  else {
    Face *out_cap = &*std::find_if(out.faces.begin(), out.faces.end(), [&](const Face &f) {
      return f.id == cap.id;
    });
    for (Coedge &use : out_cap->outer)
      use.edge = station_edges[steps].at(use.edge);
  }

  for (const auto &item : walls) {
    const AdjacentWall &adjacent = item.second;
    Face *wall = &*std::find_if(out.faces.begin(), out.faces.end(), [&](const Face &f) {
      return f.id == adjacent.face;
    });
    Surface *wall_surface = &*std::find_if(out.surfaces.begin(), out.surfaces.end(),
                                           [&](const Surface &s) {
                                             return s.id == wall->surface;
                                           });
    wall_surface->u = wall_surface->u + inward * (top_end ? fillet_width : -fillet_width);
  }
  for (Id id : rail_edges) {
    Edge *rail = &*std::find_if(out.edges.begin(), out.edges.end(), [&](const Edge &e) {
      return e.id == id;
    });
    const Vec3 a = vertex(out, rail->vertices[0])->position;
    const Vec3 b = vertex(out, rail->vertices[1])->position;
    const double span = rail->end - rail->start;
    if (std::abs(span) <= std::numeric_limits<double>::epsilon())
      return reject("The cylinder wall has a degenerate seam edge");
    Curve support;
    support.id = out.next_id++;
    support.kind = CurveKind::Line;
    support.u = (b - a) / span;
    support.origin = a - support.u * rail->start;
    rail->curve = support.id;
    out.curves.push_back(support);
  }

  auto rail_between = [&](const int station, const Id source_vertex) {
    const Id a = station_vertices[station].at(source_vertex);
    const Id b = station_vertices[station + 1].at(source_vertex);
    const Vec3 pa = vertex(out, a)->position;
    const Vec3 pb = vertex(out, b)->position;
    Curve support;
    support.id = out.next_id++;
    support.kind = CurveKind::Line;
    support.origin = pa;
    support.u = pb - pa;
    const Id edge_id = out.next_id++;
    out.curves.push_back(support);
    out.edges.push_back({edge_id, support.id, {a, b}, 0, 1});
    return edge_id;
  };
  std::map<std::pair<int, Id>, Id> rails;
  for (int i = 0; i < steps; ++i)
    for (Id v : ring_vertices)
      rails[{i, v}] = rail_between(i, v);

  for (int i = 0; i < steps; ++i) {
    for (const Coedge &cap_use : cap.outer) {
      const Edge &source = *edge(model, cap_use.edge);
      Surface support;
      support.id = out.next_id++;
      support.curve = station_curves[i];
      support.start = source.start;
      support.end = source.end;
      const double parameter = (source.start + source.end) * .5;
      const bool cone_end = collapse_to_apex && i == steps - 1;
      Vec3 point, raw_normal;
      if (cone_end) {
        support.kind = SurfaceKind::Cone;
        support.origin = vertex(out, apex_vertex)->position;
        const Curve &base = *curve(out, support.curve);
        point = evaluate(base, parameter);
        raw_normal = cross(tangent(base, parameter), support.origin - point);
      }
      else {
        support.kind = SurfaceKind::Ruled;
        support.other_curve = station_curves[i + 1];
        point = evaluate_ruled(
            support, *curve(out, support.curve), *curve(out, support.other_curve), parameter, .5);
        raw_normal = ruled_normal(
            support, *curve(out, support.curve), *curve(out, support.other_curve), parameter, .5);
      }
      const Vec3 axial = inward * dot(point - source_ring.origin, inward);
      const Vec3 radial = point - source_ring.origin - axial;
      if (!(length(raw_normal) > eps) || !(length(radial) > eps))
        return reject("Fillet generated a degenerate circular strip");
      int orientation = dot(raw_normal, radial / length(radial) + cap_normal) > 0 ? 1 : -1;
      const AdjacentWall &adjacent = walls.at(source.id);
      const Face &wall = *face(model, adjacent.face);
      const int wall_sense = wall.orientation * (adjacent.ring_use.reversed ? -1 : 1);
      const bool first_reversed = orientation != -wall_sense;
      if (first_reversed) {
        std::swap(support.start, support.end);
        orientation = -orientation;
      }
      const Id lower = station_edges[i].at(source.id);
      const Id rail_start = rails.at({i, source.vertices[0]});
      const Id rail_end = rails.at({i, source.vertices[1]});
      std::vector<Coedge> loop;
      if (cone_end) {
        if (!first_reversed)
          loop = {{lower, false}, {rail_end, false}, {rail_start, true}};
        else
          loop = {{lower, true}, {rail_start, false}, {rail_end, true}};
      }
      else {
        const Id upper = station_edges[i + 1].at(source.id);
        if (!first_reversed)
          loop = {{lower, false}, {rail_end, false}, {upper, true}, {rail_start, true}};
        else
          loop = {{lower, true}, {rail_start, false}, {upper, false}, {rail_end, true}};
      }
      const Id surface_id = support.id;
      const Id face_id = out.next_id++;
      out.surfaces.push_back(support);
      out.faces.push_back({face_id, surface_id, std::move(loop), {}, orientation});
      result.selection.faces.push_back(face_id);
    }
  }

  if (result.selection.faces.empty())
    return reject("No circular wall edges were available to fillet");
  result.selection.mode = 4;
  result.selection.active = result.selection.faces.front();
  result.selection = normalize_selection(out, std::move(result.selection));
  result.selection.mode = selection.mode;
  if (selection.mode == 1)
    result.selection.active = result.selection.vertices.front();
  else if (selection.mode == 2)
    result.selection.active = result.selection.edges.front();
  result.selection = normalize_selection(out, std::move(result.selection));
  const Id seed_face = walls.begin()->second.face;
  if (!validate_source_body(out, seed_face, error))
    return {};
  return result;
}

}  // namespace

std::optional<EditResult> bevel_circular_cap(const Model &model,
                                             const Selection &selection,
                                             const double width,
                                             const int subdivisions,
                                             std::string *error,
                                             bool &handled)
{
  handled = false;
  if (selection.faces.size() == 1) {
    auto mixed = bevel_mixed_extrusion_cap(model, selection, width, subdivisions, error, handled);
    if (handled) {
      return mixed;
    }
  }
  if (selection.faces.size() <= 1) {
    return fillet_circular_cap(model, selection, width, std::max(subdivisions, 1), error, handled);
  }

  std::vector<Id> cap_ids;
  std::unordered_set<Id> adjacent_walls;
  for (Id face_id : selection.faces) {
    Selection single;
    single.mode = 4;
    single.faces = {face_id};
    single = normalize_selection(model, std::move(single));
    bool face_handled = false;
    auto probe = fillet_circular_cap(model, single, width, std::max(subdivisions, 1), error,
                                    face_handled);
    if (face_handled) {
      handled = true;
      if (!probe)
        return {};
      cap_ids.push_back(face_id);
      const Face &cap = *face(model, face_id);
      for (const Coedge &use : cap.outer)
        for (const Face &adjacent : model.faces)
          if (adjacent.id != face_id &&
              std::any_of(adjacent.outer.begin(), adjacent.outer.end(), [&](const Coedge &item) {
                return item.edge == use.edge;
              }))
          {
            adjacent_walls.insert(adjacent.id);
          }
    }
  }
  if (cap_ids.empty())
    return {};
  for (Id face_id : selection.faces) {
    if (std::find(cap_ids.begin(), cap_ids.end(), face_id) != cap_ids.end())
      continue;
    if (selection.mode != 1 || !adjacent_walls.contains(face_id) ||
        surface(model, face(model, face_id)->surface)->kind != SurfaceKind::Extrusion)
    {
      return {};
    }
  }

  handled = true;
  EditResult result{model, {}};
  std::vector<Id> generated_faces;
  for (Id cap_id : cap_ids) {
    Selection single;
    single.mode = 4;
    single.faces = {cap_id};
    single = normalize_selection(result.model, std::move(single));
    bool face_handled = false;
    auto beveled = fillet_circular_cap(
        result.model, single, width, std::max(subdivisions, 1), error, face_handled);
    if (!face_handled || !beveled)
      return {};
    std::unordered_set<Id> previous;
    for (const Face &f : result.model.faces)
      previous.insert(f.id);
    for (const Face &f : beveled->model.faces)
      if (!previous.contains(f.id))
        generated_faces.push_back(f.id);
    result.model = std::move(beveled->model);
  }
  result.selection.mode = 4;
  result.selection.faces = std::move(generated_faces);
  result.selection.active = result.selection.faces.front();
  result.selection = normalize_selection(result.model, std::move(result.selection));
  result.selection.mode = selection.mode;
  if (selection.mode == 1)
    result.selection.active = result.selection.vertices.front();
  else if (selection.mode == 2)
    result.selection.active = result.selection.edges.front();
  result.selection = normalize_selection(result.model, std::move(result.selection));
  if (!validate_source_body(result.model, cap_ids.front(), error))
    return {};
  return result;
}

/** Material normal from the oriented outer loop. Local bevels only need
 * straight sides at their endpoints, so use the chords elsewhere. */
static std::optional<Vec3> planar_loop_normal(const Model &model, const Face &f, double eps)
{
  const auto point = [&](const Coedge &use) {
    return vertex(model, edge(model, use.edge)->vertices[use.reversed ? 1 : 0])->position;
  };
  const Vec3 origin = point(f.outer.front());
  Vec3 area;
  for (size_t i = 1; i + 1 < f.outer.size(); ++i) {
    area = area + cross(point(f.outer[i]) - origin, point(f.outer[i + 1]) - origin);
  }
  const double magnitude = length(area);
  if (!(magnitude > eps * eps)) {
    return {};
  }
  return area * (double(f.orientation) / magnitude);
}

std::optional<Model> outward_bevel_source(const Model &model,
                                          const std::span<const Id> component,
                                          const double tolerance)
{
  struct Plane {
    Vec3 point, inward;
  };
  struct Uses {
    int count = 0;
    int sense = 0;
  };
  std::vector<Plane> planes;
  std::map<Id, Uses> edge_uses;
  std::set<Id> vertices;
  for (const Id id : component) {
    const Face &f = *face(model, id);
    if (surface(model, f.surface)->kind != SurfaceKind::Plane || !f.holes.empty()) {
      return {};
    }
    const auto normal = planar_loop_normal(model, f, tolerance);
    if (!normal) {
      return {};
    }
    for (const Coedge &use : f.outer) {
      const Edge &border = *edge(model, use.edge);
      if (curve(model, border.curve)->kind != CurveKind::Line) {
        return {};
      }
      auto &uses = edge_uses[border.id];
      ++uses.count;
      uses.sense += f.orientation * (use.reversed ? -1 : 1);
      vertices.insert(border.vertices.begin(), border.vertices.end());
    }
    const Id first = edge(model, f.outer.front().edge)->vertices[0];
    planes.push_back({vertex(model, first)->position, *normal});
  }
  if (planes.empty() || std::ranges::any_of(edge_uses, [](const auto &entry) {
        return entry.second.count != 2 || entry.second.sense != 0;
      }))
  {
    return {};
  }
  /* Every point must lie on the positive side of every oriented plane, with material
   * away from each plane. A concave, open or flat boundary cannot pass this test. */
  for (const Plane &plane : planes) {
    bool has_interior = false;
    for (const Id id : vertices) {
      const double distance = dot(vertex(model, id)->position - plane.point, plane.inward);
      if (distance < -tolerance) {
        return {};
      }
      has_interior |= distance > tolerance;
    }
    if (!has_interior) {
      return {};
    }
  }

  Model source = model;
  source.affine_source.reset();
  for (Face &f : source.faces) {
    if (std::ranges::find(component, f.id) != component.end()) {
      f.orientation *= -1;
    }
  }
  return source;
}

void restore_inward_bevel_winding(Model &result,
                                  const Id first_new_id,
                                  const std::span<const Id> component)
{
  for (Face &f : result.faces) {
    if (f.id >= first_new_id || std::ranges::find(component, f.id) != component.end()) {
      f.orientation *= -1;
    }
  }
}

static std::map<Id, std::vector<Id>> bevel_edge_uses(const Model &model)
{
  std::map<Id, std::vector<Id>> uses;
  for (const Face &f : model.faces) {
    for (const Coedge &use : f.outer) {
      uses[use.edge].push_back(f.id);
    }
    for (const auto &hole : f.holes) {
      for (const Coedge &use : hole) {
        uses[use.edge].push_back(f.id);
      }
    }
  }
  return uses;
}

/** A straight, convex opening with perpendicular walls has material on the
 * bevel side of every rim edge. The other faces must all clear a neighborhood
 * of this loop. The station builder uses its radius to bound the entire bevel,
 * including the extended rails of a partially selected rim. */
static std::optional<double> planar_hole_bevel_clearance(
    const Model &model,
    const std::set<Id> &selected,
    const std::set<Id> &body_faces,
    const std::map<Id, std::vector<Id>> &uses,
    double eps)
{
  const Face *cap = nullptr;
  const std::vector<Coedge> *rim = nullptr;
  for (Id id : uses.at(*selected.begin())) {
    const Face &f = *face(model, id);
    for (const auto &hole : f.holes) {
      if (std::ranges::all_of(selected, [&](Id edge_id) {
            return std::ranges::find(hole, edge_id, &Coedge::edge) != hole.end();
          }))
      {
        if (cap) {
          return {};
        }
        cap = &f;
        rim = &hole;
      }
    }
  }
  if (!cap || surface(model, cap->surface)->kind != SurfaceKind::Plane || rim->size() < 3) {
    return {};
  }
  const auto normal = planar_loop_normal(model, *cap, eps);
  if (!normal) {
    return {};
  }
  std::map<Id, Vec3> points;
  for (const Coedge &use : *rim) {
    const Edge &e = *edge(model, use.edge);
    const Id from = e.vertices[use.reversed ? 1 : 0];
    if (curve(model, e.curve)->kind != CurveKind::Line ||
        !points.emplace(from, vertex(model, from)->position).second)
    {
      return {};
    }
  }
  double clearance = std::numeric_limits<double>::infinity();
  std::set<Id> opening_faces{cap->id};
  for (const Coedge &use : *rim) {
    const Edge &e = *edge(model, use.edge);
    const bool reversed = use.reversed != (cap->orientation < 0);
    const Id from = e.vertices[reversed ? 1 : 0], to = e.vertices[reversed ? 0 : 1];
    const Vec3 origin = points.at(from), delta = points.at(to) - origin;
    const double length_delta = length(delta);
    if (length_delta <= eps || uses.at(e.id).size() != 2) {
      return {};
    }
    const Vec3 cavity = cross(delta / length_delta, *normal);
    for (const auto &[id, point] : points) {
      if (id != from && id != to && dot(point - origin, cavity) <= eps) {
        return {};
      }
    }
    const auto &incident = uses.at(e.id);
    const Face &wall = *face(model, incident[incident[0] == cap->id ? 1 : 0]);
    if (!opening_faces.insert(wall.id).second || wall.outer.size() != 4 || !wall.holes.empty() ||
        surface(model, wall.surface)->kind != SurfaceKind::Plane)
    {
      return {};
    }
    const auto wall_normal = planar_loop_normal(model, wall, eps);
    if (!wall_normal || dot(*wall_normal, cavity) <= 0) {
      return {};
    }
    int legs = 0;
    for (const Coedge &wall_use : wall.outer) {
      const Edge &side = *edge(model, wall_use.edge);
      if (curve(model, side.curve)->kind != CurveKind::Line) {
        return {};
      }
      if (side.id == e.id) {
        continue;
      }
      for (int end = 0; end < 2; ++end) {
        const Id id = side.vertices[end];
        if (id != from && id != to) {
          continue;
        }
        const Vec3 leg = vertex(model, side.vertices[1 - end])->position - points.at(id);
        const double depth = -dot(leg, *normal);
        if (depth <= eps || length(leg + *normal * depth) > eps) {
          return {};
        }
        clearance = std::min(clearance, depth);
        ++legs;
      }
    }
    if (legs != 2) {
      return {};
    }
  }
  for (Id id : body_faces) {
    if (opening_faces.contains(id)) {
      continue;
    }
    const Surface &plane = *surface(model, face(model, id)->surface);
    if (plane.kind != SurfaceKind::Plane) {
      return {};
    }
    const Vec3 cross_plane = cross(plane.u, plane.v);
    const Vec3 n = cross_plane / length(cross_plane);
    double low = std::numeric_limits<double>::infinity(), high = -low;
    for (const auto &[vertex_id, point] : points) {
      const double distance = dot(point - plane.origin, n);
      low = std::min(low, distance);
      high = std::max(high, distance);
    }
    clearance = std::min(clearance, std::max(low, -high));
  }
  return clearance > 8 * eps ? std::optional(clearance - 8 * eps) : std::nullopt;
}

std::optional<double> planar_hole_bevel_clearance(const Model &model,
                                                  std::span<const Id> edges)
{
  if (model.faces.empty() || edges.empty()) {
    return {};
  }
  const auto uses = bevel_edge_uses(model);
  if (!uses.contains(edges.front()) ||
      !validate_source_body(model, uses.at(edges.front()).front()))
  {
    return {};
  }
  std::set<Id> faces;
  for (const Face &f : model.faces) {
    faces.insert(f.id);
  }
  double scale = 1;
  for (const Vertex &v : model.vertices) {
    scale = std::max(scale, length(v.position));
  }
  return planar_hole_bevel_clearance(
      model, std::set<Id>(edges.begin(), edges.end()), faces, uses, 1e-9 * scale);
}

/* Conservative support bounds for faces away from the cut. Positive rational
 * weights bound each profile by its control hull. A ruled blend stays between
 * its two profiles, and a bounded plane stays inside its outer boundary hull. */
static bool bevel_curve_hull(const Curve &c, double start, double end, std::vector<Vec3> &points)
{
  if (c.kind == CurveKind::Line) {
    points.push_back(evaluate(c, start));
    points.push_back(evaluate(c, end));
    return true;
  }
  if (c.kind == CurveKind::BSpline && c.spline) {
    points.insert(points.end(), c.spline->poles.begin(), c.spline->poles.end());
    return true;
  }
  if (c.kind == CurveKind::RationalQuadratic && start >= 0 && start <= 1 && end >= 0 &&
      end <= 1 && c.w.x > 0 && c.w.y > 0 && c.w.z > 0)
  {
    points.insert(points.end(), {c.origin, c.u, c.v});
    return true;
  }
  return false;
}

static bool bevel_face_hull(const Model &model, const Face &face, std::vector<Vec3> &points)
{
  const Surface &s = *surface(model, face.surface);
  if (s.kind == SurfaceKind::BSpline && s.spline) {
    points = s.spline->poles;
    return !points.empty();
  }
  if (s.kind == SurfaceKind::Ruled) {
    const auto add = [&](Id id, bool reverse) {
      return bevel_curve_hull(*curve(model, id),
                              reverse ? 1 - s.start : s.start,
                              reverse ? 1 - s.end : s.end,
                              points);
    };
    return add(s.curve, s.reverse_first) && add(s.other_curve, s.reverse_second);
  }
  if (s.kind != SurfaceKind::Plane || face.outer.empty()) {
    return false;
  }
  for (const Coedge &use : face.outer) {
    const Edge &e = *edge(model, use.edge);
    if (!bevel_curve_hull(*curve(model, e.curve), e.start, e.end, points)) {
      return false;
    }
  }
  return true;
}

/* An outward-facing convex cap with perpendicular straight walls may sit on a concave
 * body. Bound the bevel by the wall depth and the gap to the other bounded planar faces. */
static std::optional<double> planar_cap_bevel_clearance(
    const Model &model,
    const Selection &selection,
    const std::set<Id> &body_faces,
    const std::map<Id, std::vector<Id>> &uses,
    const double eps)
{
  if (selection.mode != 4 || selection.faces.size() != 1) {
    return {};
  }
  const Face &cap = *face(model, selection.faces.front());
  if (!cap.holes.empty() || cap.outer.size() < 3 || cap.outer.size() != selection.edges.size() ||
      surface(model, cap.surface)->kind != SurfaceKind::Plane)
  {
    return {};
  }
  const auto normal = planar_loop_normal(model, cap, eps);
  if (!normal) {
    return {};
  }
  std::map<Id, Vec3> points;
  for (const Coedge &use : cap.outer) {
    const Edge &rim = *edge(model, use.edge);
    const Id from = rim.vertices[use.reversed ? 1 : 0];
    if (curve(model, rim.curve)->kind != CurveKind::Line ||
        !points.emplace(from, vertex(model, from)->position).second)
    {
      return {};
    }
  }

  double clearance = std::numeric_limits<double>::infinity();
  std::set<Id> local_faces{cap.id};
  std::vector<Vec3> axes{*normal};
  const std::set<Id> selected(selection.edges.begin(), selection.edges.end());
  for (const Coedge &use : cap.outer) {
    const Edge &rim = *edge(model, use.edge);
    const auto &incident = uses.at(rim.id);
    const bool reversed = use.reversed != (cap.orientation < 0);
    const Id from = rim.vertices[reversed ? 1 : 0], to = rim.vertices[reversed ? 0 : 1];
    const Vec3 origin = points.at(from), direction = points.at(to) - origin;
    if (!selected.contains(rim.id) || incident.size() != 2 || length(direction) <= eps) {
      return {};
    }
    const Vec3 inside = cross(*normal, direction / length(direction));
    for (const auto &[id, point] : points) {
      if (id != from && id != to && dot(point - origin, inside) <= eps) {
        return {};
      }
    }
    axes.push_back(inside);
    const Face &wall = *face(model, incident[incident[0] == cap.id ? 1 : 0]);
    if (!local_faces.insert(wall.id).second || wall.outer.size() != 4 || !wall.holes.empty() ||
        surface(model, wall.surface)->kind != SurfaceKind::Plane)
    {
      return {};
    }
    const auto wall_normal = planar_loop_normal(model, wall, eps);
    if (!wall_normal || dot(*wall_normal, inside) >= -1 + 1e-10) {
      return {};
    }
    int rails = 0;
    for (const Coedge &wall_use : wall.outer) {
      const Edge &side = *edge(model, wall_use.edge);
      if (curve(model, side.curve)->kind != CurveKind::Line) {
        return {};
      }
      if (side.id == rim.id) {
        continue;
      }
      for (int end = 0; end < 2; ++end) {
        const Id id = side.vertices[end];
        if (id != from && id != to) {
          continue;
        }
        const Vec3 rail = vertex(model, side.vertices[1 - end])->position - points.at(id);
        const double depth = -dot(rail, *normal);
        if (depth <= eps || length(rail + *normal * depth) > eps) {
          return {};
        }
        clearance = std::min(clearance, depth);
        ++rails;
      }
    }
    if (rails != 2) {
      return {};
    }
  }

  struct Interval {
    double min = std::numeric_limits<double>::infinity();
    double max = -std::numeric_limits<double>::infinity();
    void add(double value)
    {
      min = std::min(min, value);
      max = std::max(max, value);
    }
  };
  const Vec3 origin = points.begin()->second;
  std::vector<Interval> cap_bounds(axes.size());
  for (size_t i = 0; i < axes.size(); ++i) {
    for (const auto &[id, point] : points) {
      cap_bounds[i].add(dot(point - origin, axes[i]));
    }
  }
  for (Id id : body_faces) {
    if (local_faces.contains(id)) {
      continue;
    }
    const Face &remote = *face(model, id);
    std::vector<Vec3> boundary;
    if (!bevel_face_hull(model, remote, boundary)) {
      return {};
    }
    double gap = 0;
    for (size_t i = 0; i < axes.size(); ++i) {
      Interval projected;
      for (const Vec3 point : boundary) {
        projected.add(dot(point - origin, axes[i]));
      }
      gap = std::max({gap, projected.min - cap_bounds[i].max, cap_bounds[i].min - projected.max});
    }
    clearance = std::min(clearance, gap);
    if (clearance <= 8 * eps) {
      return {};
    }
  }
  return clearance > 8 * eps ? std::optional(clearance - 8 * eps) : std::nullopt;
}

/* A single straight edge of a prism can be either an inside or an outside
 * corner. The two end profiles and the ruled strip between them stay inside
 * the convex hull of the original edge and the four trimmed rail endpoints.
 * Bound their displacement by separating the segment from every other face
 * and from the non-incident boundaries of the faces being retrimmed. */
static std::optional<double> planar_edge_clearance(const Model &model,
                                                   const Edge &rim,
                                                   const std::set<Id> &body_faces,
                                                   const std::set<Id> &local_faces,
                                                   const std::vector<Id> &sides,
                                                   const std::set<Id> &seams,
                                                   const double eps)
{
  if (sides.size() != 2 || local_faces.size() != 4 + seams.size() ||
      curve(model, rim.curve)->kind != CurveKind::Line)
  {
    return {};
  }
  const Vec3 a = vertex(model, rim.vertices[0])->position;
  const Vec3 b = vertex(model, rim.vertices[1])->position;
  const double span = length(b - a);
  if (span <= eps) {
    return {};
  }
  const Vec3 axis = (b - a) / span;
  std::vector<Vec3> axes{axis};
  std::set<Id> rails;
  std::map<Id, Vec3> rail_normals;
  double limit = std::numeric_limits<double>::infinity();
  for (Id id : sides) {
    const Face &side = *face(model, id);
    const auto normal = planar_loop_normal(model, side, eps);
    const auto use = std::ranges::find(side.outer, rim.id, &Coedge::edge);
    if (!normal || use == side.outer.end()) {
      return {};
    }
    const Vec3 inward = cross(*normal, use->reversed != (side.orientation < 0) ?
                                           axis * -1 : axis);
    axes.push_back(*normal);
    axes.push_back(inward);
    for (const Coedge &coedge : side.outer) {
      if (coedge.edge == rim.id) {
        continue;
      }
      const Edge &rail = *edge(model, coedge.edge);
      for (int i : {0, 1}) {
        const Id end = rail.vertices[i];
        if (end != rim.vertices[0] && end != rim.vertices[1]) {
          continue;
        }
        const Vec3 delta = vertex(model, rail.vertices[1 - i])->position -
                           vertex(model, end)->position;
        const double depth = dot(delta, inward);
        if (curve(model, rail.curve)->kind != CurveKind::Line || depth <= eps ||
            length(delta - inward * depth) > eps || !rails.insert(rail.id).second)
        {
          return {};
        }
        rail_normals[rail.id] = *normal;
        limit = std::min(limit, depth);
      }
    }
  }
  if (rails.size() != 4 || length(cross(axes[1], axes[3])) <= 1e-9) {
    return {};
  }

  /* Projection intervals give lower bounds on Euclidean clearance. An
   * inconclusive test must fall back to the other proofs, never assume a gap. */
  const auto separate = [&](const std::vector<Vec3> &points) {
    double gap = 0;
    for (const Vec3 direction : axes) {
      double lo = std::numeric_limits<double>::infinity(), hi = -lo;
      for (const Vec3 p : points) {
        const double d = dot(p - a, direction);
        lo = std::min(lo, d);
        hi = std::max(hi, d);
      }
      const double end = dot(b - a, direction);
      gap = std::max({gap, lo - std::max(0.0, end), std::min(0.0, end) - hi});
    }
    limit = std::min(limit, gap);
    return gap > 8 * eps;
  };
  for (Id id : body_faces) {
    const Face &f = *face(model, id);
    const Surface &support = *surface(model, f.surface);
    if (!local_faces.contains(id)) {
      std::vector<Vec3> hull;
      if (!bevel_face_hull(model, f, hull) || !separate(hull)) {
        return {};
      }
      continue;
    }
    if (support.kind != SurfaceKind::Plane || !f.holes.empty()) {
      return {};
    }
    /* A coplanar seam is a valid stopping point. Its two continuations
     * must follow the side planes and meet along the same straight axis. */
    Id continuation = 0;
    if (id != sides[0] && id != sides[1]) {
      const auto n = planar_loop_normal(model, f, eps);
      if (!n) {
        return {};
      }
      int shared = 0;
      for (const Coedge &use : f.outer) {
        const Edge &e = *edge(model, use.edge);
        for (int i : {0, 1}) {
          const Id v = e.vertices[i];
          if (!seams.contains(v)) {
            continue;
          }
          if (rails.contains(e.id)) {
            if (length(rail_normals.at(e.id) - *n) > 1e-9) {
              return {};
            }
            ++shared;
            continue;
          }
          const Vec3 direction = v == rim.vertices[0] ? axis * -1 : axis;
          const Vec3 delta = vertex(model, e.vertices[1 - i])->position - vertex(model, v)->position;
          if (continuation || curve(model, e.curve)->kind != CurveKind::Line ||
              dot(delta, direction) <= eps || length(cross(direction, delta)) > eps)
          {
            return {};
          }
          continuation = e.id;
        }
      }
      if (continuation ? shared != 1 : (shared != 0 || length(cross(*n, axis)) > 1e-9)) {
        return {};
      }
    }
    std::vector<Vec3> boundary;
    for (const Coedge &use : f.outer) {
      const Edge &e = *edge(model, use.edge);
      if (e.id == rim.id || e.id == continuation || rails.contains(e.id)) {
        continue;
      }
      boundary.clear();
      if (!bevel_curve_hull(*curve(model, e.curve), e.start, e.end, boundary) ||
          !separate(boundary))
      {
        return {};
      }
    }
  }
  return limit > 8 * eps ? std::optional(limit - 8 * eps) : std::nullopt;
}

static std::optional<EditResult> bevel_with_local_trims(
    const Model &model,
    Selection selection,
    double width,
    int subdivisions,
    std::string *error,
    bool vertices_only,
    std::string *warning,
    CornerTopology corner_topology)
{
  auto reject = [&](const char *message) -> std::optional<EditResult> {
    if (error)
      *error = message;
    return {};
  };
  std::string legacy_error;
  const bool legacy = validate(model, &legacy_error);
  if (!legacy && !validate_source(model, error)) {
    return {};
  }
  selection = normalize_selection(model, std::move(selection));
  const bool selected_cap = selection.mode == 4 && selection.faces.size() == 1;
  const bool single_edge = selection.mode == 2 && selection.edges.size() == 1;
  const bool rim_edges = selection.mode == 2 && selection.edges.size() > 1;
  if (subdivisions == 0 &&
      (vertices_only || !(single_edge || selected_cap || rim_edges) || model.faces.empty()))
  {
    return reject("Select a straight edge or planar cap for a local chamfer");
  }
  if (model.faces.empty()) {
    if (!legacy) {
      return reject(legacy_error.c_str());
    }
    return fillet_wire_vertices(model, std::move(selection), width, subdivisions, error);
  }
  if (subdivisions > 0) {
    bool handled = false;
    auto circular_cap = bevel_circular_cap(
        model, selection, width, subdivisions, error, handled);
    if (handled)
      return circular_cap;
  }
  if (vertices_only || selection.mode == 1) {
    if (!legacy) {
      return reject(legacy_error.c_str());
    }
    return fillet_vertices(
        model, std::move(selection), width, subdivisions, error, warning, corner_topology);
  }
  if (selection.edges.empty())
    return reject("Select the edges of a closed convex planar body to fillet");
  const auto uses = bevel_edge_uses(model);
  std::map<Id, std::vector<Id>> incident_edges;
  for (const Edge &e : model.edges) {
    incident_edges[e.vertices[0]].push_back(e.id);
    incident_edges[e.vertices[1]].push_back(e.id);
  }
  std::set<Id> body_faces, body_edges, body_vertices;
  std::vector<Id> pending;
  const auto seed_uses = uses.find(selection.edges.front());
  if (seed_uses != uses.end()) {
    for (Id id : seed_uses->second) {
      body_faces.insert(id);
      pending.push_back(id);
    }
  }
  while (!pending.empty()) {
    const Face &f = *face(model, pending.back());
    pending.pop_back();
    auto visit_loop = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        const Edge &e = *edge(model, use.edge);
        body_edges.insert(e.id);
        body_vertices.insert(e.vertices.begin(), e.vertices.end());
        for (Id adjacent : uses.at(e.id))
          if (body_faces.insert(adjacent).second)
            pending.push_back(adjacent);
      }
    };
    visit_loop(f.outer);
    for (const auto &hole : f.holes)
      visit_loop(hole);
  }
  const std::set<Id> selected(selection.edges.begin(), selection.edges.end());
  if (body_faces.empty() ||
      !std::includes(body_edges.begin(), body_edges.end(), selected.begin(), selected.end()))
    return reject("Fillet one connected body at a time");
  if (!validate_source_body(model, *body_faces.begin(), error))
    return {};
  double scale = 1;
  for (const Vertex &v : model.vertices)
    scale = std::max(scale, length(v.position));
  const double eps = 1e-9 * scale;
  const auto hole_clearance = planar_hole_bevel_clearance(model, selected, body_faces, uses, eps);
  auto clearance = hole_clearance;
  /* Edge mode can select any subset of a raised rim. Certify the whole
   * cap for clearance, then trim only the actual selected edges. */
  const auto rim_clearance = [&]() -> std::optional<double> {
    for (Id id : uses.at(selection.edges.front())) {
      Selection cap;
      cap.mode = 4;
      cap.faces = {id};
      for (const Coedge &use : face(model, id)->outer) {
        cap.edges.push_back(use.edge);
      }
      if (std::ranges::all_of(selected, [&](Id edge) {
            return std::ranges::find(cap.edges, edge) != cap.edges.end();
          }))
      {
        if (auto gap = planar_cap_bevel_clearance(model, cap, body_faces, uses, eps)) {
          return gap;
        }
      }
    }
    return {};
  };
  if (subdivisions == 0 && rim_edges && !clearance) {
    clearance = rim_clearance();
    if (!clearance) {
      return reject("Select edges on one clear planar rim for a local chamfer");
    }
  }
  if (subdivisions == 0 && selected_cap) {
    clearance = planar_cap_bevel_clearance(model, selection, body_faces, uses, eps);
    if (!clearance) {
      return reject("The cap rim does not have enough clearance for a local bevel");
    }
  }
  std::set<Id> affected, local_faces;
  for (Id id : selected) {
    const Edge &e = *edge(model, id);
    for (Id v : e.vertices) {
      affected.insert(v);
      for (Id incident : incident_edges[v]) {
        if (!body_edges.contains(incident))
          return reject("Fillet endpoint also belongs to loose wire geometry");
        const auto found = uses.find(incident);
        if (found != uses.end())
          local_faces.insert(found->second.begin(), found->second.end());
      }
    }
  }
  std::map<Id, Vec3> normals;
  std::map<Id, std::vector<Id>> vertex_faces;
  for (Id v : affected) {
    std::set<Id> adjacent_faces;
    for (Id incident : incident_edges[v])
      for (Id f : uses.at(incident))
        adjacent_faces.insert(f);
    vertex_faces[v].assign(adjacent_faces.begin(), adjacent_faces.end());
  }
  std::set<Id> seams;
  if (single_edge && !hole_clearance) {
    for (Id v : affected) {
      if (vertex_faces.at(v).size() == 4) {
        seams.insert(v);
      }
    }
    if (!seams.empty()) {
      const Id rim = selection.edges.front();
      clearance = planar_edge_clearance(
          model, *edge(model, rim), body_faces, local_faces, uses.at(rim), seams, eps);
      if (!clearance) {
        return reject("Bevel needs a clear perpendicular seam or a three-face endpoint");
      }
    }
  }
  for (Id id : local_faces) {
    const Face &f = *face(model, id);
    if (surface(model, f.surface)->kind != SurfaceKind::Plane) {
      return reject("Fillet needs planar faces around the selected edge endpoints");
    }
    if (!f.holes.empty() && !hole_clearance) {
      return reject("Fillet could not certify clearance around the selected opening");
    }
    const auto has_curved_corner = [&](const std::vector<Coedge> &loop) {
      return std::ranges::any_of(loop, [&](const Coedge &use) {
        const Edge &e = *edge(model, use.edge);
        return (affected.contains(e.vertices[0]) || affected.contains(e.vertices[1])) &&
               curve(model, e.curve)->kind != CurveKind::Line;
      });
    };
    if (has_curved_corner(f.outer) || std::ranges::any_of(f.holes, has_curved_corner)) {
      return reject("Fillet needs straight edges meeting each selected edge endpoint");
    }
    const auto n = planar_loop_normal(model, f, eps);
    if (!n) {
      return reject("Fillet cannot use a degenerate face");
    }
    normals[id] = *n;
    if (clearance) {
      continue;
    }
    const Vec3 origin = vertex(model, edge(model, f.outer.front().edge)->vertices[0])->position;
    const auto outside = [&](Vec3 point) { return dot(point - origin, *n) > eps; };
    if (std::ranges::any_of(body_vertices, [&](Id v) { return outside(vertex(model, v)->position); })) {
      if (single_edge) {
        const Id rim = selection.edges.front();
        clearance = planar_edge_clearance(
            model, *edge(model, rim), body_faces, local_faces, uses.at(rim), seams, eps);
        if (clearance) {
          continue;
        }
      }
      if (selected_cap || rim_edges) {
        clearance = selected_cap ?
                        planar_cap_bevel_clearance(model, selection, body_faces, uses, eps) :
                        rim_clearance();
        if (clearance) {
          continue;
        }
      }
      const std::vector<Id> component(body_faces.begin(), body_faces.end());
      if (auto outward = outward_bevel_source(model, component, eps)) {
        auto result = bevel_with_local_trims(*outward,
                                              std::move(selection),
                                              width,
                                              subdivisions,
                                              error,
                                              vertices_only,
                                              warning,
                                              corner_topology);
        if (result) {
          restore_inward_bevel_winding(result->model, model.next_id, component);
        }
        return result;
      }
      return reject("Cannot certify bevel clearance at this corner or its endpoints");
    }
    if (!legacy) {
      // Positive spline weights keep each original curve and patch in its
      // control hull. The remote geometry must stay behind the local planes.
      for (Id body_face : body_faces) {
        const Surface &support = *surface(model, face(model, body_face)->surface);
        if (support.spline && std::ranges::any_of(support.spline->poles, outside)) {
          return reject("A stored spline surface extends past a supporting bevel plane");
        }
      }
      for (Id body_edge : body_edges) {
        const Curve &support = *curve(model, edge(model, body_edge)->curve);
        if (support.spline && std::ranges::any_of(support.spline->poles, outside)) {
          return reject("A stored spline curve extends past a supporting bevel plane");
        }
      }
    }
  }
  return fillet_trimmed_edges(model,
                              selection,
                              normals,
                              uses,
                              vertex_faces,
                              seams,
                              width,
                              subdivisions,
                              corner_topology,
                              eps,
                              clearance,
                              error);
}

std::optional<EditResult> fillet(const Model &model,
                                 Selection selection,
                                 double width,
                                 int subdivisions,
                                 std::string *error,
                                 bool vertices_only,
                                 std::string *warning,
                                 CornerTopology corner_topology)
{
  if (!std::isfinite(width) || width <= 0 || subdivisions < 1 || subdivisions > 32) {
    if (error) {
      *error = "Fillet needs a positive width and 1 to 32 subdivisions";
    }
    return {};
  }
  return bevel_with_local_trims(model,
                            std::move(selection),
                            width,
                            subdivisions,
                            error,
                            vertices_only,
                            warning,
                            corner_topology);
}

std::optional<EditResult> chamfer_planar_edges(const Model &model,
                                                    Selection selection,
                                                    double width,
                                                    std::string *error)
{
  if (!std::isfinite(width) || width <= 0) {
    if (error) {
      *error = "Bevel width must be finite and positive";
    }
    return {};
  }
  return bevel_with_local_trims(
      model, std::move(selection), width, 0, error, false, nullptr, CornerTopology::Quads);
}

std::optional<EditResult> chamfer_planar_cap(const Model &model,
                                            Selection selection,
                                            double width,
                                            std::string *error)
{
  return bevel_with_local_trims(
      model, std::move(selection), width, 0, error, false, nullptr, CornerTopology::Quads);
}
}  // namespace blender::solid
