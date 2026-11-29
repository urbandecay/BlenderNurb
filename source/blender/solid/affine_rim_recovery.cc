/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "affine_rim_recovery.hh"

#include "SOL_spline.hh"
#include "exact_predicates.hh"
#include "id_index.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>

namespace blender::solid::detail {
namespace {

/** The data checks below only admit two-pole, positive affine spans. */
bool affine_spline(const Curve &curve)
{
  return curve.kind == CurveKind::BSpline && curve.spline && curve.spline->degree == 1 &&
         curve.spline->poles.size() == 2 && curve.spline->weights.size() == 2 &&
         curve.spline->weights[0] == curve.spline->weights[1] && curve.spline->weights[0] > 0;
}

std::optional<double> exact_rim_coordinate(detail::exact::Expansion numerator,
                                           const detail::exact::Expansion &denominator)
{
  using namespace detail::exact;
  const auto value = rounded_ratio(numerator, denominator);
  if (!value || !accumulate_scaled(numerator, denominator, -*value) ||
      numerator.back() != 0)
  {
    return {};
  }
  return value;
}

}  // namespace

std::optional<Curve> exact_affine_rim_map(const Curve &map)
{
  using namespace detail::exact;
  if (map.kind == CurveKind::Line) {
    return map;
  }
  if (!affine_spline(map)) {
    return {};
  }
  const auto &spline = *map.spline;
  const auto &knots = spline.knots;
  if (knots.size() != 4 || knots[0] != knots[1] || knots[2] != knots[3]) {
    return {};
  }
  const double a = knots[1], b = knots[2];
  const auto width = product_sum({{b}, {-a}});
  if (!width || !(a < b)) {
    return {};
  }
  Curve affine;
  for (int axis = 0; axis < 3; ++axis) {
    const double p = spline.poles[0][axis], q = spline.poles[1][axis];
    const auto offset = product_sum({{b, p}, {-a, q}});
    const auto slope = product_sum({{q}, {-p}});
    const auto origin = offset ? exact_rim_coordinate(*offset, *width) : std::nullopt;
    const auto direction = slope ? exact_rim_coordinate(*slope, *width) : std::nullopt;
    if (!origin || !direction) {
      return {};
    }
    affine.origin[axis] = *origin;
    affine.u[axis] = *direction;
  }
  return affine;
}

namespace {

std::optional<Curve> exact_affine_rim_lift(const Surface &support, const Curve &map)
{
  using namespace detail::exact;
  const auto uv = exact_affine_rim_map(map);
  if (!uv || uv->origin.z != 0 || uv->u.z != 0) {
    return {};
  }
  Curve line;
  if (support.kind == SurfaceKind::Plane) {
    for (int axis = 0; axis < 3; ++axis) {
      const auto intercept = product_sum({{support.origin[axis]},
                                          {support.u[axis], uv->origin.x},
                                          {support.v[axis], uv->origin.y}});
      const auto slope = product_sum({{support.u[axis], uv->u.x},
                                      {support.v[axis], uv->u.y}});
      const auto origin = intercept ? exact_rim_coordinate(*intercept, {1}) : std::nullopt;
      const auto direction = slope ? exact_rim_coordinate(*slope, {1}) : std::nullopt;
      if (!origin || !direction) {
        return {};
      }
      line.origin[axis] = *origin;
      line.u[axis] = *direction;
    }
    return line;
  }
  if (support.kind != SurfaceKind::BSpline || !support.spline ||
      (uv->u.x == 0) == (uv->u.y == 0))
  {
    return {};
  }
  const auto &surface = *support.spline;
  const int fixed = uv->u.x == 0 ? 0 : 1, along = 1 - fixed;
  const size_t count = fixed == 0 ? surface.u_count : surface.v_count;
  const int degree = fixed == 0 ? surface.u_degree : surface.v_degree;
  const auto &knots = fixed == 0 ? surface.u_knots : surface.v_knots;
  const auto &running = fixed == 0 ? surface.v_knots : surface.u_knots;
  const int running_degree = fixed == 0 ? surface.v_degree : surface.u_degree;
  if (running_degree != 1 || running.size() != 4 || running.front() != running[1] ||
      running.back() != running[2])
  {
    return {};
  }
  const double fixed_value = uv->origin[fixed];
  size_t row;
  if (fixed_value == knots.front() && fixed_value == knots[degree]) {
    row = 0;
  }
  else if (fixed_value == knots.back() && fixed_value == knots[count]) {
    row = count - 1;
  }
  else {
    return {};
  }
  const size_t first = fixed == 0 ? row : row * surface.u_count;
  const size_t last = first + (fixed == 0 ? surface.u_count : 1);
  const double low = running[1], high = running[2];
  const auto width = product_sum({{high}, {-low}});
  if (surface.weights[first] != surface.weights[last] || !width || !(low < high)) {
    return {};
  }
  for (int axis = 0; axis < 3; ++axis) {
    const double a = surface.poles[first][axis], b = surface.poles[last][axis];
    const auto intercept = product_sum({{a, high}, {-b, low},
                                        {b, uv->origin[along]}, {-a, uv->origin[along]}});
    const auto slope = product_sum({{b, uv->u[along]}, {-a, uv->u[along]}});
    const auto origin = intercept ? exact_rim_coordinate(*intercept, *width) : std::nullopt;
    const auto direction = slope ? exact_rim_coordinate(*slope, *width) : std::nullopt;
    if (!origin || !direction) {
      return {};
    }
    line.origin[axis] = *origin;
    line.u[axis] = *direction;
  }
  return line;
}

}  // namespace

std::optional<Model> recover_affine_source_rims(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &operands,
    double tolerance,
    size_t work)
{
  if (!(tolerance > 0) || !std::isfinite(tolerance)) {
    return {};
  }
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Surface> surfaces(source.surfaces);
  struct Candidate {
    std::optional<Curve> lift;
    int uses = 0, agreeing = 0;
    bool conflict = false;
  };
  std::map<Id, Candidate> candidates;
  for (const auto operand : operands) {
    for (const auto &region : operand) {
      const Face &face = *faces.at(region.face);
      const Surface &support = *surfaces.at(face.surface);
      const auto collect = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          if (!work) {
            return false;
          }
          --work;
          const Edge &edge = *edges.at(use.edge);
          const Curve &old = *curves.at(edge.curve);
          if (!affine_spline(old)) {
            continue;
          }
          const auto [low, high] = std::minmax(edge.start, edge.end);
          const auto &spline = *old.spline;
          if (!std::ranges::equal(spline.knots, std::array{low, low, high, high})) {
            continue;
          }
          auto &candidate = candidates[edge.id];
          ++candidate.uses;
          if (!use.parameter_curve) {
            continue;
          }
          const auto line = exact_affine_rim_lift(support, *use.parameter_curve);
          if (!line) {
            continue;
          }
          if (candidate.lift && (candidate.lift->origin != line->origin ||
                                 candidate.lift->u != line->u))
          {
            candidate.conflict = true;
          }
          candidate.lift = *line;
          ++candidate.agreeing;
        }
        return true;
      };
      if (!collect(face.outer) || !std::ranges::all_of(face.holes, collect)) {
        return {};
      }
    }
  }
  std::optional<Model> recovered;
  // Both representations are affine on the same full trim. Bounding the
  // original endpoint differences bounds every interior point as well.
  const auto close_to_saved_span = [&](const Edge &edge, const Curve &line) {
    const auto &old = *curves.at(edge.curve)->spline;
    const auto [low, high] = std::minmax(edge.start, edge.end);
    for (int end = 0; end < 2; ++end) {
      const double t = end == 0 ? low : high;
      const Vec3 pole = old.poles[end];
      const double scale = std::max({1., length(pole), length(line.origin), length(line.u) * std::abs(t)});
      const double bound = std::min(tolerance / 32, 32 * std::numeric_limits<double>::epsilon() * scale);
      if (!std::isfinite(scale)) {
        return false;
      }
      for (int axis = 0; axis < 3; ++axis) {
        const auto sign = detail::exact::product_sum_sign(
            {{line.origin[axis]}, {line.u[axis], t}, {-pole[axis]}, {bound}});
        const auto other = detail::exact::product_sum_sign(
            {{line.origin[axis]}, {line.u[axis], t}, {-pole[axis]}, {-bound}});
        if (!sign || !other || *sign < 0 || *other > 0) {
          return false;
        }
      }
    }
    return true;
  };
  using Key = std::array<double, 8>;
  const auto key = [&](const Edge &edge) -> Key {
    const auto &spline = *curves.at(edge.curve)->spline;
    const Vec3 a = spline.poles.front(), b = spline.poles.back();
    return {spline.knots[1], spline.knots[2], a.x, a.y, a.z, b.x, b.y, b.z};
  };
  // Copies of the same exact affine span must keep the same carrier after
  // recovery, so a proved interface remains shareable between bodies.
  std::map<Key, Curve> proved;
  std::set<Key> conflicting;
  for (const auto &[id, candidate] : candidates) {
    const Edge &edge = *edges.at(id);
    if (candidate.conflict) {
      conflicting.insert(key(edge));
      continue;
    }
    if (candidate.uses != 2 || candidate.agreeing != 2 || !candidate.lift ||
        candidate.lift->u == Vec3{} || !close_to_saved_span(edge, *candidate.lift))
    {
      continue;
    }
    const auto [at, inserted] = proved.try_emplace(key(edge), *candidate.lift);
    if (!inserted && (at->second.origin != candidate.lift->origin ||
                      at->second.u != candidate.lift->u))
    {
      conflicting.insert(at->first);
    }
  }
  for (const auto &[id, candidate] : candidates) {
    if (!candidate.lift) {
      continue;
    }
    const Edge &edge = *edges.at(id);
    const auto at = proved.find(key(edge));
    if (at != proved.end() && (at->second.origin != candidate.lift->origin ||
                               at->second.u != candidate.lift->u))
    {
      conflicting.insert(at->first);
    }
  }
  for (const auto &[id, candidate] : candidates) {
    const Edge *edge = edges.at(id);
    const auto at = proved.find(key(*edge));
    if (candidate.uses != 2 || at == proved.end() || conflicting.contains(at->first)) {
      continue;
    }
    if (!recovered) {
      recovered = source;
      recovered->affine_source.reset();
    }
    if (recovered->next_id == std::numeric_limits<Id>::max()) {
      return {};
    }
    Curve line = at->second;
    line.id = recovered->next_id++;
    recovered->edges[edge - source.edges.data()].curve = line.id;
    recovered->curves.push_back(std::move(line));
  }
  if (recovered && !validate_source(*recovered)) {
    return {};
  }
  return recovered;
}


}  // namespace blender::solid::detail
