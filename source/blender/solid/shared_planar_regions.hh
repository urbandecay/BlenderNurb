/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "spline_sweep.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid::detail {
struct SharedPlanarRegionPair {
  Id first = 0,second = 0;
  bool same_sense = false;
};
struct SharedPlanarRegionMatches {
  std::vector<SharedPlanarRegionPair> pairs;
  size_t visits = 0;
};
/** Internal to complete discovery, AFTER connected source trims/maps have been
 * checked. Identity requires the same native cycles, exact planar supports,
 * and exact border incidence or a common canonical chart for a rounded edge.
 * Complete native callers can also admit identical injective swept supports.
 * The caller establishes complete discovery and the closed-body contract. */
inline SharedPlanarRegionMatches match_shared_planar_regions(const Model &model,
    const std::array<std::vector<Id>,2> &operands,double tolerance,size_t max_visits,
    bool allow_spline_sweeps = false)
{
  if (!max_visits || max_visits > 16777216)
    throw std::runtime_error("Invalid shared planar region work budget");
  SharedPlanarRegionMatches result;
  auto visit = [&]() {
    if (result.visits == max_visits) throw std::runtime_error("Shared planar region work budget exceeded");
    ++result.visits;
  };
  using Loop = std::vector<std::pair<Id,bool>>;
  using Key = std::vector<Loop>;
  struct Entry {
    const Face *face = nullptr;
    int outer_sense = 0;
    std::map<Loop,int> holes;
    std::optional<int> sweep;
  };
  std::map<Key,std::array<Entry,2>> index;
  const IdIndex<Face> faces(model.faces); const IdIndex<Surface> surfaces(model.surfaces);
  const IdIndex<Edge> edges(model.edges); const IdIndex<Curve> curves(model.curves);
  std::set<Id> unique;
  for (size_t operand = 0; operand < 2; ++operand) for (Id id : operands[operand]) {
    visit(); if (!unique.insert(id).second) throw std::runtime_error("Shared region candidates have repeated ownership");
    const Face &f = *faces.at(id);
    const Surface &support = *surfaces.at(f.surface);
    const auto sweep = allow_spline_sweeps ? axis_aligned_spline_ruling(support) : std::nullopt;
    if (support.kind != SurfaceKind::Plane && !sweep) continue;
    std::set<Id> used;
    auto canonical = [&](const std::vector<Coedge> &loop) -> std::pair<Loop,int> {
      if (loop.empty()) throw std::runtime_error("Shared region has an empty border loop");
      size_t first = 0;
      for (size_t i = 0; i < loop.size(); ++i) {
        visit();
        if (!used.insert(loop[i].edge).second) throw std::runtime_error("Shared region needs resolved native seam occurrences");
        if (loop[i].edge < loop[first].edge) first = i;
      }
      const bool reverse = loop[first].reversed;
      Loop key; key.reserve(loop.size());
      for (size_t i = 0; i < loop.size(); ++i) {
        visit(); const auto &use = loop[(first+(reverse ? loop.size()-i : i))%loop.size()];
        key.emplace_back(use.edge,use.reversed != reverse);
      }
      return {std::move(key),reverse ? -1 : 1};
    };
    auto outer = canonical(f.outer);
    Key key{std::move(outer.first)}; Entry entry{&f,outer.second,{},sweep};
    for (const auto &hole : f.holes) {
      auto loop = canonical(hole);
      if (!entry.holes.emplace(loop.first,loop.second).second)
        throw std::runtime_error("Shared region repeats a hole boundary");
      key.push_back(std::move(loop.first));
    }
    std::sort(key.begin()+1,key.end());
    auto &slot = index[key][operand];
    if (slot.face) throw std::runtime_error("Shared region has ambiguous same-operand boundary ownership");
    slot = std::move(entry);
  }
  auto in_plane = [&](const Curve &c,const Surface &plane) {
    auto point = [&](Vec3 p) {
      visit(); Curve a; a.origin = p;
      const auto sign = exact::line_plane_sign(plane,a,0); return sign && *sign == 0;
    };
    auto direction = [&](Vec3 p) {
      visit(); Curve a; a.origin = plane.origin; a.u = p;
      const auto sign = exact::line_plane_sign(plane,a,1); return sign && *sign == 0;
    };
    if (c.kind == CurveKind::BSpline) {
      if (!c.spline) return false;
      for (Vec3 pole : c.spline->poles) if (!point(pole)) return false;
      return true;
    }
    if (c.kind == CurveKind::RationalQuadratic) return point(c.origin) && point(c.u) && point(c.v);
    if (!point(c.origin) || !direction(c.u)) return false;
    if (c.kind != CurveKind::Line && !direction(c.v)) return false;
    return c.kind != CurveKind::Cubic || direction(c.w);
  };
  auto same_map = [&](const Curve &a,const Curve &b) {
    visit();
    if (a.kind != b.kind || a.origin != b.origin || a.u != b.u || a.v != b.v || a.w != b.w) return false;
    if (a.spline == b.spline) return true;
    if (!a.spline || !b.spline) return false;
    const auto &x = *a.spline,&y = *b.spline;
    if (x.degree != y.degree || x.knots.size() != y.knots.size() || x.poles.size() != y.poles.size() ||
        x.weights.size() != y.weights.size()) return false;
    for (size_t i = 0; i < x.knots.size(); ++i) { visit(); if (x.knots[i] != y.knots[i]) return false; }
    for (size_t i = 0; i < x.poles.size(); ++i) { visit(); if (x.poles[i] != y.poles[i]) return false; }
    for (size_t i = 0; i < x.weights.size(); ++i) { visit(); if (x.weights[i] != y.weights[i]) return false; }
    return true;
  };
  using MappedBorders = std::map<Id, const Curve *>;
  auto checked_border = [&](const Face &f, const Surface &plane, bool identical_chart,
                            MappedBorders &rounded) {
    auto check = [&](const auto &loop) {
      for (const auto &use : loop) {
        visit(); const Edge &e = *edges.at(use.edge); const Curve &c = *curves.at(e.curve);
        const bool incident = in_plane(c, plane);
        if (!incident) {
          if (!use.parameter_curve) return false;
          if (!identical_chart) {
            if (c.kind != CurveKind::Line || use.parameter_curve->kind != CurveKind::Line) {
              return false;
            }
            rounded.emplace(e.id, use.parameter_curve.get());
          }
        }
        if (use.parameter_curve) {
          if (c.spline) {
            for (size_t i = 0; i < c.spline->knots.size() + c.spline->poles.size(); ++i) {
              visit();
            }
          }
          // Rounded coedges must have the identical, independently validated
          // parameterization in both copies of the chart.
          const auto projected = planar_parameter_curve(
              c, e, plane, incident ? tolerance : tolerance / 16);
          if (!projected || !same_map(*use.parameter_curve, *projected)) {
            // An exact spatial rim on the common plane already gives both
            // charts the same finite boundary. Check each stored map over
            // the entire edge even if projecting it rounds differently.
            // A rim off the plane still needs the common lifted trim proof.
            if (!identical_chart && !incident) {
              return false;
            }
            if (const auto &spline = use.parameter_curve->spline) {
              for (size_t i = 0; i < spline->knots.size() + spline->poles.size(); ++i) {
                visit();
              }
            }
            const double map_tolerance = tolerance / 16;
            double projection_tolerance = map_tolerance;
            const bool check_shared_projection = incident && identical_chart && projected &&
                                                 c.kind == CurveKind::BSpline;
            if (incident && (!identical_chart || check_shared_projection)) {
              // Independent projections of the same exact rim may round
              // differently. Keep that allowance below the modeling tolerance.
              double scale = std::max({1., length(plane.origin), length(plane.u), length(plane.v),
                                       length(evaluate(c, e.start)), length(evaluate(c, e.end))});
              if (c.spline) {
                for (const Vec3 pole : c.spline->poles) {
                  visit();
                  scale = std::max(scale, length(pole));
                }
              }
              if (!std::isfinite(scale)) {
                return false;
              }
              projection_tolerance = std::min(
                  projection_tolerance, 128 * std::numeric_limits<double>::epsilon() * scale);
            }
            if (check_shared_projection) {
              // The common source curve is exactly on this plane. Both UV
              // versions must use its native basis and lift within roundoff
              // on the entire interval. The spline control bound checks both.
              if (validate_planar_parameter_curve(c, *projected, plane, e, projection_tolerance) &&
                  validate_planar_parameter_curve(
                      c, *use.parameter_curve, plane, e, projection_tolerance))
              {
                continue;
              }
            }
            const size_t allowance = std::min(max_visits - result.visits, size_t(8192));
            const auto proof = check_parameter_curve(
                c, *use.parameter_curve, plane, e,
                identical_chart ? map_tolerance : projection_tolerance, nullptr, nullptr, allowance);
            result.visits += proof.visited;
            if (proof.status != ParameterCurveStatus::Verified) {
              return false;
            }
            if (!incident || identical_chart) {
              rounded.emplace(e.id, use.parameter_curve.get());
            }
          }
        }
      }
      return true;
    };
    if (!check(f.outer)) return false;
    for (const auto &hole : f.holes) if (!check(hole)) return false;
    return true;
  };
  for (const auto &[key,pair] : index) {
    (void)key;
    if (!pair[0].face || !pair[1].face) continue;
    const Face &a = *pair[0].face,&b = *pair[1].face;
    const Surface &sa = *surfaces.at(a.surface),&sb = *surfaces.at(b.surface);
    if (pair[0].sweep || pair[1].sweep) {
      if (!pair[0].sweep || !pair[1].sweep ||
          pair[0].sweep != pair[1].sweep ||
          !have_same_spline_ruling_profile(sa, sb, *pair[0].sweep))
      {
        continue;
      }
      // The common profile is injective. The verified original parameter
      // maps give the same physical finite region when their cycles agree.
    }
    else {
      bool coplanar = true;
      for (Vec3 direction : {sb.u,sb.v}) {
        Curve axis; axis.origin = sb.origin; axis.u = direction;
        for (double t : {0.,1.}) {
          visit(); const auto sign = exact::line_plane_sign(sa,axis,t);
          coplanar &= sign && *sign == 0;
        }
      }
      const bool identical_chart = sa.origin == sb.origin && sa.u == sb.u && sa.v == sb.v;
      std::array<MappedBorders, 2> rounded;
      if (!coplanar || !checked_border(a, sa, identical_chart, rounded[0]) ||
          !checked_border(b, sb, identical_chart, rounded[1]))
      {
        continue;
      }
      // Different chart origins and axes can describe the same rounded
      // straight border. Compare the lifted affine coefficients exactly over
      // the whole edge before accepting shared ownership.
      const auto same_lift = [&](const auto &entry) {
        const auto &[id, first] = entry;
        const auto other = rounded[1].find(id);
        if (other == rounded[1].end()) return false;
        const Curve &second = *other->second;
        if (identical_chart) {
          return same_map(*first, second);
        }
        for (int axis = 0; axis < 3; ++axis) {
          visit();
          const auto origin = exact::product_sum_sign({
              {sa.origin[axis]}, {sa.u[axis], first->origin.x}, {sa.v[axis], first->origin.y},
              {-sb.origin[axis]}, {-sb.u[axis], second.origin.x}, {-sb.v[axis], second.origin.y}});
          const auto direction = exact::product_sum_sign({
              {sa.u[axis], first->u.x}, {sa.v[axis], first->u.y},
              {-sb.u[axis], second.u.x}, {-sb.v[axis], second.u.y}});
          if (origin != 0 || direction != 0) return false;
        }
        return true;
      };
      if (rounded[0].size() != rounded[1].size() || !std::ranges::all_of(rounded[0], same_lift)) {
        continue;
      }
    }
    const int relation = pair[0].outer_sense*pair[1].outer_sense;
    for (const auto &[loop,sense] : pair[0].holes) {
      visit();
      if (sense*pair[1].holes.at(loop) != relation)
        throw std::runtime_error("Shared region outer and hole orientations disagree");
    }
    result.pairs.push_back({a.id,b.id,relation*a.orientation*b.orientation == 1});
  }
  return result;
}
}  // namespace blender::solid::detail
