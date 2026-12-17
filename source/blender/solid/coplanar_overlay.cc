/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_coplanar.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "SOL_surface_search.hh"
#include "SOL_uv_arrangement.hh"
#include "boundary_interface.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "planar_projection.hh"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>

namespace blender::solid {
std::optional<std::vector<detail::PlanarSplineConicContact>> detail::planar_spline_conic_crossings(
    const Curve &spline,
    const Edge &spline_trim,
    const Curve &conic,
    const Edge &conic_trim,
    const Surface &plane,
    double tolerance,
    size_t &work)
{
  if (spline.kind != CurveKind::BSpline || !spline.spline || conic.kind != CurveKind::Conic ||
      plane.kind != SurfaceKind::Plane || !(tolerance > 0) || !std::isfinite(tolerance))
  {
    return {};
  }
  for (const Vec3 axis : {conic.u, conic.v}) {
    if (work < 2) {
      return {};
    }
    work -= 2;
    const Curve radial{0, CurveKind::Line, conic.origin, axis};
    if (detail::exact::line_plane_sign(plane, radial, 0) != 0 ||
        detail::exact::line_plane_sign(plane, radial, 1) != 0)
    {
      return {};
    }
  }
  // Positive rational weights keep the whole spline in the common plane.
  for (const Vec3 pole : spline.spline->poles) {
    if (!work) {
      return {};
    }
    --work;
    if (detail::exact::line_plane_sign(plane, {0, CurveKind::Line, pole}, 0) != 0) {
      return {};
    }
  }
  const auto [low, high] = std::minmax(conic_trim.start, conic_trim.end);
  if (!(0 < high - low && high - low <= 2 * std::numbers::pi)) {
    return {};
  }
  // The elliptic cylinder through the conic gives the same zero set in
  // the shared plane. Reuse the complete spline/quadric root inventory.
  Surface cylinder{0, SurfaceKind::Cylinder, conic.origin, conic.u, conic.v};
  cylinder.w = cross(plane.u, plane.v);
  const auto roots = detail::bound_spatial_quadric_roots(spline, spline_trim, cylinder, work);
  if (!roots) {
    return {};
  }
  const SurfaceDomain chart{{low, -1}, {high, 1}};
  const auto interval = std::minmax(spline_trim.start, spline_trim.end);
  std::vector<PlanarSplineConicContact> result;
  std::map<double, double> angular_brackets;
  for (const auto &root : *roots) {
    if (!work || !(interval.first < root.parameter[0] && root.parameter[1] < interval.second)) {
      return {};
    }
    --work;
    const auto world = bound_curve(spline, root.parameter[0], root.parameter[1]);
    const auto angles = world ? detail::enclose_quadric_chart(cylinder, *world, chart) :
                                std::nullopt;
    if (!angles) {
      return {};
    }
    if (angles->max[0] < low || high < angles->min[0]) {
      continue;
    }
    if (!(low < angles->min[0] && angles->max[0] < high)) {
      return {};
    }
    const auto next = angular_brackets.lower_bound(angles->min[0]);
    if ((next != angular_brackets.end() && next->first <= angles->max[0]) ||
        (next != angular_brackets.begin() && std::prev(next)->second >= angles->min[0]))
    {
      return {};
    }
    angular_brackets.emplace(angles->min[0], angles->max[0]);
    const Vec3 position = evaluate(spline, root.representative);
    const auto uv = detail::enclose_quadric_chart(cylinder, {position, position}, chart);
    if (!uv) {
      return {};
    }
    const double t = std::midpoint(uv->min[0], uv->max[0]);
    if (t < angles->min[0] || angles->max[0] < t ||
        !(length(world->max - world->min) <= tolerance / 16) ||
        !(length(position - evaluate(conic, t)) <= tolerance / 16))
    {
      return {};
    }
    result.push_back({{0, position, {{spline_trim.id, root.representative}, {conic_trim.id, t}}},
                      root.parameter,
                      {angles->min[0], angles->max[0]}});
  }
  return result;
}

namespace {
struct CoplanarBorders {
  std::array<Id,2> ids{};
  std::array<const Face *,2> faces{};
  std::array<const Surface *,2> planes{};
  std::map<Id,unsigned> owners;
  std::map<Id,std::array<std::shared_ptr<const Curve>,2>> maps;
  std::vector<IntersectionEvent> events;
  double world_scale = 1,uv_scale = 1;
  size_t compared_pairs = 0,junction_visits = 0;
};

double coplanar_uv_tolerance(const CoplanarBorders &b, const PlanarCutCrossingOptions &policy)
{
  const auto &plane = *b.planes[0];
  const double lu = length(plane.u), lv = length(plane.v);
  const double factor = std::hypot(1 / lu, 1 / lv) /
                        length(cross(plane.u / lu, plane.v / lv));
  const double tolerance =
      (2 * policy.distance_tolerance + 512 * std::numeric_limits<double>::epsilon() * b.world_scale) *
          factor +
      128 * std::numeric_limits<double>::epsilon() * b.uv_scale;
  if (!std::isfinite(tolerance)) {
    throw std::runtime_error("Coplanar chart precision exceeded range");
  }
  return tolerance;
}

/** The source topology already joins these rims. Prove that their projected
 * lines have no second crossing, even if their endpoints rounded off the plane. */
bool projected_line_endpoint(const Surface &plane,
                             const Edge &a,
                             const Curve &p,
                             const Edge &b,
                             const Curve &q,
                             const IdIndex<Vertex> &vertices,
                             double tolerance)
{
  const auto end = std::find_first_of(a.vertices.begin(), a.vertices.end(),
                                      b.vertices.begin(), b.vertices.end());
  const auto projection = detail::planar_projection(plane);
  if (end == a.vertices.end() || !projection) {
    return false;
  }
  const auto [x, y] = *projection;
  const auto determinant = detail::exact::product_sum({{p.u[x], q.u[y]}, {-p.u[y], q.u[x]}});
  if (!determinant || determinant->back() == 0) {
    return false;
  }
  const Vec3 position = vertices.at(*end)->position;
  const auto at_vertex = [&](const Curve &line, double endpoint, Vec3 direction) {
    const auto numerator = detail::exact::product_sum({{q.origin[x], direction[y]},
                                                        {-p.origin[x], direction[y]},
                                                        {-q.origin[y], direction[x]},
                                                        {p.origin[y], direction[x]}});
    const auto root = numerator ? detail::exact::rounded_ratio(*numerator, *determinant) :
                                  std::nullopt;
    if (!root) {
      return false;
    }
    const auto bounds = bound_curve(line,
                                    std::min(endpoint, std::nextafter(*root, -INFINITY)),
                                    std::max(endpoint, std::nextafter(*root, INFINITY)));
    if (!bounds) {
      return false;
    }
    Vec3 extent;
    for (int axis = 0; axis < 3; ++axis) {
      extent[axis] = std::max(position[axis] - bounds->min[axis],
                              bounds->max[axis] - position[axis]);
    }
    const double roundoff = 256 * std::numeric_limits<double>::epsilon() *
                            std::max({1., length(position), length(line.origin)});
    return length(extent) <= std::min(roundoff, tolerance / 32);
  };
  return at_vertex(p, end == a.vertices.begin() ? a.start : a.end, q.u) &&
         at_vertex(q, *end == b.vertices[0] ? b.start : b.end, p.u);
}

/** A saved cut can have two independently clamped spline segments.
 * Prove their projected interiors disjoint without converting either to a
 * rounded origin/direction pair. Only an already identified vertex qualifies. */
template<typename Visit>
static bool separated_clamped_trims(const Surface &plane,
                                   const Edge &a,
                                   const Curve &p,
                                   const Edge &b,
                                   const Curve &q,
                                   const IdIndex<Vertex> &vertices,
                                   const double tolerance,
                                   const Visit &visit)
{
  const auto projection = detail::planar_projection(plane);
  if (!projection) {
    return false;
  }
  for (const int i : {0, 1}) {
    for (const int j : {0, 1}) {
      if (a.vertices[i] != b.vertices[j]) {
        continue;
      }
      const Vec3 position = vertices.at(a.vertices[i])->position;
      const auto segment = [&](const Edge &edge, const Curve &curve, int end)
          -> std::optional<std::array<Vec3, 2>> {
        if (curve.kind == CurveKind::Line) {
          const double t = end ? edge.end : edge.start, other = end ? edge.start : edge.end;
          const Vec3 far = evaluate(curve, other);
          for (int axis = 0; axis < 3; ++axis) {
            if (detail::exact::product_sum_sign(
                    {{curve.origin[axis]}, {curve.u[axis], t}, {-position[axis]}}) != 0 ||
                detail::exact::product_sum_sign(
                    {{curve.origin[axis]}, {curve.u[axis], other}, {-far[axis]}}) != 0)
            {
              return {};
            }
          }
          return std::array{position, far};
        }
        if (!curve.spline) {
          return {};
        }
        const auto &spline = *curve.spline;
        const double t = end ? edge.end : edge.start;
        const bool first = t == spline.knots.front() && t == spline.knots[spline.degree];
        if (!first && !(t == spline.knots.back() && t == spline.knots[spline.poles.size()])) {
          return {};
        }
        const size_t k = first ? 0 : spline.poles.size() - 1;
        const Vec3 pole = spline.poles[k];
        const double roundoff = 64 * std::numeric_limits<double>::epsilon() *
                                std::max({1., length(pole), length(position)});
        if (!(length(pole - position) <= std::min(roundoff, tolerance / 16))) {
          return {};
        }
        /* A positive-weight spline stays strictly to one side of its
         * clamped tip if every other pole is strictly on that side. */
        Vec3 side = first ? spline.poles.back() : spline.poles.front();
        visit(spline.poles.size());
        for (size_t n = 0; n < spline.poles.size(); ++n) {
          if (!(spline.weights[n] > 0)) {
            return {};
          }
          if (n != k) {
            for (int axis = 0; axis < 3; ++axis) {
              const double value = spline.poles[n][axis];
              if (!((value < pole[axis] && side[axis] < pole[axis]) ||
                    (value > pole[axis] && side[axis] > pole[axis])))
              {
                side[axis] = pole[axis];
              }
            }
          }
        }
        return std::array{pole, side};
      };
      const auto u = segment(a, p, i), v = segment(b, q, j);
      if (!u || !v) {
        return false;
      }
      const auto [x, y] = *projection;
      for (const int axis : {x, y}) {
        const double start = (*u)[0][axis], stop = (*v)[0][axis];
        const double left = (*u)[1][axis], right = (*v)[1][axis];
        if ((left < start && start <= stop && stop < right) ||
            (left > start && start >= stop && stop > right))
        {
          return true;
        }
      }
      /* One rim may be a fitted straight segment. A strict half-space for
       * the other rim leaves only its tip on that segment. Require a unique
       * point there, within one representable step of the shared endpoint. */
      const auto endpoint_only = [&](const Curve &straight,
                                     const std::array<Vec3, 2> &line,
                                     const std::array<Vec3, 2> &other) {
        if (!straight.spline) {
          return false;
        }
        for (const int axis : {x, y}) {
          const int along = axis == x ? y : x;
          if (other[0][axis] != line[0][axis] || other[1][axis] == other[0][axis] ||
              (line[0] != other[0] &&
               std::nextafter(line[0][along], other[0][along]) != other[0][along]))
          {
            continue;
          }
          const auto &poles = straight.spline->poles;
          visit(poles.size());
          const bool increasing = poles.front()[along] < poles.back()[along];
          bool ordered = true;
          for (size_t n = 0; n < poles.size(); ++n) {
            if (poles[n][axis] != line[0][axis] ||
                (n && (increasing ? poles[n - 1][along] >= poles[n][along] :
                                  poles[n - 1][along] <= poles[n][along])))
            {
              ordered = false;
              break;
            }
          }
          if (ordered) {
            return true;
          }
        }
        return false;
      };
      return endpoint_only(p, *u, *v) || endpoint_only(q, *v, *u);
    }
  }
  return false;
}

CoplanarBorders discover_coplanar_borders(const Model &source,Id first,Id second,
    const PlanarCutCrossingOptions &policy,size_t max_edges)
{
  if (!first || !second || first == second || !(policy.distance_tolerance > 0) ||
      !std::isfinite(policy.distance_tolerance) || !(policy.angle_tolerance > 0) ||
      !std::isfinite(policy.angle_tolerance) || policy.angle_tolerance >= 1 ||
      !policy.max_pairs || policy.max_pairs > 1000000 || !policy.max_events || policy.max_events > 1000000 ||
      !policy.max_junction_visits || policy.max_junction_visits > 16777216 ||
      !max_edges || max_edges > 131072)
    throw std::runtime_error("Invalid coplanar overlay policy or source identities");
  std::string message;
  if (!validate_source(source,&message)) throw std::runtime_error(message);
  CoplanarBorders result;
  result.ids = {std::min(first,second),std::max(first,second)};
  const auto &ids = result.ids;
  auto &faces = result.faces; auto &planes = result.planes;
  for (size_t i = 0; i < 2; ++i) {
    faces[i] = face(source,ids[i]); planes[i] = faces[i] ? surface(source,faces[i]->surface) : nullptr;
    if (!planes[i] || planes[i]->kind != SurfaceKind::Plane || faces[i]->holes.size() > 4094)
      throw std::runtime_error("Coplanar overlay requires bounded native planar faces");
  }
  auto visit = [&](size_t count = 1) {
    if (count > policy.max_junction_visits - result.junction_visits)
      throw std::runtime_error("Coplanar overlay boundary work exceeded");
    result.junction_visits += count;
  };
  // Original Plane coefficients must agree exactly, even within world tolerance.
  for (Vec3 direction : {planes[1]->u,planes[1]->v}) {
    Curve axis; axis.origin = planes[1]->origin; axis.u = direction;
    for (double t : {0.,1.}) {
      visit(); const auto sign = detail::exact::line_plane_sign(*planes[0],axis,t);
      if (!sign || *sign) throw std::runtime_error("Source faces lack exact coplanarity");
    }
  }
  const IdIndex<Edge> edges(source.edges); const IdIndex<Curve> curves(source.curves);
  const IdIndex<Vertex> vertices(source.vertices);
  auto &owners = result.owners;
  std::array<std::vector<Id>,2> exclusive;
  auto &maps = result.maps;
  auto &world_scale = result.world_scale; auto &uv_scale = result.uv_scale;
  for (size_t i = 0; i < 2; ++i) {
    std::set<Id> local;
    auto collect = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        visit(); if (!local.insert(use.edge).second) throw std::runtime_error("Coplanar border repeats a native edge");
        if (!owners.contains(use.edge) && owners.size() == max_edges)
          throw std::runtime_error("Coplanar input edge limit exceeded");
        owners[use.edge] |= 1u << i;
      }
    };
    collect(faces[i]->outer); for (const auto &hole : faces[i]->holes) collect(hole);
  }
  // Pair discovery uses a small view with ORIGINAL IDs. It validates only the
  // requested geometry instead of rescanning unrelated scene objects per pair.
  IntersectionGraphResult query;
  query.model.next_id = source.next_id;
  std::set<Id> kept_curves,kept_vertices,kept_surfaces;
  std::set<Id> exact_analytic_borders;
  for (const auto &[id,owner] : owners) {
    visit(); const Edge &e = *edges.at(id); const Curve &c = *curves.at(e.curve);
    if (c.kind == CurveKind::Line || c.kind == CurveKind::Conic) {
      const Curve first_axis{0, CurveKind::Line, c.origin, c.u};
      const Curve second_axis{0, CurveKind::Line, c.origin, c.v};
      visit(c.kind == CurveKind::Conic ? 3 : 2);
      if (detail::exact::line_plane_sign(*planes[0], first_axis, 0) == 0 &&
          detail::exact::line_plane_sign(*planes[0], first_axis, 1) == 0 &&
          (c.kind == CurveKind::Line ||
           detail::exact::line_plane_sign(*planes[0], second_axis, 1) == 0))
      {
        exact_analytic_borders.insert(id);
      }
    }
    for (size_t i = 0; i < 2; ++i) {
      if (c.spline) {
        visit(c.spline->knots.size() + c.spline->poles.size());
      }
      visit(); const auto uv = planar_parameter_curve(c,e,*planes[i],policy.distance_tolerance,&message);
      if (!uv) throw std::runtime_error("Coplanar border projection: "+message);
      maps[id][i] = std::make_shared<const Curve>(*uv);
    }
    for (double t : {e.start,e.end}) {
      const auto p = evaluate(*maps.at(id)[0],t);
      uv_scale = std::max({uv_scale,std::abs(p.x),std::abs(p.y)});
      world_scale = std::max(world_scale,length(evaluate(c,t)));
    }
    query.model.edges.push_back(e);
    if (kept_curves.insert(c.id).second) query.model.curves.push_back(c);
    for (Id v : e.vertices) if (kept_vertices.insert(v).second) query.model.vertices.push_back(*vertices.at(v));
    if (owner == 1 || owner == 2) exclusive[owner == 1 ? 0 : 1].push_back(id);
  }
  for (size_t i = 0; i < 2; ++i) {
    if (kept_surfaces.insert(planes[i]->id).second) query.model.surfaces.push_back(*planes[i]);
    Face f = *faces[i]; f.group = 0; query.model.faces.push_back(std::move(f));
  }
  const double clearance = coplanar_uv_tolerance(result, policy);
  std::map<Id, SurfaceBounds> chart_bounds;
  const auto bounds_for = [&](Id id) -> const SurfaceBounds & {
    if (const auto found = chart_bounds.find(id); found != chart_bounds.end()) {
      return found->second;
    }
    const Edge &edge = *edges.at(id);
    const Curve &map = *maps.at(id)[0];
    if (map.spline) {
      const auto &spline = *map.spline;
      const auto [low, high] = std::minmax(edge.start, edge.end);
      const auto first = std::upper_bound(spline.knots.begin(), spline.knots.end(), low);
      const auto last = std::upper_bound(first, spline.knots.end(), high);
      const size_t order = spline.degree + 1;
      visit((size_t(last - first) + 1) * order * order);
    }
    visit();
    const auto bounds = bound_curve(map, edge.start, edge.end);
    if (!bounds) {
      throw std::runtime_error("Coplanar trim has no bounded chart curve");
    }
    return chart_bounds.emplace(id, *bounds).first->second;
  };
  auto &events = result.events;
  for (Id aid : exclusive[0]) for (Id bid : exclusive[1]) {
    visit(); if (result.compared_pairs == policy.max_pairs) throw std::runtime_error("Coplanar crossing pair limit exceeded");
    ++result.compared_pairs;
    const auto kind = [&](Id edge) { return curves.at(edges.at(edge)->curve)->kind; };
    const auto rounded_rim = [&](Id rim, Id conic) {
      return kind(rim) == CurveKind::Line && kind(conic) == CurveKind::Conic &&
             exact_analytic_borders.contains(conic);
    };
    const Id rim = rounded_rim(aid, bid) ? aid : rounded_rim(bid, aid) ? bid : 0;
    const Id conic = rim == aid ? bid : aid;
    const auto rim_contacts = [&]() {
      const size_t available = policy.max_junction_visits - result.junction_visits;
      size_t work = available;
      auto contacts = detail::saved_planar_rim_conic_contacts(
          source, rim, conic, {policy.distance_tolerance, policy.angle_tolerance}, work);
      result.junction_visits += available - work;
      return contacts;
    };
    if (!exact_analytic_borders.contains(aid) || !exact_analytic_borders.contains(bid)) {
      if (kind(aid) == CurveKind::Line && kind(bid) == CurveKind::Line) {
        const Edge &a = *edges.at(aid), &b = *edges.at(bid);
        visit(4);
        if (projected_line_endpoint(*planes[0], a, *curves.at(a.curve),
                                     b, *curves.at(b.curve), vertices,
                                     policy.distance_tolerance))
        {
          continue;
        }
      }
      if (rim) {
        auto contacts = rim_contacts();
        if (contacts) {
          if (contacts->size() > policy.max_events - events.size()) {
            throw std::runtime_error("Coplanar crossing event limit exceeded");
          }
          for (IntersectionEvent &contact : *contacts) {
            contact.id = Id(events.size() + 1);
            events.push_back(std::move(contact));
          }
          continue;
        }
      }
      const Id spline_edge = kind(aid) == CurveKind::BSpline ? aid : bid;
      const Id conic_edge = spline_edge == aid ? bid : aid;
      if (kind(spline_edge) == CurveKind::BSpline && kind(conic_edge) == CurveKind::Conic &&
          exact_analytic_borders.contains(conic_edge))
      {
        size_t work = policy.max_junction_visits - result.junction_visits;
        const Edge &spline_trim = *edges.at(spline_edge);
        const Edge &conic_trim = *edges.at(conic_edge);
        auto contacts = detail::planar_spline_conic_crossings(
            *curves.at(spline_trim.curve), spline_trim, *curves.at(conic_trim.curve), conic_trim,
            *planes[0], policy.distance_tolerance, work);
        result.junction_visits = policy.max_junction_visits - work;
        if (contacts) {
          if (contacts->size() > policy.max_events - events.size()) {
            throw std::runtime_error("Coplanar crossing event limit exceeded");
          }
          for (auto &contact : *contacts) {
            contact.event.id = events.size() + 1;
            events.push_back(std::move(contact.event));
          }
          continue;
        }
      }
      // Prove the single contact on the original affine carriers. Saved cut
      // vertices can round independently from their degree-one curve poles.
      const auto linear_ends = [&](Id id) -> std::optional<std::array<Vec3, 2>> {
        const Edge &edge = *edges.at(id);
        const Curve &curve = *curves.at(edge.curve);
        std::array<Vec3, 2> ends{vertices.at(edge.vertices[0])->position,
                                 vertices.at(edge.vertices[1])->position};
        if (ends[0] == ends[1]) return {};
        visit();
        if (curve.kind == CurveKind::BSpline && curve.spline && curve.spline->degree == 1 &&
            curve.spline->poles.size() == 2 && curve.spline->weights[0] == curve.spline->weights[1])
        {
          const auto [low, high] = std::minmax(edge.start, edge.end);
          const bool reversed = edge.start > edge.end;
          if (curve.spline->knots != std::vector<double>{low, low, high, high}) {
            return {};
          }
          for (int end = 0; end < 2; ++end) {
            const Vec3 pole = curve.spline->poles[reversed ? 1 - end : end];
            const double roundoff = 64 * std::numeric_limits<double>::epsilon() *
                                    std::max({1., length(pole), length(ends[end])});
            if (length(pole - ends[end]) > std::min(roundoff, policy.distance_tolerance / 16) ||
                detail::exact::line_plane_sign(
                    *planes[0], {0, CurveKind::Line, ends[end]}, 0) != 0)
            {
              return {};
            }
            ends[end] = pole;
          }
          if (ends[0] == ends[1]) {
            return {};
          }
        }
        else if (curve.kind == CurveKind::Line) {
          for (int i = 0; i < 2; ++i) {
            for (int k = 0; k < 3; ++k) {
              visit();
              if (detail::exact::product_sum_sign(
                      {{curve.origin[k]}, {curve.u[k], i ? edge.end : edge.start}, {-ends[i][k]}}) != 0)
              {
                return {};
              }
            }
          }
        }
        else {
          return {};
        }
        for (const Vec3 p : ends) {
          visit();
          if (detail::exact::line_plane_sign(*planes[0], {0, CurveKind::Line, p}, 0) != 0) {
            return {};
          }
        }
        return ends;
      };
      if (separated_clamped_trims(*planes[0], *edges.at(aid), *curves.at(edges.at(aid)->curve),
                                 *edges.at(bid), *curves.at(edges.at(bid)->curve), vertices,
                                 policy.distance_tolerance, visit))
      {
        continue;
      }
      const auto a_ends = linear_ends(aid), b_ends = linear_ends(bid);
      if (a_ends && b_ends) {
        bool resolved = false;
        for (int i = 0; i < 2 && !resolved; ++i) {
          for (int j = 0; j < 2 && !resolved; ++j) {
            const Vec3 point = (*a_ends)[i];
            if (point != (*b_ends)[j]) continue;
            const auto &ea = *edges.at(aid), &eb = *edges.at(bid);
            const Vec3 saved = vertices.at(ea.vertices[i])->position;
            if (saved != vertices.at(eb.vertices[j])->position) {
              continue;
            }
            const Vec3 a = (*a_ends)[1-i], b = (*b_ends)[1-j];
            for (int x = 0; x < 3 && !resolved; ++x) {
              const int y = (x + 1) % 3;
              const auto sign = detail::exact::product_sum_sign(
                    {{point[x], a[y]}, {a[x], b[y]}, {b[x], point[y]},
                     {-point[y], a[x]}, {-a[y], b[x]}, {-b[y], point[x]}});
              resolved = sign && (*sign || (a[x] < point[x] && point[x] < b[x]) ||
                                           (b[x] < point[x] && point[x] < a[x]));
            }
            if (resolved) {
              if (events.size() == policy.max_events) {
                throw std::runtime_error("Coplanar crossing event limit exceeded");
              }
              events.push_back({Id(events.size() + 1), saved,
                                {{aid, i ? ea.end : ea.start}, {bid, j ? eb.end : eb.start}}});
            }
          }
        }
        if (resolved) continue;
      }
      // A projected trim without an exact pair solver can only exclude a
      // crossing. Include both projection errors in the required clearance.
      const auto &a = bounds_for(aid), &b = bounds_for(bid);
      bool separated = false;
      for (int axis = 0; axis < 2; ++axis) {
        const double gap = std::max(a.min[axis], b.min[axis]) - std::min(a.max[axis], b.max[axis]);
        separated |= std::nextafter(gap, -INFINITY) > clearance;
      }
      if (!separated) {
        const std::array pair{edges.at(aid), edges.at(bid)};
        const size_t available = policy.max_junction_visits - result.junction_visits;
        size_t work = available;
        std::optional<IntersectionEvent> contact;
        if (!detail::prove_planar_spline_trim_contact(
                source, *planes[0], pair,
                {curves.at(pair[0]->curve), curves.at(pair[1]->curve)},
                {maps.at(aid)[0].get(), maps.at(bid)[0].get()},
                policy.distance_tolerance, clearance, work, contact))
        {
          throw std::runtime_error("Coplanar boundary incidence or crossing is unresolved");
        }
        result.junction_visits += available - work;
        if (contact) {
          if (events.size() == policy.max_events) {
            throw std::runtime_error("Coplanar crossing event limit exceeded");
          }
          contact->id = Id(events.size() + 1);
          events.push_back(std::move(*contact));
        }
      }
      continue;
    }
    query.cuts.clear();
    for (Id id : {aid,bid}) {
      IntersectionCut cut{Id(query.cuts.size()+1),id,{}};
      for (size_t i = 0; i < 2; ++i) {
        const bool source_boundary = id == (i == 0 ? aid : bid);
        cut.uses.push_back(
            {ids[i], {id, false, maps.at(id)[i], policy.distance_tolerance}, source_boundary});
      }
      query.cuts.push_back(std::move(cut));
    }
    if (result.junction_visits == policy.max_junction_visits) throw std::runtime_error("Coplanar crossing work exhausted");
    auto remaining = policy;
    remaining.max_pairs = 1;
    remaining.max_events = std::max(size_t(1),policy.max_events-events.size());
    remaining.max_junction_visits -= result.junction_visits;
    const bool ac = curves.at(edges.at(aid)->curve)->kind == CurveKind::Conic;
    const bool bc = curves.at(edges.at(bid)->curve)->kind == CurveKind::Conic;
    auto roots = ac && bc ? discover_planar_conic_crossings(query,remaining) :
        ac || bc ? discover_planar_line_conic_crossings(query,remaining) : discover_planar_cut_crossings(query,remaining);
    result.junction_visits += roots.junction_visits;
    if (roots.status != PlanarCutCrossings::Status::Resolved)
      throw std::runtime_error("Coplanar border crossings: "+roots.message);
    if (rim && !roots.events.empty() && std::ranges::all_of(roots.events, [](const auto &event) {
          return !event.vertex && event.attachments.size() == 2;
        }))
    {
      // The straight edge can lie exactly in this plane and still be rounded
      // relative to its other original plane. Prefer the same proved roots
      // used by that neighbor only when both inventories pair one-to-one.
      const auto contacts = rim_contacts();
      if (contacts && contacts->size() == roots.events.size()) {
        std::set<size_t> paired;
        std::vector<IntersectionEvent> canonical;
        for (const auto &event : roots.events) {
          const bool line_first = event.attachments.front().edge == rim;
          const auto &line = event.attachments[line_first ? 0 : 1];
          const auto &oval = event.attachments[line_first ? 1 : 0];
          if (line.edge != rim || oval.edge != conic) break;
          std::optional<size_t> match;
          for (size_t i = 0; i < contacts->size(); ++i) {
            visit();
            const auto &contact = (*contacts)[i];
            const auto &proof = *contact.attachments.front().rounded_line_conic;
            if (oval.parameter < proof.conic_lower || proof.conic_upper < oval.parameter ||
                line.parameter < proof.line_lower || proof.line_upper < line.parameter ||
                length(event.position - contact.position) > policy.distance_tolerance / 16)
            {
              continue;
            }
            if (match) {
              match.reset();
              break;
            }
            match = i;
          }
          if (!match || !paired.insert(*match).second) break;
          canonical.push_back((*contacts)[*match]);
        }
        if (canonical.size() == roots.events.size()) roots.events = std::move(canonical);
      }
    }
    if (roots.events.size() > policy.max_events-events.size()) throw std::runtime_error("Coplanar crossing event limit exceeded");
    for (auto event : roots.events) { event.id = Id(events.size()+1); events.push_back(std::move(event)); }
  }
  return result;
}
}  // namespace

std::optional<CoplanarFaceInterfaces> intersect_coplanar_face_interfaces(
    const Model &source,Id first,Id second,CoplanarInterfaceOptions options,std::string *error) try
{
  if (!options.max_cuts || options.max_cuts > 131072 ||
      !options.max_trim_visits || options.max_trim_visits > 16777216)
    throw std::runtime_error("Invalid coplanar interface output or trim budget");
  const auto &policy = options.crossings;
  auto discovered = discover_coplanar_borders(source,first,second,policy,options.max_edges);
  CoplanarFaceInterfaces result;
  result.events = std::move(discovered.events);
  result.compared_pairs = discovered.compared_pairs; result.junction_visits = discovered.junction_visits;
  auto visit = [&]() {
    if (result.junction_visits == policy.max_junction_visits)
      throw std::runtime_error("Coplanar interface boundary work exceeded");
    ++result.junction_visits;
  };
  const IdIndex<Edge> edges(source.edges); const IdIndex<Curve> curves(source.curves);
  const IdIndex<Surface> surfaces(source.surfaces); const IdIndex<Vertex> vertices(source.vertices);
  const double tolerance = coplanar_uv_tolerance(discovered,policy);
  std::string message;
  std::array<UVTrimClassifier,2> classifiers;
  for (size_t i = 0; i < 2; ++i) {
    std::map<Id,UVVertex> points;
    std::vector<UVArc> arcs; std::vector<std::vector<UVArcUse>> loops;
    auto include = [&](const auto &loop) {
      loops.emplace_back();
      for (const auto &use : loop) {
        visit(); const Edge &e = *edges.at(use.edge);
        const Curve &uv = *discovered.maps.at(e.id)[0];
        const Id id = Id(arcs.size()+1);
        arcs.push_back({id,uv,e.start,e.end,e.vertices[0],e.vertices[1]});
        loops.back().push_back({id,use.reversed});
        for (int end = 0; end < 2; ++end) {
          const auto p = evaluate(uv,end ? e.end : e.start);
          points.emplace(e.vertices[end],UVVertex{e.vertices[end],{p.x,p.y}});
        }
      }
    };
    include(discovered.faces[i]->outer); for (const auto &hole : discovered.faces[i]->holes) include(hole);
    std::vector<UVVertex> uv_vertices; for (const auto &[id,p] : points) uv_vertices.push_back(p);
    const auto prepared = prepare_uv_trim_classifier(uv_vertices,arcs,loops,tolerance,&message);
    if (!prepared) throw std::runtime_error("Coplanar interface source trim: "+message);
    classifiers[i] = *prepared;
  }
  struct OriginalUse { const Face *face; const Coedge *use; };
  std::map<Id,std::vector<OriginalUse>> adjacent;
  // Scan original topology once: source neighbors belong in the same interface,
  // rather than being rediscovered as overlapping duplicate cuts later.
  for (const Face &f : source.faces) {
    auto include = [&](const auto &loop) {
      for (const auto &use : loop) {
        visit(); if (discovered.owners.contains(use.edge)) adjacent[use.edge].push_back({&f,&use});
      }
    };
    include(f.outer); for (const auto &hole : f.holes) include(hole);
  }
  std::map<Id,std::map<double,Id>> parameters;
  for (const auto &event : result.events) for (const auto &a : event.attachments) {
    visit(); parameters[a.edge].emplace(a.parameter,event.id);
  }
  for (const auto &[id,owner] : discovered.owners) {
    visit(); const Edge &e = *edges.at(id); const Curve &c = *curves.at(e.curve);
    std::vector<double> breaks{e.start,e.end};
    for (const auto &[t,event] : parameters[id]) { visit(); breaks.push_back(t); }
    std::sort(breaks.begin(),breaks.end()); breaks.erase(std::unique(breaks.begin(),breaks.end()),breaks.end());
    if (e.start > e.end) std::reverse(breaks.begin(),breaks.end());
    auto endpoint = [&](double t) {
      if (parameters[id].contains(t)) return parameters[id].at(t);
      if (t != e.start && t != e.end) throw std::runtime_error("Interface endpoint lacks an original border event");
      if (result.events.size() == policy.max_events) throw std::runtime_error("Coplanar interface event limit exceeded");
      const Id vertex = e.vertices[t == e.start ? 0 : 1],event = Id(result.events.size()+1);
      result.events.push_back({event,vertices.at(vertex)->position,{{id,t}},vertex});
      parameters[id].emplace(t,event); return event;
    };
    for (size_t j = 1; j < breaks.size(); ++j) {
      visit(); const double a = breaks[j-1],b = breaks[j],middle = a/2+b/2;
      if (!(middle > std::min(a,b) && middle < std::max(a,b)))
        throw std::runtime_error("Coplanar interface has unresolved parameter ordering");
      const size_t opposing = owner == 1 ? 1 : 0;
      if (owner != 3) {
        if (result.trim_visits == options.max_trim_visits) throw std::runtime_error("Coplanar interface trim work exceeded");
        const auto p = evaluate(*discovered.maps.at(id)[0],middle);
        const auto state = classifiers[opposing].classify({p.x,p.y},tolerance,options.max_trim_visits-result.trim_visits);
        result.trim_visits += state.visited;
        if (state.status != UVArrangementStatus::Success)
          throw std::runtime_error("Coplanar interface interval membership is unresolved: "+state.message);
        if (!state.inside) continue;
      }
      if (result.cuts.size() == options.max_cuts) throw std::runtime_error("Coplanar interface cut limit exceeded");
      IntersectionCurve cut{Id(result.cuts.size()+1),c,a,b,endpoint(a),endpoint(b),{},id};
      std::set<Id> incident;
      for (const auto &original : adjacent.at(id)) {
        visit(); const Face &f = *original.face; const Coedge &use = *original.use;
        if (!incident.insert(f.id).second) throw std::runtime_error("Reused interface needs resolved source seam occurrences");
        auto map = use.parameter_curve;
        if (!map) {
          const Surface &s = *surfaces.at(f.surface);
          if (s.kind != SurfaceKind::Plane) throw std::runtime_error("Reused curved boundary requires its original parameter chart");
          const auto uv = planar_parameter_curve(c,e,s,policy.distance_tolerance,&message);
          if (!uv) throw std::runtime_error("Reused adjacent Plane map: "+message);
          map = std::make_shared<const Curve>(*uv);
        }
        const Surface &s = *surfaces.at(f.surface);
        const Curve *profile = s.curve ? curves.at(s.curve) : nullptr;
        const Curve *other = s.other_curve ? curves.at(s.other_curve) : nullptr;
        if (check_parameter_curve(c,*map,s,Edge{0,e.curve,{},a,b},policy.distance_tolerance,profile,other).status !=
            ParameterCurveStatus::Verified)
          throw std::runtime_error("Reused adjacent boundary has an invalid original map");
        cut.uses.push_back({f.id,use.reversed,map,policy.distance_tolerance,true});
      }
      if (owner != 3) {
        if (!incident.insert(discovered.ids[opposing]).second)
          throw std::runtime_error("Opposing interior already owns the reused border");
        cut.uses.push_back({discovered.ids[opposing],false,discovered.maps.at(id)[opposing],policy.distance_tolerance});
      }
      if (incident.size() < 2) throw std::runtime_error("Coplanar interface lost its paired source faces");
      std::sort(cut.uses.begin(),cut.uses.end(),[](const auto &a,const auto &b) { return a.face < b.face; });
      result.cuts.push_back(std::move(cut));
    }
  }
  return result;
}
catch (const std::exception &failure) { if (error) *error = failure.what(); return {}; }

std::optional<CoplanarFaceOverlay> overlay_coplanar_faces(
    const Model &source,Id first,Id second,CoplanarOverlayOptions options,std::string *error) try
{
  if (!options.max_cells || options.max_cells > 4096 ||
      !options.max_region_visits || options.max_region_visits > 16777216 ||
      !options.max_trim_visits || options.max_trim_visits > 16777216)
    throw std::runtime_error("Invalid coplanar overlay region policy");
  const auto &policy = options.crossings;
  const auto discovered = discover_coplanar_borders(source,first,second,policy,options.max_edges);
  const auto &ids = discovered.ids; const auto &faces = discovered.faces; const auto &planes = discovered.planes;
  const auto &events = discovered.events;
  CoplanarFaceOverlay result; result.source_faces = {first,second};
  result.compared_pairs = discovered.compared_pairs; result.junction_visits = discovered.junction_visits;
  auto visit = [&]() {
    if (result.junction_visits == policy.max_junction_visits)
      throw std::runtime_error("Coplanar overlay boundary work exceeded");
    ++result.junction_visits;
  };
  std::string message;
  auto boundary = reconcile_intersection_events(source,events,policy.distance_tolerance,&message,policy.max_events);
  if (!boundary) throw std::runtime_error("Coplanar shared boundary partition: "+message);
  const IdIndex<Face> remapped_faces(boundary->model.faces);
  const IdIndex<Edge> remapped_edges(boundary->model.edges);
  const IdIndex<Curve> remapped_curves(boundary->model.curves);
  std::set<Id> graph_edges;
  for (Id id : ids) {
    const Face &f = *remapped_faces.at(id);
    auto include = [&](const auto &loop) { for (const Coedge &use : loop) graph_edges.insert(use.edge); };
    include(f.outer); for (const auto &hole : f.holes) include(hole);
  }
  if (graph_edges.size() > options.max_edges) throw std::runtime_error("Coplanar partitioned edge limit exceeded");
  std::vector<Coedge> graph;
  for (Id id : graph_edges) graph.push_back({id});
  FaceRegionOptions construction; construction.tolerance = policy.distance_tolerance;
  construction.max_visits = options.max_region_visits; construction.generate_witnesses = true;
  auto cells = build_face_partition(boundary->model,planes[0]->id,graph,std::nullopt,construction,&message);
  if (!cells || cells->faces.size() > options.max_cells || cells->witnesses.size() != cells->faces.size())
    throw std::runtime_error("Coplanar cell construction or cell limit: "+message);
  const IdIndex<Face> cell_faces(cells->model.faces);
  const double uv_tolerance = coplanar_uv_tolerance(discovered,policy);
  std::array<UVTrimClassifier,2> classifiers;
  std::array<std::map<Id,bool>,2> senses;
  for (size_t i = 0; i < 2; ++i) {
    const Face &f = *remapped_faces.at(ids[i]);
    std::map<Id,UVVertex> points;
    std::vector<UVArc> arcs; std::vector<std::vector<UVArcUse>> loops;
    auto add = [&](const auto &loop) {
      loops.emplace_back();
      for (const Coedge &use : loop) {
        visit(); const Edge &e = *remapped_edges.at(use.edge);
        const Curve &c = *remapped_curves.at(e.curve);
        const auto uv = planar_parameter_curve(c,e,*planes[0],policy.distance_tolerance,&message);
        if (!uv) throw std::runtime_error("Coplanar source trim projection: "+message);
        const Id arc = Id(arcs.size()+1);
        arcs.push_back({arc,*uv,e.start,e.end,e.vertices[0],e.vertices[1]}); loops.back().push_back({arc,use.reversed});
        senses[i].emplace(e.id,use.reversed);
        for (int end = 0; end < 2; ++end) {
          const auto p = evaluate(*uv,end ? e.end : e.start);
          points.emplace(e.vertices[end],UVVertex{e.vertices[end],{p.x,p.y}});
        }
      }
    };
    add(f.outer); for (const auto &hole : f.holes) add(hole);
    std::vector<UVVertex> vertices; for (const auto &[id,p] : points) vertices.push_back(p);
    const auto prepared = prepare_uv_trim_classifier(vertices,arcs,loops,uv_tolerance,&message);
    if (!prepared) throw std::runtime_error("Coplanar source trim preparation: "+message);
    classifiers[i] = *prepared;
  }
  std::array<std::optional<int>,2> normal_senses;
  std::array<std::set<Id>,2> covered;
  std::set<Id> discarded;
  for (const auto &witness : cells->witnesses) {
    unsigned membership = 0;
    for (size_t i = 0; i < 2; ++i) {
      if (result.trim_visits == options.max_trim_visits) throw std::runtime_error("Coplanar trim query work exceeded");
      const auto state = classifiers[i].classify(witness.uv,uv_tolerance,options.max_trim_visits-result.trim_visits);
      result.trim_visits += state.visited;
      if (state.status != UVArrangementStatus::Success) throw std::runtime_error("Coplanar cell membership is unresolved: "+state.message);
      if (state.inside) membership |= 1u << i;
    }
    if (!membership) { discarded.insert(witness.face); continue; }
    const Face &cell = *cell_faces.at(witness.face);
    for (size_t i = 0; i < 2; ++i) if (membership & (1u << i)) {
      auto check = [&](const auto &loop) {
        for (const Coedge &use : loop) {
          visit(); const auto found = senses[i].find(use.edge);
          if (found == senses[i].end()) continue;
          const int sense = faces[i]->orientation*(use.reversed == found->second ? 1 : -1);
          if (!covered[i].insert(use.edge).second || (normal_senses[i] && *normal_senses[i] != sense))
            throw std::runtime_error("Coplanar source border has inconsistent ownership orientation");
          normal_senses[i] = sense;
        }
      };
      check(cell.outer); for (const auto &hole : cell.holes) check(hole);
    }
    if (first > second) membership = ((membership & 1) << 1) | ((membership & 2) >> 1);
    result.cells.push_back({witness.face,membership,witness.uv,witness.position});
  }
  for (size_t i = 0; i < 2; ++i) {
    if (!normal_senses[i] || covered[i].size() != senses[i].size())
      throw std::runtime_error("Coplanar overlay lost source border coverage");
    result.normal_sense[first < second ? i : 1-i] = *normal_senses[i];
  }
  std::erase_if(cells->model.faces,[&](const Face &f) { return discarded.contains(f.id); });
  result.model = std::move(cells->model); result.vertices = std::move(boundary->vertices);
  result.aliases = std::move(boundary->aliases); result.partitions = std::move(boundary->partitions);
  return result;
}
catch (const std::exception &failure) { if (error) *error = failure.what(); return {}; }

std::optional<std::vector<CoplanarSharedOwnership>> resolve_coplanar_shared_ownership(
    const CoplanarFaceOverlay &overlay,BooleanOperation operation,std::string *error) try
{
  if ((operation != BooleanOperation::Union && operation != BooleanOperation::Intersect && operation != BooleanOperation::Subtract) ||
      !overlay.source_faces[0] || !overlay.source_faces[1] || overlay.source_faces[0] == overlay.source_faces[1] ||
      (overlay.normal_sense[0] != 1 && overlay.normal_sense[0] != -1) ||
      (overlay.normal_sense[1] != 1 && overlay.normal_sense[1] != -1) || overlay.cells.size() > 4096)
    throw std::runtime_error("Invalid coplanar shared-boundary ownership policy");
  const IdIndex<Face> faces(overlay.model.faces);
  if (!faces.contains(overlay.source_faces[0]) || !faces.contains(overlay.source_faces[1]))
    throw std::runtime_error("Coplanar ownership lost its original source faces");
  const bool same = overlay.normal_sense[0] == overlay.normal_sense[1];
  Id owner = 0;
  if (operation == BooleanOperation::Subtract) { if (!same) owner = overlay.source_faces[0]; }
  else if (same) owner = std::min(overlay.source_faces[0],overlay.source_faces[1]);
  std::vector<CoplanarSharedOwnership> result;
  std::set<Id> unique;
  for (const auto &cell : overlay.cells) {
    if (!cell.face || !faces.contains(cell.face) || !unique.insert(cell.face).second ||
        cell.membership < 1 || cell.membership > 3)
      throw std::runtime_error("Invalid coplanar cell ownership record");
    if (cell.membership == 3) result.push_back({cell.face,owner});
  }
  return result;
}
catch (const std::exception &failure) { if (error) *error = failure.what(); return {}; }

std::optional<NativeFaceAssembly> boolean_coplanar_faces(const Model &source,Id first,Id second,
    BooleanOperation operation,CoplanarOverlayOptions options,std::string *error) try
{
  if (operation != BooleanOperation::Union && operation != BooleanOperation::Intersect && operation != BooleanOperation::Subtract)
    throw std::runtime_error("Invalid coplanar face Boolean operation");
  std::string message;
  auto overlay = overlay_coplanar_faces(source,first,second,options,&message);
  if (!overlay) throw std::runtime_error(message);
  const int orientation = face(source,first)->orientation;
  const bool reverse = orientation != overlay->normal_sense[0];
  std::map<Id,Face *> faces;
  for (Face &f : overlay->model.faces) faces.emplace(f.id,&f);
  std::vector<Id> kept;
  for (const auto &cell : overlay->cells) {
    const bool keep = operation == BooleanOperation::Union ||
        (operation == BooleanOperation::Intersect ? cell.membership == 3 : cell.membership == 1);
    if (!keep) continue;
    kept.push_back(cell.face);
    Face &f = *faces.at(cell.face);
    f.orientation = orientation;
    if (reverse) {
      auto flip = [](auto &loop) { std::reverse(loop.begin(),loop.end()); for (auto &use : loop) use.reversed = !use.reversed; };
      flip(f.outer); for (auto &hole : f.holes) flip(hole);
    }
  }
  const auto result = assemble_native_faces(overlay->model,kept,false,&message);
  if (!result) throw std::runtime_error("Coplanar patch assembly: "+message);
  return result;
}
catch (const std::exception &failure) { if (error) *error = failure.what(); return {}; }
}  // namespace blender::solid
