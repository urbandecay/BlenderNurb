/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_classify.hh"
#include "SOL_quadric.hh"
#include "SOL_face_regions.hh"
#include "SOL_parametric.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_surface_search.hh"
#include "cone_chart.hh"
#include "boundary_interface.hh"
#include "exact_predicates.hh"
#include "spline_identity.hh"
#include "generator_identity.hh"
#include "id_index.hh"
#include "line_plane_root.hh"
#include "native_endpoint_jet.hh"
#include "planar_projection.hh"
#include "regular_surface_cuts.hh"
#include "spline_plane_face.hh"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <stdexcept>

namespace blender::solid {
namespace {
struct Failure { BoundaryPlaneStatus status; std::string message; };
bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }

std::optional<SurfaceBounds> section_edge_bounds(const Curve &curve,
                                                 const Edge &edge,
                                                 const auto &visit)
{
  visit();
  if (curve.spline) {
    if (curve.spline->degree > 32) {
      return {};
    }
    const auto [low, high] = std::minmax(edge.start, edge.end);
    const auto &knots = curve.spline->knots;
    const auto first = std::upper_bound(knots.begin(), knots.end(), low);
    const auto last = std::upper_bound(first, knots.end(), high);
    const size_t order = curve.spline->degree + 1;
    visit((size_t(last - first) + 1) * order * order);
  }
  return bound_curve(curve, edge.start, edge.end);
}

std::optional<SurfaceBounds> section_planar_outline_bounds(const Model &source,
                                                           const Face &face,
                                                           double padding,
                                                           const auto &visit)
{
  if (face.outer.empty()) {
    return {};
  }
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  SurfaceBounds extent{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};
  // Each Cartesian extremum of a bounded planar region occurs on its outer loop.
  for (const Coedge &border : face.outer) {
    const Edge &edge = *edges.at(border.edge);
    const auto bounds = section_edge_bounds(*curves.at(edge.curve), edge, visit);
    if (!bounds) {
      return {};
    }
    if (border.parameter_curve) {
      padding = std::max(padding, border.parameter_tolerance);
    }
    for (int axis = 0; axis < 3; ++axis) {
      extent.min[axis] = std::min(extent.min[axis], bounds->min[axis]);
      extent.max[axis] = std::max(extent.max[axis], bounds->max[axis]);
    }
  }
  for (int axis = 0; axis < 3; ++axis) {
    extent.min[axis] = std::nextafter(extent.min[axis] - padding, -INFINITY);
    extent.max[axis] = std::nextafter(extent.max[axis] + padding, INFINITY);
  }
  return finite(extent.min) && finite(extent.max) ? std::optional(extent) : std::nullopt;
}

bool section_bounds_disjoint(const SurfaceBounds &outline, const SurfaceBounds &section, double padding)
{
  for (int axis = 0; axis < 3; ++axis) {
    if (outline.max[axis] < std::nextafter(section.min[axis] - padding, -INFINITY) ||
        std::nextafter(section.max[axis] + padding, INFINITY) < outline.min[axis])
    {
      return true;
    }
  }
  return false;
}

bool section_line_misses_face(const Model &source,
                              const Surface &support,
                              const Surface &plane,
                              const Curve &line,
                              Id opposite,
                              BoundaryPlaneOptions options,
                              size_t &visits)
{
  const Face *opposing = face(source, opposite);
  if (!opposing || surface(source, opposing->surface) != &plane || opposing->outer.empty()) {
    return false;
  }
  Curve direction;
  direction.origin = plane.origin;
  bool transverse = false;
  for (Vec3 tangent : {support.u, support.v}) {
    direction.u = tangent;
    const auto sign = detail::exact::line_plane_sign(plane, direction, 1);
    if (!sign) return false;
    transverse |= *sign != 0;
  }
  if (!transverse) return false;
  // A rounded section line cannot exclude the exact intersection of the planes.
  for (const Surface *original : {&support, &plane}) {
    for (double t : {0., 1.}) {
      if (detail::exact::line_plane_sign(*original, line, t) != 0) return false;
    }
  }
  const auto visit = [&](size_t count = 1) {
    if (count > options.max_junction_visits - visits)
      throw Failure{BoundaryPlaneStatus::Limit, "Planar section clearance exceeded its bounds budget"};
    visits += count;
  };
  const auto extent = section_planar_outline_bounds(source, *opposing, options.tolerance.distance, visit);
  if (!extent) return false;
  for (int i = 0; i < 3; ++i) {
    for (int j = i + 1; j < 3; ++j) {
      int positive = 0, negative = 0;
      for (double x : {extent->min[i], extent->max[i]}) {
        for (double y : {extent->min[j], extent->max[j]}) {
          visit();
          const auto side = detail::exact::product_sum_sign({
              {line.u[i], y}, {-line.u[i], line.origin[j]},
              {-line.u[j], x}, {line.u[j], line.origin[i]}});
          positive += side && *side > 0;
          negative += side && *side < 0;
        }
      }
      if (positive == 4 || negative == 4) return true;
    }
  }
  return false;
}

bool section_misses_opposing_outline(const Model &source,
                                     const Face &flat,
                                     const Surface &plane,
                                     const Curve &line,
                                     const Face &opposite,
                                     const BoundaryPlaneIntersections &border,
                                     const BoundaryPlaneOptions &options,
                                     size_t &visits)
{
  const Surface &support = *surface(source, flat.surface);
  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(line.u[i]) > std::abs(line.u[axis])) {
      axis = i;
    }
  }
  if (line.u[axis] == 0 || border.events.empty()) {
    return false;
  }
  for (const Surface *original : {&support, &plane}) {
    Surface directions = *original;
    directions.origin = {};
    if (detail::exact::line_plane_sign(directions, {0, CurveKind::Line, line.u}, 0) != 0) {
      return false;
    }
  }
  const auto visit = [&](size_t count = 1) {
    if (count > options.max_junction_visits - visits) {
      throw Failure{BoundaryPlaneStatus::Limit, "Planar section clearance exceeded its bounds budget"};
    }
    visits += count;
  };
  const auto extent = section_planar_outline_bounds(
      source, opposite, options.tolerance.distance, visit);
  if (!extent) {
    return false;
  }
  const bool high = border.events.front().position[axis] > extent->max[axis];
  const double limit = high ? extent->max[axis] : extent->min[axis];
  const auto outside = [&](double value) { return high ? value > limit : value < limit; };
  if (!std::all_of(border.events.begin(), border.events.end(), [&](const auto &event) {
        return outside(event.position[axis]);
      }))
  {
    return false;
  }
  Surface directions = plane;
  directions.origin = {};
  std::array<int, 3> normal;
  for (int i = 0; i < 3; ++i) {
    Vec3 unit;
    unit[i] = 1;
    const auto sign = detail::exact::line_plane_sign(directions, {0, CurveKind::Line, unit}, 0);
    if (!sign) {
      return false;
    }
    normal[i] = *sign;
  }
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  for (const Coedge &use : flat.outer) {
    const Edge &edge = *edges.at(use.edge);
    const Curve &curve = *curves.at(edge.curve);
    const double padding = use.parameter_curve ?
                               std::max(options.tolerance.distance, use.parameter_tolerance) :
                               options.tolerance.distance;
    std::vector<Edge> pending{edge};
    while (!pending.empty()) {
      const Edge span = pending.back();
      pending.pop_back();
      const auto bounds = section_edge_bounds(curve, span, visit);
      if (!bounds) {
        return false;
      }
      const double extreme = high ? std::nextafter(bounds->min[axis] - padding, -INFINITY) :
                                    std::nextafter(bounds->max[axis] + padding, INFINITY);
      if (outside(extreme)) {
        continue;
      }
      Vec3 low, upper;
      for (int i = 0; i < 3; ++i) {
        const double a = std::nextafter(bounds->min[i] - padding, -INFINITY);
        const double b = std::nextafter(bounds->max[i] + padding, INFINITY);
        low[i] = normal[i] < 0 ? b : a;
        upper[i] = normal[i] < 0 ? a : b;
      }
      const auto first = detail::exact::line_plane_sign(plane, {0, CurveKind::Line, low}, 0);
      const auto last = detail::exact::line_plane_sign(plane, {0, CurveKind::Line, upper}, 0);
      if ((first == 1 && last == 1) || (first == -1 && last == -1)) {
        continue;
      }
      const double mid = std::midpoint(span.start, span.end);
      if (mid == span.start || mid == span.end ||
          length(bounds->max - bounds->min) <= 2 * padding)
      {
        return false;
      }
      Edge left = span, right = span;
      left.end = right.start = mid;
      pending.push_back(right);
      pending.push_back(left);
    }
  }
  // The exact section direction has a nonzero coordinate on this axis.
  // With no outer-border crossings before the opposing face, that whole
  // portion of the section is connected to the unbounded exterior.
  return true;
}

/** Retry an ambiguous section witness in an exact Cartesian projection.
 * The line must lie on both original planes. The projected trim curves
 * retain their original coefficients and parameter intervals. */
void classify_exact_section_points(const Model &source,
                                   const Face &face,
                                   const Surface &support,
                                   const Surface &opposite,
                                   const Curve &line,
                                   std::span<const double> parameters,
                                   std::span<PointClassification> states,
                                   const BoundaryPlaneOptions &options,
                                   size_t &visits)
{
  const auto projection = detail::planar_projection(support);
  if (!projection) return;
  for (const Surface *plane : {&support, &opposite}) {
    if (detail::exact::line_plane_sign(*plane, line, 0) != 0 ||
        detail::exact::line_plane_sign(*plane, line, 1) != 0)
    {
      return;
    }
  }
  const size_t limit = options.max_junction_visits;
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Vertex> points(source.vertices);
  std::set<Id> seen;
  std::vector<UVVertex> vertices;
  std::vector<UVArc> arcs;
  std::vector<std::vector<UVArcUse>> loops;
  const auto append_loop = [&](const std::vector<Coedge> &boundary) {
    auto &loop = loops.emplace_back();
    for (const Coedge &use : boundary) {
      const Edge &edge = *edges.at(use.edge);
      Curve map;
      if (!detail::project_planar_arc(*curves.at(edge.curve), support, *projection,
                                      map, visits, limit))
      {
        return false;
      }
      for (Id id : edge.vertices) {
        if (seen.insert(id).second) {
          const Vec3 point = projection->project(points.at(id)->position);
          vertices.push_back({id, {point.x, point.y}});
        }
      }
      const Id id = arcs.size() + 1;
      arcs.push_back({id, std::move(map), edge.start, edge.end, edge.vertices[0], edge.vertices[1]});
      loop.push_back({id, use.reversed});
    }
    return true;
  };
  if (!append_loop(face.outer) || !std::all_of(face.holes.begin(), face.holes.end(), append_loop)) {
    return;
  }
  size_t remaining = limit - visits;
  const auto trim = prepare_uv_trim_classifier(
      vertices, arcs, loops, options.tolerance.distance, nullptr, &remaining);
  visits = limit - remaining;
  if (!trim) return;
  for (size_t i = 0; i < states.size() && visits < limit; ++i) {
    if (states[i] == PointClassification::Inside || states[i] == PointClassification::Outside) {
      continue;
    }
    ++visits;
    const double t = parameters[i];
    const auto bounds = bound_curve(line, t, t);
    if (!bounds || visits == limit) break;
    const Vec3 low = projection->project(bounds->min), high = projection->project(bounds->max);
    const auto located = trim->classify_enclosure({low.x, low.y}, {high.x, high.y}, limit - visits);
    visits += located.visited;
    if (located.status == UVArrangementStatus::Success) {
      states[i] = located.inside ? PointClassification::Inside : PointClassification::Outside;
    }
  }
}

using SectionEndpoints = std::map<Id,std::vector<EdgeIntersectionParameter>>;

std::optional<int> point_section_support_sign(const Model &source,
                                               Vec3 point,
                                               const Surface &support)
{
  if (support.kind == SurfaceKind::Cone) {
    const Curve *profile = curve(source, support.curve);
    return profile ? point_cone_support_sign(*profile, support.origin, point) : std::nullopt;
  }
  return point_quadric_sign(point, support);
}

void join_section_vertices(const Model &source,const Surface &plane,const Surface &quadric,
    IntersectionEvent &first,const IntersectionEvent &second,std::span<const BoundaryPlaneEdge> borders,
    std::optional<SectionEndpoints> &endpoints,size_t max_visits,size_t &visits)
{
  auto visit = [&]() {
    if (visits == max_visits)
      throw Failure{BoundaryPlaneStatus::Limit,"Section vertex identity work exceeded"};
    ++visits;
  };
  auto fail = [] { throw Failure{BoundaryPlaneStatus::Unresolved,"Section vertices lack an exact common intersection"}; };
  if (!max_visits) throw Failure{BoundaryPlaneStatus::Unresolved,"Section vertex identity proof is disabled"};
  const Vec3 point = first.position;
  if (!first.vertex || !second.vertex || point != second.position) fail();
  for (Id id : {first.vertex,second.vertex}) {
    visit(); const Vertex *v = vertex(source,id); if (!v || v->position != point) fail();
  }
  Curve constant; constant.origin = point;
  const auto on_plane = detail::exact::line_plane_sign(plane,constant,0);
  for (int work = 0; work < 32; ++work) visit();
  const auto on_quadric = point_section_support_sign(source, point, quadric);
  if (!on_plane || *on_plane || !on_quadric || *on_quadric) fail();
  std::map<Id,double> parameters;
  for (const auto *event : std::array<const IntersectionEvent *,2>{&first,&second})
    for (const auto &a : event->attachments) {
      visit(); const Edge *e = edge(source,a.edge); const Curve *c = e ? curve(source,e->curve) : nullptr;
      if (!c || (c->kind != CurveKind::Line && !(c->kind == CurveKind::Conic && a.parameter == 0) &&
          c->kind != CurveKind::RationalQuadratic && c->kind != CurveKind::BSpline) ||
          (a.parameter != e->start && a.parameter != e->end)) fail();
      const Id native = e->vertices[a.parameter == e->start ? 0 : 1];
      const Vertex *v = vertex(source,native); if (!v || v->position != point) fail();
      const auto [it,fresh] = parameters.emplace(a.edge,a.parameter);
      if (!fresh && it->second != a.parameter) fail();
      if (c->kind == CurveKind::RationalQuadratic || c->kind == CurveKind::BSpline) {
        if (!detail::exact_rational_point(*c,a.parameter,point,visit)) fail();
        continue;
      }
      for (int axis = 0; axis < 3; ++axis) {
        visit(); const auto exact = c->kind == CurveKind::Line ?
            detail::exact::product_sum_sign({{c->origin[axis]},{c->u[axis],a.parameter},{-point[axis]}}) :
            detail::exact::product_sum_sign({{c->origin[axis]},{c->u[axis]},{-point[axis]}});
        if (!exact || *exact) fail();
      }
    }
  // A rounded native vertex can also belong to a border whose true endpoint
  // misses this support. Do not let another incident border's event hide that
  // gap. Index the complete queried boundary once, and require all occurrences
  // at both aliased vertices to have independently retained these parameters.
  if (!endpoints) {
    SectionEndpoints index;
    for (const auto &border : borders) {
      visit(); const Edge *e = edge(source,border.edge); if (!e) fail();
      for (int end = 0; end < 2; ++end) {
        visit(); index[e->vertices[end]].push_back({e->id,end ? e->end : e->start});
      }
    }
    endpoints = std::move(index);
  }
  for (Id id : {first.vertex,second.vertex}) {
    visit(); const auto found = endpoints->find(id); if (found == endpoints->end()) fail();
    for (const auto &a : found->second) {
      visit(); const auto p = parameters.find(a.edge);
      if (p == parameters.end() || p->second != a.parameter) fail();
    }
  }
  first.attachments.clear();
  for (const auto &[id,t] : parameters) first.attachments.push_back({id,t});
}

void recover_saved_conic_rim_corners(const Model &source,
                                    const Face &flat,
                                    const Surface &plane,
                                    const std::set<Id> &mapped_rims,
                                    const BoundaryPlaneOptions &options,
                                    BoundaryPlaneIntersections &boundary,
                                    size_t &visits)
{
  if (mapped_rims.empty()) return;
  const auto visit = [&]() {
    if (visits == options.max_junction_visits) {
      throw Failure{BoundaryPlaneStatus::Limit, "Saved conic corner proof exceeded its budget"};
    }
    ++visits;
  };
  const Surface &support = *surface(source, flat.surface);
  const auto adjacent_cut = [&](const Edge &arc, const Curve &stored) {
    for (const Face &candidate : source.faces) {
      visit();
      const Surface &cylinder = *surface(source, candidate.surface);
      if (cylinder.kind != SurfaceKind::Cylinder) continue;
      const auto owns = [&](const auto &loop) {
        return std::any_of(loop.begin(), loop.end(), [&](const Coedge &use) {
          visit();
          return use.edge == arc.id;
        });
      };
      if (!owns(candidate.outer) && !std::any_of(candidate.holes.begin(), candidate.holes.end(), owns)) {
        continue;
      }
      const auto section = intersect_surfaces(source, support, cylinder, options.tolerance);
      if (section && section->state == SurfaceIntersectionState::Curves && section->curves.size() == 1) {
        const auto &original = section->curves.front();
        return original.kind == CurveKind::Conic && original.origin == stored.origin &&
               original.u == stored.u && original.v == stored.v;
      }
      return false;
    }
    return false;
  };
  const auto recover = [&](const auto &loop) {
    for (const Coedge &use : loop) {
      visit();
      const Edge &arc = *edge(source, use.edge);
      const Curve &stored = *curve(source, arc.curve);
      if (stored.kind != CurveKind::Conic || arc.vertices[0] == arc.vertices[1]) continue;
      const auto chord = std::find_if(mapped_rims.begin(), mapped_rims.end(), [&](Id id) {
        visit();
        const Edge &rim = *edge(source, id);
        return std::minmax(rim.vertices[0], rim.vertices[1]) ==
               std::minmax(arc.vertices[0], arc.vertices[1]);
      });
      if (chord == mapped_rims.end()) continue;
      std::vector<IntersectionEvent *> contacts;
      for (IntersectionEvent &event : boundary.events) {
        visit();
        if (!event.vertex && event.attachments.size() == 1 && event.attachments[0].edge == arc.id) {
          contacts.push_back(&event);
        }
      }
      if (contacts.size() != 2 || !adjacent_cut(arc, stored)) continue;
      const double roundoff = std::min(options.tolerance.distance / 16,
          128 * std::numeric_limits<double>::epsilon() *
              std::max({1., length(stored.origin), length(stored.u), length(stored.v)}));
      const double band = roundoff / (length(stored.u) + length(stored.v));
      if (!(band > 0 && 2 * band < std::abs(arc.end - arc.start))) continue;
      Edge extended = arc;
      const double sense = arc.end > arc.start ? 1 : -1;
      extended.start -= sense * band;
      extended.end += sense * band;
      const size_t available = std::min(options.max_junction_visits - visits, size_t(4096));
      size_t work = available;
      const auto roots = detail::bounded_conic_plane_roots(stored, extended, plane, roundoff / 8, work);
      visits += available - work;
      if (!roots || roots->size() != 2) continue;
      std::sort(contacts.begin(), contacts.end(), [&](const auto *a, const auto *b) {
        return sense * a->attachments.front().parameter < sense * b->attachments.front().parameter;
      });
      bool verified = true;
      for (int end = 0; end < 2; ++end) {
        visit();
        const double t = end ? arc.end : arc.start;
        const double estimate = contacts[end]->attachments.front().parameter;
        const auto &root = (*roots)[end];
        const Vec3 position = vertex(source, arc.vertices[end])->position;
        verified &= t - band <= root.lower && root.upper <= t + band &&
                    t - band <= estimate && estimate <= t + band &&
                    length(contacts[end]->position - position) <= roundoff &&
                    length(evaluate(stored, t) - position) <= roundoff;
      }
      if (!verified) continue;
      for (int end = 0; end < 2; ++end) {
        // These complete section roots end at the two vertices already
        // owned by this native conic and its authored straight chord.
        IntersectionEvent &event = *contacts[end];
        event.vertex = arc.vertices[end];
        event.position = vertex(source, event.vertex)->position;
        event.attachments.front().parameter = end ? arc.end : arc.start;
      }
    }
  };
  recover(flat.outer);
  for (const auto &hole : flat.holes) recover(hole);
}
}
/** An uncertain interval can border a rounded saved trim. If its two native
 * endpoints are exactly on both planes, and the opposite outline stays on the
 * far side of one endpoint, its open interval cannot yield a finite cut. */
static bool interval_outside_opposite(const Model &source,
                                      const Surface &support,
                                      const Surface &plane,
                                      const Face &opposite,
                                      const IntersectionEvent &a,
                                      const IntersectionEvent &b,
                                      const BoundaryPlaneOptions &options,
                                      size_t &visits)
{
  if (!a.vertex || !b.vertex || a.vertex == b.vertex || opposite.outer.empty() ||
      surface(source, opposite.surface) != &plane)
  {
    return false;
  }
  for (const auto *event : {&a, &b}) {
    const Curve point{0, CurveKind::Line, event->position};
    if (event->position != vertex(source, event->vertex)->position ||
        detail::exact::line_plane_sign(support, point, 0) != 0 ||
        detail::exact::line_plane_sign(plane, point, 0) != 0)
    {
      return false;
    }
  }
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  for (const auto *end : {&a, &b}) {
    const auto &other = end == &a ? b : a;
    for (int axis = 0; axis < 3; ++axis) {
      const double anchor = end->position[axis];
      if (other.position[axis] == anchor) {
        continue;
      }
      const int direction = other.position[axis] > anchor ? 1 : -1;
      bool attached = false;
      const bool clear = std::ranges::all_of(opposite.outer, [&](const Coedge &use) {
        if (visits >= options.max_junction_visits) {
          return false;
        }
        ++visits;
        const Edge &e = *edges.at(use.edge);
        attached |= e.vertices[0] == end->vertex || e.vertices[1] == end->vertex;
        const auto outside = [&](const Curve &c, const bool uv) {
          const auto test = [&](Vec3 origin, Vec3 delta, double t) {
            const auto sign = uv ?
                detail::exact::product_sum_sign({{plane.origin[axis]}, {-anchor},
                    {plane.u[axis], origin.x}, {plane.v[axis], origin.y},
                    {plane.u[axis], delta.x, t}, {plane.v[axis], delta.y, t}}) :
                detail::exact::product_sum_sign({{origin[axis]}, {delta[axis], t}, {-anchor}});
            return sign && *sign != direction;
          };
          if (c.kind == CurveKind::Line) {
            return test(c.origin, c.u, e.start) && test(c.origin, c.u, e.end);
          }
          if (!c.spline || c.spline->poles.size() > options.max_junction_visits - visits) {
            return false;
          }
          visits += c.spline->poles.size();
          return std::ranges::all_of(c.spline->poles, [&](Vec3 p) { return test(p, {}, 0); });
        };
        return outside(*curves.at(e.curve), false) &&
               (!use.parameter_curve || outside(*use.parameter_curve, true));
      });
      if (clear && attached) {
        return true;
      }
    }
  }
  return false;
}

PlanarFaceSection section_planar_face(const Model &source, Id face_id, const Surface &plane,
                                      BoundaryPlaneOptions options, size_t max_segments, Id opposing_face)
{
  PlanarFaceSection result;
  try {
    if (!max_segments || max_segments > 4096)
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid planar section segment budget"};
    // This validates source, requests and policy even when support planes miss.
    const std::array<Id,1> requested{face_id};
    std::set<Id> mapped_rims;
    auto boundary = opposing_face ?
                        detail::intersect_planar_section_boundaries(
                            source, face_id, plane, options, mapped_rims, result.junction_visits) :
                        intersect_face_boundaries_plane(source, requested, plane, options);
    result.spline_visits = boundary.spline_visits;
    result.spline_coefficient_updates = boundary.spline_coefficient_updates;
    if (boundary.status != BoundaryPlaneStatus::Resolved)
      throw Failure{boundary.status,boundary.message};
    const Face &f = *face(source,face_id);
    const Surface &support = *surface(source,f.surface);
    if (support.kind != SurfaceKind::Plane)
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Planar section requires a stored planar face"};
    std::string error;
    const auto intersection = intersect_surfaces(source,support,plane,options.tolerance,&error,true);
    if (!intersection) throw Failure{BoundaryPlaneStatus::Unresolved,error};
    if (intersection->state == SurfaceIntersectionState::Separated) {
      result.status = BoundaryPlaneStatus::Resolved;
      return result;
    }
    if (opposing_face && intersection->state == SurfaceIntersectionState::Uncertain &&
        boundary.events.empty() && boundary.coincident_edges.empty())
    {
      /* A line through a bounded planar face must meet its boundary. A completed query with
       * no contacts excludes a finite cut even when nearly parallel supports have no stable
       * intersection line in world coordinates. */
      result.status = BoundaryPlaneStatus::Resolved;
      return result;
    }
    if (intersection->state != SurfaceIntersectionState::Curves ||
        intersection->curves.size() != 1 || intersection->curves[0].kind != CurveKind::Line)
      throw Failure{BoundaryPlaneStatus::Unresolved,"Planar section needs resolved noncoincident support and borders"};
    if (opposing_face) {
      detail::recover_saved_spline_rims(
          source, f, plane, options, boundary, mapped_rims, result.junction_visits);
      recover_saved_conic_rim_corners(source, f, plane, mapped_rims, options, boundary,
                                     result.junction_visits);
      result.spline_visits = boundary.spline_visits;
      result.spline_coefficient_updates = boundary.spline_coefficient_updates;
    }
    const Face *opposite = face(source, opposing_face);
    if (!boundary.coincident_edges.empty() && opposite &&
        surface(source, opposite->surface) == &plane &&
        (section_line_misses_face(source, support, plane, intersection->curves[0], opposing_face,
                                  options, result.junction_visits) ||
         section_misses_opposing_outline(source, f, plane, intersection->curves[0],
                                         *opposite, boundary,
                                         options, result.junction_visits)))
    {
      result.status = BoundaryPlaneStatus::Resolved;
      return result;
    }
    const auto unresolved_border = []() {
      return Failure{BoundaryPlaneStatus::Unresolved,
                     "Planar section needs resolved noncoincident support and borders"};
    };
    const auto visit_border = [&]() {
      if (result.junction_visits == options.max_junction_visits) {
        throw Failure{BoundaryPlaneStatus::Limit, "Planar section exhausted coincident border work"};
      }
      ++result.junction_visits;
    };
    for (Id id : boundary.coincident_edges) {
      if (!opposing_face) throw unresolved_border();
      visit_border();
      const Edge &e = *edge(source, id);
      const Curve &c = *curve(source, e.curve);
      // A line or a positive-weight, single linear spline span lies on the
      // straight segment between its exact trim endpoints.
      if (c.kind != CurveKind::Line &&
          (c.kind != CurveKind::BSpline || c.spline->degree != 1 ||
           c.spline->poles.size() != 2))
      {
        throw unresolved_border();
      }
      const auto on_section = [&](Vec3 p) {
        const Curve point{0, CurveKind::Line, p};
        return detail::exact::line_plane_sign(support, point, 0) == 0 &&
               detail::exact::line_plane_sign(plane, point, 0) == 0;
      };
      const auto saved_spline_endpoint = [&](double t, Vec3 stored) {
        if (c.kind != CurveKind::BSpline) {
          return false;
        }
        const auto &knots = c.spline->knots;
        if (knots[0] != knots[1] || knots[2] != knots[3] ||
            (t != knots[1] && t != knots[2]))
        {
          return false;
        }
        // A clamped end is exactly the corresponding Cartesian pole, even
        // for a rational span. A one-step discrepancy can retain only this
        // trim's own vertex, with both points on the exact section line.
        const Vec3 pole = c.spline->poles[t == knots[1] ? 0 : 1];
        visit_border();
        for (int axis = 0; axis < 3; ++axis) {
          if (stored[axis] != pole[axis] &&
              std::nextafter(stored[axis], pole[axis]) != pole[axis])
          {
            return false;
          }
        }
        return on_section(pole) && length(stored - pole) <= options.tolerance.distance / 16;
      };
      for (int end = 0; end < 2; ++end) {
        const Id vertex_id = e.vertices[end];
        const Vec3 position = vertex(source, vertex_id)->position;
        const double t = end == 0 ? e.start : e.end;
        if (!mapped_rims.contains(id) &&
            (!on_section(position) ||
             (!detail::exact_curve_point(c, t, position, visit_border) &&
              !detail::matches_rounded_line_endpoint(c, position, t, options.tolerance.distance) &&
              !saved_spline_endpoint(t, position))))
        {
          throw unresolved_border();
        }
        if (boundary.events.size() == options.max_events) {
          throw Failure{BoundaryPlaneStatus::Limit, "Planar section exhausted its border event budget"};
        }
        boundary.events.push_back({0, position, {{id, t}}, vertex_id});
      }
    }
    for (const auto &border : boundary.edges) {
      if (!border.intersection.tangent) {
        continue;
      }
      const Curve &native_curve = *curve(source, edge(source, border.edge)->curve);
      const auto &parameters = border.intersection.parameters;
      const bool conic = native_curve.kind == CurveKind::Conic && opposing_face;
      const auto certified_contact = [&](double parameter) {
        if (native_curve.kind == CurveKind::BSpline) {
          // Root isolation already proved tangency. This check only needs
          // the exact contact position on the original curve and both planes.
          const Vec3 position = evaluate(native_curve, parameter);
          const Curve point{0, CurveKind::Line, position};
          visit_border();
          return detail::exact_curve_point(native_curve, parameter, position, visit_border) &&
                 detail::exact::line_plane_sign(support, point, 0) == 0 &&
                 detail::exact::line_plane_sign(plane, point, 0) == 0;
        }
        const auto jet = detail::native_endpoint_jet(native_curve, parameter, 1);
        if (!jet) {
          return false;
        }
        const Curve point{0, CurveKind::Line, jet->origin, jet->offset};
        if (detail::exact::line_plane_sign(support, point, jet->parameter) != 0 ||
            detail::exact::line_plane_sign(plane, point, jet->parameter) != 0)
        {
          return false;
        }
        visit_border();
        // Verify the original conic's exact contact and its second-order
        // departure from the other plane before using the point in the pair.
        const detail::NativeEndpointJet represented{evaluate(native_curve, parameter), {}, {}, {}};
        Surface linear_plane = plane;
        linear_plane.origin = {};
        const Curve first{0, CurveKind::Line, jet->direction};
        const Curve second{0, CurveKind::Line, jet->acceleration};
        const auto bend = detail::exact::line_plane_sign(linear_plane, second, 0);
        return detail::same_jet_point(*jet, represented) &&
               detail::exact::line_plane_sign(linear_plane, first, 0) == 0 && bend && *bend != 0;
      };
      // Keep the contact as an interval boundary. The face trim classifies
      // either side independently, including contacts that retain no cut.
      if (parameters.empty() ||
          (!conic && (native_curve.kind != CurveKind::BSpline || parameters.size() != 1)) ||
          !std::all_of(parameters.begin(), parameters.end(), certified_contact))
      {
        throw Failure{BoundaryPlaneStatus::Unresolved,"Planar section needs a resolved tangent contact decision"};
      }
    }
    const Curve line = intersection->curves[0];
    const double direction_squared = dot(line.u,line.u);
    if (!finite(line.origin) || !finite(line.u) || !(direction_squared > 0) ||
        !std::isfinite(direction_squared))
      throw Failure{BoundaryPlaneStatus::Unresolved,"Planar section line exceeded numeric range"};
    detail::reconcile_saved_spline_corner_roots(
        source, f, plane, options, boundary, result.junction_visits);
    result.spline_visits = boundary.spline_visits;
    result.spline_coefficient_updates = boundary.spline_coefficient_updates;
    std::map<Id,size_t> vertex_events;
    for (auto &event : boundary.events) {
      if (event.vertex) {
        const Vertex &v = *vertex(source,event.vertex);
        if (length(event.position-v.position) > options.tolerance.distance)
          throw Failure{BoundaryPlaneStatus::Unresolved,"Section event disagrees with its native endpoint"};
        const auto existing = vertex_events.find(event.vertex);
        if (existing != vertex_events.end()) {
          auto &canonical = result.events[existing->second];
          if (length(event.position-canonical.position) > options.tolerance.distance)
            throw Failure{BoundaryPlaneStatus::Unresolved,"Shared section endpoint positions disagree"};
          canonical.attachments.insert(canonical.attachments.end(),event.attachments.begin(),event.attachments.end());
          continue;
        }
        vertex_events.emplace(event.vertex,result.events.size());
      }
      event.id = Id(result.events.size()+1);
      result.events.push_back(std::move(event));
    }
    struct Endpoint { double parameter; Id event; };
    std::vector<Endpoint> ordered;
    for (const auto &event : result.events) {
      const double t = dot(event.position-line.origin,line.u)/direction_squared;
      const Vec3 point = evaluate(line,t);
      const double scale = std::max({length(line.u),length(event.position-line.origin),
                                     length(point-line.origin)});
      const double allowance = options.tolerance.distance+
          256*std::numeric_limits<double>::epsilon()*scale;
      if (!std::isfinite(t) || !finite(point) || length(point-event.position) > allowance)
        throw Failure{BoundaryPlaneStatus::Unresolved,"Border root does not agree with the native section line"};
      ordered.push_back({t,event.id});
    }
    std::sort(ordered.begin(),ordered.end(),[](const auto &a, const auto &b) {
      return a.parameter < b.parameter;
    });
    if (ordered.size() > max_segments+1)
      throw Failure{BoundaryPlaneStatus::Limit,"Planar section exceeds its interval query budget"};
    std::vector<Id> source_edges(ordered.size());
    if (!boundary.coincident_edges.empty()) {
      std::vector<size_t> order_by_event(ordered.size() + 1);
      for (size_t i = 0; i < ordered.size(); ++i) order_by_event[ordered[i].event] = i;
      for (Id id : boundary.coincident_edges) {
        visit_border();
        const Edge &e = *edge(source, id);
        auto order_at = [&](Id v) {
          return order_by_event[result.events[vertex_events.at(v)].id];
        };
        const auto [first, last] = std::minmax({order_at(e.vertices[0]), order_at(e.vertices[1])});
        if (last != first + 1 || source_edges[last]) throw unresolved_border();
        source_edges[last] = id;
      }
    }
    std::vector<Vec3> queries;
    std::vector<double> midpoints;
    std::vector<size_t> interval_queries(ordered.size());
    for (size_t i = 1; i < ordered.size(); ++i) {
      const double a = ordered[i-1].parameter, b = ordered[i].parameter;
      const double middle = a/2+b/2;
      const double uncertainty = 8*options.tolerance.distance/std::sqrt(direction_squared)+
          512*std::numeric_limits<double>::epsilon()*std::max(std::abs(a),std::abs(b));
      if (!(middle > a && middle < b) ||
          (static_cast<long double>(b) - a <= uncertainty &&
           !detail::midpoint_between_exact_boundary_roots(source,
                                                          support,
                                                          plane,
                                                          line,
                                                          result.events[ordered[i - 1].event - 1],
                                                          result.events[ordered[i].event - 1],
                                                          middle,
                                                          options,
                                                          visit_border)))
        throw Failure{BoundaryPlaneStatus::Unresolved,"Planar section border ordering is unresolved"};
      if (!source_edges[i]) {
        interval_queries[i] = queries.size();
        queries.push_back(evaluate(line, middle));
        midpoints.push_back(middle);
      }
    }
    // Complete accepted border discovery supplies the interval partition. Point
    // location chooses source material under the simple resolved-trim contract.
    auto states = classify_face_trim_points(source,face_id,queries,
        {options.tolerance.distance,options.tolerance.angle},&error);
    if (!states) throw Failure{BoundaryPlaneStatus::Unresolved,error};
    const auto definite = [](PointClassification state) {
      return state == PointClassification::Inside || state == PointClassification::Outside;
    };
    if (!std::all_of(states->begin(), states->end(), definite)) {
      classify_exact_section_points(
          source, f, support, plane, line, midpoints, *states, options, result.junction_visits);
    }
    if (!std::all_of(states->begin(), states->end(), definite)) {
      const auto transverse = [&](const IntersectionEvent &event) {
        if (event.vertex || event.attachments.size() != 1) {
          return false;
        }
        const auto &hit = event.attachments.front();
        const auto original = std::lower_bound(
            boundary.edges.begin(), boundary.edges.end(), hit.edge,
            [](const BoundaryPlaneEdge &entry, Id id) { return entry.edge < id; });
        if (original == boundary.edges.end() || original->edge != hit.edge ||
            original->intersection.tangent ||
            original->intersection.state != EdgePlaneState::Points)
        {
          return false;
        }
        const Edge &border = *edge(source, hit.edge);
        const Curve &carrier = *curve(source, border.curve);
        if (carrier.kind != CurveKind::Line && carrier.kind != CurveKind::Conic) {
          return false;
        }
        const Surface vectors{0, SurfaceKind::Plane, {}, support.u, support.v};
        const auto contains_direction = [&](Vec3 direction) {
          visit_border();
          return detail::exact::line_plane_sign(
                     vectors, {0, CurveKind::Line, direction}, 0) == 0;
        };
        if (detail::exact::line_plane_sign(
                support, {0, CurveKind::Line, carrier.origin}, 0) != 0 ||
            !contains_direction(carrier.u))
        {
          return false;
        }
        if (carrier.kind == CurveKind::Line) {
          const auto first = detail::exact::line_plane_sign(plane, carrier, border.start);
          const auto last = detail::exact::line_plane_sign(plane, carrier, border.end);
          return first && last && *first != 0 && *last == -*first;
        }
        if (!contains_direction(carrier.v)) {
          return false;
        }
        const size_t available = std::min({options.max_conic_visits,
                                          options.max_junction_visits - result.junction_visits,
                                          size_t(4096)});
        size_t work = available;
        const auto roots = detail::bounded_conic_plane_roots(
            carrier, border, plane, options.tolerance.distance, work);
        result.junction_visits += available - work;
        return roots && roots->size() == original->intersection.parameters.size() &&
               std::find(original->intersection.parameters.begin(),
                         original->intersection.parameters.end(), hit.parameter) !=
                   original->intersection.parameters.end();
      };
      // The trim is bounded, and an isolated transverse crossing flips
      // material. Carry confirmed sides to nearby intervals where there is
      // no room for the point locator. Contacts and overlapping borders stop
      // this proof until another known interval supplies a starting side.
      const auto propagate = [&](bool forward) {
        std::optional<PointClassification> prior = PointClassification::Outside;
        for (size_t i = 0; i < ordered.size(); ++i) {
          const size_t event = forward ? i : ordered.size() - 1 - i;
          const size_t next = forward ? event + 1 : event;
          if (next == 0 || next == ordered.size()) {
            break;
          }
          if (source_edges[next]) {
            prior.reset();
            continue;
          }
          PointClassification &state = (*states)[interval_queries[next]];
          if (!definite(state) && prior && transverse(result.events[ordered[event].event - 1])) {
            state = *prior == PointClassification::Inside ? PointClassification::Outside :
                                                            PointClassification::Inside;
          }
          prior = definite(state) ? std::optional(state) : std::nullopt;
        }
      };
      propagate(true);
      propagate(false);
    }
    for (size_t i = 1, query = 0; i < ordered.size(); ++i) {
      const auto state = source_edges[i] ? PointClassification::Inside : (*states)[query++];
      if (state == PointClassification::Boundary || state == PointClassification::Uncertain) {
        if (opposite && interval_outside_opposite(source, support, plane, *opposite,
                                                  result.events[ordered[i - 1].event - 1],
                                                  result.events[ordered[i].event - 1],
                                                  options, result.junction_visits))
        {
          continue;
        }
        throw Failure{BoundaryPlaneStatus::Unresolved,
                      "Planar section interval could not be located in source material"};
      }
      if (state == PointClassification::Inside)
        result.segments.push_back({ordered[i-1].parameter,ordered[i].parameter,
                                   ordered[i-1].event,ordered[i].event,source_edges[i]});
    }
    result.curve = line;
    result.status = BoundaryPlaneStatus::Resolved;
    return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &exception) { result.status = BoundaryPlaneStatus::Unresolved; result.message = exception.what(); }
  result.curve.reset(); result.events.clear(); result.segments.clear();
  return result;
}
static std::optional<Surface> planar_conic_envelope(const Model &source,
                                                    const Face &face,
                                                    const Surface &plane)
{
  if (face.outer.empty()) {
    return {};
  }
  const Id carrier = edge(source, face.outer.front().edge)->curve;
  const Curve &rim = *curve(source, carrier);
  if (rim.kind != CurveKind::Conic ||
      !std::all_of(face.outer.begin(), face.outer.end(), [&](const Coedge &use) {
        return edge(source, use.edge)->curve == carrier;
      }))
  {
    return {};
  }
  const auto projection = detail::planar_projection(plane);
  Curve projected;
  size_t visits = 0;
  if (!projection || !detail::project_planar_arc(rim, plane, *projection, projected, visits, 3)) {
    return {};
  }
  // The bounded planar material lies inside the ellipse's convex hull.
  // An exact coordinate direction extends this ellipse to an implicit cylinder.
  Surface envelope{0, SurfaceKind::Cylinder, rim.origin, rim.u, rim.v};
  envelope.w[3 - projection->x - projection->y] = 1;
  return envelope;
}

std::optional<std::vector<Id>> detail::cylinder_planar_rims_cover_section(
    const Model &source,
    Id planar_face,
    Id cylinder_face,
    IntersectionTolerance tolerance,
    size_t &work) try
{
  const Face &flat = *face(source, planar_face);
  const Face &wall = *face(source, cylinder_face);
  const Surface &plane = *surface(source, flat.surface);
  const Surface &cylinder = *surface(source, wall.surface);
  const auto visit = [&](size_t count = 1) {
    if (count > work) {
      throw Failure{BoundaryPlaneStatus::Limit, "Saved conic section clearance exceeded its budget"};
    }
    work -= count;
  };
  const auto section = intersect_surfaces(source, plane, cylinder, tolerance);
  if (!section || section->state != SurfaceIntersectionState::Curves ||
      section->curves.size() != 1 || section->curves.front().kind != CurveKind::Conic)
  {
    return {};
  }
  const Curve &conic = section->curves.front();
  constexpr double period = 2 * std::numbers::pi;
  std::vector<std::array<double, 2>> covered;
  std::vector<Id> rims;
  const auto collect = [&](const auto &loop) {
    for (const Coedge &use : loop) {
      visit();
      const Edge &e = *edge(source, use.edge);
      const Curve &curve = *blender::solid::curve(source, e.curve);
      const auto [low, high] = std::minmax(e.start, e.end);
      if (use.parameter_curve && curve.kind == CurveKind::Conic && curve.origin == conic.origin &&
          curve.u == conic.u && curve.v == conic.v && 0 <= low && high <= period)
      {
        covered.push_back({low, high});
        rims.push_back(e.id);
      }
    }
  };
  collect(wall.outer);
  for (const auto &hole : wall.holes) {
    collect(hole);
  }
  if (rims.empty()) {
    return {};
  }

  // Independently bound the true section coefficients. The original radial
  // phase is unchanged by projecting each point along a cylinder generator.
  using namespace detail::exact;
  Surface vectors = plane;
  vectors.origin = {};
  const auto axial = line_plane_value(vectors, {0, CurveKind::Line, cylinder.w}, 0);
  if (!axial || axial->back() == 0) {
    return {};
  }
  const std::array original{cylinder.origin, cylinder.u, cylinder.v};
  const std::array stored{conic.origin, conic.u, conic.v};
  std::array<long double, 3> error{};
  bool oblique = false;
  for (int coefficient = 0; coefficient < 3; ++coefficient) {
    const auto offset = line_plane_value(coefficient ? vectors : plane,
                                         {0, CurveKind::Line, original[coefficient]}, 0);
    if (!offset) {
      return {};
    }
    oblique |= coefficient != 0 && offset->back() != 0;
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      Expansion numerator;
      if (!accumulate_scaled(numerator, *axial, original[coefficient][axis]) ||
          !accumulate_scaled(numerator, *offset, -cylinder.w[axis]))
      {
        return {};
      }
      const auto rounded = rounded_ratio(numerator, *axial);
      if (!rounded) {
        return {};
      }
      const long double lo = std::nextafter(*rounded, -INFINITY);
      const long double hi = std::nextafter(*rounded, INFINITY);
      const long double authored = stored[coefficient][axis];
      error[axis] = std::nextafter(error[axis] + std::max(authored - lo, hi - authored), HUGE_VALL);
    }
  }
  if (*std::max_element(error.begin(), error.end()) > tolerance.distance / 4) {
    return {};
  }

  std::sort(covered.begin(), covered.end());
  std::vector<std::array<double, 2>> merged;
  for (const auto &trim : covered) {
    visit();
    if (merged.empty() || merged.back()[1] < trim[0]) {
      merged.push_back(trim);
    }
    else {
      merged.back()[1] = std::max(merged.back()[1], trim[1]);
    }
  }
  const auto chart_within_rim = [&](const std::array<double, 2> &span) {
    if (span[1] - span[0] >= period || wall.outer.empty()) {
      return false;
    }
    for (const Coedge &use : wall.outer) {
      visit();
      if (!use.parameter_curve) {
        return false;
      }
      const Curve &map = *use.parameter_curve;
      if (map.kind == CurveKind::Line) {
        const Edge &border = *edge(source, use.edge);
        for (double t : {border.start, border.end}) {
          const auto low = product_sum_sign({{map.origin.x}, {map.u.x, t}, {-span[0]}});
          const auto high = product_sum_sign({{map.origin.x}, {map.u.x, t}, {-span[1]}});
          if (!low || !high || *low < 0 || *high > 0) {
            return false;
          }
        }
        continue;
      }
      if (map.kind != CurveKind::BSpline || !map.spline) {
        return false;
      }
      for (const Vec3 &pole : map.spline->poles) {
        visit();
        if (!(span[0] <= pole.x && pole.x <= span[1])) {
          return false;
        }
      }
    }
    return true;
  };
  // The cylinder section has one point per angle. If the entire outer chart
  // lies in a saved angular span, the bounded trim cannot reach any uncovered
  // part of the section. Line endpoints and positive-weight control hulls
  // bound the original chart, including its connections between paired ends.
  // Coordinate-level rims still use the original level-border proof, which
  // independently checks the saved generator endpoints on that level.
  if (oblique && std::ranges::any_of(merged, chart_within_rim)) {
    return rims;
  }

  const auto outline = section_planar_outline_bounds(source, flat, tolerance.distance, visit);
  const auto envelope = planar_conic_envelope(source, flat, plane);
  if (!outline) {
    return {};
  }
  std::vector<std::array<double, 2>> pending;
  double end = 0;
  for (const auto &trim : merged) {
    if (trim[0] > end) {
      pending.push_back({end, trim[0]});
    }
    end = std::max(end, trim[1]);
  }
  // Include the exact mathematical turn even if its double rounded downward.
  pending.push_back({end, std::nextafter(period, INFINITY)});
  while (!pending.empty()) {
    visit();
    const auto span = pending.back();
    pending.pop_back();
    auto bounds = bound_curve(conic, span[0], span[1]);
    if (!bounds) {
      return {};
    }
    for (int axis = 0; axis < 3; ++axis) {
      const long double margin = error[axis] + tolerance.distance;
      bounds->min[axis] = std::nextafter(double(bounds->min[axis] - margin), -INFINITY);
      bounds->max[axis] = std::nextafter(double(bounds->max[axis] + margin), INFINITY);
    }
    if (section_bounds_disjoint(*outline, *bounds, 0) ||
        (envelope && box_outside_quadric(*bounds, *envelope) == true))
    {
      continue;
    }
    const double middle = std::midpoint(span[0], span[1]);
    if (!(span[0] < middle && middle < span[1]) ||
        length(bounds->max - bounds->min) <= 4 * tolerance.distance)
    {
      return {};
    }
    pending.push_back({middle, span[1]});
    pending.push_back({span[0], middle});
  }
  return rims;
}
catch (const Failure &) {
  return {};
}

static std::optional<Id> planar_spline_rim_cover(const Model &source,
                                               const Face &flat,
                                               const Face &wall,
                                               const Surface &plane,
                                               const Surface &cylinder,
                                               std::span<const BoundaryPlaneEdge> flat_borders,
                                               std::span<const Id> coincident_edges,
                                               double tolerance,
                                               size_t &work)
{
  if (!flat.holes.empty() || coincident_edges.empty()) {
    return {};
  }
  const auto envelope = planar_conic_envelope(source, flat, plane);
  if (!envelope) {
    return {};
  }
  size_t contacts = 0;
  for (const BoundaryPlaneEdge &border : flat_borders) {
    if (!work) {
      return {};
    }
    --work;
    const auto &roots = border.intersection.parameters;
    if (border.intersection.tangent || roots.size() != border.conic_intervals.size() ||
        roots.size() > 2 - contacts)
    {
      return {};
    }
    const Edge &edge = *blender::solid::edge(source, border.edge);
    const auto [low, high] = std::minmax(edge.start, edge.end);
    for (const auto &interval : border.conic_intervals) {
      if (!(low < interval[0] && interval[1] < high)) {
        return {};
      }
    }
    contacts += roots.size();
  }
  if (contacts != 2) {
    return {};
  }

  const double band = tolerance / 16;
  const auto section_witness = [&](const Curve &rim, double t, bool inside) {
    if (work < 9) {
      return false;
    }
    work -= 9;
    auto bounds = bound_curve(rim, t, t);
    if (!bounds) {
      return false;
    }
    for (int axis = 0; axis < 3; ++axis) {
      bounds->min[axis] = std::nextafter(bounds->min[axis] - band, -INFINITY);
      bounds->max[axis] = std::nextafter(bounds->max[axis] + band, INFINITY);
    }
    if (!inside) {
      return box_outside_quadric(*bounds, *envelope) == true;
    }
    // The whole box is inside the ellipse when all eight corners are
    // strictly inside its convex envelope.
    for (int corner = 0; corner < 8; ++corner) {
      Vec3 point;
      for (int axis = 0; axis < 3; ++axis) {
        point[axis] = corner & (1 << axis) ? bounds->max[axis] : bounds->min[axis];
      }
      if (point_quadric_sign(point, *envelope) != -1) {
        return false;
      }
    }
    return true;
  };
  for (Id id : coincident_edges) {
    if (!work) {
      return {};
    }
    --work;
    const Edge &trim = *edge(source, id);
    const Curve &rim = *curve(source, trim.curve);
    if (rim.kind != CurveKind::BSpline || !rim.spline || rim.spline->degree > 8 ||
        rim.spline->poles.size() != size_t(rim.spline->degree + 1) ||
        !section_witness(rim, trim.start, false) || !section_witness(rim, trim.end, false))
    {
      continue;
    }
    const Coedge *wall_map = nullptr;
    size_t uses = 0;
    const auto inspect = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        if (!work) {
          return;
        }
        --work;
        if (use.edge == id) {
          wall_map = &use;
          ++uses;
        }
      }
    };
    inspect(wall.outer);
    for (const auto &hole : wall.holes) {
      inspect(hole);
    }
    if (!work) {
      return {};
    }
    if (uses != 1 || !wall_map->parameter_curve) {
      continue;
    }
    const auto map = check_parameter_curve(rim, *wall_map->parameter_curve, cylinder, trim,
                                           std::min(tolerance, wall_map->parameter_tolerance),
                                           nullptr, nullptr, std::min(size_t(1048576), work));
    work -= map.visited;
    if (map.status != ParameterCurveStatus::Verified) {
      continue;
    }
    std::vector<double> rim_roots;
    bool complete = true;
    for (const BoundaryPlaneEdge &border : flat_borders) {
      if (!work) {
        return {};
      }
      --work;
      const Edge &other = *edge(source, border.edge);
      const Curve &carrier = *curve(source, other.curve);
      const auto hits = detail::planar_spline_conic_crossings(
          rim, trim, carrier, other, plane, tolerance, work);
      if (!hits || hits->size() != border.conic_intervals.size()) {
        complete = false;
        break;
      }
      std::set<size_t> matched;
      for (const auto &hit : *hits) {
        std::optional<size_t> match;
        for (size_t i = 0; i < border.conic_intervals.size(); ++i) {
          if (!work) {
            return {};
          }
          --work;
          const auto &range = border.conic_intervals[i];
          if (range[1] < hit.conic_bracket[0] || hit.conic_bracket[1] < range[0]) {
            continue;
          }
          if (match || matched.contains(i)) {
            complete = false;
            break;
          }
          match = i;
        }
        if (!complete || !match) {
          complete = false;
          break;
        }
        matched.insert(*match);
        rim_roots.push_back(hit.event.attachments.front().parameter);
      }
      if (!complete) {
        break;
      }
    }
    // A closed ellipse with two transverse rim crossings has one open arc
    // in the cap. The continuous section along this native rim starts and
    // ends outside and passes through the cap, so it covers that whole arc.
    if (complete && rim_roots.size() == 2 && rim_roots[0] != rim_roots[1] &&
        section_witness(rim, std::midpoint(rim_roots[0], rim_roots[1]), true) &&
        detail::prove_planar_quadric_section_rim(rim, trim, plane, cylinder, band, work))
    {
      return id;
    }
  }
  return {};
}

static void exclude_cylinder_rims_outside_planar_conic(
    const Model &source,
    const Face &wall,
    const Surface &plane,
    const Surface &envelope,
    BoundaryPlaneOptions options,
    BoundaryPlaneIntersections &boundary,
    size_t &work)
{
  if (!detail::rectangular_native_trim_domain(source, wall)) {
    return;
  }
  const Surface &cylinder = *surface(source, wall.surface);
  for (const Coedge &use : wall.outer) {
    const Edge &border = *edge(source, use.edge);
    const Curve &rim = *curve(source, border.curve);
    const Curve &map = *use.parameter_curve;
    if (!work || std::none_of(boundary.events.begin(), boundary.events.end(), [&](const auto &event) {
          return !event.vertex && event.attachments.size() == 1 &&
                 event.attachments.front().edge == border.id;
        }))
    {
      continue;
    }
    const auto shift = detail::cylinder_rim_translation(rim, map, cylinder);
    if (!shift) {
      continue;
    }
    const auto roots = detail::bounded_conic_plane_roots(
        rim, border, plane, options.tolerance.distance, work);
    if (!roots) {
      continue;
    }
    const bool translated = std::any_of(shift->begin(), shift->end(), [](const auto &axis) {
      return axis.back() != 0;
    });
    std::erase_if(boundary.events, [&](const IntersectionEvent &event) {
      if (event.vertex || event.attachments.size() != 1 ||
          event.attachments.front().edge != border.id)
      {
        return false;
      }
      const double t = event.attachments.front().parameter;
      const auto root = std::find_if(roots->begin(), roots->end(), [t](const auto &interval) {
        return interval.lower <= t && t <= interval.upper;
      });
      if (root == roots->end()) {
        return false;
      }
      const std::array bracket{root->lower, root->upper};
      return detail::conic_plane_root_quadric_sign(rim, plane, envelope, bracket, work) == 1 &&
             (!translated ||
              detail::conic_plane_root_quadric_sign(rim, plane, envelope, bracket, work, &*shift) == 1);
    });
  }
}

static PlanarQuadricSection section_planar_quadric_impl(
    const Model &source, Id face_id, const Surface &quadric, Id quadric_face,
    BoundaryPlaneOptions options, size_t max_segments, std::set<Id> *retained_rims = nullptr)
{
  PlanarQuadricSection result;
  try {
    const bool cone = quadric.kind == SurfaceKind::Cone;
    if (!max_segments || max_segments > 4096 ||
        (quadric.kind != SurfaceKind::Sphere && quadric.kind != SurfaceKind::Cylinder &&
         !(cone && quadric_face)))
    {
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid planar quadric section request"};
    }
    const Face *flat = face(source, face_id);
    const Surface *plane = flat ? surface(source, flat->surface) : nullptr;
    if (!plane || plane->kind != SurfaceKind::Plane) {
      throw Failure{BoundaryPlaneStatus::InvalidInput, "Quadric section requires a planar source face"};
    }
    const Surface &support = *plane;
    const auto visit_bounds = [&](size_t count = 1) {
      if (count > options.max_junction_visits - result.junction_visits) {
        throw Failure{BoundaryPlaneStatus::Limit, "Quadric section clearance work exceeded"};
      }
      result.junction_visits += count;
    };
    std::optional<SurfaceBounds> planar_outline;
    const auto outline = [&]() -> const std::optional<SurfaceBounds> & {
      if (!planar_outline) {
        planar_outline = section_planar_outline_bounds(
            source, *flat, options.tolerance.distance, visit_bounds);
      }
      return planar_outline;
    };
    std::string error;
    const auto intersection = intersect_surfaces(source,support,quadric,options.tolerance,&error);
    if (!intersection) throw Failure{BoundaryPlaneStatus::Unresolved,error};
    if (cone && intersection->state == SurfaceIntersectionState::Separated) {
      // The opposite nappe is not part of the stored cone, although its
      // double-cone implicit equation would still report planar border roots.
      const ClassificationTolerance tolerance{options.tolerance.distance, options.tolerance.angle};
      if (!classify_face_trim_points(source, face_id, {}, tolerance, &error) ||
          !classify_face_trim_points(source, quadric_face, {}, tolerance, &error))
      {
        throw Failure{BoundaryPlaneStatus::Unresolved, error};
      }
      result.status = BoundaryPlaneStatus::Resolved;
      return result;
    }
    const std::array<Id,1> requested{face_id};
    // A fitted rim can belong to an existing curved face and its planar
    // neighbor. Both must attach their cylinder cuts at the same native root.
    auto boundary = quadric_face ?
                        detail::intersect_regular_quadric_boundaries(source, face_id, quadric, options) :
                        intersect_face_boundaries_quadric(source, requested, quadric, options);
    result.conic_visits = boundary.conic_visits;
    if (boundary.status != BoundaryPlaneStatus::Resolved)
      throw Failure{boundary.status,boundary.message};
    const size_t planar_edge_count = boundary.edges.size();
    const bool planar_coincidence = !boundary.coincident_edges.empty();
    if (quadric_face) {
      if (quadric.kind == SurfaceKind::Cylinder) {
        const auto domain = detail::exact_cylinder_height_domain(
            source, *face(source, quadric_face));
        if (domain) {
          size_t remaining = options.max_conic_visits - result.conic_visits;
          // A cap event outside the wall height cannot cut the common
          // material interval. Test the original root instead of its rounded
          // point, which can lie on the wall rim from either side.
          std::erase_if(boundary.events, [&](const IntersectionEvent &event) {
            if (event.vertex || event.attachments.size() != 1 || !remaining) return false;
            const auto &hit = event.attachments.front();
            const auto original = std::lower_bound(
                boundary.edges.begin(), boundary.edges.end(), hit.edge,
                [](const BoundaryPlaneEdge &entry, Id id) { return entry.edge < id; });
            if (original == boundary.edges.end() || original->edge != hit.edge ||
                original->conic_intervals.empty() ||
                original->conic_intervals.size() != original->intersection.parameters.size())
            {
              return false;
            }
            const auto &parameters = original->intersection.parameters;
            const auto position = std::find(parameters.begin(), parameters.end(), hit.parameter);
            if (position == parameters.end()) return false;
            const auto bracket = original->conic_intervals[size_t(position - parameters.begin())];
            const Curve &rim = *curve(source, edge(source, hit.edge)->curve);
            return detail::conic_root_outside_cylinder_height(
                rim, quadric, *domain, bracket, remaining);
          });
          result.conic_visits = options.max_conic_visits - remaining;
        }
      }
      auto opposite = intersect_face_boundaries_plane(source,
          std::array<Id,1>{quadric_face},support,options);
      result.spline_visits = opposite.spline_visits;
      result.spline_coefficient_updates = opposite.spline_coefficient_updates;
      if (opposite.status != BoundaryPlaneStatus::Resolved)
        throw Failure{opposite.status,opposite.message};
      if (!opposite.coincident_edges.empty()) {
        if (const auto &bounds = outline()) {
          std::map<Id, double> clearance;
          for (const Id id : opposite.coincident_edges) {
            visit_bounds();
            clearance.emplace(id, options.tolerance.distance);
          }
          const Face &wall = *face(source, quadric_face);
          const auto include = [&](const auto &loop) {
            for (const Coedge &use : loop) {
              visit_bounds();
              const auto found = clearance.find(use.edge);
              if (found != clearance.end() && use.parameter_curve) {
                found->second = std::max(found->second, use.parameter_tolerance);
              }
            }
          };
          include(wall.outer);
          for (const auto &hole : wall.holes) {
            include(hole);
          }
          // The opposing wall may have an entire saved edge in the
          // cutting plane, outside the finite planar face. It contributes
          // no common boundary interval even though the supports meet.
          std::erase_if(opposite.coincident_edges, [&](Id id) {
            const Edge &border = *edge(source, id);
            const auto edge_bounds = section_edge_bounds(
                *curve(source, border.curve), border, visit_bounds);
            return edge_bounds && section_bounds_disjoint(*bounds, *edge_bounds, clearance.at(id));
          });
        }
      }
      if (opposite.edges.size() > options.max_edges-boundary.edges.size() ||
          opposite.events.size() > options.max_events-boundary.events.size())
        throw Failure{BoundaryPlaneStatus::Limit,"Quadric face pair exceeded its shared border budget"};
      if (!classify_face_trim_points(source,quadric_face,{},
            {options.tolerance.distance,options.tolerance.angle},&error))
        throw Failure{BoundaryPlaneStatus::Unresolved,error};
      if (quadric.kind == SurfaceKind::Cylinder) {
        const auto envelope = planar_conic_envelope(source, *flat, support);
        if (envelope) {
          size_t remaining = options.max_conic_visits - result.conic_visits;
          exclude_cylinder_rims_outside_planar_conic(
              source, *face(source, quadric_face), support, *envelope, options, opposite, remaining);
          result.conic_visits = options.max_conic_visits - remaining;
        }
      }
      boundary.edges.insert(boundary.edges.end(),opposite.edges.begin(),opposite.edges.end());
      boundary.events.insert(boundary.events.end(),opposite.events.begin(),opposite.events.end());
      boundary.coincident_edges.insert(boundary.coincident_edges.end(),
          opposite.coincident_edges.begin(),opposite.coincident_edges.end());
    }
    // Even separation validates the source trimming region, not just its edges.
    if (!classify_face_trim_points(source,face_id,{},
          {options.tolerance.distance,options.tolerance.angle},&error))
      throw Failure{BoundaryPlaneStatus::Unresolved,error};
    if (intersection->state == SurfaceIntersectionState::Separated) {
      if (!boundary.events.empty() || !boundary.coincident_edges.empty())
        throw Failure{BoundaryPlaneStatus::Unresolved,"Separated supports disagree with border discovery"};
      result.status = BoundaryPlaneStatus::Resolved;
      return result;
    }
    const bool regular_conic = intersection->state == SurfaceIntersectionState::Curves &&
                               intersection->curves.size() == 1 &&
                               intersection->curves[0].kind == CurveKind::Conic;
    result.coincident_border = regular_conic && !boundary.coincident_edges.empty();
    if (!regular_conic || (result.coincident_border && (!retained_rims || planar_coincidence))) {
      throw Failure{BoundaryPlaneStatus::Unresolved,"Quadric section requires a regular noncoincident conic"};
    }
    if (result.coincident_border && quadric_face && quadric.kind == SurfaceKind::Cylinder &&
        std::ranges::any_of(boundary.coincident_edges, [&](Id id) {
          visit_bounds();
          return curve(source, edge(source, id)->curve)->kind == CurveKind::BSpline;
        }))
    {
      const size_t available = options.max_junction_visits - result.junction_visits;
      size_t work = available;
      const auto rim = planar_spline_rim_cover(source, *flat, *face(source, quadric_face), support,
                                             quadric, std::span(boundary.edges).first(planar_edge_count),
                                             boundary.coincident_edges, options.tolerance.distance, work);
      result.junction_visits += available - work;
      if (rim) {
        retained_rims->insert(*rim);
        result.status = BoundaryPlaneStatus::Resolved;
        return result;
      }
    }
    const Curve conic = intersection->curves.front();
    constexpr double period = 2 * std::numbers::pi;
    std::map<Id, std::array<double, 2>> saved_spans;
    for (Id id : boundary.coincident_edges) {
      visit_bounds();
      const Edge &rim = *edge(source, id);
      const Curve &stored = *curve(source, rim.curve);
      const auto [low, high] = std::minmax(rim.start, rim.end);
      if (stored.kind != CurveKind::Conic || stored.origin != conic.origin || stored.u != conic.u ||
          stored.v != conic.v || low < 0 || high >= period)
      {
        throw Failure{BoundaryPlaneStatus::Unresolved, "Coincident trim lacks an original section rim"};
      }
      if (options.max_events - boundary.events.size() < 2) {
        throw Failure{BoundaryPlaneStatus::Limit, "Saved section rim exceeded the event budget"};
      }
      saved_spans.emplace(id, std::array{low, high});
      for (int i = 0; i < 2; ++i) {
        const Id endpoint = rim.vertices[i];
        boundary.events.push_back({0, vertex(source, endpoint)->position,
                                   {{id, i ? rim.end : rim.start}}, endpoint});
      }
    }
    std::set<Id> tangent_edges;
    for (size_t i = 0; i < boundary.edges.size(); ++i) {
      const auto &entry = boundary.edges[i];
      if (!entry.intersection.tangent) continue;
      const Edge &border = *edge(source, entry.edge);
      const auto &parameters = entry.intersection.parameters;
      if (!quadric_face || i >= planar_edge_count ||
          curve(source, border.curve)->kind != CurveKind::Line ||
          parameters.size() != 1 || parameters.front() == border.start ||
          parameters.front() == border.end)
      {
        throw Failure{BoundaryPlaneStatus::Unresolved,
                      "Quadric section tangent border needs a contact decision"};
      }
      tangent_edges.insert(border.id);
    }
    std::set<Id> curved_border_edges;
    if (!tangent_edges.empty() || quadric.kind == SurfaceKind::Cylinder) {
      for (const auto &border : std::span(boundary.edges).subspan(planar_edge_count)) {
        curved_border_edges.insert(border.edge);
      }
    }
    const auto touches_tangent = [&](const IntersectionEvent &event) {
      return std::any_of(event.attachments.begin(), event.attachments.end(), [&](const auto &a) {
        return tangent_edges.contains(a.edge);
      });
    };
    // Scale the Gram system before inversion. Reject poorly conditioned frames
    // rather than using unreliable angular order to choose material intervals.
    const double scale = std::max({std::hypot(conic.u.x,conic.u.y,conic.u.z),
                                   std::hypot(conic.v.x,conic.v.y,conic.v.z)});
    if (!(scale > 0) || !std::isfinite(scale) || !finite(conic.origin))
      throw Failure{BoundaryPlaneStatus::Unresolved,"Quadric section conic exceeded numeric range"};
    const Vec3 u = conic.u/scale, v = conic.v/scale;
    auto ld_dot = [](Vec3 a, Vec3 b) {
      return (long double)a.x*b.x+(long double)a.y*b.y+(long double)a.z*b.z;
    };
    const long double uu = ld_dot(u,u), uv = ld_dot(u,v), vv = ld_dot(v,v);
    const long double determinant = uu*vv-uv*uv;
    const double epsilon = std::numeric_limits<double>::epsilon();
    if (!(determinant > 4096*epsilon*uu*vv))
      throw Failure{BoundaryPlaneStatus::Unresolved,"Quadric section conic frame is ill conditioned"};
    const double conditioning = double((uu+vv)/std::sqrt(determinant));
    const double angle_band = conditioning*(8*options.tolerance.distance/scale+4096*epsilon);
    if (!std::isfinite(angle_band) || angle_band >= .125)
      throw Failure{BoundaryPlaneStatus::Unresolved,"Quadric section angular resolution is insufficient"};
    std::map<Id,size_t> vertex_events;
    for (auto &event : boundary.events) {
      if (event.vertex) {
        const auto existing = vertex_events.find(event.vertex);
        if (existing != vertex_events.end()) {
          auto &canonical = result.events[existing->second];
          if (length(event.position-canonical.position) > options.tolerance.distance)
            throw Failure{BoundaryPlaneStatus::Unresolved,"Shared quadric section endpoint positions disagree"};
          canonical.attachments.insert(canonical.attachments.end(),event.attachments.begin(),event.attachments.end());
          continue;
        }
        vertex_events.emplace(event.vertex,result.events.size());
      }
      event.id = Id(result.events.size()+1);
      result.events.push_back(std::move(event));
    }
    // Native endpoint identity is canonicalized above first. Only complete
    // vertex events can then establish an alias between the original faces.
    std::map<std::array<double,3>,size_t> positions;
    std::vector<IntersectionEvent> unique;
    size_t &proof_visits = result.junction_visits;
    const auto visit_contact = [&]() {
      if (proof_visits == options.max_junction_visits) {
        throw Failure{BoundaryPlaneStatus::Limit, "Quadric border contact proof budget exceeded"};
      }
      ++proof_visits;
    };
    const auto attach_saved_rim = [&](const IntersectionEvent &event) {
      if (quadric.kind != SurfaceKind::Cylinder || event.vertex || event.attachments.size() != 1 ||
          touches_tangent(event))
      {
        return false;
      }
      const auto &hit = event.attachments.front();
      const auto &carrier = *curve(source, edge(source, hit.edge)->curve);
      if (!curved_border_edges.contains(hit.edge) || carrier.kind != CurveKind::Conic) {
        return false;
      }
      const Face &curved = *face(source, quadric_face);
      const auto owns_rim = [&](const auto &loop) {
        return std::any_of(loop.begin(), loop.end(), [&](const Coedge &use) {
          visit_contact();
          return use.edge == hit.edge && use.parameter_curve &&
                 detail::exact_cylinder_rim_height(carrier, *use.parameter_curve, quadric);
        });
      };
      if (!owns_rim(curved.outer) && !std::any_of(curved.holes.begin(), curved.holes.end(), owns_rim)) {
        return false;
      }
      const double distance = options.tolerance.distance / 16;
      const double lo = std::nextafter(event.position.x - distance, -INFINITY);
      const double hi = std::nextafter(event.position.x + distance, INFINITY);
      auto entry = positions.lower_bound({lo, -INFINITY, -INFINITY});
      for (; entry != positions.end() && entry->first[0] <= hi; ++entry) {
        visit_contact();
        IntersectionEvent &existing = unique[entry->second];
        if (existing.vertex || existing.attachments.size() != 1 || touches_tangent(existing) ||
            length(existing.position - event.position) > distance)
        {
          continue;
        }
        const auto &rim = existing.attachments.front();
        if (curved_border_edges.contains(rim.edge)) continue;
        const size_t available = options.max_junction_visits - proof_visits;
        size_t work = available;
        const auto contacts = detail::saved_planar_rim_conic_contacts(
            source, rim.edge, hit.edge, options.tolerance, work);
        proof_visits += available - work;
        if (!contacts) continue;
        for (const IntersectionEvent &contact : *contacts) {
          const auto &line_contact = contact.attachments.front();
          if (contact.position != event.position || contact.attachments.back().parameter != hit.parameter) {
            continue;
          }
          if (line_contact.parameter != rim.parameter) {
            const auto &bracket = *line_contact.rounded_line_conic;
            if (rim.parameter < bracket.line_lower || bracket.line_upper < rim.parameter) continue;
            const auto planar_borders = std::span(boundary.edges).first(planar_edge_count);
            const auto original = std::find_if(planar_borders.begin(), planar_borders.end(), [&](const auto &edge) {
              visit_contact();
              return edge.edge == rim.edge;
            });
            if (original == planar_borders.end() ||
                std::count_if(original->intersection.parameters.begin(),
                              original->intersection.parameters.end(), [&](double parameter) {
                  visit_contact();
                  return bracket.line_lower <= parameter && parameter <= bracket.line_upper;
                }) != 1)
            {
              continue;
            }
          }
          // The straight and circular discoveries name the same isolated
          // contact of their original planes. Carry the identical key to
          // both sets of cuts, including the later coplanar overlay.
          existing.position = contact.position;
          existing.attachments = contact.attachments;
          const size_t index = entry->second;
          positions.erase(entry);
          positions.try_emplace({event.position.x, event.position.y, event.position.z}, index);
          return true;
        }
      }
      return false;
    };
    std::optional<SectionEndpoints> endpoints;
    for (auto &event : result.events) {
      if (touches_tangent(event)) {
        visit_contact();
        auto &attachment = event.attachments.front();
        const Edge &border = *edge(source, attachment.edge);
        const Curve &carrier = *curve(source, border.curve);
        const Curve point{0, CurveKind::Line, event.position};
        if (!detail::exact_curve_point(carrier, attachment.parameter, event.position, visit_contact) ||
            detail::exact::line_plane_sign(support, point, 0) != 0 ||
            point_section_support_sign(source, event.position, quadric) != 0)
        {
          const auto contact = detail::line_quadric_tangency(carrier, border, quadric, &support);
          if (!contact || !quadric.id || event.vertex || contact->parameter != attachment.parameter ||
              length(contact->position - event.position) > options.tolerance.distance / 16)
          {
            throw Failure{BoundaryPlaneStatus::Unresolved, "Tangent border root lacks an exact contact"};
          }
          event.position = contact->position;
          attachment.tangent_quadric = quadric.id;
        }
      }
      if (attach_saved_rim(event)) continue;
      const auto key = std::array{event.position.x,event.position.y,event.position.z};
      const auto found = positions.find(key);
      if (found != positions.end() && event.vertex && unique[found->second].vertex) {
        join_section_vertices(source,support,quadric,unique[found->second],event,boundary.edges,
            endpoints,options.max_junction_visits,proof_visits);
        continue;
      }
      if (found != positions.end() && !event.vertex && !unique[found->second].vertex) {
        auto &existing = unique[found->second];
        if (touches_tangent(existing) != touches_tangent(event) &&
            existing.attachments.size() == 1 && event.attachments.size() == 1)
        {
          // A transverse border of the other chart can meet the tangent
          // border here. Keep both edge parameters at their proved common point.
          const auto &attachment = touches_tangent(event) ? existing.attachments.front() :
                                                           event.attachments.front();
          visit_contact();
          const Curve &carrier = *curve(source, edge(source, attachment.edge)->curve);
          if (curved_border_edges.contains(attachment.edge) && carrier.kind == CurveKind::Line &&
              detail::exact_curve_point(carrier, attachment.parameter, event.position, visit_contact))
          {
            existing.attachments.push_back(event.attachments.front());
            continue;
          }
        }
      }
      positions.emplace(key,unique.size()); event.id = Id(unique.size()+1);
      unique.push_back(std::move(event));
    }
    result.events = std::move(unique);
    struct Endpoint { double parameter; Id event; };
    std::vector<Endpoint> ordered;
    for (const auto &event : result.events) {
      std::optional<double> rim_parameter;
      if (!saved_spans.empty()) {
        for (const auto &attachment : event.attachments) {
          visit_bounds();
          if (saved_spans.contains(attachment.edge)) {
            if (rim_parameter && *rim_parameter != attachment.parameter) {
              throw Failure{BoundaryPlaneStatus::Unresolved, "Saved section rim endpoints disagree"};
            }
            rim_parameter = attachment.parameter;
          }
        }
      }
      if (rim_parameter) {
        ordered.push_back({*rim_parameter, event.id});
        continue;
      }
      const Vec3 delta = (event.position-conic.origin)/scale;
      const long double du = ld_dot(delta,u), dv = ld_dot(delta,v);
      const double allowance = options.tolerance.distance+4096*epsilon*
          std::max(scale,std::hypot(event.position.x,event.position.y,event.position.z));
      const auto wrap_angle = [&](double parameter) {
        return parameter < 0 ? parameter + period : parameter;
      };
      const auto represents_contact = [&](double parameter) {
        const Vec3 point = evaluate(conic, parameter);
        return std::isfinite(parameter) && finite(point) && std::isfinite(allowance) &&
               length(point - event.position) <= allowance;
      };
      const auto checked_angle = [&](double x, double y) -> std::optional<double> {
        const double parameter = wrap_angle(std::atan2(y, x));
        return std::abs(std::hypot(x, y) - 1) <= angle_band && represents_contact(parameter) ?
                   std::optional(parameter) : std::nullopt;
      };
      auto parameter = finite(delta) ? checked_angle(double((du * vv - dv * uv) / determinant),
                                                      double((dv * uu - du * uv) / determinant)) :
                                     std::nullopt;
      if (!parameter) {
        // The Gram solve squares the conic's condition number. On a long
        // ellipse that can lose enough angle precision to miss the border
        // point. Try the strongest two-coordinate projection and recheck.
        const Surface frame{0, SurfaceKind::Plane, conic.origin, conic.u, conic.v};
        if (const auto projection = detail::planar_projection(frame)) {
          const Vec3 projected = projection->project(event.position);
          const auto coordinates = projection->native_uv(frame, {projected.x, projected.y});
          parameter = checked_angle(coordinates[0], coordinates[1]);
          if (!parameter && std::abs(std::hypot(coordinates[0], coordinates[1]) - 1) <= angle_band) {
            // Normalizing an almost unit radial vector can move the point a
            // long way along a stretched ellipse. Preserve its most sensitive
            // world coordinate and keep the same local angular branch.
            const double estimate = std::atan2(coordinates[1], coordinates[0]);
            const Vec3 derivative = tangent(conic, estimate);
            int axis = 0;
            for (int k = 1; k < 3; ++k) {
              if (std::abs(derivative[k]) > std::abs(derivative[axis])) {
                axis = k;
              }
            }
            const long double a = conic.u[axis], b = conic.v[axis];
            const long double radius = std::hypot(a, b);
            const long double ratio = ((long double)event.position[axis] - conic.origin[axis]) /
                                      radius;
            if (std::abs(ratio) < 1) {
              const long double phase = std::atan2(b, a), offset = std::acos(ratio);
              for (const long double branch : {phase - offset, phase + offset}) {
                const double candidate = wrap_angle(std::remainder(double(branch), period));
                if (std::abs(std::remainder(candidate - estimate, period)) <= angle_band &&
                    represents_contact(candidate))
                {
                  if (parameter && *parameter != candidate) {
                    parameter.reset();
                    break;
                  }
                  parameter = candidate;
                }
              }
            }
          }
        }
      }
      if (!parameter) {
        throw Failure{BoundaryPlaneStatus::Unresolved,"Quadric border event disagrees with section conic"};
      }
      ordered.push_back({*parameter, event.id});
    }
    std::sort(ordered.begin(),ordered.end(),[](const auto &a,const auto &b) {
      return a.parameter < b.parameter;
    });
    if (std::max(size_t(1),ordered.size()) > max_segments)
      throw Failure{BoundaryPlaneStatus::Limit,"Quadric section interval budget exceeded"};
    const Curve derivative{0, CurveKind::Conic, {}, conic.v, conic.u * -1};
    const auto ordered_in_world = [&](const Endpoint &a, const Endpoint &b, double end) {
      if (!(a.parameter < end)) {
        return false;
      }
      // A long conic can travel far within one angular uncertainty band.
      // Prove a world coordinate monotone over both endpoint neighborhoods
      // and order the original border roots in that coordinate.
      const auto speeds = bound_curve(derivative, a.parameter - angle_band, end + angle_band);
      if (!speeds) {
        return false;
      }
      const Vec3 first = result.events[a.event - 1].position;
      const Vec3 last = result.events[b.event - 1].position;
      const Vec3 step = last - first;
      const double allowance = options.tolerance.distance + 4096 * epsilon *
          std::max({scale, length(first), length(last)});
      for (int axis = 0; axis < 3; ++axis) {
        if ((speeds->min[axis] > 0 && step[axis] > 2 * allowance) ||
            (speeds->max[axis] < 0 && step[axis] < -2 * allowance))
        {
          return true;
        }
      }
      return false;
    };
    // On a long section, distinct crossings can have indistinguishable
    // angles. Prove their order on the original supports and show the gap
    // lies outside a trim. The native edge attachments remain separate.
    const auto prove_empty_local_gap = [&](Endpoint &a, Endpoint &b) -> bool {
      if (!quadric_face || quadric.kind != SurfaceKind::Cylinder) {
        return false;
      }
      const auto proof = [&](Id id) -> std::optional<SurfaceBounds> {
        const auto &event = result.events[id - 1];
        if (event.vertex || event.attachments.size() != 1) {
          return {};
        }
        const auto &hit = event.attachments.front();
        const auto &edge = *blender::solid::edge(source, hit.edge);
        const auto &curve = *blender::solid::curve(source, edge.curve);
        if (curve.kind != CurveKind::Conic) {
          return {};
        }
        visit_contact();
        std::vector<std::array<double, 2>> brackets;
        if (curved_border_edges.contains(hit.edge)) {
          size_t work = options.max_conic_visits - result.conic_visits;
          const auto roots = detail::bounded_conic_plane_roots(
              curve, edge, support, options.tolerance.distance / 16, work);
          result.conic_visits = options.max_conic_visits - work;
          if (!roots) {
            return {};
          }
          for (const auto &root : *roots) {
            visit_contact();
            if (root.lower <= hit.parameter && hit.parameter <= root.upper) {
              brackets.push_back({root.lower, root.upper});
            }
          }
        }
        else {
          for (const auto &entry : std::span(boundary.edges).first(planar_edge_count)) {
            visit_contact();
            if (entry.edge == hit.edge) {
              for (const auto &root : entry.conic_intervals) {
                visit_contact();
                if (root[0] <= hit.parameter && hit.parameter <= root[1]) {
                  brackets.push_back(root);
                }
              }
            }
          }
        }
        if (brackets.size() != 1) {
          return {};
        }
        visit_contact();
        return bound_curve(curve, brackets.front()[0], brackets.front()[1]);
      };
      const auto first_box = proof(a.event), last_box = proof(b.event);
      if (!first_box || !last_box) {
        return false;
      }
      const SurfaceDomain angular{{a.parameter - angle_band, 0}, {b.parameter + angle_band, 0}};
      visit_contact();
      const Curve unit{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}};
      const auto radial = bound_curve(unit, angular.min[0], angular.max[0]);
      Surface directions = support;
      directions.origin = {};
      const auto height = [&](Vec3 vector) {
        visit_contact();
        return detail::exact::line_plane_value(directions, {0, CurveKind::Line, vector}, 0);
      };
      const auto u = height(quadric.u), v = height(quadric.v), w = height(quadric.w);
      if (!radial || !u || !v || !w || !w->back()) {
        return false;
      }
      const auto in_angular_neighborhood = [&](const SurfaceBounds &bounds) {
        visit_contact();
        const auto uv = detail::enclose_quadric_chart(quadric, bounds, angular);
        return uv && angular.min[0] < uv->min[0] && uv->max[0] < angular.max[0];
      };
      if (!in_angular_neighborhood(*first_box) || !in_angular_neighborhood(*last_box)) {
        return false;
      }
      const auto direction = [&](int axis) {
        using namespace detail::exact;
        // Substitute the cylinder into the original plane equation. Its
        // derivative along this world axis is affine in sin and cos.
        Expansion cosine, sine;
        if (!accumulate_scaled(cosine, *w, quadric.v[axis]) ||
            !accumulate_scaled(cosine, *v, -quadric.w[axis]) ||
            !accumulate_scaled(sine, *w, -quadric.u[axis]) ||
            !accumulate_scaled(sine, *u, quadric.w[axis]))
        {
          return 0;
        }
        int sign = 0;
        for (double c : {radial->min.x, radial->max.x}) {
          for (double s : {radial->min.y, radial->max.y}) {
            visit_contact();
            Expansion value;
            if (!accumulate_scaled(value, cosine, c) || !accumulate_scaled(value, sine, s) ||
                !value.back())
            {
              return 0;
            }
            const int side = (value.back() > 0) == (w->back() > 0) ? 1 : -1;
            if (sign && side != sign) {
              return 0;
            }
            sign = side;
          }
        }
        return sign;
      };
      const Vec3 first = result.events[a.event - 1].position;
      const Vec3 last = result.events[b.event - 1].position;
      const Vec3 normal = cross(support.u, support.v);
      const double window = length(last - first) * 8;
      const ClassificationTolerance trim_tolerance{options.tolerance.distance,
                                                  options.tolerance.angle};
      for (int axis = 0; axis < 3; ++axis) {
        const int monotone = direction(axis);
        if (!monotone) {
          continue;
        }
        const bool rise = monotone > 0;
        const bool ordered = first_box->max[axis] < last_box->min[axis];
        if (!ordered && !(last_box->max[axis] < first_box->min[axis])) {
          continue;
        }
        const auto &lo = ordered ? *first_box : *last_box;
        const auto &hi = ordered ? *last_box : *first_box;
        const double fixed = std::midpoint(lo.max[axis],hi.min[axis]);
        if (!(lo.max[axis] < fixed && fixed < hi.min[axis])) {
          continue;
        }
        // Find a true section sample in a slice between the two original
        // roots. The auxiliary line fixes the ordered world coordinate.
        const int j = (axis + 1) % 3, k = (axis + 2) % 3;
        const int solve = std::abs(normal[j]) >= std::abs(normal[k]) ? j : k;
        const int free = solve == j ? k : j;
        if (!std::isfinite(normal[solve]) || normal[solve] == 0) {
          continue;
        }
        Curve ray;
        ray.origin[axis] = fixed;
        ray.origin[free] = std::midpoint(first[free], last[free]);
        ray.origin[solve] = support.origin[solve] -
            ((ray.origin[axis] - support.origin[axis]) * normal[axis] +
             (ray.origin[free] - support.origin[free]) * normal[free]) / normal[solve];
        ray.u[free] = 1;
        ray.u[solve] = -normal[free] / normal[solve];
        visit_contact();
        if (detail::exact::line_plane_sign(support, ray, 0) != 0 ||
            detail::exact::line_plane_sign(support, ray, 1) != 0)
        {
          continue;
        }
        size_t work = options.max_conic_visits - result.conic_visits;
        const auto roots = detail::bound_spatial_quadric_roots(
            ray, Edge{0, 0, {}, -window, window}, quadric, work);
        result.conic_visits = options.max_conic_visits - work;
        if (!roots || roots->size() != 1) {
          continue;
        }
        const auto &root = roots->front();
        const Vec3 sample = evaluate(ray, root.representative);
        const auto bounds = bound_curve(ray, root.parameter[0], root.parameter[1]);
        if (!bounds || !in_angular_neighborhood(*bounds) ||
            length(bounds->max - bounds->min) > options.tolerance.distance / 16)
        {
          continue;
        }
        const std::array query{sample};
        visit_contact();
        const auto flat = classify_face_trim_points(source, face_id, query, trim_tolerance);
        const auto wall = classify_face_trim_points(source, quadric_face, query, trim_tolerance);
        if ((flat && flat->front() == PointClassification::Outside) ||
            (wall && wall->front() == PointClassification::Outside))
        {
          if (rise != ordered) {
            if (a.parameter != b.parameter) {
              return false;
            }
            std::swap(a, b);
          }
          return true;
        }
      }
      return false;
    };
    std::set<std::pair<Id,Id>> proved_collapsed_gaps;
    for (size_t i = 1; i < ordered.size(); ++i) {
      if (ordered[i - 1].parameter == ordered[i].parameter &&
          (i < 2 || ordered[i - 2].parameter != ordered[i].parameter) &&
          (i + 1 == ordered.size() || ordered[i + 1].parameter != ordered[i].parameter) &&
          prove_empty_local_gap(ordered[i - 1], ordered[i]))
      {
        proved_collapsed_gaps.emplace(ordered[i - 1].event, ordered[i].event);
      }
    }
    std::vector<PlanarSectionSegment> candidates;
    std::vector<Vec3> queries;
    if (ordered.empty()) {
      candidates.push_back({0,period,0,0});
      queries.push_back(evaluate(conic,std::numbers::pi));
    }
    else {
      for (size_t i = 0; i < ordered.size(); ++i) {
        const auto &a = ordered[i], &b = ordered[(i+1)%ordered.size()];
        if (proved_collapsed_gaps.contains({a.event, b.event})) {
          continue;
        }
        double end = b.parameter;
        if (i + 1 == ordered.size()) {
          end += period;
          // An upward-rounded wrap would overlap the adjacent interval at
          // its original endpoint, even when both cuts share the same vertex.
          const auto rounding = detail::exact::product_sum_sign({{end}, {-b.parameter}, {-period}});
          if (!rounding) {
            throw Failure{BoundaryPlaneStatus::Unresolved, "Could not bound a periodic section endpoint"};
          }
          if (*rounding > 0) {
            end = std::nextafter(end, -INFINITY);
          }
        }
        // The existing planar neighbor clips the coincident arcs. Only the
        // complementary intervals here can introduce a new spatial edge.
        const bool saved = std::ranges::any_of(saved_spans, [&](const auto &span) {
          visit_bounds();
          const auto [low, high] = span.second;
          const auto owns_end = [&](Id event, double parameter) {
            return std::ranges::any_of(result.events[event - 1].attachments, [&](const auto &hit) {
              visit_bounds();
              return hit.edge == span.first && hit.parameter == parameter;
            });
          };
          return low <= a.parameter && end <= high &&
                 (a.parameter - low > angle_band || owns_end(a.event, low)) &&
                 (high - end > angle_band || owns_end(b.event, high));
        });
        if (saved && a.parameter < end) continue;
        const bool local_parameter = end - a.parameter <= angle_band;
        if (local_parameter && !ordered_in_world(a, b, end)) {
          auto first = a, last = b;
          if (i + 1 != ordered.size() && a.parameter < end &&
              prove_empty_local_gap(first, last))
          {
            continue;
          }
          if (quadric_face) {
            visit_bounds();
            const auto uncertain = bound_curve(conic, a.parameter - angle_band, end + angle_band);
            if (uncertain && outline() &&
                section_bounds_disjoint(*outline(), *uncertain, options.tolerance.distance))
            {
              // Both endpoint neighborhoods and the intervening arc miss
              // the finite planar face, regardless of their local order.
              continue;
            }
          }
          throw Failure{BoundaryPlaneStatus::Unresolved,"Quadric section event ordering is unresolved"};
        }
        const double middle = a.parameter/2+end/2;
        candidates.push_back({a.parameter, end, a.event, b.event, 0, local_parameter});
        queries.push_back(evaluate(conic,middle));
      }
    }
    // Discovery accounted for every border contact. Material is constant on
    // each open interval between those contacts.
    auto states = classify_face_trim_points(source,face_id,queries,
        {options.tolerance.distance,options.tolerance.angle},&error);
    if (!states) throw Failure{BoundaryPlaneStatus::Unresolved,error};
    std::optional<std::vector<PointClassification>> opposite_states;
    if (quadric_face) {
      opposite_states = classify_face_trim_points(source,quadric_face,queries,
          {options.tolerance.distance,options.tolerance.angle},&error);
      if (!opposite_states) throw Failure{BoundaryPlaneStatus::Unresolved,error};
    }
    std::vector<size_t> ambiguous;
    std::vector<Vec3> alternate;
    for (size_t i = 0; i < states->size(); ++i) {
      const PointClassification a = (*states)[i];
      const PointClassification b = opposite_states ? (*opposite_states)[i] :
                                                       PointClassification::Inside;
      if (a == PointClassification::Outside || b == PointClassification::Outside) {
        continue;
      }
      if (a == PointClassification::Boundary || b == PointClassification::Boundary) {
        throw Failure{BoundaryPlaneStatus::Unresolved, "Quadric section interval trim is unresolved"};
      }
      if (a == PointClassification::Uncertain || b == PointClassification::Uncertain) {
        const auto &span = candidates[i];
        if ((span.end - span.start) / 4 <= angle_band) {
          throw Failure{BoundaryPlaneStatus::Unresolved, "Quadric section interval trim is unresolved"};
        }
        if (alternate.size() >= 131072 || options.max_junction_visits - proof_visits < 2) {
          throw Failure{BoundaryPlaneStatus::Limit, "Quadric section trim witness budget exceeded"};
        }
        proof_visits += 2;
        ambiguous.push_back(i);
        alternate.push_back(evaluate(conic, std::lerp(span.start, span.end, .25)));
        alternate.push_back(evaluate(conic, std::lerp(span.start, span.end, .75)));
      }
    }
    if (!ambiguous.empty()) {
      // A midpoint on the winding query's ambiguous ray can still have
      // resolved neighbors within the same certified open interval.
      const ClassificationTolerance tolerance{options.tolerance.distance, options.tolerance.angle};
      const auto first = classify_face_trim_points(source, face_id, alternate, tolerance, &error);
      const auto second = opposite_states ?
                              classify_face_trim_points(source, quadric_face, alternate, tolerance, &error) :
                              std::nullopt;
      if (!first || (opposite_states && !second)) {
        throw Failure{BoundaryPlaneStatus::Unresolved, error};
      }
      const auto accept = [](PointClassification &midpoint,
                             PointClassification before,
                             PointClassification after) {
        if (before != after ||
            (before != PointClassification::Inside && before != PointClassification::Outside) ||
            (midpoint != PointClassification::Uncertain && midpoint != before))
        {
          throw Failure{BoundaryPlaneStatus::Unresolved, "Quadric section interval trim is unresolved"};
        }
        midpoint = before;
      };
      for (size_t i = 0; i < ambiguous.size(); ++i) {
        accept((*states)[ambiguous[i]], (*first)[2 * i], (*first)[2 * i + 1]);
        if (opposite_states) {
          accept((*opposite_states)[ambiguous[i]], (*second)[2 * i], (*second)[2 * i + 1]);
        }
      }
    }
    std::vector<uint8_t> retained_tangent_sides(result.events.size(), 0);
    for (size_t i = 0; i < states->size(); ++i) {
      const PointClassification other = quadric_face ? (*opposite_states)[i] : PointClassification::Inside;
      if ((*states)[i] == PointClassification::Inside && other == PointClassification::Inside) {
        const auto &candidate = candidates[i];
        const std::array ends{candidate.first_event, candidate.last_event};
        for (int side = 0; side < 2; ++side) {
          const Id id = ends[side];
          if (id && touches_tangent(result.events[id - 1]) &&
              result.events[id - 1].attachments.size() != 2)
          {
            retained_tangent_sides[id - 1] |= 1 << side;
          }
        }
        result.segments.push_back(candidate);
      }
    }
    for (const uint8_t sides : retained_tangent_sides) {
      // A double root can split an otherwise continuous cut at the trim.
      // If the cut ends there, a separate transverse border must own its end.
      if (sides && sides != 3) {
        throw Failure{BoundaryPlaneStatus::Unresolved,
                      "Retained tangent arc needs a transverse border attachment"};
      }
    }
    result.curve = conic;
    if (retained_rims) {
      for (const auto &[id, span] : saved_spans) {
        retained_rims->insert(id);
      }
    }
    result.status = BoundaryPlaneStatus::Resolved;
    return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &failure) { result.status = BoundaryPlaneStatus::Unresolved; result.message = failure.what(); }
  result.curve.reset(); result.events.clear(); result.segments.clear();
  return result;
}
PlanarSphereSection section_planar_face_sphere(
    const Model &source, Id face_id, const Surface &sphere,
    BoundaryPlaneOptions options, size_t max_segments)
{
  if (sphere.kind != SurfaceKind::Sphere) {
    PlanarSphereSection result; result.message = "Expected spherical support"; return result;
  }
  return section_planar_quadric_impl(source,face_id,sphere,0,options,max_segments);
}

PlanarSphereSection section_planar_sphere_faces(
    const Model &source, Id plane_face, Id sphere_face,
    BoundaryPlaneOptions options, size_t max_segments)
{
  const Face *curved = face(source,sphere_face);
  const Surface *support = curved ? surface(source,curved->surface) : nullptr;
  if (!plane_face || plane_face == sphere_face || !support || support->kind != SurfaceKind::Sphere) {
    PlanarSphereSection result;
    result.message = "Face pair requires distinct planar and spherical faces";
    return result;
  }
  return section_planar_quadric_impl(source,plane_face,*support,sphere_face,options,max_segments);
}
PlanarQuadricSection section_planar_cylinder_faces(
    const Model &source, Id plane_face, Id cylinder_face,
    BoundaryPlaneOptions options, size_t max_segments)
{
  const Face *curved = face(source,cylinder_face);
  const Surface *support = curved ? surface(source,curved->surface) : nullptr;
  if (!plane_face || plane_face == cylinder_face || !support || support->kind != SurfaceKind::Cylinder) {
    PlanarQuadricSection result;
    result.message = "Face pair requires distinct planar and cylindrical faces";
    return result;
  }
  return section_planar_quadric_impl(source,plane_face,*support,cylinder_face,options,max_segments);
}

PlanarQuadricSection detail::section_planar_cylinder_with_saved_rims(
    const Model &source, Id plane_face, Id cylinder_face, BoundaryPlaneOptions options,
    size_t max_segments, std::set<Id> &rims)
{
  const Surface &cylinder = *surface(source, face(source, cylinder_face)->surface);
  return section_planar_quadric_impl(source, plane_face, cylinder, cylinder_face,
                                   options, max_segments, &rims);
}

namespace {

std::optional<Curve> finite_cone_section(const Curve &profile,
                                        const Surface &cone,
                                        const Surface &plane,
                                        double low,
                                        double high,
                                        Vec3 first,
                                        Vec3 last,
                                        double tolerance)
{
  const Vec3 normal = cross(plane.u, plane.v);
  const double length_normal = length(normal);
  if (!(length_normal > 0) || !std::isfinite(length_normal) || !(high > low)) {
    return {};
  }
  const auto project = [&](double a, double b) {
    return detail::project_rational_cone_arc(profile, cone.origin, plane, normal / length_normal, a, b);
  };
  const size_t initial_pieces = size_t(std::ceil((high - low) / (std::numbers::pi / 2)));
  std::vector<Curve> pieces;
  const auto append = [&](const auto &self, double a, double b) -> bool {
    if (pieces.size() == 64) {
      return false;
    }
    if (const auto arc = project(a, b)) {
      pieces.push_back(*arc);
      return true;
    }
    const double mid = std::midpoint(a, b);
    return b - a > 1e-5 && a < mid && mid < b && self(self, a, mid) && self(self, mid, b);
  };
  for (size_t i = 0; i < initial_pieces; ++i) {
    if (!append(append, std::lerp(low, high, double(i) / initial_pieces),
                         std::lerp(low, high, double(i + 1) / initial_pieces)))
    {
      return {};
    }
  }
  if (!(length(first - pieces.front().origin) <= tolerance &&
        length(last - pieces.back().v) <= tolerance))
  {
    return {};
  }
  RationalBSplineCurve spline;
  spline.degree = 2;
  spline.knots = {0, 0, 0};
  spline.poles.push_back(first);
  spline.weights.push_back(pieces.front().w.x);
  for (size_t i = 0; i < pieces.size(); ++i) {
    const Curve &arc = pieces[i];
    const double scale = spline.weights.back() / arc.w.x;
    spline.poles.insert(spline.poles.end(), {arc.u, i + 1 == pieces.size() ? last : arc.v});
    spline.weights.insert(spline.weights.end(), {scale * arc.w.y, scale * arc.w.z});
    spline.knots.insert(spline.knots.end(), 2, double(i + 1));
  }
  spline.knots.push_back(double(pieces.size()));
  const double max_weight = *std::max_element(spline.weights.begin(), spline.weights.end());
  for (double &weight : spline.weights) {
    weight /= max_weight;
  }
  return bspline_curve(spline);
}

PlanarQuadricSection section_open_cone(const Model &source,
                                    const Face &flat,
                                    const Surface &plane,
                                    const Face &curved,
                                    const Surface &cone,
                                    const Curve &profile,
                                    const SurfaceDomain &chart,
                                    BoundaryPlaneOptions options,
                                    size_t max_segments,
                                    size_t trim_work)
{
  PlanarQuadricSection result;
  std::string error;
  const auto fail = [](std::string message) {
    throw Failure{BoundaryPlaneStatus::Unresolved, std::move(message)};
  };
  auto boundary = detail::intersect_regular_quadric_boundaries(source, flat.id, cone, options);
  if (boundary.status != BoundaryPlaneStatus::Resolved) {
    throw Failure{boundary.status, boundary.message};
  }
  const IdIndex<Edge> edges(source.edges);
  const auto frame = detail::ConeFrame::from(profile, cone.origin);
  const auto bounds = conical_trim_domain(curved, edges);
  if (!frame || !bounds || chart.max[1] >= 1 || !max_segments || max_segments > 4096 ||
      chart.min[0] > bounds->min[0] || chart.max[0] < bounds->max[0] ||
      chart.min[1] > bounds->min[1] || chart.max[1] < bounds->max[1])
  {
    fail("Open cone section requires a complete regular trim chart");
  }
  const auto trim = detail::prepare_mapped_cone_trim(curved, edges, *frame, chart, &error);
  if (!trim) {
    fail(error);
  }
  auto remaining = options;
  remaining.max_edges -= boundary.edges.size();
  remaining.max_events -= boundary.events.size();
  if (!remaining.max_edges || !remaining.max_events) {
    throw Failure{BoundaryPlaneStatus::Limit, "Open cone section exhausted its border budget"};
  }
  auto other = intersect_face_boundaries_plane(source, std::array{curved.id}, plane, remaining);
  if (other.status != BoundaryPlaneStatus::Resolved) {
    throw Failure{other.status, other.message};
  }
  result.conic_visits = boundary.conic_visits;
  result.spline_visits = other.spline_visits;
  result.spline_coefficient_updates = other.spline_coefficient_updates;
  for (auto *border : {&boundary, &other}) {
    if (!border->coincident_edges.empty() || std::ranges::any_of(border->edges, [](const auto &edge) {
          return edge.intersection.tangent;
        }))
    {
      fail("Open cone section needs transverse, noncoincident trim contacts");
    }
  }
  boundary.edges.insert(boundary.edges.end(), other.edges.begin(), other.edges.end());
  std::map<Id, size_t> vertices;
  std::map<std::array<double, 3>, size_t> positions;
  std::optional<SectionEndpoints> endpoint_index;
  struct Contact {
    double angle, min, max;
    Id event;
  };
  std::vector<Contact> contacts;
  const double center = std::midpoint(chart.min[0], chart.max[0]);
  const auto visit = [&]() {
    if (result.junction_visits == options.max_junction_visits) {
      throw Failure{BoundaryPlaneStatus::Limit, "Open cone section exhausted its junction budget"};
    }
    ++result.junction_visits;
  };
  for (auto *border : {&boundary, &other}) {
    for (auto &event : border->events) {
      visit();
      const Vec3 p = event.position;
      const auto key = std::array{p.x, p.y, p.z};
      if (event.vertex) {
        if (const auto prior = vertices.find(event.vertex); prior != vertices.end()) {
          auto &owner = result.events[prior->second];
          if (!(length(owner.position - p) <= options.tolerance.distance)) {
            fail("Open cone trim contacts disagree at a native vertex");
          }
          owner.attachments.insert(owner.attachments.end(), event.attachments.begin(), event.attachments.end());
          continue;
        }
        if (const auto prior = positions.find(key); prior != positions.end() &&
            result.events[prior->second].vertex)
        {
          join_section_vertices(source, plane, cone, result.events[prior->second], event,
                                boundary.edges, endpoint_index, options.max_junction_visits,
                                result.junction_visits);
          vertices.emplace(event.vertex, prior->second);
          continue;
        }
      }
      const double padding = options.tolerance.distance +
                             256 * std::numeric_limits<double>::epsilon() * std::max(1., length(p));
      SurfaceBounds root;
      for (int axis = 0; axis < 3; ++axis) {
        root.min[axis] = std::nextafter(p[axis] - padding, -INFINITY);
        root.max[axis] = std::nextafter(p[axis] + padding, INFINITY);
      }
      const auto uv = detail::enclose_cone_chart(cone, profile, root, chart);
      if (!uv) {
        fail("Open cone trim contact has no resolved chart enclosure");
      }
      if (uv->min[1] > chart.max[1] || uv->max[1] < chart.min[1] ||
          uv->min[0] > chart.max[0] || uv->max[0] < chart.min[0])
      {
        continue;
      }
      const Vec3 local = frame->local(p - cone.origin);
      const double angle = center + std::remainder(std::atan2(local.y, local.x) - center,
                                                   2 * std::numbers::pi);
      if (!(uv->min[0] <= angle && angle <= uv->max[0] &&
            chart.min[0] < uv->min[0] && uv->max[0] < chart.max[0] && uv->max[1] < 1))
      {
        fail("Open cone trim contact is unresolved at a chart boundary");
      }
      if (event.vertex) {
        vertices.emplace(event.vertex, result.events.size());
      }
      positions.emplace(key, result.events.size());
      event.id = result.events.size() + 1;
      contacts.push_back({angle, uv->min[0], uv->max[0], event.id});
      result.events.push_back(std::move(event));
    }
  }
  std::ranges::sort(contacts, {}, &Contact::angle);
  if (contacts.size() >= max_segments) {
    throw Failure{BoundaryPlaneStatus::Limit, "Open cone section exceeds its interval budget"};
  }
  const ClassificationTolerance tolerance{options.tolerance.distance, options.tolerance.angle};
  if (!classify_face_trim_points(source, flat.id, {}, tolerance, &error)) {
    fail(error);
  }
  const auto endpoint = [](double angle) { return Contact{angle, angle, angle, 0}; };
  contacts.insert(contacts.begin(), endpoint(chart.min[0]));
  contacts.push_back(endpoint(chart.max[0]));
  for (size_t i = 1; i < contacts.size(); ++i) {
    const auto &a = contacts[i - 1], &b = contacts[i];
    const double mid = std::midpoint(a.max, b.min);
    if (!(a.max < mid && mid < b.min)) {
      fail("Open cone trim contact ordering is unresolved");
    }
    visit();
    // Between consecutive border contacts, membership cannot change. At a
    // projection pole the section leaves the bounded trim on both sides.
    bool outside = false;
    const auto witness = detail::bound_cone_plane_witness(plane, profile, cone.origin, mid, chart, outside);
    if (outside) {
      continue;
    }
    if (!witness || witness->max[1] >= 1 || !trim_work) {
      fail("Open cone section has no finite interior witness");
    }
    const auto located = trim->region.classify_enclosure(witness->min, witness->max, trim_work);
    const size_t visited = std::min(trim_work, located.visited);
    trim_work -= visited;
    result.trim_visits += visited;
    if (located.status == UVArrangementStatus::Success && !located.inside) {
      continue;
    }
    const Vec3 point = evaluate_cone(cone, profile, mid, std::midpoint(witness->min[1], witness->max[1]));
    const auto plane_state = classify_face_trim_point(source, flat, point, tolerance, &error);
    if (plane_state == PointClassification::Outside) {
      continue;
    }
    if (located.status != UVArrangementStatus::Success || plane_state != PointClassification::Inside ||
        !a.event || !b.event)
    {
      fail("Open cone section did not resolve both trims and their endpoint attachments");
    }
    const auto arc = finite_cone_section(profile, cone, plane, a.angle, b.angle,
                                       result.events[a.event - 1].position,
                                       result.events[b.event - 1].position, tolerance.distance);
    if (!arc) {
      fail("Could not project the bounded cone section onto its original endpoints");
    }
    result.open_spans.emplace_back(*arc, PlanarSectionSegment{0, arc->spline->knots.back(), a.event, b.event});
  }
  result.status = BoundaryPlaneStatus::Resolved;
  return result;
}

}  // namespace

PlanarQuadricSection section_planar_cone_faces(const Model &source,
                                             Id plane_face,
                                             Id cone_face,
                                             const SurfaceDomain &chart,
                                             BoundaryPlaneOptions options,
                                             size_t max_segments,
                                             size_t max_trim_visits)
try {
  const Face *flat = face(source, plane_face), *curved = face(source, cone_face);
  const Surface *plane = flat ? surface(source, flat->surface) : nullptr;
  const Surface *cone = curved ? surface(source, curved->surface) : nullptr;
  const Curve *profile = cone ? curve(source, cone->curve) : nullptr;
  if (!plane || plane->kind != SurfaceKind::Plane || !cone || cone->kind != SurfaceKind::Cone ||
      !profile || profile->kind != CurveKind::Conic)
  {
    throw Failure{BoundaryPlaneStatus::InvalidInput, "Face pair requires planar and conical faces"};
  }
  Surface through_apex = *plane;
  through_apex.origin = cone->origin;
  const auto profile_side = conic_plane_support_strict_side(*profile, through_apex);
  const auto apex_side = detail::exact::line_plane_sign(*plane, {0, CurveKind::Line, cone->origin}, 0);
  if (!profile_side || !apex_side || !*apex_side) {
    throw Failure{BoundaryPlaneStatus::Unresolved, "Cone section through its apex needs a generator cut"};
  }
  return *profile_side ? section_planar_quadric_impl(source, plane_face, *cone, cone_face, options, max_segments) :
                         section_open_cone(source, *flat, *plane, *curved, *cone, *profile, chart,
                                           options, max_segments, max_trim_visits);
}
catch (const Failure &failure) {
  PlanarQuadricSection result;
  result.status = failure.status;
  result.message = failure.message;
  return result;
}
catch (const std::exception &failure) {
  PlanarQuadricSection result;
  result.status = BoundaryPlaneStatus::Unresolved;
  result.message = failure.what();
  return result;
}

namespace {
template<typename Visit>
bool cylinder_cap_branch_identity(const Model &source,std::array<Id,2> faces,
    const Curve &line, const SurfaceIntersection &generators,
    const std::map<Id,double> &parameters,Visit &&visit)
{
  std::array<const Surface *,2> cylinders{};
  for (size_t i = 0; i < 2; ++i) {
    visit(); const Face *f = face(source,faces[i]);
    cylinders[i] = f ? surface(source,f->surface) : nullptr;
    if (!cylinders[i] || cylinders[i]->kind != SurfaceKind::Cylinder) return false;
  }
  std::array<bool,2> observed{};
  std::optional<Surface> common_plane;
  for (const auto &[id,t] : parameters) {
    visit(); (void)t;
    const Curve &c = *curve(source,edge(source,id)->curve);
    if (c.kind != CurveKind::Conic) return false;
    int owner = -1;
    for (int side = 0; side < 2; ++side) {
      const Face &f = *face(source,faces[side]);
      bool used = false;
      auto scan = [&](const auto &loop) {
        for (const auto &use : loop) { visit(); used |= use.edge == id; }
      };
      scan(f.outer); for (const auto &hole : f.holes) scan(hole);
      if (used) { if (owner != -1) return false; owner = side; }
    }
    if (owner == -1) return false;
    const Surface &s = *cylinders[owner];
    if (c.u != s.u || c.v != s.v ||
        !detail::generator_section_identity(line, c, s, cylinders, visit, &generators))
    {
      return false;
    }
    if (common_plane) {
      visit(); Curve point; point.origin = c.origin;
      const auto same = detail::exact::line_plane_sign(*common_plane,point,0);
      if (!same || *same) return false;
      Surface directions = *common_plane;
      directions.origin = {};
      for (const Vec3 axis : {c.u, c.v}) {
        visit();
        if (detail::exact::line_plane_sign(directions, {0, CurveKind::Line, axis}, 0) != 0) {
          return false;
        }
      }
    }
    else {
      Surface plane; plane.origin = c.origin; plane.u = c.u; plane.v = c.v;
      common_plane = plane;
    }
    observed[owner] = true;
  }
  // The original radial sections in one transverse plane meet the same
  // verified generator. The caller checks the line/plane root and both
  // original parameter estimates before joining the events.
  return observed[0] && observed[1];
}
double join_generator_borders(const Model &source,const Curve &line,
    const SurfaceIntersection &generators,std::array<Id,2> faces,IntersectionEvent &first,const IntersectionEvent &second,double tolerance,
    size_t max_visits,size_t &visits)
{
  auto visit = [&]() {
    if (visits == max_visits) throw Failure{BoundaryPlaneStatus::Limit,"Generator border identity work exceeded"};
    ++visits;
  };
  auto fail = [] { throw Failure{BoundaryPlaneStatus::Unresolved,"Generator borders lack one certified intersection root"}; };
  if (first.vertex && second.vertex && first.vertex != second.vertex) fail();
  const std::array<const IntersectionEvent *,2> originals{&first,&second};
  std::map<Id,double> parameters;
  for (const auto *event : originals) for (const auto &a : event->attachments) {
    visit(); const auto [it,inserted] = parameters.emplace(a.edge,a.parameter);
    if (!inserted && it->second != a.parameter) fail();
  }
  std::optional<double> root;
  bool exact_points = true;
  for (const auto &[id,t] : parameters) {
    visit(); (void)t;
    const Curve &c = *curve(source,edge(source,id)->curve);
    if (c.kind != CurveKind::Conic) continue;
    Surface plane; plane.origin = c.origin; plane.u = c.u; plane.v = c.v;
    const auto isolated = detail::isolate_line_plane_root(plane,line,visit);
    if (!isolated) continue;
    const long double width = (long double)isolated->upper-isolated->lower;
    const long double extent = width*std::hypot(line.u.x,line.u.y,line.u.z);
    if (!std::isfinite(extent) || extent > tolerance) fail();
    root = isolated->parameter; break;
  }
  if (!root) fail();
  const Vec3 point = evaluate(line,*root);
  if (!finite(point) || length(point-first.position) > tolerance || length(point-second.position) > tolerance) fail();

  const Face &flat = *face(source, faces[0]);
  if (parameters.size() == 2 && !first.vertex && !second.vertex &&
      surface(source, flat.surface)->kind == SurfaceKind::Plane)
  {
    const auto &a = *parameters.begin();
    const auto &b = *parameters.rbegin();
    const bool first_line = curve(source, edge(source, a.first)->curve)->kind == CurveKind::Line;
    const auto &[rim, rim_t] = first_line ? a : b;
    const auto &[conic, conic_t] = first_line ? b : a;
    const auto owns_rim = [&](const auto &loop) {
      return std::ranges::any_of(loop, [&](const Coedge &use) {
        visit();
        return use.edge == rim;
      });
    };
    if (owns_rim(flat.outer) || std::ranges::any_of(flat.holes, owns_rim)) {
      // The planar border and the curved cap reach the same transverse
      // root on the original rim. Preserve the key used by the planar cuts.
      size_t work = max_visits - visits;
      auto contacts = detail::saved_planar_rim_conic_contacts(source, rim, conic, {tolerance}, work);
      visits = max_visits - work;
      if (contacts) {
        for (IntersectionEvent &contact : *contacts) {
          visit();
          const auto &proof = *contact.attachments.front().rounded_line_conic;
          if (proof.parameter == conic_t && proof.line_lower <= rim_t && rim_t <= proof.line_upper &&
              length(contact.position - point) <= tolerance / 16)
          {
            first.position = contact.position;
            first.attachments = std::move(contact.attachments);
            return *root;
          }
        }
      }
    }
  }
  for (int axis = 0; axis < 3; ++axis) {
    visit(); const auto exact = detail::exact::product_sum_sign({{line.origin[axis]},
        {line.u[axis],*root},{-point[axis]}});
    if (!exact) fail();
    exact_points &= *exact == 0;
  }
  for (const auto *event : originals) if (event->vertex) {
    visit(); if (vertex(source,event->vertex)->position != point) fail();
  }
  for (const auto &[id,t] : parameters) {
    visit(); const Edge &e = *edge(source,id); const Curve &c = *curve(source,e.curve);
    const Vec3 evaluated = evaluate(c,t);
    if (t < std::min(e.start,e.end) || t > std::max(e.start,e.end) ||
        !finite(evaluated) || length(evaluated-point) > tolerance) fail();
    if (c.kind == CurveKind::Line) {
      for (int axis = 0; axis < 3; ++axis) {
        visit(); const auto exact = detail::exact::product_sum_sign({{c.origin[axis]},{c.u[axis],t},{-point[axis]}});
        if (!exact || *exact) fail();
      }
    }
    else if (c.kind == CurveKind::Conic) {
      if (std::abs(t) > 1000000 || std::abs(e.end-e.start) > 2*std::numbers::pi) fail();
      Surface plane; plane.origin = c.origin; plane.u = c.u; plane.v = c.v;
      const auto zero = detail::exact::line_plane_value(plane,line,0);
      const auto one = detail::exact::line_plane_value(plane,line,1);
      if (!zero || !one) fail();
      auto slope = *one;
      if (!detail::exact::accumulate_scaled(slope,*zero,-1)) fail();
      if (!slope.back()) {
        // A second conic can lie in the section plane. Its original trim
        // must reach the very same point proved by the transverse border.
        const auto jet = detail::native_endpoint_jet(c,t,1);
        const detail::NativeEndpointJet represented{point, {}, {}, {}};
        if (zero->back() || !jet || !detail::same_jet_point(*jet, represented)) fail();
        continue;
      }
      const auto exact = detail::exact::line_plane_sign(plane,line,*root);
      const double scale = std::max(length(c.u),length(c.v));
      if (!exact || !(scale > 0) || !std::isfinite(scale)) fail();
      exact_points &= *exact == 0;
      Surface radial = plane; radial.kind = SurfaceKind::Cylinder;
      radial.w = cross(c.u/scale,c.v/scale);
      for (int work = 0; work < 32; ++work) visit();
      const auto on_ellipse = point_quadric_sign(point,radial);
      if (!on_ellipse) fail();
      exact_points &= *on_ellipse == 0;
    }
    else fail();
  }
  // A rounded parameter/Cartesian point is allowed only after the original
  // two-support branch and a common transverse cap Plane establish ONE root.
  // Nearby planes/independent carriers cannot use the isolated estimate as proof.
  if (!exact_points && !cylinder_cap_branch_identity(source,faces,line,generators,parameters,visit)) fail();
  first.position = point;
  if (!first.vertex) first.vertex = second.vertex;
  first.attachments.clear();
  for (const auto &[id,t] : parameters) first.attachments.push_back({id,t});
  return *root;
}

struct SavedGeneratorRim {
  Id edge;
  std::array<double, 2> interval;
};

bool generator_outside_axial_chart(const Curve &line,
                                   double parameter,
                                   const Surface &cylinder,
                                   const SurfaceDomain &chart)
{
  // The first two frame vectors span the radial plane. Its signed height,
  // divided by the height of the axial vector, is the exact axial coordinate.
  const Surface radial{0, SurfaceKind::Plane, cylinder.origin, cylinder.u, cylinder.v};
  const Curve axial{0, CurveKind::Line, cylinder.origin, cylinder.w};
  const auto height = detail::exact::line_plane_value(radial, line, parameter);
  const auto scale = detail::exact::line_plane_value(radial, axial, 1);
  if (!height || !scale || scale->back() == 0) {
    return false;
  }
  auto side = [&](double bound) {
    auto difference = *height;
    if (!detail::exact::accumulate_scaled(difference, *scale, -bound) ||
        difference.back() == 0)
    {
      return 0;
    }
    return (difference.back() > 0) == (scale->back() > 0) ? 1 : -1;
  };
  // Account for the verified chart's boundary roundoff as well.
  const double margin = 256 * std::numeric_limits<double>::epsilon() *
                        std::max({1., std::abs(chart.min[1]), std::abs(chart.max[1])});
  return side(chart.min[1] - margin) < 0 || side(chart.max[1] + margin) > 0;
}

void clip_generator_material(const Model &source,std::array<Id,2> faces,
    std::vector<IntersectionEvent> events,const SurfaceIntersection &support,
    BoundaryPlaneOptions options,size_t max_segments,PlanarCylinderGeneratorSections &result,
    std::span<const std::vector<SavedGeneratorRim>> native_branches = {},
    const SurfaceDomain *wall_chart = nullptr)
{
    std::string error;
    if (options.max_junction_visits > 16777216)
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid generator border identity policy"};
    size_t &proof_visits = result.junction_visits;
    const auto visit = [&]() {
      if (proof_visits == options.max_junction_visits) {
        throw Failure{BoundaryPlaneStatus::Limit, "Saved generator trim work exhausted"};
      }
      ++proof_visits;
    };
    std::map<Id,size_t> vertices;
    for (auto &event : events) {
      if (event.vertex) {
        if (length(event.position-vertex(source,event.vertex)->position) > options.tolerance.distance)
          throw Failure{BoundaryPlaneStatus::Unresolved,"Generator event disagrees with native endpoint"};
        if (vertices.contains(event.vertex)) {
          auto &canonical = result.events[vertices.at(event.vertex)];
          if (length(event.position-canonical.position) > options.tolerance.distance)
            throw Failure{BoundaryPlaneStatus::Unresolved,"Shared generator endpoint positions disagree"};
          canonical.attachments.insert(canonical.attachments.end(),event.attachments.begin(),event.attachments.end());
          continue;
        }
        vertices.emplace(event.vertex,result.events.size());
      }
      event.id = Id(result.events.size()+1); result.events.push_back(std::move(event));
    }
    struct Endpoint { double parameter; Id event; };
    const int branches = int(support.curves.size());
    std::vector<std::vector<Endpoint>> ordered(branches);
    std::vector<long double> squared(branches);
    for (int branch = 0; branch < branches; ++branch) {
      const auto &line = support.curves[branch];
      squared[branch] = (long double)line.u.x*line.u.x+(long double)line.u.y*line.u.y+(long double)line.u.z*line.u.z;
      if (!(squared[branch] > 0) || !std::isfinite(squared[branch]))
        throw Failure{BoundaryPlaneStatus::Unresolved,"Generator direction exceeded numeric range"};
    }
    for (const auto &event : result.events) {
      int owner = -1; double parameter = 0;
      for (int branch = 0; branch < branches; ++branch) {
        const auto &line = support.curves[branch];
        long double numerator = 0;
        for (int axis = 0; axis < 3; ++axis)
          numerator += ((long double)event.position[axis]-line.origin[axis])*line.u[axis];
        const double t = double(numerator/squared[branch]); const Vec3 p = evaluate(line,t);
        const double scale = std::max({std::hypot(event.position.x,event.position.y,event.position.z),
                                      std::hypot(line.origin.x,line.origin.y,line.origin.z),
                                      std::hypot(p.x,p.y,p.z)});
        const double allowance = options.tolerance.distance+4096*std::numeric_limits<double>::epsilon()*scale;
        if (!std::isfinite(t) || !finite(p) || !std::isfinite(allowance))
          throw Failure{BoundaryPlaneStatus::Unresolved,"Generator event projection exceeded numeric range"};
        if (length(p-event.position) <= allowance) {
          if (owner != -1) throw Failure{BoundaryPlaneStatus::Unresolved,"Generator event branch ownership is ambiguous"};
          owner = branch; parameter = t;
        }
      }
      if (owner == -1) throw Failure{BoundaryPlaneStatus::Unresolved,"Border event lies on neither generator"};
      if (event.vertex && !native_branches.empty() && !native_branches[owner].empty()) {
        visit();
        const auto &line = support.curves[owner];
        const Edge carrier{0, 0, {}, -std::numeric_limits<double>::max(),
                                     std::numeric_limits<double>::max()};
        const auto exact = detail::exact_line_point_parameter(
            line, carrier, event.position, options.tolerance.distance);
        if (exact && !exact->rounded) {
          parameter = exact->parameter;
        }
      }
      ordered[owner].push_back({parameter,event.id});
    }
    std::map<Id,Id> aliases;
    for (int branch = 0; branch < branches; ++branch) {
      auto &ends = ordered[branch];
      std::sort(ends.begin(),ends.end(),[](const auto &a,const auto &b) { return a.parameter < b.parameter; });
      std::vector<Endpoint> kept;
      for (const auto &end : ends) {
        if (!kept.empty()) {
          auto &last = kept.back();
          const long double band = 8*options.tolerance.distance/std::sqrt(squared[branch])+
              512*std::numeric_limits<double>::epsilon()*std::max(std::abs(last.parameter),std::abs(end.parameter));
          if ((long double)end.parameter-last.parameter <= band) {
            if (!options.max_junction_visits)
              throw Failure{BoundaryPlaneStatus::Unresolved,"Generator border identity proof is disabled"};
            last.parameter = join_generator_borders(source,support.curves[branch],support,faces,result.events[last.event-1],
                result.events[end.event-1],options.tolerance.distance,options.max_junction_visits,proof_visits);
            aliases.emplace(end.event,last.event); continue;
          }
        }
        kept.push_back(end);
      }
      ends = std::move(kept);
    }
    std::map<Id,Id> event_ids;
    std::vector<IntersectionEvent> unique;
    for (auto &event : result.events) if (!aliases.contains(event.id)) {
      event_ids.emplace(event.id,Id(unique.size()+1)); event.id = Id(unique.size()+1);
      unique.push_back(std::move(event));
    }
    result.events = std::move(unique);
    for (auto &ends : ordered) for (auto &end : ends) end.event = event_ids.at(end.event);
    size_t intervals = 0;
    for (int branch = 0; branch < branches; ++branch) {
      auto &ends = ordered[branch];
      std::sort(ends.begin(),ends.end(),[](const auto &a,const auto &b) { return a.parameter < b.parameter; });
      if (ends.size() == 1) throw Failure{BoundaryPlaneStatus::Unresolved,"Isolated generator border contact is unresolved"};
      const size_t count = ends.empty() ? 0 : ends.size()-1;
      if (count > max_segments-intervals) throw Failure{BoundaryPlaneStatus::Limit,"Generator interval budget exceeded"};
      intervals += count;
      std::vector<Vec3> queries;
      const auto &line = support.curves[branch];
      for (size_t i = 1; i < ends.size(); ++i) {
        const double a = ends[i-1].parameter, b = ends[i].parameter, middle = a/2+b/2;
        const long double band = 8*options.tolerance.distance/std::sqrt(squared[branch])+
            512*std::numeric_limits<double>::epsilon()*std::max(std::abs(a),std::abs(b));
        if (!(middle > a && middle < b) || (long double)b-a <= band)
          throw Failure{BoundaryPlaneStatus::Unresolved,"Generator border ordering is unresolved"};
        const Vec3 query = evaluate(line,middle);
        if (!finite(query)) throw Failure{BoundaryPlaneStatus::Unresolved,"Generator interval query exceeded numeric range"};
        queries.push_back(query);
      }
      const auto first = classify_face_trim_points(source,faces[0],queries,
          {options.tolerance.distance,options.tolerance.angle},&error);
      const auto second = classify_face_trim_points(source,faces[1],queries,
          {options.tolerance.distance,options.tolerance.angle},&error);
      if (!first || !second) throw Failure{BoundaryPlaneStatus::Unresolved,error};
      CylinderGeneratorSection section; section.curve = line;
      const auto *cylinder = wall_chart ? surface(source, face(source, faces[1])->surface) : nullptr;
      const auto rims = native_branches.empty() ? std::span<const SavedGeneratorRim>() :
                                                std::span<const SavedGeneratorRim>(native_branches[branch]);
      for (size_t i = 0; i < queries.size(); ++i) {
        const auto a = (*first)[i], b = (*second)[i];
        const auto &start = ends[i], &end = ends[i+1];
        if (!rims.empty() && a == PointClassification::Outside) {
          continue;
        }
        Id source_edge = 0;
        for (const auto &rim : rims) {
          visit();
          if (rim.interval[0] <= start.parameter && end.parameter <= rim.interval[1]) {
            if (source_edge) {
              throw Failure{BoundaryPlaneStatus::Unresolved, "Generator interval has overlapping source rims"};
            }
            source_edge = rim.edge;
          }
        }
        if (!source_edge && !rims.empty()) {
          if (b == PointClassification::Outside) {
            continue;
          }
          if (b == PointClassification::Uncertain) {
            visit();
            if (generator_outside_axial_chart(
                    line, std::midpoint(start.parameter, end.parameter), *cylinder, *wall_chart))
            {
              continue;
            }
          }
        }
        // The complete finite interval of an exact original wall edge is
        // already known to be boundary material, even at a chart seam.
        if (a == PointClassification::Uncertain || a == PointClassification::Boundary ||
            (!source_edge && (b == PointClassification::Uncertain || b == PointClassification::Boundary)))
          throw Failure{BoundaryPlaneStatus::Unresolved,"Generator interval material is unresolved"};
        if (a != PointClassification::Inside || (b != PointClassification::Inside && !source_edge)) {
          continue;
        }
        PlanarSectionSegment span{start.parameter,end.parameter,start.event,end.event,source_edge};
        if (source_edge) {
          const auto &rim = *edge(source, source_edge);
          const auto &original = *curve(source, rim.curve);
          for (auto [id, parameter] : {std::pair{start.event, &span.start},
                                       std::pair{end.event, &span.end}})
          {
            visit();
            auto &event = result.events[id - 1];
            const auto native = detail::exact_line_point_parameter(
                original, rim, event.position, options.tolerance.distance);
            if (!native) {
              // Conic evaluation can round the Cartesian point off an exact
              // generator. Reuse the same isolated line/conic root as the
              // opposing face, with its finite bounds on both carriers.
              if (!event.vertex && event.attachments.size() == 1) {
                const auto &hit = event.attachments.front();
                size_t remaining = options.max_junction_visits - proof_visits;
                auto contacts = detail::saved_planar_rim_conic_contacts(
                    source, rim.id, hit.edge, options.tolerance, remaining);
                proof_visits = options.max_junction_visits - remaining;
                if (contacts) {
                  const auto found = std::ranges::find_if(*contacts, [&](const auto &contact) {
                    const auto &proof = *contact.attachments.front().rounded_line_conic;
                    return proof.conic_lower <= hit.parameter && hit.parameter <= proof.conic_upper &&
                           length(contact.position - event.position) <= options.tolerance.distance / 16;
                  });
                  if (found != contacts->end()) {
                    event.position = found->position;
                    event.attachments = std::move(found->attachments);
                    *parameter = event.attachments.front().parameter;
                    continue;
                  }
                }
              }
              throw Failure{BoundaryPlaneStatus::Unresolved,
                            "Generator interval endpoint is off its native rim"};
            }
            *parameter = native->parameter;
            if (native->rounded) {
              // The exact world point can need one rounded parameter on the
              // existing line. Preserve its witness through graph assembly.
              auto existing = std::ranges::find_if(event.attachments, [&](const auto &attachment) {
                visit();
                return attachment.edge == source_edge;
              });
              if (existing == event.attachments.end()) {
                event.attachments.push_back({source_edge, native->parameter, true});
              }
              else if (existing->parameter != native->parameter) {
                throw Failure{BoundaryPlaneStatus::Unresolved, "Generator rim endpoint parameters disagree"};
              }
              else {
                existing->rounded_line_point = true;
              }
            }
          }
          if (span.start == span.end) {
            throw Failure{BoundaryPlaneStatus::Unresolved, "Saved generator interval collapsed in its native parameters"};
          }
        }
        section.segments.push_back(span);
      }
      result.sections.push_back(std::move(section));
    }

}

std::vector<IntersectionEvent> tangent_generator_borders(const Model &source,
                                                         const Face &flat,
                                                         const Surface &plane,
                                                         const Face &curved,
                                                         const Surface &cylinder,
                                                         const SurfaceDomain &chart,
                                                         const Curve &line,
                                                         const BoundaryPlaneOptions &options,
                                                         size_t &visits,
                                                         size_t &conic_visits)
{
  using namespace detail::exact;
  const auto fail = [] {
    throw Failure{BoundaryPlaneStatus::Unresolved,
                  "Tangent generator lacks an exact bounded border proof"};
  };
  const auto visit = [&]() {
    if (visits == options.max_junction_visits) {
      throw Failure{BoundaryPlaneStatus::Limit, "Tangent generator border budget exceeded"};
    }
    ++visits;
  };
  constexpr double quarter = std::numbers::pi / 2;
  constexpr double period = 4 * quarter;
  // A conservatively padded chart may extend just beyond the last native
  // phase. Its next possible quarter-turn root is still outside this range.
  constexpr double next_phase = period + quarter;
  if (chart.min[0] <= -next_phase || chart.max[0] >= next_phase ||
      !(chart.min[0] < chart.max[0] && chart.max[0] - chart.min[0] < period))
  {
    fail();
  }
  const detail::NativeEndpointJet generator_point{line.origin, {}, {}, {}};
  const Curve radial{0, CurveKind::Conic, cylinder.origin, cylinder.u, cylinder.v};
  std::optional<double> angle;
  bool cardinal = false;
  for (int phase = -4; phase <= 4; ++phase) {
    visit();
    const double parameter = phase * quarter;
    const auto jet = detail::native_endpoint_jet(radial, parameter, 1);
    if (!jet || !detail::same_jet_point(*jet, generator_point)) {
      continue;
    }
    cardinal = true;
    if (chart.min[0] <= parameter && parameter <= chart.max[0]) {
      if (angle || parameter == chart.min[0] || parameter == chart.max[0]) {
        fail();  // The generator can be a shared chart border.
      }
      angle = parameter;
    }
  }
  if (!cardinal || line.u != cylinder.w || line_plane_sign(plane, line, 0) != 0 ||
      line_plane_sign(plane, line, 1) != 0)
  {
    fail();
  }
  if (!angle) {
    return {};
  }

  // Intersect the cap's border with a plane transverse to it. On the wall,
  // isolate the same generator directly in its original angular chart.
  Surface meridian;
  meridian.origin = cylinder.origin;
  meridian.u = cylinder.w;
  meridian.v = line.origin - cylinder.origin;
  const auto projection = detail::planar_projection(plane);
  const auto center_side = line_plane_sign(plane, {0, CurveKind::Line, cylinder.origin}, 0);
  if (!projection || !detail::planar_projection(meridian) ||
      !center_side || !*center_side ||
      line_plane_sign(meridian, line, 0) != 0 || line_plane_sign(meridian, line, 1) != 0)
  {
    fail();
  }
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  std::vector<IntersectionEvent> events;
  const auto append = [&](const Edge &edge, const Curve &curve, double t, const Curve *map) {
    visit();
    const Vec3 position = evaluate(curve, t);
    const Id vertex_id = t == edge.start ? edge.vertices[0] :
                         t == edge.end   ? edge.vertices[1] :
                                           0;
    if (curve.kind == CurveKind::Conic) {
      const auto jet = detail::native_endpoint_jet(curve, t, 1);
      const detail::NativeEndpointJet represented{position, {}, {}, {}};
      if (!jet || !detail::same_jet_point(*jet, represented)) fail();
    }
    else if (!detail::exact_curve_point(curve, t, position, visit)) {
      fail();
    }
    bool stored_rim = false;
    if (map) {
      bool exact_lift = true;
      const auto offset = detail::cylinder_rim_translation(curve, *map, cylinder);
      for (int i = 0; i < 3; ++i) {
        auto residual = product_sum({{line.origin[i]},
                                     {line.u[i], map->origin.y},
                                     {line.u[i], map->u.y, t},
                                     {-position[i]}});
        if (!residual) fail();
        if (residual->back() == 0) continue;
        exact_lift = false;
        if (!offset || !accumulate_scaled(*residual, (*offset)[i], -1) ||
            residual->back() != 0)
          fail();
      }
      if (!exact_lift) {
        // The original conic and its verified cylinder map can have slightly
        // different centers after an affine edit. Keep the original rim point
        // so the adjacent planar face names the same native attachment.
        stored_rim = length(evaluate(line, evaluate(*map, t).y) - position) <=
                     options.tolerance.distance / 16;
        if (!stored_rim) fail();
      }
    }
    const Curve point{0, CurveKind::Line, position};
    if (!finite(position) || line_plane_sign(plane, point, 0) != 0 ||
        (!stored_rim && line_plane_sign(meridian, point, 0) != 0) ||
        (vertex_id && vertex(source, vertex_id)->position != position))
    {
      fail();
    }
    if (events.size() == options.max_events) {
      throw Failure{BoundaryPlaneStatus::Limit, "Tangent generator event budget exceeded"};
    }
    events.push_back({0, position, {{edge.id, t}}, vertex_id});
  };
  const auto linear_root = [&](const Surface &cutter, const Curve &curve,
                               const Edge &edge) -> std::optional<detail::LinePlaneRoot> {
    const auto first = line_plane_sign(cutter, curve, edge.start);
    const auto last = line_plane_sign(cutter, curve, edge.end);
    if (!first || !last || (!*first && !*last)) fail();
    if (*first && *first == *last) return {};
    const auto root = detail::isolate_line_plane_root(cutter, curve, visit);
    if (!root) fail();
    return root;
  };
  Surface chart_meridian;
  chart_meridian.origin.x = *angle;
  chart_meridian.u.y = chart_meridian.v.z = 1;
  size_t edge_count = 0;
  const auto collect = [&](const std::vector<Coedge> &loop, bool wall) {
    for (const Coedge &use : loop) {
      visit();
      if (edge_count == options.max_edges) {
        throw Failure{BoundaryPlaneStatus::Limit, "Tangent generator edge budget exceeded"};
      }
      ++edge_count;
      const Edge &edge = *edges.at(use.edge);
      const Curve &curve = *curves.at(edge.curve);
      if (wall) {
        const auto &map = use.parameter_curve;
        if (!map || map->kind != CurveKind::Line) fail();
        if (const auto root = linear_root(chart_meridian, *map, edge)) {
          if (root->lower != root->upper) fail();
          append(edge, curve, root->parameter, map.get());
        }
        continue;
      }

      Curve projected;
      if ((curve.kind != CurveKind::Line && curve.kind != CurveKind::Conic) ||
          !detail::project_planar_arc(curve, plane, *projection, projected, visits,
                                      options.max_junction_visits))
      {
        fail();
      }
      if (curve.kind == CurveKind::Line) {
        if (const auto root = linear_root(meridian, curve, edge)) {
          if (root->lower == root->upper) {
            append(edge, curve, root->parameter, nullptr);
          }
          else {
            visit();
            // Prove the very same root on the other incident face's
            // quadric. Identical source inputs give both queries one key.
            const auto contact = detail::line_quadric_tangency(curve, edge, cylinder, &meridian);
            if (!contact || !cylinder.id || contact->parameter < root->lower ||
                contact->parameter > root->upper ||
                line_plane_sign(plane, curve, 0) != 0 ||
                line_plane_sign(plane, curve, 1) != 0 ||
                length(contact->position - evaluate(curve, contact->parameter)) >
                    options.tolerance.distance / 16)
            {
              fail();
            }
            if (events.size() == options.max_events) {
              throw Failure{BoundaryPlaneStatus::Limit, "Tangent generator event budget exceeded"};
            }
            EdgeIntersectionParameter hit{edge.id, contact->parameter};
            hit.tangent_quadric = cylinder.id;
            events.push_back({0, contact->position, {hit}, 0});
          }
        }
        continue;
      }
      size_t remaining = options.max_junction_visits - visits;
      if (remaining < 5) {
        throw Failure{BoundaryPlaneStatus::Limit, "Tangent generator border budget exceeded"};
      }
      const auto contacts = detail::exact_conic_plane_contacts(curve, edge, meridian, remaining);
      visits = options.max_junction_visits - remaining;
      if (contacts) {
        for (const double t : *contacts) {
          append(edge, curve, t, nullptr);
        }
        continue;
      }

      // Exact coplanarity of the original rim was proved above. The only
      // common points of that plane and the meridian lie on this generator.
      // The bounded root owns the attachment even if its point rounds.
      remaining = options.max_conic_visits - conic_visits;
      const auto roots = detail::bounded_conic_plane_roots(
          curve, edge, meridian, options.tolerance.distance, remaining);
      conic_visits = options.max_conic_visits - remaining;
      if (!roots) {
        if (!remaining) {
          throw Failure{BoundaryPlaneStatus::Limit, "Tangent generator Conic budget exceeded"};
        }
        fail();
      }
      const double squared = dot(line.u, line.u);
      for (const auto &root : *roots) {
        visit();
        const Vec3 point = evaluate(curve, root.parameter);
        const double parameter = dot(point - line.origin, line.u) / squared;
        if (!finite(point) || !std::isfinite(parameter) ||
            !(length(point - evaluate(line, parameter)) <= options.tolerance.distance / 16))
        {
          fail();
        }
        if (events.size() == options.max_events) {
          throw Failure{BoundaryPlaneStatus::Limit, "Tangent generator event budget exceeded"};
        }
        events.push_back({0, point, {{edge.id, root.parameter}}, 0});
      }
    }
  };
  for (const bool wall : {false, true}) {
    const Face &face = wall ? curved : flat;
    collect(face.outer, wall);
    for (const auto &hole : face.holes) {
      collect(hole, wall);
    }
  }
  return events;
}

}  // namespace

static bool saved_planar_rim_endpoint_axis(const Model &source,
                                          const std::array<const Surface *, 2> &planes,
                                          const IntersectionEvent &event,
                                          int axis,
                                          const std::function<void()> &visit)
{
  using namespace detail::exact;
  if (!event.vertex || vertex(source, event.vertex)->position != event.position) {
    return false;
  }
  const auto contains = [&](const Surface &plane, const Surface &other) {
    visit();
    Surface vectors = plane;
    vectors.origin = {};
    return line_plane_sign(plane, {0, CurveKind::Line, other.origin}, 0) == 0 &&
           line_plane_sign(vectors, {0, CurveKind::Line, other.u}, 0) == 0 &&
           line_plane_sign(vectors, {0, CurveKind::Line, other.v}, 0) == 0;
  };
  for (const auto &hit : event.attachments) {
    visit();
    const Edge &border = *edge(source, hit.edge);
    const Curve &line = *curve(source, border.curve);
    if (line.kind != CurveKind::Line || line.u[axis] == 0 ||
        !((hit.parameter == border.start && event.vertex == border.vertices[0]) ||
          (hit.parameter == border.end && event.vertex == border.vertices[1])) ||
        !detail::exact_curve_point(line, hit.parameter, event.position, visit))
    {
      continue;
    }
    std::array<bool, 2> matched{};
    bool proved = true;
    for (const Face &owner : source.faces) {
      visit();
      const auto inspect = [&](const auto &loop) {
        for (const Coedge &use : loop) {
          visit();
          if (use.edge != hit.edge) {
            continue;
          }
          const Surface &support = *surface(source, owner.surface);
          const auto &map = use.parameter_curve;
          if (support.kind != SurfaceKind::Plane || !map || map->kind != CurveKind::Line) {
            return false;
          }
          const int side = contains(*planes[0], support) ? 0 :
                           contains(*planes[1], support) ? 1 : -1;
          if (side < 0 || matched[side]) {
            return false;
          }
          // The two authored lifts may round differently transverse to
          // their section. Require their directions and the coordinate
          // used for ordering to agree with the stored Line exactly.
          for (int i = 0; i < 3; ++i) {
            visit();
            if (product_sum_sign({{support.u[i], map->u.x},
                                   {support.v[i], map->u.y}, {-line.u[i]}}) != 0)
            {
              return false;
            }
          }
          if (product_sum_sign({{support.origin[axis]},
                                 {support.u[axis], map->origin.x},
                                 {support.v[axis], map->origin.y}, {-line.origin[axis]}}) != 0)
          {
            return false;
          }
          matched[side] = true;
        }
        return true;
      };
      if (!inspect(owner.outer) || !std::all_of(owner.holes.begin(), owner.holes.end(), inspect)) {
        proved = false;
        break;
      }
    }
    if (proved && matched[0] && matched[1]) {
      return true;
    }
  }
  return false;
}

bool detail::midpoint_between_exact_boundary_roots(const Model &source,
                                                  const Surface &first,
                                                  const Surface &second,
                                                  const Curve &section,
                                                  const IntersectionEvent &left,
                                                  const IntersectionEvent &right,
                                                  double middle,
                                                  const BoundaryPlaneOptions &options,
                                                  const std::function<void()> &visit)
{
  using namespace exact;
  const std::array planes{&first, &second};
  const bool exact_section = std::all_of(planes.begin(), planes.end(), [&](const Surface *plane) {
    visit();
    return line_plane_sign(*plane, section, 0) == 0 && line_plane_sign(*plane, section, 1) == 0;
  });
  const auto exact_end = [&](const IntersectionEvent &event) {
    visit();
    Curve point;
    point.origin = event.position;
    if (line_plane_sign(first, point, 0) != 0 || line_plane_sign(second, point, 0) != 0 ||
        (event.vertex && vertex(source, event.vertex)->position != event.position))
    {
      return false;
    }
    return std::any_of(event.attachments.begin(), event.attachments.end(), [&](const auto &hit) {
      visit();
      const Edge &border = *edge(source, hit.edge);
      return exact_curve_point(*curve(source, border.curve), hit.parameter, event.position, visit);
    });
  };
  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(section.u[i]) > std::abs(section.u[axis])) {
      axis = i;
    }
  }
  const int direction = section.u[axis] > 0 ? 1 : -1;
  const auto side = [&](double endpoint_coordinate) {
    visit();
    return product_sum_sign(
        {{section.origin[axis]}, {section.u[axis], middle}, {-endpoint_coordinate}});
  };
  size_t conic_work = std::min(options.max_conic_visits, size_t(4096));
  const auto on_side = [&](const IntersectionEvent &event, int sense) {
    if ((exact_section && exact_end(event)) ||
        saved_planar_rim_endpoint_axis(source, planes, event, axis, visit))
    {
      return side(event.position[axis]) == sense;
    }
    if (event.vertex || event.attachments.size() != 1) {
      return false;
    }
    const auto &attachment = event.attachments.front();
    const Edge &rim = *edge(source, attachment.edge);
    const Curve &conic = *curve(source, rim.curve);
    if (conic.kind != CurveKind::Conic) {
      return false;
    }
    for (int owner = 0; owner < 2; ++owner) {
      const Surface &support = *planes[owner], &cutter = *planes[1 - owner];
      const auto on_plane = [&](Vec3 direction) {
        visit();
        const Curve check{0, CurveKind::Line, conic.origin, direction};
        return line_plane_sign(support, check, 0) == 0 &&
               line_plane_sign(support, check, 1) == 0;
      };
      if (!on_plane(conic.u) || !on_plane(conic.v)) {
        continue;
      }
      const size_t before = conic_work;
      const auto roots = bounded_conic_plane_roots(
          conic, rim, cutter, options.tolerance.distance, conic_work);
      for (size_t remaining = conic_work; remaining < before; ++remaining) {
        visit();
      }
      if (!roots) {
        return false;
      }
      Model lookup;
      lookup.curves.push_back(conic);
      const auto original = intersect_edge_plane(lookup, rim, cutter, options.tolerance, nullptr, true);
      if (!original || original->state != EdgePlaneState::Points || original->tangent ||
          original->parameters.size() != roots->size())
      {
        return false;
      }
      const auto match = std::find(
          original->parameters.begin(), original->parameters.end(), attachment.parameter);
      if (match == original->parameters.end()) {
        return false;
      }
      // Both solves enumerate every transverse root in original trim order.
      // Use the matching ordinal and certify its entire world enclosure.
      const auto &root = (*roots)[size_t(match - original->parameters.begin())];
      const auto box = bound_curve(conic, root.lower, root.upper);
      return box && side(sense > 0 ? box->max[axis] : box->min[axis]) == sense;
    }
    return false;
  };
  return on_side(left, direction) && on_side(right, -direction);
}

PlanarCylinderGeneratorSections section_planar_cylinder_generators(
    const Model &source,Id flat_id,Id curved_id,SurfaceDomain cylinder_chart,BoundaryPlaneOptions options,size_t max_segments)
{
  PlanarCylinderGeneratorSections result;
  try {
    const auto *flat = face(source,flat_id), *curved = face(source,curved_id);
    const auto *plane = flat ? surface(source,flat->surface) : nullptr;
    const auto *cylinder = curved ? surface(source,curved->surface) : nullptr;
    if (!flat_id || flat_id == curved_id || !plane || plane->kind != SurfaceKind::Plane ||
        !cylinder || cylinder->kind != SurfaceKind::Cylinder || !max_segments || max_segments > 4096 ||
        !(options.tolerance.distance > 0) || !std::isfinite(options.tolerance.distance) ||
        !std::isfinite(options.tolerance.angle) || options.tolerance.angle < 0 ||
        options.tolerance.angle >= 1 || !options.max_edges || options.max_edges > 131072 ||
        !options.max_events || options.max_events > 1000000 ||
        options.max_spline_visits > 1048576 || options.max_spline_coefficient_updates > 16777216 ||
        options.max_conic_visits > 1048576 || options.max_junction_visits > 16777216)
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid bounded cylinder generator request"};
    std::string error;
    const auto support = intersect_plane_cylinder_generators(*plane,*cylinder,&error);
    if (!support) throw Failure{BoundaryPlaneStatus::Unresolved,error};
    std::vector<IntersectionEvent> events;
    std::vector<std::vector<SavedGeneratorRim>> native_branches(support->curves.size());
    if (!support->tangent) {
      // A spline rim can also border a spline face cut by this cylinder. Use
      // the same original edge root so both incident sections share its split.
      auto border = detail::intersect_regular_quadric_boundaries(source, flat_id, *cylinder, options);
      result.conic_visits = border.conic_visits;
      if (border.status != BoundaryPlaneStatus::Resolved) throw Failure{border.status,border.message};
      auto other = intersect_face_boundaries_plane(source,std::array<Id,1>{curved_id},*plane,options);
      result.spline_visits = other.spline_visits;
      result.spline_coefficient_updates = other.spline_coefficient_updates;
      if (other.status != BoundaryPlaneStatus::Resolved) throw Failure{other.status,other.message};
      if (other.edges.size() > options.max_edges-border.edges.size() ||
          other.events.size() > options.max_events-border.events.size())
        throw Failure{BoundaryPlaneStatus::Limit,"Generator pair exceeded shared border budget"};
      if (!border.coincident_edges.empty())
        throw Failure{BoundaryPlaneStatus::Unresolved,"Generator section has coincident planar source borders"};
      const auto visit = [&]() {
        if (result.junction_visits == options.max_junction_visits) {
          throw Failure{BoundaryPlaneStatus::Limit, "Saved generator identity work exhausted"};
        }
        ++result.junction_visits;
      };
      const Edge carrier{0, 0, {}, -std::numeric_limits<double>::max(),
                                   std::numeric_limits<double>::max()};
      for (Id id : other.coincident_edges) {
        const auto &rim = *edge(source, id);
        const auto &original = *curve(source, rim.curve);
        const std::array points{vertex(source, rim.vertices[0])->position,
                                vertex(source, rim.vertices[1])->position};
        if (original.kind != CurveKind::Line || points[0] == points[1] ||
            point_quadric_sign(points[0], *cylinder) != 0 ||
            point_quadric_sign(points[1], *cylinder) != 0 ||
            !detail::exact_curve_point(original, rim.start, points[0], visit) ||
            !detail::exact_curve_point(original, rim.end, points[1], visit))
        {
          throw Failure{BoundaryPlaneStatus::Unresolved, "Saved generator endpoints need exact native incidence"};
        }
        bool matched = false;
        for (size_t branch = 0; branch < support->curves.size(); ++branch) {
          visit();
          const auto &line = support->curves[branch];
          const auto first = detail::exact_line_point_parameter(
              line, carrier, points[0], options.tolerance.distance);
          const auto last = detail::exact_line_point_parameter(
              line, carrier, points[1], options.tolerance.distance);
          if (first && last && !first->rounded && !last->rounded) {
            if (matched || first->parameter == last->parameter) {
              throw Failure{BoundaryPlaneStatus::Unresolved, "Saved generator branch identity is ambiguous"};
            }
            const auto [low, high] = std::minmax(first->parameter, last->parameter);
            native_branches[branch].push_back({id, {low, high}});
            matched = true;
          }
        }
        if (!matched) {
          throw Failure{BoundaryPlaneStatus::Unresolved, "Saved wall rim lacks an exact generator identity"};
        }
        if (options.max_events - border.events.size() - other.events.size() < 2) {
          throw Failure{BoundaryPlaneStatus::Limit, "Saved generator event budget exhausted"};
        }
        other.events.push_back({0, points[0], {{id, rim.start}}, rim.vertices[0]});
        other.events.push_back({0, points[1], {{id, rim.end}}, rim.vertices[1]});
      }
      for (const auto &side : {&border, &other}) {
        for (const auto &entry : side->edges) if (entry.intersection.tangent)
          throw Failure{BoundaryPlaneStatus::Unresolved,"Generator border tangency needs contact ownership"};
      }
      events = std::move(border.events);
      events.insert(events.end(),std::make_move_iterator(other.events.begin()),
                    std::make_move_iterator(other.events.end()));
    }
    // Require explicit verified maps and a resolved regular chart even for
    // analytic Line/Conic trims that the older classifier handles specially.
    std::vector<std::vector<Coedge>> loops{curved->outer};
    loops.insert(loops.end(),curved->holes.begin(),curved->holes.end());
    for (const auto &loop : loops) for (const auto &use : loop)
      if (!use.parameter_curve)
        throw Failure{BoundaryPlaneStatus::Unresolved,"Cylinder generator clipping requires every border UV map"};
    FaceRegionOptions region_options; region_options.orientation = curved->orientation;
    region_options.tolerance = options.tolerance.distance;
    const auto prepared = build_chart_regions(source,curved->surface,cylinder_chart,loops,region_options,&error);
    if (!prepared || prepared->faces.size() != 1)
      throw Failure{BoundaryPlaneStatus::Unresolved,"Cylinder generator trim chart is unresolved: "+error};
    // Validate both complete trim regions even when the supports are separated.
    for (Id id : {flat_id,curved_id})
      if (!classify_face_trim_points(source,id,{},
          {options.tolerance.distance,options.tolerance.angle},&error))
        throw Failure{BoundaryPlaneStatus::Unresolved,error};
    if (support->state == SurfaceIntersectionState::Separated) {
      if (!events.empty()) throw Failure{BoundaryPlaneStatus::Unresolved,"Separated generator supports disagree with borders"};
      result.status = BoundaryPlaneStatus::Resolved; return result;
    }
    if (support->state != SurfaceIntersectionState::Curves ||
        support->curves.size() != (support->tangent ? 1 : 2))
    {
      throw Failure{BoundaryPlaneStatus::Unresolved,"Generator clipping lacks resolved support Lines"};
    }
    if (support->tangent) {
      events = tangent_generator_borders(source, *flat, *plane, *curved, *cylinder,
                                         cylinder_chart, support->curves.front(), options,
                                         result.junction_visits, result.conic_visits);
    }
    clip_generator_material(source,{flat_id,curved_id},std::move(events),*support,
                            options,max_segments,result,native_branches,&cylinder_chart);
    result.status = BoundaryPlaneStatus::Resolved; return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &failure) { result.status = BoundaryPlaneStatus::Unresolved; result.message = failure.what(); }
  result.events.clear(); result.sections.clear(); return result;
}

PlanarCylinderGeneratorSections section_parallel_cylinder_faces(
    const Model &source,Id first,Id second,std::array<SurfaceDomain,2> charts,
    BoundaryPlaneOptions options,size_t max_segments)
{
  PlanarCylinderGeneratorSections result;
  try {
    const auto &t = options.tolerance;
    if (!first || first == second || !max_segments || max_segments > 4096 ||
        !(t.distance > 0) || !std::isfinite(t.distance) || !std::isfinite(t.angle) || t.angle < 0 || t.angle >= 1 ||
        !options.max_edges || options.max_edges > 131072 || !options.max_events || options.max_events > 1000000 ||
        options.max_spline_visits > 1048576 || options.max_spline_coefficient_updates > 16777216 ||
        options.max_junction_visits > 16777216 || options.max_conic_visits > 1048576)
      throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid bounded Cylinder pair policy"};
    std::string error;
    if (!validate_source(source,&error)) throw Failure{BoundaryPlaneStatus::InvalidInput,error};
    const std::array<Id,2> ids{first,second};
    std::array<const Surface *,2> supports{};
    const IdIndex<Edge> edges(source.edges);
    const IdIndex<Curve> curves(source.curves);
    bool spline_rim = false;
    for (size_t i = 0; i < 2; ++i) {
      const Face *f = face(source,ids[i]);
      const Surface *s = f ? surface(source,f->surface) : nullptr;
      if (!s || s->kind != SurfaceKind::Cylinder)
        throw Failure{BoundaryPlaneStatus::InvalidInput,"Bounded Cylinder pair needs two Cylinder faces"};
      for (int axis = 0; axis < 2; ++axis)
        if (!std::isfinite(charts[i].min[axis]) || !std::isfinite(charts[i].max[axis]) ||
            !std::isfinite(charts[i].max[axis]-charts[i].min[axis]) || charts[i].min[axis] >= charts[i].max[axis])
          throw Failure{BoundaryPlaneStatus::InvalidInput,"Invalid Cylinder pair trim chart"};
      if (charts[i].max[0]-charts[i].min[0] >= 2*std::numbers::pi-1e-10 ||
          std::max(std::abs(charts[i].min[0]),std::abs(charts[i].max[0])) > 1000000)
        throw Failure{BoundaryPlaneStatus::Unresolved,"Cylinder pair needs regular angular charts"};
      std::vector<std::vector<Coedge>> loops{f->outer};
      loops.insert(loops.end(),f->holes.begin(),f->holes.end());
      for (const auto &loop : loops) {
        for (const auto &use : loop) {
          if (!use.parameter_curve)
            throw Failure{BoundaryPlaneStatus::Unresolved,"Cylinder pair needs every border map"};
          spline_rim |= curves.at(edges.at(use.edge)->curve)->kind == CurveKind::BSpline;
        }
      }
      FaceRegionOptions policy; policy.orientation = f->orientation; policy.tolerance = t.distance;
      // A previous cut can leave loops meeting at a proved native vertex.
      // Apply the same material-walk validation as complete pair discovery.
      const FaceRegionRequest request{f->surface, loops, policy, charts[i], true, f->id};
      const auto prepared = build_face_regions_batch(source, std::span(&request, 1), &error);
      if (!prepared || prepared->faces.size() != 1)
        throw Failure{BoundaryPlaneStatus::Unresolved,"Cylinder pair trim preparation: "+error};
      if (!classify_face_trim_points(source,f->id,{}, {t.distance,t.angle},&error))
        throw Failure{BoundaryPlaneStatus::Unresolved,error};
      supports[i] = s;
    }
    auto support = intersect_parallel_cylinders(*supports[0],*supports[1],&error);
    if (support && support->state == SurfaceIntersectionState::Uncertain &&
        options.max_conic_visits)
    {
      if (auto generators = detail::parallel_affine_support_generators(
              *supports[0], *supports[1], {t.distance, options.max_conic_visits, 4},
              result.conic_visits, &error))
      {
        support = std::move(generators);
        options.max_conic_visits -= result.conic_visits;
      }
    }
    if (!support) throw Failure{BoundaryPlaneStatus::Unresolved,error};
    if (support->state == SurfaceIntersectionState::Separated) {
      result.status = BoundaryPlaneStatus::Resolved; return result;
    }
    if (support->state != SurfaceIntersectionState::Curves || support->tangent || (support->curves.size() != 2 && support->curves.size() != 4))
      throw Failure{BoundaryPlaneStatus::Unresolved,"Cylinder pair requires resolved transverse generators"};
    const auto plane = spline_rim ? std::nullopt :
                                    parallel_cylinder_radical_plane(*supports[0], *supports[1], &error);
    BoundaryPlaneIntersections border;
    if (plane) border = intersect_face_boundaries_plane(source,ids,*plane,options);
    else {
      // Use the original Cylinder equations when the auxiliary plane cannot
      // be represented exactly or another face pair needs the same spline
      // rim parameter for this crossing.
      border = detail::intersect_regular_quadric_boundaries(source, ids[0], *supports[1], options);
      result.conic_visits += border.conic_visits;
      if (border.status != BoundaryPlaneStatus::Resolved) throw Failure{border.status,border.message};
      if (border.edges.size() == options.max_edges)
        throw Failure{BoundaryPlaneStatus::Limit,"Cylinder border pair exhausted shared edge work"};
      BoundaryPlaneOptions remaining = options;
      remaining.max_edges -= border.edges.size();
      remaining.max_events = std::max(size_t(1),options.max_events-border.events.size());
      remaining.max_conic_visits -= border.conic_visits;
      remaining.max_spline_visits -= border.spline_visits;
      remaining.max_spline_coefficient_updates -= border.spline_coefficient_updates;
      auto other = detail::intersect_regular_quadric_boundaries(source, ids[1], *supports[0], remaining);
      result.conic_visits += other.conic_visits;
      if (other.status != BoundaryPlaneStatus::Resolved) throw Failure{other.status,other.message};
      if (other.events.size() > options.max_events-border.events.size())
        throw Failure{BoundaryPlaneStatus::Limit,"Cylinder border pair exceeded its shared event budget"};
      border.edges.insert(border.edges.end(),other.edges.begin(),other.edges.end());
      border.events.insert(border.events.end(),other.events.begin(),other.events.end());
      border.coincident_edges.insert(border.coincident_edges.end(),other.coincident_edges.begin(),other.coincident_edges.end());
      border.spline_visits += other.spline_visits;
      border.spline_coefficient_updates += other.spline_coefficient_updates;
      // Preserve native-edge order independently of the operand query order.
      std::sort(border.events.begin(),border.events.end(),[](const auto &a,const auto &b) {
        const auto &x = a.attachments.front(),&y = b.attachments.front();
        return std::pair{x.edge,x.parameter} < std::pair{y.edge,y.parameter};
      });
    }
    result.spline_visits = border.spline_visits;
    result.spline_coefficient_updates = border.spline_coefficient_updates;
    if (border.status != BoundaryPlaneStatus::Resolved) throw Failure{border.status,border.message};
    if (!border.coincident_edges.empty())
      throw Failure{BoundaryPlaneStatus::Unresolved,"Cylinder intersection has coincident source borders"};
    for (const auto &entry : border.edges) if (entry.intersection.tangent)
      throw Failure{BoundaryPlaneStatus::Unresolved,"Cylinder border contact needs tangent ownership"};
    clip_generator_material(source,ids,std::move(border.events),*support,options,max_segments,result);
    result.status = BoundaryPlaneStatus::Resolved; return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &failure) { result.status = BoundaryPlaneStatus::Unresolved; result.message = failure.what(); }
  result.events.clear(); result.sections.clear(); return result;
}
}  // namespace blender::solid
