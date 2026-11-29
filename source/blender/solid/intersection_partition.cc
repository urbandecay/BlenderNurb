/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "boundary_interface.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "exact_predicates.hh"
#include "generator_identity.hh"
#include "native_endpoint_jet.hh"

#include <algorithm>
#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>

namespace blender::solid {
PlanarCutCrossings reconcile_exact_cut_events(
    const IntersectionGraphResult &source,const IntersectionEvent &first,
    const IntersectionEvent &second,double tolerance,size_t max_visits)
{
  PlanarCutCrossings result;
  using Status = PlanarCutCrossings::Status;
  try {
    auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
    if (!(tolerance > 0) || !std::isfinite(tolerance) || !max_visits || max_visits > 16777216 ||
        !first.id || !second.id ||
        !finite(first.position) || !finite(second.position) ||
        first.attachments.size() < 2 || second.attachments.size() < 2 ||
        first.attachments.size() > 131072 || second.attachments.size() > 131072 || source.cuts.size() > 131072)
      throw std::runtime_error("Invalid exact cut-event join input");
    auto visit = [&]() {
      if (result.junction_visits == max_visits) {
        result.status = Status::Limit; throw std::runtime_error("Exact cut-event join visit budget exceeded");
      }
      ++result.junction_visits;
    };
    std::map<Id,const IntersectionCut *> allowed;
    for (const auto &cut : source.cuts) { visit();
      if (!allowed.emplace(cut.edge,&cut).second) throw std::runtime_error("Repeated cut edge in exact event join");
    }
    std::map<Id,double> parameters;
    std::optional<Id> common;
    std::optional<Id> common_line;
    std::optional<Id> line_anchor;
    std::array<bool,2> event_has_line{};
    std::set<Id> endpoint_vertices;
    std::array<std::set<Id>, 2> explicit_aliases;
    size_t event_index = 0;
    for (const auto *event : {&first,&second}) {
      std::set<Id> unique;
      std::set<Id> local_endpoints;
      for (const auto &attachment : event->attachments) {
        visit();
        if (attachment.rounded_line_point || attachment.rounded_spline_root)
          throw std::runtime_error("Exact cut-parameter join requires an unrounded attachment");
        if (!allowed.contains(attachment.edge) || !unique.insert(attachment.edge).second ||
            !std::isfinite(attachment.parameter)) throw std::runtime_error("Invalid exact event attachment");
        const auto [it,inserted] = parameters.emplace(attachment.edge,attachment.parameter);
        const Edge *e = edge(source.model,attachment.edge);
        const Curve *c = e ? curve(source.model,e->curve) : nullptr;
        if (!c || attachment.parameter < std::min(e->start,e->end) ||
            attachment.parameter > std::max(e->start,e->end))
          throw std::runtime_error("Exact event attachment leaves its native trim");
        if (attachment.parameter == e->start) local_endpoints.insert(e->vertices[0]);
        if (attachment.parameter == e->end) local_endpoints.insert(e->vertices[1]);
        if (c && c->kind == CurveKind::Line) {
          event_has_line[event_index] = true;
          if (!line_anchor || attachment.edge < *line_anchor) line_anchor = attachment.edge;
        }
        if (!inserted) {
          if (it->second != attachment.parameter) throw std::runtime_error("Shared cut parameters are not identical");
          common = attachment.edge;
          if (c && c->kind == CurveKind::Line) common_line = attachment.edge;
        }
      }
      if (event->vertex && !local_endpoints.contains(event->vertex))
        throw std::runtime_error("Exact event vertex lacks a native endpoint attachment");
      endpoint_vertices.insert(local_endpoints.begin(),local_endpoints.end());
      if (event->vertex && local_endpoints.size() > 1) {
        explicit_aliases[event_index] = std::move(local_endpoints);
      }
      ++event_index;
    }
    const bool has_aliases = endpoint_vertices.size() > 1;
    if (has_aliases) {
      // A neighboring event can reuse a previously proved alias. It cannot
      // introduce any more vertex identities through a rounded coordinate.
      if (first.position != second.position ||
          !std::ranges::any_of(explicit_aliases, [&](const auto &ids) {
            return ids == endpoint_vertices;
          }) ||
          !std::ranges::all_of(endpoint_vertices, [&](Id id) {
            visit();
            const Vertex *v = vertex(source.model, id);
            return v && v->position == first.position;
          }))
      {
        throw std::runtime_error("Exact event join cannot alias different native endpoint vertices");
      }
    }
    const Id endpoint = endpoint_vertices.empty() ? 0 : *endpoint_vertices.begin();
    if (!common) throw std::runtime_error("Cut events have no identical native attachment");
    // Interior discoveries each need a Line witness. A known native endpoint
    // can instead anchor a Line from either discovery. Prove every attached
    // curve at that point below; the shared attachment can be the Conic.
    const bool line_witness = (event_has_line[0] && event_has_line[1]) ||
        (endpoint && (event_has_line[0] || event_has_line[1]));
    const Id anchor = common_line ? *common_line : line_witness ? *line_anchor : *common;
    const Edge *shared = edge(source.model,anchor);
    const Curve *native = shared ? curve(source.model,shared->curve) : nullptr;
    if (!native || (native->kind != CurveKind::Line &&
        !(native->kind == CurveKind::Conic && parameters.at(anchor) == 0)))
      throw std::runtime_error("Shared cut lacks an exactly evaluable native parameter");
    const Vec3 point = evaluate(*native,parameters.at(anchor));
    const auto norm = [](Vec3 p) { return std::hypot(p.x,p.y,p.z); };
    if (!finite(point) || norm(point-first.position) > tolerance || norm(point-second.position) > tolerance)
      throw std::runtime_error("Exact cut witness disagrees with discovered positions");
    if (endpoint) {
      visit(); const Vertex *v = vertex(source.model,endpoint);
      if (!v || v->position != point)
        throw std::runtime_error("Exact cut witness disagrees with the existing endpoint");
    }
    auto endpoint_section = [&](Id conic_id,const Curve &conic) {
      if (!endpoint) return false;
      for (const auto &[id,t] : parameters) {
        visit(); const Edge *e = edge(source.model,id);
        const Curve *line = e ? curve(source.model,e->curve) : nullptr;
        if (!line || line->kind != CurveKind::Line ||
            !((t == e->start && e->vertices[0] == endpoint) ||
              (t == e->end && e->vertices[1] == endpoint))) continue;
        std::vector<const Surface *> cylinders;
        for (const auto &arc : allowed.at(id)->uses) {
          visit(); const Face *f = face(source.model,arc.face);
          const Surface *s = f ? surface(source.model,f->surface) : nullptr;
          if (s && s->kind == SurfaceKind::Cylinder) cylinders.push_back(s);
        }
        for (const auto &arc : allowed.at(conic_id)->uses) {
          visit(); const Face *f = face(source.model,arc.face);
          const Surface *s = f ? surface(source.model,f->surface) : nullptr;
          if (s && s->kind == SurfaceKind::Cylinder &&
              detail::generator_section_identity(*line,conic,*s,cylinders,visit)) return true;
        }
      }
      return false;
    };
    for (const auto &[id,t] : parameters) {
      visit(); const Edge *e = edge(source.model,id);
      const Curve *c = e ? curve(source.model,e->curve) : nullptr;
      if (!c || t < std::min(e->start,e->end) || t > std::max(e->start,e->end))
        throw std::runtime_error("Exact join requires native trimmed parameters");
      if (has_aliases && (t == e->start || t == e->end)) {
        const auto jet = detail::native_endpoint_jet(*c, t, 1);
        if (!jet || !detail::same_jet_point(*jet, {first.position, {}, {}, {}})) {
          throw std::runtime_error("Aliased endpoint requires its original exact curve point");
        }
      }
      if (c->kind == CurveKind::Conic && t != 0 && line_witness) {
        // The exact Line parameter identifies the spatial point. Check the
        // original Conic's plane and implicit ellipse at that point; its stored
        // angle remains a checked numerical correspondence, not an identity.
        const double scale = std::max(norm(c->u),norm(c->v));
        if (!(scale > 0) || !std::isfinite(scale) || std::abs(t) > 1000000 ||
            std::abs(e->end-e->start) > 2*std::numbers::pi)
          throw std::runtime_error("Conic witness exceeds its native angular range");
        Surface plane; plane.origin = c->origin; plane.u = c->u; plane.v = c->v;
        Surface radial = plane; radial.kind = SurfaceKind::Cylinder;
        radial.w = cross(c->u/scale,c->v/scale);
        Curve constant; constant.origin = point;
        for (int work = 0; work < 32; ++work) visit();
        const auto coplanar = detail::exact::line_plane_sign(plane,constant,0);
        const auto on_ellipse = point_quadric_sign(point,radial);
        const Vec3 evaluated = evaluate(*c,t);
        if (!coplanar || *coplanar || !on_ellipse || !finite(evaluated) ||
            norm(evaluated-point) > tolerance)
          throw std::runtime_error("Shared Line point lacks exact Conic support incidence");
        if (*on_ellipse && !endpoint_section(id,*c))
          throw std::runtime_error("Shared endpoint lacks an original surface-branch identity");
        continue;
      }
      if (c->kind != CurveKind::Line && !(c->kind == CurveKind::Conic && t == 0))
        throw std::runtime_error("Cut witness needs an exactly evaluable native curve parameter");
      for (int axis = 0; axis < 3; ++axis) {
        visit();
        const auto sign = c->kind == CurveKind::Line ?
            detail::exact::product_sum_sign({{c->origin[axis]},{c->u[axis],t},{-point[axis]}}) :
            detail::exact::product_sum_sign({{c->origin[axis]},{c->u[axis]},{-point[axis]}});
        if (!sign || *sign) throw std::runtime_error("Cut attachments lack one exact native point");
      }
    }
    IntersectionEvent joined{first.id,point,{},endpoint};
    for (const auto &[id,t] : parameters) joined.attachments.push_back({id,t});
    result.events.push_back(std::move(joined)); result.status = Status::Resolved;
    return result;
  }
  catch (const std::exception &failure) {
    if (result.status != Status::Limit) result.status = Status::Unresolved;
    result.message = failure.what(); result.events.clear(); return result;
  }
}
std::optional<IntersectionGraphPartition> partition_intersection_graph(
    const IntersectionGraphResult &source, std::span<const IntersectionEvent> events,
    double tolerance, std::string *error, size_t max_events, size_t max_cuts) try
{
  if (!max_cuts || max_cuts > 1000000 || source.cuts.size() > max_cuts)
    throw std::runtime_error("Invalid intersection fragment budget");
  std::string message;
  if (!validate_source(source.model,&message)) throw std::runtime_error(message);
  std::vector<const IntersectionCut *> ordered;
  std::set<Id> ids, edges;
  size_t incidences = 0, boundary_visits = 0;
  for (const auto &cut : source.cuts) {
    const Edge *e = edge(source.model,cut.edge);
    if (!cut.intersection || !e || !ids.insert(cut.intersection).second ||
        !edges.insert(cut.edge).second)
      throw std::runtime_error("Invalid or repeated native cut identity");
    const Curve &c = *curve(source.model,e->curve);
    std::map<Id,bool> faces;
    for (const auto &arc : cut.uses) {
      if (++incidences > 4*max_cuts)
        throw std::runtime_error("Intersection partition exceeds its incidence budget");
      const Face *f = face(source.model,arc.face);
      if (!f || arc.use.edge != cut.edge || !arc.use.parameter_curve)
        throw std::runtime_error("Inconsistent cut incidence before partition");
      detail::require_boundary_role(*f,arc,boundary_visits);
      const Surface &s = *surface(source.model,f->surface);
      if (check_parameter_curve(c,*arc.use.parameter_curve,s,*e,arc.use.parameter_tolerance,
          curve(source.model,s.curve),curve(source.model,s.other_curve)).status !=
          ParameterCurveStatus::Verified)
        throw std::runtime_error("Cut incidence has an invalid parameter map");
      const auto [incident,fresh] = faces.emplace(arc.face,arc.source_boundary);
      if (!fresh && (incident->second || arc.source_boundary))
        throw std::runtime_error("Repeated source-boundary incidence before partition");
    }
    if (faces.size() < 2) throw std::runtime_error("Cut partition requires paired incidences");
    ordered.push_back(&cut);
  }
  for (const auto &event : events)
    if (event.attachments.empty())
      throw std::runtime_error("Cut partition event requires native edge attachments");
  std::sort(ordered.begin(),ordered.end(),[](auto a,auto b) {
    return a->intersection < b->intersection;
  });
  auto reconciled = reconcile_intersection_events(source.model,events,tolerance,&message,max_events);
  if (!reconciled) throw std::runtime_error(message);
  IntersectionGraphPartition result{std::move(*reconciled),{}};
  std::map<Id,const std::vector<Id> *> partitions;
  for (const auto &p : result.graph.partitions) partitions.emplace(p.source,&p.edges);
  size_t output_incidences = 0;
  for (const auto *cut : ordered) {
    const std::vector<Id> unchanged{cut->edge};
    const auto found = partitions.find(cut->edge);
    const auto &pieces = found == partitions.end() ? unchanged : *found->second;
    for (Id id : pieces) {
      if (result.graph.cuts.size() == max_cuts)
        throw std::runtime_error("Intersection partition exhausted its fragment budget");
      IntersectionCut fragment{Id(result.graph.cuts.size()+1),id,{}};
      for (const auto &arc : cut->uses) {
        if (++output_incidences > 4*max_cuts)
          throw std::runtime_error("Intersection partition exhausted its output incidence budget");
        auto copy = arc;
        copy.use.edge = id;
        fragment.uses.push_back(std::move(copy));
      }
      result.fragments.push_back({cut->intersection,fragment.intersection});
      result.graph.cuts.push_back(std::move(fragment));
    }
  }
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
}  // namespace blender::solid
