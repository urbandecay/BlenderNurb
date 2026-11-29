/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_intersection_graph.hh"
#include "boundary_interface.hh"
#include "generator_identity.hh"
#include "line_plane_root.hh"
#include "id_index.hh"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <set>

namespace blender::solid::detail {
/** Reconcile ALREADY DISCOVERED interior roots through the original two-Cylinder
 * generator branch and an exact common Plane. Native IDs/supports/stored trims
 * remain immutable. Only transient event estimates and their reused cut-end
 * instructions change, in one transaction. Unsupported groups remain unchanged.
 * Numerical reconstruction is checked; proximity alone supplies no identity. */
inline size_t reconcile_reused_boundary_roots(const Model &source,
    std::vector<IntersectionEvent> &events,std::span<IntersectionCurve> cuts,
    std::span<const std::array<Id,2>> contexts,BoundaryPlaneOptions policy)
{
  if (!policy.max_junction_visits ||
      std::none_of(cuts.begin(),cuts.end(),[](const auto &c) { return c.source_edge != 0; })) return 0;
  const IdIndex<Face> faces(source.faces); const IdIndex<Surface> surfaces(source.surfaces);
  const IdIndex<Edge> edges(source.edges); const IdIndex<Curve> curves(source.curves);
  struct Generator { size_t cut; std::array<const Surface *,2> cylinders; };
  std::vector<Generator> generators;
  for (size_t i = 0; i < cuts.size(); ++i) {
    const auto &c = cuts[i];
    if (c.source_edge || c.curve.kind != CurveKind::Line || c.uses.size() != 2) continue;
    const auto *a = surfaces.at(faces.at(c.uses[0].face)->surface),*b = surfaces.at(faces.at(c.uses[1].face)->surface);
    if (a->kind == SurfaceKind::Cylinder && b->kind == SurfaceKind::Cylinder)
      generators.push_back({i,{a,b}});
  }
  if (generators.empty()) return 0;
  if (contexts.size() != events.size()) throw std::runtime_error("Missing reused-boundary root provenance");
  std::sort(generators.begin(),generators.end(),[&](const auto &a,const auto &b) { return cuts[a.cut].id < cuts[b.cut].id; });
  size_t visited = 0, conic_work = policy.max_conic_visits;
  auto visit = [&]() {
    if (visited == policy.max_junction_visits) throw std::runtime_error("Reused boundary identity work exceeded");
    ++visited;
  };
  std::map<Id,size_t> event_ids;
  std::map<Id,std::vector<size_t>> borders;
  struct End { size_t cut; bool last; };
  std::map<Id,std::vector<End>> endpoints;
  for (size_t i = 0; i < events.size(); ++i) {
    visit();
    if (!events[i].id || !event_ids.emplace(events[i].id,i).second)
      throw std::runtime_error("Invalid reused-boundary event identity");
    for (const auto &a : events[i].attachments) { visit(); borders[a.edge].push_back(i); }
  }
  for (size_t i = 0; i < cuts.size(); ++i) {
    visit(); endpoints[cuts[i].first_event].push_back({i,false}); endpoints[cuts[i].last_event].push_back({i,true});
  }
  const double tolerance = policy.tolerance.distance;
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  auto in_plane = [&](const Curve &c,const Surface &plane) {
    for (Vec3 direction : {c.u,c.v}) {
      Curve axis; axis.origin = c.origin; axis.u = direction;
      for (double t : {0.,1.}) {
        visit(); const auto sign = exact::line_plane_sign(plane,axis,t);
        if (!sign || *sign) return false;
      }
    }
    return true;
  };
  auto same_plane = [&](const Surface &a,const Surface &b) {
    if (a.kind != SurfaceKind::Plane || b.kind != SurfaceKind::Plane) return false;
    for (Vec3 direction : {b.u,b.v}) {
      Curve axis; axis.origin = b.origin; axis.u = direction;
      for (double t : {0.,1.}) {
        visit(); const auto sign = exact::line_plane_sign(a,axis,t);
        if (!sign || *sign) return false;
      }
    }
    return true;
  };
  struct Update { Vec3 position; std::map<Id,double> parameters; };
  std::map<size_t,Update> updates;
  std::map<std::pair<size_t,bool>,double> cut_parameters;
  for (const auto &g : generators) for (bool last : {false,true}) {
    visit(); const auto &generator = cuts[g.cut]; const auto &line = generator.curve;
    const Id event_id = last ? generator.last_event : generator.first_event;
    if (!event_ids.contains(event_id)) throw std::runtime_error("Missing reused-boundary generator endpoint");
    const size_t anchor_index = event_ids.at(event_id);
    if (updates.contains(anchor_index)) continue;
    const auto &anchor = events[anchor_index];
    if (anchor.vertex || anchor.attachments.empty()) continue;
    const double parameter = last ? generator.end : generator.start;
    const Vec3 point = evaluate(line,parameter);
    if (!finite(point) || length(anchor.position-point) > tolerance) continue;
    std::map<Id,double> canonical;
    bool valid = true;
    for (const auto &a : anchor.attachments) {
      visit(); const auto [it,fresh] = canonical.emplace(a.edge,a.parameter);
      if (a.rounded_line_point || (!fresh && it->second != a.parameter)) valid = false;
    }
    if (!valid) continue;
    std::set<size_t> candidates;
    for (const auto &[id,t] : canonical) {
      (void)t;
      for (size_t i : borders.at(id)) { visit(); if (length(events[i].position-point) <= 2*tolerance) candidates.insert(i); }
    }
    const Surface *plane = nullptr;
    for (size_t i : candidates) {
      for (const auto &end : endpoints[events[i].id]) {
        visit(); const auto &cut = cuts[end.cut];
        if (!cut.source_edge || !canonical.contains(cut.source_edge) || cut.curve.kind != CurveKind::Conic) continue;
        for (const auto &use : cut.uses) {
          visit(); const auto *s = surfaces.at(faces.at(use.face)->surface);
          if (s->kind != SurfaceKind::Plane || !in_plane(cut.curve,*s)) continue;
          if (!isolated_line_plane_parameter(*s,line,parameter,tolerance,visit)) continue;
          plane = s; break;
        }
        if (plane) break;
      }
      if (plane) break;
    }
    if (!plane) continue;
    // Every other original generator must be separate from this shared root.
    for (int work = 0; work < 64; ++work) visit();
    auto branches = intersect_parallel_cylinders(*g.cylinders[0],*g.cylinders[1]);
    if (branches && branches->state == SurfaceIntersectionState::Uncertain) {
      const size_t allowance = std::min(conic_work, policy.max_junction_visits - visited);
      if (allowance) {
        size_t used = 0;
        branches = parallel_affine_support_generators(
            *g.cylinders[0], *g.cylinders[1], {tolerance, allowance, 4}, used);
        conic_work -= used;
        visited += used;
      }
    }
    if (!branches || branches->state != SurfaceIntersectionState::Curves || branches->tangent ||
        (branches->curves.size() != 2 && branches->curves.size() != 4)) continue;
    bool separated = true;
    for (const auto &other : branches->curves) {
      visit(); if (other.origin == line.origin && other.u == line.u) continue;
      const double distance = length(cross(other.origin-line.origin,line.u/length(line.u)));
      const double allowance = 4*tolerance+8192*std::numeric_limits<double>::epsilon()*
          std::max({1.,length(line.origin),length(other.origin)});
      separated &= std::isfinite(distance) && std::isfinite(allowance) && distance > allowance;
    }
    if (!separated) continue;
    std::map<Id,double> bands;
    for (const auto &[id,t] : canonical) {
      visit(); const Edge &e = *edges.at(id); const Curve &c = *curves.at(e.curve);
      if (c.kind != CurveKind::Conic || t <= std::min(e.start,e.end) || t >= std::max(e.start,e.end) ||
          std::abs(e.end-e.start) > 2*std::numbers::pi || std::abs(t) > 1000000 || !in_plane(c,*plane)) { valid = false; break; }
      int owners = 0;
      for (const auto *s : g.cylinders) owners += generator_section_identity(line,c,*s,g.cylinders,visit,&*branches);
      const double scale = std::max(length(c.u),length(c.v));
      const Vec3 u = c.u/scale,v = c.v/scale;
      const double band = 16*tolerance*std::hypot(length(u),length(v))/(scale*length(cross(u,v)))+
          8192*std::numeric_limits<double>::epsilon()*std::max(1.,std::abs(t));
      if (owners != 1 || !std::isfinite(band) || band >= .125 || length(evaluate(c,t)-point) > tolerance) { valid = false; break; }
      bands.emplace(id,band);
    }
    if (!valid) continue;
    std::set<Id> reused_edges;
    std::map<std::pair<size_t,bool>,double> changes;
    for (size_t i : candidates) {
      visit(); const auto &event = events[i];
      if (event.vertex || event.attachments.empty() || length(event.position-point) > tolerance) { valid = false; break; }
      std::map<Id,double> parameters;
      for (const auto &a : event.attachments) {
        visit(); const auto [it,fresh] = parameters.emplace(a.edge,a.parameter);
        if (a.rounded_line_point || (!fresh && it->second != a.parameter) ||
            !canonical.contains(a.edge)) { valid = false; break; }
        const Edge &e = *edges.at(a.edge); const Curve &c = *curves.at(e.curve);
        if (a.parameter <= std::min(e.start,e.end) || a.parameter >= std::max(e.start,e.end) ||
            std::abs(a.parameter-canonical.at(a.edge)) > bands.at(a.edge) ||
            length(evaluate(c,a.parameter)-point) > tolerance) { valid = false; break; }
      }
      if (!valid) break;
      std::set<Id> supports;
      bool used = false;
      for (const auto &end : endpoints[event.id]) {
        visit(); const auto &cut = cuts[end.cut]; const double t = end.last ? cut.end : cut.start;
        if (!cut.source_edge) {
          if (cut.curve.kind != CurveKind::Line || cut.curve.origin != line.origin || cut.curve.u != line.u ||
              cut.uses.size() != 2 || evaluate(cut.curve,t) != point) { valid = false; break; }
          for (const auto &use : cut.uses) {
            visit(); const Id id = faces.at(use.face)->surface;
            if (id != g.cylinders[0]->id && id != g.cylinders[1]->id) { valid = false; break; }
            supports.insert(id);
          }
          used = true; continue;
        }
        const Edge &e = *edges.at(cut.source_edge); const Curve &c = *curves.at(e.curve);
        if (!parameters.contains(e.id) || parameters.at(e.id) != t || cut.curve.id != c.id ||
            !same_curve_geometry(cut.curve,c)) { valid = false; break; }
        bool radial_owner = false,planar_owner = false;
        std::set<Id> incident;
        for (const auto &use : cut.uses) {
          visit(); const Face &f = *faces.at(use.face); const Surface &s = *surfaces.at(f.surface);
          if (!incident.insert(f.id).second) { valid = false; break; }
          const bool reversed = use.reversed != ((cut.start < cut.end) != (e.start < e.end));
          size_t occurrences = 0;
          auto check = [&](const auto &loop) { for (const auto &coedge : loop) {
            visit(); if (coedge.edge == e.id) { ++occurrences; if (coedge.reversed != reversed) valid = false; }
          }};
          check(f.outer); for (const auto &hole : f.holes) check(hole);
          if (use.source_boundary ? occurrences != 1 : occurrences != 0) valid = false;
          if (s.kind == SurfaceKind::Plane) {
            if (!same_plane(*plane,s)) valid = false;
            planar_owner |= use.source_boundary;
          }
          else if (s.kind == SurfaceKind::Cylinder && use.source_boundary &&
              (s.id == g.cylinders[0]->id || s.id == g.cylinders[1]->id) &&
              generator_section_identity(line,c,s,g.cylinders,visit,&*branches)) radial_owner = true;
          else valid = false;
          supports.insert(s.id);
        }
        if (!valid || !radial_owner || !planar_owner) { valid = false; break; }
        reused_edges.insert(e.id); changes.emplace(std::pair{end.cut,end.last},canonical.at(e.id)); used = true;
      }
      if (!valid || !used) { valid = false; break; }
      for (Id id : contexts[i]) {
        visit(); if (!supports.contains(id)) { valid = false; break; }
        const Surface &s = *surfaces.at(id);
        if (s.kind == SurfaceKind::Plane ? !same_plane(*plane,s) :
            id != g.cylinders[0]->id && id != g.cylinders[1]->id) { valid = false; break; }
      }
      if (!valid) break;
    }
    if (!valid || reused_edges.size() != canonical.size()) continue;
    for (const auto &[key,t] : changes) {
      const auto found = cut_parameters.find(key);
      if (found != cut_parameters.end() && found->second != t) { valid = false; break; }
    }
    for (size_t i : candidates) if (updates.contains(i) &&
        (updates.at(i).position != point || updates.at(i).parameters != canonical)) valid = false;
    if (!valid) continue;
    for (size_t i : candidates) updates.emplace(i,Update{point,canonical});
    cut_parameters.insert(changes.begin(),changes.end());
  }
  // Validate every final requested interval before committing any estimate.
  for (size_t i = 0; i < cuts.size(); ++i) {
    visit(); const auto &cut = cuts[i];
    const auto a = cut_parameters.find({i,false}),b = cut_parameters.find({i,true});
    const double first = a == cut_parameters.end() ? cut.start : a->second;
    const double last = b == cut_parameters.end() ? cut.end : b->second;
    if (first == last || ((first < last) != (cut.start < cut.end)))
      throw std::runtime_error("Reused boundary identity would collapse or reverse a cut");
  }
  for (const auto &[i,update] : updates) {
    events[i].position = update.position;
    for (auto &a : events[i].attachments) a.parameter = update.parameters.at(a.edge);
  }
  for (const auto &[key,t] : cut_parameters) {
    if (key.second) cuts[key.first].end = t; else cuts[key.first].start = t;
  }
  return visited;
}
}  // namespace blender::solid::detail
