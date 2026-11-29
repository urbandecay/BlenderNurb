/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "generator_identity.hh"
#include "id_index.hh"
#include "line_plane_root.hh"

#include <cmath>
#include <limits>
#include <map>

namespace blender::solid::detail {
/** Resolve estimates of a common original border root before edge partitioning.
 * Original Cylinder branch/Plane constraints establish identity. Distance only
 * bounds reconstruction and excludes ambiguity. Unsupported contexts are left
 * unchanged; no source geometry, stored edge parameters or native IDs are edited.
 * This initial proof covers interior Conic-border roots with single attachments. */
inline void reconcile_generator_boundary_roots(const Model &source,
    std::vector<IntersectionEvent> &events,std::span<const IntersectionCurve> cuts,
    std::span<const std::array<Id,2>> contexts,BoundaryPlaneOptions policy)
{
  if (!policy.max_junction_visits) return;
  struct Generator { const IntersectionCurve *cut; std::array<const Surface *,2> cylinders; };
  struct Section { const IntersectionCurve *cut; const Surface *plane,*cylinder; };
  std::vector<Generator> generators;
  std::map<Id,std::vector<Section>> sections;
  std::map<Id, std::vector<const IntersectionCurve *>> fitted_sections;
  for (const auto &cut : cuts) {
    if (cut.curve.kind != CurveKind::Line || cut.uses.size() != 2) continue;
    const Surface *a = surface(source,face(source,cut.uses[0].face)->surface);
    const Surface *b = surface(source,face(source,cut.uses[1].face)->surface);
    if (a->kind == SurfaceKind::Cylinder && b->kind == SurfaceKind::Cylinder)
      generators.push_back({&cut,{a,b}});
  }
  if (generators.empty()) return;
  size_t visited = 0;
  auto visit = [&]() {
    if (visited == policy.max_junction_visits) throw std::runtime_error("Boundary root identity work exceeded");
    ++visited;
  };
  for (const auto &cut : cuts) {
    visit();
    if ((cut.curve.kind != CurveKind::Conic && cut.curve.kind != CurveKind::BSpline) ||
        cut.uses.size() != 2)
    {
      continue;
    }
    const Surface *a = surface(source,face(source,cut.uses[0].face)->surface);
    const Surface *b = surface(source,face(source,cut.uses[1].face)->surface);
    if (!cut.source_edge && cut.curve.kind == CurveKind::BSpline && a->kind == SurfaceKind::Cylinder &&
        b->kind == SurfaceKind::Cylinder)
    {
      fitted_sections[cut.first_event].push_back(&cut);
      fitted_sections[cut.last_event].push_back(&cut);
      continue;
    }
    if (cut.curve.kind != CurveKind::Conic) continue;
    if (a->kind != SurfaceKind::Plane) std::swap(a,b);
    if (a->kind == SurfaceKind::Plane && b->kind == SurfaceKind::Cylinder) {
      sections[cut.first_event].push_back({&cut,a,b}); sections[cut.last_event].push_back({&cut,a,b});
    }
  }
  if (contexts.size() != events.size()) throw std::runtime_error("Missing boundary root support provenance");
  const IdIndex<Edge> edges(source.edges); const IdIndex<Curve> curves(source.curves);
  std::map<Id,size_t> ids; std::map<Id,std::vector<size_t>> borders;
  for (size_t i = 0; i < events.size(); ++i) {
    visit(); ids.emplace(events[i].id,i);
    for (const auto &a : events[i].attachments) { visit(); borders[a.edge].push_back(i); }
  }
  auto pair_is = [](std::array<Id,2> pair,Id a,Id b) {
    return (pair[0] == a && pair[1] == b) || (pair[0] == b && pair[1] == a);
  };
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
  const double tolerance = policy.tolerance.distance;
  size_t conic_work = policy.max_conic_visits;
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  for (const auto &g : generators) for (int end = 0; end < 2; ++end) {
    visit(); const auto &line = g.cut->curve;
    const size_t anchor_id = ids.at(end ? g.cut->last_event : g.cut->first_event);
    const auto &anchor = events[anchor_id];
    if (anchor.vertex || anchor.attachments.size() != 1 ||
        !pair_is(contexts[anchor_id],g.cylinders[0]->id,g.cylinders[1]->id)) continue;
    const auto attachment = anchor.attachments.front();
    const Edge &e = *edges.at(attachment.edge); const Curve &border = *curves.at(e.curve);
    if (border.kind != CurveKind::Conic || attachment.parameter <= std::min(e.start,e.end) ||
        attachment.parameter >= std::max(e.start,e.end)) continue;
    const double parameter = end ? g.cut->end : g.cut->start;
    const Vec3 point = evaluate(line,parameter);
    if (!finite(point) || length(point-anchor.position) > tolerance ||
        length(evaluate(border,attachment.parameter)-point) > tolerance) continue;
    bool exact_point = true;
    for (int axis = 0; axis < 3; ++axis) {
      visit(); const auto sign = exact::product_sum_sign({
          {line.origin[axis]},{line.u[axis],parameter},{-point[axis]}});
      exact_point &= sign && *sign == 0;
    }
    if (!exact_point) continue;
    const auto same_fitted_root = [&](size_t candidate_id,
                                      const IntersectionCurve &fitted) {
      const IntersectionEvent &candidate = events[candidate_id];
      if (candidate.vertex || candidate.attachments.size() != 1 ||
          candidate.attachments.front().edge != e.id || !conic_work)
      {
        return false;
      }
      const double t = candidate.attachments.front().parameter;
      if (t == attachment.parameter || length(candidate.position - point) > tolerance / 16) {
        return false;
      }
      Id shared_face = 0, generator_owner = 0, fitted_owner = 0;
      for (const auto &use : g.cut->uses) {
        if (use.face == fitted.uses[0].face || use.face == fitted.uses[1].face) {
          if (shared_face) return false;
          shared_face = use.face;
        }
        else generator_owner = use.face;
      }
      for (const auto &use : fitted.uses) {
        if (use.face != shared_face) fitted_owner = use.face;
      }
      if (!shared_face || !generator_owner || !fitted_owner) return false;
      const Face &a = *face(source, generator_owner), &b = *face(source, fitted_owner);
      const Surface &shared = *surface(source, face(source, shared_face)->surface);
      const Surface &old_wall = *surface(source, a.surface);
      if (!pair_is(contexts[candidate_id], b.surface, shared.id)) return false;
      const auto owns_rim = [&](const Face &f) {
        const auto owns = [&](const auto &loop) {
          return std::ranges::any_of(loop, [&](const Coedge &use) {
            visit();
            return use.edge == e.id;
          });
        };
        return owns(f.outer) || std::ranges::any_of(f.holes, owns);
      };
      if (!owns_rim(a) || !owns_rim(b) ||
          !generator_section_identity(line, border, old_wall, g.cylinders, visit))
      {
        return false;
      }
      const double section_end = fitted.first_event == candidate.id ? fitted.start : fitted.end;
      if (length(evaluate(fitted.curve, section_end) - point) > tolerance / 16) return false;
      // Both cuts terminate at the same original rim on a common opposing
      // face. Independently isolate that rim's crossings of the shared
      // support and require both reported parameters inside one such root.
      const auto roots = intersect_conic_quadric(
          border, e, shared, {tolerance, std::min(size_t(8192), conic_work), 4});
      if (!roots) return false;
      conic_work -= roots->visited;
      if (roots->intersection.state != EdgePlaneState::Points) return false;
      return std::ranges::any_of(roots->conic_brackets, [&](const auto &root) {
        visit();
        return root.lower <= std::min(t, attachment.parameter) &&
               std::max(t, attachment.parameter) <= root.upper;
      });
    };
    bool reconciled = false;
    for (size_t candidate_id : borders.at(e.id)) {
      visit(); const auto &candidate = events[candidate_id];
      if (const auto fitted = fitted_sections.find(candidate.id);
          fitted != fitted_sections.end() &&
          std::ranges::any_of(fitted->second, [&](const auto *cut) {
            return same_fitted_root(candidate_id, *cut);
          }))
      {
        events[candidate_id].position = point;
        events[candidate_id].attachments.front().parameter = attachment.parameter;
        continue;
      }
      if (!sections.contains(candidate.id) || length(candidate.position-point) > tolerance) continue;
      for (const auto &section : sections.at(candidate.id)) {
        visit(); const auto found = std::find(g.cylinders.begin(),g.cylinders.end(),section.cylinder);
        if (found == g.cylinders.end()) continue;
        const Surface *opposite = g.cylinders[found == g.cylinders.begin() ? 1 : 0];
        const bool exact_plane = in_plane(border, *section.plane) &&
                                 in_plane(section.cut->curve, *section.plane);
        visit();
        const auto incidence = exact::line_plane_sign(*section.plane, line, parameter);
        if (!incidence || !isolated_line_plane_parameter(
                               *section.plane, line, parameter, tolerance, visit))
        {
          continue;
        }
        if (!generator_section_identity(line,border,*opposite,g.cylinders,visit) ||
            !generator_section_identity(line,section.cut->curve,*section.cylinder,g.cylinders,visit)) continue;
        if (!exact_plane || *incidence) {
          // An oblique section can round its axial coefficients independently
          // of the generator endpoint. Both conics must reproduce their
          // original plane/cylinder sections and the saved rim must still be
          // owned by the same two supports.
          const auto matches_section = [&](const Curve &conic,
                                           const Edge &trim,
                                           const Surface &cylinder) {
            for (int work = 0; work < 16; ++work) visit();
            const auto original = intersect_surfaces(source, *section.plane, cylinder, policy.tolerance);
            if (!original || original->state != SurfaceIntersectionState::Curves ||
                original->curves.size() != 1)
            {
              return false;
            }
            const auto &expected = original->curves.front();
            return expected.kind == CurveKind::Conic && conic.origin == expected.origin &&
                   conic.u == expected.u && conic.v == expected.v &&
                   bool(planar_parameter_curve(conic, trim, *section.plane, tolerance / 16));
          };
          const Edge section_trim{0, 0, {}, section.cut->start, section.cut->end};
          if (!matches_section(border, e, *opposite) ||
              !matches_section(section.cut->curve, section_trim, *section.cylinder))
          {
            continue;
          }
          bool on_plane = false, on_cylinder = false;
          for (const Face &f : source.faces) {
            visit();
            if (f.surface != section.plane->id && f.surface != opposite->id) continue;
            const auto owns = [&](const auto &loop) {
              return std::ranges::any_of(loop, [&](const Coedge &use) {
                visit();
                return use.edge == e.id;
              });
            };
            if (owns(f.outer) || std::ranges::any_of(f.holes, owns)) {
              on_plane |= f.surface == section.plane->id;
              on_cylinder |= f.surface == opposite->id;
            }
          }
          if (!on_plane || !on_cylinder) continue;
        }
        const double st = section.cut->first_event == candidate.id ? section.cut->start : section.cut->end;
        if (length(evaluate(section.cut->curve,st)-point) > tolerance) continue;
        for (int work = 0; work < 64; ++work) visit();
        const auto branches = intersect_parallel_cylinders(*g.cylinders[0],*g.cylinders[1]);
        if (!branches || branches->curves.size() != 2 || branches->tangent) continue;
        bool separated = true;
        for (const auto &other : branches->curves) {
          visit(); if (other.origin == line.origin && other.u == line.u) continue;
          const double distance = length(cross(other.origin-line.origin,line.u/length(line.u)));
          const double allowance = 4*tolerance+8192*std::numeric_limits<double>::epsilon()*
              std::max({1.,length(line.origin),length(other.origin)});
          separated &= std::isfinite(distance) && std::isfinite(allowance) && distance > allowance;
        }
        if (!separated) continue;
        std::vector<size_t> common; bool supported = true,different = false;
        for (size_t index : borders.at(e.id)) {
          visit(); const auto &event = events[index];
          if (length(event.position-point) > 2*tolerance) continue;
          if (event.vertex || event.attachments.size() != 1 || event.attachments.front().edge != e.id ||
              !(pair_is(contexts[index],g.cylinders[0]->id,g.cylinders[1]->id) ||
                pair_is(contexts[index],section.plane->id,section.cylinder->id))) { supported = false; break; }
          const double t = event.attachments.front().parameter;
          if (t <= std::min(e.start,e.end) || t >= std::max(e.start,e.end) ||
              std::abs(t-attachment.parameter) >= .125 || length(event.position-point) > tolerance ||
              length(evaluate(border,t)-point) > tolerance) { supported = false; break; }
          different |= t != attachment.parameter; common.push_back(index);
        }
        if (!supported || !different) continue;
        // Retain the generator discovery's original native parameter estimate.
        // Every discovery keeps its event ID and provenance. Reconciliation can
        // now allocate one vertex and partition the original border only once.
        for (size_t index : common) {
          visit(); events[index].position = point;
          events[index].attachments.front().parameter = attachment.parameter;
        }
        reconciled = true; break;
      }
      if (reconciled) break;
    }
  }
}
}  // namespace blender::solid::detail
