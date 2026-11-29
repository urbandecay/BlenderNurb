/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "SOL_spline.hh"
#include "boundary_interface.hh"
#include "line_plane_root.hh"
#include "spline_identity.hh"
#include "spline_plane_internal.hh"
#include "straight_trim_crossing.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>
#include <tuple>

namespace blender::solid {
std::optional<IntersectionGraphResult> reconcile_intersection_events(
    const Model &source, std::span<const IntersectionEvent> events, double tolerance,
    std::string *error, size_t max_events) try
{
  if (!std::isfinite(tolerance) || tolerance < 0 || !max_events || max_events > 1000000 ||
      events.size() > max_events)
    throw std::runtime_error("Invalid intersection graph policy or event budget");
  std::string message;
  if (!validate_source(source,&message)) throw std::runtime_error(message);
  std::map<Id,const Edge *> edges;
  std::map<Id,const Curve *> curves;
  std::map<Id,const Vertex *> vertices;
  for (const Edge &e : source.edges) edges.emplace(e.id,&e);
  for (const Curve &c : source.curves) curves.emplace(c.id,&c);
  for (const Vertex &v : source.vertices) vertices.emplace(v.id,&v);
  std::vector<const IntersectionEvent *> ordered;
  for (const auto &event : events) ordered.push_back(&event);
  std::sort(ordered.begin(),ordered.end(),[](auto a, auto b) { return a->id < b->id; });
  std::vector<size_t> parents(ordered.size());
  std::iota(parents.begin(),parents.end(),0);
  auto root = [&](size_t index) {
    size_t r = index;
    while (parents[r] != r) r = parents[r];
    while (parents[index] != index) {
      const size_t next = parents[index]; parents[index] = r; index = next;
    }
    return r;
  };
  auto join = [&](size_t a, size_t b) {
    a = root(a); b = root(b);
    parents[std::max(a,b)] = std::min(a,b);
  };
  struct ParameterOwner {
    size_t event;
    const EdgeIntersectionParameter *attachment;
  };
  std::map<std::pair<Id,double>,ParameterOwner> parameter_owner;
  std::map<std::pair<Id,double>,detail::LineSplineContact> proved_line_contacts;
  std::map<std::pair<Id, double>, detail::StraightTrimCrossing> proved_line_crossings;
  std::map<std::pair<Id, Id>, std::vector<IntersectionEvent>> proved_line_conics;
  size_t conic_contact_work = 16777216;
  std::map<Id,size_t> vertex_owner;
  std::vector<std::set<Id>> existing(ordered.size());
  std::vector<bool> exact_points(ordered.size());
  size_t attachments = 0;
  auto agree = [&](Vec3 a, Vec3 b) {
    return std::hypot(std::hypot((long double)a.x-b.x,(long double)a.y-b.y),
                      (long double)a.z-b.z) <= tolerance;
  };
  for (size_t i = 0; i < ordered.size(); ++i) {
    const auto &event = *ordered[i];
    if (!event.id || (i && event.id == ordered[i-1]->id) ||
        !std::isfinite(event.position.x) || !std::isfinite(event.position.y) ||
        !std::isfinite(event.position.z))
      throw std::runtime_error("Invalid or repeated intersection event identity/position");
    auto reference_vertex = [&](Id id) {
      if (!vertices.contains(id) || !agree(event.position,vertices.at(id)->position))
        throw std::runtime_error("Intersection event disagrees with its existing vertex");
      existing[i].insert(id);
      const auto [it,fresh] = vertex_owner.emplace(id,i);
      if (!fresh) join(i,it->second);
    };
    if (event.vertex) reference_vertex(event.vertex);
    for (const auto &attachment : event.attachments) {
      if (++attachments > 4*max_events)
        throw std::runtime_error("Intersection graph exceeds its attachment budget");
      if (!edges.contains(attachment.edge) || !std::isfinite(attachment.parameter))
        throw std::runtime_error("Intersection event references an invalid edge or parameter");
      const Edge &e = *edges.at(attachment.edge);
      const Curve &c = *curves.at(e.curve);
      const double t = attachment.parameter;
      if (t < std::min(e.start,e.end) || t > std::max(e.start,e.end) ||
          !agree(event.position,evaluate(c,t)))
        throw std::runtime_error("Intersection event disagrees with its source curve interval");
      const auto key = std::pair{e.id,t};
      if (attachment.tangent_quadric) {
        const Surface *quadric = surface(source, attachment.tangent_quadric);
        const auto contact = quadric ? detail::line_quadric_tangency(c, e, *quadric) : std::nullopt;
        if (event.vertex || attachment.crossing_line || attachment.rounded_line_point ||
            attachment.rounded_line_conic || attachment.rounded_line_spline ||
            attachment.rounded_spline_root || t == e.start || t == e.end ||
            !contact || contact->parameter != t || contact->position != event.position)
        {
          throw std::runtime_error("Tangent attachment lacks its exact line and quadric root");
        }
        exact_points[i] = true;
      }
      else if (attachment.crossing_line) {
        const auto invalid = [](const EdgeIntersectionParameter &hit) {
          return !hit.rounded_line_point || hit.rounded_line_conic || hit.rounded_line_spline ||
                 hit.rounded_spline_root;
        };
        if (event.vertex || event.attachments.size() != 2 || invalid(attachment) ||
            !edges.contains(attachment.crossing_line))
        {
          throw std::runtime_error("Invalid paired line crossing attachment");
        }
        const Edge &other = *edges.at(attachment.crossing_line);
        const auto crossing = detail::certify_straight_trim_crossing(
            c, e, *curves.at(other.curve), other, tolerance);
        if (!crossing || crossing->parameters[0] != t || crossing->position != event.position ||
            std::ranges::none_of(event.attachments, [&](const EdgeIntersectionParameter &hit) {
              return hit.edge == other.id && hit.parameter == crossing->parameters[1] &&
                     hit.crossing_line == e.id && !invalid(hit);
            }))
        {
          throw std::runtime_error("Paired line crossing lacks an exact intersection on both trims");
        }
        const auto [earlier, inserted] = proved_line_crossings.try_emplace(key, *crossing);
        if (!inserted && !detail::same_straight_trim_parameter(earlier->second, *crossing)) {
          throw std::runtime_error("Rounded intersection parameter has conflicting point identities");
        }
        exact_points[i] = true;
      }
      else if (attachment.rounded_line_conic) {
        const auto &witness = *attachment.rounded_line_conic;
        if (c.kind != CurveKind::Line || !attachment.rounded_line_point ||
            attachment.rounded_line_spline || attachment.rounded_spline_root || event.vertex ||
            !std::any_of(event.attachments.begin(), event.attachments.end(), [&](const auto &hit) {
              return hit.edge == witness.edge && hit.parameter == witness.parameter;
            }))
        {
          throw std::runtime_error("Invalid rounded conic attachment to a planar rim");
        }
        const auto [at, fresh] = proved_line_conics.try_emplace(std::pair{e.id, witness.edge});
        if (fresh) {
          auto contacts = detail::saved_planar_rim_conic_contacts(
              source, e.id, witness.edge, {tolerance}, conic_contact_work);
          if (!contacts) {
            throw std::runtime_error("Rounded conic attachment lost its original planar rim");
          }
          at->second = std::move(*contacts);
        }
        if (std::none_of(at->second.begin(), at->second.end(), [&](const IntersectionEvent &contact) {
              return contact.position == event.position && contact.attachments.front().parameter == t &&
                     contact.attachments.front().rounded_line_conic == witness;
            }))
        {
          throw std::runtime_error("Rounded conic attachment lacks its isolated rim root");
        }
        exact_points[i] = true;
      }
      else if (attachment.rounded_line_spline) {
        const auto &witness = *attachment.rounded_line_spline;
        if (c.kind != CurveKind::Line || !attachment.rounded_line_point ||
            attachment.rounded_spline_root ||
            event.vertex || event.attachments.size() != 1 || !witness.section ||
            !std::isfinite(witness.parameter))
        {
          throw std::runtime_error("Invalid rounded spline attachment to a line");
        }
        const auto &spline = *witness.section;
        const auto domain = spline_domain(spline);
        if (!domain || spline.degree > detail::max_exact_spline_degree ||
            witness.parameter < domain->min || domain->max < witness.parameter)
        {
          throw std::runtime_error("Rounded line attachment leaves its original spline section");
        }
        size_t work = 16384;
        const auto visit = [&]() {
          if (!work) throw std::runtime_error("Rounded spline attachment exceeded exact work");
          --work;
        };
        const auto knots = std::span(spline.knots);
        const size_t count = spline.poles.size();
        const auto begin = knots.begin() + spline.degree;
        const auto end = knots.begin() + count + 1;
        const auto knot = witness.parameter == domain->max ?
                              std::lower_bound(begin, end, witness.parameter) :
                              std::upper_bound(begin, end, witness.parameter);
        const size_t span = size_t(knot - knots.begin() - 1);
        std::optional<detail::ExactHomogeneousPoint> position;
        std::optional<detail::LineSplineContact> contact;
        if (witness.isoline_root) {
          const auto &root = *witness.isoline_root;
          const Surface *support = surface(source, witness.support);
          Surface fence;
          if (0 <= root.projection_axis && root.projection_axis < 3) {
            fence.origin = c.origin;
            fence.u = c.u;
            fence.v[root.projection_axis] = 1;
          }
          const int axis = root.varying_axis;
          if (root.source == RoundedLineRootSource::SectionCurve) {
            if (!witness.support && !root.plane && 0 <= root.projection_axis &&
                root.projection_axis < 3)
            {
              position = detail::exact_affine_curve_plane_point(
                  spline, root.lower, root.upper, witness.parameter, fence, visit);
            }
          }
          else if (support && support->kind == SurfaceKind::BSpline && witness.uv.z == 0 &&
                   0 <= axis && axis < 2)
          {
            const Surface *plane = root.plane ? surface(source, root.plane) : nullptr;
            if (root.source == RoundedLineRootSource::AffineIsoline) {
              if (plane && witness.uv[1 - axis] == witness.parameter) {
                contact = detail::affine_isoline_line_contact(
                    *support->spline, *plane, root, witness.uv, c, e, tolerance, work);
              }
            }
            else if (root.source == RoundedLineRootSource::SplineChart)
            {
              if (!root.plane && 0 <= root.projection_axis && root.projection_axis < 3 &&
                  domain->min <= root.lower && root.upper <= domain->max)
              {
                plane = &fence;
              }
              if (plane && plane->kind == SurfaceKind::Plane &&
                  witness.uv[root.plane ? 1 - axis : axis] == witness.parameter)
              {
                position = detail::exact_affine_isoline_point(
                    *support->spline, witness.uv[1 - axis], axis, root.lower, root.upper,
                    witness.uv[axis], *plane, visit);
              }
            }
          }
        }
        else if (witness.support) {
          const Surface *support = surface(source, witness.support);
          if (support && support->kind == SurfaceKind::BSpline && witness.uv.z == 0) {
            position = detail::exact_spline_chart_point(*support->spline, witness.uv, visit);
          }
        }
        else {
          position = detail::exact_spline_homogeneous(spline, span, witness.parameter, visit);
        }
        if (position) {
          contact = detail::interior_line_spline_contact(c, e, *position, tolerance, visit);
        }
        if (!contact || contact->parameter != t || contact->position != event.position) {
          throw std::runtime_error("Rounded spline attachment lacks an exact line contact");
        }
        const auto [earlier, inserted] = proved_line_contacts.try_emplace(key, std::move(*contact));
        if (!inserted && !detail::same_line_spline_contact(earlier->second, *contact)) {
          throw std::runtime_error("Rounded intersection parameter has conflicting point identities");
        }
        exact_points[i] = true;
      }
      else if (attachment.rounded_line_point) {
        if (detail::rounded_line_point_parameter(c,e,event.position,tolerance) != t)
          throw std::runtime_error("Rounded intersection parameter lacks an exact line point");
        exact_points[i] = true;
      }
      if (attachment.rounded_spline_root) {
        const auto &witness = *attachment.rounded_spline_root;
        const Surface *plane = surface(source, witness.plane);
        if (attachment.rounded_line_point || c.kind != CurveKind::BSpline || !plane ||
            plane->kind != SurfaceKind::Plane ||
            !(std::min(e.start, e.end) < t && t < std::max(e.start, e.end)) ||
            !(std::min(e.start, e.end) <= witness.lower && witness.upper <= std::max(e.start, e.end)))
        {
          throw std::runtime_error("Rounded spline intersection lacks its original plane bracket");
        }
        const SplinePlaneRoot root{t, witness.lower, witness.upper, false};
        size_t affine_work = 16384;
        const auto point = witness.canonical_affine ? detail::canonical_affine_spline_plane_root(
            c, *plane, root, tolerance, affine_work) :
            detail::represented_spline_plane_root(c, *plane, root, tolerance);
        if (point != event.position) {
          throw std::runtime_error("Rounded spline intersection lacks its original plane bracket");
        }
        exact_points[i] = true;
      }
      const auto [it,fresh] = parameter_owner.emplace(key,ParameterOwner{i,&attachment});
      if (!fresh) {
        const auto &first = it->second;
        // A rounded key can name distinct exact points within the same double
        // cell. Both witnesses must establish the same point independently.
        if (first.attachment->tangent_quadric != attachment.tangent_quadric ||
            first.attachment->rounded_line_point != attachment.rounded_line_point ||
            bool(first.attachment->crossing_line) != bool(attachment.crossing_line) ||
            first.attachment->rounded_spline_root != attachment.rounded_spline_root ||
            first.attachment->rounded_line_conic != attachment.rounded_line_conic ||
            first.attachment->rounded_line_spline.has_value() !=
                attachment.rounded_line_spline.has_value() ||
            ((attachment.tangent_quadric || attachment.rounded_line_point ||
              attachment.rounded_spline_root) &&
             event.position != ordered[first.event]->position))
          throw std::runtime_error("Rounded intersection parameter has conflicting point identities");
        join(i,first.event);
      }
      if (t == e.start) reference_vertex(e.vertices[0]);
      if (t == e.end) reference_vertex(e.vertices[1]);
    }
  }
  std::map<size_t,std::set<Id>> group_vertices;
  std::set<size_t> exact_groups;
  for (size_t i = 0; i < ordered.size(); ++i) {
    const size_t r = root(i);
    auto &ids = group_vertices[r];
    ids.insert(existing[i].begin(),existing[i].end());
    if (exact_points[i]) exact_groups.insert(r);
  }
  IntersectionGraphResult result{source,{}, {}, {}};
  std::map<size_t,Id> canonical;
  std::map<Id,Id> aliases;
  for (const auto &[r,ids] : group_vertices) {
    Id id;
    if (!ids.empty()) id = *ids.begin();
    else {
      if (result.model.next_id == std::numeric_limits<Id>::max())
        throw std::runtime_error("Intersection graph exhausted source identities");
      id = result.model.next_id++;
      result.model.vertices.push_back({id,ordered[r]->position});
    }
    canonical.emplace(r,id);
    for (Id old : ids)
      if (old != id) aliases.emplace(old,id);
  }
  auto remap = [&](Id id) { const auto it = aliases.find(id); return it == aliases.end() ? id : it->second; };
  for (Edge &e : result.model.edges) {
    const Id a = remap(e.vertices[0]), b = remap(e.vertices[1]);
    if (e.vertices[0] != e.vertices[1] && a == b &&
        evaluate(*curves.at(e.curve),e.start) != evaluate(*curves.at(e.curve),e.end))
      throw std::runtime_error("Intersection reconciliation would collapse a native edge");
    e.vertices = {a,b};
  }
  std::erase_if(result.model.vertices,[&](const Vertex &v) { return aliases.contains(v.id); });
  std::map<Id,Vec3> positions;
  for (const auto &v : result.model.vertices) positions.emplace(v.id,v.position);
  for (size_t i = 0; i < ordered.size(); ++i) {
    const size_t r = root(i);
    const Id id = canonical.at(r);
    if (exact_groups.contains(r) ? ordered[i]->position != positions.at(id) :
                                   !agree(ordered[i]->position,positions.at(id)))
      throw std::runtime_error("Reconciled intersection events have conflicting positions");
    result.vertices.push_back({ordered[i]->id,ordered[r]->id,id});
  }
  std::vector<EdgeSplitPoint> cuts;
  for (const auto &[key,owner] : parameter_owner) {
    const auto [edge_id,t] = key;
    const Edge &e = *edges.at(edge_id);
    if (t != e.start && t != e.end) cuts.push_back({edge_id,t,canonical.at(root(owner.event))});
  }
  for (const auto &[old,id] : aliases) result.aliases.push_back({old,id});
  // The partition transaction checks the remapped source and every native endpoint.
  auto partitioned = partition_edges(result.model,cuts,&message,4*max_events > 1000000 ?
                                      1000000 : 4*max_events);
  if (!partitioned) throw std::runtime_error(message);
  result.model = std::move(partitioned->model);
  result.partitions = std::move(partitioned->partitions);
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
std::optional<IntersectionGraphResult> build_intersection_graph(
    const Model &source, std::span<const IntersectionEvent> events,
    std::span<const IntersectionCurve> cuts, double tolerance, std::string *error,
    size_t max_events) try
{
  if (cuts.size() > max_events || events.size() > max_events || !max_events || max_events > 1000000)
    throw std::runtime_error("Intersection cut graph exceeds its curve budget");
  std::string message;
  size_t reuse_visits = 0;
  auto reuse_visit = [&]() {
    if (reuse_visits == 4*max_events)
      throw std::runtime_error("Reused interface exhausted its native trim work budget");
    ++reuse_visits;
  };
  std::vector<IntersectionEvent> attached(events.begin(),events.end());
  std::map<Id,size_t> event_indices;
  for (size_t i = 0; i < attached.size(); ++i)
    if (!event_indices.emplace(attached[i].id,i).second)
      throw std::runtime_error("Repeated intersection endpoint event");
  for (const auto &cut : cuts) if (cut.source_edge) {
    const Edge *e = edge(source,cut.source_edge);
    const Curve *c = e ? curve(source,e->curve) : nullptr;
    if (!c || cut.curve.id != c->id || !detail::same_curve_geometry(cut.curve,*c) ||
        !std::isfinite(cut.start) || !std::isfinite(cut.end) || cut.start == cut.end ||
        std::min(cut.start,cut.end) < std::min(e->start,e->end) ||
        std::max(cut.start,cut.end) > std::max(e->start,e->end))
      throw std::runtime_error("Reused interface must retain its original native curve and trim");
    for (auto [event,t] : {std::pair{cut.first_event,cut.start},std::pair{cut.last_event,cut.end}}) {
      if (!event_indices.contains(event)) throw std::runtime_error("Missing reused-edge endpoint event");
      auto &attachments = attached[event_indices.at(event)].attachments;
      if (std::none_of(attachments.begin(),attachments.end(),[&](const auto &a) {
            reuse_visit(); return a.edge == e->id && a.parameter == t;
          })) attachments.push_back({e->id,t});
    }
  }
  auto result = reconcile_intersection_events(source,attached,tolerance,&message,max_events);
  if (!result) throw std::runtime_error(message);
  std::map<Id,Id> event_vertices;
  for (const auto &v : result->vertices) event_vertices.emplace(v.event,v.vertex);
  std::map<Id,const Face *> faces;
  std::map<Id,const Surface *> surfaces;
  std::map<Id,const Curve *> profiles;
  for (const Face &f : source.faces) faces.emplace(f.id,&f);
  for (const Surface &s : source.surfaces) surfaces.emplace(s.id,&s);
  for (const Curve &c : source.curves) profiles.emplace(c.id,&c);
  std::vector<const IntersectionCurve *> ordered;
  for (const auto &cut : cuts) ordered.push_back(&cut);
  std::sort(ordered.begin(),ordered.end(),[](auto a, auto b) { return a->id < b->id; });
  size_t occurrences = 0, boundary_visits = 0;
  Id next_cut = ordered.empty() ? 0 : ordered.back()->id;
  std::map<Id,size_t> published_edges;
  std::map<Id,Id> published_sources;
  std::map<std::tuple<Id, double, std::array<double, 12>>, Id> tangent_carriers;
  std::map<std::pair<Id, Id>, Vec3> chart_vertices;
  const auto anchor_fitted_map = [&](Id face, const Edge &edge, std::shared_ptr<const Curve> map) {
    if (edge.vertices[0] == edge.vertices[1] || map->kind != CurveKind::BSpline || !map->spline) {
      return map;
    }
    const auto &spline = *map->spline;
    const auto domain = spline_domain(spline);
    if (!domain || domain->min != std::min(edge.start, edge.end) ||
        domain->max != std::max(edge.start, edge.end) || domain->min != spline.knots.front() ||
        domain->max != spline.knots.back())
    {
      return map;
    }
    const std::array original{spline.poles.front(), spline.poles.back()};
    auto anchors = original;
    for (int i = 0; i < 2; ++i) {
      const Id vertex = edge.vertices[edge.start < edge.end ? i : 1 - i];
      const auto [pos, inserted] = chart_vertices.try_emplace(
          std::pair{face, vertex}, original[i]);
      const Vec3 uv = pos->second;
      const double rounding = 32 * std::numeric_limits<double>::epsilon() *
                              std::max({1., length(uv), length(original[i])});
      if (!inserted && length(uv - original[i]) <= rounding) {
        anchors[i] = uv;
      }
    }
    if (anchors != original) {
      // Both occurrences already refer to one graph vertex in this chart.
      // The adjusted fit is checked against the spatial edge before publication.
      auto anchored = spline;
      anchored.poles.front() = anchors.front();
      anchored.poles.back() = anchors.back();
      if (const auto fitted = bspline_curve(anchored)) {
        return std::make_shared<const Curve>(*fitted);
      }
    }
    return map;
  };
  std::map<Id,std::map<Id,size_t>> published_faces;
  std::map<Id,const std::vector<Id> *> partitions;
  for (const auto &p : result->partitions) partitions.emplace(p.source,&p.edges);
  std::map<std::pair<Id, double>, bool> rounded_section_anchors;
  for (size_t i = 0; i < ordered.size(); ++i) {
    const IntersectionCurve &cut = *ordered[i];
    if (!cut.id || (i && cut.id == ordered[i-1]->id) ||
        !event_vertices.contains(cut.first_event) || !event_vertices.contains(cut.last_event))
      throw std::runtime_error("Invalid cut identity or missing endpoint event");
    for (const auto &[id, parameter] : {std::pair{cut.first_event, cut.start},
                                       std::pair{cut.last_event, cut.end}})
    {
      const auto &attachments = attached[event_indices.at(id)].attachments;
      if (attachments.size() == 1 && attachments.front().rounded_line_spline) {
        const auto &attachment = attachments.front();
        const auto &witness = *attachment.rounded_line_spline;
        // Reconciliation already proved each witness at this edge split names the same exact
        // root. An adjacent cut can end there with its own curve and parameter, provided the
        // graph also includes the originating section that proves the split.
        reuse_visit();
        bool &has_section = rounded_section_anchors[{attachment.edge, attachment.parameter}];
        if (cut.curve.kind != CurveKind::BSpline || cut.curve.spline != witness.section ||
            parameter != witness.parameter)
        {
          continue;
        }
        if (witness.isoline_root && witness.isoline_root->plane &&
            std::none_of(cut.uses.begin(), cut.uses.end(), [&](const auto &use) {
              reuse_visit();
              const Face *f = face(source, use.face);
              return f && f->surface == witness.isoline_root->plane;
            }))
        {
          throw std::runtime_error("Rounded line attachment lacks its original section plane");
        }
        if (witness.support && std::none_of(cut.uses.begin(), cut.uses.end(), [&](const auto &use) {
              reuse_visit();
              const Face *f = face(source, use.face);
              if (!f || f->surface != witness.support || !use.parameter_curve) {
                return false;
              }
              const Curve &map = *use.parameter_curve;
              if (witness.isoline_root) {
                const auto &root = *witness.isoline_root;
                const int axis = root.plane ? 1 - root.varying_axis : root.varying_axis;
                if (root.plane && map.kind == CurveKind::BSpline) {
                  // The represented curved section carries the original
                  // independent parameter exactly. Its transverse coordinate
                  // was fitted, while the rim point was proved independently.
                  const auto &spline = *map.spline;
                  const auto domain = spline_domain(spline);
                  if (!domain || spline.degree > detail::max_exact_spline_degree ||
                      parameter < domain->min || parameter > domain->max)
                  {
                    return false;
                  }
                  const auto begin = spline.knots.begin() + spline.degree;
                  const auto end = spline.knots.begin() + spline.poles.size() + 1;
                  const auto knot = parameter == domain->max ?
                      std::lower_bound(begin, end, parameter) :
                      std::upper_bound(begin, end, parameter);
                  const auto h = detail::exact_spline_homogeneous(
                      spline, size_t(knot - spline.knots.begin() - 1), parameter, reuse_visit);
                  auto residual = h[axis];
                  if (!detail::exact::accumulate_scaled(residual, h[3], -parameter) ||
                      residual.back() != 0 || h[2].back() != 0)
                  {
                    return false;
                  }
                  const auto across = detail::exact::rounded_ratio(h[1 - axis], h[3]);
                  const double original = witness.uv[1 - axis];
                  double low = original, high = original;
                  for (int i = 0; i < 4; ++i) {
                    low = std::nextafter(low, -INFINITY);
                    high = std::nextafter(high, INFINITY);
                  }
                  return across && low <= *across && *across <= high;
                }
                Vec3 direction{};
                direction[axis] = 1;
                if (map.kind != CurveKind::Line || map.u != direction || map.origin[axis] != 0) {
                  return false;
                }
              }
              return detail::exact_curve_point(map, parameter, witness.uv, reuse_visit);
            }))
        {
          throw std::runtime_error("Rounded line attachment lacks its original face map");
        }
        has_section = true;
      }
    }
    std::vector<Id> pieces;
    if (cut.source_edge) {
      const auto found = partitions.find(cut.source_edge);
      const std::vector<Id> unchanged{cut.source_edge};
      const auto &candidates = found == partitions.end() ? unchanged : *found->second;
      const double lo = std::min(cut.start,cut.end), hi = std::max(cut.start,cut.end);
      for (Id id : candidates) {
        reuse_visit();
        const Edge &e = *edge(result->model,id);
        if (std::min(e.start,e.end) >= lo && std::max(e.start,e.end) <= hi) pieces.push_back(id);
      }
      std::sort(pieces.begin(),pieces.end(),[&](Id a,Id b) {
        const Edge &x = *edge(result->model,a), &y = *edge(result->model,b);
        return cut.start < cut.end ? std::min(x.start,x.end) < std::min(y.start,y.end) :
                                     std::max(x.start,x.end) > std::max(y.start,y.end);
      });
      double cursor = cut.start;
      Id vertex = event_vertices.at(cut.first_event);
      for (Id id : pieces) {
        const Edge &e = *edge(result->model,id);
        const bool reverse = (e.start < e.end) != (cut.start < cut.end);
        if ((reverse ? e.end : e.start) != cursor || e.vertices[reverse ? 1 : 0] != vertex)
          throw std::runtime_error("Reused interface fragments have a gap or endpoint mismatch");
        cursor = reverse ? e.start : e.end; vertex = e.vertices[reverse ? 0 : 1];
      }
      if (pieces.empty() || cursor != cut.end || vertex != event_vertices.at(cut.last_event))
        throw std::runtime_error("Reused interface does not cover its requested native trim");
    }
    else {
      const Id first = event_vertices.at(cut.first_event), last = event_vertices.at(cut.last_event);
      Curve support = cut.curve;
      const auto has_section_witness = [&](Id event) {
        const auto &hits = attached[event_indices.at(event)].attachments;
        return std::any_of(hits.begin(), hits.end(), [](const EdgeIntersectionParameter &hit) {
          return hit.rounded_line_spline.has_value();
        });
      };
      if (support.kind == CurveKind::BSpline && support.spline &&
          !has_section_witness(cut.first_event) && !has_section_witness(cut.last_event))
      {
        const auto &spline = *support.spline;
        const auto domain = spline_domain(spline);
        const bool reversed = cut.start > cut.end;
        if (domain && domain->min == std::min(cut.start, cut.end) &&
            domain->max == std::max(cut.start, cut.end) && domain->min == spline.knots.front() &&
            domain->max == spline.knots.back())
        {
          const Vec3 a = vertex(result->model, reversed ? last : first)->position;
          const Vec3 b = vertex(result->model, reversed ? first : last)->position;
          const auto within_roundoff = [&](Vec3 pole, Vec3 point) {
            const double allowance = 128 * std::numeric_limits<double>::epsilon() *
                                     std::max({1., length(pole), length(point)});
            return length(pole - point) <= std::min(allowance, tolerance);
          };
          if ((a != spline.poles.front() || b != spline.poles.back()) &&
              within_roundoff(spline.poles.front(), a) && within_roundoff(spline.poles.back(), b))
          {
            // Incident cuts can start with different rounded estimates of the
            // same native root. Carry the reconciled vertex into each new
            // clamped curve before verifying its two face maps below.
            auto anchored = std::make_shared<RationalBSplineCurve>(spline);
            anchored->poles.front() = a;
            anchored->poles.back() = b;
            support.spline = std::move(anchored);
          }
        }
      }
      Model check; check.next_id = 5;
      support.id = 1;
      check.curves = {support};
      check.vertices = {{2,evaluate(support,cut.start)},{3,evaluate(support,cut.end)}};
      check.edges = {{4,1,{2,3},cut.start,cut.end}};
      if (!validate_source(check,&message))
        throw std::runtime_error("Invalid native intersection curve: "+message);
      if (!append_curve(result->model,support,cut.start,cut.end,first,last,first == last,
                         nullptr,&message)) throw std::runtime_error(message);
      if (support.kind == CurveKind::Conic && first != last) {
        // Two pieces of one section may meet at a proved tangent split.
        // Keep one carrier for an identical equation and parameter at that
        // source vertex so both incident charts see the same native trim.
        const std::array coefficients{support.origin.x, support.origin.y, support.origin.z,
                                      support.u.x, support.u.y, support.u.z,
                                      support.v.x, support.v.y, support.v.z,
                                      support.w.x, support.w.y, support.w.z};
        Edge &edge = result->model.edges.back();
        const Id allocated = edge.curve;
        for (const auto &[event, t] : {std::pair{cut.first_event, cut.start},
                                      std::pair{cut.last_event, cut.end}})
        {
          const auto &hit = attached[event_indices.at(event)].attachments;
          if (std::ranges::any_of(hit, [](const auto &entry) { return entry.tangent_quadric; })) {
            const auto key = std::tuple{event_vertices.at(event), t, coefficients};
            const auto [entry, inserted] = tangent_carriers.emplace(key, edge.curve);
            if (!inserted && entry->second != edge.curve) {
              if (edge.curve != allocated) {
                throw std::runtime_error("Tangent section has conflicting native carriers");
              }
              edge.curve = entry->second;
            }
          }
        }
        if (edge.curve != allocated) {
          for (const auto &[event, t] : {std::pair{cut.first_event, cut.start},
                                        std::pair{cut.last_event, cut.end}})
          {
            const auto key = std::tuple{event_vertices.at(event), t, coefficients};
            if (auto entry = tangent_carriers.find(key);
                entry != tangent_carriers.end() && entry->second == allocated)
            {
              entry->second = edge.curve;
            }
          }
          result->model.curves.pop_back();
          result->model.affine_source.reset();
        }
      }
      pieces.push_back(result->model.edges.back().id);
    }
    for (size_t fragment = 0; fragment < pieces.size(); ++fragment) {
      const Edge &e = *edge(result->model,pieces[fragment]);
      const auto existing = published_edges.find(e.id);
      if (existing != published_edges.end() &&
          (!cut.source_edge || published_sources.at(e.id) != cut.source_edge))
        throw std::runtime_error("Repeated interface lacks one original native source edge");
      Id key = existing != published_edges.end() ? result->cuts[existing->second].intersection : cut.id;
      if (existing == published_edges.end()) {
        if (result->cuts.size() == max_events)
          throw std::runtime_error("Intersection graph exhausted its fragment budget");
        if (fragment) {
          if (next_cut == std::numeric_limits<Id>::max())
            throw std::runtime_error("Intersection graph exhausted fragment identities");
          key = ++next_cut;
        }
      }
      const Curve &spatial = *curve(result->model,e.curve);
      IntersectionCut published{key,e.id,{}};
      std::set<Id> incident;
      bool has_boundary = false;
      for (const auto &use : cut.uses) {
        if (++occurrences > 4*max_events)
          throw std::runtime_error("Intersection cut graph exceeds its incidence budget");
        if (!faces.contains(use.face) || !use.parameter_curve)
          throw std::runtime_error("Intersection curve requires source faces and parameter maps");
        if (!incident.insert(use.face).second && cut.source_edge)
          throw std::runtime_error("Reused interfaces require distinct incident source faces");
        const Surface &s = *surfaces.at(faces.at(use.face)->surface);
        const Curve *profile = profiles.contains(s.curve) ? profiles.at(s.curve) : nullptr;
        const Curve *other = profiles.contains(s.other_curve) ? profiles.at(s.other_curve) : nullptr;
        const bool anchor_map = !cut.source_edge &&
                                (s.kind == SurfaceKind::Cone ||
                                 (s.kind == SurfaceKind::Plane && spatial.kind == CurveKind::BSpline));
        const auto map = anchor_map ? anchor_fitted_map(use.face, e, use.parameter_curve) :
                                      use.parameter_curve;
        if (check_parameter_curve(spatial,*map,s,e,use.tolerance,profile,other).status !=
            ParameterCurveStatus::Verified)
          throw std::runtime_error("Intersection curve disagrees with an incident face parameter map");
        const bool reverse = cut.source_edge && ((e.start < e.end) != (cut.start < cut.end));
        IntersectionFaceArc arc{use.face,{e.id,use.reversed != reverse,map,use.tolerance},
                                use.source_boundary};
        detail::require_boundary_role(*face(result->model,use.face),arc,boundary_visits);
        has_boundary |= use.source_boundary;
        published.uses.push_back(std::move(arc));
      }
      if (incident.size() < 2 || (cut.source_edge ? !has_boundary : has_boundary))
        throw std::runtime_error("Intersection cut requires paired incidences and valid source-edge roles");
      if (existing == published_edges.end()) {
        published_edges.emplace(e.id,result->cuts.size());
        published_sources.emplace(e.id,cut.source_edge);
        if (cut.source_edge) for (size_t j = 0; j < published.uses.size(); ++j)
          published_faces[e.id].emplace(published.uses[j].face,j);
        result->cuts.push_back(std::move(published));
      }
      else {
        auto &target = result->cuts[existing->second];
        auto &faces = published_faces.at(e.id);
        for (auto &arc : published.uses) {
          const auto found = faces.find(arc.face);
          if (found == faces.end()) {
            faces.emplace(arc.face,target.uses.size()); target.uses.push_back(std::move(arc));
          }
          else {
            auto &original = target.uses[found->second];
            const Curve &previous_map = *original.use.parameter_curve;
            const Curve &next_map = *arc.use.parameter_curve;
            const auto same_map = [&]() {
              if (detail::same_curve_geometry(previous_map, next_map)) {
                return true;
              }
              if (previous_map.kind != CurveKind::BSpline || next_map.kind != CurveKind::BSpline ||
                  !previous_map.spline || !next_map.spline)
              {
                return false;
              }
              const auto &a = *previous_map.spline, &b = *next_map.spline;
              if (a.degree != b.degree || a.poles.size() != b.poles.size() ||
                  a.weights.size() != b.weights.size() || a.knots.size() != b.knots.size())
              {
                return false;
              }
              // Independent face-pair discoveries can project the same
              // original trim into identical spline charts.
              for (size_t i = 0; i < a.knots.size(); ++i) {
                reuse_visit();
                if (a.knots[i] != b.knots[i]) {
                  return false;
                }
              }
              for (size_t i = 0; i < a.poles.size(); ++i) {
                reuse_visit();
                if (a.poles[i] != b.poles[i] || a.weights[i] != b.weights[i]) {
                  return false;
                }
              }
              return true;
            };
            if (original.source_boundary != arc.source_boundary || original.use.reversed != arc.use.reversed ||
                !same_map())
              throw std::runtime_error("Repeated native interface has conflicting face incidence or chart");
            original.use.parameter_tolerance = std::min(original.use.parameter_tolerance,arc.use.parameter_tolerance);
          }
        }
      }
      result->cut_sources.push_back({cut.id,key});
    }
  }
  for (auto &cut : result->cuts) if (published_sources.at(cut.edge))
    std::sort(cut.uses.begin(),cut.uses.end(),[](const auto &a,const auto &b) { return a.face < b.face; });
  if (std::any_of(rounded_section_anchors.begin(), rounded_section_anchors.end(),
                  [](const auto &anchor) { return !anchor.second; }))
  {
    throw std::runtime_error("Rounded line attachment does not belong to the cut endpoint");
  }
  if (!validate_source(result->model,&message))
    throw std::runtime_error("Invalid shared intersection cut graph: "+message);
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}

}  // namespace blender::solid
