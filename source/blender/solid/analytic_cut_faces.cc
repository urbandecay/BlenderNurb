/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_face_regions.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "native_endpoint_jet.hh"
#include "regular_surface_cuts.hh"
#include "SOL_spline.hh"
#include "analytic_operand_internal.hh"
#include "boundary_interface.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "shared_curve_trims.hh"
#include "spline_plane_face.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {
bool valid_cut_policy(const AnalyticCutFaceOptions &options)
{
  const auto &policy = options.crossings;
  return options.max_fragments && options.max_fragments <= 131072 &&
      policy.distance_tolerance > 0 && std::isfinite(policy.distance_tolerance) &&
      policy.angle_tolerance > 0 && policy.angle_tolerance < 1 && std::isfinite(policy.angle_tolerance) &&
      policy.max_pairs && policy.max_pairs <= 1000000 && policy.max_events && policy.max_events <= 1000000 &&
      policy.max_junction_visits && policy.max_junction_visits <= 16777216;
}

template<typename Visit>
bool exact_planar_cut_map(const Curve &spatial, const Curve &map, const Surface &plane, Visit &&visit)
{
  if (spatial.kind != map.kind) {
    return false;
  }
  const auto lift = [&](Vec3 point, Vec3 uv, Vec3 origin) {
    if (uv.z != 0) {
      return false;
    }
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      if (detail::exact::product_sum_sign(
              {{origin[axis]}, {plane.u[axis], uv.x}, {plane.v[axis], uv.y}, {-point[axis]}}) != 0)
      {
        return false;
      }
    }
    return true;
  };
  if (spatial.kind == CurveKind::Conic) {
    return lift(spatial.origin, map.origin, plane.origin) && lift(spatial.u, map.u, {}) &&
           lift(spatial.v, map.v, {});
  }
  if (spatial.kind != CurveKind::BSpline || !spatial.spline || !map.spline) {
    return false;
  }
  const RationalBSplineCurve &s = *spatial.spline, &m = *map.spline;
  if (s.degree != m.degree || s.poles.size() != m.poles.size() ||
      s.weights.size() != m.weights.size() || s.knots.size() != m.knots.size())
  {
    return false;
  }
  for (size_t i = 0; i < s.knots.size(); ++i) {
    visit();
    if (s.knots[i] != m.knots[i]) {
      return false;
    }
  }
  for (size_t i = 0; i < s.poles.size(); ++i) {
    if (s.weights[i] != m.weights[i] || !lift(s.poles[i], m.poles[i], plane.origin)) {
      return false;
    }
  }
  return true;
}

template<typename Visit>
bool remove_dangling_planar_contacts(IntersectionGraphPartition &partition, Visit &&visit)
{
  auto &graph = partition.graph;
  const IdIndex<Edge> edges(graph.model.edges);
  const IdIndex<Curve> curves(graph.model.curves);
  const IdIndex<Face> faces(graph.model.faces);
  const IdIndex<Surface> supports(graph.model.surfaces);
  std::map<Id, std::map<Id, size_t>> contacts;
  std::map<Id, Id> candidates;
  for (const IntersectionCut &cut : graph.cuts) {
    visit();
    if (cut.uses.size() != 3) continue;
    const auto &edge = *edges.at(cut.edge);
    const auto &curve = *curves.at(edge.curve);
    if (edge.vertices[0] == edge.vertices[1] ||
        (curve.kind != CurveKind::Line &&
         (curve.kind != CurveKind::BSpline || curve.spline->degree != 1 ||
          curve.spline->poles.size() != 2)))
    {
      continue;
    }
    Id interior = 0;
    size_t border_count = 0;
    for (const auto &use : cut.uses) {
      if (use.source_boundary) ++border_count;
      else interior = use.face;
    }
    if (border_count != 2 || supports.at(faces.at(interior)->surface)->kind != SurfaceKind::Plane) {
      continue;
    }
    candidates.emplace(cut.intersection, interior);
    for (Id v : edge.vertices) contacts[interior].try_emplace(v, 0);
  }
  if (candidates.empty()) return false;

  // Crossings and edge partitions are already resolved. A straight arc with
  // a free end in the plane interior cannot disconnect the face material.
  // Edge partitions at its attached end still remain in the source model.
  const auto count = [&](auto &vertices, Id edge) {
    visit();
    for (Id v : edges.at(edge)->vertices) {
      const auto found = vertices.find(v);
      if (found != vertices.end()) ++found->second;
    }
  };
  for (const auto &cut : graph.cuts) {
    for (const auto &use : cut.uses) {
      visit();
      const auto where = contacts.find(use.face);
      if (where != contacts.end()) count(where->second, cut.edge);
    }
  }
  for (auto &[id, vertices] : contacts) {
    const Face &face = *faces.at(id);
    const auto loop = [&](const auto &boundary) {
      for (const Coedge &use : boundary) count(vertices, use.edge);
    };
    loop(face.outer);
    for (const auto &hole : face.holes) loop(hole);
  }
  std::set<Id> removed;
  std::erase_if(graph.cuts, [&](const IntersectionCut &cut) {
    visit();
    const auto candidate = candidates.find(cut.intersection);
    if (candidate == candidates.end()) return false;
    const auto &vertices = contacts.at(candidate->second);
    const auto &ends = edges.at(cut.edge)->vertices;
    if (vertices.at(ends[0]) != 1 && vertices.at(ends[1]) != 1) return false;
    removed.insert(cut.intersection);
    return true;
  });
  if (removed.empty()) return false;
  std::erase_if(partition.fragments, [&](const IntersectionCutFragment &fragment) {
    visit();
    return removed.contains(fragment.intersection);
  });
  return true;
}

template<typename Visit>
std::optional<double> section_line_parameter(const Curve &line,
                                              const Vec3 point,
                                              const double tolerance,
                                              Visit &&visit)
{
  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(line.u[i]) > std::abs(line.u[axis])) {
      axis = i;
    }
  }
  if (line.u[axis] == 0) {
    return {};
  }
  const double t = double(((long double)point[axis] - line.origin[axis]) / line.u[axis]);
  if (!std::isfinite(t)) {
    return {};
  }
  // The caller has established ownership on the original section. This is
  // only the parameter of its already identified vertex on the new carrier.
  if (detail::exact_curve_point(line, t, point, visit) ||
      length(evaluate(line, t) - point) <= tolerance / 16)
  {
    return t;
  }
  return {};
}

template<typename Visit>
std::vector<detail::PlanarFaceRefinement> extend_planar_tangent_sections(
    IntersectionGraphResult &graph, const PlanarCutCrossingOptions &policy, Visit &&visit)
{
  struct Extension {
    Id face, carrier, tip;
    double start, end;
  };
  std::vector<detail::PlanarFaceRefinement> refinements;
  std::vector<Extension> extensions;
  std::vector<IntersectionEvent> events;
  const IdIndex<Edge> edges(graph.model.edges);
  const IdIndex<Curve> curves(graph.model.curves);
  const IdIndex<Face> faces(graph.model.faces);
  const IdIndex<Surface> surfaces(graph.model.surfaces);
  const IdIndex<Vertex> vertices(graph.model.vertices);
  std::map<Id, size_t> uses_per_face;
  std::set<Id> cut_edges;
  for (const IntersectionCut &cut : graph.cuts) {
    visit();
    cut_edges.insert(cut.edge);
    for (const auto &use : cut.uses) {
      visit();
      ++uses_per_face[use.face];
    }
  }
  Id next_event = 0;
  for (const IntersectionVertex &known : graph.vertices) {
    visit();
    next_event = std::max(next_event, known.event);
  }
  for (const IntersectionCut &cut : graph.cuts) {
    visit();
    if (cut.uses.size() != 2 || cut.uses[0].source_boundary || cut.uses[1].source_boundary) {
      continue;
    }
    const Edge &contact = *edges.at(cut.edge);
    const Curve &carrier = *curves.at(contact.curve);
    const Face *flat = faces.at(cut.uses[0].face), *curved = faces.at(cut.uses[1].face);
    if (surfaces.at(flat->surface)->kind != SurfaceKind::Plane) {
      std::swap(flat, curved);
    }
    const Surface &plane = *surfaces.at(flat->surface), &wall = *surfaces.at(curved->surface);
    // A sole interior cut cannot cross another cut on the planar face after
    // we extend it. Split other graphs only when their full incidence is known.
    if (carrier.kind != CurveKind::Line || plane.kind != SurfaceKind::Plane ||
        wall.kind != SurfaceKind::Cylinder || uses_per_face.at(flat->id) != 1)
    {
      continue;
    }
    using detail::exact::line_plane_sign;
    const Curve radial{0, CurveKind::Conic, wall.origin, wall.u, wall.v};
    const Curve axis{0, CurveKind::Line, plane.origin, wall.w};
    const auto side = conic_plane_support_side(radial, plane);
    if (!side || !*side || conic_plane_support_strict_side(radial, plane) != 0 ||
        line_plane_sign(plane, axis, 1) != 0)
    {
      continue;
    }
    std::array<bool, 2> attached{};
    const auto scan = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        visit();
        const auto ends = edges.at(use.edge)->vertices;
        for (int i = 0; i < 2; ++i) {
          attached[i] |= ends[0] == contact.vertices[i] || ends[1] == contact.vertices[i];
        }
      }
    };
    scan(flat->outer);
    for (const auto &hole : flat->holes) {
      scan(hole);
    }
    if (attached[0] == attached[1]) {
      continue;
    }
    const int anchor = attached[0] ? 0 : 1;
    const Id base = contact.vertices[anchor], tip = contact.vertices[1 - anchor];
    const Vec3 base_point = vertices.at(base)->position, tip_point = vertices.at(tip)->position;
    const double start = anchor ? contact.start : contact.end;
    const auto coincidence = intersect_line_quadric(carrier, contact, wall);
    if (!coincidence || coincidence->state != EdgePlaneState::Coincident ||
        line_plane_sign(plane, carrier, 0) != 0 || line_plane_sign(plane, carrier, 1) != 0 ||
        length(evaluate(carrier, start) - tip_point) > policy.distance_tolerance / 16 ||
        length(evaluate(carrier, anchor ? contact.end : contact.start) - base_point) >
            policy.distance_tolerance / 16)
    {
      continue;
    }
    std::optional<Surface> transverse;
    for (int i = 0; i < 3; ++i) {
      Vec3 direction{};
      direction[i] = 1;
      const Curve probe{0, CurveKind::Line, plane.origin, direction};
      if (const auto sign = line_plane_sign(plane, probe, 1); sign && *sign) {
        transverse = Surface{0, SurfaceKind::Plane, carrier.origin, carrier.u, direction};
        break;
      }
    }
    if (!transverse) {
      continue;
    }
    BoundaryPlaneOptions options;
    options.tolerance = {policy.distance_tolerance, policy.angle_tolerance};
    options.max_events = std::min(options.max_events, policy.max_events);
    const auto section = section_planar_face(graph.model, flat->id, *transverse, options);
    if (section.status != BoundaryPlaneStatus::Resolved || !section.curve) {
      continue;
    }
    const auto location = section_line_parameter(
        *section.curve, tip_point, policy.distance_tolerance, visit);
    if (!location) {
      continue;
    }
    const IntersectionEvent *exit = nullptr;
    for (const auto &interval : section.segments) {
      visit();
      if (interval.source_edge || !(interval.start < *location && *location < interval.end)) {
        continue;
      }
      const auto &first = section.events[interval.first_event - 1];
      const auto &last = section.events[interval.last_event - 1];
      exit = first.vertex == base ? &last : last.vertex == base ? &first : nullptr;
      break;
    }
    if (!exit || exit->attachments.empty()) {
      continue;
    }
    IntersectionEvent resolved_exit = *exit;
    bool proved_exit = true;
    for (auto &attachment : resolved_exit.attachments) {
      visit();
      const Edge &trim = *edges.at(attachment.edge);
      const Curve &border = *curves.at(trim.curve);
      if (cut_edges.contains(attachment.edge)) {
        proved_exit = false;
        break;
      }
      if (border.kind == CurveKind::Conic) {
        const auto jet = detail::native_endpoint_jet(border, attachment.parameter, 1);
        proved_exit &= jet && detail::same_jet_point(*jet, {resolved_exit.position, {}, {}, {}});
      }
      else if (!detail::exact_curve_point(border, attachment.parameter, resolved_exit.position, visit))
      {
        // A unique border root of the transverse plane also lies on the
        // original tangent generator. Carry its double-root witness into
        // the topology transaction when the Cartesian point itself rounds.
        const auto root = detail::line_quadric_tangency(border, trim, wall, &*transverse);
        if (!root || resolved_exit.vertex || resolved_exit.attachments.size() != 1 ||
            length(root->position - resolved_exit.position) > policy.distance_tolerance / 16)
        {
          proved_exit = false;
          break;
        }
        resolved_exit.position = root->position;
        attachment = {trim.id, root->parameter};
        attachment.tangent_quadric = wall.id;
      }
    }
    if (!proved_exit) {
      continue;
    }
    const auto end = section_line_parameter(
        carrier, resolved_exit.position, policy.distance_tolerance, visit);
    if (!end || *end == start) {
      continue;
    }
    if (events.size() == policy.max_events || next_event == std::numeric_limits<Id>::max()) {
      throw std::runtime_error("Planar tangent subdivision exhausted its event budget");
    }
    events.push_back(std::move(resolved_exit));
    events.back().id = ++next_event;
    extensions.push_back({flat->id, contact.curve, tip, start, *end});
  }
  if (extensions.empty()) {
    return refinements;
  }
  std::string error;
  auto split = reconcile_intersection_events(
      graph.model, events, policy.distance_tolerance, &error, policy.max_events);
  if (!split) {
    throw std::runtime_error("Planar tangent subdivision: " + error);
  }
  std::map<Id, Id> exits;
  for (const auto &entry : split->vertices) {
    visit();
    exits.emplace(entry.event, entry.vertex);
  }
  for (size_t i = 0; i < extensions.size(); ++i) {
    visit();
    const auto &extension = extensions[i];
    if (split->model.next_id == std::numeric_limits<Id>::max()) {
      throw std::runtime_error("Planar tangent subdivision exhausted native edge identities");
    }
    const Edge edge{split->model.next_id++, extension.carrier,
                    {extension.tip, exits.at(events[i].id)}, extension.start, extension.end};
    const auto map = planar_parameter_curve(*curves.at(extension.carrier), edge,
        *surfaces.at(faces.at(extension.face)->surface), policy.distance_tolerance);
    if (!map) {
      throw std::runtime_error("Planar tangent subdivision needs an exact parameter map");
    }
    split->model.edges.push_back(edge);
    refinements.push_back({extension.face, {edge.id, false, std::make_shared<const Curve>(*map),
                                             policy.distance_tolerance}});
  }
  graph.model = std::move(split->model);
  graph.vertices.insert(graph.vertices.end(), split->vertices.begin(), split->vertices.end());
  graph.aliases.insert(graph.aliases.end(), split->aliases.begin(), split->aliases.end());
  const std::map<Id, std::vector<Id>> descendants = [&]() {
    std::map<Id, std::vector<Id>> parts;
    for (const EdgePartition &entry : split->partitions) {
      visit();
      parts.emplace(entry.source, entry.edges);
    }
    return parts;
  }();
  for (EdgePartition &entry : graph.partitions) {
    std::vector<Id> pieces;
    for (Id id : entry.edges) {
      visit();
      const auto part = descendants.find(id);
      if (part == descendants.end()) {
        pieces.push_back(id);
      }
      else {
        pieces.insert(pieces.end(), part->second.begin(), part->second.end());
      }
    }
    entry.edges = std::move(pieces);
  }
  graph.partitions.insert(graph.partitions.end(), split->partitions.begin(), split->partitions.end());
  return refinements;
}
}
std::optional<AnalyticCutFaceRegions> detail::resolve_cut_faces(
    const IntersectionGraphResult &graph,
    std::span<const IntersectionFaceRegionRequest> requests,
    AnalyticCutFaceOptions options,
    bool complete_pairs,
    std::string *error,
    bool align_planar_endpoints) try
{
  auto policy = options.crossings;
  policy.resolve_exact_endpoint_sectors = complete_pairs;
  if (requests.empty() || requests.size() > 4096 || graph.cuts.empty() ||
      !valid_cut_policy(options) || graph.cuts.size() > options.max_fragments)
    throw std::runtime_error("Invalid analytic cut-face policy or batch size");
  std::string message;
  if (!validate_source(graph.model,&message)) throw std::runtime_error(message);
  size_t visits = 0;
  auto visit = [&]() {
    if (visits == policy.max_junction_visits)
      throw std::runtime_error("Analytic cut-face aggregate visit budget exceeded");
    ++visits;
  };
  std::map<Id,bool> requested;
  bool has_spline = false;
  for (const auto &request : requests) {
    visit(); const Face *f = face(graph.model,request.face);
    const Surface *s = f ? surface(graph.model,f->surface) : nullptr;
    if (!s || !requested.emplace(request.face,false).second ||
        request.options.tolerance != policy.distance_tolerance)
      throw std::runtime_error("Analytic cut faces need distinct valid requests and matching tolerances");
    if (s->kind != SurfaceKind::Plane && s->kind != SurfaceKind::Sphere &&
        s->kind != SurfaceKind::Cylinder && s->kind != SurfaceKind::Cone &&
        s->kind != SurfaceKind::BSpline)
      throw std::runtime_error("Unsupported analytic cut-face support");
    has_spline |= s->kind == SurfaceKind::BSpline;
    if (s->kind != SurfaceKind::Plane && !request.domain)
      throw std::runtime_error("Curved cut faces require explicit regular charts");
  }
  std::map<Id,std::vector<Id>> incident;
  std::map<Id,const Edge *> cut_edges;
  std::set<Id> reused_cuts;
  bool has_fitted_cut = false, has_analytic_anchor = false, has_planar_cut = false;
  for (const auto &cut : graph.cuts) {
    visit(); const Edge *e = edge(graph.model,cut.edge);
    if (!e || !cut.intersection || !cut_edges.emplace(cut.intersection,e).second)
      throw std::runtime_error("Invalid analytic cut identity or native edge");
    const CurveKind kind = curve(graph.model, e->curve)->kind;
    has_fitted_cut |= kind == CurveKind::BSpline;
    has_analytic_anchor |= kind == CurveKind::Conic;
    for (const auto &arc : cut.uses) {
      visit(); const auto found = requested.find(arc.face);
      if (found == requested.end()) throw std::runtime_error("Analytic requests omit an incident cut face");
      if (arc.source_boundary) {
        reused_cuts.insert(cut.intersection);
      }
      found->second = true; incident[arc.face].push_back(cut.intersection);
      const SurfaceKind support = surface(graph.model, face(graph.model, arc.face)->surface)->kind;
      has_planar_cut |= support == SurfaceKind::Plane;
      has_analytic_anchor |= kind == CurveKind::Line && support == SurfaceKind::Cylinder;
    }
  }
  for (const auto &[id,used] : requested) {
    (void)id;
    if (!used) throw std::runtime_error("Analytic request includes a face without cuts");
  }
  std::optional<IntersectionGraphResult> fitted_graph;
  std::map<Id, IntersectionCut *> fitted_cuts;
  auto reconstruct = [&](std::span<const IntersectionEvent> events, size_t compared) {
    auto partition = partition_intersection_graph(fitted_graph ? *fitted_graph : graph,events,policy.distance_tolerance,
        &message,policy.max_events,options.max_fragments);
    if (!partition)
      throw std::runtime_error("Analytic cut partition: " + message);
    AnalyticCutFaceRegions result;
    std::vector<IntersectionFaceRegionRequest> remaining_requests;
    auto active_requests = requests;
    if (complete_pairs && remove_dangling_planar_contacts(*partition, visit)) {
      std::set<Id> active_faces;
      for (const auto &cut : partition->graph.cuts)
        for (const auto &use : cut.uses) {
          visit();
          active_faces.insert(use.face);
        }
      for (const auto &request : requests) {
        if (active_faces.contains(request.face))
          remaining_requests.push_back(request);
      }
      active_requests = remaining_requests;
    }
    if (std::ranges::none_of(active_requests, &IntersectionFaceRegionRequest::reconstruct)) {
      result.regions.model = std::move(partition->graph.model);
      result.regions.offsets = {0};
    }
    else {
      const auto refinements = complete_pairs ?
          extend_planar_tangent_sections(partition->graph, policy, visit) :
          std::vector<PlanarFaceRefinement>{};
      auto regions = detail::split_intersection_faces(
          partition->graph, active_requests, refinements, &message);
      if (!regions)
        throw std::runtime_error("Analytic face reconstruction: " + message);
      result.regions = std::move(*regions);
      for (const auto &request : active_requests) {
        if (request.reconstruct) result.source_faces.push_back(request.face);
      }
    }
    result.cuts = std::move(partition->graph.cuts);
    result.fragments = std::move(partition->fragments);
    result.junction_changes = {std::move(partition->graph.vertices),std::move(partition->graph.aliases),
                               std::move(partition->graph.partitions)};
    result.compared_pairs = compared;
    result.junction_visits = visits;
    return result;
  };
  if (options.junctions_already_resolved) {
    return reconstruct({}, 0);
  }
  const bool can_align_planar_cuts =
      align_planar_endpoints && has_spline && !has_analytic_anchor && has_planar_cut;
  if (complete_pairs && has_fitted_cut &&
      (!has_spline || has_analytic_anchor || can_align_planar_cuts))
  {
    // Resolve fitted cuts in the same chart the face splitter will use.
    // Fit endpoints may share an existing native vertex with an analytic cut.
    fitted_graph = graph;
    IntersectionGraphResult &fixed = *fitted_graph;
    for (auto &cut : fixed.cuts)
      fitted_cuts.emplace(cut.intersection, &cut);
    for (const auto &[face_id, ids] : incident) {
      const Face &f = *face(fixed.model, face_id);
      const Surface &s = *surface(fixed.model, f.surface);
      if (can_align_planar_cuts && s.kind != SurfaceKind::Plane) {
        continue;
      }
      const Curve *profile = curve(fixed.model, s.curve);
      const Curve *other_profile = curve(fixed.model, s.other_curve);
      const auto arc_on_face = [&](Id id) -> IntersectionFaceArc & {
        auto &cut = *fitted_cuts.at(id);
        return *std::find_if(cut.uses.begin(), cut.uses.end(), [&](const auto &arc) {
          return arc.face == face_id;
        });
      };
      struct ChartEndpoint {
        std::optional<Vec3> line;
        std::optional<Vec3> spline;
        Id first_spline = 0;
        bool consistent_lines = true;
      };
      std::map<Id, ChartEndpoint> planar_endpoints;
      if (has_spline && s.kind == SurfaceKind::Plane) {
        for (Id id : ids) {
          visit();
          const auto &map = arc_on_face(id).use.parameter_curve;
          if (!map || (map->kind != CurveKind::Line && map->kind != CurveKind::BSpline)) {
            continue;
          }
          const Edge &e = *cut_edges.at(id);
          for (int end = 0; end < 2; ++end) {
            auto &endpoint = planar_endpoints[e.vertices[end]];
            const Vec3 value = evaluate(*map, end ? e.end : e.start);
            if (map->kind == CurveKind::Line) {
              endpoint.consistent_lines &= !endpoint.line || *endpoint.line == value;
              endpoint.line = value;
            }
            else if (!endpoint.first_spline || id < endpoint.first_spline) {
              endpoint.spline = value;
              endpoint.first_spline = id;
            }
          }
        }
      }
      for (Id id : ids) {
        visit();
        const Edge &e = *cut_edges.at(id);
        const Curve &c = *curve(fixed.model, e.curve);
        if (c.kind != CurveKind::BSpline)
          continue;
        auto &arc = arc_on_face(id);
        if (has_spline &&
            (arc.source_boundary || !arc.use.parameter_curve || !arc.use.parameter_curve->spline))
        {
          continue;
        }
        const bool reused = reused_cuts.contains(id);
        if (arc.use.parameter_curve &&
            (arc.use.parameter_curve->kind == CurveKind::Line ||
             (reused && arc.use.parameter_curve->kind == CurveKind::BSpline)))
        {
          // Reused cuts keep the native parameterization on the active trim.
          // New cuts still follow the fitter's full-range endpoint checks.
          const size_t remaining = std::min(size_t(1048576), policy.max_junction_visits - visits);
          const auto correspondence = check_parameter_curve(c,
                                                            *arc.use.parameter_curve,
                                                            s,
                                                            e,
                                                            arc.use.parameter_tolerance,
                                                            profile,
                                                            other_profile,
                                                            remaining);
          visits += correspondence.visited;
          if (correspondence.status != ParameterCurveStatus::Verified) {
            throw std::runtime_error("Original cut map failed whole-interval correspondence");
          }
          size_t work = policy.max_junction_visits - visits;
          if (!detail::simple_fitted_uv(*arc.use.parameter_curve, e, work)) {
            throw std::runtime_error("Original cut map could not prove a simple arc");
          }
          visits = policy.max_junction_visits - work;
          continue;
        }
        if (!arc.use.parameter_curve || !arc.use.parameter_curve->spline)
          throw std::runtime_error("A fitted surface cut needs a native spline map");
        auto data = *arc.use.parameter_curve->spline;
        const auto domain = *spline_domain(data);
        if (e.start != domain.min || e.end != domain.max || data.knots.front() != domain.min ||
            data.knots.back() != domain.max)
        {
          if (has_spline) {
            continue;
          }
          throw std::runtime_error(
              "Fitted intersection map requires its complete native parameter range");
        }
        bool changed = false;
        for (int end = 0; end < 2; ++end) {
          std::optional<Vec3> canonical;
          std::vector<Vec3> fitted_endpoints;
          for (Id other : ids) {
            visit();
            if (other == id)
              continue;
            const Edge &there = *cut_edges.at(other);
            // The analytic chart endpoint anchors a fitted cut at the same
            // graph vertex, including a generator on a cylindrical chart.
            const CurveKind other_kind = curve(fixed.model, there.curve)->kind;
            if (has_spline && other_kind != CurveKind::Conic &&
                !(other_kind == CurveKind::Line && s.kind == SurfaceKind::Cylinder))
            {
              continue;
            }
            for (int j = 0; j < 2; ++j) {
              if (e.vertices[end] != there.vertices[j])
                continue;
              const auto &other_use = arc_on_face(other).use;
              if (!other_use.parameter_curve)
                throw std::runtime_error("Mapped intersection has an unmapped adjacent edge");
              const auto value = evaluate(*other_use.parameter_curve, j ? there.end : there.start);
              if (other_kind == CurveKind::BSpline &&
                  other_use.parameter_curve->kind == CurveKind::BSpline)
              {
                fitted_endpoints.push_back(value);
                continue;
              }
              if (canonical && *canonical != value)
                throw std::runtime_error("Several incompatible maps name one fitted endpoint");
              canonical = value;
            }
          }
          // The native graph already identified the shared vertex. Prefer the
          // analytic map there, allowing roundoff in independently fitted maps.
          const bool anchored = canonical.has_value();
          for (const Vec3 &value : fitted_endpoints) {
            if (!canonical) {
              canonical = value;
              continue;
            }
            const double allowance = anchored ?
                128 * std::numeric_limits<double>::epsilon() *
                    std::max({1., length(value), length(*canonical)}) : 0;
            if (length(value - *canonical) > allowance) {
              throw std::runtime_error("Several incompatible maps name one fitted endpoint");
            }
          }
          Vec3 &control = end ? data.poles.back() : data.poles.front();
          // Independent planar projections can round a shared vertex to
          // different coordinates. Choose one existing chart value at that
          // native vertex, then recheck the adjusted spline over its domain.
          if (!canonical) {
            const auto found = planar_endpoints.find(e.vertices[end]);
            if (found != planar_endpoints.end() && found->second.consistent_lines) {
              const ChartEndpoint &endpoint = found->second;
              const auto &candidate = endpoint.line ? endpoint.line : endpoint.spline;
              if (candidate) {
                const double allowance = 128 * std::numeric_limits<double>::epsilon() *
                                         std::max({1., length(control), length(*candidate)});
                if (length(control - *candidate) <= allowance) {
                  canonical = candidate;
                }
              }
            }
          }
          if (!canonical)
            continue;
          if (length(control - *canonical) > 1e-10)
            throw std::runtime_error("Mapped endpoint is outside its fitted chart allowance");
          changed |= control != *canonical;
          control = *canonical;
        }
        if (has_spline && !changed) {
          continue;
        }
        const Curve map = bspline_curve(data).value();
        if (check_parameter_curve(c, map, s, e, arc.use.parameter_tolerance, profile,
                                  other_profile).status !=
            ParameterCurveStatus::Verified)
          throw std::runtime_error("Aligned fitted map failed whole-interval correspondence");
        const size_t available_work = policy.max_junction_visits - visits;
        size_t work = available_work;
        if (!detail::simple_fitted_uv(map, e, work))
          throw std::runtime_error("Fitted cut map could not prove a simple arc");
        visits += available_work - work;
        arc.use.parameter_curve = std::make_shared<const Curve>(map);
      }
    }
  }
  if (fitted_graph && !has_spline) {
    const IntersectionGraphResult &fixed = *fitted_graph;
    std::optional<std::map<Id, Edge>> original_trims;
    const auto original_boundary = [&](const Edge &part) -> const Edge & {
      if (!original_trims) {
        original_trims.emplace();
        const IdIndex<Edge> edges(fixed.model.edges);
        for (const EdgePartition &group : graph.partitions) {
          visit();
          if (group.edges.empty()) {
            throw std::runtime_error("Fitted cut is missing its original boundary fragments");
          }
          const Edge *first = edges.at(group.edges.front());
          const Edge *last = edges.at(group.edges.back());
          if (!first || !last) {
            throw std::runtime_error("Fitted cut uses an unpublished original boundary fragment");
          }
          const Edge original{group.source, first->curve,
                              {first->vertices[0], last->vertices[1]}, first->start, last->end};
          double t = original.start;
          Id vertex = original.vertices[0];
          for (Id id : group.edges) {
            visit();
            const Edge *next = edges.at(id);
            if (!next || next->curve != original.curve || next->start != t ||
                next->vertices[0] != vertex ||
                (next->start < next->end) != (original.start < original.end) ||
                !original_trims->emplace(id, original).second)
            {
              throw std::runtime_error("Fitted cut has inconsistent original boundary fragments");
            }
            t = next->end;
            vertex = next->vertices[1];
          }
        }
      }
      const auto found = original_trims->find(part.id);
      return found == original_trims->end() ? part : found->second;
    };
    const auto native_pair_separated = [&](const Surface &plane,
                                           Id a_id,
                                           Id b_id,
                                           const Curve &a_map,
                                           const Curve &b_map) {
      if (plane.kind != SurfaceKind::Plane || !reused_cuts.contains(a_id) ||
          !reused_cuts.contains(b_id))
      {
        return false;
      }
      const Edge &a = *cut_edges.at(a_id), &b = *cut_edges.at(b_id);
      const Curve &ac = *curve(fixed.model, a.curve), &bc = *curve(fixed.model, b.curve);
      const bool spline_first = ac.kind == CurveKind::BSpline && bc.kind == CurveKind::Conic;
      if (!spline_first && !(bc.kind == CurveKind::BSpline && ac.kind == CurveKind::Conic)) {
        return false;
      }
      const Edge &spline = spline_first ? a : b, &conic = spline_first ? b : a;
      const Edge &whole_spline = original_boundary(spline);
      const Edge &whole_conic = original_boundary(conic);
      const size_t before = policy.max_junction_visits - visits;
      size_t work = before;
      auto crossings = detail::planar_spline_conic_crossings(
          spline_first ? ac : bc, whole_spline, spline_first ? bc : ac, whole_conic, plane,
          policy.distance_tolerance, work);
      visits += before - work;
      if (!crossings) {
        return false;
      }
      if (!exact_planar_cut_map(ac, a_map, plane, visit) ||
          !exact_planar_cut_map(bc, b_map, plane, visit))
      {
        // A translated chart can round a control point. Require the same
        // complete root inventory in the actual saved maps before using the
        // original trim parameters for the endpoint identities.
        for (bool first : {true, false}) {
          const Curve &curve = first ? ac : bc, &map = first ? a_map : b_map;
          const Edge &trim = first == spline_first ? whole_spline : whole_conic;
          const size_t available = std::min(size_t(1048576), policy.max_junction_visits - visits);
          if (!available) {
            return false;
          }
          const auto fit = check_parameter_curve(
              curve, map, plane, trim, policy.distance_tolerance, nullptr, nullptr, available);
          visits += fit.visited;
          if (fit.status != ParameterCurveStatus::Verified) {
            return false;
          }
        }
        const Curve &spline_map = spline_first ? a_map : b_map;
        const Curve &conic_map = spline_first ? b_map : a_map;
        const Surface uv{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
        const double uv_tolerance = policy.distance_tolerance /
                                    std::max(1., length(plane.u) + length(plane.v));
        const size_t available = policy.max_junction_visits - visits;
        work = available;
        const auto chart = detail::planar_spline_conic_crossings(
            spline_map, whole_spline, conic_map, whole_conic, uv, uv_tolerance, work);
        visits += available - work;
        if (!chart || chart->size() != crossings->size()) {
          return false;
        }
        const auto unite = [](std::array<double, 2> &range, const std::array<double, 2> &candidate) {
          if (range[1] < candidate[0] || candidate[1] < range[0]) {
            return false;
          }
          range = {std::min(range[0], candidate[0]), std::max(range[1], candidate[1])};
          return true;
        };
        for (size_t i = 0; i < chart->size(); ++i) {
          visit();
          auto &spatial = (*crossings)[i];
          const auto &mapped = (*chart)[i];
          if (!unite(spatial.spline_bracket, mapped.spline_bracket) ||
              !unite(spatial.conic_bracket, mapped.conic_bracket) ||
              (i && (*crossings)[i - 1].spline_bracket[1] >= spatial.spline_bracket[0]))
          {
            return false;
          }
        }
      }
      const auto outside = [](const Edge &trim, const std::array<double, 2> &range) {
        const auto [lo, hi] = std::minmax(trim.start, trim.end);
        return range[1] < lo || hi < range[0];
      };
      const auto endpoint = [](const Edge &trim, double t) -> Id {
        return t == trim.start ? trim.vertices[0] : t == trim.end ? trim.vertices[1] : 0;
      };
      for (const auto &crossing : *crossings) {
        visit();
        if (outside(spline, crossing.spline_bracket) || outside(conic, crossing.conic_bracket)) {
          continue;
        }
        const Id vertex = endpoint(spline, crossing.event.attachments.front().parameter);
        if (!vertex || endpoint(conic, crossing.event.attachments.back().parameter) != vertex) {
          return false;
        }
      }
      return true;
    };
    size_t resolved_pairs = 0;
    for (const auto &[face_id, ids] : incident) {
      const auto arc_on_face = [&](Id id) -> const IntersectionFaceArc & {
        const auto &cut = *fitted_cuts.at(id);
        return *std::find_if(cut.uses.begin(), cut.uses.end(), [&](const auto &arc) {
          return arc.face == face_id;
        });
      };
      for (size_t i = 0; i < ids.size(); ++i)
        for (size_t j = i + 1; j < ids.size(); ++j) {
          const Edge &a = *cut_edges.at(ids[i]), &b = *cut_edges.at(ids[j]);
          if (curve(fixed.model, a.curve)->kind != CurveKind::BSpline &&
              curve(fixed.model, b.curve)->kind != CurveKind::BSpline)
            continue;
          visit();
          const auto &am = arc_on_face(ids[i]).use.parameter_curve;
          const auto &bm = arc_on_face(ids[j]).use.parameter_curve;
          if (!am || !bm) {
            throw std::runtime_error("Fitted cut pair needs two parameter maps");
          }
          if (++resolved_pairs > policy.max_pairs) {
            throw std::runtime_error("Fitted cut pair budget exceeded");
          }
          const Surface &support = *surface(fixed.model, face(fixed.model, face_id)->surface);
          if (native_pair_separated(support, ids[i], ids[j], *am, *bm)) {
            continue;
          }
          const size_t before = policy.max_junction_visits - visits;
          size_t fitted_work = before;
          if (!detail::fitted_uv_interiors_separate(*am, a, *bm, b, fitted_work)) {
            throw std::runtime_error("Fitted cut interiors were not resolved on face " +
                                     std::to_string(face_id));
          }
          visits += before - fitted_work;
        }
    }
    IntersectionGraphResult analytic = fixed;
    std::erase_if(analytic.cuts, [&](const IntersectionCut &cut) {
      return curve(analytic.model, edge(analytic.model, cut.edge)->curve)->kind ==
             CurveKind::BSpline;
    });
    auto remaining = policy;
    remaining.max_junction_visits = policy.max_junction_visits - visits;
    const auto flat = discover_planar_mixed_cut_crossings(analytic, remaining);
    visits += flat.junction_visits;
    remaining.max_junction_visits = policy.max_junction_visits - visits;
    const auto curved = discover_quadric_cut_crossings(analytic, remaining);
    visits += curved.junction_visits;
    if (flat.status != PlanarCutCrossings::Status::Resolved ||
        curved.status != QuadricCutCrossings::Status::Resolved || !flat.events.empty() ||
        !curved.events.empty())
    {
      throw std::runtime_error("Analytic cuts near a fitted edge need junction resolution: " +
                               flat.message + " / " + curved.message);
    }
    if (resolved_pairs + flat.compared_pairs + curved.compared_pairs > policy.max_pairs)
      throw std::runtime_error("Aggregate fitted cut pair budget exceeded");
    return reconstruct({}, resolved_pairs + flat.compared_pairs + curved.compared_pairs);
  }
  if (has_spline) {
    auto remaining = policy;
    remaining.max_junction_visits -= visits;
    remaining.allow_spline_incidence = complete_pairs;
    const auto cuts = detail::discover_spline_planar_cut_crossings(
        fitted_graph ? *fitted_graph : graph, remaining);
    if (cuts.status != PlanarCutCrossings::Status::Resolved)
      throw std::runtime_error("Analytic spline crossings: " + cuts.message);
    visits += cuts.junction_visits;
    return reconstruct(cuts.events,cuts.compared_pairs);
  }
  // A pair shared by two support classes needs common root identities or
  // a certificate that the complete trims cannot introduce a new crossing.
  std::map<std::pair<Id,Id>,bool> pairs;
  std::set<std::pair<Id,Id>> shared_pairs;
  for (auto &[id,ids] : incident) {
    const bool curved = surface(graph.model,face(graph.model,id)->surface)->kind != SurfaceKind::Plane;
    std::sort(ids.begin(),ids.end());
    for (size_t i = 0; i < ids.size(); ++i) for (size_t j = i+1; j < ids.size(); ++j) {
      visit();
      const auto [it,inserted] = pairs.emplace(std::pair{ids[i],ids[j]},curved);
      if (!inserted && it->second != curved && !shared_pairs.contains(it->first)) {
        const Edge &a = *cut_edges.at(ids[i]), &b = *cut_edges.at(ids[j]);
        if (!detail::shared_curve_trims_separated(graph.model, a, b,
                                                 policy.distance_tolerance, visit) &&
            !detail::bounded_curve_trims_separated(*curve(graph.model, a.curve), a,
                                                  *curve(graph.model, b.curve), b,
                                                  policy.distance_tolerance))
          throw std::runtime_error("Analytic cut pair has unresolved cross-scope support identities");
        shared_pairs.insert(it->first);
      }
      if (pairs.size() > policy.max_pairs)
        throw std::runtime_error("Analytic cut-face aggregate pair budget exceeded");
    }
  }
  auto remaining = policy;
  if (visits == policy.max_junction_visits) throw std::runtime_error("Analytic preflight exhausted crossing work");
  remaining.max_junction_visits -= visits;
  auto planar = discover_planar_mixed_cut_crossings(graph,remaining);
  visits += planar.junction_visits;
  if (planar.status != PlanarCutCrossings::Status::Resolved)
    throw std::runtime_error("Analytic planar crossings: "+planar.message);
  if (visits == policy.max_junction_visits) throw std::runtime_error("Analytic planar crossings exhausted work");
  remaining = policy;
  remaining.max_pairs = std::max(size_t(1),policy.max_pairs-planar.compared_pairs+shared_pairs.size());
  remaining.max_events = std::max(size_t(1),policy.max_events-planar.events.size());
  remaining.max_junction_visits -= visits;
  auto curved = discover_quadric_cut_crossings(graph,remaining);
  visits += curved.junction_visits;
  if (curved.status != QuadricCutCrossings::Status::Resolved)
    throw std::runtime_error("Analytic curved crossings: "+curved.message);
  if (shared_pairs.size() > planar.compared_pairs || shared_pairs.size() > curved.compared_pairs)
    throw std::runtime_error("Certified shared pairs lost their scoped discovery coverage");
  const size_t compared = planar.compared_pairs+curved.compared_pairs-shared_pairs.size();
  if (compared > policy.max_pairs)
    throw std::runtime_error("Analytic cut-face aggregate crossing budget exceeded");
  const size_t earlier = planar.events.size();
  for (auto &event : curved.events) {
    std::optional<size_t> nearby;
    for (size_t i = 0; i < earlier; ++i) {
      visit(); const Vec3 d = event.position-planar.events[i].position;
      if (std::hypot(d.x,d.y,d.z) <= 2*policy.distance_tolerance) {
        if (nearby) throw std::runtime_error("Several cross-scope junctions remain ambiguous");
        nearby = i;
      }
    }
    if (nearby) {
      if (visits == policy.max_junction_visits) throw std::runtime_error("Analytic event join work exhausted");
      auto joined = reconcile_exact_cut_events(graph,planar.events[*nearby],event,
          policy.distance_tolerance,policy.max_junction_visits-visits);
      visits += joined.junction_visits;
      if (joined.status != PlanarCutCrossings::Status::Resolved)
        throw std::runtime_error("Analytic cross-scope join: "+joined.message);
      planar.events[*nearby] = std::move(joined.events.front()); continue;
    }
    if (planar.events.size() == policy.max_events)
      throw std::runtime_error("Analytic cut-face aggregate event budget exceeded");
    event.id = Id(planar.events.size()+1); planar.events.push_back(std::move(event));
  }
  return reconstruct(planar.events, compared);
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

std::optional<AnalyticCutFaceRegions> resolve_analytic_cut_faces(
    const IntersectionGraphResult &graph,
    std::span<const IntersectionFaceRegionRequest> requests,
    AnalyticCutFaceOptions options,
    std::string *error)
{
  return detail::resolve_cut_faces(graph, requests, options, false, error);
}
std::optional<AnalyticPairFaceRegions> split_analytic_face_pairs(
    const Model &source, std::span<const AnalyticFacePair> pairs,
    AnalyticPairRegionOptions options,std::string *error) try
{
  if (options.cuts.junctions_already_resolved)
    throw std::runtime_error("Automatic analytic pair discovery must resolve cut junctions");
  if (pairs.empty() || pairs.size() > 4096 || !valid_cut_policy(options.cuts) ||
      options.collection.discovery.tolerance.distance != options.cuts.crossings.distance_tolerance ||
      options.regions.tolerance != options.cuts.crossings.distance_tolerance ||
      !options.regions.max_visits || options.regions.max_visits > 16777216 ||
      !options.max_faces || options.max_faces > 131072)
    throw std::runtime_error("Invalid analytic pair-region policy or mismatched tolerances");
  std::map<Id,SurfaceDomain> charts;
  for (const auto &pair : pairs) for (size_t i = 0; i < 2; ++i) {
    const Face *f = face(source,pair.faces[i]);
    const Surface *s = f ? surface(source,f->surface) : nullptr;
    if (!s) throw std::runtime_error("Missing analytic pair-region face");
    if (s->kind == SurfaceKind::Plane) continue;
    const auto [it,inserted] = charts.emplace(f->id,pair.charts[i]);
    if (!inserted && (it->second.min != pair.charts[i].min || it->second.max != pair.charts[i].max))
      throw std::runtime_error("Conflicting regular charts for one analytic source face");
  }
  std::string message;
  auto graph = build_analytic_graph_batch(source,pairs,options.collection,&message);
  if (!graph) throw std::runtime_error("Analytic pair collection: "+message);
  AnalyticPairFaceRegions result;
  if (graph->cuts.empty()) {
    result.partition.regions.model = std::move(graph->model);
    result.partition.regions.offsets = {0};
    return result;
  }
  std::set<Id> incident;
  for (const auto &cut : graph->cuts) for (const auto &arc : cut.uses) incident.insert(arc.face);
  if (incident.size() > 4096 || incident.size() > options.max_faces)
    throw std::runtime_error("Analytic pair-region incident face budget exceeded");
  std::vector<IntersectionFaceRegionRequest> requests;
  for (Id id : incident) {
    std::optional<SurfaceDomain> chart;
    if (charts.contains(id)) chart = charts.at(id);
    requests.push_back({id,chart,options.regions});
  }
  auto partition = resolve_analytic_cut_faces(*graph,requests,options.cuts,&message);
  if (!partition) throw std::runtime_error("Analytic pair reconstruction: "+message);
  if (partition->regions.faces.size() > options.max_faces)
    throw std::runtime_error("Analytic pair-region output face budget exceeded");
  result.partition = std::move(*partition);
  result.boundary_changes = {std::move(graph->vertices),std::move(graph->aliases),std::move(graph->partitions)};
  return result;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}
}  // namespace blender::solid
