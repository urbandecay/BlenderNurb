/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_face_regions.hh"
#include "boundary_interface.hh"
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "cone_chart.hh"
#include "SOL_spline.hh"
#include "SOL_uv_arrangement.hh"
#include "native_endpoint_jet.hh"
#include "planar_projection.hh"
#include "spline_chart_boundary.hh"
#include "spline_identity.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {
bool inside_chart_bounds(const SurfaceBounds &bounds, const SurfaceDomain &domain)
{
  for (int axis = 0; axis < 2; ++axis) {
    const double margin = 128 * std::numeric_limits<double>::epsilon() *
                          std::max({1., std::abs(domain.min[axis]), std::abs(domain.max[axis])});
    if (bounds.min[axis] < domain.min[axis] - margin ||
        bounds.max[axis] > domain.max[axis] + margin)
    {
      return false;
    }
  }
  return true;
}

/** A rational numerator and denominator can give a loose enclosure over a
 * long span. Certify the whole original trim with smaller enclosures. */
bool refine_chart_curve_bounds(const Curve &curve,
                               const Edge &trim,
                               const SurfaceDomain &domain,
                               size_t limit,
                               size_t &visits)
{
  std::vector<std::array<double, 2>> pending{{trim.start, trim.end}};
  while (!pending.empty()) {
    if (visits >= limit) return false;
    ++visits;
    const auto [a, b] = pending.back();
    pending.pop_back();
    const auto bound = bound_curve(curve, a, b);
    if (!bound) return false;
    if (inside_chart_bounds(*bound, domain)) continue;
    const double mid = std::midpoint(a, b);
    if (mid == a || mid == b) return false;
    pending.push_back({mid, b});
    pending.push_back({a, mid});
  }
  return true;
}

Vec3 witness_position(const Surface &support, SurfaceUV uv, const Curve *profile)
{
  if (!std::isfinite(uv[0]) || !std::isfinite(uv[1]))
    throw std::runtime_error("Native face witness has invalid UV coordinates");
  Vec3 p = support.origin;
  if (support.kind == SurfaceKind::Plane) p = p+support.u*uv[0]+support.v*uv[1];
  else if (support.kind == SurfaceKind::Cylinder || support.kind == SurfaceKind::Sphere) {
    const Vec3 radial = support.u*std::cos(uv[0])+support.v*std::sin(uv[0]);
    p = support.kind == SurfaceKind::Cylinder ? p+radial+support.w*uv[1] :
        p+radial*std::cos(uv[1])+support.w*std::sin(uv[1]);
  }
  else if (support.kind == SurfaceKind::Cone && profile) {
    p = evaluate_cone(support, *profile, uv[0], uv[1]);
  }
  else if (support.kind == SurfaceKind::BSpline) {
    const auto sample = evaluate_spline(*support.spline, uv[0], uv[1]);
    if (!sample)
      throw std::runtime_error("Native spline face witness could not be evaluated");
    const double lu = length(sample->u_derivative), lv = length(sample->v_derivative);
    if (!std::isfinite(lu) || !std::isfinite(lv) || lu == 0 || lv == 0 ||
        !(length(cross(sample->u_derivative / lu, sample->v_derivative / lv)) >
          128 * std::numeric_limits<double>::epsilon()))
      throw std::runtime_error("Native spline face witness has a singular chart");
    p = sample->position;
  }
  else throw std::runtime_error("Native face witness uses an unsupported surface");
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    throw std::runtime_error("Native face witness exceeds numerical range");
  return p;
}
}  // namespace

std::set<Id> detail::touching_trim_vertices(const Face &face, const IdIndex<Edge> &edges)
{
  std::set<Id> contacts;
  if (!face.holes.empty()) {
    std::map<Id, size_t> seen;
    auto record = [&](const auto &loop, size_t loop_index) {
      for (const Coedge &use : loop) {
        const Id point = edges.at(use.edge)->vertices[use.reversed ? 1 : 0];
        const auto [entry, fresh] = seen.try_emplace(point, loop_index);
        if (!fresh && entry->second != loop_index) contacts.insert(point);
      }
    };
    record(face.outer, 0);
    for (size_t i = 0; i < face.holes.size(); ++i) record(face.holes[i], i + 1);
  }
  return contacts;
}

namespace {
double angular_chart_factor(double span)
{
  return std::max(std::numbers::pi / 2, span / (2 * std::sin(span / 2)));
}

double quadric_inverse_frame_norm(const Surface &support)
{
  const Vec3 vw = cross(support.v, support.w);
  const double determinant = dot(support.u, vw);
  return std::hypot(std::hypot(length(vw / determinant),
                               length(cross(support.w, support.u) / determinant)),
                    length(cross(support.u, support.v) / determinant));
}

std::vector<std::vector<UVArcUse>> joined_material_border_walks(
    const std::map<Id, UVVertex> &vertices,
    std::span<const UVArc> arcs,
    std::span<const std::vector<UVArcUse>> loops,
    const double tolerance)
{
  std::vector<UVVertex> points;
  points.reserve(vertices.size());
  for (const auto &[id, vertex] : vertices) {
    points.push_back(vertex);
  }
  auto partition = partition_trimmed_uv_regions(points, arcs, loops, tolerance);
  if (partition.status != UVArrangementStatus::Success || partition.regions.size() != 1 ||
      partition.regions.front().holes.size() + 1 != loops.size() || partition.joined_walks.empty())
  {
    throw std::runtime_error("Touching hole corners could not recover one material region: " +
                             partition.message);
  }

  // At a contact, a corner of the material walk can connect an edge from
  // each of two stored rings.
  const auto &region = partition.regions.front();
  std::vector<std::vector<UVArcUse>> walks;
  std::vector<UVJoinedWalk *> joined(partition.cycles.size(), nullptr);
  for (auto &walk : partition.joined_walks) {
    for (size_t i = walk.first_ring; i < walk.end_ring; ++i) {
      joined[i] = &walk;
    }
  }
  const auto add_ring = [&](const size_t ring) {
    if (UVJoinedWalk *walk = joined[ring]) {
      if (!walk->uses.empty()) {
        walks.emplace_back().swap(walk->uses);
      }
    }
    else {
      walks.push_back(std::move(partition.cycles[ring]));
    }
  };
  add_ring(region.outer);
  for (size_t hole : region.holes) {
    add_ring(hole);
  }
  return walks;
}
}  // namespace

std::vector<std::vector<UVArcUse>> detail::planar_material_border_walks(
    const Face &face,
    const Surface &support,
    const IdIndex<Edge> &edges,
    const IdIndex<Curve> &curves,
    const IdIndex<Vertex> &points_by_id,
    const std::set<Id> &contacts)
{
  const auto projection = support.kind == SurfaceKind::Plane ? planar_projection(support) :
                                                              std::nullopt;
  if (!projection) {
    throw std::runtime_error("Touching hole corners need an exact planar chart");
  }
  std::map<Id, UVVertex> vertices;
  std::vector<UVArc> arcs;
  std::vector<std::vector<UVArcUse>> loops;
  double scale = 1;
  size_t visits = 0;
  constexpr size_t budget = 1048576;
  const auto visit = [&]() {
    if (visits == budget) {
      throw std::runtime_error("Touching hole corners exceeded the exact chart budget");
    }
    ++visits;
  };
  auto add = [&](const std::vector<Coedge> &loop) {
    auto &uses = loops.emplace_back();
    for (const Coedge &use : loop) {
      const Edge &edge = *edges.at(use.edge);
      const Curve &spatial = *curves.at(edge.curve);
      Curve chart;
      if (!project_planar_arc(spatial, support, *projection, chart, visits, budget)) {
        throw std::runtime_error("Touching hole corners need exact planar borders");
      }
      for (int end = 0; end < 2; ++end) {
        const Id id = edge.vertices[end];
        const Vec3 point = points_by_id.at(id)->position;
        if (contacts.contains(id) &&
            !exact_curve_point(spatial, end ? edge.end : edge.start, point, visit))
        {
          throw std::runtime_error("Touching hole corners need exact original endpoints");
        }
        const Vec3 uv = projection->project(point);
        scale = std::max({scale, std::abs(uv.x), std::abs(uv.y)});
        vertices.try_emplace(id, UVVertex{id, {uv.x, uv.y}});
      }
      arcs.push_back({edge.id, std::move(chart), edge.start, edge.end,
                      edge.vertices[0], edge.vertices[1]});
      uses.push_back({edge.id, use.reversed});
    }
  };
  add(face.outer);
  for (const auto &hole : face.holes) add(hole);
  const double tolerance = 512 * std::numeric_limits<double>::epsilon() * scale;
  return joined_material_border_walks(vertices, arcs, loops, tolerance);
}

std::optional<std::vector<std::vector<UVArcUse>>> detail::mapped_material_border_walks(
    const Face &face,
    const IdIndex<Edge> &edges,
    const std::set<Id> &contacts,
    const Model *validated_source)
try {
  std::map<Id, UVVertex> vertices;
  std::vector<UVArc> arcs;
  std::vector<std::vector<UVArcUse>> loops;
  double scale = 1;
  const Surface *support = validated_source ? surface(*validated_source, face.surface) : nullptr;
  const bool cylinder = support && support->kind == SurfaceKind::Cylinder;
  double correspondence_tolerance = 0, axial_scale = 0;
  bool rounded_join = false;
  size_t visits = 0;
  const auto visit = [&]() {
    if (visits == 1048576) {
      throw std::runtime_error("Touching hole corners exceeded the exact chart budget");
    }
    ++visits;
  };
  const auto add = [&](const std::vector<Coedge> &loop) {
    auto &uses = loops.emplace_back();
    for (const Coedge &use : loop) {
      visit();
      if (!use.parameter_curve) {
        return false;
      }
      const Edge &edge = *edges.at(use.edge);
      const Curve &map = *use.parameter_curve;
      correspondence_tolerance = std::max(correspondence_tolerance, use.parameter_tolerance);
      for (int end = 0; end < 2; ++end) {
        const Id id = edge.vertices[end];
        const double t = end ? edge.end : edge.start;
        const Vec3 uv = evaluate(map, t);
        scale = std::max({scale, std::abs(uv.x), std::abs(uv.y)});
        axial_scale = std::max(axial_scale, std::abs(uv.y));
        const SurfaceUV position{uv.x, uv.y};
        const auto [same, fresh] = vertices.try_emplace(id, UVVertex{id, position});
        if (contacts.contains(id)) {
          bool exact;
          if (map.kind == CurveKind::Conic) {
            const auto jet = native_endpoint_jet(map, t, 1);
            exact = jet && same_jet_point(*jet, {uv, {}, {}, {}});
          }
          else {
            exact = exact_curve_point(map, t, uv, visit);
          }
          if (!exact || (!fresh && same->second.position != position)) {
            const auto &prior = same->second.position;
            constexpr double roundoff = 128 * std::numeric_limits<double>::epsilon();
            const double chart_scale = std::max({1., std::abs(uv.x), std::abs(uv.y),
                                                  std::abs(prior[0]), std::abs(prior[1])});
            if (!cylinder || std::hypot(uv.x - prior[0], uv.y - prior[1]) > roundoff * chart_scale) {
              return false;
            }
            // The checked map and the spatial edge refer to the same native
            // vertex. Permit representational error at that existing
            // corner, then let the full chart arrangement prove its sectors.
            const Vec3 point = vertex(*validated_source, id)->position;
            const Curve &spatial = *curve(*validated_source, edge.curve);
            const Vec3 lifted = witness_position(*support, position, nullptr);
            const double world_scale = std::max({1., length(point), length(lifted),
                length(support->origin), length(support->u), length(support->v), length(support->w)});
            const double limit = std::min(use.parameter_tolerance, roundoff * world_scale);
            if (length(lifted - point) > limit || length(evaluate(spatial, t) - point) > limit ||
                !verify_source_parameter_curve(
                    spatial, map, *support, edge, use.parameter_tolerance, nullptr, nullptr))
            {
              return false;
            }
            rounded_join = true;
          }
        }
      }
      arcs.push_back({edge.id, map, edge.start, edge.end, edge.vertices[0], edge.vertices[1]});
      uses.push_back({edge.id, use.reversed});
    }
    return true;
  };
  if (contacts.empty() || !add(face.outer) || !std::all_of(face.holes.begin(), face.holes.end(), add))
  {
    return {};
  }
  constexpr double epsilon = std::numeric_limits<double>::epsilon();
  double tolerance = 512 * epsilon * scale;
  if (cylinder) {
    double low = INFINITY, high = -INFINITY;
    for (const auto &arc : arcs) {
      visit();
      const auto bounds = bound_curve(arc.curve, arc.start, arc.end);
      if (!bounds) {
        if (rounded_join) return {};
        low = high = 0;
        break;
      }
      low = std::min(low, bounds->min.x);
      high = std::max(high, bounds->max.x);
    }
    const double span = high - low;
    if (rounded_join && !(span < 2 * std::numbers::pi - 512 * epsilon)) {
      return {};
    }
    if (span > 0 && span < 2 * std::numbers::pi - 1e-10) {
      // Recover the same material walk after saving the face. Other corners
      // on this already validated cylinder may use independently fitted maps.
      // Allow their recorded chart error at the same native vertex IDs.
      const double factor = quadric_inverse_frame_norm(*support) *
                            std::hypot(angular_chart_factor(span), 1);
      const double world_scale = std::max(1.,
          length(support->origin) + length(support->u) + length(support->v) +
          length(support->w) * axial_scale);
      const double bound = (2 * correspondence_tolerance + 512 * epsilon * world_scale) *
                               factor + 128 * epsilon * scale;
      if (std::isfinite(bound)) {
        tolerance = std::max(tolerance, bound);
      }
    }
  }
  return joined_material_border_walks(vertices, arcs, loops, tolerance);
}
catch (const std::runtime_error &) {
  return {};
}

std::optional<FaceRegionResult> build_planar_regions(
    const Model &source, Id surface_id, std::span<const std::vector<Coedge>> boundaries,
    FaceRegionOptions options, std::string *error)
{
  const PlanarFaceRequest request{surface_id,boundaries,options};
  return build_planar_regions_batch(source,std::span(&request,1),error);
}

std::optional<FaceRegionResult> build_planar_regions_batch(
    const Model &source, std::span<const PlanarFaceRequest> requests, std::string *error)
{
  for (const auto &request : requests) {
    const Surface *s = surface(source,request.surface);
    if (!s || s->kind != SurfaceKind::Plane) {
      if (error) *error = "Planar face reconstruction requires a planar support";
      return {};
    }
  }
  return build_face_regions_batch(source,requests,error);
}

std::optional<FaceRegionResult> build_chart_regions(
    const Model &source, Id surface_id, SurfaceDomain domain,
    std::span<const std::vector<Coedge>> boundaries, FaceRegionOptions options, std::string *error)
{
  const FaceRegionRequest request{surface_id,boundaries,options,domain};
  return build_face_regions_batch(source,std::span(&request,1),error);
}

std::optional<FaceRegionResult> build_face_partition(
    const Model &source, Id surface_id, std::span<const Coedge> graph,
    std::optional<SurfaceDomain> domain, FaceRegionOptions options, std::string *error)
{
  if (graph.size() > 131072) {
    if (error) *error = "Native face partition exceeds its arc budget";
    return {};
  }
  const std::vector<std::vector<Coedge>> bucket{std::vector<Coedge>(graph.begin(),graph.end())};
  const FaceRegionRequest request{surface_id,bucket,options,domain,true};
  return build_face_regions_batch(source,std::span(&request,1),error);
}

std::optional<FaceRegionResult> split_face_regions(
    const Model &source, Id face_id, std::span<const Coedge> cuts,
    std::optional<SurfaceDomain> domain, FaceRegionOptions options, std::string *error) try
{
  const Face *original = face(source,face_id);
  if (!original) throw std::runtime_error("Native face split references a missing face");
  size_t count = cuts.size();
  if (count > 131072 || original->holes.size() > 4094)
    throw std::runtime_error("Native face split exceeds its graph budget");
  auto add_count = [&](size_t size) {
    if (size > 131072-count) throw std::runtime_error("Native face split exceeds its arc budget");
    count += size;
  };
  add_count(original->outer.size());
  for (const auto &hole : original->holes) add_count(hole.size());
  std::vector<std::vector<Coedge>> buckets{original->outer};
  for (const auto &hole : original->holes) buckets.push_back(hole);
  buckets.emplace_back(cuts.begin(),cuts.end());
  options.orientation = original->orientation;
  const FaceRegionRequest request{original->surface,buckets,options,domain,true,face_id};
  return build_face_regions_batch(source,std::span(&request,1),error);
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}

std::optional<FaceRegionResult> detail::split_intersection_faces(
    const IntersectionGraphResult &graph,
    std::span<const IntersectionFaceRegionRequest> requests,
    std::span<const PlanarFaceRefinement> refinements,
    std::string *error) try
{
  if (requests.empty() || requests.size() > 4096 || graph.cuts.empty() ||
      graph.cuts.size() > 131072)
    throw std::runtime_error("Invalid intersection face reconstruction batch size");
  std::map<Id,size_t> requested;
  std::vector<std::vector<std::vector<Coedge>>> buckets(requests.size());
  std::vector<FaceRegionRequest> construction;
  construction.reserve(requests.size());
  size_t occurrences = 0;
  auto count = [&](size_t n) {
    if (n > 1048576-occurrences)
      throw std::runtime_error("Intersection face reconstruction exceeds its arc budget");
    occurrences += n;
  };
  for (size_t i = 0; i < requests.size(); ++i) {
    const auto &request = requests[i];
    const Face *f = face(graph.model,request.face);
    if (!f || !requested.emplace(request.face,i).second || f->holes.size() > 4094)
      throw std::runtime_error("Missing, repeated or oversized intersection face request");
    if (!request.reconstruct) continue;
    count(f->outer.size());
    buckets[i].push_back(f->outer);
    for (const auto &hole : f->holes) {
      count(hole.size());
      buckets[i].push_back(hole);
    }
    buckets[i].emplace_back();
  }
  size_t boundary_visits = 0;
  std::set<Id> cut_ids, cut_edges, incident;
  std::vector<std::set<Id>> face_edges(requests.size());
  for (const auto &cut : graph.cuts) {
    if (!cut.intersection || !cut.edge || !cut_ids.insert(cut.intersection).second ||
        !cut_edges.insert(cut.edge).second)
      throw std::runtime_error("Repeated or invalid intersection cut identity");
    std::set<Id> cut_faces;
    for (const auto &arc : cut.uses) {
      count(1);
      const auto found = requested.find(arc.face);
      if (found == requested.end() || arc.use.edge != cut.edge || !arc.use.parameter_curve)
        throw std::runtime_error("Unrequested face or inconsistent intersection cut incidence");
      const size_t i = found->second;
      if (!face_edges[i].insert(cut.edge).second)
        throw std::runtime_error("Repeated cut occurrence needs seam resolution before reconstruction");
      detail::require_boundary_role(*face(graph.model,arc.face),arc,boundary_visits);
      if (requests[i].reconstruct && !arc.source_boundary) buckets[i].back().push_back(arc.use);
      incident.insert(arc.face);
      cut_faces.insert(arc.face);
    }
    if (cut_faces.size() < 2)
      throw std::runtime_error("Intersection reconstruction requires paired cut incidences");
  }
  for (const auto &[face_id, use] : refinements) {
    count(1);
    const auto requested_face = requested.find(face_id);
    if (requested_face == requested.end() || !use.parameter_curve ||
        !cut_edges.insert(use.edge).second)
    {
      throw std::runtime_error("Invalid face-local partition edge");
    }
    const Face &support_face = *face(graph.model, face_id);
    if (surface(graph.model, support_face.surface)->kind != SurfaceKind::Plane) {
      throw std::runtime_error("Face-local partition edge needs a planar chart");
    }
    require_boundary_role(support_face, {face_id, use, false}, boundary_visits);
    if (requests[requested_face->second].reconstruct)
      buckets[requested_face->second].back().push_back(use);
    incident.insert(face_id);
  }
  if (incident.size() != requested.size())
    throw std::runtime_error("Intersection reconstruction includes a face without cuts");
  for (size_t i = 0; i < requests.size(); ++i) {
    const auto &request = requests[i];
    if (!request.reconstruct) continue;
    const Face &f = *face(graph.model,request.face);
    auto options = request.options;
    options.orientation = f.orientation;
    construction.push_back({f.surface,buckets[i],options,request.domain,true,f.id});
  }
  if (construction.empty())
    throw std::runtime_error("Intersection reconstruction needs a target face");
  return build_face_regions_batch(graph.model,construction,error);
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}

std::optional<FaceRegionResult> split_intersection_faces(
    const IntersectionGraphResult &graph,
    std::span<const IntersectionFaceRegionRequest> requests,
    std::string *error)
{
  return detail::split_intersection_faces(graph, requests, {}, error);
}

std::optional<FaceRegionResult> build_face_regions_batch(
    const Model &source, std::span<const FaceRegionRequest> requests, std::string *error) try
{
  if (requests.size() > 4096)
    throw std::runtime_error("Native face reconstruction exceeds its request budget");
  std::string message;
  if (!validate_source(source,&message)) throw std::runtime_error(message);
  std::map<Id,const Edge *> edges;
  std::map<Id,const Curve *> curves;
  std::optional<std::map<Id, const Vertex *>> world_vertices;
  for (const Edge &e : source.edges) edges.emplace(e.id,&e);
  for (const Curve &c : source.curves) curves.emplace(c.id,&c);
  FaceRegionResult result{source,{}, {0}, {}, {}};
  size_t total_arcs = 0, total_visits = 0;
  for (const PlanarFaceRequest &request : requests) {
    const Id surface_id = request.surface;
    const auto boundaries = request.boundaries;
    const auto options = request.options;
    const Face *original = request.source_face ? face(source,request.source_face) : nullptr;
    if (request.source_face && (!request.partition_graph || !original || original->surface != surface_id))
      throw std::runtime_error("Invalid source face for native graph partition");
    if ((options.orientation != 1 && options.orientation != -1) ||
        !std::isfinite(options.tolerance) || options.tolerance <= 0 ||
        !options.max_visits || options.max_visits > 16777216 || boundaries.size() > 4096)
      throw std::runtime_error("Invalid native face-region policy or boundary count");
    const Surface *support = surface(source,surface_id);
    if (!support || (support->kind != SurfaceKind::Plane && support->kind != SurfaceKind::Sphere &&
                     support->kind != SurfaceKind::Cylinder && support->kind != SurfaceKind::Cone &&
                     support->kind != SurfaceKind::BSpline))
      throw std::runtime_error("Native face reconstruction requires a supported regular chart");
    const bool planar = support->kind == SurfaceKind::Plane;
    const bool spline = support->kind == SurfaceKind::BSpline;
    const bool conical = support->kind == SurfaceKind::Cone;
    const Curve *profile = conical ? curve(source, support->curve) : nullptr;
    if (boundaries.empty()) {
      if (original) throw std::runtime_error("Native graph omits source face boundaries");
      result.offsets.push_back(result.faces.size());
      continue;
    }
    double chart_factor = 0;
    if (planar) {
      const double lu = length(support->u), lv = length(support->v);
      const double sine = length(cross(support->u/lu,support->v/lv));
      chart_factor = std::hypot(1/lu,1/lv)/sine;
    }
    if (!planar) {
      if (!request.domain)
        throw std::runtime_error("Curved face reconstruction requires an explicit chart");
      const auto &d = *request.domain;
      for (int axis = 0; axis < 2; ++axis)
        if (!std::isfinite(d.min[axis]) || !std::isfinite(d.max[axis]) ||
            !std::isfinite(d.max[axis]-d.min[axis]) || d.min[axis] >= d.max[axis])
          throw std::runtime_error("Invalid curved face chart domain");
    }
    if (spline) {
      const auto knots = spline_domain(*support->spline);
      const auto &d = *request.domain;
      if (!knots || d.min[0] < (*knots)[0].min || d.max[0] > (*knots)[0].max ||
          d.min[1] < (*knots)[1].min || d.max[1] > (*knots)[1].max)
        throw std::runtime_error("Native spline face chart lies outside its active knot domain");
    }
    else if (!planar) {
      const auto &d = *request.domain;
      const double span = d.max[0]-d.min[0];
      constexpr double pi = std::numbers::pi;
      if (span >= 2*pi-1e-10 || std::max(std::abs(d.min[0]),std::abs(d.max[0])) > 1000000)
        throw std::runtime_error("Periodic face charts require seam partitioning before reconstruction");
      const double angular = angular_chart_factor(span);
      if (conical) {
        const auto frame = profile && profile->kind == CurveKind::Conic ?
                               detail::ConeFrame::from(*profile, support->origin) :
                               std::nullopt;
        if (!frame || d.max[1] >= 1) {
          throw std::runtime_error("Cone face reconstruction requires a chart clear of the apex");
        }
        const double inverse = std::hypot(length(frame->x), length(frame->y), length(frame->z));
        chart_factor = inverse * std::hypot(angular / (1 - d.max[1]), 1);
      }
      else {
        const double inverse = quadric_inverse_frame_norm(*support);
        double latitude_factor = 1;
        if (support->kind == SurfaceKind::Sphere) {
          if (d.min[1] <= -pi/2+1e-10 || d.max[1] >= pi/2-1e-10)
            throw std::runtime_error("Sphere poles require separate regular charts");
          latitude_factor = std::cos(std::max(std::abs(d.min[1]),std::abs(d.max[1])));
        }
        chart_factor = inverse*std::hypot(angular,1)/latitude_factor;
      }
    }
    if (!std::isfinite(chart_factor))
      throw std::runtime_error("Native face chart is outside numerical range");
    std::vector<UVArc> arcs;
    std::vector<std::vector<UVArcUse>> loops;
    std::vector<UVJoinedWalk> joined_walks;
    std::vector<std::vector<Coedge>> uses;
    std::map<Id,UVVertex> vertices;
    std::optional<detail::SplineChartBoundary> spline_boundary;
    if (spline) {
      spline_boundary.emplace(source, *support->spline, vertices);
    }
    std::vector<Coedge> arc_uses;
    std::set<Id> graph_edges;
    std::map<Id,Id> edge_arcs;
    double scale = 1, world_scale = 1, correspondence_tolerance = options.tolerance;
    size_t fit_visits = 0;
    for (const auto &boundary : boundaries) {
      loops.emplace_back(); uses.emplace_back();
      for (const Coedge &input : boundary) {
        if (request.partition_graph && !graph_edges.insert(input.edge).second)
          throw std::runtime_error("Native face partition repeats an input edge");
        if (arcs.size() == 131072 || ++total_arcs > 1048576)
          throw std::runtime_error("Native face reconstruction exceeds its arc budget");
        if (!edges.contains(input.edge))
          throw std::runtime_error("Native face boundary references a missing edge");
        const Edge &e = *edges.at(input.edge);
        const Curve &c = *curves.at(e.curve);
        Coedge use = input;
        Curve parameter;
        if (use.parameter_curve) {
          const size_t budget = spline ?
              std::min({size_t(8192), options.max_visits - fit_visits,
                        size_t(16777216) - total_visits - fit_visits}) :
              8192;
          if (budget == 0)
            throw std::runtime_error("Native face reconstruction exhausted its trim verification budget");
          const double map_tolerance = spline ? std::min(options.tolerance,use.parameter_tolerance) :
                                               use.parameter_tolerance;
          const auto verified = detail::check_cached_parameter_curve(
              c,*use.parameter_curve,*support,e,map_tolerance,profile,nullptr,budget);
          if (spline)
            fit_visits += verified.visited;
          if (verified.status != ParameterCurveStatus::Verified)
            throw std::runtime_error("Native face parameter curve disagrees with its support");
          parameter = *use.parameter_curve;
          correspondence_tolerance = std::max(correspondence_tolerance,use.parameter_tolerance);
        }
        else {
          if (!planar) {
            if (spline || !options.generate_missing_parameter_curves)
              throw std::runtime_error("Curved face boundaries require explicit parameter curves");
            if (fit_visits >= options.max_visits || total_visits+fit_visits >= 16777216)
              throw std::runtime_error("Native face reconstruction exhausted its UV fitting budget");
            ParameterCurveFitOptions fit_options;
            fit_options.tolerance = options.tolerance;
            fit_options.max_visits = std::min({fit_options.max_visits,options.max_visits-fit_visits,
                                               size_t(16777216)-total_visits-fit_visits});
            const auto fitted = fit_parameter_curve(c,e,*support,*request.domain,fit_options,
                                                    profile);
            fit_visits += fitted.visited;
            if (fitted.status != ParameterCurveStatus::Verified || !fitted.curve)
              throw std::runtime_error(fitted.message);
            parameter = *fitted.curve;
            use.parameter_curve = std::make_shared<const Curve>(parameter);
            use.parameter_tolerance = options.tolerance;
          }
          else {
            const auto projected = planar_parameter_curve(c,e,*support,options.tolerance,&message);
            if (!projected) throw std::runtime_error(message);
            parameter = *projected;
            if (options.store_parameter_curves) {
              use.parameter_curve = std::make_shared<const Curve>(parameter);
              use.parameter_tolerance = options.tolerance;
            }
          }
        }
        if (!planar) {
          const auto bound = bound_curve(parameter,e.start,e.end);
          if (!bound) throw std::runtime_error("Curved parameter boundary could not be bounded");
          if (!inside_chart_bounds(*bound, *request.domain)) {
            const size_t limit = std::min({size_t(1024), options.max_visits - fit_visits,
                                           size_t(16777216) - total_visits - fit_visits});
            size_t visits = 0;
            if (parameter.kind != CurveKind::BSpline ||
                !refine_chart_curve_bounds(parameter, e, *request.domain, limit, visits))
            {
              throw std::runtime_error("Curved parameter boundary leaves its regular chart");
            }
            fit_visits += visits;
          }
        }
        const Vec3 first = evaluate(parameter,e.start), last = evaluate(parameter,e.end);
        if (!spline)
          world_scale = std::max({world_scale,length(evaluate(c,e.start)),length(evaluate(c,e.end))});
        scale = std::max({scale,std::abs(first.x),std::abs(first.y),std::abs(last.x),std::abs(last.y)});
        auto add_vertex = [&](Id id, SurfaceUV uv) {
          if (spline_boundary) {
            return spline_boundary->add(id, uv);
          }
          vertices.emplace(id, UVVertex{id, uv});
          return id;
        };
        const Id first_chart_vertex = add_vertex(e.vertices[0], {first.x,first.y});
        const Id last_chart_vertex = add_vertex(e.vertices[1], {last.x,last.y});
        const Id arc = Id(arcs.size()+1);
        arcs.push_back({arc,parameter,e.start,e.end,first_chart_vertex,last_chart_vertex});
        edge_arcs.emplace(e.id,arc);
        loops.back().push_back({arc,use.reversed});
        arc_uses.push_back(use);
        uses.back().push_back(std::move(use));
      }
    }
    const auto close_poles = [&](std::vector<UVArcUse> &loop) {
      if (!spline_boundary) {
        return;
      }
      const size_t previous = arcs.size();
      spline_boundary->close(arcs, loop);
      total_arcs += arcs.size() - previous;
      if (total_arcs > 1048576) {
        throw std::runtime_error("Native face reconstruction exceeds its arc budget");
      }
      arc_uses.resize(arcs.size());
    };
    if (!request.partition_graph) {
      for (auto &loop : loops) {
        close_poles(loop);
      }
    }
    std::vector<UVVertex> chart_vertices;
    for (const auto &[id,v] : vertices) chart_vertices.push_back(v);
    // Two valid parameter curves can deviate to opposite sides of their shared
    // spatial vertex. Include both correspondence bounds and native join roundoff.
    // Spline charts require exact joins in UV. World trim error therefore
    // never authorizes merging different UV vertices or neighboring borders.
    const double uv_roundoff = 128*std::numeric_limits<double>::epsilon()*scale;
    double tolerance = spline ? uv_roundoff :
        (2*correspondence_tolerance+
         512*std::numeric_limits<double>::epsilon()*world_scale)*chart_factor+uv_roundoff;
    total_visits += fit_visits;
    if (total_visits == 16777216 || fit_visits == options.max_visits)
      throw std::runtime_error("Native face batch exhausted its fitting/point-location budget");
    UVRegions regions;
    const size_t remaining = std::min(options.max_visits-fit_visits,size_t(16777216)-total_visits);
    std::optional<detail::PlanarProjection> projection;
    if (request.partition_graph) {
      std::vector<std::vector<UVArcUse>> trims;
      if (original) {
        auto trim = [&](const std::vector<Coedge> &boundary) {
          trims.emplace_back();
          for (const Coedge &use : boundary) {
            if (!edge_arcs.contains(use.edge))
              throw std::runtime_error("Native graph omits a source face trim edge");
            trims.back().push_back({edge_arcs.at(use.edge),use.reversed});
          }
          close_poles(trims.back());
        };
        trim(original->outer);
        for (const auto &hole : original->holes) trim(hole);
      }
      auto partition_chart = [&](size_t budget) {
        return original ? partition_trimmed_uv_regions(chart_vertices, arcs, trims, tolerance,
                                                        budget) :
                          partition_uv_regions(chart_vertices, arcs, tolerance, budget);
      };
      auto partition = partition_chart(remaining);
      if (planar && partition.status == UVArrangementStatus::Uncertain &&
          partition.message == "UV graph has unresolved coincident outgoing tangents")
      {
        // Rounded basis conversion can obscure an exact planar tangent. Retry
        // with original controls projected by a coordinate permutation. The
        // stored UV curves still describe the original plane's parameters.
        const auto candidate = detail::planar_projection(*support);
        size_t used = partition.visited;
        if (candidate) {
          bool exact = true;
          for (size_t i = 0; i < arcs.size(); ++i) {
            const Edge &edge = *edges.at(arc_uses[i].edge);
            if (!detail::project_planar_arc(*curves.at(edge.curve), *support, *candidate, arcs[i].curve,
                                    used, remaining))
            {
              exact = false;
              break;
            }
          }
          if (exact && chart_vertices.size() < remaining - used) {
            if (!world_vertices) {
              world_vertices.emplace();
              for (const Vertex &v : source.vertices) world_vertices->emplace(v.id, &v);
            }
            for (UVVertex &v : chart_vertices) {
              const Vec3 point = candidate->project(world_vertices->at(v.id)->position);
              v.position = {point.x, point.y};
            }
            used += chart_vertices.size();
            tolerance = 2 * correspondence_tolerance +
                        640 * std::numeric_limits<double>::epsilon() * world_scale;
            projection = *candidate;
            partition = partition_chart(remaining - used);
            partition.visited += used;
          }
        }
      }
      regions.status = partition.status;
      regions.visited = partition.visited;
      regions.message = partition.message;
      regions.regions = partition.regions;
      loops = partition.cycles;
      joined_walks = std::move(partition.joined_walks);
      uses.clear();
      for (const auto &cycle : partition.cycles) {
        uses.emplace_back();
        for (const auto &occurrence : cycle) {
          Coedge use = arc_uses.at(size_t(occurrence.arc-1));
          if (use.edge) {
            use.reversed = occurrence.reversed;
            uses.back().push_back(std::move(use));
          }
        }
      }
    }
    else {
      regions = group_uv_regions(chart_vertices,arcs,loops,tolerance,remaining);
    }
    if (regions.status != UVArrangementStatus::Success)
      throw std::runtime_error(regions.message);
    // UV cells put material on their left. Native source faces can use the
    // opposite border traversal with the same orientation flag. Recover that
    // relationship from original edge occurrences, rather than changing the
    // flag or estimating an area/normal from reconstructed points.
    size_t orientation_visits = 0;
    bool reverse_source = false;
    if (request.partition_graph && original) {
      auto visit = [&]() {
        if (orientation_visits == remaining-regions.visited)
          throw std::runtime_error("Native face source-orientation work exceeded");
        ++orientation_visits;
      };
      std::map<Id,bool> source_senses;
      auto include = [&](const auto &boundary) {
        for (const Coedge &use : boundary) {
          visit();
          if (!source_senses.emplace(use.edge,use.reversed).second)
            throw std::runtime_error("Source border orientation needs repeated-edge seam resolution");
        }
      };
      include(original->outer); for (const auto &hole : original->holes) include(hole);
      std::optional<bool> reversed;
      std::set<Id> covered;
      auto check = [&](const auto &boundary) {
        for (const Coedge &use : boundary) {
          visit(); const auto found = source_senses.find(use.edge);
          if (found == source_senses.end()) continue;
          const bool relation = use.reversed != found->second;
          if (!covered.insert(use.edge).second || (reversed && *reversed != relation))
            throw std::runtime_error("Reconstructed source borders have inconsistent traversal");
          reversed = relation;
        }
      };
      for (const auto &region : regions.regions) {
        check(uses[region.outer]); for (size_t hole : region.holes) check(uses[hole]);
      }
      if (covered.size() != source_senses.size() || !reversed)
        throw std::runtime_error("Reconstruction omits an original border orientation");
      reverse_source = *reversed;
    }
    UVRegionWitnesses witnesses;
    if (options.generate_witnesses && !regions.regions.empty()) {
      if (regions.visited+orientation_visits == remaining)
        throw std::runtime_error("Native face request exhausted its witness budget");
      witnesses = find_uv_region_witnesses(chart_vertices,arcs,loops,regions.regions,tolerance,
                                           remaining-regions.visited-orientation_visits,
                                           options.witness_index, options.allow_narrow_witness);
      if (witnesses.status != UVArrangementStatus::Success)
        throw std::runtime_error(witnesses.message);
    }
    total_visits += regions.visited+orientation_visits+witnesses.visited;
    std::vector<const UVJoinedWalk *> joined_by_ring;
    if (!joined_walks.empty()) {
      joined_by_ring.resize(loops.size());
      for (const auto &walk : joined_walks) {
        for (size_t ring = walk.first_ring; ring < walk.end_ring; ++ring) {
          joined_by_ring[ring] = &walk;
        }
      }
    }
    size_t region_index = 0;
    for (const auto &region : regions.regions) {
      if (result.model.next_id == std::numeric_limits<Id>::max())
        throw std::runtime_error("Native face reconstruction exhausted source identities");
      Face f;
      f.id = result.model.next_id++; f.surface = surface_id; f.orientation = options.orientation;
      f.outer = uses[region.outer];
      for (size_t hole : region.holes) f.holes.push_back(uses[hole]);
      if (reverse_source) {
        auto reverse = [](auto &boundary) {
          std::reverse(boundary.begin(),boundary.end());
          for (Coedge &use : boundary) use.reversed = !use.reversed;
        };
        reverse(f.outer); for (auto &hole : f.holes) reverse(hole);
      }
      if (!f.holes.empty() && !joined_by_ring.empty()) {
        std::vector<size_t> rings{region.outer};
        rings.insert(rings.end(), region.holes.begin(), region.holes.end());
        std::map<const UVJoinedWalk *, size_t> counts;
        for (size_t ring : rings) {
          if (const auto *walk = joined_by_ring[ring]) ++counts[walk];
        }
        if (std::ranges::any_of(counts, [](const auto &entry) {
              return entry.second == entry.first->end_ring - entry.first->first_ring;
            }))
        {
          auto &retained = result.material_walks[f.id];
          std::set<const UVJoinedWalk *> added;
          for (size_t ring : rings) {
            const auto *walk = joined_by_ring[ring];
            const bool whole = walk && counts.at(walk) == walk->end_ring - walk->first_ring;
            if (whole && !added.insert(walk).second) continue;
            auto &native = retained.emplace_back(whole ? walk->uses : loops[ring]);
            for (auto &use : native) {
              use.arc = arc_uses[use.arc - 1].edge;
              use.reversed ^= reverse_source;
            }
            std::erase_if(native, [](const UVArcUse &use) { return !use.arc; });
            if (reverse_source) std::reverse(native.begin(), native.end());
          }
        }
      }
      if (options.generate_witnesses) {
        const SurfaceUV point = witnesses.points.at(region_index);
        const SurfaceUV uv = projection ? projection->native_uv(*support, point) : point;
        const Vec3 p = witness_position(*support,uv,profile);
        result.witnesses.push_back({f.id,uv,p});
      }
      ++region_index;
      result.faces.push_back(f.id);
      result.model.faces.push_back(std::move(f));
    }
    result.offsets.push_back(result.faces.size());
  }
  if (!validate_source(result.model,&message))
    throw std::runtime_error("Native reconstructed faces are invalid: "+message);
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}

std::optional<std::vector<FaceWitnessClassification>> classify_face_witnesses(
    const FaceRegionResult &pieces, const Model &opposite, const std::vector<Id> &opposite_faces,
    ClassificationTolerance tolerance, std::string *error) try
{
  if (pieces.faces.size() > 131072 || pieces.witnesses.size() != pieces.faces.size())
    throw std::runtime_error("Native face classification needs one witness per constructed face");
  std::string message;
  if (!validate_source(pieces.model,&message)) throw std::runtime_error(message);
  std::map<Id,const FaceRegionWitness *> witnesses;
  for (const auto &witness : pieces.witnesses)
    if (!witnesses.emplace(witness.face,&witness).second)
      throw std::runtime_error("Native face classification has a repeated witness identity");
  std::set<Id> used;
  std::vector<Vec3> points;
  for (Id id : pieces.faces) {
    const Face *f = face(pieces.model,id);
    if (!f || !used.insert(id).second || !witnesses.contains(id))
      throw std::runtime_error("Native face classification has a missing or repeated face/witness");
    const auto &witness = *witnesses.at(id);
    const Surface &support = *surface(pieces.model, f->surface);
    const Vec3 expected = witness_position(support, witness.uv, curve(pieces.model, support.curve));
    if (expected.x != witness.position.x || expected.y != witness.position.y ||
        expected.z != witness.position.z)
      throw std::runtime_error("Native face classification has a stale witness position");
    points.push_back(witness.position);
  }
  const auto states = classify_body_points(opposite,opposite_faces,points,tolerance,&message);
  if (!states) throw std::runtime_error(message);
  std::vector<FaceWitnessClassification> result;
  for (size_t i = 0; i < points.size(); ++i) result.push_back({pieces.faces[i],(*states)[i]});
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
}  // namespace blender::solid
