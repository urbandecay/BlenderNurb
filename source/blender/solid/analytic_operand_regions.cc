/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_face_regions.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "analytic_operand_internal.hh"
#include "boolean_selection_internal.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "planar_projection.hh"
#include "regular_surface_cuts.hh"
#include "spline_plane_face.hh"

#include <cmath>
#include <algorithm>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {

/* Map the current border ends back to the separate original vertices. A shared
 * junction may be needed to trim the opposing face even though undoing that
 * alias is necessary to validate the first operand's closed corner fans. */
detail::OperandEndpointOrigins exact_operand_endpoint_origins(
    const Model &source,
    const Model &reconstructed,
    const IntersectionStageChanges &junctions)
{
  if (junctions.aliases.empty()) {
    return {};
  }
  const IdIndex<Vertex> vertices(source.vertices);
  std::map<Id, Id> roots;
  for (const VertexAlias &alias : junctions.aliases) {
    if (vertices.contains(alias.source) && vertices.contains(alias.vertex) &&
        vertices.at(alias.source)->position == vertices.at(alias.vertex)->position)
    {
      roots.emplace(alias.source, alias.vertex);
      roots.emplace(alias.vertex, alias.vertex);
    }
  }
  if (roots.empty()) {
    return {};
  }
  std::map<Id, const EdgePartition *> splits;
  for (const EdgePartition &part : junctions.partitions) {
    splits.insert_or_assign(part.source, &part);
  }
  std::set<Id> original_borders;
  for (const Face &face : source.faces) {
    const auto add_edges = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        original_borders.insert(use.edge);
      }
    };
    add_edges(face.outer);
    std::ranges::for_each(face.holes, add_edges);
  }
  const IdIndex<Edge> available(reconstructed.edges);
  detail::OperandEndpointOrigins result;
  for (const Edge &edge : source.edges) {
    if (!original_borders.contains(edge.id)) {
      continue;
    }
    const auto split = splits.find(edge.id);
    for (int end = 0; end < 2; ++end) {
      const auto root = roots.find(edge.vertices[end]);
      if (root == roots.end()) {
        continue;
      }
      const Id fragment = split == splits.end() ? edge.id :
                            end == 0 ? split->second->edges.front() : split->second->edges.back();
      if (!available.contains(fragment) || available.at(fragment)->vertices[end] != root->second) {
        continue;
      }
      result[root->second].push_back({fragment, root->first, end});
    }
  }
  return result;
}

bool plane_misses_box(const Surface &plane, const SurfaceBounds &box)
{
  const auto side_at = [&](Vec3 point) {
    return detail::exact::line_plane_sign(plane, {0, CurveKind::Line, point}, 0);
  };
  const auto side = side_at(box.min);
  if (!side || !*side) {
    return false;
  }
  // An affine plane's signed height is linear over this padded enclosure.
  // Strict agreement at the corners proves separation for the entire box.
  for (int corner = 1; corner < 8; ++corner) {
    const Vec3 point{(corner & 1) ? box.max.x : box.min.x,
                     (corner & 2) ? box.max.y : box.min.y,
                     (corner & 4) ? box.max.z : box.min.z};
    if (side_at(point) != side) {
      return false;
    }
  }
  return true;
}

bool axial_cylinder_has_external_contact(const Surface &plane,
                                         const Face &flat,
                                         const Surface &cylinder,
                                         const Face &wall)
{
  // The axis lies in the cutting plane's direction space. The original radial
  // conic therefore proves the side for the entire cylinder, including contact.
  const Curve radial{0, CurveKind::Conic, cylinder.origin, cylinder.u, cylinder.v};
  const auto side = conic_plane_support_side(radial, plane);
  if (!side || !*side) {
    return false;
  }
  const Vec3 u = cylinder.u, v = cylinder.v, w = cylinder.w;
  const auto handedness = detail::exact::product_sum_sign(
      {{u.x, v.y, w.z}, {u.y, v.z, w.x}, {u.z, v.x, w.y},
       {-u.x, v.z, w.y}, {-u.y, v.x, w.z}, {-u.z, v.y, w.x}});
  // A reflected chart or a cavity wall reverses which radial side is material.
  // Opposite local material sides give a contact, with no face split.
  return handedness && *side * *handedness * wall.orientation == flat.orientation;
}

}  // namespace

/** Refine an enclosure that includes both sides of a plane. Only strict
 * separation of every closed chart cell can exclude the face pair. */
bool detail::plane_misses_chart(const Surface &plane,
                               const ParametricSurface &chart,
                               size_t &work,
                               double padding)
{
  struct Cell {
    SurfaceDomain domain;
    unsigned depth;
  };
  std::vector<Cell> pending{{chart.domain, 0}};
  size_t visits = std::min(work, size_t(512));
  while (!pending.empty()) {
    if (!visits) {
      return false;
    }
    --visits;
    --work;
    const Cell cell = pending.back();
    pending.pop_back();
    auto bounds = chart.bounds(cell.domain);
    if (!bounds) {
      return false;
    }
    if (padding > 0) {
      for (int axis = 0; axis < 3; ++axis) {
        bounds->min[axis] = std::nextafter(bounds->min[axis] - padding, -INFINITY);
        bounds->max[axis] = std::nextafter(bounds->max[axis] + padding, INFINITY);
      }
    }
    if (plane_misses_box(plane, *bounds)) {
      continue;
    }
    const int axis = cell.depth % 2;
    const double low = cell.domain.min[axis], high = cell.domain.max[axis];
    const double middle = std::midpoint(low, high);
    if (cell.depth == 12 || !(low < middle && middle < high)) {
      return false;
    }
    Cell left{cell.domain, cell.depth + 1}, right = left;
    left.domain.max[axis] = right.domain.min[axis] = middle;
    pending.push_back(right);
    pending.push_back(left);
  }
  return true;
}

void detail::count_operand_spline_trim_controls(const Face &face, size_t &count)
{
  constexpr size_t limit = 8192;
  const auto count_loop = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      if (count >= limit) {
        break;
      }
      if (use.parameter_curve && use.parameter_curve->spline) {
        const auto &map = *use.parameter_curve->spline;
        if (map.poles.size() > size_t(map.degree + 1)) {
          count += std::min(map.poles.size(), limit - count);
        }
      }
    }
  };
  count_loop(face.outer);
  for (const auto &hole : face.holes) {
    count_loop(hole);
  }
}

void detail::scale_operand_pair_work(PlanarQuadricBatchOptions &options,
                                     const std::array<size_t, 2> face_counts,
                                     const std::array<size_t, 2> spline_counts,
                                     const size_t trim_controls,
                                     const bool has_spline_support)
{
  /* Discovery applies its own hard face and face-pair limits. Bound the multiplication even
   * when an oversized input will be rejected there. */
  constexpr size_t max_faces = 4096;
  options.max_pairs = std::max(options.max_pairs,
                               std::min(face_counts[0], max_faces) *
                                   std::min(face_counts[1], max_faces));
  const size_t face_count = std::min(face_counts[0], max_faces) +
                            std::min(face_counts[1], max_faces);
  options.max_surface_box_visits = std::max(
      options.max_surface_box_visits, std::min(face_count, size_t(256)) * 1024);
  const bool spline_pair = spline_counts[0] && spline_counts[1];
  const bool has_fitted_trims = spline_pair && trim_controls > 0;
  if (spline_pair) {
    const size_t curved_count = std::min(spline_counts[0] + spline_counts[1], size_t(64));
    const size_t base = curved_count * 8192;
    /* A re-cut must verify the crossings on both sides of the fitted boundaries. */
    const size_t allowance = has_fitted_trims ?
                                 std::min(size_t(1000000),
                                          2 * base + std::min(trim_controls, size_t(8192)) * 128) :
                                 base;
    options.max_surface_box_visits = std::max(options.max_surface_box_visits, allowance);
  }
  if (has_spline_support) {
    const size_t junction_visits_per_face = (has_fitted_trims ? 24 : 10) * 1024;
    options.discovery.max_junction_visits = std::max(
        options.discovery.max_junction_visits,
        std::min(face_count, size_t(256)) * junction_visits_per_face);
    options.max_map_segments = std::max(
        options.max_map_segments,
        std::min(face_count, PlanarQuadricBatchOptions::max_total_map_segments / 64) * 64);
  }
}

std::optional<IntersectionGraphResult> build_analytic_operand_graph(
    const Model &source,std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,PlanarQuadricBatchOptions options,std::string *error) try
{
  constexpr size_t max_faces = 4096;
  constexpr size_t max_face_pairs = (max_faces / 2) * (max_faces / 2);
  if (first.empty() || second.empty() || first.size() > max_faces || second.size() > max_faces ||
      first.size() + second.size() > max_faces || !options.max_pairs ||
      options.max_pairs > max_face_pairs || first.size() > options.max_pairs / second.size() ||
      !(options.discovery.tolerance.distance > 0) || !std::isfinite(options.discovery.tolerance.distance))
    throw std::runtime_error("Invalid analytic operand graph groups, pair budget or distance policy");
  std::string message;
  const detail::ScopedSourceValidation validation(source, &message);
  if (!validation.valid()) throw std::runtime_error(message);
  std::set<Id> unique;
  std::map<Id, SurfaceDomain> pointed;
  std::array<bool,2> curved{};
  const std::array groups{first,second};
  for (size_t i = 0; i < 2; ++i) for (const auto &region : groups[i]) {
    const Face *f = face(source,region.face);
    const Surface *s = f ? surface(source,f->surface) : nullptr;
    if (!s || !unique.insert(region.face).second)
      throw std::runtime_error("Missing, repeated or shared analytic operand face");
    if (s->kind != SurfaceKind::Plane && s->kind != SurfaceKind::Sphere &&
        s->kind != SurfaceKind::Cylinder && s->kind != SurfaceKind::Cone &&
        s->kind != SurfaceKind::BSpline)
      throw std::runtime_error("Unsupported analytic operand surface family");
    curved[i] |= s->kind != SurfaceKind::Plane;
    if (s->kind != SurfaceKind::Plane && !region.domain) {
      const auto tip = detail::conical_tip_domain(source, *f);
      if (!tip) {
        throw std::runtime_error("Curved operand discovery requires original regular charts");
      }
      pointed.emplace(f->id, *tip);
    }
  }
  const auto &discovery = options.discovery;
  if (!options.max_cuts || options.max_cuts > 4096 || !options.max_intervals || options.max_intervals > 4096 ||
      !options.max_map_segments ||
      options.max_map_segments > PlanarQuadricBatchOptions::max_total_map_segments ||
      !options.max_map_visits || options.max_map_visits > 1048576 ||
      options.max_surface_box_visits > 1000000 ||
      !std::isfinite(discovery.tolerance.angle) || discovery.tolerance.angle < 0 || discovery.tolerance.angle >= 1 ||
      !discovery.max_edges || discovery.max_edges > 131072 || !discovery.max_events || discovery.max_events > 1000000 ||
      discovery.max_spline_visits > 1048576 || discovery.max_spline_coefficient_updates > 16777216 ||
      discovery.max_junction_visits > 16777216 || discovery.max_conic_visits > 1048576)
    throw std::runtime_error("Invalid complete operand collection work policy");
  std::map<Id,SurfaceBounds> bounds;
  struct CurvedCover {
    SurfaceDomain domain;
    double padding;
    std::optional<ParametricSurface> support;
  };
  size_t cached_chart_boxes = 0;
  std::map<Id, CurvedCover> curved_covers;
  const auto expand_box = [](SurfaceBounds box, double padding) -> std::optional<SurfaceBounds> {
    for (int axis = 0; axis < 3; ++axis) {
      box.min[axis] = std::nextafter(double((long double)box.min[axis] - padding), -INFINITY);
      box.max[axis] = std::nextafter(double((long double)box.max[axis] + padding), INFINITY);
      if (!std::isfinite(box.min[axis]) || !std::isfinite(box.max[axis])) {
        return {};
      }
    }
    return box;
  };
  if (curved[0] || curved[1]) {
    std::map<Id,std::vector<std::vector<Coedge>>> borders;
    std::vector<FaceRegionRequest> preparation;
    std::vector<Id> ordered;
    size_t occurrences = 0;
    for (const auto group : groups) for (const auto &region : group) {
      const Face &f = *face(source,region.face);
      const Surface &s = *surface(source,f.surface);
      if (const auto tip = pointed.find(f.id); tip != pointed.end()) {
        const auto cover = bound_surface(source, s.id, tip->second);
        const auto padded = cover ? expand_box(*cover, discovery.tolerance.distance) :
                                    std::nullopt;
        if (!padded) {
          throw std::runtime_error("Unbounded native cone tip");
        }
        bounds.emplace(f.id, *padded);
        curved_covers.emplace(f.id, CurvedCover{tip->second, discovery.tolerance.distance, {}});
        continue;
      }
      auto &loops = borders[f.id]; loops.push_back(f.outer);
      loops.insert(loops.end(),f.holes.begin(),f.holes.end());
      SurfaceBounds box{{INFINITY,INFINITY,INFINITY},{-INFINITY,-INFINITY,-INFINITY}};
      SurfaceDomain cover{{INFINITY,INFINITY},{-INFINITY,-INFINITY}};
      double padding = discovery.tolerance.distance;
      for (const auto &loop : loops) for (const auto &use : loop) {
        if (++occurrences > 1048576) throw std::runtime_error("Operand separation border budget exceeded");
        const Edge &e = *edge(source,use.edge);
        padding = std::max(padding,use.parameter_tolerance);
        if (s.kind == SurfaceKind::Plane) {
          const auto b = bound_curve(*curve(source,e.curve),e.start,e.end);
          if (!b) throw std::runtime_error("Unbounded planar operand trim");
          for (int axis = 0; axis < 3; ++axis) {
            box.min[axis] = std::min(box.min[axis],b->min[axis]);
            box.max[axis] = std::max(box.max[axis],b->max[axis]);
          }
        }
        else {
          if (!use.parameter_curve) throw std::runtime_error("Curved operand separation requires stored maps");
          const bool spline = s.kind == SurfaceKind::BSpline;
          if (spline && !detail::spline_trim_in_chart(*use.parameter_curve, e, *region.domain))
            throw std::runtime_error("Spline operand face needs proved native trims inside its chart");
          const auto uv = bound_curve(*use.parameter_curve,e.start,e.end);
          if (!uv) throw std::runtime_error("Unbounded curved operand trim map");
          for (int axis = 0; axis < 2; ++axis) {
            if (!spline &&
                (uv->min[axis] < region.domain->min[axis] || uv->max[axis] > region.domain->max[axis]))
              throw std::runtime_error("Curved operand border leaves its regular chart");
            // The exact spline trim check allows clipping outward roundoff at
            // chart boundaries. The rectangle covers every loop and its interior.
            const double low = std::max(uv->min[axis], region.domain->min[axis]);
            const double high = std::min(uv->max[axis], region.domain->max[axis]);
            cover.min[axis] = std::min(cover.min[axis], low);
            cover.max[axis] = std::max(cover.max[axis], high);
          }
        }
      }
      if (s.kind != SurfaceKind::Plane) {
        const auto whole = bound_surface(source,s.id,cover);
        if (!whole) throw std::runtime_error("Unbounded curved operand surface image");
        box = *whole;
        curved_covers.emplace(f.id, CurvedCover{cover, padding, std::nullopt});
      }
      const auto padded = expand_box(box, padding);
      if (!padded) throw std::runtime_error("Operand separation bounds exceeded numeric range");
      bounds.emplace(f.id,*padded); ordered.push_back(f.id);
      FaceRegionOptions policy; policy.orientation = f.orientation;
      policy.tolerance = discovery.tolerance.distance; policy.max_visits = options.max_map_visits;
      preparation.push_back({f.surface,loops,policy,region.domain,true,f.id});
    }
    // Verify complete simple connected trim regions and all maps before any
    // bounding exclusion can bypass the usual per-pair discovery validation.
    const auto prepared = build_face_regions_batch(source,preparation,&message);
    if (!prepared) throw std::runtime_error("Operand separation trim preparation: "+message);
    for (size_t i = 0; i < ordered.size(); ++i)
      if (prepared->offsets[i+1]-prepared->offsets[i] != 1)
        throw std::runtime_error("Operand separation requires connected source faces");
  }
  size_t border_visits = 0;
  std::map<Id,SurfaceDomain> charts;
  for (size_t i = 0; i < 2; ++i) for (const auto &region : groups[i]) {
    if (region.domain) { charts.emplace(region.face,*region.domain); continue; }
    if (const auto tip = pointed.find(region.face); tip != pointed.end()) {
      charts.emplace(region.face, tip->second);
      continue;
    }
    SurfaceDomain chart;
    if (curved[1-i]) {
      chart.min = {std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity()};
      chart.max = {-chart.min[0],-chart.min[1]};
      const Face &f = *face(source,region.face);
      const Surface &s = *surface(source,f.surface);
      auto collect = [&](const auto &loop) {
        for (const auto &use : loop) {
          if (++border_visits > 1048576) throw std::runtime_error("Plane chart border budget exceeded");
          const Edge &e = *edge(source,use.edge);
          const auto uv = planar_parameter_curve(*curve(source,e.curve),e,s,
                                                 options.discovery.tolerance.distance,&message);
          const auto bounds = uv ? bound_curve(*uv,e.start,e.end) : std::nullopt;
          if (!bounds) throw std::runtime_error("Cannot bound a native Plane trim chart: "+message);
          for (int axis = 0; axis < 2; ++axis) {
            chart.min[axis] = std::min(chart.min[axis],bounds->min[axis]);
            chart.max[axis] = std::max(chart.max[axis],bounds->max[axis]);
          }
        }
      };
      collect(f.outer); for (const auto &hole : f.holes) collect(hole);
      for (int axis = 0; axis < 2; ++axis) {
        // This only pads a mapping chart; it proves no incidence or identity.
        const double margin = 1e-8*std::max({1.,std::abs(chart.min[axis]),std::abs(chart.max[axis])});
        chart.min[axis] = std::nextafter(chart.min[axis]-margin,-std::numeric_limits<double>::infinity());
        chart.max[axis] = std::nextafter(chart.max[axis]+margin,std::numeric_limits<double>::infinity());
        if (!std::isfinite(chart.min[axis]) || !std::isfinite(chart.max[axis]) ||
            !std::isfinite(chart.max[axis]-chart.min[axis]) || chart.min[axis] >= chart.max[axis])
          throw std::runtime_error("Native Plane chart exceeds numeric range");
      }
    }
    charts.emplace(region.face,chart);
  }
  const auto bounded_chart = [&](Id id) -> const ParametricSurface & {
    auto &cover = curved_covers.at(id);
    if (!cover.support) {
      auto chart = parametric_surface(source, face(source, id)->surface, cover.domain, &message);
      if (!chart) {
        throw std::runtime_error("Cannot prepare curved operand separation chart: " + message);
      }
      auto bound = std::move(chart->bounds);
      using ChartBoxes = std::map<std::array<double, 4>, std::optional<SurfaceBounds>>;
      chart->bounds = [bound = std::move(bound), padding = cover.padding, expand_box,
                       boxes = ChartBoxes{}, &cached_chart_boxes](SurfaceDomain domain) mutable {
        // Pair subdivision often revisits the same chart rectangles on this face.
        const std::array key{domain.min[0], domain.min[1], domain.max[0], domain.max[1]};
        const auto found = boxes.find(key);
        if (found != boxes.end()) {
          return found->second;
        }
        const auto box = bound(domain);
        const auto padded = box ? expand_box(*box, padding) : std::nullopt;
        constexpr size_t max_cached_chart_boxes = 32768;
        if (cached_chart_boxes < max_cached_chart_boxes) {
          boxes.emplace(key, padded);
          ++cached_chart_boxes;
        }
        return padded;
      };
      cover.support = std::move(chart);
    }
    return *cover.support;
  };
  size_t remaining_box_visits = options.max_surface_box_visits;
  size_t axial_clearance_work = remaining_box_visits / 8;
  size_t plane_clearance_work = std::min(remaining_box_visits / 16, size_t(32768));
  std::vector<AnalyticFacePair> pairs;
  for (const auto &a : first) for (const auto &b : second) {
    if (!bounds.empty()) {
      const auto &x = bounds.at(a.face), &y = bounds.at(b.face);
      bool separate = false;
      for (int axis = 0; axis < 3; ++axis)
        separate |= x.max[axis] < y.min[axis] || y.max[axis] < x.min[axis];
      if (separate) continue;
      const Surface &sa = *surface(source,face(source,a.face)->surface);
      const Surface &sb = *surface(source,face(source,b.face)->surface);
      if (pointed.contains(a.face) || pointed.contains(b.face)) {
        const bool first_is_tip = pointed.contains(a.face);
        const Id tip = first_is_tip ? a.face : b.face;
        const Id opposite = first_is_tip ? b.face : a.face;
        const Surface &other_support = first_is_tip ? sb : sa;
        if (other_support.kind == SurfaceKind::Plane &&
            detail::plane_misses_chart(other_support, bounded_chart(tip), remaining_box_visits))
        {
          continue;
        }
        const SurfaceBounds planar = first_is_tip ? y : x;
        const ParametricSurface other_box{SurfaceDomain{}, {}, [planar](SurfaceDomain) {
          return std::optional(planar);
        }};
        const auto &other = curved_covers.contains(opposite) ? bounded_chart(opposite) : other_box;
        const auto clear = prove_surface_separation(
            bounded_chart(tip), other, 1.0 / 256, 0, remaining_box_visits);
        remaining_box_visits -= clear.visited;
        if (clear.status != SurfaceCandidateStatus::Complete) {
          throw std::runtime_error("Could not separate the cone tip from an opposing face");
        }
        continue;
      }
      const bool first_planar = sa.kind == SurfaceKind::Plane;
      const bool plane_spline = (first_planar && sb.kind == SurfaceKind::BSpline) ||
                                (sb.kind == SurfaceKind::Plane && sa.kind == SurfaceKind::BSpline);
      if (plane_spline && plane_clearance_work && remaining_box_visits) {
        const Surface &plane = first_planar ? sa : sb;
        const Surface &spline = first_planar ? sb : sa;
        const auto projection = detail::planar_projection(plane);
        if (projection) {
          const auto [horizontal, vertical] = *projection;
          const auto &plane_box = first_planar ? x : y;
          const SurfaceDomain rectangle{{plane_box.min[horizontal], plane_box.min[vertical]},
                                        {plane_box.max[horizontal], plane_box.max[vertical]}};
          // Try the exact plane and the finite face's cover before collecting
          // boundary roots. A loose enclosure leaves the pair for discovery.
          const size_t allowance = std::min({plane_clearance_work, remaining_box_visits, size_t(96)});
          size_t boxes = allowance, predicates = 8 * allowance;
          const auto &chart = curved_covers.at(first_planar ? b.face : a.face).domain;
          const bool clear = detail::certify_spline_plane_clearance(
              *spline.spline, chart, nullptr, plane,
              {{horizontal, vertical}, rectangle, nullptr}, boxes, predicates);
          plane_clearance_work -= allowance - boxes;
          remaining_box_visits -= allowance - boxes;
          if (clear) {
            continue;
          }
        }
      }
      if ((sa.kind == SurfaceKind::Plane && sb.kind == SurfaceKind::Cylinder) ||
          (sb.kind == SurfaceKind::Plane && sa.kind == SurfaceKind::Cylinder))
      {
        const Surface &plane = first_planar ? sa : sb;
        const Surface &cylinder = first_planar ? sb : sa;
        const Curve axis{0, CurveKind::Line, plane.origin, cylinder.w};
        if (detail::exact::line_plane_sign(plane, axis, 1) == 0) {
          const Face &flat = *face(source, first_planar ? a.face : b.face);
          const Face &wall = *face(source, first_planar ? b.face : a.face);
          if (axial_cylinder_has_external_contact(plane, flat, cylinder, wall)) {
            continue;
          }
          // An infinite plane may meet a generator outside its finite face.
          // Refine the curved bounds against the already verified face box
          // before asking the generator solver to classify a contact.
          if (axial_clearance_work && remaining_box_visits) {
            const SurfaceBounds enclosure = first_planar ? x : y;
            const ParametricSurface face_box{SurfaceDomain{},
                                             {},
                                             [enclosure](SurfaceDomain) {
                                               return std::optional(enclosure);
                                             }};
            const auto clear = prove_surface_separation(
                bounded_chart(first_planar ? b.face : a.face),
                face_box, 1.0 / 16, 0,
                std::min({axial_clearance_work, remaining_box_visits, size_t(256)}));
            axial_clearance_work -= clear.visited;
            remaining_box_visits -= clear.visited;
            if (clear.status == SurfaceCandidateStatus::Complete) {
              continue;
            }
          }
        }
      }
      if (sa.kind != SurfaceKind::Plane && sb.kind != SurfaceKind::Plane) {
        if (detail::conical_generator_pair(sa.kind, sb.kind)) {
          pairs.push_back({{a.face,b.face},{charts.at(a.face),charts.at(b.face)}});
          continue;
        }
        const bool cone_sphere = detail::cone_sphere_pair(sa.kind, sb.kind);
        if (sa.kind == SurfaceKind::BSpline || sb.kind == SurfaceKind::BSpline || cone_sphere) {
          if (!remaining_box_visits) {
            throw std::runtime_error("Curved operand separation exhausted its box budget");
          }
          const auto [lo, hi] = std::minmax(a.face, b.face);
          const auto clear = prove_surface_separation(
              bounded_chart(lo), bounded_chart(hi), 1.0 / 16, 0, remaining_box_visits);
          remaining_box_visits -= clear.visited;
          if (clear.status == SurfaceCandidateStatus::Complete) {
            continue;
          }
          if (clear.status == SurfaceCandidateStatus::Limit) {
            throw std::runtime_error("Curved operand separation exhausted its box budget");
          }
          if (cone_sphere || (sa.kind == SurfaceKind::BSpline && sb.kind == SurfaceKind::BSpline) ||
              detail::mixed_spline_contour_pair(sa.kind, sb.kind))
          {
            pairs.push_back({{a.face,b.face},{charts.at(a.face),charts.at(b.face)}});
            continue;
          }
          throw std::runtime_error("Spline faces may intersect and need curved surface cuts");
        }
        const Vec3 axis = sb.origin-sa.origin;
        const auto clear = quadric_supports_separated_on_axis(sa,sb,axis,&message);
        if (clear && *clear) continue;
        if (!detail::regular_quadric_kind(sa.kind) || !detail::regular_quadric_kind(sb.kind))
          throw std::runtime_error("Complete operand discovery needs unsupported curved/curved pairs: "+message);
      }
    }
    pairs.push_back({{a.face,b.face},{charts.at(a.face),charts.at(b.face)}});
  }
  if (pairs.empty()) return IntersectionGraphResult{source,{},{},{}};
  // Keep the exact collection budget on the pairs that survive separation.
  options.max_pairs = std::min(options.max_pairs, size_t(4096));
  auto result = build_analytic_graph_batch(source,pairs,options,&message);
  if (!result) throw std::runtime_error("Complete analytic pair collection: "+message);
  return result;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}
std::optional<AnalyticOperandRegions> detail::prepare_operand_regions(
    const IntersectionGraphResult &graph, std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second, AnalyticOperandRegionOptions options,
    bool complete_pairs, std::string *error, bool align_planar_endpoints) try
{
  if (first.empty() || second.empty() || first.size()+second.size() > 4096 ||
      !options.max_faces || options.max_faces > 131072 ||
      first.size()+second.size() > options.max_faces ||
      !(options.regions.tolerance > 0) || !std::isfinite(options.regions.tolerance) ||
      options.regions.tolerance != options.cuts.crossings.distance_tolerance ||
      !options.regions.max_visits || options.regions.max_visits > 16777216)
    throw std::runtime_error("Invalid analytic operand face budget or reconstruction policy");
  struct Owner { size_t operand; AnalyticFaceRegion region; };
  std::map<Id,Owner> owners;
  const std::array groups{first,second};
  std::array<std::vector<Id>,2> original;
  for (size_t i = 0; i < 2; ++i) for (const auto &r : groups[i]) {
    const Face *f = face(graph.model,r.face);
    const Surface *s = f ? surface(graph.model,f->surface) : nullptr;
    if (!s || !owners.emplace(r.face,Owner{i,r}).second)
      throw std::runtime_error("Analytic operands have missing, repeated or shared faces");
    if (s->kind != SurfaceKind::Plane && s->kind != SurfaceKind::Sphere &&
        s->kind != SurfaceKind::Cylinder && s->kind != SurfaceKind::Cone &&
        s->kind != SurfaceKind::BSpline)
      throw std::runtime_error("Unsupported analytic operand surface");
    if (s->kind != SurfaceKind::Plane && !r.domain &&
        !(complete_pairs && detail::conical_tip_domain(graph.model, *f)))
      throw std::runtime_error("Curved analytic operands require source charts");
    original[i].push_back(r.face);
  }
  std::string message;
  if (!validate_source(graph.model,&message)) throw std::runtime_error(message);
  std::array<size_t,2> shell_counts{};
  if (options.require_closed_operands) for (size_t i = 0; i < 2; ++i) {
    const auto closed = assemble_native_faces(graph.model,original[i],true,&message);
    if (!closed) throw std::runtime_error("Analytic input operand closure: "+message);
    shell_counts[i] = closed->shells.size();
  }
  if (graph.cuts.size() > options.cuts.max_fragments)
    throw std::runtime_error("Analytic operand cut budget exceeded");
  std::optional<IntersectionGraphResult> completed;
  std::map<Id, std::vector<IntersectionFaceArc>> native_borders;
  const auto index_native_borders = [&]() {
    size_t work = options.regions.max_visits;
    for (const auto &entry : owners) {
      const Face &f = *face(graph.model, entry.first);
      const auto index_loop = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          if (!work) {
            throw std::runtime_error("Analytic native border completion exceeded its work budget");
          }
          --work;
          native_borders[use.edge].push_back({f.id, use, true});
        }
      };
      index_loop(f.outer);
      for (const auto &hole : f.holes) {
        index_loop(hole);
      }
    }
  };
  std::set<Id> incident;
  for (size_t index = 0; index < graph.cuts.size(); ++index) {
    const auto &cut = graph.cuts[index];
    std::array<size_t,2> expected{};
    std::set<Id> faces;
    for (const auto &use : cut.uses) {
      if (!owners.contains(use.face) || !faces.insert(use.face).second)
        throw std::runtime_error("Analytic cuts have missing or repeated operand face incidences");
      expected[owners.at(use.face).operand] += use.source_boundary ? 1 : 2;
      incident.insert(use.face);
    }
    for (size_t operand = 0; operand < expected.size(); ++operand) {
      if (expected[operand] == 2) {
        continue;
      }
      if (expected[operand] != 1 || !complete_pairs || !options.require_closed_operands) {
        throw std::runtime_error("Analytic cuts require two reconstructed border uses per operand");
      }
      // An interface following an original edge also belongs to the second
      // incident face of its closed operand. That face may only touch the
      // opposing support, so it did not contribute a separate cut.
      if (native_borders.empty()) {
        index_native_borders();
      }
      std::optional<IntersectionFaceArc> missing;
      for (const auto &border : native_borders[cut.edge]) {
        if (owners.at(border.face).operand != operand || faces.contains(border.face)) {
          continue;
        }
        if (missing) {
          throw std::runtime_error("Analytic native cut has ambiguous remaining border use");
        }
        missing = border;
      }
      if (!missing) {
        throw std::runtime_error("Analytic native cut is missing its second operand border use");
      }
      if (!missing->use.parameter_curve) {
        const Edge &rim = *edge(graph.model, cut.edge);
        const Surface &support = *surface(graph.model, face(graph.model, missing->face)->surface);
        const auto map = planar_parameter_curve(
            *curve(graph.model, rim.curve), rim, support, options.regions.tolerance);
        if (!map) {
          throw std::runtime_error("Analytic native cut cannot recover its border parameter map");
        }
        missing->use.parameter_curve = std::make_shared<const Curve>(*map);
        missing->use.parameter_tolerance = options.regions.tolerance;
      }
      if (!completed) {
        completed = graph;
      }
      incident.insert(missing->face);
      completed->cuts[index].uses.push_back(std::move(*missing));
    }
  }
  AnalyticOperandRegions result;
  if (graph.cuts.empty()) {
    result.partition.regions.model = graph.model;
    result.partition.regions.offsets = {0};
  }
  else {
    std::vector<IntersectionFaceRegionRequest> requests;
    for (Id id : incident) requests.push_back({id,owners.at(id).region.domain,options.regions});
    auto partition = resolve_cut_faces(
        completed ? *completed : graph, requests, options.cuts, complete_pairs, &message,
        align_planar_endpoints);
    if (!partition) throw std::runtime_error("Analytic operand reconstruction: "+message);
    result.partition = std::move(*partition);
  }
  const auto &regions = result.partition.regions;
  std::map<Id,size_t> replacements;
  for (size_t i = 0; i < result.partition.source_faces.size(); ++i)
    replacements.emplace(result.partition.source_faces[i],i);
  size_t total = 0;
  for (const auto &[id,owner] : owners) {
    auto emit = [&](Id piece) {
      if (total == options.max_faces)
        throw std::runtime_error("Analytic complete operand face budget exceeded");
      ++total;
      result.operands[owner.operand].push_back({{piece,owner.region.domain},id});
    };
    const auto found = replacements.find(id);
    if (found == replacements.end()) { emit(id); continue; }
    const size_t begin = regions.offsets[found->second], end = regions.offsets[found->second+1];
    if (begin == end) throw std::runtime_error("Analytic reconstruction lost source face material");
    for (size_t j = begin; j < end; ++j) emit(regions.faces[j]);
  }
  const auto endpoint_origins = complete_pairs && options.require_closed_operands ?
                                    exact_operand_endpoint_origins(
                                        graph.model, regions.model,
                                        result.partition.junction_changes) :
                                    detail::OperandEndpointOrigins{};
  if (options.require_closed_operands) for (size_t i = 0; i < 2; ++i) {
    std::vector<Id> faces;
    for (const auto &piece : result.operands[i]) faces.push_back(piece.region.face);
    const auto closed = complete_pairs ?
                            detail::assemble_reconstructed_operand_faces(
                                regions.model, faces, regions.material_walks, endpoint_origins, &message) :
                            assemble_native_faces(regions.model, faces, true, &message);
    if (!closed) throw std::runtime_error("Analytic reconstructed operand closure: "+message);
    if (closed->shells.size() != shell_counts[i])
      throw std::runtime_error("Analytic reconstruction changed operand shell component count");
    result.operand_shells[i] = closed->shells;
  }
  result.boundary_changes = {graph.vertices,graph.aliases,graph.partitions};
  return result;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}
std::optional<AnalyticOperandRegions> prepare_analytic_operand_regions(
    const IntersectionGraphResult &graph,
    std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,
    AnalyticOperandRegionOptions options,
    std::string *error)
{
  return detail::prepare_operand_regions(graph, first, second, options, false, error);
}
}  // namespace blender::solid
