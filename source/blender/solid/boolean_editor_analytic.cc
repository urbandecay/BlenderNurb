/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_clip.hh"
#include "SOL_face_regions.hh"
#include "SOL_parameter_curves.hh"
#include "analytic_operand_internal.hh"
#include "cone_chart.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "planar_projection.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>

namespace blender::solid {
namespace {
std::optional<Surface> recover_conic_face_plane(const Face &face,
                                                const Surface &support,
                                                const IdIndex<Edge> &edges,
                                                const IdIndex<Curve> &curves)
{
  using detail::exact::line_plane_sign;
  const Curve *conic = nullptr;
  const auto find_conic = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      const Curve *curve = curves.at(edges.at(use.edge)->curve);
      if (use.parameter_curve ||
          (curve->kind != CurveKind::Line && curve->kind != CurveKind::Conic))
      {
        return false;
      }
      if (!conic && curve->kind == CurveKind::Conic) {
        conic = curve;
      }
    }
    return true;
  };
  if (!find_conic(face.outer) || !std::ranges::all_of(face.holes, find_conic) || !conic) {
    return {};
  }
  const auto contains_borders = [&](const Surface &plane) {
    Surface directions = plane;
    directions.origin = {};
    const auto contains_loop = [&](const std::vector<Coedge> &loop) {
      return std::ranges::all_of(loop, [&](const Coedge &use) {
        const Curve &curve = *curves.at(edges.at(use.edge)->curve);
        const auto tangent = [&](Vec3 v) {
          return line_plane_sign(directions, {0, CurveKind::Line, v}, 0) == 0;
        };
        return line_plane_sign(plane, {0, CurveKind::Line, curve.origin}, 0) == 0 &&
               tangent(curve.u) && (curve.kind == CurveKind::Line || tangent(curve.v));
      });
    };
    return contains_loop(face.outer) && std::ranges::all_of(face.holes, contains_loop);
  };
  if (contains_borders(support)) {
    return {};
  }
  Surface recovered = support;
  recovered.origin = conic->origin;
  recovered.u = conic->u;
  recovered.v = conic->v;
  const double orientation = dot(cross(recovered.u, recovered.v), cross(support.u, support.v));
  if (!std::isfinite(orientation) || orientation == 0 || !contains_borders(recovered)) {
    return {};
  }
  if (orientation < 0) {
    recovered.v = recovered.v * -1;
  }
  return recovered;
}

/* Older line drawing could round one endpoint on evaluating origin + delta.
 * Extrusion then copied the rounded vertex into a side rail, even though the
 * authored planar support still fixed the original coordinate. Recover that
 * coordinate from the incident faces of a closed, straight-sided operand.
 * Only its own topology can supply the constraint. */
bool recover_orthogonal_planar_borders(Model &model, std::span<const AnalyticFaceRegion> regions)
{
  const IdIndex<Face> faces(model.faces);
  const IdIndex<Surface> surfaces(model.surfaces);
  const IdIndex<Edge> edges(model.edges);
  const IdIndex<Curve> curves(model.curves);
  const IdIndex<Vertex> vertices(model.vertices);
  struct Border {
    int uses = 0;
    bool mapped = false;
  };
  std::map<Id, Border> borders;
  std::map<Id, std::array<std::optional<double>, 3>> constraints;
  for (const AnalyticFaceRegion &region : regions) {
    const Face &face = *faces.at(region.face);
    const Surface &plane = *surfaces.at(face.surface);
    if (plane.kind != SurfaceKind::Plane) {
      return false;
    }
    int fixed = 0;
    while (fixed < 3 && (plane.u[fixed] != 0 || plane.v[fixed] != 0)) {
      ++fixed;
    }
    if (fixed == 3) {
      return false;
    }
    const double value = plane.origin[fixed];
    const auto constrain = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        const Edge &edge = *edges.at(use.edge);
        if (curves.at(edge.curve)->kind != CurveKind::Line) {
          return false;
        }
        Border &border = borders[edge.id];
        ++border.uses;
        border.mapped |= bool(use.parameter_curve);
        for (Id id : edge.vertices) {
          std::optional<double> &constraint = constraints[id][fixed];
          if (constraint && *constraint != value) {
            return false;
          }
          constraint = value;
        }
      }
      return true;
    };
    if (!constrain(face.outer) || !std::ranges::all_of(face.holes, constrain)) {
      return false;
    }
  }
  const auto adjacent = [](double old, double target) {
    return old == target || std::nextafter(old, target) == target;
  };
  std::map<Id, Vec3> adjusted;
  for (const auto &[id, axes] : constraints) {
    const Vec3 point = vertices.at(id)->position;
    Vec3 corrected = point;
    for (int axis = 0; axis < 3; ++axis) {
      if (axes[axis]) {
        if (!adjacent(point[axis], *axes[axis])) {
          return false;
        }
        corrected[axis] = *axes[axis];
      }
    }
    if (corrected != point) {
      adjusted.emplace(id, corrected);
    }
  }
  if (adjusted.empty()) {
    return false;
  }
  const auto position = [&](Id id) {
    const auto corrected = adjusted.find(id);
    return corrected == adjusted.end() ? vertices.at(id)->position : corrected->second;
  };
  std::map<Id, std::pair<Edge, Curve>> replacements;
  for (const Edge &edge : model.edges) {
    const auto border = borders.find(edge.id);
    const bool touched = adjusted.contains(edge.vertices[0]) ||
                         adjusted.contains(edge.vertices[1]);
    if (border == borders.end()) {
      if (touched) {
        return false;
      }
      continue;
    }
    if (border->second.uses != 2) {
      return false;
    }
    if (!touched) {
      continue;
    }
    const Vec3 first = position(edge.vertices[0]), last = position(edge.vertices[1]);
    const Curve &line = *curves.at(edge.curve);
    const Vec3 old_first = evaluate(line, edge.start), old_last = evaluate(line, edge.end);
    int varying = -1;
    for (int axis = 0; axis < 3; ++axis) {
      if (!adjacent(old_first[axis], first[axis]) || !adjacent(old_last[axis], last[axis])) {
        return false;
      }
      if (first[axis] != last[axis]) {
        if (varying >= 0 || line.u[axis] == 0) {
          return false;
        }
        varying = axis;
      }
      else if (line.u[axis] != 0) {
        return false;
      }
    }
    if (varying < 0 || (old_first[varying] < old_last[varying]) !=
                           (first[varying] < last[varying]))
    {
      return false;
    }
    Surface endpoint;
    endpoint.origin = first;
    endpoint.u[(varying + 1) % 3] = 1;
    endpoint.v[(varying + 2) % 3] = 1;
    const bool exact_start = detail::exact::line_plane_sign(endpoint, line, edge.start) == 0;
    endpoint.origin = last;
    if (line.origin[(varying + 1) % 3] == first[(varying + 1) % 3] &&
        line.origin[(varying + 2) % 3] == first[(varying + 2) % 3] && exact_start &&
        detail::exact::line_plane_sign(endpoint, line, edge.end) == 0)
    {
      continue;
    }
    if (border->second.mapped) {
      return false;
    }
    Curve corrected = line;
    corrected.origin = first;
    corrected.origin[varying] = 0;
    corrected.u = {};
    corrected.u[varying] = 1;
    Edge trim = edge;
    trim.start = first[varying];
    trim.end = last[varying];
    replacements.emplace(edge.id, std::pair{trim, corrected});
  }
  // A face outside this operand must not own any of its corrected vertices
  // or edges through an additional reference to a shared border.
  for (const Face &face : model.faces) {
    const auto check_uses = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        const Edge &edge = *edges.at(use.edge);
        if ((adjusted.contains(edge.vertices[0]) || adjusted.contains(edge.vertices[1])) &&
            --borders.at(edge.id).uses < 0)
        {
          return false;
        }
      }
      return true;
    };
    if (!check_uses(face.outer) || !std::ranges::all_of(face.holes, check_uses)) {
      return false;
    }
  }
  if (replacements.size() > std::numeric_limits<Id>::max() - model.next_id) {
    return false;
  }
  for (Vertex &vertex : model.vertices) {
    if (const auto point = adjusted.find(vertex.id); point != adjusted.end()) {
      vertex.position = point->second;
    }
  }
  for (Edge &edge : model.edges) {
    if (const auto replacement = replacements.find(edge.id); replacement != replacements.end()) {
      auto &[trim, line] = replacement->second;
      line.id = trim.curve = model.next_id++;
      model.curves.push_back(line);
      edge = trim;
    }
  }
  model.affine_source.reset();
  return true;
}

void map_swept_rims(const Model &model, const Surface &cylinder, Face &face)
{
  if (face.outer.size() != 4) {
    return;
  }
  const Edge &bottom = *edge(model, face.outer[0].edge);
  const Edge &top = *edge(model, face.outer[2].edge);
  const Curve &ring = *curve(model, top.curve);
  const Curve &profile = *curve(model, bottom.curve);
  if (profile.kind != CurveKind::Conic || profile.origin != cylinder.origin ||
      profile.u != cylinder.u || profile.v != cylinder.v || ring.kind != CurveKind::Conic ||
      ring.origin != cylinder.origin + cylinder.w || ring.u != cylinder.u ||
      ring.v != cylinder.v || bottom.start != top.start || bottom.end != top.end)
  {
    return;
  }
  // These rims came from the same native sweep. Their axial coordinates
  // are 0 and 1 even if evaluating their stored world positions rounded.
  std::array<Curve, 4> maps;
  maps[0] = {0, CurveKind::Line, {}, {1, 0, 0}};
  maps[2] = {0, CurveKind::Line, {0, 1, 0}, {1, 0, 0}};
  const auto endpoint = [&](Id id) -> std::optional<Vec3> {
    for (int i = 0; i < 2; ++i) {
      const double angle = i ? bottom.end : bottom.start;
      if (bottom.vertices[i] == id) {
        return Vec3{angle, 0, 0};
      }
      if (top.vertices[i] == id) {
        return Vec3{angle, 1, 0};
      }
    }
    return {};
  };
  for (int i : {1, 3}) {
    const Edge &rail = *edge(model, face.outer[i].edge);
    const auto first = endpoint(rail.vertices[0]), last = endpoint(rail.vertices[1]);
    if (rail.start != 0 || rail.end != 1 || !first || !last || first->x != last->x) {
      return;
    }
    maps[i] = {0, CurveKind::Line, *first, *last - *first};
  }
  for (int i = 0; i < 4; ++i) {
    const Coedge &use = face.outer[i];
    const Edge &e = *edge(model, use.edge);
    if (use.parameter_curve ||
        check_parameter_curve(*curve(model, e.curve), maps[i], cylinder, e,
                              use.parameter_tolerance).status != ParameterCurveStatus::Verified)
    {
      return;
    }
  }
  for (int i = 0; i < 4; ++i) {
    face.outer[i].parameter_curve = std::make_shared<const Curve>(maps[i]);
  }
}
}  // namespace

SurfaceDomain detail::prepare_cylinder_trim_chart(const Model &model, Face &f, size_t &visits)
{
  constexpr double period = 2*std::numbers::pi;
  constexpr size_t max_visits = 1048576;
  const Surface &s = *surface(model,f.surface);
  map_swept_rims(model, s, f);
  const double determinant = dot(s.u,cross(s.v,s.w));
  if (!std::isfinite(determinant) || determinant == 0)
    throw std::runtime_error("Editable analytic Boolean has a singular Cylinder frame");
  const Vec3 rx = cross(s.v,s.w)/determinant,ry = cross(s.w,s.u)/determinant,
             rz = cross(s.u,s.v)/determinant;
  // Preserve an exactly represented native axial parameter when inverse-frame
  // dot products would add rounding. A proposed quotient must satisfy ALL
  // original coordinate equations; otherwise retain the checked numerical map.
  auto axial_parameter = [&](Vec3 point,Vec3 origin,double fallback) {
    auto visit = [&]() {
      if (visits == max_visits) throw std::runtime_error("Editable analytic map work exceeded");
      ++visits;
    };
    int axis = 0;
    for (int i = 1; i < 3; ++i) if (std::abs(s.w[i]) > std::abs(s.w[axis])) axis = i;
    visit(); const auto delta = detail::exact::product_sum({{point[axis]},{-origin[axis]}});
    if (!delta) return fallback;
    long double sum = 0; for (auto term : *delta) sum += term;
    const double candidate = double(sum/s.w[axis]);
    if (!std::isfinite(candidate)) return fallback;
    for (int i = 0; i < 3; ++i) {
      visit(); const auto sign = detail::exact::product_sum_sign({
          {origin[i]},{s.w[i],candidate},{-point[i]}});
      if (!sign || *sign) return fallback;
    }
    return candidate;
  };
  std::vector<Coedge *> uses;
  for (auto &use : f.outer) uses.push_back(&use);
  for (auto &hole : f.holes) for (auto &use : hole) uses.push_back(&use);
  std::map<Coedge *,Curve> maps;
  double center = 0; bool anchored = false;
  for (const Coedge *use : uses) {
    if (use->parameter_curve) {
      const Edge &e = *edge(model, use->edge);
      center = evaluate(*use->parameter_curve, e.start / 2 + e.end / 2).x;
      anchored = true;
      break;
    }
  }
  // A native elliptic rim supplies an angular branch. Proposed maps are only
  // candidates until their COMPLETE original intervals pass correspondence.
  for (Coedge *use : uses) {
    const Edge &e = *edge(model,use->edge); const Curve &c = *curve(model,e.curve);
    if (use->parameter_curve || c.kind != CurveKind::Conic) continue;
    const double phase = std::atan2(dot(c.u,ry),dot(c.u,rx));
    const double sense = dot(c.u,rx)*dot(c.v,ry)-dot(c.u,ry)*dot(c.v,rx) > 0 ? 1 : -1;
    double offset = phase;
    const double middle = phase+sense*(e.start/2+e.end/2);
    if (anchored) offset += period*std::round((center-middle)/period);
    else { center = middle; anchored = true; }
    const double height = axial_parameter(c.origin,s.origin,dot(c.origin-s.origin,rz));
    maps.emplace(use,Curve{0,CurveKind::Line,{offset,height,0},{sense,0,0}});
  }
  if (!anchored) throw std::runtime_error("Editable Cylinder chart needs a stored map or original elliptic rim");
  SurfaceDomain chart{{INFINITY,INFINITY},{-INFINITY,-INFINITY}};
  for (Coedge *use : uses) {
    const Edge &e = *edge(model,use->edge); const Curve &c = *curve(model,e.curve);
    if (!use->parameter_curve && c.kind == CurveKind::Line) {
      const Vec3 p = c.origin-s.origin;
      double angle = std::atan2(dot(p,ry),dot(p,rx));
      angle += period*std::round((center-angle)/period);
      const double speed = axial_parameter(c.u,{},dot(c.u,rz));
      maps.emplace(use,Curve{0,CurveKind::Line,{angle,dot(p,rz),0},{0,speed,0}});
    }
    if (!use->parameter_curve && !maps.contains(use))
      throw std::runtime_error("Editable Cylinder chart needs a map for this curved border");
    if (visits == max_visits) throw std::runtime_error("Editable analytic map work exceeded");
    const Curve &uv = use->parameter_curve ? *use->parameter_curve : maps.at(use);
    const double tolerance = use->parameter_curve ? use->parameter_tolerance : 1e-9;
    const auto checked = check_parameter_curve(c,uv,s,e,tolerance,nullptr,nullptr,
                                               std::min(size_t(8192),max_visits-visits));
    visits += checked.visited;
    if (checked.status != ParameterCurveStatus::Verified) {
      if (use->parameter_curve || c.kind != CurveKind::Conic || visits >= max_visits) {
        throw std::runtime_error("Editable Cylinder border needs a supported complete-interval parameter map");
      }
      // Older analytic outputs could omit the map of an oblique section.
      // The angular rim proposal still selects a turn. Fit the changing
      // height over that turn and verify the complete original interval.
      const double start = evaluate(uv, e.start).x, end = evaluate(uv, e.end).x;
      const auto [low, high] = std::minmax(start, end);
      const double width = high - low;
      const double margin = std::min(1e-6, (period - width) / 4);
      if (!(width > 0 && margin > 0)) {
        throw std::runtime_error("Editable Cylinder border needs a regular angular interval");
      }
      const double axial_extent = std::abs(dot(c.u, rz)) + std::abs(dot(c.v, rz)) + margin;
      const SurfaceDomain proposal{{low - margin, uv.origin.y - axial_extent},
                                   {high + margin, uv.origin.y + axial_extent}};
      ParameterCurveFitOptions fitting;
      fitting.tolerance = tolerance;
      fitting.max_visits = std::min(fitting.max_visits, max_visits - visits);
      auto fit = fit_parameter_curve(c, e, s, proposal, fitting);
      visits += fit.visited;
      if (fit.status != ParameterCurveStatus::Verified || !fit.curve) {
        throw std::runtime_error("Editable Cylinder border fitting: " + fit.message);
      }
      maps.at(use) = std::move(*fit.curve);
    }
    const auto bounds = bound_curve(uv,e.start,e.end);
    if (!bounds) throw std::runtime_error("Editable Cylinder parameter map is unbounded");
    for (int axis = 0; axis < 2; ++axis) {
      chart.min[axis] = std::min(chart.min[axis],bounds->min[axis]);
      chart.max[axis] = std::max(chart.max[axis],bounds->max[axis]);
    }
    if (!use->parameter_curve) {
      use->parameter_curve = std::make_shared<const Curve>(uv);
      use->parameter_tolerance = tolerance;
    }
  }
  const double span = chart.max[0]-chart.min[0];
  if (!(span > 0 && span < period-1e-10))
    throw std::runtime_error("Editable Cylinder needs a regular chart excluding a full wrap");
  for (int axis = 0; axis < 2; ++axis) {
    const double padding = std::min(1e-8*std::max({1.,std::abs(chart.min[axis]),std::abs(chart.max[axis])}),
                                    axis == 0 ? (period-span)/4 : INFINITY);
    chart.min[axis] = std::nextafter(chart.min[axis]-padding,-INFINITY);
    chart.max[axis] = std::nextafter(chart.max[axis]+padding,INFINITY);
    if (!std::isfinite(chart.min[axis]) || !std::isfinite(chart.max[axis]) ||
        !std::isfinite(chart.max[axis]-chart.min[axis]) || chart.min[axis] >= chart.max[axis])
      throw std::runtime_error("Editable Cylinder chart exceeded numerical range");
  }
  return chart;
}

namespace {
ParametricSurface face_cover(const Model &model,
                             const Face &face,
                             const IdIndex<Edge> &edges,
                             const IdIndex<Curve> &curves,
                             size_t &cylinder_work,
                             size_t &cone_work)
{
  const Surface &s = *surface(model, face.surface);
  if (s.kind == SurfaceKind::Plane) {
    SurfaceBounds box{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};
    const auto collect = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        const Edge &e = *edges.at(use.edge);
        const auto bounds = bound_curve(*curves.at(e.curve), e.start, e.end);
        if (!bounds) {
          throw std::runtime_error("Could not enclose the planar face opposite a cone tip");
        }
        for (int axis = 0; axis < 3; ++axis) {
          box.min[axis] = std::min(box.min[axis], bounds->min[axis]);
          box.max[axis] = std::max(box.max[axis], bounds->max[axis]);
        }
      }
    };
    collect(face.outer);
    for (const auto &hole : face.holes) {
      collect(hole);
    }
    return {SurfaceDomain{}, {}, [box](SurfaceDomain) { return std::optional(box); }};
  }
  std::string error;
  Face candidate = face;
  std::optional<SurfaceDomain> chart;
  if (s.kind == SurfaceKind::Cylinder) {
    chart = detail::prepare_cylinder_trim_chart(model, candidate, cylinder_work);
  }
  else if (s.kind == SurfaceKind::Cone) {
    chart = detail::conical_tip_domain(model, face);
    if (!chart) {
      chart = complete_conical_trim_maps(candidate, s, edges, curves, cone_work, &error);
    }
  }
  else if (s.kind == SurfaceKind::Sphere) {
    chart = spherical_trim_domain(face, edges);
    if (!chart) {
      chart = SurfaceDomain{{0, -std::numbers::pi / 2}, {2 * std::numbers::pi, std::numbers::pi / 2}};
    }
  }
  else if (s.kind == SurfaceKind::BSpline && s.spline) {
    if (const auto domain = spline_domain(*s.spline, &error)) {
      const auto &[u, v] = *domain;
      chart = SurfaceDomain{{u.min, v.min}, {u.max, v.max}};
    }
  }
  const auto cover = chart ? parametric_surface(model, s.id, *chart, &error) : std::nullopt;
  if (!cover) {
    throw std::runtime_error("Could not enclose the curved face opposite a cone tip: " + error);
  }
  return *cover;
}

}  // namespace

std::optional<Model> detail::partition_separated_cone_tips(const Model &model,
                                                         std::map<Id, size_t> &owners,
                                                         std::map<Id, Id> &face_sources)
{
  std::array<std::vector<const Face *>, 2> source_faces;
  using Tip = std::pair<const Face *, SurfaceDomain>;
  std::array<std::vector<Tip>, 2> tips;
  for (const Face &f : model.faces) {
    if (const auto it = owners.find(f.id); it != owners.end()) {
      source_faces[it->second].push_back(&f);
      if (auto domain = conical_tip_domain(model, f)) {
        tips[it->second].emplace_back(&f, *domain);
      }
    }
  }
  struct OpposingFace {
    const Surface &support;
    ParametricSurface cover;
  };
  struct Subdivision {
    size_t operand;
    std::vector<Id> faces;
    Surface plane;
  };
  if (tips[0].empty() && tips[1].empty()) {
    return {};
  }
  const IdIndex<Edge> edges(model.edges);
  const IdIndex<Curve> curves(model.curves);
  std::vector<Subdivision> subdivisions;
  size_t cylinder_work = 0, cone_work = 1048576, box_work = 32768;
  constexpr double clearance = 1e-9;
  for (size_t operand = 0; operand < 2; ++operand) {
    if (tips[operand].empty()) {
      continue;
    }
    std::vector<OpposingFace> opposite;
    for (const Face *f : source_faces[1 - operand]) {
      opposite.push_back({*surface(model, f->surface),
                          face_cover(model, *f, edges, curves, cylinder_work, cone_work)});
    }
    std::map<std::array<double, 12>, std::vector<Tip>> frames;
    for (const auto &[tip, domain] : tips[operand]) {
      const Surface &s = *surface(model, tip->surface);
      const Curve &c = *curve(model, s.curve);
      const std::array coefficients{s.origin.x, s.origin.y, s.origin.z,
                                    c.origin.x, c.origin.y, c.origin.z,
                                    c.u.x, c.u.y, c.u.z, c.v.x, c.v.y, c.v.z};
      frames[coefficients].emplace_back(tip, domain);
    }
    for (const auto &[frame, sectors] : frames) {
      const auto clear = [&](std::optional<double> cutoff) {
        for (const auto &[face, full] : sectors) {
          SurfaceDomain domain = full;
          if (cutoff) {
            domain.min[1] = std::max(full.min[1], *cutoff - 1e-8);
          }
          const auto tip = parametric_surface(model, face->surface, domain);
          if (!tip) {
            return false;
          }
          for (const auto &other : opposite) {
            if (other.support.kind == SurfaceKind::Plane &&
                plane_misses_chart(other.support, *tip, box_work, clearance))
            {
              continue;
            }
            const auto gap = prove_surface_separation(
                *tip, other.cover, 1.0 / 256, clearance, std::min(box_work, size_t(4096)));
            box_work -= gap.visited;
            if (gap.status != SurfaceCandidateStatus::Complete) {
              return false;
            }
          }
        }
        return true;
      };
      if (clear(std::nullopt)) {
        continue;
      }
      double cutoff = .5;
      for (; cutoff < 1 - 1.0 / 4096 && box_work; cutoff = (cutoff + 1) / 2) {
        if (clear(cutoff)) {
          break;
        }
      }
      if (cutoff >= 1 - 1.0 / 4096 || !box_work) {
        throw std::runtime_error("Could not prove a cone tip neighborhood clear of the opposing solid");
      }
      const Surface &s = *surface(model, sectors.front().first->surface);
      const Curve &c = *curve(model, s.curve);
      auto &split = subdivisions.emplace_back(Subdivision{
          operand, {}, {0, SurfaceKind::Plane, c.origin * (1 - cutoff) + s.origin * cutoff, c.u, c.v}});
      for (const auto &[face, domain] : sectors) {
        split.faces.push_back(face->id);
      }
    }
  }
  std::optional<Model> result;
  std::map<Id, size_t> new_owners;
  std::map<Id, Id> new_sources;
  for (const auto &subdivision : subdivisions) {
    std::string error;
    std::vector<Id> apex;
    auto next = partition_cone_tip_faces(result ? *result : model, subdivision.faces,
                                         subdivision.plane, apex, &error);
    if (!next) {
      throw std::runtime_error("Could not subdivide the cone below its tip: " + error);
    }
    result = std::move(next);
    for (size_t i = 0; i < apex.size(); ++i) {
      const Id input = subdivision.faces[i];
      const auto parent = face_sources.find(input);
      new_owners.emplace(apex[i], subdivision.operand);
      new_sources.emplace(apex[i], parent == face_sources.end() ? input : parent->second);
    }
  }
  owners.merge(new_owners);
  face_sources.merge(new_sources);
  return result;
}

std::optional<NativeFaceAssembly> boolean_editor_analytic_bodies(const Model &source,
    std::span<const Id> first,std::span<const Id> second,BooleanOperation operation,std::string *error) try
{
  if (first.empty() || second.empty() || source.faces.size() > 4096 || source.edges.size() > 131072)
    throw std::runtime_error("Invalid editable analytic Boolean operands or preparation budget");
  std::string message;
  if (!validate(source,&message)) throw std::runtime_error(message);
  std::map<Id,size_t> ownership;
  size_t occurrences = 0;
  const std::array groups{first,second};
  for (size_t i = 0; i < 2; ++i) for (Id id : groups[i]) {
    if (!face(source,id) || !ownership.emplace(id,i).second)
      throw std::runtime_error("Editable analytic operands need unique disjoint original face IDs");
    const Face &f = *face(source,id);
    auto count = [&](const auto &loop) {
      if (loop.size() > 1048576-occurrences)
        throw std::runtime_error("Editable analytic border preparation exceeded its work budget");
      occurrences += loop.size();
    };
    count(f.outer); for (const auto &hole : f.holes) count(hole);
  }
  auto periodic = boolean_partition_periodic_face_charts(source, &message, true);
  if (!periodic) throw std::runtime_error("Editable analytic periodic preparation: "+message);
  std::map<Id,size_t> owners;
  std::map<Id, Id> authored;
  for (const auto &parent : periodic->parents) {
    if (ownership.contains(parent.source)) {
      owners.emplace(parent.face, ownership.at(parent.source));
      authored.emplace(parent.face, parent.source);
    }
  }
  Model &prepared = periodic->model;
  if (auto refined = detail::partition_separated_cone_tips(prepared, owners, authored)) {
    prepared = std::move(*refined);
  }
  const IdIndex<Edge> edges(prepared.edges);
  const IdIndex<Curve> curves(prepared.curves);
  std::array<std::vector<AnalyticFaceRegion>,2> regions;
  size_t visits = 0;
  size_t conical_fit_work = 1048576;
  for (Face &f : prepared.faces) if (owners.contains(f.id)) {
    const Surface &s = *surface(prepared,f.surface);
    if (s.kind == SurfaceKind::Plane) regions[owners.at(f.id)].push_back({f.id,std::nullopt});
    else if (s.kind == SurfaceKind::Cylinder)
      regions[owners.at(f.id)].push_back({f.id,detail::prepare_cylinder_trim_chart(prepared,f,visits)});
    else if (s.kind == SurfaceKind::Cone) {
      if (detail::conical_tip_domain(prepared, f)) {
        regions[owners.at(f.id)].push_back({f.id, std::nullopt});
        continue;
      }
      const auto domain = complete_conical_trim_maps(f, s, edges, curves, conical_fit_work, &message);
      if (!domain) {
        throw std::runtime_error("Editable analytic Boolean: " + message);
      }
      regions[owners.at(f.id)].push_back({f.id, *domain});
    }
    else {
      throw std::runtime_error("Editable analytic Boolean requires Plane, Cylinder, or Cone faces");
    }
  }
  AnalyticFaceGroupBooleanOptions options;
  options.collection.max_pairs = std::max(options.collection.max_pairs,
                                           regions[0].size() * regions[1].size());
  auto result = boolean_analytic_face_groups(prepared, regions[0], regions[1], operation,
                                             options, &message);
  if (!result) {
    // An affine edit can round the independent plane frame away from an
    // authored rim. The rim supplies a replacement only when every original
    // border lies exactly on it. Keep the original trim identities and curves.
    bool recovered_plane = false;
    for (Face &f : prepared.faces) {
      const Surface &support = *surface(prepared, f.surface);
      if (!owners.contains(f.id) || support.kind != SurfaceKind::Plane) {
        continue;
      }
      if (auto recovered = recover_conic_face_plane(f, support, edges, curves)) {
        if (prepared.next_id == std::numeric_limits<Id>::max()) {
          throw std::runtime_error("Editable analytic plane recovery exhausted native IDs");
        }
        recovered->id = prepared.next_id++;
        f.surface = recovered->id;
        prepared.surfaces.push_back(*recovered);
        recovered_plane = true;
      }
    }
    if (recovered_plane) {
      result = boolean_analytic_face_groups(prepared, regions[0], regions[1], operation,
                                             options, &message);
    }
  }
  if (!result) {
    const bool recovered_first = recover_orthogonal_planar_borders(prepared, regions[0]);
    const bool recovered_second = recover_orthogonal_planar_borders(prepared, regions[1]);
    if ((recovered_first || recovered_second) && validate_source(prepared)) {
      result = boolean_analytic_face_groups(prepared, regions[0], regions[1], operation,
                                            options, &message);
    }
  }
  if (!result) throw std::runtime_error("Editable analytic Boolean: "+message);
  if (result->face_sources.empty()) {
    for (const Face &face : result->model.faces) {
      if (authored.contains(face.id)) {
        result->face_sources.push_back({face.id, face.id});
      }
    }
  }
  for (BooleanFaceSource &entry : result->face_sources) {
    entry.source = authored.at(entry.source);
  }
  const IdIndex<Edge> result_edges(result->model.edges);
  const IdIndex<Surface> result_surfaces(result->model.surfaces);
  const bool needs_cylinder_maps = std::any_of(
      result->model.faces.begin(), result->model.faces.end(), [&](const Face &f) {
        if (result_surfaces.at(f.surface)->kind != SurfaceKind::Cylinder) {
          return false;
        }
        const auto has_fitted_map = [](const auto &loop) {
          return std::any_of(loop.begin(), loop.end(), [](const Coedge &use) {
            return use.parameter_curve && use.parameter_curve->kind != CurveKind::Line;
          });
        };
        return has_fitted_map(f.outer) ||
               std::any_of(f.holes.begin(), f.holes.end(), has_fitted_map) ||
               (!f.holes.empty() && !detail::touching_trim_vertices(f, result_edges).empty());
      });
  // Fitted cuts and touching cylindrical trims retain the checked chart used
  // during assembly. The viewport reuses it to recover the material walk.
  if (needs_cylinder_maps ||
      std::any_of(result->model.surfaces.begin(), result->model.surfaces.end(), [](const Surface &s) {
        return s.kind == SurfaceKind::Cone;
      }) || std::any_of(result->model.curves.begin(), result->model.curves.end(), [](const Curve &curve) {
        return curve.kind == CurveKind::BSpline;
      }))
  {
    if (!validate_source(result->model, &message))
      throw std::runtime_error("Mapped analytic output failed source validation: " + message);
    return result;
  }
  // These are auxiliary geometric maps generated in this private transaction,
  // not artist texture UVs. The spatial curves/parameters remain native. Only
  // publish after the independent legacy whole-curve support gate accepts them.
  for (Face &f : result->model.faces) {
    auto clear = [](auto &loop) { for (auto &use : loop) use.parameter_curve.reset(); };
    clear(f.outer); for (auto &hole : f.holes) clear(hole);
  }
  if (!validate(result->model,&message))
    throw std::runtime_error("Editable analytic output cannot pass editing/display validation: "+message);
  return result;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}
}  // namespace blender::solid
