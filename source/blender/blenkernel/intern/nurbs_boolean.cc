/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_nurbs_boolean.hh"
#include "BKE_curve.hh"
#include "BKE_nurbs_legacy_edit.hh"

#include "BKE_nurbs_evaluate.hh"
#include "BKE_nurbs_refine.hh"
#include "BKE_nurbs_topology.hh"
#include "BLI_listbase.h"
#include "MEM_guardedalloc.h"
#include "SOL_boolean.hh"
#include "SOL_boolean_replay.hh"
#include "SOL_classify.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_parametric.hh"
#include "SOL_spline.hh"
#include "SOL_sheet_split.hh"
#include "SOL_unify.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "nurbs_solid_geometry.hh"
#include "nurbs_topology_edit.hh"
#include "spline_sweep.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <span>
#include <stdexcept>

namespace blender::bke::nurbs {
namespace {

using solid::Vec3;
using solid::detail::exact::product_sum_sign;

constexpr double minimum_trim_tolerance = 1e-9;

Vec3 point(const double (&coordinates)[3])
{
  return {coordinates[0], coordinates[1], coordinates[2]};
}

solid::Model import_faces(const NurbsGeometry &source, const ComponentClosure &closure)
{
  solid::Model model;
  model.next_id = solid::Id(source.next_id);
  std::map<int64_t, std::shared_ptr<const solid::Curve>> pcurves;
  for (const NurbsCurveGeometry &curve : source.curves) {
    if (!closure.curves.contains(curve.id)) {
      continue;
    }
    if (curve.dimension == 2) {
      pcurves.emplace(curve.id, std::make_shared<const solid::Curve>(detail::solid_curve(curve)));
    }
    else {
      model.curves.push_back(detail::solid_curve(curve));
    }
  }
  for (const NurbsSurfaceGeometry &surface : source.surfaces) {
    if (closure.surfaces.contains(surface.id)) {
      model.surfaces.push_back(detail::solid_surface(surface));
    }
  }
  for (const NurbsTopologyVertex &vertex : source.vertices) {
    if (closure.vertices.contains(vertex.id)) {
      model.vertices.push_back({solid::Id(vertex.id), point(vertex.position)});
    }
  }
  for (const NurbsTopologyEdge &edge : source.edges) {
    if (closure.edges.contains(edge.id)) {
      model.edges.push_back({solid::Id(edge.id), solid::Id(edge.curve_id),
                            {solid::Id(edge.vertex_ids[0]), solid::Id(edge.vertex_ids[1])},
                            edge.parameter_range[0], edge.parameter_range[1]});
    }
  }
  for (const NurbsTopologyFace &face : source.faces) {
    if (!closure.faces.contains(face.id)) {
      continue;
    }
    solid::Face result{solid::Id(face.id), solid::Id(face.surface_id)};
    result.orientation = face.orientation;
    for (const NurbsTopologyLoop &loop : face.loops) {
      auto &ring = loop.is_inner ? result.holes.emplace_back() : result.outer;
      for (const NurbsTopologyEdgeUse &use : loop.edge_uses) {
        ring.push_back({solid::Id(use.edge_id), bool(use.reversed), pcurves.at(use.pcurve_id),
                        std::max(minimum_trim_tolerance, use.tolerance)});
      }
    }
    model.faces.push_back(std::move(result));
  }
  return model;
}

int64_t next_id(NurbsGeometry &geometry)
{
  if (geometry.next_id == std::numeric_limits<int64_t>::max()) {
    throw std::runtime_error("NURBS Boolean exhausted its topology identities");
  }
  return geometry.next_id++;
}

template<typename T> T *copy_array(const std::vector<T> &values)
{
  T *array = MEM_new_array_uninitialized<T>(values.size(), __func__);
  std::ranges::copy(values, array);
  return array;
}

NurbsControlPoint *copy_poles(const std::vector<Vec3> &poles, const std::vector<double> &weights)
{
  auto *points = MEM_new_array<NurbsControlPoint>(poles.size(), __func__);
  for (size_t i = 0; i < poles.size(); ++i) {
    points[i] = {{poles[i].x, poles[i].y, poles[i].z}, weights[i]};
  }
  return points;
}

NurbsCurveGeometry *export_curve(NurbsGeometry &geometry,
                                 const solid::Curve &curve,
                                 const solid::Edge &edge,
                                 int dimension)
{
  const auto [a, b] = std::minmax(edge.start, edge.end);
  solid::RationalBSplineCurve line;
  const auto *source = curve.spline.get();
  if (curve.kind == solid::CurveKind::Line) {
    line = {1, {a, a, b, b}, {evaluate(curve, a), evaluate(curve, b)}, {1, 1}};
    source = &line;
  }
  if (!source) {
    throw std::runtime_error("NURBS Boolean result has a curve without an exact NURBS representation");
  }
  OwnedCurve result(MEM_new<NurbsCurveGeometry>(__func__));
  result->id = next_id(geometry);
  result->order = source->degree + 1;
  result->dimension = dimension;
  result->points_num = int(source->poles.size());
  result->knots_num = int(source->knots.size());
  result->points = copy_poles(source->poles, source->weights);
  result->knots = copy_array(source->knots);
  if (dimension == 2 && (a != source->knots.front() || b != source->knots.back())) {
    const auto start = evaluate_curve(*result, a);
    const auto end = evaluate_curve(*result, b);
    if (!start || !end) {
      throw std::runtime_error("Could not evaluate the retained NURBS Boolean trim");
    }
    const Vec3 start_uv{start->position.x, start->position.y, start->position.z};
    const Vec3 end_uv{end->position.x, end->position.y, end->position.z};
    const solid::Curve imported = detail::solid_curve(*result);
    if (solid::evaluate(imported, a) != start_uv || solid::evaluate(imported, b) != end_uv) {
      // At an interior trim parameter the two evaluators can round in
      // opposite directions. Preserve the trim with clamped endpoint controls
      // so both evaluations use the published shared vertex coordinate.
      const double roundoff = 128 * std::numeric_limits<double>::epsilon() *
                              std::max({1.0, length(start_uv), length(end_uv)});
      std::string error;
      auto restricted = restrict_curve(*result, double2(a, b), roundoff, &error);
      if (!restricted) {
        throw std::runtime_error(error);
      }
      result = std::move(restricted->curve);
    }
  }
  auto *stored = result.release();
  BLI_addtail(&geometry.curves, stored);
  return stored;
}

int64_t export_spatial_edge(const solid::Edge &edge,
                            const solid::Curve &curve,
                            const solid::IdIndex<solid::Vertex> &vertices,
                            std::map<solid::Id, int64_t> &vertex_ids,
                            TopologyEditResult &result)
{
  NurbsGeometry &geometry = *result.geometry;
  const auto export_vertex = [&](solid::Id id) {
    const auto [at, fresh] = vertex_ids.try_emplace(id);
    if (fresh) {
      at->second = next_id(geometry);
      auto *native = MEM_new<NurbsTopologyVertex>(__func__);
      BLI_addtail(&geometry.vertices, native);
      native->id = at->second;
      const Vec3 position = vertices.at(id)->position;
      for (int axis = 0; axis < 3; ++axis) {
        native->position[axis] = position[axis];
      }
      native->tolerance = minimum_trim_tolerance;
      result.vertices.append(native->id);
    }
    return at->second;
  };
  const bool reversed = edge.end < edge.start;
  auto *native = MEM_new<NurbsTopologyEdge>(__func__);
  BLI_addtail(&geometry.edges, native);
  native->id = next_id(geometry);
  native->vertex_ids[0] = export_vertex(edge.vertices[reversed ? 1 : 0]);
  native->vertex_ids[1] = export_vertex(edge.vertices[reversed ? 0 : 1]);
  native->curve_id = export_curve(geometry, curve, edge, 3)->id;
  native->parameter_range[0] = std::min(edge.start, edge.end);
  native->parameter_range[1] = std::max(edge.start, edge.end);
  native->tolerance = minimum_trim_tolerance;
  result.edges.append(native->id);
  return native->id;
}

struct TrimEndpoint {
  NurbsCurveGeometry *curve;
  double2 range;
  bool upper;
  Vec3 uv;
};

NurbsControlPoint *clamped_trim_control(NurbsCurveGeometry &curve, double parameter, bool upper)
{
  const int start = upper ? curve.points_num : 0;
  const double *knots = curve.knots + start;
  if (std::all_of(knots, knots + curve.order, [&](double knot) { return knot == parameter; })) {
    return &curve.points[upper ? curve.points_num - 1 : 0];
  }
  return nullptr;
}

TrimEndpoint trim_endpoint(NurbsCurveGeometry &curve, const double2 range, bool upper)
{
  const auto sample = evaluate_curve(curve, range[upper]);
  if (!sample) {
    throw std::runtime_error("Could not evaluate a NURBS Boolean trim endpoint");
  }
  return {&curve, range, upper, {sample->position.x, sample->position.y, sample->position.z}};
}

void set_trim_control(NurbsControlPoint &control, Vec3 uv)
{
  for (int axis = 0; axis < 3; ++axis) {
    control.position[axis] = uv[axis];
  }
}

void close_trim_endpoint(const TrimEndpoint &end, Vec3 uv, double roundoff)
{
  NurbsCurveGeometry &curve = *end.curve;
  if (auto *control = clamped_trim_control(curve, end.range[end.upper], end.upper)) {
    set_trim_control(*control, uv);
  }
  else {
    // A reused boundary can end inside its original spline. Clamp just this
    // use and preserve the opposite endpoint, which may already be closed.
    const Vec3 opposite = trim_endpoint(curve, end.range, !end.upper).uv;
    std::string error;
    auto restricted = restrict_curve(curve, end.range, roundoff, &error);
    if (!restricted) {
      throw std::runtime_error(error);
    }
    auto &clamped = *restricted->curve;
    auto *at = clamped_trim_control(clamped, end.range[end.upper], end.upper);
    auto *other = clamped_trim_control(clamped, end.range[!end.upper], !end.upper);
    if (!at || !other ||
        length(trim_endpoint(clamped, end.range, end.upper).uv - uv) > roundoff ||
        length(trim_endpoint(clamped, end.range, !end.upper).uv - opposite) > roundoff)
    {
      throw std::runtime_error("Could not clamp the retained NURBS Boolean trim");
    }
    set_trim_control(*at, uv);
    set_trim_control(*other, opposite);
    if (trim_endpoint(clamped, end.range, !end.upper).uv != opposite) {
      throw std::runtime_error("Could not preserve the opposite NURBS Boolean trim endpoint");
    }
    std::swap(curve.points, clamped.points);
    std::swap(curve.knots, clamped.knots);
    std::swap(curve.points_num, clamped.points_num);
    std::swap(curve.knots_num, clamped.knots_num);
  }
  if (trim_endpoint(curve, end.range, end.upper).uv != uv) {
    throw std::runtime_error("Could not represent a shared NURBS Boolean chart endpoint");
  }
}

void close_trim_vertex(const std::vector<TrimEndpoint> &ends, solid::SurfaceDomain &domain)
{
  const auto fixed = std::find_if(ends.begin(), ends.end(), [](const TrimEndpoint &end) {
    return !clamped_trim_control(*end.curve, end.range[end.upper], end.upper);
  });
  const Vec3 uv = (fixed == ends.end() ? ends.front() : *fixed).uv;
  for (const TrimEndpoint &end : ends) {
    if (end.uv == uv) {
      continue;
    }
    const double roundoff = 128 * std::numeric_limits<double>::epsilon() *
                            std::max({1.0, length(end.uv), length(uv)});
    if (length(end.uv - uv) > roundoff) {
      throw std::runtime_error("A NURBS Boolean trim does not close at its shared chart vertex");
    }
    close_trim_endpoint(end, uv, roundoff);
  }
  for (int axis = 0; axis < 2; ++axis) {
    domain.min[axis] = std::min(domain.min[axis], uv[axis]);
    domain.max[axis] = std::max(domain.max[axis], uv[axis]);
  }
}

int64_t export_surface(NurbsGeometry &geometry,
                       const solid::Surface &surface,
                       const solid::SurfaceDomain &domain,
                       const NurbsSurfaceGeometry *texture_source)
{
  solid::RationalBSplineSurface plane;
  const auto *source = surface.spline.get();
  if (surface.kind == solid::SurfaceKind::Plane) {
    plane.u_degree = plane.v_degree = 1;
    plane.u_count = plane.v_count = 2;
    const solid::SurfaceUV lo{std::floor(domain.min[0]), std::floor(domain.min[1])};
    const solid::SurfaceUV hi{std::ceil(domain.max[0]), std::ceil(domain.max[1])};
    plane.u_knots = {lo[0], lo[0], hi[0], hi[0]};
    plane.v_knots = {lo[1], lo[1], hi[1], hi[1]};
    for (double v : {lo[1], hi[1]}) {
      for (double u : {lo[0], hi[0]}) {
        plane.poles.push_back(surface.origin + surface.u * u + surface.v * v);
      }
    }
    plane.weights.assign(4, 1);
    source = &plane;
  }
  if (!source) {
    throw std::runtime_error("NURBS Boolean result has a surface without an exact NURBS representation");
  }
  const int64_t id = next_id(geometry);
  auto *result = MEM_new<NurbsSurfaceGeometry>(__func__);
  BLI_addtail(&geometry.surfaces, result);
  result->id = id;
  result->order_u = source->u_degree + 1;
  result->order_v = source->v_degree + 1;
  result->points_u = int(source->u_count);
  result->points_v = int(source->v_count);
  result->points_num = int(source->poles.size());
  result->knots_u_num = int(source->u_knots.size());
  result->knots_v_num = int(source->v_knots.size());
  result->points = copy_poles(source->poles, source->weights);
  result->knots_u = copy_array(source->u_knots);
  result->knots_v = copy_array(source->v_knots);
  if (texture_source) {
    const auto [minimum, maximum] = surface_texture_domain(*texture_source);
    result->texture_projection = texture_source->texture_projection;
    for (const int axis : IndexRange(2)) {
      result->texture_domain[0][axis] = minimum[axis];
      result->texture_domain[1][axis] = maximum[axis];
    }
  }
  return id;
}

bool same_parameter_chart(const solid::Surface &a, const solid::Surface &b)
{
  if (a.kind != b.kind) {
    return false;
  }
  if (a.kind == solid::SurfaceKind::Plane) {
    return a.origin == b.origin && a.u == b.u && a.v == b.v;
  }
  return a.spline && a.spline == b.spline;
}

int material_on_surface(const NurbsGeometry &input,
                        const solid::Model &original,
                        const solid::Surface &surface)
{
  std::optional<int> material;
  for (const auto &face : input.faces) {
    const auto *support = solid::surface(original, solid::Id(face.surface_id));
    if (!support || support->kind != surface.kind) {
      continue;
    }
    const bool same = surface.kind == solid::SurfaceKind::Plane ?
                          solid::boolean_same_planar_support(*support, surface) :
                          support->spline == surface.spline;
    if (!same) {
      continue;
    }
    if (material && *material != face.material_index) {
      throw std::runtime_error("The Boolean result has ambiguous source face materials");
    }
    material = face.material_index;
  }
  if (!material) {
    throw std::runtime_error("Could not retain the source material of a NURBS result face");
  }
  return *material;
}

void export_faces(const solid::Model &model,
                  const solid::Model &original,
                  const NurbsGeometry &source,
                  std::span<const solid::BooleanFaceSource> face_sources,
                  TopologyEditResult &result,
                  std::map<solid::Id, int64_t> *exported_edges = nullptr)
{
  NurbsGeometry &geometry = *result.geometry;
  const solid::IdIndex<solid::Vertex> vertex_index(model.vertices);
  const solid::IdIndex<solid::Edge> edge_index(model.edges);
  const solid::IdIndex<solid::Curve> curve_index(model.curves);
  const solid::IdIndex<solid::Surface> surface_index(model.surfaces);
  struct ExportIds {
    std::map<solid::Id, int64_t> vertices, edges, surfaces;
  };
  ExportIds ids;
  const solid::IdIndex<solid::Face> original_faces(original.faces);
  const solid::IdIndex<solid::Surface> original_surfaces(original.surfaces);
  Map<int64_t, const NurbsSurfaceGeometry *> source_surfaces;
  for (const NurbsSurfaceGeometry &surface : source.surfaces) {
    if (original_surfaces.contains(solid::Id(surface.id))) {
      source_surfaces.add_new(surface.id, &surface);
    }
  }
  std::map<solid::Id, int> source_materials;
  for (const auto &face : source.faces) {
    if (face.material_index != 0 && original_faces.contains(solid::Id(face.id))) {
      source_materials.emplace(solid::Id(face.id), face.material_index);
    }
  }
  std::map<solid::Id, solid::Id> origins;
  for (const solid::BooleanFaceSource &entry : face_sources) {
    origins.emplace(entry.face, entry.source);
  }
  /* Preserve a boundary between adjoining input faces that was already part of the model. */
  std::map<int64_t, Vector<int64_t, 2>> authored_edge_uses;
  for (const NurbsTopologyFace &face : source.faces) {
    if (origins.empty() || !original_faces.contains(solid::Id(face.id))) {
      continue;
    }
    for (const NurbsTopologyLoop &loop : face.loops) {
      for (const NurbsTopologyEdgeUse &use : loop.edge_uses) {
        if (!(use.flag & NURBS_EDGE_USE_BOOLEAN_PATCH_SEAM)) {
          authored_edge_uses[use.edge_id].append(face.id);
        }
      }
    }
  }
  std::set<std::pair<solid::Id, solid::Id>> authored_neighbors;
  for (const auto &[edge_id, uses] : authored_edge_uses) {
    if (uses.size() == 2 && uses[0] != uses[1]) {
      authored_neighbors.insert(std::minmax(solid::Id(uses[0]), solid::Id(uses[1])));
    }
  }
  struct ExportedUse {
    const solid::Surface *support;
    const solid::Curve *map;
    const NurbsTopologyFace *face;
    NurbsTopologyEdgeUse *use;
    solid::Id origin;
  };
  std::map<solid::Id, Vector<ExportedUse, 2>> output_uses;
  const auto texture_support = [&](const solid::Surface &surface, const solid::Id face_id)
      -> const NurbsSurfaceGeometry * {
    if (const auto origin = origins.find(face_id);
        origin != origins.end() && original_faces.contains(origin->second))
    {
      const solid::Face &parent = *original_faces.at(origin->second);
      if (same_parameter_chart(*original_surfaces.at(parent.surface), surface)) {
        return source_surfaces.lookup_default(int64_t(parent.surface), nullptr);
      }
    }
    const NurbsSurfaceGeometry *match = nullptr;
    for (const auto entry : source_surfaces.items()) {
      if (!same_parameter_chart(*original_surfaces.at(solid::Id(entry.key)), surface)) {
        continue;
      }
      if (match && (match->texture_projection != entry.value->texture_projection ||
                    surface_texture_domain(*match) != surface_texture_domain(*entry.value)))
      {
        return nullptr;
      }
      match = entry.value;
    }
    return match;
  };
  for (const solid::Face &face : model.faces) {
    const solid::Surface &surface = *surface_index.at(face.surface);
    const int64_t id = next_id(geometry);
    auto *output = MEM_new<NurbsTopologyFace>(__func__);
    BLI_addtail(&geometry.faces, output);
    output->id = id;
    output->orientation = face.orientation;
    output->tolerance = 1e-9;
    output->material_index = 0;
    if (!source_materials.empty()) {
      if (const auto origin = origins.find(face.id); origin != origins.end()) {
        if (const auto material = source_materials.find(origin->second);
            material != source_materials.end())
        {
          output->material_index = material->second;
        }
      }
      else {
        output->material_index = material_on_surface(source, original, surface);
      }
    }
    const double infinity = std::numeric_limits<double>::infinity();
    solid::SurfaceDomain domain{{infinity, infinity}, {-infinity, -infinity}};
    std::map<solid::Id, std::vector<TrimEndpoint>> trim_vertices;
    const auto export_loop = [&](const auto &ring, bool is_inner) {
      const int64_t loop_id = next_id(geometry);
      auto *loop = MEM_new<NurbsTopologyLoop>(__func__);
      BLI_addtail(&output->loops, loop);
      loop->id = loop_id;
      loop->is_inner = is_inner;
      for (const solid::Coedge &use : ring) {
        const solid::Edge &edge = *edge_index.at(use.edge);
        const bool reversed_parameter = edge.end < edge.start;
        const auto [at, fresh] = ids.edges.try_emplace(edge.id);
        const solid::Curve &curve = *curve_index.at(edge.curve);
        if (fresh) {
          at->second = export_spatial_edge(edge, curve, vertex_index, ids.vertices, result);
        }
        const auto map = use.parameter_curve ? std::optional(*use.parameter_curve) :
                                               solid::planar_parameter_curve(curve, edge, surface, 1e-9);
        if (!map) {
          throw std::runtime_error("The NURBS Boolean result is missing an original surface trim");
        }
        const auto bounds = solid::bound_curve(*map, edge.start, edge.end);
        if (!bounds) {
          throw std::runtime_error("Could not bound a NURBS Boolean result trim");
        }
        for (int axis = 0; axis < 2; ++axis) {
          domain.min[axis] = std::min(domain.min[axis], bounds->min[axis]);
          domain.max[axis] = std::max(domain.max[axis], bounds->max[axis]);
        }
        const int64_t use_id = next_id(geometry);
        auto *mapped = MEM_new<NurbsTopologyEdgeUse>(__func__);
        BLI_addtail(&loop->edge_uses, mapped);
        mapped->id = use_id;
        mapped->edge_id = at->second;
        auto *exported_map = export_curve(geometry, *map, edge, 2);
        mapped->pcurve_id = exported_map->id;
        mapped->reversed = use.reversed != reversed_parameter;
        mapped->tolerance = use.parameter_tolerance;
        const auto origin = origins.find(face.id);
        if (!origins.empty()) {
          output_uses[edge.id].append(
              {&surface, use.parameter_curve.get(), output, mapped,
               origin == origins.end() ? 0 : origin->second});
        }
        output->tolerance = std::max(output->tolerance, mapped->tolerance);
        const double2 range(std::min(edge.start, edge.end), std::max(edge.start, edge.end));
        trim_vertices[edge.vertices[reversed_parameter ? 1 : 0]].push_back(
            trim_endpoint(*exported_map, range, false));
        trim_vertices[edge.vertices[reversed_parameter ? 0 : 1]].push_back(
            trim_endpoint(*exported_map, range, true));
      }
    };
    export_loop(face.outer, false);
    for (const auto &hole : face.holes) {
      export_loop(hole, true);
    }
    // Trim endpoints on one face can come from separate floating-point
    // projections of an already shared native vertex. Close the published
    // chart before the complete source and correspondence checks below.
    for (const auto &[vertex, ends] : trim_vertices) {
      const Vec3 uv = ends.front().uv;
      const bool distinct = std::ranges::any_of(ends, [&](const TrimEndpoint &end) {
        return end.uv != uv;
      });
      if (surface.spline && distinct && std::ranges::all_of(ends, [&](const TrimEndpoint &end) {
            return end.uv == uv || solid::collapsed_spline_chart_join(
                                       *surface.spline, uv, end.uv, vertex_index.at(vertex)->position);
          }))
      {
        // A collapsed native boundary has two separate corners in UV.
        continue;
      }
      close_trim_vertex(ends, domain);
    }
    if (surface.kind == solid::SurfaceKind::Plane) {
      output->surface_id = export_surface(
          geometry, surface, domain, texture_support(surface, face.id));
    }
    else {
      const auto [entry, fresh] = ids.surfaces.try_emplace(face.surface);
      if (fresh) {
        entry->second = export_surface(
            geometry, surface, domain, texture_support(surface, face.id));
      }
      output->surface_id = entry->second;
    }
    result.faces.append(id);
  }
  /* The patches retain their own supports and texture coordinates. Record
   * exact planar and swept joins with shared, consistently oriented topology. */
  for (const auto &[edge_id, uses] : output_uses) {
    if (uses.size() != 2) {
      continue;
    }
    const auto &a = uses[0];
    const auto &b = uses[1];
    if (a.face == b.face || a.face->material_index != b.face->material_index ||
        authored_neighbors.contains(std::minmax(a.origin, b.origin)) ||
        a.face->orientation * (a.use->reversed ? -1 : 1) ==
            b.face->orientation * (b.use->reversed ? -1 : 1))
    {
      continue;
    }
    const bool planar = solid::boolean_same_planar_support(*a.support, *b.support) &&
                        dot(cross(a.support->u, a.support->v) * a.face->orientation,
                            cross(b.support->u, b.support->v) * b.face->orientation) > 0;
    const bool swept = a.map && b.map && a.face->orientation == b.face->orientation &&
                       solid::detail::same_spline_sweep_station(
                           *a.support, *a.map, *b.support, *b.map);
    if (planar || swept) {
      a.use->flag |= NURBS_EDGE_USE_BOOLEAN_PATCH_SEAM;
      b.use->flag |= NURBS_EDGE_USE_BOOLEAN_PATCH_SEAM;
    }
  }
  if (exported_edges) {
    *exported_edges = std::move(ids.edges);
  }
}

bool corner_orientation_may_be_inward(const solid::Model &model,
                                      std::span<const solid::Id> first,
                                      std::span<const solid::Id> second)
{
  const solid::IdIndex<solid::Vertex> vertices(model.vertices);
  const solid::IdIndex<solid::Edge> edges(model.edges);
  const solid::IdIndex<solid::Face> faces(model.faces);
  const auto start = [&](const solid::Coedge &use) {
    return vertices.at(edges.at(use.edge)->vertices[use.reversed ? 1 : 0])->position;
  };
  const auto possibly_inward = [&](std::span<const solid::Id> ids) {
    if (ids.empty() || ids.size() > 4096 || faces.at(ids.front())->outer.empty()) {
      return false;
    }
    const Vec3 origin = start(faces.at(ids.front())->outer.front());
    long double volume = 0;
    size_t work = 32768;
    for (const solid::Id id : ids) {
      const solid::Face &face = *faces.at(id);
      const auto add_loop = [&](const std::vector<solid::Coedge> &loop) {
        if (loop.size() > work || loop.empty()) {
          return false;
        }
        work -= loop.size();
        const Vec3 base = start(loop.front()) - origin;
        for (size_t i = 1; i + 1 < loop.size(); ++i) {
          volume += face.orientation * (long double)dot(
              base, cross(start(loop[i]) - origin, start(loop[i + 1]) - origin));
        }
        return true;
      };
      if (!add_loop(face.outer) || !std::ranges::all_of(face.holes, add_loop)) {
        return false;
      }
    }
    return std::isfinite(volume) && volume < 0;
  };
  return possibly_inward(first) || possibly_inward(second);
}

bool matching_translated_vertices(const solid::Model &model,
                                  std::span<const solid::Id> first,
                                  std::span<const solid::Id> second)
{
  if (first.size() != second.size()) {
    return false;
  }
  const solid::IdIndex<solid::Face> faces(model.faces);
  const solid::IdIndex<solid::Edge> edges(model.edges);
  const solid::IdIndex<solid::Vertex> vertices(model.vertices);
  const auto coordinates = [&](std::span<const solid::Id> operand) {
    std::set<solid::Id> ids;
    const auto include_loop = [&](const std::vector<solid::Coedge> &loop) {
      for (const solid::Coedge &use : loop) {
        const auto &ends = edges.at(use.edge)->vertices;
        ids.insert(ends.begin(), ends.end());
      }
    };
    for (solid::Id id : operand) {
      const solid::Face &face = *faces.at(id);
      include_loop(face.outer);
      for (const auto &hole : face.holes) {
        include_loop(hole);
      }
    }
    std::vector<std::array<double, 3>> result;
    result.reserve(ids.size());
    for (solid::Id id : ids) {
      const Vec3 p = vertices.at(id)->position;
      result.push_back({p.x, p.y, p.z});
    }
    std::sort(result.begin(), result.end());
    return result;
  };
  const auto a = coordinates(first), b = coordinates(second);
  if (a.empty() || a.size() != b.size()) {
    return false;
  }
  for (size_t i = 0; i < a.size(); ++i) {
    for (int axis = 0; axis < 3; ++axis) {
      if (product_sum_sign({{a[i][axis]}, {-a[0][axis]}, {-b[i][axis]}, {b[0][axis]}}) != 0) {
        return false;
      }
    }
  }
  return true;
}

bool native_operands_may_face_inward(const solid::Model &model,
                                     const std::vector<solid::Id> &first,
                                     const std::vector<solid::Id> &second,
                                     const std::optional<int> first_sense,
                                     const std::optional<int> second_sense)
{
  return first_sense == -1 || second_sense == -1 ||
         corner_orientation_may_be_inward(model, first, second);
}

solid::BooleanResult solve_native_operands(solid::Model &original,
                                           const std::vector<solid::Id> &first,
                                           const std::vector<solid::Id> &second,
                                           const std::optional<int> first_sense,
                                           const std::optional<int> second_sense,
                                           solid::BooleanOperation operation,
                                           std::optional<solid::BooleanResult> initial = {})
{
  const auto solve_outward = [&]() -> std::optional<solid::BooleanResult> {
    const auto first_orientation = first_sense ? first_sense :
                                                 solid::classify_shell_orientation(original, first);
    const auto second_orientation = second_sense ? second_sense :
                                                   solid::classify_shell_orientation(original, second);
    if (!first_orientation || !second_orientation ||
        (*first_orientation > 0 && *second_orientation > 0))
    {
      return {};
    }
    // A reflected edit can leave the original shell inward. Use its
    // proven material sense for the Boolean on a temporary native model.
    solid::Model oriented = original;
    std::set<solid::Id> inward;
    if (*first_orientation < 0) {
      inward.insert(first.begin(), first.end());
    }
    if (*second_orientation < 0) {
      inward.insert(second.begin(), second.end());
    }
    for (solid::Face &face : oriented.faces) {
      if (inward.contains(face.id)) {
        face.orientation = -face.orientation;
      }
    }
    auto solved = solid::boolean_bodies_result(
        oriented, first, second, operation, false, solid::BooleanBackend::Automatic);
    if (!solved.succeeded()) {
      return {};
    }
    original = std::move(oriented);
    return solved;
  };

  // The signed corner volume only orders the attempts. A curved shell can
  // have a misleading corner polygon, so the native shell proof is required.
  const bool check_outward_first = !initial &&
      native_operands_may_face_inward(original, first, second, first_sense, second_sense);
  if (check_outward_first) {
    if (auto solved = solve_outward()) {
      return std::move(*solved);
    }
  }
  const auto backend = first_sense && second_sense && *first_sense > 0 && *second_sense > 0 ?
                           solid::BooleanBackend::Automatic :
                           solid::BooleanBackend::Native;
  auto solved = initial ? std::move(*initial) :
                          solid::boolean_bodies_result(original, first, second, operation, false, backend);
  if (!check_outward_first && solved.status == solid::BooleanStatus::Failed &&
      solved.diagnostics.path == solid::BooleanPath::AnalyticRegions)
  {
    if (auto retry = solve_outward()) {
      return std::move(*retry);
    }
  }
  return solved;
}

/** A legacy cyclic axis has one copy of each distinct coefficient. Blender
 * evaluates on the extended knot vector with the first degree coefficients
 * repeated at the end. Its full rectangle is cut into knot spans only along
 * wrapped axes so each chart has distinct corners even on a closed surface. */
bool append_legacy_surface_grid(solid::Model &model,
                                const solid::RationalBSplineSurface &spline,
                                const std::array<bool, 2> cyclic,
                                std::string *error)
{
  auto support = solid::bspline_surface(spline, error);
  if (!support) {
    return false;
  }
  const auto domain = *solid::spline_domain(spline);
  const std::array<const std::vector<double> *, 2> knots{&spline.u_knots, &spline.v_knots};
  std::array<std::array<std::optional<solid::Vec3>, 2>, 2> poles;
  for (const int axis : IndexRange(2)) {
    if (cyclic[axis]) {
      continue;
    }
    poles[axis][0] = solid::collapsed_spline_boundary(spline, axis, false);
    poles[axis][1] = solid::collapsed_spline_boundary(spline, axis, true);
  }
  const std::array singular{bool(poles[0][0] || poles[0][1]), bool(poles[1][0] || poles[1][1])};
  std::array<std::vector<double>, 2> stations;
  std::array<int, 2> cells, vertices;
  for (const int axis : IndexRange(2)) {
    auto &cuts = stations[axis];
    cuts.push_back(domain[axis].min);
    if (cyclic[axis] || singular[axis]) {
      for (const double knot : *knots[axis]) {
        if (knot > cuts.back() && knot < domain[axis].max) {
          cuts.push_back(knot);
        }
      }
      if (cuts.size() == 1) {
        const double mid = std::midpoint(domain[axis].min, domain[axis].max);
        if (!(domain[axis].min < mid && mid < domain[axis].max)) {
          throw std::runtime_error("Periodic surface chart has no representable interior station");
        }
        cuts.push_back(mid);
      }
    }
    cuts.push_back(domain[axis].max);
    cells[axis] = int(cuts.size()) - 1;
    vertices[axis] = cells[axis] + int(!cyclic[axis]);
  }
  if (size_t(cells[0]) * cells[1] > 4096 - model.faces.size()) {
    throw std::runtime_error("Native surface entry exceeded its chart count budget");
  }

  support->id = model.next_id++;
  model.surfaces.push_back(*support);
  const auto collapsed = [&](int axis, int station) -> std::optional<solid::Vec3> {
    if (station == 0) {
      return poles[axis][0];
    }
    if (station == cells[axis]) {
      return poles[axis][1];
    }
    return {};
  };
  std::vector<solid::Id> grid_vertices(size_t(vertices[0]) * vertices[1]);
  const auto vertex_slot = [&](std::array<int, 2> index) {
    const bool on_u = collapsed(0, index[0]).has_value();
    const bool on_v = collapsed(1, index[1]).has_value();
    if (singular[0] && singular[1] && (on_u || on_v)) {
      // Perpendicular collapsed rows share their corner and hence a pole.
      index = {poles[0][0] ? 0 : cells[0], poles[1][0] ? 0 : cells[1]};
    }
    else if (on_u) {
      index[1] = 0;
    }
    else if (on_v) {
      index[0] = 0;
    }
    return size_t(index[1] % vertices[1]) * vertices[0] + index[0] % vertices[0];
  };
  for (const int j : IndexRange(vertices[1])) {
    for (const int i : IndexRange(vertices[0])) {
      solid::Id &id = grid_vertices[vertex_slot({i, j})];
      if (id) {
        continue;
      }
      auto position = collapsed(0, i);
      if (!position) {
        position = collapsed(1, j);
      }
      if (!position) {
        const auto sample = solid::evaluate_spline(spline, stations[0][i], stations[1][j], error);
        if (!sample) {
          return false;
        }
        position = sample->position;
      }
      id = model.next_id++;
      model.vertices.push_back({id, *position});
    }
  }
  const auto vertex = [&](const std::array<int, 2> index) {
    return grid_vertices[vertex_slot(index)];
  };

  std::array<std::vector<solid::Id>, 2> carriers;
  carriers[0].resize(vertices[0]);
  carriers[1].resize(vertices[1]);
  std::map<std::array<int, 3>, solid::Id> edges;
  for (const int j : IndexRange(cells[1])) {
    for (const int i : IndexRange(cells[0])) {
      solid::Face face;
      face.id = model.next_id++;
      face.surface = support->id;
      // The legacy surface grid winds opposite to the positive UV rectangle.
      face.orientation = -1;
      const std::array corners{std::array{i, j}, std::array{i + 1, j},
                               std::array{i + 1, j + 1}, std::array{i, j + 1}};
      for (const int side : IndexRange(4)) {
        const int fixed = (side + 1) % 2;
        const int along = 1 - fixed;
        const bool reversed = side >= 2;
        const auto &first = corners[reversed ? (side + 1) % 4 : side];
        const auto &last = corners[reversed ? side : (side + 1) % 4];
        // Only the carrier's fixed seam coordinate wraps. Its coedge map
        // keeps the coordinate of this occurrence in the original chart.
        if (collapsed(fixed, first[fixed])) {
          continue;
        }
        const int station = first[fixed] % vertices[fixed];
        const std::array key{fixed, station, first[along]};
        auto [known, fresh] = edges.try_emplace(key);
        if (fresh) {
          solid::Id &carrier = carriers[fixed][station];
          if (!carrier) {
            const auto iso = solid::spline_isocurve(spline, fixed, stations[fixed][station], error);
            if (!iso) {
              return false;
            }
            if (std::ranges::all_of(iso->poles, [&](solid::Vec3 p) {
                  return p == iso->poles.front();
                }))
            {
              throw std::runtime_error("Native surface entry needs singular chart support at a collapsed pole");
            }
            auto curve = solid::bspline_curve(*iso, error);
            if (!curve) {
              return false;
            }
            carrier = curve->id = model.next_id++;
            model.curves.push_back(std::move(*curve));
          }
          known->second = model.next_id++;
          model.edges.push_back({known->second, carrier, {vertex(first), vertex(last)},
                                 stations[along][first[along]], stations[along][last[along]]});
        }
        solid::Curve uv{0, solid::CurveKind::Line};
        uv.origin[fixed] = stations[fixed][first[fixed]];
        uv.u[along] = 1;
        face.outer.push_back({known->second, reversed, std::make_shared<const solid::Curve>(uv)});
      }
      model.faces.push_back(std::move(face));
    }
  }
  return true;
}

}  // namespace

std::optional<EditSnapshot> legacy_regular_surface_import_edit(const ListBaseT<Nurb> &source,
                                                                const int active_spline,
                                                                std::string *r_error)
try {
  if (!legacy_regular_surface_source_check(source)) {
    throw std::runtime_error("Native surface entry needs finite rational NURBS patches");
  }
  solid::Model model;
  std::vector<solid::Id> face_ids;
  struct SurfaceSelection {
    int spline, material;
    bool selected;
  };
  std::vector<SurfaceSelection> source_selection;
  size_t controls = 0;
  int spline_index = 0;
  for (const Nurb &nurb : source) {
    if (nurb.hide || nurb.flag != CU_SMOOTH) {
      throw std::runtime_error("Native surface entry cannot preserve hidden or flat-shaded patches");
    }
    const std::array cyclic{bool(nurb.flagu & CU_NURB_CYCLIC), bool(nurb.flagv & CU_NURB_CYCLIC)};
    solid::RationalBSplineSurface data;
    data.u_degree = nurb.orderu - 1;
    data.v_degree = nurb.orderv - 1;
    data.u_count = nurb.pntsu + int(cyclic[0]) * data.u_degree;
    data.v_count = nurb.pntsv + int(cyclic[1]) * data.v_degree;
    controls += data.u_count * data.v_count;
    if (controls > 131072) {
      throw std::runtime_error("Native surface entry exceeded its source size budget");
    }
    data.u_knots.assign(nurb.knotsu, nurb.knotsu + KNOTSU(&nurb));
    data.v_knots.assign(nurb.knotsv, nurb.knotsv + KNOTSV(&nurb));
    bool face_selected = false;
    for (const BPoint &point : Span(nurb.bp, int(nurb.pntsu) * int(nurb.pntsv))) {
      if (point.hide || point.tilt != 0 || !ELEM(point.radius, 0, 1) ||
          !ELEM(point.weight, 0, 1))
      {
        throw std::runtime_error("Native surface entry cannot preserve hidden points, radii or tilt");
      }
      face_selected |= bool(point.f1 & SELECT);
    }
    for (const int j : IndexRange(data.v_count)) {
      for (const int i : IndexRange(data.u_count)) {
        const BPoint &point = nurb.bp[(j % nurb.pntsv) * nurb.pntsu + (i % nurb.pntsu)];
        data.poles.push_back({point.vec[0], point.vec[1], point.vec[2]});
        data.weights.push_back(point.vec[3]);
      }
    }
    const size_t start = model.faces.size();
    if (!append_legacy_surface_grid(model, data, cyclic, r_error)) {
      return {};
    }
    for (size_t i = start; i < model.faces.size(); ++i) {
      face_ids.push_back(model.faces[i].id);
      source_selection.push_back({spline_index, nurb.mat_nr, face_selected});
    }
    ++spline_index;
  }

  // Native assembly certifies both parameter curves on every shared edge.
  // The declared cyclic topology is the only source of the seam identities.
  if (!solid::assemble_native_faces(model, face_ids, false, r_error)) {
    return {};
  }
  TopologyEditResult result;
  result.geometry.reset(MEM_new<NurbsGeometry>(__func__));
  export_faces(model, {}, {}, {}, result);
  SelectionState selection;
  selection.mode = SelectionMode::Face;
  int index = 0;
  for (NurbsTopologyFace &face : result.geometry->faces) {
    const auto [spline, material, selected] = source_selection[index];
    face.material_index = material;
    if (selected) {
      selection.faces.add(face.id);
      if (spline == active_spline && !selection.active) {
        selection.active = ElementRef{ElementDomain::Face, face.id};
        selection.history.append(*selection.active);
      }
    }
    ++index;
  }
  if (!geometry_validate_structure(*result.geometry, r_error)) {
    return {};
  }
  return EditSnapshot{std::move(result.geometry), std::move(selection)};
}
catch (const std::exception &error) {
  if (r_error) {
    *r_error = error.what();
  }
  return {};
}

std::optional<double> detail::planar_hole_bevel_clearance(const NurbsGeometry &source,
                                                        Span<int64_t> edges)
try {
  const auto component = find_linked_components(
      source, {{}, edges, {}}, LinkedConnectivity::FaceBoundaries);
  if (!component || component->faces.is_empty()) {
    return {};
  }
  const auto closure = component_closure(source, {{}, {}, component->faces});
  if (!closure) {
    return {};
  }
  const std::vector<solid::Id> selected(edges.begin(), edges.end());
  return solid::planar_hole_bevel_clearance(import_faces(source, *closure), selected);
}
catch (const std::exception &) {
  return {};
}

std::optional<Vector<BooleanShellOwner>> boolean_cavity_shell_owners(
    const NurbsGeometry &source,
    Span<LinkedComponents> shells,
    size_t fixed_roots,
    std::string *r_error)
try {
  Vector<int64_t> selected_faces;
  std::vector<std::vector<solid::Id>> ids;
  ids.reserve(shells.size());
  for (const LinkedComponents &shell : shells) {
    selected_faces.extend(shell.faces);
    ids.emplace_back(shell.faces.begin(), shell.faces.end());
  }
  const auto closure = component_closure(source, {{}, {}, selected_faces}, r_error);
  if (!closure) {
    return {};
  }
  const solid::Model model = import_faces(source, *closure);
  const auto ownership = solid::classify_cavity_shell_owners(model, ids, fixed_roots, r_error);
  if (!ownership) {
    return {};
  }
  Vector<BooleanShellOwner> result;
  for (const solid::CavityShellOwner &shell : *ownership) {
    result.append({int(shell.index), shell.orientation});
  }
  return result;
}
catch (const std::exception &error) {
  if (r_error) {
    *r_error = error.what();
  }
  return {};
}

namespace {

Vector<int64_t> remap_partition_faces(const TopologyCutResult &partition,
                                     const Span<int64_t> faces)
{
  Vector<int64_t> result;
  for (const int64_t id : faces) {
    if (const auto *descendants = partition.face_descendants.lookup_ptr(id)) {
      result.extend(*descendants);
    }
    else {
      result.append(id);
    }
  }
  return result;
}

std::optional<TopologyEditResult> solve_solid_components(
    const NurbsGeometry &source,
    const BooleanOperand target,
    const BooleanOperand cutter,
    const std::span<const solid::BooleanOperation> operations,
    const bool keep_cutter,
    std::string *r_error,
    solid::BooleanReplay *r_failure,
    const bool prefer_alternate_chart,
    bool *r_accelerated_split = nullptr)
try {
  if (target.faces.is_empty() || cutter.faces.is_empty()) {
    throw std::runtime_error("Select two closed NURBS bodies for the Solid Boolean");
  }
  Vector<int64_t> faces;
  faces.extend(target.faces);
  faces.extend(cutter.faces);
  const auto closure = component_closure(source, {{}, {}, faces}, r_error);
  if (!closure) {
    return std::nullopt;
  }
  solid::Model imported = import_faces(source, *closure);
  const std::vector<solid::Id> first(target.faces.begin(), target.faces.end());
  const std::vector<solid::Id> second(cutter.faces.begin(), cutter.faces.end());
  const Span<int64_t> consumed = keep_cutter ? target.faces : faces.as_span();
  TopologyEditResult result;
  Vector<IndexRange, 2> output_pieces;
  std::optional<solid::BooleanResult> split_intersection;
  for (const size_t index : IndexRange(operations.size())) {
    const solid::BooleanOperation operation = operations[index];
    solid::Model original = index + 1 == operations.size() ? std::move(imported) : imported;
    solid::BooleanResult solved;
    OwnedGeometry charted;
    const auto try_chart = [&](auto build_chart) {
      try {
        OwnedGeometry geometry = build_chart(source, faces, minimum_trim_tolerance);
        if (!geometry) {
          return false;
        }
        const auto charted_closure = component_closure(*geometry, {{}, {}, faces});
        if (!charted_closure) {
          return false;
        }
        auto candidate = import_faces(*geometry, *charted_closure);
        auto retry = solve_native_operands(
            candidate, first, second, target.orientation, cutter.orientation, operation);
        if (retry.succeeded()) {
          original = std::move(candidate);
          solved = std::move(retry);
          charted = std::move(geometry);
          return true;
        }
      }
      catch (const std::runtime_error &) {
        // A failed optional chart leaves the original operands available.
      }
      return false;
    };
    // A staged Union can leave a rounded surface on either of two native
    // charts. Try the verified alternate first for those results and for
    // translated copies whose corresponding charts can be compared.
    const bool chart_first = prefer_alternate_chart ||
                             matching_translated_vertices(original, first, second);
    if (!chart_first || !try_chart(detail::rechart_saved_round_octants)) {
      std::optional<solid::BooleanResult> initial;
      if (operations.size() == 2 && index == 0 && !chart_first &&
          !native_operands_may_face_inward(
              original, first, second, target.orientation, cutter.orientation))
      {
        const auto orientation = [&](const BooleanOperand operand,
                                     const std::vector<solid::Id> &ids) {
          return operand.orientation ? operand.orientation :
                                       solid::classify_shell_orientation(original, ids);
        };
        const bool accelerate = r_accelerated_split && solid::has_smlib_boolean() &&
                                orientation(target, first) == 1 &&
                                orientation(cutter, second) == 1;
        auto pair = solid::split_closed_bodies_results(
            original, first, second, /*preserve_source_faces=*/false,
            accelerate ? solid::BooleanBackend::Automatic : solid::BooleanBackend::Native);
        if (r_accelerated_split) {
          *r_accelerated_split = pair[0].diagnostics.path == solid::BooleanPath::SMLib;
        }
        if (pair[0].succeeded()) {
          split_intersection.emplace(std::move(pair[1]));
        }
        initial.emplace(std::move(pair[0]));
      }
      else if (index == 1) {
        initial = std::move(split_intersection);
      }
      solved = solve_native_operands(
          original, first, second, target.orientation, cutter.orientation, operation,
          std::move(initial));
      if (solved.status == solid::BooleanStatus::InvalidInput) {
        try_chart(detail::rechart_collapsed_octants);
      }
      else if (!chart_first && !solved.succeeded() &&
               solved.diagnostics.path == solid::BooleanPath::AnalyticRegions)
      {
        try_chart(detail::rechart_saved_round_octants);
      }
    }
    if (!solved.succeeded() && solved.diagnostics.path == solid::BooleanPath::AnalyticRegions) {
      // A single source chart can span several regular patches. Keep the
      // refinement private until the ordinary native solve proves the result.
      auto partition = detail::partition_boolean_charts(source, faces, minimum_trim_tolerance);
      if (partition) {
        const auto a = remap_partition_faces(*partition, target.faces);
        const auto b = remap_partition_faces(*partition, cutter.faces);
        Vector<int64_t> selected(a);
        selected.extend(b);
        auto &geometry = partition->edit.geometry;
        const auto refined = component_closure(*geometry, {{}, {}, selected});
        if (refined) {
          auto candidate = import_faces(*geometry, *refined);
          const std::vector<solid::Id> refined_first(a.begin(), a.end()), refined_second(b.begin(), b.end());
          auto retry = solve_native_operands(candidate, refined_first, refined_second,
                                              target.orientation, cutter.orientation, operation);
          if (retry.succeeded()) {
            solved = std::move(retry);
            original = std::move(candidate);
            charted = std::move(geometry);
            result.geometry_error_bound = std::max(result.geometry_error_bound,
                                                   partition->edit.geometry_error_bound);
          }
        }
      }
    }
    if (!solved.succeeded() || !solved.model) {
      if (r_failure) {
        *r_failure = solid::BooleanReplay{std::move(original), first, second, operation};
      }
      throw std::runtime_error(solved.message);
    }
    if (!result.geometry) {
      auto extraction = extract_components(source, {{}, {}, consumed}, r_error);
      if (!extraction) {
        return std::nullopt;
      }
      result.geometry = std::move(extraction->remainder);
    }
    const int64_t face_start = result.faces.size();
    // Export each piece with its own edge and vertex identities. The two
    // boundary copies at the cut belong to independently editable bodies.
    export_faces(*solved.model, original, charted ? *charted : source, solved.face_sources, result);
    if (result.faces.size() > face_start) {
      output_pieces.append(IndexRange::from_begin_end(face_start, result.faces.size()));
    }
  }
  if (!geometry_validate_structure(*result.geometry, r_error)) {
    return std::nullopt;
  }
  const solid::detail::ScopedParameterCurveProofs parameter_proofs;
  for (const IndexRange piece : output_pieces) {
    const Span<int64_t> piece_faces = result.faces.as_span().slice(piece);
    const auto exported = component_closure(*result.geometry, {{}, {}, piece_faces}, r_error);
    if (!exported) {
      return std::nullopt;
    }
    const solid::Model round_trip = import_faces(*result.geometry, *exported);
    const std::vector<solid::Id> published_faces(piece_faces.begin(), piece_faces.end());
    if (!solid::assemble_native_faces(round_trip, published_faces, true, r_error)) {
      return std::nullopt;
    }
  }
  if (r_error) {
    r_error->clear();
  }
  return result;
}
catch (const std::exception &error) {
  if (r_error) {
    *r_error = error.what();
  }
  return std::nullopt;
}

std::optional<TopologyEditResult> solve_sheet_split(const NurbsGeometry &source,
                                                   const BooleanOperand target,
                                                   const BooleanOperand cutter,
                                                   const bool keep_cutter,
                                                   const bool closed_target,
                                                   std::string *r_error)
try {
  const solid::detail::ScopedParameterCurveProofs parameter_proofs;
  Vector<int64_t> consumed;
  consumed.extend(target.faces);
  consumed.extend(cutter.faces);
  const auto closure = component_closure(source, {{}, {}, consumed}, r_error);
  if (!closure) {
    return {};
  }
  const solid::Model original = import_faces(source, *closure);
  const std::vector<solid::Id> first(target.faces.begin(), target.faces.end());
  const std::vector<solid::Id> second(cutter.faces.begin(), cutter.faces.end());
  const auto pieces = closed_target ?
                          solid::split_body_with_sheet(original, first, second, target.orientation,
                                                       r_error) :
                          solid::split_open_sheet(original, first, second, r_error);
  if (!pieces) {
    return {};
  }
  const Span<int64_t> removed = keep_cutter ? target.faces : consumed.as_span();
  auto extraction = extract_components(source, {{}, {}, removed}, r_error);
  if (!extraction) {
    return {};
  }
  TopologyEditResult result;
  result.geometry = std::move(extraction->remainder);
  for (const solid::SheetSplitPiece &piece : *pieces) {
    export_faces(piece.model, original, source, piece.face_sources, result);
  }
  if (!geometry_validate_structure(*result.geometry, r_error)) {
    return {};
  }
  const auto exported = component_closure(*result.geometry, {{}, {}, result.faces}, r_error);
  if (!exported) {
    return {};
  }
  const auto round_trip = import_faces(*result.geometry, *exported);
  const std::vector<solid::Id> faces(result.faces.begin(), result.faces.end());
  const auto assembled = solid::assemble_native_faces(round_trip, faces, closed_target, r_error);
  if (!assembled || assembled->shells.size() != pieces->size()) {
    throw std::runtime_error("Sheet Split could not retain all independent native pieces");
  }
  return result;
}
catch (const std::exception &error) {
  if (r_error) {
    *r_error = error.what();
  }
  return {};
}

}  // namespace

std::optional<TopologyEditResult> split_sheet_components(const NurbsGeometry &source,
                                                       const BooleanOperand target,
                                                       const BooleanOperand cutter,
                                                       const bool keep_cutter,
                                                       std::string *r_error)
{
  return solve_sheet_split(source, target, cutter, keep_cutter, false, r_error);
}

std::optional<TopologyEditResult> split_solid_with_sheet(const NurbsGeometry &source,
                                                        const BooleanOperand target,
                                                        const BooleanOperand cutter,
                                                        const bool keep_cutter,
                                                        std::string *r_error)
{
  std::string error;
  auto result = solve_sheet_split(source, target, cutter, keep_cutter, true, &error);
  if (!result) {
    try {
      // Refine only the solid. The cutter can be retained with its authored chart and topology.
      if (auto charts = detail::partition_boolean_charts(source, target.faces, minimum_trim_tolerance)) {
        const auto remapped = remap_partition_faces(*charts, target.faces);
        result = solve_sheet_split(
            *charts->edit.geometry, {remapped, target.orientation}, cutter, keep_cutter, true, nullptr);
        if (result) {
          result->geometry_error_bound = std::max(result->geometry_error_bound,
                                                  charts->edit.geometry_error_bound);
        }
      }
    }
    catch (const std::exception &) {
      // The private chart could not be constructed. Retain the original solver diagnostic.
    }
  }
  if (r_error) {
    *r_error = result ? std::string() : std::move(error);
  }
  return result;
}

static std::optional<TopologyEditResult> section_components_with_backend(
    const NurbsGeometry &source,
    const BooleanOperand first,
    const BooleanOperand second,
    const solid::BooleanBackend backend,
    bool &r_accelerated,
    std::string *r_error)
try {
  Vector<int64_t> selected;
  selected.extend(first.faces);
  selected.extend(second.faces);
  const auto closure = component_closure(source, {{}, {}, selected}, r_error);
  if (!closure) {
    return {};
  }
  const solid::Model original = import_faces(source, *closure);
  const std::vector<solid::Id> first_faces(first.faces.begin(), first.faces.end());
  const std::vector<solid::Id> second_faces(second.faces.begin(), second.faces.end());
  const auto wire = solid::section_surface_components(
      original, first_faces, second_faces, r_error, backend, r_accelerated);
  if (!wire) {
    return {};
  }
  const solid::IdIndex<solid::Vertex> vertices(wire->vertices);
  const solid::IdIndex<solid::Curve> curves(wire->curves);
  TopologyEditResult result;
  result.geometry.reset(geometry_copy(&source));
  std::map<solid::Id, int64_t> vertex_ids;
  for (const solid::Edge &edge : wire->edges) {
    export_spatial_edge(edge, *curves.at(edge.curve), vertices, vertex_ids, result);
  }
  if (!geometry_validate_structure(*result.geometry, r_error)) {
    return {};
  }
  if (r_error) {
    r_error->clear();
  }
  return result;
}
catch (const std::exception &error) {
  if (r_error) {
    *r_error = error.what();
  }
  return {};
}

std::optional<TopologyEditResult> section_components(const NurbsGeometry &source,
                                                    const BooleanOperand first,
                                                    const BooleanOperand second,
                                                    std::string *r_error)
{
  bool accelerated = false;
  auto result = section_components_with_backend(
      source, first, second, solid::BooleanBackend::Automatic, accelerated, r_error);
  if (!result && accelerated) {
    result = section_components_with_backend(
        source, first, second, solid::BooleanBackend::Native, accelerated, r_error);
  }
  return result;
}

std::optional<TopologyEditResult> stitch_solid(const NurbsGeometry &source,
                                              const Span<int64_t> faces,
                                              const double tolerance,
                                              std::string *r_error)
try {
  if (faces.is_empty()) {
    throw std::runtime_error("Select the faces to stitch into a solid");
  }
  if (!std::isfinite(tolerance) || tolerance < 0) {
    throw std::runtime_error("Stitch needs a finite nonnegative tolerance");
  }
  const auto closure = component_closure(source, {{}, {}, faces}, r_error);
  const auto topology = TopologyIndex::build(source, r_error);
  if (!closure || !topology) {
    return {};
  }
  for (const int64_t vertex : closure->vertices) {
    for (const int64_t edge : topology->edges_for_vertex(vertex)) {
      if (!closure->edges.contains(edge)) {
        throw std::runtime_error("Select all geometry attached to the faces being stitched");
      }
      for (const EdgeUseReference &use : topology->uses_for_edge(edge)) {
        if (!closure->faces.contains(use.face_id)) {
          throw std::runtime_error("Select all faces attached to the faces being stitched");
        }
      }
    }
  }
  SelectionState boundary;
  boundary.mode = SelectionMode::Vertex;
  for (const int64_t id : closure->edges) {
    if (topology->uses_for_edge(id).size() == 1) {
      const NurbsTopologyEdge &edge = *topology->edge(id);
      boundary.vertices.add(edge.vertex_ids[0]);
      boundary.vertices.add(edge.vertex_ids[1]);
    }
  }
  std::optional<TopologyEditResult> result;
  if (boundary.vertices.is_empty()) {
    result.emplace();
    result->geometry.reset(geometry_copy(&source));
  }
  else {
    result = merge_by_distance(source, boundary, tolerance, false, false, tolerance, r_error);
    if (!result) {
      return {};
    }
  }
  const auto welded = TopologyIndex::build(*result->geometry, r_error);
  if (!welded) {
    return {};
  }
  Vector<int64_t> shell;
  Set<int64_t> retained;
  for (const int64_t id : faces) {
    const int64_t mapped = result->source_to_result.lookup_default(id, id);
    if (!welded->face(mapped) || !retained.add(mapped)) {
      throw std::runtime_error("Stitch would remove or combine selected faces");
    }
    shell.append(mapped);
  }
  const auto joined = component_closure(*result->geometry, {{}, {}, shell}, r_error);
  if (!joined) {
    return {};
  }

  // Opposing edge traversal determines relative face signs throughout the shell.
  solid::Model model = import_faces(*result->geometry, *joined);
  Map<int64_t, size_t> face_indices;
  for (size_t i = 0; i < model.faces.size(); ++i) {
    face_indices.add_new(int64_t(model.faces[i].id), i);
  }
  struct Neighbor {
    size_t face;
    int sense;
  };
  std::vector<std::vector<Neighbor>> neighbors(model.faces.size());
  for (const int64_t edge : joined->edges) {
    const auto uses = welded->uses_for_edge(edge);
    if (uses.size() != 2 || !retained.contains(uses[0].face_id) ||
        !retained.contains(uses[1].face_id))
    {
      throw std::runtime_error("Stitch needs matching borders that enclose a manifold solid");
    }
    const size_t first = face_indices.lookup(uses[0].face_id);
    const size_t second = face_indices.lookup(uses[1].face_id);
    const int relation = uses[0].use->reversed == uses[1].use->reversed ? -1 : 1;
    neighbors[first].push_back({second, relation});
    neighbors[second].push_back({first, relation});
  }
  std::vector<int> orientation(model.faces.size(), 0);
  orientation[0] = model.faces[0].orientation;
  std::vector<size_t> pending{0};
  for (size_t i = 0; i < pending.size(); ++i) {
    const size_t face = pending[i];
    for (const Neighbor &neighbor : neighbors[face]) {
      const int sense = orientation[face] * neighbor.sense;
      if (orientation[neighbor.face] == 0) {
        orientation[neighbor.face] = sense;
        pending.push_back(neighbor.face);
      }
      else if (orientation[neighbor.face] != sense) {
        throw std::runtime_error("The stitched faces cannot be consistently oriented");
      }
    }
  }
  if (pending.size() != model.faces.size()) {
    throw std::runtime_error("Stitch needs one connected solid boundary");
  }
  for (size_t i = 0; i < model.faces.size(); ++i) {
    model.faces[i].orientation = orientation[i];
  }
  const std::vector<solid::Id> ids(shell.begin(), shell.end());
  /* Assembly validates both the input and the shell. Orientation testing also
   * assembles the shell. Keep completed checks for identical trims local to this edit. */
  const solid::detail::ScopedParameterCurveProofs parameter_proofs;
  if (!solid::assemble_native_faces(model, ids, true, r_error)) {
    return {};
  }
  const auto outward = solid::classify_shell_orientation(model, ids);
  if (!outward) {
    throw std::runtime_error("Could not verify the outward side of the stitched shell");
  }
  for (NurbsTopologyFace &face : result->geometry->faces) {
    if (const auto *index = face_indices.lookup_ptr(face.id)) {
      face.orientation = orientation[*index] * *outward;
    }
  }
  result->faces = std::move(shell);
  result->edges = Vector<int64_t>(joined->edges.begin(), joined->edges.end());
  result->vertices = Vector<int64_t>(joined->vertices.begin(), joined->vertices.end());
  if (r_error) {
    r_error->clear();
  }
  return result;
}
catch (const std::exception &error) {
  if (r_error) {
    *r_error = error.what();
  }
  return {};
}

bool rechart_legacy_solid_round_corners(const solid::Model &model, solid::Model &repaired) try
{
  constexpr std::array support_knots{-.625, -.625, -.625, .625, .625, .625};
  constexpr std::array trim_knots{0., 0., 0., 1., 1., 1.};
  const solid::IdIndex<solid::Surface> supports(model.surfaces);
  const solid::IdIndex<solid::Edge> edges(model.edges);
  const solid::IdIndex<solid::Curve> curves(model.curves);
  const auto legacy_trim = [&](const solid::Curve *curve) {
    return curve && curve->spline && curve->spline->degree == 2 &&
           std::ranges::equal(curve->spline->knots, trim_knots);
  };
  std::vector<solid::Face> candidates;
  for (const solid::Face &face : model.faces) {
    const auto &support = supports.at(face.surface)->spline;
    if (!support || support->u_degree != 2 || support->v_degree != 2 ||
        !std::ranges::equal(support->u_knots, support_knots) ||
        !std::ranges::equal(support->v_knots, support_knots) || !face.holes.empty() ||
        face.outer.size() != 3)
    {
      continue;
    }
    if (std::ranges::all_of(face.outer, [&](const solid::Coedge &use) {
          const solid::Edge &edge = *edges.at(use.edge);
          return std::min(edge.start, edge.end) == 0 && std::max(edge.start, edge.end) == 1 &&
                 legacy_trim(curves.at(edge.curve)) && legacy_trim(use.parameter_curve.get());
        }))
    {
      candidates.push_back(face);
    }
  }
  if (candidates.empty() || candidates.size() > 512) {
    return false;
  }

  // Reuse the legacy chart verifier on just the candidate patches. The
  // original solid supplies all vertices, spatial curves and face identities.
  solid::Model patches = model;
  patches.faces = std::move(candidates);
  TopologyEditResult scratch;
  scratch.geometry.reset(MEM_new<NurbsGeometry>(__func__));
  std::map<solid::Id, int64_t> exported_edges;
  export_faces(patches, {}, {}, {}, scratch, &exported_edges);
  const auto charted = detail::rechart_saved_round_octants(
      *scratch.geometry, scratch.faces, minimum_trim_tolerance);
  if (!charted) {
    return false;
  }
  const auto original = TopologyIndex::build(*scratch.geometry);
  const auto updated = TopologyIndex::build(*charted);
  if (!original || !updated) {
    return false;
  }
  Map<int64_t, const NurbsSurfaceGeometry *> charted_supports;
  Map<int64_t, const NurbsCurveGeometry *> charted_maps;
  for (const auto &support : charted->surfaces) {
    charted_supports.add_new(support.id, &support);
  }
  for (const auto &map : charted->curves) {
    if (map.dimension == 2) {
      charted_maps.add_new(map.id, &map);
    }
  }

  std::optional<solid::Model> changed;
  for (const int64_t index : scratch.faces.index_range()) {
    const auto *before = original->face(scratch.faces[index]);
    const auto *after = updated->face(scratch.faces[index]);
    if (!before || !after || before->surface_id == after->surface_id ||
        before->orientation != after->orientation || after->loops.count() != 1)
    {
      continue;
    }
    const auto &loop = *static_cast<const NurbsTopologyLoop *>(after->loops.first);
    if (loop.is_inner || loop.edge_uses.count() != 3) {
      continue;
    }
    solid::Surface support = detail::solid_surface(*charted_supports.lookup(after->surface_id));
    if (support.kind != solid::SurfaceKind::BSpline || !support.spline ||
        support.spline->u_knots.front() != 0 || support.spline->u_knots.back() != 1 ||
        support.spline->v_knots.front() != 0 || support.spline->v_knots.back() != 1)
    {
      continue;
    }
    solid::Face patch = patches.faces[index];
    const bool same_boundary = std::ranges::all_of(patch.outer, [&](solid::Coedge &use) {
      const solid::Edge &edge = *edges.at(use.edge);
      const int64_t exported = exported_edges.at(edge.id);
      for (const auto &mapped : loop.edge_uses) {
        if (mapped.edge_id == exported &&
            bool(mapped.reversed) == (use.reversed != (edge.end < edge.start)))
        {
          use.parameter_curve = std::make_shared<const solid::Curve>(
              detail::solid_curve(*charted_maps.lookup(mapped.pcurve_id)));
          use.parameter_tolerance = std::max(use.parameter_tolerance, mapped.tolerance);
          return true;
        }
      }
      return false;
    });
    if (!same_boundary ||
        (changed ? changed->next_id : model.next_id) == std::numeric_limits<solid::Id>::max())
    {
      continue;
    }
    if (!changed) {
      changed = model;
    }
    support.id = changed->next_id++;
    patch.surface = support.id;
    changed->surfaces.push_back(std::move(support));
    const auto target = std::ranges::find(changed->faces, patch.id, &solid::Face::id);
    *target = std::move(patch);
  }
  if (changed) {
    repaired = std::move(*changed);
  }
  return changed.has_value();
}
catch (const std::runtime_error &) {
  return false;
}

std::optional<TopologyEditResult> boolean_solid_components(const NurbsGeometry &source,
                                                            BooleanOperand target,
                                                            BooleanOperand cutter,
                                                            solid::BooleanOperation operation,
                                                            bool keep_cutter,
                                                            std::string *r_error,
                                                            solid::BooleanReplay *r_failure,
                                                            bool prefer_alternate_chart)
{
  return solve_solid_components(source,
                                target,
                                cutter,
                                std::span(&operation, 1),
                                keep_cutter,
                                r_error,
                                r_failure,
                                prefer_alternate_chart);
}

std::optional<TopologyEditResult> split_solid_components(const NurbsGeometry &source,
                                                       const BooleanOperand target,
                                                       const BooleanOperand cutter,
                                                       const bool keep_cutter,
                                                       std::string *r_error,
                                                       solid::BooleanReplay *r_failure)
{
  constexpr solid::BooleanOperation operations[] = {solid::BooleanOperation::Subtract,
                                                    solid::BooleanOperation::Intersect};
  bool accelerated = false;
  auto result = solve_solid_components(
      source, target, cutter, operations, keep_cutter, r_error, r_failure, false, &accelerated);
  if (!result && accelerated) {
    result = solve_solid_components(
        source, target, cutter, operations, keep_cutter, r_error, r_failure, false);
  }
  return result;
}

}  // namespace blender::bke::nurbs
