/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_edge_partition.hh"
#include "SOL_intersections.hh"
#include "cone_chart.hh"

#include <algorithm>
#include <cmath>
#include <map>
#include <limits>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {

/** Find the same forward generator on another rim. An inclined section
 * goes around its ellipse at a different rate than the cone's base does. */
std::optional<double> cone_rim_split(const Model &model,
                                     const Surface &cone,
                                     const Edge &reference,
                                     double reference_parameter,
                                     const Edge &rim,
                                     std::optional<double> existing)
{
  const Curve &profile = *curve(model, cone.curve);
  const Curve &border = *curve(model, rim.curve);
  const auto frame = detail::ConeFrame::from(profile, cone.origin);
  if (!frame) {
    return {};
  }
  const Vec3 ray = evaluate(*curve(model, reference.curve), reference_parameter) - cone.origin;
  const Vec3 target = frame->local(ray);
  if (!(target.z > 0)) {
    return {};
  }
  const Vec3 radial = target / target.z;
  const auto [lo, hi] = std::minmax(rim.start, rim.end);
  const auto matches = [&](double parameter) {
    if (!(lo < parameter && parameter < hi)) {
      return false;
    }
    const Vec3 point = frame->local(evaluate(border, parameter) - cone.origin);
    constexpr double tolerance = 2048 * std::numeric_limits<double>::epsilon();
    return point.z > 0 && length(point / point.z - radial) <= tolerance;
  };
  if (existing) {
    return matches(*existing) ? existing : std::nullopt;
  }
  const double midpoint = rim.start + (rim.end - rim.start) / 2;
  if (matches(midpoint)) {
    return midpoint;
  }
  Surface meridian;
  meridian.origin = cone.origin;
  meridian.u = ray;
  meridian.v = profile.origin - cone.origin;
  const auto hits = intersect_edge_plane(model, rim, meridian);
  if (!hits || hits->state != EdgePlaneState::Points || hits->tangent) {
    return {};
  }
  std::optional<double> parameter;
  for (const double candidate : hits->parameters) {
    if (matches(candidate)) {
      if (parameter) {
        return {};
      }
      parameter = candidate;
    }
  }
  return parameter;
}

}  // namespace

std::optional<PeriodicFacePartition> boolean_partition_periodic_face_charts(
    const Model &source, std::string *error, bool split_cones)
{
  try {
    std::string message;
    if (!validate_source(source, &message))
      throw std::runtime_error(message);
    Model result = source;
    std::vector<PeriodicFaceParent> parents;
    auto allocate = [&]() {
      if (result.next_id == std::numeric_limits<Id>::max())
        throw std::runtime_error("Periodic face partition exhausted native identities");
      return result.next_id++;
    };
    std::set<Id> mapped_extrusions;
    const auto mapped_loop = [](const auto &loop) {
      return std::any_of(loop.begin(), loop.end(), [](const Coedge &use) {
        return bool(use.parameter_curve);
      });
    };
    for (const Face &face : source.faces) {
      if (surface(source, face.surface)->kind == SurfaceKind::Extrusion &&
          (mapped_loop(face.outer) || std::any_of(face.holes.begin(), face.holes.end(), mapped_loop)))
      {
        mapped_extrusions.insert(face.surface);
      }
    }
    for (Surface &s : result.surfaces) {
      // An extrusion chart uses a normalized profile fraction. Its saved
      // maps cannot be assigned directly to a cylinder's angular chart.
      if (s.kind != SurfaceKind::Extrusion || mapped_extrusions.contains(s.id))
        continue;
      const Curve *profile = curve(source, s.curve);
      if (!profile || profile->kind != CurveKind::Conic)
        continue;
      const Vec3 axis = s.u;
      s.kind = SurfaceKind::Cylinder;
      s.origin = profile->origin;
      s.u = profile->u;
      s.v = profile->v;
      s.w = axis;
      s.curve = 0;
      s.other_curve = 0;
    }
    // Resolve the chart cuts first; the shared transaction updates every adjacent
    // face and every occurrence, including reversed seams and hole boundaries.
    std::set<Id> walls, cone_tips, cone_bands;
    std::map<Id, double> cut_parameters;
    std::vector<EdgeSplitPoint> cuts;
    const auto previous_cut = [&](Id edge) -> std::optional<double> {
      const auto found = cut_parameters.find(edge);
      return found == cut_parameters.end() ? std::nullopt : std::optional(found->second);
    };
    const auto cut_edge = [&](Id edge, double parameter) {
      if (cut_parameters.emplace(edge, parameter).second) {
        cuts.push_back({edge, parameter});
      }
    };
    for (const Face &f : source.faces) {
      const Surface &support = *surface(result, f.surface);
      if (split_cones && support.kind == SurfaceKind::Cone && f.outer.size() == 3 &&
          f.holes.empty() && f.outer[1].edge == f.outer[2].edge &&
          f.outer[1].reversed != f.outer[2].reversed && !mapped_loop(f.outer))
      {
        const Edge &rim = *edge(source, f.outer.front().edge);
        if (rim.curve == support.curve && rim.vertices[0] == rim.vertices[1] &&
            std::abs(std::abs(rim.end - rim.start) - 2 * std::numbers::pi) <= 1e-12)
        {
          cone_tips.insert(f.id);
          cut_edge(rim.id, std::midpoint(rim.start, rim.end));
        }
      }
      const bool cone_band = split_cones && support.kind == SurfaceKind::Cone &&
                             f.outer.size() == 4 &&
                             f.outer[1].edge == f.outer[3].edge &&
                             f.outer[1].reversed != f.outer[3].reversed;
      if ((support.kind != SurfaceKind::Cylinder && !cone_band) ||
          f.outer.size() != 4 || !f.holes.empty())
        continue;
      const Edge &a = *edge(source, f.outer[0].edge);
      const Edge &b = *edge(source, f.outer[2].edge);
      if (cone_band &&
          (a.curve != support.curve || a.vertices[0] != a.vertices[1] ||
           b.vertices[0] != b.vertices[1] ||
           support.start != (f.outer[0].reversed ? a.end : a.start) ||
           support.end != (f.outer[0].reversed ? a.start : a.end)))
      {
        continue;
      }
      if (curve(source, a.curve)->kind != CurveKind::Conic ||
          curve(source, b.curve)->kind != CurveKind::Conic ||
          std::abs(std::abs(a.end - a.start) - 2 * std::numbers::pi) > 1e-12 ||
          std::abs(std::abs(b.end - b.start) - 2 * std::numbers::pi) > 1e-12)
        continue;
      walls.insert(f.id);
      if (cone_band) {
        cone_bands.insert(f.id);
        auto bottom = previous_cut(a.id), top = previous_cut(b.id);
        if (top && !bottom) {
          bottom = cone_rim_split(source, support, b, *top, a, std::nullopt);
        }
        else {
          bottom = bottom.value_or(a.start + (a.end - a.start) / 2);
          top = cone_rim_split(source, support, a, *bottom, b, top);
        }
        if (!bottom || !top) {
          throw std::runtime_error("Could not find a matching generator across the cone rims");
        }
        cut_edge(a.id, *bottom);
        cut_edge(b.id, *top);
      }
      else {
        for (const Edge *e : {&a, &b}) {
          cut_edge(e->id, e->start + (e->end - e->start) / 2);
        }
      }
    }
    if (!cone_tips.empty() || !cone_bands.empty()) {
      // Dividing a conical rim temporarily breaks the old face layout.
      // Partition adjacent faces before reconstructing the conical sectors.
      const auto rebuild = [&](Id id) { return cone_tips.contains(id) || cone_bands.contains(id); };
      std::erase_if(result.faces, [&](const Face &f) { return rebuild(f.id); });
      for (Face &f : result.faces) {
        if (rebuild(f.group)) {
          f.group = 0;
        }
      }
    }
    auto partitioned = partition_edges(result, cuts, &message);
    if (!partitioned)
      throw std::runtime_error(message);
    result = std::move(partitioned->model);
    std::map<Id, std::vector<Id>> parts;
    for (const auto &part : partitioned->partitions)
      parts.emplace(part.source, part.edges);
    auto split_use = [&](const Coedge &use) {
      const auto &ids = parts.at(use.edge);
      Coedge first = use, last = use;
      first.edge = ids[use.reversed ? 1 : 0];
      last.edge = ids[use.reversed ? 0 : 1];
      return std::array<Coedge, 2>{first, last};
    };
    const auto cone_sector = [&](const Face &original, const Coedge &rim) {
      Surface sector = *surface(source, original.surface);
      const Edge &trim = *edge(result, rim.edge);
      sector.id = allocate();
      sector.start = rim.reversed ? trim.end : trim.start;
      sector.end = rim.reversed ? trim.start : trim.end;
      result.surfaces.push_back(sector);
      return sector.id;
    };
    std::vector<Face> faces;
    for (const Face &original : source.faces) {
      if (cone_tips.contains(original.id)) {
        const auto rim = split_use(original.outer.front());
        const Edge &left = *edge(result, rim[0].edge);
        const Id halfway = left.vertices[rim[0].reversed ? 0 : 1];
        const Coedge &rail = original.outer[1];
        const Id apex = edge(source, rail.edge)->vertices[rail.reversed ? 0 : 1];
        auto meridian = line(vertex(result, halfway)->position, vertex(result, apex)->position,
                             &message);
        if (!meridian) {
          throw std::runtime_error(message);
        }
        meridian->id = allocate();
        result.curves.push_back(*meridian);
        const Id seam = allocate();
        result.edges.push_back({seam, meridian->id, {halfway, apex}, 0, 1});
        for (size_t i = 0; i < rim.size(); ++i) {
          const Id support = cone_sector(original, rim[i]);
          Face f = original;
          f.id = i ? allocate() : original.id;
          f.surface = support;
          f.group = original.group ? original.group : original.id;
          f.outer = i ? std::vector<Coedge>{rim[i], rail, {seam, true}} :
                        std::vector<Coedge>{rim[i], {seam, false}, original.outer[2]};
          parents.push_back({f.id, original.id});
          faces.push_back(std::move(f));
        }
        continue;
      }
      if (!walls.contains(original.id)) {
        faces.push_back(*face(result, original.id));
        faces.back().group = original.group;
        parents.push_back({original.id,original.id});
        continue;
      }
      const auto bottom = split_use(original.outer[0]), top = split_use(original.outer[2]);
      // Each rim keeps its original map over the newly restricted interval.
      // The new generator receives a map when the conical chart is prepared.
      const Edge &lower = *edge(result, bottom[0].edge), &upper = *edge(result, top[0].edge);
      const Id lower_mid = lower.vertices[bottom[0].reversed ? 0 : 1];
      const Id upper_mid = upper.vertices[top[0].reversed ? 0 : 1];
      const Vec3 from = vertex(result, lower_mid)->position,
                 to = vertex(result, upper_mid)->position;
      auto generator = line(from, to, &message);
      if (!generator)
        throw std::runtime_error(message);
      generator->id = allocate();
      result.curves.push_back(*generator);
      const Id generator_id = allocate();
      result.edges.push_back({generator_id, generator->id, {lower_mid, upper_mid}, 0, 1});
      Face first = original, last = original;
      last.id = allocate();
      first.group = original.group ? original.group : first.id;
      last.group = first.group;
      first.outer = {bottom[0], {generator_id, false}, top[1], original.outer[3]};
      last.outer = {bottom[1], original.outer[1], top[0], {generator_id, true}};
      if (cone_bands.contains(original.id)) {
        first.surface = cone_sector(original, first.outer.front());
        last.surface = cone_sector(original, last.outer.front());
      }
      parents.push_back({first.id,original.id}); parents.push_back({last.id,original.id});
      faces.push_back(std::move(first));
      faces.push_back(std::move(last));
    }
    result.faces = std::move(faces);
    if (!validate_source(result, &message))
      throw std::runtime_error(message);
    return PeriodicFacePartition{std::move(result),std::move(parents)};
  }
  catch (const std::exception &exception) {
    if (error)
      *error = exception.what();
    return {};
  }
}

std::optional<Model> boolean_partition_periodic_faces(const Model &source,std::string *error)
{
  auto result = boolean_partition_periodic_face_charts(source,error);
  return result ? std::optional<Model>(std::move(result->model)) : std::nullopt;
}

}  // namespace blender::solid
