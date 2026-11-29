/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_boolean.hh"
#include "SOL_classify.hh"
#include "SOL_clip.hh"
#include "SOL_edge_partition.hh"
#include "SOL_intersections.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "cone_chart.hh"
#include "exact_predicates.hh"
#include "native_curve_area.hh"
#include "native_section_contacts.hh"
#include "rational_quadratic.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>
#include <tuple>

namespace blender::solid {
namespace {

constexpr double roundoff = 64 * std::numeric_limits<double>::epsilon();

bool finite(Vec3 v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

struct Range {
  long double low = std::numeric_limits<long double>::infinity();
  long double high = -std::numeric_limits<long double>::infinity();
  void add(long double v)
  {
    low = std::min(low, v);
    high = std::max(high, v);
  }
};

long double precise_dot(Vec3 a, Vec3 b)
{
  return (long double)a.x * b.x + (long double)a.y * b.y + (long double)a.z * b.z;
}

bool section_endpoint_on_plane(Vec3 point, const Surface &plane, Vec3 normal)
{
  // A rounded plane frame can put an existing corner a few ulps to one side.
  // This check only reuses that original identity, never joins two vertices.
  const double tolerance = roundoff * (length(point) + length(plane.origin));
  return std::abs(precise_dot(point - plane.origin, normal)) <= tolerance;
}

Range edge_range(const Model &model, const Edge &edge, const Surface &plane, Vec3 normal)
{
  const Curve &c = *curve(model, edge.curve);
  if (c.kind != CurveKind::Line && !detail::cone_rim_kind(c.kind))
    throw std::runtime_error("Native body plane split requires line or conic trimming curves");
  const long double offset = precise_dot(c.origin - plane.origin, normal);
  const long double a = precise_dot(c.u, normal), b = precise_dot(c.v, normal);
  Range range;
  const double low = std::min(edge.start, edge.end), high = std::max(edge.start, edge.end);
  // Endpoints use the kernel's evaluation semantics, including exact cardinal conic values.
  // Re-evaluating these with long-double libm would invent tiny seam crossings.
  range.add(precise_dot(evaluate(c, low) - plane.origin, normal));
  range.add(precise_dot(evaluate(c, high) - plane.origin, normal));
  if (c.kind == CurveKind::RationalQuadratic) {
    const auto distances = detail::rational_quadratic_ordinates(c, plane.origin, normal);
    for (long double t : detail::rational_quadratic_extrema(c, distances)) {
      if (t > low && t < high) {
        range.add(detail::rational_quadratic_ordinate(c, distances, t));
      }
    }
  }
  if (c.kind == CurveKind::Conic && (a != 0 || b != 0)) {
    const long double base = std::atan2(b, a);
    const long double pi = std::numbers::pi_v<long double>;
    const long double first = std::ceil((low - base) / pi);
    const long double amplitude = std::hypot(a, b);
    // Analytic extrema; no sampled or polygonal boundary participates in the decision.
    for (long double k = first; base + k * pi <= high; ++k) {
      range.add(offset + (std::fmod(std::abs(k), 2) == 0 ? amplitude : -amplitude));
      if (k + 1 == k)
        throw std::runtime_error("Native conic parameter exceeds precision");
    }
  }
  return range;
}

Range face_range(const Model &model, const Face &face, const Surface &plane, Vec3 normal)
{
  Range range;
  auto add = [&](const std::vector<Coedge> &loop) {
    for (Coedge use : loop) {
      const Range edge_bounds = edge_range(model, *edge(model, use.edge), plane, normal);
      range.add(edge_bounds.low);
      range.add(edge_bounds.high);
    }
  };
  add(face.outer);
  for (const auto &hole : face.holes)
    add(hole);
  return range;
}

Vec3 loop_integral(const Model &model, const std::vector<Coedge> &loop, Vec3 reference)
{
  Vec3 integral{};
  for (Coedge use : loop) {
    const Edge &e = *edge(model, use.edge);
    const Curve &c = *curve(model, e.curve);
    const double a = use.reversed ? e.end : e.start;
    const double b = use.reversed ? e.start : e.end;
    const Vec3 origin = c.origin - reference;
    if (c.kind == CurveKind::Line)
      integral = integral + cross(origin, c.u) * (b - a);
    else if (c.kind == CurveKind::Conic) {
      const Curve unit{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}, {}};
      const Vec3 first = evaluate(unit, a), last = evaluate(unit, b);
      integral = integral + cross(origin, c.u) * (last.x - first.x) +
                 cross(origin, c.v) * (last.y - first.y) + cross(c.u, c.v) * (b - a);
    }
    else if (c.kind == CurveKind::RationalQuadratic)
      integral = integral + detail::rational_quadratic_area(c, a, b, reference);
    else
      throw std::runtime_error("Native cap construction requires line/conic area integrals");
  }
  return integral;
}

using SectionHits = std::map<Id, std::vector<double>>;

using ResolvedSections = std::map<Id, EdgePlaneIntersection>;

SectionHits section_edge_hits(const Model &source,
                              const Surface &plane,
                              const std::set<Id> &contacts,
                              ResolvedSections &resolved)
{
  SectionHits events;
  std::string error;
  for (const Edge &e : source.edges) {
    const auto hits = detail::section_edge_intersection(source, e, plane, contacts, &error);
    if (!hits)
      throw std::runtime_error(error);
    if (hits->state == EdgePlaneState::Uncertain)
      throw std::runtime_error("Native plane split encountered an uncertain edge intersection");
    resolved.emplace(e.id, *hits);
    if (hits->state != EdgePlaneState::Points)
      continue;
    for (double t : hits->parameters)
      if (t != e.start && t != e.end)
        events[e.id].push_back(t);
  }
  return events;
}

void transfer_section_hits(const EdgePartitionResult &partition, ResolvedSections &resolved)
{
  for (const EdgePartition &split : partition.partitions) {
    const auto original = resolved.find(split.source);
    if (original == resolved.end()) {
      continue;
    }
    for (Id id : split.edges) {
      const Edge &piece = *edge(partition.model, id);
      const auto [low, high] = std::minmax(piece.start, piece.end);
      auto hits = original->second;
      std::erase_if(hits.parameters, [&](double t) { return t < low || t > high; });
      if (hits.state == EdgePlaneState::Points && hits.parameters.empty()) {
        hits.state = EdgePlaneState::Separated;
      }
      resolved.emplace(id, std::move(hits));
    }
  }
}

Model face_piece(const Model &source, const std::vector<Id> &ids)
{
  Model piece = source;
  piece.faces.clear();
  for (Id id : ids) {
    Face copy = *face(source, id);
    copy.group = 0;
    piece.faces.push_back(std::move(copy));
  }
  return piece;
}

Id start_vertex(const Model &model, Coedge use)
{
  return edge(model, use.edge)->vertices[use.reversed ? 1 : 0];
}
Id end_vertex(const Model &model, Coedge use)
{
  return edge(model, use.edge)->vertices[use.reversed ? 0 : 1];
}

bool conic_loft(const Model &model, const Surface &surface)
{
  if (surface.kind != SurfaceKind::Cone && surface.kind != SurfaceKind::Ruled) {
    return false;
  }
  return curve(model, surface.curve)->kind == CurveKind::Conic &&
         (surface.kind == SurfaceKind::Cone ||
          (curve(model, surface.other_curve)->kind == CurveKind::Conic &&
           !surface.reverse_first && !surface.reverse_second));
}

struct LoftSection {
  Curve curve;
  double start, end;
  int base_side;
};

bool cone_has_elliptic_section(const Curve &base, Vec3 apex, Vec3 normal)
{
  const long double axial = std::abs(precise_dot(base.origin - apex, normal));
  const long double radial = std::hypot(precise_dot(base.u, normal), precise_dot(base.v, normal));
  // The farthest and nearest radii of the full projected ellipse have a ratio
  // of (axial + radial) / (axial - radial). Keep bounded arcs when storing the
  // full ellipse would magnify its coordinate error near the parabolic limit.
  constexpr long double max_radius_ratio = 64;
  return radial * (max_radius_ratio + 1) < axial * (max_radius_ratio - 1);
}

LoftSection project_elliptic_cone_section(const Surface &support,
                                          const Curve &base,
                                          const Surface &plane,
                                          Vec3 n,
                                          int base_side)
{
  const auto section = detail::cone_section_ellipse(base, support.origin, plane, n);
  if (!section) {
    throw std::runtime_error("Native cone section is not a resolved ellipse");
  }
  if (section->eccentricity == 0) {
    return {section->curve, support.start, support.end, base_side};
  }

  constexpr double tau = 2 * std::numbers::pi;
  const double start = section->section_angle(support.start);
  const double original_sweep = support.end - support.start;
  const bool full = std::abs(std::abs(original_sweep) - tau) <=
                    64 * std::numeric_limits<double>::epsilon() * tau;
  double sweep = full ? original_sweep : std::remainder(section->section_angle(support.end) - start, tau);
  if (!full && (sweep < 0) != (original_sweep < 0)) {
    sweep += std::copysign(tau, original_sweep);
  }
  if (!(std::abs(original_sweep) <= tau || full) || start + sweep == start ||
      (!full && std::abs(sweep) >= tau))
  {
    throw std::runtime_error("Native cone section could not resolve its elliptic trim");
  }
  return {section->curve, start, start + sweep, base_side};
}

LoftSection project_cone_section(const Surface &support,
                                 const Curve &base,
                                 const Surface &plane,
                                 int base_side)
{
  const Vec3 n = cross(plane.u, plane.v) / length(cross(plane.u, plane.v));
  if (cone_has_elliptic_section(base, support.origin, n)) {
    return project_elliptic_cone_section(support, base, plane, n, base_side);
  }
  auto arc = detail::project_rational_cone_arc(base, support.origin, plane, n, support.start, support.end);
  if (!arc) {
    throw std::runtime_error("Native cone section needs a resolved bounded rational arc");
  }
  return {*arc, 0, 1, base_side};
}

LoftSection cone_section(const Surface &support,
                         const Curve &base,
                         const Curve *upper,
                         const Surface &plane)
{
  const auto side = conic_plane_support_side(base, plane);
  const auto apex = detail::exact::line_plane_sign(
      plane, {0, CurveKind::Line, support.origin}, 0);
  if (!side || !*side || !apex || *apex != -*side ||
      (upper && conic_plane_support_side(*upper, plane) != *apex))
  {
    throw std::runtime_error("Native cone section must separate its rims or apex");
  }
  const Vec3 normal = cross(plane.u, plane.v);
  return project_elliptic_cone_section(support, base, plane, normal / length(normal), *side);
}

bool rim_parallel_to_plane(const Curve &rim, const Surface &plane)
{
  const auto parallel = [&](Vec3 direction) {
    return detail::exact::line_plane_sign(
               plane, {0, CurveKind::Line, plane.origin, direction}, 1) == 0;
  };
  return parallel(rim.u) && parallel(rim.v);
}

/** Earlier parallel cuts stored a tapered cone as a ruled wall. A common
 * positive scale on the two rim frames proves that its generators meet. */
std::optional<Vec3> ruled_cone_apex(const Curve &first, const Curve &last)
{
  int pivot = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(first.u[i]) > std::abs(first.u[pivot])) {
      pivot = i;
    }
  }
  const double a = first.u[pivot], b = last.u[pivot];
  const double ratio = b / a;
  if (!(ratio > 0 && ratio < 1)) {
    return {};
  }
  for (int i = 0; i < 3; ++i) {
    if (detail::exact::product_sum_sign({{a, last.u[i]}, {-b, first.u[i]}}) != 0 ||
        detail::exact::product_sum_sign({{a, last.v[i]}, {-b, first.v[i]}}) != 0)
    {
      return {};
    }
  }
  const Vec3 apex = first.origin + (last.origin - first.origin) / (1 - ratio);
  return detail::ConeFrame::from(first, apex) ? std::optional<Vec3>(apex) : std::nullopt;
}

/** A ruled loft uses the same interpolation parameter on each generator
 * when the section plane is parallel to its rims. */
LoftSection parallel_loft_section(const Surface &support,
                                  const Curve &first,
                                  const Curve &last,
                                  const Surface &plane)
{
  const auto first_side = detail::exact::line_plane_value(
      plane, {0, CurveKind::Line, first.origin}, 0);
  const auto last_side = detail::exact::line_plane_value(
      plane, {0, CurveKind::Line, last.origin}, 0);
  if (!first_side || !last_side ||
      !((first_side->back() < 0 && last_side->back() > 0) ||
        (first_side->back() > 0 && last_side->back() < 0)))
  {
    throw std::runtime_error("Native conic loft section needs rims on opposite sides");
  }
  auto difference = *first_side;
  if (!detail::exact::accumulate_scaled(difference, *last_side, -1)) {
    throw std::runtime_error("Native conic loft section exceeds its arithmetic range");
  }
  const auto fraction = detail::exact::rounded_ratio(*first_side, difference);
  if (!fraction || !(*fraction > 0 && *fraction < 1)) {
    throw std::runtime_error("Native conic loft section cannot resolve its generator parameter");
  }
  const auto interpolate = [&](Vec3 a, Vec3 b) {
    return Vec3{std::lerp(a.x, b.x, *fraction), std::lerp(a.y, b.y, *fraction),
                std::lerp(a.z, b.z, *fraction)};
  };
  return {{0, CurveKind::Conic, interpolate(first.origin, last.origin),
           interpolate(first.u, last.u), interpolate(first.v, last.v)},
          support.start, support.end, first_side->back() < 0 ? -1 : 1};
}

using SectionParts = std::map<Id, const EdgePartition *>;

Coedge reverse_use(Coedge use)
{
  use.reversed = !use.reversed;
  return use;
}

struct SectionRail {
  // Both fragments follow the traversal from the base toward the top.
  Coedge lower, upper;
  Id section;
};

struct BoundaryRail {
  Coedge whole;
  SectionRail crossing;
};

BoundaryRail make_angular_rail(Model &model,
                               Id low,
                               Id high,
                               const Surface &plane,
                               Vec3 normal,
                               Id known_contact = 0,
                               bool whole_on_section = false)
{
  const Vec3 a = vertex(model, low)->position, b = vertex(model, high)->position;
  Selection added;
  std::string error;
  const auto generator = line(a, b);
  if (!generator || !append_curve(model, *generator, 0, 1, low, high, false, &added, &error)) {
    throw std::runtime_error("Native cone rim split could not create a shared generator: " + error);
  }
  const Coedge use{added.edges.front(), false};
  const bool on_low = section_endpoint_on_plane(a, plane, normal);
  const bool on_high = section_endpoint_on_plane(b, plane, normal);
  if (whole_on_section) {
    if (!on_low || !on_high) {
      throw std::runtime_error("Native cone generator left its certified section plane");
    }
    return {use, {}};
  }
  if ((known_contact == low && !on_low) || (known_contact == high && !on_high)) {
    throw std::runtime_error("Native cone generator's rim event is outside the plane tolerance");
  }
  if (known_contact == low || (!known_contact && on_low && !on_high)) {
    return {use, {{}, use, low}};
  }
  if (known_contact == high || (!known_contact && on_high && !on_low)) {
    return {use, {use, {}, high}};
  }
  // Rims can acquire subdivisions from an adjacent face. These extra cuts do
  // not always lie on the section plane, and their generators can cross it.
  const Edge e = *edge(model, use.edge);
  const auto hits = intersect_edge_plane(model, e, plane, {0, 0}, &error);
  if (!hits || hits->state == EdgePlaneState::Uncertain) {
    throw std::runtime_error("Native cone generator plane contact is unresolved: " + error);
  }
  if (hits->state != EdgePlaneState::Points) {
    return {use, {}};
  }
  if (hits->parameters.size() != 1 || model.next_id > std::numeric_limits<Id>::max() - 3) {
    throw std::runtime_error("Native cone generator needs one resolved section point");
  }
  const double t = hits->parameters.front();
  if (t == e.start) {
    return {use, {{}, use, low}};
  }
  if (t == e.end) {
    return {use, {use, {}, high}};
  }
  const Id split = model.next_id++, first = model.next_id++, second = model.next_id++;
  model.vertices.push_back({split, evaluate(*curve(model, e.curve), t)});
  model.edges.push_back({first, e.curve, {low, split}, e.start, t});
  model.edges.push_back({second, e.curve, {split, high}, t, e.end});
  return {{}, {{first, false}, {second, false}, split}};
}

SectionRail split_section_rail(const Model &model, const SectionParts &parts, const Coedge &use)
{
  const auto found = parts.find(use.edge);
  if (use.parameter_curve || found == parts.end() || found->second->edges.size() != 2) {
    throw std::runtime_error("Native conic loft needs one section point on each generator");
  }
  const auto &ids = found->second->edges;
  if (curve(model, edge(model, ids[0])->curve)->kind != CurveKind::Line) {
    throw std::runtime_error("Native conic loft section requires straight generators");
  }
  const Coedge lower{ids[use.reversed ? 1 : 0], use.reversed};
  return {lower, {ids[use.reversed ? 0 : 1], use.reversed}, end_vertex(model, lower)};
}

std::array<Id, 2> append_loft_faces(Model &model,
                                  Surface support,
                                  int orientation,
                                  Coedge base,
                                  std::optional<Coedge> top,
                                  const LoftSection &section,
                                  const SectionRail &left,
                                  const SectionRail &right)
{
  Selection added;
  std::string error;
  Curve boundary = section.curve;
  if (boundary.kind == CurveKind::RationalQuadratic) {
    const Curve &carrier = *curve(model, support.curve);
    const auto frame = detail::ConeFrame::from(carrier, support.origin);
    if (!frame) {
      throw std::runtime_error("Native cone section has an invalid generator frame");
    }
    const auto anchor = [&](Vec3 &control, double &weight, Id id, double theta) {
      const Vec3 point = vertex(model, id)->position;
      const Vec3 direction = evaluate(carrier, theta) - support.origin;
      const double projected_radius = frame->local(control - support.origin).z;
      const double actual_radius = frame->local(point - support.origin).z;
      const double tolerance = 2 * roundoff * (length(point) + length(support.origin) +
                                               length(direction) * actual_radius);
      if (!(projected_radius > 0 && actual_radius > 0) ||
          length((point - support.origin) - direction * actual_radius) > tolerance)
      {
        throw std::runtime_error("Native cone section endpoint left its generator");
      }
      // The endpoint belongs to the original rim or generator. Keep its
      // position and preserve the homogeneous radial coordinate w * radius.
      weight *= projected_radius / actual_radius;
      control = point;
    };
    anchor(boundary.origin, boundary.w.x, left.section, support.start);
    anchor(boundary.v, boundary.w.z, right.section, support.end);
  }
  if (!append_curve(model, boundary, section.start, section.end, left.section, right.section,
                    left.section == right.section, &added, &error))
  {
    throw std::runtime_error("Native conic loft section trim: " + error);
  }
  if (model.next_id > std::numeric_limits<Id>::max() - 4) {
    throw std::runtime_error("Native conic loft section exhausted source identities");
  }
  const Edge &e = *edge(model, added.edges.front());
  Surface lower = support, upper = support;
  lower.id = model.next_id++;
  if (lower.kind == SurfaceKind::Ruled) {
    lower.other_curve = e.curve;
  }
  upper.id = model.next_id++;
  if (section.curve.kind == CurveKind::Conic &&
      curve(model, edge(model, base.edge)->curve)->kind == CurveKind::Conic &&
      (!top || curve(model, edge(model, top->edge)->curve)->kind == CurveKind::Conic))
  {
    upper.curve = e.curve;
    upper.start = section.start;
    upper.end = section.end;
  }
  model.surfaces.push_back(lower);
  model.surfaces.push_back(upper);
  const Id lower_id = model.next_id++, upper_id = model.next_id++;
  std::vector<Coedge> lower_border{base};
  if (right.lower.edge) {
    lower_border.push_back(right.lower);
  }
  lower_border.push_back({e.id, true});
  if (left.lower.edge) {
    lower_border.push_back(reverse_use(left.lower));
  }
  std::vector<Coedge> upper_border{{e.id, false}};
  if (right.upper.edge) {
    upper_border.push_back(right.upper);
  }
  if (top) {
    upper_border.push_back(*top);
  }
  if (left.upper.edge) {
    upper_border.push_back(reverse_use(left.upper));
  }
  model.faces.push_back({lower_id, lower.id, std::move(lower_border), {}, orientation});
  model.faces.push_back({upper_id, upper.id, std::move(upper_border), {}, orientation});
  return section.base_side < 0 ? std::array{lower_id, upper_id} : std::array{upper_id, lower_id};
}

std::array<Id, 2> split_conic_loft(Model &model,
                                  const Face &original,
                                  const Surface &plane,
                                  const SectionParts &parts)
{
  Surface support = *surface(model, original.surface);
  const bool has_apex = original.outer.size() == 3;
  const Curve first = *curve(model, support.curve);
  const Edge *top = has_apex ? nullptr : edge(model, original.outer[2].edge);
  const auto is_rim = [&](const Coedge &use, Id carrier, bool reversed) {
    const Edge *e = edge(model, use.edge);
    return use.reversed == reversed && e && e->curve == carrier && e->start == support.start &&
           e->end == support.end;
  };
  if (!is_rim(original.outer[0], first.id, false) ||
      (support.kind == SurfaceKind::Ruled &&
       !is_rim(original.outer[2], support.other_curve, true)) || (!has_apex && !top))
  {
    throw std::runtime_error("Native conic loft section needs matching rim trims");
  }
  const Curve *last = top ? curve(model, top->curve) : nullptr;
  if (support.kind == SurfaceKind::Ruled &&
      (!rim_parallel_to_plane(first, plane) || !rim_parallel_to_plane(*last, plane)))
  {
    const auto apex = ruled_cone_apex(first, *last);
    if (!apex) {
      throw std::runtime_error("Native ruled loft section requires a plane parallel to its rims");
    }
    support.kind = SurfaceKind::Cone;
    support.origin = *apex;
    support.other_curve = 0;
  }
  const bool cone = support.kind == SurfaceKind::Cone;
  const LoftSection section = cone ? cone_section(support, first, last, plane) :
                                    parallel_loft_section(support, first, *last, plane);
  const SectionRail right = split_section_rail(model, parts, original.outer[1]);
  const SectionRail left = split_section_rail(model, parts, reverse_use(original.outer.back()));
  const std::optional<Coedge> top_use = !has_apex ? std::optional<Coedge>(original.outer[2]) :
                                                 std::nullopt;
  return append_loft_faces(
      model, support, original.orientation, original.outer[0], top_use, section, left, right);
}

double cone_angle(const Surface &support, const Curve &base, Vec3 point)
{
  const auto frame = detail::ConeFrame::from(base, support.origin);
  if (!frame) {
    throw std::runtime_error("Native cone rim needs a resolved carrier frame");
  }
  const Vec3 ray = frame->local(point - support.origin);
  const double middle = support.start + (support.end - support.start) / 2;
  return middle + std::remainder(std::atan2(ray.y, ray.x) - middle, 2 * std::numbers::pi);
}

void restrict_cone_chart(Surface &chart,
                         const Surface &original,
                         const Curve &base,
                         const Model &model,
                         Coedge rim,
                         bool first,
                         bool last)
{
  const Edge &e = *edge(model, rim.edge);
  if (e.curve == base.id) {
    chart.start = rim.reversed ? e.end : e.start;
    chart.end = rim.reversed ? e.start : e.end;
  }
  else {
    chart.start = first ? original.start :
                          cone_angle(original, base,
                                     vertex(model, start_vertex(model, rim))->position);
    chart.end = last ? original.end :
                       cone_angle(original, base, vertex(model, end_vertex(model, rim))->position);
  }
}

/** Each root on the original rim is already a shared cap vertex. Slice the
 * cone angularly at those identities. A crossing slice can narrow to zero
 * height at a rim root, in which case that side has no lower generator. */
void split_cone_at_rim(Model &model,
                       const Model &source,
                       const Face &original,
                       const Surface &plane,
                       const SectionParts &parts,
                       const EdgePartition &base_parts,
                       std::vector<Id> &negative,
                       std::vector<Id> &positive)
{
  const Surface chart = *surface(model, original.surface);
  Surface support = chart;
  const Curve base = *curve(model, support.curve);
  const Coedge original_base = original.outer[0];
  const Edge &old_base = *edge(source, original_base.edge);
  const Curve rim = *curve(source, old_base.curve);
  const Coedge first_rail = reverse_use(original.outer.back()), last_rail = original.outer[1];
  const Id apex_vertex = end_vertex(source, last_rail);
  const Vec3 normal = cross(plane.u, plane.v) / length(cross(plane.u, plane.v));
  const auto apex_side = detail::exact::line_plane_sign(
      plane, {0, CurveKind::Line, support.origin}, 0);
  if (!apex_side || apex_vertex != end_vertex(source, first_rail))
  {
    throw std::runtime_error("Native cone rim split needs a resolved apex");
  }
  std::vector<Id> ids = base_parts.edges;
  if (original_base.reversed) {
    std::reverse(ids.begin(), ids.end());
  }
  std::map<Id, BoundaryRail> new_rails;
  for (size_t i = 1; i < ids.size(); ++i) {
    const Id v = start_vertex(model, {ids[i], original_base.reversed});
    new_rails.emplace(v, make_angular_rail(model, v, apex_vertex, plane, normal));
  }
  const auto get_rail = [&](Id base_vertex, Coedge use, bool is_new, bool crosses) {
    if (is_new) {
      const BoundaryRail &rail = new_rails.at(base_vertex);
      if ((crosses && !rail.crossing.section) || (!crosses && !rail.whole.edge)) {
        throw std::runtime_error("Native cone angular interval and section generator disagree");
      }
      return crosses ? rail.crossing : SectionRail{{}, rail.whole, 0};
    }
    if (parts.contains(use.edge)) {
      if (!crosses) {
        throw std::runtime_error("Native cone rim and generator sides disagree");
      }
      return split_section_rail(model, parts, use);
    }
    if (crosses && !section_endpoint_on_plane(vertex(model, base_vertex)->position, plane, normal))
    {
      throw std::runtime_error("Native cone rim split could not resolve a section endpoint");
    }
    return SectionRail{{}, use, base_vertex};
  };
  for (size_t i = 0; i < ids.size(); ++i) {
    const Coedge border{ids[i], original_base.reversed};
    const Edge e = *edge(model, border.edge);
    restrict_cone_chart(support, chart, base, model, border, i == 0, i + 1 == ids.size());
    const double middle = e.start + (e.end - e.start) / 2;
    const auto side = detail::exact::line_plane_sign(
        plane, {0, CurveKind::Line, evaluate(rim, middle)}, 0);
    if (!side || *side == 0 || middle == e.start || middle == e.end) {
      throw std::runtime_error("Native cone rim split has an unresolved angular interval");
    }
    // A plane through the apex bisects the cone along complete generators.
    const bool crosses = *apex_side != 0 && *side != *apex_side;
    const SectionRail left = get_rail(start_vertex(model, border), first_rail, i != 0, crosses);
    const SectionRail right = get_rail(
        end_vertex(model, border), last_rail, i + 1 != ids.size(), crosses);
    if (crosses) {
      const auto section = project_cone_section(support, base, plane, *side);
      const auto [below, above] = append_loft_faces(
          model, support, original.orientation, border, std::nullopt, section, left, right);
      negative.push_back(below);
      positive.push_back(above);
    }
    else {
      if (model.next_id > std::numeric_limits<Id>::max() - 2) {
        throw std::runtime_error("Native cone rim split exhausted source identities");
      }
      support.id = model.next_id++;
      model.surfaces.push_back(support);
      const Id id = model.next_id++;
      model.faces.push_back({id, support.id,
                             {border, right.upper, reverse_use(left.upper)}, {},
                             original.orientation});
      (*side < 0 ? negative : positive).push_back(id);
    }
  }
}

/** Project along a generator onto the adjoining rim and resolve its native parameter. */
double counterpart_parameter(Vec3 apex,
                             Vec3 hit,
                             const Curve &rim,
                             const Edge &trim,
                             const EdgePlaneIntersection *section,
                             bool require_section_contact)
{
  const auto [origin, n] = detail::cone_rim_plane(rim);
  const Vec3 ray = hit - apex;
  const double fraction = double(precise_dot(origin - apex, n) / precise_dot(ray, n));
  if (!(fraction > 0) || !std::isfinite(fraction)) {
    throw std::runtime_error("Native cone band could not project a rim crossing along its generator");
  }
  const Vec3 target = apex + ray * fraction;
  const double tol = roundoff * (length(apex) + length(target) + length(rim.origin) +
                                 length(rim.u) + length(rim.v));
  if (section) {
    std::optional<double> match;
    for (double root : section->parameters) {
      if (length(evaluate(rim, root) - target) <= tol) {
        if (match) {
          throw std::runtime_error("Native cone band generator has ambiguous rim contacts");
        }
        match = root;
      }
    }
    if (match) {
      return *match;
    }
    if (require_section_contact) {
      throw std::runtime_error("Native cone band generator has no matching rim contact");
    }
  }
  double t;
  if (rim.kind == CurveKind::RationalQuadratic) {
    t = detail::rational_quadratic_parameter(rim, target);
  }
  else {
    const Vec3 offset = target - origin;
    const Vec3 x = cross(rim.v, n), y = cross(n, rim.u);
    const double cosine = double(precise_dot(x, offset) / precise_dot(x, rim.u));
    const double sine = double(precise_dot(y, offset) / precise_dot(y, rim.v));
    const double middle = trim.start + (trim.end - trim.start) / 2;
    t = middle + std::remainder(std::atan2(sine, cosine) - middle, 2 * std::numbers::pi);
  }
  if (!(t > std::min(trim.start, trim.end) && t < std::max(trim.start, trim.end)) ||
      !(length(evaluate(rim, t) - target) <= tol))
  {
    throw std::runtime_error("Native cone band counterpart is outside its resolved rim trim");
  }
  return t;
}

std::optional<detail::ConeBandBorder> conical_band_border(const Model &source, const Face &face)
{
  if (surface(source, face.surface)->kind != SurfaceKind::Cone) {
    return {};
  }
  return detail::cone_band_border(face, [&](Id id) {
    return detail::cone_rim_kind(curve(source, edge(source, id)->curve)->kind);
  });
}

/** Propagate each plane hit along the rims connected by conical bands. All
 * incident faces will see the same trim splits in the edge transaction. */
SectionHits band_split_points(const Model &source,
                              const Surface &plane,
                              Vec3 normal,
                              const ResolvedSections &resolved,
                              const SectionHits &hits,
                              SectionHits result)
{
  struct RimLink {
    Id other, face;
    Vec3 apex;
    bool through_apex, apex_near_plane;
  };
  std::map<Id, std::vector<RimLink>> links;
  for (const Face &face : source.faces) {
    const auto band = conical_band_border(source, face);
    if (!band) {
      continue;
    }
    const Id base = face.outer.front().edge;
    const Vec3 apex = surface(source, face.surface)->origin;
    const bool through_apex = detail::exact::line_plane_sign(
        plane, {0, CurveKind::Line, apex}, 0) == 0;
    const bool apex_near_plane = through_apex || section_endpoint_on_plane(apex, plane, normal);
    links[base].push_back({band->top.edge, face.id, apex, through_apex, apex_near_plane});
    links[band->top.edge].push_back({base, face.id, apex, through_apex, apex_near_plane});
  }
  constexpr size_t max_transfers = 131072;
  size_t transfers = 0;
  for (const auto &[origin, parameters] : hits) {
    for (double parameter : parameters) {
      auto &accepted = result[origin];
      if (std::find(accepted.begin(), accepted.end(), parameter) == accepted.end()) {
        accepted.push_back(parameter);
      }
      if (!links.contains(origin)) {
        continue;
      }
      struct Visit {
        Id edge, incoming_face;
        double parameter;
      };
      std::vector<Visit> queue{{origin, 0, parameter}};
      std::map<Id, double> seen{{origin, parameter}};
      for (size_t i = 0; i < queue.size(); ++i) {
        const Visit item = queue[i];
        const Edge &e = *edge(source, item.edge);
        const Vec3 point = evaluate(*curve(source, e.curve), item.parameter);
        const auto &roots = resolved.at(e.id).parameters;
        const bool is_section_point = std::find(roots.begin(), roots.end(), item.parameter) !=
                                      roots.end();
        for (const RimLink &link : links.at(item.edge)) {
          if (link.face == item.incoming_face) {
            continue;
          }
          if (++transfers > max_transfers) {
            throw std::runtime_error("Native cone band exceeded its rim subdivision budget");
          }
          const Edge &other = *edge(source, link.other);
          const Curve &rim = *curve(source, other.curve);
          // A plane containing the apex also contains the complete section
          // generator. Use the other rim's own root instead of solving it again.
          // A rounded frame can do the same within the positional witness.
          const auto *section = link.apex_near_plane && is_section_point ?
                                    &resolved.at(other.id) :
                                    nullptr;
          const double t = counterpart_parameter(
              link.apex, point, rim, other, section, link.through_apex);
          const auto [entry, fresh] = seen.emplace(other.id, t);
          if (!fresh) {
            const double tolerance = roundoff * std::max(1., std::abs(t));
            if (std::abs(entry->second - t) > tolerance) {
              throw std::runtime_error("Native cone band rim subdivisions did not close a cycle");
            }
            continue;
          }
          if (t != other.start && t != other.end) {
            auto &additional = result[other.id];
            if (std::find(additional.begin(), additional.end(), t) == additional.end()) {
              additional.push_back(t);
            }
          }
          queue.push_back({other.id, link.face, t});
        }
      }
    }
  }
  return result;
}

SectionHits rational_cone_subdivisions(const Model &source,
                                     const Surface &plane,
                                     Vec3 normal,
                                     const SectionHits &rim_hits)
{
  SectionHits extra;
  constexpr size_t max_splits = 131072;
  size_t splits = 0;
  for (const Face &face : source.faces) {
    const Surface &chart = *surface(source, face.surface);
    if (chart.kind != SurfaceKind::Cone) {
      continue;
    }
    const Curve &base = *curve(source, chart.curve);
    if (cone_has_elliptic_section(base, chart.origin, normal)) {
      continue;
    }
    const Range range = face_range(source, face, plane, normal);
    if (!(range.low < 0 && range.high > 0)) {
      continue;
    }
    const Coedge use = face.outer.front();
    const Edge &rim = *edge(source, use.edge);
    const Curve &lower = *curve(source, rim.curve);
    const auto band = conical_band_border(source, face);
    const Curve *upper = band ? curve(source, edge(source, band->top.edge)->curve) : nullptr;
    const double start = use.reversed ? rim.end : rim.start;
    const double end = use.reversed ? rim.start : rim.end;
    std::vector<double> parameters{start, end};
    if (const auto hits = rim_hits.find(rim.id); hits != rim_hits.end()) {
      parameters.insert(parameters.end(), hits->second.begin(), hits->second.end());
    }
    std::sort(parameters.begin(), parameters.end());
    if (start > end) {
      std::reverse(parameters.begin(), parameters.end());
    }
    const auto angle_at = [&](double t) {
      if (t == start) {
        return chart.start;
      }
      if (t == end) {
        return chart.end;
      }
      return rim.curve == chart.curve ? t : cone_angle(chart, base, evaluate(lower, t));
    };
    const auto crosses = [&](double t) {
      const Vec3 low = evaluate(lower, t);
      Vec3 high = chart.origin;
      if (upper) {
        const auto [origin, n] = detail::cone_rim_plane(*upper);
        const Vec3 ray = low - chart.origin;
        const long double scale = precise_dot(origin - chart.origin, n) / precise_dot(ray, n);
        high = chart.origin + ray * double(scale);
      }
      const auto a = detail::exact::line_plane_sign(plane, {0, CurveKind::Line, low}, 0);
      const auto b = detail::exact::line_plane_sign(plane, {0, CurveKind::Line, high}, 0);
      return a && b && *a * *b < 0;
    };
    std::vector<std::pair<double, double>> pending;
    for (size_t i = 1; i < parameters.size(); ++i) {
      const double a = parameters[i - 1], b = parameters[i];
      if (crosses(a + (b - a) / 2)) {
        pending.emplace_back(a, b);
      }
    }
    while (!pending.empty()) {
      const auto [a, b] = pending.back();
      pending.pop_back();
      if (detail::project_rational_cone_arc(base, chart.origin, plane, normal, angle_at(a), angle_at(b))) {
        continue;
      }
      const double middle = a + (b - a) / 2;
      if (++splits > max_splits || middle == a || middle == b) {
        throw std::runtime_error("Native cone section could not resolve a finite rational rim");
      }
      extra[rim.id].push_back(middle);
      pending.emplace_back(a, middle);
      pending.emplace_back(middle, b);
    }
  }
  return extra;
}

std::vector<Coedge> rim_segments(const SectionParts &parts, Coedge use)
{
  const auto found = parts.find(use.edge);
  if (found == parts.end()) {
    return {use};
  }
  std::vector<Coedge> pieces;
  const auto &ids = found->second->edges;
  for (size_t i = 0; i < ids.size(); ++i) {
    Coedge piece = use;
    piece.edge = ids[use.reversed ? ids.size() - 1 - i : i];
    pieces.push_back(piece);
  }
  return pieces;
}

void split_cone_band(Model &model,
                     const Face &original,
                     const detail::ConeBandBorder &band,
                     const Surface &plane,
                     Vec3 normal,
                     const SectionHits &hits,
                     const SectionParts &parts,
                     std::vector<Id> &negative,
                     std::vector<Id> &positive)
{
  const Surface chart = *surface(model, original.surface);
  const bool through_apex = detail::exact::line_plane_sign(
      plane, {0, CurveKind::Line, chart.origin}, 0) == 0;
  const bool apex_near_plane = through_apex || section_endpoint_on_plane(chart.origin, plane, normal);
  Surface support = chart;
  const Curve base = *curve(model, support.curve);
  const auto bottoms = rim_segments(parts, original.outer.front());
  const auto tops = rim_segments(parts, reverse_use(band.top));
  if (bottoms.size() != tops.size()) {
    throw std::runtime_error("Native cone band has unmatched angular subdivisions");
  }
  const auto to_plane = [&](Coedge use, Id low, Id high) {
    if (use.edge && parts.contains(use.edge)) {
      return BoundaryRail{{}, split_section_rail(model, parts, use)};
    }
    const bool on_low = section_endpoint_on_plane(vertex(model, low)->position, plane, normal);
    const bool on_high = section_endpoint_on_plane(vertex(model, high)->position, plane, normal);
    if (on_low && on_high && low != high) {
      return BoundaryRail{use, {}};
    }
    if (on_low) {
      return BoundaryRail{use, {{}, use, low}};
    }
    if (on_high) {
      return BoundaryRail{use, {use, {}, high}};
    }
    return BoundaryRail{use, {}};
  };
  const auto starts_at_hit = [&](Id source_edge, Coedge piece) {
    const auto found = hits.find(source_edge);
    if (found == hits.end()) {
      return false;
    }
    const Edge &e = *edge(model, piece.edge);
    const double t = piece.reversed ? e.end : e.start;
    return std::find(found->second.begin(), found->second.end(), t) != found->second.end();
  };
  const auto begin_rail = [&](Coedge b, Coedge t, const Coedge *end_border) {
    const Id low = start_vertex(model, b), high = start_vertex(model, t);
    if (end_border || low == high) {
      return to_plane(end_border ? *end_border : Coedge{}, low, high);
    }
    const bool low_hit = starts_at_hit(original.outer.front().edge, b);
    const bool high_hit = starts_at_hit(band.top.edge, t);
    if (low_hit && high_hit && !apex_near_plane) {
      throw std::runtime_error("Native cone band generator has no unique plane hit");
    }
    const Vec3 a = vertex(model, low)->position, z = vertex(model, high)->position;
    const Vec3 from = a - support.origin, toward = z - support.origin;
    const double ratio = dot(from, toward) / dot(from, from);
    const double tol = roundoff * (length(support.origin) + length(a) + length(z));
    if (!(ratio > 0 && ratio < 1) || !(length(from * ratio - toward) <= tol)) {
      throw std::runtime_error("Native cone band rim events do not share a generator");
    }
    const Id contact = low_hit == high_hit ? 0 : low_hit ? low : high;
    return make_angular_rail(model, low, high, plane, normal, contact, low_hit && high_hit);
  };
  const Coedge left = band.left ? reverse_use(*band.left) : Coedge{};
  const auto side_of = [&](Coedge use) {
    const Edge &e = *edge(model, use.edge);
    const double middle = e.start + (e.end - e.start) / 2;
    const auto side = detail::exact::line_plane_sign(
        plane, {0, CurveKind::Line, evaluate(*curve(model, e.curve), middle)}, 0);
    if (!side || *side == 0 || middle == e.start || middle == e.end) {
      throw std::runtime_error("Native cone band section has an unresolved rim interval");
    }
    return *side;
  };
  BoundaryRail before = begin_rail(bottoms.front(), tops.front(), &left);
  for (size_t i = 0; i < bottoms.size(); ++i) {
    const Coedge b = bottoms[i], t = tops[i];
    restrict_cone_chart(support, chart, base, model, b, i == 0, i + 1 == bottoms.size());
    const Coedge right = band.right ? *band.right : Coedge{};
    const BoundaryRail after = i + 1 < bottoms.size() ?
                                   begin_rail(bottoms[i + 1], tops[i + 1], nullptr) :
                                   to_plane(right, end_vertex(model, b), end_vertex(model, t));
    const int low_side = side_of(b), high_side = side_of(t);
    if (low_side != high_side) {
      if (through_apex) {
        throw std::runtime_error("Native cone rims disagree on the side of an apex section");
      }
      if (!before.crossing.section || !after.crossing.section) {
        throw std::runtime_error("Native cone band cut has an unresolved section endpoint");
      }
      const auto section = project_cone_section(support, base, plane, low_side);
      const auto [below, above] = append_loft_faces(model, support, original.orientation, b,
                                                   reverse_use(t), section, before.crossing,
                                                   after.crossing);
      negative.push_back(below);
      positive.push_back(above);
    }
    else {
      if ((!before.whole.edge && start_vertex(model, b) != start_vertex(model, t)) ||
          (!after.whole.edge && end_vertex(model, b) != end_vertex(model, t)) ||
          model.next_id > std::numeric_limits<Id>::max() - 2)
      {
        throw std::runtime_error("Native cone band left an unresolved generator");
      }
      std::vector<Coedge> border{b};
      if (after.whole.edge) {
        border.push_back(after.whole);
      }
      border.push_back(reverse_use(t));
      if (before.whole.edge) {
        border.push_back(reverse_use(before.whole));
      }
      support.id = model.next_id++;
      model.surfaces.push_back(support);
      const Id id = model.next_id++;
      model.faces.push_back({id, support.id, std::move(border), {}, original.orientation});
      (low_side < 0 ? negative : positive).push_back(id);
    }
    before = after;
  }
}

static std::optional<Model> assemble_partitioned_faces_by_id(const std::vector<Model> &pieces,
                                                             std::string &error)
{
  Model combined;
  std::map<Id, size_t> vertices, curves, edges, surfaces;
  std::vector<Id> selected;
  const auto append = [](auto &target, auto &seen, const auto &items, const auto &fields) {
    for (const auto &item : items) {
      const auto [known, inserted] = seen.emplace(item.id, target.size());
      if (inserted) {
        target.push_back(item);
      }
      else if (fields(target[known->second]) != fields(item)) {
        return false;
      }
    }
    return true;
  };
  const auto vertex_fields = [](const Vertex &v) { return std::tie(v.position); };
  const auto curve_fields = [](const Curve &c) {
    return std::tie(c.kind, c.origin, c.u, c.v, c.w, c.spline);
  };
  const auto edge_fields = [](const Edge &e) {
    return std::tie(e.curve, e.vertices, e.start, e.end);
  };
  const auto surface_fields = [](const Surface &s) {
    return std::tie(s.kind, s.origin, s.u, s.v, s.curve, s.start, s.end, s.w, s.blend, s.blend_cot,
                    s.blend_v_start, s.blend_v_end, s.other_curve, s.reverse_first, s.reverse_second,
                    s.spline);
  };
  for (const Model &piece : pieces) {
    combined.next_id = std::max(combined.next_id, piece.next_id);
    if (!append(combined.vertices, vertices, piece.vertices, vertex_fields) ||
        !append(combined.curves, curves, piece.curves, curve_fields) ||
        !append(combined.edges, edges, piece.edges, edge_fields) ||
        !append(combined.surfaces, surfaces, piece.surfaces, surface_fields))
    {
      error = "Native plane split produced conflicting source identities";
      return {};
    }
    for (const Face &face : piece.faces) {
      selected.push_back(face.id);
      combined.faces.push_back(face);
    }
  }
  auto result = assemble_native_faces(combined, selected, false, &error);
  return result ? std::optional(std::move(result->model)) : std::nullopt;
}

static std::optional<double> exact_linear_cap_area(const Model &model,
                                                   const std::vector<Coedge> &loop,
                                                   Vec3 reference,
                                                   Vec3 normal)
{
  using namespace detail::exact;
  int omitted = 0;
  for (int candidate = 1; candidate < 3; ++candidate) {
    if (std::abs(normal[candidate]) > std::abs(normal[omitted])) {
      omitted = candidate;
    }
  }
  const int x = (omitted + 1) % 3, y = (omitted + 2) % 3;
  Expansion total{0};
  for (Coedge use : loop) {
    const Edge &border = *edge(model,use.edge);
    const Curve &carrier = *curve(model,border.curve);
    if (carrier.kind != CurveKind::Line) {
      return {};
    }
    const double a = use.reversed ? border.end : border.start;
    const double b = use.reversed ? border.start : border.end;
    const auto contribution = product_sum({
        {carrier.origin[x], carrier.u[y], b}, {-carrier.origin[x], carrier.u[y], a},
        {-reference[x], carrier.u[y], b}, {reference[x], carrier.u[y], a},
        {-carrier.origin[y], carrier.u[x], b}, {carrier.origin[y], carrier.u[x], a},
        {reference[y], carrier.u[x], b}, {-reference[y], carrier.u[x], a}});
    if (!contribution || !accumulate_scaled(total, *contribution, 1)) {
      return {};
    }
  }
  long double area = 0;
  for (long double term : total) {
    area += term;
  }
  return double(area / normal[omitted]);
}

Model close_side(const std::vector<Model> &pieces,
                 const Surface &plane,
                 Vec3 normal,
                 int sign,
                 double tolerance)
{
  if (pieces.empty())
    return {};
  std::string error;
  auto assembled = boolean_sew_faces(pieces, tolerance, false, &error);
  const bool preserve_ids = !assembled;
  if (preserve_ids) {
    // The source edge splits were shared before partitioning the faces.
    // Reuse those identities when joining by distance would collapse a trim.
    assembled = assemble_partitioned_faces_by_id(pieces, error);
    if (!assembled) {
      throw std::runtime_error(error);
    }
  }
  Model result = std::move(*assembled);
  std::map<Id, std::vector<Coedge>> uses;
  for (const Face &f : result.faces) {
    auto add = [&](const std::vector<Coedge> &loop) {
      for (Coedge use : loop) {
        use.reversed = use.reversed != (f.orientation < 0);
        uses[use.edge].push_back(use);
      }
    };
    add(f.outer);
    for (const auto &hole : f.holes)
      add(hole);
  }
  std::map<Id, Coedge> outgoing;
  for (const auto &[id, adjacent] : uses) {
    if (adjacent.size() == 2) {
      if (adjacent[0].reversed == adjacent[1].reversed)
        throw std::runtime_error("Native plane split produced inconsistent face orientations");
      continue;
    }
    if (adjacent.size() != 1)
      throw std::runtime_error("Native plane split produced a nonmanifold boundary");
    const Edge &e = *edge(result, id);
    const Curve &c = *curve(result, e.curve);
    const Range range = edge_range(result, e, plane, normal);
    const double numerical = roundoff *
                             (length(plane.origin) + length(c.origin) + length(c.u) + length(c.v));
    if (std::max(std::abs(range.low), std::abs(range.high)) > std::max(tolerance, numerical))
      throw std::runtime_error("Native plane split left a gap away from the section plane");
    Coedge cap_use = adjacent.front();
    cap_use.reversed = !cap_use.reversed;
    if (!outgoing.emplace(start_vertex(result, cap_use), cap_use).second)
      throw std::runtime_error("Native plane cap has an ambiguous boundary junction");
  }
  std::vector<std::vector<Coedge>> loops;
  while (!outgoing.empty()) {
    const Id first = outgoing.begin()->first;
    Id current = first;
    std::vector<Coedge> loop;
    do {
      const auto next = outgoing.find(current);
      if (next == outgoing.end())
        throw std::runtime_error("Native plane cap has an open boundary");
      const Coedge use = next->second;
      outgoing.erase(next);
      loop.push_back(use);
      current = end_vertex(result, use);
    } while (current != first);
    loops.push_back(std::move(loop));
  }
  if (!loops.empty()) {
    Surface cap_support = plane;
    cap_support.id = result.next_id++;
    if (sign < 0)
      cap_support.v = cap_support.v * -1;
    result.surfaces.push_back(cap_support);
    std::vector<Face> caps;
    std::vector<std::pair<double, std::vector<Coedge>>> holes;
    std::vector<double> cap_area;
    for (const auto &loop : loops) {
      const auto exact_area = preserve_ids ?
                                  exact_linear_cap_area(result, loop, plane.origin, normal) :
                                  std::nullopt;
      const double area = (exact_area ? *exact_area :
                                        dot(loop_integral(result, loop, plane.origin), normal)) * sign;
      if (area == 0 || !std::isfinite(area))
        throw std::runtime_error("Native plane cap has an unresolved zero-area loop");
      if (area > 0) {
        Face cap;
        cap.id = result.next_id++;
        cap.surface = cap_support.id;
        cap.outer = loop;
        caps.push_back(std::move(cap));
        cap_area.push_back(area);
      }
      else
        holes.push_back({-area, loop});
    }
    for (const auto &[area, loop] : holes) {
      (void)area;
      const Vec3 point = vertex(result, start_vertex(result, loop.front()))->position;
      size_t containing = caps.size();
      double smallest = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < caps.size(); ++i) {
        const auto inside = classify_face_trim_point(result, caps[i], point, {0, 0}, &error);
        if (!inside)
          throw std::runtime_error(error);
        if (*inside == PointClassification::Boundary || *inside == PointClassification::Uncertain)
          throw std::runtime_error("Native plane cap has an unresolved touching inner loop");
        if (*inside == PointClassification::Inside && cap_area[i] < smallest) {
          containing = i;
          smallest = cap_area[i];
        }
      }
      if (containing == caps.size())
        throw std::runtime_error("Native plane cap inner loop has no containing outer loop");
      caps[containing].holes.push_back(loop);
    }
    for (Face &cap : caps)
      result.faces.push_back(std::move(cap));
  }
  for (const Face &f : result.faces)
    if (!validate_body(result, f.id, &error))
      throw std::runtime_error(error);
  return result;
}

}  // namespace

std::optional<BooleanBodyPlaneSplit> boolean_split_body_by_plane(const Model &source,
                                                                 const Surface &plane,
                                                                 double assembly_tolerance,
                                                                 std::string *error)
{
  try {
    std::string message;
    if (plane.kind != SurfaceKind::Plane || !finite(plane.origin) || !finite(plane.u) ||
        !finite(plane.v) || !(length(cross(plane.u, plane.v)) > 0) ||
        !std::isfinite(length(cross(plane.u, plane.v))) || !std::isfinite(assembly_tolerance) ||
        assembly_tolerance < 0)
      throw std::runtime_error(
          "Native body plane split needs a valid plane and joining tolerance");
    if (source.faces.empty())
      throw std::runtime_error("Native body plane split needs a closed body");
    for (const Face &f : source.faces) {
      if (!validate_body(source, f.id, &message))
        throw std::runtime_error(message);
      const Surface &s = *surface(source, f.surface);
      if (s.kind != SurfaceKind::Plane && s.kind != SurfaceKind::Cylinder &&
          !conic_loft(source, s) &&
          (s.kind != SurfaceKind::Extrusion || !curve(source, s.curve) ||
           curve(source, s.curve)->kind != CurveKind::Conic))
        throw std::runtime_error("Native body plane split does not support this surface family");
    }
    const Vec3 normal = cross(plane.u, plane.v) / length(cross(plane.u, plane.v));
    Range whole;
    for (const Face &f : source.faces) {
      const Range range = face_range(source, f, plane, normal);
      whole.add(range.low);
      whole.add(range.high);
    }
    BooleanBodyPlaneSplit result;
    if (whole.high <= 0 && whole.low < 0) {
      result.negative = source;
      return result;
    }
    if (whole.low >= 0 && whole.high > 0) {
      result.positive = source;
      return result;
    }
    if (whole.low == 0 && whole.high == 0)
      throw std::runtime_error("Native plane split cannot classify a zero-volume body");
    auto periodic = boolean_partition_periodic_faces(source, &message);
    if (!periodic)
      throw std::runtime_error(message);
    std::set<Id> contacts;
    for (const Face &loft : periodic->faces) {
      const auto band = conical_band_border(*periodic, loft);
      if (!band) {
        continue;
      }
      const Coedge base = loft.outer.front();
      for (const Id id : {band->left ? Id(0) : start_vertex(*periodic, base),
                          band->right ? Id(0) : end_vertex(*periodic, base)}) {
        if (id && section_endpoint_on_plane(vertex(*periodic, id)->position, plane, normal)) {
          contacts.insert(id);
        }
      }
    }
    ResolvedSections resolved;
    const SectionHits hits = section_edge_hits(*periodic, plane, contacts, resolved);
    SectionHits subdivisions = band_split_points(*periodic, plane, normal, resolved, hits, {});
    const SectionHits rational_subdivisions = rational_cone_subdivisions(
        *periodic, plane, normal, subdivisions);
    if (!rational_subdivisions.empty()) {
      subdivisions = band_split_points(
          *periodic, plane, normal, resolved, rational_subdivisions, std::move(subdivisions));
    }
    // A loft needs its border rebuilt even if it lies on one side of the
    // cut, when an adjacent band introduces a subdivision on a shared rim.
    std::vector<Face> lofts;
    std::erase_if(periodic->faces, [&](const Face &f) {
      if (!conic_loft(*periodic, *surface(*periodic, f.surface))) {
        return false;
      }
      const Range range = face_range(*periodic, f, plane, normal);
      if (!(range.low < 0 && range.high > 0) &&
          std::none_of(f.outer.begin(), f.outer.end(), [&](const Coedge &use) {
            return subdivisions.contains(use.edge);
          }))
      {
        return false;
      }
      lofts.push_back(f);
      return true;
    });
    if (!lofts.empty()) {
      for (Face &f : periodic->faces) {
        f.group = 0;
      }
    }
    std::vector<EdgeSplitPoint> events;
    for (const auto &[id, parameters] : subdivisions) {
      for (double t : parameters) {
        events.push_back({id, t});
      }
    }
    // Include the angular counterparts in the same transaction as the plane
    // hits so adjoining caps retain the exact new edge identities.
    auto partition = partition_edges(*periodic, events, &message);
    if (!partition) {
      throw std::runtime_error(message);
    }
    // Splitting at a rounded polynomial root makes it an owned endpoint.
    // Re-solving on the fragment would put that same root just outside it.
    transfer_section_hits(*partition, resolved);
    Model &partitioned = partition->model;
    std::vector<Model> negative, positive;
    for (const Face &f : partitioned.faces) {
      const Range range = face_range(partitioned, f, plane, normal);
      const Surface &s = *surface(partitioned, f.surface);
      bool coplanar = false;
      if (s.kind == SurfaceKind::Plane) {
        const auto intersection = intersect_surfaces(partitioned, s, plane, {0, 0}, &message);
        if (!intersection)
          throw std::runtime_error(message);
        if (intersection->state == SurfaceIntersectionState::Uncertain)
          throw std::runtime_error("Native plane split encountered uncertain coplanarity");
        coplanar = intersection->state == SurfaceIntersectionState::Coincident;
      }
      if (coplanar || (range.low == 0 && range.high == 0)) {
        if (s.kind != SurfaceKind::Plane)
          throw std::runtime_error("Native plane split has an unresolved coplanar curved face");
        const double orientation = dot(loop_integral(partitioned, f.outer, plane.origin), normal) *
                                   f.orientation;
        if (orientation == 0)
          throw std::runtime_error("Native plane split cannot orient a coplanar face");
        (orientation > 0 ? negative : positive).push_back(face_piece(partitioned, {f.id}));
      }
      else if (range.high <= 0)
        negative.push_back(face_piece(partitioned, {f.id}));
      else if (range.low >= 0)
        positive.push_back(face_piece(partitioned, {f.id}));
      else {
        const auto split = detail::split_face_by_plane(partitioned, f.id, plane, resolved,
                                                       &message);
        if (!split)
          throw std::runtime_error(message);
        // Pieces share all original IDs and allocate their new cuts independently.
        partitioned.next_id = std::max(partitioned.next_id, split->model.next_id);
        if (!split->negative.empty())
          negative.push_back(face_piece(split->model, split->negative));
        if (!split->positive.empty())
          positive.push_back(face_piece(split->model, split->positive));
      }
    }
    if (!lofts.empty()) {
      SectionParts parts;
      for (const EdgePartition &part : partition->partitions) {
        parts.emplace(part.source, &part);
      }
      std::vector<Id> negative_lofts, positive_lofts;
      for (const Face &loft : lofts) {
        const auto base = parts.find(loft.outer[0].edge);
        if (const auto band = conical_band_border(*periodic, loft)) {
          split_cone_band(partitioned, loft, *band, plane, normal, hits, parts,
                          negative_lofts, positive_lofts);
          continue;
        }
        if (surface(partitioned, loft.surface)->kind == SurfaceKind::Cone) {
          const Edge &rim = *edge(*periodic, loft.outer[0].edge);
          const EdgePartition unsplit{rim.id, {rim.id}};
          split_cone_at_rim(partitioned, *periodic, loft, plane, parts,
                            base != parts.end() ? *base->second : unsplit,
                            negative_lofts, positive_lofts);
          continue;
        }
        const auto [below, above] = split_conic_loft(partitioned, loft, plane, parts);
        negative_lofts.push_back(below);
        positive_lofts.push_back(above);
      }
      if (!negative_lofts.empty()) {
        negative.push_back(face_piece(partitioned, negative_lofts));
      }
      if (!positive_lofts.empty()) {
        positive.push_back(face_piece(partitioned, positive_lofts));
      }
    }
    result.negative = close_side(negative, plane, normal, 1, assembly_tolerance);
    result.positive = close_side(positive, plane, normal, -1, assembly_tolerance);
    return result;
  }
  catch (const std::exception &exception) {
    if (error)
      *error = exception.what();
    return std::nullopt;
  }
}

std::optional<Model> detail::partition_cone_tip_faces(const Model &source,
                                                     std::span<const Id> tips,
                                                     const Surface &plane,
                                                     std::vector<Id> &apex_faces,
                                                     std::string *error)
try {
  if (tips.empty()) {
    throw std::runtime_error("No cone tip faces were selected for subdivision");
  }
  std::set<Id> unique, rails;
  std::vector<int> apex_sides;
  std::string message;
  for (Id id : tips) {
    const Face *tip = face(source, id);
    if (!tip || !unique.insert(id).second || !detail::conical_tip_domain(source, *tip)) {
      throw std::runtime_error("Tip subdivision requires distinct native apex sectors");
    }
    const auto side = detail::exact::line_plane_sign(plane,
        {0, CurveKind::Line, surface(source, tip->surface)->origin}, 0);
    const Edge &rim = *edge(source, tip->outer[0].edge);
    const auto contact = intersect_edge_plane(source, rim, plane, {0, 0}, &message, true);
    if (!side || !*side || !contact || contact->state != EdgePlaneState::Separated) {
      throw std::runtime_error("Cone tip subdivision needs a plane clear of its apex and rim");
    }
    apex_sides.push_back(*side);
    rails.insert(tip->outer[1].edge);
    rails.insert(tip->outer[2].edge);
  }
  std::vector<EdgeSplitPoint> splits;
  for (Id id : rails) {
    const Edge &rail = *edge(source, id);
    const auto contact = intersect_edge_plane(source, rail, plane, {0, 0}, &message, true);
    if (!contact || contact->state != EdgePlaneState::Points || contact->parameters.size() != 1 ||
        contact->parameters.front() == rail.start || contact->parameters.front() == rail.end)
    {
      throw std::runtime_error("Cone tip subdivision must cross each native generator once");
    }
    splits.push_back({id, contact->parameters.front()});
  }

  // Raw apex sectors require their original three sides until reconstruction.
  // Temporarily remove them while partitioning each shared generator once.
  Model remaining = source;
  remaining.affine_source.reset();
  std::erase_if(remaining.faces, [&](const Face &f) { return unique.contains(f.id); });
  std::vector<std::pair<Id, Id>> groups;
  for (Face &f : remaining.faces) {
    if (unique.contains(f.group)) {
      groups.emplace_back(f.id, f.group);
      f.group = 0;
    }
  }
  auto partition = partition_edges(remaining, splits, &message);
  if (!partition) {
    throw std::runtime_error(message);
  }
  SectionParts parts;
  for (const EdgePartition &part : partition->partitions) {
    parts.emplace(part.source, &part);
  }
  Model &model = partition->model;
  std::vector<Id> added;
  for (size_t i = 0; i < tips.size(); ++i) {
    const Face &tip = *face(source, tips[i]);
    const Id rim = tip.outer[0].edge;
    const EdgePartition unchanged{rim, {rim}};
    std::vector<Id> negative, positive;
    const size_t first = model.faces.size();
    split_cone_at_rim(model, source, tip, plane, parts, unchanged, negative, positive);
    if (negative.size() != 1 || positive.size() != 1) {
      throw std::runtime_error("Cone tip subdivision did not produce two sectors");
    }
    const Id apex = apex_sides[i] > 0 ? positive.front() : negative.front();
    for (size_t j = first; j < model.faces.size(); ++j) {
      Face &f = model.faces[j];
      f.group = tip.group;
      if (f.id != apex) {
        f.id = tip.id;
      }
    }
    added.push_back(apex);
  }
  for (const auto &[id, group] : groups) {
    const auto found = std::find_if(model.faces.begin(), model.faces.end(),
                                    [&](const Face &f) { return f.id == id; });
    found->group = group;
  }
  for (Id id : added) {
    if (!validate_source_body(model, id, &message)) {
      throw std::runtime_error("Cone tip subdivision did not preserve the closed boundary: " + message);
    }
  }
  apex_faces = std::move(added);
  return std::move(model);
}
catch (const std::exception &failure) {
  if (error) {
    *error = failure.what();
  }
  return {};
}

}  // namespace blender::solid
