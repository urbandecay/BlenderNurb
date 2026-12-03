/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_face_regions.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_parametric.hh"
#include "SOL_spline.hh"
#include "SOL_uv_arrangement.hh"
#include "SOL_partition.hh"
#include "affine_source_internal.hh"
#include "analytic_operand_internal.hh"
#include "boolean_pave.hh"
#include "boolean_rounded_box.hh"
#ifdef WITH_SOLID_SMLIB
#  include "boolean_smlib.hh"
#endif
#include "conic_containment.hh"
#include "exact_predicates.hh"
#include "id_index.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>
#include <tuple>

namespace blender::solid {
namespace {
struct BooleanFailure : std::runtime_error {
  BooleanStatus status;
  BooleanFailure(BooleanStatus status, const std::string &message)
      : std::runtime_error(message), status(status)
  {
  }
};

struct BoundaryIndex {
  IdIndex<Vertex> vertices;
  IdIndex<Curve> curves;
  IdIndex<Edge> edges;
  IdIndex<Surface> supports;
  IdIndex<Face> faces;

  explicit BoundaryIndex(const Model &model)
      : vertices(model.vertices), curves(model.curves), edges(model.edges),
        supports(model.surfaces), faces(model.faces)
  {
  }
};

bool translated_point(Vec3 original, Vec3 target, Vec3 shift)
{
  if (shift == Vec3{}) {
    return original == target;
  }
  for (int axis = 0; axis < 3; ++axis) {
    if (detail::exact::product_sum_sign({{original[axis]}, {shift[axis]}, {-target[axis]}}) != 0) {
      return false;
    }
  }
  return true;
}

bool matching_boundary_curve(const Curve *a, const Curve *b, Vec3 shift = {})
{
  if (a == b && shift == Vec3{}) {
    return true;
  }
  if (!a || !b || a->kind != b->kind || a->w != b->w) {
    return false;
  }
  const Vec3 control_shift = a->kind == CurveKind::RationalQuadratic ? shift : Vec3{};
  if (!translated_point(a->origin, b->origin, shift) ||
      !translated_point(a->u, b->u, control_shift) ||
      !translated_point(a->v, b->v, control_shift))
  {
    return false;
  }
  if (a->spline == b->spline) {
    return !a->spline || shift == Vec3{};
  }
  return shift == Vec3{} && a->spline && b->spline &&
         std::tie(a->spline->degree, a->spline->knots, a->spline->poles, a->spline->weights) ==
             std::tie(b->spline->degree, b->spline->knots, b->spline->poles, b->spline->weights);
}

/** Compare oriented, finite face boundaries under independent native IDs. A
 * translation is used only for exact planar caps of straight sweeps. */
bool matching_boundary_face(const BoundaryIndex &first,
                            const Face &a,
                            const BoundaryIndex &second,
                            const Face &b,
                            Vec3 shift = {},
                            int orientation = 1)
{
  if (a.orientation != b.orientation * orientation) {
    return false;
  }
  const Surface &s = *first.supports.at(a.surface), &t = *second.supports.at(b.surface);
  const auto coefficients = [](const Surface &s) {
    return std::tie(s.kind, s.u, s.v, s.w, s.start, s.end, s.blend, s.blend_cot,
                    s.blend_v_start, s.blend_v_end, s.reverse_first, s.reverse_second);
  };
  const auto same_reference = [&](Id a, Id b) {
    return (a == 0 && b == 0) ||
           (a && b && matching_boundary_curve(first.curves.at(a), second.curves.at(b), shift));
  };
  // A sweep is based at its carrier curve. Its separate origin field is unused.
  if (coefficients(s) != coefficients(t) ||
      (s.kind != SurfaceKind::Extrusion && !translated_point(s.origin, t.origin, shift)) ||
      !same_reference(s.curve, t.curve) || !same_reference(s.other_curve, t.other_curve))
  {
    return false;
  }
  if (s.spline != t.spline) {
    const auto spline = [](const RationalBSplineSurface &s) {
      return std::tie(s.u_degree, s.v_degree, s.u_count, s.v_count, s.u_knots, s.v_knots,
                      s.poles, s.weights);
    };
    if (!s.spline || !t.spline || spline(*s.spline) != spline(*t.spline)) {
      return false;
    }
  }
  const auto same_loop = [&](const std::vector<Coedge> &a, const std::vector<Coedge> &b) {
    return std::ranges::equal(a, b, [&](const Coedge &use_a, const Coedge &use_b) {
      const Edge &e_a = *first.edges.at(use_a.edge), &e_b = *second.edges.at(use_b.edge);
      return use_a.reversed == use_b.reversed && e_a.start == e_b.start && e_a.end == e_b.end &&
             same_reference(e_a.curve, e_b.curve) &&
             translated_point(first.vertices.at(e_a.vertices[0])->position,
                              second.vertices.at(e_b.vertices[0])->position, shift) &&
             translated_point(first.vertices.at(e_a.vertices[1])->position,
                              second.vertices.at(e_b.vertices[1])->position, shift) &&
             matching_boundary_curve(use_a.parameter_curve.get(), use_b.parameter_curve.get());
    });
  };
  return same_loop(a.outer, b.outer) && std::ranges::equal(a.holes, b.holes, same_loop);
}

/** Closed operands created by duplicating a Solid can have the same oriented
 * boundary under different native IDs. Check before asking a face-pair
 * solver to isolate a curve from coincident surfaces. */
bool identical_operand_boundaries(const Model &source,
                                  std::span<const Id> first,
                                  std::span<const Id> second)
{
  if (first.size() != second.size()) {
    return false;
  }
  const BoundaryIndex indexed(source);
  if (!std::ranges::equal(first, second, [&](Id a, Id b) {
        return a != b && matching_boundary_face(indexed, *indexed.faces.at(a),
                                                indexed, *indexed.faces.at(b));
      }))
  {
    return false;
  }
  const std::set<Id> first_faces(first.begin(), first.end());
  return std::ranges::none_of(second, [&](Id face) { return first_faces.contains(face); });
}

struct StraightSweep {
  const Face *base;
  const Face *end;
  Vec3 displacement;
};

bool exact_parallel_vectors(Vec3 a, Vec3 b)
{
  for (int axis = 0; axis < 3; ++axis) {
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    if (detail::exact::product_sum_sign({{a[u], b[v]}, {-a[v], b[u]}}) != 0) {
      return false;
    }
  }
  return true;
}

bool verified_sweep_profile(const Model &model, const Face &cap)
{
  const BoundaryIndex index(model);
  const Surface &plane = *index.supports.at(cap.surface);
  Surface directions = plane;
  directions.origin = {};
  const auto in_plane = [](const Surface &plane, Vec3 point) {
    return detail::exact::line_plane_sign(plane, {0, CurveKind::Line, point}, 0) == 0;
  };
  std::vector<std::vector<Coedge>> loops{cap.outer};
  loops.insert(loops.end(), cap.holes.begin(), cap.holes.end());
  for (const auto &loop : loops) {
    for (const Coedge &use : loop) {
      const Edge &boundary = *index.edges.at(use.edge);
      const Curve &curve = *index.curves.at(boundary.curve);
      const bool controls_are_points = curve.kind == CurveKind::RationalQuadratic;
      const Surface &basis = controls_are_points ? plane : directions;
      if (use.parameter_curve || curve.kind == CurveKind::BSpline ||
          !in_plane(plane, curve.origin) || !in_plane(basis, curve.u) ||
          (curve.kind != CurveKind::Line && !in_plane(basis, curve.v)) ||
          (curve.kind == CurveKind::Cubic && !in_plane(directions, curve.w)))
      {
        return false;
      }
    }
  }
  FaceRegionOptions options;
  options.store_parameter_curves = false;
  const auto rebuilt = build_planar_regions(model, cap.surface, loops, options);
  if (!rebuilt || rebuilt->faces.size() != 1) {
    return false;
  }
  const Face &region = *face(rebuilt->model, rebuilt->faces.front());
  const auto oriented_edges = [](const Face &face) {
    std::set<std::pair<Id, bool>> edges;
    const auto include = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        edges.emplace(use.edge, use.reversed);
      }
    };
    include(face.outer);
    for (const auto &hole : face.holes) {
      include(hole);
    }
    return edges;
  };
  return cap.holes.size() == region.holes.size() && oriented_edges(cap) == oriented_edges(region);
}

/** Recognize two caps linked by the complete original native sweep. A rail or
 * support direction is only a candidate. Rebuilding and comparing every face
 * proves that no cut, wall or extra shell was omitted. */
std::optional<StraightSweep> read_straight_sweep(const Model &source,
                                              const BoundaryIndex &index,
                                              std::span<const Id> faces)
{
  if (faces.size() < 3) {
    return {};
  }
  const Face &base = *index.faces.at(faces.front());
  const Face &end = *index.faces.at(faces.back());
  const Surface &plane = *index.supports.at(base.surface);
  const Surface &end_plane = *index.supports.at(end.surface);
  if (plane.kind != SurfaceKind::Plane || end_plane.kind != SurfaceKind::Plane) {
    return {};
  }
  const Vec3 shift = end_plane.origin - plane.origin;
  if (!matching_boundary_face(index, base, index, end, shift, -1)) {
    return {};
  }

  // Subtracting the stored cap origins can round differently than the
  // extrusion that placed them. Use the wall's authored vector to replay the
  // body, while proving that its direction agrees with both original caps.
  Vec3 authored_shift = shift;
  for (Id id : faces) {
    const Surface &support = *index.supports.at(index.faces.at(id)->surface);
    if (support.kind == SurfaceKind::Extrusion) {
      authored_shift = support.u;
      break;
    }
  }
  const auto plane_sign = detail::exact::line_plane_sign(
      plane, {0, CurveKind::Line, plane.origin, shift}, 1);
  if (!plane_sign || *plane_sign != -base.orientation ||
      !exact_parallel_vectors(shift, authored_shift))
  {
    return {};
  }
  auto cap = assemble_native_faces(source, faces.first(1), false);
  if (!cap || !verified_sweep_profile(cap->model, cap->model.faces.front())) {
    return {};
  }
  Profile profile{std::move(cap->model), base.id, authored_shift * double(*plane_sign), false};
  profile.model.faces.front().orientation *= -*plane_sign;
  const auto rebuilt = extrude(profile, *plane_sign);
  if (!rebuilt) {
    return {};
  }
  const BoundaryIndex check(rebuilt->model);
  if (!std::ranges::equal(faces, rebuilt->model.faces, [&](Id id, const Face &f) {
        return matching_boundary_face(index, *index.faces.at(id), check, f);
      }))
  {
    return {};
  }
  return StraightSweep{&base, &end, shift};
}

const Curve *whole_conic_ring(const BoundaryIndex &index, const std::vector<Coedge> &ring)
{
  const Curve *carrier = nullptr;
  std::vector<std::pair<double, double>> intervals;
  intervals.reserve(ring.size());
  for (const Coedge &use : ring) {
    const Edge &edge = *index.edges.at(use.edge);
    const Curve &curve = *index.curves.at(edge.curve);
    if (use.parameter_curve || curve.kind != CurveKind::Conic ||
        (carrier && !matching_boundary_curve(carrier, &curve)))
    {
      return nullptr;
    }
    carrier = &curve;
    intervals.emplace_back(std::minmax(edge.start, edge.end));
  }
  return detail::complete_conic_parameter_cover(intervals) ? carrier : nullptr;
}

bool matching_sweep_profiles(const BoundaryIndex &first,
                             const Face &a,
                             const BoundaryIndex &second,
                             const Face &b,
                             Vec3 shift)
{
  if (matching_boundary_face(first, a, second, b, shift, a.orientation * b.orientation)) {
    return true;
  }
  const auto same_ring = [&](const std::vector<Coedge> &a, const std::vector<Coedge> &b) {
    const Curve *c = whole_conic_ring(first, a), *d = whole_conic_ring(second, b);
    if (!c || !d || !translated_point(c->origin, d->origin, shift)) {
      return false;
    }
    // The locus of a full-rank pair of conic axes depends on this matrix,
    // even when a different parameter origin places its seam elsewhere.
    for (int i = 0; i < 3; ++i) {
      for (int j = i; j < 3; ++j) {
        if (detail::exact::product_sum_sign(
                {{c->u[i], c->u[j]}, {c->v[i], c->v[j]},
                 {-d->u[i], d->u[j]}, {-d->v[i], d->v[j]}}) != 0)
        {
          return false;
        }
      }
    }
    return true;
  };
  return same_ring(a.outer, b.outer) && std::ranges::equal(a.holes, b.holes, same_ring);
}

/** Rebuild the selected axial interval from the inner disk's original
 * profile. Check each generated cap against the exact requested translation. */
std::optional<Model> reconstruct_sweep_interval(const Model &source,
                                                 const BoundaryIndex &index,
                                                 const Face &cap_face,
                                                 Vec3 placement,
                                                 Vec3 shift,
                                                 Vec3 sweep_direction,
                                                 Id next_id)
{
  auto cap = assemble_native_faces(source, std::span(&cap_face.id, 1), false);
  if (!cap || !exact_parallel_vectors(sweep_direction, shift) ||
      !exact_parallel_vectors(sweep_direction, placement))
  {
    return {};
  }
  cap->model.next_id = next_id;
  if (placement != Vec3{}) {
    // Both cut stations can be interior to the inner sweep. Move a copy of
    // its original cap so every newly positioned rim has its own source IDs.
    const auto copied = duplicate_elements(cap->model, {{}, {}, {cap_face.id}, 4});
    if (!copied) {
      return {};
    }
    Affine translation;
    translation.translation = placement;
    const auto positioned = transform_selected(copied->model, copied->selection, translation);
    if (!positioned || positioned->selection.faces.size() != 1) {
      return {};
    }
    cap = assemble_native_faces(positioned->model, positioned->selection.faces, false);
    if (!cap || !matching_sweep_profiles(
                    index, cap_face, BoundaryIndex(cap->model), cap->model.faces.front(), placement))
    {
      return {};
    }
  }
  const Face prepared = cap->model.faces.front();
  const Surface &plane = *surface(cap->model, prepared.surface);
  const auto sign = detail::exact::line_plane_sign(
      plane, {0, CurveKind::Line, plane.origin, shift}, 1);
  if (!sign || !*sign) {
    return {};
  }
  Profile profile{std::move(cap->model), prepared.id, shift * double(*sign), false};
  profile.model.faces.front().orientation = 1;
  auto swept = extrude(profile, *sign);
  if (!swept) {
    return {};
  }
  const BoundaryIndex profile_index(profile.model);
  const BoundaryIndex checked(swept->model);
  if (!matching_sweep_profiles(profile_index, prepared, checked, swept->model.faces.front(), {}) ||
      !matching_sweep_profiles(profile_index, prepared, checked, swept->model.faces.back(), shift))
  {
    return {};
  }
  return std::move(swept->model);
}

/** Combine the complete outer sweep with material changes on its inner disk.
 * The result is certified from axial intervals and proven radial containment.
 * The common cap borders come directly from the inner walls. */
template<typename Origin, typename Before>
std::optional<Model> boolean_nested_sweep_sections(
    const Model &source,
    const BoundaryIndex &index,
    const std::array<const Face *, 2> &outer,
    const std::array<const Face *, 2> &inner,
    std::span<const Id> outer_faces,
    std::span<const Id> inner_faces,
    Vec3 axis,
    bool subtract,
    const Origin &origin,
    const Before &before)
{
  if (before(outer[1], inner[0]) || before(inner[1], outer[0])) {
    return {};
  }
  Model working = source;
  working.affine_source.reset();
  std::vector<Id> kept(outer_faces.begin(), outer_faces.end());
  const auto append = [&](const Face *low, const Face *high) {
    if (!before(low, high)) {
      return true;
    }
    const Face *begin = low, *end = high;
    if (origin(low) != origin(inner[0]) && origin(high) == origin(inner[1])) {
      std::swap(begin, end);
    }
    const Face *cap = origin(begin) == origin(inner[1]) ? inner[1] : inner[0];
    const Id next_id = working.next_id;
    const bool whole = origin(low) == origin(inner[0]) && origin(high) == origin(inner[1]);
    std::optional<Model> section;
    if (whole) {
      if (auto untouched = assemble_native_faces(source, inner_faces)) {
        section = std::move(untouched->model);
      }
    }
    else {
      const Vec3 placement = origin(begin) - origin(cap);
      const Vec3 shift = origin(end) - origin(begin);
      if (!translated_point(origin(cap), origin(begin), placement) ||
          !translated_point(origin(begin), origin(end), shift))
      {
        return false;
      }
      section = reconstruct_sweep_interval(source, index, *cap, placement, shift, axis, next_id);
    }
    if (!section) {
      return false;
    }
    // The original cap keeps source IDs. The reconstructed part reserves
    // the next free IDs of this private candidate for its new entities.
    const auto transfer = [&](auto &dest, auto &items) {
      for (auto &item : items) {
        if (item.id >= next_id) {
          dest.push_back(std::move(item));
        }
      }
    };
    transfer(working.vertices, section->vertices);
    transfer(working.curves, section->curves);
    transfer(working.edges, section->edges);
    transfer(working.surfaces, section->surfaces);
    working.next_id = std::max(working.next_id, section->next_id);
    const Id other_cap = cap == inner[0] ? inner[1]->id : inner[0]->id;
    const auto new_caps = whole ? std::array{cap->id, other_cap} :
                                  std::array{section->faces.front().id, section->faces.back().id};
    const std::array stations{begin, end};
    for (Face &face : section->faces) {
      if (subtract) {
        face.orientation *= -1;
      }
      Face *join = nullptr;
      for (size_t i = 0; i < stations.size(); ++i) {
        if (new_caps[i] != face.id) {
          continue;
        }
        for (const Face *outer_cap : outer) {
          if (origin(outer_cap) == origin(stations[i])) {
            join = &*std::ranges::find(working.faces, outer_cap->id, &Face::id);
          }
        }
      }
      if (join) {
        auto &hole = join->holes.emplace_back(face.outer);
        if (join->orientation != face.orientation) {
          std::ranges::reverse(hole);
          for (Coedge &use : hole) {
            use.reversed = !use.reversed;
          }
        }
      }
      else {
        kept.push_back(face.id);
        if (face.id < next_id) {
          *std::ranges::find(working.faces, face.id, &Face::id) = std::move(face);
        }
        else {
          working.faces.push_back(std::move(face));
        }
      }
    }
    return true;
  };
  if (subtract) {
    if (!append(std::max(outer[0], inner[0], before), std::min(outer[1], inner[1], before))) {
      return {};
    }
  }
  else {
    if (before(inner[0], outer[0]) && !append(inner[0], outer[0])) {
      return {};
    }
    if (before(outer[1], inner[1]) && !append(outer[1], inner[1])) {
      return {};
    }
  }
  auto result = assemble_native_faces(working, kept);
  return result ? std::optional(std::move(result->model)) : std::nullopt;
}

/** Reduce verified aligned sweeps with equal or nested profiles to material
 * changes at the four original cap stations. */
std::optional<Model> boolean_straight_sweeps(const Model &source,
                                             std::span<const Id> first,
                                             std::span<const Id> second,
                                             BooleanOperation operation)
{
  const BoundaryIndex index(source);
  const auto a = read_straight_sweep(source, index, first);
  if (!a) {
    return {};
  }
  const auto b = read_straight_sweep(source, index, second);
  if (!b || !exact_parallel_vectors(a->displacement, b->displacement)) {
    return {};
  }
  const auto origin = [&](const Face *face) {
    if (const Curve *ring = whole_conic_ring(index, face->outer)) {
      return ring->origin;
    }
    return index.supports.at(face->surface)->origin;
  };
  const Vec3 between = origin(b->base) - origin(a->base);
  if (!exact_parallel_vectors(a->displacement, between)) {
    return {};
  }
  const std::set<Id> first_faces(first.begin(), first.end());
  if (std::ranges::any_of(second, [&](Id id) { return first_faces.contains(id); })) {
    return {};
  }

  int axis = 0;
  for (int candidate = 1; candidate < 3; ++candidate) {
    if (std::abs(a->displacement[candidate]) > std::abs(a->displacement[axis])) {
      axis = candidate;
    }
  }
  const double sign = std::copysign(1.0, a->displacement[axis]);
  const auto before = [&](const Face *left, const Face *right) {
    return sign * origin(left)[axis] < sign * origin(right)[axis];
  };
  const Face *b_start = before(b->base, b->end) ? b->base : b->end;
  const Face *b_end = b_start == b->base ? b->end : b->base;
  const StraightSweep *inner = nullptr;
  if (!matching_sweep_profiles(index, *a->base, index, *b->base, between)) {
    const Curve *profile_a = whole_conic_ring(index, a->base->outer);
    const Curve *profile_b = whole_conic_ring(index, b->base->outer);
    if (!profile_a || !profile_b || !a->base->holes.empty() || !b->base->holes.empty()) {
      return {};
    }
    const bool a_contains_b = detail::strictly_contains_conic_disk(*profile_a, *profile_b, between);
    if (!a_contains_b && !detail::strictly_contains_conic_disk(*profile_b, *profile_a, between * -1)) {
      return {};
    }
    const bool inside = a_contains_b ? !before(b_start, a->base) && !before(a->end, b_end) :
                                      !before(a->base, b_start) && !before(b_end, a->end);
    if ((operation == BooleanOperation::Union && !inside) ||
        (operation == BooleanOperation::Subtract && a_contains_b))
    {
      const std::array a_caps{a->base, a->end}, b_caps{b_start, b_end};
      return boolean_nested_sweep_sections(source,
                                           index,
                                           a_contains_b ? a_caps : b_caps,
                                           a_contains_b ? b_caps : a_caps,
                                           a_contains_b ? first : second,
                                           a_contains_b ? second : first,
                                           a->displacement,
                                           operation == BooleanOperation::Subtract,
                                           origin,
                                           before);
    }
    if (inside && (operation == BooleanOperation::Union || operation == BooleanOperation::Intersect))
    {
      const bool keep_first = (operation == BooleanOperation::Union) == a_contains_b;
      auto retained = assemble_native_faces(source, keep_first ? first : second);
      return retained ? std::optional(std::move(retained->model)) : std::nullopt;
    }
    inner = a_contains_b ? &*b : &*a;
  }
  const Face *overlap_start = std::max(a->base, b_start, before);
  const Face *overlap_end = std::min(a->end, b_end, before);
  if (before(overlap_end, overlap_start)) {
    return {};
  }

  std::vector<std::pair<const Face *, const Face *>> intervals;
  switch (operation) {
    case BooleanOperation::Union:
      intervals.emplace_back(std::min(a->base, b_start, before), std::max(a->end, b_end, before));
      break;
    case BooleanOperation::Intersect:
      if (before(overlap_start, overlap_end)) {
        intervals.emplace_back(overlap_start, overlap_end);
      }
      break;
    case BooleanOperation::Subtract:
      if (before(a->base, overlap_start)) {
        intervals.emplace_back(a->base, overlap_start);
      }
      if (before(overlap_end, a->end)) {
        intervals.emplace_back(overlap_end, a->end);
      }
      break;
  }

  std::vector<Model> pieces;
  for (auto [start, end] : intervals) {
    if (inner) {
      const Face *cap = origin(start) == origin(inner->end) ? inner->end : inner->base;
      if (origin(start) != origin(inner->base) && origin(end) == origin(inner->end)) {
        std::swap(start, end);
        cap = inner->end;
      }
      const Vec3 placement = origin(start) - origin(cap);
      const Vec3 shift = origin(end) - origin(start);
      if (!translated_point(origin(cap), origin(start), placement) ||
          !translated_point(origin(start), origin(end), shift))
      {
        return {};
      }
      auto section = reconstruct_sweep_interval(
          source, index, *cap, placement, shift, a->displacement, source.next_id);
      if (!section) {
        return {};
      }
      pieces.push_back(std::move(*section));
      continue;
    }
    const Vec3 shift = origin(end) - origin(start);
    const Surface &plane = *index.supports.at(start->surface);
    const auto signed_distance = detail::exact::line_plane_sign(
        plane, {0, CurveKind::Line, plane.origin, shift}, 1);
    auto cap = assemble_native_faces(source, std::span(&start->id, 1), false);
    if (!cap || !signed_distance || !*signed_distance ||
        !exact_parallel_vectors(a->displacement, shift))
    {
      return {};
    }
    Profile profile{std::move(cap->model), start->id, shift * double(*signed_distance), false};
    profile.model.faces.front().orientation = 1;
    auto swept = extrude(profile, *signed_distance);
    if (!swept) {
      return {};
    }
    // Check both generated cap borders against the input caps with exact
    // transport, including any representational roundoff of the new sweep.
    auto &model = swept->model;
    const BoundaryIndex checked(model);
    if (!matching_sweep_profiles(checked, model.faces.front(), index, *start, {}) ||
        !matching_sweep_profiles(checked, model.faces.back(), index, *end, {}) ||
        !matching_sweep_profiles(index, *start, index, *end, shift))
    {
      return {};
    }
    pieces.push_back(std::move(model));
  }
  if (pieces.empty()) {
    return Model{};
  }
  if (pieces.size() == 1) {
    return std::move(pieces.front());
  }
  return boolean_sew_faces(pieces, 0, true);
}

bool polynomial_profile(CurveKind kind)
{
  return kind == CurveKind::Line || kind == CurveKind::Cubic ||
         kind == CurveKind::RationalQuadratic;
}

bool has_spline_wall_chart(const Surface &support, const IdIndex<Curve> &curves)
{
  if (support.kind == SurfaceKind::Extrusion) {
    const CurveKind kind = curves.at(support.curve)->kind;
    return kind == CurveKind::Cubic || kind == CurveKind::RationalQuadratic;
  }
  if (support.kind == SurfaceKind::Ruled) {
    return polynomial_profile(curves.at(support.curve)->kind) &&
           polynomial_profile(curves.at(support.other_curve)->kind);
  }
  return false;
}

struct BezierProfile {
  std::vector<Vec3> poles;
  std::vector<double> weights;
};

std::optional<BezierProfile> wall_profile(const Curve &profile, double start, double end)
{
  if (profile.kind == CurveKind::Line) {
    return BezierProfile{{evaluate(profile, start), evaluate(profile, end)}, {1, 1}};
  }
  if (profile.kind == CurveKind::Cubic) {
    // A cubic Bézier span is fixed by its two end positions and derivatives.
    const Vec3 first = evaluate(profile, start), last = evaluate(profile, end);
    const double third = (end - start) / 3;
    return BezierProfile{
        {first, first + tangent(profile, start) * third, last - tangent(profile, end) * third, last},
        {1, 1, 1, 1}};
  }
  if (profile.kind != CurveKind::RationalQuadratic || std::min(start, end) < 0 ||
      std::max(start, end) > 1)
  {
    return {};
  }
  BezierProfile result;
  const std::array points{profile.origin, profile.u, profile.v};
  // Evaluate the homogeneous quadratic blossom at (start,start),
  // (start,end) and (end,end) to restrict or reverse the original span.
  for (const auto &[a, b] : {std::pair{start, start}, std::pair{start, end}, std::pair{end, end}}) {
    const long double x = a, y = b;
    const std::array weighted{(1 - x) * (1 - y) * profile.w.x,
                              (x * (1 - y) + y * (1 - x)) * profile.w.y,
                              x * y * profile.w.z};
    const long double weight = weighted[0] + weighted[1] + weighted[2];
    Vec3 point;
    for (int axis = 0; axis < 3; ++axis) {
      point[axis] = double((weighted[0] * points[0][axis] + weighted[1] * points[1][axis] +
                            weighted[2] * points[2][axis]) /
                           weight);
    }
    result.poles.push_back(point);
    result.weights.push_back(double(weight));
  }
  return result;
}

/** Put both positions over a common Bernstein denominator. If the original
 * denominators differ, multiply each row's homogeneous coordinates by the
 * other row's weight polynomial before interpolating along the ruling. */
bool match_profile_weights(BezierProfile &first, BezierProfile &last)
{
  if (first.weights.size() == last.weights.size()) {
    bool proportional = true;
    for (size_t i = 1; i < first.weights.size() && proportional; ++i) {
      proportional = detail::exact::product_sum_sign(
                         {{first.weights[i], last.weights[0]},
                          {-last.weights[i], first.weights[0]}}) == 0;
    }
    if (proportional) {
      return true;
    }
  }

  const int m = int(first.poles.size()) - 1;
  const int n = int(last.poles.size()) - 1;
  const auto binomial = [](int degree, int index) {
    int result = 1;
    for (int i = 1; i <= index; ++i) {
      result = result * (degree - i + 1) / i;
    }
    return result;
  };
  BezierProfile combined;
  std::vector<Vec3> last_poles;
  for (int k = 0; k <= m + n; ++k) {
    long double weight = 0;
    std::array<std::array<long double, 3>, 2> numerator{};
    for (int i = std::max(0, k - n); i <= std::min(k, m); ++i) {
      const int j = k - i;
      const long double scale = (long double)binomial(m, i) * binomial(n, j) *
                                first.weights[i] * last.weights[j];
      weight += scale;
      for (int axis = 0; axis < 3; ++axis) {
        numerator[0][axis] += scale * first.poles[i][axis];
        numerator[1][axis] += scale * last.poles[j][axis];
      }
    }
    const double stored_weight = double(weight / binomial(m + n, k));
    if (!(stored_weight > 0) || !std::isfinite(stored_weight)) {
      return false;
    }
    Vec3 a, b;
    for (int axis = 0; axis < 3; ++axis) {
      a[axis] = double(numerator[0][axis] / weight);
      b[axis] = double(numerator[1][axis] / weight);
      if (!std::isfinite(a[axis]) || !std::isfinite(b[axis])) {
        return false;
      }
    }
    combined.weights.push_back(stored_weight);
    combined.poles.push_back(a);
    last_poles.push_back(b);
  }
  first = std::move(combined);
  last = {std::move(last_poles), first.weights};
  return true;
}

/** Lift the original ruled geometry to a tensor-product chart. Using the
 * same weights on both rows preserves the linear interpolation of their
 * spatial positions. The solver validates the complete native edge maps. */
std::optional<SurfaceDomain> prepare_wall_spline_chart(Model &model,
                                                     Face &face,
                                                     const Surface &support,
                                                     const IdIndex<Edge> &edges,
                                                     const IdIndex<Curve> &curves,
                                                     std::string &error)
{
  const bool ruled = support.kind == SurfaceKind::Ruled;
  const auto profile_at = [&](Id id, bool reverse) {
    return wall_profile(*curves.at(id),
                        reverse ? 1 - support.start : support.start,
                        reverse ? 1 - support.end : support.end);
  };
  auto first = profile_at(support.curve, ruled && support.reverse_first);
  if (!first) {
    error = "Spline wall profile lies outside its supported parameter interval";
    return {};
  }
  std::vector<Vec3> last_poles;
  Vec3 sweep = support.u;
  if (ruled) {
    auto last = profile_at(support.other_curve, support.reverse_second);
    if (!last) {
      error = "Spline wall profile lies outside its supported parameter interval";
      return {};
    }
    if (!match_profile_weights(*first, *last)) {
      error = "Ruled spline control weights exceed finite precision";
      return {};
    }
    last_poles = std::move(last->poles);
    sweep = last_poles.front() - first->poles.front();
    for (size_t i = 1; i < last_poles.size(); ++i) {
      for (int axis = 0; axis < 3; ++axis) {
        if (last_poles[i][axis] - first->poles[i][axis] != sweep[axis]) {
          sweep[axis] = 0;
        }
      }
    }
  }
  else {
    for (Vec3 point : first->poles) {
      last_poles.push_back(point + sweep);
    }
  }

  const bool mapped = std::any_of(face.outer.begin(), face.outer.end(), [](const Coedge &use) {
    return bool(use.parameter_curve);
  });
  // A consistent sweep component can represent a cap-normal section
  // exactly when a unit fraction cannot.
  const double span = std::max({std::abs(sweep.x), std::abs(sweep.y), std::abs(sweep.z)});
  const double height = mapped || span == 0 ? 1 : span;
  RationalBSplineSurface patch;
  patch.u_count = first->poles.size();
  patch.v_count = 2;
  patch.u_degree = int(patch.u_count) - 1;
  patch.u_knots.assign(patch.u_count, 0);
  patch.u_knots.resize(2 * patch.u_count, 1);
  patch.v_knots = {0, 0, height, height};
  patch.poles = std::move(first->poles);
  patch.poles.insert(patch.poles.end(), last_poles.begin(), last_poles.end());
  patch.weights = first->weights;
  patch.weights.insert(patch.weights.end(), first->weights.begin(), first->weights.end());
  auto lifted = bspline_surface(patch, &error);
  if (!lifted) {
    return {};
  }
  if (model.next_id == std::numeric_limits<Id>::max()) {
    error = "Spline wall chart exhausted native identities";
    return {};
  }
  Surface old_chart;
  old_chart.origin.x = support.start;
  old_chart.u.x = support.end - support.start;
  old_chart.v.y = 1;
  const std::array<Vec3, 4> corners{{{0, 0, 0}, {1, 0, 0}, {1, height, 0}, {0, height, 0}}};
  for (size_t i = 0; i < corners.size(); ++i) {
    Coedge &use = face.outer[i];
    const Edge &edge = *edges.at(use.edge);
    if (use.parameter_curve) {
      if (ruled && (support.start != 0 || support.end != 1)) {
        auto remapped = planar_parameter_curve(
            *use.parameter_curve, edge, old_chart, use.parameter_tolerance, &error);
        if (!remapped) {
          return {};
        }
        use.parameter_curve = std::make_shared<const Curve>(std::move(*remapped));
      }
      continue;
    }
    const double first = use.reversed ? edge.end : edge.start;
    const double last = use.reversed ? edge.start : edge.end;
    const Vec3 start_uv = corners[i];
    const Vec3 end_uv = corners[(i + 1) % corners.size()];
    Curve map;
    map.u = (end_uv - start_uv) / (last - first);
    map.origin = start_uv - map.u * first;
    const auto exact_at_corner = [&](double parameter, Vec3 uv) {
      for (int axis = 0; axis < 2; ++axis) {
        if (detail::exact::product_sum_sign(
                {{map.origin[axis]}, {map.u[axis], parameter}, {-uv[axis]}}) != 0)
        {
          return false;
        }
      }
      return true;
    };
    if (!exact_at_corner(first, start_uv) || !exact_at_corner(last, end_uv)) {
      // Affine coefficients can round outside a clamped wall chart or make
      // adjacent coedges disagree at a corner. Store the exact UV endpoints
      // with the original edge parameters as the spline's knots.
      const auto [low, high] = std::minmax(first, last);
      auto bounded = bspline_curve({1,
                                  {low, low, high, high},
                                  {first < last ? start_uv : end_uv,
                                   first < last ? end_uv : start_uv},
                                  {1, 1}},
                                  &error);
      if (!bounded) {
        return {};
      }
      map = std::move(*bounded);
    }
    use.parameter_curve = std::make_shared<const Curve>(std::move(map));
  }
  lifted->id = model.next_id++;
  face.surface = lifted->id;
  model.surfaces.push_back(std::move(*lifted));
  return SurfaceDomain{{0, 0}, {1, height}};
}

/** Use the equivalent degree-two spline carrier for rational rims. The
 * original profile parameter, poles, weights, edge IDs and endpoints are
 * retained, so both the plane and spline can name the same isolated root. */
void prepare_rational_wall_rims(Model &model,
                                std::set<Id> &rim_edges,
                                const IdIndex<Curve> &curves)
{
  const IdIndex<Surface> surfaces(model.surfaces);
  for (const Face &face : model.faces) {
    const SurfaceKind kind = surfaces.at(face.surface)->kind;
    if (kind == SurfaceKind::Plane || kind == SurfaceKind::BSpline) {
      continue;
    }
    const auto exclude = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        rim_edges.erase(use.edge);
      }
    };
    exclude(face.outer);
    for (const auto &hole : face.holes) {
      exclude(hole);
    }
  }
  std::map<Id, Id> replacements;
  std::vector<Curve> created;
  for (Edge &edge : model.edges) {
    if (!rim_edges.contains(edge.id)) {
      continue;
    }
    const Curve &original = *curves.at(edge.curve);
    if (original.kind != CurveKind::RationalQuadratic ||
        std::min(edge.start, edge.end) < 0 || std::max(edge.start, edge.end) > 1)
    {
      continue;
    }
    Id &id = replacements[original.id];
    if (!id) {
      std::string error;
      auto spline = bspline_curve({2, {0, 0, 0, 1, 1, 1},
                                   {original.origin, original.u, original.v},
                                   {original.w.x, original.w.y, original.w.z}}, &error);
      if (!spline) {
        throw BooleanFailure(BooleanStatus::Unsupported, error);
      }
      if (model.next_id == std::numeric_limits<Id>::max()) {
        throw BooleanFailure(BooleanStatus::Failed, "Spline rim exhausted native identities");
      }
      id = spline->id = model.next_id++;
      created.push_back(std::move(*spline));
    }
    edge.curve = id;
  }
  for (Curve &curve : created) {
    model.curves.push_back(std::move(curve));
  }
}

struct RuledConicChart {
  Surface support;
  /** Scale from the ruling fraction (measured from the wider rim) to the axial coordinate. */
  std::optional<double> axial_scale = 1.;
  bool swap_rims = false;
  bool reverse_angle = false;
};

/** Recognize a ruled band whose two conics share an angular chart and differ
 * only by translation or positive uniform scale. Keep the original rims and
 * generators. */
std::optional<RuledConicChart> conic_ruled_chart(const Surface &wall,
                                               const IdIndex<Curve> &curves)
{
  if (wall.kind != SurfaceKind::Ruled || wall.reverse_first != wall.reverse_second) {
    return {};
  }
  const Curve &old_first = *curves.at(wall.curve);
  const Curve &old_last = *curves.at(wall.other_curve);
  if (old_first.kind != CurveKind::Conic || old_last.kind != CurveKind::Conic) {
    return {};
  }

  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(old_first.u[i]) > std::abs(old_first.u[axis])) {
      axis = i;
    }
  }
  // The cone chart uses the wider rim as its base.
  const bool swap_rims = std::abs(old_last.u[axis]) > std::abs(old_first.u[axis]);
  const Curve &first = swap_rims ? old_last : old_first;
  const Curve &last = swap_rims ? old_first : old_last;
  const double a = first.u[axis], b = last.u[axis];
  if (a == 0 || b == 0 || std::signbit(a) != std::signbit(b)) {
    return {};
  }
  using namespace detail::exact;
  for (int i = 0; i < 3; ++i) {
    if (product_sum_sign({{a, last.u[i]}, {-b, first.u[i]}}) != 0 ||
        product_sum_sign({{a, last.v[i]}, {-b, first.v[i]}}) != 0)
    {
      return {};
    }
  }

  Surface chart;
  chart.start = swap_rims ? wall.end : wall.start;
  chart.end = swap_rims ? wall.start : wall.end;
  if (wall.reverse_first) {
    for (double *angle : {&chart.start, &chart.end}) {
      const double reflected = 1. - *angle;
      if (product_sum_sign({{1.}, {-*angle}, {-reflected}}) != 0) {
        return {};
      }
      *angle = reflected;
    }
  }
  if (a == b) {
    chart.kind = SurfaceKind::Cylinder;
    chart.origin = first.origin;
    chart.u = first.u;
    chart.v = first.v;
    chart.w = last.origin - first.origin;
    for (int i = 0; i < 3; ++i) {
      if (product_sum_sign({{first.origin[i]}, {chart.w[i]}, {-last.origin[i]}}) != 0) {
        return {};
      }
    }
    return RuledConicChart{chart, 1., false, wall.reverse_first};
  }

  // last = (b/a) * first + (1 - b/a) * apex. Each coordinate of the
  // resulting apex must be exactly representable by the native surface.
  const auto denominator = product_sum({{a}, {-b}});
  if (!denominator) {
    return {};
  }
  chart.kind = SurfaceKind::Cone;
  chart.curve = first.id;
  for (int i = 0; i < 3; ++i) {
    auto numerator = product_sum({{a, last.origin[i]}, {-b, first.origin[i]}});
    if (!numerator) {
      return {};
    }
    const auto coordinate = rounded_ratio(*numerator, *denominator);
    if (!coordinate || !accumulate_scaled(*numerator, *denominator, -*coordinate) ||
        numerator->back() != 0)
    {
      return {};
    }
    chart.origin[i] = *coordinate;
  }
  auto scale = rounded_ratio(*denominator, {a});
  if (!scale || !(*scale > 0) || product_sum_sign({{a, *scale}, {-a}, {b}}) != 0) {
    scale.reset();
  }
  return RuledConicChart{chart, scale, swap_rims, wall.reverse_first};
}

std::optional<Curve> remap_conic_wall_parameter(const Curve &curve,
                                               const RuledConicChart &chart)
{
  if (!chart.axial_scale) {
    return {};
  }
  Curve map = curve;
  // Translate points and leave vector coefficients free of the offset.
  const double axial_scale = chart.swap_rims ? -*chart.axial_scale : *chart.axial_scale;
  const auto remap = [&](Vec3 &coefficient, const bool point) {
    const double lift = point && chart.swap_rims ? *chart.axial_scale : 0.;
    const double height = std::fma(coefficient.y, axial_scale, lift);
    if (detail::exact::product_sum_sign({{coefficient.y, axial_scale}, {lift}, {-height}}) != 0) {
      return false;
    }
    if (chart.reverse_angle) {
      const double offset = point ? 1. : 0.;
      const double angle = offset - coefficient.x;
      if (detail::exact::product_sum_sign({{offset}, {-coefficient.x}, {-angle}}) != 0) {
        return false;
      }
      coefficient.x = angle;
    }
    coefficient.y = height;
    return true;
  };
  if (map.kind == CurveKind::BSpline) {
    auto spline = std::make_shared<RationalBSplineCurve>(*map.spline);
    for (Vec3 &pole : spline->poles) {
      if (!remap(pole, true)) {
        return {};
      }
    }
    map.spline = std::move(spline);
  }
  else if (!remap(map.origin, true) ||
           !remap(map.u, map.kind == CurveKind::RationalQuadratic) ||
           (map.kind != CurveKind::Line &&
            !remap(map.v, map.kind == CurveKind::RationalQuadratic)) ||
           (map.kind == CurveKind::Cubic && !remap(map.w, false)))
  {
    return {};
  }
  return map;
}

using Ring = std::vector<Vec3>;
struct Plane {
  Vec3 origin, normal;
};
struct Region {
  Plane plane;
  std::vector<Ring> rings;
  int operand;
  Id source;
};
struct Patch {
  Plane plane;
  Ring points;
  Id source;
};
enum class Location { Outside, Inside, Boundary };

Vec3 normalized(Vec3 v)
{
  const double size = length(v);
  if (!(size > 0) || !std::isfinite(size))
    throw std::runtime_error("Invalid native Boolean support direction");
  return v / size;
}
double distance(const Plane &plane, Vec3 p)
{
  return dot(p - plane.origin, plane.normal);
}
Location contains(const Region &face, Vec3 p, double epsilon)
{
  const Vec3 n = face.plane.normal;
  const int drop = std::abs(n.x) > std::abs(n.y) ? (std::abs(n.x) > std::abs(n.z) ? 0 : 2) :
                                                   (std::abs(n.y) > std::abs(n.z) ? 1 : 2);
  const int x = (drop + 1) % 3, y = (drop + 2) % 3;
  bool inside = false;
  for (const Ring &ring : face.rings) {
    for (size_t i = 0; i < ring.size(); ++i) {
      const Vec3 a = ring[i], b = ring[(i + 1) % ring.size()], ab = b - a;
      const double t = dot(p - a, ab) / dot(ab, ab);
      if (t >= 0 && t <= 1 && length(p - a - ab * t) <= epsilon)
        return Location::Boundary;
      if ((a[y] > p[y]) != (b[y] > p[y]) &&
          p[x] < a[x] + (b[x] - a[x]) * ((p[y] - a[y]) / (b[y] - a[y])))
        inside = !inside;
    }
  }
  return inside ? Location::Inside : Location::Outside;
}

std::vector<Region> read_body(const Model &model, std::span<const Id> ids, int operand)
{
  if (ids.empty())
    return {};
  std::vector<Region> result;
  for (Id id : ids) {
    const Face *face = solid::face(model, id);
    if (!face)
      throw std::runtime_error("Boolean operand references a missing face");
    const Surface *support = surface(model, face->surface);
    if (!support || support->kind != SurfaceKind::Plane)
      throw std::runtime_error("Native Boolean curved-face splitting is not implemented yet");
    Region region{{support->origin,
                   normalized(cross(normalized(support->u), normalized(support->v))) *
                       double(face->orientation)},
                  {},
                  operand,
                  face->id};
    auto read_loop = [&](const std::vector<Coedge> &loop) {
      Ring ring;
      for (const Coedge &use : loop) {
        const Edge *e = edge(model, use.edge);
        const Curve *c = e ? curve(model, e->curve) : nullptr;
        if (!c || c->kind != CurveKind::Line)
          throw std::runtime_error(
              "Native Boolean curved-boundary splitting is not implemented yet");
        ring.push_back(vertex(model, e->vertices[use.reversed ? 1 : 0])->position);
      }
      if (ring.size() < 3)
        throw std::runtime_error("Native Boolean received an incomplete face loop");
      region.rings.push_back(std::move(ring));
    };
    read_loop(face->outer);
    for (const auto &hole : face->holes)
      read_loop(hole);
    result.push_back(std::move(region));
  }
  return result;
}

bool occupied(const std::vector<Region> &body, Vec3 point, Vec3 side, double epsilon)
{
  for (const Region &face : body) {
    if (std::abs(distance(face.plane, point)) <= epsilon &&
        contains(face, point, epsilon) != Location::Outside)
    {
      const double crossing = dot(face.plane.normal, side);
      if (std::abs(crossing) <= 1e-12)
        throw BooleanFailure(BooleanStatus::NumericalUncertainty,
                             "Native Boolean encountered an unresolved boundary tangency");
      return crossing < 0;
    }
  }
  // Retry a ray which hits a source edge rather than assigning an arbitrary side.
  for (const Vec3 direction : {Vec3{.371, .529, .763},
                               Vec3{.813, .217, .519},
                               Vec3{.173, .947, .271},
                               Vec3{-.619, .419, .677}})
  {
    size_t crossings = 0;
    bool retry = false;
    for (const Region &face : body) {
      const double denominator = dot(direction, face.plane.normal);
      if (std::abs(denominator) < 1e-14)
        continue;
      const double t = -distance(face.plane, point) / denominator;
      if (t <= epsilon)
        continue;
      const Location hit = contains(face, point + direction * t, epsilon);
      if (hit == Location::Boundary) {
        retry = true;
        break;
      }
      crossings += hit == Location::Inside;
    }
    if (!retry)
      return crossings % 2 != 0;
  }
  throw BooleanFailure(BooleanStatus::NumericalUncertainty,
                       "Native Boolean could not classify a face piece reliably");
}

bool combine(bool a, bool b, BooleanOperation operation)
{
  switch (operation) {
    case BooleanOperation::Union:
      return a || b;
    case BooleanOperation::Subtract:
      return a && !b;
    case BooleanOperation::Intersect:
      return a && b;
  }
  return false;
}

void split(const Ring &ring, const Plane &plane, double epsilon, std::vector<Ring> &output)
{
  bool positive = false, negative = false;
  for (Vec3 p : ring) {
    const double d = distance(plane, p);
    positive |= d > epsilon;
    negative |= d < -epsilon;
  }
  if (!positive || !negative) {
    output.push_back(ring);
    return;
  }
  // Use the bounded native face splitter for transverse cuts. Contacts at a
  // pre-existing vertex retain the tolerance-aware ring path below until the
  // shared coincidence stage can reconcile their vertex identities.
  const bool transverse = std::all_of(
      ring.begin(), ring.end(), [&](Vec3 p) { return std::abs(distance(plane, p)) > epsilon; });
  if (transverse) {
    Model cell;
    Vec3 normal{};
    for (size_t i = 0; i < ring.size(); ++i) {
      cell.vertices.push_back({cell.next_id++, ring[i]});
      normal = normal + cross(ring[i] - ring[0], ring[(i + 1) % ring.size()] - ring[0]);
    }
    normal = normalized(normal);
    Surface support;
    support.id = cell.next_id++;
    support.origin = ring[0];
    support.u = normalized(ring[1] - ring[0]);
    support.v = cross(normal, support.u);
    cell.surfaces.push_back(support);
    Face boundary;
    boundary.id = cell.next_id++;
    boundary.surface = support.id;
    for (size_t i = 0; i < ring.size(); ++i) {
      const Id cid = cell.next_id++, eid = cell.next_id++;
      cell.curves.push_back(
          {cid, CurveKind::Line, ring[i], ring[(i + 1) % ring.size()] - ring[i]});
      cell.edges.push_back(
          {eid, cid, {cell.vertices[i].id, cell.vertices[(i + 1) % ring.size()].id}, 0, 1});
      boundary.outer.push_back({eid, false});
    }
    cell.faces.push_back(boundary);
    Surface cutter;
    cutter.origin = plane.origin;
    cutter.u = normalized(
        cross(plane.normal, std::abs(plane.normal.x) < .8 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
    cutter.v = cross(plane.normal, cutter.u);
    std::string error;
    auto pieces = boolean_split_planar_face(cell, boundary.id, cutter, &error);
    if (!pieces)
      throw std::runtime_error(error);
    for (const Face &piece : pieces->model.faces) {
      Ring points;
      for (Coedge use : piece.outer) {
        const Edge &e = *edge(pieces->model, use.edge);
        points.push_back(vertex(pieces->model, e.vertices[use.reversed ? 1 : 0])->position);
      }
      output.push_back(std::move(points));
    }
    return;
  }
  Ring front, back;
  for (size_t i = 0; i < ring.size(); ++i) {
    const Vec3 a = ring[i], b = ring[(i + 1) % ring.size()];
    const double da = distance(plane, a), db = distance(plane, b);
    if (da >= -epsilon)
      front.push_back(a);
    if (da <= epsilon)
      back.push_back(a);
    if ((da > epsilon && db < -epsilon) || (da < -epsilon && db > epsilon)) {
      const Vec3 p = a + (b - a) * (da / (da - db));
      front.push_back(p);
      back.push_back(p);
    }
  }
  if (front.size() >= 3)
    output.push_back(std::move(front));
  if (back.size() >= 3)
    output.push_back(std::move(back));
}

bool coplanar(const Plane &a, const Plane &b, double epsilon)
{
  return length(cross(a.normal, b.normal)) < 1e-12 && std::abs(distance(a, b.origin)) <= epsilon;
}

std::vector<Patch> partition(const std::vector<Region> &all,
                             const std::vector<Region> &a,
                             const std::vector<Region> &b,
                             BooleanOperation operation,
                             double epsilon)
{
  std::vector<Patch> output;
  for (const Region &face : all) {
    const Vec3 n = face.plane.normal, origin = face.rings[0][0];
    const Vec3 u = normalized(face.rings[0][1] - origin), v = cross(n, u);
    double xmin = 0, xmax = 0, ymin = 0, ymax = 0;
    for (const Ring &ring : face.rings)
      for (Vec3 p : ring) {
        const double x = dot(p - origin, u), y = dot(p - origin, v);
        xmin = std::min(xmin, x);
        xmax = std::max(xmax, x);
        ymin = std::min(ymin, y);
        ymax = std::max(ymax, y);
      }
    std::vector<Ring> pieces{{origin + u * xmin + v * ymin,
                              origin + u * xmax + v * ymin,
                              origin + u * xmax + v * ymax,
                              origin + u * xmin + v * ymax}};
    std::vector<Plane> cuts;
    for (const Region &other : all) {
      if (coplanar(face.plane, other.plane, epsilon)) {
        for (const Ring &ring : other.rings)
          for (size_t i = 0; i < ring.size(); ++i)
            cuts.push_back({ring[i], normalized(cross(ring[(i + 1) % ring.size()] - ring[i], n))});
      }
      else if (other.operand != face.operand)
        cuts.push_back(other.plane);
    }
    for (const Plane &cut : cuts) {
      std::vector<Ring> next;
      for (const Ring &piece : pieces)
        split(piece, cut, epsilon, next);
      pieces = std::move(next);
      if (pieces.size() > 100000)
        throw std::runtime_error("Native Boolean face arrangement exceeded its capacity");
    }
    for (Ring &piece : pieces) {
      Vec3 center{};
      for (Vec3 p : piece)
        center = center + p;
      center = center / double(piece.size());
      if (contains(face, center, epsilon) != Location::Inside)
        continue;
      // Coincident result faces are owned by the first operand exactly once.
      if (face.operand == 1 && std::any_of(a.begin(), a.end(), [&](const Region &other) {
            return coplanar(face.plane, other.plane, epsilon) &&
                   contains(other, center, epsilon) == Location::Inside;
          }))
        continue;
      const bool minus = combine(
          occupied(a, center, n * -1, epsilon), occupied(b, center, n * -1, epsilon), operation);
      const bool plus = combine(
          occupied(a, center, n, epsilon), occupied(b, center, n, epsilon), operation);
      if (minus == plus)
        continue;
      Plane support = face.plane;
      if (plus) {
        std::reverse(piece.begin(), piece.end());
        support.normal = n * -1;
      }
      output.push_back({support, std::move(piece), face.source});
    }
  }
  return output;
}

Model assemble(const std::vector<Patch> &patches,
               double epsilon,
               bool preserve_source_faces,
               std::map<Id, Id> &face_sources)
{
  struct Group {
    Plane plane;
    Id source;
    std::set<std::pair<int, int>> edges;
  };
  std::vector<Vec3> positions;
  auto vertex_index = [&](Vec3 p) {
    for (size_t i = 0; i < positions.size(); ++i)
      if (length(positions[i] - p) <= epsilon)
        return int(i);
    positions.push_back(p);
    return int(positions.size() - 1);
  };
  std::vector<std::vector<int>> rings;
  for (const Patch &patch : patches) {
    std::vector<int> ids;
    for (Vec3 p : patch.points) {
      const int id = vertex_index(p);
      if (ids.empty() || ids.back() != id)
        ids.push_back(id);
    }
    if (ids.size() > 1 && ids.front() == ids.back())
      ids.pop_back();
    rings.push_back(std::move(ids));
  }
  std::vector<Group> groups;
  for (size_t pi = 0; pi < patches.size(); ++pi) {
    const Patch &patch = patches[pi];
    auto group = std::find_if(groups.begin(), groups.end(), [&](const Group &g) {
      return (!preserve_source_faces || g.source == patch.source) &&
             dot(g.plane.normal, patch.plane.normal) > 1 - 1e-12 &&
             coplanar(g.plane, patch.plane, epsilon);
    });
    if (group == groups.end()) {
      groups.push_back({patch.plane, patch.source, {}});
      group = groups.end() - 1;
    }
    else if (group->source != patch.source) {
      group->source = 0;
    }
    const auto &ring = rings[pi];
    for (size_t j = 0; j < ring.size(); ++j) {
      const int ai = ring[j], bi = ring[(j + 1) % ring.size()];
      const Vec3 a = positions[ai], d = positions[bi] - a;
      const double dd = dot(d, d);
      if (dd == 0)
        continue;
      std::vector<BooleanPave> points;
      for (size_t k = 0; k < positions.size(); ++k) {
        const double t = dot(positions[k] - a, d) / dd;
        if (t > 0 && t < 1 && length(positions[k] - a - d * t) <= epsilon)
          points.push_back({Id(k + 1), t});
      }
      std::string split_error;
      const auto blocks = boolean_pave_blocks(
          Id(j + 1), {Id(ai + 1), 0}, {Id(bi + 1), 1}, points, &split_error);
      if (!blocks)
        throw std::runtime_error(split_error);
      for (const BooleanPaveBlock &block : *blocks) {
        const std::pair<int, int> e{int(block.first.vertex - 1), int(block.last.vertex - 1)};
        if (!group->edges.erase({e.second, e.first}))
          group->edges.insert(e);
      }
    }
  }
  struct Boundary {
    Plane plane;
    Id source;
    std::vector<std::vector<int>> loops;
  };
  std::vector<Boundary> boundaries;
  std::map<int, std::set<int>> neighbors;
  for (Group &group : groups) {
    Boundary boundary{group.plane, group.source, {}};
    if (group.edges.empty())
      continue;
    // Reuse the common chart-boundary traversal. Partition/classification above
    // has already reconciled these straight arcs; retain the existing manifold
    // boundary requirement while migrating reconstruction to the shared pipeline.
    const Vec3 n = group.plane.normal;
    const Vec3 axis = std::abs(n.x) < .8 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    const Vec3 u = normalized(cross(axis, n)), v = cross(n, u);
    const Vec3 origin = positions[group.edges.begin()->first];
    std::map<int, int> incoming, outgoing;
    std::set<int> used_vertices;
    std::vector<std::pair<int, int>> original_arcs;
    std::vector<UVArc> arcs;
    std::vector<UVVertex> chart_vertices;
    auto uv = [&](int index) {
      const Vec3 p = positions[index] - origin;
      return Vec3{dot(p, u), dot(p, v), 0};
    };
    double chart_scale = 1;
    for (const auto &[a, b] : group.edges) {
      if (++outgoing[a] != 1 || ++incoming[b] != 1)
        throw std::runtime_error("Native Boolean result has a non-manifold face junction");
      used_vertices.insert(a);
      used_vertices.insert(b);
      const Vec3 first = uv(a), last = uv(b);
      chart_scale = std::max({chart_scale, length(first), length(last)});
      Curve line;
      line.origin = first;
      line.u = last - first;
      arcs.push_back({Id(arcs.size() + 1), line, 0, 1, Id(a + 1), Id(b + 1)});
      original_arcs.emplace_back(a, b);
      neighbors[a].insert(b);
      neighbors[b].insert(a);
    }
    for (const int index : used_vertices) {
      const Vec3 p = uv(index);
      chart_vertices.push_back({Id(index + 1), {p.x, p.y}});
    }
    const double chart_tolerance = std::max(
        epsilon, 128 * std::numeric_limits<double>::epsilon() * chart_scale);
    const auto arrangement = build_uv_cycles(chart_vertices, arcs, chart_tolerance,
                                              64 * std::numeric_limits<double>::epsilon(),
                                              1000000);
    if (arrangement.status != UVArrangementStatus::Success)
      throw std::runtime_error(arrangement.message);
    size_t retained_arcs = 0;
    for (const auto &cycle : arrangement.cycles) {
      const bool forward = std::all_of(cycle.begin(), cycle.end(), [](UVArcUse use) {
        return !use.reversed;
      });
      const bool reverse = std::all_of(cycle.begin(), cycle.end(), [](UVArcUse use) {
        return use.reversed;
      });
      if (!forward && !reverse)
        throw std::runtime_error("Native Boolean boundary has an unresolved region junction");
      if (!forward)
        continue;
      std::vector<int> loop;
      for (const UVArcUse use : cycle)
        loop.push_back(original_arcs[size_t(use.arc - 1)].first);
      retained_arcs += loop.size();
      if (loop.size() < 3)
        throw std::runtime_error("Native Boolean result contains a degenerate boundary");
      boundary.loops.push_back(std::move(loop));
    }
    if (retained_arcs != arcs.size())
      throw std::runtime_error("Native Boolean boundary reconstruction lost source arcs");
    boundaries.push_back(std::move(boundary));
  }
  Model model;
  std::map<int, Id> vertices;
  std::map<std::pair<int, int>, Id> edges;
  auto append_loop = [&](const std::vector<int> &ring) {
    std::vector<Coedge> loop;
    for (size_t i = 0; i < ring.size(); ++i) {
      const int a = ring[i], b = ring[(i + 1) % ring.size()];
      for (const int index : {a, b})
        if (!vertices.contains(index)) {
          const Id id = model.next_id++;
          vertices[index] = id;
          model.vertices.push_back({id, positions[index]});
        }
      const auto key = std::minmax(a, b);
      if (!edges.contains(key)) {
        const Id cid = model.next_id++, eid = model.next_id++;
        model.curves.push_back({cid,
                                CurveKind::Line,
                                positions[key.first],
                                positions[key.second] - positions[key.first]});
        model.edges.push_back({eid, cid, {vertices[key.first], vertices[key.second]}, 0, 1});
        edges[key] = eid;
      }
      loop.push_back({edges[key], a > b});
    }
    return loop;
  };
  std::vector<Id> supports;
  std::vector<std::vector<std::vector<Coedge>>> request_boundaries;
  for (Boundary &boundary : boundaries) {
    for (auto &loop : boundary.loops) {
      bool changed = true;
      while (changed && loop.size() > 3) {
        changed = false;
        for (size_t i = 0; i < loop.size(); ++i) {
          const int current = loop[i];
          const Vec3 a = positions[loop[(i + loop.size() - 1) % loop.size()]],
                     p = positions[current], b = positions[loop[(i + 1) % loop.size()]];
          if (neighbors[current].size() == 2 &&
              length(cross(p - a, b - p)) <= epsilon * (length(p - a) + length(b - p)) &&
              dot(p - a, b - p) > 0)
          {
            loop.erase(loop.begin() + i);
            changed = true;
            break;
          }
        }
      }
    }
    Surface support;
    support.id = model.next_id++;
    support.kind = SurfaceKind::Plane;
    support.origin = boundary.plane.origin;
    const Vec3 axis = std::abs(boundary.plane.normal.x) < .8 ? Vec3{1,0,0} : Vec3{0,1,0};
    support.u = normalized(cross(axis,boundary.plane.normal));
    support.v = cross(boundary.plane.normal,support.u);
    model.surfaces.push_back(support);
    std::vector<std::vector<Coedge>> material_boundaries;
    for (const auto &loop : boundary.loops)
      material_boundaries.push_back(append_loop(loop));
    supports.push_back(support.id);
    request_boundaries.push_back(std::move(material_boundaries));
  }
  FaceRegionOptions options;
  options.store_parameter_curves = false;
  options.tolerance = std::max(epsilon,128*std::numeric_limits<double>::epsilon());
  std::vector<PlanarFaceRequest> requests;
  for (size_t i = 0; i < supports.size(); ++i)
    requests.push_back({supports[i],request_boundaries[i],options});
  std::string error;
  auto rebuilt = build_planar_regions_batch(model,requests,&error);
  if (!rebuilt) throw std::runtime_error(error);
  for (size_t i = 0; i < boundaries.size(); ++i) {
    if (const Id origin = boundaries[i].source) {
      for (size_t j = rebuilt->offsets[i]; j < rebuilt->offsets[i + 1]; ++j) {
        face_sources.emplace(rebuilt->faces[j], origin);
      }
    }
  }
  model = std::move(rebuilt->model);
  return model;
}

/* Plane cells can rebuild and renumber a face without retaining its ID. A regular
 * Boolean boundary lies on the original operand boundary. When one authored face
 * uniquely supplies an exact support, no other source can supply an open patch there. */
void trace_cell_face_sources(const Model &source,
                             const Model &result,
                             std::span<const Id> first,
                             std::span<const Id> second,
                             std::map<Id, Id> &face_sources)
{
  const auto periodic = boolean_partition_periodic_face_charts(source);
  if (!periodic) {
    return;
  }
  std::set<Id> operands(first.begin(), first.end());
  operands.insert(second.begin(), second.end());
  struct InputFace {
    Id id;
    const Surface *support;
  };
  std::vector<InputFace> planes, cylinders;
  std::set<Id> cylindrical_faces;
  const IdIndex<Face> charts(periodic->model.faces);
  const IdIndex<Surface> supports(periodic->model.surfaces);
  for (const auto &parent : periodic->parents) {
    if (!operands.contains(parent.source)) {
      continue;
    }
    const Surface *support = supports.at(charts.at(parent.face)->surface);
    if (support->kind == SurfaceKind::Plane) {
      planes.push_back({parent.source, support});
    }
    else if (support->kind == SurfaceKind::Cylinder) {
      cylinders.push_back({parent.source, support});
      cylindrical_faces.insert(parent.source);
    }
    else {
      return;
    }
  }
  const IdIndex<Surface> result_supports(result.surfaces);
  for (const Face &output : result.faces) {
    const Surface &support = *result_supports.at(output.surface);
    if (support.kind == SurfaceKind::Cylinder && cylindrical_faces.size() == 1) {
      for (const auto &[id, input] : cylinders) {
        if (support.origin == input->origin && support.u == input->u &&
            support.v == input->v && support.w == input->w)
        {
          face_sources.emplace(output.id, id);
          break;
        }
      }
    }
    if (support.kind != SurfaceKind::Plane) {
      continue;
    }
    Id origin = 0;
    for (const auto &[id, input] : planes) {
      const auto same_origin = detail::exact::line_plane_sign(
          *input, Curve{0, CurveKind::Line, support.origin}, 0);
      if (same_origin && *same_origin != 0) {
        continue;
      }
      const auto same_u = detail::exact::line_plane_sign(
          *input, Curve{0, CurveKind::Line, support.origin, support.u}, 1);
      const auto same_v = detail::exact::line_plane_sign(
          *input, Curve{0, CurveKind::Line, support.origin, support.v}, 1);
      if ((same_u && *same_u != 0) || (same_v && *same_v != 0)) {
        continue;
      }
      if (!same_origin || !same_u || !same_v || (origin && origin != id)) {
        origin = 0;
        break;
      }
      origin = id;
    }
    if (origin) {
      face_sources.emplace(output.id, origin);
    }
  }
}

class StageTimer {
  BooleanDiagnostics &diagnostics_;
  BooleanStage stage_;
  std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();

 public:
  StageTimer(BooleanDiagnostics &diagnostics, BooleanStage stage)
      : diagnostics_(diagnostics), stage_(stage)
  {
  }
  ~StageTimer()
  {
    diagnostics_.timings.push_back(
        {stage_,
         std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start_)
             .count()});
  }
};

/** Check the actual selected boundary, including sense, rather than repeatedly walking the
 * entire source from every selected face. A periodic seam can have two uses on one face. */
void check_closed_boundary(const Model &model,
                           std::span<const Id> ids,
                           BooleanStatus failure_status)
{
  struct Uses {
    int count = 0, sense = 0;
  };
  std::map<Id, Uses> uses;
  std::set<Id> unique;
  const IdIndex<Face> faces(model.faces);
  for (Id id : ids) {
    if (!faces.contains(id) || !unique.insert(id).second)
      throw BooleanFailure(failure_status, "Boolean boundary has a missing or repeated face");
    const Face *f = faces.at(id);
    auto loop = [&](const std::vector<Coedge> &boundary) {
      for (const Coedge &use : boundary) {
        Uses &entry = uses[use.edge];
        ++entry.count;
        entry.sense += f->orientation * (use.reversed ? -1 : 1);
      }
    };
    loop(f->outer);
    for (const auto &hole : f->holes)
      loop(hole);
  }
  for (const auto &[id, entry] : uses) {
    if (entry.count != 2 || entry.sense != 0)
      throw BooleanFailure(failure_status,
                           "Boolean boundary must be complete, closed and consistently oriented");
  }
}

std::optional<Surface> recover_linear_face_plane(const Face &face,
                                                  const Surface &support,
                                                  const IdIndex<Edge> &edges,
                                                  const IdIndex<Curve> &curves)
{
  using detail::exact::line_plane_sign;
  const auto lies_on_plane = [](const Curve *line, const Surface &plane) {
    return line_plane_sign(plane, *line, 0) == 0 && line_plane_sign(plane, *line, 1) == 0;
  };
  std::vector<const Curve *> boundary;
  const auto collect = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      const Curve *curve = curves.at(edges.at(use.edge)->curve);
      if (use.parameter_curve || curve->kind != CurveKind::Line) {
        return false;
      }
      boundary.push_back(curve);
    }
    return true;
  };
  if (!collect(face.outer) || !std::all_of(face.holes.begin(), face.holes.end(), collect) ||
      std::all_of(boundary.begin(), boundary.end(),
                  [&](const Curve *line) { return lies_on_plane(line, support); }))
  {
    return {};
  }

  // A normalized frame can lose exact incidence with the straight lines that
  // define a face. Reconstruct its plane from the original line coefficients.
  // Power-of-two scaling keeps the chart close to unit scale without rotating it.
  const auto scaled = [](Vec3 direction) {
    int exponent = 0;
    std::frexp(std::max({std::abs(direction.x), std::abs(direction.y), std::abs(direction.z)}),
               &exponent);
    return Vec3{std::ldexp(direction.x, -exponent),
                std::ldexp(direction.y, -exponent),
                std::ldexp(direction.z, -exponent)};
  };
  Surface plane = support;
  plane.origin = boundary.front()->origin;
  plane.u = scaled(boundary.front()->u);
  double best = 0;
  for (const Curve *line : boundary) {
    const Vec3 direction = scaled(line->u);
    const double separation = length(cross(plane.u, direction));
    if (separation > best) {
      best = separation;
      plane.v = direction;
    }
  }
  const double orientation = dot(cross(plane.u, plane.v), cross(support.u, support.v));
  if (!(best > 0) || !std::isfinite(orientation) || orientation == 0 ||
      !std::all_of(boundary.begin(), boundary.end(),
                   [&](const Curve *line) { return lies_on_plane(line, plane); }))
  {
    return {};
  }
  if (orientation < 0) {
    plane.v = plane.v * -1;
  }
  return plane;
}

SurfaceDomain prepare_spherical_face(const Face &original,
                                     const Surface &support,
                                     Face &destination,
                                     Model &prepared,
                                     const IdIndex<Edge> &edges,
                                     const IdIndex<Curve> &curves,
                                     std::map<std::pair<Id, int>, Id> &chart_ids,
                                     size_t &work)
{
  std::string error;
  Face mapped = original;
  if (const auto domain = complete_spherical_trim_maps(mapped, support, edges, curves, work, &error)) {
    destination = std::move(mapped);
    return *domain;
  }
  const auto has_maps = [](const std::vector<Coedge> &loop) {
    return std::any_of(loop.begin(), loop.end(), [](const Coedge &use) {
      return bool(use.parameter_curve);
    });
  };
  if (has_maps(original.outer) || std::any_of(original.holes.begin(), original.holes.end(), has_maps)) {
    throw BooleanFailure(BooleanStatus::Unsupported, error);
  }
  // A cyclic change of axes moves the poles while preserving the exact
  // surface, its orientation, and the spatial edges shared by other faces.
  Surface chart = support;
  for (int rotation = 1; rotation <= 2 && work; ++rotation) {
    const Vec3 previous_u = chart.u;
    chart.u = chart.v;
    chart.v = chart.w;
    chart.w = previous_u;
    mapped = original;
    const auto domain = complete_spherical_trim_maps(mapped, chart, edges, curves, work, nullptr);
    if (!domain) {
      continue;
    }
    auto [entry, inserted] = chart_ids.try_emplace({support.id, rotation}, 0);
    if (inserted) {
      if (prepared.next_id == std::numeric_limits<Id>::max()) {
        throw BooleanFailure(BooleanStatus::Failed, "Spherical chart ran out of native IDs");
      }
      chart.id = prepared.next_id++;
      prepared.surfaces.push_back(chart);
      entry->second = chart.id;
    }
    mapped.surface = entry->second;
    destination = std::move(mapped);
    return *domain;
  }
  throw BooleanFailure(BooleanStatus::Unsupported, error);
}
}  // namespace

const char *boolean_status_name(BooleanStatus status)
{
  switch (status) {
    case BooleanStatus::Success:
      return "success";
    case BooleanStatus::Empty:
      return "empty";
    case BooleanStatus::Unsupported:
      return "unsupported";
    case BooleanStatus::InvalidInput:
      return "invalid_input";
    case BooleanStatus::NumericalUncertainty:
      return "numerical_uncertainty";
    case BooleanStatus::Failed:
      return "failed";
  }
  return "unknown";
}
const char *boolean_path_name(BooleanPath path)
{
  switch (path) {
    case BooleanPath::None:
      return "none";
    case BooleanPath::EmptyOperand:
      return "empty_operand";
    case BooleanPath::Planar:
      return "planar";
    case BooleanPath::CurvedPlanar:
      return "curved_planar";
    case BooleanPath::PlanarRegions:
      return "planar_regions";
    case BooleanPath::AnalyticRegions:
      return "analytic_regions";
    case BooleanPath::SMLib:
      return "smlib";
  }
  return "unknown";
}
const char *boolean_stage_name(BooleanStage stage)
{
  switch (stage) {
    case BooleanStage::InputValidation:
      return "input_validation";
    case BooleanStage::OperandValidation:
      return "operand_validation";
    case BooleanStage::Preparation:
      return "preparation";
    case BooleanStage::CurvedPlanarSolve:
      return "curved_planar_solve";
    case BooleanStage::AnalyticSolve:
      return "analytic_solve";
    case BooleanStage::PartitionClassification:
      return "partition_classification";
    case BooleanStage::Reconstruction:
      return "reconstruction";
    case BooleanStage::OutputValidation:
      return "output_validation";
  }
  return "unknown";
}

static BooleanResult solve_boolean_bodies(
    const Model &source,
    std::span<const Id> first,
    std::span<const Id> second,
    BooleanOperation operation,
    std::shared_ptr<const detail::PreparedAnalyticRegions> *split_regions,
    bool preserve_source_faces,
    [[maybe_unused]] BooleanBackend backend)
{
  const detail::ScopedParameterCurveProofs parameter_proofs;
  BooleanResult result;
  auto &diagnostics = result.diagnostics;
  diagnostics.first_face_count = first.size();
  diagnostics.second_face_count = second.size();
  diagnostics.timings.reserve(6);
  try {
    std::optional<detail::ScopedSourceValidation> verified_source;
    {
      StageTimer timer(diagnostics, BooleanStage::InputValidation);
      if (operation != BooleanOperation::Union && operation != BooleanOperation::Subtract &&
          operation != BooleanOperation::Intersect)
        throw BooleanFailure(BooleanStatus::InvalidInput, "Unknown native Boolean operation");
      std::string error;
      verified_source.emplace(source, &error);
      if (!verified_source->valid())
        throw BooleanFailure(BooleanStatus::InvalidInput, error);
    }
    {
      StageTimer timer(diagnostics, BooleanStage::OperandValidation);
      check_closed_boundary(source, first, BooleanStatus::InvalidInput);
      check_closed_boundary(source, second, BooleanStatus::InvalidInput);
    }
    const auto has_parameters = [](const std::vector<Coedge> &loop) {
      return std::any_of(loop.begin(), loop.end(), [](const Coedge &use) {
        return bool(use.parameter_curve);
      });
    };
    const IdIndex<Edge> source_edges(source.edges);
    const IdIndex<Curve> source_curves(source.curves);
    const auto spline_border = [&](const std::vector<Coedge> &loop) {
      return std::any_of(loop.begin(), loop.end(), [&](const Coedge &use) {
        return source_curves.at(source_edges.at(use.edge)->curve)->kind == CurveKind::BSpline;
      });
    };
    bool trimmed_solver = false;
    bool has_spline_support = false;
    bool has_sphere = false;
    bool needs_periodic_charts = false;
    bool has_cones = false;
    std::map<Id, RuledConicChart> conic_walls;
    const std::array groups{first, second};
    for (size_t operand = 0; operand < groups.size(); ++operand) {
      for (Id id : groups[operand]) {
        const Face &f = *face(source, id);
        const Surface &s = *surface(source, f.surface);
        has_spline_support |= s.kind == SurfaceKind::BSpline;
        has_sphere |= s.kind == SurfaceKind::Sphere;
        const auto requires_maps = [&](const auto &loop) {
          return has_parameters(loop) || spline_border(loop);
        };
        trimmed_solver |= s.kind == SurfaceKind::BSpline || s.kind == SurfaceKind::Sphere ||
                          has_spline_wall_chart(s, source_curves) ||
                          requires_maps(f.outer) ||
                          std::any_of(f.holes.begin(), f.holes.end(), requires_maps);
        has_cones |= s.kind == SurfaceKind::Cone;
        needs_periodic_charts |= s.kind == SurfaceKind::Cylinder || s.kind == SurfaceKind::Extrusion ||
                                 s.kind == SurfaceKind::Cone;
        if (auto chart = conic_ruled_chart(s, source_curves)) {
          has_cones |= chart->support.kind == SurfaceKind::Cone;
          needs_periodic_charts = true;
          conic_walls.emplace(id, std::move(*chart));
        }
      }
    }
    if (!trimmed_solver) {
      for (const Surface &s : source.surfaces) {
        if (s.kind == SurfaceKind::BSpline) {
          throw BooleanFailure(BooleanStatus::Unsupported,
                               "Stored B-spline surfaces require the general trimmed-face solver");
        }
      }
      for (const Curve &c : source.curves)
        if (c.kind == CurveKind::BSpline)
          throw BooleanFailure(BooleanStatus::Unsupported,
                               "Stored B-spline curves require the general trimmed-face solver");
      for (const Face &f : source.faces) {
        if (has_parameters(f.outer) || std::any_of(f.holes.begin(), f.holes.end(), has_parameters))
          throw BooleanFailure(BooleanStatus::Unsupported,
                               "Stored face parameter curves require the general trimmed-face solver");
      }
    }
    std::optional<Model> output;
    std::map<Id, Id> region_sources, prepared_face_sources;
    bool preserved_face_ids = false;
    std::string error;
    if (first.empty() || second.empty()) {
      diagnostics.path = BooleanPath::EmptyOperand;
      StageTimer timer(diagnostics, BooleanStage::Reconstruction);
      if (operation == BooleanOperation::Intersect ||
          (operation == BooleanOperation::Subtract && first.empty()))
        output = Model{};
      else {
        const auto remaining = first.empty() ? second : first;
        if (trimmed_solver || preserve_source_faces) {
          if (auto assembled = assemble_native_faces(source,remaining,true,&error)) {
            output = std::move(assembled->model);
            preserved_face_ids = true;
          }
        }
        else {
          Model piece = source;
          piece.faces.clear();
          for (Id id : remaining) {
            piece.faces.push_back(*face(source, id));
            piece.faces.back().group = 0;
          }
          output = boolean_sew_faces(std::span<const Model>(&piece, 1), 0, true, &error);
        }
      }
    }
    else if (identical_operand_boundaries(source, first, second)) {
      diagnostics.path = BooleanPath::AnalyticRegions;
      StageTimer timer(diagnostics, BooleanStage::Reconstruction);
      if (operation == BooleanOperation::Subtract) {
        output = Model{};
      }
      else if (auto assembled = assemble_native_faces(source, first, true, &error)) {
        output = std::move(assembled->model);
        preserved_face_ids = true;
      }
    }
    else if (has_sphere &&
             (output = detail::boolean_aligned_rounded_boxes(source, first, second, operation)))
    {
      diagnostics.path = BooleanPath::AnalyticRegions;
      preserved_face_ids = true;
    }
    else if (trimmed_solver) {
#ifdef WITH_SOLID_SMLIB
      if (backend == BooleanBackend::Automatic && !split_regions && !needs_periodic_charts &&
          !has_cones)
      {
        if (auto accelerated = detail::try_smlib_boolean(
                source, first, second, operation, preserve_source_faces, diagnostics))
        {
          return std::move(*accelerated);
        }
      }
#endif
      diagnostics.path = BooleanPath::AnalyticRegions;
      std::array<std::vector<AnalyticFaceRegion>,2> regions;
      std::array<size_t, 2> spline_faces{};
      size_t trim_controls = 0;
      std::optional<Model> prepared;
      {
        StageTimer timer(diagnostics, BooleanStage::Preparation);
        std::array<std::vector<Id>, 2> chart_faces;
        if (!conic_walls.empty()) {
          prepared = source;
          for (auto &[id, chart] : conic_walls) {
            if (prepared->next_id == std::numeric_limits<Id>::max()) {
              throw BooleanFailure(BooleanStatus::Failed, "Ruled chart exhausted native identities");
            }
            const Face &original = *face(source, id);
            Face &destination = prepared->faces[&original - source.faces.data()];
            Surface &support = chart.support;
            support.id = prepared->next_id++;
            destination.surface = support.id;
            for (Coedge &use : destination.outer) {
              if (!use.parameter_curve || (chart.axial_scale == 1. && !chart.reverse_angle)) {
                continue;
              }
              auto mapped = remap_conic_wall_parameter(*use.parameter_curve, chart);
              if (!mapped) {
                throw BooleanFailure(BooleanStatus::Unsupported,
                                     "Saved ruled conic chart cannot be remapped exactly");
              }
              use.parameter_curve = std::make_shared<const Curve>(std::move(*mapped));
            }
            if (chart.swap_rims) {
              // Rotate the cyclic boundary to start at its wider rim.
              std::rotate(destination.outer.begin(),
                          destination.outer.begin() + 2,
                          destination.outer.end());
            }
            prepared->surfaces.push_back(std::move(support));
          }
        }
        if (needs_periodic_charts) {
          std::map<Id, size_t> selected_faces;
          for (size_t i = 0; i < groups.size(); ++i) {
            for (Id id : groups[i]) {
              if (!selected_faces.emplace(id, i).second) {
                throw BooleanFailure(BooleanStatus::InvalidInput, "Boolean operands must be disjoint face groups");
              }
            }
          }
          auto periodic = boolean_partition_periodic_face_charts(
              prepared ? *prepared : source, &error, true);
          if (!periodic) {
            throw BooleanFailure(BooleanStatus::Unsupported, error);
          }
          for (const auto &parent : periodic->parents) {
            if (const auto owner = selected_faces.find(parent.source); owner != selected_faces.end()) {
              chart_faces[owner->second].push_back(parent.face);
              prepared_face_sources.emplace(parent.face, parent.source);
            }
          }
          prepared = std::move(periodic->model);
        }
        else {
          for (size_t i = 0; i < groups.size(); ++i) {
            chart_faces[i].assign(groups[i].begin(), groups[i].end());
          }
        }
        if (has_cones) {
          std::map<Id, size_t> owners;
          for (size_t i = 0; i < chart_faces.size(); ++i) {
            for (Id id : chart_faces[i]) {
              owners.emplace(id, i);
            }
          }
          if (auto refined = detail::partition_separated_cone_tips(
                  prepared ? *prepared : source, owners, prepared_face_sources))
          {
            prepared = std::move(refined);
            chart_faces = {};
            for (const auto &[id, operand] : owners) {
              chart_faces[operand].push_back(id);
            }
          }
        }
        const Model &charts = prepared ? *prepared : source;
        const IdIndex<Edge> edges(charts.edges);
        const IdIndex<Curve> curves(charts.curves);
        std::map<std::pair<Id, int>, Id> sphere_charts;
        size_t spherical_fit_work = 1048576;
        size_t conical_fit_work = 1048576;
        size_t cylinder_map_visits = 0;
        std::set<Id> rational_rims;
        for (size_t i = 0; i < chart_faces.size(); ++i) {
          for (Id id : chart_faces[i]) {
            const Face &f = *face(charts, id);
            const Surface &s = *surface(charts, f.surface);
            if (s.kind == SurfaceKind::Plane) {
              if (auto plane = recover_linear_face_plane(f, s, edges, curves)) {
                if (!prepared) {
                  prepared = source;
                }
                if (prepared->next_id == std::numeric_limits<Id>::max()) {
                  throw BooleanFailure(BooleanStatus::Failed, "Planar chart ran out of native IDs");
                }
                Face &destination = prepared->faces[&f - charts.faces.data()];
                plane->id = prepared->next_id++;
                destination.surface = plane->id;
                prepared->surfaces.push_back(*plane);
              }
              regions[i].push_back({id,std::nullopt});
              continue;
            }
            if (s.kind == SurfaceKind::Cylinder) {
              Face &destination = prepared->faces[&f - charts.faces.data()];
              regions[i].push_back(
                  {id, detail::prepare_cylinder_trim_chart(*prepared, destination, cylinder_map_visits)});
              continue;
            }
            if (s.kind == SurfaceKind::Sphere) {
              auto domain = spherical_trim_domain(f, edges);
              if (!domain) {
                if (!prepared) {
                  prepared = source;
                }
                Face &destination = prepared->faces[&f - charts.faces.data()];
                domain = prepare_spherical_face(
                    f, s, destination, *prepared, edges, curves, sphere_charts, spherical_fit_work);
              }
              regions[i].push_back({id, *domain});
              continue;
            }
            if (s.kind == SurfaceKind::Cone) {
              if (detail::conical_tip_domain(charts, f)) {
                regions[i].push_back({id, std::nullopt});
                continue;
              }
              auto domain = conical_trim_domain(f, edges);
              if (!domain) {
                if (!prepared) {
                  prepared = source;
                }
                Face &destination = prepared->faces[&f - charts.faces.data()];
                domain = complete_conical_trim_maps(
                    destination, s, edges, curves, conical_fit_work, &error);
                if (!domain) {
                  throw BooleanFailure(BooleanStatus::Unsupported, error);
                }
              }
              regions[i].push_back({id, *domain});
              continue;
            }
            if (has_spline_wall_chart(s, curves)) {
              if (!prepared) {
                prepared = source;
              }
              Face &destination = prepared->faces[&f - charts.faces.data()];
              const auto domain = prepare_wall_spline_chart(
                  *prepared, destination, s, edges, curves, error);
              if (!domain) {
                throw BooleanFailure(BooleanStatus::Unsupported, error);
              }
              for (const Coedge &use : destination.outer) {
                if (curves.at(edges.at(use.edge)->curve)->kind == CurveKind::RationalQuadratic) {
                  rational_rims.insert(use.edge);
                }
              }
              regions[i].push_back({id, *domain});
              continue;
            }
            if (s.kind != SurfaceKind::BSpline)
              throw BooleanFailure(BooleanStatus::Unsupported,
                                   "Native trimmed Boolean requires Plane, Cylinder, Cone, Sphere or B-spline faces");
            const auto domain = spline_domain(*s.spline,&error);
            if (!domain)
              throw BooleanFailure(BooleanStatus::InvalidInput,error);
            const auto &[u,v] = *domain;
            regions[i].push_back({id,SurfaceDomain{{u.min,v.min},{u.max,v.max}}});
            ++spline_faces[i];
            detail::count_operand_spline_trim_controls(f, trim_controls);
          }
        }
        if (!rational_rims.empty()) {
          prepare_rational_wall_rims(*prepared, rational_rims, curves);
        }
      }
      StageTimer timer(diagnostics, BooleanStage::AnalyticSolve);
      AnalyticFaceGroupBooleanOptions options;
      const std::array face_counts{regions[0].size(), regions[1].size()};
      detail::scale_operand_pair_work(
          options.collection, face_counts, spline_faces, trim_controls, has_spline_support);
      const size_t face_count = face_counts[0] + face_counts[1];
      if (has_spline_support && face_count <= 4096) {
        const auto border_bounds = [&](std::span<const Id> operand)
            -> std::optional<SurfaceBounds> {
          const double infinity = std::numeric_limits<double>::infinity();
          SurfaceBounds cover{{infinity, infinity, infinity}, {-infinity, -infinity, -infinity}};
          std::set<Id> visited;
          const auto add_loop = [&](const std::vector<Coedge> &loop) {
            for (const Coedge &use : loop) {
              if (!visited.insert(use.edge).second) {
                continue;
              }
              if (visited.size() > 16384) {
                return false;
              }
              const Edge &trim = *source_edges.at(use.edge);
              const auto box = bound_curve(*source_curves.at(trim.curve), trim.start, trim.end);
              if (!box) {
                return false;
              }
              for (int axis = 0; axis < 3; ++axis) {
                cover.min[axis] = std::min(cover.min[axis], box->min[axis]);
                cover.max[axis] = std::max(cover.max[axis], box->max[axis]);
              }
            }
            return true;
          };
          for (const Id id : operand) {
            const Face &boundary = *face(source, id);
            if (!add_loop(boundary.outer) || !std::ranges::all_of(boundary.holes, add_loop)) {
              return {};
            }
          }
          return visited.empty() ? std::nullopt : std::optional(cover);
        };
        const auto a = border_bounds(first), b = border_bounds(second);
        const auto encloses = [](const SurfaceBounds &outer, const SurfaceBounds &inner) {
          for (int axis = 0; axis < 3; ++axis) {
            if (!(outer.min[axis] < inner.min[axis] && inner.max[axis] < outer.max[axis])) {
              return false;
            }
          }
          return true;
        };
        // Border boxes choose the search order. Every accepted separation
        // still needs a proof against the complete finite surfaces.
        options.collection.discovery.prefer_finite_separation =
            a && b && (encloses(*a, *b) || encloses(*b, *a));
      }
      if (auto solved = detail::boolean_analytic_face_groups_reusing_regions(
              prepared ? *prepared : source, regions[0], regions[1], operation, options, &error,
              split_regions))
      {
        for (const BooleanFaceSource &entry : solved->face_sources) {
          region_sources.emplace(entry.face, entry.source);
        }
        output = std::move(solved->model);
      }
    }
    else {
      std::vector<Region> a, b, all;
      double epsilon = 0;
      bool first_planar, second_planar;
      {
        StageTimer timer(diagnostics, BooleanStage::Preparation);
        auto planar_linear = [&](std::span<const Id> ids) {
          for (Id id : ids) {
            const Face &f = *face(source, id);
            if (surface(source, f.surface)->kind != SurfaceKind::Plane)
              return false;
            auto linear = [&](const std::vector<Coedge> &loop) {
              return std::all_of(loop.begin(), loop.end(), [&](Coedge use) {
                return curve(source, edge(source, use.edge)->curve)->kind == CurveKind::Line;
              });
            };
            if (!linear(f.outer) || !std::all_of(f.holes.begin(), f.holes.end(), linear))
              return false;
          }
          return true;
        };
        first_planar = planar_linear(first);
        second_planar = planar_linear(second);
        if (!first_planar && !second_planar)
          diagnostics.path = BooleanPath::AnalyticRegions;
        else if (first_planar && second_planar) {
          diagnostics.path = BooleanPath::Planar;
          a = read_body(source, first, 0);
          b = read_body(source, second, 1);
          all = a;
          all.insert(all.end(), b.begin(), b.end());
          double scale = 1;
          for (const Region &face : all)
            for (const Ring &ring : face.rings)
              for (Vec3 p : ring)
                scale = std::max(scale, length(p));
          epsilon = 256 * std::numeric_limits<double>::epsilon() * scale;
        }
        else
          diagnostics.path = BooleanPath::CurvedPlanar;
      }
      const auto solve_analytic = [&](std::string &message) {
        StageTimer timer(diagnostics, BooleanStage::AnalyticSolve);
        if (auto solved = boolean_editor_analytic_bodies(source, first, second, operation, &message))
        {
          for (const BooleanFaceSource &entry : solved->face_sources) {
            region_sources.emplace(entry.face, entry.source);
          }
          output = std::move(solved->model);
          diagnostics.path = BooleanPath::AnalyticRegions;
        }
      };
      if (diagnostics.path == BooleanPath::AnalyticRegions) {
        solve_analytic(error);
      }
      else if (diagnostics.path == BooleanPath::CurvedPlanar) {
        /* Use the region solver when appearance needs the original cutter face boundaries.
         * The cell solver temporarily extends cutter faces to infinite planes. */
        if (preserve_source_faces) {
          solve_analytic(error);
        }
        if (!output) {
          StageTimer timer(diagnostics, BooleanStage::CurvedPlanarSolve);
          if (second_planar) {
            output = boolean_with_planar_cutter(source, first, second, operation, &error);
          }
          else if (operation == BooleanOperation::Subtract) {
            output = boolean_planar_minus_body(source, first, second, &error);
          }
          else {
            output = boolean_with_planar_cutter(source, second, first, operation, &error);
          }
          if (output && preserve_source_faces) {
            trace_cell_face_sources(source, *output, first, second, region_sources);
          }
        }
        if (!output && !preserve_source_faces) {
          std::string alternative_error;
          solve_analytic(alternative_error);
        }
      }
      else {
        std::vector<Patch> patches;
        {
          StageTimer timer(diagnostics, BooleanStage::PartitionClassification);
          const auto native = boolean_planar_face_groups(source,first,second,operation,{},&error);
          if (native) {
            for (const BooleanFaceSource &entry : native->face_sources) {
              region_sources.emplace(entry.face, entry.source);
            }
            output = native->model;
            // Input gates above exclude stored parameter curves. In this
            // straight-border planar editor adapter, output maps are derived
            // affine projections and can be reconstructed from unchanged native
            // lines/planes. Keep the rich internal operation's maps untouched.
            for (Face &f : output->faces) {
              auto clear_derived = [](auto &loop) {
                for (auto &use : loop) use.parameter_curve.reset();
              };
              clear_derived(f.outer);
              for (auto &hole : f.holes) clear_derived(hole);
            }
            diagnostics.path = BooleanPath::PlanarRegions;
          }
          else {
            error.clear();
            patches = partition(all, a, b, operation, epsilon);
          }
        }
        {
          StageTimer timer(diagnostics, BooleanStage::Reconstruction);
          if (!output) {
            output = assemble(patches, epsilon, preserve_source_faces, region_sources);
          }
        }
      }
    }
    if (!output && needs_periodic_charts && diagnostics.path == BooleanPath::AnalyticRegions) {
      StageTimer timer(diagnostics, BooleanStage::Reconstruction);
      output = boolean_straight_sweeps(source, first, second, operation);
    }
    if (!output)
      throw BooleanFailure(BooleanStatus::Failed,
                           error.empty() ? "Native Boolean failed without a result" : error);
    {
      StageTimer timer(diagnostics, BooleanStage::OutputValidation);
      const bool has_fitted_trims = std::any_of(output->curves.begin(), output->curves.end(), [](const Curve &c) {
        return c.kind == CurveKind::BSpline;
      });
      const bool has_parameter_trims = std::any_of(
          output->faces.begin(), output->faces.end(), [&](const Face &f) {
            return has_parameters(f.outer) || std::any_of(f.holes.begin(), f.holes.end(), has_parameters);
          });
      const bool source_validation = trimmed_solver || has_fitted_trims || has_parameter_trims;
      if (!(source_validation ? validate_source(*output, &error) : validate(*output, &error)))
        throw BooleanFailure(BooleanStatus::Failed, error);
      std::vector<Id> ids;
      ids.reserve(output->faces.size());
      for (const Face &f : output->faces)
        ids.push_back(f.id);
      check_closed_boundary(*output, ids, BooleanStatus::Failed);
      if (ids.empty() && (!output->vertices.empty() || !output->edges.empty() ||
                          !output->curves.empty() || !output->surfaces.empty()))
        throw BooleanFailure(
            BooleanStatus::Failed,
            "Native Boolean returned unattached geometry instead of an empty body");
      if (ids.empty() && operation == BooleanOperation::Union &&
          (!first.empty() || !second.empty()))
        throw BooleanFailure(BooleanStatus::Failed,
                             "Native Boolean Union discarded every nonempty input boundary");
    }
    if (trimmed_solver || preserved_face_ids || !region_sources.empty()) {
      const IdIndex<Face> input_faces(source.faces);
      result.face_sources.reserve(output->faces.size());
      for (const Face &face : output->faces) {
        Id origin = face.id;
        if (const auto region = region_sources.find(origin); region != region_sources.end()) {
          origin = region->second;
        }
        else if (!trimmed_solver && !preserved_face_ids) {
          continue;
        }
        if (const auto chart = prepared_face_sources.find(origin);
            chart != prepared_face_sources.end())
        {
          origin = chart->second;
        }
        if (input_faces.contains(origin)) {
          result.face_sources.push_back({face.id, origin});
        }
      }
    }
    diagnostics.result_face_count = output->faces.size();
    result.status = output->faces.empty() ? BooleanStatus::Empty : BooleanStatus::Success;
    result.model = std::move(output);
  }
  catch (const BooleanFailure &failure) {
    result.status = failure.status;
    result.message = failure.what();
  }
  catch (const std::exception &failure) {
    result.status = BooleanStatus::Failed;
    result.message = failure.what();
  }
  return result;
}

static BooleanResult project_boolean_result(BooleanResult result,
                                            const AffineSourceFrame &frame,
                                            const Model &source,
                                            const double preparation)
{
  const auto started = std::chrono::steady_clock::now();
  result.diagnostics.source_frame_steps = frame.transforms.size();
  if (result.succeeded()) {
    std::string error;
    try {
      auto mapped = apply_affine_source(*result.model, frame.transforms, &error);
      if (!mapped) {
        throw std::runtime_error(error);
      }
      // Projection allocates new control nets. A retained source edge or
      // support should still share its original immutable geometry when
      // the round trip gives exactly the same native coefficients.
      const IdIndex<Curve> source_curves(source.curves);
      for (Curve &curve : mapped->curves) {
        if (!curve.spline || !source_curves.contains(curve.id)) {
          continue;
        }
        const auto &original = source_curves.at(curve.id)->spline;
        const auto &projected = *curve.spline;
        if (original && original->degree == projected.degree &&
            original->knots == projected.knots && original->poles == projected.poles &&
            original->weights == projected.weights)
        {
          curve.spline = original;
        }
      }
      const IdIndex<Surface> source_supports(source.surfaces);
      for (Surface &support : mapped->surfaces) {
        if (!support.spline || !source_supports.contains(support.id)) {
          continue;
        }
        const auto &original = source_supports.at(support.id)->spline;
        const auto &projected = *support.spline;
        if (original && original->u_degree == projected.u_degree &&
            original->v_degree == projected.v_degree && original->u_count == projected.u_count &&
            original->v_count == projected.v_count && original->u_knots == projected.u_knots &&
            original->v_knots == projected.v_knots && original->poles == projected.poles &&
            original->weights == projected.weights)
        {
          support.spline = original;
        }
      }
      std::vector<Id> ids;
      ids.reserve(mapped->faces.size());
      for (const Face &face : mapped->faces) {
        ids.push_back(face.id);
      }
      check_closed_boundary(*mapped, ids, BooleanStatus::Failed);
      result.model = std::move(*mapped);
    }
    catch (const std::exception &failure) {
      result.status = BooleanStatus::Failed;
      result.model.reset();
      result.face_sources.clear();
      result.message = "Native common-frame result: " + std::string(failure.what());
      result.diagnostics.result_face_count = 0;
    }
  }
  result.diagnostics.source_frame_milliseconds = preparation +
                                                 std::chrono::duration<double, std::milli>(
                                                     std::chrono::steady_clock::now() - started)
                                                     .count();
  return result;
}

BooleanResult boolean_bodies_result(const Model &source,
                                    std::span<const Id> first,
                                    std::span<const Id> second,
                                    BooleanOperation operation,
                                    bool preserve_source_faces)
{
  return boolean_bodies_result(
      source, first, second, operation, preserve_source_faces, BooleanBackend::Native);
}

BooleanResult boolean_bodies_result(const Model &source,
                                    std::span<const Id> first,
                                    std::span<const Id> second,
                                    BooleanOperation operation,
                                    bool preserve_source_faces,
                                    BooleanBackend backend)
{
  const detail::ScopedParameterCurveProofs parameter_proofs;
  const auto started = std::chrono::steady_clock::now();
  const auto run_in_frame = [&](const AffineSourceFrame &frame) {
    const double preparation = std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - started)
                                   .count();
    return project_boolean_result(
        solve_boolean_bodies(
            frame.model, first, second, operation, nullptr, preserve_source_faces, backend),
        frame,
        source,
        preparation);
  };
  if (const auto authored = recover_affine_source(source)) {
    return run_in_frame(*authored);
  }
  bool prefer_centered = false;
  const auto centered = detail::center_spline_boolean_operands(
      source, first, second, prefer_centered);
  if (centered && prefer_centered) {
    auto result = run_in_frame(*centered);
    if (result.succeeded()) {
      return result;
    }
  }
  auto result = solve_boolean_bodies(
      source, first, second, operation, nullptr, preserve_source_faces, backend);
  if (!result.succeeded() && centered && !prefer_centered) {
    auto retry = run_in_frame(*centered);
    if (retry.succeeded()) {
      return retry;
    }
  }
  return result;
}

std::array<BooleanResult, 2> split_closed_bodies_results(const Model &source,
                                                         std::span<const Id> first,
                                                         std::span<const Id> second,
                                                         bool preserve_source_faces)
{
  return split_closed_bodies_results(
      source, first, second, preserve_source_faces, BooleanBackend::Native);
}

std::array<BooleanResult, 2> split_closed_bodies_results(const Model &source,
                                                         std::span<const Id> first,
                                                         std::span<const Id> second,
                                                         bool preserve_source_faces,
                                                         [[maybe_unused]] BooleanBackend backend)
{
  const detail::ScopedParameterCurveProofs parameter_proofs;
  const auto started = std::chrono::steady_clock::now();
  const auto solve_pair = [&](const Model &working, const AffineSourceFrame *frame) {
    const double preparation = std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - started)
                                   .count();
#ifdef WITH_SOLID_SMLIB
    if (backend == BooleanBackend::Automatic) {
      if (auto accelerated = detail::try_smlib_split(working, first, second)) {
        if (frame) {
          for (BooleanResult &piece : *accelerated) {
            piece = project_boolean_result(std::move(piece), *frame, source, preparation);
          }
        }
        if ((*accelerated)[0].succeeded() && (*accelerated)[1].succeeded()) {
          return std::move(*accelerated);
        }
      }
    }
#endif
    std::shared_ptr<const detail::PreparedAnalyticRegions> regions;
    const auto run = [&](BooleanOperation operation) {
      auto result = solve_boolean_bodies(
          working, first, second, operation, &regions, preserve_source_faces, BooleanBackend::Native);
      return frame ? project_boolean_result(std::move(result), *frame, source, preparation) :
                     std::move(result);
    };
    std::array<BooleanResult, 2> pieces;
    pieces[0] = run(BooleanOperation::Subtract);
    if (pieces[0].succeeded()) {
      pieces[1] = run(BooleanOperation::Intersect);
    }
    return pieces;
  };
  if (const auto authored = recover_affine_source(source)) {
    return solve_pair(authored->model, &*authored);
  }
  bool prefer_centered = false;
  const auto centered = detail::center_spline_boolean_operands(
      source, first, second, prefer_centered);
  if (centered && prefer_centered) {
    auto pieces = solve_pair(centered->model, &*centered);
    if (pieces[0].succeeded() && pieces[1].succeeded()) {
      return pieces;
    }
  }
  auto pieces = solve_pair(source, nullptr);
  if ((!pieces[0].succeeded() || !pieces[1].succeeded()) && centered && !prefer_centered) {
    auto retry = solve_pair(centered->model, &*centered);
    if (retry[0].succeeded() && retry[1].succeeded()) {
      return retry;
    }
  }
  return pieces;
}

bool has_smlib_boolean()
{
#ifdef WITH_SOLID_SMLIB
  return true;
#else
  return false;
#endif
}

std::optional<Model> boolean_bodies(const Model &source,
                                    std::span<const Id> first,
                                    std::span<const Id> second,
                                    BooleanOperation operation,
                                    std::string *error)
{
  BooleanResult result = boolean_bodies_result(source, first, second, operation);
  if (error)
    *error = result.message;
  return std::move(result.model);
}
}  // namespace blender::solid
