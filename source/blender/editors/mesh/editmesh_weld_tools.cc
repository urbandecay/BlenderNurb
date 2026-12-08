/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <memory>
#include <optional>

#include "BLI_disjoint_set.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.h"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_editmesh.hh"
#include "BKE_report.hh"

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"

#include "ED_mesh.hh"
#include "ED_screen.hh"
#include "MEM_guardedalloc.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

using OwnedTree = std::unique_ptr<BVHTree, decltype(&BLI_bvhtree_free)>;

enum EdgeMode {
  Endpoints = 1 << 0,
  Junctions = 1 << 1,
  Dot = 1 << 2,
  Heavy = 1 << 3,
  Crossings = 1 << 4,
  Face = 1 << 5,
};

template<EdgeMode Mode> static void define_mode_checkbox(wmOperatorType *ot,
                                                        const char *identifier,
                                                        const char *label,
                                                        const char *description)
{
  PropertyRNA *property = RNA_def_boolean(ot->srna, identifier, false, label, description);
  RNA_def_property_flag(property, PROP_SKIP_SAVE);
  RNA_def_property_boolean_funcs_runtime(
      property,
      [](PointerRNA *ptr, PropertyRNA *) { return (RNA_enum_get(ptr, "modes") & Mode) != 0; },
      [](PointerRNA *ptr, PropertyRNA *, const bool enabled) {
        const int modes = RNA_enum_get(ptr, "modes");
        RNA_enum_set(ptr, "modes", enabled ? modes | Mode : modes & ~Mode);
      },
      nullptr,
      nullptr);
}

constexpr double parameter_epsilon = 1e-8;
constexpr double minimum_distance = 1e-10;

static bool selected_visible(const BMElem *elem)
{
  return BM_elem_flag_test(elem, BM_ELEM_SELECT) && !BM_elem_flag_test(elem, BM_ELEM_HIDDEN);
}

struct Segment {
  BMEdge *edge;
  BMVert *start;
  BMVert *end;
  double3 a;
  double3 direction;
  double length_squared;
};

/** Distances use the object's world scale without its translation. */
struct WeldSpace {
  double3x3 to_world;
  double3x3 to_local;

  double3 point(const BMVert &vert) const
  {
    return to_world * double3(float3(vert.co));
  }
};

static float tree_padding(const double magnitude, const double radius)
{
  return float(radius + std::max(double(FLT_EPSILON), 4.0 * FLT_EPSILON * magnitude));
}

static double line_factor(const Segment &segment, const double3 &point)
{
  return math::dot(point - segment.a, segment.direction) / segment.length_squared;
}

static double3 line_point(const Segment &segment, const double factor)
{
  return segment.a + factor * segment.direction;
}

static OwnedTree build_edge_tree(const Span<Segment> segments,
                                 const auto &indices,
                                 const double radius)
{
  if (indices.is_empty()) {
    return {nullptr, BLI_bvhtree_free};
  }
  double magnitude = 0;
  for (const int index : indices) {
    const Segment &segment = segments[index];
    magnitude = std::max(
        {magnitude, math::length(segment.a), math::length(segment.a + segment.direction)});
  }
  OwnedTree tree(BLI_bvhtree_new(indices.size(), tree_padding(magnitude, radius), 4, 6),
                 BLI_bvhtree_free);
  for (const int index : indices) {
    const Segment &segment = segments[index];
    const float3 coordinates[] = {float3(segment.a), float3(segment.a + segment.direction)};
    BLI_bvhtree_insert(tree.get(), index, coordinates[0], 2);
  }
  BLI_bvhtree_balance(tree.get());
  return tree;
}

struct EdgeSearch {
  Vector<Segment> segments;
  OwnedTree tree{nullptr, BLI_bvhtree_free};

  EdgeSearch(BMesh &bm,
             const WeldSpace &space,
             const double radius,
             const bool include_unselected = false)
  {
    BMIter iter;
    BMEdge *edge;
    BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
      if (BM_elem_flag_test(edge, BM_ELEM_HIDDEN) ||
          (!include_unselected && !BM_elem_flag_test(edge, BM_ELEM_SELECT)))
      {
        continue;
      }
      const double3 a = space.point(*edge->v1);
      const double3 b = space.point(*edge->v2);
      const double3 direction = b - a;
      const double length_squared = math::length_squared(direction);
      if (length_squared > minimum_distance * minimum_distance) {
        segments.append({edge, edge->v1, edge->v2, a, direction, length_squared});
      }
    }
    tree = build_edge_tree(segments, segments.index_range(), radius);
  }
};

struct Joint {
  double3 point;
  BMVert *source = nullptr;
  BMVert *fixed = nullptr;
};

struct Cut {
  int segment;
  double factor;
  int point;
};

static void sort_cuts(MutableSpan<Cut> cuts)
{
  std::sort(cuts.begin(), cuts.end(), [](const Cut &a, const Cut &b) {
    return std::tie(a.segment, a.factor, a.point) < std::tie(b.segment, b.factor, b.point);
  });
}

/** Visit the new vertices once all cut locations on each edge have been sorted. */
static void split_sorted_cuts(BMesh &bm,
                              const Span<Segment> segments,
                              const Span<Cut> cuts,
                              const auto &on_split)
{
  int current_segment = -1;
  double previous = 0;
  BMVert *left = nullptr;
  for (const Cut &cut : cuts) {
    if (cut.factor <= 0 || cut.factor >= 1) {
      continue;
    }
    const Segment &segment = segments[cut.segment];
    if (current_segment != cut.segment) {
      current_segment = cut.segment;
      previous = 0;
      left = segment.start;
    }
    if (cut.factor - previous <= parameter_epsilon) {
      continue;
    }
    const float factor = float((cut.factor - previous) / (1.0 - previous));
    BMVert *split = BM_edge_split(&bm, segment.edge, left, nullptr, factor);
    BM_vert_select_set(&bm, split, true);
    left = split;
    previous = cut.factor;
    on_split(cut, *split);
  }
}

static int weld_targets(BMesh &bm, const Map<BMVert *, BMVert *> &targets)
{
  if (targets.is_empty()) {
    return 0;
  }
  BMOperator weld;
  BMO_op_init(&bm, &weld, BMO_FLAG_DEFAULTS, "weld_verts");
  BMOpSlot *slot = BMO_slot_get(weld.slots_in, "targetmap");
  for (auto item : targets.items()) {
    BMO_slot_map_elem_insert(&weld, slot, item.key, item.value);
  }
  BMO_op_exec(&bm, &weld);
  BMO_op_finish(&bm, &weld);
  return targets.size();
}

/** Split each original edge in parameter order and merge the resulting joints in one BMesh op. */
static int apply_joints(BMesh &bm,
                        const WeldSpace &space,
                        const Span<Segment> segments,
                        const Span<Joint> joints,
                        MutableSpan<Cut> cuts)
{
  if (joints.is_empty()) {
    return 0;
  }
  sort_cuts(cuts);

  DisjointSet groups(joints.size());
  Map<BMVert *, int> existing;
  const auto record_vertex = [&](BMVert *vert, const int joint) {
    if (vert) {
      const int other = existing.lookup_or_add(vert, joint);
      groups.join(joint, other);
    }
  };
  for (const int i : joints.index_range()) {
    record_vertex(joints[i].source, i);
    record_vertex(joints[i].fixed, i);
  }
  for (const int i : cuts.index_range()) {
    const Cut &cut = cuts[i];
    if (cut.factor == 0.0 || cut.factor == 1.0) {
      record_vertex(cut.factor == 0.0 ? segments[cut.segment].start : segments[cut.segment].end,
                    cut.point);
    }
    if (i && cuts[i - 1].segment == cut.segment &&
        cut.factor - cuts[i - 1].factor <= parameter_epsilon)
    {
      groups.join(cut.point, cuts[i - 1].point);
    }
  }

  struct Group {
    double3 sum{0};
    int count = 0;
    BMVert *anchor = nullptr;
    bool fixed = false;
  };
  Array<Group> data(joints.size());
  for (const int i : joints.index_range()) {
    Group &group = data[groups.find_root(i)];
    const Joint &joint = joints[i];
    group.sum += joint.point;
    group.count++;
    if (joint.fixed && !group.fixed) {
      group.anchor = joint.fixed;
      group.fixed = true;
    }
    if (!group.anchor) {
      group.anchor = joint.source;
    }
  }

  Map<BMVert *, BMVert *> targets;
  split_sorted_cuts(bm, segments, cuts, [&](const Cut &cut, BMVert &split) {
    Group &group = data[groups.find_root(cut.point)];
    if (group.anchor) {
      targets.add_new(&split, group.anchor);
    }
    else {
      group.anchor = &split;
    }
  });

  for (auto item : existing.items()) {
    BMVert *anchor = data[groups.find_root(item.value)].anchor;
    if (anchor && item.key != anchor) {
      targets.add_new(item.key, anchor);
    }
  }
  if (targets.is_empty()) {
    return 0;
  }
  for (Group &group : data) {
    if (group.anchor && !group.fixed) {
      copy_v3_v3(group.anchor->co, float3(space.to_local * (group.sum / group.count)));
    }
  }
  return weld_targets(bm, targets);
}

static int weld_endpoints(BMesh &bm, const WeldSpace &space, const double radius)
{
  Set<BMVert *> endpoints;
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    if (selected_visible(reinterpret_cast<BMElem *>(edge))) {
      endpoints.add(edge->v1);
      endpoints.add(edge->v2);
    }
  }
  if (endpoints.size() < 2) {
    return 0;
  }

  Vector<BMVert *> verts;
  Vector<double3> points;
  double magnitude = 0;
  for (BMVert *vert : endpoints) {
    verts.append(vert);
    const double3 point = space.point(*vert);
    points.append(point);
    magnitude = std::max(magnitude, math::length(point));
  }
  OwnedTree tree(BLI_bvhtree_new(verts.size(), tree_padding(magnitude, radius), 4, 6),
                 BLI_bvhtree_free);
  for (const int i : verts.index_range()) {
    BLI_bvhtree_insert(tree.get(), i, float3(points[i]), 1);
  }
  BLI_bvhtree_balance(tree.get());
  uint count = 0;
  BVHTreeOverlap *pairs = BLI_bvhtree_overlap_self(tree.get(), &count, nullptr, nullptr);
  DisjointSet groups(verts.size());
  for (const BVHTreeOverlap &pair : Span(pairs, count)) {
    if (math::distance_squared(points[pair.indexA], points[pair.indexB]) <= radius * radius) {
      groups.join(pair.indexA, pair.indexB);
    }
  }
  MEM_SAFE_DELETE(pairs);

  Map<BMVert *, BMVert *> targets;
  Array<double3> sums(verts.size(), double3(0));
  Array<int> sizes(verts.size(), 0);
  for (const int i : verts.index_range()) {
    const int root = groups.find_root(i);
    sums[root] += points[i];
    sizes[root]++;
    if (i != root) {
      targets.add_new(verts[i], verts[root]);
    }
  }
  for (const int i : verts.index_range()) {
    if (sizes[i] > 1) {
      copy_v3_v3(verts[i]->co, float3(space.to_local * (sums[i] / sizes[i])));
    }
  }
  return weld_targets(bm, targets);
}

static int weld_points_to_edges(BMesh &bm,
                                const WeldSpace &space,
                                const double radius,
                                const EdgeMode mode)
{
  const EdgeSearch search(bm, space, radius);
  if (!search.tree) {
    return 0;
  }
  Vector<Joint> joints;
  Vector<Cut> cuts;
  BMIter iter;
  BMVert *vert;
  BM_ITER_MESH (vert, &iter, &bm, BM_VERTS_OF_MESH) {
    if (!selected_visible(reinterpret_cast<BMElem *>(vert)) || (mode == Dot && vert->e) ||
        (mode == Junctions && !vert->e))
    {
      continue;
    }

    const double3 point = space.point(*vert);
    const int joint = joints.size();
    double best_distance = radius * radius;
    int best_edge = -1;
    double best_factor = 0;
    BLI_bvhtree_range_query_cpp(
        *search.tree,
        float3(point),
        float(std::max(radius, double(FLT_EPSILON))),
        [&](const int i, const float3 &, const float) {
          const Segment &segment = search.segments[i];
          if (vert == segment.start || vert == segment.end) {
            return;
          }

          double factor = std::clamp(line_factor(segment, point), 0.0, 1.0);
          const double distance = math::distance_squared(point, line_point(segment, factor));
          if (distance > radius * radius) {
            return;
          }
          if (mode == Junctions &&
              std::min(factor, 1.0 - factor) <=
                  std::max(parameter_epsilon, radius / std::sqrt(segment.length_squared)))
          {
            return;
          }

          factor = factor <= parameter_epsilon       ? 0.0 :
                   factor >= 1.0 - parameter_epsilon ? 1.0 :
                                                       factor;
          if (mode == Heavy) {
            cuts.append({i, factor, joint});
          }
          else if (distance < best_distance ||
                   (distance == best_distance && (best_edge < 0 || i < best_edge)))
          {
            best_distance = distance;
            best_edge = i;
            best_factor = factor;
          }
        });

    if (mode == Heavy) {
      if (!cuts.is_empty() && cuts.last().point == joint) {
        joints.append({point, vert, nullptr});
      }
    }
    else if (best_edge >= 0) {
      const Segment &segment = search.segments[best_edge];
      BMVert *fixed = best_factor == 0.0 ? segment.start :
                      best_factor == 1.0 ? segment.end :
                                           nullptr;
      joints.append({line_point(segment, best_factor), vert, fixed});
      cuts.append({best_edge, best_factor, joint});
    }
  }
  return apply_joints(bm, space, search.segments, joints, cuts);
}

static bool interior_factor(const double factor)
{
  return std::min(factor, 1.0 - factor) > parameter_epsilon;
}

static std::optional<double2> crossing_factors(const Segment &a,
                                               const Segment &b,
                                               const double parallel_threshold)
{
  const double3 cross = math::cross(a.direction, b.direction);
  const double denominator = math::length_squared(cross);
  if (denominator <= parallel_threshold * a.length_squared * b.length_squared) {
    return std::nullopt;
  }
  const double3 delta = b.a - a.a;
  return double2(math::dot(math::cross(delta, b.direction), cross) / denominator,
                 math::dot(math::cross(delta, a.direction), cross) / denominator);
}

static int weld_crossings(BMesh &bm, const WeldSpace &space, const double radius)
{
  const EdgeSearch search(bm, space, radius);
  if (search.segments.size() < 2) {
    return 0;
  }
  Vector<Joint> joints;
  Vector<Cut> cuts;
  uint count = 0;
  BVHTreeOverlap *pairs = BLI_bvhtree_overlap_self(search.tree.get(), &count, nullptr, nullptr);
  for (const BVHTreeOverlap &pair : Span(pairs, count)) {
    const Segment &a = search.segments[pair.indexA];
    const Segment &b = search.segments[pair.indexB];
    /* Keep shallow parallel overlaps and near-endpoint joins out of X. */
    const double parallel_cosine = 0.9995;
    const std::optional<double2> factors = crossing_factors(
        a, b, 1.0 - parallel_cosine * parallel_cosine);
    if (!factors || !interior_factor(factors->x) || !interior_factor(factors->y)) {
      continue;
    }
    const double3 pa = line_point(a, factors->x);
    const double3 pb = line_point(b, factors->y);
    const double tolerance_squared = radius * radius;
    if (math::distance_squared(pa, pb) > tolerance_squared + 1e-24) {
      continue;
    }
    const double3 midpoint = (pa + pb) * 0.5;
    if (std::min({math::distance_squared(midpoint, a.a),
                  math::distance_squared(midpoint, a.a + a.direction),
                  math::distance_squared(midpoint, b.a),
                  math::distance_squared(midpoint, b.a + b.direction)}) <= tolerance_squared)
    {
      continue;
    }
    const int index = joints.size();
    joints.append({midpoint});
    cuts.append({pair.indexA, factors->x, index});
    cuts.append({pair.indexB, factors->y, index});
  }
  MEM_SAFE_DELETE(pairs);
  return apply_joints(bm, space, search.segments, joints, cuts);
}

static void split_crossings(const EdgeSearch &search,
                            const BVHTree &targets,
                            const double radius,
                            Vector<Cut> &cuts)
{
  const bool all_guides_selected = &targets == search.tree.get();
  uint count = 0;
  BVHTreeOverlap *pairs = all_guides_selected ?
                              BLI_bvhtree_overlap_self(&targets, &count, nullptr, nullptr) :
                              BLI_bvhtree_overlap(
                                  &targets, search.tree.get(), &count, nullptr, nullptr);
  for (const BVHTreeOverlap &pair : Span(pairs, count)) {
    const Segment &a = search.segments[pair.indexA];
    const Segment &b = search.segments[pair.indexB];
    if (a.edge == b.edge) {
      continue;
    }
    const std::optional<double2> factors = crossing_factors(a, b, 1e-12);
    if (!factors) {
      continue;
    }

    /* Clamp the closest approach to the finite edges so a cutter may end at a T junction. */
    double ta = std::clamp(factors->x, 0.0, 1.0);
    const double on_b = line_factor(b, line_point(a, ta));
    const double tb = std::clamp(on_b, 0.0, 1.0);
    if (tb != on_b) {
      ta = std::clamp(line_factor(a, line_point(b, tb)), 0.0, 1.0);
    }
    if (math::distance_squared(line_point(a, ta), line_point(b, tb)) > radius * radius) {
      continue;
    }
    if (interior_factor(ta)) {
      cuts.append({pair.indexA, ta, -1});
    }
    if (all_guides_selected && interior_factor(tb)) {
      cuts.append({pair.indexB, tb, -1});
    }
  }
  MEM_SAFE_DELETE(pairs);
}

static void split_at_vertices(BMesh &bm,
                              const WeldSpace &space,
                              const Span<Segment> segments,
                              const BVHTree &targets,
                              const double radius,
                              Vector<Cut> &cuts,
                              Vector<BMVert *> &guides)
{
  BMIter iter;
  BMVert *guide;
  BM_ITER_MESH (guide, &iter, &bm, BM_VERTS_OF_MESH) {
    if (BM_elem_flag_test(guide, BM_ELEM_HIDDEN)) {
      continue;
    }
    const double3 point = space.point(*guide);
    const int old_count = cuts.size();
    BLI_bvhtree_range_query_cpp(targets,
                                float3(point),
                                float(std::max(radius, double(FLT_EPSILON))),
                                [&](const int index, const float3 &, const float) {
                                  const Segment &segment = segments[index];
                                  if (guide == segment.start || guide == segment.end) {
                                    return;
                                  }
                                  const double factor = line_factor(segment, point);
                                  if (interior_factor(factor) &&
                                      math::distance_squared(point, line_point(segment, factor)) <=
                                          radius * radius)
                                  {
                                    cuts.append({index, factor, int(guides.size())});
                                  }
                                });
    if (cuts.size() != old_count) {
      guides.append(guide);
    }
  }
}

static void update_edge_edit(Object &object)
{
  BMEditMesh *em = BKE_editmesh_from_object(&object);
  BM_select_history_validate(em->bm);
  EDBM_selectmode_flush(em);
  EDBMUpdate_Params update{};
  update.calc_looptris = update.calc_normals = update.is_destructive = true;
  EDBM_update(id_cast<Mesh *>(object.data), &update);
}

static wmOperatorStatus split_intersections_exec(bContext *C, wmOperator *op)
{
  Object &object = *CTX_data_edit_object(C);
  BMesh &bm = *BKE_editmesh_from_object(&object)->bm;
  const double3x3 world(float3x3(object.object_to_world()));
  bool invertible;
  const double3x3 inverse = math::invert(world, invertible);
  if (!invertible) {
    BKE_report(op->reports, RPT_WARNING, "Split needs a mesh with nonzero object scale");
    return OPERATOR_CANCELLED;
  }
  const WeldSpace space{world, inverse};
  const double radius = std::max(double(RNA_float_get(op->ptr, "search_radius")), 1e-12);
  const int modes = RNA_enum_get(op->ptr, "modes");
  const bool use_crossings = (modes & Crossings) != 0;
  if (modes == 0) {
    BKE_report(op->reports, RPT_INFO, "Enable X or dot to split edges");
    return OPERATOR_CANCELLED;
  }
  if (bm.totedgesel == 0) {
    BKE_report(op->reports, RPT_INFO, "Select the edges to split");
    return OPERATOR_CANCELLED;
  }

  const EdgeSearch search(bm, space, radius, use_crossings);
  Vector<int> selected;
  for (const int i : search.segments.index_range()) {
    if (BM_elem_flag_test(search.segments[i].edge, BM_ELEM_SELECT)) {
      selected.append(i);
    }
  }
  if (selected.is_empty()) {
    return OPERATOR_CANCELLED;
  }
  OwnedTree selected_tree{nullptr, BLI_bvhtree_free};
  if (selected.size() != search.segments.size()) {
    selected_tree = build_edge_tree(search.segments, selected.as_span(), radius);
  }
  const BVHTree &targets = selected_tree ? *selected_tree : *search.tree;
  Vector<Cut> cuts;
  Vector<BMVert *> guides;
  if (use_crossings) {
    split_crossings(search, targets, radius, cuts);
  }
  if (modes & Dot) {
    split_at_vertices(bm, space, search.segments, targets, radius, cuts, guides);
  }
  if (cuts.is_empty()) {
    BKE_report(op->reports, RPT_INFO, "No intersections found on the selected edges");
    return OPERATOR_CANCELLED;
  }

  sort_cuts(cuts);
  const bool separate = RNA_boolean_get(op->ptr, "separate");
  Vector<std::pair<BMVert *, BMVert *>> vertex_snaps;
  Vector<BMVert *> new_verts;
  int count = 0;
  split_sorted_cuts(bm, search.segments, cuts, [&](const Cut &cut, BMVert &vert) {
    if (cut.point >= 0) {
      vertex_snaps.append({&vert, guides[cut.point]});
    }
    if (separate) {
      new_verts.append(&vert);
    }
    count++;
  });
  /* Keep each source edge straight until all its relative split parameters have been used. */
  for (const auto &[vert, guide] : vertex_snaps) {
    copy_v3_v3(vert->co, guide->co);
  }
  for (BMVert *vert : new_verts) {
    Vector<BMEdge *, 2> edges;
    BMIter iter;
    BMEdge *edge;
    BM_ITER_ELEM (edge, &iter, vert, BM_EDGES_OF_VERT) {
      edges.append(edge);
    }
    BM_vert_separate(&bm, vert, edges.data(), edges.size(), true, nullptr, nullptr);
  }
  update_edge_edit(object);
  BKE_reportf(op->reports, RPT_INFO, "Made %d cuts", count);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus weld_edges_exec(bContext *C, wmOperator *op)
{
  Object &object = *CTX_data_edit_object(C);
  BMesh &bm = *BKE_editmesh_from_object(&object)->bm;
  const double3x3 world(float3x3(object.object_to_world()));
  bool invertible;
  const double3x3 inverse = math::invert(world, invertible);
  if (!invertible) {
    BKE_report(op->reports, RPT_WARNING, "Weld Tools needs a mesh with nonzero object scale");
    return OPERATOR_CANCELLED;
  }
  const WeldSpace space{world, inverse};
  const double radius = RNA_float_get(op->ptr, "search_radius");
  const int modes = RNA_enum_get(op->ptr, "modes");
  int welded = 0;
  if (modes & Endpoints) {
    welded += weld_endpoints(bm, space, radius);
  }
  for (const EdgeMode mode : {Junctions, Dot, Heavy}) {
    if (modes & mode) {
      welded += weld_points_to_edges(bm, space, radius, mode);
    }
  }
  if (modes & Crossings) {
    welded += weld_crossings(bm, space, radius);
  }
  if (welded) {
    update_edge_edit(object);
    BKE_reportf(op->reports, RPT_INFO, "Welded %d vertices", welded);
  }
  if ((modes & Face) && edbm_face_weld_exec(C, op) == OPERATOR_FINISHED) {
    return OPERATOR_FINISHED;
  }
  if (welded == 0) {
    if (modes & Face) {
      return OPERATOR_CANCELLED;
    }
    BKE_report(op->reports, RPT_INFO, "No eligible welds in the selection");
    return OPERATOR_CANCELLED;
  }

  return OPERATOR_FINISHED;
}

}  // namespace

void edbm_projection_weld_edges(Object &object)
{
  BMesh &bm = *BKE_editmesh_from_object(&object)->bm;
  const double3x3 world(float3x3(object.object_to_world()));
  bool invertible;
  const double3x3 inverse = math::invert(world, invertible);
  if (!invertible) {
    return;
  }
  const WeldSpace space{world, inverse};
  constexpr double radius = 0.0001;
  const int heavy = weld_points_to_edges(bm, space, radius, Heavy);
  const int crossings = weld_crossings(bm, space, radius);
  if (heavy || crossings) {
    update_edge_edit(object);
  }
}

bool edbm_weld_tools_poll(bContext *C)
{
  return ED_operator_editmesh(C) && !id_cast<Mesh *>(CTX_data_edit_object(C)->data)->solid_storage;
}

void MESH_OT_split_edges_at_intersections(wmOperatorType *ot)
{
  static const EnumPropertyItem modes[] = {
      {Crossings, "X", 0, "X", "Cut selected edges where other visible edges cross or touch them"},
      {Dot, "DOT", 0, ".", "Cut selected edges at nearby visible vertices"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Split at Intersections";
  ot->description = "Add cuts to selected edges using nearby geometry as a guide";
  ot->idname = "MESH_OT_split_edges_at_intersections";
  ot->poll = edbm_weld_tools_poll;
  ot->exec = split_intersections_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_property_flag(
      RNA_def_enum_flag(ot->srna, "modes", modes, Crossings, "Cut At", "Geometry to use as cut guides"),
      PROP_HIDDEN);
  define_mode_checkbox<Crossings>(ot, "split_crossings", "X", "Split at crossings with other edges");
  define_mode_checkbox<Dot>(ot, "split_vertices", ".", "Split at nearby visible vertices");
  RNA_def_boolean(ot->srna, "separate", false, "Separate", "Disconnect geometry at the new cuts");
  RNA_def_float_distance(ot->srna,
                         "search_radius",
                         0.0001f,
                         0.0f,
                         FLT_MAX,
                         "Search Radius",
                         "Maximum world-space distance from a cut guide",
                         0.0f,
                         0.01f);
}

void MESH_OT_weld_edges(wmOperatorType *ot)
{
  static const EnumPropertyItem modes[] = {
      {Endpoints, "L", 0, "L", "Weld nearby endpoints of selected edges"},
      {Junctions, "T", 0, "T", "Join connected vertices to the interior of a selected edge"},
      {Dot, "DOT", 0, ".", "Join loose vertices to the nearest selected edge"},
      {Heavy, "HEAVY", 0, "..", "Join each selected vertex to all selected edges within range"},
      {Crossings, "X", 0, "X", "Split and weld selected edges at crossings"},
      {Face, "FACE", 0, "■", "Weld the selected edges or faces onto a receiving face"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Weld Edges";
  ot->description = "Run the enabled edge welds in order, preparing the selection for Face Weld";
  ot->idname = "MESH_OT_weld_edges";
  ot->poll = edbm_weld_tools_poll;
  ot->exec = weld_edges_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_property_flag(RNA_def_enum_flag(ot->srna,
                                          "modes",
                                          modes,
                                          Endpoints | Junctions | Dot | Crossings,
                                          "Welds",
                                          "Edge welds to run in order"),
                        PROP_HIDDEN);
  define_mode_checkbox<Endpoints>(ot, "weld_endpoints", "L", "Weld nearby endpoints");
  define_mode_checkbox<Junctions>(ot, "weld_junctions", "T", "Weld T junctions");
  define_mode_checkbox<Dot>(ot, "weld_loose", ".", "Weld loose vertices onto edges");
  define_mode_checkbox<Heavy>(ot, "weld_all_nearby", "..", "Weld each vertex to all nearby edges");
  define_mode_checkbox<Crossings>(ot, "weld_crossings", "X", "Weld crossings between edges");
  define_mode_checkbox<Face>(ot, "weld_face", "■", "Weld onto the receiving face");
  RNA_def_float_distance(ot->srna,
                         "search_radius",
                         0.0001f,
                         0.0f,
                         FLT_MAX,
                         "Search Radius",
                         "Maximum world-space distance for a weld",
                         0.0f,
                         0.01f);
}

}  // namespace blender
