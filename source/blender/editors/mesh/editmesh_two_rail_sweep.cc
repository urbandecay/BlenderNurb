/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <algorithm>
#include <array>
#include <cfloat>
#include <climits>
#include <cmath>
#include <memory>

#include "BLI_array.hh"
#include "BLI_listbase.h"
#include "BLI_math_vector.h"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_mesh.hh"
#include "BKE_report.hh"

#include "BLT_translation.hh"

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"

#include "ED_mesh.hh"
#include "ED_screen.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

using Chain = Vector<BMVert *>;
constexpr char rail_attribute[] = ".two_rail_sweep";

static bool two_rail_poll(bContext *C)
{
  return ED_operator_editmesh(C) &&
         id_cast<Mesh *>(CTX_data_edit_object(C)->data)->solid_storage == nullptr;
}

static Set<BMEdge *> selected_edges(BMesh &bm)
{
  Set<BMEdge *> edges;
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    if (BM_elem_flag_test(edge, BM_ELEM_SELECT) && !BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
      edges.add_new(edge);
    }
  }
  return edges;
}

static Vector<Chain> open_chains(BMesh &bm, Set<BMEdge *> &edges, const int expected)
{
  ListBaseT<BMEdgeLoopStore> loops{};
  const auto includes = [](BMEdge *edge, void *data) {
    return static_cast<const Set<BMEdge *> *>(data)->contains(edge);
  };
  const int count = BM_mesh_edgeloops_find(&bm, &loops, includes, &edges);
  Vector<Chain> chains;
  int used_edges = 0;
  if (count == expected) {
    BM_mesh_elem_index_ensure(&bm, BM_VERT);
    for (BMEdgeLoopStore *loop = static_cast<BMEdgeLoopStore *>(loops.first); loop;
         loop = BM_EDGELOOP_NEXT(loop))
    {
      if (BM_edgeloop_is_closed(loop)) {
        break;
      }
      Chain chain;
      for (const LinkData &link : *BM_edgeloop_verts_get(loop)) {
        chain.append(static_cast<BMVert *>(link.data));
      }
      if (BM_elem_index_get(chain.first()) > BM_elem_index_get(chain.last())) {
        std::reverse(chain.begin(), chain.end());
      }
      used_edges += int(chain.size()) - 1;
      chains.append(std::move(chain));
    }
  }
  BM_mesh_edgeloops_free(&loops);
  if (chains.size() != expected || used_edges != edges.size()) {
    return {};
  }
  return chains;
}

static int rail_offset(const BMesh &bm)
{
  return CustomData_get_offset_named(&bm.edata, CD_PROP_INT32, rail_attribute);
}

static int &rail_number(BMEdge *edge, const int offset)
{
  return *static_cast<int *>(BM_ELEM_CD_GET_VOID_P(edge, offset));
}

static wmOperatorStatus store_rails_exec(bContext *C, wmOperator *op)
{
  Mesh *mesh = id_cast<Mesh *>(CTX_data_edit_object(C)->data);
  BMEditMesh *em = mesh->runtime->edit_mesh.get();
  BMesh &bm = *em->bm;
  Set<BMEdge *> edges = selected_edges(bm);
  const Vector<Chain> chains = open_chains(bm, edges, 2);
  if (chains.is_empty()) {
    BKE_report(op->reports, RPT_WARNING, "Select two separate open edge chains");
    return OPERATOR_CANCELLED;
  }
  if (chains[0].size() != chains[1].size()) {
    BKE_report(op->reports, RPT_WARNING, "Both rails must have the same number of vertices");
    return OPERATOR_CANCELLED;
  }
  int offset = rail_offset(bm);
  if (offset < 0) {
    if (CustomData_get_named_layer_index_notype(&bm.edata, rail_attribute) >= 0) {
      BKE_report(op->reports, RPT_ERROR, "A mesh attribute already uses the sweep rail name");
      return OPERATOR_CANCELLED;
    }
    BM_data_layer_add_named(&bm, &bm.edata, CD_PROP_INT32, rail_attribute);
    offset = rail_offset(bm);
  }
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    rail_number(edge, offset) = 0;
  }
  for (const int rail : chains.index_range()) {
    const Chain &chain = chains[rail];
    for (int i = 1; i < chain.size(); i++) {
      rail_number(BM_edge_exists(chain[i - 1], chain[i]), offset) = rail + 1;
    }
  }
  BM_select_history_clear(&bm);
  EDBM_flag_disable_all(em, BM_ELEM_SELECT);
  EDBMUpdate_Params params{};
  EDBM_update(mesh, &params);
  BKE_report(op->reports, RPT_INFO, "Rails stored. Select the profile, then run Two Rail Sweep");
  return OPERATOR_FINISHED;
}

/* The reference pairs actual rail vertices by chain order. Arc length is used
 * only for the tangent at each of those vertices. */
struct Rail {
  const Chain &vertices;
  Array<double> distances;

  explicit Rail(const Chain &vertices) : vertices(vertices), distances(vertices.size(), 0.0)
  {
    for (int i = 1; i < vertices.size(); i++) {
      distances[i] = distances[i - 1] + math::distance(double3(float3(vertices[i - 1]->co)),
                                                      double3(float3(vertices[i]->co)));
    }
  }

  bool valid() const
  {
    if (!std::isfinite(distances.last()) || distances.last() <= 1e-10) {
      return false;
    }
    for (int i = 1; i < distances.size(); i++) {
      if (distances[i] - distances[i - 1] <= 1e-12) {
        return false;
      }
    }
    return true;
  }

  float3 tangent(const int station) const
  {
    const double delta = distances.last() * 1e-4;
    const double3 direction = sample(distances[station] + delta) -
                              sample(distances[station] - delta);
    if (math::length_squared(direction) > 1e-20) {
      return float3(math::normalize(direction));
    }
    const int segment = std::max(0, station - 1);
    return math::normalize(float3(vertices[segment + 1]->co) - float3(vertices[segment]->co));
  }

 private:
  double3 sample(const double distance) const
  {
    if (distance <= 0) {
      return double3(float3(vertices.first()->co));
    }
    if (distance >= distances.last()) {
      return double3(float3(vertices.last()->co));
    }
    const int end = int(std::upper_bound(distances.begin(), distances.end(), distance) -
                        distances.begin());
    const double factor = (distance - distances[end - 1]) / (distances[end] - distances[end - 1]);
    return math::interpolate(double3(float3(vertices[end - 1]->co)),
                             double3(float3(vertices[end]->co)),
                             factor);
  }
};

static float3 projected_axis(const float3 &direction, const float3 &span, const float3 &fallback)
{
  const float3 projected = direction - span * math::dot(direction, span);
  if (math::length_squared(projected) > 1e-16f) {
    return math::normalize(projected);
  }
  const float3 backup = fallback - span * math::dot(fallback, span);
  if (math::length_squared(backup) > 1e-16f) {
    return math::normalize(backup);
  }
  const float3 basis = math::abs(span.x) > .9f ? float3(0, 1, 0) : float3(1, 0, 0);
  return math::normalize(basis - span * math::dot(basis, span));
}

static int align_rails(Chain &a, Chain &b, const Chain &profile)
{
  double forward = 0, reverse = 0;
  for (const int i : a.index_range()) {
    forward += math::distance(float3(a[i]->co), float3(b[i]->co));
    reverse += math::distance(float3(a[i]->co), float3(b[b.size() - 1 - i]->co));
  }
  if (reverse < forward) {
    std::reverse(b.begin(), b.end());
  }
  const float3 start(profile.first()->co), end(profile.last()->co);
  int anchor = 0;
  float best = FLT_MAX;
  bool swap = false;
  for (const bool flip : {false, true}) {
    for (const int i : a.index_range()) {
      const float3 first(flip ? b[i]->co : a[i]->co);
      const float3 second(flip ? a[i]->co : b[i]->co);
      const float cost = math::distance(first, start) + math::distance(second, end);
      if (cost < best) {
        best = cost;
        anchor = i;
        swap = flip;
      }
    }
  }
  if (swap) {
    std::swap(a, b);
  }
  return anchor;
}

static const char *sweep_surface(BMesh &bm,
                                 Chain profile,
                                 const Rail &a,
                                 const Rail &b,
                                 const int anchor,
                                 const bool scale_height)
{
  const int64_t stations = a.vertices.size();
  const int64_t section_size = profile.size();
  if (stations * section_size > INT_MAX) {
    return N_("The rails and profile would generate too much geometry");
  }
  const float3 source_start(profile.first()->co);
  const float3 source_span = float3(profile.last()->co) - source_start;
  const float width = math::length(source_span);
  if (!std::isfinite(width) || width <= 1e-10f) {
    return N_("The profile endpoints must have different positions");
  }
  const float3 source_x = source_span / width;
  const float3 source_z = projected_axis(a.tangent(anchor) + b.tangent(anchor), source_x, float3(0));
  const float3 source_y = math::cross(source_z, source_x);
  Array<float3> offsets(section_size);
  for (const int i : offsets.index_range()) {
    const float3 delta = float3(profile[i]->co) - source_start;
    if (i > 0 && math::distance_squared(float3(profile[i - 1]->co), float3(profile[i]->co)) <=
                     1e-24f)
    {
      return N_("The profile must have edges with measurable length");
    }
    offsets[i] = {math::dot(delta, source_x), math::dot(delta, source_y), math::dot(delta, source_z)};
  }

  Set<BMVert *> rail_vertices(a.vertices);
  for (BMVert *vert : b.vertices) {
    if (!rail_vertices.add(vert)) {
      return N_("The stored rails must be separate");
    }
  }
  for (const int i : profile.index_range()) {
    if (rail_vertices.contains(profile[i]) &&
        !(i == 0 && profile[i] == a.vertices[anchor]) &&
        !(i == section_size - 1 && profile[i] == b.vertices[anchor]))
    {
      return N_("The profile may touch the rails at its matching endpoints only");
    }
  }

  Array<float3> positions(stations * section_size);
  const auto layer = [&](const int station) {
    return positions.as_mutable_span().slice(station * section_size, section_size);
  };
  const auto build_layer = [&](const int station, float3 &previous_z, const bool follow_previous) {
    const float3 first(a.vertices[station]->co), last(b.vertices[station]->co);
    const float3 span = last - first;
    const float span_width = math::length(span);
    if (!std::isfinite(span_width) || span_width <= 1e-8f) {
      return false;
    }
    const float3 x = span / span_width;
    float3 z = projected_axis(a.tangent(station) + b.tangent(station), x, previous_z);
    if (follow_previous && math::dot(z, previous_z) < 0) {
      z = -z;
    }
    previous_z = z;
    const float3 y = math::cross(z, x);
    const float ratio = span_width / width;
    const float height = scale_height ? ratio : 1.0f;
    for (const int i : IndexRange(section_size)) {
      const float3 offset = offsets[i];
      const float3 point = first + x * (offset.x * ratio) + y * (offset.y * height) + z * offset.z;
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        return false;
      }
      layer(station)[i] = point;
    }
    return true;
  };

  float3 anchor_z = source_z;
  if (!build_layer(anchor, anchor_z, false)) {
    return N_("The rails meet or cross at a sweep station");
  }
  float3 previous_z = anchor_z;
  for (int i = anchor + 1; i < stations; i++) {
    if (!build_layer(i, previous_z, true)) {
      return N_("The rails meet or cross at a sweep station");
    }
  }
  previous_z = anchor_z;
  for (int i = anchor - 1; i >= 0; i--) {
    if (!build_layer(i, previous_z, true)) {
      return N_("The rails meet or cross at a sweep station");
    }
  }

  const std::array<BMVert *, 2> endpoints{a.vertices[anchor], b.vertices[anchor]};
  if (profile.first() != endpoints[0] || profile.last() != endpoints[1]) {
    BMOperator weld;
    BMO_op_init(&bm, &weld, BMO_FLAG_DEFAULTS, "weld_verts");
    BMOpSlot *targets = BMO_slot_get(weld.slots_in, "targetmap");
    if (profile.first() != endpoints[0]) {
      BMO_slot_map_elem_insert(&weld, targets, profile.first(), endpoints[0]);
    }
    if (profile.last() != endpoints[1]) {
      BMO_slot_map_elem_insert(&weld, targets, profile.last(), endpoints[1]);
    }
    BMO_op_exec(&bm, &weld);
    BMO_op_finish(&bm, &weld);
    profile.first() = endpoints[0];
    profile.last() = endpoints[1];
  }

  Array<BMVert *> vertices(stations * section_size);
  for (const int station : a.vertices.index_range()) {
    MutableSpan<BMVert *> row = vertices.as_mutable_span().slice(station * section_size, section_size);
    row.first() = a.vertices[station];
    row.last() = b.vertices[station];
    for (int i = 1; i < section_size - 1; i++) {
      const float3 position = layer(station)[i];
      if (station == anchor) {
        copy_v3_v3(profile[i]->co, position);
        row[i] = profile[i];
      }
      else {
        row[i] = BM_vert_create(&bm, position, profile[i], BM_CREATE_NOP);
      }
    }
  }

  BM_mesh_elem_hflag_disable_all(&bm, BM_ALL_NOLOOP, BM_ELEM_SELECT, false);
  BM_select_history_clear(&bm);
  for (int64_t station = 0; station < stations - 1; station++) {
    for (int64_t i = 0; i < section_size - 1; i++) {
      const int64_t base = station * section_size + i;
      BMVert *corners[] = {vertices[base],
                          vertices[base + 1],
                          vertices[base + section_size + 1],
                          vertices[base + section_size]};
      if (BM_face_exists(corners, 4)) {
        return N_("A face already exists at a sweep section");
      }
      BMFace *face = BM_face_create_verts(&bm, corners, 4, nullptr, BM_CREATE_NO_DOUBLE, true);
      if (!face) {
        return N_("Could not create a face at a sweep section");
      }
      BM_face_select_set(&bm, face, true);
    }
  }
  BM_mesh_select_mode_flush(&bm);
  return nullptr;
}

static wmOperatorStatus two_rail_exec(bContext *C, wmOperator *op)
{
  Mesh *mesh = id_cast<Mesh *>(CTX_data_edit_object(C)->data);
  BMEditMesh *em = mesh->runtime->edit_mesh.get();
  std::unique_ptr<BMesh, decltype(&BM_mesh_free)> staged(BM_mesh_copy(em->bm), BM_mesh_free);
  BMesh &bm = *staged;
  const int offset = rail_offset(bm);
  if (offset < 0) {
    BKE_report(op->reports, RPT_WARNING, "Store two rails on this mesh first");
    return OPERATOR_CANCELLED;
  }
  std::array<Set<BMEdge *>, 2> rail_edges;
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    const int rail = rail_number(edge, offset);
    if (rail == 1 || rail == 2) {
      rail_edges[rail - 1].add_new(edge);
    }
  }
  Vector<Chain> rails_a = open_chains(bm, rail_edges[0], 1);
  Vector<Chain> rails_b = open_chains(bm, rail_edges[1], 1);
  if (rails_a.is_empty() || rails_b.is_empty() || rails_a[0].size() != rails_b[0].size()) {
    BKE_report(op->reports, RPT_WARNING, "Stored rails have changed. Store two matching rails again");
    return OPERATOR_CANCELLED;
  }

  Set<BMEdge *> edges = selected_edges(bm);
  Vector<Chain> profiles = open_chains(bm, edges, 1);
  if (profiles.is_empty() || bm.totfacesel || profiles[0].size() != bm.totvertsel) {
    BKE_report(op->reports, RPT_WARNING, "Select one open edge chain for the profile");
    return OPERATOR_CANCELLED;
  }
  Chain &profile = profiles[0];
  const int anchor = align_rails(rails_a[0], rails_b[0], profile);
  const Rail a(rails_a[0]), b(rails_b[0]);
  if (!a.valid() || !b.valid()) {
    BKE_report(op->reports, RPT_WARNING, "The rails must have edges with measurable length");
    return OPERATOR_CANCELLED;
  }
  if (const char *error = sweep_surface(
          bm, std::move(profile), a, b, anchor, RNA_boolean_get(op->ptr, "scale_height")))
  {
    BKE_report(op->reports, RPT_WARNING, error);
    return OPERATOR_CANCELLED;
  }

  BM_mesh_free(em->bm);
  em->bm = staged.release();
  EDBMUpdate_Params params{};
  params.calc_looptris = params.calc_normals = params.is_destructive = true;
  EDBM_update(mesh, &params);
  return OPERATOR_FINISHED;
}

}  // namespace

void MESH_OT_sweep_two_rails_store(wmOperatorType *ot)
{
  ot->name = "Store Two Sweep Rails";
  ot->idname = "MESH_OT_sweep_two_rails_store";
  ot->description = "Store the two selected open edge chains as sweep rails";
  ot->poll = two_rail_poll;
  ot->exec = store_rails_exec;
  ot->flag = OPTYPE_UNDO;
}

void MESH_OT_sweep_two_rails(wmOperatorType *ot)
{
  ot->name = "Two Rail Sweep";
  ot->idname = "MESH_OT_sweep_two_rails";
  ot->description = "Sweep the selected open profile between two stored rails";
  ot->poll = two_rail_poll;
  ot->exec = two_rail_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_boolean(ot->srna,
                  "scale_height",
                  false,
                  "Scale Height with Rail Width",
                  "Scale the profile height in proportion to the width between the rails");
}

}  // namespace blender
