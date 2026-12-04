/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <array>
#include <memory>

#include "BLI_index_mask.hh"
#include "BLI_map.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_editmesh.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "BKE_report.hh"

#include "BLT_translation.hh"

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"

#include "ED_mesh.hh"
#include "ED_screen.hh"

#include "GEO_mesh_boolean.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

using geometry::boolean::BooleanError;
using geometry::boolean::BooleanErrorType;
using geometry::boolean::Operation;
using geometry::boolean::Solver;

enum Mode { Union, Subtract, Intersect, Split };

struct MeshDeleter {
  void operator()(Mesh *mesh) const
  {
    BKE_id_free(nullptr, mesh);
  }
};

using OwnedMesh = std::unique_ptr<Mesh, MeshDeleter>;
using OwnedBMesh = std::unique_ptr<BMesh, decltype(&BM_mesh_free)>;

struct Island {
  Vector<BMVert *> verts;
  Vector<BMEdge *> edges;
  Vector<BMFace *> faces;
};

struct Operand {
  OwnedMesh mesh;
  bool closed = false;
};

struct Settings {
  Mode mode;
  Solver solver;
  bool keep_cutter;
  bool swap_cutter;
  bool invert;
  bool intersect_with_cutter;
  bool merge_results;
  bool limited_dissolve;
  bool dissolve_per_step;

  explicit Settings(PointerRNA *ptr)
      : mode(Mode(RNA_enum_get(ptr, "operation_mode"))),
        solver(Solver(RNA_enum_get(ptr, "solver"))),
        keep_cutter(RNA_boolean_get(ptr, "keep_cutter")),
        swap_cutter(RNA_boolean_get(ptr, "swap_cutter")),
        invert(RNA_boolean_get(ptr, "invert")),
        intersect_with_cutter(RNA_boolean_get(ptr, "intersect_with_cutter")),
        merge_results(RNA_boolean_get(ptr, "merge_results")),
        limited_dissolve(RNA_boolean_get(ptr, "limited_dissolve")),
        dissolve_per_step(RNA_boolean_get(ptr, "dissolve_per_iteration"))
  {
  }

  bool can_keep_cutter() const
  {
    return mode == Split || (mode == Subtract && !swap_cutter) ||
           (mode == Intersect && intersect_with_cutter);
  }
};

static bool cool_boolean_poll(bContext *C)
{
  return ED_operator_editmesh(C) &&
         id_cast<Mesh *>(CTX_data_edit_object(C)->data)->solid_storage == nullptr;
}

static BMVert *active_vertex(BMesh &bm)
{
  const auto *active = static_cast<const BMEditSelection *>(bm.selected.last);
  if (active && BM_elem_flag_test(active->ele, BM_ELEM_SELECT)) {
    switch (active->htype) {
      case BM_VERT:
        return reinterpret_cast<BMVert *>(active->ele);
      case BM_EDGE:
        return reinterpret_cast<BMEdge *>(active->ele)->v1;
      case BM_FACE:
        return BM_FACE_FIRST_LOOP(reinterpret_cast<BMFace *>(active->ele))->v;
    }
  }
  if (BMFace *face = BM_mesh_active_face_get(&bm, false, true)) {
    return BM_FACE_FIRST_LOOP(face)->v;
  }
  return nullptr;
}

static bool selected_visible(const BMVert *vert)
{
  return BM_elem_flag_test(vert, BM_ELEM_SELECT) && !BM_elem_flag_test(vert, BM_ELEM_HIDDEN);
}

static Vector<Island> selected_islands(BMesh &bm)
{
  Map<BMVert *, int> owners;
  Vector<Island> islands;
  BMIter iter;
  BMVert *seed;
  BM_ITER_MESH (seed, &iter, &bm, BM_VERTS_OF_MESH) {
    if (!selected_visible(seed) || owners.contains(seed)) {
      continue;
    }
    const int id = islands.size();
    islands.append({});
    Island &island = islands.last();
    island.verts.append(seed);
    owners.add_new(seed, id);
    for (int i = 0; i < island.verts.size(); i++) {
      BMVert *vert = island.verts[i];
      BMIter incident;
      BMEdge *edge;
      BM_ITER_ELEM (edge, &incident, vert, BM_EDGES_OF_VERT) {
        BMVert *other = BM_edge_other_vert(edge, vert);
        if (!BM_elem_flag_test(edge, BM_ELEM_HIDDEN) && selected_visible(other) &&
            owners.add(other, id))
        {
          island.verts.append(other);
        }
      }
    }
  }

  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    const int owner = owners.lookup_default(edge->v1, -1);
    if (owner >= 0 && owner == owners.lookup_default(edge->v2, -1) &&
        !BM_elem_flag_test(edge, BM_ELEM_HIDDEN))
    {
      islands[owner].edges.append(edge);
    }
  }
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    if (BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
      continue;
    }
    const int owner = owners.lookup_default(BM_FACE_FIRST_LOOP(face)->v, -1);
    if (owner < 0) {
      continue;
    }
    BMIter corners;
    BMLoop *corner;
    bool included = true;
    BM_ITER_ELEM (corner, &corners, face, BM_LOOPS_OF_FACE) {
      if (owners.lookup_default(corner->v, -1) != owner ||
          BM_elem_flag_test(corner->e, BM_ELEM_HIDDEN))
      {
        included = false;
        break;
      }
    }
    if (included) {
      islands[owner].faces.append(face);
    }
  }
  islands.remove_if([](const Island &island) { return island.faces.is_empty(); });
  return islands;
}

static OwnedBMesh new_bmesh(const BMAllocTemplate &allocsize)
{
  BMeshCreateParams params{};
  params.use_toolflags = true;
  return {BM_mesh_create(&allocsize, &params), BM_mesh_free};
}

static Operand separate_operand(BMesh &bm, Island &island, const Mesh &mesh_settings)
{
  BMAllocTemplate alloc{};
  alloc.totvert = island.verts.size();
  alloc.totedge = island.edges.size();
  alloc.totface = island.faces.size();
  for (const BMFace *face : island.faces) {
    alloc.totloop += face->len;
  }
  OwnedBMesh part = new_bmesh(alloc);
  BM_mesh_copy_init_customdata(part.get(), &bm, &alloc);
  BM_mesh_copy_arrays(&bm,
                      part.get(),
                      island.verts.data(),
                      island.verts.size(),
                      island.edges.data(),
                      island.edges.size(),
                      island.faces.data(),
                      island.faces.size());
  BM_mesh_normals_update(part.get());
  BM_mesh_elem_hflag_enable_all(part.get(), BM_ALL_NOLOOP, BM_ELEM_SELECT, false);
  BMO_op_callf(part.get(), BMO_FLAG_DEFAULTS, "recalc_face_normals faces=%hf", BM_ELEM_SELECT);
  BM_mesh_elem_hflag_disable_all(part.get(), BM_ALL_NOLOOP, BM_ELEM_SELECT, false);
  bool closed = true;
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, part.get(), BM_EDGES_OF_MESH) {
    closed &= BM_edge_is_manifold(edge);
  }
  const BMeshToMeshParams params{};
  return {OwnedMesh(BKE_mesh_from_bmesh_nomain(part.get(), &params, &mesh_settings)), closed};
}

static OwnedMesh dissolve_result(OwnedMesh mesh)
{
  if (!mesh || !mesh->faces_num) {
    return mesh;
  }
  const BMAllocTemplate alloc = BMALLOC_TEMPLATE_FROM_ME(mesh.get());
  OwnedBMesh bm = new_bmesh(alloc);
  BMeshFromMeshParams from{};
  from.calc_face_normal = from.calc_vert_normal = true;
  BM_mesh_bm_from_me(bm.get(), mesh.get(), &from);
  BM_mesh_elem_hflag_enable_all(bm.get(), BM_ALL_NOLOOP, BM_ELEM_SELECT, false);
  if (!BMO_op_callf(bm.get(),
                    BMO_FLAG_DEFAULTS,
                    "dissolve_limit edges=%he verts=%hv angle_limit=%f use_dissolve_boundaries=%b "
                    "delimit=%i",
                    BM_ELEM_SELECT,
                    BM_ELEM_SELECT,
                    float(M_PI / 36),
                    false,
          BMO_DELIM_NORMAL))
  {
    return {};
  }
  BMeshToMeshParams params{};
  return OwnedMesh(BKE_mesh_from_bmesh_nomain(bm.get(), &params, mesh.get()));
}

static const char *solver_error(const BooleanErrorType error)
{
  switch (error) {
    case BooleanErrorType::NonManifold:
      return N_("The Manifold solver requires closed manifold operands");
    case BooleanErrorType::ResultTooBig:
      return N_("The Boolean result exceeds the solver's mesh size limit");
    case BooleanErrorType::SolverNotAvailable:
      return N_("The selected Boolean solver is unavailable in this build");
    default:
      return N_("The solver could not compute the Boolean");
  }
}

static OwnedMesh solve_pair(const Mesh &first,
                            const Operand &second,
                            Operation operation,
                            const bool invert,
                            const Settings &settings,
                            const char *&error)
{
  OwnedMesh inverted;
  if (invert) {
    if (second.closed) {
      operation = Operation::Intersect;
    }
    else {
      /* An open cutter separates two sides by its winding. */
      inverted.reset(BKE_mesh_copy_for_eval(*second.mesh));
      bke::mesh_flip_faces(*inverted, IndexMask(inverted->faces_num));
    }
  }
  const Mesh &rhs = inverted ? *inverted : *second.mesh;
  if (!first.faces_num || !rhs.faces_num) {
    if (operation == Operation::Intersect) {
      return OwnedMesh(BKE_mesh_new_nomain(0, 0, 0, 0));
    }
    return OwnedMesh(
        BKE_mesh_copy_for_eval(operation == Operation::Union && !first.faces_num ? rhs : first));
  }

  const std::array<const Mesh *, 2> meshes{&first, &rhs};
  std::array<float4x4, 2> transforms{float4x4::identity(), float4x4::identity()};
  std::array<Array<short>, 2> material_remaps{};
  geometry::boolean::BooleanOpParameters params{};
  params.boolean_mode = operation;
  params.no_nested_components = false;
  BooleanError result_error;
  OwnedMesh result(geometry::boolean::mesh_boolean(
      meshes, transforms, material_remaps, params, settings.solver, nullptr, &result_error));
  if (result_error.type != BooleanErrorType::NoError || !result) {
    error = solver_error(result_error.type);
    return {};
  }
  if (settings.limited_dissolve && settings.dissolve_per_step) {
    result = dissolve_result(std::move(result));
    if (!result) {
      error = N_("Limited dissolve failed on a Boolean result");
    }
  }
  return result;
}

static Vector<OwnedMesh> solve_islands(const Span<Operand> operands,
                                       const Settings &settings,
                                       const char *&error)
{
  const Operand &cutter = operands.first();
  Vector<OwnedMesh> results;
  if (settings.mode == Union || (settings.mode == Subtract && settings.swap_cutter) ||
      (settings.mode == Intersect && !settings.intersect_with_cutter))
  {
    const Operation op = settings.mode == Union    ? Operation::Union :
                         settings.mode == Subtract ? Operation::Difference :
                                                     Operation::Intersect;
    OwnedMesh accumulator;
    for (const Operand &target : operands.drop_front(1)) {
      const Mesh &first = accumulator ? *accumulator : *cutter.mesh;
      accumulator = solve_pair(
          first, target, op, settings.mode == Subtract && settings.invert, settings, error);
      if (!accumulator) {
        return {};
      }
    }
    results.append(std::move(accumulator));
  }
  else {
    const Operation op = settings.mode == Intersect ? Operation::Intersect : Operation::Difference;
    for (const Operand &target : operands.drop_front(1)) {
      auto result = solve_pair(
          *target.mesh, cutter, op, settings.mode == Subtract && settings.invert, settings, error);
      if (!result) {
        return {};
      }
      results.append(std::move(result));
      if (settings.mode == Split) {
        auto inside = solve_pair(
            *target.mesh, cutter, Operation::Difference, true, settings, error);
        if (!inside) {
          return {};
        }
        results.append(std::move(inside));
      }
    }
    if (settings.mode != Split && settings.merge_results && results.size() > 1) {
      OwnedMesh merged = std::move(results.first());
      for (OwnedMesh &piece : results.as_mutable_span().drop_front(1)) {
        const Operand operand{std::move(piece), false};
        merged = solve_pair(*merged, operand, Operation::Union, false, settings, error);
        if (!merged) {
          return {};
        }
      }
      results.clear();
      results.append(std::move(merged));
    }
  }
  if (settings.limited_dissolve && !settings.dissolve_per_step) {
    for (OwnedMesh &result : results) {
      result = dissolve_result(std::move(result));
      if (!result) {
        error = N_("Limited dissolve failed on a Boolean result");
        return {};
      }
    }
  }
  return results;
}

static void remove_island(BMesh &bm, const Island &island)
{
  for (BMFace *face : island.faces) {
    BM_face_kill(&bm, face);
  }
  for (BMEdge *edge : island.edges) {
    if (BM_edge_is_wire(edge)) {
      BM_edge_kill(&bm, edge);
    }
  }
  for (BMVert *vert : island.verts) {
    if (!vert->e) {
      BM_vert_kill(&bm, vert);
    }
  }
}

static wmOperatorStatus cool_boolean_exec(bContext *C, wmOperator *op)
{
  Mesh &mesh = *id_cast<Mesh *>(CTX_data_edit_object(C)->data);
  if (mesh.key) {
    BKE_report(op->reports, RPT_ERROR, "Cool Bool cannot transfer mesh shape keys");
    return OPERATOR_CANCELLED;
  }
  BMEditMesh *em = mesh.runtime->edit_mesh.get();
  /* Keep the live edit mesh available until all cuts and cleanup succeed. */
  OwnedBMesh staged(BM_mesh_copy(em->bm), BM_mesh_free);
  Vector<Island> islands = selected_islands(*staged);
  if (islands.size() < 2) {
    BKE_report(op->reports, RPT_WARNING, "Select at least two mesh islands with faces");
    return OPERATOR_CANCELLED;
  }
  if (BMVert *active = active_vertex(*staged)) {
    for (const int i : islands.index_range()) {
      if (islands[i].verts.as_span().contains(active)) {
        std::swap(islands[0], islands[i]);
        break;
      }
    }
  }
  const Settings settings(op->ptr);
  Vector<Operand> operands;
  for (Island &island : islands) {
    Operand operand = separate_operand(*staged, island, mesh);
    if (settings.solver == Solver::Manifold && !operand.closed) {
      BKE_report(op->reports, RPT_ERROR, solver_error(BooleanErrorType::NonManifold));
      return OPERATOR_CANCELLED;
    }
    operands.append(std::move(operand));
  }

  const char *error = nullptr;
  const Vector<OwnedMesh> results = solve_islands(operands, settings, error);
  if (results.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, error ? error : N_("Cool Bool could not produce a result"));
    return OPERATOR_CANCELLED;
  }
  const bool keep_cutter = settings.keep_cutter && settings.can_keep_cutter();
  for (const Island &island : islands.as_span().drop_front(keep_cutter ? 1 : 0)) {
    remove_island(*staged, island);
  }
  BM_select_history_clear(staged.get());
  const BMeshFromMeshParams from{};
  for (const OwnedMesh &result : results) {
    if (result->verts_num > 0) {
      BM_mesh_bm_from_me(staged.get(), result.get(), &from);
    }
  }
  BM_mesh_free(em->bm);
  em->bm = staged.release();
  EDBM_flag_disable_all(em, BM_ELEM_SELECT);
  EDBMUpdate_Params update{};
  update.is_destructive = update.calc_looptris = update.calc_normals = true;
  EDBM_update(&mesh, &update);
  return OPERATOR_FINISHED;
}

static void cool_boolean_ui(bContext * /*C*/, wmOperator *op)
{
  ui::Layout &layout = *op->layout;
  const Settings settings(op->ptr);
  layout.prop(op->ptr, "operation_mode", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  layout.prop(op->ptr, "solver", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  if (settings.mode == Subtract) {
    layout.prop(op->ptr, "swap_cutter", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    layout.prop(op->ptr, "invert", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  if (settings.mode == Intersect) {
    layout.prop(op->ptr, "intersect_with_cutter", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  if ((settings.mode == Subtract && !settings.swap_cutter) ||
      (settings.mode == Intersect && settings.intersect_with_cutter))
  {
    layout.prop(op->ptr, "merge_results", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  if (settings.can_keep_cutter()) {
    layout.prop(op->ptr, "keep_cutter", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  layout.prop(op->ptr, "limited_dissolve", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  if (settings.limited_dissolve) {
    layout.prop(op->ptr, "dissolve_per_iteration", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
}

}  // namespace

void MESH_OT_cool_boolean(wmOperatorType *ot)
{
  static const EnumPropertyItem modes[] = {
      {Union, "UNION", 0, "Union", "Combine the selected islands"},
      {Subtract, "SUBTRACT", 0, "Subtract", "Cut the active island out of the other islands"},
      {Intersect, "INTERSECT", 0, "Intersect", "Keep the overlap between the selected islands"},
      {Split, "SPLIT", 0, "Split", "Keep both pieces of each target island"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem solvers[] = {
      {int(Solver::Float), "FLOAT", 0, "Fast", "Floating-point solver for simpler cuts"},
      {int(Solver::MeshArr),
       "EXACT",
       0,
       "Exact",
       "Exact solver for overlapping or coplanar faces"},
      {int(Solver::Manifold),
       "MANIFOLD",
       0,
       "Manifold",
       "Fast solver for closed manifold geometry"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Cool Bool";
  ot->idname = "MESH_OT_cool_boolean";
  ot->description = "Boolean selected mesh islands with the active island as the cutter";
  ot->poll = cool_boolean_poll;
  ot->exec = cool_boolean_exec;
  ot->ui = cool_boolean_ui;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_enum(ot->srna, "operation_mode", modes, Union, "Operation", "Boolean operation");
  RNA_def_enum(ot->srna, "solver", solvers, int(Solver::MeshArr), "Solver", "Boolean solver");
  RNA_def_boolean(ot->srna, "keep_cutter", false, "Keep Cutter", "Keep the active cutter island");
  RNA_def_boolean(
      ot->srna, "swap_cutter", false, "Swap Cutter", "Subtract targets from the active island");
  RNA_def_boolean(ot->srna, "invert", false, "Invert", "Keep the opposite side of the cutter");
  RNA_def_boolean(ot->srna,
                  "intersect_with_cutter",
                  false,
                  "Intersect with Cutter",
                  "Intersect each target with the cutter separately");
  RNA_def_boolean(
      ot->srna, "merge_results", false, "Merge Results", "Union the separate target results");
  RNA_def_boolean(ot->srna,
                  "limited_dissolve",
                  true,
                  "Limited Dissolve",
                  "Dissolve edges between near-coplanar faces");
  RNA_def_boolean(ot->srna,
                  "dissolve_per_iteration",
                  true,
                  "Per Iteration",
                  "Dissolve after each Boolean operation");
}

}  // namespace blender
