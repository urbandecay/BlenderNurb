/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <algorithm>
#include <bit>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>

#include "BLI_kdopbvh.hh"
#include "BLI_listbase.h"
#include "BLI_map.hh"
#include "BLI_math_geom.h"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_string_utf8.h"
#include "BLI_vector.hh"
#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_layer.hh"
#include "BKE_mesh.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"

#include "ED_mesh.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "GPU_immediate.hh"
#include "GPU_state.hh"

#include "MEM_guardedalloc.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface_c.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"
#include "tools/bmesh_boolean.hh"
#include "tools/bmesh_edgesplit.hh"
#include "tools/bmesh_intersect.hh"

namespace blender {
namespace {

constexpr char panel_id[] = "VIEW3D_PT_edge_project_knife";
constexpr char face_layer_name[] = ".edge_project_knife_role";
using OwnedBMesh = std::unique_ptr<BMesh, decltype(&BM_mesh_free)>;
using OwnedTree = std::unique_ptr<BVHTree, decltype(&BLI_bvhtree_free)>;

enum FaceRole { Hidden, Other, Target, Cutter };
enum FaceSolver { Float, Exact };
const EnumPropertyItem solver_items[] = {
    {Exact, "EXACT", 0, "Exact", "Handle coplanar faces and overlapping geometry"},
    {Float, "FLOAT", 0, "Float", "Use the faster floating-point intersection solver"},
    {0, nullptr, 0, nullptr, nullptr},
};

struct CutSettings {
  bool separate = true;
  bool fill = false;
};

struct PanelSettings {
  CutSettings cut;
  FaceSolver solver = Exact;
};

static PanelSettings panel_settings;

static bool edit_mesh_poll(bContext *C)
{
  return ED_operator_editmesh(C) && !id_cast<Mesh *>(CTX_data_edit_object(C)->data)->solid_storage;
}

static CutSettings operator_settings(const wmOperator &op)
{
  return {RNA_boolean_get(op.ptr, "separate_split"), RNA_boolean_get(op.ptr, "fill_faces")};
}

static void define_settings(wmOperatorType &ot)
{
  RNA_def_boolean(ot.srna, "separate_split", true, "Separate Split", "Disconnect the cut seam");
  RNA_def_boolean(
      ot.srna, "fill_faces", false, "Fill Faces", "Cap holes in the cut target islands");
}

static void mesh_commit(Object &object, OwnedBMesh mesh)
{
  BMEditMesh &edit = *BKE_editmesh_from_object(&object);
  BM_mesh_elem_hflag_disable_all(mesh.get(), BM_VERT | BM_EDGE | BM_FACE, BM_ELEM_SELECT, false);
  BM_select_history_clear(mesh.get());
  BM_mesh_free(edit.bm);
  edit.bm = mesh.release();
  EDBM_uvselect_clear(&edit);
  EDBMUpdate_Params update{};
  update.calc_looptris = update.calc_normals = update.is_destructive = true;
  EDBM_update(id_cast<Mesh *>(object.data), &update);
}

static bool visible_selected(const BMHeader &element)
{
  return (element.hflag & (BM_ELEM_SELECT | BM_ELEM_HIDDEN)) == BM_ELEM_SELECT;
}

static std::string add_face_roles(BMesh &bm)
{
  std::string name = face_layer_name;
  for (int suffix = 1; CustomData_get_named_layer_index_notype(&bm.pdata, name) != -1; suffix++) {
    name = std::string(face_layer_name) + std::to_string(suffix);
  }
  BM_data_layer_add_named(&bm, &bm.pdata, CD_PROP_INT32, name);
  return name;
}

template<typename Element> static int &role(Element *element, const int offset)
{
  return *static_cast<int *>(BM_ELEM_CD_GET_VOID_P(element, offset));
}

static void hide_other_faces(BMesh &bm, const int offset)
{
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    const int value = role(face, offset);
    BM_elem_flag_set(face, BM_ELEM_HIDDEN, value != Target && value != Cutter);
  }
}

static void restore_face_visibility(BMesh &bm, const int offset)
{
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    BM_elem_flag_set(face, BM_ELEM_HIDDEN, role(face, offset) == Hidden);
  }
}

static bool is_target_seam(BMEdge &edge, const int offset)
{
  if (!edge.l || BM_elem_flag_test(&edge, BM_ELEM_HIDDEN)) {
    return false;
  }
  const BMLoop *loop = edge.l;
  int faces = 0;
  do {
    if (role(loop->f, offset) != Target) {
      return false;
    }
    faces++;
    loop = loop->radial_next;
  } while (loop != edge.l);
  return faces >= 2;
}

static void split_and_fill(BMesh &bm,
                           const Span<BMEdge *> seams,
                           const CutSettings &settings,
                           const int face_role)
{
  if (!settings.separate || seams.is_empty()) {
    return;
  }
  BM_mesh_elem_hflag_disable_all(&bm, BM_EDGE | BM_VERT, BM_ELEM_TAG, false);
  for (BMEdge *edge : seams) {
    BM_elem_flag_enable(edge, BM_ELEM_TAG);
  }
  BM_mesh_edgesplit(&bm, false, true, false);
  if (settings.fill) {
    /* Only fill boundaries belonging to the target islands. */
    Vector<BMHeader *> boundaries;
    BMIter iter;
    BMEdge *edge;
    BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
      if (BM_edge_is_boundary(edge) && role(edge->l->f, face_role) == Target) {
        boundaries.append(&edge->head);
      }
    }
    if (!boundaries.is_empty()) {
      BMOperator fill;
      BMO_op_initf(&bm, &fill, BMO_FLAG_DEFAULTS, "holes_fill sides=%i", 0);
      BMO_slot_buffer_from_array(
          &fill, BMO_slot_get(fill.slots_in, "edges"), boundaries.data(), boundaries.size());
      BMO_op_exec(&bm, &fill);
      BMO_op_finish(&bm, &fill);
    }
  }
}

static ARegion *view_window_region(const bContext *C)
{
  ARegion *region = CTX_wm_region(C);
  if (region && region->regiontype == RGN_TYPE_WINDOW && region->regiondata) {
    return region;
  }
  ScrArea *area = CTX_wm_area(C);
  if (area && area->spacetype == SPACE_VIEW3D) {
    return BKE_area_find_region_type(area, RGN_TYPE_WINDOW);
  }
  return nullptr;
}

struct KnifeProjection {
  ViewContext vc;
  View3D auto_view{};
  RegionView3D rv3d{};
  ARegion projected_region{};
  bke::ARegionRuntime runtime{};

  KnifeProjection(bContext *C, ARegion &region) : vc(em_setup_viewcontext(C))
  {
    const auto &original = *static_cast<const RegionView3D *>(region.regiondata);
    copy_m4_m4(rv3d.winmat, original.winmat);
    copy_m4_m4(rv3d.viewmat, original.viewmat);
    copy_m4_m4(rv3d.viewinv, original.viewinv);
    copy_m4_m4(rv3d.persmat, original.persmat);
    copy_m4_m4(rv3d.persinv, original.persinv);
    rv3d.persp = original.persp;
    rv3d.is_persp = original.is_persp;
    rv3d.rflag = original.rflag & RV3D_CLIPPING;
    std::memcpy(rv3d.clip, original.clip, sizeof(rv3d.clip));
    projected_region.runtime = &runtime;
    projected_region.regiondata = &rv3d;
    projected_region.winx = region.winx;
    projected_region.winy = region.winy;
    vc.region = &projected_region;
    vc.rv3d = &rv3d;
  }

  void set_orthographic(const float3 center, const float3 direction, const float extent)
  {
    const float3 z = -direction;
    const float3 up = std::abs(z.z) > 0.9f ? float3(0, 1, 0) : float3(0, 0, 1);
    const float3 x = math::normalize(math::cross(up, z));
    const float3 y = math::cross(z, x);
    const float4x4 inverse(float4(x, 0), float4(y, 0), float4(z, 0), float4(center, 1));
    const float4x4 matrix = math::invert(inverse);
    const float4x4 projection = math::projection::orthographic(
        -extent, extent, -extent, extent, -4.0f * extent, 4.0f * extent);
    copy_m4_m4(rv3d.viewinv, inverse.ptr());
    copy_m4_m4(rv3d.viewmat, matrix.ptr());
    copy_m4_m4(rv3d.winmat, projection.ptr());
    mul_m4_m4m4(rv3d.persmat, rv3d.winmat, rv3d.viewmat);
    invert_m4_m4(rv3d.persinv, rv3d.persmat);
    rv3d.is_persp = false;
    rv3d.persp = RV3D_ORTHO;
    rv3d.rflag &= ~RV3D_CLIPPING;
    auto_view.clip_start = extent * 0.0001f;
    auto_view.clip_end = extent * 8.0f;
    vc.v3d = &auto_view;
    /* Resolution of the transient projection, independent of the editor's pixel size. */
    projected_region.winx = projected_region.winy = 4096;
  }

  bool project(const float3 point, float2 &result) const
  {
    return ED_view3d_project_float_global(
               &projected_region, point, result, V3D_PROJ_TEST_CLIP_ZERO) == V3D_PROJ_RET_OK &&
           std::isfinite(result.x) && std::isfinite(result.y);
  }
};

struct CutterInputs {
  Vector<Vector<float3>> polylines;
  Vector<float3> source_lines;
};

static CutterInputs collect_cutters(BMesh &bm, const Object &object, const int offset)
{
  Map<BMVert *, Vector<BMEdge *, 2>> adjacency;
  Vector<BMEdge *> cutters;
  CutterInputs inputs;
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    if (!visible_selected(edge->head)) {
      continue;
    }
    bool is_target_boundary = false;
    BMIter faces;
    BMFace *face;
    BM_ITER_ELEM (face, &faces, edge, BM_FACES_OF_EDGE) {
      if (role(face, offset) == Target) {
        is_target_boundary = true;
        break;
      }
    }
    if (!is_target_boundary) {
      cutters.append(edge);
      adjacency.lookup_or_add_default(edge->v1).append(edge);
      adjacency.lookup_or_add_default(edge->v2).append(edge);
      inputs.source_lines.append(
          math::transform_point(object.object_to_world(), float3(edge->v1->co)));
      inputs.source_lines.append(
          math::transform_point(object.object_to_world(), float3(edge->v2->co)));
    }
  }

  Set<BMEdge *> visited;
  const auto follow_chain = [&](BMVert *vert, BMEdge *next) {
    Vector<float3> points;
    points.append(math::transform_point(object.object_to_world(), float3(vert->co)));
    while (next && visited.add(next)) {
      BMEdge *previous = next;
      vert = BM_edge_other_vert(next, vert);
      points.append(math::transform_point(object.object_to_world(), float3(vert->co)));
      const Span<BMEdge *> incident = adjacency.lookup(vert);
      next = incident.size() == 2 ? incident[int(incident[0] == previous)] : nullptr;
    }
    if (points.size() > 1) {
      inputs.polylines.append(std::move(points));
    }
  };
  for (BMEdge *cutter : cutters) {
    for (BMVert *end : {cutter->v1, cutter->v2}) {
      if (adjacency.lookup(end).size() != 2) {
        follow_chain(end, cutter);
      }
    }
  }
  for (BMEdge *cutter : cutters) {
    if (!visited.contains(cutter)) {
      follow_chain(cutter->v1, cutter);
    }
  }
  return inputs;
}

static bool make_auto_projection(KnifeProjection &projection,
                                 BMEditMesh &mesh,
                                 const Object &object,
                                 const Span<float3> source,
                                 const int offset)
{
  float3 min(FLT_MAX), max(-FLT_MAX);
  double3 sum(0.0);
  for (const float3 point : source) {
    sum += double3(point);
    math::min_max(point, min, max);
  }
  const float3 source_center(sum / double(source.size()));
  float nearest_distance = FLT_MAX;
  float3 direction(0.0f);
  for (const auto &tri : mesh.looptris) {
    if (role(tri[0]->f, offset) != Target) {
      continue;
    }
    float3 coords[3];
    for (int i = 0; i < 3; i++) {
      coords[i] = math::transform_point(object.object_to_world(), float3(tri[i]->v->co));
      math::min_max(coords[i], min, max);
    }
    const float3 normal = math::cross(coords[1] - coords[0], coords[2] - coords[0]);
    if (math::length_squared(normal) == 0.0f) {
      continue;
    }
    float3 nearest;
    closest_on_tri_to_point_v3(nearest, source_center, coords[0], coords[1], coords[2]);
    const float distance = math::distance_squared(nearest, source_center);
    if (distance < nearest_distance) {
      nearest_distance = distance;
      direction = distance > 1e-14f ? math::normalize(nearest - source_center) :
                                      -math::normalize(normal);
    }
  }
  const float extent = math::length(max - min);
  if (nearest_distance == FLT_MAX || !std::isfinite(extent) || extent <= 0.0f) {
    return false;
  }
  projection.set_orthographic((min + max) * 0.5f, direction, extent);
  return true;
}

struct ScreenSegment {
  float2 a;
  float2 b;
};

static Vector<BMEdge *> projected_seams(BMesh &bm,
                                        const Object &object,
                                        const KnifeProjection &projection,
                                        const Span<ScreenSegment> segments,
                                        const Set<BMEdge *> &original_edges,
                                        const int offset)
{
  constexpr float tolerance = 0.75f;
  constexpr float tolerance_squared = tolerance * tolerance;
  OwnedTree tree(BLI_bvhtree_new(segments.size(), tolerance, 4, 6), BLI_bvhtree_free);
  for (const int i : segments.index_range()) {
    const float3 points[] = {float3(segments[i].a, 0), float3(segments[i].b, 0)};
    BLI_bvhtree_insert(tree.get(), i, points[0], 2);
  }
  BLI_bvhtree_balance(tree.get());

  Array<Vector<BMEdge *, 2>> fresh(segments.size());
  Array<Vector<BMEdge *, 2>> coincident(segments.size());
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    if (!is_target_seam(*edge, offset)) {
      continue;
    }
    float2 a, b;
    if (!projection.project(math::transform_point(object.object_to_world(), float3(edge->v1->co)),
                            a) ||
        !projection.project(math::transform_point(object.object_to_world(), float3(edge->v2->co)),
                            b))
    {
      continue;
    }
    BLI_bvhtree_range_query_cpp(
        *tree,
        float3((a + b) * 0.5f, 0),
        tolerance,
        [&](const int i, const float3 &, const float) {
          const ScreenSegment &segment = segments[i];
          if (dist_squared_to_line_segment_v2(a, segment.a, segment.b) <= tolerance_squared &&
              dist_squared_to_line_segment_v2(b, segment.a, segment.b) <= tolerance_squared)
          {
            (original_edges.contains(edge) ? coincident[i] : fresh[i]).append(edge);
          }
        });
  }
  Set<BMEdge *> seen;
  Vector<BMEdge *> seams;
  for (const int i : segments.index_range()) {
    for (BMEdge *edge : fresh[i].is_empty() ? coincident[i] : fresh[i]) {
      if (seen.add(edge)) {
        seams.append(edge);
      }
    }
  }
  return seams;
}

struct ProjectedCut {
  OwnedBMesh mesh{nullptr, BM_mesh_free};
  Vector<float3> source_lines;
  Vector<float3> cut_lines;
  int seam_count = 0;
};

static std::string selected_elements(BMesh &bm)
{
  std::string selection;
  selection.reserve(bm.totvert + bm.totedge + bm.totface);
  for (const char domain : {BM_VERTS_OF_MESH, BM_EDGES_OF_MESH, BM_FACES_OF_MESH}) {
    BMIter iter;
    BMElem *element;
    BM_ITER_MESH (element, &iter, &bm, domain) {
      selection += BM_elem_flag_test(element, BM_ELEM_SELECT) ? '1' : '0';
    }
  }
  return selection;
}

static bool restore_selection(BMesh &bm, const StringRef selection)
{
  if (selection.is_empty()) {
    return true;
  }
  if (selection.size() != bm.totvert + bm.totedge + bm.totface) {
    return false;
  }
  int index = 0;
  auto restore = [&](const char domain) {
    int count = 0;
    BMIter iter;
    BMElem *element;
    BM_ITER_MESH (element, &iter, &bm, domain) {
      const bool selected = selection[index++] == '1' &&
                            !BM_elem_flag_test(element, BM_ELEM_HIDDEN);
      BM_elem_flag_set(element, BM_ELEM_SELECT, selected);
      count += selected;
    }
    return count;
  };
  bm.totvertsel = restore(BM_VERTS_OF_MESH);
  bm.totedgesel = restore(BM_EDGES_OF_MESH);
  bm.totfacesel = restore(BM_FACES_OF_MESH);
  BM_select_history_validate(&bm);
  return true;
}

static bool prepare_projected_cut(bContext *C, const wmOperator &op, ProjectedCut &result)
{
  Object &object = *CTX_data_edit_object(C);
  ARegion *region = view_window_region(C);
  if (!region || !region->regiondata || region->winx <= 0 || region->winy <= 0) {
    BKE_report(op.reports, RPT_WARNING, "Run Edge Project & Knife from a 3D Viewport");
    return false;
  }
  const BMEditMesh &original = *BKE_editmesh_from_object(&object);
  OwnedBMesh staged(BM_mesh_copy(original.bm), BM_mesh_free);
  if (!restore_selection(*staged, RNA_string_get(op.ptr, "preview_selection"))) {
    BKE_report(op.reports, RPT_WARNING, "The geometry has changed since Preview Cut");
    return false;
  }
  const std::string layer = add_face_roles(*staged);
  const int offset = CustomData_get_offset_named(&staged->pdata, CD_PROP_INT32, layer);
  int targets = 0;
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, staged.get(), BM_FACES_OF_MESH) {
    role(face, offset) = visible_selected(face->head)            ? Target :
                         BM_elem_flag_test(face, BM_ELEM_HIDDEN) ? Hidden :
                                                                   Other;
    targets += role(face, offset) == Target;
  }
  if (targets == 0) {
    BKE_report(op.reports, RPT_WARNING, "Select the target faces to cut");
    return false;
  }

  CutterInputs cutters = collect_cutters(*staged, object, offset);
  if (cutters.polylines.is_empty()) {
    BKE_report(
        op.reports, RPT_WARNING, "Select cutter edges apart from the target face boundaries");
    return false;
  }

  BMEditMesh edit{};
  edit.bm = staged.get();
  edit.selectmode = original.selectmode;
  hide_other_faces(*staged, offset);
  BKE_editmesh_looptris_and_normals_calc(&edit);

  KnifeProjection projection(C, *region);
  if (!RNA_boolean_get(op.ptr, "use_view") &&
      !make_auto_projection(projection, edit, object, cutters.source_lines, offset))
  {
    BKE_report(
        op.reports, RPT_WARNING, "The selected faces do not provide a projection direction");
    return false;
  }
  ED_view3d_init_mats_rv3d(&object, &projection.rv3d);

  Vector<Vector<float2>> screen_paths;
  Vector<ScreenSegment> screen_segments;
  for (const Vector<float3> &path : cutters.polylines) {
    Vector<float2> points;
    for (const float3 point : path) {
      float2 screen;
      if (!projection.project(point, screen)) {
        BKE_report(
            op.reports, RPT_WARNING, "Move the view so the cutter is clear of the camera plane");
        return false;
      }
      if (points.is_empty() || math::distance_squared(points.last(), screen) > 1e-8f) {
        if (!points.is_empty()) {
          screen_segments.append({points.last(), screen});
        }
        points.append(screen);
      }
    }
    if (points.size() > 1) {
      screen_paths.append(std::move(points));
    }
  }
  if (screen_segments.is_empty()) {
    BKE_report(op.reports, RPT_WARNING, "The cutter edges project to a point");
    return false;
  }

  Set<BMEdge *> original_edges;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, staged.get(), BM_EDGES_OF_MESH) {
    original_edges.add_new(edge);
  }
  Vector<Span<float2>> polylines;
  for (const Vector<float2> &path : screen_paths) {
    polylines.append(path);
  }
  EDBM_mesh_knife_project(
      projection.vc, object, edit, polylines, RNA_boolean_get(op.ptr, "cut_through"));

  const Vector<BMEdge *> seams = projected_seams(
      *staged, object, projection, screen_segments, original_edges, offset);
  const CutSettings settings = operator_settings(op);
  if (seams.is_empty() || (!settings.separate && staged->totedge == original.bm->totedge &&
                           staged->totface == original.bm->totface))
  {
    BKE_report(
        op.reports, RPT_INFO, "The projected edges did not make a cut on the selected faces");
    return false;
  }
  result.source_lines = std::move(cutters.source_lines);
  for (const BMEdge *seam : seams) {
    result.cut_lines.append(math::transform_point(object.object_to_world(), float3(seam->v1->co)));
    result.cut_lines.append(math::transform_point(object.object_to_world(), float3(seam->v2->co)));
  }
  result.seam_count = seams.size();
  restore_face_visibility(*staged, offset);
  split_and_fill(*staged, seams, settings, offset);
  BM_data_layer_free_named(staged.get(), &staged->pdata, layer);
  result.mesh = std::move(staged);
  return true;
}

static wmOperatorStatus commit_projected_cut(bContext *C, wmOperator *op, ProjectedCut &result)
{
  mesh_commit(*CTX_data_edit_object(C), std::move(result.mesh));
  BKE_reportf(op->reports, RPT_INFO, "Projected %d seam edges", result.seam_count);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus project_exec(bContext *C, wmOperator *op)
{
  ProjectedCut result;
  return prepare_projected_cut(C, *op, result) ? commit_projected_cut(C, op, result) :
                                                 OPERATOR_CANCELLED;
}

struct Preview {
  ProjectedCut result;
  BMesh *original;
  uint object_id;
  uint64_t geometry;
  float4x4 transform;
  ARegion *region;
  ARegionType *region_type;
  void *handle;
};

/** Selection can change while the preview is active. Geometry must still match the staged cut. */
static uint64_t geometry_stamp(BMesh &bm)
{
  uint64_t hash = 14695981039346656037ull;
  const auto add = [&](const uint32_t value) { hash = (hash ^ value) * 1099511628211ull; };
  add(bm.totvert);
  add(bm.totedge);
  add(bm.totface);
  BM_mesh_elem_index_ensure(&bm, BM_VERT);
  BMIter iter;
  BMVert *vert;
  BM_ITER_MESH (vert, &iter, &bm, BM_VERTS_OF_MESH) {
    for (const float coordinate : vert->co) {
      add(std::bit_cast<uint32_t>(coordinate));
    }
    add(BM_elem_flag_test(vert, BM_ELEM_HIDDEN));
  }
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    add(BM_elem_index_get(edge->v1));
    add(BM_elem_index_get(edge->v2));
    add(edge->head.hflag & (BM_ELEM_HIDDEN | BM_ELEM_SMOOTH | BM_ELEM_SEAM));
  }
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    add(face->len);
    add(face->mat_nr);
    add(face->head.hflag & (BM_ELEM_HIDDEN | BM_ELEM_SMOOTH));
    BMIter verts;
    BM_ITER_ELEM (vert, &verts, face, BM_VERTS_OF_FACE) {
      add(BM_elem_index_get(vert));
    }
  }
  return hash;
}

static void preview_lines(const Span<float3> points, const float3 color)
{
  if (points.is_empty()) {
    return;
  }
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor3fv(color);
  immBegin(GPU_PRIM_LINES, points.size());
  for (const float3 point : points) {
    immVertex3fv(pos, point);
  }
  immEnd();
  immUnbindProgram();
}

static void draw_preview(const bContext *C, ARegion *region, void *data)
{
  const Preview &preview = *static_cast<const Preview *>(data);
  if (region != preview.region || !CTX_data_edit_object(C) ||
      CTX_data_edit_object(C)->id.session_uid != preview.object_id)
  {
    return;
  }
  const GPUDepthTest depth = GPU_depth_test_get();
  const float width = GPU_line_width_get();
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_line_width(2.0f);
  preview_lines(preview.result.source_lines, float3(1.0f, 0.65f, 0.1f));
  GPU_line_width(3.0f);
  preview_lines(preview.result.cut_lines, float3(0.15f, 1.0f, 0.25f));
  GPU_line_width(width);
  GPU_depth_test(depth);
}

static std::unique_ptr<Preview> take_preview(bContext *C, wmOperator *op)
{
  std::unique_ptr<Preview> preview(static_cast<Preview *>(op->customdata));
  if (preview) {
    ED_region_draw_cb_exit(preview->region_type, preview->handle);
    if (ScrArea *area = CTX_wm_area(C)) {
      ED_area_tag_redraw(area);
    }
    ED_workspace_status_text(C, nullptr);
  }
  op->customdata = nullptr;
  return preview;
}

static void preview_cancel(bContext *C, wmOperator *op)
{
  take_preview(C, op);
}

static wmOperatorStatus preview_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  const Preview &preview = *static_cast<Preview *>(op->customdata);
  Object *object = CTX_data_edit_object(C);
  if (!object || object->id.session_uid != preview.object_id ||
      BKE_editmesh_from_object(object)->bm != preview.original)
  {
    preview_cancel(C, op);
    return OPERATOR_CANCELLED;
  }
  if (event->val == KM_PRESS) {
    if (ELEM(event->type, EVT_ESCKEY, RIGHTMOUSE)) {
      preview_cancel(C, op);
      return OPERATOR_CANCELLED;
    }
    if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER, LEFTMOUSE)) {
      std::unique_ptr<Preview> confirmed = take_preview(C, op);
      if (confirmed->geometry != geometry_stamp(*confirmed->original) ||
          confirmed->transform != object->object_to_world())
      {
        BKE_report(
            op->reports, RPT_WARNING, "The preview geometry changed. Start Preview Cut again");
        return OPERATOR_CANCELLED;
      }
      return commit_projected_cut(C, op, confirmed->result);
    }
  }
  if (ELEM(event->type,
           MIDDLEMOUSE,
           WHEELUPMOUSE,
           WHEELDOWNMOUSE,
           MOUSEMOVE,
           INBETWEEN_MOUSEMOVE,
           NDOF_MOTION,
           MOUSEPAN,
           MOUSEZOOM,
           MOUSEROTATE))
  {
    return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
  }
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus project_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  if (!RNA_boolean_get(op->ptr, "preview")) {
    return project_exec(C, op);
  }
  Object *object = CTX_data_edit_object(C);
  BMesh *bm = BKE_editmesh_from_object(object)->bm;
  RNA_string_set(op->ptr, "preview_selection", selected_elements(*bm).c_str());
  auto preview = std::make_unique<Preview>();
  if (!prepare_projected_cut(C, *op, preview->result)) {
    return OPERATOR_CANCELLED;
  }
  preview->original = bm;
  preview->object_id = object->id.session_uid;
  preview->geometry = geometry_stamp(*preview->original);
  preview->transform = object->object_to_world();
  preview->region = view_window_region(C);
  preview->region_type = preview->region->runtime->type;
  preview->handle = ED_region_draw_cb_activate(
      preview->region_type, draw_preview, preview.get(), REGION_DRAW_POST_VIEW);
  op->customdata = preview.release();
  ED_area_tag_redraw(CTX_wm_area(C));
  ED_workspace_status_text(C, IFACE_("Click or Enter to cut · Esc to cancel"));
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static Set<BMFace *> target_island(BMesh &bm)
{
  BMEditSelection selection{};
  BM_select_history_active_get(&bm, &selection);
  BMFace *active_face = bm.act_face;
  if ((bm.selectmode & SCE_SELECT_FACE) && active_face && visible_selected(active_face->head)) {
    selection.ele = reinterpret_cast<BMElem *>(active_face);
    selection.htype = BM_FACE;
  }
  Set<BMFace *> faces;
  if (!selection.ele || !visible_selected(selection.ele->head)) {
    return faces;
  }
  Set<BMVert *> visited;
  Vector<BMVert *> pending;
  if (selection.htype == BM_VERT) {
    pending.append(reinterpret_cast<BMVert *>(selection.ele));
  }
  else if (selection.htype == BM_EDGE) {
    BMEdge *edge = reinterpret_cast<BMEdge *>(selection.ele);
    pending.extend({edge->v1, edge->v2});
  }
  else if (selection.htype == BM_FACE) {
    BMIter iter;
    BMVert *vert;
    BM_ITER_ELEM (vert, &iter, selection.ele, BM_VERTS_OF_FACE) {
      pending.append(vert);
    }
  }
  for (BMVert *vert : pending) {
    visited.add(vert);
  }
  while (!pending.is_empty()) {
    BMVert *vert = pending.pop_last();
    BMIter iter;
    BMEdge *edge;
    BM_ITER_ELEM (edge, &iter, vert, BM_EDGES_OF_VERT) {
      if (!BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
        BMVert *other = BM_edge_other_vert(edge, vert);
        if (visited.add(other)) {
          pending.append(other);
        }
      }
    }
    BMFace *face;
    BM_ITER_ELEM (face, &iter, vert, BM_FACES_OF_VERT) {
      if (!BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
        faces.add(face);
      }
    }
  }
  return faces;
}

static int intersect_face_role(BMFace *face, void *data)
{
  switch (role(face, *static_cast<const int *>(data))) {
    case Cutter:
      return 0;
    case Target:
      return 1;
    default:
      return -1;
  }
}

static wmOperatorStatus cut_faces_exec(bContext *C, wmOperator *op)
{
  Object &object = *CTX_data_edit_object(C);
  OwnedBMesh staged(BM_mesh_copy(BKE_editmesh_from_object(&object)->bm), BM_mesh_free);
  const Set<BMFace *> island = target_island(*staged);
  if (island.is_empty()) {
    BKE_report(op->reports, RPT_WARNING, "Select a target vertex, edge, or face last");
    return OPERATOR_CANCELLED;
  }
  bool invertible;
  const float4x4 inverse = math::invert(object.object_to_world(), invertible);
  if (!invertible) {
    BKE_report(op->reports, RPT_WARNING, "Cut by Face needs a target with nonzero object scale");
    return OPERATOR_CANCELLED;
  }

  const std::string layer = add_face_roles(*staged);
  int offset = CustomData_get_offset_named(&staged->pdata, CD_PROP_INT32, layer);
  BMIter iter;
  BMFace *face;
  Vector<Vector<float3>> cutters;
  BM_ITER_MESH (face, &iter, staged.get(), BM_FACES_OF_MESH) {
    role(face, offset) = island.contains(face)                   ? Target :
                         BM_elem_flag_test(face, BM_ELEM_HIDDEN) ? Hidden :
                                                                   Other;
    if (role(face, offset) == Other && visible_selected(face->head)) {
      Vector<float3> points;
      BMIter verts;
      BMVert *vert;
      BM_ITER_ELEM (vert, &verts, face, BM_VERTS_OF_FACE) {
        points.append(float3(vert->co));
      }
      cutters.append(std::move(points));
    }
  }

  for (Object *source : BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
           *CTX_data_main(C), CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C)))
  {
    if (source->data == object.data) {
      continue;
    }
    const float4x4 transform = inverse * source->object_to_world();
    BMesh &other = *BKE_editmesh_from_object(source)->bm;
    BM_ITER_MESH (face, &iter, &other, BM_FACES_OF_MESH) {
      if (visible_selected(face->head)) {
        Vector<float3> points;
        BMIter verts;
        BMVert *vert;
        BM_ITER_ELEM (vert, &verts, face, BM_VERTS_OF_FACE) {
          points.append(math::transform_point(transform, float3(vert->co)));
        }
        cutters.append(std::move(points));
      }
    }
  }

  if (cutters.is_empty()) {
    BKE_report(op->reports, RPT_WARNING, "Select cutter faces disconnected from the target");
    return OPERATOR_CANCELLED;
  }
  for (const Vector<float3> &points : cutters) {
    Vector<BMVert *> verts;
    for (const float3 point : points) {
      verts.append(BM_vert_create(staged.get(), point, nullptr, BM_CREATE_NOP));
    }
    face = BM_face_create_verts(
        staged.get(), verts.data(), verts.size(), nullptr, BM_CREATE_NOP, true);
    if (face) {
      role(face, offset) = Cutter;
    }
  }

  hide_other_faces(*staged, offset);
  BMEditMesh edit{};
  edit.bm = staged.get();
  BKE_editmesh_looptris_and_normals_calc(&edit);
  BM_mesh_elem_hflag_disable_all(staged.get(), BM_EDGE, BM_ELEM_TAG, false);

  bool exact = RNA_enum_get(op->ptr, "solver") == Exact;
#ifndef WITH_GMP
  if (exact) {
    BKE_report(op->reports, RPT_WARNING, "Exact is unavailable in this build. Using Float");
    exact = false;
  }
#endif
  bool intersected = false;
  if (exact) {
    intersected = BM_mesh_boolean_knife(
        staged.get(), edit.looptris, intersect_face_role, &offset, 2, false, false, false, true);
  }
  else {
    intersected = BM_mesh_intersect(staged.get(),
                                    edit.looptris,
                                    intersect_face_role,
                                    &offset,
                                    false,
                                    false,
                                    true,
                                    true,
                                    true,
                                    true,
                                    BMESH_ISECT_BOOLEAN_NONE,
                                    0.000001f);
  }
  if (!intersected) {
    BKE_report(op->reports, RPT_INFO, "The cutter faces did not intersect the target");
    return OPERATOR_CANCELLED;
  }

  Vector<BMHeader *> copies;
  BM_ITER_MESH (face, &iter, staged.get(), BM_FACES_OF_MESH) {
    if (role(face, offset) == Cutter) {
      copies.append(&face->head);
    }
  }
  if (!copies.is_empty()) {
    BMOperator remove;
    BMO_op_initf(staged.get(), &remove, BMO_FLAG_DEFAULTS, "delete context=%i", DEL_FACES);
    BMO_slot_buffer_from_array(
        &remove, BMO_slot_get(remove.slots_in, "geom"), copies.data(), copies.size());
    BMO_op_exec(staged.get(), &remove);
    BMO_op_finish(staged.get(), &remove);
  }

  Vector<BMEdge *> seams;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, staged.get(), BM_EDGES_OF_MESH) {
    if (BM_elem_flag_test(edge, BM_ELEM_TAG) && is_target_seam(*edge, offset)) {
      seams.append(edge);
    }
  }
  if (seams.is_empty()) {
    BKE_report(op->reports, RPT_INFO, "The cutter faces did not create a seam in the target");
    return OPERATOR_CANCELLED;
  }
  restore_face_visibility(*staged, offset);
  split_and_fill(*staged, seams, operator_settings(*op), offset);
  BM_data_layer_free_named(staged.get(), &staged->pdata, layer);
  mesh_commit(object, std::move(staged));
  BKE_reportf(op->reports, RPT_INFO, "Cut target with %d faces", int(cutters.size()));
  return OPERATOR_FINISHED;
}

static bool panel_operator_poll(bContext *C)
{
  return ED_operator_view3d_active(C) &&
         (edit_mesh_poll(C) || ui::ED_area_type_hud_panel_is_open(C, panel_id));
}

static wmOperatorStatus panel_exec(bContext *C, wmOperator *op)
{
  if (RNA_boolean_get(op->ptr, "close")) {
    ui::ED_area_type_hud_panel_hide(CTX_wm_area(C));
    return OPERATOR_FINISHED;
  }
  if (RNA_struct_property_is_set(op->ptr, "solver")) {
    panel_settings.solver = FaceSolver(RNA_enum_get(op->ptr, "solver"));
    ED_area_tag_redraw(CTX_wm_area(C));
    return OPERATOR_FINISHED;
  }
  if (!edit_mesh_poll(C)) {
    return OPERATOR_CANCELLED;
  }
  ui::ED_area_type_hud_panel_show(C, CTX_wm_area(C), panel_id);
  return OPERATOR_FINISHED;
}

static bool panel_poll(const bContext *C, PanelType * /*type*/)
{
  return ui::ED_area_type_hud_panel_is_open(C, panel_id);
}

static void panel_header_preset(const bContext * /*C*/, Panel *panel)
{
  PointerRNA &props = ui::ED_area_type_hud_panel_close_button(*panel,
                                                            "MESH_OT_edge_project_knife_panel");
  RNA_boolean_set(&props, "close", true);
}

static void checkbox(ui::Layout &layout, const char *label, bool &value, const char *tooltip)
{
  ui::block_layout_set_current(layout.block(), &layout);
  ui::Button *button = ui::uiDefButV(layout.block(),
                                     ui::ButtonType::Checkbox,
                                     label,
                                     0,
                                     0,
                                     6 * UI_UNIT_X,
                                     UI_UNIT_Y,
                                     &value,
                                     0,
                                     1,
                                     tooltip);
  ui::button_flag_disable(button, ui::BUT_UNDO);
}

static void set_cut_props(PointerRNA &props)
{
  RNA_boolean_set(&props, "separate_split", panel_settings.cut.separate);
  RNA_boolean_set(&props, "fill_faces", panel_settings.cut.fill);
}

static void panel_draw(const bContext *C, Panel *panel)
{
  ui::Layout &layout = panel->layout->box();
  layout.label(IFACE_("Select cutter edges and target faces"), ICON_NONE);
  ui::Layout &options = layout.row(true);
  checkbox(options,
           IFACE_("Separate Split"),
           panel_settings.cut.separate,
           TIP_("Disconnect the cut seam"));
  ui::Layout &fill = options.row(true);
  fill.enabled_set(panel_settings.cut.separate);
  checkbox(fill,
           IFACE_("Fill Faces"),
           panel_settings.cut.fill,
           TIP_("Cap holes in the cut target islands"));

  layout.operator_context_set(wm::OpCallContext::InvokeRegionWin);
  PointerRNA preview = layout.op("MESH_OT_edge_project_knife", IFACE_("Preview Cut"), ICON_NONE);
  RNA_boolean_set(&preview, "use_view", false);
  RNA_boolean_set(&preview, "preview", true);
  set_cut_props(preview);
  PointerRNA project = layout.op("MESH_OT_edge_project_knife",
                                 panel_settings.cut.separate ? IFACE_("Project, Knife & Split") :
                                                               IFACE_("Project & Knife"),
                                 ICON_NONE);
  RNA_boolean_set(&project, "use_view", false);
  RNA_boolean_set(&project, "preview", false);
  set_cut_props(project);
  PointerRNA by_view = layout.op(
      "MESH_OT_edge_project_knife", IFACE_("Knife Project by View"), ICON_NONE);
  RNA_boolean_set(&by_view, "use_view", true);
  RNA_boolean_set(&by_view, "preview", false);
  set_cut_props(by_view);

  layout.separator();
  layout.label(IFACE_("Select cutter faces, then the target element"), ICON_NONE);
  ui::Layout &solver = layout.split(0.5f, true);
  solver.label(IFACE_("Solver:"), ICON_NONE);
  solver.op_menu_enum(C,
                      "MESH_OT_edge_project_knife_panel",
                      "solver",
                      panel_settings.solver == Exact ? IFACE_("Exact") : IFACE_("Float"),
                      ICON_NONE);
  PointerRNA cut = layout.op("MESH_OT_edge_project_cut_faces", std::nullopt, ICON_NONE);
  RNA_enum_set(&cut, "solver", panel_settings.solver);
  set_cut_props(cut);
}

}  // namespace

void MESH_OT_edge_project_knife(wmOperatorType *ot)
{
  ot->name = "Project & Knife";
  ot->idname = "MESH_OT_edge_project_knife";
  ot->description = "Project selected edges and cut the selected faces";
  ot->poll = edit_mesh_poll;
  ot->exec = project_exec;
  ot->invoke = project_invoke;
  ot->modal = preview_modal;
  ot->cancel = preview_cancel;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  define_settings(*ot);
  RNA_def_boolean(
      ot->srna, "use_view", false, "Project by View", "Use the current view for projection");
  RNA_def_boolean(ot->srna,
                  "cut_through",
                  true,
                  "Cut Through",
                  "Cut every selected face along the projection");
  RNA_def_property_flag(
      RNA_def_boolean(
          ot->srna, "preview", false, "Preview Cut", "Show the cut and wait for confirmation"),
      PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(
      RNA_def_string(ot->srna, "preview_selection", nullptr, 0, "", ""),
      PROP_HIDDEN | PROP_SKIP_SAVE);
}

void MESH_OT_edge_project_cut_faces(wmOperatorType *ot)
{
  ot->name = "Cut by Face";
  ot->idname = "MESH_OT_edge_project_cut_faces";
  ot->description = "Cut the connected target mesh with the other selected faces";
  ot->poll = edit_mesh_poll;
  ot->exec = cut_faces_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  define_settings(*ot);
  RNA_def_enum(ot->srna, "solver", solver_items, Exact, "Solver", "Intersection solver");
}

void MESH_OT_edge_project_knife_panel(wmOperatorType *ot)
{
  ot->name = "Edge Project & Knife";
  ot->idname = "MESH_OT_edge_project_knife_panel";
  ot->description = "Open Edge Project & Knife for the selected mesh geometry";
  ot->poll = panel_operator_poll;
  ot->exec = panel_exec;
  PropertyRNA *close = RNA_def_boolean(ot->srna, "close", false, "Close", "Close the panel");
  RNA_def_property_flag(close, PROP_SKIP_SAVE);
  PropertyRNA *solver = RNA_def_enum(
      ot->srna, "solver", solver_items, Exact, "Solver", "Intersection solver");
  RNA_def_property_flag(solver, PROP_SKIP_SAVE);
}

void ED_mesh_edge_project_knife_hud_register(ARegionType *region_type)
{
  PanelType *panel = MEM_new_zeroed<PanelType>(__func__);
  STRNCPY_UTF8(panel->idname, panel_id);
  STRNCPY_UTF8(panel->label, N_("Edge Project & Knife"));
  panel->space_type = SPACE_VIEW3D;
  panel->region_type = RGN_TYPE_HUD;
  panel->poll = panel_poll;
  panel->draw_header_preset = panel_header_preset;
  panel->draw = panel_draw;
  BLI_addtail(&region_type->paneltypes, panel);
}

}  // namespace blender
