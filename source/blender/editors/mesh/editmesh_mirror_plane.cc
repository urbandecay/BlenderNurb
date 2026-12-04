/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <optional>

#include "BLI_math_matrix.hh"
#include "BLI_math_solvers.h"
#include "BLI_math_statistics.h"
#include "BLI_set.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_report.hh"

#include "BLT_translation.hh"

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_view3d_types.h"

#include "ED_mesh.hh"
#include "ED_screen.hh"
#include "ED_view3d.hh"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

constexpr double plane_epsilon = 1e-5;
constexpr int reference_size = 7;

struct MirrorReference {
  double3 origin;
  double3 direction;
  bool is_edge;
};

struct ReferenceGeometry {
  Vector<float3> points;
  Set<BMHeader *> elements;
};

static bool mirror_plane_edit_mesh_poll(bContext *C)
{
  return ED_operator_editmesh(C) &&
         id_cast<Mesh *>(CTX_data_edit_object(C)->data)->solid_storage == nullptr;
}

static std::optional<MirrorReference> stored_reference(const Scene &scene)
{
  const IDProperty *property = scene.id.properties ?
                                   IDP_GetPropertyTypeFromGroup(scene.id.properties,
                                                                mesh_mirror_plane_property_name,
                                                                IDP_ARRAY) :
                                   nullptr;
  if (property && property->subtype == IDP_FLOAT && property->len == reference_size) {
    const float *values = IDP_array_float_get(property);
    return MirrorReference{
        double3(float3(values)), double3(float3(values + 3)), values[6] == 1.0f};
  }
  return {};
}

static std::optional<MirrorReference> fit_reference(const Span<float3> points,
                                                    const double4x4 &world,
                                                    const char *&error)
{
  if (points.size() < 2) {
    error = N_("The mirror reference needs a flat mesh piece or an edge");
    return {};
  }

  const double3 first(points.first());
  Vector<float3> relative_points;
  relative_points.reserve(points.size());
  for (const float3 &point : points) {
    relative_points.append(float3(math::transform_direction(world, double3(point) - first)));
  }

  const bool is_edge = relative_points.size() == 2;
  float3 center, direction;
  if (is_edge) {
    const float3 delta = relative_points[1];
    if (math::length(delta) <= plane_epsilon) {
      error = N_("The selected edge needs two distinct points");
      return {};
    }
    center = delta * 0.5f;
    direction = math::normalize(delta);
  }
  else {
    float covariance[3][3], eigenvectors[3][3], eigenvalues[3];
    BLI_covariance_m3_v3n(reinterpret_cast<const float (*)[3]>(relative_points.data()),
                          relative_points.size(),
                          false,
                          covariance,
                          center);
    if (!BLI_eigen_solve_selfadjoint_m3(covariance, eigenvalues, eigenvectors) ||
        eigenvalues[1] <= plane_epsilon * plane_epsilon)
    {
      error = N_("The mirror reference needs at least three non-collinear points or one edge");
      return {};
    }

    direction = float3(eigenvectors[0]);
    for (const float3 &point : relative_points) {
      if (std::abs(math::dot(point - center, direction)) > plane_epsilon) {
        error = N_("The highlighted mirror reference is not planar");
        return {};
      }
    }
  }

  const double3 origin = math::transform_point(world, first) + double3(center);
  const auto finite = [](const double3 &point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
  };
  if (!finite(origin) || !finite(double3(direction))) {
    error = N_("The mirror plane contains invalid coordinates");
    return {};
  }
  return MirrorReference{origin, double3(direction), is_edge};
}

static wmOperatorStatus store_mirror_plane_exec(bContext *C, wmOperator *op)
{
  Object &object = *CTX_data_edit_object(C);
  BMesh &bm = *BKE_editmesh_from_object(&object)->bm;
  Vector<float3> points;
  BMIter iter;
  BMVert *vert;
  BM_ITER_MESH (vert, &iter, &bm, BM_VERTS_OF_MESH) {
    if (BM_elem_flag_test(vert, BM_ELEM_SELECT) && !BM_elem_flag_test(vert, BM_ELEM_HIDDEN)) {
      points.append(float3(vert->co));
    }
  }
  const char *error = nullptr;
  const std::optional<MirrorReference> reference = fit_reference(
      points, double4x4(object.object_to_world()), error);
  if (!reference) {
    BKE_report(op->reports, RPT_WARNING, error);
    return OPERATOR_CANCELLED;
  }

  const float3 origin(reference->origin);
  const float3 direction(reference->direction);
  const float values[reference_size] = {origin.x,
                                        origin.y,
                                        origin.z,
                                        direction.x,
                                        direction.y,
                                        direction.z,
                                        float(reference->is_edge)};
  if (!std::all_of(std::begin(values), std::end(values), [](float x) { return std::isfinite(x); }))
  {
    BKE_report(op->reports, RPT_WARNING, "The mirror plane contains invalid coordinates");
    return OPERATOR_CANCELLED;
  }

  Scene &scene = *CTX_data_scene(C);
  IDP_ReplaceInGroup(
      IDP_EnsureProperties(&scene.id),
      bke::idprop::create(mesh_mirror_plane_property_name, Span<float>(values, reference_size))
          .release());
  BKE_report(
      op->reports, RPT_INFO, reference->is_edge ? "Mirror edge stored" : "Mirror plane stored");
  return OPERATOR_FINISHED;
}

static BMElem *active_plane_element(BMesh &bm)
{
  BMElem *active = BM_mesh_active_elem_get(&bm);
  if (active && BM_elem_flag_test(active, BM_ELEM_SELECT) &&
      !BM_elem_flag_test(active, BM_ELEM_HIDDEN))
  {
    const int mode = active->head.htype == BM_FACE ? SCE_SELECT_FACE :
                     active->head.htype == BM_EDGE ? SCE_SELECT_EDGE :
                                                     SCE_SELECT_VERTEX;
    if (bm.selectmode & mode) {
      return active;
    }
  }
  if (bm.selectmode & SCE_SELECT_FACE) {
    BMFace *face = BM_mesh_active_face_get(&bm, false, true);
    if (face && !BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
      return reinterpret_cast<BMElem *>(face);
    }
  }
  return nullptr;
}

static ReferenceGeometry linked_reference(BMVert &seed)
{
  ReferenceGeometry reference;
  Vector<BMVert *> vertices{&seed};
  reference.elements.add(&seed.head);
  for (int i = 0; i < vertices.size(); i++) {
    BMVert *vert = vertices[i];
    reference.points.append(float3(vert->co));
    BMIter iter;
    BMEdge *edge;
    BM_ITER_ELEM (edge, &iter, vert, BM_EDGES_OF_VERT) {
      BMVert *other = BM_edge_other_vert(edge, vert);
      if (BM_elem_flag_test(edge, BM_ELEM_HIDDEN) || BM_elem_flag_test(other, BM_ELEM_HIDDEN)) {
        continue;
      }
      reference.elements.add(&edge->head);
      if (reference.elements.add(&other->head)) {
        vertices.append(other);
      }
    }
    BMFace *face;
    BM_ITER_ELEM (face, &iter, vert, BM_FACES_OF_VERT) {
      if (!BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
        reference.elements.add(&face->head);
      }
    }
  }
  return reference;
}

static std::optional<MirrorReference> active_reference(BMElem &active,
                                                       const double4x4 &world,
                                                       ReferenceGeometry &geometry,
                                                       const char *&error)
{
  BMFace *face = active.head.htype == BM_FACE ? reinterpret_cast<BMFace *>(&active) : nullptr;
  BMVert *seed = face                         ? BM_FACE_FIRST_LOOP(face)->v :
                 active.head.htype == BM_EDGE ? reinterpret_cast<BMEdge *>(&active)->v1 :
                                                reinterpret_cast<BMVert *>(&active);
  geometry = linked_reference(*seed);
  if (const std::optional<MirrorReference> reference = fit_reference(
          geometry.points, world, error))
  {
    return reference;
  }
  if (!face) {
    return {};
  }

  /* A face can also define the plane when it is attached to non-planar geometry. */
  geometry = {};
  geometry.elements.add(&face->head);
  BMIter iter;
  BMLoop *loop;
  BM_ITER_ELEM (loop, &iter, face, BM_LOOPS_OF_FACE) {
    geometry.points.append(float3(loop->v->co));
    geometry.elements.add(&loop->e->head);
    geometry.elements.add(&loop->v->head);
  }
  return fit_reference(geometry.points, world, error);
}

static Vector<BMHeader *> geometry_to_mirror(BMesh &bm, const Set<BMHeader *> *reference)
{
  /* Duplicate still copies any shared boundary required by selected neighboring faces or edges. */
  Vector<BMHeader *> geometry;
  for (const char type : {BM_VERTS_OF_MESH, BM_EDGES_OF_MESH, BM_FACES_OF_MESH}) {
    BMIter iter;
    BMElem *elem;
    BM_ITER_MESH (elem, &iter, &bm, type) {
      if (BM_elem_flag_test(elem, BM_ELEM_SELECT) && !BM_elem_flag_test(elem, BM_ELEM_HIDDEN) &&
          (!reference || !reference->contains(&elem->head)))
      {
        geometry.append(&elem->head);
      }
    }
  }
  return geometry;
}

static bool mirror_geometry(bContext *C,
                            wmOperator *op,
                            Object &object,
                            Vector<BMHeader *> &geometry,
                            const float4x4 &transform)
{
  Mesh &mesh = *id_cast<Mesh *>(object.data);
  BMEditMesh *em = BKE_editmesh_from_object(&object);
  BMesh &bm = *em->bm;

  BMOperator duplicate;
  if (!EDBM_op_init(
          em, &duplicate, op, "duplicate geom=%eb", geometry.data(), int(geometry.size())))
  {
    return false;
  }
  const bool use_custom_normals = BM_custom_loop_normals_to_vector_layer(&bm);
  BMO_op_exec(&bm, &duplicate);
  BMO_op_callf(&bm,
               BMO_FLAG_DEFAULTS,
               "transform matrix=%m4 verts=%S use_shapekey=%b",
               transform.ptr(),
               &duplicate,
               "geom.out",
               true);
  BMO_op_callf(&bm,
               BMO_FLAG_DEFAULTS,
               "reverse_faces faces=%S flip_multires=%b",
               &duplicate,
               "geom.out",
               true);
  if (use_custom_normals) {
    /* The reflection is its own inverse, so the normal matrix is its transpose. */
    const float3x3 normal_transform = math::transpose(float3x3(transform));
    const int normal_offset = CustomData_get_offset(&bm.ldata, CD_NORMAL);
    BMOIter output;
    BMFace *face;
    BMO_ITER (face, &output, duplicate.slots_out, "geom.out", BM_FACE) {
      BMIter corners;
      BMLoop *corner;
      BM_ITER_ELEM (corner, &corners, face, BM_LOOPS_OF_FACE) {
        MutableSpan<float> data(static_cast<float *>(BM_ELEM_CD_GET_VOID_P(corner, normal_offset)),
                                3);
        const float3 reflected = math::normalize(normal_transform * float3(data.data()));
        data.copy_from(Span<float>(reflected, 3));
      }
    }
  }

  if (RNA_boolean_get(op->ptr, "erase_original")) {
    BMO_op_callf(
        &bm, BMO_FLAG_DEFAULTS, "delete geom=%s context=%i", &duplicate, "geom", DEL_FACES);
  }
  EDBM_flag_disable_all(em, BM_ELEM_SELECT);
  BMO_slot_buffer_hflag_enable(
      &bm, duplicate.slots_out, "geom.out", BM_ALL_NOLOOP, BM_ELEM_SELECT, true);
  if (!EDBM_op_finish(em, &duplicate, op, true)) {
    return false;
  }

  if (use_custom_normals) {
    BM_custom_loop_normals_from_vector_layer(&bm, false);
  }
  if (RNA_boolean_get(op->ptr, "separate_object") && !edbm_separate_selected_object(C, object)) {
    BKE_report(op->reports, RPT_WARNING, "The mirrored geometry could not be separated");
  }
  EDBMUpdate_Params update{};
  update.calc_looptris = update.calc_normals = update.is_destructive = true;
  EDBM_update(&mesh, &update);
  return true;
}

static wmOperatorStatus mirror_across_plane_exec(bContext *C, wmOperator *op)
{
  Object &object = *CTX_data_edit_object(C);
  BMesh &bm = *BKE_editmesh_from_object(&object)->bm;
  const double4x4 world(object.object_to_world());

  const bool use_stored_plane = RNA_boolean_get(op->ptr, "use_stored_plane");
  BMElem *active = use_stored_plane ? nullptr : active_plane_element(bm);
  ReferenceGeometry reference_geometry;
  std::optional<MirrorReference> reference;
  if (active) {
    const char *error = nullptr;
    reference = active_reference(*active, world, reference_geometry, error);
    if (!reference) {
      BKE_report(op->reports, RPT_WARNING, error);
    }
  }
  else {
    reference = stored_reference(*CTX_data_scene(C));
    if (!reference) {
      BKE_report(op->reports,
                 RPT_WARNING,
                 use_stored_plane ? "Store a mirror plane or edge first" :
                                    "Highlight a vertex, edge, or face on the mirror plane");
    }
  }
  if (!reference) {
    return OPERATOR_CANCELLED;
  }

  double3 normal = reference->direction;
  if (reference->is_edge && !RNA_boolean_get(op->ptr, "mirror_along_edge")) {
    /* An orthographic view supplies the plane's second direction. In perspective the rCAD
     * reference uses world Z to keep the mirror plane vertical as the view moves. */
    float3 view_axis(0, 0, 1);
    if (RNA_struct_property_is_set(op->ptr, "view_axis")) {
      RNA_float_get_array(op->ptr, "view_axis", view_axis);
    }
    else {
      const RegionView3D *rv3d = ED_view3d_context_rv3d(C);
      if (rv3d && rv3d->persp == RV3D_ORTHO) {
        view_axis = math::normalize(float3(rv3d->viewinv[2]));
      }
      RNA_float_set_array(op->ptr, "view_axis", view_axis);
    }
    normal = math::cross(normal, double3(view_axis));
  }
  const double normal_length = math::length(normal);
  if (!std::isfinite(normal_length) || normal_length <= plane_epsilon) {
    BKE_report(op->reports,
               RPT_WARNING,
               "The edge is parallel to the plane direction. Enable Mirror Along Edge or change "
               "the view");
    return OPERATOR_CANCELLED;
  }
  normal /= normal_length;

  double4x4 reflection = double4x4::identity();
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      reflection[i][j] -= 2.0 * normal[i] * normal[j];
    }
  }
  reflection.location() = 2.0 * math::dot(reference->origin, normal) * normal;

  Vector<Object *> objects{&object};
  if (active) {
    for (Object *candidate : BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
             *CTX_data_main(C), CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C)))
    {
      if (candidate->data != object.data && !id_cast<Mesh *>(candidate->data)->solid_storage) {
        objects.append(candidate);
      }
    }
  }

  struct Target {
    Object *object;
    Vector<BMHeader *> geometry;
    float4x4 transform;
  };
  Vector<Target> targets;
  for (Object *target : objects) {
    BMesh &target_bm = *BKE_editmesh_from_object(target)->bm;
    Vector<BMHeader *> geometry = geometry_to_mirror(
        target_bm, target == &object ? &reference_geometry.elements : nullptr);
    if (geometry.is_empty()) {
      continue;
    }

    const double4x4 target_world(target->object_to_world());
    bool invertible;
    const double4x4 inverse = math::invert(target_world, invertible);
    if (!invertible) {
      BKE_report(op->reports, RPT_WARNING, "The object transform must have nonzero scale");
      return OPERATOR_CANCELLED;
    }
    targets.append({target, std::move(geometry), float4x4(inverse * reflection * target_world)});
  }

  if (targets.is_empty()) {
    BKE_report(op->reports, RPT_WARNING, "Select geometry to mirror in addition to the plane");
    return OPERATOR_CANCELLED;
  }

  bool changed = false;
  for (Target &target : targets) {
    changed |= mirror_geometry(C, op, *target.object, target.geometry, target.transform);
  }
  return changed ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
}

}  // namespace

void MESH_OT_store_mirror_plane(wmOperatorType *ot)
{
  ot->name = "Store Mirror Plane";
  ot->description = "Store the selected plane or edge as a world-space mirror reference";
  ot->idname = "MESH_OT_store_mirror_plane";
  ot->poll = mirror_plane_edit_mesh_poll;
  ot->exec = store_mirror_plane_exec;
  ot->flag = OPTYPE_UNDO;
}

void MESH_OT_mirror_across_plane(wmOperatorType *ot)
{
  ot->name = "Mirror Across Plane";
  ot->description = "Mirror the selection across the highlighted flat mesh piece or face";
  ot->idname = "MESH_OT_mirror_across_plane";
  /* Redo polls the result before restoring the previous selection and rerunning the operator. */
  ot->poll = mirror_plane_edit_mesh_poll;
  ot->exec = mirror_across_plane_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_boolean(
      ot->srna,
      "mirror_along_edge",
      false,
      "Mirror Along Edge",
      "Use a standalone reference edge as the mirror plane normal through its midpoint");
  RNA_def_boolean(ot->srna,
                  "erase_original",
                  false,
                  "Erase Original",
                  "Delete the original geometry after mirroring");
  RNA_def_boolean(ot->srna,
                  "separate_object",
                  false,
                  "Separate New Object",
                  "Put the reflected geometry in its own object");
  RNA_def_property_flag(RNA_def_boolean(ot->srna, "use_stored_plane", false, "", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
  PropertyRNA *prop = RNA_def_float_vector(
      ot->srna, "view_axis", 3, nullptr, -1, 1, "View Axis", "", -1, 1);
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
}

}  // namespace blender
