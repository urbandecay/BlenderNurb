/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edtransform
 */

#include <algorithm>
#include <cmath>
#include <limits>

#include "DNA_curve_types.h"
#include "DNA_scene_types.h"

#include "BLI_listbase.h"
#include "BLI_map.hh"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.h"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_string.h"
#include "BLI_time.h"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_mesh.hh"
#include "BKE_nurbs_debug.hh"
#include "BKE_nurbs_edit.hh"
#include "BKE_nurbs_mesh.hh"
#include "BKE_nurbs_refine.hh"
#include "BKE_nurbs_topology_edit.hh"
#include "BKE_nurbs_transform.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_report.hh"
#include "BKE_unit.hh"

#include "ED_nurbs.hh"

#include "DEG_depsgraph_query.hh"

#include "RNA_access.hh"

#include "WM_types.hh"

#include "transform_convert.hh"
#include "transform_snap.hh"
#include "transform_snap_object.hh"
#include "transform_translate_precision.hh"

namespace blender::ed::transform {

namespace nurbs = bke::nurbs;

struct NurbsTransformData {
  nurbs::ReadSnapshot original;
  nurbs::ReadSnapshot current;
  Vector<int64_t> vertices;
  Vector<nurbs::CurveControlPointRef> control_points;
  Array<float3> proxies;
  Array<double3> centers;
  Map<int64_t, double3> original_positions;
  double3x3 world_to_local, local_to_world;
  double3x3 linear = double3x3::identity();
  int applied_mode = TFM_DUMMY;
  bool reset_requested = false;
  double3 offset = double3(0);
  double3 applied_offset = double3(0);
  double position_error_bound = 0;
  double boundary_error_bound = 0;
  double chart_error_bound = 0;
  int reparameterized_faces = 0;
  bool changed = false;
  bool slide_coordinates = false;
  wmOperator *op = nullptr;
  std::optional<TranslationPrecision> replay;
  std::optional<TranslationPrecision> final_value;
  std::optional<double3> exact_space;
  std::optional<double3> custom_snap_source;
  std::shared_ptr<const nurbs::ObjectEvaluation> original_evaluation;
  nurbs::OwnedMesh original_display_mesh;
  bool transform_preview_active = false;
  bool opened_manifold_exit = false;
  bool axis_key_pressed = false;

  explicit NurbsTransformData(nurbs::ReadSnapshot source)
      : original(source), current(std::move(source))
  {
  }
};

static bool create_nurbs_container(bContext *C, TransInfo *t, TransDataContainer &tc)
{
  auto fail = [&](const char *message) {
    if (t->mode != TFM_DUMMY) {
      BKE_report(t->reports, RPT_ERROR, message);
    }
  };
  if (!ELEM(t->mode, TFM_TRANSLATION, TFM_ROTATION, TFM_RESIZE, TFM_VERT_SLIDE, TFM_DUMMY)) {
    fail("This native NURBS transform needs a geometry adapter");
    return false;
  }
  if (t->data_container_len > 1 && t->mode == TFM_VERT_SLIDE) {
    fail("Vertex slide requires one native NURBS edit object");
    return false;
  }
  if (t->flag & T_PROP_EDIT_ALL) {
    fail("Native NURBS proportional editing requires a fit-point deformation rule");
    return false;
  }
  if (!ELEM(tc.obedit->type, OB_CURVES_LEGACY, OB_SURF)) {
    fail("The transform requires native NURBS edit objects");
    return false;
  }
  Curve &curve = *id_cast<Curve *>(tc.obedit->data);
  if (curve.editnurb == nullptr || curve.editnurb->nurbs_edit == nullptr) {
    fail("Native NURBS editable source is unavailable");
    return false;
  }
  auto source = curve.editnurb->nurbs_edit->read_snapshot();
  const auto index = nurbs::TopologyIndex::build(source.geometry());
  const bool control_edit = (curve.flag & CU_SHOW_NURBS_CONTROL_POINTS) &&
                            !source.selection().control_points.is_empty();
  if (!index) {
    fail("Cannot index the native NURBS transform source");
    return false;
  }
  if (source.selection().vertices.is_empty() && !control_edit) {
    return true;
  }
  if (control_edit) {
    const auto cages = nurbs::curve_control_cages(source.geometry(), 1e-9);
    for (const auto &point : source.selection().control_points) {
      bool visible = false;
      if (cages) {
        for (const auto &cage : *cages) {
          visible |= cage.uses_source_points && cage.source_curve_id == point.curve_id;
        }
      }
      if (!visible) {
        fail("Select the arc's displayed control points before transforming");
        return false;
      }
    }
  }
  if (control_edit && t->mode == TFM_VERT_SLIDE) {
    fail("Control-point sliding requires a control-polygon constraint");
    return false;
  }
  bool invertible = true;
  const double3x3 inverse = t->mode == TFM_DUMMY ?
                                double3x3::identity() :
                                math::invert(double3x3(float3x3(tc.obedit->object_to_world())),
                                             invertible);
  if (!invertible) {
    fail("Native NURBS transforms cannot invert this object's scale");
    return false;
  }
  for (const int64_t id : source.selection().vertices) {
    const auto *vertex = index->vertex(id);
    if (vertex == nullptr) {
      fail("Native NURBS selection references an unavailable vertex");
      return false;
    }
    for (const double value : vertex->position) {
      if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
        fail("Native NURBS selection exceeds the viewport transform coordinate range");
        return false;
      }
    }
  }
  auto *data = MEM_new<NurbsTransformData>(__func__, std::move(source));
  tc.custom.type.data = data;
  tc.custom.type.free_cb = [](TransInfo *, TransDataContainer *, TransCustomData *custom) {
    MEM_delete(static_cast<NurbsTransformData *>(custom->data));
    custom->data = nullptr;
  };
  if (control_edit) {
    data->control_points = data->original.selection().control_points;
    for (const int i : data->control_points.index_range()) {
      data->vertices.append(i + 1);
      const auto &point = data->control_points[i];
      for (const auto &support : data->original.geometry().curves) {
        if (support.id == point.curve_id) {
          const double3 position(support.points[point.point_index].position);
          for (const double value : Span<double>(&position.x, 3)) {
            if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
              fail("NURBS control point exceeds the viewport transform coordinate range");
              return false;
            }
          }
          data->original_positions.add_new(i + 1, position);
          break;
        }
      }
    }
  }
  else {
    for (const int64_t id : data->original.selection().vertices) {
      data->vertices.append(id);
    }
    std::sort(data->vertices.begin(), data->vertices.end());
  }
  const auto &selection = data->original.selection();
  const bool possible_component_translation = !selection.edges.is_empty() ||
                                              !selection.faces.is_empty() ||
                                              data->vertices.size() ==
                                                  data->original.geometry().vertices.count();
  const bool whole_model_rotation =
      t->mode == TFM_ROTATION && data->vertices.size() == data->original.geometry().vertices.count();
  if (!control_edit && (t->flag & T_MODAL) &&
      ((t->mode == TFM_TRANSLATION && possible_component_translation) || whole_model_rotation))
  {
    /* Retain one independently owned original display for the complete drag. This can also
     * transport independently duplicated components while leaving the original surfaces fixed.
     * Every update starts here, so repeated mouse positions cannot accumulate preview rounding
     * error. */
    Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
    const Object *evaluated = DEG_get_evaluated(depsgraph, tc.obedit);
    const auto evaluation = evaluated->runtime->nurbs_evaluation;
    const Mesh *mesh = BKE_object_get_evaluated_mesh(evaluated);
    if (evaluation && evaluation->result && !evaluation->result->is_transform_preview && mesh &&
        &evaluation->result->source.geometry() == &data->original.geometry())
    {
      data->original_evaluation = evaluation;
      data->original_display_mesh.reset(BKE_mesh_copy_for_eval(*mesh));
    }
  }
  data->world_to_local = inverse;
  data->local_to_world = double3x3(float3x3(tc.obedit->object_to_world()));
  data->proxies.reinitialize(data->vertices.size());
  data->centers.reinitialize(data->vertices.size());
  std::optional<Vector<nurbs::SelectionTransformGroup>> islands;
  if (!control_edit && t->around == V3D_AROUND_LOCAL_ORIGINS) {
    std::string error;
    islands = nurbs::selection_transform_groups(data->original.geometry(),
                                                data->original.selection(),
                                                nurbs::SelectionPivot::Individual,
                                                &error);
    if (!islands) {
      fail(error.c_str());
      return false;
    }
  }
  tc.data_len = data->vertices.size();
  tc.data = MEM_new_array_zeroed<TransData>(tc.data_len, __func__);
  for (int i = 0; i < tc.data_len; i++) {
    TransData &td = tc.data[i];
    data->proxies[i] = float3(0);
    td.loc = data->proxies[i];
    td.flag = TD_SELECTED;
    td.factor = 1;
    const double3 position = control_edit ? data->original_positions.lookup(i + 1) :
                                            double3(index->vertex(data->vertices[i])->position);
    if (!control_edit) {
      data->original_positions.add_new(data->vertices[i], position);
    }
    data->centers[i] = position;
    for (int axis = 0; axis < 3; axis++) {
      td.center[axis] = float(position[axis]);
    }
    if (islands) {
      for (const auto &island : *islands) {
        if (island.vertices.contains(data->vertices[i])) {
          copy_v3_v3(td.center, float3(island.center));
          data->centers[i] = island.center;
          break;
        }
      }
    }
    copy_m3_m3(td.mtx, tc.mat3);
    copy_m3_m3(td.smtx, tc.imat3);
    unit_m3(td.axismtx);
  }
  return true;
}

static void create_trans_nurbs(bContext *C, TransInfo *t)
{
  Set<const ID *> owners;
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    const bool unique = owners.add(tc->obedit->data);
    if (!unique || !create_nurbs_container(C, t, *tc)) {
      if (!unique && t->mode != TFM_DUMMY) {
        BKE_report(t->reports, RPT_ERROR, "Multiple transforms cannot write the same NURBS data");
      }
      /* Blender discards zero-length containers below the converter, so free
       * any captured snapshots before returning an empty transform. */
      for (TransDataContainer *item = t->data_container; item <= tc; item++) {
        MEM_SAFE_DELETE(item->data);
        item->data_len = 0;
        if (item->custom.type.data) {
          item->custom.type.free_cb(t, item, &item->custom.type);
        }
      }
      return;
    }
  }
}

Array<TransDataVertSlideVert> transform_nurbs_vert_slide_data_create(
    TransDataContainer *tc, Vector<float3> &targets)
{
  auto &data = *static_cast<NurbsTransformData *>(tc->custom.type.data);
  const auto index = nurbs::TopologyIndex::build(data.original.geometry());
  if (!index) {
    return {};
  }
  Array<TransDataVertSlideVert> result(tc->data_len);
  for (int i = 0; i < tc->data_len; i++) {
    TransData &td = tc->data[i];
    const int64_t id = data.vertices[i];
    const float3 origin(data.original_positions.lookup(id));
    copy_v3_v3(td.iloc, origin);
    copy_v3_v3(td.loc, origin);
    const int start = targets.size();
    for (const auto &edge : data.original.geometry().edges) {
      const int other = edge.vertex_ids[0] == id ? 1 : edge.vertex_ids[1] == id ? 0 : -1;
      if (other != -1) {
        if (const auto *vertex = index->vertex(edge.vertex_ids[other])) {
          targets.append(float3(vertex->position));
        }
      }
    }
    if (targets.size() == start) {
      targets.append(origin);
    }
    result[i].td = &td;
    result[i].co_link_curr = targets.size() - start;
  }
  int start = 0;
  for (auto &vertex : result) {
    const int count = vertex.co_link_curr;
    vertex.co_link_orig_3d = targets.as_span().slice(start, count);
    vertex.co_link_curr = 0;
    start += count;
  }
  data.slide_coordinates = true;
  return result;
}

static bool restore_nurbs(TransInfo *t, TransDataContainer &tc, NurbsTransformData &data)
{
  if (!data.changed) {
    return true;
  }
  Curve &curve = *id_cast<Curve *>(tc.obedit->data);
  std::string error;
  if (!ed::nurbs::edit_commit(
          *t->bmain, curve, data.original.copy_for_edit(), data.current, &error))
  {
    BKE_reportf(
        t->reports, RPT_ERROR, "NURBS transform could not restore its source: %s", error.c_str());
    return false;
  }
  data.current = curve.editnurb->nurbs_edit->read_snapshot();
  data.changed = false;
  data.applied_offset = double3(0);
  data.applied_mode = TFM_DUMMY;
  data.transform_preview_active = false;
  return true;
}

static void restore_nurbs_group(TransInfo *t)
{
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    if (auto *data = static_cast<NurbsTransformData *>(tc->custom.type.data)) {
      restore_nurbs(t, *tc, *data);
    }
  }
}

static void recalc_trans_nurbs(TransInfo *t)
{
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    auto &data = *static_cast<NurbsTransformData *>(tc->custom.type.data);
    const double update_start = BLI_time_now_seconds();
    if (t->state == TRANS_CANCEL || data.reset_requested) {
      data.reset_requested = false;
      restore_nurbs(t, *tc, data);
      continue;
    }
    auto fail = [&](const std::string &message) {
      NURBS_DEBUG_LOG(
                "transform update failed after %.3f ms: mode %d, selected vertices %d; %s",
                (BLI_time_now_seconds() - update_start) * 1000.0,
                t->mode,
                int(data.vertices.size()),
                message.c_str());
      BKE_report(t->reports, RPT_ERROR, message.c_str());
      t->state = TRANS_CANCEL;
      restore_nurbs_group(t);
    };
    if (!ELEM(t->mode, TFM_TRANSLATION, TFM_ROTATION, TFM_RESIZE, TFM_VERT_SLIDE)) {
      fail("This native NURBS transform needs a geometry adapter");
      return;
    }
    if (t->orient[t->orient_curr].type == V3D_ORIENT_GIMBAL) {
      fail("Native NURBS Gimbal transforms need a source orientation adapter");
      return;
    }
    if (transform_snap_is_active(t) && t->mode != TFM_TRANSLATION && validSnap(t)) {
      fail("Native NURBS snapping requires a source-precision snapping adapter");
      return;
    }
    const bool translation = t->mode == TFM_TRANSLATION;
    if (translation && data.applied_mode == t->mode && data.offset == data.applied_offset) {
      NURBS_DEBUG_LOG(
                "transform update skipped: unchanged translation, %.3f ms; %d selected vertices",
                (BLI_time_now_seconds() - update_start) * 1000.0,
                int(data.vertices.size()));
      continue;
    }
    if (!translation && t->mode != TFM_VERT_SLIDE && data.linear == double3x3::identity()) {
      restore_nurbs(t, *tc, data);
      data.applied_mode = t->mode;
      continue;
    }
    std::string error;
    std::optional<nurbs::GeometryTransformResult> result;
    std::optional<double4x4> rotation_preview;
    double3 local_offset(0);
    const double geometry_start = BLI_time_now_seconds();
    if (!data.control_points.is_empty()) {
      Vector<nurbs::CurveControlPointTransform> transforms;
      const double3x3 linear = data.world_to_local * data.linear * data.local_to_world;
      local_offset = data.world_to_local * data.offset;
      const double3 center = data.world_to_local *
                             (double3(t->center_global) -
                              double3(tc->obedit->object_to_world().location()));
      for (const int i : data.control_points.index_range()) {
        double4x4 matrix = double4x4::identity();
        if (translation) {
          matrix.location() = local_offset;
        }
        else {
          for (int col = 0; col < 3; col++) {
            for (int row = 0; row < 3; row++) {
              matrix[col][row] = linear[col][row];
            }
          }
          const double3 pivot = t->around == V3D_AROUND_LOCAL_ORIGINS &&
                                        !(t->flag & T_OVERRIDE_CENTER) ?
                                    data.centers[i] :
                                    center;
          matrix.location() = pivot - linear * pivot;
        }
        transforms.append({data.control_points[i], matrix});
      }
      result = nurbs::transform_curve_control_points(
          data.original.geometry(), transforms, std::numeric_limits<double>::max(), &error);
    }
    else if (t->mode == TFM_VERT_SLIDE) {
      Vector<nurbs::VertexTransform> transforms;
      for (int i = 0; i < tc->data_len; i++) {
        double4x4 matrix = double4x4::identity();
        matrix.location() = double3(data.proxies[i]) - double3(tc->data[i].iloc);
        transforms.append({data.vertices[i], matrix});
      }
      result = nurbs::transform_vertices(data.original.geometry(), transforms,
                                          std::numeric_limits<double>::max(), &error);
    }
    else if (translation) {
      local_offset = data.world_to_local * data.offset;
      if (data.offset != double3(0) && local_offset == double3(0)) {
        fail("Requested NURBS movement underflows in object space");
        return;
      }
      result = nurbs::translate_vertices(data.original.geometry(),
                                         data.vertices,
                                         local_offset,
                                         std::numeric_limits<double>::max(),
                                         &error);
    }
    else {
      auto pivot = nurbs::SelectionPivot::Median;
      const bool shared_center = t->data_container_len > 1 &&
                                 t->around != V3D_AROUND_LOCAL_ORIGINS;
      switch (t->around) {
        case V3D_AROUND_CENTER_BOUNDS:
          pivot = nurbs::SelectionPivot::Bounds;
          break;
        case V3D_AROUND_ACTIVE:
          if (!shared_center) {
            pivot = nurbs::SelectionPivot::Active;
          }
          break;
        case V3D_AROUND_LOCAL_ORIGINS:
          pivot = nurbs::SelectionPivot::Individual;
          break;
      }
      auto groups = nurbs::selection_transform_groups(
          data.original.geometry(), data.original.selection(), pivot, &error);
      if (!groups) {
        fail(error);
        return;
      }
      /* Blender's bounding box is measured in world axes, including for rotated owners.
       * Its center, cursor and explicit override are existing float UI inputs. */
      if (shared_center || (t->flag & T_OVERRIDE_CENTER) ||
          ELEM(t->around, V3D_AROUND_CURSOR, V3D_AROUND_CENTER_BOUNDS))
      {
        const double3 center = data.world_to_local *
                               (double3(t->center_global) -
                                double3(tc->obedit->object_to_world().location()));
        for (auto &group : *groups) {
          group.center = center;
        }
      }
      Vector<nurbs::VertexTransform> transforms;
      const double3x3 linear = data.world_to_local * data.linear * data.local_to_world;
      const auto group_matrix = [&](const auto &group) {
        double4x4 matrix = double4x4::identity();
        for (int column = 0; column < 3; column++) {
          for (int row = 0; row < 3; row++) {
            matrix[column][row] = linear[column][row];
          }
        }
        matrix.location() = group.center - linear * group.center;
        return matrix;
      };
      const bool whole_model_rotation =
          t->mode == TFM_ROTATION && groups->size() == 1 &&
          groups->first().vertices.size() == data.original.geometry().vertices.count() &&
          std::all_of(data.original.geometry().vertices.begin(),
                      data.original.geometry().vertices.end(),
                      [&](const auto &vertex) {
                        return groups->first().vertices.contains(vertex.id);
                      });
      if (whole_model_rotation) {
        /* One rigid transform over the whole topology does not need per-vertex support ownership
         * planning. Transform the referenced NURBS supports once, like the whole-model move path. */
        rotation_preview = group_matrix(groups->first());
        result = nurbs::transform_all_vertices(data.original.geometry(),
                                               *rotation_preview,
                                               std::numeric_limits<double>::max(),
                                               &error);
      }
      else {
        for (const auto &group : *groups) {
          const double4x4 matrix = group_matrix(group);
          for (const int64_t id : group.vertices) {
            transforms.append({id, matrix});
          }
        }
        result = nurbs::transform_vertices(
            data.original.geometry(), transforms, std::numeric_limits<double>::max(), &error);
      }
    }
    const double geometry_ms = (BLI_time_now_seconds() - geometry_start) * 1000.0;
    if (!result) {
      fail(error);
      return;
    }
    double validation_ms = 0.0;
    if (translation && data.control_points.is_empty() && local_offset != double3(0)) {
      const double validation_start = BLI_time_now_seconds();
      bool changed_position = false;
      /* Translation preserves vertex identities. Compare the selected positions directly;
       * rebuilding both complete topology indices adds no information to this precision check. */
      for (const auto &vertex : result->geometry->vertices) {
        const double3 *original = data.original_positions.lookup_ptr(vertex.id);
        if (original && *original != double3(vertex.position)) {
          changed_position = true;
          break;
        }
      }
      if (!changed_position) {
        fail("Requested NURBS movement is smaller than the source coordinate precision");
        return;
      }
      validation_ms = (BLI_time_now_seconds() - validation_start) * 1000.0;
    }
    nurbs::EditSnapshot candidate{std::move(result->geometry), data.original.selection()};
    data.opened_manifold_exit = false;
    if (translation && data.op && data.op->opm &&
        STREQ(data.op->opm->type->idname, "CURVE_OT_extrude_manifold") &&
        candidate.selection.faces.size() == 1)
    {
      const int64_t cap = *candidate.selection.faces.begin();
      auto opened = nurbs::open_planar_extrusion_exit(
          *candidate.geometry, cap, local_offset, 1e-9, &error);
      if (!opened) {
        fail(error);
        return;
      }
      const auto index = nurbs::TopologyIndex::build(**opened, &error);
      if (!index) {
        fail(error);
        return;
      }
      if (!index->face(cap)) {
        nurbs::SelectionState walls;
        walls.mode = candidate.selection.mode;
        const auto previous_index = nurbs::TopologyIndex::build(*candidate.geometry);
        for (const int64_t edge : candidate.selection.edges) {
          for (const auto &use : previous_index->uses_for_edge(edge)) {
            if (use.face_id == cap) {
              continue;
            }
            walls.faces.add(use.face_id);
          }
        }
        auto selected = nurbs::selection_flush(**opened, walls, walls.mode, &error);
        if (!selected) {
          fail(error);
          return;
        }
        candidate = {std::move(*opened), std::move(*selected)};
        data.opened_manifold_exit = true;
      }
    }
    Curve &curve = *id_cast<Curve *>(tc->obedit->data);
    const double commit_start = BLI_time_now_seconds();
    bool committed = false;
    bool transport_preview = false;
    if ((translation || rotation_preview) && !data.opened_manifold_exit &&
        data.original_evaluation)
    {
      auto preview_edit = nurbs::EditData::create(std::move(candidate), &error);
      if (!preview_edit) {
        fail(error);
        return;
      }
      auto evaluation = std::make_shared<nurbs::ObjectEvaluation>();
      /* Transport the exact display captured at invocation, including any per-object
       * or scene budget. Applying the budget again would resample on every mouse move. */
      evaluation->options = data.original_evaluation->options;
      evaluation->interactive_preview = true;
      evaluation->result = rotation_preview ?
          nurbs::rotate_mesh_preview(preview_edit->read_snapshot(),
                                     *data.original_evaluation,
                                     *data.original_display_mesh,
                                     *rotation_preview) :
          nurbs::translate_mesh_preview(preview_edit->read_snapshot(),
                                        *data.original_evaluation,
                                        *data.original_display_mesh,
                                        local_offset);
      if (evaluation->result) {
        committed = ed::nurbs::edit_commit_evaluated(
            *t->bmain, curve, std::move(evaluation), data.current, &error);
        transport_preview = true;
      }
      else {
        candidate = preview_edit->read_snapshot().copy_for_edit();
      }
    }
    if (!transport_preview) {
      committed = ed::nurbs::edit_commit(
          *t->bmain, curve, std::move(candidate), data.current, &error);
    }
    if (!committed) {
      fail(error);
      return;
    }
    const double commit_ms = (BLI_time_now_seconds() - commit_start) * 1000.0;
    data.current = curve.editnurb->nurbs_edit->read_snapshot();
    data.applied_mode = t->mode;
    data.applied_offset = data.offset;
    data.position_error_bound = result->position_error_bound;
    data.boundary_error_bound = result->boundary_error_bound;
    data.chart_error_bound = result->chart_error_bound;
    data.reparameterized_faces = result->reparameterized_faces;
    data.changed = true;
    data.transform_preview_active = transport_preview;
    NURBS_DEBUG_LOG(
              "transform update: %.3f ms total; geometry %.3f ms, validation %.3f ms, commit "
              "%.3f ms; mode %d, selected vertices %d, translation %d, offset "
              "(%.9g, %.9g, %.9g), error bounds position %.3g boundary %.3g chart %.3g, "
              "reparameterized faces %d",
              (BLI_time_now_seconds() - update_start) * 1000.0,
              geometry_ms,
              validation_ms,
              commit_ms,
              t->mode,
              int(data.vertices.size()),
              int(translation),
              data.offset.x,
              data.offset.y,
              data.offset.z,
              data.position_error_bound,
              data.boundary_error_bound,
              data.chart_error_bound,
              data.reparameterized_faces);
  }
}

void nurbs_affine_update(TransInfo *t, const float matrix[3][3])
{
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    auto &data = *static_cast<NurbsTransformData *>(tc->custom.type.data);
    data.linear = double3x3(float3x3(matrix));
  }
}

void nurbs_transform_reset(TransInfo *t)
{
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    if (auto *data = static_cast<NurbsTransformData *>(tc->custom.type.data)) {
      data->reset_requested = true;
      if (data->slide_coordinates) {
        for (int i = 0; i < tc->data_len; i++) {
          zero_v3(tc->data[i].iloc);
          zero_v3(tc->data[i].loc);
        }
        data->slide_coordinates = false;
      }
    }
  }
}

bool nurbs_take_initial_extrude_constraint(TransInfo *t)
{
  auto &data = *static_cast<NurbsTransformData *>(t->data_container[0].custom.type.data);
  if (data.axis_key_pressed) {
    return false;
  }
  data.axis_key_pressed = true;
  return data.op && data.op->opm &&
         (STREQ(data.op->opm->type->idname, "CURVE_OT_extrude_move") ||
          STREQ(data.op->opm->type->idname, "CURVE_OT_extrude_manifold")) &&
         t->orient_curr == O_SET && t->orient[O_SET].type == V3D_ORIENT_NORMAL;
}

void nurbs_translation_init(TransInfo *t, wmOperator *op)
{
  auto &data = *static_cast<NurbsTransformData *>(t->data_container[0].custom.type.data);
  data.op = op;
  if (op == nullptr || (t->flag & T_MODAL)) {
    return;
  }
  if (PropertyRNA *property = RNA_struct_find_property(op->ptr, "value_precision")) {
    const std::string stored = RNA_property_string_get(op->ptr, property);
    if (!stored.empty()) {
      data.replay = TranslationPrecision::deserialize(stored);
      if (!data.replay) {
        BKE_report(t->reports, RPT_ERROR, "Invalid precise NURBS translation replay value");
        t->state = TRANS_CANCEL;
      }
    }
  }
  double3 exact = data.replay ? data.replay->space : double3(t->values);
  bool has_exact = false;
  for (int axis = 0; axis < 3; axis++) {
    PropertyRNA *property = RNA_struct_find_property(op->ptr,
                                                     TRANSLATION_PRECISE_PROPERTIES[axis]);
    if (!property) {
      continue;
    }
    const std::string text = RNA_property_string_get(op->ptr, property);
    if (text.empty()) {
      continue;
    }
    has_exact = true;
    /* Plain expressions are in Blender units; explicit physical units use the scene scale. */
    const int type = BKE_unit_string_contains_unit(text.c_str(), B_UNIT_LENGTH) ? B_UNIT_LENGTH :
                                                                                  B_UNIT_NONE;
    char *error = nullptr;
    const bool valid = user_string_to_number(
        t->context, text.c_str(), t->scene->unit, type, &exact[axis], nullptr, true, &error, true);
    if (!valid || !std::isfinite(exact[axis])) {
      BKE_reportf(
          t->reports, RPT_ERROR, "Invalid exact NURBS movement: %s", error ? error : text.c_str());
      t->state = TRANS_CANCEL;
    }
    MEM_SAFE_DELETE(error);
  }
  if (has_exact) {
    data.exact_space = exact;
    t->flag |= T_INPUT_IS_VALUES_FINAL;
  }
}

bool nurbs_translation_replay(TransInfo *t, double3 &r_space, double3 &r_world)
{
  const auto &data = *static_cast<const NurbsTransformData *>(
      t->data_container[0].custom.type.data);
  if (data.exact_space) {
    r_space = *data.exact_space;
    if (data.replay && r_space == data.replay->space &&
        float3x3(t->spacemtx) == data.replay->orientation)
    {
      r_world = data.replay->world;
    }
    else {
      r_world = double3x3(float3x3(t->spacemtx)) * r_space;
    }
    return true;
  }
  if (!data.replay) {
    return false;
  }
  const auto value = data.replay->replay(float3(t->values), float3x3(t->spacemtx));
  r_space = value.space;
  r_world = value.world;
  return true;
}

void nurbs_snap_source_set(TransInfo *t)
{
  auto &data = *static_cast<NurbsTransformData *>(t->data_container[0].custom.type.data);
  data.custom_snap_source = double3(t->tsnap.snap_source);
  /* Keep an authoritative point when the picker provides one. Other snap modes use the
   * same world-space snap location as mesh transforms. */
  if (!(t->tsnap.status & SNAP_MULTI_POINTS) &&
      ELEM(t->tsnap.target_type, SCE_SNAP_TO_POINT, SCE_SNAP_TO_EDGE_ENDPOINT) &&
      t->tsnap.object_context && t->tsnap.object_context->ret.point_location)
  {
    data.custom_snap_source = *t->tsnap.object_context->ret.point_location;
  }
}

bool nurbs_translation_snap(TransInfo *t, double3 &r_world, std::string &r_error)
{
  const bool custom_source = t->tsnap.snap_source_fn == nullptr;
  if ((!ELEM(t->tsnap.target_type, SCE_SNAP_TO_POINT, SCE_SNAP_TO_EDGE_ENDPOINT) &&
       !(t->modifiers & MOD_SNAP_FORCED) && !custom_source) ||
      (t->tsnap.status & SNAP_MULTI_POINTS) || (t->tsnap.flag & SCE_SNAP_ROTATE) ||
      (custom_source && !(t->tsnap.status & SNAP_SOURCE_FOUND)))
  {
    r_error = "Native NURBS move requires point snapping or a custom snap base without snap rotation";
    return false;
  }
  const TransDataContainer *active = &t->data_container[0];
  if (t->data_container_len > 1) {
    const Object *owner = CTX_data_edit_object(t->context);
    FOREACH_TRANS_DATA_CONTAINER (t, tc) {
      if (tc->obedit == owner) {
        active = tc;
        break;
      }
    }
  }
  const TransDataContainer &tc = *active;
  const auto &data = *static_cast<const NurbsTransformData *>(tc.custom.type.data);
  const double4x4 matrix(tc.obedit->object_to_world());
  double3 target(t->tsnap.snap_target);
  if (!(t->modifiers & MOD_SNAP_FORCED) && t->tsnap.object_context &&
      t->tsnap.object_context->ret.point_location)
  {
    target = *t->tsnap.object_context->ret.point_location;
  }
  double3 source(0);
  const Span<TransDataContainer> containers(t->data_container, t->data_container_len);
  const auto visit_centers = [&](const auto &fn) {
    for (const TransDataContainer &owner : containers) {
      const auto &item = *static_cast<const NurbsTransformData *>(owner.custom.type.data);
      const double4x4 world(owner.obedit->object_to_world());
      for (const int i : item.centers.index_range()) {
        fn(owner, i, math::transform_point(world, item.centers[i]));
      }
    }
  };
  auto median = [&]() {
    double3 center(0);
    if (containers.size() > 1) {
      visit_centers([&](const TransDataContainer &, int, const double3 &position) {
        center += position / double(t->data_len_all);
      });
      return center;
    }
    for (const double3 &position : data.centers) {
      center += position / double(data.centers.size());
    }
    return math::transform_point(matrix, center);
  };
  if (custom_source) {
    const auto &input = *static_cast<const NurbsTransformData *>(
        t->data_container[0].custom.type.data);
    source = input.custom_snap_source.value_or(double3(t->tsnap.snap_source));
  }
  else if (t->tsnap.source_operation == SCE_SNAP_SOURCE_CLOSEST) {
    /* Follow Blender's chosen float picking proxy back to its double source representative.
     * If several sources share one proxy, prefer the closest authoritative point. */
    std::optional<double> distance;
    visit_centers([&](const TransDataContainer &owner, const int i, const double3 &position) {
      float3 proxy(owner.data[i].center);
      mul_m4_v3(owner.mat, proxy);
      if (proxy != float3(t->tsnap.snap_source)) {
        return;
      }
      const double value = math::distance_squared(position, target);
      if (!distance || value < *distance) {
        source = position;
        distance = value;
      }
    });
    if (!distance) {
      r_error = "NURBS snap base no longer identifies a selected source endpoint";
      return false;
    }
  }
  else if (t->tsnap.source_operation == SCE_SNAP_SOURCE_ACTIVE ||
           (t->tsnap.source_operation == SCE_SNAP_SOURCE_CENTER &&
            t->around == V3D_AROUND_ACTIVE && !(t->flag & T_OVERRIDE_CENTER)))
  {
    if (!data.control_points.is_empty()) {
      const auto active = data.original.selection().active_control_point;
      const int slot = active ? data.control_points.first_index_of_try(*active) : -1;
      source = math::transform_point(matrix, data.centers[slot >= 0 ? slot : 0]);
    }
    else {
      const auto groups = nurbs::selection_transform_groups(data.original.geometry(),
                                                            data.original.selection(),
                                                            nurbs::SelectionPivot::Active,
                                                            &r_error);
      if (!groups || groups->is_empty()) {
        return false;
      }
      source = math::transform_point(matrix, (*groups)[0].center);
    }
  }
  else if (t->tsnap.source_operation == SCE_SNAP_SOURCE_CENTER &&
           ((t->flag & T_OVERRIDE_CENTER) || t->around == V3D_AROUND_CURSOR))
  {
    source = double3(t->center_global);
  }
  else if (t->tsnap.source_operation == SCE_SNAP_SOURCE_CENTER &&
           t->around == V3D_AROUND_CENTER_BOUNDS)
  {
    double3 low = math::transform_point(matrix, data.centers[0]), high = low;
    visit_centers([&](const TransDataContainer &, int, const double3 &world) {
      low = math::min(low, world);
      high = math::max(high, world);
    });
    source = low * 0.5 + high * 0.5;
  }
  else {
    source = median();
  }
  r_world = target - source;
  if (t->con.mode & CON_APPLY) {
    /* Point snapping uses the same axis/plane projection as Blender's mesh transforms. */
    r_world = double3x3(float3x3(t->con.pmtx)) * r_world;
  }
  return true;
}

void nurbs_translation_update(TransInfo *t, const double3 &space, const double3 &world)
{
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    auto &data = *static_cast<NurbsTransformData *>(tc->custom.type.data);
    data.offset = world;
    data.final_value = TranslationPrecision{space, world, float3x3(t->spacemtx)};
  }
}

static void after_trans_nurbs(bContext * /*C*/, TransInfo *t)
{
  if (t->state == TRANS_CANCEL) {
    restore_nurbs_group(t);
    return;
  }
  if (t->mode == TFM_DUMMY) {
    return;
  }
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    auto &data = *static_cast<NurbsTransformData *>(tc->custom.type.data);
    if (data.transform_preview_active) {
      /* Confirmation publishes the exact source through the ordinary evaluation path. This
       * clears the temporary display before undo storage, mode changes or subsequent tools. */
      Curve &curve = *id_cast<Curve *>(tc->obedit->data);
      std::string error;
      if (!ed::nurbs::edit_commit(
              *t->bmain, curve, data.current.copy_for_edit(), data.current, &error))
      {
        BKE_reportf(
            t->reports, RPT_ERROR, "NURBS transform could not finalize: %s", error.c_str());
        t->state = TRANS_CANCEL;
        restore_nurbs_group(t);
        return;
      }
      data.current = curve.editnurb->nurbs_edit->read_snapshot();
      data.transform_preview_active = false;
      NURBS_DEBUG_LOG("transform preview confirmed: ordinary source evaluation restored");
    }
    if (!data.opened_manifold_exit && data.op && data.op->opm &&
        STREQ(data.op->opm->type->idname, "CURVE_OT_extrude_manifold"))
    {
      Curve &curve = *id_cast<Curve *>(tc->obedit->data);
      std::string error;
      NURBS_DEBUG_LOG("manifold confirm offset %.17g %.17g %.17g",
                      data.offset.x,
                      data.offset.y,
                      data.offset.z);
      if (!ed::nurbs::finish_manifold_extrusion(*t->bmain,
                                                curve,
                                                t->scene->toolsettings->doublimit,
                                                data.world_to_local * data.offset,
                                                &error))
      {
        NURBS_DEBUG_LOG("manifold confirm rejected: %s", error.c_str());
        BKE_reportf(t->reports, RPT_ERROR, "NURBS manifold extrusion: %s", error.c_str());
        t->state = TRANS_CANCEL;
        restore_nurbs_group(t);
        return;
      }
      data.current = curve.editnurb->nurbs_edit->read_snapshot();
    }
    if (t->mode == TFM_TRANSLATION && data.op && data.final_value) {
      if (PropertyRNA *property = RNA_struct_find_property(data.op->ptr, "value_precision")) {
        RNA_property_string_set(data.op->ptr, property, data.final_value->serialize().c_str());
      }
      for (int axis = 0; axis < 3; axis++) {
        if (PropertyRNA *property = RNA_struct_find_property(data.op->ptr,
                                                             TRANSLATION_PRECISE_PROPERTIES[axis]))
        {
          char value[NUM_STR_REP_LEN];
          BLI_snprintf(value, sizeof(value), "%.17g", data.final_value->space[axis]);
          RNA_property_string_set(data.op->ptr, property, value);
        }
      }
    }
    if (data.changed && data.position_error_bound > 0) {
      BKE_reportf(t->reports,
                  RPT_INFO,
                  "NURBS transform coefficient rounding bound: %.17g local units",
                  data.position_error_bound);
    }
    if (data.changed && data.boundary_error_bound > 0) {
      BKE_reportf(t->reports,
                  RPT_INFO,
                  "NURBS transform additional edge/surface agreement bound: %.17g local units",
                  data.boundary_error_bound);
    }
    if (data.changed && data.reparameterized_faces) {
      BKE_reportf(t->reports,
                  RPT_INFO,
                  "NURBS transform: %d planar quad charts rebuilt; whole-face error bound %.17g "
                  "local units",
                  data.reparameterized_faces,
                  data.chart_error_bound);
    }
  }
}

TransConvertTypeInfo TransConvertType_Nurbs = {
    /*flags*/ T_EDIT | T_POINTS,
    /*create_trans_data*/ create_trans_nurbs,
    /*recalc_data*/ recalc_trans_nurbs,
    /*special_aftertrans_update*/ after_trans_nurbs,
};

}  // namespace blender::ed::transform
