/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 */

#include <cfloat>

#include "DNA_windowmanager_types.h"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_nurbs_boolean.hh"
#include "BKE_nurbs_edit.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_enum_types.hh"

#include "ED_nurbs.hh"
#include "ED_undo.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "curve_intern.hh"

namespace blender {

static wmOperatorStatus nurbs_control_points_toggle_exec(bContext *C, wmOperator * /*op*/)
{
  Object *object = CTX_data_edit_object(C);
  Curve *curve = id_cast<Curve *>(object->data);
  if (!(curve->flag & CU_SHOW_NURBS_CONTROL_POINTS)) {
    std::string error;
    if (!ed::nurbs::select_control_points_from_components(*CTX_data_main(C), *curve, &error)) {
      BKE_report(CTX_wm_reports(C), RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  curve->flag ^= CU_SHOW_NURBS_CONTROL_POINTS;
  BKE_curve_batch_cache_dirty_tag(curve, BKE_CURVE_BATCH_DIRTY_ALL);
  DEG_id_tag_update(&curve->id, ID_RECALC_GEOMETRY | ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, curve);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus nurbs_control_points_sequence_invoke(bContext *C,
                                                             wmOperator *op,
                                                             const wmEvent * /*event*/)
{
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus nurbs_control_points_sequence_modal(bContext *C,
                                                            wmOperator * /*op*/,
                                                            const wmEvent *event)
{
  if (event->type != EVT_MODAL_MAP) {
    return OPERATOR_RUNNING_MODAL;
  }
  switch (event->val) {
    case NURBS_CONTROL_POINTS_MODAL_TOGGLE: {
      const wmOperatorStatus status = nurbs_control_points_toggle_exec(C, nullptr);
      if (status & OPERATOR_FINISHED) {
        ED_undo_push(C, "Show NURBS Control Points");
      }
      return status;
    }
    case NURBS_CONTROL_POINTS_MODAL_CIRCLE_SELECT: {
      wmEvent circle_event = *event;
      circle_event.type = EVT_CKEY;
      circle_event.val = KM_RELEASE;
      WM_operator_name_call(
          C, "VIEW3D_OT_select_circle", wm::OpCallContext::InvokeDefault, nullptr, &circle_event);
      return OPERATOR_FINISHED;
    }
    case NURBS_CONTROL_POINTS_MODAL_CANCEL:
      return OPERATOR_CANCELLED;
    default:
      return OPERATOR_RUNNING_MODAL;
  }
}

void CURVE_OT_nurbs_control_points_toggle(wmOperatorType *ot)
{
  ot->name = "Show NURBS Control Points";
  ot->idname = "CURVE_OT_nurbs_control_points_toggle";
  ot->description = "Toggle the NURBS control polygon and control points in the viewport";
  ot->exec = nurbs_control_points_toggle_exec;
  ot->poll = ed::nurbs::topology_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void CURVE_OT_nurbs_control_points_sequence(wmOperatorType *ot)
{
  ot->name = "NURBS Control Points Shortcut";
  ot->idname = "CURVE_OT_nurbs_control_points_sequence";
  ot->description =
      "Press P while holding C to toggle NURBS control points; release C for Circle "
      "Select";
  ot->invoke = nurbs_control_points_sequence_invoke;
  ot->modal = nurbs_control_points_sequence_modal;
  ot->poll = ed::nurbs::topology_edit_poll;
  ot->flag = OPTYPE_BLOCKING;
}

static wmOperatorStatus nurbs_rip_invoke(bContext *C, wmOperator * /*op*/, const wmEvent *event)
{
  return ed::nurbs::rip(C, event->mval) ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
}

void CURVE_OT_rip(wmOperatorType *ot)
{
  ot->name = "Rip NURBS";
  ot->idname = "CURVE_OT_rip";
  ot->description = "Disconnect a selected NURBS vertex or edge path on the cursor side";
  ot->invoke = nurbs_rip_invoke;
  ot->poll = ed::nurbs::topology_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_DEPENDS_ON_CURSOR;
}

static const EnumPropertyItem nurbs_merge_items[] = {
    {int(bke::nurbs::VertexMergeMode::Center),
     "CENTER",
     0,
     "At Center",
     "Merge at the selected vertices' mean position"},
    {int(bke::nurbs::VertexMergeMode::Cursor), "CURSOR", 0, "At Cursor", "Merge at the 3D cursor"},
    {int(bke::nurbs::VertexMergeMode::Collapse),
     "COLLAPSE",
     0,
     "Collapse",
     "Merge each connected selected edge group"},
    {int(bke::nurbs::VertexMergeMode::First),
     "FIRST",
     0,
     "At First",
     "Merge at the first selected vertex"},
    {int(bke::nurbs::VertexMergeMode::Last),
     "LAST",
     0,
     "At Last",
     "Merge at the last selected vertex"},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem *nurbs_merge_items_get(bContext *C,
                                                     PointerRNA *,
                                                     PropertyRNA *,
                                                     bool *r_free)
{
  if (!C) {
    return nurbs_merge_items;
  }
  EnumPropertyItem *items = nullptr;
  int count = 0;
  for (const auto mode : {bke::nurbs::VertexMergeMode::Center,
                          bke::nurbs::VertexMergeMode::Cursor,
                          bke::nurbs::VertexMergeMode::Collapse})
  {
    RNA_enum_items_add_value(&items, &count, nurbs_merge_items, int(mode));
  }
  const Object *object = CTX_data_edit_object(C);
  const Curve *curve = object ? id_cast<const Curve *>(object->data) : nullptr;
  if (curve && curve->editnurb && curve->editnurb->nurbs_edit) {
    const auto source = curve->editnurb->nurbs_edit->read_snapshot();
    const auto &history = source.selection().history;
    if (!history.is_empty()) {
      if (history.first().domain == bke::nurbs::ElementDomain::Vertex) {
        RNA_enum_items_add_value(
            &items, &count, nurbs_merge_items, int(bke::nurbs::VertexMergeMode::First));
      }
      if (history.last().domain == bke::nurbs::ElementDomain::Vertex) {
        RNA_enum_items_add_value(
            &items, &count, nurbs_merge_items, int(bke::nurbs::VertexMergeMode::Last));
      }
    }
  }
  RNA_enum_item_end(&items, &count);
  *r_free = true;
  return items;
}

static wmOperatorStatus nurbs_merge_exec(bContext *C, wmOperator *op)
{
  return ed::nurbs::merge(C,
                          bke::nurbs::VertexMergeMode(RNA_enum_get(op->ptr, "type")),
                          RNA_float_get(op->ptr, "max_error")) ?
             OPERATOR_FINISHED :
             OPERATOR_CANCELLED;
}

void CURVE_OT_merge(wmOperatorType *ot)
{
  ot->name = "Merge NURBS";
  ot->idname = "CURVE_OT_merge";
  ot->description = "Merge selected source vertices and repair NURBS topology";
  ot->exec = nurbs_merge_exec;
  ot->invoke = WM_menu_invoke;
  ot->poll = ed::nurbs::topology_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ot->prop = RNA_def_enum(ot->srna,
                          "type",
                          nurbs_merge_items,
                          int(bke::nurbs::VertexMergeMode::Center),
                          "Type",
                          "Merge method");
  RNA_def_enum_funcs(ot->prop, nurbs_merge_items_get);
  WM_operatortype_props_advanced_begin(ot);
  RNA_def_float(ot->srna,
                "max_error",
                1.0e-9f,
                0,
                FLT_MAX,
                "Maximum Error",
                "Maximum allowed source construction roundoff, in object units",
                0,
                0.001f);
}

static wmOperatorStatus nurbs_dissolve_limited_exec(bContext *C, wmOperator *op)
{
  return ed::nurbs::dissolve_limited(C, RNA_float_get(op->ptr, "angle_limit")) ?
             OPERATOR_FINISHED :
             OPERATOR_CANCELLED;
}

void CURVE_OT_dissolve_limited(wmOperatorType *ot)
{
  ot->name = "Limited Dissolve";
  ot->idname = "CURVE_OT_dissolve_limited";
  ot->description =
      "Dissolve redundant NURBS edges and vertices while preserving the surface shape";
  ot->exec = nurbs_dissolve_limited_exec;
  ot->poll = ed::nurbs::topology_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  PropertyRNA *prop = RNA_def_float_rotation(ot->srna,
                                             "angle_limit",
                                             0,
                                             nullptr,
                                             0.0f,
                                             DEG2RADF(90.0f),
                                             "Max Angle",
                                             "Maximum angle between adjacent face normals",
                                             0.0f,
                                             DEG2RADF(90.0f));
  RNA_def_property_float_default(prop, DEG2RADF(5.0f));
}

static wmOperatorStatus nurbs_remove_doubles_exec(bContext *C, wmOperator *op)
{
  return ed::nurbs::merge_by_distance(C,
                                      RNA_float_get(op->ptr, "threshold"),
                                      RNA_boolean_get(op->ptr, "use_centroid"),
                                      RNA_boolean_get(op->ptr, "use_unselected"),
                                      RNA_float_get(op->ptr, "max_error")) ?
             OPERATOR_FINISHED :
             OPERATOR_CANCELLED;
}

void CURVE_OT_remove_doubles(wmOperatorType *ot)
{
  ot->name = "Merge by Distance";
  ot->idname = "CURVE_OT_remove_doubles";
  ot->description = "Merge native NURBS vertices based on their proximity";
  ot->exec = nurbs_remove_doubles_exec;
  ot->poll = ed::nurbs::topology_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_distance(ot->srna,
                         "threshold",
                         1e-4f,
                         1e-6f,
                         50.0f,
                         "Merge Distance",
                         "Maximum distance between elements to merge",
                         1e-5f,
                         10.0f);
  RNA_def_boolean(ot->srna,
                  "use_centroid",
                  true,
                  "Centroid Merge",
                  "Move vertices to the centroid of the duplicate cluster, otherwise retain "
                  "the vertex closest to its centroid");
  RNA_def_boolean(ot->srna,
                  "use_unselected",
                  false,
                  "Unselected",
                  "Merge selected to other unselected vertices");
  WM_operatortype_props_advanced_begin(ot);
  RNA_def_float(ot->srna,
                "max_error",
                1e-9f,
                0,
                FLT_MAX,
                "Maximum Error",
                "Maximum allowed source construction roundoff, in object units",
                0,
                0.001f);
}

static wmOperatorStatus nurbs_stitch_solid_exec(bContext *C, wmOperator *op)
{
  using namespace bke::nurbs;
  std::string error;
  auto edit = ed::nurbs::TopologyPreview::begin(C, &error);
  if (!edit) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  const auto &selected = edit->source().selection().faces;
  const Vector<int64_t> faces(selected.begin(), selected.end());
  auto result = stitch_solid(
      edit->source().geometry(), faces, RNA_float_get(op->ptr, "distance"), &error);
  if (!result || !edit->commit(C, std::move(*result), SelectionMode::Face, &error)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

void CURVE_OT_stitch_solid(wmOperatorType *ot)
{
  ot->name = "Stitch to Solid";
  ot->idname = "CURVE_OT_stitch_solid";
  ot->description = "Join matching NURBS sheet borders into one closed outward-facing solid";
  ot->exec = nurbs_stitch_solid_exec;
  ot->poll = ed::nurbs::topology_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_distance(ot->srna,
                         "distance",
                         1e-6f,
                         0.0f,
                         50.0f,
                         "Stitch Distance",
                         "Maximum distance for matching border vertices in object units",
                         0.0f,
                         0.01f);
}

}  // namespace blender
