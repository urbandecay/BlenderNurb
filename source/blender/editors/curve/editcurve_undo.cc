/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 */

#include "MEM_guardedalloc.h"

#include "CLG_log.h"

#include "DNA_anim_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_array.hh"
#include "BLI_array_utils.h"
#include "BLI_ghash.h"
#include "BLI_listbase.h"

#include "BKE_anim_data.hh"
#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_fcurve.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_edit.hh"
#include "BKE_object.hh"
#include "BKE_undo_system.hh"

#include "DEG_depsgraph.hh"

#include "ED_curve.hh"
#include "ED_undo.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "curve_intern.hh"

namespace blender {

/** We only need this locally. */
static CLG_LogRef LOG = {"undo.curve"};

/* -------------------------------------------------------------------- */
/** \name Undo Conversion
 * \{ */

namespace {

/* A fully indexed spline has one original control per edit point. Keep these in
 * spline order in the undo step instead of cloning a pointer map and allocating
 * two blocks per point. Deleted, converted and mixed controls can need the
 * general sparse mapping, so check every association before using this path. */
template<typename T> struct UndoControl {
  CVKeyIndex index;
  T original;
};

template<typename T> static T *controls(Nurb &nu)
{
  if constexpr (std::is_same_v<T, BezTriple>) {
    return nu.bezt;
  }
  else {
    return nu.bp;
  }
}

template<typename T>
static Array<UndoControl<T>> *pack_controls(EditNurb &edit)
{
  const CVKeyIndexMap &indices = *edit.keyindex;
  int64_t count = 0;
  for (Nurb &nu : edit.nurbs) {
    if (!controls<T>(nu)) {
      return nullptr;
    }
    count += int64_t(nu.pntsu) * (nu.bezt ? 1 : nu.pntsv);
  }
  if (count != indices.size() || count == 0) {
    return nullptr;
  }
  Array<UndoControl<T>> packed(count);
  int64_t offset = 0;
  for (Nurb &nu : edit.nurbs) {
    T *points = controls<T>(nu);
    for (const int i : IndexRange(nu.pntsu * (nu.bezt ? 1 : nu.pntsv))) {
      const CVKeyIndex *index = indices.lookup_default(points + i, nullptr);
      if (!index || !index->orig_cv || MEM_allocN_len(index->orig_cv) != sizeof(T)) {
        return nullptr;
      }
      UndoControl<T> &item = packed[offset++];
      item.index = *index;
      item.index.orig_cv = nullptr;
      memcpy(&item.original, index->orig_cv, sizeof(T));
    }
  }
  return MEM_new<Array<UndoControl<T>>>(__func__, std::move(packed));
}

template<typename T>
static void restore_controls(EditNurb &edit, const Array<UndoControl<T>> &packed)
{
  /* Live records are individually owned, since subsequent editing can remove
   * arbitrary points. Reuse their allocations if the type and count agree.
   * No old pointer keys are carried across the restore. */
  Vector<CVKeyIndex *> reusable;
  if (edit.keyindex && edit.keyindex->size() == packed.size()) {
    reusable.reserve(packed.size());
    for (CVKeyIndex *index : edit.keyindex->values()) {
      if (!index || !index->orig_cv || MEM_allocN_len(index->orig_cv) != sizeof(T)) {
        reusable.clear();
        break;
      }
      reusable.append(index);
    }
  }
  if (reusable.is_empty()) {
    BKE_curve_editNurb_keyIndex_free(&edit.keyindex);
    edit.keyindex = MEM_new<CVKeyIndexMap>(__func__);
    edit.keyindex->reserve(packed.size());
  }
  else {
    edit.keyindex->clear_and_keep_capacity();
  }
  int64_t offset = 0;
  for (Nurb &nu : edit.nurbs) {
    T *points = controls<T>(nu);
    for (const int i : IndexRange(nu.pntsu * (nu.bezt ? 1 : nu.pntsv))) {
      const UndoControl<T> &item = packed[offset];
      CVKeyIndex *index;
      void *original;
      if (reusable.is_empty()) {
        index = MEM_new_uninitialized<CVKeyIndex>(__func__);
        original = MEM_new_uninitialized<T>(__func__);
      }
      else {
        index = reusable[offset];
        original = index->orig_cv;
      }
      *index = item.index;
      index->orig_cv = original;
      memcpy(original, &item.original, sizeof(T));
      edit.keyindex->add_new(points + i, index);
      ++offset;
    }
  }
  BLI_assert(offset == packed.size());
}

struct UndoCurve {
  ListBaseT<Nurb> nubase;
  bke::nurbs::EditSnapshot *nurbs_snapshot;
  int actvert;
  CVKeyIndexMap *undoIndex;
  Array<UndoControl<BezTriple>> *bezier_indices;
  Array<UndoControl<BPoint>> *point_indices;

  /* Historical note: Once upon a time, this code also made a backup of F-Curves, in an attempt to
   * enable undo of animation changes. This was very limited, as it only backed up the animation
   * of the curve ID; all the other IDs whose animation was shown in the dope sheet, timeline, etc.
   * was ignored. It also ignored the NLA, and deleted Action groups even when the animation was
   * not touched by the user.
   *
   * With the introduction of slotted Actions, a decision had to be made to either port this
   * behavior or remove it. The latter was chosen. For more information, see #135585. */
  ListBaseT<FCurve> drivers;

  int actnu;
  eCurveFlag flag;

  /* Stored in the object, needed since users may change the active key while in edit-mode. */
  struct {
    short shapenr;
  } obedit;

  size_t undo_size;
};

}  // namespace

static void undocurve_to_editcurve(Main *bmain, UndoCurve *ucu, Curve *cu, short *r_shapenr)
{
  ListBaseT<Nurb> *undobase = &ucu->nubase;
  ListBaseT<Nurb> *editbase = BKE_curve_editNurbs_get(cu);
  EditNurb *editnurb = cu->editnurb;
  AnimData *ad = BKE_animdata_from_id(&cu->id);

  if (ucu->nurbs_snapshot != nullptr) {
    std::string error;
    if (editnurb->nurbs_edit != nullptr) {
      if (!bke::nurbs::curve_validate_source(*cu, &error) ||
          !editnurb->nurbs_edit->restore(*ucu->nurbs_snapshot, &error))
      {
        CLOG_ERROR(&LOG, "Unable to restore NURBS undo source: %s", error.c_str());
        return;
      }
    }
    else if (!editbase->is_empty()) {
      if (!bke::nurbs::curve_edit_restore_native(*cu, *ucu->nurbs_snapshot, &error)) {
        CLOG_ERROR(&LOG, "Unable to restore NURBS source transition: %s", error.c_str());
        return;
      }
    }
    else {
      if (cu->nurbs_geometry == nullptr || !cu->nurb.is_empty()) {
        CLOG_ERROR(&LOG, "NURBS undo source conflicts with legacy curve data");
        return;
      }
      const auto &snapshot = *ucu->nurbs_snapshot;
      auto edit = bke::nurbs::EditData::create(*snapshot.geometry, snapshot.selection, &error);
      if (!edit) {
        CLOG_ERROR(&LOG, "Unable to create NURBS undo source: %s", error.c_str());
        return;
      }
      editnurb->nurbs_edit = edit.release();
    }
  }
  else if (editnurb->nurbs_edit != nullptr) {
    std::string error;
    if (!bke::nurbs::curve_edit_restore_tagged(*cu, *undobase, &error)) {
      CLOG_ERROR(&LOG, "Unable to restore tagged NURBS source transition: %s", error.c_str());
      return;
    }
  }

  BKE_nurbList_free(editbase);

  if (ucu->undoIndex) {
    BKE_curve_editNurb_keyIndex_free(&editnurb->keyindex);
    editnurb->keyindex = ED_curve_keyindex_hash_duplicate(ucu->undoIndex);
  }

  if (ad) {
    BKE_fcurves_free(&ad->drivers);
    BKE_fcurves_copy(&ad->drivers, &ucu->drivers);
  }

  /* Copy. */
  for (Nurb &nu : *undobase) {
    Nurb *newnu = BKE_nurb_duplicate(&nu);

    if (editnurb->keyindex && !ucu->bezier_indices && !ucu->point_indices) {
      ED_curve_keyindex_update_nurb(editnurb, &nu, newnu);
    }

    BLI_addtail(editbase, newnu);
  }

  if (ucu->bezier_indices) {
    restore_controls(*editnurb, *ucu->bezier_indices);
  }
  else if (ucu->point_indices) {
    restore_controls(*editnurb, *ucu->point_indices);
  }

  cu->actvert = ucu->actvert;
  cu->actnu = ucu->actnu;
  cu->flag = ucu->flag;
  *r_shapenr = ucu->obedit.shapenr;
  ED_curve_updateAnimPaths(bmain, cu);
}

static void undocurve_from_editcurve(UndoCurve *ucu, Curve *cu, const short shapenr)
{
  BLI_assert(BLI_array_is_zeroed(ucu, 1));
  ListBaseT<Nurb> *nubase = BKE_curve_editNurbs_get(cu);
  EditNurb *editnurb = cu->editnurb, tmpEditnurb;
  AnimData *ad = BKE_animdata_from_id(&cu->id);

  if (editnurb->nurbs_edit != nullptr) {
    ucu->nurbs_snapshot = MEM_new<bke::nurbs::EditSnapshot>(__func__,
                                                            editnurb->nurbs_edit->snapshot());
    ucu->undo_size += bke::nurbs::snapshot_memory_size(*ucu->nurbs_snapshot);
  }

  /* TODO: include size of drivers & undoIndex */
  // ucu->undo_size = 0;

  if (editnurb->keyindex) {
    if (!editnurb->nurbs.is_empty() && !ucu->nurbs_snapshot) {
      if (static_cast<Nurb *>(editnurb->nurbs.first)->bezt) {
        ucu->bezier_indices = pack_controls<BezTriple>(*editnurb);
      }
      else {
        ucu->point_indices = pack_controls<BPoint>(*editnurb);
      }
    }
    if (!ucu->bezier_indices && !ucu->point_indices) {
      ucu->undoIndex = ED_curve_keyindex_hash_duplicate(editnurb->keyindex);
      tmpEditnurb.keyindex = ucu->undoIndex;
    }
  }

  if (ad) {
    BKE_fcurves_copy(&ucu->drivers, &ad->drivers);
  }

  /* Copy. */
  for (Nurb &nu : *nubase) {
    Nurb *newnu = BKE_nurb_duplicate(&nu);

    if (ucu->undoIndex) {
      ED_curve_keyindex_update_nurb(&tmpEditnurb, &nu, newnu);
    }

    BLI_addtail(&ucu->nubase, newnu);

    ucu->undo_size += ((nu.bezt ? (sizeof(BezTriple) * nu.pntsu) : 0) +
                       (nu.bp ? (sizeof(BPoint) * (nu.pntsu * nu.pntsv)) : 0) +
                       (nu.knotsu ? (sizeof(float) * KNOTSU(&nu)) : 0) +
                       (nu.knotsv ? (sizeof(float) * KNOTSV(&nu)) : 0) + sizeof(Nurb));
  }

  ucu->actvert = cu->actvert;
  ucu->actnu = cu->actnu;
  ucu->flag = cu->flag;

  ucu->obedit.shapenr = shapenr;
}

static void undocurve_free_data(UndoCurve *uc)
{
  MEM_SAFE_DELETE(uc->nurbs_snapshot);
  MEM_SAFE_DELETE(uc->bezier_indices);
  MEM_SAFE_DELETE(uc->point_indices);
  BKE_nurbList_free(&uc->nubase);

  BKE_curve_editNurb_keyIndex_free(&uc->undoIndex);

  BKE_fcurves_free(&uc->drivers);
}

static Object *editcurve_object_from_context(bContext *C)
{
  const Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Object *obedit = BKE_view_layer_edit_object_get(view_layer);
  if (obedit && ELEM(obedit->type, OB_CURVES_LEGACY, OB_SURF)) {
    Curve *cu = id_cast<Curve *>(obedit->data);
    if (BKE_curve_editNurbs_get(cu) != nullptr) {
      return obedit;
    }
  }
  return nullptr;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Implements ED Undo System
 *
 * \note This is similar for all edit-mode types.
 * \{ */

struct CurveUndoStep_Elem {
  UndoRefID_Object obedit_ref;
  UndoCurve data;
};

struct CurveUndoStep {
  UndoStep step;
  /** See #ED_undo_object_editmode_validate_scene_from_windows code comment for details. */
  UndoRefID_Scene scene_ref;
  CurveUndoStep_Elem *elems;
  uint elems_len;
};

static bool curve_undosys_poll(bContext *C)
{
  Object *obedit = editcurve_object_from_context(C);
  return (obedit != nullptr);
}

static bool curve_undosys_step_encode(bContext *C, Main *bmain, UndoStep *us_p)
{
  CurveUndoStep *us = reinterpret_cast<CurveUndoStep *>(us_p);

  /* Important not to use the 3D view when getting objects because all objects
   * outside of this list will be moved out of edit-mode when reading back undo steps. */
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Vector<Object *> objects = ED_undo_editmode_objects_from_view_layer(*bmain, scene, view_layer);

  us->scene_ref.ptr = scene;
  us->elems = MEM_new_array_zeroed<CurveUndoStep_Elem>(objects.size(), __func__);
  us->elems_len = objects.size();

  for (uint i = 0; i < objects.size(); i++) {
    Object *ob = objects[i];
    Curve *cu = id_cast<Curve *>(ob->data);
    CurveUndoStep_Elem *elem = &us->elems[i];

    elem->obedit_ref.ptr = ob;
    undocurve_from_editcurve(&elem->data, id_cast<Curve *>(ob->data), ob->shapenr);
    cu->editnurb->needs_flush_to_id = 1;
    us->step.data_size += elem->data.undo_size;
  }

  bmain->is_memfile_undo_flush_needed = true;

  return true;
}

static void curve_undosys_step_decode(
    bContext *C, Main *bmain, UndoStep *us_p, const eUndoStepDir /*dir*/, bool /*is_final*/)
{
  CurveUndoStep *us = reinterpret_cast<CurveUndoStep *>(us_p);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);

  ED_undo_object_editmode_validate_scene_from_windows(
      CTX_wm_manager(C), us->scene_ref.ptr, &scene, &view_layer);
  ED_undo_object_editmode_restore_helper(
      scene, view_layer, &us->elems[0].obedit_ref.ptr, us->elems_len, sizeof(*us->elems));

  BLI_assert(BKE_object_is_in_editmode(us->elems[0].obedit_ref.ptr));

  for (uint i = 0; i < us->elems_len; i++) {
    CurveUndoStep_Elem *elem = &us->elems[i];
    Object *obedit = elem->obedit_ref.ptr;
    Curve *cu = id_cast<Curve *>(obedit->data);
    if (cu->editnurb == nullptr) {
      /* Should never fail, may not crash but can give odd behavior. */
      CLOG_ERROR(&LOG,
                 "name='%s', failed to enter edit-mode for object '%s', undo state invalid",
                 us_p->name,
                 obedit->id.name);
      continue;
    }
    const bool was_native = cu->editnurb->nurbs_edit != nullptr;
    undocurve_to_editcurve(bmain, &elem->data, id_cast<Curve *>(obedit->data), &obedit->shapenr);
    cu->editnurb->needs_flush_to_id = 1;
    /* Source-kind transitions change the persistent payload as well as the edit data. */
    const bool source_changed = was_native != (cu->editnurb->nurbs_edit != nullptr);
    DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY | (source_changed ? ID_RECALC_SYNC_TO_EVAL : 0));
  }

  /* The first element is always active */
  ED_undo_object_set_active_or_warn(
      *bmain, scene, view_layer, us->elems[0].obedit_ref.ptr, us_p->name, &LOG);

  /* Check after setting active (unless undoing into another scene). */
  BLI_assert(curve_undosys_poll(C) || (scene != CTX_data_scene(C)));

  bmain->is_memfile_undo_flush_needed = true;

  WM_event_add_notifier(C, NC_GEOM | ND_DATA, nullptr);
}

static void curve_undosys_step_free(UndoStep *us_p)
{
  CurveUndoStep *us = reinterpret_cast<CurveUndoStep *>(us_p);

  for (uint i = 0; i < us->elems_len; i++) {
    CurveUndoStep_Elem *elem = &us->elems[i];
    undocurve_free_data(&elem->data);
  }
  MEM_delete(us->elems);
}

static void curve_undosys_foreach_ID_ref(UndoStep *us_p,
                                         UndoTypeForEachIDRefFn foreach_ID_ref_fn,
                                         void *user_data)
{
  CurveUndoStep *us = reinterpret_cast<CurveUndoStep *>(us_p);

  foreach_ID_ref_fn(user_data, (reinterpret_cast<UndoRefID *>(&us->scene_ref)));
  for (uint i = 0; i < us->elems_len; i++) {
    CurveUndoStep_Elem *elem = &us->elems[i];
    foreach_ID_ref_fn(user_data, (reinterpret_cast<UndoRefID *>(&elem->obedit_ref)));
  }
}

void ED_curve_undosys_type(UndoType *ut)
{
  ut->name = "Edit Curve";
  ut->poll = curve_undosys_poll;
  ut->step_encode = curve_undosys_step_encode;
  ut->step_decode = curve_undosys_step_decode;
  ut->step_free = curve_undosys_step_free;

  ut->step_foreach_ID_ref = curve_undosys_foreach_ID_ref;

  ut->flags = UNDOTYPE_FLAG_NEED_CONTEXT_FOR_ENCODE;

  ut->step_size = sizeof(CurveUndoStep);
}

/** \} */

}  // namespace blender
