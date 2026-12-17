/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <unordered_map>
#include <unordered_set>

#include "BKE_context.hh"
#include "BKE_report.hh"
#include "BKE_solid_preview.hh"
#include "DEG_depsgraph.hh"
#include "DNA_view3d_types.h"
#include "WM_api.hh"
#include "WM_types.hh"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.h"
#include "BLI_math_vector.hh"
#include "DNA_object_types.h"
#include "ED_solid.hh"
#include "MEM_guardedalloc.h"
#include "SOL_parameter_curves.hh"
#include "transform.hh"
#include "transform_convert.hh"

namespace blender::ed::transform {
namespace {
struct SolidTransform {
  std::unique_ptr<solid_editor::Session> session;
  Vector<float3> proxies;
  double3 offset = double3(0);
  double3x3 linear = double3x3::identity();
  bool changed = false;
  std::optional<solid::Affine> pending;
  void clear_preview()
  {
    if (pending) {
      bke::solid_drag_preview = {};
      pending.reset();
      DEG_id_tag_update(&session->object().id, ID_RECALC_TRANSFORM);
    }
  }
  ~SolidTransform()
  {
    clear_preview();
  }
  std::chrono::steady_clock::time_point profile_last_face_update{};
  size_t profile_face_update_count = 0;
};
void create_solid_data(TransDataContainer &tc, std::unique_ptr<solid_editor::Session> session)
{
  session->reuse_spline_display();
  auto *data = MEM_new<SolidTransform>(__func__);
  data->session = std::move(session);
  tc.custom.type.data = data;
  tc.custom.type.free_cb = [](TransInfo *, TransDataContainer *, TransCustomData *custom) {
    MEM_delete(static_cast<SolidTransform *>(custom->data));
    custom->data = nullptr;
  };
  const auto &source = data->session->source();
  /* A closed analytic conic may have just one topological seam vertex. Its geometric
   * center, rather than that seam, supplies the same median pivot as a divided circle. */
  std::unordered_set<solid::Id> selected(source.selection.vertices.begin(),
                                         source.selection.vertices.end());
  std::unordered_map<solid::Id, solid::Vec3> conic_centers;
  for (const auto &curve : source.model->curves) {
    if (curve.kind != solid::CurveKind::Conic)
      continue;
    bool all = true;
    double sweep = 0;
    std::vector<solid::Id> vertices;
    for (const auto &edge : source.model->edges)
      if (edge.curve == curve.id) {
        sweep += std::abs(edge.end - edge.start);
        for (solid::Id id : edge.vertices) {
          all &= selected.contains(id);
          vertices.push_back(id);
        }
      }
    if (all && std::abs(sweep - 2 * std::numbers::pi) < 1e-10) {
      for (solid::Id id : vertices)
        conic_centers[id] = curve.origin;
    }
  }
  tc.data_len = source.selection.vertices.size();
  tc.data = MEM_new_array_zeroed<TransData>(tc.data_len, __func__);
  data->proxies.resize(tc.data_len);
  for (int i = 0; i < tc.data_len; ++i) {
    const auto &p = solid::vertex(*source.model, source.selection.vertices[i])->position;
    data->proxies[i] = float3(p.x, p.y, p.z);
    auto &td = tc.data[i];
    td.loc = data->proxies[i];
    copy_v3_v3(td.iloc, td.loc);
    const auto center = conic_centers.find(source.selection.vertices[i]);
    if (center != conic_centers.end())
      copy_v3_v3(td.center, float3(center->second.x, center->second.y, center->second.z));
    else
      copy_v3_v3(td.center, td.loc);
    td.flag = TD_SELECTED;
    td.factor = 1;
    copy_m3_m3(td.mtx, tc.mat3);
    copy_m3_m3(td.smtx, tc.imat3);
    unit_m3(td.axismtx);
  }
}
void create_solid(bContext */*C*/, TransInfo *t)
{
  if (!ELEM(t->mode, TFM_TRANSLATION, TFM_ROTATION, TFM_TRACKBALL, TFM_RESIZE, TFM_DUMMY)) {
    if (t->mode != TFM_DUMMY) {
      BKE_report(t->reports,
                 RPT_ERROR,
                 "Analytic solids support move, rotate and scale of exact components");
    }
    return;
  }
  if (t->flag & T_PROP_EDIT_ALL) {
    if (t->mode != TFM_DUMMY) {
      BKE_report(t->reports,
                 RPT_ERROR,
                 "Analytic solid transforms do not support proportional editing; turn it off");
    }
    return;
  }
  /* Read every source before allocating TransData. A mixed or invalid selection
   * must never leave a subset of the edit objects transformable. */
  Vector<std::unique_ptr<solid_editor::Session>> sessions;
  std::unordered_set<const ID *> seen;
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    if (!seen.insert(tc->obedit->data).second) {
      BKE_report(t->reports, RPT_ERROR, "Multiple transforms cannot write the same solid");
      return;
    }
    std::string error;
    auto session = solid_editor::Session::begin(*tc->obedit, &error);
    if (!session) {
      if (t->mode != TFM_DUMMY) {
        BKE_report(t->reports, RPT_ERROR, error.c_str());
      }
      return;
    }
    sessions.append(std::move(session));
  }
  for (const int index : sessions.index_range()) {
    auto &session = sessions[index];
    if (session->source().selection.vertices.empty()) {
      continue;
    }
    auto &tc = t->data_container[index];
    create_solid_data(tc, std::move(session));
  }
}
void recalc_solid(TransInfo *t)
{
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    auto *data = static_cast<SolidTransform *>(tc->custom.type.data);
    if (!data)
      continue;
    const auto profile_start = std::chrono::steady_clock::now();
    const auto &source = data->session->source();
    const bool profile_face_move = std::getenv("BLENDER_SOLID_PROFILE") &&
                                   !source.selection.faces.empty();
    auto log_face_update = [&](const char *path, const solid::Affine *matrix = nullptr) {
      if (!profile_face_move) {
        return;
      }
      const auto now = std::chrono::steady_clock::now();
      const double callback_ms = std::chrono::duration<double, std::milli>(now - profile_start)
                                     .count();
      const double callback_gap_ms =
          data->profile_last_face_update == std::chrono::steady_clock::time_point{} ?
              0.0 :
              std::chrono::duration<double, std::milli>(now - data->profile_last_face_update)
                  .count();
      data->profile_last_face_update = now;
      ++data->profile_face_update_count;

      char axes[5];
      int axes_len = 0;
      if (!(t->con.mode & CON_APPLY)) {
        axes[axes_len++] = 'F';
        axes[axes_len++] = 'R';
        axes[axes_len++] = 'E';
        axes[axes_len++] = 'E';
      }
      else {
        if (t->con.mode & CON_AXIS0) {
          axes[axes_len++] = 'X';
        }
        if (t->con.mode & CON_AXIS1) {
          axes[axes_len++] = 'Y';
        }
        if (t->con.mode & CON_AXIS2) {
          axes[axes_len++] = 'Z';
        }
        if (axes_len == 0) {
          axes[axes_len++] = '?';
        }
      }
      axes[axes_len] = '\0';

      const solid::Vec3 delta = matrix ? matrix->translation : solid::Vec3{};
      fprintf(stderr,
              "SOLID_FACE_DRAG update=%zu constraint_axes=%s constraint_text=\"%.*s\" "
              "path=%s callback_ms=%.3f callback_gap_ms=%.3f selected_faces=%zu "
              "solid_faces=%zu local_delta=(%.6f,%.6f,%.6f)\n",
              data->profile_face_update_count,
              axes,
              int(sizeof(t->con.text)),
              t->con.text,
              path,
              callback_ms,
              callback_gap_ms,
              source.selection.faces.size(),
              source.model->faces.size(),
              delta.x,
              delta.y,
              delta.z);
    };
    std::string error;
    if (t->state == TRANS_CANCEL) {
      data->clear_preview();
      if (data->changed && !data->session->restore(t->context, &error))
        BKE_report(t->reports, RPT_ERROR, error.c_str());
      data->changed = false;
      continue;
    }
    const double3x3 world(float3x3(tc->obedit->object_to_world()));
    bool invertible;
    const auto inverse = math::invert(world, invertible);
    if (!invertible) {
      BKE_report(t->reports, RPT_ERROR, "Analytic transform requires invertible object scale");
      t->state = TRANS_CANCEL;
      continue;
    }
    const bool translating = t->mode == TFM_TRANSLATION;
    const auto local = translating ? double3x3::identity() : inverse * data->linear * world;
    const double3 center = inverse * (double3(t->center_global) -
                                      double3(tc->obedit->object_to_world().location()));
    double3 pivot = center;
    if (!translating && t->data_container_len > 1 && t->around == V3D_AROUND_LOCAL_ORIGINS &&
        !(t->flag & T_OVERRIDE_CENTER))
    {
      pivot = double3(0);
      for (const int i : IndexRange(tc->data_len)) {
        pivot += double3(tc->data[i].center);
      }
      pivot /= double(tc->data_len);
    }
    const double3 translation = translating ? inverse * data->offset : pivot - local * pivot;
    solid::Affine matrix;
    for (int i = 0; i < 3; ++i)
      matrix.columns[i] = {local[i].x, local[i].y, local[i].z};
    matrix.translation = {translation.x, translation.y, translation.z};
    const View3D *view = CTX_wm_view3d(t->context);
    if (t->data_container_len == 1 && view && (t->flag & T_MODAL) &&
        !data->session->has_affine_preview() &&
        ELEM(view->shading.type, OB_WIRE, OB_SOLID) && tc->obedit->modifiers.is_empty() &&
        source.selection.vertices.size() == source.model->vertices.size() &&
        data->session->can_preview_affine(matrix) && (!data->changed || data->pending))
    {
      float4x4 preview = float4x4::identity();
      for (int i = 0; i < 3; ++i) {
        preview[i].xyz() = float3(local[i]);
      }
      preview.location() = float3(translation);
      bke::solid_drag_preview = {tc->obedit, CTX_data_depsgraph_pointer(t->context), preview};
      data->pending = matrix;
      data->changed = true;
      DEG_id_tag_update(&tc->obedit->id, ID_RECALC_TRANSFORM);
      WM_event_add_notifier(t->context, NC_OBJECT | ND_TRANSFORM, tc->obedit);
      log_face_update("rigid_draw", &matrix);
      continue;
    }
    data->clear_preview();
    if (data->session->can_preview_affine(matrix)) {
      if (data->session->preview_affine(t->context, matrix, &error)) {
        data->changed = true;
        log_face_update("display_preview", &matrix);
        continue;
      }
      log_face_update("display_preview_failed", &matrix);
      BKE_report(t->reports, RPT_ERROR, error.empty() ? "Solid display transform failed" : error.c_str());
      t->state = TRANS_CANCEL;
      if (data->changed)
        data->session->restore(t->context, nullptr);
      data->changed = false;
      continue;
    }
    /* Changing from a rigid drag to a deformation returns to the source first. */
    if (data->session->has_affine_preview() && !data->session->restore(t->context, &error)) {
      BKE_report(t->reports, RPT_ERROR, error.c_str());
      t->state = TRANS_CANCEL;
      continue;
    }
    solid::detail::ScopedParameterCurveProofs parameter_proofs;
    if (source.validation && source.validation->matches(source.model)) {
      parameter_proofs.reuse_verified_spline_trims(*source.validation);
    }
    auto candidate = data->session->transformed(matrix, &error);
    const bool complete = source.selection.vertices.size() == source.model->vertices.size();
    if (!candidate ||
        !data->session->apply(t->context, std::move(*candidate), &error, complete, &matrix))
    {
      log_face_update("source_rebuild_failed", &matrix);
      BKE_report(t->reports, RPT_ERROR, error.c_str());
      t->state = TRANS_CANCEL;
      if (data->changed)
        data->session->restore(t->context, nullptr);
      data->changed = false;
      continue;
    }
    data->changed = true;
    log_face_update("source_rebuild", &matrix);
  }
}
void finish_solid(bContext *C, TransInfo *t)
{
  if (t->state == TRANS_CANCEL) {
    recalc_solid(t);
    return;
  }
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    auto *data = static_cast<SolidTransform *>(tc->custom.type.data);
    if (!data || !data->changed)
      continue;
    std::string error;
    if (data->pending) {
      const auto final = *data->pending;
      data->clear_preview();
      if (!data->session->preview_affine(C, final, &error)) {
        BKE_report(t->reports, RPT_ERROR, "Could not apply the solid preview");
        t->state = TRANS_CANCEL;
        break;
      }
    }
    if (!data->session->commit_affine(C, &error)) {
      BKE_report(t->reports, RPT_ERROR, error.c_str());
      t->state = TRANS_CANCEL;
      break;
    }
  }
  if (t->state == TRANS_CANCEL) {
    /* Restoration also covers sessions already committed before a later
     * object's exact transform failed. */
    recalc_solid(t);
  }
}
}  // namespace
void solid_affine_update(TransInfo *t, const float matrix[3][3])
{
  double3x3 linear{float3x3(matrix)};
  if (t->mode == TFM_ROTATION) {
    /* View-axis rotations arrive as floats. Roundoff can exceed the rigid-preview
     * tolerance at some angles, sending an otherwise rigid drag through source
     * tessellation for the remainder of the operation. Restore a proper rotation
     * in double precision before converting it into object-local coordinates.
     * Resize matrices must retain their scale and shear. */
    const double3 x = math::normalize(linear[0]);
    const double3 z = math::normalize(math::cross(x, linear[1]));
    const double3 y = math::cross(z, x);
    if (std::getenv("BLENDER_SOLID_PROFILE")) {
      const double3x3 gram = math::transpose(linear) * linear;
      const double error = std::abs(gram[0][0] - 1) + std::abs(gram[1][1] - 1) +
                           std::abs(gram[2][2] - 1) + std::abs(gram[0][1]) +
                           std::abs(gram[0][2]) + std::abs(gram[1][2]);
      if (error >= 1e-6)
        fprintf(stderr, "SOLID_ROTATION_MATRIX corrected_error=%.9g\n", error);
    }
    linear = double3x3(x, y, z);
  }
  FOREACH_TRANS_DATA_CONTAINER (t, tc)
    if (auto *data = static_cast<SolidTransform *>(tc->custom.type.data))
      data->linear = linear;
}
void solid_translation_update(TransInfo *t, const double3 &offset)
{
  FOREACH_TRANS_DATA_CONTAINER (t, tc)
    if (auto *data = static_cast<SolidTransform *>(tc->custom.type.data)) {
      data->offset = offset;
      data->linear = double3x3::identity();
    }
}
TransConvertTypeInfo TransConvertType_Solid = {
    T_EDIT | T_POINTS, create_solid, recalc_solid, finish_solid};
}  // namespace blender::ed::transform
