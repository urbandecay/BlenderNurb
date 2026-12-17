/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include <algorithm>
#include "BLI_listbase_iterator.hh"
#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_nurbs_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "BKE_collection.hh"
#include "BKE_idprop.hh"
#include "BKE_nurbs_edit.hh"
#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"

namespace blender::bke {
struct GeometryBudget {
  int triangles = 0;
  bool adaptive = true;
  int detail_percent = 0;

  int scaled(int resolution) const
  {
    return std::max(1, (resolution * detail_percent + 50) / 100);
  }
};

inline bool budget_flag(const ID &id, const char *name, const bool fallback)
{
  const IDProperty *p = IDP_GetPropertyFromGroup_null(id.system_properties, name);
  return p && p->type == IDP_BOOLEAN ? bool(IDP_bool_get(p)) :
         p && p->type == IDP_INT ? bool(IDP_int_get(p)) : fallback;
}

inline bool uses_triangle_budget(const Object &object,
                                const NurbsGeometry *live_geometry = nullptr)
{
  if (!object.data) {
    return false;
  }
  if (object.type == OB_MESH) {
    return id_cast<const Mesh *>(object.data)->solid_storage != nullptr;
  }
  if (ELEM(object.type, OB_SURF, OB_CURVES_LEGACY)) {
    const Curve &curve = *id_cast<const Curve *>(object.data);
    if (live_geometry) {
      return live_geometry->faces.first != nullptr;
    }
    if (curve.nurbs_geometry) {
      return curve.nurbs_geometry->faces.first != nullptr;
    }
    for (const Nurb &spline : curve.nurb) {
      if (spline.type == CU_NURBS && (spline.pntsv > 1 || curve.bevel_radius || curve.extrude ||
                                     curve.bevobj || (curve.flag & CU_3D) == 0)) {
        return true;
      }
    }
  }
  return false;
}

/* A graph evaluation pins the original scene and edit containers. Only take a read
 * lease on native edits, never inspect partially evaluated copies of other objects.
 * The graph's evaluation serial is globally unique, including across graph rebuilds.
 * Retain no ID, original geometry, or evaluated object beyond this call. */
inline int budget_participant_count(const Depsgraph *graph, Scene *scene)
{
  struct ParticipantCount {
    uint64_t serial = 0;
    int count = 0;
  };
  static thread_local ParticipantCount cached;
  const uint64_t serial = DEG_is_evaluating(graph) ? DEG_get_update_count(graph) : 0;
  if (serial != 0 && cached.serial == serial) {
    return cached.count;
  }
  int participants = 0;
  FOREACH_SCENE_OBJECT_BEGIN (scene, other) {
    if (!other->data || !budget_flag(other->id, "tessellation_use_scene", true)) {
      continue;
    }
    if (ELEM(other->type, OB_SURF, OB_CURVES_LEGACY)) {
      const Curve &curve = *id_cast<const Curve *>(other->data);
      if (curve.editnurb && curve.editnurb->nurbs_edit) {
        const auto lease = curve.editnurb->nurbs_edit->read_snapshot();
        participants += uses_triangle_budget(*other, &lease.geometry());
        continue;
      }
    }
    participants += uses_triangle_budget(*other);
  }
  FOREACH_SCENE_OBJECT_END;
  cached = {serial, participants};
  return participants;
}

inline GeometryBudget geometry_budget(const Depsgraph *graph, const Object &object, bool render)
{
  if (!graph) {
    return {};
  }
  const Object *original = DEG_get_original(&object);
  Scene *scene = DEG_get_input_scene(graph);
  if (!original || !scene) {
    return {};
  }
  const bool shared = budget_flag(original->id, "tessellation_use_scene", true);
  const ID &id = shared ? scene->id : original->id;
  const IDProperty *p = IDP_GetPropertyFromGroup_null(
      id.system_properties, render ? "tessellation_render" : "tessellation_viewport");
  /* The original ID's persistent source can lag a live native edit source until it is flushed.
   * Evaluation runs on the copy-on-write Curve, whose source lease retains an immutable snapshot.
   * Use that snapshot here instead of dereferencing the original Curve's mutable EditNurb. */
  const NurbsGeometry *live_geometry = nullptr;
  if (object.data && ELEM(object.type, OB_SURF, OB_CURVES_LEGACY)) {
    const Curve &evaluated_curve = *id_cast<const Curve *>(object.data);
    const nurbs::EvaluationSource *source = evaluated_curve.nurbs_eval_source;
    if (source && source->snapshot) {
      live_geometry = &source->snapshot->geometry();
    }
  }
  if (!p || p->type != IDP_INT || IDP_int_get(p) == 0 ||
      !uses_triangle_budget(*original, live_geometry))
  {
    return {};
  }
  /* Relative presets apply independently to every object, even when inherited. */
  if (IDP_int_get(p) < 0) {
    return {0, true, -std::max(-200, IDP_int_get(p))};
  }
  const int participants = shared ? budget_participant_count(graph, scene) : 1;
  return {std::max(1, std::min(IDP_int_get(p), 2000000) / std::max(1, participants)),
          budget_flag(id, "tessellation_adaptive", true)};
}
}  // namespace blender::bke
