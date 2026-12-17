/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "BLI_math_matrix_types.hh"

namespace blender {
struct Object;
struct Depsgraph;
namespace bke {
/* Only the interactive viewport thread sees a pending rigid solid drag.
 * Never mutate the object's transform or send it to a render graph. */
struct SolidDragPreview {
  const Object *object = nullptr;
  const Depsgraph *graph = nullptr;
  float4x4 local = float4x4::identity();
};
inline thread_local SolidDragPreview solid_drag_preview;
}  // namespace bke
}  // namespace blender
