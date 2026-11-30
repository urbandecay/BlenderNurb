/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <string>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_string_ref.hh"

namespace blender {
struct bContext;
struct UnitSettings;
struct wmEvent;
class WorkspaceStatus;

namespace ed::transform {
struct SnapObjectContext;
}

namespace ed::mesh_sketch {

StringRef active_tool_id(const bContext *C);
std::string format_length(const UnitSettings &units, double length, int precision);
void add_status_readout(bContext *C, WorkspaceStatus &status, Span<std::string> fields);
void clear_status(bContext *C);

void draw_edge_hover(bContext *C,
                     transform::SnapObjectContext *snap_context,
                     const float2 &mouse,
                     bool guide);
void draw_dimension_hover(bContext *C,
                          transform::SnapObjectContext *snap_context,
                          const wmEvent &event);

void register_annotation_tools();

}  // namespace ed::mesh_sketch
}  // namespace blender
