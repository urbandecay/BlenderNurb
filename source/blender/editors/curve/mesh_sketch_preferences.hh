/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "BLI_math_vector_types.hh"

namespace blender::ed::mesh_sketch {

enum class Tool {
  Line,
  Arc,
  Circle,
  Ellipse,
  Polygon,
  Rectangle,
  Rotate,
  Erase,
  Dimension,
  Guide,
  Count
};

struct GlobalPreferences {
  bool auto_weld = true;
  bool weld_to_faces = true;
  float weld_distance = 0.001f;
  float snap_strength = 6.0f;
  float axis_brightness = 1.0f;
  int decimal_precision = 3;
  bool show_hotkeys = true;
};

struct ToolPreferences {
  bool axis_colors = true;
  float4 guide_color = float4(0.1f, 0.1f, 0.1f, 1);
  bool show_measurements = true;
  bool show_compass = true;
  int compass_size = 125;
  float angle_increment = 0.2617994f;
  bool radians = false;
  int label_font_size = 12;
  int vertex_size = 5;
  float4 start_color = float4(0.8f, 0.8f, 0.2f, 1);
  float4 end_color = float4(0.2f, 0.8f, 0.2f, 1);
  int snap_marker_size = 6;
  float4 snap_marker_color = float4(1, 0.8f, 0, 1);
  float4 pointer_color = float4(0.1f, 0.1f, 0.1f, 1);
  float4 foci_color = float4(0, 1, 0, 1);
  float4 corners_color = foci_color;
  bool show_source_curves = true;
  float4 source_color = float4(0, 0.8f, 1, 0.5f);
  float source_width = 2.0f;
  bool show_tangency_guides = true;
  float4 tangent_circle_color = source_color;
  float tangent_circle_width = 2.0f;
  float4 preview_geometry_color = float4(0, 0, 0, 1);
  float pick_radius = 12;
  float annotation_width = 1.5f;
  float4 annotation_color = float4(0.85f, 0.85f, 0.85f, 1.0f);
};

const GlobalPreferences &global_preferences();
const ToolPreferences &tool_preferences(Tool tool, int mode);

}  // namespace blender::ed::mesh_sketch
