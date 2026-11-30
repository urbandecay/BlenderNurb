/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <type_traits>

#include "BKE_appdir.hh"
#include "BKE_context.hh"
#include "BKE_report.hh"
#include "BLI_fileops.h"
#include "BLI_serialize.hh"
#include "BLI_time.h"
#include "BLT_translation.hh"
#include "DNA_workspace_types.h"
#include "MEM_guardedalloc.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface.hh"
#include "UI_interface_layout.hh"
#include "WM_api.hh"
#include "WM_message.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"

#include "curve_intern.hh"
#include "exact_drawing.hh"
#include "mesh_sketch_preferences.hh"

namespace blender::ed::mesh_sketch {
namespace {

using io::serialize::DictionaryValue;
using io::serialize::JsonFormatter;

constexpr int mode_capacity = 5;
constexpr std::array tool_names = {"line",
                                   "arc",
                                   "circle",
                                   "ellipse",
                                   "polygon",
                                   "rectangle",
                                   "rotate",
                                   "erase",
                                   "dimension",
                                   "guide"};
constexpr std::array extra_operators = {"VIEW3D_OT_mesh_sketch_rotate",
                                        "VIEW3D_OT_mesh_sketch_erase",
                                        "VIEW3D_OT_mesh_sketch_dimension",
                                        "VIEW3D_OT_mesh_sketch_guide"};
constexpr int tool_count = int(Tool::Count);
constexpr std::array mode_counts = {1, 3, 5, 4, 4, 3, 1, 1, 2, 1};

struct Preferences {
  GlobalPreferences global;
  std::array<std::array<ToolPreferences, mode_capacity>, tool_count> tools;
};

struct LivePreferences {
  Preferences values;
  bToolKey key;
  std::string tool_id;
  WorkSpace *workspace = nullptr;
};

static LivePreferences live_preferences;

/* One field list supplies RNA, validation and persistence. The visibility flags indicate
 * which construction modes actually use a control in the viewport. */
enum StyleSection : int {
  LINE = 1 << 0,
  CENTER_ARC = 1 << 1,
  CHORD_ARC = 1 << 2,
  CENTER_CIRCLE = 1 << 3,
  POINT_CIRCLE = 1 << 4,
  TANGENT_CIRCLE = 1 << 5,
  ELLIPSE = 1 << 6,
  FOCI = 1 << 7,
  CORNERS = 1 << 8,
  POLYGON = 1 << 9,
  RECTANGLE = 1 << 10,
  ERASE = 1 << 11,
  DIMENSION = 1 << 12,
  GUIDE = 1 << 13,
  ANGULAR_DIMENSION = 1 << 14,
};

constexpr int all_styles = (ANGULAR_DIMENSION << 1) - 1;
constexpr int axis_styles = ((RECTANGLE << 1) - 1) & ~(TANGENT_CIRCLE | CORNERS);
constexpr int marker_styles = CENTER_ARC | CHORD_ARC | POINT_CIRCLE;
constexpr int measured_styles = all_styles & ~ERASE;

static int style_section(Tool tool, int mode)
{
  switch (tool) {
    case Tool::Line:
      return LINE;
    case Tool::Arc:
      return mode == 0 ? CENTER_ARC : CHORD_ARC;
    case Tool::Circle:
      return mode == 0 ? CENTER_CIRCLE : mode < 3 ? POINT_CIRCLE : TANGENT_CIRCLE;
    case Tool::Ellipse:
      return mode == 1 ? FOCI : mode == 3 ? CORNERS : ELLIPSE;
    case Tool::Polygon:
      return POLYGON;
    case Tool::Rectangle:
      return RECTANGLE;
    case Tool::Rotate:
      return CENTER_ARC;
    case Tool::Erase:
      return ERASE;
    case Tool::Dimension:
      return mode == 0 ? DIMENSION : DIMENSION | ANGULAR_DIMENSION;
    case Tool::Guide:
      return GUIDE;
    case Tool::Count:
      break;
  }
  return 0;
}

static void global_fields(auto &p, auto field)
{
  field("auto_weld", "Auto Weld", p.auto_weld, 0, 1);
  field("weld_to_faces", "Weld to Faces", p.weld_to_faces, 0, 1);
  field("weld_distance", "Weld Distance", p.weld_distance, 0.00001, 10);
  field("snap_strength", "Snap Strength", p.snap_strength, 1, 24);
  field("axis_brightness", "Axis Color Dimmer", p.axis_brightness, 0, 1);
  field("decimal_precision", "Decimal Precision", p.decimal_precision, 0, 8);
  field("show_hotkeys", "Show Drawing Shortcuts", p.show_hotkeys, 0, 1);
}

static void tool_fields(auto &p, int section, auto field)
{
  auto show = [&](int mask, const char *name, const char *label, auto &v, double min, double max) {
    if (mask & section) {
      field(name, label, v, min, max);
    }
  };
  show(axis_styles, "axis_colors", "Use Axis Colors", p.axis_colors, 0, 1);
  show(axis_styles & ~(LINE | CENTER_ARC), "guide_color", "Overlay Color", p.guide_color, 0, 1);
  show(measured_styles, "show_measurements", "Show Measurements", p.show_measurements, 0, 1);
  show(CENTER_ARC, "show_compass", "Show Compass", p.show_compass, 0, 1);
  show(CENTER_ARC, "compass_size", "Compass Size", p.compass_size, 50, 500);
  show(CENTER_ARC, "angle_increment", "Angle Increment", p.angle_increment, M_PI / 180, M_PI);
  show(CENTER_ARC | ANGULAR_DIMENSION, "radians", "Angles in Radians", p.radians, 0, 1);
  show(DIMENSION, "label_font_size", "Label Text Size", p.label_font_size, 6, 32);
  show(CENTER_ARC | TANGENT_CIRCLE, "vertex_size", "Preview Vertex Size", p.vertex_size, 1, 50);
  show(CENTER_ARC, "start_color", "Start Line Color", p.start_color, 0, 1);
  show(CENTER_ARC, "end_color", "End Line Color", p.end_color, 0, 1);
  show(marker_styles, "snap_marker_size", "Snap Marker Size", p.snap_marker_size, 1, 50);
  show(marker_styles, "snap_marker_color", "Snap Marker Color", p.snap_marker_color, 0, 1);
  show(marker_styles, "pointer_color", "Pointer Line Color", p.pointer_color, 0, 1);
  show(FOCI, "foci_color", "Foci Line Color", p.foci_color, 0, 1);
  show(CORNERS, "corners_color", "Corners Color", p.corners_color, 0, 1);
  show(TANGENT_CIRCLE, "show_source_curves", "Show Curves", p.show_source_curves, 0, 1);
  show(TANGENT_CIRCLE, "source_color", "Curve Overlay Color", p.source_color, 0, 1);
  show(TANGENT_CIRCLE, "source_width", "Source Curve Width", p.source_width, 1, 10);
  show(TANGENT_CIRCLE,
       "show_tangency_guides",
       "Show Tangency Guides",
       p.show_tangency_guides,
       0,
       1);
  show(TANGENT_CIRCLE,
       "tangent_circle_color",
       "Tangent Circle Color",
       p.tangent_circle_color,
       0,
       1);
  show(TANGENT_CIRCLE,
       "tangent_circle_width",
       "Tangent Circle Width",
       p.tangent_circle_width,
       1,
       10);
  show(TANGENT_CIRCLE, "preview_geometry_color", "Geometry Color", p.preview_geometry_color, 0, 1);
  show(ERASE | GUIDE, "pick_radius", "Pick Radius", p.pick_radius, 2, 64);
  show(ERASE | DIMENSION | GUIDE, "annotation_color", "Overlay Color", p.annotation_color, 0, 1);
  show(ERASE | DIMENSION | GUIDE, "annotation_width", "Line Width", p.annotation_width, 1, 8);
}

static std::optional<std::string> preferences_path(bool create)
{
  const auto directory = create ? BKE_appdir_folder_id_create(BLENDER_USER_CONFIG, nullptr) :
                                  BKE_appdir_folder_id(BLENDER_USER_CONFIG, nullptr);
  return directory ? std::optional(*directory + "/mesh_sketch_preferences.json") : std::nullopt;
}

static auto read_fields(const DictionaryValue &dict)
{
  return [&dict](const char *name, const char *, auto &value, double min, double max) {
    using T = std::remove_cvref_t<decltype(value)>;
    if constexpr (std::is_same_v<T, bool>) {
      value = dict.lookup_bool(name).value_or(value);
    }
    else if constexpr (std::is_same_v<T, int>) {
      value = int(std::clamp(dict.lookup_int(name).value_or(value), int64_t(min), int64_t(max)));
    }
    else if constexpr (std::is_same_v<T, float>) {
      const double number = dict.lookup_double(name).value_or(value);
      if (std::isfinite(number)) {
        value = float(std::clamp(number, min, max));
      }
    }
    else if (const auto *array = dict.lookup_array(name); array && array->elements().size() == 4) {
      for (int i = 0; i < 4; i++) {
        const auto *number = array->elements()[i]->as_double_value();
        if (number && std::isfinite(number->value())) {
          value[i] = float(std::clamp(number->value(), min, max));
        }
      }
    }
  };
}

static auto write_fields(DictionaryValue &dict)
{
  return [&dict](const char *name, const char *, const auto &value, double, double) {
    using T = std::remove_cvref_t<decltype(value)>;
    if constexpr (std::is_same_v<T, bool>) {
      dict.append_bool(name, value);
    }
    else if constexpr (std::is_same_v<T, int>) {
      dict.append_int(name, value);
    }
    else if constexpr (std::is_same_v<T, float>) {
      dict.append_double(name, value);
    }
    else {
      auto array = dict.append_array(name);
      for (int i = 0; i < 4; i++) {
        array->append_double(value[i]);
      }
    }
  };
}

static Preferences load_preferences()
{
  Preferences prefs;
  /* Three-point circles use a translucent chord guide in radCAD. */
  prefs.tools[int(Tool::Circle)][2].guide_color = float4(0.5f, 0.5f, 0.5f, 0.5f);
  prefs.tools[int(Tool::Erase)][0].annotation_color = float4(1, 0.25f, 0.15f, 1);
  prefs.tools[int(Tool::Guide)][0].annotation_color = float4(0.3f, 0.65f, 0.95f, 1);
  const auto path = preferences_path(false);
  if (!path || !BLI_exists(path->c_str())) {
    return prefs;
  }
  size_t size;
  char *contents = BLI_file_read_text_as_mem(path->c_str(), 0, &size);
  if (!contents) {
    return prefs;
  }
  const std::string text(contents, size);
  MEM_delete(contents);
  std::istringstream input(text);
  const auto value = JsonFormatter().deserialize(input);
  const DictionaryValue *root = value ? value->as_dictionary_value() : nullptr;
  if (!root || root->lookup_int("version") != 1) {
    return prefs;
  }
  if (const auto *global = root->lookup_dict("global")) {
    global_fields(prefs.global, read_fields(*global));
  }
  for (int kind = 0; kind < tool_count; kind++) {
    if (const auto *tool = root->lookup_dict(tool_names[kind])) {
      for (int mode = 0; mode < mode_counts[kind]; mode++) {
        if (const auto *local = tool->lookup_dict(std::to_string(mode))) {
          tool_fields(
              prefs.tools[kind][mode], style_section(Tool(kind), mode), read_fields(*local));
        }
      }
    }
  }
  return prefs;
}

static Preferences &saved_preferences()
{
  static Preferences prefs = load_preferences();
  return prefs;
}

static const Preferences &preferences()
{
  return live_preferences.workspace ? live_preferences.values : saved_preferences();
}

static bool save_preferences(const Preferences &prefs)
{
  const auto path = preferences_path(true);
  if (!path) {
    return false;
  }
  DictionaryValue root;
  root.append_int("version", 1);
  global_fields(prefs.global, write_fields(*root.append_dict("global")));
  for (int kind = 0; kind < tool_count; kind++) {
    auto tool = root.append_dict(tool_names[kind]);
    for (int mode = 0; mode < mode_counts[kind]; mode++) {
      tool_fields(prefs.tools[kind][mode],
                  style_section(Tool(kind), mode),
                  write_fields(*tool->append_dict(std::to_string(mode))));
    }
  }
  std::ostringstream output;
  JsonFormatter().serialize(output, root);
  const std::string text = output.str();
  const std::string temporary = *path + "." + std::to_string(BLI_time_now_seconds()) + ".tmp";
  FILE *file = BLI_fopen(temporary.c_str(), "wb");
  if (!file) {
    return false;
  }
  const bool written = fwrite(text.data(), 1, text.size(), file) == text.size();
  const bool closed = fclose(file) == 0;
  if (written && closed && BLI_rename_overwrite(temporary.c_str(), path->c_str()) == 0) {
    return true;
  }
  BLI_delete(temporary.c_str(), false, false);
  return false;
}

static auto copy_to_rna(PointerRNA *ptr)
{
  return [ptr](const char *name, const char *, const auto &value, double, double) {
    using T = std::remove_cvref_t<decltype(value)>;
    if constexpr (std::is_same_v<T, bool>) {
      RNA_boolean_set(ptr, name, value);
    }
    else if constexpr (std::is_same_v<T, int>) {
      RNA_int_set(ptr, name, value);
    }
    else if constexpr (std::is_same_v<T, float>) {
      RNA_float_set(ptr, name, value);
    }
    else {
      RNA_float_set_array(ptr, name, &value.x);
    }
  };
}

static auto copy_from_rna(PointerRNA *ptr)
{
  return [ptr](const char *name, const char *, auto &value, double, double) {
    if (!RNA_struct_property_is_set(ptr, name)) {
      return;
    }
    using T = std::remove_cvref_t<decltype(value)>;
    if constexpr (std::is_same_v<T, bool>) {
      value = RNA_boolean_get(ptr, name);
    }
    else if constexpr (std::is_same_v<T, int>) {
      value = RNA_int_get(ptr, name);
    }
    else if constexpr (std::is_same_v<T, float>) {
      value = RNA_float_get(ptr, name);
    }
    else {
      RNA_float_get_array(ptr, name, &value.x);
    }
  };
}

static void read_popup_values(PointerRNA *ptr, Preferences &settings, const int kind, const int mode)
{
  global_fields(settings.global, copy_from_rna(ptr));
  tool_fields(settings.tools[kind][mode], style_section(Tool(kind), mode), copy_from_rna(ptr));
}

static void live_preferences_update(bContext *C, PointerRNA *ptr, PropertyRNA *)
{
  WorkSpace *workspace = CTX_wm_workspace(C);
  const bToolRef *tool = WM_toolsystem_ref_from_context(C);
  wmMsgBus *bus = CTX_wm_message_bus(C);
  if (!workspace || !tool || !bus) {
    return;
  }

  if (live_preferences.workspace != workspace || live_preferences.tool_id != tool->idname ||
      live_preferences.key.space_type != tool->space_type || live_preferences.key.mode != tool->mode)
  {
    WM_msgbus_clear_by_owner(bus, &live_preferences);
    live_preferences.values = saved_preferences();
    live_preferences.workspace = workspace;
    live_preferences.key.space_type = tool->space_type;
    live_preferences.key.mode = tool->mode;
    live_preferences.tool_id = tool->idname;

    wmMsgSubscribeValue subscription{};
    subscription.owner = &live_preferences;
    subscription.notify = [](bContext *C, wmMsgSubscribeKey *, wmMsgSubscribeValue *) {
      if (live_preferences.workspace) {
        const bToolRef *active = WM_toolsystem_ref_find(live_preferences.workspace,
                                                        &live_preferences.key);
        if (!active || live_preferences.tool_id != active->idname) {
          live_preferences.workspace = nullptr;
          WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
        }
      }
    };
    subscription.free_data = [](wmMsgSubscribeKey *, wmMsgSubscribeValue *) {
      live_preferences.workspace = nullptr;
    };
    WM_msg_subscribe_rna_prop(bus, &workspace->id, workspace, WorkSpace, tools, &subscription);
  }

  const int kind = RNA_int_get(ptr, "tool_index");
  const int mode = RNA_int_get(ptr, "mode_index");
  if (mode < mode_counts[kind]) {
    read_popup_values(ptr, live_preferences.values, kind, mode);
    WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  }
}

static int active_tool(bContext *C)
{
  const bToolRef *tool = WM_toolsystem_ref_from_context(C);
  if (tool) {
    const StringRef id(tool->idname);
    for (int kind = 0; kind < tool_count; kind++) {
      const StringRef prefix = kind < int(Tool::Rotate) ? "builtin.nurbs_draw_" :
                                                          "builtin.mesh_sketch_";
      if (id.startswith(prefix) && id.drop_prefix(prefix.size()) == tool_names[kind]) {
        return kind;
      }
    }
  }
  return -1;
}

static bool preferences_poll(bContext *C)
{
  const int kind = active_tool(C);
  return kind >= 0 && (exact_drawing::mesh_edit_poll(C) ||
                       (kind >= int(Tool::Rotate) && exact_drawing::edit_poll(C)));
}

static wmOperatorStatus preferences_invoke(bContext *C, wmOperator *op, const wmEvent *)
{
  const int kind = active_tool(C);
  const std::string id = kind < int(Tool::Rotate) ?
                             std::string("CURVE_OT_draw_") + tool_names[kind] :
                             extra_operators[kind - int(Tool::Rotate)];
  const auto *type = WM_operatortype_find(id.c_str(), false);
  PointerRNA tool_props;
  WM_toolsystem_ref_properties_ensure_ex(
      WM_toolsystem_ref_from_context(C), type->idname, type->srna, &tool_props);
  const int mode = mode_counts[kind] == 1 ||
                           (kind == int(Tool::Dimension) && !exact_drawing::mesh_edit_poll(C)) ?
                       0 :
                       RNA_enum_get(&tool_props, "mode");
  RNA_int_set(op->ptr, "tool_index", kind);
  RNA_int_set(op->ptr, "mode_index", mode);
  global_fields(global_preferences(), copy_to_rna(op->ptr));
  tool_fields(
      tool_preferences(Tool(kind), mode), style_section(Tool(kind), mode), copy_to_rna(op->ptr));
  return WM_operator_props_dialog_popup(
      C, op, 640, IFACE_("Mesh Sketch Preferences"), IFACE_("Save"));
}

static void preferences_ui(bContext *, wmOperator *op)
{
  const int kind = RNA_int_get(op->ptr, "tool_index");
  const int mode = RNA_int_get(op->ptr, "mode_index");
  ui::Layout &row = op->layout->row(false);
  ui::Layout &shared = row.box();
  ui::Layout &local = row.box();
  shared.label(IFACE_("Global"), ICON_NONE);
  constexpr const char *mode_names[tool_count][mode_capacity] = {
      {N_("Line")},
      {N_("Center Arc"), N_("2 Point Arc"), N_("3 Point Arc")},
      {N_("Center Circle"),
       N_("2 Point Circle"),
       N_("3 Point Circle"),
       N_("Circle Tangent to 2 Curves"),
       N_("Circle Tangent to 3 Curves")},
      {N_("Ellipse from Radii"),
       N_("Ellipse from Foci"),
       N_("Ellipse from Endpoints"),
       N_("Ellipse from Corners")},
      {N_("Polygon from Center and Corner"),
       N_("Polygon from Center and Tangent"),
       N_("Polygon from Corners"),
       N_("Polygon from Edge")},
      {N_("Rectangle from Center"), N_("Rectangle from Corners"), N_("3 Point Rectangle")},
      {N_("Rotate")},
      {N_("Erase")},
      {N_("Linear Dimension"), N_("Angular Dimension")},
      {N_("Construction Line")},
  };
  const char *label = mode < mode_counts[kind] ? mode_names[kind][mode] : mode_names[kind][0];
  local.label(IFACE_(label), ICON_NONE);
  shared.use_property_split_set(true);
  local.use_property_split_set(true);
  auto draw = [&](ui::Layout *layout) {
    return [&, layout](const char *name, const char *, const auto &, double, double) {
      layout->prop(op->ptr, name, UI_ITEM_NONE, std::nullopt, ICON_NONE);
    };
  };
  global_fields(global_preferences(), draw(&shared));
  tool_fields(tool_preferences(Tool(kind), mode), style_section(Tool(kind), mode), draw(&local));

  op->layout->separator();
  ui::Layout &actions = op->layout->row(false);
  actions.operator_context_set(wm::OpCallContext::ExecDefault);
  PointerRNA save;
  ui::popup_block_template_confirm_op(
      &actions, op->type, IFACE_("Save"), IFACE_("Close"), ICON_NONE, true, &save);
  RNA_int_set(&save, "tool_index", kind);
  RNA_int_set(&save, "mode_index", mode);
  RNA_boolean_set(&save, "save_live", true);
}

static wmOperatorStatus preferences_exec(bContext *C, wmOperator *op)
{
  const int kind = RNA_int_get(op->ptr, "tool_index");
  const int mode = RNA_int_get(op->ptr, "mode_index");
  if (mode >= mode_counts[kind]) {
    BKE_report(op->reports, RPT_ERROR, "Invalid sketch construction mode");
    return OPERATOR_CANCELLED;
  }
  Preferences next = saved_preferences();
  if (RNA_boolean_get(op->ptr, "save_live")) {
    next.global = global_preferences();
    next.tools[kind][mode] = tool_preferences(Tool(kind), mode);
  }
  else {
    read_popup_values(op->ptr, next, kind, mode);
  }
  if (!save_preferences(next)) {
    BKE_report(op->reports, RPT_ERROR, "Could not save mesh sketch preferences");
    return OPERATOR_CANCELLED;
  }
  saved_preferences() = next;
  live_preferences.workspace = nullptr;
  WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  return OPERATOR_FINISHED;
}

}  // namespace

const GlobalPreferences &global_preferences()
{
  return preferences().global;
}

const ToolPreferences &tool_preferences(Tool tool, int mode)
{
  return preferences().tools[int(tool)][std::clamp(mode, 0, mode_counts[int(tool)] - 1)];
}

static void preferences_operator(wmOperatorType *ot)
{
  ot->name = "Mesh Sketch Preferences";
  ot->idname = "VIEW3D_OT_mesh_sketch_preferences";
  ot->description = "Edit shared sketch preferences and settings for this construction mode";
  ot->poll = preferences_poll;
  ot->invoke = preferences_invoke;
  ot->exec = preferences_exec;
  ot->ui = preferences_ui;
  RNA_def_property_flag(
      RNA_def_int(ot->srna, "tool_index", 0, 0, tool_count - 1, "Tool", "", 0, tool_count - 1),
      PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(
      RNA_def_int(
          ot->srna, "mode_index", 0, 0, mode_capacity - 1, "Mode", "", 0, mode_capacity - 1),
      PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(RNA_def_boolean(ot->srna, "save_live", false, "Save Live Settings", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
  auto define =
      [&](const char *name, const char *label, const auto &value, double min, double max) {
        using T = std::remove_cvref_t<decltype(value)>;
        PropertyRNA *prop;
        if constexpr (std::is_same_v<T, bool>) {
          prop = RNA_def_boolean(ot->srna, name, value, label, "");
        }
        else if constexpr (std::is_same_v<T, int>) {
          prop = RNA_def_int(ot->srna, name, value, int(min), int(max), label, "", int(min), int(max));
        }
        else if constexpr (std::is_same_v<T, float>) {
          if (StringRef(name) == "angle_increment") {
            prop = RNA_def_float_rotation(
                ot->srna, name, 0, nullptr, min, max, label, "", min, max);
            RNA_def_property_float_default(prop, value);
          }
          else if (StringRef(name) == "weld_distance") {
            prop = RNA_def_float_distance(ot->srna, name, value, min, max, label, "", min, 0.1);
          }
          else {
            prop = RNA_def_float(ot->srna, name, value, min, max, label, "", min, max);
          }
        }
        else {
          prop = RNA_def_float_color(ot->srna, name, 4, &value.x, min, max, label, "", min, max);
        }
        RNA_def_property_update_runtime_with_context_and_property(prop, live_preferences_update);
      };
  static const GlobalPreferences global_defaults;
  static const ToolPreferences tool_defaults;
  global_fields(global_defaults, define);
  tool_fields(tool_defaults, all_styles, define);
}

}  // namespace blender::ed::mesh_sketch

namespace blender {
void VIEW3D_OT_mesh_sketch_preferences(wmOperatorType *ot)
{
  ed::mesh_sketch::preferences_operator(ot);
}
}  // namespace blender
