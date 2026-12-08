/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 *
 * Floating settings panels for the mesh tools ported from rCAD Utils.
 */

#include "BKE_context.hh"
#include "BKE_screen.hh"

#include "BLI_listbase.h"
#include "BLI_span.hh"
#include "BLI_string_ref.hh"
#include "BLI_string_utf8.h"

#include "DNA_screen_types.h"

#include "BLT_translation.hh"

#include "ED_mesh.hh"
#include "ED_screen.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_interface.hh"
#include "UI_interface_layout.hh"

#include "WM_api.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"

#include "MEM_guardedalloc.h"
#include "UI_interface_c.hh"
#include "UI_resources.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

enum Action { Open, Close };

constexpr auto &panel_id = mesh_tool_settings_panel_id;

enum ToolKind {
  ExtrudePath,
  CarvePath,
  TwoRail,
  PlaceProfile,
  CoolBool,
  MirrorPlane,
  WeldTools,
  SelectLoose,
};

struct ToolInfo {
  const char *id;
  const char *label;
  ToolKind kind;
};

static constexpr ToolInfo tools[] = {
    {"builtin.extrude_along_path", N_("Extrude Along Path"), ExtrudePath},
    {"builtin.carve_along_path", N_("Carve Along Path"), CarvePath},
    {"builtin.two_rail_sweep", N_("Two Rail Sweep"), TwoRail},
    {"builtin.place_profile", N_("Place Profile"), PlaceProfile},
    {"builtin.cool_bool", N_("Cool Bool"), CoolBool},
    {"builtin.mirror_across_plane", N_("Mirror Across Plane"), MirrorPlane},
    {"builtin.weld_tools", N_("Split and Weld"), WeldTools},
    {"builtin.select_loose", N_("Select Loose"), SelectLoose},
};

static const ToolInfo *tool_info(const char *id)
{
  if (!id) {
    return nullptr;
  }
  for (const ToolInfo &info : tools) {
    if (info.id == StringRef(id)) {
      return &info;
    }
  }
  return nullptr;
}

static const ToolInfo *active_tool_info(const bContext *C)
{
  const bToolRef *tool = WM_toolsystem_ref_from_context(C);
  return tool ? tool_info(tool->idname) : nullptr;
}

struct PanelTool {
  bToolRef *ref;
  const ToolInfo *info;
};

static PointerRNA tool_operator_properties(const PanelTool &tool, const char *operator_id)
{
  wmOperatorType *type = WM_operatortype_find(operator_id, false);
  if (!type) {
    return {};
  }
  PointerRNA props;
  WM_toolsystem_ref_properties_ensure_for_tool(
      tool.ref, tool.info->id, type->idname, type->srna, &props);
  return props;
}

static void draw_path_store(ui::Layout &layout, const char *label, const bool carve, const int action)
{
  ui::Layout &row = layout.split(0.5f, true);
  row.label(label, ICON_NONE);
  PointerRNA store = row.op("MESH_OT_store_sweep_path", IFACE_("Store"), ICON_NONE);
  RNA_boolean_set(&store, "carve", carve);
  RNA_enum_set(&store, "action", action);
}

static void draw_extrude_or_carve(const bContext *C,
                                  ui::Layout &layout,
                                  const PanelTool &tool,
                                  const bool carve)
{
  PointerRNA props = tool_operator_properties(
      tool, carve ? "MESH_OT_carve_along_path" : "MESH_OT_extrude_along_path");
  if (!props.data) {
    return;
  }
  const bool path_first = !carve &&
                          RNA_enum_get(&props, "workflow") == int(ExtrudePathWorkflow::PathFirst);
  if (!carve) {
    layout.row(true).prop(&props, "workflow", ui::ITEM_R_EXPAND, std::nullopt, ICON_NONE);
  }
  const bool advanced = path_first && RNA_boolean_get(&props, "use_advanced_path");
  if (path_first) {
    ui::Layout &mode = layout.row(false);
    mode.red_alert_set(!advanced);
    mode.prop(&props,
              "use_advanced_path",
              ui::ITEM_R_TOGGLE,
              advanced ? IFACE_("Advanced") : IFACE_("Legacy"),
              ICON_NONE);
  }
  if (path_first || carve) {
    draw_path_store(layout, IFACE_("Path:"), carve, 0);
  }
  if (carve) {
    layout.label(IFACE_("Solver: Exact"), ICON_NONE);
  }
  else {
    if (path_first && !advanced) {
      draw_path_store(layout, IFACE_("Start Point:"), false, 1);
      draw_path_store(layout, IFACE_("Both:"), false, 2);
    }
    layout.prop(&props, "output", UI_ITEM_NONE, IFACE_("Type"), ICON_NONE);
  }

  static constexpr const char *carve_options[] = {"invert", "keep_profile"};
  static constexpr const char *extrude_options[] = {
      "use_rake", "use_fan", "flip_normals", "separate", "delete_path"};
  const Span<const char *> before_apply = carve ?
      Span<const char *>(carve_options, ARRAY_SIZE(carve_options)) :
      Span<const char *>(extrude_options, ARRAY_SIZE(extrude_options));
  if (ui::Layout *options = layout.panel(
          C, carve ? "carve_options" : "extrude_options", true, IFACE_("Options")))
  {
    for (const char *property : before_apply) {
      options->prop(&props, property, UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
  }

  const bool has_path = (path_first || carve) && edbm_sweep_has_stored_path(C, carve);
  const bool use_profile_preview = !path_first && !has_path;
  ui::Layout &apply = layout.row(false);
  apply.enabled_set(!path_first || has_path);
  apply.operator_context_set(use_profile_preview ? wm::OpCallContext::InvokeRegionWin :
                                                   wm::OpCallContext::ExecRegionWin);
  const char *label = carve      ? IFACE_("Carve") :
                      path_first ? IFACE_("Extrude") :
                                   IFACE_("Pick Path");
  PointerRNA sweep = apply.op(
      carve ? "MESH_OT_carve_along_path" : "MESH_OT_extrude_along_path", label, ICON_NONE);
  RNA_boolean_set(&sweep, "use_stored_path", has_path);
  RNA_boolean_set(&sweep, "from_tool", use_profile_preview);
  for (const char *property : before_apply) {
    RNA_boolean_set(&sweep, property, RNA_boolean_get(&props, property));
  }
  if (!carve) {
    RNA_boolean_set(&sweep, "use_advanced_path", advanced);
    RNA_enum_set(&sweep, "output", RNA_enum_get(&props, "output"));
  }
}

static void draw_two_rail(ui::Layout &layout, const PanelTool &tool)
{
  PointerRNA props = tool_operator_properties(tool, "MESH_OT_sweep_two_rails");
  ui::Layout &rails = layout.row(true);
  rails.label(IFACE_("Rails:"), ICON_NONE);
  rails.op("MESH_OT_sweep_two_rails_store", IFACE_("Store"), ICON_NONE);
  layout.prop(&props, "scale_height", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  ui::Layout &profile = layout.row(true);
  profile.label(IFACE_("Profile:"), ICON_NONE);
  PointerRNA sweep = profile.op("MESH_OT_sweep_two_rails", IFACE_("Sweep"), ICON_NONE);
  RNA_boolean_set(&sweep, "scale_height", RNA_boolean_get(&props, "scale_height"));
  layout.label(IFACE_("Rails and profile must be open edge chains."), ICON_NONE);
}

static void draw_place_profile(ui::Layout &layout, const PanelTool &tool)
{
  PointerRNA props = tool_operator_properties(tool, "MESH_OT_place_profile");
  ui::Layout &profile = layout.split(0.5f, true);
  profile.label(IFACE_("Profile:"), ICON_NONE);
  profile.op("MESH_OT_store_place_profile", IFACE_("Store"), ICON_NONE);
  layout.prop(&props, "custom_normal", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  PointerRNA place = layout.op("MESH_OT_place_stored_profile", IFACE_("Place"), ICON_NONE);
  for (const char *property : {"custom_normal", "use_alt_anchor"}) {
    RNA_boolean_set(&place, property, RNA_boolean_get(&props, property));
  }
  for (const char *property : {"width_rotation", "height_rotation"}) {
    RNA_float_set(&place, property, RNA_float_get(&props, property));
  }
}

static void draw_cool_bool(ui::Layout &layout, const PanelTool &tool)
{
  PointerRNA props = tool_operator_properties(tool, "MESH_OT_cool_boolean");
  layout.prop(&props, "solver", UI_ITEM_NONE, "", ICON_NONE);

  const auto add_boolean = [&](ui::Layout &row, const char *label, const int mode) {
    PointerRNA apply = row.op("MESH_OT_cool_boolean", label, ICON_NONE);
    RNA_enum_set(&apply, "operation_mode", mode);
    RNA_enum_set(&apply, "solver", RNA_enum_get(&props, "solver"));
    for (const char *property : {"keep_cutter",
                                 "swap_cutter",
                                 "invert",
                                 "intersect_with_cutter",
                                 "merge_results",
                                 "limited_dissolve",
                                 "dissolve_per_iteration"})
    {
      RNA_boolean_set(&apply, property, RNA_boolean_get(&props, property));
    }
  };
  ui::Layout &operations = layout.row(true);
  add_boolean(operations, IFACE_("Union"), 0);
  add_boolean(operations, IFACE_("Subtract"), 1);
  add_boolean(operations, IFACE_("Intersect"), 2);
  add_boolean(operations, IFACE_("Split"), 3);
}

static void draw_mirror(const bContext *C, ui::Layout &layout, const PanelTool &tool)
{
  PointerRNA props = tool_operator_properties(tool, "MESH_OT_mirror_across_plane");
  layout.label(IFACE_("The highlighted mesh selection defines the plane."), ICON_NONE);
  layout.prop(&props, "mirror_along_edge", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  layout.prop(&props, "erase_original", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  layout.prop(&props, "separate_object", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  const auto mirror_button = [&](ui::Layout &parent, const char *label, const bool stored) {
    PointerRNA mirror = parent.op("MESH_OT_mirror_across_plane", label, ICON_NONE);
    RNA_boolean_set(&mirror, "use_stored_plane", stored);
    for (const char *property : {"mirror_along_edge", "erase_original", "separate_object"}) {
      RNA_boolean_set(&mirror, property, RNA_boolean_get(&props, property));
    }
  };
  mirror_button(layout, IFACE_("Mirror"), false);
  if (ui::Layout *stored = layout.panel(C, "stored_plane", true, IFACE_("Stored Plane"))) {
    stored->op("MESH_OT_store_mirror_plane", IFACE_("Store Plane"), ICON_NONE);
    mirror_button(*stored, IFACE_("Mirror Across Stored Plane"), true);
  }
}

static void draw_edge_settings(ui::Layout &layout, PointerRNA &props)
{
  ui::Layout &parameters = layout.box();
  parameters.label(IFACE_("Parameters"), ICON_PREFERENCES);
  parameters.prop(&props, "search_radius", UI_ITEM_NONE, std::nullopt, ICON_NONE);
}

static void draw_weld_tools(const bContext *C, ui::Layout &layout, const PanelTool &tool)
{
  PointerRNA weld = tool_operator_properties(tool, "MESH_OT_weld_edges");
  PointerRNA split = tool_operator_properties(tool, "MESH_OT_split_edges_at_intersections");
  if (!RNA_struct_property_is_set(&weld, "modes")) {
    RNA_enum_set(&weld, "modes", 0);
  }
  if (!RNA_struct_property_is_set(&split, "modes")) {
    RNA_enum_set(&split, "modes", 0);
  }
  if (ui::Layout *section = layout.panel(C, "weld_tools", false, IFACE_("Weld Tools"))) {
    draw_edge_settings(*section, weld);
    ui::Layout &box = section->box();
    ui::Layout &first_row = box.row(true);
    for (const char *property : {"weld_endpoints", "weld_junctions", "weld_loose"}) {
      first_row.prop(&weld, property, UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
    ui::Layout &second_row = box.row(true);
    for (const char *property : {"weld_all_nearby", "weld_crossings", "weld_face"}) {
      second_row.prop(&weld, property, UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
    box.separator();
    PointerRNA fuse = box.op("MESH_OT_weld_edges", IFACE_("Fuse"), ICON_AUTOMERGE_ON);
    RNA_enum_set(&fuse, "modes", RNA_enum_get(&weld, "modes"));
    RNA_float_set(&fuse, "search_radius", RNA_float_get(&weld, "search_radius"));
  }
  if (ui::Layout *section = layout.panel(C, "split_tools", false, IFACE_("Split Tools"))) {
    draw_edge_settings(*section, split);
    ui::Layout &box = section->box();
    ui::Layout &toggles = box.row(true);
    toggles.prop(&split, "split_crossings", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    toggles.prop(&split, "split_vertices", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    box.prop(&split, "separate", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    box.separator();
    PointerRNA cut = box.op("MESH_OT_split_edges_at_intersections", IFACE_("Split"), ICON_EDGESEL);
    RNA_enum_set(&cut, "modes", RNA_enum_get(&split, "modes"));
    RNA_boolean_set(&cut, "separate", RNA_boolean_get(&split, "separate"));
    RNA_float_set(&cut, "search_radius", RNA_float_get(&split, "search_radius"));
  }
}

static void draw_select_loose(ui::Layout &layout, const PanelTool &tool)
{
  PointerRNA props = tool_operator_properties(tool, "MESH_OT_select_loose_parts");
  for (const char *property : {"vertices", "edges", "ngons", "triangles", "area"}) {
    layout.prop(&props, property, UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  if (RNA_boolean_get(&props, "area")) {
    layout.prop(&props, "max_area", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  PointerRNA select = layout.op("MESH_OT_select_loose_parts", IFACE_("Select"), ICON_NONE);
  for (const char *property : {"vertices", "edges", "ngons", "triangles", "area"}) {
    RNA_boolean_set(&select, property, RNA_boolean_get(&props, property));
  }
  RNA_float_set(&select, "max_area", RNA_float_get(&props, "max_area"));
}

static bool tool_hud_operator_poll(bContext *C)
{
  return ED_operator_view3d_active(C) &&
         (ui::ED_area_type_hud_panel_is_open(C, panel_id) || active_tool_info(C));
}

static wmOperatorStatus tool_hud_operator_exec(bContext *C, wmOperator *op)
{
  ScrArea *area = CTX_wm_area(C);
  if (RNA_boolean_get(op->ptr, "close")) {
    if (!ui::ED_area_type_hud_panel_is_open(C, panel_id)) {
      return OPERATOR_CANCELLED;
    }
    ui::ED_area_type_hud_panel_hide(area);
    return OPERATOR_FINISHED;
  }
  if (!active_tool_info(C)) {
    return OPERATOR_CANCELLED;
  }
  ui::ED_area_type_hud_panel_show(C, area, panel_id);
  return OPERATOR_FINISHED;
}

static bool panel_poll(const bContext *C, PanelType * /*type*/)
{
  return tool_info(ui::ED_area_type_hud_panel_tool_id(C, panel_id)) != nullptr;
}

static void panel_draw_header(const bContext *C, Panel *panel)
{
  if (const ToolInfo *info = tool_info(ui::ED_area_type_hud_panel_tool_id(C, panel_id))) {
    ui::panel_drawname_set(panel, IFACE_(info->label));
  }
}

static void panel_header_preset(const bContext * /*C*/, Panel *panel)
{
  PointerRNA &props = ui::ED_area_type_hud_panel_close_button(*panel,
                                                              "MESH_OT_tool_settings_hud");
  RNA_boolean_set(&props, "close", true);
}

static void panel_draw(const bContext *C, Panel *panel)
{
  PanelTool tool{};
  tool.info = tool_info(ui::ED_area_type_hud_panel_tool_id(C, panel_id, &tool.ref));
  if (!tool.info || !tool.ref) {
    return;
  }
  ui::Layout &layout = panel->layout->box();
  layout.operator_context_set(wm::OpCallContext::ExecRegionWin);
  switch (tool.info->kind) {
    case ExtrudePath:
      draw_extrude_or_carve(C, layout, tool, false);
      break;
    case CarvePath:
      draw_extrude_or_carve(C, layout, tool, true);
      break;
    case TwoRail:
      draw_two_rail(layout, tool);
      break;
    case PlaceProfile:
      draw_place_profile(layout, tool);
      break;
    case CoolBool:
      draw_cool_bool(layout, tool);
      break;
    case MirrorPlane:
      draw_mirror(C, layout, tool);
      break;
    case WeldTools:
      draw_weld_tools(C, layout, tool);
      break;
    case SelectLoose:
      draw_select_loose(layout, tool);
      break;
  }
}

}  // namespace

void MESH_OT_tool_settings_hud(wmOperatorType *ot)
{
  ot->name = "Tool Settings";
  ot->idname = "MESH_OT_tool_settings_hud";
  ot->description = "Open the floating settings panel for the active mesh tool";
  ot->poll = tool_hud_operator_poll;
  ot->exec = tool_hud_operator_exec;
  PropertyRNA *close = RNA_def_boolean(ot->srna, "close", false, "Close", "Close the panel");
  RNA_def_property_flag(close, PROP_SKIP_SAVE);
}

void ED_mesh_tool_hud_register(ARegionType *region_type)
{
  PanelType *panel = MEM_new_zeroed<PanelType>(__func__);
  STRNCPY_UTF8(panel->idname, panel_id);
  STRNCPY_UTF8(panel->label, N_("Tool Settings"));
  panel->space_type = SPACE_VIEW3D;
  panel->region_type = RGN_TYPE_HUD;
  panel->poll = panel_poll;
  panel->draw_header = panel_draw_header;
  panel->draw_header_preset = panel_header_preset;
  panel->draw = panel_draw;
  BLI_addtail(&region_type->paneltypes, panel);
}

}  // namespace blender
