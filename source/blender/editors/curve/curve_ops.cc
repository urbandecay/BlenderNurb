/* SPDX-FileCopyrightText: 2009 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 */

#include <cstdlib>

#include "RNA_access.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_curve.hh"
#include "ED_nurbs.hh"
#include "ED_screen.hh"

#include "curve_intern.hh"
#include "mesh_sketch_annotations.hh"

namespace blender {

/************************* registration ****************************/

void ED_operatortypes_curve()
{
  WM_operatortype_append(SOLID_OT_sketch_add);
  WM_operatortype_append(SOLID_OT_extrude);
  WM_operatortype_append(SOLID_OT_extrude_individual);
  WM_operatortype_append(SOLID_OT_extrude_repeat);
  WM_operatortype_append(SOLID_OT_boolean);
  WM_operatortype_append(CURVE_OT_trim_sheet);
  WM_operatortype_append(SOLID_OT_dissolve_limited);
  WM_operatortype_append(SOLID_OT_fill);
  WM_operatortype_append(SOLID_OT_duplicate);
  WM_operatortype_append(SOLID_OT_split);
  WM_operatortype_append(SOLID_OT_translate_delta);
  WM_operatortype_append(SOLID_OT_merge);
  WM_operatortype_append(SOLID_OT_bevel);
  WM_operatortype_append(SOLID_OT_delete);
  WM_operatortype_append(FONT_OT_text_insert);
  WM_operatortype_append(FONT_OT_line_break);

  WM_operatortype_append(FONT_OT_case_toggle);
  WM_operatortype_append(FONT_OT_case_set);
  WM_operatortype_append(FONT_OT_style_toggle);
  WM_operatortype_append(FONT_OT_style_set);

  WM_operatortype_append(FONT_OT_select_all);

  WM_operatortype_append(FONT_OT_text_copy);
  WM_operatortype_append(FONT_OT_text_cut);
  WM_operatortype_append(FONT_OT_text_paste);
  WM_operatortype_append(FONT_OT_text_paste_from_file);
  WM_operatortype_append(FONT_OT_text_insert_unicode);

  WM_operatortype_append(FONT_OT_selection_set);
  WM_operatortype_append(FONT_OT_select_word);

  WM_operatortype_append(FONT_OT_move);
  WM_operatortype_append(FONT_OT_move_select);
  WM_operatortype_append(FONT_OT_delete);

  WM_operatortype_append(FONT_OT_change_character);
  WM_operatortype_append(FONT_OT_change_spacing);

  WM_operatortype_append(FONT_OT_open);
  WM_operatortype_append(FONT_OT_unlink);

  WM_operatortype_append(FONT_OT_textbox_add);
  WM_operatortype_append(FONT_OT_textbox_remove);

  WM_operatortype_append(CURVE_OT_hide);
  WM_operatortype_append(CURVE_OT_reveal);

  WM_operatortype_append(CURVE_OT_separate);
  WM_operatortype_append(CURVE_OT_split);
  WM_operatortype_append(CURVE_OT_rip);
  WM_operatortype_append(CURVE_OT_merge);
  WM_operatortype_append(CURVE_OT_dissolve_limited);
  WM_operatortype_append(CURVE_OT_nurbs_control_points_toggle);
  WM_operatortype_append(CURVE_OT_nurbs_control_points_sequence);
  WM_operatortype_append(CURVE_OT_bevel);
  WM_operatortype_append(CURVE_OT_remove_doubles);
  WM_operatortype_append(CURVE_OT_stitch_solid);
  WM_operatortype_append(CURVE_OT_loopcut_slide);
  WM_operatortype_append(CURVE_OT_duplicate);
  WM_operatortype_append(CURVE_OT_delete);
  WM_operatortype_append(CURVE_OT_dissolve_verts);

  WM_operatortype_append(CURVE_OT_spline_type_set);
  WM_operatortype_append(CURVE_OT_radius_set);
  WM_operatortype_append(CURVE_OT_spline_weight_set);
  WM_operatortype_append(CURVE_OT_handle_type_set);
  WM_operatortype_append(CURVE_OT_normals_make_consistent);
  WM_operatortype_append(CURVE_OT_decimate);
  WM_operatortype_append(CURVE_OT_shade_smooth);
  WM_operatortype_append(CURVE_OT_shade_flat);
  WM_operatortype_append(CURVE_OT_tilt_clear);

  WM_operatortype_append(CURVE_OT_primitive_bezier_curve_add);
  WM_operatortype_append(CURVE_OT_primitive_bezier_circle_add);
  WM_operatortype_append(CURVE_OT_primitive_nurbs_curve_add);
  WM_operatortype_append(CURVE_OT_primitive_nurbs_circle_add);
  WM_operatortype_append(CURVE_OT_primitive_nurbs_path_add);

  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_curve_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_circle_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_surface_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_cylinder_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_sphere_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_torus_add);

  WM_operatortype_append(CURVE_OT_smooth);
  WM_operatortype_append(CURVE_OT_smooth_weight);
  WM_operatortype_append(CURVE_OT_smooth_radius);
  WM_operatortype_append(CURVE_OT_smooth_tilt);

  WM_operatortype_append(CURVE_OT_de_select_first);
  WM_operatortype_append(CURVE_OT_de_select_last);
  WM_operatortype_append(CURVE_OT_select_all);
  WM_operatortype_append(CURVE_OT_select_mode);
  WM_operatortype_append(CURVE_OT_select_linked);
  WM_operatortype_append(CURVE_OT_select_linked_pick);
  WM_operatortype_append(CURVE_OT_select_row);
  WM_operatortype_append(CURVE_OT_select_next);
  WM_operatortype_append(CURVE_OT_select_previous);
  WM_operatortype_append(CURVE_OT_select_more);
  WM_operatortype_append(CURVE_OT_select_less);
  WM_operatortype_append(CURVE_OT_select_random);
  WM_operatortype_append(CURVE_OT_select_nth);
  WM_operatortype_append(CURVE_OT_select_similar);
  WM_operatortype_append(CURVE_OT_shortest_path_pick);

  WM_operatortype_append(CURVE_OT_switch_direction);
  WM_operatortype_append(CURVE_OT_subdivide);
  WM_operatortype_append(CURVE_OT_make_segment);
  WM_operatortype_append(CURVE_OT_spin);
  WM_operatortype_append(CURVE_OT_vertex_add);
  WM_operatortype_append(CURVE_OT_draw);
  WM_operatortype_append(CURVE_OT_draw_line);
  WM_operatortype_append(VIEW3D_OT_mesh_sketch_preferences);
  WM_operatortype_append(VIEW3D_OT_mesh_sketch_rotate);
  ed::mesh_sketch::register_annotation_tools();
  WM_operatortype_append(CURVE_OT_draw_spline);
  WM_operatortype_append(CURVE_OT_draw_arc);
  WM_operatortype_append(CURVE_OT_draw_circle);
  WM_operatortype_append(CURVE_OT_draw_ellipse);
  WM_operatortype_append(CURVE_OT_draw_polygon);
  WM_operatortype_append(CURVE_OT_draw_rectangle);
  WM_operatortype_append(CURVE_OT_pen);
  WM_operatortype_append(CURVE_OT_extrude);
  WM_operatortype_append(CURVE_OT_cyclic_toggle);

  WM_operatortype_append(CURVE_OT_match_texture_space);
}

void ED_operatormacros_curve()
{
  wmOperatorType *ot;
  wmOperatorTypeMacro *otmacro;

  ot = WM_operatortype_append_macro("SOLID_OT_duplicate_move",
                                    "Duplicate Solid and Move",
                                    "Duplicate selected source vertices, edges or faces and move the copy",
                                    OPTYPE_UNDO | OPTYPE_REGISTER);
  WM_operatortype_macro_define(ot, "SOLID_OT_duplicate");
  otmacro = WM_operatortype_macro_define(ot, "TRANSFORM_OT_translate");
  RNA_boolean_set(otmacro->ptr, "use_proportional_edit", false);
  RNA_boolean_set(otmacro->ptr, "mirror", false);

  ot = WM_operatortype_append_macro("CURVE_OT_duplicate_move",
                                    "Add Duplicate",
                                    "Duplicate curve and move",
                                    OPTYPE_UNDO | OPTYPE_REGISTER);
  WM_operatortype_macro_define(ot, "CURVE_OT_duplicate");
  otmacro = WM_operatortype_macro_define(ot, "TRANSFORM_OT_translate");
  RNA_boolean_set(otmacro->ptr, "use_proportional_edit", false);
  RNA_boolean_set(otmacro->ptr, "mirror", false);

  ot = WM_operatortype_append_macro("CURVE_OT_rip_move",
                                    "Rip NURBS and Move",
                                    "Rip selected NURBS topology and move the cursor side",
                                    OPTYPE_UNDO | OPTYPE_REGISTER);
  ot->poll = ed::nurbs::topology_edit_poll;
  WM_operatortype_macro_define(ot, "CURVE_OT_rip");
  otmacro = WM_operatortype_macro_define(ot, "TRANSFORM_OT_translate");
  RNA_boolean_set(otmacro->ptr, "use_proportional_edit", false);
  RNA_boolean_set(otmacro->ptr, "mirror", false);

  ot = WM_operatortype_append_macro("CURVE_OT_extrude_move",
                                    "Extrude Curve and Move",
                                    "Extrude curve and move result",
                                    OPTYPE_UNDO | OPTYPE_REGISTER);
  WM_operatortype_macro_define(ot, "CURVE_OT_extrude");
  otmacro = WM_operatortype_macro_define(ot, "TRANSFORM_OT_translate");
  RNA_boolean_set(otmacro->ptr, "use_proportional_edit", false);
  RNA_boolean_set(otmacro->ptr, "mirror", false);
  ot = WM_operatortype_append_macro(
      "CURVE_OT_extrude_manifold",
      "Extrude Manifold",
      "Extrude NURBS faces and merge coplanar seams and coincident boundaries",
      OPTYPE_UNDO | OPTYPE_REGISTER);
  ot->poll = ed::nurbs::topology_edit_poll;
  WM_operatortype_macro_define(ot, "CURVE_OT_extrude");
  otmacro = WM_operatortype_macro_define(ot, "TRANSFORM_OT_translate");
  RNA_boolean_set(otmacro->ptr, "use_proportional_edit", false);
  RNA_boolean_set(otmacro->ptr, "mirror", false);
  RNA_boolean_set(otmacro->ptr, "use_automerge_and_split", true);
}

void ED_keymap_curve(wmKeyConfig *keyconf)
{
  /* only set in editmode font, by space_view3d listener */
  wmKeyMap *keymap = WM_keymap_ensure(keyconf, "Font", SPACE_EMPTY, RGN_TYPE_WINDOW);
  keymap->poll = ED_operator_editfont;

  /* only set in editmode curve, by space_view3d listener */
  keymap = WM_keymap_ensure(keyconf, "Curve", SPACE_EMPTY, RGN_TYPE_WINDOW);
  keymap->poll = ED_operator_editsurfcurve_or_nurbs;

  static const EnumPropertyItem control_points_modal_items[] = {
      {NURBS_CONTROL_POINTS_MODAL_TOGGLE,
       "TOGGLE_CONTROL_POINTS",
       0,
       "Show NURBS Control Points",
       "Toggle the NURBS control polygon and control points"},
      {NURBS_CONTROL_POINTS_MODAL_CIRCLE_SELECT,
       "CIRCLE_SELECT",
       0,
       "Circle Select",
       "Continue to circle selection when C is released"},
      {NURBS_CONTROL_POINTS_MODAL_CANCEL, "CANCEL", 0, "Cancel", "Cancel the shortcut"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  wmKeyMap *control_points_modal_keymap = WM_modalkeymap_ensure(
      keyconf, "NURBS Control Points Sequence", control_points_modal_items);
  WM_modalkeymap_assign(control_points_modal_keymap, "CURVE_OT_nurbs_control_points_sequence");

  /* Use mesh bevel's modal actions and user bindings. Its action table can be initialized
   * later by the mesh editor; WM supports this registration order. */
  wmKeyMap *bevel_keymap = WM_modalkeymap_ensure(keyconf, "Bevel Modal Map", nullptr);
  WM_modalkeymap_assign(bevel_keymap, "CURVE_OT_bevel");

  curve_pen_modal_keymap(keyconf);
}

}  // namespace blender
