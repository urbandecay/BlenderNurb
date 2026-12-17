# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Verify tool-header construction mode changes apply to an active drawing."""

import modules.ui_test_utils as ui


def drawing_modes_can_change_while_modal():
    import bpy
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Vector

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(region for region in area.regions if region.type == 'WINDOW')
    space = area.spaces.active

    def screen(point):
        co = location_3d_to_region_2d(region, space.region_3d, Vector(point))
        t.assertIsNotNone(co)
        return round(co.x) + region.x, round(co.y) + region.y

    def modal(operator):
        return any(op.bl_idname == operator for op in window.modal_operators)

    def set_tool(tool_id, operator, mode):
        with bpy.context.temp_override(window=window, area=area, region=region):
            bpy.ops.wm.tool_set_by_id(name=tool_id)
            tool = window.workspace.tools.from_space_view3d_mode(bpy.context.mode)
            tool.operator_properties(operator).mode = mode

    def set_mode(operator, mode):
        with bpy.context.temp_override(window=window, area=area, region=region):
            tool = window.workspace.tools.from_space_view3d_mode(bpy.context.mode)
            tool.operator_properties(operator).mode = mode

    def click(point):
        yield e.cursor_position_set(*screen(point), move=True)
        yield e.leftmouse()

    if window.view_layer.objects.active and window.view_layer.objects.active.mode == 'EDIT':
        yield e.tab()
    for obj in tuple(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Add -> Curve -> Nurbs Line')
    yield e.tab()
    space.region_3d.view_location = (0, 0, 0)
    space.region_3d.view_distance = 12

    # Circle: Center finishes after one radius click; Three Points needs a third point.
    # Switching the mode during the active modal must make the second point provisional.
    set_tool('builtin.nurbs_draw_circle', 'curve.draw_circle', 'CENTER')
    yield from click((0, 0, 0))
    t.assertTrue(modal('CURVE_OT_draw_circle'))
    set_mode('curve.draw_circle', 'THREE_POINTS')
    yield from click((2, 0, 0))
    t.assertTrue(modal('CURVE_OT_draw_circle'))
    yield from click((0, 2, 0))
    t.assertFalse(modal('CURVE_OT_draw_circle'))
    with bpy.context.temp_override(window=window, area=area, region=region):
        tool = window.workspace.tools.from_space_view3d_mode(bpy.context.mode)
        t.assertEqual(tool.operator_properties('curve.draw_circle').mode, 'THREE_POINTS')

    # Rectangle: switching from a two-point mode to Three Points must preserve the modal for
    # one extra click, then commit after the third picked location.
    set_tool('builtin.nurbs_draw_rectangle', 'curve.draw_rectangle', 'CENTER_CORNER')
    yield from click((0, 0, 0))
    set_mode('curve.draw_rectangle', 'THREE_POINTS')
    yield from click((2, 0, 0))
    t.assertTrue(modal('CURVE_OT_draw_rectangle'))
    yield from click((2, 2, 0))
    t.assertFalse(modal('CURVE_OT_draw_rectangle'))

    # Ellipse: Corners finishes in two picks; the default Radius mode needs a third.
    set_tool('builtin.nurbs_draw_ellipse', 'curve.draw_ellipse', 'RADIUS')
    yield from click((0, 0, 0))
    set_mode('curve.draw_ellipse', 'CORNERS')
    yield from click((2, 2, 0))
    t.assertFalse(modal('CURVE_OT_draw_ellipse'))

    # Arc and polygon use the same live setting path. Verify the selected modes survive a full
    # construction, so finishing an old modal cannot write its previous mode back to the tool.
    set_tool('builtin.nurbs_draw_arc', 'curve.draw_arc', 'CENTER')
    yield from click((0, 0, 0))
    set_mode('curve.draw_arc', 'THREE_POINTS')
    yield from click((2, 0, 0))
    yield from click((0, 2, 0))
    t.assertFalse(modal('CURVE_OT_draw_arc'))
    with bpy.context.temp_override(window=window, area=area, region=region):
        tool = window.workspace.tools.from_space_view3d_mode(bpy.context.mode)
        t.assertEqual(tool.operator_properties('curve.draw_arc').mode, 'THREE_POINTS')

    set_tool('builtin.nurbs_draw_polygon', 'curve.draw_polygon', 'CENTER_CORNER')
    yield from click((0, 0, 0))
    set_mode('curve.draw_polygon', 'EDGE')
    yield from click((2, 0, 0))
    t.assertFalse(modal('CURVE_OT_draw_polygon'))
    with bpy.context.temp_override(window=window, area=area, region=region):
        tool = window.workspace.tools.from_space_view3d_mode(bpy.context.mode)
        t.assertEqual(tool.operator_properties('curve.draw_polygon').mode, 'EDGE')

    # Mesh Dimension has a separate modal operator and mode state. Change Linear to Angular
    # during the operation and confirm the committed annotation records the new mode.
    bpy.ops.object.mode_set(mode='OBJECT')
    for obj in tuple(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    if 'mesh_sketch_annotations' in bpy.context.scene:
        del bpy.context.scene['mesh_sketch_annotations']
    bpy.ops.mesh.primitive_cube_add()
    yield e.tab()
    set_tool('builtin.mesh_sketch_dimension', 'view3d.mesh_sketch_dimension', 'LINEAR')
    yield from click((-1, -1, 1))
    t.assertTrue(modal('VIEW3D_OT_mesh_sketch_dimension'))
    set_mode('view3d.mesh_sketch_dimension', 'ANGULAR')
    yield from click((1, -1, 1))
    t.assertTrue(modal('VIEW3D_OT_mesh_sketch_dimension'))
    yield from click((1, 1, 1))
    t.assertFalse(modal('VIEW3D_OT_mesh_sketch_dimension'))
    records = bpy.context.scene.get('mesh_sketch_annotations', {})
    t.assertEqual(records['1']['kind'], 1)
