# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Open Cool Bool from the Face menu and split a selected island."""

import modules.ui_test_utils as ui


def face_menu_and_split():
    import bmesh
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    header = next(r for r in area.regions if r.type == 'TOOL_HEADER')
    space = area.spaces.active

    def context():
        return bpy.context.temp_override(window=window, area=area, region=region)

    with context():
        obj = bpy.context.active_object
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='SELECT')
        bm = bmesh.from_edit_mesh(obj.data)
        cutter = bmesh.ops.create_cube(bm, size=2)['verts']
        for vert in cutter:
            vert.co.x += 0.5
            vert.select_set(True)
        bm.select_history.add(cutter[0])
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data)
        space.show_region_ui = False
        space.show_region_tool_header = False

    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Face -> Cool Bool')
    t.assertFalse(space.show_region_ui)
    t.assertTrue(space.show_region_tool_header)
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname, 'builtin.cool_bool')
    t.assertTrue(all(vert.select for vert in bm.verts))
    t.assertAlmostEqual(bm.calc_volume(), 16.0)

    scale = bpy.context.preferences.view.ui_scale
    yield e.cursor_position_set(header.x + round(260 * scale), header.y + header.height // 2, move=True)
    yield e.leftmouse()
    result = bmesh.from_edit_mesh(obj.data)
    t.assertFalse(any(vert.select for vert in result.verts))
    t.assertTrue(all(edge.is_manifold for edge in result.edges))
    t.assertAlmostEqual(result.calc_volume(), 8.0)

    # Two closed pieces share a cut plane without sharing vertices.
    sides = set()
    for face in result.faces:
        if all(abs(vert.co.x + 0.5) < 1e-6 for vert in face.verts):
            sides.add(round(face.normal.x))
    t.assertEqual(sides, {-1, 1})
