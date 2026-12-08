# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise Projection from the Mesh menu and its floating viewport panel."""

import modules.ui_test_utils as ui


def menu_and_projection_panel():
    import bmesh
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    def edit_mesh():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='VERT')
        bm = edit_mesh()
        bm.clear()
        bm.faces.new([bm.verts.new(p) for p in (
            (-2, -2, 0),
            (2, -2, 0),
            (2, 2, 0),
            (-2, 2, 0),
        )])
        bm.verts.new((0.5, 0.5, 1.0)).select_set(True)
        bm.normal_update()
        bmesh.update_edit_mesh(window.view_layer.objects.active.data)
        bpy.ops.ed.undo_push(message="Before Projection")
        space.show_region_ui = False

    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Mesh -> Projection')
    hud = next(r for r in area.regions if r.type == 'HUD')
    t.assertGreater(hud.height, 100)
    t.assertGreater(hud.x, region.x + region.width // 2)
    t.assertLess(hud.y - region.y, 35)
    t.assertEqual(tuple(next(v.co for v in edit_mesh().verts if v.select)), (0.5, 0.5, 1.0))

    scale = bpy.context.preferences.view.ui_scale
    def click_row(x, y):
        yield e.cursor_position_set(hud.x + round(hud.width * x),
                                    hud.y + hud.height - round(y * scale), move=True)
        yield e.leftmouse()

    yield from click_row(0.75, 50)
    t.assertFalse(any(v.select for v in edit_mesh().verts))

    with bpy.context.temp_override(window=window, area=area, region=region):
        # Mesh selection pushes a history step, while Projection is still open.
        bpy.ops.mesh.select_all(action='DESELECT')
        bm = edit_mesh()
        next(iter(bm.faces)).select_set(True)
        bmesh.update_edit_mesh(window.view_layer.objects.active.data,
                               loop_triangles=False, destructive=False)
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    t.assertGreater(hud.height, 100)
    yield from click_row(0.5, 75)
    bm = edit_mesh()
    t.assertEqual(tuple(next(v.co for v in bm.verts if v.select)), (0.5, 0.5, 0.0))
    t.assertFalse(any(f.select for f in bm.faces))

    with bpy.context.temp_override(window=window, area=area, region=region):
        bm.clear()
        bm.faces.new([bm.verts.new(p) for p in (
            (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1),
        )]).select_set(True)
        bm.faces.new([bm.verts.new(p) for p in (
            (-2, -2, 0), (2, -2, 0), (2, 2, 0), (-2, 2, 0),
        )])
        bm.normal_update()
        bmesh.update_edit_mesh(window.view_layer.objects.active.data)
        bpy.ops.ed.undo_push(message="Before Projection with Weld")
    yield from click_row(0.75, 50)
    t.assertFalse(any(v.select for v in edit_mesh().verts))

    with bpy.context.temp_override(window=window, area=area, region=region):
        bm = edit_mesh()
        next(f for f in bm.faces if f.verts[0].co.z == 0).select_set(True)
        bmesh.update_edit_mesh(window.view_layer.objects.active.data,
                               loop_triangles=False, destructive=False)
    yield e.cursor_position_set(hud.x + round(27 * scale),
                                hud.y + round(25 * scale), move=True)
    yield e.leftmouse()
    yield from click_row(0.5, 75)
    bm = edit_mesh()
    t.assertTrue(all(abs(v.co.z) < 1e-5 for v in bm.verts))
    t.assertAlmostEqual(sum(f.calc_area() for f in bm.faces), 16.0, places=5)

    yield e.cursor_position_set(hud.x + hud.width - round(30 * scale),
                                hud.y + hud.height - round(14 * scale), move=True)
    yield e.leftmouse()
    t.assertEqual((hud.x, hud.y), (0, 0))
