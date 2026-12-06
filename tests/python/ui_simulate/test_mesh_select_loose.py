# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Open Select Loose and adjust its options in the lower-right viewport panel."""

import modules.ui_test_utils as ui


def select_menu_and_panel():
    from datetime import timedelta

    import bmesh
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    sidebar = next(r for r in area.regions if r.type == 'UI')
    space = area.spaces.active

    def edit_mesh():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='VERT')
        bpy.ops.mesh.select_all(action='DESELECT')
        bm = edit_mesh()
        bm.verts.new((4, 0, 0))
        bm.edges.new((bm.verts.new((3, -1, 0)), bm.verts.new((5, -1, 0))))
        bm.faces.new([bm.verts.new(co) for co in ((3, 1, 0), (4, 1, 0), (3, 2, 0))])
        bmesh.update_edit_mesh(window.view_layer.objects.active.data)
        bpy.ops.ed.undo_push(message="Before Select Loose")
        space.show_region_ui = False
        space.show_region_hud = True

    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Select -> Select Loose')
    hud = next(r for r in area.regions if r.type == 'HUD')
    t.assertGreater(hud.height, 70)
    t.assertGreater(hud.x, region.x + region.width // 2)
    t.assertLess(hud.y - region.y, 35)
    t.assertEqual({tuple(v.co) for v in edit_mesh().verts if v.select},
                  {(4, 0, 0), (3, -1, 0), (5, -1, 0)})
    t.assertEqual(sum(edge.select for edge in edit_mesh().edges), 1)

    scale = bpy.context.preferences.view.ui_scale

    def checkbox(y):
        return e.cursor_position_set(hud.x + round(15 * scale),
                                     hud.y + hud.height - round(y * scale), move=True)

    yield checkbox(45)
    yield e.leftmouse()
    bm = edit_mesh()
    t.assertEqual(sum(edge.select for edge in bm.edges), 1)
    t.assertTrue(all(edge.is_wire for edge in bm.edges if edge.select))
    t.assertEqual(bpy.context.tool_settings.mesh_select_mode[:], (True, False, False))

    yield checkbox(66)
    yield e.leftmouse()
    t.assertFalse(any(vert.select for vert in edit_mesh().verts))
    t.assertGreater(hud.height, 70)

    yield checkbox(108)
    yield e.leftmouse()
    bm = edit_mesh()
    t.assertEqual([len(face.verts) for face in bm.faces if face.select], [3])
    t.assertEqual(sum(vert.select for vert in bm.verts), 3)
    t.assertEqual(bpy.context.tool_settings.mesh_select_mode[:], (True, False, False))

    yield checkbox(66)
    yield e.leftmouse()
    yield checkbox(45)
    yield e.leftmouse()
    bm = edit_mesh()
    t.assertEqual([len(face.verts) for face in bm.faces if face.select], [3])
    t.assertEqual(sum(vert.select for vert in bm.verts), 6)
    t.assertEqual(sum(edge.is_wire and edge.select for edge in bm.edges), 1)
    t.assertEqual(bpy.context.tool_settings.mesh_select_mode[:], (True, False, False))

    space.show_region_ui = True
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    t.assertGreater(sidebar.width, 1)
    t.assertLessEqual(hud.x + hud.width, sidebar.x)

    space.show_region_ui = False
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Select -> Select Random')
    t.assertLess(hud.x, region.x + region.width // 4)
    t.assertLess(hud.height, 65)

    with bpy.context.temp_override(window=window, area=area, region=region):
        space.show_region_hud = False
    yield timedelta(seconds=0.3)
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Select -> Select Loose')
    t.assertGreater(hud.x, region.x + region.width // 2)
    t.assertGreater(hud.height, 70)
    t.assertFalse(space.show_region_hud)

    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.mesh.select_mode(type='EDGE')
        t.assertEqual(bpy.ops.mesh.select_loose_parts(
            vertices=True, edges=True, triangles=False), {'FINISHED'})
    t.assertEqual(bpy.context.tool_settings.mesh_select_mode[:], (True, False, False))
    t.assertEqual({tuple(v.co) for v in edit_mesh().verts if v.select},
                  {(4, 0, 0), (3, -1, 0), (5, -1, 0)})
