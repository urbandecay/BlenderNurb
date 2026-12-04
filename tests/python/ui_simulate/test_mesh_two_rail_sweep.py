# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Sweep from a middle profile and reuse the actual rail vertices."""

import modules.ui_test_utils as ui


def middle_profile():
    import bmesh
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')

    def context():
        return bpy.context.temp_override(window=window, area=area, region=region)

    def edit():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    def select_chain(indices):
        bm = edit()
        bm.verts.index_update()
        for edge in bm.edges:
            edge.select_set(all(v.index in indices for v in edge.verts))
        bm.select_flush_mode()
        bmesh.update_edit_mesh(window.view_layer.objects.active.data)

    rail_points = [(-1, 0, 0), (-1, 2, 0), (-1, 4, 0), (2, 4, 0), (1, 2, 0), (3, 0, 0)]
    section = [(-1, 2, 0), (0, 2, 1), (1, 2, 0)]
    with context():
        for obj in tuple(window.scene.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        mesh = bpy.data.meshes.new("Two Rail Sweep")
        mesh.from_pydata(rail_points + section, [(0, 1), (1, 2), (3, 4), (4, 5), (6, 7), (7, 8)], [])
        obj = bpy.data.objects.new(mesh.name, mesh)
        window.scene.collection.objects.link(obj)
        window.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='EDGE')
        select_chain(set(range(6)))
        area.spaces.active.show_region_ui = False
        area.spaces.active.show_region_tool_header = False
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Mesh -> Two Rail Sweep')
    tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
    t.assertEqual(tool.idname, 'builtin.two_rail_sweep')
    t.assertFalse(area.spaces.active.show_region_ui)
    t.assertTrue(area.spaces.active.show_region_tool_header)
    t.assertTrue(all(v.select for v in edit().verts if v.index < 6))
    header = next(r for r in area.regions if r.type == 'TOOL_HEADER')
    scale = bpy.context.preferences.view.ui_scale
    yield e.cursor_position_set(header.x + round(52 * scale), header.y + header.height // 2, move=True)
    yield e.leftmouse()
    t.assertFalse(any(v.select for v in edit().verts))

    with context():
        select_chain({6, 7, 8})
        bpy.ops.ed.undo_push(message="Before sweep")
    yield e.cursor_position_set(
        header.x + round(320 * scale),
        header.y + header.height // 2,
        move=True,
    )
    yield e.leftmouse()
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    bm = edit()
    t.assertEqual(len(bm.faces), 4)
    t.assertEqual(len(bm.verts), 9)
    points = {tuple(round(c, 5) for c in v.co) for v in bm.verts}
    t.assertEqual(points, set(rail_points + [(1, 0, 1), (0, 2, 1), (.5, 4, 1)]))
    rails = bm.edges.layers.int['.two_rail_sweep']
    t.assertEqual(sum(bool(edge[rails]) and len(edge.link_faces) == 1 for edge in bm.edges), 4)
    with context():
        t.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
    t.assertEqual(len(edit().faces), 0)
    t.assertTrue(all(v.select for v in edit().verts if v.co.z == 1))
    with context():
        t.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
    t.assertEqual(len(edit().faces), 4)
