# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run Split, Weld, and Face Weld from the combined native viewport tool."""

import modules.ui_test_utils as ui


def menu_toolbar_and_separate_face_weld():
    import bmesh
    import bpy
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Vector

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    toolbar = next(r for r in area.regions if r.type == 'TOOLS')
    header = next(r for r in area.regions if r.type == 'TOOL_HEADER')
    space = area.spaces.active

    def context():
        return bpy.context.temp_override(window=window, area=area, region=region)

    def edit_mesh():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    def counts():
        bm = edit_mesh()
        return len(bm.verts), len(bm.edges), len(bm.faces)

    points = [
        (-2, -2, 0), (2, -2, 0), (2, 2, 0), (-2, 2, 0),
        (-2, 0, 0), (2, 0, 0), (0, -2, 0), (0, 2, 0),
    ]
    with context():
        for obj in tuple(window.scene.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        mesh = bpy.data.meshes.new("Split and Weld")
        mesh.from_pydata(points, [(4, 5), (6, 7)], [(0, 1, 2, 3)])
        obj = bpy.data.objects.new(mesh.name, mesh)
        window.scene.collection.objects.link(obj)
        window.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='VERT')
        bpy.ops.mesh.select_all(action='DESELECT')
        space.show_region_toolbar = True
        space.show_region_ui = False
        space.show_region_tool_header = False
        space.region_3d.view_perspective = 'ORTHO'
        space.region_3d.view_rotation = (1, 0, 0, 0)
        space.region_3d.view_distance = 12
        space.region_3d.view_location = (0, 0, 0)

    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Mesh -> Split and Weld -> Tool Settings')
    tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
    t.assertEqual(tool.idname, 'builtin.weld_tools')
    t.assertTrue(space.show_region_tool_header)
    t.assertFalse(space.show_region_ui)
    t.assertEqual(counts(), (8, 6, 1))

    with context():
        bpy.ops.wm.tool_set_by_id(name="builtin.select_box")
    scale = bpy.context.preferences.view.ui_scale
    yield e.cursor_position_set(
        toolbar.x + round(29 * scale), toolbar.y + toolbar.height - round(405 * scale), move=True)
    yield e.leftmouse()
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname, 'builtin.weld_tools')

    cursor = location_3d_to_region_2d(region, space.region_3d, Vector(points[0]))
    yield e.cursor_position_set(round(cursor.x) + region.x, round(cursor.y) + region.y, move=True)
    yield e.leftmouse()
    t.assertEqual(sum(v.select for v in edit_mesh().verts), 1)
    yield e.a()
    with context():
        tool.operator_properties("mesh.weld_edges").search_radius = 0.002
        bpy.ops.ed.undo_push(message="Before splitting and welding")
    area.tag_redraw()

    def header_button(x):
        return e.cursor_position_set(header.x + round(x * scale), header.y + header.height // 2, move=True)

    yield header_button(255)
    yield e.leftmouse()
    yield e.esc()
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname, 'builtin.weld_tools')

    yield header_button(218)
    yield e.leftmouse()
    t.assertEqual(counts(), (14, 12, 1))
    centers = [v for v in edit_mesh().verts if v.co.length_squared < 1e-10]
    t.assertEqual([len(vert.link_edges) for vert in centers], [2, 2])
    last_split = bpy.context.window_manager.operator_properties_last("mesh.split_edges_at_intersections")
    t.assertAlmostEqual(last_split.search_radius, 0.002)

    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield e.ctrl.z()
    t.assertEqual(counts(), (8, 6, 1))
    yield from ui.call_menu(e, 'Mesh -> Split and Weld -> Split at Intersections')
    t.assertEqual(counts(), (14, 12, 1))
    yield e.ctrl.z()
    t.assertEqual(counts(), (8, 6, 1))

    yield header_button(503)
    yield e.leftmouse()
    t.assertEqual(counts(), (9, 12, 1))
    t.assertEqual(sum(edge.is_wire for edge in edit_mesh().edges), 4)
    last_weld = bpy.context.window_manager.operator_properties_last("mesh.weld_edges")
    t.assertAlmostEqual(last_weld.search_radius, 0.002)
    yield header_button(579)
    yield e.leftmouse()
    t.assertEqual(counts(), (9, 12, 4))
    t.assertFalse(any(edge.is_wire for edge in edit_mesh().edges))
    t.assertAlmostEqual(sum(face.calc_area() for face in edit_mesh().faces), 16)

    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield e.ctrl.z()
    t.assertEqual(counts(), (9, 12, 1))
    yield from ui.call_menu(e, 'Mesh -> Split and Weld -> Face Weld')
    t.assertEqual(counts(), (9, 12, 4))

    yield e.esc()
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname, 'builtin.select_box')
    yield from ui.call_menu(e, 'Mesh -> Split and Weld -> Tool Settings')
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname, 'builtin.weld_tools')
    yield e.rightmouse()
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname, 'builtin.select_box')
    t.assertEqual(counts(), (9, 12, 4))
