# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Pick a profile and its destination without changing the mesh until Enter."""

import modules.ui_test_utils as ui


def pick_and_place():
    import bmesh
    import bpy
    from mathutils import Vector
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from bl_ui.space_toolsystem_toolbar import VIEW3D_PT_tools_active

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    def context():
        return bpy.context.temp_override(window=window, area=area, region=region)

    def edit():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    def points():
        return sorted(tuple(round(c, 6) for c in v.co) for v in edit().verts)

    def hover(point):
        co = location_3d_to_region_2d(region, space.region_3d, Vector(point))
        t.assertIsNotNone(co)
        return e.cursor_position_set(round(co.x) + region.x, round(co.y) + region.y, move=True)

    def has_modal():
        return any(op.bl_idname == 'MESH_OT_place_profile' for op in window.modal_operators)

    source = [(-2, 0, 0), (-2, 0, .5), (-1.5, 0, .5)]
    path = [(0, 0, 0), (0, 2, 0), (0, 2, 1)]
    with context():
        for obj in tuple(window.scene.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        mesh = bpy.data.meshes.new("Place Profile")
        mesh.from_pydata(source + path, [(0, 1), (1, 2), (3, 4), (4, 5)], [])
        obj = bpy.data.objects.new(mesh.name, mesh)
        window.scene.collection.objects.link(obj)
        window.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='EDGE')
        bpy.ops.mesh.select_all(action='DESELECT')
        group = VIEW3D_PT_tools_active._tool_get_group_by_id(bpy.context, 'builtin.extrude_along_path')
        t.assertIn('builtin.place_profile', tuple(item.idname for item in group))
        bpy.ops.ed.undo_push(message="Before picking profile")
        space.show_region_tool_header = False

    space.region_3d.view_rotation = Vector((4, -5, 7)).to_track_quat('Z', 'Y')
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_location = (-1, 1, 0)
    space.region_3d.view_distance = 6
    space.shading.show_xray = True

    yield hover((-2, 0, .25))
    yield from ui.call_menu(e, 'Mesh -> Place Profile')
    tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
    t.assertEqual(tool.idname, 'builtin.place_profile')
    t.assertTrue(space.show_region_tool_header)
    t.assertTrue(has_modal())

    yield hover((-2, 0, .25))
    yield e.leftmouse()
    yield hover((0, .35, 0))
    yield e.leftmouse()
    t.assertEqual(points(), sorted(source + path))
    yield e.esc()
    t.assertFalse(has_modal())
    t.assertEqual(points(), sorted(source + path))
    t.assertNotIn('.mesh_place_profile', window.scene)

    # Clicking while the same toolbar tool is active starts a new placement.
    space.shading.show_xray = False
    yield hover((-2, 0, .25))
    yield e.leftmouse()
    t.assertTrue(has_modal())
    yield hover((0, .35, 0))
    yield e.leftmouse()
    yield e.ret()
    t.assertFalse(has_modal())
    t.assertEqual(points(), sorted(path + [(0, 0, 0), (.5, 0, 0), (.5, 0, .5)]))
    with context():
        t.assertTrue(bpy.ops.screen.redo_last.poll())
        t.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
    t.assertEqual(points(), sorted(source + path))

    # The same workflow also accepts a selected profile and a picked pair of edges.
    with context():
        bm = edit()
        bm.verts.index_update()
        for edge in bm.edges:
            if all(v.index < 3 for v in edge.verts):
                edge.select_set(True)
                if {v.index for v in edge.verts} == {0, 1}:
                    bm.select_history.add(edge)
        bm.select_flush_mode()
        bmesh.update_edit_mesh(window.view_layer.objects.active.data)
        bpy.ops.ed.undo_push(message="Before custom placement")
    tool.operator_properties('mesh.place_profile').custom_normal = True
    yield from ui.call_menu(e, 'Mesh -> Place Profile')
    yield hover((0, .35, 0))
    yield e.leftmouse()
    yield hover((0, 2, .7))
    yield e.leftmouse()
    t.assertEqual(points(), sorted(source + path))
    yield e.ret()
    t.assertEqual(points(), sorted(path + [(0, 0, 0), (0, 0, .5), (-.5, 0, .5)]))
    with context():
        t.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
    t.assertEqual(points(), sorted(source + path))
