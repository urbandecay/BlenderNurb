# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Mirror selected geometry across a reference highlighted in the viewport."""

import modules.ui_test_utils as ui


def mirror_across_active_face():
    import bmesh
    import bpy
    from mathutils import Vector
    from bpy_extras.view3d_utils import location_3d_to_region_2d

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    header = next(r for r in area.regions if r.type == 'TOOL_HEADER')
    space = area.spaces.active

    def context():
        return bpy.context.temp_override(window=window, area=area, region=region)

    def edit():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    plane = [(0, 0, 0), (0, 2, 0), (0, 2, 2), (0, 0, 2)]
    source = [(2, 3, 0), (2, 5, 0), (2, 5, 2), (2, 3, 2)]
    mirrored = [(-x, y, z) for x, y, z in source]
    with context():
        for obj in tuple(window.scene.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        mesh = bpy.data.meshes.new("Mirror Plane")
        mesh.from_pydata(plane + source, [], [(0, 1, 2, 3), (4, 5, 6, 7)])
        obj = bpy.data.objects.new(mesh.name, mesh)
        window.scene.collection.objects.link(obj)
        window.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='FACE')
        bpy.ops.mesh.select_all(action='DESELECT')
        space.show_region_ui = False
        space.show_region_tool_header = False

    space.region_3d.view_rotation = Vector((1, 0, 0)).to_track_quat('Z', 'Y')
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_distance = 9
    space.region_3d.view_location = (0, 2.5, 1)
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)

    def hover(point):
        position = location_3d_to_region_2d(region, space.region_3d, Vector(point))
        t.assertIsNotNone(position)
        return e.cursor_position_set(round(position.x) + region.x, round(position.y) + region.y, move=True)

    yield hover((2, 4, 1))
    yield e.leftmouse()
    yield hover((0, 1, 1))
    yield e.shift.leftmouse()
    before = edit()
    t.assertTrue(all(face.select for face in before.faces))
    t.assertAlmostEqual(before.faces.active.calc_center_median().x, 0)

    yield from ui.call_menu(e, 'Mesh -> Mirror Across Plane')
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname, 'builtin.mirror_across_plane')
    t.assertFalse(space.show_region_ui)
    t.assertTrue(space.show_region_tool_header)

    with context():
        bpy.ops.ed.undo_push(message="Before mirroring")
    scale = bpy.context.preferences.view.ui_scale
    yield e.cursor_position_set(header.x + round(35 * scale), header.y + header.height // 2, move=True)
    yield e.leftmouse()
    bm = edit()
    t.assertEqual(sorted(tuple(v.co) for v in bm.verts), sorted(plane + source + mirrored))
    t.assertEqual(sorted(tuple(v.co) for v in bm.verts if v.select), sorted(mirrored))
    t.assertEqual(len(bm.faces), 3)
    t.assertNotIn('.mesh_mirror_plane', window.scene)
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    with context():
        t.assertTrue(bpy.ops.mesh.mirror_across_plane.poll())
        t.assertTrue(bpy.ops.screen.redo_last.poll())
    yield e.ctrl.z()
    t.assertEqual(sorted(tuple(v.co) for v in edit().verts), sorted(plane + source))
    t.assertAlmostEqual(edit().faces.active.calc_center_median().x, 0)


def _mirror_cube_across_active_element(mode, reference_point):
    import bmesh
    import bpy
    from mathutils import Vector
    from bpy_extras.view3d_utils import location_3d_to_region_2d

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    header = next(r for r in area.regions if r.type == 'TOOL_HEADER')
    space = area.spaces.active

    plane = [(0, 0, 0), (0, 2, 0), (0, 2, 2), (0, 0, 2)]
    with bpy.context.temp_override(window=window, area=area, region=region):
        obj = bpy.context.active_object
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type=mode)
        bpy.ops.mesh.select_all(action='SELECT')
        bm = bmesh.from_edit_mesh(obj.data)
        for vert in bm.verts:
            vert.co += Vector((3, 4, 1))
        cube = [tuple(vert.co) for vert in bm.verts]
        bm.faces.new([bm.verts.new(point) for point in plane])
        bmesh.update_edit_mesh(obj.data)
        space.show_region_ui = False
        space.show_region_tool_header = False

    space.region_3d.view_rotation = Vector((1, 0, 0)).to_track_quat('Z', 'Y')
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_distance = 9
    space.region_3d.view_location = (0, 2.5, 1)
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    position = location_3d_to_region_2d(region, space.region_3d, Vector(reference_point))
    t.assertIsNotNone(position)
    yield e.cursor_position_set(round(position.x) + region.x, round(position.y) + region.y, move=True)
    yield e.shift.leftmouse()
    t.assertIsInstance(bm.select_history.active, bmesh.types.BMVert if mode == 'VERT' else bmesh.types.BMEdge)
    t.assertTrue(all(vert.select for vert in bm.verts if vert.co.x > 0))
    t.assertTrue(any(not vert.select for vert in bm.verts if vert.co.x == 0))

    yield from ui.call_menu(e, 'Mesh -> Mirror Across Plane')
    scale = bpy.context.preferences.view.ui_scale
    yield e.cursor_position_set(header.x + round(35 * scale), header.y + header.height // 2, move=True)
    yield e.leftmouse()
    mirrored = [(-x, y, z) for x, y, z in cube]
    t.assertEqual(sorted(tuple(vert.co) for vert in bm.verts), sorted(plane + cube + mirrored))
    t.assertEqual(sorted(tuple(vert.co) for vert in bm.verts if vert.select), sorted(mirrored))
    t.assertEqual(len(bm.faces), 13)
    t.assertNotIn('.mesh_mirror_plane', window.scene)


def mirror_across_active_vertex():
    yield from _mirror_cube_across_active_element('VERT', (0, 2, 2))


def mirror_across_active_edge():
    yield from _mirror_cube_across_active_element('EDGE', (0, 2, 1))
