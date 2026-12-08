# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise the native Edge Project & Knife tool in the 3D View."""

import modules.ui_test_utils as ui


def _viewport(window, area, region):
    import bpy
    return bpy.context.temp_override(window=window, area=area, region=region)


def _cube_with_cutter(object, z=0.1):
    import bmesh
    import bpy

    if object.mode != 'EDIT':
        bpy.ops.object.mode_set(mode='EDIT')
    bm = bmesh.from_edit_mesh(object.data)
    bm.clear()
    bmesh.ops.create_cube(bm, size=2.0)
    wire = bm.edges.new([bm.verts.new((1.2, y, z)) for y in (-1.65, 1.65)])
    for face in bm.faces:
        face.select_set(True)
    wire.select_set(True)
    bm.normal_update()
    bmesh.update_edit_mesh(object.data)
    return bm


def projection_and_face_cuts():
    import bmesh
    import bpy
    from mathutils import Quaternion

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    rv3d = area.spaces.active.region_3d
    obj = window.view_layer.objects.active

    with _viewport(window, area, region):
        rv3d.view_perspective = 'ORTHO'
        rv3d.view_rotation = Quaternion((0.5, 0.5, 0.5, 0.5))
        rv3d.view_location = (0, 0, 0)
        rv3d.view_distance = 8
        rv3d.update()
        for view, split, fill, faces in (
            (False, False, False, 10),
            (False, True, False, 10),
            (False, True, True, 12),
            (True, True, True, 12),
        ):
            _cube_with_cutter(obj)
            view_matrix = rv3d.view_matrix.copy()
            t.assertEqual(bpy.ops.mesh.edge_project_knife(
                use_view=view, separate_split=split, fill_faces=fill), {'FINISHED'})
            result = bmesh.from_edit_mesh(obj.data)
            t.assertEqual(len(result.faces), faces)
            t.assertEqual(sum(edge.is_wire for edge in result.edges), 1)
            t.assertEqual(any(edge.is_boundary for edge in result.edges), split and not fill)
            t.assertEqual(rv3d.view_matrix, view_matrix)

        bm = _cube_with_cutter(obj, z=3)
        t.assertEqual(bpy.ops.mesh.edge_project_knife(use_view=True), {'CANCELLED'})
        t.assertEqual(len(bm.faces), 6)
        t.assertTrue(all(face.select for face in bm.faces))

        rv3d.view_perspective = 'PERSP'
        rv3d.update()
        _cube_with_cutter(obj)
        t.assertEqual(bpy.ops.mesh.edge_project_knife(use_view=True, fill_faces=True), {'FINISHED'})
        t.assertEqual(len(bmesh.from_edit_mesh(obj.data).faces), 12)

        bm = bmesh.from_edit_mesh(obj.data)
        bm.clear()
        verts = [bm.verts.new((x, y, 0)) for x, y in (
            (-1, -1), (0, -1), (1, -1), (1, 1), (0, 1), (-1, 1),
        )]
        for indices in ((0, 1, 4, 5), (1, 2, 3, 4)):
            bm.faces.new([verts[i] for i in indices]).select_set(True)
        bm.edges.new([bm.verts.new((0, y, 1)) for y in (-1, 1)]).select_set(True)
        bmesh.update_edit_mesh(obj.data)
        t.assertEqual(bpy.ops.mesh.edge_project_knife(), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        t.assertEqual(len(bm.faces), 2)
        t.assertEqual(sum(edge.is_boundary for edge in bm.edges), 8)

        bm.clear()
        bm.faces.new([bm.verts.new((x, y, 0)) for x, y in (
            (-2, -2), (2, -2), (2, 2), (-2, 2),
        )]).select_set(True)
        loop = [bm.verts.new((x, y, 1)) for x, y in (
            (-1, -1), (1, -1), (1, 1), (-1, 1),
        )]
        for i, vertex in enumerate(loop):
            bm.edges.new((vertex, loop[(i + 1) % len(loop)])).select_set(True)
        bmesh.update_edit_mesh(obj.data)
        t.assertEqual(bpy.ops.mesh.edge_project_knife(separate_split=False), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        t.assertGreater(len(bm.faces), 1)
        t.assertEqual(sum(edge.is_wire for edge in bm.edges), 4)

        for solver in ('FLOAT', 'EXACT'):
            bm = _cube_with_cutter(obj)
            bm.clear()
            bmesh.ops.create_cube(bm, size=2.0)
            target = next(iter(bm.faces))
            cutter = bm.faces.new([bm.verts.new((0, y, z)) for y, z in (
                (-2, -2), (2, -2), (2, 2), (-2, 2),
            )])
            cutter.select_set(True)
            target.select_set(True)
            bm.select_history.add(target)
            bm.normal_update()
            bmesh.update_edit_mesh(obj.data)
            t.assertEqual(bpy.ops.mesh.edge_project_cut_faces(solver=solver, fill_faces=True), {'FINISHED'})
            result = bmesh.from_edit_mesh(obj.data)
            t.assertEqual(len(result.faces), 13)
            t.assertEqual(sum(abs(face.calc_area() - 16) < 1e-5 for face in result.faces), 1)
            t.assertEqual(sum(edge.is_boundary for edge in result.edges), 4)

    yield e.cursor_position_set(*ui.get_area_center(area), move=True)


def viewport_preview_confirmation():
    import bmesh
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    obj = window.view_layer.objects.active

    with _viewport(window, area, region):
        _cube_with_cutter(obj)
        bpy.ops.ed.undo_push(message="Before Edge Project & Knife")
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(e, 'Mesh -> Edge Project & Knife')
    hud = next(r for r in area.regions if r.type == 'HUD')
    t.assertGreater(hud.x, region.x + region.width // 2)

    scale = bpy.context.preferences.view.ui_scale
    def click_preview():
        yield e.cursor_position_set(hud.x + hud.width // 2,
                                    hud.y + hud.height - round(99 * scale), move=True)
        yield e.leftmouse()

    yield from click_preview()
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield e.esc()
    t.assertEqual(len(bmesh.from_edit_mesh(obj.data).faces), 6)
    t.assertTrue(all(face.select for face in bmesh.from_edit_mesh(obj.data).faces))

    yield from click_preview()
    with _viewport(window, area, region):
        bpy.ops.mesh.select_all(action='DESELECT')
        t.assertFalse(any(edge.select for edge in bmesh.from_edit_mesh(obj.data).edges))
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    yield e.ret()
    t.assertEqual(len(bmesh.from_edit_mesh(obj.data).faces), 10)

    with _viewport(window, area, region):
        _cube_with_cutter(obj)
    yield from click_preview()
    with _viewport(window, area, region):
        bm = bmesh.from_edit_mesh(obj.data)
        cutter = next(edge for edge in bm.edges if edge.is_wire)
        bmesh.ops.delete(bm, geom=[cutter], context='EDGES')
        bmesh.update_edit_mesh(obj.data)
    yield e.ret()
    bm = bmesh.from_edit_mesh(obj.data)
    t.assertEqual(len(bm.faces), 6)
    t.assertFalse(any(edge.is_wire for edge in bm.edges))

    yield e.cursor_position_set(hud.x + hud.width - round(30 * scale),
                                hud.y + hud.height - round(14 * scale), move=True)
    yield e.leftmouse()
    t.assertEqual((hud.x, hud.y), (0, 0))
