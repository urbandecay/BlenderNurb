# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Preserve the source mesh and leave new geometry deselected after Extrude Along Path."""

import modules.ui_test_utils as ui


def preserve_geometry():
    import bpy
    import bmesh
    from mathutils import Vector
    from bpy_extras.view3d_utils import location_3d_to_region_2d

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    def context():
        return bpy.context.temp_override(window=window, area=area, region=region)

    def setup(verts, edges, faces, selected):
        with context():
            if bpy.context.edit_object:
                bpy.ops.object.mode_set(mode='OBJECT')
            for obj in tuple(window.scene.objects):
                bpy.data.objects.remove(obj, do_unlink=True)
            me = bpy.data.meshes.new('Source')
            me.from_pydata(verts, edges, faces)
            ob = bpy.data.objects.new('Source', me)
            window.scene.collection.objects.link(ob)
            window.view_layer.objects.active = ob
            ob.select_set(True)
            bpy.ops.object.mode_set(mode='EDIT')
            bpy.ops.mesh.select_mode(type='EDGE')
            bpy.ops.mesh.select_all(action='DESELECT')
            edit = bmesh.from_edit_mesh(me)
            edit.verts.index_update()
            for edge in edit.edges:
                if set(v.index for v in edge.verts) <= selected:
                    edge.select_set(True)
            bmesh.update_edit_mesh(me)
            bpy.ops.wm.tool_set_by_id(name='builtin.select_box')
            bpy.ops.ed.undo_push(message='Before sweep')
        space.region_3d.view_rotation = Vector((4, -7, 6)).to_track_quat('Z', 'Y')
        space.region_3d.view_perspective = 'ORTHO'
        space.region_3d.view_location = (1.5, .7, 0)
        space.region_3d.view_distance = 8.5
        return ob

    def edit():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    def counts(bm):
        return tuple(len(items) for items in (bm.verts, bm.edges, bm.faces))

    def assert_deselected(bm):
        for elements in (bm.verts, bm.edges, bm.faces):
            t.assertFalse(any(elem.select for elem in elements))

    def ordered_topology(bm):
        coords = [tuple(v.co) for v in bm.verts]
        edges = [tuple(sorted(v.index for v in edge.verts)) for edge in bm.edges]
        faces = [tuple(v.index for v in face.verts) for face in bm.faces]
        return coords, edges, faces

    def topology():
        bm = edit()
        bm.verts.index_update()
        return ordered_topology(bm)

    def untouched(before):
        now = topology()
        return all(after[:len(original)] == original for original, after in zip(before, now))

    def components():
        unseen = set(edit().verts)
        sizes = []
        while unseen:
            points = [unseen.pop()]
            for v in points:
                for edge in v.link_edges:
                    point = edge.other_vert(v)
                    if point in unseen:
                        unseen.remove(point)
                        points.append(point)
            sizes.append(len(points))
        return sorted(sizes)

    def hover(co):
        p = location_3d_to_region_2d(region, space.region_3d, Vector(co))
        return e.cursor_position_set(round(p.x) + region.x, round(p.y) + region.y, move=True)

    def begin(co, **settings):
        with context():
            t.assertEqual(
                bpy.ops.mesh.extrude_along_path('INVOKE_DEFAULT', **settings), {'RUNNING_MODAL'})
        yield hover(co)
        yield e.leftmouse()

    plate = [(0, -1, -1), (0, 1, -1), (0, 1, 1), (0, -1, 1), (0, 0, -1), (2, 0, -1)]
    setup(plate, [(4, 5)], [(0, 1, 2, 3)], {0, 1})
    before = topology()
    yield hover((1, 0, -1))
    yield from begin((1, 0, -1))
    t.assertEqual(counts(edit()), (6, 5, 1))
    yield e.ret()
    t.assertEqual(counts(edit()), (10, 9, 2))
    t.assertTrue(untouched(before))
    t.assertEqual(components(), [2, 4, 4])
    assert_deselected(edit())

    profile = [(0, -.22, -.25), (0, .22, -.25), (0, .22, .25), (0, -.22, .25)]
    plates = [(0, 0, 0), (3, 0, 0), (3, 3, 0), (0, 3, 0), (5, 0, 0), (5, 3, 0)]
    ring = [(0, 1), (1, 2), (2, 3), (3, 0)]
    for separate in (False, True):
        ob = setup(profile + plates, ring, [(4, 5, 6, 7), (5, 8, 9, 6)], {0, 1, 2, 3})
        before = topology()
        yield hover((1.5, 1.5, 0))
        yield from begin((1.5, 1.5, 0), delete_path=True, separate=separate)
        t.assertEqual(counts(edit()), (10, 11, 2))
        yield e.ret()
        t.assertTrue(untouched(before))
        assert_deselected(edit())
        if separate:
            t.assertEqual(counts(edit()), (10, 11, 2))
            others = [other for other in window.scene.objects if other != ob]
            t.assertEqual(len(others), 1)
            t.assertEqual(len(others[0].data.polygons), 16)
            t.assertFalse(others[0].select_get(view_layer=window.view_layer))
            for elements in (others[0].data.vertices, others[0].data.edges, others[0].data.polygons):
                t.assertFalse(any(elem.select for elem in elements))
        else:
            t.assertEqual(counts(edit()), (26, 43, 18))
            t.assertEqual(components(), [4, 6, 16])

    wire = [(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)]
    setup(profile + wire, ring + [(4, 5), (5, 6), (6, 7)], [], {0, 1, 2, 3})
    space.show_region_tool_header = False
    yield hover((.5, 0, 0))
    yield from ui.call_menu(e, 'Tools -> Extrude Along Path')
    tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
    t.assertEqual(tool.idname, 'builtin.extrude_along_path')
    t.assertFalse(space.show_region_tool_header)
    t.assertEqual(tool.operator_properties('mesh.extrude_along_path').workflow, 'PROFILE_FIRST')
    t.assertTrue(any(op.bl_idname == 'MESH_OT_extrude_along_path' for op in window.modal_operators))

    # The next click must still start the same toolbar tool after cancelling its modal preview.
    yield e.esc()
    settings = tool.operator_properties('mesh.extrude_along_path')
    settings.output = 'PROFILES'
    settings.use_rake = False
    yield hover((.5, 0, 0))
    yield e.shift.leftmouse()
    yield hover((1.5, 0, 0))
    yield e.shift.leftmouse()
    t.assertEqual(counts(edit()), (8, 7, 0))

    settings.use_rake = True

    view = space.region_3d
    rotation = view.view_rotation.copy()
    x = region.x + region.width * 3 // 4
    y = region.y + region.height // 2
    yield from e.middlemouse.cursor_motion(((x, y), (x + 45, y + 30)))
    t.assertGreater(view.view_rotation.rotation_difference(rotation).angle, 0.01)

    yield e.ret()
    op = bpy.context.window_manager.operators[-1]
    t.assertEqual(op.bl_idname, 'MESH_OT_extrude_along_path')
    t.assertEqual(op.properties.output, 'PROFILES')
    t.assertTrue(op.properties.use_rake)
    t.assertFalse(op.properties.closed)
    t.assertEqual(set(op.properties.path.strip(',').split(',')), {'4', '5', '6'})
    t.assertEqual(counts(edit()), (20, 19, 0))
    assert_deselected(edit())

    # Returning to Select Box must leave the sweep panel available until it is closed.
    yield hover((1.5, 0, 0))
    yield e.rightmouse()
    t.assertEqual(tool.idname, 'builtin.select_box')
    with context():
        t.assertTrue(bpy.ops.mesh.tool_settings_hud.poll())
        t.assertEqual(bpy.ops.mesh.tool_settings_hud(close=True), {'FINISHED'})
        t.assertFalse(bpy.ops.mesh.tool_settings_hud.poll())
