# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Test a swept cut around an existing face boundary."""

import modules.ui_test_utils as ui


def carve_face_boundary():
    import bmesh
    import bpy
    from mathutils import Quaternion, Vector
    from mathutils.bvhtree import BVHTree
    from bpy_extras.view3d_utils import location_3d_to_region_2d

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    def context():
        return bpy.context.temp_override(window=window, area=area, region=region)

    def mesh():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    def topology():
        bm = mesh()
        return (
            sorted(tuple(v.co) for v in bm.verts),
            sorted(tuple(sorted(tuple(v.co) for v in face.verts)) for face in bm.faces),
        )

    def active_tool():
        return window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname

    def modal():
        return {op.bl_idname for op in window.modal_operators}

    profile_points = [
        (.098, -1.0, 1.0),
        (.098, -.894, .956),
        (.098, -.863, .867),
        (.098, -.773, .735),
        (.098, -.765, .564),
        (.098, -.932, .444),
        (.098, -1.09, .401),
    ]

    with context():
        for obj in tuple(window.scene.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        bpy.ops.mesh.primitive_cube_add(size=2)
        obj = bpy.context.object
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='EDGE')
        bpy.ops.mesh.select_all(action='DESELECT')
        bm = mesh()
        # An unrelated island must survive the cut.
        distant = bmesh.ops.create_cube(bm, size=2)['verts']
        bmesh.ops.translate(bm, verts=distant, vec=Vector((-10, 0, 10)))
        # The upper endpoint lies on the original top edge. The lower one
        # already extends outside the target.
        profile = [bm.verts.new(point) for point in profile_points]
        for a, b in zip(profile, profile[1:]):
            bm.edges.new((a, b)).select_set(True)
        bmesh.update_edit_mesh(obj.data)
        bpy.ops.ed.undo_push(message="Before carve")

    space.region_3d.view_rotation = Quaternion((1, 0, 0, 0))
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_location = (0, 0, 0)
    space.region_3d.view_distance = 6.0
    p = location_3d_to_region_2d(region, space.region_3d, Vector((0, 0, 1)))
    yield e.cursor_position_set(round(p.x) + region.x, round(p.y) + region.y, move=True)
    original = topology()

    yield from ui.call_menu(e, 'Mesh -> Extrude -> Carve Along Path')
    t.assertEqual(active_tool(), 'builtin.carve_along_path')
    t.assertIn('MESH_OT_carve_along_path', modal())
    space.shading.show_xray = True
    yield e.cursor_position_set(round(p.x) + region.x + 5, round(p.y) + region.y, move=True)
    t.assertIn('MESH_OT_carve_along_path', modal())
    yield e.b()
    yield e.leftmouse()
    yield e.esc()
    space.shading.show_xray = False
    t.assertEqual(topology(), original)
    t.assertNotIn('MESH_OT_carve_along_path', modal())

    # Cycling the toolbar group visits both siblings before returning to Carve.
    with context():
        bpy.ops.wm.tool_set_by_id(name="builtin.extrude_along_path", cycle=True)
    t.assertEqual(active_tool(), 'builtin.place_profile')
    with context():
        bpy.ops.wm.tool_set_by_id(name="builtin.extrude_along_path", cycle=True)
    t.assertEqual(active_tool(), 'builtin.extrude_along_path')
    yield e.esc()
    with context():
        bpy.ops.wm.tool_set_by_id(name="builtin.extrude_along_path", cycle=True)
    t.assertEqual(active_tool(), 'builtin.carve_along_path')
    yield e.b()
    yield e.leftmouse()
    t.assertIn('MESH_OT_carve_along_path', modal())
    bm = mesh()
    t.assertTrue(all(edge.is_manifold and edge.is_contiguous for edge in bm.edges))
    t.assertTrue(all(not v.select for v in bm.verts))
    t.assertEqual(len([v for v in bm.verts if v.co.x < -8]), 8)
    # Each part of the groove must open onto the side, including the upper
    # sections that used to remain hidden behind an uncut exterior wall.
    tree = BVHTree.FromBMesh(bm)
    for start, end in zip(profile_points, profile_points[1:]):
        z = (start[2] + end[2]) / 2
        expected_y = max(-1.0, (start[1] + end[1]) / 2)
        hit, *_ = tree.ray_cast(Vector((0, -2, z)), Vector((0, 1, 0)))
        t.assertIsNotNone(hit)
        t.assertAlmostEqual(hit.y, expected_y, places=5)
    carved = topology()

    # Re-pick the original face boundary while the viewport is showing the cut.
    yield e.ctrl.leftmouse()
    t.assertEqual(topology(), carved)
    yield e.esc()
    t.assertEqual(topology(), original)
    yield e.leftmouse()
    t.assertEqual(topology(), carved)
    yield e.ret()
    t.assertNotIn('MESH_OT_carve_along_path', modal())
    t.assertEqual(topology(), carved)

    with context():
        t.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
    t.assertEqual(topology(), original)
    with context():
        t.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
    t.assertEqual(topology(), carved)
