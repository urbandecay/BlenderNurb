# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise Edit Mesh annotation, guide, erase, and compass rotation tools."""

import modules.ui_test_utils as ui


def setup_mesh(window, points, edges=(), faces=()):
    import bpy

    for obj in tuple(window.scene.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    mesh = bpy.data.meshes.new("Sketch Test")
    mesh.from_pydata(points, edges, faces)
    obj = bpy.data.objects.new("Sketch Test", mesh)
    window.scene.collection.objects.link(obj)
    window.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_mode(type='VERT')
    window.scene.tool_settings.use_snap = False
    return obj


def screen_coordinates(events, region, space):
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Quaternion, Vector

    space.region_3d.view_rotation = Quaternion((1, 0, 0, 0))
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_location = (0, 0, 0)
    space.region_3d.view_distance = 14

    def move(x, y):
        point = location_3d_to_region_2d(region, space.region_3d, Vector((x, y, 0)))
        return events.cursor_position_set(round(point.x) + region.x,
                                          round(point.y) + region.y, move=True)

    return move


def dimensions_and_guides():
    import bmesh
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    def tool(kind):
        with bpy.context.temp_override(window=window, area=area, region=region):
            bpy.ops.wm.tool_set_by_id(name='builtin.mesh_sketch_' + kind)
        active = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
        t.assertEqual(active.idname, 'builtin.mesh_sketch_' + kind)
        return active.operator_properties("view3d.mesh_sketch_" + kind)

    def records():
        data = window.scene.get("mesh_sketch_annotations")
        return [] if data is None else list(data.values())

    with bpy.context.temp_override(window=window, area=area, region=region):
        obj = setup_mesh(window, ((-2, -1, 0), (2, -1, 0), (2, 1, 0), (-2, 1, 0)),
                         faces=((0, 1, 2, 3),))
        window.scene.tool_settings.use_snap = True
        window.scene.tool_settings.snap_elements = {'VERTEX'}
        bpy.ops.ed.undo_push(message="Before dimensions")
    dim = tool("dimension")
    dim.mode = 'LINEAR'
    move = screen_coordinates(e, region, space)
    yield move(-2, -1)
    yield move(-2, -1)
    yield e.leftmouse()
    yield move(2, -1)
    yield e.leftmouse()
    yield move(0, -2)
    t.assertFalse(records())
    yield e.leftmouse()
    linear, = records()
    t.assertEqual(linear["kind"], 0)
    t.assertAlmostEqual(abs(linear["offset"]), 1, delta=0.06)
    t.assertEqual(linear["first"]["object"], obj)
    t.assertEqual(list(linear["first"]["indices"]), [0])
    t.assertEqual(list(linear["second"]["indices"]), [1])
    t.assertGreater(linear["first"]["vertex_ids"][0], 0)
    t.assertEqual(len(window.scene.objects), 1)

    yield e.ctrl.z()
    t.assertFalse(records())
    yield e.ctrl.shift.z()
    t.assertEqual(len(records()), 1)

    dim = tool("dimension")
    dim.mode = 'ANGULAR'
    yield move(-2, -1)
    yield e.leftmouse()
    yield move(2, -1)
    yield e.leftmouse()
    yield move(-2, 1)
    yield e.leftmouse()
    angular = records()[1]
    t.assertEqual(angular["kind"], 1)
    t.assertAlmostEqual(angular["offset"], 2, delta=0.06)
    t.assertEqual(list(angular["third"]["indices"]), [3])

    tool("guide")
    yield move(0, -1)
    yield e.leftmouse()
    yield move(0, -2.5)
    yield e.rightmouse()
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                  'builtin.mesh_sketch_guide')
    yield e.rightmouse()
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                  'builtin.select_box')
    guide = records()[2]
    t.assertEqual(guide["kind"], 2)
    t.assertAlmostEqual(guide["first"]["position"][1], -2.5, delta=0.06)
    t.assertAlmostEqual(abs(guide["direction"][0]), 1, places=5)
    t.assertEqual(len(bmesh.from_edit_mesh(window.view_layer.objects.active.data).edges), 4)

    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_line')
        active = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
        active.operator_properties("curve.draw_line").use_axis_snap = False
        window.scene.tool_settings.use_snap = True
        window.scene.tool_settings.snap_elements = {'VERTEX', 'EDGE'}
    yield move(-1, -2.43)
    yield e.leftmouse()
    yield move(1, -2.43)
    yield e.leftmouse()
    yield e.ret()
    bm = bmesh.from_edit_mesh(window.view_layer.objects.active.data)
    drawn = [v for v in bm.verts if v.co.y < -2]
    t.assertEqual(len(drawn), 2)
    for vert in drawn:
        t.assertAlmostEqual(vert.co.y, guide["first"]["position"][1], places=4)

    tool("guide")
    yield move(2, -2.5)
    yield e.alt.leftmouse()
    t.assertTrue(records()[2]["selected"])
    yield e.delete()
    t.assertEqual([record["kind"] for record in records()], [0, 1])
    yield e.ctrl.z()
    t.assertEqual(len(records()), 3)

    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.wm.tool_set_by_id(name='builtin.select_box')
        bpy.ops.mesh.select_all(action='DESELECT')
        bm = bmesh.from_edit_mesh(window.view_layer.objects.active.data)
        vertex = min(bm.verts, key=lambda v: abs(v.co.x + 2) + abs(v.co.y - 1))
        vertex.select_set(True)
        bmesh.update_edit_mesh(window.view_layer.objects.active.data)
        window.scene.tool_settings.snap_elements = {'EDGE'}
    yield move(-2, 1)
    yield e.g()
    yield move(3, -2.43)
    yield e.leftmouse()
    moved, = [v for v in bm.verts if v.select]
    t.assertAlmostEqual(moved.co.y, records()[2]["first"]["position"][1], places=4)
    yield e.ctrl.z()

    tool("guide")
    yield move(2, 0)
    yield e.leftmouse()
    yield move(3.5, 0)
    yield e.leftmouse()
    vertical = records()[3]
    t.assertAlmostEqual(vertical["first"]["position"][0], 3.5, delta=0.06)
    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_line')
        window.scene.tool_settings.snap_elements = {'VERTEX', 'EDGE'}
    yield move(3.44, -2.43)
    yield e.leftmouse()
    yield move(3.44, 0.75)
    yield e.leftmouse()
    yield e.ret()
    new_vertex = max(bmesh.from_edit_mesh(window.view_layer.objects.active.data).verts,
                     key=lambda vert: vert.co.x - vert.co.y)
    t.assertAlmostEqual(new_vertex.co.x, vertical["first"]["position"][0], places=4)
    t.assertAlmostEqual(new_vertex.co.y, records()[2]["first"]["position"][1], places=4)


def erase_and_rotate():
    import bmesh
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    def select_tool(kind):
        with bpy.context.temp_override(window=window, area=area, region=region):
            bpy.ops.wm.tool_set_by_id(name='builtin.mesh_sketch_' + kind)
        active = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
        t.assertEqual(active.idname, 'builtin.mesh_sketch_' + kind)

    def mesh():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    with bpy.context.temp_override(window=window, area=area, region=region):
        setup_mesh(window, ((-2, -1, 0), (-2, 1, 0), (0, -1, 0), (0, 1, 0),
                            (1, 0, 0), (2, 0, 0)), edges=((0, 1), (2, 3), (4, 5)))
        bpy.ops.mesh.select_all(action='DESELECT')
        bpy.ops.ed.undo_push(message="Before erase")
    select_tool("erase")
    move = screen_coordinates(e, region, space)
    yield move(-2, 0)
    yield move(-2, 0)
    e.leftmouse.press()
    yield
    yield move(0, 0)
    t.assertEqual(len(mesh().edges), 3)
    yield e.esc()
    e.leftmouse.release()
    yield
    t.assertEqual(len(mesh().edges), 3)

    yield move(-2, 0)
    e.leftmouse.press()
    yield
    yield move(0, 0)
    yield e.rightmouse()
    t.assertEqual(len(mesh().edges), 1)
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                  'builtin.mesh_sketch_erase')
    e.leftmouse.release()
    yield
    yield e.rightmouse()
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                  'builtin.select_box')
    yield e.ctrl.z()
    t.assertEqual(len(mesh().edges), 3)
    yield e.ctrl.shift.z()
    t.assertEqual(len(mesh().edges), 1)

    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.mesh.select_all(action='SELECT')
        bpy.ops.ed.undo_push(message="Before rotate")
    select_tool("rotate")
    yield move(0, 0)
    yield e.leftmouse()
    yield move(1, 0)
    yield e.leftmouse()
    yield move(0, 1)
    t.assertTrue(all(abs(v.co.x) < 1e-4 for v in mesh().verts))
    yield e.esc()
    t.assertEqual(sorted(round(v.co.x, 4) for v in mesh().verts), [1, 2])

    select_tool("rotate")
    yield move(0, 0)
    yield e.leftmouse()
    yield move(1, 0)
    yield e.leftmouse()
    yield move(0, 1)
    yield e.rightmouse()
    t.assertEqual(sorted(round(v.co.y, 4) for v in mesh().verts), [1, 2])
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                  'builtin.mesh_sketch_rotate')
    yield e.rightmouse()
    t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                  'builtin.select_box')
    yield e.ctrl.z()
    t.assertEqual(sorted(round(v.co.x, 4) for v in mesh().verts), [1, 2])
    yield e.ctrl.shift.z()
    t.assertEqual(sorted(round(v.co.y, 4) for v in mesh().verts), [1, 2])


def dimension_first_snap_and_exit():
    import bpy
    import gpu
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Vector

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    with bpy.context.temp_override(window=window, area=area, region=region):
        setup_mesh(window, ((-2, 0, 0), (2, 0, 0)), edges=((0, 1),))
        bpy.ops.mesh.select_all(action='DESELECT')
        window.scene.tool_settings.use_snap = True
        window.scene.tool_settings.snap_elements = {'VERTEX'}

    move = screen_coordinates(e, region, space)
    space.overlay.show_cursor = False
    space.overlay.show_ortho_grid = False
    space.overlay.show_axis_x = False
    space.overlay.show_axis_y = False

    def active_tool():
        return window.workspace.tools.from_space_view3d_mode('EDIT_MESH')

    def dimension_tool(mode):
        with bpy.context.temp_override(window=window, area=area, region=region):
            bpy.ops.wm.tool_set_by_id(name='builtin.mesh_sketch_dimension')
        t.assertEqual(active_tool().idname, 'builtin.mesh_sketch_dimension')
        active_tool().operator_properties("view3d.mesh_sketch_dimension").mode = mode

    def check_snap_marker(x):
        point = location_3d_to_region_2d(region, space.region_3d, Vector((x, 0, 0)))
        samples = []

        def sample():
            if bpy.context.region != region or samples:
                return
            framebuffer = gpu.state.active_framebuffer_get()
            vx, vy, _, _ = gpu.state.viewport_get()
            pixels = framebuffer.read_color(vx + round(point.x) - 8, vy + round(point.y) - 8,
                                            17, 17, 4, 0, 'UBYTE')
            samples.append([y - 8 for y, row in enumerate(pixels.to_list())
                            for r, g, b, _ in row if r >= 160 and g >= 100 and r - b >= 100])

        handle = bpy.types.SpaceView3D.draw_handler_add(sample, (), 'WINDOW', 'POST_PIXEL')
        try:
            area.tag_redraw()
            yield from ui.idle_until(lambda: bool(samples))
        finally:
            bpy.types.SpaceView3D.draw_handler_remove(handle, 'WINDOW')
        t.assertTrue(samples, "Viewport was not sampled")
        gold = samples[0]
        t.assertGreaterEqual(len(gold), 8, "Expected a gold marker at the snap target")
        t.assertAlmostEqual(sum(gold) / len(gold), 0, delta=1.5)

    for mode in ('LINEAR', 'ANGULAR'):
        dimension_tool(mode)
        # Hover off the edge so the marker must appear on the vertex instead of under the mouse.
        yield move(-2, 0.12)
        yield move(-2, 0.12)
        yield from check_snap_marker(-2)
        yield e.leftmouse()
        yield move(2, 0.12)
        yield from check_snap_marker(2)
        yield e.esc()
        t.assertEqual(active_tool().idname, 'builtin.mesh_sketch_dimension')
        yield e.esc()
        t.assertEqual(active_tool().idname, 'builtin.select_box')

    dimension_tool('LINEAR')
    yield e.rightmouse()
    t.assertEqual(active_tool().idname, 'builtin.select_box')

    dimension_tool('ANGULAR')
    yield move(-2, 0.12)
    yield e.leftmouse()
    yield move(2, 0.12)
    yield e.rightmouse()
    t.assertEqual(active_tool().idname, 'builtin.mesh_sketch_dimension')
    t.assertIsNone(window.scene.get("mesh_sketch_annotations"))
    yield move(-2, 1)
    yield e.rightmouse()
    t.assertEqual(active_tool().idname, 'builtin.mesh_sketch_dimension')
    record, = window.scene["mesh_sketch_annotations"].values()
    t.assertEqual(record["kind"], 1)
    yield e.rightmouse()
    t.assertEqual(active_tool().idname, 'builtin.select_box')
    t.assertEqual(len(window.scene["mesh_sketch_annotations"]), 1)


def dimension_respects_snap_settings():
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    with bpy.context.temp_override(window=window, area=area, region=region):
        setup_mesh(window, ((-2, 0, 0), (2, 0, 0)), edges=((0, 1),))
        bpy.ops.mesh.select_all(action='DESELECT')
        bpy.ops.wm.tool_set_by_id(name='builtin.mesh_sketch_dimension')
    settings = window.scene.tool_settings
    move = screen_coordinates(e, region, space)
    yield move(0, 1)
    yield move(0, 1)

    cases = (
        # Magnet, target type, include active, Ctrl, cursor X, expected vertex indices.
        (True, 'VERTEX', True, False, 2, ([0], [1])),
        (True, 'VERTEX', True, False, 1, ([], [])),
        (True, 'EDGE', True, False, 1, ([0, 1], [0, 1])),
        (False, 'VERTEX', True, False, 2, ([], [])),
        (True, 'VERTEX', False, False, 2, ([], [])),
        (False, 'VERTEX', True, True, 2, ([0], [1])),
    )
    for use_snap, target, include_active, ctrl, x, expected in cases:
        settings.use_snap = use_snap
        settings.snap_elements = {target}
        settings.use_snap_self = include_active
        click = e.ctrl.leftmouse if ctrl else e.leftmouse
        yield move(-x, 0.12)
        yield click()
        yield move(x, 0.12)
        yield click()
        yield move(0, -1)
        yield e.leftmouse()

        record = list(window.scene["mesh_sketch_annotations"].values())[-1]
        for name, indices in zip(("first", "second"), expected):
            point = record[name]
            t.assertEqual(list(point.get("indices", ())), indices, (use_snap, target, name))
            t.assertAlmostEqual(point["position"][1], 0 if indices else 0.12, delta=0.025)


def mesh_sketch_tool_exit():
    import bmesh
    import bpy

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active
    points = ((-2, -1, 0), (2, -1, 0), (2, 1, 0), (-2, 1, 0))
    with bpy.context.temp_override(window=window, area=area, region=region):
        obj = setup_mesh(window, points, faces=((0, 1, 2, 3),))
        bpy.ops.mesh.select_all(action='SELECT')

    move = screen_coordinates(e, region, space)
    yield move(0, -1)
    yield move(0, -1)

    def check_tool(name):
        active = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
        t.assertEqual(active.idname, name)

    def select_tool(name):
        with bpy.context.temp_override(window=window, area=area, region=region):
            bpy.ops.wm.tool_set_by_id(name=name)
        check_tool(name)

    drawing = ('line', 'arc', 'circle', 'ellipse', 'polygon', 'rectangle')
    utilities = ('erase', 'dimension', 'rotate', 'guide')
    for kind in (*drawing, *utilities):
        name = ('builtin.nurbs_draw_' if kind in drawing else 'builtin.mesh_sketch_') + kind

        select_tool(name)
        yield move(0, -1)
        if kind == 'erase':
            e.leftmouse.press()
            yield
        else:
            yield e.leftmouse()
        yield move(1, 0.25)
        yield e.esc()
        check_tool(name)
        yield e.esc()
        check_tool('builtin.select_box')

        if kind == 'erase':
            e.leftmouse.release()
            yield

        bm = bmesh.from_edit_mesh(obj.data)
        t.assertEqual((len(bm.verts), len(bm.edges), len(bm.faces)), (4, 4, 1), kind)
        t.assertEqual(sorted(tuple(v.co) for v in bm.verts), sorted(points), kind)
        t.assertIsNone(window.scene.get("mesh_sketch_annotations"), kind)

        select_tool(name)
        yield e.rightmouse()
        check_tool('builtin.select_box')

    select_tool('builtin.nurbs_draw_line')
    yield move(-3, 0)
    yield e.leftmouse()
    yield move(-4, 0)
    yield e.leftmouse()
    select_tool('builtin.nurbs_draw_polygon')
    yield move(3.5, 0)
    yield e.leftmouse()
    yield move(4.25, 0)
    yield e.rightmouse()
    check_tool('builtin.nurbs_draw_polygon')
    bm = bmesh.from_edit_mesh(obj.data)
    t.assertEqual((len(bm.verts), len(bm.edges)), (10, 10))
    t.assertFalse(any(v.co.x < -2 for v in bm.verts))
