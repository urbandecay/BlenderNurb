# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise Dimension, Construction Line, Erase, and Rotate on independent CAD sources."""

import modules.ui_test_utils as ui


def _exercise(*, solid):
    import bpy
    import re
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Vector

    events, test, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(region for region in area.regions if region.type == 'WINDOW')
    space = area.spaces.active
    scene = window.scene

    def move(x, y):
        position = location_3d_to_region_2d(region, space.region_3d, Vector((x, y, 0)))
        return events.cursor_position_set(round(position.x) + region.x,
                                          round(position.y) + region.y, move=True)

    def active_tool():
        with bpy.context.temp_override(window=window, area=area, region=region):
            return window.workspace.tools.from_space_view3d_mode(bpy.context.mode).idname

    def activate(kind):
        identifier = 'builtin.mesh_sketch_' + kind
        with bpy.context.temp_override(window=window, area=area, region=region):
            test.assertEqual(bpy.ops.wm.tool_set_by_id(name=identifier), {'FINISHED'})
        test.assertEqual(active_tool(), identifier)

    def edge_count():
        if solid:
            return window.view_layer.objects.active.data.solid_edges_count
        stats = scene.statistics(window.view_layer).replace(',', '')
        return int(re.search(r'Edges:\d+/(\d+)', stats)[1])

    def points():
        evaluated = window.view_layer.objects.active.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        try:
            return [tuple(vertex.co) for vertex in mesh.vertices]
        finally:
            evaluated.to_mesh_clear()

    for obj in tuple(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    yield events.cursor_position_set(*ui.get_area_center(area), move=True)
    yield from ui.call_menu(events, 'Add -> Solid -> Sketch' if solid else 'Add -> Curve -> Nurbs Line')
    if not solid:
        yield events.tab()
    yield events.two().numpad_7()
    space.region_3d.view_distance = 13
    space.region_3d.view_location = (0, 0, 0)
    with bpy.context.temp_override(window=window, area=area, region=region):
        test.assertEqual(bpy.ops.curve.draw_line(points='2 0 0 4 0 0'), {'FINISHED'})
        if not solid:
            # The first drawing promotes the starter curve to an independent source.
            bpy.ops.curve.select_all(action='SELECT')
            bpy.ops.curve.delete(type='VERT')
            test.assertEqual(bpy.ops.curve.draw_line(points='2 0 0 4 0 0'), {'FINISHED'})
        test.assertEqual(bpy.ops.curve.draw_line(points='-4 -2 0 -2 -2 0'), {'FINISHED'})
        bpy.ops.ed.undo_push(message='Seed native utility strokes')
    test.assertEqual(edge_count(), 2)

    activate('dimension')
    settings = scene.tool_settings
    settings.use_snap = True
    settings.snap_elements = {'VERTEX'}
    settings.use_snap_self = True
    settings.use_snap_edit = True
    yield events.cursor_position_set(*ui.get_area_center(area), move=True)
    yield move(2, 0)
    yield events.leftmouse()
    yield move(4, 0)
    yield events.rightmouse()
    yield move(3, 1)
    yield events.rightmouse()
    dimensions = list(scene['mesh_sketch_annotations'].values())
    test.assertEqual(len(dimensions), 1)
    test.assertEqual(dimensions[0]['kind'], 0)
    for name, x in [('first', 2), ('second', 4)]:
        anchor = dimensions[0][name]
        test.assertIn('native_vertex', anchor)
        test.assertAlmostEqual(anchor['position'][0], x)
    test.assertEqual(active_tool(), 'builtin.mesh_sketch_dimension')
    yield events.rightmouse()
    test.assertEqual(active_tool(), 'builtin.select_box')

    settings.use_snap = False
    activate('guide')
    yield move(3, 0)
    yield events.leftmouse()
    yield move(3, 1)
    yield events.rightmouse()
    guides = [record for record in scene['mesh_sketch_annotations'].values() if record['kind'] == 2]
    test.assertEqual(len(guides), 1)
    test.assertAlmostEqual(abs(guides[0]['direction'][0]), 1, delta=0.01)
    test.assertAlmostEqual(abs(guides[0]['offset']), 1, delta=0.05)
    test.assertEqual(edge_count(), 2)
    yield events.rightmouse()
    test.assertEqual(active_tool(), 'builtin.select_box')

    with bpy.context.temp_override(window=window, area=area, region=region):
        settings.use_snap = True
        settings.snap_elements = {'EDGE'}
        bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_line')
        line = window.workspace.tools.from_space_view3d_mode(bpy.context.mode).operator_properties(
            'curve.draw_line')
        line.use_axis_snap = False
    guide_y = guides[0]['first']['position'][1]
    for x in (-1, 1):
        yield move(x, guide_y + 0.08)
        yield events.leftmouse()
    yield events.rightmouse()
    test.assertEqual(edge_count(), 3)
    line_points = [p for p in points() if p[1] > 0.5]
    test.assertGreaterEqual(len(line_points), 2)
    test.assertTrue(all(abs(y - guide_y) < 0.01 for _, y, _ in line_points), line_points)
    yield events.rightmouse()
    yield events.ctrl.z()
    test.assertEqual(edge_count(), 2)
    window.scene.tool_settings.use_snap = False

    activate('erase')
    yield move(-3, -2)
    events.leftmouse.press()
    yield
    yield events.esc()
    events.leftmouse.release()
    yield
    test.assertEqual(edge_count(), 2)
    events.leftmouse.press()
    yield
    yield events.rightmouse()
    events.leftmouse.release()
    yield
    test.assertEqual(edge_count(), 1)
    test.assertEqual(active_tool(), 'builtin.mesh_sketch_erase')
    yield events.rightmouse()
    test.assertEqual(active_tool(), 'builtin.select_box')
    yield events.ctrl.z()
    test.assertEqual(edge_count(), 2)
    yield events.ctrl.shift.z()
    test.assertEqual(edge_count(), 1)

    activate('rotate')
    with bpy.context.temp_override(window=window, area=area, region=region):
        select_all = bpy.ops.mesh.select_all if solid else bpy.ops.curve.select_all
        select_all(action='SELECT')
        props = window.workspace.tools.from_space_view3d_mode(bpy.context.mode).operator_properties(
            'view3d.mesh_sketch_rotate')
        props.use_axis_snap = False
        props.use_angle_snap = False
    before = points()
    for confirm in (False, True):
        yield move(0, 0)
        yield events.leftmouse()
        yield move(2, 0)
        yield events.rightmouse()
        yield events.a().text('90').rightmouse()
        test.assertNotEqual(points(), before, 'Rotate updates the native preview')
        if confirm:
            yield events.rightmouse()
        else:
            yield events.esc()
            test.assertEqual(points(), before)
    test.assertEqual(active_tool(), 'builtin.mesh_sketch_rotate')
    test.assertEqual(edge_count(), 1)
    rotated = points()
    test.assertTrue(all(abs(x) < 0.06 and 1.94 <= y <= 4.06 for x, y, _ in rotated), rotated)
    yield events.rightmouse()
    test.assertEqual(active_tool(), 'builtin.select_box')


def nurbs_tools():
    yield from _exercise(solid=False)


def solid_tools():
    yield from _exercise(solid=True)
