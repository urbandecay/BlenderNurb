# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise the Solid-style sketch toolbar on ordinary editable meshes."""

import modules.ui_test_utils as ui


# The optional radCAD run exercises the same points through the original addon's modal
# operators. It takes a path to the radCAD package directory in RADCAD_REFERENCE_DIR.
_CASES = (
    ('line', None, 'line_polyline', ((-2, -1), (0, -1), (1, 1)), 2),
    ('arc', 'CENTER', 'arc_overlay_preview', ((0, 0), (2, 0), (0, 2)), 32),
    ('arc', 'ENDPOINTS', 'arc_2pt', ((-2, 0), (2, 0), (0, -2)), 32),
    ('arc', 'THREE_POINTS', 'arc_3pt', ((-2, 0), (2, 0), (0, 2)), 32),
    ('circle', 'CENTER', 'circle_1pt', ((0, 0), (2, 0)), 32),
    ('circle', 'DIAMETER', 'circle_2pt', ((-2, 0), (2, 0)), 32),
    ('circle', 'THREE_POINTS', 'circle_3pt', ((-2, 0), (2, 0), (0, 2)), 32),
    ('circle', 'TAN_TAN', 'radcad_circle_tan_tan', ((0, 0.5), (0.5, 0.5)), 32),
    ('circle', 'TAN_TAN_TAN', 'radcad_circle_tan_tan_tan', ((0, 0), (0.5, 0)), 32),
    ('ellipse', 'RADIUS', 'ellipse_radius', ((0, 0), (2, 0), (0, 1)), 32),
    ('ellipse', 'FOCI', 'ellipse_foci', ((-1, 0), (1, 0), (0, 2)), 32),
    ('ellipse', 'ENDPOINTS', 'ellipse_endpoints', ((-2, 0), (2, 0), (0, 1)), 32),
    ('ellipse', 'CORNERS', 'ellipse_corners', ((-2, -1), (2, 1)), 32),
    ('polygon', 'CENTER_CORNER', 'polygon_cen_cor', ((0, 0), (2, 0)), 6),
    ('polygon', 'CENTER_TANGENT', 'polygon_cen_tan', ((0, 0), (2, 0)), 6),
    ('polygon', 'CORNER_CORNER', 'polygon_cor_cor', ((0, 0), (2, 0)), 6),
    ('polygon', 'EDGE', 'polygon_edge', ((0, 0), (2, 0)), 7),
    ('rectangle', 'CENTER_CORNER', 'rectangle_cen_cor', ((0, 0), (2, 1)), 4),
    ('rectangle', 'CORNER_CORNER', 'rectangle_cor_cor', ((-2, -1), (2, 1)), 4),
    ('rectangle', 'THREE_POINTS', 'rectangle_3_points', ((-2, -1), (2, -1), (2, 1)), 4),
)


def construction_modes():
    import bmesh
    import bpy
    import json
    import math
    import os
    from pathlib import Path
    import sys
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Quaternion, Vector

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active
    reference_dir = os.getenv("RADCAD_REFERENCE_DIR")
    reference_file = os.getenv("MESH_SKETCH_REFERENCE")
    reference = json.loads(Path(reference_file).read_text(encoding="utf-8")) if reference_file else {}
    if reference_dir:
        import addon_utils
        addon = Path(reference_dir)
        sys.path.insert(0, str(addon.parent))
        t.assertIsNotNone(addon_utils.enable(addon.name, default_set=True))
        if not hasattr(bpy.types.Scene, "arc_segments"):
            bpy.types.Scene.arc_segments = bpy.props.IntProperty(default=32)
        from radCAD.modal_state import state

    for obj in tuple(window.scene.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    window.scene.tool_settings.use_snap = False

    def mesh():
        return bmesh.from_edit_mesh(window.view_layer.objects.active.data)

    def screen(x, y):
        point = location_3d_to_region_2d(region, space.region_3d, Vector((x, y, 0)))
        return round(point.x) + region.x, round(point.y) + region.y

    results = {}
    for kind, mode, original, clicks, segments in _CASES:
        tangent = mode in {'TAN_TAN', 'TAN_TAN_TAN'}
        # Separated finite lines, with intersections outside their endpoints.
        sources = (
            ((-4, -2), (4, -2), (-4, 2), (4, 2)) if mode == 'TAN_TAN' else
            ((-4, -2), (4, -2), (-3.9, -1.9), (-0.1, 4), (3.9, -1.9), (0.1, 4))
            if tangent else ()
        )
        source_edges = [(i, i + 1) for i in range(0, len(sources), 2)]
        with bpy.context.temp_override(window=window, area=area, region=region):
            if bpy.context.edit_object:
                previous = bpy.context.edit_object
                bpy.ops.object.mode_set(mode='OBJECT')
                bpy.data.objects.remove(previous, do_unlink=True)
            data = bpy.data.meshes.new("Sketch Test")
            data.from_pydata([(x, y, 0) for x, y in sources], source_edges, [])
            obj = bpy.data.objects.new("Sketch Test", data)
            window.scene.collection.objects.link(obj)
            window.view_layer.objects.active = obj
            obj.select_set(True)
            bpy.ops.object.mode_set(mode='EDIT')
            bpy.ops.mesh.select_mode(type='VERT')
            if tangent:
                bpy.ops.mesh.select_all(action='SELECT')
            bpy.ops.ed.undo_push(message="Before sketch construction")
            t.assertFalse(data.is_solid_model)
            if reference_dir:
                state["auto_weld"] = False
                window.scene.arc_segments = segments
            else:
                bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_' + kind)
                tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
                t.assertEqual(tool.idname, 'builtin.nurbs_draw_' + kind)
                props = tool.operator_properties('curve.draw_' + kind)
                if kind == 'line':
                    bpy.ops.view3d.mesh_sketch_preferences(auto_weld=False)
                props.use_axis_snap = False
                if mode:
                    props.mode = mode
                if kind not in {'line', 'rectangle'}:
                    props.preview_points = segments

        space.region_3d.view_rotation = Quaternion((1, 0, 0, 0))
        space.region_3d.view_perspective = 'ORTHO'
        space.region_3d.view_location = (0, 0, 0)
        space.region_3d.view_distance = 14
        yield e.cursor_position_set(*screen(0, 0), move=True)
        if reference_dir:
            with bpy.context.temp_override(window=window, area=area, region=region):
                t.assertEqual(getattr(bpy.ops.view3d, original)('INVOKE_DEFAULT'), {'RUNNING_MODAL'})
        if tangent:
            yield e.cursor_position_set(*screen(*clicks[0]), move=True)
            if not reference_dir:
                yield e.leftmouse()
            clicks = clicks[1:]
        for point in clicks[:-1]:
            yield e.cursor_position_set(*screen(*point), move=True)
            yield e.leftmouse()
        yield e.cursor_position_set(*screen(*clicks[-1]), move=True)
        t.assertEqual(len(mesh().verts), len(sources), (kind, mode, 'preview'))
        if reference_dir or kind == 'line':
            yield e.leftmouse()
        else:
            yield e.rightmouse()
        if kind == 'line':
            yield e.ret()

        bm = mesh()
        bm.verts.index_update()
        added = [v for v in bm.verts if v.index >= len(sources)]
        before = len(sources), len(source_edges)
        closed = kind not in {'arc', 'line'}
        # The addon's Foci operator emits a duplicated closing point with Auto Weld off.
        duplicate_foci_seam = reference_dir and mode == 'FOCI'
        expected_vertices = segments + (not closed or bool(duplicate_foci_seam))
        t.assertEqual(len(added), expected_vertices, (kind, mode))
        t.assertEqual(len(bm.edges), before[1] + segments, (kind, mode))
        t.assertEqual(len(bm.faces), 0)
        t.assertTrue(all(abs(v.co.z) < 1e-5 for v in added))
        t.assertFalse(any(v.select for v in bm.verts))
        degrees = sorted(len(v.link_edges) for v in added)
        expected_endpoints = 2 if not closed or duplicate_foci_seam else 0
        t.assertEqual(degrees, [1] * expected_endpoints + [2] * (len(added) - expected_endpoints))
        points = [tuple(v.co[:2]) for v in added]
        results[original] = points
        if original in reference:
            # Compare the sampled positions independently of cyclic start and winding.
            expected = reference[original]
            for a, b in ((points, expected), (expected, points)):
                for point in a:
                    t.assertLess(min(math.dist(point, other) for other in b), 0.002, (kind, mode))
        if kind == 'circle' and not tangent:
            for x, y in points:
                t.assertAlmostEqual(math.hypot(x, y), 2, delta=0.07)
        if kind == 'rectangle':
            for x, y in points:
                t.assertAlmostEqual(abs(x), 2, delta=0.07)
                t.assertAlmostEqual(abs(y), 1, delta=0.07)
        if not reference_dir:
            tool_id = 'builtin.nurbs_draw_' + kind
            t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                          tool_id, (kind, mode, 'after completing the drawing'))
            if kind == 'line':
                for point in ((-1, 3), (1, 3)):
                    yield e.cursor_position_set(*screen(*point), move=True)
                    yield e.leftmouse()
                yield e.rightmouse()
                bm = mesh()
                t.assertEqual((len(bm.verts), len(bm.edges)), (expected_vertices + 2, segments + 1))
                second = [v for v in bm.verts if v.co.y > 2.5]
                t.assertEqual(len(second), 2)
                t.assertEqual(len(second[0].link_edges), 1)
                t.assertIn(second[1], second[0].link_edges[0].verts)
                t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                              tool_id)
            yield e.rightmouse()
            t.assertEqual(window.workspace.tools.from_space_view3d_mode('EDIT_MESH').idname,
                          'builtin.select_box', (kind, mode, 'right-click while idle'))
            if kind == 'line':
                t.assertEqual((len(mesh().verts), len(mesh().edges)), (expected_vertices + 2, segments + 1))
                yield e.ctrl.z()
                t.assertEqual((len(mesh().verts), len(mesh().edges)), (expected_vertices, segments))
            yield e.ctrl.z()
            t.assertEqual((len(mesh().verts), len(mesh().edges)), before, (kind, mode, 'undo'))
            yield e.ctrl.shift.z()
            t.assertEqual((len(mesh().verts), len(mesh().edges)),
                          (before[0] + expected_vertices, before[1] + segments), (kind, mode, 'redo'))
        print("MESH_SKETCH_MODE_PASS", kind, mode, flush=True)

    if output := os.getenv("MESH_SKETCH_RESULTS"):
        Path(output).write_text(json.dumps(results), encoding="utf-8")


def mesh_weld_and_cancel():
    import bmesh
    import bpy
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Quaternion, Vector

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    for obj in tuple(window.scene.objects):
        bpy.data.objects.remove(obj, do_unlink=True)

    def setup(points, edges=(), faces=()):
        if bpy.context.edit_object:
            bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.object.select_all(action='DESELECT')
        data = bpy.data.meshes.new("Sketch Target")
        data.from_pydata(points, edges, faces)
        obj = bpy.data.objects.new("Sketch Target", data)
        window.scene.collection.objects.link(obj)
        window.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='VERT')
        return obj

    with bpy.context.temp_override(window=window, area=area, region=region):
        obj = setup(((-1, 0, 0), (1, 0, 0)), ((0, 1),))
        t.assertEqual(bpy.ops.curve.draw_line(points='0 -1 0 0 1 0', mesh_weld=True), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        t.assertEqual((len(bm.verts), len(bm.edges)), (5, 4))
        crossing = min(bm.verts, key=lambda v: v.co.length)
        t.assertLess(crossing.co.length, 1e-5)
        t.assertEqual(len(crossing.link_edges), 4)

        plane = ((-2, -2, 0), (2, -2, 0), (2, 2, 0), (-2, 2, 0))
        obj = setup(plane, faces=((0, 1, 2, 3),))
        t.assertEqual(bpy.ops.curve.draw_line(points='-2 0 0 2 0 0', mesh_weld=True,
                                             mesh_split_faces=True), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        t.assertEqual((len(bm.verts), len(bm.edges), len(bm.faces)), (6, 7, 2))

        obj = setup(plane, faces=((0, 1, 2, 3),))
        t.assertEqual(bpy.ops.curve.draw_circle(points='0 0 0 1 0 0', preview_points=8,
                                               mesh_weld=True, mesh_split_faces=True), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        t.assertGreater(len(bm.faces), 1)
        ring = [edge for edge in bm.edges if all(v.co.length < 1.1 for v in edge.verts)]
        t.assertEqual(len(ring), 8)
        t.assertTrue(all(edge.is_manifold for edge in ring))

        obj = setup(())
        obj.scale = (2, 3, 1)
        window.view_layer.update()
        t.assertEqual(bpy.ops.curve.draw_circle(points='0 0 0 1 0 0', preview_points=8), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        t.assertEqual(len(bm.verts), 8)
        for v in bm.verts:
            t.assertAlmostEqual((obj.matrix_world @ v.co).length, 2, delta=1e-5)
        bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_arc')
        tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
        tool.operator_properties('curve.draw_arc').mode = 'CENTER'

    space.region_3d.view_rotation = Quaternion((1, 0, 0, 0))
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_location = (0, 0, 0)
    space.region_3d.view_distance = 14
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    for world in ((0, 0, 0), (3, 0, 0)):
        screen = location_3d_to_region_2d(region, space.region_3d, Vector(world))
        yield e.cursor_position_set(round(screen.x) + region.x, round(screen.y) + region.y, move=True)
        yield e.leftmouse()
    yield e.esc()
    bm = bmesh.from_edit_mesh(window.view_layer.objects.active.data)
    t.assertEqual((len(bm.verts), len(bm.edges)), (8, 8))
    t.assertFalse(any(v.select for v in bm.verts))


def mesh_tangent_contacts():
    import bmesh
    import bpy
    import os
    from pathlib import Path
    import sys
    from mathutils import Quaternion

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active
    reference_dir = os.getenv("RADCAD_REFERENCE_DIR")
    if reference_dir:
        import addon_utils
        addon = Path(reference_dir)
        sys.path.insert(0, str(addon.parent))
        t.assertIsNotNone(addon_utils.enable(addon.name, default_set=True))
        if not hasattr(bpy.types.Scene, "arc_segments"):
            bpy.types.Scene.arc_segments = bpy.props.IntProperty(default=32)
        from radCAD.modal_state import state

    for obj in tuple(window.scene.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    points = ((-4, -2, 0), (4, -2, 0), (-3.9, -1.9, 0),
              (-0.1, 4, 0), (3.9, -1.9, 0), (0.1, 4, 0))
    with bpy.context.temp_override(window=window, area=area, region=region):
        data = bpy.data.meshes.new("Tangent Sources")
        data.from_pydata(points, ((0, 1), (2, 3), (4, 5)), ())
        obj = bpy.data.objects.new("Tangent Sources", data)
        window.scene.collection.objects.link(obj)
        window.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='SELECT')
        window.scene.tool_settings.use_snap = False
        bpy.ops.ed.undo_push(message="Before tangent contacts")
        if reference_dir:
            state["auto_weld"] = False
            state["make_points_tangent"] = True
            window.scene.arc_segments = 17
        else:
            bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_circle')
            tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
            props = tool.operator_properties('curve.draw_circle')
            props.mode = 'TAN_TAN_TAN'
            props.preview_points = 17
            props.anchor_tangent_markers = False
            bpy.ops.view3d.mesh_sketch_preferences(auto_weld=False)
    space.region_3d.view_rotation = Quaternion((1, 0, 0, 0))
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_location = (0, 0, 0)
    space.region_3d.view_distance = 14
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    if reference_dir:
        with bpy.context.temp_override(window=window, area=area, region=region):
            t.assertEqual(bpy.ops.view3d.radcad_circle_tan_tan_tan('INVOKE_DEFAULT'), {'RUNNING_MODAL'})
        yield e.cursor_position_set(region.x + region.width // 2 + 1, region.y + region.height // 2, move=True)
    else:
        yield e.leftmouse()
        yield e.t()
    yield e.leftmouse()
    bm = bmesh.from_edit_mesh(window.view_layer.objects.active.data)
    # Three source edges acquire a contact each and the circle retains the requested 17 segments.
    t.assertEqual((len(bm.verts), len(bm.edges)), (26, 23))
    pairs = [(a, b) for i, a in enumerate(bm.verts) for j, b in enumerate(bm.verts)
             if i < j and (a.co - b.co).length < 1e-4]
    t.assertEqual(len(pairs), 3)
    t.assertTrue(all(len(a.link_edges) == 2 and len(b.link_edges) == 2 for a, b in pairs))


def mesh_preferences():
    import bpy
    import bmesh
    import json
    from pathlib import Path

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    yield e.cursor_position_set(*ui.get_area_center(area), move=True)
    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_line')
        t.assertEqual(bpy.ops.view3d.mesh_sketch_preferences(
            auto_weld=False, snap_strength=9, decimal_precision=5, axis_colors=False), {'FINISHED'})

        bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_arc')
        t.assertEqual(bpy.ops.view3d.mesh_sketch_preferences(
            tool_index=1, mode_index=0, compass_size=180, show_compass=False), {'FINISHED'})
        t.assertEqual(bpy.ops.view3d.mesh_sketch_preferences(
            tool_index=1, mode_index=1, snap_marker_size=11, axis_colors=True), {'FINISHED'})

        # Both drawings inherit the same weld preference, with one construction setting
        # saved for each Arc mode.
        t.assertEqual(bpy.ops.curve.draw_line(points='5 0 0 7 0 0'), {'FINISHED'})
        t.assertEqual(bpy.ops.curve.draw_line(points='6 -1 0 6 1 0'), {'FINISHED'})
        bm = bmesh.from_edit_mesh(bpy.context.edit_object.data)
        t.assertEqual((len(bm.verts), len(bm.edges)), (12, 14))
        prefs_file = Path(bpy.utils.user_resource('CONFIG')) / "mesh_sketch_preferences.json"
        saved = json.loads(prefs_file.read_text())
        t.assertFalse(saved["global"]["auto_weld"])
        t.assertEqual(saved["global"]["snap_strength"], 9)
        t.assertEqual(saved["global"]["decimal_precision"], 5)
        t.assertFalse(saved["line"]["0"]["axis_colors"])
        t.assertEqual(saved["arc"]["0"]["compass_size"], 180)
        t.assertFalse(saved["arc"]["0"]["show_compass"])
        t.assertEqual(saved["arc"]["1"]["snap_marker_size"], 11)
        t.assertTrue(saved["arc"]["1"]["axis_colors"])

        tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
        tool.operator_properties('curve.draw_arc').mode = 'ENDPOINTS'
        t.assertEqual(bpy.ops.view3d.mesh_sketch_preferences('INVOKE_DEFAULT'), {'RUNNING_MODAL'})
    yield e.esc()
    t.assertEqual(json.loads(prefs_file.read_text()), saved)


def ellipse_radius_preview_endpoints():
    """The radius placement stage shows both ends of the full diameter and its center."""
    import bmesh
    import bpy
    import gpu
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Quaternion, Vector

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active

    with bpy.context.temp_override(window=window, area=area, region=region):
        for obj in tuple(window.scene.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        mesh = bpy.data.meshes.new("Ellipse Preview")
        obj = bpy.data.objects.new("Ellipse Preview", mesh)
        window.scene.collection.objects.link(obj)
        window.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.wm.tool_set_by_id(name='builtin.nurbs_draw_ellipse')
        tool = window.workspace.tools.from_space_view3d_mode('EDIT_MESH')
        props = tool.operator_properties('curve.draw_ellipse')
        props.mode = 'RADIUS'
        props.preview_points = 9
        props.use_axis_snap = False
        bpy.ops.view3d.mesh_sketch_preferences(show_hotkeys=False, axis_brightness=1,
                                               tool_index=3, mode_index=0, axis_colors=True,
                                               show_measurements=False)
        window.scene.tool_settings.use_snap = False

    space.region_3d.view_rotation = Quaternion((1, 0, 0, 0))
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_location = (0, 0, 0)
    space.region_3d.view_distance = 14
    space.shading.background_type = 'VIEWPORT'
    space.shading.background_color = (0.2, 0.2, 0.2)
    space.overlay.show_ortho_grid = False
    space.overlay.show_axis_x = False
    space.overlay.show_axis_y = False
    space.overlay.show_cursor = False

    def screen(x, y):
        point = location_3d_to_region_2d(region, space.region_3d, Vector((x, y, 0)))
        return round(point.x), round(point.y)

    def move(x, y):
        sx, sy = screen(x, y)
        return e.cursor_position_set(region.x + sx, region.y + sy, move=True)

    # Let the orthographic projection update before placing the center.
    yield move(0, 0)
    yield move(0, 0)
    yield e.leftmouse()
    yield move(0, 2)
    # Sample the viewport at the markers and at an unmarked spot on the diameter.
    measured = []
    locations = [screen(0, y) for y in (-2, 0, 2, 1)]

    def sample():
        if bpy.context.region != region or measured:
            return
        framebuffer = gpu.state.active_framebuffer_get()
        vx, vy, _, _ = gpu.state.viewport_get()
        for x, y in locations:
            pixels = framebuffer.read_color(vx + x - 3, vy + y - 3, 7, 7, 4, 0, 'UBYTE')
            rgb = [pixel[:3] for row in pixels.to_list() for pixel in row]
            dark = sum(max(pixel) <= 40 for pixel in rgb)
            green = sum(g > max(r, b) + 25 for r, g, b in rgb)
            measured.append((dark, green))

    handler = bpy.types.SpaceView3D.draw_handler_add(sample, (), 'WINDOW', 'POST_PIXEL')
    try:
        area.tag_redraw()
        yield from ui.idle_until(lambda: len(measured) == 4)
    finally:
        bpy.types.SpaceView3D.draw_handler_remove(handler, 'WINDOW')
    t.assertEqual(len(measured), 4, "Viewport preview was not sampled")
    for label, (dark, _) in zip(('opposite endpoint', 'center', 'radius endpoint'), measured[:3]):
        t.assertGreaterEqual(dark, 2, (label, measured))
    dark, green = measured[3]
    t.assertEqual(dark, 0, "Diameter line should not be mistaken for a marker")
    t.assertGreaterEqual(green, 2, "The Y-aligned diameter guide should be green")
    t.assertEqual(len(bmesh.from_edit_mesh(obj.data).verts), 0)
    yield e.esc()
