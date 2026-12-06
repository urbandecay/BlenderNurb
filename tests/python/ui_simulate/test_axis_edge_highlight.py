# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Check world-axis colors and occlusion in the viewport overlay."""

import modules.ui_test_utils as ui


def world_axes_and_visibility():
    import math
    from pathlib import Path
    from tempfile import TemporaryDirectory

    import bpy
    from mathutils import Matrix, Vector
    from bpy_extras.view3d_utils import location_3d_to_region_2d

    e, t, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active
    overlay = space.overlay

    def context():
        return bpy.context.temp_override(window=window, area=area, region=region)

    def make(name, points, edges=(), faces=()):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(points, edges, faces)
        obj = bpy.data.objects.new(name, mesh)
        window.scene.collection.objects.link(obj)
        return obj

    lines = [
        ((-4, -1, 0), (-2, -1, 0)),  # X.
        ((0, -3, 0), (0, -1, 0)),   # Y.
        ((2, 0, -1), (2, 0, 1)),    # Z.
        ((-2, 3, 0), (0, 3.15, 0)), # Almost X, outside the default tolerance.
        ((1, 3, 0), (3, 4, 0)),     # Non-axis edge.
        ((3, -2, 0), (5, -2, 0)),   # X edge behind the occluder.
    ]
    centers = [Vector(a).lerp(Vector(b), 0.5) for a, b in lines]
    toward_view = Vector((4, -7, 5)).normalized()
    rotation = toward_view.to_track_quat('Z', 'Y')
    right = rotation @ Vector((1, 0, 0))
    up = rotation @ Vector((0, 1, 0))
    occluder_center = centers[-1] + 0.5 * toward_view
    occluder = [occluder_center + 0.5 * (x * right + y * up)
                for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]

    with context():
        for obj in tuple(window.scene.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        source = make("Axis edge samples", [point for line in lines for point in line],
                      [(i * 2, i * 2 + 1) for i in range(len(lines))])
        world = Matrix.Rotation(0.6, 4, 'Z') @ Matrix.Diagonal((1.3, 0.75, 1.2, 1.0))
        source.data.transform(world.inverted())
        source.matrix_world = world
        make("Occluder", occluder, faces=[(0, 1, 2, 3)])
        source.select_set(True)
        window.view_layer.objects.active = source
        space.show_gizmo = False
        space.shading.type = 'SOLID'
        overlay.show_overlays = True
        overlay.show_floor = overlay.show_axis_x = overlay.show_axis_y = False
        overlay.show_cursor = overlay.show_outline_selected = False
        t.assertFalse(overlay.show_axis_edges)
        t.assertAlmostEqual(overlay.axis_edge_angle, math.radians(1.0))
        t.assertAlmostEqual(overlay.axis_edge_width, 3.0)

    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_rotation = rotation
    space.region_3d.view_distance = 14.0
    space.region_3d.view_location = (0, 0, 0)

    def sample(path):
        with context():
            bpy.ops.screen.screenshot(filepath=str(path))
        image = bpy.data.images.load(str(path), check_existing=False)
        try:
            width, height = image.size
            pixels = image.pixels[:]
            patches = []
            for point in centers:
                position = location_3d_to_region_2d(region, space.region_3d, point)
                t.assertIsNotNone(position)
                x, y = round(position.x) + region.x, round(position.y) + region.y
                t.assertTrue(4 <= x < width - 4 and 4 <= y < height - 4)
                patches.append([
                    pixels[i:i + 3]
                    for row in range(y - 4, y + 5)
                    for col in range(x - 4, x + 5)
                    for i in (4 * (row * width + col),)
                ])
            return patches
        finally:
            bpy.data.images.remove(image)

    def has_color(patch, channel):
        return any(rgb[channel] > 0.55 and (channel != 0 or rgb[1] < 0.4) and
                   rgb[channel] - max(rgb[i] for i in range(3) if i != channel) > 0.22
                   for rgb in patch)

    def redraw():
        area.tag_redraw()
        return e.cursor_position_set(*ui.get_area_center(area), move=True)

    with TemporaryDirectory() as temp:
        path = Path(temp) / 'axis-overlay.png'
        yield redraw()
        baseline = sample(path)
        overlay.show_axis_edges = True
        yield redraw()
        colored = sample(path)
        for index in range(3):
            t.assertFalse(has_color(baseline[index], index))
            t.assertTrue(has_color(colored[index], index))
        t.assertFalse(has_color(colored[3], 0))
        t.assertFalse(has_color(colored[5], 0))

        overlay.axis_edge_angle = math.radians(8)
        overlay.axis_edge_width = 8
        overlay.show_axis_edges_xray = True
        overlay.show_axis_edges_other = True
        yield redraw()
        extended = sample(path)
        t.assertTrue(has_color(extended[3], 0))
        t.assertTrue(has_color(extended[5], 0))
        t.assertNotEqual(extended[4], colored[4])
        t.assertGreater(
            sum(has_color([rgb], 1) for rgb in extended[1]),
            sum(has_color([rgb], 1) for rgb in colored[1]),
        )

        with context():
            bpy.ops.object.mode_set(mode='EDIT')
        yield redraw()
        edited = sample(path)
        for index in range(3):
            t.assertTrue(has_color(edited[index], index))

        overlay.show_overlays = False
        yield redraw()
        hidden = sample(path)
        for index in range(3):
            t.assertFalse(has_color(hidden[index], index))
