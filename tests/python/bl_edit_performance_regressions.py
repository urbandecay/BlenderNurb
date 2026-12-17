# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Focused Edit Mode regressions for native control-vertex splines and NURBS evaluation.

Run with a disposable background session, for example:
  blender --background --factory-startup --python-exit-code 1 \
    --python tests/python/bl_edit_performance_regressions.py

The scale cases mirror the repeated CONTROL_VERTICES spline transforms used by the
Edit Mode performance audit. The NURBS reference uses a straightforward knot
vector plus de Boor evaluation, independent of Blender's span lookup/cache.
"""

import math
import unittest

import bmesh
import bpy


SCALE = 1.0001
SCALE_REPEATS = 4
POINT_TOLERANCE = 5e-5


def _view_3d_override():
    window = bpy.context.window
    screen = window.screen if window else bpy.context.screen
    if screen is None:
        raise AssertionError("Factory startup did not provide a screen for curve drawing")
    area = next((area for area in screen.areas if area.type == 'VIEW_3D'), None)
    if area is None:
        raise AssertionError("Factory startup did not provide a 3D View for curve drawing")
    region = next((region for region in area.regions if region.type == 'WINDOW'), None)
    if region is None:
        raise AssertionError("3D View has no window region")
    return bpy.context.temp_override(window=window, area=area, region=region)


def _evaluated_vertices(obj):
    bpy.context.view_layer.update()
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh = evaluated.to_mesh()
    try:
        return [tuple(float(component) for component in vertex.co) for vertex in mesh.vertices]
    finally:
        evaluated.to_mesh_clear()


def _scale_points_about(points, center, factor):
    return [tuple(center[axis] + factor * (point[axis] - center[axis])
                  for axis in range(3)) for point in points]


def _assert_points_close(test, actual, expected, label):
    test.assertEqual(len(actual), len(expected), f"{label}: evaluated vertex count changed")
    for index, (point, target) in enumerate(zip(actual, expected)):
        error = max(abs(a - b) for a, b in zip(point, target))
        test.assertLessEqual(error, POINT_TOLERANCE,
                             f"{label}: vertex {index} differs by {error}: {point} vs {target}")


def _reference_knots(points_num, order, cyclic, endpoint):
    """Build Blender's regular/endpoint uniform knot vector in simple Python."""
    knots_num = points_num + order + (order - 1 if cyclic else 0)
    repeat_inner = 1
    head = order - (1 if cyclic else 0) if endpoint else 1
    tail = 2 * order - 1 if cyclic else (order if endpoint else 0)
    offset = int(endpoint and cyclic)

    knots = [0.0] * knots_num
    current = 0.0
    if offset:
        knots[0] = current
        current += 1.0

    remaining = knots_num - offset - tail
    repeat = head
    for index in range(offset, offset + remaining):
        knots[index] = current
        repeat -= 1
        if repeat == 0:
            current += 1.0
            repeat = repeat_inner

    tail_index = knots_num - tail
    # Keep this sequential: in the cyclic case, the final source entry is the
    # first entry being filled in the tail, as in a periodic uniform vector.
    for index in range(tail):
        knots[tail_index + index] = current + (knots[index] - knots[0])
    return knots


def _de_boor(control_points, knots, order, parameter, span):
    """Evaluate one rational NURBS point using the textbook de Boor recurrence."""
    degree = order - 1
    local = []
    for point in control_points[span - degree:span + 1]:
        x, y, z, weight = point
        local.append([weight * x, weight * y, weight * z, weight])

    for level in range(1, order):
        for index in range(degree, level - 1, -1):
            knot_index = span - degree + index
            denominator = knots[knot_index + degree - level + 1] - knots[knot_index]
            alpha = 0.0 if denominator == 0.0 else (
                parameter - knots[knot_index]) / denominator
            previous = local[index - 1]
            current = local[index]
            local[index] = [(1.0 - alpha) * previous[axis] + alpha * current[axis]
                            for axis in range(4)]

    x, y, z, weight = local[degree]
    return (x / weight, y / weight, z / weight)


def _reference_samples(control_points, order, resolution, cyclic, endpoint):
    degree = order - 1
    extended = list(control_points)
    if cyclic:
        extended.extend(control_points[:degree])
    knots = _reference_knots(len(control_points), order, cyclic, endpoint)

    samples = []
    last_span = len(extended) - 1
    for span in range(degree, len(extended)):
        start, end = knots[span], knots[span + 1]
        if end <= start:
            continue
        for step in range(resolution):
            parameter = start + (end - start) * step / resolution
            samples.append(_de_boor(extended, knots, order, parameter, span))

    if not cyclic:
        samples.append(_de_boor(extended, knots, order, knots[len(extended)], last_span))
    return samples


class EditPerformanceRegressionTest(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)

    def _paired_edit(self, native):
        op, ctx = bpy.ops, bpy.context
        if native:
            op.curve.primitive_nurbs_curve_add(enter_editmode=False)
            op.object.mode_set(mode='EDIT')
            for delta in ((0, 2, 0), (0, 0, 2)):
                op.curve.extrude_move(TRANSFORM_OT_translate={'value': delta})
                op.curve.select_mode(type='FACE')
                op.curve.select_all(action='SELECT')
            self.assertTrue(ctx.object.data.is_native_nurbs)
        else:
            op.solid.sketch_add(type='RECTANGLE', size=1)
            op.solid.extrude(distance=2)
            op.mesh.select_mode(type='FACE')
        op.object.mode_set(mode='OBJECT')
        original = ctx.object
        other = original.copy()
        other.data = original.data.copy()
        other.location.y += 3
        ctx.collection.objects.link(other)
        other.select_set(True)
        ctx.view_layer.update()
        op.object.mode_set(mode='EDIT')
        self.assertEqual(len(ctx.objects_in_mode_unique_data), 2)
        (op.curve if native else op.mesh).select_all(action='SELECT')
        ctx.scene.tool_settings.transform_pivot_point = 'MEDIAN_POINT'

    def _group_positions(self):
        from mathutils import Vector
        bpy.context.view_layer.update()
        owners = sorted(bpy.context.objects_in_mode_unique_data, key=lambda o: o.name)
        self.assertEqual(len(owners), 2)
        result = []
        for obj in owners:
            vertices = _evaluated_vertices(obj)
            self.assertTrue(vertices)
            result.append([tuple(obj.matrix_world @ Vector(point)) for point in vertices])
        return result

    def test_group_transforms_and_history(self):
        from mathutils import Matrix, Vector
        op = bpy.ops
        for native in (False, True):
            for operation in ('translate', 'rotate', 'scale', 'individual'):
                with self.subTest(native=native, operation=operation):
                    self.setUp()
                    self._paired_edit(native)
                    if operation == 'individual':
                        bpy.context.scene.tool_settings.transform_pivot_point = 'INDIVIDUAL_ORIGINS'
                    before = self._group_positions()
                    centers = [Vector([(max(axis) + min(axis)) / 2 for axis in zip(*points)])
                               for points in before]
                    op.ed.undo_push(message="Before paired edit")
                    with _view_3d_override():
                        if operation == 'translate':
                            status = op.transform.translate(value=(0.2, -0.1, 0.3))
                        elif operation == 'scale':
                            status = op.transform.resize(value=(1.0625,) * 3)
                        else:
                            status = op.transform.rotate(value=0.2, orient_axis='Z', orient_type='GLOBAL')
                    self.assertEqual(status, {'FINISHED'})
                    after = self._group_positions()
                    for index, points in enumerate(before):
                        center = centers[index] if operation == 'individual' else (centers[0] + centers[1]) / 2
                        if operation == 'translate':
                            expected = [Vector(p) + Vector((0.2, -0.1, 0.3)) for p in points]
                        elif operation == 'scale':
                            expected = _scale_points_about(points, center, 1.0625)
                        else:
                            rotation = Matrix.Rotation(-0.2, 3, 'Z')
                            expected = [center + rotation @ (Vector(p) - center) for p in points]
                        _assert_points_close(self, after[index], expected, operation)
                    op.ed.undo_push(message="After paired edit")
                    self.assertEqual(op.ed.undo(), {'FINISHED'})
                    self.assertEqual(self._group_positions(), before)
                    self.assertEqual(op.ed.redo(), {'FINISHED'})
                    self.assertEqual(self._group_positions(), after)

    def test_singular_owner_keeps_entire_group_unchanged(self):
        for native in (False, True):
            with self.subTest(native=native):
                self.setUp()
                self._paired_edit(native)
                owners = sorted(bpy.context.objects_in_mode_unique_data, key=lambda o: o.name)
                owners[-1].scale = (1, 0, 1)
                before = self._group_positions()
                with _view_3d_override():
                    with self.assertRaises(RuntimeError):
                        bpy.ops.transform.translate(value=(0.2, -0.1, 0.3))
                self.assertEqual(self._group_positions(), before)

    def test_solid_delta_after_rounded_edit_move(self):
        op = bpy.ops
        self.assertEqual(op.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
        self.assertEqual(op.solid.extrude(distance=2.1308), {'FINISHED'})
        obj = bpy.context.object
        op.mesh.select_mode(type='EDGE')
        op.mesh.select_all(action='DESELECT')
        bm = bmesh.from_edit_mesh(obj.data)
        for edge in bm.edges:
            if all(v.co.z > 2.1 for v in edge.verts):
                edge.select_set(True)
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        self.assertEqual(op.solid.bevel(offset=0.732387, segments=7), {'FINISHED'})
        op.mesh.select_mode(type='FACE')
        op.mesh.select_all(action='SELECT')

        def positions():
            return sorted(tuple(v.co) for v in bmesh.from_edit_mesh(obj.data).verts)

        self.assertEqual(op.transform.rotate(value=0.01, orient_axis='Z'), {'FINISHED'})
        # Establish the source-sampled display before moving far enough to lose
        # low bits in the edit mesh. The exact source survives the round trip.
        self.assertEqual(op.solid.translate_delta(offset=(0, 0, 0)), {'FINISHED'})
        original = positions()
        self.assertGreater(len(original), 8)
        self.assertEqual(op.transform.translate(value=(256, 0, 0)), {'FINISHED'})
        self.assertGreater(positions()[0][0], 250)
        self.assertEqual(op.solid.translate_delta(offset=(-256, 0, 0)), {'FINISHED'})
        self.assertEqual(positions(), original)

    def test_repeat_planar_cap_matches_individual_steps(self):
        def sweep(batch):
            self.setUp()
            self.assertEqual(bpy.ops.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
            obj = bpy.context.object
            bpy.ops.mesh.select_mode(type='FACE')
            bpy.ops.mesh.select_all(action='DESELECT')
            bm = bmesh.from_edit_mesh(obj.data)
            cap = next(f for f in bm.faces if f.normal.z > 0.99)
            cap.select_set(True)
            bm.select_flush_mode()
            bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
            for _ in range(24 // batch):
                self.assertEqual(bpy.ops.solid.extrude_repeat(
                    steps=batch, offset=(0.125, -0.0625, 0.25)), {'FINISHED'})
            bm = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(e.is_manifold for e in bm.edges))
            self.assertEqual(obj.data.solid_faces_count, 6 + 4 * 24)
            self.assertEqual(sum(f.select for f in bm.faces), 1)
            self.assertAlmostEqual(bm.calc_volume(), 32.0, places=5)
            return sorted((f.select, tuple(f.normal), sorted(tuple(v.co) for v in f.verts))
                          for f in bm.faces)

        self.assertEqual(sweep(24), sweep(1))

    def _add_native_control_vertex_spline(self, points_num):
        self.assertEqual(bpy.ops.curve.primitive_nurbs_curve_add(enter_editmode=False), {'FINISHED'})
        obj = bpy.context.object
        self.assertIsNotNone(obj)
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(obj.mode, 'EDIT')

        # Start from the audit's empty native edit cage, then draw the same
        # degree-3 control-vertex spline used by its wire fixture.
        self.assertEqual(bpy.ops.curve.select_mode(type='VERT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.delete(type='VERT'), {'FINISHED'})
        coordinates = []
        control_points = []
        for index in range(points_num):
            x = index * 0.1
            point = (x, math.sin(x), 0.0)
            control_points.append(point)
            coordinates.extend(point)
        points = ' '.join(format(value, '.17g') for value in coordinates)
        with _view_3d_override():
            self.assertEqual(bpy.ops.curve.draw_spline(
                method='CONTROL_VERTICES', degree=3, points=points, preview_points=32),
                {'FINISHED'})
        self.assertTrue(obj.data.is_native_nurbs)
        self.assertEqual(len(obj.data.splines), 0)
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})

        # The audit uses the default median pivot. Record its control-point
        # center so the evaluated curve can be checked after every scale.
        bpy.context.scene.tool_settings.transform_pivot_point = 'MEDIAN_POINT'
        center = tuple(sum(point[axis] for point in control_points) / points_num
                       for axis in range(3))
        return obj, center

    def test_repeated_native_control_vertex_scale_positions_and_undo(self):
        for points_num in (8, 64, 256):
            with self.subTest(points_num=points_num):
                self.setUp()
                obj, center = self._add_native_control_vertex_spline(points_num)
                original = _evaluated_vertices(obj)
                self.assertGreater(len(original), points_num)
                self.assertEqual(bpy.ops.ed.undo_push(message='Before repeated native scale'),
                                 {'FINISHED'})

                snapshots = [original]
                factor = 1.0
                for repeat in range(SCALE_REPEATS):
                    self.assertEqual(bpy.ops.transform.resize(value=(SCALE, SCALE, SCALE)),
                                     {'FINISHED'})
                    factor *= SCALE
                    current = _evaluated_vertices(obj)
                    _assert_points_close(self, current, _scale_points_about(original, center, factor),
                                         f"{points_num} controls after scale {repeat + 1}")
                    snapshots.append(current)
                    # Direct background operator calls do not create the
                    # modal transform's event-loop undo step, so checkpoint
                    # each completed state explicitly.
                    self.assertEqual(bpy.ops.ed.undo_push(message=f'After native scale {repeat + 1}'),
                                     {'FINISHED'})

                for undo_count in range(SCALE_REPEATS):
                    self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
                    current = _evaluated_vertices(obj)
                    _assert_points_close(self, current, snapshots[-2 - undo_count],
                                         f"{points_num} controls after undo {undo_count + 1}")

                for redo_count in range(SCALE_REPEATS):
                    self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
                    current = _evaluated_vertices(obj)
                    _assert_points_close(self, current, snapshots[redo_count + 1],
                                         f"{points_num} controls after redo {redo_count + 1}")

    def test_repeated_scale_with_object_mode_round_trips(self):
        for points_num in (8, 64, 256):
            with self.subTest(points_num=points_num):
                self.setUp()
                obj, center = self._add_native_control_vertex_spline(points_num)
                original = _evaluated_vertices(obj)
                factor = 1.0
                for repeat in range(SCALE_REPEATS):
                    self.assertEqual(bpy.ops.transform.resize(value=(SCALE, SCALE, SCALE)),
                                     {'FINISHED'})
                    factor *= SCALE
                    self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
                    self.assertTrue(obj.data.is_native_nurbs)
                    _assert_points_close(self, _evaluated_vertices(obj),
                                         _scale_points_about(original, center, factor),
                                         f"{points_num} controls in object mode after scale {repeat + 1}")
                    self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                    self.assertTrue(obj.data.is_native_nurbs)
                    _assert_points_close(self, _evaluated_vertices(obj),
                                         _scale_points_about(original, center, factor),
                                         f"{points_num} controls after mode round-trip {repeat + 1}")

    def test_match_texture_space_survives_evaluation(self):
        for kind in ('BEZIER', 'POLY', 'NURBS'):
            with self.subTest(kind=kind):
                self.setUp()
                curve = bpy.data.curves.new('Bounds', 'CURVE')
                curve.dimensions = '3D'
                obj = bpy.data.objects.new('Bounds', curve)
                bpy.context.collection.objects.link(obj)
                bpy.context.view_layer.objects.active = obj
                obj.select_set(True)
                spline = curve.splines.new(kind)
                points = spline.bezier_points if kind == 'BEZIER' else spline.points
                points.add(11)
                for i, point in enumerate(points):
                    xyz = (i * 0.25, math.sin(i), 0.0)
                    if kind == 'BEZIER':
                        point.co = xyz
                        point.handle_left_type = point.handle_right_type = 'AUTO'
                    else:
                        point.co = (*xyz, 1.0)
                bpy.ops.object.mode_set(mode='EDIT')
                initial = _evaluated_vertices(obj)
                curve.use_auto_texspace = False
                curve.texspace_location = (-99, 82, 12)
                curve.texspace_size = (53, 37, 46)
                bpy.context.view_layer.update()
                computed = []

                def record_bounds(*_args):
                    computed.append((curve.texspace_location[:], curve.texspace_size[:]))

                bpy.app.handlers.depsgraph_update_pre.append(record_bounds)
                try:
                    self.assertEqual(bpy.ops.curve.match_texture_space(), {'FINISHED'})
                finally:
                    bpy.app.handlers.depsgraph_update_pre.remove(record_bounds)
                self.assertEqual(_evaluated_vertices(obj), initial)
                evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
                for data in (curve, evaluated.data):
                    self.assertFalse(data.use_auto_texspace)
                    self.assertEqual((data.texspace_location[:], data.texspace_size[:]), computed[-1])
                    if kind == 'NURBS':
                        # The operator uses the legacy display list. Its last parameter differs
                        # from the mesh conversion endpoint. Reference the original display bounds.
                        for value, expected in zip(data.texspace_location, (1.374990106, 0.000592500, 0.0)):
                            self.assertAlmostEqual(value, expected, places=6)
                        for value, expected in zip(data.texspace_size, (1.124990106, 0.845531583, 1.0)):
                            self.assertAlmostEqual(value, expected, places=6)
                        continue
                    for axis, coords in enumerate(zip(*initial)):
                        low, high = min(coords), max(coords)
                        self.assertAlmostEqual(data.texspace_location[axis], (low + high) / 2, places=5)
                        self.assertAlmostEqual(data.texspace_size[axis], (high - low) / 2 or 1.0, places=5)

    def test_legacy_undo_restores_control_indices(self):
        op = bpy.ops
        for kind in ('BEZIER', 'NURBS', 'POLY'):
            with self.subTest(kind=kind):
                self.setUp()
                curve = bpy.data.curves.new('History', 'CURVE')
                curve.dimensions = '3D'
                obj = bpy.data.objects.new('History', curve)
                bpy.context.collection.objects.link(obj)
                bpy.context.view_layer.objects.active = obj
                obj.select_set(True)
                spline = curve.splines.new(kind)
                points = spline.bezier_points if kind == 'BEZIER' else spline.points
                points.add(11)
                for i, point in enumerate(points):
                    xyz = (0.25 * i, math.sin(i), 0.0)
                    if kind == 'BEZIER':
                        point.co = xyz
                        point.handle_left_type = point.handle_right_type = 'AUTO'
                    else:
                        point.co = (*xyz, 1.0)
                obj.shape_key_add(name='Basis')
                key = obj.shape_key_add(name='Offset')
                obj.active_shape_key_index = 1
                for point in key.data:
                    point.co.x += 0.125
                key.value = 1.0
                op.object.mode_set(mode='EDIT')
                op.curve.select_all(action='SELECT')

                def checkpoint():
                    self.assertEqual(op.ed.undo_push(message='Curve edit'), {'FINISHED'})
                    return _evaluated_vertices(bpy.context.object)

                before = checkpoint()
                self.assertEqual(op.transform.translate(value=(0.25, 0, 0)), {'FINISHED'})
                moved = checkpoint()
                self.assertNotEqual(before, moved)
                # The duplicate has no original shape key entry. Cross the transition
                # between a complete index and a sparse one in both directions.
                self.assertEqual(op.curve.duplicate(), {'FINISHED'})
                doubled = checkpoint()
                self.assertEqual(len(doubled), 2 * len(moved))
                for expected in (moved, before):
                    self.assertEqual(op.ed.undo(), {'FINISHED'})
                    self.assertEqual(_evaluated_vertices(bpy.context.object), expected)
                for expected in (moved, doubled):
                    self.assertEqual(op.ed.redo(), {'FINISHED'})
                    self.assertEqual(_evaluated_vertices(bpy.context.object), expected)
                op.object.mode_set(mode='OBJECT')
                obj = bpy.context.object
                self.assertEqual(len(obj.data.shape_keys.key_blocks), 2)
                self.assertEqual(_evaluated_vertices(obj), doubled)

    def test_proportional_edit_across_curve_objects(self):
        # A fully selected object can be the only influence on another edited object.
        objects = []
        for row in range(2):
            curve = bpy.data.curves.new("Proportional", 'CURVE')
            curve.dimensions = '3D'
            obj = bpy.data.objects.new("Proportional", curve)
            bpy.context.collection.objects.link(obj)
            obj.select_set(True)
            objects.append(obj)
            spline = curve.splines.new('POLY')
            spline.points.add(2)
            for i, point in enumerate(spline.points):
                point.co = (i * 4, row * (i + 1), 0, 1)
                point.select = row == 0

        bpy.context.view_layer.objects.active = objects[0]
        bpy.ops.object.mode_set(mode='EDIT')
        self.assertEqual(len(bpy.context.objects_in_mode_unique_data), 2)
        for whole in (False, True):
            if whole:
                bpy.ops.curve.select_all(action='SELECT')
            self.assertEqual(bpy.ops.transform.translate(
                value=(0, 0, 2), use_proportional_edit=True,
                proportional_edit_falloff='LINEAR', proportional_size=2.0), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        for obj, heights in zip(objects, ([4, 4, 4], [3, 2, 2])):
            points = obj.data.splines[0].points
            self.assertEqual([p.co.z for p in points], heights)
            self.assertTrue(all(p.select for p in points))

    def test_select_similar_type_includes_poly_and_respects_hidden_points(self):
        curve = bpy.data.curves.new('Mixed types', 'CURVE')
        curve.dimensions = '3D'
        obj = bpy.data.objects.new('Mixed types', curve)
        bpy.context.collection.objects.link(obj)
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        for row, kind in enumerate(('POLY', 'NURBS', 'POLY', 'BEZIER')):
            spline = curve.splines.new(kind)
            points = spline.bezier_points if kind == 'BEZIER' else spline.points
            points.add(4)
            for i, point in enumerate(points):
                if kind == 'BEZIER':
                    point.co = (row, i, 0)
                    point.select_left_handle = point.select_right_handle = False
                    point.select_control_point = False
                else:
                    point.co = (row, i, 0, 1)
                    point.select = row == 0 and i == 0
                    point.hide = row == 2 and i == 3
        bpy.ops.object.mode_set(mode='EDIT')
        self.assertEqual(bpy.ops.curve.select_similar(type='TYPE'), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual([p.select for p in curve.splines[0].points], [True] * 5)
        self.assertFalse(any(p.select for p in curve.splines[1].points))
        self.assertEqual([p.select for p in curve.splines[2].points],
                         [True, True, True, False, True])
        self.assertTrue(curve.splines[2].points[3].hide)
        self.assertFalse(any(p.select_control_point for p in curve.splines[3].bezier_points))

    def test_legacy_selection_and_duplicate_evaluation(self):
        for kind in ('BEZIER', 'POLY', 'NURBS'):
            with self.subTest(kind=kind):
                self.setUp()
                curve = bpy.data.curves.new('Selection', 'CURVE')
                curve.dimensions = '3D'
                obj = bpy.data.objects.new('Selection', curve)
                bpy.context.collection.objects.link(obj)
                bpy.context.view_layer.objects.active = obj
                obj.select_set(True)
                spline = curve.splines.new(kind)
                points = spline.bezier_points if kind == 'BEZIER' else spline.points
                points.add(11)
                for i, point in enumerate(points):
                    xyz = (i * 0.25, math.sin(i), 0.0)
                    if kind == 'BEZIER':
                        point.co = xyz
                        point.handle_left_type = point.handle_right_type = 'AUTO'
                    else:
                        point.co = (*xyz, 1.0)
                bpy.ops.object.mode_set(mode='EDIT')
                initial = _evaluated_vertices(obj)
                self.assertGreater(len(initial), 0)
                for action in ('DESELECT', 'SELECT', 'INVERT', 'SELECT'):
                    self.assertEqual(bpy.ops.curve.select_all(action=action), {'FINISHED'})
                    self.assertEqual(_evaluated_vertices(obj), initial)
                    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
                    self.assertEqual(curve.splines.active is None, evaluated.data.splines.active is None)

                self.assertEqual(bpy.ops.transform.translate(value=(0, 0, 1)), {'FINISHED'})
                moved = _evaluated_vertices(obj)
                _assert_points_close(self, moved, [(x, y, 1) for x, y, z in initial], 'selected move')

                # Legacy duplicate also uses ID_RECALC_SELECT and must still rebuild geometry.
                bpy.ops.ed.undo_push(message='Before duplicate')
                self.assertEqual(bpy.ops.curve.duplicate(), {'FINISHED'})
                doubled = _evaluated_vertices(obj)
                self.assertEqual(len(doubled), 2 * len(moved))
                bpy.ops.ed.undo_push(message='After duplicate')
                self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
                self.assertEqual(_evaluated_vertices(bpy.context.object), moved)
                self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
                self.assertEqual(_evaluated_vertices(bpy.context.object), doubled)
                bpy.ops.object.mode_set(mode='OBJECT')
                self.assertEqual(_evaluated_vertices(bpy.context.object), doubled)

    def test_conventional_nurbs_evaluation_matches_de_boor_reference(self):
        control_points = (
            (0.0, 0.0, 0.0, 1.0),
            (1.0, 0.4, -0.1, 0.7),
            (2.0, 1.3, 0.4, 1.5),
            (3.0, 0.9, 1.2, 0.8),
            (4.0, -0.2, 0.7, 1.3),
            (5.0, -0.7, 0.1, 0.9),
            (6.0, 0.2, -0.5, 1.1),
        )
        order = 4
        resolution = 5

        for cyclic in (False, True):
            for endpoint in (False, True):
                with self.subTest(cyclic=cyclic, endpoint=endpoint):
                    self.setUp()
                    curve = bpy.data.curves.new('Conventional NURBS reference fixture', 'CURVE')
                    curve.dimensions = '3D'
                    curve.resolution_u = resolution
                    obj = bpy.data.objects.new('Conventional NURBS reference fixture', curve)
                    bpy.context.scene.collection.objects.link(obj)
                    spline = curve.splines.new('NURBS')
                    spline.points.add(len(control_points) - 1)
                    spline.order_u = order
                    spline.resolution_u = resolution
                    spline.use_cyclic_u = cyclic
                    spline.use_endpoint_u = endpoint
                    for point, coordinate in zip(spline.points, control_points):
                        point.co = coordinate

                    stored_points = [tuple(float(value) for value in point.co)
                                     for point in spline.points]
                    expected = _reference_samples(stored_points, order, resolution,
                                                  cyclic, endpoint)
                    actual = _evaluated_vertices(obj)
                    _assert_points_close(self, actual, expected,
                                         f"conventional NURBS cyclic={cyclic}, endpoint={endpoint}")

                    # Noncyclic output includes its right endpoint; cyclic
                    # output omits the duplicate seam sample.
                    self.assertEqual(len(actual), len(expected))
                    if not cyclic:
                        self.assertGreater(len(actual), 1)
                        _assert_points_close(self, [actual[0]], [expected[0]], 'left endpoint')
                        _assert_points_close(self, [actual[-1]], [expected[-1]], 'right endpoint')


if __name__ == '__main__':
    unittest.main(argv=[__file__])
