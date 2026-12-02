# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Focused native Boolean operator regressions.

Run with blender --background --factory-startup --python tests/python/bl_solid_boolean_contract.py.
"""

import glob
import math
import os
import subprocess
import sys
import tempfile
import unittest

import bmesh
import bpy
from mathutils.bvhtree import BVHTree


# Blender's --python invocation does not necessarily put this script's directory on sys.path.
_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
_NATIVE_BOOLEAN_FAILURE = r'(?:Editable (?:analytic Boolean|Cylinder border)|Analytic (?:group|graph) Boolean)'
if _TESTS_DIR not in sys.path:
    sys.path.insert(0, _TESTS_DIR)

from bl_solid_sketch import SolidSketchTest


class SolidBooleanContractTest(unittest.TestCase):
    # Bind only the shared setup/fixture helpers. Do not inherit SolidSketchTest's full suite.
    setUp = SolidSketchTest.setUp
    source_select = SolidSketchTest.source_select
    volume = SolidSketchTest.volume

    @staticmethod
    def mesh_signature(obj):
        bm = bmesh.from_edit_mesh(obj.data)
        positions = sorted(tuple(round(float(axis), 7) for axis in vertex.co) for vertex in bm.verts)
        return positions

    @staticmethod
    def native_counts(obj):
        return (obj.data.solid_vertices_count,
                obj.data.solid_edges_count,
                obj.data.solid_faces_count)

    def test_union_of_equal_ellipses_with_different_seams(self):
        self.assertEqual(bpy.ops.solid.sketch_add(type='EMPTY'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_ellipse(points='0 0 0 2 0 0 0 1 0', preview_points=4),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        obj = bpy.context.object
        self.assertEqual(bpy.ops.mesh.select_all(action='DESELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_ellipse(
            points='0 0 .5 0 1 .5 -2 0 .5', preview_points=8), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.mode, 'EDIT')
        self.assertTrue(obj.data.is_solid_model)
        self.assertAlmostEqual(self.volume(obj), 5 * math.pi, delta=.04)
        native_counts = self.native_counts(obj)
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, 'ellipse-different-seams.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            reopened = bpy.context.object
            self.assertEqual(self.native_counts(reopened), native_counts)
            self.assertAlmostEqual(self.volume(reopened), 5 * math.pi, delta=.04)

    def test_boolean_of_translated_boxes_with_mitered_top_bevels(self):
        shift, radius = .5, .4
        # Every line through the XZ projection has one continuous overlap.
        # Its length changes by exactly the Y translation.
        projection_area = 4 - 2 * radius ** 2 * (1 - math.pi / 4)
        swept_volume = shift * projection_area
        for operation in ('UNION', 'INTERSECT', 'SUBTRACT', 'SPLIT'):
            with self.subTest(operation=operation):
                self.setUp()
                self.assertEqual(bpy.ops.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
                self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
                obj = bpy.context.object
                self.source_select('EDGE', lambda edge: all(v.co.z == 2 for v in edge.verts))
                self.assertEqual(bpy.ops.solid.bevel(offset=radius, segments=1,
                                                     corner_topology='QUADS'), {'FINISHED'})
                initial = self.volume(obj)
                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.solid.duplicate_move(
                    TRANSFORM_OT_translate={'value': (0, shift, 0)}), {'FINISHED'})
                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                 {'FINISHED'})
                self.assertTrue(obj.data.is_solid_model)
                expected = {'UNION': initial + swept_volume,
                            'INTERSECT': initial - swept_volume,
                            'SUBTRACT': swept_volume, 'SPLIT': initial}
                self.assertAlmostEqual(self.volume(obj), expected[operation], delta=.006)

    def test_union_of_offset_boxes_with_mitered_top_bevels(self):
        height = 1.81
        self.assertEqual(bpy.ops.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=height), {'FINISHED'})
        self.source_select('EDGE', lambda edge: all(abs(v.co.z - height) < 1e-5 for v in edge.verts))
        self.assertEqual(bpy.ops.solid.bevel(offset=.68, segments=1, corner_topology='QUADS'),
                         {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.duplicate_move(
            TRANSFORM_OT_translate={'value': (-.0295313, .5271033, .07245929)}), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        obj = bpy.context.object
        self.assertTrue(obj.data.is_solid_model)
        # Integrate the union of the two rounded rectangular sections across Z.
        self.assertAlmostEqual(self.volume(obj), 8.58825279, delta=.009)

    def test_union_rounded_block_with_lower_planar_extension(self):
        def add_profile(z):
            self.assertEqual(bpy.ops.curve.draw_rectangle(
                mode='CORNER_CORNER',
                points=f'-1 -1 {z} 1 -1 {z} 1 1 {z} -1 1 {z} -1 -1 {z}'), {'FINISHED'})

        reference = None
        for use_boolean in (False, True):
            self.setUp()
            self.assertEqual(bpy.ops.solid.sketch_add(type='EMPTY'), {'FINISHED'})
            bottom = 1 if use_boolean else 0
            add_profile(bottom)
            self.assertEqual(bpy.ops.solid.extrude(distance=3 - bottom), {'FINISHED'})
            self.source_select('EDGE', lambda edge: all(v.co.z == 3 for v in edge.verts))
            self.assertEqual(bpy.ops.solid.bevel(offset=.25, segments=4, corner_topology='QUADS'),
                             {'FINISHED'})
            obj = bpy.context.object
            if use_boolean:
                bpy.ops.mesh.select_all(action='DESELECT')
                add_profile(0)
                self.assertEqual(bpy.ops.solid.extrude(distance=1.5), {'FINISHED'})
                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
            self.assertTrue(obj.data.is_solid_model)
            counts = self.native_counts(obj)
            volume = self.volume(obj)
            self.source_select('FACE', lambda face: all(v.co.z == 3 for v in face.verts))
            self.assertEqual(bpy.ops.solid.extrude(distance=.4), {'FINISHED'})
            self.assertEqual(self.native_counts(obj), (counts[0] + 4, counts[1] + 8, counts[2] + 4))
            self.assertAlmostEqual(self.volume(obj) - volume, .9, delta=.003)
            if reference is None:
                reference = counts, volume
            else:
                self.assertEqual(counts, reference[0])
                self.assertAlmostEqual(volume, reference[1], delta=.003)
                with tempfile.TemporaryDirectory() as directory:
                    path = os.path.join(directory, 'rounded-boolean-block.blend')
                    self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                    reopened = bpy.context.object
                    self.assertEqual(self.native_counts(reopened),
                                     (counts[0] + 4, counts[1] + 8, counts[2] + 4))
                    self.assertAlmostEqual(self.volume(reopened), volume + .9, delta=.003)
                    obj = reopened

            self.source_select('EDGE', lambda edge: all(v.co.y == -1 and v.co.z == 0
                                                         for v in edge.verts))
            before_bevel = self.volume(obj)
            self.assertEqual(bpy.ops.solid.bevel(offset=.1, segments=1), {'FINISHED'})
            self.assertEqual(self.native_counts(obj), (counts[0] + 6, counts[1] + 11, counts[2] + 5))
            mesh = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_manifold and edge.is_contiguous for edge in mesh.edges))
            self.assertAlmostEqual(before_bevel - self.volume(obj),
                                   2 * .1**2 * (1 - math.pi / 4), delta=.00015)

            self.source_select('EDGE', lambda edge: all(v.co.y == 1 and v.co.z == 0
                                                         for v in edge.verts))
            before_chamfer = self.volume(obj)
            self.assertEqual(bpy.ops.solid.bevel(offset=.1, segments=0), {'FINISHED'})
            self.assertEqual(self.native_counts(obj), (counts[0] + 8, counts[1] + 14, counts[2] + 6))
            mesh = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_manifold and edge.is_contiguous for edge in mesh.edges))
            bevel_volume = self.volume(obj)
            self.assertAlmostEqual(before_chamfer - bevel_volume, .01, delta=.00015)

            with tempfile.TemporaryDirectory() as directory:
                path = os.path.join(directory, 'beveled-rounded-block.blend')
                self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                reopened = bpy.context.object
                self.assertEqual(self.native_counts(reopened),
                                 (counts[0] + 8, counts[1] + 14, counts[2] + 6))
                self.assertAlmostEqual(self.volume(reopened), bevel_volume, delta=1e-6)
                mesh = bmesh.from_edit_mesh(reopened.data)
                self.assertTrue(all(edge.is_manifold and edge.is_contiguous for edge in mesh.edges))

    def make_rotated_cylinder_pair(self, offset, stretch=1, radial_scale=1):
        self.assertEqual(bpy.ops.solid.sketch_add(type='CIRCLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        obj = bpy.context.object
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.duplicate_move(
            TRANSFORM_OT_translate={'value': (0, 0, offset)}), {'FINISHED'})
        self.assertEqual(bpy.ops.transform.rotate(value=.4, orient_axis='Z',
                                                  center_override=(0, 0, offset)),
                         {'FINISHED'})
        if stretch != 1 or radial_scale != 1:
            self.assertEqual(bpy.ops.transform.resize(value=(radial_scale, radial_scale, stretch),
                                                      center_override=(0, 0, offset + 1)),
                             {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        return obj

    def test_boolean_of_nearly_coincident_rotated_sweeps(self):
        operations = ('UNION', 'SUBTRACT', 'INTERSECT', 'SPLIT')
        cases = ((0, 1, (2, 0, 2, 2)), (.5, 1, (2.5, .5, 1.5, 2)), (0, 1.5, (3, 0, 2, 2)))
        for offset, stretch, heights in cases:
            for operation, height in zip(operations, heights):
                with self.subTest(operation=operation, offset=offset, stretch=stretch):
                    self.setUp()
                    obj = self.make_rotated_cylinder_pair(offset, stretch)
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                     {'FINISHED'})
                    self.assertEqual(obj.mode, 'EDIT')
                    self.assertTrue(obj.data.is_solid_model)
                    mesh = bmesh.from_edit_mesh(obj.data)
                    if mesh.faces:
                        self.assertAlmostEqual(self.volume(obj), height * math.pi, delta=.02)
                    else:
                        self.assertEqual(height, 0)
                        self.assertEqual(obj.data.solid_faces_count, 0)
                    self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
                    self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))

    def recut_reopened_annulus(self, folder):
        path = os.path.join(folder, 'thin-conic-annulus.blend')
        self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
        self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
        obj = bpy.context.object
        if obj.mode != 'EDIT':
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.mesh.select_all(action='DESELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_line(
            points='0 -2 -1 2 -2 -1 2 2 -1 0 2 -1 0 -2 -1'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=4), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                         {'FINISHED'})
        mesh = bmesh.from_edit_mesh(obj.data)
        self.assertTrue(mesh.faces)
        self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
        self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
        return obj

    def test_recut_reopened_thin_conic_annulus(self):
        radius = 1 - 2**-18
        expected = 2 * math.pi * (1 - radius**2)
        obj = self.make_rotated_cylinder_pair(0, radial_scale=radius)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'),
                         {'FINISHED'})
        self.assertAlmostEqual(self.volume(obj), expected, delta=2e-7)
        with tempfile.TemporaryDirectory() as folder:
            obj = self.recut_reopened_annulus(folder)
            self.assertAlmostEqual(self.volume(obj), expected / 2, delta=2e-7)

    def test_recut_annulus_with_coincident_rounded_endpoints(self):
        self.assertEqual(bpy.ops.solid.sketch_add(type='CIRCLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.assertEqual(bpy.ops.mesh.select_all(action='DESELECT'), {'FINISHED'})
        # The stored axes give a positive radial clearance below one double step.
        c, s = '0.9210609948463373', '0.38941834031369832'
        self.assertEqual(bpy.ops.curve.draw_ellipse(
            points=f'0 0 0 {c} {s} 0 -{s} {c} 0', preview_points=4), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'),
                         {'FINISHED'})
        with tempfile.TemporaryDirectory() as folder:
            obj = self.recut_reopened_annulus(folder)
            count = self.native_counts(obj)
            path = os.path.join(folder, 'recut-thin-conic-annulus.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(self.native_counts(bpy.context.object), count)

    def make_three_cylinder_chain(self, spacing=1.25, dy=0):
        bpy.ops.solid.sketch_add(type='CIRCLE', size=1)
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        obj = bpy.context.object
        self.source_select('FACE', lambda face: True)
        self.assertEqual(
            bpy.ops.solid.duplicate_move(TRANSFORM_OT_translate={'value': (spacing, dy, 0)}),
            {'FINISHED'})

        def select_top_cap(center_x):
            self.source_select(
                'FACE',
                lambda face: face.normal.z > .9 and
                all(abs(vertex.co.z - 2) < 1e-5 for vertex in face.verts) and
                abs(face.calc_center_median().x - center_x) < .1)
            bm = bmesh.from_edit_mesh(obj.data)
            self.assertEqual(sum(face.select for face in bm.faces), 1,
                             'Expected to select exactly one cylinder cap')
            bpy.ops.mesh.select_linked()

        # Duplicate the middle cylinder alone to make the final cylinder. The complete three-body
        # selection is restored below before invoking the Boolean operator.
        select_top_cap(spacing)
        self.assertEqual(
            bpy.ops.solid.duplicate_move(TRANSFORM_OT_translate={'value': (spacing, dy, 0)}),
            {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(tuple(bpy.context.tool_settings.mesh_select_mode), (False, False, True))
        self.assertEqual(obj.data.solid_faces_count, 9,
                         'Three-cylinder fixture should contain three complete cylinders')
        return obj

    def call_expected_unsupported(self, obj, operation):
        self.assertEqual(bpy.context.object, obj)
        self.assertEqual(obj.mode, 'EDIT')
        with self.assertRaisesRegex(RuntimeError, _NATIVE_BOOLEAN_FAILURE) as raised:
            bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID')
        return str(raised.exception)

    def make_tilted_cylinder_chain(self, angle=math.pi / 2, offset=(0, 0, 0)):
        obj = self.make_three_cylinder_chain()
        self.source_select('FACE', lambda face: face.normal.z > .9 and
                           abs(face.calc_center_median().x - 2.5) < .1)
        bpy.ops.mesh.select_linked()
        self.assertEqual(bpy.ops.transform.rotate(value=angle, orient_axis='X',
                                                 center_override=(2.5, 0, 1)), {'FINISHED'})
        if any(offset):
            self.assertEqual(bpy.ops.transform.translate(value=offset), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        return obj

    def test_native_analytic_chain_publish_reload_and_move(self):
        for spacing in (1.0, 1.25):
            with self.subTest(spacing=spacing):
                self.setUp()
                obj = self.make_three_cylinder_chain(spacing)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                self.assertEqual(obj.mode, 'EDIT')
                self.assertEqual(len(bpy.context.scene.objects), 1)
                self.assertEqual(tuple(bpy.context.tool_settings.mesh_select_mode),
                                 (False, False, True))
                self.assertEqual(obj.data.solid_faces_count, 8)
                self.assertTrue(all(face.select for face in bmesh.from_edit_mesh(obj.data).faces))
                overlap = 2 * math.acos(spacing / 2) - .5 * spacing * math.sqrt(4 - spacing * spacing)
                expected = 2 * (3 * math.pi - 2 * overlap)
                actual = self.volume(obj)
                self.assertAlmostEqual(actual, expected, delta=.06)
                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.transform.translate(value=(.25, .5, .125)), {'FINISHED'})
                self.assertAlmostEqual(self.volume(obj), actual, delta=1e-4)
                bpy.ops.object.mode_set(mode='OBJECT')
                with tempfile.TemporaryDirectory() as directory:
                    path = os.path.join(directory, 'native-analytic-chain.blend')
                    bpy.ops.wm.save_as_mainfile(filepath=path)
                    bpy.ops.wm.open_mainfile(filepath=path)
                    obj = bpy.context.object
                    self.assertTrue(obj.data.is_solid_model)
                    self.assertAlmostEqual(self.volume(obj), actual, delta=1e-4)
                    bpy.ops.object.mode_set(mode='EDIT')
                    self.source_select('FACE', lambda face: True)
                    self.assertEqual(bpy.ops.solid.duplicate_move(
                        TRANSFORM_OT_translate={'value': (3.375, 0, 0)}), {'FINISHED'})
                    self.source_select('FACE', lambda face: True)
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                     {'FINISHED'})
                    self.assertGreater(self.volume(obj), actual)

    def test_native_analytic_diagonal_chain(self):
        obj = self.make_three_cylinder_chain(1.25, .5)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.mode, 'EDIT')
        self.assertEqual(obj.data.solid_faces_count, 8)
        self.assertEqual(len(bpy.context.scene.objects), 1)
        distance = math.hypot(1.25, .5)
        overlap = 2 * math.acos(distance / 2) - .5 * distance * math.sqrt(4 - distance * distance)
        self.assertAlmostEqual(self.volume(obj), 2 * (3 * math.pi - 2 * overlap), delta=.06)
        self.assertTrue(all(face.select for face in bmesh.from_edit_mesh(obj.data).faces))
        before = self.volume(obj)
        self.assertEqual(bpy.ops.transform.translate(value=(.25, .5, .125)), {'FINISHED'})
        self.assertAlmostEqual(self.volume(obj), before, delta=1e-4)
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-diagonal-boolean.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            self.assertTrue(bpy.context.object.data.is_solid_model)
            self.assertAlmostEqual(self.volume(bpy.context.object), before, delta=1e-4)

    def test_native_analytic_tight_diagonal_chain(self):
        obj = self.make_three_cylinder_chain(.5, .3)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.mode, 'EDIT')
        self.assertEqual(len(bpy.context.scene.objects), 1)
        self.assertTrue(obj.data.is_solid_model)
        distance = math.hypot(.5, .3)
        overlap = 2 * math.acos(distance / 2) - .5 * distance * math.sqrt(4 - distance * distance)
        # For equal disks with collinear centers, the nonadjacent lens lies inside
        # the middle disk. Its pair and triple terms cancel in inclusion-exclusion.
        self.assertAlmostEqual(self.volume(obj), 2 * (3 * math.pi - 2 * overlap), delta=.06)
        bm = bmesh.from_edit_mesh(obj.data)
        self.assertTrue(all(edge.is_manifold for edge in bm.edges))
        self.assertTrue(all(face.select for face in bm.faces))
        before = self.volume(obj)
        self.assertEqual(bpy.ops.transform.translate(value=(.25, .5, .125)), {'FINISHED'})
        self.assertAlmostEqual(self.volume(obj), before, delta=1e-4)
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-tight-diagonal-boolean.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            self.assertTrue(bpy.context.object.data.is_solid_model)
            self.assertAlmostEqual(self.volume(bpy.context.object), before, delta=1e-4)

    def test_native_analytic_rotated_chain(self):
        obj = self.make_three_cylinder_chain(1.25)
        scene = bpy.context.scene
        old_pivot = scene.tool_settings.transform_pivot_point
        old_cursor = scene.cursor.location.copy()
        try:
            scene.tool_settings.transform_pivot_point = 'CURSOR'
            scene.cursor.location = (0, 0, 0)
            self.assertEqual(bpy.ops.transform.rotate(value=math.atan2(.8, .6), orient_axis='X'), {'FINISHED'})
        finally:
            scene.tool_settings.transform_pivot_point = old_pivot
            scene.cursor.location = old_cursor
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.mode, 'EDIT')
        self.assertEqual(len(bpy.context.scene.objects), 1)
        self.assertTrue(obj.data.is_solid_model)
        distance = 1.25
        overlap = 2 * math.acos(distance / 2) - .5 * distance * math.sqrt(4 - distance * distance)
        self.assertAlmostEqual(self.volume(obj), 2 * (3 * math.pi - 2 * overlap), delta=.06)
        bm = bmesh.from_edit_mesh(obj.data)
        self.assertTrue(all(edge.is_manifold for edge in bm.edges))
        self.assertTrue(all(face.select for face in bm.faces))
        before = self.volume(obj)
        self.assertEqual(bpy.ops.transform.translate(value=(.25, .5, .125)), {'FINISHED'})
        self.assertAlmostEqual(self.volume(obj), before, delta=1e-4)
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-rotated-boolean.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            self.assertTrue(bpy.context.object.data.is_solid_model)
            self.assertAlmostEqual(self.volume(bpy.context.object), before, delta=1e-4)

    def test_native_analytic_tilted_diagonal_reuse(self):
        obj = self.make_three_cylinder_chain(.5, .3)
        self.assertEqual(bpy.ops.transform.rotate(value=math.atan2(.8, .6), orient_axis='X',
                                                center_override=(0, 0, 0)), {'FINISHED'})
        # Select complete first/second bodies; keep the third in the same native
        # object so the common transform remains meaningful across publication.
        bm = bmesh.from_edit_mesh(obj.data)
        pending = set(bm.faces)
        chosen = set()
        while pending:
            component = {pending.pop()}
            stack = list(component)
            while stack:
                face = stack.pop()
                for edge in face.edges:
                    for neighbor in edge.link_faces:
                        if neighbor in pending:
                            pending.remove(neighbor)
                            component.add(neighbor)
                            stack.append(neighbor)
            vertices = {vertex for face in component for vertex in face.verts}
            center_x = (min(vertex.co.x for vertex in vertices) + max(vertex.co.x for vertex in vertices)) / 2
            if center_x < .75:
                chosen.update(component)
        self.source_select('FACE', lambda face: face in chosen)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        before = self.volume(obj)
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-common-frame-boolean.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            obj = bpy.context.object
            self.assertAlmostEqual(self.volume(obj), before, delta=1e-4)
            bpy.ops.object.mode_set(mode='EDIT')
            self.source_select('FACE', lambda face: True)
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
            distance = math.hypot(.5, .3)
            overlap = 2 * math.acos(distance / 2) - .5 * distance * math.sqrt(4 - distance * distance)
            self.assertAlmostEqual(self.volume(obj), 2 * (3 * math.pi - 2 * overlap), delta=.06)
            self.assertEqual(obj.mode, 'EDIT')
            self.assertEqual(len(bpy.context.scene.objects), 1)
            self.assertTrue(all(edge.is_manifold for edge in bmesh.from_edit_mesh(obj.data).edges))
            self.source_select('FACE', lambda face: True)
            before = self.volume(obj)
            self.assertEqual(bpy.ops.transform.translate(value=(.25, .5, .125)), {'FINISHED'})
            self.assertAlmostEqual(self.volume(obj), before, delta=1e-4)

    def test_native_analytic_duplicate_tilted_result(self):
        obj = self.make_three_cylinder_chain(1.25)
        self.assertEqual(bpy.ops.transform.rotate(value=math.atan2(.8, .6), orient_axis='X',
                                                center_override=(0, 0, 0)), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        pending = set(bm.faces)
        chosen = set()
        while pending:
            component = {pending.pop()}
            stack = list(component)
            while stack:
                face = stack.pop()
                for edge in face.edges:
                    for neighbor in edge.link_faces:
                        if neighbor in pending:
                            pending.remove(neighbor)
                            component.add(neighbor)
                            stack.append(neighbor)
            vertices = {vertex for face in component for vertex in face.verts}
            center_x = (min(vertex.co.x for vertex in vertices) + max(vertex.co.x for vertex in vertices)) / 2
            if center_x < 2:
                chosen.update(component)
        self.source_select('FACE', lambda face: face in chosen)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.duplicate_move(
            TRANSFORM_OT_translate={'value': (.625, 0, 0)}), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-copied-tilted-boolean.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            obj = bpy.context.object
            bpy.ops.object.mode_set(mode='EDIT')
            self.source_select('FACE', lambda face: True)
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
            distance = .625
            overlap = 2 * math.acos(distance / 2) - .5 * distance * math.sqrt(4 - distance * distance)
            # Five equally spaced collinear disks: nonadjacent overlaps cancel
            # the corresponding higher-order terms in inclusion-exclusion.
            self.assertAlmostEqual(self.volume(obj), 2 * (5 * math.pi - 4 * overlap), delta=.09)
            self.assertEqual(obj.mode, 'EDIT')
            self.assertEqual(len(bpy.context.scene.objects), 1)
            self.assertTrue(obj.data.is_solid_model)
            bm = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_manifold for edge in bm.edges))
            self.assertTrue(all(face.select for face in bm.faces))

    def test_native_boolean_with_a_newly_filled_sketch(self):
        bpy.ops.solid.sketch_add(type='RECTANGLE', size=1)
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.transform.resize(value=(-1, 1, 2),
                                                 center_override=(0, 0, 0)), {'FINISHED'})
        self.assertEqual(bpy.ops.transform.translate(value=(.25, -.5, .75)), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_line(
            points='-.25 -1.5 .75 1.75 -1.5 .75 1.75 .5 .75 -.25 .5 .75 -.25 -1.5 .75'),
            {'FINISHED'})
        self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-filled-boolean-sketch.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            obj = bpy.context.object
            bpy.ops.object.mode_set(mode='EDIT')
            self.assertEqual(bpy.ops.solid.extrude(distance=4), {'FINISHED'})
            self.assertEqual(obj.data.solid_faces_count, 12)
            self.source_select('FACE', lambda face: True)
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assertAlmostEqual(self.volume(obj), 20, places=5)
            self.assertTrue(all(edge.is_manifold for edge in bmesh.from_edit_mesh(obj.data).edges))
            self.assertEqual(obj.mode, 'EDIT')
            self.assertEqual(len(bpy.context.scene.objects), 1)

    def test_native_drawing_on_transformed_solid_and_reload(self):
        cases = (
            ('line', '4 4 .75 4 6 .75', {}, 2, 1),
            ('arc', '4 4 .75 5 4 .75', {'mode': 'CENTER', 'sweep': math.pi, 'preview_points': 4}, 5, 4),
            ('circle', '4 4 .75 5 4 .75', {'mode': 'CENTER', 'preview_points': 4}, 4, 4),
            ('ellipse', '4 4 .75 6 4 .75 4 5 .75', {'preview_points': 4}, 4, 4),
        )
        for kind, points, options, added_vertices, added_edges in cases:
            with self.subTest(kind=kind):
                self.setUp()
                bpy.ops.solid.sketch_add(type='RECTANGLE', size=1)
                self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
                obj = bpy.context.object
                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.transform.resize(value=(-1, 1, 2),
                                                        center_override=(0, 0, 0)), {'FINISHED'})
                self.assertEqual(bpy.ops.transform.translate(value=(.25, -.5, .75)), {'FINISHED'})
                original = set(self.mesh_signature(obj))
                before = self.native_counts(obj)
                self.assertEqual(getattr(bpy.ops.curve, 'draw_' + kind)(points=points, **options), {'FINISHED'})
                self.assertEqual(self.native_counts(obj),
                                 (before[0] + added_vertices, before[1] + added_edges, before[2]))
                self.source_select('EDGE', lambda edge: all(vertex.co.x > 1.5 for vertex in edge.verts))
                self.assertEqual(bpy.ops.solid.extrude(offset=(0, 0, .5)), {'FINISHED'})
                bpy.ops.object.mode_set(mode='OBJECT')
                with tempfile.TemporaryDirectory() as directory:
                    path = os.path.join(directory, 'native-inserted-' + kind + '.blend')
                    bpy.ops.wm.save_as_mainfile(filepath=path)
                    bpy.ops.wm.open_mainfile(filepath=path)
                    obj = bpy.context.object
                    bpy.ops.object.mode_set(mode='EDIT')
                    self.assertEqual(bpy.ops.solid.extrude(offset=(0, 0, .5)), {'FINISHED'})
                    self.assertEqual(self.native_counts(obj),
                                     (before[0] + 3 * added_vertices,
                                      before[1] + added_edges + 2 * (added_edges + added_vertices),
                                      before[2] + 2 * added_edges))
                    self.assertTrue(original.issubset(set(self.mesh_signature(obj))))
                    bm = bmesh.from_edit_mesh(obj.data)
                    self.assertGreaterEqual(sum(edge.select for edge in bm.edges), added_edges)
                    self.assertTrue(all(abs(vertex.co.z - 1.75) < 1e-5
                                        for edge in bm.edges if edge.select for vertex in edge.verts))
                    self.assertEqual(obj.mode, 'EDIT')
                    self.assertEqual(len(bpy.context.scene.objects), 1)
                    self.assertTrue(obj.data.is_solid_model)

    def test_native_rotated_edge_sweep_and_reload(self):
        bpy.ops.solid.sketch_add(type='LINE', size=1)
        obj = bpy.context.object
        self.source_select('EDGE', lambda edge: True)
        self.assertEqual(bpy.ops.transform.rotate(value=math.atan2(.8, .6), orient_axis='Z',
                                                center_override=(0, 0, 0)), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(offset=(0, 0, .5)), {'FINISHED'})
        self.assertEqual(self.native_counts(obj), (4, 4, 1))
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-rotated-edge-sweep.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            obj = bpy.context.object
            bpy.ops.object.mode_set(mode='EDIT')
            self.assertEqual(bpy.ops.solid.extrude(offset=(0, 0, .5)), {'FINISHED'})
            self.assertEqual(self.native_counts(obj), (6, 7, 2))
            bm = bmesh.from_edit_mesh(obj.data)
            self.assertEqual(sum(edge.select for edge in bm.edges), 1)
            for vertex in bm.verts:
                self.assertAlmostEqual(abs(vertex.co.x), .6, delta=1e-5)
                self.assertAlmostEqual(abs(vertex.co.y), .8, delta=1e-5)
                self.assertAlmostEqual(vertex.co.y, vertex.co.x * 4 / 3, delta=1e-5)
                self.assertAlmostEqual(vertex.co.z * 2, round(vertex.co.z * 2), delta=1e-5)
            self.assertEqual(obj.mode, 'EDIT')
            self.assertEqual(len(bpy.context.scene.objects), 1)
            self.assertTrue(obj.data.is_solid_model)

    def test_native_analytic_cap_extrusion(self):
        obj = self.make_three_cylinder_chain(1.0)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        before = self.volume(obj)
        self.source_select('FACE', lambda face: face.normal.z > .9 and
                           all(abs(vertex.co.z - 2) < 1e-5 for vertex in face.verts))
        self.assertTrue(any(face.select for face in bmesh.from_edit_mesh(obj.data).faces))
        self.assertEqual(bpy.ops.solid.extrude(distance=.25), {'FINISHED'})
        self.assertEqual(obj.mode, 'EDIT')
        self.assertTrue(obj.data.is_solid_model)
        self.assertAlmostEqual(self.volume(obj), before * 1.125, delta=.06)

    def check_rotated_boolean_cap_sweep_and_reload(self, translation):
        obj = self.make_three_cylinder_chain(1.0)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        before = self.volume(obj)
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.transform.rotate(value=math.atan2(.8, .6), orient_axis='Z',
                                                center_override=(0, 0, 0)), {'FINISHED'})
        if any(translation):
            self.assertEqual(bpy.ops.transform.translate(value=translation), {'FINISHED'})
        self.source_select('FACE', lambda face: face.normal.z > .9 and
                           all(abs(vertex.co.z - (2 + translation[2])) < 1e-5 for vertex in face.verts))
        self.assertEqual(bpy.ops.solid.extrude(distance=.25), {'FINISHED'})
        self.assertAlmostEqual(self.volume(obj), before * 1.125, delta=.06)
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-rotated-boolean-cap-sweep.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            obj = bpy.context.object
            bpy.ops.object.mode_set(mode='EDIT')
            self.assertEqual(bpy.ops.solid.extrude(distance=.25), {'FINISHED'})
            self.assertAlmostEqual(self.volume(obj), before * 1.25, delta=.06)
            bm = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_manifold for edge in bm.edges))
            self.assertTrue(any(face.select for face in bm.faces))
            self.assertTrue(all(abs(vertex.co.z - (2.5 + translation[2])) < 1e-5
                                for face in bm.faces if face.select for vertex in face.verts))
            self.assertEqual(obj.mode, 'EDIT')
            self.assertEqual(len(bpy.context.scene.objects), 1)
            self.assertTrue(obj.data.is_solid_model)

    def test_native_rotated_boolean_cap_sweep_and_reload(self):
        self.check_rotated_boolean_cap_sweep_and_reload((0, 0, 0))

    def test_native_rotated_translated_boolean_cap_sweep_and_reload(self):
        self.check_rotated_boolean_cap_sweep_and_reload((.25, -.5, .75))

    def test_native_analytic_undo_redo(self):
        self.make_three_cylinder_chain(1.0)
        previous = bpy.context.preferences.edit.use_global_undo
        try:
            bpy.context.preferences.edit.use_global_undo = True
            self.assertEqual(bpy.ops.ed.undo_push(message='Before native analytic Boolean'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
            self.assertEqual(bpy.context.object.data.solid_faces_count, 8)
            self.assertEqual(bpy.ops.ed.undo_push(message='After native analytic Boolean'), {'FINISHED'})
            self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
            self.assertEqual(bpy.context.object.mode, 'EDIT')
            self.assertEqual(bpy.context.object.data.solid_faces_count, 9)
            self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
            self.assertEqual(bpy.context.object.mode, 'EDIT')
            self.assertEqual(bpy.context.object.data.solid_faces_count, 8)
            self.assertTrue(bpy.context.object.data.is_solid_model)
            self.assertGreater(self.volume(bpy.context.object), 0)
        finally:
            bpy.context.preferences.edit.use_global_undo = previous

    def check_recut_reopened_solid_cavity(self, sketch, radius, offset, volume, cut_volume,
                                        delta):
        self.assertEqual(bpy.ops.solid.sketch_add(type=sketch, size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        obj = bpy.context.object
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.duplicate(), {'FINISHED'})
        self.assertEqual(bpy.ops.transform.resize(value=(radius, radius, .5),
                                                  center_override=(0, 0, 1)), {'FINISHED'})
        if offset:
            self.assertEqual(bpy.ops.transform.translate(value=offset), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        mesh = bmesh.from_edit_mesh(obj.data)
        inner_cap = next(face for face in mesh.faces
                         if all(vertex.co.z == 1.5 for vertex in face.verts))
        mesh.select_history.clear()
        mesh.select_history.add(inner_cap)
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'),
                         {'FINISHED'})
        self.assertAlmostEqual(self.volume(obj), volume, delta=delta)

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-solid-cavity.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            obj = bpy.context.object
            if obj.mode != 'EDIT':
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertAlmostEqual(self.volume(obj), volume, delta=delta)

        self.assertEqual(bpy.ops.curve.draw_line(
            points='-4 -4 .75 4 -4 .75 4 4 .75 -4 4 .75 -4 -4 .75'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=.5), {'FINISHED'})
        self.source_select('FACE', lambda face: any(
            abs(vertex.co.x) > .97 or abs(vertex.co.y) > .97 for vertex in face.verts))
        faces = bmesh.from_edit_mesh(obj.data).faces
        self.assertGreater(sum(face.select for face in faces), 0)
        self.assertTrue(any(not face.select for face in faces))
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                         {'FINISHED'})
        self.assertAlmostEqual(self.volume(obj), cut_volume, delta=delta)
        self.assertTrue(all(edge.is_contiguous for edge in bmesh.from_edit_mesh(obj.data).edges))

    def test_recut_reopened_solid_cavity_from_outer_selection(self):
        self.check_recut_reopened_solid_cavity('RECTANGLE', .5, None, 7, 1.5, 1e-6)

    def test_recut_reopened_wide_circular_cavity_from_outer_selection(self):
        radius = .8
        self.check_recut_reopened_solid_cavity(
            'CIRCLE', radius, (.125, .0625, 0), (2 - radius**2) * math.pi,
            .5 * (1 - radius**2) * math.pi, .01)

    def test_disjoint_box_intersection_keeps_empty_solid_in_edit_face_mode(self):
        bpy.ops.solid.sketch_add(type='RECTANGLE', size=1)
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        obj = bpy.context.object
        self.source_select('FACE', lambda face: True)
        self.assertEqual(
            bpy.ops.solid.duplicate_move(TRANSFORM_OT_translate={'value': (4, 0, 0)}),
            {'FINISHED'})
        self.source_select('FACE', lambda face: True)

        self.assertEqual(
            bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.mode, 'EDIT')
        self.assertEqual(tuple(bpy.context.tool_settings.mesh_select_mode), (False, False, True))
        self.assertEqual(obj.data.solid_faces_count, 0,
                         'Disjoint native intersection should publish an empty Solid model')

    @staticmethod
    def painted_box_uv(point, material, layer):
        x, y, z = point
        return x + .125 * y + 2 * material + layer, z + .25 * y - layer

    def make_painted_box_pair(self, shift):
        self.assertEqual(bpy.ops.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.duplicate_move(
            TRANSFORM_OT_translate={'value': (shift, 0, 0)}), {'FINISHED'})
        obj = bpy.context.object
        self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
        mesh = obj.data
        for name in ('Left Solid', 'Right Solid'):
            mesh.materials.append(bpy.data.materials.new(name))
        for polygon in mesh.polygons:
            polygon.material_index = int(polygon.center.x > shift / 2)
        for layer, name in enumerate(('AuthoredUV', 'DetailUV')):
            coords = mesh.uv_layers.new(name=name, do_init=False).uv
            for polygon in mesh.polygons:
                for corner in polygon.loop_indices:
                    point = mesh.vertices[mesh.loops[corner].vertex_index].co
                    coords[corner].vector = self.painted_box_uv(point, polygon.material_index, layer)
        mesh.uv_layers.active = mesh.uv_layers['DetailUV']
        mesh.uv_layers['AuthoredUV'].active_render = True
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        return obj

    def test_planar_union_preserves_materials_and_uvs(self):
        for shift in (1.25, 4):
            with self.subTest(shift=shift):
                self.setUp()
                obj = self.make_painted_box_pair(shift)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                edit_mesh = bmesh.from_edit_mesh(obj.data)
                self.assertTrue(all(edge.is_contiguous for edge in edit_mesh.edges))
                self.assertAlmostEqual(edit_mesh.calc_volume(signed=True),
                                       16 - max(0, 2 - shift) * 4, places=5)
                self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})

                def verify(data):
                    self.assertEqual({p.material_index for p in data.polygons}, {0, 1})
                    self.assertEqual(data.uv_layers.active.name, 'DetailUV')
                    self.assertTrue(data.uv_layers['AuthoredUV'].active_render)
                    for layer, name in enumerate(('AuthoredUV', 'DetailUV')):
                        coords = data.uv_layers[name].uv
                        for polygon in data.polygons:
                            for corner in polygon.loop_indices:
                                point = data.vertices[data.loops[corner].vertex_index].co
                                expected = self.painted_box_uv(point, polygon.material_index, layer)
                                for actual, value in zip(coords[corner].vector, expected):
                                    self.assertAlmostEqual(actual, value, delta=2e-6)

                verify(obj.data)
                with tempfile.TemporaryDirectory() as directory:
                    path = os.path.join(directory, 'solid-boolean-appearance.blend')
                    self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                    verify(bpy.context.object.data)

    def test_extrude_painted_boolean_cap_and_restore_uvs(self):
        self.make_painted_box_pair(1.25)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                         {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.transform.translate(value=(0, 0, .5)), {'FINISHED'})
        self.source_select('FACE',
                           lambda face: all(v.co.z == 2.5 for v in face.verts) and
                           face.calc_center_median().x > 1)

        def verify(extruded):
            obj = bpy.context.object
            self.assertTrue(obj.data.is_solid_model)
            self.assertEqual(obj.data.uv_layers.active.name, 'DetailUV')
            self.assertTrue(obj.data.uv_layers['AuthoredUV'].active_render)
            bm = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_contiguous for edge in bm.edges))
            self.assertAlmostEqual(bm.calc_volume(signed=True), 14 if extruded else 13, places=5)
            self.assertEqual({face.material_index for face in bm.faces}, {0, 1})
            cap_count = wall_count = 0
            for face in bm.faces:
                top = [v.co.z > 2.5 for v in face.verts]
                moved_cap = all(top)
                new_wall = any(top) and not moved_cap
                if moved_cap or new_wall:
                    self.assertEqual(face.material_index, 1)
                cap_count += int(moved_cap)
                wall_count += int(new_wall)
                for layer, name in enumerate(('AuthoredUV', 'DetailUV')):
                    uv_data = bm.loops.layers.uv.get(name)
                    self.assertIsNotNone(uv_data)
                    if new_wall:
                        self.assertEqual({tuple(loop[uv_data].uv) for loop in face.loops},
                                         {(0, 0), (0, 1), (1, 0), (1, 1)})
                        continue
                    for loop in face.loops:
                        x, y, z = loop.vert.co
                        old_point = (x, y, z - (.75 if moved_cap else .5))
                        expected = self.painted_box_uv(old_point, face.material_index, layer)
                        for actual, value in zip(loop[uv_data].uv, expected):
                            self.assertAlmostEqual(actual, value, delta=2e-6)
            self.assertEqual((cap_count, wall_count), (1, 4) if extruded else (0, 0))

        prefs = bpy.context.preferences.edit
        previous = prefs.use_global_undo
        try:
            prefs.use_global_undo = True
            self.assertEqual(bpy.ops.ed.undo_push(message='Before painted extrusion'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.extrude(distance=.25), {'FINISHED'})
            verify(True)
            self.assertEqual(bpy.ops.ed.undo_push(message='After painted extrusion'), {'FINISHED'})
            self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
            verify(False)
            self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
            verify(True)
        finally:
            prefs.use_global_undo = previous

        self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'painted-extruded-boolean.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        verify(True)

    def test_mirror_painted_boolean_keeps_corner_uvs(self):
        obj = self.make_painted_box_pair(1.25)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                         {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.transform.resize(
            value=(-1, 1, 1), center_override=(0, 0, 0)), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        self.assertTrue(all(edge.is_contiguous for edge in bm.edges))
        self.assertAlmostEqual(bm.calc_volume(signed=True), 13, places=5)
        self.assertEqual({face.material_index for face in bm.faces}, {0, 1})
        for layer, name in enumerate(('AuthoredUV', 'DetailUV')):
            uv = bm.loops.layers.uv.get(name)
            self.assertIsNotNone(uv)
            for face in bm.faces:
                for loop in face.loops:
                    x, y, z = loop.vert.co
                    expected = self.painted_box_uv((-x, y, z), face.material_index, layer)
                    for actual, value in zip(loop[uv].uv, expected):
                        self.assertAlmostEqual(actual, value, delta=2e-6)

    def test_mixed_boolean_preserves_cylinder_uvs_and_cutter_material(self):
        common = 2 * (math.acos(.25) - .25 * math.sqrt(1 - .25**2))
        cases = [
            (0, .25, 2.25, 0, 'UNION', 8 + 2 * math.pi - common, False),
            (0, .25, 2.25, 0, 'SUBTRACT', 2 * math.pi - common, False),
            (0, .25, 2.25, 0, 'INTERSECT', common, False),
            (0, .25, 2.25, 0, 'SPLIT', 2 * math.pi, False),
        ]

        # Tilt around Y. The box's Y sides still touch the cylinder exactly.
        for tilt, left, right, bottom in ((.3125, -1.7, .3, .25),
                                          (.375, -.5, 1.5, -.75),
                                          (.5, -1, 1, -.25)):
            c, s = math.cos(tilt), math.sin(tilt)
            overlap = 0
            samples = 8192
            for sample in range(samples):
                x = -1 + (sample + .5) * 2 / samples
                low = max(0, 1 + (left - c * x) / s, 1 + (bottom - 1 + s * x) / c)
                high = min(2, 1 + (right - c * x) / s, 1 + (bottom + 1 + s * x) / c)
                overlap += 4 * math.sqrt(1 - x * x) * max(0, high - low) / samples
            cases.extend([
                (tilt, left, right, bottom, 'UNION', 8 + 2 * math.pi - overlap, False),
                (tilt, left, right, bottom, 'SUBTRACT', 2 * math.pi - overlap, False),
                (tilt, left, right, bottom, 'SUBTRACT', 8 - overlap, True),
                (tilt, left, right, bottom, 'INTERSECT', overlap, False),
                (tilt, left, right, bottom, 'SPLIT', 2 * math.pi, False),
                (tilt, left, right, bottom, 'SPLIT', 8, True),
            ])

        def wall(face):
            normal = face.normal
            return face.material_index == 0 and abs(s * normal.x + c * normal.z) < .5

        def uv_for(face, point):
            x, y, z = point
            if wall(face):
                center = face.calc_center_median()
                angle = math.atan2(center.y, c * center.x - s * (center.z - 1))
                native_angle = math.atan2(y, c * x - s * (z - 1))
                return (angle + math.remainder(native_angle - angle, math.tau),
                        1 + s * x + c * (z - 1))
            return (x + y / 8 + 2 * face.material_index, z + y / 8)

        for tilt, left, right, bottom, operation, volume, swap in cases:
            with self.subTest(operation=operation, tilt=tilt, swap=swap):
                c, s = math.cos(tilt), math.sin(tilt)
                self.setUp()
                self.assertEqual(bpy.ops.solid.sketch_add(type='CIRCLE', size=1), {'FINISHED'})
                self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
                obj = bpy.context.object
                if tilt:
                    self.source_select('FACE', lambda face: True)
                    self.assertEqual(bpy.ops.transform.rotate(
                        value=tilt, orient_axis='Y', center_override=(0, 0, 1)), {'FINISHED'})
                self.source_select('FACE', lambda face: False)
                self.assertEqual(bpy.ops.curve.draw_line(points=(
                    f'{left} -1 {bottom} {right} -1 {bottom} {right} 1 {bottom} '
                    f'{left} 1 {bottom} {left} -1 {bottom}')), {'FINISHED'})
                self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
                self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
                self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
                obj.data.materials.append(bpy.data.materials.new('Cylinder'))
                obj.data.materials.append(bpy.data.materials.new('Box'))
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                self.source_select('FACE', lambda face: True)
                bm = bmesh.from_edit_mesh(obj.data)
                components = self.connected_mesh_components(bm)
                self.assertEqual(len(components), 2)
                cutter = next(part for part in components
                              if sum(v.co.y == -1 for v in bm.verts if v.index in part) >= 4)
                layer = bm.loops.layers.uv.new('Cylinder texture')
                for face in bm.faces:
                    face.material_index = int(face.verts[0].index in cutter)
                    for loop in face.loops:
                        loop[layer].uv = uv_for(face, loop.vert.co)
                cutter_material = 0 if operation == 'SPLIT' and swap else 1
                active = next(face for face in bm.faces if face.material_index == cutter_material)
                bm.faces.active = active
                bm.select_history.clear()
                bm.select_history.add(active)
                bmesh.update_edit_mesh(obj.data)

                self.assertEqual(bpy.ops.solid.boolean(
                    operation_mode=operation, solver='SOLID',
                    swap_subtract=operation == 'SUBTRACT' and swap), {'FINISHED'})
                bm = bmesh.from_edit_mesh(obj.data)
                self.assertTrue(all(edge.is_contiguous for edge in bm.edges))
                self.assertAlmostEqual(bm.calc_volume(signed=True), volume, delta=.02)
                self.assertEqual({face.material_index for face in bm.faces}, {0, 1})
                layer = bm.loops.layers.uv.get('Cylinder texture')
                self.assertIsNotNone(layer)
                self.assertTrue(any(wall(face) for face in bm.faces))
                for face in bm.faces:
                    for loop in face.loops:
                        u, v = loop[layer].uv
                        expected_u, expected_v = uv_for(face, loop.vert.co)
                        difference = u - expected_u
                        if wall(face):
                            difference = math.remainder(difference, math.tau)
                        corner = (tuple(loop.vert.co), tuple(face.normal), face.material_index)
                        self.assertAlmostEqual(difference, 0, delta=2e-5, msg=str(corner))
                        self.assertAlmostEqual(v, expected_v, delta=2e-5, msg=str(corner))

    def test_recut_saved_box_through_tangent_cylinder_groove(self):
        self.assertEqual(bpy.ops.solid.sketch_add(type='CIRCLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.transform.rotate(
            value=.375, orient_axis='Y', center_override=(0, 0, 1)), {'FINISHED'})
        self.source_select('FACE', lambda face: False)
        self.assertEqual(bpy.ops.curve.draw_line(points=(
            '-.5 -1 -.75 1.5 -1 -.75 1.5 1 -.75 -.5 1 -.75 -.5 -1 -.75')),
            {'FINISHED'})
        self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.select_boolean_cutter(1, -1)
        self.assertEqual(bpy.ops.solid.boolean(
            operation_mode='SUBTRACT', solver='SOLID', swap_subtract=True,
            limited_dissolve=True), {'FINISHED'})
        before = self.volume(bpy.context.object)
        self.assertAlmostEqual(before, 4.9118, delta=.02)

        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'reverse-tangent-contact.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.context.object
        self.assertTrue(obj.data.is_solid_model)
        self.assertAlmostEqual(self.volume(obj), before, delta=1e-7)
        bpy.ops.object.mode_set(mode='EDIT')
        self.source_select('FACE', lambda face: False)
        self.assertEqual(bpy.ops.curve.draw_line(
            points='0 -2 -2 3 -2 -2 3 2 -2 0 2 -2 0 -2 -2'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=5), {'FINISHED'})
        self.select_boolean_cutter(1, -2)
        self.assertEqual(bpy.ops.solid.boolean(
            operation_mode='INTERSECT', solver='SOLID', limited_dissolve=True), {'FINISHED'})
        result = bmesh.from_edit_mesh(obj.data)
        # In this half of the stock, the groove reaches both side walls and the
        # top. The two corner pockets and the main piece have separate interiors.
        self.assertEqual(len(self.connected_mesh_components(result)), 3)
        self.assertTrue(all(edge.is_contiguous for edge in result.edges))
        self.assertTrue(all(vertex.is_manifold and vertex.co.x >= -1e-6
                            for vertex in result.verts))
        # The retained stock has volume 6 before subtracting the cylinder slice.
        # Independently integrating that slice gives about 1.89136.
        self.assertAlmostEqual(result.calc_volume(signed=True), 4.10864, delta=.02)

    def test_saved_sphere_corner_boolean_preserves_chart_uv(self):
        self.assertEqual(bpy.ops.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('VERT', lambda v: (v.co.x + 1)**2 + (v.co.y + 1)**2 +
                           v.co.z**2 < 1e-10)
        self.assertEqual(bpy.ops.solid.bevel(offset=.2, segments=3, vertices_only=True),
                         {'FINISHED'})
        self.source_select('FACE', lambda face: False)
        self.assertEqual(bpy.ops.curve.draw_line(points=(
            '-.96875 -.96875 .03125 -.875 -.96875 .03125 -.875 -.75 .03125 '
            '-.96875 -.75 .03125 -.96875 -.96875 .03125')), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=.34375), {'FINISHED'})
        obj = bpy.context.object
        self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
        for name in ('Flat', 'Cutter', 'Sphere'):
            obj.data.materials.append(bpy.data.materials.new(name))
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        bm.normal_update()
        components = self.connected_mesh_components(bm)
        self.assertEqual(len(components), 2)
        stock = max(components, key=len)
        uv_names = ('Corner texture', 'Side texture')
        layers = [bm.loops.layers.uv.new(name) for name in uv_names]

        def texture(point, material, layer):
            x, y, z = point
            if material == 2:
                # This relief is a .2 sphere centered on the original box vertex.
                x, y = x + 1, y + 1
                if layer == 1:
                    x, y, z = y, z, x
                return math.atan2(y, x), math.atan2(z, math.hypot(x, y))
            return x + y / 8 + 2 * material + layer, z + y / 8 - layer

        for face in bm.faces:
            if face.verts[0].index not in stock:
                face.material_index = 1
            elif sorted(map(abs, face.normal))[1] > 1e-5:
                face.material_index = 2
            for index, layer in enumerate(layers):
                for loop in face.loops:
                    loop[layer].uv = texture(loop.vert.co, face.material_index, index)
        bmesh.update_edit_mesh(obj.data)

        def reopen(path):
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})

        def verify(materials, volume):
            bm = bmesh.from_edit_mesh(bpy.context.object.data)
            self.assertTrue(all(edge.is_contiguous for edge in bm.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in bm.verts))
            self.assertEqual({face.material_index for face in bm.faces}, materials)
            # Box volume minus the integral of the retained spherical octant slice.
            self.assertAlmostEqual(bm.calc_volume(signed=True), volume, delta=5e-6)
            for index, name in enumerate(uv_names):
                layer = bm.loops.layers.uv.get(name)
                self.assertIsNotNone(layer)
                for face in bm.faces:
                    if face.material_index == 0:
                        continue
                    for loop in face.loops:
                        expected = texture(loop.vert.co, face.material_index, index)
                        for actual, value in zip(loop[layer].uv, expected):
                            self.assertAlmostEqual(actual, value, delta=3e-6)

        with tempfile.TemporaryDirectory() as directory:
            reopen(os.path.join(directory, 'painted-sphere-boolean-input.blend'))
            self.source_select('FACE', lambda face: True)
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                             {'FINISHED'})
            verify({1, 2}, .005575554)
            reopen(os.path.join(directory, 'painted-sphere-first-cut.blend'))
            verify({1, 2}, .005575554)
            self.source_select('FACE', lambda face: False)
            self.assertEqual(bpy.ops.curve.draw_line(points=(
                '-.9375 -1.25 -.25 0 -1.25 -.25 0 -.5 -.25 -.9375 -.5 -.25 -.9375 -1.25 -.25')),
                {'FINISHED'})
            self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.extrude(distance=1), {'FINISHED'})
            self.select_boolean_cutter(1, -1.25)
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                             {'FINISHED'})
            verify({0, 1, 2}, .003804371)

    def test_solid_boolean_across_beveled_spherical_corner(self):
        radius = .2
        x, y, z = .125, .25, .375
        bevel_volume = math.pi * radius**3 / 6
        # Slice the removed spherical octant in X. The Y and Z limits contain its full cross section.
        intersection = x * y * z - math.pi / 4 * (radius**2 * x - x**3 / 3)
        for operation, expected in (('INTERSECT', intersection),
                                    ('UNION', 16 - bevel_volume - intersection),
                                    ('SUBTRACT', 8 - intersection)):
            with self.subTest(operation=operation):
                self.setUp()
                self.assertEqual(bpy.ops.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
                self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
                obj = bpy.context.object
                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.solid.duplicate_move(
                    TRANSFORM_OT_translate={'value': (x - 2, y - 2, z - 2)}), {'FINISHED'})
                self.source_select('VERT', lambda v: (v.co.x + 1)**2 + (v.co.y + 1)**2 +
                                   v.co.z**2 < 1e-10)
                self.assertEqual(bpy.ops.solid.bevel(offset=radius, segments=3, vertices_only=True),
                                 {'FINISHED'})
                self.source_select('FACE', lambda face: True)
                self.assertGreater(obj.data.solid_faces_count, 12)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                 {'FINISHED'})
                self.assertEqual(obj.mode, 'EDIT')
                self.assertTrue(all(e.is_manifold for e in bmesh.from_edit_mesh(obj.data).edges))
                actual = self.volume(obj)
                self.assertAlmostEqual(actual, expected, delta=5e-6)
                bpy.ops.object.mode_set(mode='OBJECT')
                with tempfile.TemporaryDirectory() as directory:
                    path = os.path.join(directory, 'beveled-solid-boolean.blend')
                    bpy.ops.wm.save_as_mainfile(filepath=path)
                    bpy.ops.wm.open_mainfile(filepath=path)
                    obj = bpy.context.object
                    self.assertTrue(obj.data.is_solid_model)
                    self.assertAlmostEqual(self.volume(obj), actual, delta=1e-7)
                if operation == 'INTERSECT':
                    bpy.ops.object.mode_set(mode='EDIT')
                    bpy.ops.mesh.select_all(action='DESELECT')
                    self.assertEqual(bpy.ops.curve.draw_line(points=(
                        '-1.25 -1.25 -.125 -.90625 -1.25 -.125 -.90625 -.625 -.125 '
                        '-1.25 -.625 -.125 -1.25 -1.25 -.125')), {'FINISHED'})
                    self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
                    self.assertEqual(bpy.ops.solid.extrude(distance=.625), {'FINISHED'})
                    self.source_select('FACE', lambda face: True)
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                                     {'FINISHED'})
                    clipped_x = .09375
                    clipped_volume = (clipped_x * y * z - math.pi / 4 *
                                      (radius**2 * clipped_x - clipped_x**3 / 3))
                    self.assertAlmostEqual(self.volume(obj), clipped_volume, delta=5e-6)

    def test_planar_regions_publish_edit_and_reload(self):
        bpy.ops.solid.sketch_add(type='RECTANGLE', size=2)
        self.assertEqual(bpy.ops.solid.extrude(distance=4), {'FINISHED'})
        obj = bpy.context.object
        self.source_select('FACE', lambda face: True)
        self.assertEqual(
            bpy.ops.solid.duplicate_move(TRANSFORM_OT_translate={'value': (0, 0, 0)}),
            {'FINISHED'})
        self.assertEqual(bpy.ops.transform.resize(
            value=(.25, .25, .25), center_override=(0, 0, 2)), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.mode, 'EDIT')
        self.assertEqual(tuple(bpy.context.tool_settings.mesh_select_mode), (False, False, True))
        self.assertEqual(obj.data.solid_faces_count, 6)
        bm = bmesh.from_edit_mesh(obj.data)
        self.assertTrue(all(face.select for face in bm.faces))
        self.assertTrue(all(edge.is_manifold for edge in bm.edges))
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertAlmostEqual(self.volume(obj), 64, places=5)
        bpy.ops.object.mode_set(mode='EDIT')
        self.source_select('FACE', lambda face: all(abs(vertex.co.z - 4) < 1e-5
                                                   for vertex in face.verts))
        self.assertEqual(bpy.ops.solid.extrude(distance=.25), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertAlmostEqual(self.volume(obj), 68, places=5)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'planar-regions-edit.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            obj = bpy.context.object
            self.assertTrue(obj.data.is_solid_model)
            self.assertAlmostEqual(self.volume(obj), 68, places=5)

    def test_nonparallel_curved_boolean_in_edit_mode(self):
        obj = self.make_three_cylinder_chain()
        self.source_select('FACE', lambda face: face.normal.z > .9 and
                           abs(face.calc_center_median().x - 2.5) < .1)
        bpy.ops.mesh.select_linked()
        self.assertEqual(bpy.ops.transform.rotate(value=.4, orient_axis='X',
                                                 center_override=(2.5, 0, 1)), {'FINISHED'})
        self.source_select(
            'FACE',
            lambda face: ((abs(face.calc_center_median().x - 1.25) < .1 and
                           face.normal.z > .99) or
                          (abs(face.calc_center_median().x - 2.5) < .1 and
                           -math.sin(.4) * face.normal.y + math.cos(.4) * face.normal.z > .99)))
        bpy.ops.mesh.select_linked()
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertTrue(obj.data.is_solid_model)
        self.assertEqual(obj.data.solid_faces_count, 11)
        self.assertTrue(all(edge.is_manifold for edge in bmesh.from_edit_mesh(obj.data).edges))

    def test_perpendicular_analytic_chain_publish_reload_and_move(self):
        obj = self.make_tilted_cylinder_chain()
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertTrue(obj.data.is_solid_model)
        self.assertEqual(obj.mode, 'EDIT')
        self.assertEqual(len(bpy.context.scene.objects), 1)
        self.assertTrue(all(vert.is_manifold for vert in bmesh.from_edit_mesh(obj.data).verts))

        # The parallel cylinders share a circular lens. For the perpendicular
        # pair, a section at x is a rectangle formed by the two circular chords.
        spacing = 1.25
        parallel = 4 * math.acos(spacing / 2) - spacing * math.sqrt(4 - spacing ** 2)
        panels = 4096
        width = .75 / panels
        perpendicular = 0
        for i in range(panels):
            x = 1.5 + (i + .5) * width
            perpendicular += 4 * width * math.sqrt(
                (1 - (x - spacing) ** 2) * (1 - (x - 2 * spacing) ** 2))
        expected = 6 * math.pi - parallel - perpendicular
        volume = self.volume(obj)
        self.assertAlmostEqual(volume, expected, delta=.04)

        face_count = obj.data.solid_faces_count
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-perpendicular-chain.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            obj = bpy.context.object
            self.assertTrue(obj.data.is_solid_model)
            self.assertEqual(obj.data.solid_faces_count, face_count)
            bpy.ops.object.mode_set(mode='EDIT')
            self.source_select('FACE', lambda face: True)
            self.assertEqual(bpy.ops.transform.translate(value=(.25, .5, .125)), {'FINISHED'})
            self.assertAlmostEqual(self.volume(obj), volume, delta=1e-4)

    def test_oblique_analytic_chain_crosses_seam_and_original_rim(self):
        # Reference volumes from integrating the overlap of the finite
        # rectangular cylinder cross-sections along the X axis.
        cases = ((82, 0, 15.77833), (89, 0, 15.79206), (90, -.125, 15.80126))
        for angle, lift, expected in cases:
            with self.subTest(angle=angle, lift=lift):
                self.setUp()
                obj = self.make_tilted_cylinder_chain(math.radians(angle), offset=(0, 0, lift))
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                self.assertTrue(obj.data.is_solid_model)
                self.assertEqual(obj.mode, 'EDIT')
                bm = bmesh.from_edit_mesh(obj.data)
                self.assertTrue(all(edge.is_manifold for edge in bm.edges))
                self.assertTrue(all(vertex.is_manifold for vertex in bm.verts))
                self.assertAlmostEqual(self.volume(obj), expected, delta=.04)

    def make_perpendicular_cylinder_pair(self, offset=0, lateral_offset=0):
        # Sketch in the second cylinder's own plane to keep both axes exact.
        self.assertEqual(bpy.ops.solid.sketch_add(type='CIRCLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.assertEqual(bpy.ops.mesh.select_all(action='DESELECT'), {'FINISHED'})
        y = 1 + offset
        points = f'{lateral_offset} {y} 1 {1 + lateral_offset} {y} 1'
        self.assertEqual(bpy.ops.curve.draw_circle(points=points,
                                                   plane_normal=(0, -1, 0), preview_points=1),
                         {'FINISHED'})
        self.source_select('EDGE', lambda edge: all(v.co.y == y for v in edge.verts))
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.assertEqual(bpy.context.object.data.solid_faces_count, 6)
        bpy.ops.object.mode_set(mode='OBJECT')

    def select_boolean_cutter(self, axis, coordinate):
        self.source_select('FACE', lambda face: True)
        mesh = bpy.context.object.data
        bm = bmesh.from_edit_mesh(mesh)
        cutter = next(face for face in bm.faces if all(v.co[axis] == coordinate for v in face.verts))
        bm.faces.active = cutter
        bm.select_history.clear()
        bm.select_history.add(cutter)
        bmesh.update_edit_mesh(mesh, loop_triangles=False, destructive=False)

    @staticmethod
    def connected_mesh_components(bm):
        bm.verts.index_update()
        remaining = set(bm.verts)
        components = []
        while remaining:
            pending = [remaining.pop()]
            component = set()
            while pending:
                vertex = pending.pop()
                component.add(vertex.index)
                for edge in vertex.link_edges:
                    neighbor = edge.other_vert(vertex)
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        pending.append(neighbor)
            components.append(component)
        return components

    def test_centered_perpendicular_cylinders(self):
        self.make_perpendicular_cylinder_pair()

        # At fixed x, the intersection is a square of area 4*(1-x*x).
        common = 16 / 3
        cases = (('UNION', 1, 4 * math.pi - common, 1),
                 ('INTERSECT', 1, common, 1),
                 ('SUBTRACT', 1, 2 * math.pi - common, 4),
                 ('SUBTRACT', 2, 2 * math.pi - common, 4))

        def check_result(expected_volume, expected_shells):
            obj = bpy.context.object
            self.assertTrue(obj.data.is_solid_model)
            self.assertEqual(obj.mode, 'EDIT')
            bm = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_contiguous for edge in bm.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in bm.verts))
            self.assertAlmostEqual(bm.calc_volume(signed=True), expected_volume, delta=.04)
            shells = self.connected_mesh_components(bm)
            self.assertEqual(len(shells), expected_shells)
            return shells

        with tempfile.TemporaryDirectory() as directory:
            source = os.path.join(directory, 'centered-perpendicular-source.blend')
            bpy.ops.wm.save_as_mainfile(filepath=source)
            for operation, axis, expected_volume, expected_shells in cases:
                with self.subTest(operation=operation, cutter_axis=axis):
                    bpy.ops.wm.open_mainfile(filepath=source)
                    bpy.ops.object.mode_set(mode='EDIT')
                    self.select_boolean_cutter(axis, 1 if axis == 1 else 0)
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                     {'FINISHED'})
                    check_result(expected_volume, expected_shells)
                    if operation == 'SUBTRACT' and axis == 2:
                        path = os.path.join(directory, 'centered-perpendicular-difference.blend')
                        bpy.ops.object.mode_set(mode='OBJECT')
                        bpy.ops.wm.save_as_mainfile(filepath=path)
                        for piece_index in range(expected_shells):
                            bpy.ops.wm.open_mainfile(filepath=path)
                            bpy.ops.object.mode_set(mode='EDIT')
                            shells = check_result(expected_volume, expected_shells)
                            bm = bmesh.from_edit_mesh(bpy.context.object.data)
                            piece = sorted(shells, key=min)[piece_index]
                            seed = next(face for face in bm.faces if all(v.index in piece for v in face.verts))
                            seed_vertices = {v.index for v in seed.verts}
                            expected_points = [(v.co.x, v.co.y + (4 if v.index in piece else 0), v.co.z)
                                               for v in bm.verts]
                            expected_mesh = BVHTree.FromPolygons(
                                expected_points, [[v.index for v in f.verts] for f in bm.faces])
                            self.source_select('FACE', lambda face: {v.index for v in face.verts} == seed_vertices)
                            self.assertEqual(bpy.ops.mesh.select_linked(), {'FINISHED'})
                            self.assertEqual(bpy.ops.transform.translate(value=(0, 4, 0)), {'FINISHED'})
                            check_result(expected_volume, expected_shells)
                            moved = bmesh.from_edit_mesh(bpy.context.object.data)
                            actual_points = [tuple(v.co) for v in moved.verts]
                            actual_mesh = BVHTree.FromPolygons(
                                actual_points, [[v.index for v in f.verts] for f in moved.faces])
                            # Moving a piece can regenerate display samples on the same surface.
                            for points, reference in ((actual_points, expected_mesh),
                                                      (expected_points, actual_mesh)):
                                self.assertLess(max(reference.find_nearest(p)[3] for p in points), 2e-6)

    def test_axially_offset_perpendicular_cylinders(self):
        offset = .125
        self.make_perpendicular_cylinder_pair(offset)

        # At fixed x, the axial offset clips one side of the square overlap.
        panels = 4096
        step = 2 / panels
        overlap = 0
        for panel in range(panels):
            x = -1 + (panel + .5) * step
            radius = math.sqrt(1 - x*x)
            overlap += step * 2 * radius * (radius + min(radius, 1 - offset))

        def check_result(expected, shells):
            obj = bpy.context.object
            self.assertTrue(obj.data.is_solid_model)
            self.assertEqual(obj.mode, 'EDIT')
            bm = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_contiguous for edge in bm.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in bm.verts))
            self.assertAlmostEqual(bm.calc_volume(signed=True), expected, delta=.025)
            self.assertEqual(len(self.connected_mesh_components(bm)), shells)

        with tempfile.TemporaryDirectory() as directory:
            source = os.path.join(directory, 'axially-offset-source.blend')
            bpy.ops.wm.save_as_mainfile(filepath=source)
            cases = (('UNION', 4 * math.pi - overlap), ('INTERSECT', overlap),
                     ('SUBTRACT', 2 * math.pi - overlap))
            for operation, expected in cases:
                for axis, coordinate in ((1, 1 + offset), (2, 0)):
                    with self.subTest(operation=operation, cutter_axis=axis):
                        bpy.ops.wm.open_mainfile(filepath=source)
                        bpy.ops.object.mode_set(mode='EDIT')
                        self.select_boolean_cutter(axis, coordinate)
                        self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                         {'FINISHED'})
                        shells = 3 if operation == 'SUBTRACT' and axis == 2 else 1
                        check_result(expected, shells)
                        if operation in {'UNION', 'SUBTRACT'} and axis == 1:
                            path = os.path.join(directory, 'axially-offset-result.blend')
                            bpy.ops.object.mode_set(mode='OBJECT')
                            bpy.ops.wm.save_as_mainfile(filepath=path)
                            bpy.ops.wm.open_mainfile(filepath=path)
                            bpy.ops.object.mode_set(mode='EDIT')
                            check_result(expected, shells)
                            self.source_select('FACE', lambda face: True)
                            self.assertEqual(bpy.ops.transform.translate(value=(.5, .25, .125)),
                                             {'FINISHED'})
                            check_result(expected, shells)

    def test_laterally_offset_perpendicular_cylinders(self):
        offset = .125
        self.make_perpendicular_cylinder_pair(lateral_offset=offset)

        # Each x-slice of the intersection is a rectangle. Its side lengths
        # are the two circle chords, each measured from its own center.
        panels = 4096
        step = (2 - offset) / panels
        overlap = 0
        for panel in range(panels):
            x = offset - 1 + (panel + .5) * step
            overlap += step * 4 * math.sqrt(1 - x*x) * math.sqrt(1 - (x - offset)**2)

        def check_result(expected, shell_count):
            obj = bpy.context.object
            self.assertTrue(obj.data.is_solid_model)
            self.assertEqual(obj.mode, 'EDIT')
            mesh = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
            self.assertAlmostEqual(mesh.calc_volume(signed=True), expected, delta=.025)
            self.assertEqual(len(self.connected_mesh_components(mesh)), shell_count)

        with tempfile.TemporaryDirectory() as directory:
            source = os.path.join(directory, 'laterally-offset-source.blend')
            bpy.ops.wm.save_as_mainfile(filepath=source)
            cases = (('UNION', 4 * math.pi - overlap, 1),
                     ('INTERSECT', overlap, 1),
                     ('SUBTRACT', 2 * math.pi - overlap, 3))
            for operation, expected, shell_count in cases:
                for axis, coordinate in ((1, 1), (2, 0)):
                    with self.subTest(operation=operation, cutter_axis=axis):
                        bpy.ops.wm.open_mainfile(filepath=source)
                        bpy.ops.object.mode_set(mode='EDIT')
                        self.select_boolean_cutter(axis, coordinate)
                        self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                         {'FINISHED'})
                        check_result(expected, shell_count)
                        if operation == 'SUBTRACT' and axis == 1:
                            path = os.path.join(directory, 'laterally-offset-difference.blend')
                            bpy.ops.object.mode_set(mode='OBJECT')
                            bpy.ops.wm.save_as_mainfile(filepath=path)
                            bpy.ops.wm.open_mainfile(filepath=path)
                            bpy.ops.object.mode_set(mode='EDIT')
                            check_result(expected, shell_count)

    def test_boolean_of_tilted_elliptic_solids(self):
        # Integrate the overlap of the two elliptical chords at each Y and Z.
        overlap = 3.44299516
        solid_volume = 2 * math.pi * 1.5 * .75
        cases = (('UNION', 2 * solid_volume - overlap), ('INTERSECT', overlap),
                 ('SUBTRACT', solid_volume - overlap))
        for operation, expected in cases:
            with self.subTest(operation=operation):
                self.setUp()
                bpy.ops.solid.sketch_add(type='CIRCLE', size=1)
                obj = bpy.context.object
                self.source_select('EDGE', lambda edge: True)
                self.assertEqual(bpy.ops.transform.resize(value=(1.5, .75, 1),
                                                          center_override=(0, 0, 0)), {'FINISHED'})
                self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
                self.source_select('FACE', lambda face: True)
                offset = (.875, .25, .375)
                self.assertEqual(bpy.ops.solid.duplicate_move(TRANSFORM_OT_translate={'value': offset}),
                                 {'FINISHED'})
                self.assertEqual(bpy.ops.transform.rotate(value=math.radians(35), orient_axis='X',
                                                          center_override=offset), {'FINISHED'})
                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                 {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                self.assertTrue(obj.data.is_solid_model)
                mesh = bmesh.from_edit_mesh(obj.data)
                self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
                self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
                self.assertAlmostEqual(mesh.calc_volume(signed=True), expected, delta=.02)

    def test_union_across_native_cylinder_crease(self):
        # Recut both the older compact sweep and the general solver's partitioned result.
        for first_solver, face_count in (('EXACT', 13), ('SOLID', 16)):
            with self.subTest(first_solver=first_solver):
                self.setUp()
                obj = self.make_tilted_cylinder_chain(
                    math.radians(86), offset=(-1.125, .0625, .0625))
                self.source_select('FACE', lambda face: all(
                    abs(vertex.co.z - 2) < 1e-5 for vertex in face.verts))
                mesh = bmesh.from_edit_mesh(obj.data)
                self.assertEqual(sum(face.select for face in mesh.faces), 2)
                bpy.ops.mesh.select_linked()
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver=first_solver),
                                 {'FINISHED'})

                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                self.assertEqual(obj.data.solid_faces_count, face_count)
                mesh = bmesh.from_edit_mesh(obj.data)
                self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
                self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
                self.assertEqual(len(self.connected_mesh_components(mesh)), 1)
                # Integrate the unions of the finite cylinder sections in the YZ plane.
                self.assertAlmostEqual(mesh.calc_volume(signed=True), 12.04343908, delta=.04)

    def test_union_skewed_chain_with_all_bodies_selected(self):
        cases = ((86, (-1.125, .0625, .0625), 12.04343908),
                 (37, (-1.25, .0625, .125), 12.06260167),
                 (63, (-1.1875, .125, .0625), 12.19705290),
                 (89, (-1.25, .03125, .03125), 11.70609786),
                 # Two separate border roots round to neighboring conic angles.
                 (90, (-1.25, .09375, .09375), 11.87340450),
                 # The intermediate union leaves trim loops touching at a native vertex.
                 (99, (-1.25, .375, .375), 13.08867667),
                 (105, (-1.25, -.25, .125), 12.30534574))
        for angle, offset, volume in cases:
            with self.subTest(angle=angle):
                self.setUp()
                obj = self.make_tilted_cylinder_chain(math.radians(angle), offset=offset)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
                self.assertTrue(obj.data.is_solid_model)
                self.assertEqual(obj.mode, 'EDIT')
                mesh = bmesh.from_edit_mesh(obj.data)
                self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
                self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
                self.assertEqual(len(self.connected_mesh_components(mesh)), 1)
                self.assertAlmostEqual(mesh.calc_volume(signed=True), volume, delta=.04)

    def test_union_oblique_chain_across_saved_rims_and_cut_vertex(self):
        obj = self.make_tilted_cylinder_chain(
            math.radians(37), offset=(-1.25, .0625, .125))
        self.source_select('FACE', lambda face: abs(face.calc_center_median().x - 1.25) < .1
                           and max(abs(face.normal.y), abs(face.normal.z)) > .75)
        bpy.ops.mesh.select_linked()
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.data.solid_faces_count, 21)
        mesh = bmesh.from_edit_mesh(obj.data)
        self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
        self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
        self.assertEqual(len(self.connected_mesh_components(mesh)), 2)
        # Finite section integration of the joined pair plus the untouched body.
        self.assertAlmostEqual(mesh.calc_volume(signed=True), 13.83515225, delta=.04)

        def check_result(face_count):
            current = bpy.context.object
            self.assertTrue(current.data.is_solid_model)
            self.assertEqual(current.mode, 'EDIT')
            self.assertEqual(current.data.solid_faces_count, face_count)
            result = bmesh.from_edit_mesh(current.data)
            self.assertTrue(all(edge.is_contiguous for edge in result.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in result.verts))
            self.assertEqual(len(self.connected_mesh_components(result)), 1)
            volume = result.calc_volume(signed=True)
            self.assertAlmostEqual(volume, 12.06260167, delta=.04)
            return volume

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'oblique-chain-first-union.blend')
            bpy.ops.object.mode_set(mode='OBJECT')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            volumes = []
            for dissolve, face_count in ((True, 17), (False, 23)):
                with self.subTest(limited_dissolve=dissolve):
                    bpy.ops.wm.open_mainfile(filepath=path)
                    bpy.ops.object.mode_set(mode='EDIT')
                    self.source_select('FACE', lambda face: True)
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID',
                                                           limited_dissolve=dissolve), {'FINISHED'})
                    volumes.append(check_result(face_count))

                    result_path = os.path.join(directory, 'oblique-chain-result.blend')
                    bpy.ops.object.mode_set(mode='OBJECT')
                    bpy.ops.wm.save_as_mainfile(filepath=result_path)
                    bpy.ops.wm.open_mainfile(filepath=result_path)
                    bpy.ops.object.mode_set(mode='EDIT')
                    check_result(face_count)
            if len(volumes) == 2:
                self.assertAlmostEqual(volumes[0], volumes[1], delta=1e-5)

    def test_union_reuses_saved_oblique_rim(self):
        obj = self.make_tilted_cylinder_chain(
            math.radians(86), offset=(-1.125, .0625, .0625))
        self.source_select('FACE', lambda face: abs(face.calc_center_median().x - 1.3125) < .11
                           and max(abs(face.normal.y), abs(face.normal.z)) > .99)
        bpy.ops.mesh.select_linked()
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.data.solid_faces_count, 15)
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})

        def check_result():
            current = bpy.context.object
            self.assertTrue(current.data.is_solid_model)
            self.assertEqual(current.data.solid_faces_count, 16)
            mesh = bmesh.from_edit_mesh(current.data)
            self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
            self.assertEqual(len(self.connected_mesh_components(mesh)), 1)
            self.assertAlmostEqual(mesh.calc_volume(signed=True), 12.04343908, delta=.04)

        check_result()
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'editor-skewed-chain-oblique-rim.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            bpy.ops.object.mode_set(mode='EDIT')
            check_result()

    def test_union_near_perpendicular_chain_keeps_closed_preview(self):
        obj = self.make_tilted_cylinder_chain(
            math.radians(89), offset=(-1.25, .03125, .03125))
        self.source_select('FACE', lambda face: abs(face.calc_center_median().x - 1.25) < .1
                           and max(abs(face.normal.y), abs(face.normal.z)) > .75)
        bpy.ops.mesh.select_linked()
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(obj.data.solid_faces_count, 19)
        mesh = bmesh.from_edit_mesh(obj.data)
        self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
        self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
        self.assertEqual(len(self.connected_mesh_components(mesh)), 2)
        self.assertAlmostEqual(mesh.calc_volume(signed=True), 13.55813262, delta=.04)

        def check_result():
            current = bpy.context.object
            self.assertTrue(current.data.is_solid_model)
            self.assertEqual(current.data.solid_faces_count, 19)
            preview = bmesh.from_edit_mesh(current.data)
            self.assertTrue(all(edge.is_contiguous for edge in preview.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in preview.verts))
            self.assertEqual(len(self.connected_mesh_components(preview)), 1)
            self.assertAlmostEqual(preview.calc_volume(signed=True), 11.70609786, delta=.04)

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'near-perpendicular-pair.blend')
            bpy.ops.object.mode_set(mode='OBJECT')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            bpy.ops.object.mode_set(mode='EDIT')
            self.source_select('FACE', lambda face: True)
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            check_result()

            path = os.path.join(directory, 'near-perpendicular-result.blend')
            bpy.ops.object.mode_set(mode='OBJECT')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            bpy.ops.object.mode_set(mode='EDIT')
            check_result()

    def test_union_with_perpendicular_offset_keeps_closed_chain(self):
        def check_result(expected, delta):
            current = bpy.context.object
            self.assertTrue(current.data.is_solid_model)
            self.assertEqual(current.mode, 'EDIT')
            mesh = bmesh.from_edit_mesh(current.data)
            self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
            self.assertEqual(len(self.connected_mesh_components(mesh)), 1)
            self.assertAlmostEqual(mesh.calc_volume(signed=True), expected, delta=delta)

        for first_pair in (None, 'upright', 'angled'):
            with self.subTest(first_pair=first_pair), tempfile.TemporaryDirectory() as directory:
                self.setUp()
                self.make_tilted_cylinder_chain(math.pi / 2, offset=(-1.25, .125, -.125))
                if first_pair:
                    if first_pair == 'upright':
                        self.source_select('FACE', lambda face: all(abs(v.co.z - 2) < 1e-5 for v in face.verts))
                    else:
                        self.source_select('FACE', lambda face: abs(face.calc_center_median().x - 1.25) < .1
                                           and max(abs(face.normal.y), abs(face.normal.z)) > .99)
                    self.assertEqual(bpy.ops.mesh.select_linked(), {'FINISHED'})
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                     {'FINISHED'})
                    intermediate = bmesh.from_edit_mesh(bpy.context.object.data)
                    self.assertEqual(len(self.connected_mesh_components(intermediate)), 2)
                    path = os.path.join(directory, 'first-pair-union.blend')
                    bpy.ops.object.mode_set(mode='OBJECT')
                    bpy.ops.wm.save_as_mainfile(filepath=path)
                    bpy.ops.wm.open_mainfile(filepath=path)
                    bpy.ops.object.mode_set(mode='EDIT')
                self.source_select('FACE', lambda face: True)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                # Integrate the union of the finite cylinder sections in the YZ plane.
                check_result(11.984005, .04)

                path = os.path.join(directory, 'perpendicular-union.blend')
                bpy.ops.object.mode_set(mode='OBJECT')
                bpy.ops.wm.save_as_mainfile(filepath=path)
                bpy.ops.wm.open_mainfile(filepath=path)
                bpy.ops.object.mode_set(mode='EDIT')
                check_result(11.984005, .04)

                if first_pair is None:
                    self.source_select('EDGE', lambda edge: False)
                    self.assertEqual(bpy.ops.curve.draw_line(points=(
                        '-2 -2 -.0625 4 -2 -.0625 4 2 -.0625 -2 2 -.0625 -2 -2 -.0625')),
                        {'FINISHED'})
                    self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
                    self.assertEqual(bpy.ops.solid.extrude(distance=.125), {'FINISHED'})
                    self.source_select('FACE', lambda face: True)
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                                     {'FINISHED'})
                    check_result(.45875029, .002)

    def test_union_across_stretched_perpendicular_section(self):
        def check_result():
            current = bpy.context.object
            self.assertTrue(current.data.is_solid_model)
            self.assertEqual(current.mode, 'EDIT')
            mesh = bmesh.from_edit_mesh(current.data)
            self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
            self.assertEqual(len(self.connected_mesh_components(mesh)), 1)
            # Integrate the union of the three finite cylinder sections over X.
            self.assertAlmostEqual(mesh.calc_volume(signed=True), 11.82373022, delta=.04)

        for lateral in (1.25e-7, 3e-8, -3e-8, 1e-9, -1e-9):
            with self.subTest(lateral=lateral), tempfile.TemporaryDirectory() as directory:
                self.setUp()
                self.make_tilted_cylinder_chain(math.pi / 2, offset=(-1.25, lateral, -.125))
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                check_result()
                path = os.path.join(directory, 'stretched-perpendicular-section.blend')
                bpy.ops.object.mode_set(mode='OBJECT')
                bpy.ops.wm.save_as_mainfile(filepath=path)
                bpy.ops.wm.open_mainfile(filepath=path)
                bpy.ops.object.mode_set(mode='EDIT')
                check_result()

    def test_tangent_cylinder_chain_preserves_closed_bodies(self):
        def check_result(obj, shells, volume):
            self.assertEqual(obj.mode, 'EDIT')
            mesh = bmesh.from_edit_mesh(obj.data)
            self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
            self.assertEqual(len(self.connected_mesh_components(mesh)), shells)
            self.assertAlmostEqual(mesh.calc_volume(signed=True), volume, delta=.045)

        for operation, shells in (('UNION', 3), ('SUBTRACT', 2), ('INTERSECT', 0), ('SPLIT', 2)):
            with self.subTest(operation=operation):
                self.setUp()
                obj = self.make_three_cylinder_chain(spacing=2)
                self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                 {'FINISHED'})
                check_result(obj, shells, 2 * math.pi * shells)
                if operation == 'UNION':
                    with tempfile.TemporaryDirectory() as folder:
                        path = os.path.join(folder, 'tangent-cylinders.blend')
                        bpy.ops.object.mode_set(mode='OBJECT')
                        bpy.ops.wm.save_as_mainfile(filepath=path)
                        bpy.ops.wm.open_mainfile(filepath=path)
                        bpy.ops.object.mode_set(mode='EDIT')
                        check_result(bpy.context.object, shells, 2 * math.pi * shells)

        self.setUp()
        obj = self.make_three_cylinder_chain(spacing=2)
        self.source_select('FACE', lambda face: face.normal.z > .9 and
                           abs(face.calc_center_median().x - 4) < .1)
        bpy.ops.mesh.select_linked()
        self.assertEqual(bpy.ops.transform.translate(value=(-.75, 0, 0)), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        overlap = 2 * math.acos(1.25 / 2) - (1.25 / 2) * math.sqrt(4 - 1.25 ** 2)
        check_result(obj, 2, 6 * math.pi - 2 * overlap)

    def test_boolean_clipped_cylinder_with_fresh_cylinder(self):
        self.assertEqual(bpy.ops.solid.sketch_add(type='CIRCLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('EDGE', lambda edge: False)
        self.assertEqual(bpy.ops.curve.draw_line(
            points='-1.5 -1.5 0 .5 -1.5 0 .5 .5 0 -1.5 .5 0 -1.5 -1.5 0'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                         {'FINISHED'})
        self.source_select('EDGE', lambda edge: False)
        self.assertEqual(bpy.ops.curve.draw_ellipse(
            points='.25 0 0 1.25 0 0 .25 1 0', preview_points=4), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('FACE', lambda face: True)

        def check_result(volume, shells):
            mesh = bmesh.from_edit_mesh(bpy.context.object.data)
            self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
            self.assertEqual(len(self.connected_mesh_components(mesh)), shells)
            self.assertAlmostEqual(mesh.calc_volume(signed=True), volume, delta=.015)

        # Integrate the two circles' interval overlap at each X, with the first
        # circle restricted to x <= .5 and y <= .5, then multiply by the height.
        expected = (('UNION', 7.031880, 1), ('SUBTRACT', .748695, 1),
                    ('INTERSECT', 3.235356, 1), ('SPLIT', 3.984051, 2))
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, 'two-cylinders.blend')
            bpy.ops.object.mode_set(mode='OBJECT')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            for operation, volume, shells in expected:
                with self.subTest(operation=operation):
                    bpy.ops.wm.open_mainfile(filepath=path)
                    bpy.ops.object.mode_set(mode='EDIT')
                    self.source_select('FACE', lambda face: True)
                    obj = bpy.context.object
                    mesh = bmesh.from_edit_mesh(obj.data)
                    cutter = next(face for face in mesh.faces if face.normal.z > .9 and
                                  abs(face.calc_center_median().x - .25) < .08)
                    mesh.select_history.clear()
                    mesh.select_history.add(cutter)
                    bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                     {'FINISHED'})
                    check_result(volume, shells)
                    if operation == 'UNION':
                        result = os.path.join(folder, 'union.blend')
                        bpy.ops.object.mode_set(mode='OBJECT')
                        bpy.ops.wm.save_as_mainfile(filepath=result)
                        bpy.ops.wm.open_mainfile(filepath=result)
                        bpy.ops.object.mode_set(mode='EDIT')
                        check_result(volume, shells)
                        self.source_select('EDGE', lambda edge: False)
                        self.assertEqual(bpy.ops.curve.draw_line(
                            points='-2 -2 1 2 -2 1 2 2 1 -2 2 1 -2 -2 1'), {'FINISHED'})
                        self.assertEqual(bpy.ops.solid.fill(), {'FINISHED'})
                        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
                        self.source_select('FACE', lambda face: True)
                        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                                         {'FINISHED'})
                        check_result(volume / 2, shells)

    def test_curved_failure_capture_replay_and_immutable_source(self):
        # Removing a smaller cylinder that touches its enclosing wall along
        # a line would leave a nonmanifold edge through the height of the body.
        self.assertEqual(bpy.ops.solid.sketch_add(type='CIRCLE', size=1), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('EDGE', lambda edge: False)
        self.assertEqual(bpy.ops.curve.draw_ellipse(
            points='.5 0 0 1 0 0 .5 .5 0', preview_points=4), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.extrude(distance=2), {'FINISHED'})
        self.source_select('FACE', lambda face: True)
        obj = bpy.context.object
        mesh = bmesh.from_edit_mesh(obj.data)
        cutter = next(face for face in mesh.faces if face.normal.z > .9 and
                      abs(face.calc_center_median().x - .5) < .08)
        mesh.select_history.clear()
        mesh.select_history.add(cutter)
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        before_mesh = self.mesh_signature(obj)
        before_native = self.native_counts(obj)
        previous_capture_dir = os.environ.get('BLENDER_SOLID_BOOLEAN_CAPTURE_DIR')
        try:
            with tempfile.TemporaryDirectory() as capture_dir:
                os.environ['BLENDER_SOLID_BOOLEAN_CAPTURE_DIR'] = capture_dir
                first_error = self.call_expected_unsupported(obj, 'SUBTRACT')
                self.assertEqual(obj.mode, 'EDIT')
                self.assertEqual(tuple(bpy.context.tool_settings.mesh_select_mode),
                                 (False, False, True))
                self.assertEqual(self.mesh_signature(obj), before_mesh)
                self.assertEqual(self.native_counts(obj), before_native)

                captures = glob.glob(os.path.join(capture_dir, '*.solidbool'))
                self.assertEqual(len(captures), 1,
                                 'Expected one native replay capture for the failed operation')
                replay = os.path.join(os.path.dirname(bpy.app.binary_path), 'solid_boolean_replay')
                self.assertTrue(os.path.isfile(replay), 'Native Boolean replay tool is missing')
                replay_result = subprocess.run(
                    [replay, captures[0]], capture_output=True, text=True, timeout=30)
                self.assertEqual(replay_result.returncode, 1, replay_result.stdout + replay_result.stderr)
                self.assertIn('Boolean replay: failed', replay_result.stdout)
                self.assertIn('Path: analytic_regions', replay_result.stdout)
                self.assertRegex(replay_result.stdout, _NATIVE_BOOLEAN_FAILURE)

                # Make the configured capture destination unusable. Diagnostic write failure must
                # leave both the reported solver error and the native source unchanged.
                blocked_destination = os.path.join(capture_dir, 'regular-file')
                with open(blocked_destination, 'w', encoding='utf-8') as blocked_file:
                    blocked_file.write('not a directory')
                os.environ['BLENDER_SOLID_BOOLEAN_CAPTURE_DIR'] = blocked_destination
                second_error = self.call_expected_unsupported(obj, 'SUBTRACT')
                self.assertEqual(second_error, first_error,
                                 'Capture I/O failure changed the native Boolean error')
                self.assertEqual(self.mesh_signature(obj), before_mesh)
                self.assertEqual(self.native_counts(obj), before_native)
        finally:
            if previous_capture_dir is None:
                os.environ.pop('BLENDER_SOLID_BOOLEAN_CAPTURE_DIR', None)
            else:
                os.environ['BLENDER_SOLID_BOOLEAN_CAPTURE_DIR'] = previous_capture_dir

    def test_editor_rotated_centered_pair_publish_and_reload(self):
        obj = self.make_tilted_cylinder_chain(offset=(-1.25, 0, 0))
        self.source_select(
            'FACE',
            lambda face: abs(face.calc_center_median().x - 1.25) < .1 and
            max(abs(face.normal.y), abs(face.normal.z)) > .999999)
        bpy.ops.mesh.select_linked()
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})

        def check_result():
            solid = bpy.context.object
            self.assertTrue(solid.data.is_solid_model)
            self.assertEqual(solid.mode, 'EDIT')
            self.assertEqual(solid.data.solid_faces_count, 21)
            mesh = bmesh.from_edit_mesh(solid.data)
            self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
            self.assertEqual(len(self.connected_mesh_components(mesh)), 2)
            # The other upright cylinder remains an independent solid.
            self.assertAlmostEqual(mesh.calc_volume(signed=True), 6 * math.pi - 16 / 3, delta=.04)

        check_result()
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'editor-rotated-centered-result.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            bpy.ops.object.mode_set(mode='EDIT')
            check_result()

    def test_editor_rotated_centered_chain_publish_and_reload(self):
        self.make_tilted_cylinder_chain(offset=(-1.25, 0, 0))
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})

        def check_result():
            solid = bpy.context.object
            self.assertTrue(solid.data.is_solid_model)
            self.assertEqual(solid.mode, 'EDIT')
            self.assertEqual(solid.data.solid_faces_count, 22)
            mesh = bmesh.from_edit_mesh(solid.data)
            self.assertTrue(all(edge.is_contiguous for edge in mesh.edges))
            self.assertTrue(all(vertex.is_manifold for vertex in mesh.verts))
            self.assertEqual(len(self.connected_mesh_components(mesh)), 1)
            # Reference integration of the union of the three finite
            # cylinder sections across X.
            self.assertAlmostEqual(mesh.calc_volume(signed=True), 11.66422126, delta=.04)

        check_result()
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'editor-rotated-centered-chain.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            bpy.ops.object.mode_set(mode='EDIT')
            check_result()


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(SolidBooleanContractTest)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():
        raise SystemExit(1)
