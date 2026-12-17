# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run with an SMLib build using -b --factory-startup --python-exit-code 1 -P bl_solid_rounded_union.py."""

import unittest

import bmesh
import bpy

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from bl_solid_sketch import SolidSketchTest


class RoundedUnionTest(unittest.TestCase):
    setUp = SolidSketchTest.setUp
    source_select = SolidSketchTest.source_select

    def test_translated_rounded_caps(self):
        # Each side of the bevel consists of seven subintervals of one rational
        # profile. Changing the body position used to break the trim crossing.
        for offset in ((0, 0, 0), (7.62444, 3.87361, -.703209)):
            for op, expected in (('UNION', 10.3102), ('INTERSECT', 5.1957), ('SUBTRACT', 2.5572)):
                with self.subTest(offset=offset, operation=op):
                    self.setUp()
                    bpy.ops.solid.sketch_add(type='RECTANGLE', size=1)
                    bpy.ops.solid.extrude(distance=2.1308)
                    obj = bpy.context.object
                    self.source_select('FACE', lambda f: True)
                    if any(offset):
                        bpy.ops.transform.translate(value=offset)
                    self.source_select('EDGE', lambda e: all(v.co.z > offset[2] + 2.1 for v in e.verts))
                    self.assertEqual(bpy.ops.solid.bevel(offset=.732387, segments=7), {'FINISHED'})
                    self.source_select('FACE', lambda f: True)
                    bpy.ops.solid.duplicate()
                    bpy.ops.transform.translate(value=(.39633, .25614, .084703))
                    self.source_select('FACE', lambda f: True)
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode=op, solver='SOLID'), {'FINISHED'})
                    self.assertTrue(obj.data.is_solid_model)
                    bm = bmesh.from_edit_mesh(obj.data)
                    self.assertTrue(all(e.is_manifold and e.is_contiguous for e in bm.edges))
                    self.assertEqual(len(bm.verts) - len(bm.edges) + len(bm.faces), 2)
                    # Reference volumes integrate overlapping horizontal squares.
                    # The displayed triangulation approximates the circular profile.
                    self.assertAlmostEqual(bm.calc_volume(signed=True), expected, delta=.005)

                    if op == 'UNION' and any(offset):
                        # Coplanar copies may contribute different UV charts to a common face.
                        for step, dx in enumerate((.310465, -.9, 1.13)):
                            if step:
                                self.source_select('FACE', lambda f: True)
                                before = (obj.data.solid_vertices_count, obj.data.solid_edges_count,
                                          obj.data.solid_faces_count)
                                self.assertEqual(bpy.ops.solid.dissolve_limited(), {'FINISHED'})
                                after = (obj.data.solid_vertices_count, obj.data.solid_edges_count,
                                         obj.data.solid_faces_count)
                                self.assertTrue(all(a < b for a, b in zip(after, before)))
                                if step == 1:
                                    # Count stored vertices, including any suppressed by the overlay.
                                    # The old seam-only cleanup left 58 on these translated caps.
                                    self.assertLessEqual(after[0], 30)
                                    self.assertEqual(bpy.ops.solid.dissolve_limited(use_all=True),
                                                     {'CANCELLED'})
                            self.source_select('FACE', lambda f: True)
                            bpy.ops.solid.duplicate()
                            bpy.ops.transform.translate(value=(dx, 0, 0))
                            self.source_select('FACE', lambda f: True)
                            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                             {'FINISHED'})
                            bm = bmesh.from_edit_mesh(obj.data)
                            self.assertTrue(obj.data.is_solid_model)
                            self.assertTrue(all(e.is_manifold and e.is_contiguous for e in bm.edges))
                            self.assertEqual(len(bm.verts) - len(bm.edges) + len(bm.faces), 2)
                            # Dissolve now removes the native partitions. Measuring
                            # display cost per remaining face would penalize joining
                            # those faces. Bound the total for each fixed fixture
                            # below its previous 8,368 / 12,665 / 21,580 samples
                            # after cleanup, keeping the original initial guard.
                            if step == 0:
                                self.assertLess(len(bm.faces), 128 * obj.data.solid_faces_count)
                            else:
                                self.assertLess(len(bm.faces), 12665 if step == 1 else 21580)
                            self.assertGreater(bm.calc_volume(signed=True), expected)
                            self.assertLess(bm.calc_volume(signed=True), 2 * expected)
                            expected = bm.calc_volume(signed=True)


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(RoundedUnionTest)
    if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
        raise SystemExit(1)
