# SPDX-FileCopyrightText: 2026 Blender Authors
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run in background mode with the solid and native NURBS kernels enabled."""

from pathlib import Path
import tempfile
import unittest

import bpy
import bmesh


def triangles(obj):
    bpy.context.view_layer.update()
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    geometry = evaluated.evaluated_geometry()
    mesh = geometry.mesh
    return len(mesh.loops) - 2 * len(mesh.polygons)


class TriangleBudgetTest(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)

    def create_native_surface(self):
        bpy.ops.curve.primitive_nurbs_curve_add(enter_editmode=False)
        obj = bpy.context.object
        bpy.ops.object.mode_set(mode='EDIT')
        for offset in ((0, 2, 0), (0, 0, 2)):
            bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': offset})
            bpy.ops.curve.select_mode(type='FACE')
        self.assertTrue(obj.data.is_native_nurbs)
        return obj

    def test_surface(self):
        bpy.ops.surface.primitive_nurbs_surface_surface_add()
        obj = bpy.context.object
        scene = bpy.context.scene
        for native in (False, True):
            if native:
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.curve.select_mode(type='FACE')
                bpy.ops.object.mode_set(mode='OBJECT')
            self.assertEqual(obj.data.is_native_nurbs, native)
            original = triangles(obj)
            scene.tessellation_viewport = 500
            low = triangles(obj)
            scene.tessellation_viewport = 12200
            self.assertGreater(triangles(obj), 5 * low)
            scene.tessellation_viewport = 0
            self.assertEqual(original, triangles(obj))

    def test_native_surface_budget_uses_live_edit_source(self):
        obj = self.create_native_surface()
        self.assertEqual(obj.mode, 'EDIT')
        scene = bpy.context.scene
        scene.tessellation_viewport = 500
        low = triangles(obj)
        scene.tessellation_viewport = 12200
        high = triangles(obj)
        self.assertEqual(obj.mode, 'EDIT')
        self.assertGreater(high, low)
        # The adaptive sampler can leave flat spans sparse. Compare against the same
        # shape after flushing, where the stored geometry has caught up with the edit.
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(triangles(obj), high)
        scene.tessellation_viewport = 500
        self.assertEqual(triangles(obj), low)

    def test_native_surface_shared_budget_in_multi_object_edit(self):
        first = self.create_native_surface()
        bpy.ops.object.mode_set(mode='OBJECT')
        scene = bpy.context.scene
        scene.tessellation_viewport = 12200
        single_object = triangles(first)

        second = self.create_native_surface()
        bpy.ops.object.mode_set(mode='OBJECT')
        first.select_set(True)
        second.select_set(True)
        bpy.context.view_layer.objects.active = first
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_mode(type='FACE')

        self.assertTrue(first.data.is_native_nurbs)
        self.assertTrue(second.data.is_native_nurbs)
        self.assertLess(triangles(first), single_object)
        self.assertLess(triangles(second), single_object)

    def test_shared_target_tracks_first_and_last_live_face(self):
        first = self.create_native_surface()
        bpy.ops.object.mode_set(mode='OBJECT')
        scene = bpy.context.scene
        scene.tessellation_viewport = 12200
        full = triangles(first)
        bpy.ops.curve.primitive_nurbs_curve_add(enter_editmode=False)
        second = bpy.context.object
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_mode(type='EDGE')
        self.assertTrue(second.data.is_native_nurbs)
        self.assertEqual(triangles(first), full)
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.extrude_move(
            TRANSFORM_OT_translate={'value': (0, 2, 0)}), {'FINISHED'})
        bpy.ops.curve.select_mode(type='FACE')
        shared = triangles(first)
        self.assertLess(shared, full)
        second.tessellation_use_scene = False
        self.assertEqual(triangles(first), full)
        second.tessellation_use_scene = True
        self.assertEqual(triangles(first), shared)
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.delete(type='FACE'), {'FINISHED'})
        self.assertEqual(triangles(first), full)
        self.assertEqual(second.mode, 'EDIT')

    def test_detail_presets(self):
        bpy.ops.surface.primitive_nurbs_surface_surface_add()
        obj = bpy.context.object
        scene = bpy.context.scene
        for native in (False, True):
            if native:
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.curve.select_mode(type='FACE')
                bpy.ops.object.mode_set(mode='OBJECT')
            self.assertEqual(obj.data.is_native_nurbs, native)
            original = triangles(obj)
            self.assertEqual(scene.tessellation_viewport_detail, 'ORIGINAL')
            counts = []
            for detail in ('LOW', 'MEDIUM', 'ORIGINAL', 'HIGH'):
                scene.tessellation_viewport_detail = detail
                counts.append(triangles(obj))
            self.assertEqual(counts[2], original)
            self.assertTrue(counts[0] < counts[1] < counts[2] < counts[3], counts)
            obj.tessellation_use_scene = False
            obj.tessellation_viewport_detail = 'LOW'
            self.assertEqual(triangles(obj), counts[0])
            obj.tessellation_use_scene = True
            scene.tessellation_viewport = 14
            self.assertEqual(scene.tessellation_viewport_detail, 'CUSTOM')
            scene.tessellation_viewport_detail = 'MEDIUM'
            scene.tessellation_viewport_detail = 'CUSTOM'
            self.assertEqual(scene.tessellation_viewport_target, 14)
            scene.tessellation_viewport_detail = 'ORIGINAL'

    def test_edit_preview_keeps_selection(self):
        bpy.ops.solid.sketch_add(type='CIRCLE', size=1)
        bpy.ops.solid.extrude(distance=2)
        obj = bpy.context.object
        scene = bpy.context.scene
        self.assertEqual(obj.mode, 'EDIT')
        bpy.ops.mesh.select_all(action='SELECT')
        bm = bmesh.from_edit_mesh(obj.data)
        before = [(v.select, tuple(v.co)) for v in bm.verts]
        scene.tessellation_viewport_detail = 'LOW'
        low = triangles(obj)
        self.assertGreater(low, 0)
        for target in (1, 1000000):
            scene.tessellation_render_target = target
            self.assertEqual(triangles(obj), low)
        scene.tessellation_viewport_detail = 'MEDIUM'
        self.assertGreater(triangles(obj), low)
        scene.tessellation_viewport_detail = 'HIGH'
        self.assertGreater(triangles(obj), low)
        self.assertEqual(before, [(v.select, tuple(v.co)) for v in bm.verts])
        scene.tessellation_viewport_detail = 'LOW'
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(low, triangles(obj))

    def test_duplicate_edge_refreshes_budget(self):
        op = bpy.ops
        self.assertEqual(op.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
        self.assertEqual(op.solid.extrude(distance=2), {'FINISHED'})
        obj = bpy.context.object
        bpy.context.scene.tessellation_viewport_detail = 'LOW'
        op.mesh.select_mode(type='EDGE')
        op.mesh.select_all(action='DESELECT')
        bm = bmesh.from_edit_mesh(obj.data)
        edge = next(iter(bm.edges))
        edge.select_set(True)
        bm.select_history.add(edge)
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)

        def evaluated_counts():
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            geometry = evaluated.evaluated_geometry()
            mesh = geometry.mesh
            return len(mesh.vertices), len(mesh.edges), len(mesh.polygons)

        before = evaluated_counts()
        self.assertEqual(op.solid.duplicate(), {'FINISHED'})
        bm = bmesh.from_edit_mesh(obj.data)
        selected = [e for e in bm.edges if e.select]
        self.assertEqual(len(selected), 1)
        self.assertTrue(selected[0].is_wire)
        self.assertEqual(bm.select_history.active, selected[0])
        expected = before[0] + 2, before[1] + 1, before[2]
        self.assertEqual(evaluated_counts(), expected)
        op.object.mode_set(mode='OBJECT')
        self.assertEqual(evaluated_counts(), expected)

    def test_rigid_budget_preserves_live_materials_and_uvs(self):
        op = bpy.ops
        self.assertEqual(op.solid.sketch_add(type='RECTANGLE', size=1), {'FINISHED'})
        self.assertEqual(op.solid.extrude(distance=2), {'FINISHED'})
        obj = bpy.context.object
        op.mesh.select_mode(type='EDGE')
        op.mesh.select_all(action='DESELECT')
        bm = bmesh.from_edit_mesh(obj.data)
        for edge in bm.edges:
            if all(v.co.z > 1.9 for v in edge.verts):
                edge.select_set(True)
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        self.assertEqual(op.solid.bevel(offset=0.7, segments=7), {'FINISHED'})
        op.mesh.select_mode(type='FACE')
        op.mesh.select_all(action='SELECT')
        for name in ('First', 'Second'):
            obj.data.materials.append(bpy.data.materials.new(name))

        def paint(slot):
            bm = bmesh.from_edit_mesh(obj.data)
            layer = bm.loops.layers.uv.get("PaintUV") or bm.loops.layers.uv.new("PaintUV")
            for face in bm.faces:
                face.material_index = slot
                for loop in face.loops:
                    loop[layer].uv = (slot, 0.25)
            bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)

        def check(slot):
            bpy.context.view_layer.update()
            ev = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = ev.to_mesh()
            try:
                self.assertGreater(len(mesh.polygons), 512)
                self.assertEqual({p.material_index for p in mesh.polygons}, {slot})
                layer = mesh.uv_layers['PaintUV']
                self.assertEqual(len(layer.uv), len(mesh.loops))
                for value in layer.uv:
                    self.assertAlmostEqual(value.vector.x, slot, places=5)
                    self.assertAlmostEqual(value.vector.y, 0.25, places=5)
                return [tuple(v.co) for v in mesh.vertices]
            finally:
                ev.to_mesh_clear()

        bpy.context.scene.tessellation_viewport = 16000
        for slot in (0, 1, 0):
            paint(slot)
            before = check(slot)
            self.assertEqual(op.transform.translate(value=(0.125, 0, 0)), {'FINISHED'})
            after = check(slot)
            self.assertEqual(len(before), len(after))
            self.assertAlmostEqual(min(p[0] for p in after) - min(p[0] for p in before),
                                   0.125, places=6)

    def test_linked_solids(self):
        bpy.ops.solid.sketch_add(type='CIRCLE', size=1)
        bpy.ops.solid.extrude(distance=2)
        bpy.ops.object.mode_set(mode='OBJECT')
        obj = bpy.context.object
        scene = bpy.context.scene
        source_faces = len(obj.data.polygons)
        second = obj.copy()
        scene.collection.objects.link(second)
        scene.tessellation_viewport = 800
        shared = triangles(obj)
        self.assertEqual(shared, triangles(second))
        second.tessellation_use_scene = False
        second.tessellation_viewport = 200
        second.tessellation_render_detail = "HIGH"
        counts = triangles(obj), triangles(second)
        self.assertGreater(counts[0], shared)
        self.assertLess(counts[1], shared)
        self.assertEqual(len(obj.data.polygons), source_faces)
        names = obj.name, second.name
        with tempfile.TemporaryDirectory() as directory:
            filepath = str(Path(directory) / "budget.blend")
            bpy.ops.wm.save_as_mainfile(filepath=filepath)
            bpy.ops.wm.open_mainfile(filepath=filepath)
            obj, second = (bpy.data.objects[name] for name in names)
            self.assertEqual(obj.data, second.data)
            self.assertEqual(counts, (triangles(obj), triangles(second)))
            self.assertEqual(second.tessellation_render_detail, "HIGH")


if __name__ == "__main__":
    unittest.main(argv=[__file__])
