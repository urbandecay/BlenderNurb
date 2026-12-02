# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""NURBS line creation and native line-to-surface editing tests.

Run with: blender --background --factory-startup --python-exit-code 1
--python tests/python/bl_nurbs_line.py
"""

import math
import os
import re
import tempfile
import unittest

import bmesh
import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import barycentric_transform


class NurbsLineTest(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)

    def add_line(self, **kwargs):
        self.assertEqual(
            bpy.ops.curve.primitive_nurbs_curve_add(enter_editmode=False, **kwargs), {'FINISHED'})
        ob = bpy.context.object
        self.assertEqual(ob.type, 'SURFACE')
        return ob

    def test_native_regular_blender_surface_entry_and_split(self):
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_surface_add(), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 32

        def area_and_orientation():
            bpy.context.view_layer.update()
            active = bpy.context.object
            evaluated = active.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = evaluated.to_mesh()
            try:
                return (sum(face.area for face in mesh.polygons),
                        sum(face.normal.z * face.area for face in mesh.polygons))
            finally:
                evaluated.to_mesh_clear()

        original_area, original_orientation = area_and_orientation()
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Native Surface Entry'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        self.assertTrue(obj.data.is_native_nurbs)
        self.assertEqual(len(obj.data.splines), 0)
        converted_area, converted_orientation = area_and_orientation()
        self.assertAlmostEqual(converted_area, original_area, delta=.0003)
        self.assertAlmostEqual(converted_orientation, original_orientation, delta=.0003)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Native Surface Entry'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertFalse(bpy.context.object.data.is_native_nurbs)
        self.assertEqual(len(bpy.context.object.data.splines), 1)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assertTrue(bpy.context.object.data.is_native_nurbs)

        bpy.ops.curve.select_mode(type='EDGE')
        bpy.ops.curve.select_all(action='DESELECT')
        self.assertEqual(bpy.ops.curve.draw_line(points='0 -1.5 -1\n0 1.5 -1'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 0, 3)}),
                         {'FINISHED'})
        bpy.ops.curve.select_mode(type='FACE')
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'), {'FINISHED'})
        split_area = area_and_orientation()[0]
        self.assertAlmostEqual(split_area, original_area, delta=.0003)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'split-regular-blender-surface.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertTrue(bpy.context.object.data.is_native_nurbs)
            self.assertAlmostEqual(area_and_orientation()[0], split_area, delta=1e-6)

    def test_native_section_on_two_legacy_surface_patches(self):
        stock = bpy.ops.surface.primitive_nurbs_surface_surface_add
        self.assertEqual(stock(enter_editmode=True), {'FINISHED'})
        obj = bpy.context.object
        self.assertEqual(stock(enter_editmode=True), {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
        self.assertEqual(len(obj.data.splines), 2)
        # A cubic patch with an exactly affine control grid is a planar cutter.
        for index, point in enumerate(obj.data.splines[1].points):
            u, v = index % 4, index // 4
            point.co = (0, (v - 1.5) * 3, (u - 1.5) * 3, 1)
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        bpy.ops.curve.select_all(action='SELECT')
        original = [list(tuple(p.co) for p in s.points) for s in obj.data.splines]
        self.assertFalse(obj.data.is_native_nurbs)
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Section on Legacy Surfaces'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION'), {'FINISHED'})
        self.assertTrue(bpy.context.object.data.is_native_nurbs)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Section on Legacy Surfaces'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertFalse(bpy.context.object.data.is_native_nurbs)
        self.assertEqual([list(tuple(p.co) for p in s.points)
                          for s in bpy.context.object.data.splines], original)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assertTrue(bpy.context.object.data.is_native_nurbs)

    def add_bicubic_sheets(self):
        stock = bpy.ops.surface.primitive_nurbs_surface_surface_add
        self.assertEqual(stock(enter_editmode=True), {'FINISHED'})
        self.assertEqual(stock(enter_editmode=True), {'FINISHED'})
        self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 32
        self.assertEqual(len(obj.data.splines), 2)
        for sheet in obj.data.splines:
            sheet.order_u = sheet.order_v = 4
            sheet.use_endpoint_u = sheet.use_endpoint_v = True
        return obj

    def native_surface_piece_measures(self, *, open_endpoints=None):
        section = open_endpoints is not None
        active = bpy.context.object
        self.assertTrue(active.data.is_native_nurbs)
        bpy.context.view_layer.update()
        evaluated = active.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        preview = bmesh.new()
        try:
            preview.from_mesh(mesh)
            if section:
                remaining = {edge for edge in preview.edges if edge.is_wire}
                wire_vertices = {vertex for edge in remaining for vertex in edge.verts}
                degrees = [sum(edge.is_wire for edge in vertex.link_edges)
                           for vertex in wire_vertices]
                self.assertEqual(degrees.count(1), open_endpoints)
                self.assertTrue(all(degree in {1, 2} for degree in degrees))
            else:
                remaining = set(preview.faces)
            measures = []
            while remaining:
                pending = [remaining.pop()]
                measure = 0.
                while pending:
                    element = pending.pop()
                    if section:
                        measure += element.calc_length()
                        neighbors = (edge for vertex in element.verts for edge in vertex.link_edges)
                    else:
                        measure += element.calc_area()
                        neighbors = (face for edge in element.edges for face in edge.link_faces)
                    for neighbor in neighbors:
                        if neighbor in remaining:
                            remaining.remove(neighbor)
                            pending.append(neighbor)
                measures.append(measure)
            return sorted(measures)
        finally:
            preview.free()
            evaluated.to_mesh_clear()

    def test_weighted_freeform_sheets_section_and_split(self):
        obj = self.add_bicubic_sheets()
        linear = (-3, -1, 1, 3)
        quadratic = (9, -3, -3, 9)
        for index, sheet in enumerate(obj.data.splines):
            for i, point in enumerate(sheet.points):
                u, v = i % 4, i // 4
                z = ((quadratic[u] + quadratic[v]) / 16 if index == 0 else
                     (quadratic[u] - quadratic[v]) / 16 + linear[u] / 4)
                weight = 1 + linear[u] / 8
                point.co = (linear[u] / weight, linear[v] / weight, z / weight, weight)

        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Weighted Sheet Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION', solver='SOLID'), {'FINISHED'})
        # The unprojected curve follows x = y²/2. Integrating its transformed
        # derivative along y gives this length through the two rim contacts.
        section = self.native_surface_piece_measures(open_endpoints=2)
        self.assertEqual(len(section), 1)
        self.assertAlmostEqual(section[0], 6.23387394, delta=.002)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Weighted Sheet Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertFalse(bpy.context.object.data.is_native_nurbs)
        # Exchange the cutter's chart axes, reverse one axis, and apply a
        # positive projective reparameterization of the same surface.
        self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
        poles = bpy.context.object.data.splines[1].points
        coordinates = [tuple(pole.co) for pole in poles]
        for i, pole in enumerate(poles):
            original_u, original_v = 3 - i // 4, i % 4
            x, y, z, weight = coordinates[4 * original_v + original_u]
            pole.co = (x, y, z, weight * 2 ** original_u)
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID', keep_cutter=True),
                         {'FINISHED'})
        split = self.native_surface_piece_measures()
        self.assertEqual(len(split), 3)
        # Surface area from integrating the two transformed chart derivatives.
        self.assertAlmostEqual(sum(split), 101.80188210, delta=.02)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'split-weighted-sheets.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            for reopened, original in zip(self.native_surface_piece_measures(), split, strict=True):
                self.assertAlmostEqual(reopened, original, delta=1e-6)

    def test_weighted_freeform_section_and_split_with_open_and_closed_branches(self):
        obj = self.add_bicubic_sheets()
        linear = (-3, -1, 1, 3)
        quadratic = (9, -3, -3, 9)
        cubic = (-27, 27, -27, 27)
        radius, line = .75, 1.25
        for index, sheet in enumerate(obj.data.splines):
            for i, point in enumerate(sheet.points):
                u, v = i % 4, i // 4
                z = (quadratic[u] + quadratic[v]) / 16
                if index == 1:
                    # Bernstein form of (x² + y² - radius²) * (x - line).
                    z += (cubic[u] - line * quadratic[u] +
                          (linear[u] - line) * (quadratic[v] - radius**2)) / 8
                point.co = (linear[u], linear[v], z, 2 ** u if index == 1 else 1)

        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Open and Closed Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION', solver='SOLID'), {'FINISHED'})
        ratio = 3 / 8
        expected_lengths = (2 * math.pi * radius,
                            8 * (ratio * math.hypot(1, ratio) + math.asinh(ratio)))
        for measured, expected in zip(self.native_surface_piece_measures(open_endpoints=2),
                                      expected_lengths, strict=True):
            self.assertAlmostEqual(measured, expected, delta=.003)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Open and Closed Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertFalse(bpy.context.object.data.is_native_nurbs)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID', keep_cutter=True),
                         {'FINISHED'})
        # Integrating the two authored height fields gives the disk, two wider
        # regions on the target, and the original cutter area.
        expected_areas = (1.77102309, 11.11601487, 24.74896473, 71.64859448)
        areas = self.native_surface_piece_measures()
        for measured, expected in zip(areas, expected_areas, strict=True):
            self.assertAlmostEqual(measured, expected, delta=.05)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'open-and-closed-weighted-split.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            for reopened, original in zip(self.native_surface_piece_measures(), areas, strict=True):
                self.assertAlmostEqual(reopened, original, delta=1e-6)

    def test_freeform_sheet_cut_ends_on_exposed_rim(self):
        obj = self.add_bicubic_sheets()
        linear = (-3, -1, 1, 3)
        quadratic = (9, -3, -3, 9)
        for index, sheet in enumerate(obj.data.splines):
            for i, point in enumerate(sheet.points):
                u, v = i % 4, i // 4
                x, y = linear[u], linear[v]
                z = (quadratic[u] + quadratic[v]) / 16
                if index == 1:
                    # The cutter has a different world XY projection.
                    x += .5 + y / 8
                    z = (quadratic[u] - quadratic[v]) / 16 + linear[u] / 4
                point.co = (x, y, z, 1)

        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Exposed Rim Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION', solver='SOLID'), {'FINISHED'})
        lengths = self.native_surface_piece_measures(open_endpoints=2)
        self.assertEqual(len(lengths), 1)
        # Integrate x=(2y²-s²+4s)/(4-2s), s=.5+y/8, between the x=3 rim roots.
        self.assertAlmostEqual(lengths[0], 6.72826396, delta=.003)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Exposed Rim Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertFalse(bpy.context.object.data.is_native_nurbs)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID', keep_cutter=True),
                         {'FINISHED'})
        expected_areas = (6.50059708, 31.13539974, 38.68336345)
        for measured, expected in zip(self.native_surface_piece_measures(), expected_areas, strict=True):
            self.assertAlmostEqual(measured, expected, delta=.015)

    def test_freeform_section_and_split_at_shared_corner(self):
        self.check_freeform_corner_cut(cutter_extent=3, cutter_area=37.80926976)

    def test_freeform_section_and_split_at_corner_inside_other_face(self):
        self.check_freeform_corner_cut(cutter_extent=6, cutter_area=166.82855887)

    def check_freeform_corner_cut(self, *, cutter_extent, cutter_area):
        obj = self.add_bicubic_sheets()
        for index, sheet in enumerate(obj.data.splines):
            extent = cutter_extent if index == 1 else 3
            linear = (-extent, -extent / 3, extent / 3, extent)
            squared = extent**2
            quadratic = (squared, -squared / 3, -squared / 3, squared)
            for i, point in enumerate(sheet.points):
                u, v = i % 4, i // 4
                x, y = linear[u], linear[v]
                z = (quadratic[u] + quadratic[v]) / 16
                if index == 1:
                    # The cut enters at (-3, -3) and exits at (3, .75).
                    z += (y + 3 - (x + 3) / 4 - (quadratic[u] + 6*x + 9) / 16) / 8
                point.co = (x, y, z, 1)

        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Shared Corner Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION', solver='SOLID'), {'FINISHED'})
        lengths = self.native_surface_piece_measures(open_endpoints=2)
        self.assertEqual(len(lengths), 1)
        self.assertAlmostEqual(lengths[0], 7.36343485, delta=.003)
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        preview = bmesh.new()
        try:
            preview.from_mesh(mesh)
            ends = {tuple(vertex.co) for vertex in preview.verts
                    if sum(edge.is_wire for edge in vertex.link_edges) == 1}
            self.assertIn((-3., -3., 1.125), ends)
        finally:
            preview.free()
            evaluated.to_mesh_clear()

        self.assertEqual(bpy.ops.ed.undo_push(message='After Shared Corner Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertFalse(bpy.context.object.data.is_native_nurbs)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID', keep_cutter=True),
                         {'FINISHED'})
        expected_areas = (9.50836249, 28.12763433, cutter_area)
        for measured, expected in zip(self.native_surface_piece_measures(), expected_areas, strict=True):
            self.assertAlmostEqual(measured, expected, delta=.015)

    def test_native_periodic_cylinder_section_and_split(self):
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_cylinder_add(), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 20

        def components():
            obj = bpy.context.object
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = evaluated.to_mesh()
            preview = bmesh.new()
            try:
                preview.from_mesh(mesh)
                remaining = set(preview.faces)
                pieces = []
                while remaining:
                    pending = [remaining.pop()]
                    positions, area = set(), 0.
                    while pending:
                        face = pending.pop()
                        area += face.calc_area()
                        positions.update(vertex.co.z for vertex in face.verts)
                        for edge in face.edges:
                            self.assertLessEqual(len(edge.link_faces), 2)
                            for neighbor in edge.link_faces:
                                if neighbor in remaining:
                                    pending.append(neighbor)
                                    remaining.remove(neighbor)
                    pieces.append((min(positions), max(positions), area))
                wires = [edge for edge in preview.edges if edge.is_wire]
                if wires:
                    self.assertTrue(all(sum(edge.is_wire for edge in vertex.link_edges) == 2
                                        for edge in wires for vertex in edge.verts))
                return sorted(pieces), sum(edge.calc_length() for edge in wires)
            finally:
                preview.free()
                evaluated.to_mesh_clear()

        original = components()
        self.assertEqual(len(original[0]), 1)
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertTrue(obj.data.is_native_nurbs)
        converted = components()
        self.assertEqual(len(converted[0]), 1)
        self.assertAlmostEqual(original[0][0][2], converted[0][0][2], delta=.001)
        bpy.ops.curve.select_mode(type='EDGE')
        bpy.ops.curve.select_all(action='DESELECT')
        self.assertEqual(bpy.ops.curve.draw_line(points='-4 -4 .125\n4 -4 .125'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 8, 0)}),
                         {'FINISHED'})
        bpy.ops.curve.select_mode(type='FACE')
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Wrapped Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION'), {'FINISHED'})
        pieces, length = components()
        self.assertEqual(len(pieces), 2)
        self.assertAlmostEqual(length, 2 * math.pi, delta=.001)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Wrapped Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT'), {'FINISHED'})
        split = components()
        self.assertEqual([(low, high) for low, high, _ in split[0]], [(-1, .125), (.125, 1)])
        self.assertAlmostEqual(sum(piece[2] for piece in split[0]), converted[0][0][2], delta=.001)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'split-periodic-cylinder.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertTrue(bpy.context.object.data.is_native_nurbs)
            self.assertEqual(components(), split)

    def section_ring_lengths(self):
        bpy.context.view_layer.update()
        obj = bpy.context.object
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        preview = bmesh.new()
        try:
            preview.from_mesh(mesh)
            remaining = {edge for edge in preview.edges if edge.is_wire}
            lengths = []
            while remaining:
                pending = [remaining.pop()]
                length = 0.
                while pending:
                    edge = pending.pop()
                    length += edge.calc_length()
                    for vertex in edge.verts:
                        self.assertEqual(sum(other.is_wire for other in vertex.link_edges), 2)
                        for other in vertex.link_edges:
                            if other in remaining:
                                remaining.remove(other)
                                pending.append(other)
                lengths.append(length)
            return sorted(lengths)
        finally:
            preview.free()
            evaluated.to_mesh_clear()

    def test_native_sphere_section_split_and_rejoin_with_collapsed_poles(self):
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_sphere_add(), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 24
        original = [tuple(point.co) for point in obj.data.splines[0].points]
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Native Sphere Entry'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        volume = self.native_edit_volume(check_preview_closure=True)
        self.assertAlmostEqual(volume, 4 * math.pi / 3, delta=.005)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Native Sphere Entry'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertEqual([tuple(p.co) for p in bpy.context.object.data.splines[0].points], original)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-sphere.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                   volume, delta=1e-6)
            bpy.ops.curve.select_mode(type='EDGE')
            self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.draw_line(points='-4 -4 .3\n4 -4 .3'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 8, 0)}),
                             {'FINISHED'})
            bpy.ops.curve.select_mode(type='FACE')
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            operands_volume = self.native_edit_volume()
            self.assertEqual(bpy.ops.ed.undo_push(message='Before Sphere Section'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION', solver='SOLID'),
                             {'FINISHED'})
            lengths = self.section_ring_lengths()
            self.assertEqual(len(lengths), 1)
            self.assertAlmostEqual(lengths[0], 2 * math.pi * math.sqrt(1 - .3 ** 2), delta=.001)

            self.assertEqual(bpy.ops.ed.undo_push(message='After Sphere Section'), {'FINISHED'})
            self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'),
                             {'FINISHED'})
            # The horizontal cross-section has area pi * (1 - z^2).
            below = math.pi * (.3 - .3 ** 3 / 3 + 2 / 3)
            expected = (below, 4 * math.pi / 3 - below)
            self.assert_native_piece_volumes(expected, delta=.005)
            self.assertEqual(bpy.ops.ed.undo_push(message='After Capped Sphere Split'), {'FINISHED'})
            self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(), operands_volume, delta=1e-6)
            self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
            self.assert_native_piece_volumes(expected, delta=.005)

            path = os.path.join(directory, 'split-native-sphere.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes(expected, delta=.005)
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((sum(expected),), delta=.005)

    def test_native_intersection_of_two_spheres_crossing_curved_seams(self):
        self.check_native_sphere_intersection(0)

    def test_native_intersection_of_two_offset_spheres(self):
        self.check_native_sphere_intersection(.25)

    def test_native_intersection_of_spheres_offset_along_three_axes(self):
        self.check_native_sphere_intersection(.25, lateral=.125)

    def test_native_intersection_reuses_a_saved_curved_boolean_result(self):
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_sphere_add(), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 24
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_sphere_add(location=(1.1, 0, 0)),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                         {'FINISHED'})

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-two-sphere-intersection.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_sphere_add(location=(.55, .8, 0)),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                         {'FINISHED'})
        # Integrating the overlap of the three unit spheres' X intervals
        # at each Y-Z coordinate gives 0.6387592 cubic units.
        self.assert_native_piece_volumes((.6387592,), delta=.005)
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Moving the Curved Boolean Result'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.transform.translate(value=(.25, -.125, .375)), {'FINISHED'})
        self.assert_native_piece_volumes((.6387592,), delta=.005)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Moving the Curved Boolean Result'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})

        def check_split(points, displacement, volumes):
            self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.draw_line(points=points), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': displacement}),
                             {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes(volumes, delta=.005)

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-three-sphere-intersection.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            # The sphere placement is stored at float precision. Use that exact
            # coordinate for the sideways plane through the existing vertex.
            vertex_x = .55000001192092896
            cuts = (
                ('seam', '-3 -3 0\n3 -3 0', (0, 6, 0), (.3193796, .3193796)),
                ('above seam', '-3 -3 .2\n3 -3 .2', (0, 6, 0), (.4507757, .1879834)),
                ('shared vertex', f'{vertex_x} -3 -3\n{vertex_x} 3 -3', (0, 0, 6),
                 (.3193796, .3193796)),
                ('beside shared vertex', '.55 -3 -3\n.55 3 -3', (0, 0, 6),
                 (.3193796, .3193796)),
            )
            for cut, points, displacement, volumes in cuts:
                with self.subTest(cut=cut):
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                    self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                    check_split(points, displacement, volumes)

            # Reopen the last cut and move both halves together. Their saved
            # fitted seams still describe the same curved boundary at the cut.
            split_path = os.path.join(directory, 'split-three-sphere-intersection.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=split_path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=split_path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes((.3193796, .3193796), delta=.005)
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.transform.translate(value=(.25, -.125, .375)), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((.6387592,), delta=.005)
            rejoined_path = os.path.join(directory, 'rejoined-three-sphere-intersection.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=rejoined_path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=rejoined_path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes((.6387592,), delta=.005)
            check_split('-3 -3 .575\n3 -3 .575', (0, 6, 0), (.4507757, .1879834))

    def check_native_sphere_intersection(self, height, *, lateral=0):
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_sphere_add(), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 24
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.duplicate_move(
            TRANSFORM_OT_translate={'value': (1.1, lateral, height)}), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Intersecting Spheres'), {'FINISHED'})

        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                         {'FINISHED'})
        # The intersection consists of two equal spherical caps.
        distance = math.hypot(1.1, lateral, height)
        lens = math.pi * (4 + distance) * (2 - distance) ** 2 / 12
        self.assert_native_piece_volumes((lens,), delta=.008)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Intersecting Spheres'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assert_native_piece_volumes((4 * math.pi / 3,) * 2, delta=.008)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assert_native_piece_volumes((lens,), delta=.008)

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'intersected-spheres.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes((lens,), delta=.008)

    def test_add_stock_surface_to_a_native_boolean_result(self):
        obj = self.add_native_box()
        obj.data.resolution_u = obj.data.resolution_v = 24
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.duplicate_move(
            TRANSFORM_OT_translate={'value': (1, 0, 0)}), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Adding Sphere'), {'FINISHED'})

        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_sphere_add(location=(5, 0, 0)),
                         {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        self.assertEqual(bpy.ops.transform.translate(value=(1, 0, 0)), {'FINISHED'})
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        try:
            x_values = [vertex.co.x for vertex in mesh.vertices]
            self.assertAlmostEqual(min(x_values), -1, places=4)
            self.assertAlmostEqual(max(x_values), 7, places=4)
        finally:
            evaluated.to_mesh_clear()

        expected = (12, 4 * math.pi / 3)
        self.assert_native_piece_volumes(expected, delta=.008)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Adding and Moving Sphere'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assert_native_piece_volumes((12,))
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assert_native_piece_volumes(expected, delta=.008)

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-boolean-with-new-sphere.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes(expected, delta=.008)

    def test_native_doubly_periodic_torus_split_and_rejoin(self):
        def add_cutter(height):
            bpy.ops.curve.select_mode(type='EDGE')
            bpy.ops.curve.select_all(action='DESELECT')
            self.assertEqual(bpy.ops.curve.draw_line(points=f'-4 -4 {height}\n4 -4 {height}'),
                             {'FINISHED'})
            self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 8, 0)}),
                             {'FINISHED'})
            bpy.ops.curve.select_mode(type='FACE')
            bpy.ops.curve.select_all(action='SELECT')

        def assert_section_rings(height):
            lengths = self.section_ring_lengths()
            self.assertEqual(len(lengths), 2)
            radius_at_cut = math.sqrt(.25 ** 2 - height ** 2)
            for length, radius in zip(lengths, (.75 - radius_at_cut, .75 + radius_at_cut)):
                self.assertAlmostEqual(length, 2 * math.pi * radius, delta=.001)

        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_torus_add(), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 20
        original = [tuple(point.co) for point in obj.data.splines[0].points]
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Native Torus Entry'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertTrue(bpy.context.object.data.is_native_nurbs)
        volume = self.native_edit_volume(check_preview_closure=True)
        self.assertAlmostEqual(abs(volume), 2 * math.pi ** 2 * .75 * .25 ** 2, delta=.005)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Native Torus Entry'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertEqual([tuple(p.co) for p in bpy.context.object.data.splines[0].points], original)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), volume, delta=1e-6)
        add_cutter(.1)
        operands_volume = self.native_edit_volume()
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Torus Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION'), {'FINISHED'})
        assert_section_rings(.1)

        self.assertEqual(bpy.ops.ed.undo_push(message='After Torus Section'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'), {'FINISHED'})
        # Integrate the horizontal annulus area, 4 pi R sqrt(r^2 - z^2).
        radius_at_cut = math.sqrt(.25 ** 2 - .1 ** 2)
        below = 2 * math.pi * .75 * (.1 * radius_at_cut +
                                     .25 ** 2 * (math.asin(.1 / .25) + math.pi / 2))
        expected = (below, 2 * math.pi ** 2 * .75 * .25 ** 2 - below)
        self.assert_native_piece_volumes(expected, delta=.002)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Capped Torus Split'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertAlmostEqual(self.native_edit_volume(), operands_volume, delta=1e-6)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assert_native_piece_volumes(expected, delta=.002)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'split-periodic-torus.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes(expected, delta=.002)
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((sum(expected),), delta=.002)

            path = os.path.join(directory, 'rejoined-periodic-torus.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            add_cutter(.18)
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION', solver='SOLID'),
                             {'FINISHED'})
            assert_section_rings(.18)

            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(
                filepath=os.path.join(directory, 'split-periodic-torus.blend')), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            for axis, angle in (('X', .31), ('Z', .37)):
                self.assertEqual(bpy.ops.transform.rotate(value=angle, orient_axis=axis),
                                 {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((sum(expected),), delta=.002)

    def test_native_torus_split_and_rejoin_with_oblique_sheet(self):
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_torus_add(), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 24
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_line(points='-4 -4 -.4375\n4 -4 -.4375'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 8, 1)}),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'), {'FINISHED'})
        # Integrate the vertical interval of the torus on each side of z = .0625 + .125*y.
        volumes = (.32392892, .60134649)
        self.assert_native_piece_volumes(volumes, delta=.002)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'oblique-torus-split.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes(volumes, delta=.002)
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.transform.translate(value=(.25, -.125, .375)), {'FINISHED'})
            self.assert_native_piece_volumes(volumes, delta=.002)
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((sum(volumes),), delta=.002)

            path = os.path.join(directory, 'rejoined-oblique-torus.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.draw_line(points='.25 -4 -3\n.25 4 -3'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 0, 7)}),
                             {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'),
                             {'FINISHED'})
            half_volume = sum(volumes) / 2
            self.assert_native_piece_volumes((half_volume, half_volume), delta=.002)

    def test_native_split_and_rejoin_of_moved_sphere_and_torus(self):
        self.assertEqual(bpy.ops.surface.primitive_nurbs_surface_torus_add(), {'FINISHED'})
        obj = bpy.context.object
        obj.data.resolution_u = obj.data.resolution_v = 24
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(
            bpy.ops.surface.primitive_nurbs_surface_sphere_add(location=(1.25, .125, .0625)),
            {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        offset = (2.5, -1.125, 3.375)
        self.assertEqual(bpy.ops.transform.translate(value=offset), {'FINISHED'})

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'translated-curved-operands.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'),
                             {'FINISHED'})

            # Integrate the sphere's angular overlap with the torus annulus at each height.
            torus_volume, overlap = .9252754, .2641552
            pieces = (torus_volume - overlap, overlap)
            self.assert_native_piece_volumes(pieces, delta=.006)
            split_path = os.path.join(directory, 'translated-curved-split.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=split_path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=split_path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes(pieces, delta=.006)
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((torus_volume,), delta=.006)

        evaluated = bpy.context.object.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        try:
            for axis, radius in enumerate((1., 1., .25)):
                self.assertAlmostEqual(min(v.co[axis] for v in mesh.vertices),
                                       offset[axis] - radius, delta=.003)
                self.assertAlmostEqual(max(v.co[axis] for v in mesh.vertices),
                                       offset[axis] + radius, delta=.003)
        finally:
            evaluated.to_mesh_clear()

        # A fresh sheet cuts the reopened and rejoined body in world coordinates.
        height = .0625
        level = offset[2] + height
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_line(points=f'-2 -5 {level}\n7 -5 {level}'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 9, 0)}),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'),
                         {'FINISHED'})
        radius_at_cut = math.sqrt(.25**2 - height**2)
        below = 2 * math.pi * .75 * (height * radius_at_cut +
                                     .25**2 * (math.asin(height / .25) + math.pi / 2))
        self.assert_native_piece_volumes((below, torus_volume - below), delta=.006)

    def test_native_boolean_sphere_touching_a_rounded_box(self):
        obj = self.add_native_box()
        radius = .125
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(
            bpy.ops.curve.bevel(offset=radius, segments=1, surface_shape='CIRCULAR'),
            {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        obj.data.resolution_u = obj.data.resolution_v = 24
        self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
        self.assertEqual(
            bpy.ops.surface.primitive_nurbs_surface_sphere_add(location=(2, 1, 1)),
            {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})

        width = 2 - 2 * radius
        box = (width**3 + 6 * width**2 * radius + 3 * math.pi * width * radius**2 +
               4 * math.pi * radius**3 / 3)
        sphere = 4 * math.pi / 3
        cases = (('UNION', (box, sphere)), ('INTERSECT', ()), ('SUBTRACT', (box,)),
                 ('SPLIT', (box,)))
        with tempfile.TemporaryDirectory() as directory:
            source = os.path.join(directory, 'sphere-touching-rounded-box.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=source), {'FINISHED'})
            for operation, expected in cases:
                with self.subTest(operation=operation):
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=source), {'FINISHED'})
                    if bpy.context.object.mode != 'EDIT':
                        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                    self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                     {'FINISHED'})
                    if expected:
                        self.assert_native_piece_volumes(expected, delta=.006)
                    else:
                        active = bpy.context.object
                        evaluated = active.evaluated_get(bpy.context.evaluated_depsgraph_get())
                        mesh = evaluated.to_mesh()
                        try:
                            self.assertEqual(len(mesh.polygons), 0)
                        finally:
                            evaluated.to_mesh_clear()
                    if operation == 'UNION':
                        path = os.path.join(directory, 'point-contact-union.blend')
                        self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                        self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                        if bpy.context.object.mode != 'EDIT':
                            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                        self.assert_native_piece_volumes(expected, delta=.006)

    def extrude(self, displacement):
        bpy.ops.object.mode_set(mode='EDIT')
        self.extrude_selected(displacement)

    def extrude_selected(self, displacement):
        self.assertEqual(bpy.ops.curve.extrude(), {'FINISHED'})
        self.assertEqual(bpy.ops.transform.translate(value=displacement), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')

    def coordinates(self, spline):
        return sorted(tuple(round(v, 5) for v in p.co) for p in spline.points)

    def assert_sheet_area(self, ob, area=None):
        bpy.context.view_layer.update()
        evaluated = ob.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        try:
            self.assertGreater(len(mesh.polygons), 0)
            evaluated_area = sum(p.area for p in mesh.polygons)
            self.assertGreater(evaluated_area, 0.0)
            if area is not None:
                self.assertAlmostEqual(evaluated_area, area, places=4)
            self.assertTrue(all(math.isfinite(v) for p in mesh.vertices for v in p.co))
        finally:
            evaluated.to_mesh_clear()

    def add_native_box(self):
        obj = self.add_line()
        bpy.ops.object.mode_set(mode='EDIT')
        for value in ((0, 2, 0), (0, 0, 2)):
            self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': value}),
                             {'FINISHED'})
            bpy.ops.curve.select_all(action='SELECT')
            bpy.ops.curve.select_mode(type='FACE')
        return obj

    def native_edit_volume(self, *, check_preview_closure=False):
        bpy.context.view_layer.update()
        obj = bpy.context.object
        self.assertEqual(obj.mode, 'EDIT')
        self.assertTrue(obj.data.is_native_nurbs)
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        preview = bmesh.new()
        try:
            preview.from_mesh(mesh)
            if check_preview_closure:
                self.assertGreater(len(preview.faces), 0)
                self.assertTrue(all(edge.is_contiguous for edge in preview.edges))
                # The same mesh carries loose points for drawing NURBS isocurves.
                self.assertTrue(all(vertex.is_manifold for vertex in preview.verts
                                    if vertex.link_faces))
            return preview.calc_volume(signed=True)
        finally:
            preview.free()
            evaluated.to_mesh_clear()

    def test_native_solid_boolean_in_nurbs_edit_mode(self):
        def check_volume(volume):
            self.assertAlmostEqual(self.native_edit_volume(), volume, places=4)

        cases = (('UNION', 13.75, False), ('INTERSECT', 2.25, False),
                 ('SUBTRACT', 5.75, False), ('SUBTRACT', 13.75, True))
        for operation, volume, keep_cutter in cases:
            with self.subTest(operation=operation, keep_cutter=keep_cutter):
                self.setUp()
                obj = self.add_native_box()
                bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': (1, .5, .5)})
                bpy.ops.curve.select_all(action='SELECT')
                if operation == 'UNION':
                    bpy.ops.ed.undo_push(message='Before Native NURBS Boolean')
                self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID',
                                                       keep_cutter=keep_cutter),
                                 {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                check_volume(volume)
                if operation == 'UNION':
                    bpy.ops.ed.undo_push(message='After Native NURBS Boolean')
                    self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
                    check_volume(16)
                    self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
                    check_volume(volume)
                    with tempfile.TemporaryDirectory() as directory:
                        path = os.path.join(directory, 'native-nurbs-boolean.blend')
                        bpy.ops.object.mode_set(mode='OBJECT')
                        bpy.ops.wm.save_as_mainfile(filepath=path)
                        bpy.ops.wm.open_mainfile(filepath=path)
                        bpy.ops.object.mode_set(mode='EDIT')
                        check_volume(volume)
                        bpy.ops.curve.select_all(action='SELECT')
                        bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': (10, 0, 0)})
                        bpy.ops.curve.select_all(action='SELECT')
                        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                         {'FINISHED'})
                        check_volume(2 * volume)

    def test_native_intersection_preserves_planar_uvs_after_reopen(self):
        obj = self.add_native_box()
        bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': (1, .5, .5)})
        bpy.ops.curve.select_all(action='SELECT')

        def face_corners(obj):
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = evaluated.to_mesh()
            try:
                self.assertEqual(mesh.uv_layers.active.name, 'UVMap')
                uv = mesh.uv_layers.active.uv
                for face in mesh.polygons:
                    if face.area <= 1e-7:
                        continue
                    corners = [(mesh.vertices[mesh.loops[i].vertex_index].co, uv[i].vector)
                               for i in face.loop_indices]
                    axis = max(range(3), key=lambda axis: abs(face.normal[axis]))
                    axes = [i for i in range(3) if i != axis]
                    plane = (axis, round(corners[0][0][axis], 4))
                    yield plane, [(Vector((co[axes[0]], co[axes[1]], 1.)), uv)
                                  for co, uv in corners]
            finally:
                evaluated.to_mesh_clear()

        source_charts = {}
        for plane, corners in face_corners(obj):
            if plane in source_charts:
                continue
            inverse = Matrix([position for position, _ in corners]).inverted()
            source_charts[plane] = [inverse @ Vector([uv[channel] for _, uv in corners])
                                    for channel in range(2)]
        self.assertEqual(len(source_charts), 12)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                         {'FINISHED'})

        def check_charts(obj):
            planes = set()
            for plane, corners in face_corners(obj):
                planes.add(plane)
                chart = source_charts[plane]
                for position, uv in corners:
                    for channel in range(2):
                        self.assertAlmostEqual(uv[channel], chart[channel].dot(position), delta=2e-5)
            self.assertEqual(len(planes), 6)

        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), 2.25, places=4)
        check_charts(obj)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-nurbs-intersection-uv.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            check_charts(bpy.context.object)

    def test_native_intersection_preserves_rounded_uvs_after_reopen(self):
        obj = self.add_native_box()
        obj.data.resolution_u = obj.data.resolution_v = 28
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.bevel(offset=.125, segments=1, surface_shape='CIRCULAR'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        bpy.ops.curve.select_all(action='SELECT')
        bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': (.875, .375, .625)})
        bpy.ops.curve.select_all(action='SELECT')

        def preview(obj, step=1):
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = evaluated.to_mesh()
            try:
                uv = mesh.uv_layers.active.uv
                points = [vertex.co.copy() for vertex in mesh.vertices]
                triangles = [(tuple(face.vertices), [Vector((*uv[i].vector, 0.))
                                                     for i in face.loop_indices])
                             for face in mesh.polygons if face.index % step == 0 and face.area > 1e-12]
                return points, triangles
            finally:
                evaluated.to_mesh_clear()

        source_points, source_triangles = preview(obj)
        tree = BVHTree.FromPolygons(source_points, [indices for indices, _ in source_triangles],
                                    all_triangles=True)
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                         {'FINISHED'})

        def check_texture_coordinates(obj, translation=Vector((0, 0, 0))):
            points, triangles = preview(obj, step=43)
            self.assertGreater(len(triangles), 1000)
            max_error = 0.
            for indices, coordinates in triangles:
                for vertex, uv in zip(indices, coordinates):
                    nearby = tree.find_nearest_range(points[vertex] - translation, .003)
                    self.assertTrue(nearby)
                    matches = []
                    for position, _, face, _ in nearby:
                        source_indices, source_uv = source_triangles[face]
                        triangle = [source_points[index] for index in source_indices]
                        original_uv = barycentric_transform(position, *triangle, *source_uv)
                        matches.append((original_uv - uv).length)
                    max_error = max(max_error, min(matches))
            # The previews independently approximate the curved supports and can sample
            # either side of a seam. The old chart switch displaced UVs by up to .67.
            self.assertLess(max_error, .001)

        check_texture_coordinates(obj)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'native-nurbs-rounded-uv.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            obj = bpy.context.object
            check_texture_coordinates(obj)
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            bpy.ops.curve.select_all(action='SELECT')
            translation = Vector((.25, -.125, .375))
            self.assertEqual(bpy.ops.transform.translate(value=translation), {'FINISHED'})
            check_texture_coordinates(obj, translation)

    def assert_native_piece_volumes(self, expected, *, delta=1e-5):
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                               sum(expected), delta=delta)
        obj = bpy.context.object
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.to_mesh()
        preview = bmesh.new()
        try:
            preview.from_mesh(mesh)
            preview.normal_update()
            remaining = set(preview.faces)
            volumes = []
            while remaining:
                pending = [remaining.pop()]
                volume = 0.0
                while pending:
                    face = pending.pop()
                    volume += face.calc_area() * face.normal.dot(face.verts[0].co) / 3
                    for edge in face.edges:
                        for adjacent in edge.link_faces:
                            if adjacent in remaining:
                                remaining.remove(adjacent)
                                pending.append(adjacent)
                volumes.append(volume)
            self.assertEqual(len(volumes), len(expected))
            for volume, reference in zip(sorted(volumes), sorted(expected)):
                self.assertAlmostEqual(volume, reference, delta=delta)
        finally:
            preview.free()
            evaluated.to_mesh_clear()

    def test_boolean_on_drawn_nurbs_ellipse(self):
        for segments in (4, 32):
            with self.subTest(segments=segments):
                self.setUp()
                obj = self.add_native_box()
                obj.data.resolution_u = 32
                self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.draw_ellipse(
                    points='0 1 .25 .75 1 .25 0 1.5 .25', preview_points=segments), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 0, 2)}),
                                 {'FINISHED'})
                area = .375 * math.pi
                self.assert_native_piece_volumes((8, 2 * area), delta=.001)
                self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                self.assert_native_piece_volumes((8 + .25 * area,), delta=.001)

    def test_overlapping_native_spline_cylinders(self):
        def check_wall_uvs():
            obj = bpy.context.object.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = obj.to_mesh()
            try:
                uv = mesh.uv_layers.active.uv
                origins = set()
                for face in mesh.polygons:
                    corners = tuple(face.loop_indices)
                    heights = tuple(mesh.vertices[mesh.loops[i].vertex_index].co.z for i in corners)
                    if max(heights) - min(heights) < 1e-6:
                        continue
                    # Wall V is normalized over its original two-unit sweep.
                    shift = round(heights[0] - 2 * uv[corners[0]].vector.y)
                    origins.add(shift)
                    for height, i in zip(heights, corners, strict=True):
                        self.assertAlmostEqual(height - 2 * uv[i].vector.y, shift, delta=1e-5)
                self.assertEqual(origins, {0, 1})
            finally:
                obj.to_mesh_clear()

        obj = self.add_line()
        obj.data.resolution_u = obj.data.resolution_v = 20
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.delete(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_circle(points='0 0 0 1 0 0', preview_points=16),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.dissolve_limited(), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 0, 2)}),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': (0, 0, 1)}),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})

        with tempfile.TemporaryDirectory() as directory:
            original = os.path.join(directory, 'overlapping-spline-cylinders.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=original), {'FINISHED'})
            for operation, height in (('UNION', 3), ('INTERSECT', 1), ('SUBTRACT', 1)):
                with self.subTest(operation=operation):
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=original), {'FINISHED'})
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                     {'FINISHED'})
                    self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                           height * math.pi, delta=.01)
                    if operation == 'UNION':
                        result = os.path.join(directory, 'united-spline-cylinder.blend')
                        self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=result), {'FINISHED'})
                        self.assertEqual(bpy.ops.wm.open_mainfile(filepath=result), {'FINISHED'})
                        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                               height * math.pi, delta=.01)
                        self.assertRegex(bpy.context.scene.statistics(bpy.context.view_layer),
                                         r'Faces:\d+/4\b')
                        check_wall_uvs()
                        self.add_box_from_edge((-2, -2, .5), (4, 4, 2))
                        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
                        self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT',
                                                              solver='SOLID'), {'FINISHED'})
                        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                               2 * math.pi, delta=.01)
                        self.assertRegex(bpy.context.scene.statistics(bpy.context.view_layer),
                                         r'Faces:\d+/4\b')
                        check_wall_uvs()

    def test_native_nurbs_union_along_straight_rim(self):
        obj = self.add_native_box()
        obj.data.resolution_u = 32
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.transform.resize(value=(.5, .375, .8125), center_override=(0, 0, 0)),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.transform.translate(value=(2, .125, -.375)), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_ellipse(
            points='2.5 .5 -.25 2.875 .5 -.25 2.5 .875 -.25', preview_points=8), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 0, 2)}),
                         {'FINISHED'})
        area = math.pi * .375**2
        self.assert_native_piece_volumes((1.21875, 2 * area), delta=.002)
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        # The box covers half the disc over 1.5 units of the extrusion.
        volume = 1.21875 + 1.25 * area
        self.assert_native_piece_volumes((volume,), delta=.002)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'nurbs-union-along-rim.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes((volume,), delta=.002)

    def test_split_native_nurbs_bodies(self):
        cases = (((1, .5, .5), False, (2.25, 5.75)),
                 ((1, .5, .5), True, (2.25, 5.75, 8)),
                 ((3, 0, 0), False, (8,)),
                 ((0, 0, 0), False, (8,)))
        for translation, keep_cutter, pieces in cases:
            with self.subTest(translation=translation, keep_cutter=keep_cutter):
                self.setUp()
                obj = self.add_native_box()
                self.assertEqual(bpy.ops.curve.duplicate_move(
                    TRANSFORM_OT_translate={'value': translation}), {'FINISHED'})
                bpy.ops.curve.select_all(action='SELECT')
                bpy.ops.ed.undo_push(message='Before Native NURBS Split')
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID',
                                                       keep_cutter=keep_cutter), {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                self.assert_native_piece_volumes(pieces)
                bpy.ops.ed.undo_push(message='After Native NURBS Split')
                self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
                self.assert_native_piece_volumes((8, 8))
                self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
                self.assert_native_piece_volumes(pieces)

    def test_split_native_nurbs_sheet(self):
        def piece_stats(obj):
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = evaluated.to_mesh()
            preview = bmesh.new()
            try:
                preview.from_mesh(mesh)
                self.assertTrue(all(len(edge.link_faces) < 3 for edge in preview.edges))
                remaining = set(preview.faces)
                pieces = []
                while remaining:
                    pending = [remaining.pop()]
                    area = 0.
                    low = math.inf
                    high = -math.inf
                    while pending:
                        face = pending.pop()
                        area += face.calc_area()
                        low = min(low, *(v.co.z for v in face.verts))
                        high = max(high, *(v.co.z for v in face.verts))
                        for edge in face.edges:
                            for neighbor in edge.link_faces:
                                if neighbor in remaining:
                                    remaining.remove(neighbor)
                                    pending.append(neighbor)
                    pieces.append((area, low, high))
                return sorted(pieces)
            finally:
                preview.free()
                evaluated.to_mesh_clear()

        cases = ((False, False), (False, True), (True, False), (True, True))
        for curved, keep in cases:
            with (
                self.subTest(curved=curved, keep_cutter=keep),
                tempfile.TemporaryDirectory() as directory,
            ):
                self.setUp()
                obj = self.add_line()
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                if curved:
                    self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
                    self.assertEqual(bpy.ops.curve.draw_arc(
                        mode='CENTER', points='0 0 0 1 0 0', sweep=1.5), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.extrude_move(
                    TRANSFORM_OT_translate={'value': (0, 0, 2) if curved else (0, 2, 0)}),
                    {'FINISHED'})
                self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
                # The curved sheet ends inside its larger planar cutter.
                points = '-2 -1.5 .75\n2 -1.5 .75' if curved else '-1 1 -1\n1 1 -1'
                self.assertEqual(bpy.ops.curve.draw_line(points=points), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.extrude_move(
                    TRANSFORM_OT_translate={'value': (0, 3, 0) if curved else (0, 0, 2)}),
                    {'FINISHED'})
                self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
                initial = [3, 12] if curved else [4, 4]
                expected = [1.125, 1.875] if curved else [2, 2]
                if keep:
                    expected.append(initial[1])

                def check_areas(areas):
                    actual = piece_stats(bpy.context.object)
                    self.assertEqual(len(actual), len(areas))
                    for (measured, _, _), area in zip(actual, areas):
                        self.assertAlmostEqual(measured, area, delta=.004 if curved else 1e-5)

                self.assertEqual(bpy.ops.ed.undo_push(message='Before Native NURBS Sheet Split'),
                                 {'FINISHED'})
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID',
                                                       keep_cutter=keep), {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                check_areas(expected)
                self.assertEqual(bpy.ops.ed.undo_push(message='After Native NURBS Sheet Split'),
                                 {'FINISHED'})
                self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
                check_areas(initial)
                self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
                check_areas(expected)
                if curved and keep:
                    self.assertEqual(bpy.ops.transform.translate(value=(0, 0, 4)), {'FINISHED'})
                    self.assertEqual([(low, high) for _, low, high in piece_stats(bpy.context.object)],
                                     [(4., 4.75), (4.75, 6.), (.75, .75)])
                path = os.path.join(directory, 'split-nurbs-sheet.blend')
                self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
                self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                obj = bpy.context.object
                self.assertTrue(obj.data.is_native_nurbs)
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                check_areas(expected)
                if curved and keep:
                    self.assertEqual([(low, high) for _, low, high in piece_stats(obj)],
                                     [(4., 4.75), (4.75, 6.), (.75, .75)])

    def test_split_native_solid_with_bounded_sheet(self):
        def add_cutter(points, *, arc=False):
            bpy.ops.curve.select_mode(type='EDGE')
            self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
            if arc:
                self.assertEqual(bpy.ops.curve.draw_arc(mode='THREE_POINTS', points=points),
                                 {'FINISHED'})
            else:
                self.assertEqual(bpy.ops.curve.draw_line(points=points), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.extrude_move(
                TRANSFORM_OT_translate={'value': (0, 4, 0)}), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})

        for shape in ('FLAT', 'KEEP', 'PARTIAL', 'CONCAVE', 'CAVITY', 'CURVED', 'FOLDED', 'MIRRORED'):
            with self.subTest(shape=shape):
                self.setUp()
                obj = self.add_native_box()
                obj.data.resolution_u = 32
                height = .75
                expected = (3, 5)
                if shape == 'MIRRORED':
                    self.assertEqual(bpy.ops.transform.resize(value=(-1, 1, 1)), {'FINISHED'})
                    self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                           -8, places=5)
                if shape in {'CONCAVE', 'CAVITY'}:
                    origin, dimensions = ((-.25, -.5, 1), (.5, 3, 1.5)) if shape == 'CONCAVE' else (
                        (-.5, .5, .5), (1, 1, 1))
                    self.add_box_from_edge(origin, dimensions)
                    bpy.ops.curve.select_all(action='SELECT')
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'),
                                     {'FINISHED'})
                    height, expected = (1.5, (.75, .75, 5.5)) if shape == 'CONCAVE' else (
                        1., (3.5, 3.5))
                if shape == 'CURVED':
                    add_cutter('-2 -1 1 2 -1 1 0 -1 1.5', arc=True)
                    # Integrate the circular section of radius 4.25 over the box's x range.
                    radius = 4.25
                    below = 2 * (math.sqrt(radius**2 - 1) + radius**2 * math.asin(1 / radius) - 5.5)
                    expected = (below, 8 - below)
                elif shape == 'FOLDED':
                    add_cutter('-2 -1 1.25\n0 -1 .75\n2 -1 1.25')
                    expected = (3.5, 4.5)
                else:
                    end = .5 if shape == 'PARTIAL' else 2
                    add_cutter(f'-2 -1 {height}\n{end} -1 {height}')
                if shape == 'PARTIAL':
                    before = self.native_edit_volume()
                    with self.assertRaisesRegex(RuntimeError, 'slit|complete section|does not divide'):
                        bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID')
                    self.assertEqual(self.native_edit_volume(), before)
                    continue
                self.assertEqual(bpy.ops.ed.undo_push(message='Before Solid Split with Sheet'),
                                 {'FINISHED'})
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID',
                                                       keep_cutter=shape == 'KEEP'), {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                if shape == 'KEEP':
                    self.assert_sheet_area(obj, 48)
                    self.assertEqual(bpy.ops.curve.select_all(action='INVERT'), {'FINISHED'})
                    self.assertEqual(bpy.ops.curve.delete(type='FACE'), {'FINISHED'})
                self.assert_native_piece_volumes(expected, delta=.003 if shape == 'CURVED' else 1e-5)
                if shape != 'FLAT':
                    continue
                self.assertEqual(bpy.ops.ed.undo_push(message='After Solid Split with Sheet'),
                                 {'FINISHED'})
                self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
                self.assert_sheet_area(bpy.context.object, 40)
                self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
                self.assert_native_piece_volumes(expected)
                with tempfile.TemporaryDirectory() as directory:
                    path = os.path.join(directory, 'solid-split-with-sheet.blend')
                    bpy.ops.object.mode_set(mode='OBJECT')
                    self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                    bpy.ops.object.mode_set(mode='EDIT')
                    self.assert_native_piece_volumes(expected)
                    bpy.ops.curve.select_all(action='SELECT')
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                     {'FINISHED'})
                    self.assert_native_piece_volumes((8,))

    def test_split_native_nurbs_sheet_rejects_interior_slit(self):
        obj = self.add_line()
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(
            TRANSFORM_OT_translate={'value': (0, 2, 0)}), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_line(points='-.5 1 -1\n.5 1 -1'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(
            TRANSFORM_OT_translate={'value': (0, 0, 2)}), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})

        def preview_faces():
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = evaluated.to_mesh()
            try:
                return [tuple(tuple(mesh.vertices[i].co) for i in face.vertices)
                        for face in mesh.polygons]
            finally:
                evaluated.to_mesh_clear()

        original = preview_faces()
        self.assertTrue(original)
        with self.assertRaisesRegex(RuntimeError, 'slit'):
            bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID')
        self.assertEqual(preview_faces(), original)

    def test_native_nurbs_section_creates_editable_curves(self):
        def evaluated_geometry():
            obj = bpy.context.object
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = evaluated.to_mesh()
            preview = bmesh.new()
            try:
                preview.from_mesh(mesh)
                faces = sorted(tuple(tuple(vertex.co) for vertex in face.verts)
                               for face in preview.faces)
                wires = {tuple(sorted(tuple(vertex.co) for vertex in edge.verts))
                         for edge in preview.edges if edge.is_wire}
                return faces, wires
            finally:
                preview.free()
                evaluated.to_mesh_clear()

        for shape in ('LINE', 'ARC', 'LOOP', 'DISJOINT'):
            with self.subTest(shape=shape), tempfile.TemporaryDirectory() as directory:
                self.setUp()
                obj = self.add_line()
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                if shape == 'ARC':
                    self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
                    self.assertEqual(bpy.ops.curve.draw_arc(
                        mode='CENTER', points='0 0 0 1 0 0', sweep=1.5), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.extrude_move(
                    TRANSFORM_OT_translate={'value': (0, 0, 2) if shape == 'ARC' else (0, 2, 0)}),
                    {'FINISHED'})
                if shape == 'LOOP':
                    self.add_box_from_edge((-.5, .5, -.5), (1, 1, 1))
                else:
                    self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
                    self.assertEqual(bpy.ops.curve.select_all(action='DESELECT'), {'FINISHED'})
                    line, offset = {
                        'ARC': ('-2 -1.5 .75\n2 -1.5 .75', (0, 3, 0)),
                        'LINE': ('-.5 1 -1\n.5 1 -1', (0, 0, 2)),
                        'DISJOINT': ('3 1 -1\n4 1 -1', (0, 0, 2)),
                    }[shape]
                    self.assertEqual(bpy.ops.curve.draw_line(points=line), {'FINISHED'})
                    self.assertEqual(bpy.ops.curve.extrude_move(
                        TRANSFORM_OT_translate={'value': offset}), {'FINISHED'})
                    self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
                original_faces, original_wires = evaluated_geometry()
                self.assertTrue(original_faces)
                if shape == 'DISJOINT':
                    with self.assertRaisesRegex(RuntimeError, 'no bounded intersection curve'):
                        bpy.ops.solid.boolean(operation_mode='SECTION', solver='SOLID')
                    self.assertEqual(evaluated_geometry(), (original_faces, original_wires))
                    continue

                self.assertEqual(bpy.ops.ed.undo_push(message='Before NURBS Section'), {'FINISHED'})
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='SECTION', solver='SOLID'),
                                 {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                faces, wires = evaluated_geometry()
                self.assertEqual(faces, original_faces)
                self.assertTrue(original_wires <= wires)
                section = wires - original_wires
                self.assertTrue(section)
                points = {point for edge in section for point in edge}
                if shape == 'LINE':
                    self.assertEqual(min(points), (-.5, 1, 0))
                    self.assertEqual(max(points), (.5, 1, 0))
                    self.assertTrue(all(y == 1 and z == 0 for _, y, z in points))
                elif shape == 'ARC':
                    self.assertGreater(len(points), 2)
                    for x, y, z in points:
                        self.assertAlmostEqual(math.hypot(x, y), 1, places=6)
                        self.assertAlmostEqual(z, .75, places=6)
                else:
                    self.assertTrue(all(sum(p in edge for edge in section) == 2 for p in points))
                    self.assertGreaterEqual(len(points), 4)
                    self.assertEqual(min(points), (-.5, .5, 0))
                    self.assertEqual(max(points), (.5, 1.5, 0))
                    length = sum(math.dist(a, b) for a, b in section)
                    self.assertAlmostEqual(length, 4, places=5)
                self.assertEqual(bpy.ops.ed.undo_push(message='After NURBS Section'), {'FINISHED'})
                self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
                self.assertEqual(evaluated_geometry(), (original_faces, original_wires))
                self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
                self.assertEqual(evaluated_geometry(), (faces, wires))
                self.assertEqual(bpy.ops.transform.translate(value=(0, 0, 4)), {'FINISHED'})
                moved_faces, moved_wires = evaluated_geometry()
                self.assertEqual(moved_faces, faces)
                self.assertTrue(original_wires <= moved_wires)
                expected = {tuple((x, y, z + 4) for x, y, z in edge) for edge in section}
                for a, b in zip(sorted(moved_wires - original_wires), sorted(expected), strict=True):
                    for point, goal in zip(a, b):
                        self.assertLess(math.dist(point, goal), 1e-6)
                path = os.path.join(directory, 'nurbs-section.blend')
                self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
                self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                self.assertTrue(bpy.context.object.data.is_native_nurbs)
                self.assertEqual(evaluated_geometry(), (moved_faces, moved_wires))

    def test_stitch_native_nurbs_sheets_into_boolean_body(self):
        obj = self.add_line()
        obj.data.resolution_u = 32
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        bpy.ops.curve.select_mode(type='EDGE')
        self.assertEqual(bpy.ops.curve.delete(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.draw_circle(
            points='0 0 0 1 0 0', preview_points=32), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.dissolve_limited(), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(
            TRANSFORM_OT_translate={'value': (0, 0, 2)}), {'FINISHED'})
        for z in (0, 2):
            bpy.ops.curve.select_mode(type='EDGE')
            bpy.ops.curve.select_all(action='DESELECT')
            self.assertEqual(bpy.ops.curve.draw_circle(
                points=f'0 0 {z} 1 0 {z}', preview_points=32), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.dissolve_limited(), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            if z == 0:
                original_volume = self.native_edit_volume()
                with self.assertRaisesRegex(RuntimeError, 'matching borders'):
                    bpy.ops.curve.stitch_solid()
                self.assertEqual(self.native_edit_volume(), original_volume)
        self.assertEqual(bpy.ops.ed.undo_push(message='Before Stitch to Solid'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.stitch_solid(), {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        expected = 2 * math.pi
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                               expected, delta=.004)
        self.assertEqual(bpy.ops.ed.undo_push(message='After Stitch to Solid'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        with self.assertRaises(AssertionError):
            self.native_edit_volume(check_preview_closure=True)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                               expected, delta=.004)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'nurbs-stitched-shell.blend')
            self.assertEqual(bpy.ops.object.mode_set(mode='OBJECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                   expected, delta=.004)
            self.add_box_from_edge((-.5, -.5, 1), (1, 1, 2))
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'),
                             {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                   expected - 1, delta=.004)

    def test_split_reopen_rounded_nurbs_bodies(self):
        self.add_native_box()
        radius = .125
        bpy.ops.curve.select_mode(type='EDGE')
        self.assertEqual(bpy.ops.curve.bevel(offset=radius, segments=1, surface_shape='CIRCULAR'),
                         {'FINISHED'})
        bpy.ops.curve.select_mode(type='FACE')
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.duplicate_move(
            TRANSFORM_OT_translate={'value': (1.5, 0, 0)}), {'FINISHED'})
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'),
                         {'FINISHED'})
        width = 2 - 2 * radius
        rounded_volume = (width**3 + 6 * width**2 * radius + 3 * math.pi * width * radius**2 +
                          4 * math.pi * radius**3 / 3)
        outside = 1.5 * (4 - (4 - math.pi) * radius**2)
        pieces = (outside, rounded_volume - outside)
        self.assert_native_piece_volumes(pieces, delta=.001)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'split-rounded-nurbs.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            if bpy.context.object.mode != 'EDIT':
                bpy.ops.object.mode_set(mode='EDIT')
            self.assert_native_piece_volumes(pieces, delta=.001)
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((rounded_volume,), delta=.001)

    def test_union_of_three_nurbs_bodies_preserves_unselected_geometry(self):
        obj = self.add_native_box()
        self.add_box_from_edge((-.5, .5, .5), (1, 1, 1))
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'),
                         {'FINISHED'})
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), 7, places=5)

        self.add_box_from_edge((0, 0, 0), (2, 2, 2))
        self.add_box_from_edge((1.5, 0, 0), (2, 2, 2))
        self.add_box_from_edge((8, 0, 0), (1, 1, 1))
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='VERT'), {'FINISHED'})
        for spline in obj.data.splines:
            for point in spline.points:
                x, y, z = point.co[:3]
                in_cavity = -.5 <= x <= .5 and .5 <= y <= 1.5 and .5 <= z <= 1.5
                point.select = x < 8 and not in_cavity

        self.assertEqual(bpy.ops.ed.undo_push(message='Before multi-body NURBS Union'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        # The connected exterior is 18 units, half a unit remains hollow,
        # and the unselected cube contributes one unit.
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), 18.5, places=5)
        self.assertEqual(bpy.ops.ed.undo_push(message='After multi-body NURBS Union'), {'FINISHED'})
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), 24, places=5)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), 18.5, places=5)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'three-nurbs-bodies.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            if bpy.context.object.mode != 'EDIT':
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), 18.5,
                                   places=5)

    def test_union_of_three_rounded_nurbs_bodies(self):
        obj = self.add_native_box()
        radius, step = .125, 1.25
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.bevel(offset=radius, segments=1, surface_shape='CIRCULAR'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        # The middle body is a copy of the translated far end.
        for displacement in (2 * step, -step):
            self.assertEqual(bpy.ops.curve.duplicate_move(
                TRANSFORM_OT_translate={'value': (displacement, 0, 0)}), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})

        side = 2 - 2 * radius
        box_volume = (side**3 + 6 * side**2 * radius + 3 * math.pi * side * radius**2 +
                      4 * math.pi * radius**3 / 3)
        section_area = 4 - (4 - math.pi) * radius**2
        expected = box_volume + 2 * step * section_area
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), expected,
                               delta=.001)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'three-rounded-nurbs-bodies.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            if bpy.context.object.mode != 'EDIT':
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), expected,
                                   delta=.001)

    def test_union_of_three_rounded_nurbs_bodies_at_right_angle(self):
        obj = self.add_native_box()
        self.assertEqual(bpy.ops.curve.select_mode(type='EDGE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.bevel(offset=.125, segments=1, surface_shape='CIRCULAR'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        for displacement in ((1.25, 1.25, 0), (0, -1.25, 0)):
            self.assertEqual(bpy.ops.curve.duplicate_move(
                TRANSFORM_OT_translate={'value': displacement}), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'), {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        # Integrate the maximum of the three rounded boxes' vertical sections.
        expected = 17.8822
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), expected,
                               delta=.001)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'three-rounded-nurbs-bodies-at-right-angle.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            if bpy.context.object.mode != 'EDIT':
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), expected,
                                   delta=.001)

    def test_single_segment_rounded_nurbs_body_runs_solid_boolean(self):
        # Section integration gives the expected union and slab volumes.
        cases = (
            ((5, 0, 0), 'Z', 0, None, None),
            ((1, .5, .5), 'Z', 0, 13.56477, None),
            ((1, .5, .5), 'Z', 17, 13.47446, None),
            ((1, .5, .5), 'Z', 37, 13.38757, .558697),
            ((.875, .375, .625), 'X', 25, 13.252668, .590367),
        )
        for displacement, axis, angle, union_volume, slab_volume in cases:
            with self.subTest(displacement=displacement, axis=axis, angle=angle):
                self.setUp()
                obj = self.add_native_box()
                bpy.ops.curve.select_mode(type='EDGE')
                self.assertEqual(
                    bpy.ops.curve.bevel(offset=.15, segments=1, surface_shape='CIRCULAR'),
                    {'FINISHED'})
                bpy.ops.curve.select_mode(type='FACE')
                bpy.ops.curve.select_all(action='SELECT')
                volume = self.native_edit_volume()
                self.assertGreater(volume, 7.88)
                self.assertLess(volume, 7.90)

                bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': displacement})
                if angle:
                    self.assertEqual(bpy.ops.transform.rotate(value=math.radians(angle),
                                                              orient_axis=axis),
                                     {'FINISHED'})
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                # Leave room for display tessellation error.
                expected = 2 * volume if union_volume is None else union_volume
                self.assertAlmostEqual(self.native_edit_volume(), expected, delta=5e-4)
                if slab_volume is not None:
                    with tempfile.TemporaryDirectory() as directory:
                        path = os.path.join(directory, 'rounded-nurbs-union.blend')
                        self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                        self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                        if bpy.context.object.mode != 'EDIT':
                            bpy.ops.object.mode_set(mode='EDIT')
                        self.assertAlmostEqual(self.native_edit_volume(), expected, delta=5e-4)

                    bpy.ops.curve.select_mode(type='EDGE')
                    bpy.ops.curve.select_all(action='DESELECT')
                    self.assertEqual(bpy.ops.curve.draw_line(points='-4 -3 1.96875\n4 -3 1.96875'),
                                     {'FINISHED'})
                    self.assertEqual(
                        bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 8, 0)}),
                        {'FINISHED'})
                    self.assertEqual(bpy.ops.curve.select_linked(), {'FINISHED'})
                    bpy.ops.curve.select_mode(type='FACE')
                    self.assertEqual(
                        bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 0, .125)}),
                        {'FINISHED'})
                    bpy.ops.curve.select_all(action='SELECT')
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                                     {'FINISHED'})
                    self.assertAlmostEqual(self.native_edit_volume(), slab_volume, delta=5e-4)

    def test_rounded_nurbs_boolean_preserves_gap_between_trimmed_faces(self):
        for operation, bodies in (('UNION', 2), ('SUBTRACT', 1)):
            with self.subTest(operation=operation):
                self.setUp()
                self.add_native_box()
                bpy.ops.curve.select_mode(type='EDGE')
                self.assertEqual(
                    bpy.ops.curve.bevel(offset=.125, segments=1, surface_shape='CIRCULAR'),
                    {'FINISHED'})
                bpy.ops.curve.select_mode(type='FACE')
                bpy.ops.curve.select_all(action='SELECT')
                volume = self.native_edit_volume(check_preview_closure=True)

                # The box extents touch, while the rounded trims leave a gap.
                self.assertEqual(bpy.ops.curve.duplicate_move(
                    TRANSFORM_OT_translate={'value': (2, 1.875, .25)}), {'FINISHED'})
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                 {'FINISHED'})
                self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                       bodies * volume, delta=.001)

    def test_fully_rounded_nurbs_bodies_sharing_a_planar_face(self):
        self.check_fully_rounded_nurbs_boolean((2, 1.5, .25))

    def test_fully_rounded_nurbs_bodies_sharing_only_an_edge(self):
        self.check_fully_rounded_nurbs_boolean((2, 1.75, .25))

    def test_fully_rounded_nurbs_bodies_sharing_the_entire_face(self):
        self.check_fully_rounded_nurbs_boolean((2, 0, 0))

    def test_fully_rounded_nurbs_bodies_with_partly_aligned_face_borders(self):
        for y_offset, z_offset in ((0, .25), (1.5, 0)):
            with self.subTest(y_offset=y_offset, z_offset=z_offset):
                self.check_fully_rounded_nurbs_boolean((2, y_offset, z_offset))

    def test_fully_rounded_nurbs_bodies_with_overlapping_sweeps(self):
        self.check_fully_rounded_nurbs_boolean((1.5, 0, 0))

    def test_fully_rounded_nurbs_bodies_with_crossing_sweeps(self):
        self.check_fully_rounded_nurbs_boolean((1.5, 0, .25))

    def test_fully_rounded_nurbs_bodies_with_point_contact_at_plane_rims(self):
        self.check_fully_rounded_nurbs_boolean((1, .5, 0))

    def test_fully_rounded_nurbs_bodies_with_cuts_ending_at_corners(self):
        self.check_fully_rounded_nurbs_boolean((1.5, .125, 0))

    def test_fully_rounded_nurbs_bodies_with_shared_straight_and_curved_rims(self):
        # Integrate both rounded bodies to the right of x=.75 and subtract
        # their shared volume on that side once.
        self.check_fully_rounded_nurbs_boolean(
            (1.5, .125, .125), recut=((.75, -1, -1), (3, 4, 4), 7.057157694950465))

    def test_boolean_of_rounded_nurbs_rotated_on_two_axes(self):
        self.add_native_box()
        radius = .125
        bpy.ops.curve.select_mode(type='EDGE')
        self.assertEqual(bpy.ops.curve.bevel(offset=radius, segments=1, surface_shape='CIRCULAR'),
                         {'FINISHED'})
        bpy.ops.curve.select_mode(type='FACE')
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.duplicate_move(
            TRANSFORM_OT_translate={'value': (1, .5, .5)}), {'FINISHED'})
        for axis, degrees in (('X', 19), ('Z', 37)):
            self.assertEqual(bpy.ops.transform.rotate(value=math.radians(degrees),
                                                       orient_axis=axis,
                                                       center_override=(1, 1.5, 1.5)), {'FINISHED'})
        bpy.ops.curve.select_all(action='SELECT')
        width = 2 - 2 * radius
        volume = (width**3 + 6 * width**2 * radius + 3 * math.pi * width * radius**2 +
                  4 * math.pi * radius**3 / 3)
        # Integrate the common vertical intervals of the two rounded boxes.
        overlap = 2.39677015
        cases = (('UNION', 2 * volume - overlap), ('SUBTRACT', volume - overlap),
                 ('INTERSECT', overlap))
        with tempfile.TemporaryDirectory() as directory:
            source = os.path.join(directory, 'tilted-rounded-source.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=source), {'FINISHED'})
            for operation, expected in cases:
                with self.subTest(operation=operation):
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=source), {'FINISHED'})
                    if bpy.context.object.mode != 'EDIT':
                        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                     {'FINISHED'})
                    self.assert_native_piece_volumes((expected,), delta=.001)
                    result = os.path.join(directory, 'tilted-rounded-result.blend')
                    self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=result), {'FINISHED'})
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=result), {'FINISHED'})
                    if bpy.context.object.mode != 'EDIT':
                        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
                    self.assert_native_piece_volumes((expected,), delta=.001)

            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=source), {'FINISHED'})
            if bpy.context.object.mode != 'EDIT':
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'),
                             {'FINISHED'})
            pieces = (volume - overlap, overlap)
            self.assert_native_piece_volumes(pieces, delta=.001)
            split = os.path.join(directory, 'tilted-rounded-split.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=split), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=split), {'FINISHED'})
            if bpy.context.object.mode != 'EDIT':
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes(pieces, delta=.001)
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((volume,), delta=.001)

    def test_rejoin_rounded_nurbs_body_split_into_three_pieces(self):
        self.add_native_box()
        bpy.ops.curve.select_mode(type='EDGE')
        self.assertEqual(bpy.ops.curve.bevel(offset=.125, segments=1, surface_shape='CIRCULAR'),
                         {'FINISHED'})
        original_volume = self.native_edit_volume(check_preview_closure=True)
        self.add_box_from_edge((-.75, -1, -.5), (1, 4, 4), shear=(2, 1))
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SPLIT', solver='SOLID'),
                         {'FINISHED'})
        # Integrate the three X intervals of the rounded box cut by the slab.
        pieces = (6.44821, 1.47339, .0005393)
        self.assert_native_piece_volumes(pieces, delta=.0003)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'slanted-slab-split.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            if bpy.context.object.mode != 'EDIT':
                self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
            self.assert_native_piece_volumes(pieces, delta=.0003)
            self.assertEqual(bpy.ops.curve.select_all(action='SELECT'), {'FINISHED'})
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                             {'FINISHED'})
            self.assert_native_piece_volumes((original_volume,), delta=.0003)

    def test_intersect_reopened_near_tangent_rounded_subtraction(self):
        obj = self.add_native_box()
        bpy.ops.curve.select_mode(type='EDGE')
        self.assertEqual(bpy.ops.curve.bevel(offset=.125, segments=1, surface_shape='CIRCULAR'),
                         {'FINISHED'})
        bpy.ops.curve.select_mode(type='FACE')
        bpy.ops.curve.select_all(action='SELECT')
        shift = .125 - 1 / 1024
        self.assertEqual(bpy.ops.curve.duplicate_move(
            TRANSFORM_OT_translate={'value': (1.5, shift, shift)}), {'FINISHED'})
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'), {'FINISHED'})
        self.assertEqual(bpy.context.object, obj)
        # Reference volumes integrate the rounded-box cross sections separately from the solver.
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                               6.19035506, delta=.001)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'rounded-subtraction.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            cutters = ((.75, (0, 0), .10523704),
                       (.6875, (.25, 0), .08922666),
                       # The last extrusion follows the tilted face's local axes.
                       (.625, (.25, .125), .10170893))
            for x, shear, expected in cutters:
                with self.subTest(shear=shear):
                    self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                    if bpy.context.object.mode != 'EDIT':
                        bpy.ops.object.mode_set(mode='EDIT')
                    self.add_box_from_edge((x, -1, -1), (3, 4, 4), shear=shear)
                    bpy.ops.curve.select_all(action='SELECT')
                    self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                                     {'FINISHED'})
                    self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                           expected, delta=.001)

    def check_fully_rounded_nurbs_boolean(self, translation, *, recut=None):
        radius = .125
        width = 2 - 2 * radius
        volume = (width**3 + 6 * width**2 * radius + 3 * math.pi * width * radius**2 +
                  4 * math.pi * radius**3 / 3)
        added = volume
        x, y, z = translation
        if x != 2 and y == z == 0:
            # For an axial shift shorter than the inset width, each fiber
            # overlaps. Its added length is the shift across the projection.
            self.assertTrue(0 < x <= width)
            projected_area = 4 - (4 - math.pi) * radius**2
            added = x * projected_area
        elif x != 2 and y and z:
            extents = tuple(2 - coordinate for coordinate in translation)
            self.assertGreaterEqual(min(translation), radius)
            self.assertGreaterEqual(min(extents), 2 * radius)
            # Each body removes three rounded edge strips and one rounded
            # corner from the overlap prism. The removed volumes are disjoint.
            removed = ((1 - math.pi / 4) * radius**2 * (sum(extents) - 3 * radius) +
                       (1 - math.pi / 6) * radius**3)
            added = volume - (math.prod(extents) - 2 * removed)
        elif x != 2:
            # Each section along the stationary axis retains two rounded
            # corners. Integrate the overlap area along that axis.
            self.assertEqual(translation.count(0), 1)
            lateral = y + z
            self.assertTrue(radius <= min(x, lateral) <= max(x, lateral) < width)
            radius_integral = width * radius + math.pi * radius**2 / 2
            squared_radius_integral = width * radius**2 + 4 * radius**3 / 3
            shared = (2 * (width - x) * (width - lateral) +
                      2 * (2 * width - x - lateral) * radius_integral +
                      (2 + math.pi / 2) * squared_radius_integral)
            added = volume - shared
        cases = (('UNION', volume + added), ('SUBTRACT', added), ('INTERSECT', volume - added))
        for operation, expected in cases:
            with self.subTest(operation=operation):
                self.setUp()
                obj = self.add_native_box()
                bpy.ops.curve.select_mode(type='EDGE')
                self.assertEqual(
                    bpy.ops.curve.bevel(offset=radius, segments=1, surface_shape='CIRCULAR'),
                    {'FINISHED'})
                bpy.ops.curve.select_mode(type='FACE')
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.curve.duplicate_move(
                    TRANSFORM_OT_translate={'value': translation}), {'FINISHED'})
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.solid.boolean(operation_mode=operation, solver='SOLID'),
                                 {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=bool(expected)),
                                       expected, delta=.001)
                if operation == 'UNION':
                    with tempfile.TemporaryDirectory() as directory:
                        path = os.path.join(directory, 'temporary-rounded-contact.blend')
                        self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                        self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                        if bpy.context.object.mode != 'EDIT':
                            bpy.ops.object.mode_set(mode='EDIT')
                        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                               expected, delta=.001)
                    if recut is not None:
                        origin, dimensions, recut_volume = recut
                        self.add_box_from_edge(origin, dimensions)
                        bpy.ops.curve.select_all(action='SELECT')
                        self.assertEqual(bpy.ops.solid.boolean(
                            operation_mode='INTERSECT', solver='SOLID'), {'FINISHED'})
                        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                               recut_volume, delta=.001)

    def test_limited_dissolve_removes_redundant_boundary_vertices(self):
        for mode in ('VERT', 'EDGE', 'FACE'):
            with self.subTest(mode=mode):
                self.setUp()
                ob = self.add_line()
                self.extrude((0, 2, 0))
                self.extrude((0, 1, 0))
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.curve.select_all(action='SELECT')
                bpy.ops.curve.select_mode(type=mode)
                self.assertEqual(bpy.ops.curve.dissolve_limited(), {'FINISHED'})
                stats = bpy.context.scene.statistics(bpy.context.view_layer)
                for domain, total in (('Verts', 4), ('Edges', 4), ('Faces', 1)):
                    self.assertRegex(stats, rf'{domain}:{total}/{total}(?: |$)')
                bpy.ops.object.mode_set(mode='OBJECT')
                self.assert_sheet_area(ob, 6.0)

    def test_limited_dissolve_preserves_vertices_used_by_other_faces(self):
        ob = self.add_line()
        self.extrude((0, 2, 0))
        self.extrude((0, 1, 0))
        for spline in ob.data.splines:
            for point in spline.points:
                point.select = point.co.x == -1 and point.co.y <= 2
        self.extrude((-2, 0, 0))
        self.assertEqual(len(ob.data.splines), 3)
        for i, spline in enumerate(ob.data.splines):
            for point in spline.points:
                point.select = i < 2
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_mode(type='FACE')
        self.assertEqual(bpy.ops.curve.dissolve_limited(), {'FINISHED'})
        stats = bpy.context.scene.statistics(bpy.context.view_layer)
        for domain, total in (('Verts', 7), ('Edges', 8), ('Faces', 2)):
            self.assertRegex(stats, rf'{domain}:\d+/{total}(?: |$)')
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assert_sheet_area(ob, 10.0)

    def test_limited_dissolve_cleans_an_existing_face_with_boundary_midpoints(self):
        ob = self.add_line()
        bpy.ops.object.mode_set(mode='EDIT')
        self.assertEqual(bpy.ops.curve.draw_line(
            points='1 0 0\n1 2 0\n1 3 0\n-1 3 0\n-1 2 0\n-1 0 0'), {'FINISHED'})
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.remove_doubles(threshold=1e-6), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
        # This is already one face: the remaining edit must remove its collinear vertices.
        self.assertEqual(bpy.ops.curve.dissolve_limited(), {'FINISHED'})
        stats = bpy.context.scene.statistics(bpy.context.view_layer)
        for domain, total in (('Verts', 4), ('Edges', 4), ('Faces', 1)):
            self.assertRegex(stats, rf'{domain}:{total}/{total}(?: |$)')
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assert_sheet_area(ob, 6.0)

    def test_limited_dissolve_preserves_a_boundary_vertex_with_an_attached_wire(self):
        ob = self.add_line()
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.draw_line(points='1 0 0\n1 2 0\n1 3 0\n-1 3 0\n-1 2 0\n-1 0 0')
        bpy.ops.curve.select_all(action='SELECT')
        bpy.ops.curve.remove_doubles(threshold=1e-6)
        self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
        bpy.ops.curve.draw_line(points='-1 2 0\n-2 2 0')
        bpy.ops.curve.select_all(action='SELECT')
        bpy.ops.curve.remove_doubles(threshold=1e-6)
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.dissolve_limited(), {'FINISHED'})
        stats = bpy.context.scene.statistics(bpy.context.view_layer)
        for domain, total in (('Verts', 6), ('Edges', 6), ('Faces', 1)):
            self.assertRegex(stats, rf'{domain}:\d+/{total}(?: |$)')
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assert_sheet_area(ob, 6.0)

    def test_union_of_affine_rounded_nurbs_bodies(self):
        displacement = (.875, .375, .625)
        center = (.875, 1.375, 1.625)
        # Integrate the overlapping Z intervals of both rounded box supports.
        cases = ((1, 0, 13.28233244), (-1, 0, 13.28233244), (1, 23, 13.31587180))
        for reflection, tilt, expected_volume in cases:
            with self.subTest(reflection=reflection, tilt=tilt), tempfile.TemporaryDirectory() as directory:
                self.setUp()
                obj = self.add_native_box()
                bpy.ops.curve.select_mode(type='EDGE')
                self.assertEqual(
                    bpy.ops.curve.bevel(offset=.15, segments=1, surface_shape='CIRCULAR'),
                    {'FINISHED'})
                bpy.ops.curve.select_mode(type='FACE')
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.curve.duplicate_move(
                    TRANSFORM_OT_translate={'value': displacement}), {'FINISHED'})
                self.assertEqual(bpy.ops.transform.resize(
                    value=(1.125, .875, reflection * 1.0625), center_override=center), {'FINISHED'})
                self.assertEqual(bpy.ops.transform.rotate(
                    value=math.radians(17), orient_axis='Z', center_override=center), {'FINISHED'})
                if tilt:
                    self.assertEqual(bpy.ops.transform.rotate(
                        value=math.radians(tilt), orient_axis='X', center_override=center),
                        {'FINISHED'})
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                self.assertEqual(bpy.context.object, obj)
                self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                       expected_volume, delta=.001)

                path = os.path.join(directory, 'affine-rounded-nurbs-union.blend')
                self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                if bpy.context.object.mode != 'EDIT':
                    bpy.ops.object.mode_set(mode='EDIT')
                self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                       expected_volume, delta=.001)

    def add_box_from_edge(self, origin, dimensions, *, shear=(0, 0)):
        x, y, z = origin
        width, depth, height = dimensions
        side_shear, top_shear = shear
        bpy.ops.curve.select_mode(type='EDGE')
        bpy.ops.curve.select_all(action='DESELECT')
        self.assertEqual(bpy.ops.curve.draw_line(points=f'{x} {y} {z}\n{x + width} {y} {z}'),
                         {'FINISHED'})
        self.assertEqual(bpy.ops.curve.extrude_move(
            TRANSFORM_OT_translate={'value': (side_shear, depth, 0)}), {'FINISHED'})
        self.assertEqual(bpy.ops.curve.select_linked(), {'FINISHED'})
        bpy.ops.curve.select_mode(type='FACE')
        self.assertEqual(bpy.ops.curve.extrude_move(
            TRANSFORM_OT_translate={'value': (top_shear, 0, height)}), {'FINISHED'})

    def check_reopened_rounded_cavity(self, scale, *, turn, mirrored=False, split=False):
        radius = .15
        self.add_native_box()
        bpy.ops.curve.select_mode(type='EDGE')
        self.assertEqual(bpy.ops.curve.bevel(offset=radius, segments=1, surface_shape='CIRCULAR'),
                         {'FINISHED'})
        bpy.ops.curve.select_mode(type='FACE')
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.duplicate_move(
            TRANSFORM_OT_translate={'value': (0, 0, 0)}), {'FINISHED'})
        self.assertEqual(bpy.ops.transform.resize(
            value=(scale, scale, scale), center_override=(0, 1, 1)), {'FINISHED'})
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'),
                         {'FINISHED'})
        cavity_volume = self.native_edit_volume(check_preview_closure=True)
        side = 2 - 2 * radius
        rounded_box_volume = (side**3 + 6 * side**2 * radius +
                              3 * math.pi * side * radius**2 + 4 * math.pi * radius**3 / 3)
        self.assertAlmostEqual(cavity_volume, (1 - scale**3) * rounded_box_volume, delta=.001)
        bpy.ops.curve.select_all(action='SELECT')
        if turn:
            self.assertEqual(bpy.ops.transform.rotate(value=math.radians(turn), orient_axis='Z',
                                                      center_override=(0, 1, 1)), {'FINISHED'})
        if mirrored:
            self.assertEqual(bpy.ops.transform.resize(value=(1, -1, 1), center_override=(0, 1, 1)),
                             {'FINISHED'})
        transformed_volume = self.native_edit_volume(check_preview_closure=True)
        self.assertAlmostEqual(transformed_volume, -cavity_volume if mirrored else cavity_volume,
                               places=5)

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'rounded-nurbs-cavity.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            if bpy.context.object.mode != 'EDIT':
                bpy.ops.object.mode_set(mode='EDIT')
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                   transformed_volume, places=6)

            # Both slabs cross the constant central section of the rounded boxes.
            wall_area = (1 - scale**2) * (4 - (4 - math.pi) * radius**2)
            self.add_box_from_edge((-4, -3, .75), (8, 8, .5))
            bpy.ops.curve.select_all(action='SELECT')
            if split:
                # Filling the middle turns the original cavity into two enclosed pockets.
                self.assertEqual(bpy.ops.solid.boolean(operation_mode='UNION', solver='SOLID'),
                                 {'FINISHED'})
                union_volume = cavity_volume + 32 - .5 * wall_area
                self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                       union_volume, delta=.001)
                path = os.path.join(directory, 'rounded-nurbs-pockets.blend')
                self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
                self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
                if bpy.context.object.mode != 'EDIT':
                    bpy.ops.object.mode_set(mode='EDIT')
                self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                       union_volume, delta=.001)
                self.add_box_from_edge((-4, -3, .375), (8, 8, .25))
                bpy.ops.curve.select_all(action='SELECT')
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                             {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                   (.25 if split else .5) * wall_area, delta=.001)

    def test_intersect_reopened_mirrored_nurbs_cavity_with_slab(self):
        self.check_reopened_rounded_cavity(.5, turn=45, mirrored=True)

    def test_intersect_reopened_wide_nurbs_cavity_with_slab(self):
        self.check_reopened_rounded_cavity(.9375, turn=45)

    def test_intersect_reopened_two_nurbs_pockets_with_slab(self):
        self.check_reopened_rounded_cavity(.875, turn=45, split=True)

    def test_intersect_reopened_nurbs_pockets_with_overlapping_bounds(self):
        self.add_line()
        self.assertEqual(bpy.ops.object.mode_set(mode='EDIT'), {'FINISHED'})
        bpy.ops.curve.select_mode(type='EDGE')
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.delete(type='EDGE'), {'FINISHED'})
        self.add_box_from_edge((-3, -3, 0), (6, 6, 4))
        for x in (-1.5, .5):
            self.add_box_from_edge((x, -1.5, 1), (1, 3, 2))
            bpy.ops.curve.select_all(action='SELECT')
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='SUBTRACT', solver='SOLID'),
                             {'FINISHED'})
        self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True), 132, places=5)

        # Rotation makes the bounding boxes overlap while the two pockets stay separate.
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.transform.rotate(value=math.pi / 4, orient_axis='Z',
                                                  center_override=(0, 0, 2)), {'FINISHED'})
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'rotated-parallel-pockets.blend')
            self.assertEqual(bpy.ops.wm.save_as_mainfile(filepath=path), {'FINISHED'})
            self.assertEqual(bpy.ops.wm.open_mainfile(filepath=path), {'FINISHED'})
            if bpy.context.object.mode != 'EDIT':
                bpy.ops.object.mode_set(mode='EDIT')
            self.add_box_from_edge((-6, -6, 1.5), (12, 12, 1))
            bpy.ops.curve.select_all(action='SELECT')
            self.assertEqual(bpy.ops.solid.boolean(operation_mode='INTERSECT', solver='SOLID'),
                             {'FINISHED'})
            self.assertAlmostEqual(self.native_edit_volume(check_preview_closure=True),
                                   36 - 2 * 3, places=5)

    def test_limited_dissolve_round_bevel_survives_save_and_reload(self):
        def totals():
            stats = bpy.context.scene.statistics(bpy.context.view_layer)
            match = re.search(r'Verts:\d+/(\d+) \| Edges:\d+/(\d+) \| Faces:\d+/(\d+)', stats)
            self.assertIsNotNone(match, stats)
            return tuple(map(int, match.groups()))

        def bounds(ob):
            bpy.context.view_layer.update()
            evaluated = ob.evaluated_get(bpy.context.evaluated_depsgraph_get())
            mesh = evaluated.to_mesh()
            self.assertIsNotNone(mesh)
            try:
                self.assertGreater(len(mesh.polygons), 0)
                return tuple((min(v.co[axis] for v in mesh.vertices),
                              max(v.co[axis] for v in mesh.vertices)) for axis in range(3))
            finally:
                evaluated.to_mesh_clear()

        for shape in ('CIRCULAR', 'SUBDIVISION'):
            with self.subTest(shape=shape), tempfile.TemporaryDirectory() as directory:
                self.setUp()
                ob = self.add_line()
                name = ob.name
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 2, 0)})
                bpy.ops.curve.select_all(action='SELECT')
                bpy.ops.curve.select_mode(type='FACE')
                bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={'value': (0, 0, 2)})
                bpy.ops.curve.select_mode(type='EDGE')
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.curve.bevel(offset=0.2, segments=3, surface_shape=shape),
                                 {'FINISHED'})
                bpy.ops.curve.select_all(action='SELECT')
                before = totals()
                bpy.ops.object.mode_set(mode='OBJECT')
                original_bounds = bounds(ob)
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.curve.dissolve_limited(), {'FINISHED'})
                bpy.ops.object.mode_set(mode='OBJECT')
                path = os.path.join(directory, 'dissolved_round_bevel.blend')
                bpy.ops.wm.save_as_mainfile(filepath=path)
                bpy.ops.wm.open_mainfile(filepath=path)
                ob = bpy.data.objects[name]
                self.assertTrue(ob.data.is_native_nurbs)
                for old, new in zip(original_bounds, bounds(ob)):
                    for a, b in zip(old, new):
                        self.assertAlmostEqual(a, b, places=7)
                bpy.ops.object.mode_set(mode='EDIT')
                after = totals()
                self.assertTrue(all(a < b for a, b in zip(after, before)), (before, after))
                print('NURBS round dissolve', shape, before, '->', after)

    def test_extrude_move_enters_native_before_rounding_a_freehand_box(self):
        # E must use one double-precision displacement for the entire cap, even
        # before the user has explicitly entered an edge or face selection mode.
        # These displacements reproduce a user's line -> face -> box workflow;
        # independent float additions used to warp the top by about 1e-7 units.
        for segments in (1, 3):
            with self.subTest(segments=segments):
                bpy.ops.wm.read_factory_settings(use_empty=True)
                ob = self.add_line()
                bpy.ops.object.mode_set(mode='EDIT')
                self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={
                    'value': (0.9579973220825195, 2.8244473934173584, 0.5318142771720886),
                }), {'FINISHED'})
                self.assertTrue(ob.data.is_native_nurbs)
                self.assertEqual(len(ob.data.splines), 0)
                bpy.ops.curve.select_all(action='SELECT')
                self.assertEqual(bpy.ops.curve.extrude_move(TRANSFORM_OT_translate={
                    'value': (-1.1582239866256714, 0.3948681950569153, 2.4475557804107666),
                }), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.select_mode(type='FACE'), {'FINISHED'})
                self.assertEqual(bpy.ops.curve.bevel(offset=0.1, segments=segments), {'FINISHED'})
                self.assert_sheet_area(ob)
                bpy.ops.object.mode_set(mode='OBJECT')
                self.assertTrue(ob.data.is_native_nurbs)
                self.assertEqual(len(ob.data.splines), 0)

    def test_extrude_move_can_explicitly_keep_legacy_tagged_topology(self):
        ob = self.add_line()
        bpy.ops.object.mode_set(mode='EDIT')
        self.assertEqual(bpy.ops.curve.extrude_move(
            CURVE_OT_extrude={'use_native_topology': False},
            TRANSFORM_OT_translate={'value': (0, 2, 0)}), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertFalse(ob.data.is_native_nurbs)
        self.assertEqual(len(ob.data.splines), 1)
        self.assertEqual(ob.data.splines[0].point_count_v, 2)
        self.assert_sheet_area(ob, 4)

    def test_extrude_move_keeps_an_untagged_nurbs_path_legacy(self):
        bpy.ops.curve.primitive_nurbs_path_add()
        ob = bpy.context.object
        before = len(ob.data.splines[0].points)
        bpy.ops.object.mode_set(mode='EDIT')
        self.assertEqual(bpy.ops.curve.extrude_move(
            TRANSFORM_OT_translate={'value': (0, 2, 0)}), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertFalse(ob.data.is_native_nurbs)
        self.assertEqual(len(ob.data.splines), 1)
        self.assertGreater(len(ob.data.splines[0].points), before)

    def test_edge_extrudes_to_filled_sheet(self):
        ob = self.add_line()
        spline = ob.data.splines[0]
        self.assertEqual((spline.point_count_u, spline.point_count_v), (2, 1))
        self.assertEqual(self.coordinates(spline), [(-1.0, 0.0, 0.0, 1.0), (1.0, 0.0, 0.0, 1.0)])

        self.extrude((0.0, 2.0, 0.0))
        self.assertIs(bpy.context.object, ob)
        spline = ob.data.splines[0]
        self.assertEqual((spline.point_count_u, spline.point_count_v), (2, 2))
        self.assertEqual((spline.order_u, spline.order_v), (2, 2))
        self.assertTrue(spline.use_endpoint_u and spline.use_endpoint_v)
        self.assertEqual(
            self.coordinates(spline),
            [(-1.0, 0.0, 0.0, 1.0), (-1.0, 2.0, 0.0, 1.0),
             (1.0, 0.0, 0.0, 1.0), (1.0, 2.0, 0.0, 1.0)],
        )
        selected = [p for p in spline.points if p.select]
        self.assertEqual(len(selected), 2)
        self.assertTrue(all(p.co.y == 2.0 for p in selected))
        self.assert_sheet_area(ob, 4.0)

    def test_fill_two_duplicated_lines_keeps_sharp_corners_and_allows_duplicate_extrude(self):
        for separate_add in (False, True):
            bpy.ops.wm.read_factory_settings(use_empty=True)
            ob = self.add_line()
            bpy.ops.object.mode_set(mode='EDIT')
            if separate_add:
                self.assertEqual(bpy.ops.curve.primitive_nurbs_curve_add(
                    enter_editmode=True, location=(0, 2, 0)), {'FINISHED'})
            else:
                self.assertEqual(bpy.ops.curve.duplicate_move(
                    TRANSFORM_OT_translate={'value': (0, 2, 0)}), {'FINISHED'})
            bpy.ops.curve.select_all(action='SELECT')
            self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
            bpy.ops.object.mode_set(mode='OBJECT')
            self.assertEqual(len(ob.data.splines), 1)
            patch = ob.data.splines[0]
            self.assertEqual((patch.point_count_u, patch.point_count_v, patch.order_u, patch.order_v),
                             (2, 2, 2, 2))
            self.assertFalse(patch.use_cyclic_u or patch.use_cyclic_v)
            self.assertTrue(patch.use_endpoint_u and patch.use_endpoint_v)
            self.assertEqual(self.coordinates(patch),
                             [(-1, 0, 0, 1), (-1, 2, 0, 1), (1, 0, 0, 1), (1, 2, 0, 1)])
            self.assert_sheet_area(ob, 4)
            bpy.ops.object.mode_set(mode='EDIT')
            self.assertEqual(bpy.ops.curve.make_segment(), {'CANCELLED'})
            self.assertEqual(bpy.ops.curve.duplicate_move(
                TRANSFORM_OT_translate={'value': (0, 0, 2)}), {'FINISHED'})
            self.extrude_selected((0, 0, 1))
            self.assertEqual(len(ob.data.splines), 7)
            self.assertTrue(all((s.point_count_u, s.point_count_v, s.order_u, s.order_v) == (2, 2, 2, 2)
                                for s in ob.data.splines))
            self.assert_sheet_area(ob, 20)

    def test_fill_after_individual_cube_vertex_extrusions_allows_third_face_use(self):
        ob = self.add_line()
        self.extrude((0, 2, 0))
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        self.extrude_selected((0, 0, 1))
        self.assertEqual(len(ob.data.splines), 6)

        def select(positions):
            for spline in ob.data.splines:
                for point in spline.points:
                    point.select = tuple(point.co.xyz) in positions

        for x in (-1, 1):
            bpy.ops.object.mode_set(mode='EDIT')
            select({(x, 0, 1)})
            self.extrude_selected((0, 0, 1))
        bpy.ops.object.mode_set(mode='EDIT')
        select({(-1, 0, 2), (1, 0, 2)})
        self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
        select({(-1, 0, 1), (1, 0, 1), (-1, 0, 2), (1, 0, 2)})
        self.assertEqual(bpy.ops.curve.make_segment(), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(len(ob.data.splines), 7)
        self.assertTrue(all((s.point_count_u, s.point_count_v) == (2, 2)
                            for s in ob.data.splines))
        self.assert_sheet_area(ob, 18)
        bpy.ops.object.mode_set(mode='EDIT')
        self.extrude_selected((0, -1, 0))
        self.assertEqual(len(ob.data.splines), 11)
        self.assert_sheet_area(ob)

    def test_repeat_extrusion_keeps_existing_sheet(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 1.0, 0.0))
        self.assertEqual(len(ob.data.splines), 2)
        self.assertTrue(all((s.point_count_u, s.point_count_v) == (2, 2)
                            for s in ob.data.splines))
        shared_edge = set(self.coordinates(ob.data.splines[0])) & set(
            self.coordinates(ob.data.splines[1]))
        self.assertEqual(shared_edge,
                         {(-1.0, 2.0, 0.0, 1.0), (1.0, 2.0, 0.0, 1.0)})
        selected = [p for s in ob.data.splines for p in s.points if p.select]
        self.assertEqual(len(selected), 2)
        self.assertTrue(all(p.co.y == 3.0 for p in selected))
        self.assert_sheet_area(ob, 6.0)

    def test_transforming_a_shared_edge_keeps_both_faces_connected(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 1.0, 0.0))
        self.assertEqual(len(ob.data.splines), 2)

        bpy.ops.object.mode_set(mode='EDIT')
        for spline_index, spline in enumerate(ob.data.splines):
            for point in spline.points:
                point.select = spline_index == 0 and abs(point.co.y - 2.0) < 1e-5

        transforms = (
            (bpy.ops.transform.translate, {'value': (0.0, 0.0, 1.0)}),
            (bpy.ops.transform.rotate, {'value': 0.25, 'orient_axis': 'Z'}),
            (bpy.ops.transform.resize, {'value': (1.2, 1.2, 1.2)}),
        )
        for transform, kwargs in transforms:
            self.assertEqual(transform(**kwargs), {'FINISHED'})
            patch_points = [
                {tuple(round(value, 5) for value in point.co.xyz) for point in spline.points}
                for spline in ob.data.splines
            ]
            self.assertEqual(len(patch_points[0] & patch_points[1]), 2)

        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(
            sum(point.select for spline in ob.data.splines for point in spline.points), 4)
        self.assert_sheet_area(ob)

    def test_shared_vertex_transform_updates_all_three_faces(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 2.0, 0.0))

        bpy.ops.object.mode_set(mode='EDIT')
        for spline_index, spline in enumerate(ob.data.splines):
            for point in spline.points:
                point.select = spline_index == 0 and abs(point.co.x - 1.0) < 1e-5
        self.extrude_selected((2.0, 0.0, 0.0))
        self.assertEqual(len(ob.data.splines), 3)

        bpy.ops.object.mode_set(mode='EDIT')
        for spline_index, spline in enumerate(ob.data.splines):
            for point in spline.points:
                point.select = (spline_index == 0 and abs(point.co.x - 1.0) < 1e-5 and
                                abs(point.co.y - 2.0) < 1e-5)
        self.assertEqual(
            bpy.ops.transform.translate(value=(0.0, 0.0, 1.0)), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')

        shared_vertex_points = [
            point
            for spline in ob.data.splines
            for point in spline.points
            if abs(point.co.x - 1.0) < 1e-5 and abs(point.co.y - 2.0) < 1e-5
        ]
        self.assertEqual(len(shared_vertex_points), 3)
        self.assertTrue(all(abs(point.co.z - 1.0) < 1e-5 for point in shared_vertex_points))
        self.assert_sheet_area(ob)

    def test_extruded_shared_edge_stays_connected_across_three_faces(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 2.0, 0.0))

        bpy.ops.object.mode_set(mode='EDIT')
        for spline_index, spline in enumerate(ob.data.splines):
            for point in spline.points:
                point.select = (spline_index == 0 and abs(point.co.y - 2.0) < 1e-5)
        self.extrude_selected((0.0, 0.0, 1.0))
        self.assertEqual(len(ob.data.splines), 3)

        shared_edge_points = [
            point
            for spline in ob.data.splines
            for point in spline.points
            if abs(point.co.y - 2.0) < 1e-5 and abs(point.co.z) < 1e-5
        ]
        self.assertEqual(len(shared_edge_points), 6)

        bpy.ops.object.mode_set(mode='EDIT')
        for spline_index, spline in enumerate(ob.data.splines):
            for point in spline.points:
                point.select = (spline_index == 0 and abs(point.co.y - 2.0) < 1e-5 and
                                abs(point.co.z) < 1e-5)
        self.assertEqual(
            bpy.ops.transform.translate(value=(1.0, 0.0, 0.0)), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')

        moved_shared_edge_points = [
            point
            for spline in ob.data.splines
            for point in spline.points
            if (abs(point.co.y - 2.0) < 1e-5 and abs(point.co.z) < 1e-5 and
                (abs(point.co.x) < 1e-5 or abs(point.co.x - 2.0) < 1e-5))
        ]
        self.assertEqual(len(moved_shared_edge_points), 6)
        self.assert_sheet_area(ob)

    def test_select_linked_expands_across_shared_nurbs_face_edges(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 1.0, 0.0))
        self.assertEqual(len(ob.data.splines), 2)

        bpy.ops.object.mode_set(mode='EDIT')
        for spline in ob.data.splines:
            for point in spline.points:
                point.select = False
        ob.data.splines[0].points[0].select = True

        self.assertEqual(bpy.ops.curve.select_linked(), {'FINISHED'})
        self.assertEqual(sum(point.select for spline in ob.data.splines
                             for point in spline.points), 8)
        self.assertTrue(all(point.select for spline in ob.data.splines
                            for point in spline.points))

        self.assertEqual(bpy.ops.curve.extrude(), {'FINISHED'})
        self.assertGreater(len(ob.data.splines), 2)
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assert_sheet_area(ob)

    def test_select_linked_does_not_select_disconnected_nurbs_face_island(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))

        bpy.ops.object.mode_set(mode='EDIT')
        for point in ob.data.splines[0].points:
            point.select = False
        bpy.ops.curve.primitive_nurbs_curve_add(enter_editmode=True, location=(10.0, 0.0, 0.0))
        self.extrude_selected((0.0, 2.0, 0.0))
        self.assertEqual(len(ob.data.splines), 2)

        bpy.ops.object.mode_set(mode='EDIT')
        for spline in ob.data.splines:
            for point in spline.points:
                point.select = False
        ob.data.splines[0].points[0].select = True

        self.assertEqual(bpy.ops.curve.select_linked(), {'FINISHED'})
        selected_points = [point.select for spline in ob.data.splines for point in spline.points]
        self.assertEqual(sum(selected_points), 4)
        self.assertEqual(sum(selected_points[:4]), 4)
        self.assertEqual(sum(selected_points[4:]), 0)

    def test_select_linked_does_not_cross_hidden_shared_edge(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 1.0, 0.0))

        bpy.ops.object.mode_set(mode='EDIT')
        first, second = ob.data.splines
        shared_points = set(self.coordinates(first)) & set(self.coordinates(second))
        for point in second.points:
            if tuple(round(value, 5) for value in point.co) in shared_points:
                point.hide = True
            point.select = False
        for point in first.points:
            point.select = False
        first.points[0].select = True

        self.assertEqual(bpy.ops.curve.select_linked(), {'FINISHED'})
        selected_points = [point.select for spline in ob.data.splines for point in spline.points]
        self.assertEqual(sum(selected_points), 4)
        self.assertEqual(sum(selected_points[:4]), 4)
        self.assertEqual(sum(selected_points[4:]), 0)

    def test_select_linked_does_not_bridge_hidden_face_vertices(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))

        bpy.ops.object.mode_set(mode='EDIT')
        face = next(spline for spline in ob.data.splines if spline.point_count_v == 2)
        for point in face.points:
            point.select = False
        face.points[1].hide = True
        face.points[2].hide = True
        face.points[0].select = True

        self.assertEqual(bpy.ops.curve.select_linked(), {'FINISHED'})
        selected_points = [point for point in face.points if point.select]
        self.assertEqual(selected_points, [face.points[0]])

    def test_select_linked_expands_across_shared_nurbs_line_vertices(self):
        ob = self.add_line()
        ob.data.splines[0].points[0].select = False
        self.extrude((1.0, 0.0, 0.0))
        self.assertEqual(len(ob.data.splines), 2)

        bpy.ops.object.mode_set(mode='EDIT')
        for spline in ob.data.splines:
            for point in spline.points:
                point.select = False
        ob.data.splines[0].points[1].select = True

        self.assertEqual(bpy.ops.curve.select_linked(), {'FINISHED'})
        self.assertEqual(sum(point.select for spline in ob.data.splines
                             for point in spline.points), 4)
        self.assertTrue(all(point.select for spline in ob.data.splines
                            for point in spline.points))

    def test_select_linked_follows_wire_between_faces_at_shared_vertices(self):
        ob = self.add_line()

        bpy.ops.object.mode_set(mode='EDIT')
        for point in ob.data.splines[0].points:
            point.select = point.co.x < 0.0
        self.extrude_selected((0.0, 2.0, 0.0))

        bpy.ops.object.mode_set(mode='EDIT')
        for spline in ob.data.splines:
            for point in spline.points:
                point.select = (abs(point.co.x - 1.0) < 1e-5 and
                                abs(point.co.y) < 1e-5)
        self.extrude_selected((0.0, -2.0, 0.0))

        bpy.ops.object.mode_set(mode='EDIT')
        for spline in ob.data.splines:
            is_first_branch = any(abs(point.co.x + 1.0) < 1e-5 for point in spline.points) and any(
                abs(point.co.y - 2.0) < 1e-5 for point in spline.points)
            for point in spline.points:
                point.select = is_first_branch
        self.extrude_selected((0.0, 0.0, 1.0))

        bpy.ops.object.mode_set(mode='EDIT')
        for spline in ob.data.splines:
            is_second_branch = any(abs(point.co.x - 1.0) < 1e-5 for point in spline.points) and any(
                abs(point.co.y + 2.0) < 1e-5 for point in spline.points)
            for point in spline.points:
                point.select = is_second_branch
        self.extrude_selected((0.0, 0.0, 1.0))

        self.assertEqual(len(ob.data.splines), 3)
        bpy.ops.object.mode_set(mode='EDIT')
        faces = [spline for spline in ob.data.splines if spline.point_count_v == 2]
        self.assertEqual(len(faces), 2)
        for spline in ob.data.splines:
            for point in spline.points:
                point.select = False
        faces[0].points[0].select = True

        self.assertEqual(bpy.ops.curve.select_linked(), {'FINISHED'})
        self.assertEqual(
            sorted(sum(point.select for point in spline.points) for spline in ob.data.splines),
            [2, 4, 4],
        )

    def test_face_extrusion_ignores_synced_shared_edge_points(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 1.0, 0.0))
        self.assertEqual(len(ob.data.splines), 2)

        bpy.ops.object.mode_set(mode='EDIT')
        first, second = ob.data.splines
        shared_points = set(self.coordinates(first)) & set(self.coordinates(second))
        self.assertEqual(len(shared_points), 2)
        for spline in ob.data.splines:
            for point in spline.points:
                point.select = False
        for point in first.points:
            point.select = True
        for point in second.points:
            if tuple(round(value, 5) for value in point.co) in shared_points:
                point.select = True

        self.assertEqual(bpy.ops.curve.extrude(), {'FINISHED'})
        self.assertEqual(len(ob.data.splines), 6)
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assert_sheet_area(ob)

    def test_face_extrusion_adds_cap_and_boundary_walls(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        self.extrude_selected((0.0, 0.0, 3.0))
        self.assertEqual(len(ob.data.splines), 6)
        self.assertTrue(all((s.point_count_u, s.point_count_v) == (2, 2)
                            for s in ob.data.splines))
        self.assert_sheet_area(ob, 32.0)

    def test_face_cap_can_be_extruded_again_without_moving_instead(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        self.extrude_selected((0.0, 0.0, 3.0))
        self.assertEqual(len(ob.data.splines), 6)

        bpy.ops.object.mode_set(mode='EDIT')
        self.extrude_selected((0.0, 0.0, 1.0))

        self.assertEqual(len(ob.data.splines), 10)
        self.assert_sheet_area(ob)

    def test_duplicate_move_line_leaves_original_in_place(self):
        ob = self.add_line()
        original = self.coordinates(ob.data.splines[0])
        bpy.ops.object.mode_set(mode='EDIT')
        self.assertEqual(bpy.ops.curve.duplicate_move(
            TRANSFORM_OT_translate={'value': (0.0, 2.0, 0.0)}), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(len(ob.data.splines), 2)
        self.assertEqual(self.coordinates(ob.data.splines[0]), original)
        self.assertTrue(all(point.co.y == 2.0 for point in ob.data.splines[1].points))

    def test_duplicate_move_face_is_disconnected_and_can_extrude(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        original = self.coordinates(ob.data.splines[0])
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.duplicate_move(
            TRANSFORM_OT_translate={'value': (0.0, 0.0, 2.0)}), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(len(ob.data.splines), 2)
        self.assertEqual(self.coordinates(ob.data.splines[0]), original)
        self.assertTrue(all(point.co.z == 2.0 for point in ob.data.splines[1].points))
        bpy.ops.object.mode_set(mode='EDIT')
        self.extrude_selected((0.0, 0.0, 1.0))
        self.assertEqual(len(ob.data.splines), 7)
        self.assertEqual(self.coordinates(ob.data.splines[0]), original)
        self.assertEqual(sum(all(point.co.z == 3.0 for point in spline.points)
                             for spline in ob.data.splines), 1)

    def test_duplicated_face_region_keeps_its_shared_edge(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 2.0, 0.0))
        originals = [self.coordinates(spline) for spline in ob.data.splines]
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': (4.0, 0.0, 0.0)})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(len(ob.data.splines), 4)
        self.assertEqual([self.coordinates(spline) for spline in ob.data.splines[:2]], originals)
        bpy.ops.object.mode_set(mode='EDIT')
        self.extrude_selected((0.0, 0.0, 1.0))
        self.assertEqual(len(ob.data.splines), 12)  # Two original sheets, ten faces on the copy.
        self.assertEqual([self.coordinates(spline) for spline in ob.data.splines[:2]], originals)

    def test_shared_edge_extrusion_is_independent_of_selected_patch_copies(self):
        results = []
        for copies in (1, 2):
            bpy.ops.wm.read_factory_settings(use_empty=True)
            ob = self.add_line()
            self.extrude((0.0, 2.0, 0.0))
            self.extrude((0.0, 2.0, 0.0))
            bpy.ops.object.mode_set(mode='EDIT')
            for index, spline in enumerate(ob.data.splines):
                for point in spline.points:
                    point.select = index < copies and point.co.y == 2.0
            self.extrude_selected((0.0, 0.0, 1.0))
            self.assertEqual(len(ob.data.splines), 3)
            results.append(sorted(self.coordinates(spline) for spline in ob.data.splines))
        self.assertEqual(results[0], results[1])

    def test_attached_face_extrusion_replaces_source_face(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        self.extrude((0.0, 2.0, 0.0))
        bpy.ops.object.mode_set(mode='EDIT')
        for index, spline in enumerate(ob.data.splines):
            for point in spline.points:
                point.select = index == 0
        self.extrude_selected((0.0, 0.0, 1.0))
        self.assertEqual(len(ob.data.splines), 6)
        self.assertEqual(sum(all(point.co.z == 0.0 for point in spline.points)
                             for spline in ob.data.splines), 1)
        self.assertEqual(sum(all(point.co.z == 1.0 for point in spline.points)
                             for spline in ob.data.splines), 1)

    def test_repeated_face_extrusion_does_not_leave_internal_cap(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        self.extrude_selected((0.0, 0.0, 3.0))
        bpy.ops.object.mode_set(mode='EDIT')
        self.extrude_selected((0.0, 0.0, 1.0))
        self.assertEqual(len(ob.data.splines), 10)
        self.assertFalse(any(all(point.co.z == 3.0 for point in spline.points)
                             for spline in ob.data.splines))

    def test_single_vertex_duplicate_is_independent_and_can_extend(self):
        ob = self.add_line()
        bpy.ops.object.mode_set(mode='EDIT')
        ob.data.splines[0].points[1].select = False
        before = self.coordinates(ob.data.splines[0])
        bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': (0.0, 1.0, 0.0)})
        self.assertEqual(len(ob.data.splines), 2)
        self.assertEqual(self.coordinates(ob.data.splines[0]), before)
        self.assertEqual(ob.data.splines[1].point_count_u, 1)
        self.assertEqual(tuple(ob.data.splines[1].points[0].co), (-1.0, 1.0, 0.0, 1.0))
        self.extrude_selected((0.0, 1.0, 0.0))
        self.assertEqual(len(ob.data.splines), 2)
        self.assertEqual(self.coordinates(ob.data.splines[0]), before)
        self.assertEqual({point.co.y for point in ob.data.splines[1].points}, {1.0, 2.0})

    def make_twice_extruded_cube(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        self.extrude_selected((0.0, 0.0, 2.0))
        bpy.ops.object.mode_set(mode='EDIT')
        self.extrude_selected((0.0, 0.0, 1.0))
        self.assertEqual(len(ob.data.splines), 10)
        bpy.ops.object.mode_set(mode='EDIT')
        return ob

    def test_delete_top_vertices_then_extrude_surviving_cube_rim(self):
        ob = self.make_twice_extruded_cube()
        self.assertEqual(bpy.ops.curve.delete(type='VERT'), {'FINISHED'})
        ob.update_from_editmode()
        self.assertEqual(len(ob.data.splines), 5)
        self.assertTrue(all((s.point_count_u, s.point_count_v) == (2, 2) for s in ob.data.splines))
        self.assertEqual(max(point.co.z for s in ob.data.splines for point in s.points), 2.0)
        original = [self.coordinates(spline) for spline in ob.data.splines]
        for spline in ob.data.splines:
            for point in spline.points:
                point.select = point.co.z == 2.0
        self.extrude_selected((0.0, 0.0, 1.0))
        self.assertEqual(len(ob.data.splines), 9)
        self.assertEqual([self.coordinates(spline) for spline in ob.data.splines[:5]], original)
        self.assert_sheet_area(ob)

    def test_delete_top_segments_keeps_valid_source_wires(self):
        ob = self.make_twice_extruded_cube()
        self.assertEqual(bpy.ops.curve.delete(type='SEGMENT'), {'FINISHED'})
        ob.update_from_editmode()
        self.assertEqual(sum(s.point_count_v == 2 for s in ob.data.splines), 5)
        self.assertEqual(sum(s.point_count_v == 1 for s in ob.data.splines), 4)
        bpy.ops.curve.select_all(action='SELECT')
        self.assertEqual(bpy.ops.curve.duplicate(), {'FINISHED'})
        bpy.ops.transform.translate(value=(4.0, 0.0, 0.0))
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(len(ob.data.splines), 18)

    def test_delete_opposite_corners_keeps_two_editable_source_points(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        bpy.ops.object.mode_set(mode='EDIT')
        for i, point in enumerate(ob.data.splines[0].points):
            point.select = i in {0, 3}
        self.assertEqual(bpy.ops.curve.delete(type='VERT'), {'FINISHED'})
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertEqual(len(ob.data.splines), 2)
        self.assertTrue(all(len(spline.points) == 1 for spline in ob.data.splines))
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        self.extrude_selected((0.0, 0.0, 1.0))
        self.assertEqual(len(ob.data.splines), 2)
        self.assertTrue(all(len(spline.points) == 2 for spline in ob.data.splines))

    def test_delete_reload_then_continue_extrusion(self):
        ob = self.make_twice_extruded_cube()
        name = ob.name
        bpy.ops.curve.delete(type='VERT')
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'nurbs_after_top_delete.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            ob = bpy.data.objects[name]
            bpy.ops.object.mode_set(mode='EDIT')
            for spline in ob.data.splines:
                for point in spline.points:
                    point.select = point.co.z == 2.0
            self.extrude_selected((0.0, 0.0, 1.0))
            self.assertEqual(len(ob.data.splines), 9)

    def test_duplicate_save_reload_keeps_copy_independent_for_extrusion(self):
        ob = self.add_line()
        original = self.coordinates(ob.data.splines[0])
        name = ob.name
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.duplicate_move(TRANSFORM_OT_translate={'value': (0.0, 2.0, 0.0)})
        bpy.ops.object.mode_set(mode='OBJECT')
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'independent_nurbs_duplicate.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            ob = bpy.data.objects[name]
            self.assertEqual(self.coordinates(ob.data.splines[0]), original)
            bpy.ops.object.mode_set(mode='EDIT')
            self.extrude_selected((0.0, 1.0, 0.0))
            self.assertEqual(len(ob.data.splines), 2)
            self.assertEqual(self.coordinates(ob.data.splines[0]), original)
            self.assertEqual((ob.data.splines[1].point_count_u, ob.data.splines[1].point_count_v), (2, 2))
            self.assertEqual({point.co.y for point in ob.data.splines[1].points}, {2.0, 3.0})

    def test_primitive_placement_and_radius(self):
        ob = self.add_line(radius=3.0, location=(1.0, 2.0, 3.0), rotation=(0.0, 0.0, math.pi / 2))
        world = sorted(tuple(round(v, 5) for v in (ob.matrix_world @ p.co.xyz))
                       for p in ob.data.splines[0].points)
        self.assertEqual(world, [(1.0, -1.0, 3.0), (1.0, 5.0, 3.0)])

    def test_single_endpoint_extends_line(self):
        ob = self.add_line()
        ob.data.splines[0].points[0].select = False
        self.extrude((1.0, 0.0, 0.0))
        self.assertEqual(len(ob.data.splines), 2)
        source, segment = ob.data.splines
        self.assertEqual((source.point_count_u, source.point_count_v), (2, 1))
        self.assertEqual((segment.point_count_u, segment.point_count_v), (2, 1))
        self.assertEqual(
            self.coordinates(source),
            [(-1.0, 0.0, 0.0, 1.0), (1.0, 0.0, 0.0, 1.0)],
        )
        self.assertEqual(self.coordinates(segment),
                         [(1.0, 0.0, 0.0, 1.0), (2.0, 0.0, 0.0, 1.0)])

    def test_new_edge_supports_native_transforms(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        original = [tuple(p.co) for p in ob.data.splines[0].points if not p.select]
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.transform.translate(value=(0.0, 0.0, 1.0))
        bpy.ops.transform.rotate(value=0.3, orient_axis='Z')
        bpy.ops.transform.resize(value=(1.4, 1.4, 1.4))
        bpy.ops.object.mode_set(mode='OBJECT')
        spline = ob.data.splines[0]
        self.assertEqual([tuple(p.co) for p in spline.points if not p.select], original)
        self.assertEqual(sum(p.select for p in spline.points), 2)
        self.assertTrue(all(math.isfinite(v) for p in spline.points for v in p.co))
        self.assert_sheet_area(ob)

    def test_selected_spline_only_is_extruded(self):
        ob = self.add_line()
        original = self.coordinates(ob.data.splines[0])
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.primitive_nurbs_curve_add(enter_editmode=True, location=(0.0, 4.0, 0.0))
        bpy.ops.object.mode_set(mode='OBJECT')
        self.assertIs(bpy.context.object, ob)
        self.assertEqual(len(ob.data.splines), 2)
        self.extrude((0.0, 2.0, 0.0))
        self.assertEqual(self.coordinates(ob.data.splines[0]), original)
        self.assertEqual(ob.data.splines[0].point_count_v, 1)
        self.assertEqual(ob.data.splines[1].point_count_v, 2)
        self.assert_sheet_area(ob, 4.0)

    def test_weights_are_copied_to_new_edge(self):
        ob = self.add_line()
        ob.data.splines[0].points[0].co.w = 0.5
        ob.data.splines[0].points[1].co.w = 2.0
        self.extrude((0.0, 2.0, 0.0))
        spline = ob.data.splines[0]
        self.assertEqual([p.co.w for p in spline.points], [0.5, 2.0, 0.5, 2.0])
        self.assert_sheet_area(ob, 4.0)

    def test_save_reload_preserves_exact_control_net(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        name = ob.name
        coordinates = self.coordinates(ob.data.splines[0])
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'nurbs_line_sheet.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            ob = bpy.data.objects[name]
            self.assertEqual(ob.type, 'SURFACE')
            spline = ob.data.splines[0]
            self.assertEqual((spline.point_count_u, spline.point_count_v), (2, 2))
            self.assertEqual(self.coordinates(spline), coordinates)
            self.assert_sheet_area(ob, 4.0)

    def test_save_reload_preserves_edge_extrusion_topology(self):
        ob = self.add_line()
        self.extrude((0.0, 2.0, 0.0))
        name = ob.name
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'nurbs_line_topology.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            ob = bpy.data.objects[name]
            bpy.ops.object.mode_set(mode='EDIT')
            for point in ob.data.splines[0].points:
                point.select = abs(point.co.y - 2.0) < 1e-5
            self.extrude_selected((0.0, 1.0, 0.0))
            self.assertEqual(len(ob.data.splines), 2)
            shared_edge = set(self.coordinates(ob.data.splines[0])) & set(
                self.coordinates(ob.data.splines[1]))
            self.assertEqual(shared_edge,
                             {(-1.0, 2.0, 0.0, 1.0), (1.0, 2.0, 0.0, 1.0)})
            self.assert_sheet_area(ob, 6.0)

    def test_undo_redo_preserves_line_and_sheet(self):
        ob = self.add_line()
        name = ob.name
        bpy.ops.ed.undo_push(message='NURBS line')
        self.extrude((0.0, 2.0, 0.0))
        bpy.ops.ed.undo_push(message='NURBS sheet')
        bpy.ops.ed.undo()
        ob = bpy.data.objects[name]
        self.assertEqual(ob.data.splines[0].point_count_v, 1)
        bpy.ops.ed.redo()
        ob = bpy.data.objects[name]
        self.assertEqual(ob.data.splines[0].point_count_v, 2)
        self.assert_sheet_area(ob, 4.0)

    def test_other_primitives_keep_their_representation(self):
        bpy.ops.curve.primitive_bezier_curve_add(enter_editmode=False)
        self.assertEqual(bpy.context.object.type, 'CURVE')
        self.assertEqual(len(bpy.context.object.data.splines[0].bezier_points), 2)
        bpy.ops.surface.primitive_nurbs_surface_curve_add(enter_editmode=False)
        self.assertEqual(bpy.context.object.type, 'SURFACE')
        self.assertEqual(len(bpy.context.object.data.splines[0].points), 4)
        bpy.ops.curve.primitive_nurbs_circle_add(enter_editmode=False)
        self.assertEqual(bpy.context.object.type, 'CURVE')
        self.assertEqual(len(bpy.context.object.data.splines[0].points), 8)


if __name__ == '__main__':
    import sys
    sys.argv = [__file__] + (sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else [])
    unittest.main()
