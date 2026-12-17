# Solid editing checkpoints and bevel fixes

## Before the bevel changes

The [extrusion checkpoint](https://github.com/urbandecay/BlenderNurb/commit/1c58335eb5d51207eee95dcdc0e7011c97f40818) preserves the source used for the previously installed branch of development. The [full diff](https://github.com/urbandecay/BlenderNurb/compare/f77ab833b77ebc5a57e7201ea9f5a2caef466978...1c58335eb5d51207eee95dcdc0e7011c97f40818) covers the following work.

- Solid editing gained Limited Dissolve under Clean Up, Split Selection with Y, changes to deleting faces with analytic boundaries, and removal of redundant divisions.
- Solid Booleans gained early rejection of disjoint trimmed faces in the serial intersector and changes to rounded intersections, parameter correspondence, affine sources, result handling and regression fixtures.
- Scene and object detail settings control solid and NURBS display and render tessellation, including shared triangle targets, presets and preview counts. Display edge extraction, surface sampling, draw caches and mesh refresh were updated.
- Native NURBS drawing, edit mode switching, annotations, transformation, diagnostics, SVD support, build configuration and tests changed alongside the solid tools.
- Interactive extrusion synchronizes the evaluated mesh and shades the moving edit cage. Only an edge drag can take the special edge commit path.

The [separate audit snapshot](https://github.com/urbandecay/BlenderNurb/commit/8e021312b277d30632c44d898b1f6354043195cc) preserves additional work in progress. Its [diff](https://github.com/urbandecay/BlenderNurb/compare/1c58335eb5d51207eee95dcdc0e7011c97f40818...8e021312b277d30632c44d898b1f6354043195cc) covers native NURBS, conventional NURBS, Bézier and poly splines, modern Curves, solids, drawing, selection, transforms, evaluation, fitting, decimation, Boolean intersections, shared data, dependency graph updates, undo and performance tests. The audit is paused. The bevel build starts from the extrusion checkpoint and excludes the unfinished audit.

## Bevel changes

A plane through an outer edge can cut across a distant arm of a stepped solid. The old whole-body check rejected that edge even if the bevel fit. The local construction now checks the actual rail depths and conservative distances to other boundaries and bounded faces. It handles supported straight inside and outside prism corners and selected portions of a raised rim. Existing fillets and positive-weight spline geometry can be bounded by their control points.

A bevel that stops on a perpendicular extrusion seam splits the adjacent boundary at its new endpoint. A planar end face shares the exact profile and two straight edges with its neighbors. The continuation beyond the seam stays in place. A global cutting plane could previously remove material from that continuation.

During a drag the outline and shading now use the same edit cage. The solid kernel still computes the bevel. When topology stays fixed, the viewport can update the changed planar and ruled patches and their normals using the same sampler. Reuse requires matching source IDs, sample positions and connectivity. Changes that fail these checks take the normal full update path. Confirmation publishes the result and cancellation restores the original. Scene detail settings apply again after the drag.

The interactive path checks the changed triangle indices before reusing index buffers. It updates positions and normals and checks whether the evaluated mesh shares the active edit cage. If dependencies, modifiers, view configuration or topology prevent reuse, the standard refresh remains available. Solid and wireframe drags use Blender's interactive navigation sampling. Full viewport antialiasing resumes when the operator exits. This leaves the geometry resolution settings unchanged.

## Limits

The new local proof requires valid closed topology and supported planar endpoints. It can decline ambiguous clearance, unsupported curved intersections and unusual corner junctions. Segment count changes, painted geometry, shape keys and dependent geometry can still require more work. The solid stays analytic throughout the operation.

## Verification

A one-core isolated Blender session replayed a width drag on a copy of a recovery scene containing 52,853 edit faces. The table gives median milliseconds for each width change after the first move at each segment count. The draw measurement runs from the simulated input event to the next viewport draw callback. It includes window system and drawing costs. These measurements use two runs of the original build and three of the revised build, with nine measured movements per stage per run. They do not predict a particular desktop frame rate.

| Stage | Earlier operator | Revised operator | Earlier input to draw | Revised input to draw |
|---|---:|---:|---:|---:|
| Flat | 10.49 | 10.13 | 106.00 | 62.44 |
| First rounded setting | 71.78 | 17.64 | 318.77 | 74.03 |
| Second rounded setting | 75.78 | 16.43 | 330.38 | 69.58 |

Initial construction and changes to the segment count are separate operations. They still take longer than continuous width changes. The measurements do not include the time to confirm or exit the tool.

- Six previously rejected edges passed both flat and three-segment tests.
- Viewport tests compared live geometry and selection with the committed result, canceled a drag, checked undo and redo, and went from flat to six segments and back.
- The editing tests cover outside and inside corners, exact chamfer volumes, partial rim selection, one and two seam endpoints, and beveling the next arm while preserving an existing fillet.
- The new user interface regression compares the shaded evaluated mesh with the live edit cage during the flat and rounded stages.
