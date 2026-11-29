# Make Boolean solids edit like drawn solids

## What done looks like

Build the same shape by hand and with a Boolean. In Blender, both versions should
give you the same useful faces and edges to click. A flat top should select as
one face when there is no meaningful boundary across it. A real corner should
still select as an edge. Duplicate, Extrude, Bevel, and Undo should work the same
way on equivalent geometry. Measure the time to click and drag on both versions.

Keep the geometry native to the solid kernel, including curved edges and NURBS
surfaces. Two models can have different internal IDs or surface descriptions and
still pass if the geometry, appearance, tools, and response times agree.

## Where we left off

- Branch `solid/analytic-editing-workflow`, base commit `0559c7b04fd`. The
  working tree already contains local Boolean, editing, and NURBS changes. Check
  it before making any edits and preserve the existing work.
- Usual build: `/home/molotovgirl/Desktop/build_linux/bin/blender`.
- Duplicate and Extrude now work on the curved edge that was tried. The shared
  editing path can reuse validation and display samples for unchanged geometry.
  On the tested edge, Duplicate went from 1.03 s to 0.15 s, and Extrude from
  1.32 s to 0.12 s. The software rendered drag test went from about 1.3–1.4 s
  per update to about 0.3 s. Confirm, Cancel, repeated extrusion, and save/reopen
  with test UVs passed.
- The saved pair that reported “Planar border could not be projected with exact
  incidence” now completes Union, Intersect, Subtract, and Split. Union joined
  the selected pair into one closed solid and passed save/reopen.
- The focused native editing and Blender checks passed. The broader
  `solid_spline_plane_test` hit a 240 second timeout. Its status is open.

### Saved examples

The files are in `/tmp/beveltopcubebooleantest`. Copy any fixture you need to
keep into a durable location before relying on it across sessions.

| File | Use |
| --- | --- |
| `beveltopcubebooleantest.blend` | Original beveled block. Useful as an authored reference. |
| `beveltopcubebooleantestoffset.blend` | Earlier case for Union, then duplicate and extrude a curved edge. |
| `beveltopcubebooleantestoffset2.blend` | Exact projection error reproduction. Use the saved selection and the Solid solver. Verified with all four operations. |
| `beveltopcubebooleantestoffset3.blend` | A Boolean result meeting another beveled solid. Fixed a rounding mismatch when a curved cut reused a neighboring flat face's intersection. All four operations produced closed results with the saved selection. Union also passed save/reopen. |
| `beveltopcubebooleantestoffset4.blend` | A 32-face Boolean result meeting a moved copy of itself. Fixed crossing reconciliation on a fitted spline rim and a neighboring shared straight edge. All four operations produced closed results with the saved selection. The 57-face Union passed save/reopen. |

If the temporary logs still exist, the timings and reproductions are in
`/tmp/solid-edge-roundtrip.F3s0fy`.

The `offset4` logs and replays are in `/tmp/solid-offset4.R1ADSz`. In the
rebuilt Blender, all four operations passed on the saved selection. Union
produced one closed 57-face solid and passed save/reopen. The five focused
native tests passed. See `chain-offset4-regression.log` and
`current-chain-checks.log`.

`rebuilt-host-next-copy.blend` contains the next round with both operands
selected in Edit Mode. To reproduce it from `offset4`, run Solid Union, select
the result, duplicate and move it by `(0.4474905729293823, -0.16598033905029297,
0.4705764055252075)`, select both copies, and run Solid Union again. That second
Union still fails in the rebuilt Blender. The diagnostic solver got past the
overlapping flat borders and reused a saved curved cut on a planar face. It
then stopped at a pair of trimmed spline faces that meet along a saved cut.
See `current-blender-chain.log` and `rims25b-host.log`.

The cleanup probe found 159 edges in the 57-face Union. It found zero shared
edges between faces on the same plane or on identical spline charts. The
existing coplanar cleanup rejected the stored B-splines. Simple seam removal
alone is insufficient for this reproduction. See `cleanup-probe.log`.

## Phase 1. Compare one plain block and one beveled block

1. Build an equivalent shape by hand and by Boolean for each case. Use the saved
   beveled examples where they match the shape being compared.
2. On each pair, record which faces and edges highlight, whether visible seams
   cross a smooth face, and what happens when you duplicate, extrude, or bevel
   the same edge. Check again after Undo and reopening a saved copy. Time the
   same clicks and drag in both versions.
3. For the first difference, trace whether it comes from the native face
   boundaries, Blender's selection and display, or the editing tool. Fix it at
   that layer and add a focused reproduction.
4. Rebuild in `build_linux` and record side by side results. This is the first
   useful checkpoint for a later session.

## Phase 2. Make cleanup safe and general

- Start with flat faces that share a plane and have an unnecessary seam. Reuse
  the existing native cleanup where possible. Check what Limited Dissolve does
  on the Solid solver before changing that control.
- For curved faces, merge only when the solver can verify that they represent
  one surface and that the joined boundary is valid. Where physical patches
  need to stay separate, check whether the existing logical face grouping can
  make them select as one face. The model already has `Face::group`.
- Keep real corners, holes, and boundaries that matter for selection or
  appearance. Check that cleanup preserves the solid's shape, materials, UVs,
  and the ability to use the result in another Boolean.
- When a legitimate edge fails an editing tool, fix the shared tool for that
  kind of edge. Use the same check on authored geometry and Boolean output.

## Phase 3. Expand from the two examples

Cover a few new cases at a time: a hole made by Difference, a rounded blend,
a curved NURBS trim, and a Boolean performed on an earlier Boolean result.
For each, verify selection, shading, edit behavior, Undo, and save/reopen.
Keep the earlier fixtures in the rotation and investigate the broad spline
suite timeout before treating that suite as passing.

## Budget and restart point

The estimate was **6–12 hours for the first useful pass** and **20–40 hours
total for common shapes and tools**. These are rough estimates. Recheck them
after Phase 1 exposes which curved joins actually need work. Each session can
stop at a measured improvement and leave the next reproduction here.

**Next action:** Start with the `offset4` Union's native output. Trace how the
solver publishes the curved shared edge, its end vertices, and its maps on both
faces. Make the output use consistent native geometry that editing tools and
later Booleans can reuse. Compare it with hand-built geometry using Phase 1.
Use the extra copy-and-Union as the first regression check for that change.
