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
4. Rebuild and run the comparisons in the separate test workspace. Record the
   side by side results.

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

The verification below follows the `offset4` Union through a second Union,
then compares hand-built and Boolean-built Solid and NURBS geometry. Builds,
viewport runs, and replay captures use `/tmp/solid-boolean-parity-h2am5j69`.

## December 1 checkpoint

The app snapshot before this work is `9d2f849d620` on
`solid/analytic-editing-workflow`. The goal also covers standalone NURBS Edit
Mode. Compare native NURBS Boolean results against the same shapes authored in
NURBS, including selection, subsequent edits, persistence, and timing. The
Solid kernel tests alone do not establish NURBS editing parity.

- Reproduced the second `offset4` Union in the installed Blender and in the
  native solver. The first rejected pair contains two exact copies of one
  straight border with different native IDs. The existing rim alignment retry
  progresses past them. Preserving the saved neighboring UV endpoint removes
  a one-ULP chart join error in the normalized retry. The retry still stops
  during spline-plane section discovery. The original operation still fails.
- Compared a hand-built `2 × 2 × 3` Solid with the Union of overlapping blocks.
  Both produce six native faces and volume 12. In an isolated viewport, both
  picked one top face and one real edge, and matched for Duplicate, Extrude,
  Bevel, and Undo. The test harness's timing includes event waits and software
  redraw, so those readings are insufficient for an interactive latency claim.
- The same comparison with four top bevel segments originally failed during
  Union because a generated UV line rounded outside the spline chart. A
  degree-one map using the original edge parameters and exact UV endpoints
  fixes that failure. Both results are closed and have the same bounds. The
  display mesh volumes are about `11.89822` and `11.89868`. The Boolean result
  had 30 native faces versus the hand-built result's 22 before cleanup. Native
  Limited Dissolve now removes the proved coplanar seams and redundant planar
  edge splits in this case. Both versions have 24 vertices, 44 edges, and 22
  faces. The Boolean result originally rejected extrusion of the flat cap
  because the shape contained B-spline supports elsewhere. Region extrusion
  now validates the full native source and checks the spline restriction on
  the selected region. Both caps extruded by `0.4`, adding four vertices,
  eight edges and four faces. The Boolean result passed save/reopen after the
  extrusion. Isolated viewport tests passed for cap selection, Duplicate,
  Extrude, Cancel, and Undo on both versions. The lower straight edge now
  accepts the one-segment rounded bevel on both bodies. The fillet checks
  that untouched spline control hulls stay behind its local planar faces
  and keeps their original trim maps. Both viewport runs produced closed
  26-vertex, 47-edge, 23-face bodies and passed Undo. The default flat bevel
  also works on that straight lower edge. It uses the local rails to build a
  planar face when the full-body planar bevel cannot handle other curved
  faces. The headless regression bevels opposite lower edges successively
  with both profiles, checks the volume removed, and verifies closure,
  topology, and volume after reopening both results.
  The painted UV regression passed. Reusing completed coedge proofs during
  the same extrusion reduced
  the rounded Boolean's median drag event time from about 1,075 ms to 867 ms
  in the isolated software-rendered harness. The hand-built reference in the
  last run was about 732 ms. These elapsed times include harness waits and
  software redraw. The native editing and curved parameter correspondence
  suites passed after the change.
- A standalone NURBS block and a Union of two overlapping NURBS blocks both
  produced volume 12. The Boolean result uses fourteen patches because some
  patches have distinct texture charts. New results record proven internal
  planar joins, and the exact connected patches now give six editable faces.
  The viewport test clicks on the bottom, middle and top of the same wall,
  verifies Shift selection, duplicates and extrudes the whole wall, and checks
  Undo and save/reopen. Basic NURBS Boolean and planar and rounded UV checks
  also passed. The current grouping applies to new Boolean results with the
  recorded joins. Existing files without the flag retain their authored faces.
- The NURBS Union's 28 physical edges now give the same 12 editable edges
  as the hand-built block. Picking either end of the vertical corner selects
  its complete straight run. Bevel recognizes the extra stations as points
  where the same two sides continue, and keeps the original texture supports
  on the trimmed walls. The round strips across a station share one editing
  face when the stored supports prove the same swept profile. The isolated
  viewport compared circular bevels with one and three segments at radius
  `0.125`. Both stayed closed and matched the hand-built volumes and editable
  counts. The one-segment case also checks Undo in the registered test.
- All four operations and reversed Difference passed on the original `offset5`
  and `offset6` inputs, using both Solid components selected. The resulting
  Difference bodies were closed and passed save/reopen. The later second
  `offset4` Union still reproduces the `coplanar border crossings` failure
  through the host. The dedicated exact replay still distinguishes the
  coplanar retry from the unresolved curved section it reaches next.
- A spline ruled parallel to a world axis can have a different width at each
  profile pole. The axial section now uses the original rational profile as
  its spatial curve and a degree-elevated rational map for its chart. The
  solver bounds map rounding and checks crossings against the original rims.
  A new weighted fixture that previously failed resolves in both ruling
  directions, with the expected spatial endpoints and chart coordinates. The
  complete native spline/plane suite and four focused Solid host tests passed.
- The rebuilt first `offset4` Union still produces a closed body and survives
  save/reopen. All four original operations pass. Its second Union still
  fails. In the replay, the axial section reaches the finite wall test for
  face 485 against face 1041. Its projected interval meets old fitted rim
  454, and the ordinary curve separation checks cannot clear neighboring rim
  432 at their common vertex. The saved rim needs a coverage proof bounded to
  its native interval and an explicit endpoint decision on the continuation.
  The diagnostic `axial-coverage-replay.log` verifies the stored map of rim
  454 over its full interval and clears the continuation from rim 432 using
  exact monotone Bernstein projections at the shared vertex. That trial
  advances the unnormalized retry to the separate spline pair 506/1040.
  The stand-alone graph accepts explicit reuse of rim 454 when the cut keeps
  the original coedge parameter maps. Reprojecting the wall map creates a
  different chart and the graph rejects that change.
- The next crossing, between spline faces 506 and 1040, also has a saved
  boundary. Edge 473 joins face 506 to face 530, whose spline coefficients
  equal face 1040's. The two ruling families are perpendicular and share a
  strictly monotone height, so their contact is determined by projected
  profile crossings. The four projected ruling bounds have one transverse
  crossing in total, at saved vertex 101 on edge 886. The stand-alone graph
  accepts reusing edge 473 and splitting edge 886 with vertex 101. The
  aligned-rims retry has already split that receiving edge into 443 and
  1122. Looking up the corner in the current receiving chart reuses both
  attachments at their exact endpoint and passes the stand-alone graph in
  that retry. The complete replay then fails on pair 506/1041. The source
  already has edge 474 from face 506 to face 531, whose support matches face
  1041. Here the two ruling families are parallel. Projecting away the
  ruling axis isolates one transverse profile root, so there is at most one
  contact line. The stored rim and both maps pass the complete trim checks
  when the proof includes the receiving face's finite extent. In particular,
  the source extends past the upper endpoint, where the receiving face ends.
  Publishing that rim advances the full replay to plane 508 and spline 1039.
  Their candidate saved rim is edge 475, between plane 508 and spline 529.
  The exact original ruling bounds put the end of contact at native U
  `0.45615524620584103`, the cut parameter already stored at vertex 103.
  The aligned boundary query instead reports an interior event on the
  neighboring child edge 1118 at `0.45615524620584491`. Its point is within
  rounding distance of vertex 103. `boundary_plane.cc` now confirms the
  unique transverse root on the original knot span before using its rounded
  key as a saved endpoint. The actual stored vertex must also equal the
  curve's evaluation there and lie on the cutter plane. This recovers the
  same vertex on both child trims. The regression also checks that a nearby
  split with a different root key remains separate. The older fixture-specific
  rim reuse then accepts edge 475 and advances to plane 508/spline 1040, whose
  face pair has a single original ruling at U `0.45615524620584103` and a
  saved straight trim, edge 476. The straight-rim diagnostic verifies the
  receiving rectangle, the saved map, and that the continuation lies past
  the planar boundary. It advances the replay to plane 509/spline 1040,
  where the saved partner on the same spline chart has edge 478. The ordinary
  open section exits before the saved-edge check despite ample chart work.
  The diagnostic bounds the triangular planar face between the two endpoint
  ordinates of edge 478. It isolates each original profile crossing, proves
  that only the incident straight border reaches each endpoint enclosure,
  and reuses the stored maps and endpoint IDs. The complete replay then
  fails at plane 517/spline 1041. Their edge 1091 is already a shared border
  on the plane in the aligned input, so the ordinary open-section path
  declines its coincident contact. The diagnostic cleared its incoming
  continuation against the spline trim and its outgoing continuation against
  the top of the planar trim. No additional cut is needed on that pair.
  The next pair is plane 517/spline 1066. The spline already has coincident
  edge 989, which enters the planar face and touches its boundary at vertex
  617. The diagnostic cleared the continuation against the spline trim and
  published the saved edge on the planar face. It then reached plane
  520/spline 1041, which already shares the straight edge 447. Its stored U
  coordinate is `0.43210814803914854`, and the support's isolated root is in
  `[0.43210814803914865, 0.43210814803914871]`. Bounds on the exact ruling and
  stepped planar outline now confirm that the original edge covers the
  finite intersection.
- The tilted-cylinder repeat test now verifies Limited Dissolve in both
  positions. The closed second Union has 17 faces with cleanup and 23 without,
  and its volume matches across both settings to `1e-5`. Each result survives
  save and reopen.
- A square through-hole built as an authored native profile and the same
  shape made by Difference both have 16 vertices, 24 edges, and 10 faces.
  The native Boolean regression now compares their cap extrusions and checks
  that both results are closed. In Blender, the Boolean hole's edited cap
  passed extrusion and save/reopen. Creating the authored nested profile
  used native test geometry because the viewport Fill tool takes one loop.
  The viewport picked the cap as one face, picked the original inner rim as
  one edge, and left the hole center unselected. Extrude and Undo passed.
  Bevel on the inner rim left the body unchanged. The planar fillet rejects
  faces with holes, and the chamfer fallback reconstructs the whole connected
  body by convex half-spaces.
- Baseline `solid_spline_plane_test` passed when allowed to run beyond the
  earlier 240-second observation limit. The focused Blender checks for the
  rounded block, translated beveled solids, and painted-face UVs passed on the
  chart fixes.
- Coplanar cleanup could turn two tangent-groove face partitions into one
  trim that folded back over a line. Both coedges had the same carrier and
  parameter interval with separate native corner identities. The cleanup now
  retains those particular face partitions. The original tangent-groove
  save/reopen and recut passed with Limited Dissolve enabled. The broader
  50-case Blender Boolean contract suite also passed. Tests that check exact
  counts now expect the smaller closed result where a valid merge succeeds.
- The authored and Boolean standalone NURBS square through-holes both have
  16 logical vertices, 24 edges, 10 faces, and volume 6. Both passed
  save/reopen, viewport selection of the cap and inner rim, Duplicate and
  Undo, and cap extrusion to volume 7.5 and Undo. The hole center remained
  unselected. Intersecting each saved ring with the same box produced a
  closed half with the same counts and volume 3 after reopening. Both inner
  rim bevels stopped at the rectangular tensor-face requirement.

The fixtures, runner scripts, and logs are in
`/tmp/solid-boolean-parity-h2am5j69`. `compare_shapes.py` constructs the plain
and rounded comparisons from scratch. `fixtures/offset4-second-union.solidbool`
replays the saved chain, and `replay-chain-rims.log` and
`replay-chain-join.log` compare the old and new chart retries.
`release-nurbs-groups` contains the isolated NURBS build. The comparison logs
are `ui-nurbs-face-groups-v2.log`, `ui-nurbs-registered.log`,
`host-nurbs-face-groups.log`, and `ui-nurbs-edge-bevel-probe.log`.
`release-nurbs-curve-seams` includes the corner work. See
`ui-nurbs-curve-seam-pick.log`, `ui-nurbs-multi-seam-pick.log`,
`offset5-latest/`, `offset6-latest/`, and `chain-curve-seams.log`.
The axial section work is in `release-axial-checked`. See
`spline-suite-axial.log`, `axial-host-offset4-original.log`,
`axial-host-offset4-repeat.log`, and `axial-verify-replay.log`.
The saved-edge diagnostics are `axial-publish-verified.log` and
`rim-projected-roots.log`, with the aligned model in `sweep-publish-dynamic.log`
and the next failing pair in `sweep-next.log`.
The parallel-ruling proof and its next plane/spline pair are in
`parallel-sweep-proof.log` and `parallel-next-replay.log`. The hole comparison
logs are `boolean-through-hole-test.log`, `compare-through-hole-cut.log`, and
`ui-through-hole.log`.
The axial boundary discrepancy is in `axial-span-proof.log` and
`axial-span-next.log`. The fixed boundary query and subsequent pair are in
`inspect-split-root-after.log`, `split-root-replay.log`, and
`longitudinal-section-proof.log`. See `longitudinal-saved-replay.log` and
`next-spline-plane-proof.log` for the straight rim and following pair, and
`plane-budget-replay.log` for the work count in the failing pair.
Blender checks ran in `release-boundary-corner`. See
`boundary-corner-host-v2.log`, `offset5-boundary-corner/`, and
`offset6-boundary-corner/`. The saved `offset5` and `offset6` inputs passed
all four operations, reverse Difference, and Difference save/reopen.
The complete native spline/plane suite passed in `spline-suite-split-root.log`.
See `groove-trims-before.log`, `tangent-trim-regression.log`, and
`protected-tangent-trims-host-full.log` for cleanup. The two NURBS hole
comparisons are in `compare-nurbs-through-hole.log`, `ui-nurbs-hole-parity.log`,
and `recut-nurbs-through-hole.log`. The saved axial trim diagnostic is in
`axial-slab-ends-replay.log`, with the following shared-edge case in
`plane-517-proof.log`. The current Blender build passed all four original
`offset4` operations and still fails the second Union. See
`offset4-protected-trims/original.log` and `offset4-protected-trims/repeat.log`.

The rounded lower-edge results are in `rounded-lower-bevel-after.log`,
`ui-local-spline-fillet.log`, and `local-spline-fillet-host.log`. The native
editing suite passed in `local-spline-bevel-editing-suite.log`. The default
flat bevel passed in `ui-local-planar-chamfer.log`. The combined regression
passed in `local-spline-bevel-host.log` and the saved results passed in
`local-spline-bevel-roundtrip.log`. The full suite passed 50 tests with both
bevel profiles in `local-spline-bevel-host-full.log`. The software
viewport harness measured median rounded-block extrusion drag events at
707 ms authored and 941 ms Boolean in that run. The latest standalone
NURBS host subset passed five tests covering saved curved recuts, closed
Boolean bodies, and rounded cavities in `nurbs-curved-recuts.log`.
See `shared-axial-replay.log` and `axial-in-wall-replay.log` for two preceding
repeat-Union pairs. For plane face 520 and spline face 1041, the saved shared
edge already covers the intersection. The flat outline steps sideways past
one end. The solver now checks the enclosed position of the exact section
against those borders, including the ends of the shared interval. The focused
regression includes a step that enters the section and must still be cut.
`offset4-step-verification.log` reproduces this pair in the saved aligned
model with the old and new builds. The native spline/plane, closed analytic,
coplanar, and intersection graph suites passed. The original four `offset4`
operations still pass, and the first Union is closed after save/reopen. The
second Union still fails in Blender. See `offset4-stepped-root/`.

The diagnostic replay runs past this pair to spline faces 531 and 1065.
Saved edge 1008 is on face 1065 and a different face with
the exact chart of 531. Both original maps pass whole-interval verification.
The projected profiles certify a unique contact at the lower ruling boundary
and none at the upper boundary. The diagnostic reused edge 1008 and verified
the receiving trim. For faces 531/1066, the parallel projected profiles have
one root. The lower edge of the trimmed face is bounded by an existing plane
split whose original carrier root rounds to its stored parameter. Both maps
of edge 1009 pass whole-interval verification and the cut graph accepts it.
See `prove-spline-531-1065.log`, `perpendicular-saved-roof-replay.log`, and
`parallel-saved-roof-split-replay.log`. These two proofs are diagnostic only.
The next pair is plane 534 and spline 1064. Its boundary query finds edge 1010
on the plane and two native endpoints. The production solver now reuses the
edge after verifying its original chart map, the trimmed spline's full
projection, and containment in the finite planar outline. The extracted
pair now produces one native cut and two events. The regression also checks
that a hole in the receiving face prevents reusing the whole edge. See
`offset4-axial-contained.log` and `axial-contained-regression.log`. The full
50-case Blender suite and the native spline/plane suite passed on that build.

For plane 534 and spline 1065, edge 1011 spans a single isolated ruling.
The exact ruling beyond its lower endpoint is outside the planar face and its
upper endpoint is on the outer spline chart. The production solver now proves
the retained edge inside the wall and reuses it. The extracted pair publishes
one native cut, and the regression checks both that cut and a hole interrupting
it. See `offset4-planar-cap-ruling.log` and `planar-cap-ruling-regression.log`.
The diagnostic advanced to plane 535 and spline 1065.
That pair has plane-incident edge 1013 with two other roof/plane contacts
beyond the top and side of the finite wall. The diagnostic used the two
exact wall limit crossings to exclude those continuations and reuse edge
1013. See `finite-root-rim-replay.log` and `axial-wall-caps-replay.log`.

Plane 1017 and spline 531 are disjoint along the direction of the spline
rulings. The untrimmed support extends below the flat face's limit, so its
complete bounds were insufficient. The production solver now uses the
spatial trim to bound that coordinate, which is monotone on each ruling.
The extracted pair completes with no cuts or events and the regression
reproduces the former failure on a smaller pair. See
`offset4-ruling-extent.log` and `ruling-extent-regression.log`.

Plane 1017 and spline 506 have overlapping whole-face bounds. At the
isolated ruling, the active spline trim is beyond the planar outline. The
solver reuses the finite surface clearance proof on the small root strip.
The extracted pair and the sloping-trim regression both return no cuts.
See `offset4-narrow-ruling.log` and `narrow-ruling-regression.log`.
The diagnostic advances to plane 1020 and spline 531. Edge 1091 is already
shared. The adjoining coincident edge 1092 appears outside the planar trim
below their shared vertex 617. The section goes beyond the top of the wall
above edge 1091. The next proof should check the lower continuation against
the actual curve of the planar boundary. See `narrow-ruling-diagnostic.log`
and `plane-1020-proof.log`.
On the latest build, all four original `offset4` operations passed and the
first Union remained closed after reopening. The full second Union in Blender
still fails. See `offset4-narrow-ruling/original.log` and `repeat.log` in that
directory. That build also passed all 50 Blender Solid contract tests, the
native spline/plane suite, and all five sampled standalone NURBS recut tests.

The lower path on plane 1020 is outside the planar outline. The exact
section and fitted edge 989 cross less than `1e-11` from the saved join's
position along their shared coordinate, just beyond the covered tail's end.
The original comparison returned early because the two stored evaluations
at the common vertex differ. Using the interval proof without an assumed
endpoint fence proves the lower tail clear. The diagnostic then advances to
plane 1042 and spline 529. The extracted pair has an exact chart-boundary
isoline and shared edge 446, and currently reports overlap with its native
trim. See `shared-uv-fallback-replay.log` and
`offset4-chart-boundary-direct.log`.

The production solver now verifies both continuations of the shared edge
on plane 1020. It proves the lower trace clear of the finite wall and
isolates the upper wall cap at its existing vertex. The neighboring
borders clear the interior of the shared interval, and independent
borders clear the whole interval. The extracted pair returns zero cuts
and the regression keeps an additional continuation eligible for a cut.
See `offset4-shared-wall-cap.log` and `shared-wall-cap-regression.log`.
The native curved parameter correspondence suite passed, and all four
original `offset4` operations passed on this build. The complete second
Union still fails in Blender. See `offset4-shared-wall-cap/`.

For the clamped chart boundary on plane 1042, the production solver can
now prove that the trimmed spline has no other contact except the same
native edge, even when its rounded world point fails an exact parameter
comparison. The extracted pair and its regression return zero cuts, and
the regression also rejects claiming full coverage when another original
rim enters the same plane. See `offset4-exact-native-chart.log` and
`exact-native-chart-regression.log`.
All four original operations pass in Blender on this build and the first
Union reopens as a closed solid. The second Union still fails in Blender.
The diagnostic still exhausts its attachment budget at the clamped pair,
even though that pair succeeds in isolation. It arrives with 4,455 attachment
visits available, while running the exact shared-rim proof after the older
range check required 6,003. The exact shared-rim proof is now tried first.
See `offset4-exact-native-chart/` and `exact-chart-budget-replay.log`.
The reordered proof uses 3,890 attachment visits on the extracted pair
with the same 4,455-visit limit. It also advances the diagnostic past that
pair. The next pair is plane 1043 and spline 530, with an exact clamped
isoline and shared edge 399. The diagnostic reaches it with a depleted
attachment budget. See `offset4-low-budget-chart.log`,
`exact-chart-early-diagnostic.log`, and `plane-1043-proof.log`.
The Blender Solid suite on the preceding shared-wall build passed all 50
tests. The newest proof-order change passed the focused regression.

The next full Blender run passed 50 Solid tests and five standalone NURBS
recut tests. Graph discovery now reuses prepared trims from the same
immutable source, chart, projection policy, and tolerance. A reused trim
still counts against the border limit. Speculative worker pairs have separate
scopes so their budgets do not depend on scheduling. On the extracted plane
1043 and spline 530 pair, trim reuse reduced the exact attachment cost from
3,649 to 3,355 visits. The combined diagnostic advances through that pair.
See `exact-native-chart-host-full.log`, `exact-native-chart-nurbs-recuts.log`,
`offset4-cached-chart.log`, and `face-trim-cache-diagnostic-replay.log`.

At plane 1044 and spline 531, the exact axis-aligned section extends past
shared edge 1124. The flat trim has a curved side, but its entire contact
with the section line is the original shared edge and its endpoints. The
solver now checks that finite planar contact before computing the full spline
outline bounds. The extracted pair returns zero cuts in 405 attachment visits
on first use and 372 with reused trims. The focused regression covers both
this case and a continuation that enters the flat face. See
`offset4-plane-side-rim.log` and `plane-side-rim-regression.log`.
The combined diagnostic completes face-pair discovery and native graph
partitioning on the aligned replay. Reconstruction now stops at unresolved
body membership for region 1169. See `plane-side-rim-diagnostic-replay.log`.
The diagnostic still includes earlier proof prototypes that need production
implementations before this behavior can be verified in Blender.
Both interior points for each of three rebuilt planar regions (1169, 1195,
1198) classify as Boundary against the opposing closed shell. The next
check compares the opposite planar trims and their canonical edge cycles
before changing shared-region classification. See `offset4-witness-replay.log`.

Each of those planar pairs has the same edge cycle and identical plane
coefficients. Four map comparisons differed by up to `6.3e-16` in world
coordinates. The knot vectors, degrees, and weights stayed identical. The
shared-region matcher now verifies each independent projection against the
exact same native spline at a roundoff-sized threshold. The regression
retains a rejection for a displaced map and for altered spline weights.
See `offset4-witness-poles-replay.log` and `shared-projection-final-coplanar.log`.
The combined diagnostic replay succeeds with 81 native faces. The diagnostic
Blender also runs the second Union on the saved file, checks a closed selected
shell, and saves it in `offset4-shared-projection-diagnostic/repeat-union.blend`.
The same Blender build reopened it with a closed selected shell and measured a
display-mesh volume of 26.179571. See the `repeat.log` and `reopen.log` there.
The production save-file run still requires the earlier experimental proofs.

The first saved axial section proof is now in the native solver. It reuses a
plane-incident border from the earlier split of the same spline support. It
verifies the original map on the receiving trim and checks that both uncovered
tails stay outside the planar outline. The extracted pairs 485/1041 and
508/1039 publish their original edges 454 and 475 with two events each, and
both reconstructed graphs validate. See `verify-native-axial-wall-production.log`.
A small change to the saved rim owner's spline coefficients keeps the source
valid and prevents reusing that edge. See `verify-native-axial-wall-negative.log`.
The first aligned retry now advances to spline faces 506/1040 in the production
kernel. Their four projected profile comparisons have exactly one crossing.
It is at U `[0.17789962631678946, 0.17789962631678952]` on the first chart and
U `[0.78980176447163841, 0.78980176447163863]` on the receiving chart's V=0
boundary. The next proof should verify the full support overlap between this
root and the lower native chart limit, and reuse the original edge with its
receiving attachments. See `native-axial-wall-trace-replay.log` and
`prove-perpendicular-saved-rim.log`.

The perpendicular ruling proof now verifies one complete support overlap
between a native height limit and the only transverse projected crossing.
It checks both saved chart maps and the actual receiving trim before reusing
the original edge and endpoints. Extracted pairs 506/1040 and 531/1065 now
publish edges 473 and 1008 and pass graph reconstruction. The regression
reuses the original edge on an intact face and declines to reuse its full
extent when a hole interrupts it. See `verify-perpendicular-ruling.log` and
`perpendicular-ruling-regression.log`.
The production replay advances to the parallel pair 506/1041, which owns
saved edge 474. See `perpendicular-ruling-trace-replay.log`. The previous
axial build passed all 50 Blender Solid tests.

The parallel ruling proof now isolates a single projected profile crossing,
bounds the common straight section, and checks the owner trim outside the
saved rim's ends. Pair 506/1041 reuses edge 474 and rebuilds its graph in
12,795 attachment visits on the latest build. A small hole in the receiving
face prevents full reuse. See `verify-parallel-ruling-endpoint.log` and
`verify-parallel-ruling-hole.log`. Both perpendicular pairs still pass and
the preceding perpendicular build passed all 50 Solid tests and the native
spline/plane suite. The broader parallel suite is still running.
The production replay now reaches plane 508 and spline 1040, where saved
edge 476 is a straight ruling inside a rectangular receiving trim. The
diagnostic proof uses the nearest original spline-plane root and verifies
that the uncovered continuation lies beyond a transverse bound of the
finite planar outline. See `parallel-ruling-cap-trace-replay.log` and the
`LONGITUDINAL` entries in `plane-side-rim-diagnostic-replay.log`. The remaining
parallel pair 531/1066 still needs its lower end verified against the exact
transverse plane on original edge 989.

Both parallel pairs now pass within the existing predicate work limit.
Pair 531/1066 reuses edge 1009 and takes 7,507 attachment visits. Pair
506/1041 still takes 12,795. See `verify-parallel-ruling-original-budget.log`.
The parallel build passed 50 Blender Solid tests and five standalone NURBS
recuts.

The plane 508 and spline 1040 pair now reuses straight edge 476. The proof
checks the unique nearby section root, the complete receiving trim, and the
adjacent flat boundary that excludes the continuation. The plane 509 and
spline 1040 pair reuses curved edge 478. That proof checks the complete
native curve against the receiving chart and the two straight borders of
the finite triangular face. Both resulting graphs validate. A receiving
hole across either saved edge prevents reusing the whole edge. See
`verify-adjacent-planar-ruling-affine.log`, `verify-adjacent-planar-triangle-map.log`,
and the corresponding `-hole.log` checks. The straight-ruling build passed
all 50 Blender Solid tests and the native spline/plane suite.

The three later planar and spline pairs now validate in the native solver.
Pair 517/1041 recognizes a shared rim and creates no cuts. Pairs 517/1066
and 535/1065 reuse edges 989 and 1013 and produce one cut and two events
each. The existing plane and spline trim boundaries certify where the
curve continues outside the overlap. See `verify-saved-axial-endpoint-caps.log`.

The rebuilt Blender passes Union, Intersect, Subtract, and Split on the
original `offset4` file. The newly saved first Union reopens closed. Duplicating
and moving that result by the offset above, then running Union again, produces
one closed selected shell in 15.02 seconds. The saved second Union also reopens
with a closed selected shell and a display-mesh volume of 26.179571. See
`offset4-saved-axial-endpoint-caps/{first,repeat,reopen}.log`. The older frozen
kernel request still fails at plane 1017 and spline 531 in the aligned attempt.
The three affected pairs pass when run independently. The aligned batch reaches
1017/531 with 9,579 attachment visits left. The same pair needs 15,857 visits
in isolation. See `saved-axial-budget-trace-replay.log` and
`verify-plane-ruling-miss-trace.log`. The solver build passed all 50 Blender
Solid tests, the native spline/plane suite, and five standalone NURBS recuts.

The Solid bevel now offsets the inner boundary of a planar opening into the
surrounding material and leaves the face's outer loop intact. The width is
limited by the displacement of the new edge stations and the verified
clearance to the other faces. The native regression compares a single edge
and a full square rim on authored and Boolean-cut holes, including large
requested widths. Both produce closed solids and match in display volume.
The native editing suite passed 4,095 bevel edge combinations. In the isolated
viewport, clicking the Boolean rim and beveling it with Ctrl+B passed, as did
Undo, Redo, and saving. Reopening the saved result in a separate process
retained the same closed geometry. See `inner-rim-shared-clearance-boolean-suite.log`,
`inner-rim-bevel-clearance-editing-suite.log`, `ui-solid-inner-rim-bevel-clearance.log`,
and `inner-rim-bevel-clearance/reopen.log`.

The exact ruling bounds now check the whole spline rim before computing
per-root chart bounds. The disjoint 1017/531 pair dropped from 15,857 to 6,517
attachment visits in isolation. The full frozen replay now passes that pair and
reaches the already shared rim at plane 1020 and spline 531. The shared-rim
proof gets less than one eighth of the 13,771 visits still available in that
batch. See `verify-ruling-outline-first.log` and
`ruling-outline-first-trace-replay.log`.

The standalone NURBS bevel now uses the same opening clearance as Solid.
An authored wall may have a tighter surface domain than a Boolean wall.
When the bevel extends that wall past its old corner, the affine support
expands in its original parameter coordinates. New trim curves inherit the
retained vertex parameters and their full spatial correspondence is checked.
The native test verifies that points at the original UVs stay in the same
places after extension. The isolated viewport passed Ctrl+B, Undo, and Redo
on one rim edge in both models. Both reopened in Edit Mode with 18 vertices,
27 edges, 11 faces, and a closed preview volume of 5.998617306826. See
`ui-nurbs-inner-rim-vertices-modal.log` and `nurbs-inner-rim-vertices/reopen.log`.
Selecting all four inner edges and beveling the full rim passed the same
viewport, Undo, Redo, and reopen checks on both NURBS models. The two results
have 20 vertices, 32 edges, 14 faces, and preview volume 5.994270766936.
See `ui-nurbs-full-rim-bevel.log` and `nurbs-inner-rim-vertices/reopen-full.log`.
The combined Blender build also passed all four operations on the original
`offset4` file and saved and reopened the second Union as one selected closed
shell. See `offset4-boolean-parity-rim/{first,repeat,reopen}.log`.

Giving the shared-rim proof more of the existing work limit when both faces
own the same spline edge advances the frozen replay past 1020/531. It now
stops at 1023/531 with 6,280 attachment visits remaining. See
`shared-rim-priority-replay.log`. The full regression reruns are in progress
against the combined rim bevel and ruling bounds build.

The older frozen `offset4` request now finishes in the production solver
with 81 native faces. Three boundary checks had charged their full allowance
even though their exact predicates were accounted for separately. The complete
operation also now scales its attachment allowance with the native spline face
count, capped at 2,621,440 visits. This 114-face input gets 1,167,360 visits
and takes 8.94 seconds to solve in the isolated build. The combined rim and
spline build passed all 50 Blender Solid contract cases, five standalone NURBS
recuts, the native spline/plane suite, and both native rim bevel regressions.
See `scaled-attachment-replay.log` and the `boolean-parity-rim-*` regression
logs in the isolated workspace.

The equivalent plain and rounded Solid models expose the same 6 and 22
native faces respectively. The rounded Boolean originally emitted 54,918
viewport polygons. The display path now recognizes bounded rectangular spline
trims and shares exact ruling samples with their neighbors, reducing that
count to 1,030. The authored rounded model draws 294 polygons. Both displays
are closed and have the same bounds. Workbench images of the plain pair are
pixel-identical. Four out of 183,612 rounded object pixels differ by more
than 8 of 255 in any channel. After the first drag update, the rounded
Boolean extrusion updates in under 1 ms in the test run, down from a median
of 12.9 ms. Reusing the immutable source's validated spline trim checks reduces
its first update from about 217 ms to 3.96 ms. The authored control takes
1.20 ms. See the `parity-latency` measurements and renders in the isolated
workspace.

The standalone NURBS picker now shares one resolved depth buffer across
control-point and geometry picking and projects each referenced face preview
vertex once per pick. A new curved parity fixture uses a drawn and capped
rational circle extruded to a height of 3. Its equivalent Boolean joins two
overlapping height-2 copies. The baseline fails at a planar cap meeting a
curved wall. The plane section and its original cap rim have identical
knots, weights, and poles. Captures are in
`parity-latency/curved-cylinder-union-input.blend` and
`parity-latency/cylinder-replays`.

The optimized display and depth builds passed the same viewport operations
on the authored and Boolean plain Solid, rounded Solid, and plain NURBS
fixtures. The rerun passed the 50 Blender Solid cases, including a focused
rerun of the failure capture case after installing the scratch replay binary.
The five curved NURBS recut cases and native spline suite also passed again.

### Curved NURBS sweep verification

The NURBS cylinder now reuses the exact cap rim and joins the straight rails
at their native stations. The solver proves overlapping wall regions using
the original spline profile and the exact change between their axial
parameters. It retains the stored surface maps and treats only the generated
sweep joins as one selectable wall. The authored circle's real boundary edges
remain selectable. The frozen Union solves to eight native patches. Blender
shows four selectable faces, six edges and four vertices in both versions.

Union, Intersect, Subtract, saving, and reopening passed. A fresh slab cut
through both reopened versions gives four selectable faces and a closed
display volume of 6.281475467803, within rounding. The second cut uses the
original bounded sweep patches. Whole-body classification accounts for the
original caps and each shared intermediate rim. The UV check confirms that
both operations retain each original wall's two-unit axial texture domain.
The isolated viewport could click three stations on the same curved wall,
toggle the wall from a different station, pass over both hidden rings without
selecting edges, and extrude and undo the end cap in both versions. The
Workbench render of the original Union was pixel-identical to the authored
cylinder. See `parity-latency/{curved-uv-regression,curved-group-recut,curved-final-ui}.log`.

With software rendering, seven equivalent wall picks had a median of
21.71 ms on the authored cylinder and 31.16 ms on the Boolean result.
Seven cap drag updates had a median of 0.24 ms and 0.47 ms respectively
inside the NURBS transform callback. See `parity-latency/curved-timing.log`
and `parity-latency/curved-timing-debug.log`.

After the display changes the `offset4` blend file again passes all four
operations and the second Union saves and reopens as one closed selected
body. The display volume after reopening is 26.179059435. The last complete
cylinder solver build also replays the original frozen 114-face request
to a validated 81-face result. See `offset4-parity-proof` and
`parity-latency/offset4-closed-sweep-regression.log`.

The release verification passed all 50 Blender Solid contract tests, six
targeted standalone NURBS tests, the native Boolean contract and spline/plane
suites, and the native editing suite with 4,095 bevel edge combinations. The
isolated application is in `release-boolean-editing-parity/blender`. The final
cylinder UV and recut test and the frozen `offset4` replay also passed with
that executable and its replay tool. See `parity-latency/release-*.log` and
`parity-latency/verified-*.log`.
