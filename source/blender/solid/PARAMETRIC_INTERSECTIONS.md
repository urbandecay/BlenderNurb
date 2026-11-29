# Shared parametric geometry groundwork

`SOL_parametric.hh` and `parametric.cc` start the common geometry layer for a
native B-rep Boolean pipeline. The common boundary-cycle stage is now used by
the existing planar Boolean assembler; see `UV_ARRANGEMENT.md`. These modules
do not implement the complete Boolean operator or expand its dispatch. The UI still
has its existing curved/curved limitations, including the previously Booleaned
cylinder result plus a fresh cylinder.

## Implemented

Owned adapters provide positions and analytic first derivatives for every
currently stored surface kind (Plane, Extrusion, Cylinder, Sphere, Cone, Blend,
Ruled) and for the standalone rational B-spline surface evaluator. A caller
supplies an explicit finite native chart; the NURBS adapter uses the active
knot domains. A chart rectangle does not imply a rectangular face trim.

Local inversion recovers UV coordinates for a point on a surface. A scaled
two-column QR solve, bounded damping and residual checks reject off-surface
stationary points. Singular charts require another chart.

The same four-variable corrector and predictor/corrector tracer operate on
every pair of adapters, without recognizing the operands as original primitive
bodies. The corrector preserves coordinates on both supports and uses a local
arclength constraint. Native parameter ranges are normalized internally so
different knot scales do not change the geometry being solved. Tracing adapts
its step using corrected midpoint checks, fixes a parameter when reaching a
chart boundary, and checks UV agreement and direction when closing a loop.

Both source geometries are immutable snapshots. World positions come from one
support rather than averaging two off-surface points. Each sample reports the
measured separation between its two supports. Work and point counts are bounded;
singular configurations, nonconvergence and exhausted budgets have explicit
statuses. Diagnostic samples from an unsuccessful trace are not Boolean output.

`surface_bounds.cc` uses outward-rounded intervals for native support charts.
On a rational B-spline subchart, it restricts tensor de Boor evaluation to the
requested intervals in each active knot span. It intersects that enclosure with
the independent positive-weight control hull. The hull remains the fallback
when refinement is too expensive or its arithmetic cannot be resolved.
Rational native curves retain a conservative control hull on their Bernstein
domain. Missing finite bounds fail explicitly.

`surface_candidates` subdivides both parameter rectangles and discards pairs
only when their support boxes are separated beyond the contact tolerance. Its
Complete status certifies a conservative candidate cover, not solved intersection
curves. An empty Complete cover proves separation inside those charts. Missing
bounds, subdivision stagnation and exhausted work limits cannot establish an
empty intersection. This provides the broad phase for seed discovery;
it does not assume a single intersection branch or a primitive operand shape.

`SOL_surface_search.hh` and `surface_search.cc` now connect this candidate cover
to seed correction and tracing. Each candidate receives a bounded sequence of
center and offset trials with correction restricted to that cell. Successful
seeds retain their candidate indices; unsuccessful cells and the processed prefix
are recorded. Traces run on the original charts so a branch can continue across
candidate boundaries. Failed traces remain diagnostics. Correction, box-visit,
trace, sample and proximity-association budgets all have explicit limits.

Nearby-seed associations are suggestions only. Every corrected seed is retained,
including a seed whose suggested trace might actually be a neighboring branch.
The search cannot return complete intersection success: its only conclusive
geometry status is Separated for an empty Complete candidate cover. Finding
regular curves returns Partial; no roots found in overlapping boxes is Unresolved.
Further root exclusion, tangent/coincident event handling and graph reconciliation
are necessary before any Boolean can publish these results.

## Deliberate limits

This is a **local** seeded solver. It does not discover all intersection seeds
or certify branch completeness. Missing a seed is never evidence of separation.
Tangencies, coincident regions, singularities and seams require explicit handling.
Periodic coordinates do not wrap implicitly; neighboring charts must reconcile
their boundary occurrences. The midpoint deviation is a measured sampling check,
not a proof of a global approximation or spline-fitting tolerance.
Nonsmooth spline knot lines also need chart partitioning; this regular-branch
tracer does not classify or reconcile derivative discontinuities.

Trace samples are temporary computation data, not a persisted B-rep edge. They
must not be converted to mesh source, or published as exact Boolean topology.
The NURBS adapter accepts stored Solid spline supports and their native knot
domains. Blender's NURBS datablocks still need an editor integration path.

`intersect_spline_surface_plane` can establish a complete plane section for
charts with separable weighted plane heights. For the active poles, it computes
each signed plane height times its spline weight using expansion arithmetic.
Positive proportionality across rows or columns is proved by exact product
comparisons. Nonnegative spline basis functions and positive weights then
reduce the entire chart's plane zero set to one univariate spline's roots.
The existing Bernstein root isolator supplies the fixed-parameter brackets.
Each root describes one complete isoline in the requested chart. Strict
same-side or identically zero active pole heights also prove separation or
coincidence, respectively. Nonseparable or unproved nets return unresolved.
These are chart results. In particular, the reference row's residual tolerance
does not measure error along a constructed 3D section or clip to a face's trims.

`build_spline_plane_section_curves` constructs native rational curves for exact
fixed-parameter roots. It contracts the surface control net in homogeneous
coordinates with the fixed axis's basis. The curve keeps the varying axis's
degree and knots, and the section retains its original parameter trim.
`spline_isocurve` provides the reusable control-net restriction.
The section builder checks whole-interval correspondence with the original
spline support, then projects and verifies a second map onto the plane.
Verification visits and control points have shared caps across all sections.
Failure in a later section returns no curves from earlier sections.
Approximate root brackets remain unresolved during curve construction.
`build_spline_plane_face_graph` clips these exact sections to bounded faces
with straight UV trim edges. It isolates boundary crossings, checks the original
border parameters and uses winding queries between consecutive roots to keep
the material common to both faces, including holes. Each kept interval enters
the native intersection graph as one edge with both UV maps. The graph
partitions the attached original boundaries. Exact spatial agreement is required
to join the two faces' reports at one endpoint. The planar maps must have exact
spatial incidence, and the section degree along the varying axis is limited to
three. Tangencies, corners, overlaps and unproved roots fail the whole pair.
The operand graph collector runs supported plane/spline pairs and neighboring
planar pairs against the same original model, then submits their events and
curves in one graph transaction. Reports on the same original edge at the same
native parameter use one endpoint vertex. Spline root work and correspondence
checks share batch limits. Reconstruction accepts the result when the caller
has established that cut junctions are resolved. Whole-body membership
classification for spline operands remains separate.

## Remaining work to reach the general Boolean operator

1. Persist general intersection curves and per-face UV trims, along with
   measured tolerances, ancestry, and body/shell ownership. Extend validation,
   transformations, display and storage round trips for these representations.
2. Complete and certify seed discovery from the bounded candidate subdivision,
   including interior closed loops. Reconcile all branches, tangent events,
   coincident regions, singularities and periodic chart boundaries in a common
   intersection graph. An incomplete graph must remain an unsuccessful solve.
3. Clip shared cut curves against both faces' trims and arrange/split the UV
   regions. Use a shared graph to preserve identical vertices and edges on both
   sides, including original boundary intersections.
4. Classify the resulting patches, select the material for the requested set
   operation, and reconstruct oriented shells/bodies with cavities and history.
   Feed every successful result through this same pipeline on the next call.
5. Switch the Blender operator to that complete path and retire independent
   shortcuts after equivalent set-membership, boundary, editing and persistence
   checks pass. Analytic intersection math can accelerate the common pipeline.

These tasks apply to arbitrary valid supported faces, including earlier Boolean
results. The three-cylinder scene is a regression target, not a restriction on
the architecture or a dedicated chain algorithm.

## Checks

`solid_parametric_test` checks analytic derivatives and local inversion across
all seven stored surface types and standalone NURBS; straight branches with
boundary endpoints; a closed sphere section and a small loop without repeated
laps; nonparallel cylinder intersections against independently known implicit
equations; NURBS/NURBS hyperbola intersections; nonunit rational weights;
invariance under unequal knot scaling; immutable adapter ownership; tangencies,
singular pole charts, invalid inputs and explicit resource limits.

These are geometry-service checks, not general solid Boolean acceptance tests.

The bounds/candidate-cover extension additionally checks all seven native surface
bounds against evaluated subchart samples, rational NURBS bounds, exclusion of
separated charts, retention of touching charts, coverage of independently known
plane intersections, and explicit missing-bound, failed-bound and work-limit
statuses. The extended parametric test passed, the rebuild reported no warnings,
and the rebuilt Blender started in background factory-startup mode.

Verification for this change: all 16 native Solid CTest programs passed. After a
final trace-completion guard adjustment the parametric test passed again. Blender
was rebuilt at `/home/molotovgirl/Desktop/build_linux/bin/blender` and started
successfully in background factory-startup mode. Interactive Boolean coverage
has not expanded in this milestone.
