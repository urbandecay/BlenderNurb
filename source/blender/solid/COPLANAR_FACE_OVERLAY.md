# Native coplanar face overlay

## Native coplanar face overlays and shared-region ownership

Added SOL_coplanar.hh / coplanar_overlay.cc. Two exactly coplanar native planar
faces can now be overlaid using Line/Conic borders, including holes and existing
shared native edges. Original Plane and curve coefficients must prove exact
incidence; nearby parallel faces are not snapped. Different planar origins,
rotations and scales project into a deterministic common Plane without changing
stored supports or original curve parameters.

Every exclusive cross-source border pair is solved with the existing bounded
Line/Line, Line/Conic or Conic/Conic crossing primitive. A small immutable geometry
view keeps original IDs and avoids per-pair scene-wide copies. All raw events are
reconciled together against the FULL original model, so native edge partitioning
updates adjacent source faces as well. Existing shared edges are reused. A single
combined UV graph then builds all bounded cells. Complete boundary discovery
establishes uniform cell membership; prepared source trim classifiers label each
cell A-only, B-only or shared. Bounded cells outside both sources (including holes)
are discarded. Native supporting curve IDs and original parameters are retained; explicit
partition/alias records track replaced edge and vertex identities. Source data
remains immutable. The source and intermediate overlay remain separate values.

The overlay records each original face's effective border/face normal sense
relative to the common Plane. This is recovered from complete original edge
occurrences, accounting for clockwise/counterclockwise borders and orientation
flags. Every source boundary must have exactly one consistent occurrence among
its owned cells. The operation has explicit input/fragment edge, crossing pair,
event, junction-work, cell, construction-work and aggregate trim-query limits.
Any unresolved contact, invalid sense or late failure returns no partial model.

boolean_coplanar_faces now performs native planar Union/Intersect/Subtract on
those cells and assembles OPEN face patches, inheriting the first face's effective
direction and orientation flag. Native curves remain analytic. This planar set
operation does not sew a closed 3D solid.

resolve_coplanar_shared_ownership supplies the separate local regularized SOLID
boundary rule for shared cells only. For correctly oriented same-facing source
faces, Union/Intersect retain one deterministic source owner and Subtract removes
the shared area. For opposite-facing faces, Union/Intersect remove the internal
or zero-volume interface, while Subtract retains the first operand's boundary.
Exclusive cells still require whole-body membership; this helper does not infer
it from planar masks. Decisions preserve geometry and event identities.

The new solid_coplanar_test covers circular lenses and all three planar operations
in both operand orders, independently checked analytic lens areas and point-set
membership, skewed polygon borders with material conservation, mixed Line/Conic
circular-segment area, affine tilt/shear, different Plane frames, source holes,
disconnected/empty results, already shared native edges, source direction/flag
combinations, all shared ownership facing/order/operation combinations, native
persistence, immutable source data and resource limits. Independent coincident
or tangent border copies remain unresolved; known shared native edges are accepted.

### Remaining closed-solid integration

Equal-height Cylinder solids still deliberately fail the existing closed-solid
regression until this overlay is integrated. Their cap overlap now has working
native cell geometry and local ownership. Native graph construction and closed
operand reconstruction now support interfaces that reuse an EXISTING source
boundary edge. Selected coplanar face pairs now emit those interfaces automatically;
complete whole-body collection still needs coincident Plane/Cylinder trim handling.
Each original boundary face contributes one occurrence, while an opposing split
interior face contributes two. The complete-discovery coverage guard checks
those roles and still requires exactly two total border uses per operand.

Plane/Cylinder queries at a coincident cap height also encounter a Conic that is
already a Cylinder trim border. They need the same reused-edge interface mechanism.
Coplanar raw crossing discovery should be separated from cell construction so all
face pairs can reconcile original-parameter events BEFORE one global allocation;
independent overlay Model snapshots cannot be merged by simply appending IDs.
The current boundary-root registry also needs supported multi-attachment and
coplanar-source provenance for those common Plane/Cylinder/Cylinder roots.
Shared overlay cells need distinct oriented face roles in each rebuilt operand
before one role is selected for the final boundary. Boundary-valued witnesses
must be handled through PROVED shared-region metadata, not guessed Inside/Outside.

General NURBS surface storage, broader curve/curve families and editor dispatch
remain unfinished. The original equal-height cylinder-chain host case is still
unsupported. This stage implements generic planar overlays and ownership rules;
it adds no cylinder-chain object pattern or mesh conversion.

Verification: the new coplanar overlay/ownership program and five related native
programs (closed analytic Boolean, Conic, face regions, intersection graph and
intersections) passed. The coplanar program was rerun after the final ownership
changes. Ten background Blender checks passed against the final rebuild at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Raw coplanar interfaces in the shared analytic graph

`intersect_coplanar_face_interfaces` separates discovery from native entity
allocation. It shares the Line/Conic border-discovery implementation used by
`overlay_coplanar_faces`; the overlay still constructs its checked A-only,
B-only and shared cells. The new entry point returns original-parameter events
and reused `IntersectionCurve` instructions, with no output Model or new native
entity IDs. Temporary query views copy original IDs and supports.

Every original source edge is divided in parameter space at the complete
cross-border event list. Prepared original trim classifiers decide each open
interval against the opposing face. Complete transverse crossing discovery
establishes constant membership between events; a midpoint alone is not used
as a whole-curve intersection proof. Unsupported tangent/coincident borders,
unknown endpoint identities and uncertain or narrow intervals still fail.
Existing shared native borders bypass interior classification through their
known source-border ownership. Source holes and disconnected overlap are kept.

Selected intervals retain the original edge/support and all adjacent source
face occurrences, including original traversal and any stored UV chart. Missing
curved charts and repeated source seam occurrences fail. Plane maps may be
projected when absent. An opposing face contributes an interior incidence unless
it already owns the same native border. Collection scans native adjacency once,
under the same bounded junction work budget. Source data remains immutable.

`build_analytic_graph_batch` now recognizes exact coplanarity from the original
Plane coefficients and collects those raw instructions alongside other supported
face-pair cuts before its ONE event/vertex/edge transaction. Face/operand order
normalization remains deterministic. Raw events/cuts have aggregate output caps;
coplanar trim queries share the fitting-visit budget; discovery/adjacency work
shares the junction budget. At most 262144 coplanar border pairs are compared
across the batch. Duplicate overlapping interface records from distinct face
pairs still fail and need a later common-interface reconciliation stage.

### Existing transverse endpoint identities

The regular crossing stage also accepts supported Line/Conic and Conic/Conic
pairs that already share a native endpoint. Conic pairs first isolate roots on
both complete original supports; Line/Conic pairs widen only the temporary Line
query interval. Roots are then checked against both ORIGINAL endpoint parameters,
the same native vertex, world reconstruction and transverse tangent direction.
Every shared vertex must have one uniquely isolated matching support root.
Nearby distinct vertex IDs and ambiguous matches are rejected. All other roots
still need strict original-trim membership and remain discoverable, including a
second interior crossing. Original supports, trims and vertex positions never
move. No proximity weld or unrestricted endpoint snap was added.

This extends the existing numerical interval/libm contract, not an exact
algebraic-coordinate proof. Full-support Conic roots at the temporary periodic
search seam, unresolved tangencies, coincident independent supports, poor
conditioning and work limits remain explicit failures. Pair/event/visit caps
include endpoint preflight and filtering; later failures clear earlier roots.

### Coverage and remaining integration

Tests exercise circular lenses, polygon overlays, mixed straight/curved borders,
holes, already shared native borders, source direction/orientation combinations,
affine tilted/sheared frames, deterministic multi-pair allocation, native
persistence and aggregate event/cut/trim/junction limits. Rebuilt face pieces
conserve each source's analytic area. A supplied coplanar cap pair automatically
discovers both existing cap/wall neighbors and reconstructs two complete closed
nested solids with flush tops, without duplicate native edges or curves.
Separate shared-endpoint tests require a second interior crossing to survive,
and reject equal coordinates with different endpoint IDs.

Complete whole-body discovery still encounters Plane/Cylinder sections that
coincide with an existing cap trim. Those queries need the same native interface
ownership plus common-root reconciliation across all support contexts. Duplicate
shared cells require distinct face roles in each operand, then proven 3D
ownership before final Boolean selection. The original equal-height cylinder
chain, general NURBS surfaces and editor publication remain unfinished.

Verification for automatic coplanar pair interfaces: all eight native programs
passed after the final endpoint preflight changes (coplanar overlay/interfaces,
closed analytic Boolean, Conic, intersection graph, face regions, intersections,
quadric and face selection). Ten background Blender checks passed against the
final rebuild at `/home/molotovgirl/Desktop/build_linux/bin/blender`. Whitespace
checks passed, including the untracked source files changed in this stage.
Whole-body coincidence/ownership integration and the original cylinder-chain
case remain unfinished. Nothing pushed.

## Coordinate-level native border interfaces and common-edge reconciliation

`build_intersection_graph` now combines overlapping reports only when they reuse
the SAME original native source edge. All original-parameter endpoint events
first enter the one global source-edge partition. Each resulting native fragment
is published once; contributing face incidences are combined by face ID. Shared
faces must agree on boundary role, native traversal and parameter-curve geometry.
The stricter verified map tolerance is retained. Independent coincident supports
or separate native edge copies are never merged by coordinate proximity.

`IntersectionGraphResult::cut_sources` records each raw input cut's published
fragment keys, including many-to-one and one-to-many cases. These are transient
construction labels, independent of Model storage. Later graph partitions retain
their existing local `fragments` transaction instead of copying stale ancestry.
Ordinary interior/seam occurrence behavior is preserved. Reused face incidences
sort by native face ID; native allocation is independent of report order.
Duplicate reports can add ancestry even at the exact published-fragment quota.
Conflicting later incidences fail without changing input data or publishing a
partial graph. Existing event/attachment/incidence/fragment work caps still apply.

Plane/Cylinder mapping can now reuse an original Conic border when the Plane is
an exact axial coordinate level of the Cylinder. The Plane's exact original
coefficients must annihilate both radial directions and have a nonzero axial
slope. All original curved-face maps must be Lines within the supplied regular
chart. Exact original-coefficient signs at their endpoints prove that the whole
bounded UV polygon lies on one side of the level. Every vertex on the level must
belong to an explicitly retained level edge; isolated point contacts are not
silently discarded. Original Conic radial axes and height expressions must agree
exactly with the Cylinder support, beyond merely satisfying a distance tolerance.

The same proof handles Sphere equators (latitude zero), with a regular chart
excluding poles. Other Sphere latitudes, oblique sections, unsupported UV curves,
rotated/reparameterized border frames and unresolved contacts keep their prior
supported discovery route or fail safely. This is surface-coordinate mathematics,
not cylinder-object, cylinder-chain or scene-pattern recognition.

A real coplanar native neighbor supplies complete clipping for each proved level
edge. Existing coplanar discovery is reused, and only intervals of the queried
curved face's own level edges are retained. The full native cap is never fabricated
or appended. Existing neighboring faces, traversal and charts accompany those
intervals, and the shared graph combines reports from cap/cap and cap/wall pairs.
No planar neighbor is invented if one is absent. Temporary clipping work counts
even when some of its cuts are discarded: retained raw events/cuts have aggregate
caps; trim and proof visits share fitting work; adjacency/crossing work shares
junction work and the aggregate 262144 border-pair cap.

Whole-operand conservative bounds now run when EITHER operand has curved faces.
Source trims/maps and connectedness are validated before an AABB exclusion can
skip a detailed pair query. This permits separated planar/curved and planar/planar
faces in a mixed body pair to be excluded even when their infinite supports or
remote border extensions coincide. Border/surface bounds and outward padding
retain the prior conservative construction and numerical assumptions.

Regression coverage includes overlapping source subtrims with different face
sets, descending traversal, report reordering, stricter map tolerance, raw ancestry,
exact fragment quotas, conflicting ownership/charts, original source persistence
and resource limits. A complete box/round-solid pair with flush tops now discovers
two shared original cap edges from four reports, reconstructs seven box faces and
four round-solid faces, and preserves one closed shell per operand in either
operand order. A regular Sphere equator query reuses its original mapped native
half edge. Near Plane/support perturbations, missing planar neighbors and limited
queries are rejected.

Final Boolean publication for shared cap area is STILL unfinished. Whole-body
classification deliberately rejects a boundary-valued shared-area witness until
matching source face regions and their oriented ownership are proved. The new
box/round test retains that rejection. General NURBS surface storage, broader
coincidence and common-root provenance, editor dispatch and the original equal-
height cylinder-chain case remain unfinished. No mesh conversion or OCCT was added.

Optional coordinate-level proof attempts also retain their fitting-visit cost
when applicability fails and the regular section returns empty. The aggregate
quota regression accepts eight visits for two empty queries and rejects seven.

Verification: eight native programs passed against the final build. The closed
analytic program (including the new aggregate optional-proof quota regression)
ran separately; the other seven programs passed together under CTest: coplanar,
Conic, intersection graph, face regions, intersections, quadric and face selection.
Ten background Blender checks passed. Blender and the Boolean replay utility were
rebuilt at `/home/molotovgirl/Desktop/build_linux/bin`; changed source and diff
whitespace checks passed. Shared-area Boolean ownership, the original cylinder
chain, general NURBS surfaces and editor dispatch remain unfinished. Nothing pushed.

## Shared planar area ownership in the complete Boolean pipeline

The complete automatic Boolean now resolves supported shared PLANAR regions
before classifying the remaining regions against the opposite body. Supplied
graphs retain their independent whole-region clearance contract: they cannot
claim completeness or enter this shared-region ownership path.

The private matcher runs after all reconstructed trims/maps are checked and
connected. It compares complete native edge cycles, including coedge direction,
outer-loop identity and every hole. Cyclic starting positions and hole order do
not affect identity. Reversing a loop retains its canonical key and changes its
recorded sense. Repeated edges, repeated ownership or ambiguous same-operand
regions fail. Independent edge copies are not merged by equal coordinates.

Matched faces need exact original-coefficient Plane coincidence and complete
native curve incidence on their own Planes. Line/Conic/Cubic coefficients,
rational-quadratic poles and native B-spline control poles provide that proof.
Any stored UV map must equal the canonical native Plane projection, including
spline degree, knots, poles and weights. Arithmetic/projection uncertainty or
different stored maps leave a region unmatched; boundary-valued witnesses then
remain an explicit failure. This uses existing native map/numerical contracts;
it does not certify arbitrary geometry embedding or general curved coincidence.

Relative traversal of outer and hole cycles must agree consistently. Physical
face sense includes Face::orientation, so an equivalent loop/flag reversal
preserves ownership. Shared regions receive explicit keep/discard decisions:

| Shared boundary senses | Union / Intersection | First minus second |
| --- | --- | --- |
| Same | Keep one source, chosen by lower original source-face ID | Discard both |
| Opposite | Discard both | Keep the first operand's region |

These rules assume valid, correctly oriented embedded input solid boundaries,
as does the existing Boolean pipeline. Shared regions are not assigned invented
Inside/Outside states. Unmatched regions still need resolved full-body membership
under the complete discovery guarantee. Selection combines ordinary and shared
decisions before its one logical-group rebasing pass; public ordinary selection
continues to reject Boundary/Unresolved membership. Closed assembly and pruning
remain mandatory. Failures return no partial Boolean result or source changes.

AnalyticGraphBooleanOptions::max_shared_region_visits bounds native-cycle,
coefficient and canonical-map proof work (1..16777216, default 1048576). Existing
source face/pair/region and classification policies still apply to both operands;
known shared regions do not bypass those policies.

The flush-top box/round-solid fixture now completes Union, Intersection and
Subtract in both operand orders. Box minus round produces a closed pocket;
round minus its enclosing box intentionally produces an empty model. A second
fixture places the round solid above the box, touching across oppositely facing
caps: Union removes the internal cap, Intersection is empty, and each subtraction
retains the first operand's boundary. Native shell counts, persistence and 825
independent analytic point classifications check these shared-area cases; the
previous 432 overlapping-Cylinder checks remain. An equivalent source loop/flag
reversal retains correct closure and ownership.

Focused checks cover different Plane frames, cyclic loop starts, two holes in
different orders, missing holes, equal geometry with independent edge IDs,
nearby Planes, altered UV maps, native B-spline projection payloads, physical
orientation combinations, proof exhaustion and logical group rebasing across
ordinary/shared selection. The source data remains immutable. No native Model
storage/schema, Blender object type or editor dispatch was changed.

The original equal-height cylinder-chain case still has unresolved discovery /
common-root / broader coincidence work. General stored NURBS surfaces, nonplanar
shared-region ownership and editor dispatch remain unfinished. The new positive
results concern the supported internal solver, not a completed general editor
Boolean tool. No OCCT or mesh conversion was introduced.

Verification for shared planar ownership: all eight native programs passed on
the final build (closed analytic Boolean, coplanar/ownership, intersection graph,
face regions, Conic, intersections, quadric and face selection). Ten background
Blender checks passed. Blender and the Boolean replay utility were rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin`; source/diff whitespace checks passed.
The original cylinder chain, general NURBS surfaces, broader curved coincidence
and editor dispatch remain unfinished. Nothing pushed.
