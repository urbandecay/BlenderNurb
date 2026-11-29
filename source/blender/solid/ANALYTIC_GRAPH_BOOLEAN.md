# Boolean assembly from supplied analytic cuts

`boolean_analytic_cut_graph` connects complete operand reconstruction to analytic
whole-region classification, face selection and closed native shell assembly.
It accepts one immutable boundary-partitioned graph model and two complete,
nonempty disjoint face-ID groups with their original regular curved charts.
Valid embedded input solids and the existing native numerical contracts are
assumed. It is an internal API; no editor routing is changed.

The coordinator always enables closed operand checks in
`prepare_analytic_operand_regions`. All affected source faces contribute every
replacement piece, untouched faces contribute themselves, and each piece retains
its source chart. Candidate lists exclude replaced originals. Reconstruction
must preserve operand closure and shell component counts. Source originals stay
in the intermediate model until selection.

Both complete reconstructed operands are classified against every opposing
boundary using `classify_separated_analytic_regions`. Supported open-interior
contact proofs are always enabled, since cut pieces can meet along their borders.
Those proofs do not resolve arbitrary coincidence or curved contact. Only
Inside/Outside states are accepted. Unresolved membership is rejected; point
witnesses alone never establish a whole-face decision. Reconstruction and
classification distance policies must match. Existing crossing/region quotas
apply, and classification limits apply separately per operand pass. Combined
output candidate faces must fit the classifier's 4096-face preparation limit,
even if the underlying reconstruction stage allows a larger face list.

Resolved states feed Union, Intersect or Subtract selection. Retained second
operand faces reverse orientation for subtraction. Native assembly requires
closed incidence/orientation/vertex fans, then prunes unused geometry and
replaced/discarded originals. An empty set-operation result is intentional.
Any earlier or later error returns no model and leaves the input unchanged.

The caller still supplies the intersection graph. This API does not discover
missing surface branches. Its whole-open-region tests must independently exclude
every opposing boundary before publication, so an incomplete graph is not a
license to infer membership from witnesses. General curved candidates meeting
cut planes, Cylinder/Cylinder support intersections, coincident ownership,
periodic chart stitching and embedding/cavity proofs remain pending. Straight
planar nonconvex contact intervals now resolve when all crossings and interval
witnesses are exactly representable and boundary identity is established.
Unrepresentable roots, coincidence and unjoined contact identities remain
Unresolved. This does not complete the user's overlapping-cylinder chain.

Checks cover all three operations with a small box entering one side of a larger
box, while the first operand also contains a separate native spherical-band
shell. The supported cut leaves a planar face with a hole. The planar result's
known analytic volumes are checked for all three operations. Material queries verify first-only, overlap,
second-only and curved-shell regions; the spherical shell is retained or
excluded according to the operation. Native curved face/support/edge/map
identities are preserved where retained, discarded geometry is pruned, and
results survive storage round trips. Removing all cuts from overlapping operands
fails rather than publishing a witness-based answer. Missing closed faces,
classification quota exhaustion and distance mismatch also fail atomically.
Uncut nested/disjoint curved operands agree byte-for-byte with the existing
strictly separated analytic Boolean on the tested fixtures, including empty
intersection and a subtraction cavity.

Verification: the expanded, rebuilt face-selection program passed, including the
unjoined identical-edge regression. Rebuilt face-region and Boolean programs
passed two CTests in 1.56 s. Ten background Blender editing/save/reload checks
passed in 1.916 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
No editor routing or stored schema changed; the cylinder-chain host test still
expects unsupported-operation failure. Nothing pushed.

The overlapping-box fixture with two L-shaped pieces now passes all three
operations with known volumes, including common axis permutation and affine
shear checks. The complete finite-contact partition, rather than a one-sided
support-plane test, establishes those open material decisions.

Finite-contact verification: expanded face-selection program passed, including
all three L-shaped operations and affine variants. Two native regression CTests
passed in 1.35 s and ten Blender checks in 1.127 s. Rebuilt Blender remains at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; no editor dispatch added.


## Automatic complete face-pair collection

`build_analytic_operand_graph` enumerates the complete cross-product of two
disjoint, nonempty source face groups, sharing the existing collection pair,
raw-event, cut and fitting budgets. It supports Plane/Plane and Plane/Sphere or
Cylinder pairs. If both groups contain curved faces, their curved/curved pairs
are unsupported and the operation fails before collection. No unsupported pair
is omitted. This establishes pair enumeration coverage under the existing
per-pair native section contracts, not a new general intersection certificate.

Original regular charts remain required for curved faces. Missing Plane charts
are inferred by projecting complete native trim curves and bounding their finite
intervals, including holes. A small outward chart margin only bounds mapping;
it creates no geometry incidence or point identity. At most 1048576 Plane border
occurrences are processed. Nonfinite/unbounded chart construction fails; too
small explicit charts retain the existing mapping failure. Pure Plane groups
need no inferred chart because their native pair path uses direct projection.

`boolean_analytic_face_groups` connects automatic pair discovery to the existing
closed operand reconstruction, whole-region classification, face selection and
pruned native shell assembly. Collection/reconstruction distances must match.
Existing stage checks still reject unresolved slits, contacts, topology or
membership. Both functions are internal; no editor dispatch, curved/curved
solver, stored general NURBS surface or mesh conversion is introduced.

Verification: expanded quadric checks passed. Automatic Plane/Sphere discovery
with a derived Plane chart matches the existing supplied-pair native graph; an
additional separated Plane and reversed operand order preserve allocation. Pair
budget overflow, duplicate/shared face ownership, missing curved charts and
unsupported curved/curved pairs reject. Face-selection tests confirm that the
automatic planar cross-product reproduces the prior complete graph and the new
group Boolean entry assembles one closed box-union shell with expected volume
16 - 1.5*1.75*1.5. Mismatched stage tolerances reject. The full face-selection
CTest passed in 164.87 s; related face-region/graph CTests passed in 1.42 s and
ten background Blender checks passed in 1.299 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
General curved Boolean coverage, Cylinder/Cylinder discovery, stored NURBS
surfaces and editor integration remain unfinished. The cylinder-chain host case
still expects unsupported operation. Nothing pushed.


## Checked exclusion before curved/curved discovery

When BOTH operand groups contain curved faces, automatic collection now verifies
the complete simple connected trim regions and original maps in one bounded
preparation batch. Plane bounds cover complete native spatial borders; curved
bounds cover the entire surface image of the rectangle containing every UV
border, including holes and interior bulges. Domain containment, finite bounds
and original map tolerances are checked. Bounds are padded by the larger world/
map tolerance and rounded outward. Source geometry is never replaced by the
temporary preparation result.

A strict bound gap excludes a pair before intersection discovery. For an
unexcluded Sphere/Cylinder pair, the original exact support-separation predicate
tries the center-difference axis as a witness; only a proved global support gap
excludes it. The rounded proposal alone establishes nothing. Unproved curved
pairs still fail, and touching/overlap is not solved. These exclusions also allow
disjoint bounded planar caps whose unbounded planes happen to coincide.

All original cross-pairs, including excluded ones, count toward the pair cap.
Border preparation is bounded and uses the collection fitting visit policy.
Collection policies are validated before an all-excluded result can return the
unchanged source graph. Missing maps, invalid charts or unresolved source trims
cannot bypass validation through a bounding exclusion. This supersedes the
blanket rejection of two curved operand groups described above.

Verification: all four native programs passed. Automatic collection proves all
face pairs separated for two closed curved bands, returns an unchanged no-cut
graph in either operand order, and the complete group Boolean union matches the
existing separated native result byte for byte. Missing curved maps and invalid
work policies still reject even when every pair would be excluded. A diagonal
Sphere pair with overlapping complete-face boxes succeeds through the exact
support gap; tangent Sphere supports remain unresolved. The full face-selection
CTest passed in 165.94 s; related face-region/graph CTests passed in 1.42 s and
ten background Blender checks passed in 1.399 s. The expanded quadric program
also passed, retaining unsupported overlapping-pair rejection. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
Intersecting curved supports, general NURBS, full curved Boolean coverage and
editor integration remain unfinished. The cylinder-chain host case still
expects unsupported operation. Nothing pushed.


Matching-frame parallel Cylinder pairs that cannot be excluded now enter the
bounded Cylinder section and paired-map graph path. Automatic collection no
longer rejects every unexcluded Cylinder pair up front. Other unresolved or
unsupported curved pairs still fail. Tests verify automatic/supplied allocation
agreement and per-face native reconstruction; complete solid cut coverage and
editor publication remain separate. See CYLINDER_SECTIONS.md for scope/results.

## Complete automatic discovery through closed Boolean assembly

The inside/outside blocker was an orchestration gap. Automatic operand collection
already resolves every opposing source-face pair or proves it separated, rejects
unsupported/uncertain branches, and builds their complete finite cuts. Closed
operand reconstruction then partitions those cuts into connected native regions.
The supplied-graph classifier did not retain that guarantee and tried to establish
boundary clearance independently for every rebuilt face. In particular, L-shaped
Cylinder regions straddle the other unbounded Cylinder below its finite cap, while
their real finite intersections are already shared native borders. Conservative
box/halfspace clearance correctly remained unresolved for that supplied-graph path.

boolean_analytic_face_groups now uses a private complete-discovery path, directly
and synchronously after its own successful automatic collection. It still requires
closed input and rebuilt operands. An additional coverage check requires every
retained cut fragment to occur as two opposite native border uses on the rebuilt
pieces of EACH original incident face, with one owner per operand. Missing,
retired, singly used or inconsistent cuts cannot authorize classification.

Under the existing numerical discovery and valid embedded-solid contracts, this
complete cut coverage establishes that no opposing boundary crosses a connected
region's open interior. A checked interior witness can therefore determine its
uniform Inside/Outside value. Witness preparation validates each connected trim
and preserves original supports/charts; body queries use the complete closed
opposing operand. Boundary/Uncertain witnesses fail instead of receiving an
invented side. Selection and native closed-shell assembly/pruning still run for
every operation, including intentional empty results.

The coverage choice is a private implementation enum. It is not a public option,
stored graph flag or persisted shape property. boolean_analytic_cut_graph always
uses the independent whole-region clearance path for caller-supplied graphs;
missing/altered/stale graphs cannot acquire the automatic guarantee. A shared
internal analytic_classification_policy.hh validator keeps all policy validation
identical between paths. Connected-region/witness budgets, pair quotas, numerical
policies, source validation and closure checks remain enforced. Optional box
clearance can be disabled after successful complete discovery without losing its
separate constructive coverage guarantee.

The closed analytic regression now completes Union, Intersect and Subtract on
the two overlapping closed Cylinder operands, in BOTH operand orders. Each result
is one closed native shell: 8 Union faces, 6 Intersect faces, and 7 Subtract faces.
Seventy-two points per operation/order (432 total) match independent analytic
Cylinder set-membership equations. Native Line/Conic curves, save/reload and
immutable input data are retained. This is the first end-to-end intersecting
curved-solid Boolean fixture in this internal automatic pipeline.

Negative regressions retain failure for incomplete pair discovery, disabled
curved-border discovery, open operands, classification pair/witness-work limits,
invalid policy, supplied graphs with omitted cuts or altered maps, and coincident
caps lacking overlap ownership. The earlier coefficient/provenance/root-identity
and border-orientation regressions still run in the same program. These checks
establish the tested workflow, not general curved-surface Boolean completeness.

The original equal-height cylinder-chain case still needs coincident face/region
ownership; equal-height overlapping caps deliberately remain unresolved. Broader
curved/curved surface families, native general NURBS surface storage, broader
intersection root identity and Blender editor dispatch remain unfinished. The
strict supplied-graph classifier also retains its current curved contact limits.
The automatic entry point must be used to exercise complete-discovery membership.

Verification: seven native test programs and ten background Blender checks passed.
The end-to-end curved Boolean regression was confirmed failing against the
preceding implementation. All six operation/order combinations now pass closed
assembly and 432 independent analytic membership checks, along with the negative
coverage/policy/coincidence tests. The supplied-graph whole-region and larger
quadric/face-selection regressions still pass. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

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

## Reusing existing source-boundary interfaces

`IntersectionCurve::source_edge` now permits an already-resolved interface to
reuse an original native edge, or a finite subtrim of it. The supplied curve must
be the original support with its original immutable spline payload and parameter
range; no support fitting or positional welding occurs. Endpoint events acquire
explicit attachments to that source edge before the single reconciliation
transaction. Additional events may divide the requested trim into multiple cut
records. The first keeps the input intersection key, and additional keys are
allocated above all input keys. Native edge partitions provide source ancestry.

Each face incidence declares `source_boundary`. A boundary incidence must match
exactly one original outer/hole occurrence, including traversal and any stored
parameter chart. An interior incidence must not already occur in that border.
This prevents a periodic but differently wrapped UV map from replacing the
original boundary chart. Repeated/seam occurrences need separate chart handling.
Duplicate cut-edge records still require combined face incidences, rather than
implicit merging. These roles are transient graph data, not a storage-schema
change.

Graph partition preserves the role and updates every original neighboring face.
Face reconstruction includes a boundary incidence once through the original
loop; it adds only interior incidences to the divider graph. Closed operand
reconstruction and the automatic Boolean coverage guard count one occurrence
per source-boundary face and two opposite occurrences per interior face. Each
operand must still contribute exactly two uses of the interface edge. A common
case has three incident faces: one opposing cap interior, plus the original cap
and its neighboring wall. Both original and reconstructed operands must remain
closed with the same shell component count.

Regression coverage includes partial source trims with extra subdivisions,
descending requested traversal, periodic closed-edge endpoints, later graph
partitions, native persistence, source immutability, invalid roles/supports/maps,
missing neighbors and event limits. A manually supplied three-face interface
between nested cylindrical solids with flush tops reconstructs both complete
closed operands, in either operand order, without duplicating source edges or
curves. The larger cap becomes a disk plus an annular region.

Automatic discovery does not yet emit these reused-edge interfaces. Coplanar
raw events, common-root provenance, paired shared-region reconstruction and
whole-solid ownership still need integration. The equal-height cylinder-chain
Boolean and general NURBS surfaces remain unfinished.

Verification for source-boundary interfaces: all eight native programs passed
(intersection graph, closed analytic Boolean, face regions, coplanar overlay,
Conic, intersections, quadric and face selection), including the final ordinary
seam-occurrence compatibility regression. Ten background Blender checks passed
against the final rebuild at `/home/molotovgirl/Desktop/build_linux/bin/blender`.
Whitespace checks passed. Automatic reused-interface discovery and the original
cylinder-chain Boolean remain unfinished. Nothing pushed.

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

## Reused border roots from common support constraints

The automatic collector now reconciles supported multi-attachment event reports
before the one native graph allocation. The evidence is an ORIGINAL transverse
two-Cylinder generator branch plus an exact common Plane, not coordinate proximity.
Original generator coefficients are regenerated and compared; both branches must
remain distinguishable. Every attached original Conic must have the matching
radial coefficients of exactly one incident Cylinder and lie exactly in that
Plane. All source-edge parameters stay inside their original trims and within
checked angular/world reconstruction bounds. Native endpoint identities and
unsupported extra support constraints are not silently absorbed.

Each incident reused cut must retain its original source curve and source-edge
identity. Native source boundary/interior roles, traversal, owning curved and
planar faces, and every event's actual support context are checked. Planar contexts
can have different source IDs but must be exactly coplanar. A candidate with an
unknown edge, mismatched Plane, different generator/Conic coefficients or existing
unproved vertex identity leaves that root group unchanged. All attached source
edges need matching reused boundary endpoint evidence.

The original generator query supplies one canonical parameter estimate per source
edge. Accepted events retain their own event IDs; their numerical point/parameter
estimates are reconciled, and every corresponding reused cut start/end instruction
follows the same original parameter. Otherwise graph construction would reintroduce
the discarded estimate as a second attachment and create tiny artificial fragments.
Stored source supports, vertices and edge trims remain immutable. This is bounded
numerical construction backed by common original support/branch identity, not a
formal exact algebraic-coordinate certificate.

Changes are staged across events and cut instructions. Final interval ordering and
noncollapse checks run before one commit. Work exhaustion leaves both raw arrays
unchanged. Proof work shares the collector's junction budget with the existing
single-attachment identity stage; zero disables this optional proof. Original
single-attachment behavior remains available for its prior supported cases.

The planar Conic crossing stage also gains a bounded full-support fallback when a
finite-trim query cannot resolve an endpoint. A root near one trim endpoint can be
excluded if the OTHER finite trim is proved not to reach it. A contact within both
trims still needs its original shared native identity; nearby independent endpoint
IDs remain unresolved. Both search attempts and final trimming count against the
same work budget. Full-support periodic seam contacts, tangencies and unsupported
conditioning continue to fail explicitly. The cross-scope completeness guard was
retained; eliminating spurious tiny fragments resolves the tested scope conflict.

Equal-height overlapping Cylinders now complete Union, Intersection and Subtract
in both operand orders, producing one closed shell (10 Union faces, 6 Intersection
or Subtract faces with the current regular charts). A previous Boolean result can
also serve as the next operand: the non-tangent three-solid fixture completes all
three operations in both orders (16/6/12 faces, with 6 for reverse subtraction).
Two grids supply 864 additional independent analytic membership checks, alongside
native persistence and immutable-source checks. Tests also cover cut order,
canonical event/cut endpoint agreement, original support perturbations, incorrect
context, changed generator coefficients, disabled/exhausted proofs and atomicity.

The original evenly spaced three-cylinder fixture still encounters an unproved
existing endpoint contact; longer repeated cases can encounter unresolved generator
trim membership. These are mathematical/contact or coverage restrictions, not an
object-count dispatch or hard-coded chain-size limit. No scene-pattern, mesh fallback,
OCCT, general NURBS surface storage or editor dispatch was added.

Verification: all eight native test programs passed after the final common-root
and finite-trim changes, including the equal-height and repeated-Boolean analytic
membership regressions. Ten background Blender checks passed. Blender and the
Boolean replay utility were rebuilt at `/home/molotovgirl/Desktop/build_linux/bin`.
Changed source and diff whitespace checks passed. The unproved endpoint case,
broader repeated-trim coverage, general NURBS surfaces and editor integration
remain unfinished. Nothing pushed.
