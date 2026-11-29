# Shared native intersection graph

`reconcile_intersection_events` turns already resolved intersection events into
shared native vertices and boundary-edge subdivisions. Event IDs are external
provenance keys. Exact source edge/parameter matches and already shared native
vertex identities reconcile those keys, retaining every event-to-vertex mapping.
Multiple existing endpoint identities explicitly joined by an event use the
lowest native identity, with all incident edge references remapped atomically.
Aliases are returned for downstream ancestry and selection transfer.

There is no positional proximity weld or averaging. Nearby events, including
unattached events at identical coordinates, remain separate unless an explicit
source attachment or native identity connects them. Curve supports and original
parameters are retained. Paired seam endpoint parameters remain distinct
attachments even when they refer to the same native vertex. A reconciliation
that would collapse a nonclosed source edge fails.

Positions and attachments must agree within an explicit caller tolerance. The
result must also pass the current native endpoint validation, which can be
stricter. This stage does not move curves to accommodate approximate roots or
introduce a new per-vertex tolerance model. That limitation remains relevant to
future numerical intersection publication.

## Native cut curves and incident face maps

`build_intersection_graph` adds already resolved native cut curves to the event
graph. Each becomes one native edge using the common graph endpoint identities.
At least two distinct incident source faces and verified per-occurrence UV maps
are required. The whole-interval correspondence checker validates each map.
Curve kinds, supports, original trim parameters, reversals and distinct seam maps
are preserved. Closed interior branches retain a genuine closed native interval.

Returned cut incidences are construction data, not newly split face loops. The
intermediate Model includes remapped source boundaries and wire cut edges; it is
not a Boolean result body. Incidence/provenance records are returned separately
and are not implicitly serialized as part of the source Model. They must feed
face arrangements and rebuilt coedges before operation publication.

Cuts must already be mutually partitioned, reconciled against existing overlaps
and classified against source face trimming regions. This API checks support/UV
correspondence and topology data, not those geometric completeness preconditions.
Diagnostic partial search traces cannot be treated as resolved native cut curves.
No automatic root discovery, branch-completeness certificate, tangency handling,
coincident-region classification or periodic chart stitching is implied.

## Production integration and transactions

The existing face/plane splitter now solves each unique boundary edge once,
reconciles its events through the shared graph, and uses the resulting native
pieces for every occurrence. This replaces its separate per-occurrence pave and
vertex-allocation path. Tangency-only contact restores the original face trim
when no material split occurs. The API continues to return only that face's
pieces, so unrelated source faces are absent from its construction snapshot.

All graph construction is immutable and atomic: invalid later events or cut
curves return no partial model. Event, attachment, incidence, curve and identity
budgets are bounded. Only explicit graph identity joins events; no primitive
recognition or cylinder-chain dispatch was introduced.

## Checks

`solid_intersection_graph_test` checks shared crossings, transitive event aliases,
explicit endpoint reconciliation, deterministic allocation under reordered input,
nearby distinct events, all five native curve kinds, descending trims, periodic
endpoint occurrences, adjacent face/UV preservation and source persistence.
Perpendicular planar faces check native line, cubic, rational quadratic and
B-spline cut edges with independent incident maps and shared boundary vertices.
A plane/sphere pair checks a closed native conic branch. Missing data, bad
positions/domains/maps, insufficient incidences, duplicate keys, late failure,
work limits and identity overflow are rejected without source changes.
Existing face/plane and body-plane checks exercise the production integration.

General intersection discovery/completeness, fitted cut-curve bounds, raw face
arrangement classification, periodic stitching, shell reconstruction, stored
NURBS surfaces and the complete curved Boolean operator remain unfinished.

Verification: all 23 native Solid test programs and nine Blender Boolean host
checks passed after rebuilding Blender, the replay utility and all native test
executables in `/home/molotovgirl/Desktop/build_linux`. General curved Boolean
publication and the previously reported union chain remain unfinished.

## Subdivide cut records at resolved crossings

`partition_intersection_graph` connects already-resolved event attachments to
the native edge partitioner and propagates each replacement edge into every cut
incidence. Original spatial curves, trim parameters, per-face maps and traversal
flags are preserved. Original face boundaries and holes update through the same
reconciliation transaction. No sampled geometry or proximity weld is introduced.

Event attachments refer to CURRENT model edge IDs. Event IDs are local to this
new transaction; returned vertices, aliases and partitions describe this operation
only. Earlier transaction histories are not copied. Returned cut IDs are fresh
local keys in sorted input-cut order, with `fragments` linking each key to its
input cut identity. The source graph remains unchanged. Input/output cut and
incidence budgets, complete source/map validation and event-reconciliation limits
apply; any later error returns no partial graph. Border-only attachments are
allowed, while unattached events fail.

The graph builder creates a transient wire graph before region construction.
Known mutual cut crossings can now be supplied to this partition step before
calling `split_intersection_faces`. The caller still must discover all crossings,
resolve overlaps/tangencies, trim to material and establish completeness. This
function deliberately does not infer intersection points.

Tests subdivide native line/cubic/rational-quadratic/B-spline cuts and verify
shared face records, preserved curve/map identity and successful reconstruction.
A perpendicular-cut fixture on two coincident planar face occurrences provides
one interior crossing event attached to both cut edges. It yields one common
junction vertex, four cut fragments and four native quadrants per occurrence,
with save/reload coverage. The coincident face occurrences are a construction
fixture, not a claim of Boolean coincidence resolution. Fragment cap failure
publishes no model and leaves the source graph unchanged.

Verification for cut-fragment propagation: rebuilt Blender and the native
intersection-graph, face-region, edge-partition and spline-plane test targets.
All four targeted CTest programs passed (33.67 seconds), including cut/attachment
input-order invariance. All nine Blender host checks passed (0.935 seconds for
the Python suite). `git diff --check` passed. The build remains at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. These checks do not establish
automatic crossing discovery or complete curved Boolean coverage.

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
