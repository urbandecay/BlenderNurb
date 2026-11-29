# Native boundary interface collection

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
