# Bounded planar face-pair cuts

`intersect_planar_faces` connects two accepted planar source-face sections to
native cut proposals. Both faces may have native spline borders and holes.
Native face IDs canonicalize operand order before solving. The source is
immutable; original border curve parameters and endpoint attachments survive.

Both sections use the opposing support plane. Their events/intervals are ordered
on one common analytic line. A sweep retains only intervals in both source-face
material regions, including the effects of each outer boundary and each hole.
Only endpoint events used by retained cuts are returned. Existing shared native
vertex IDs canonicalize endpoint identity, retaining original attachments; close
positions with different/unestablished identities are not welded. Ambiguous
ordering, unidentified coincident endpoints, tangencies and border overlaps
remain unresolved. All numerical/source-trim assumptions in PLANAR_SECTIONS.md
apply; this is not an exact-arithmetic topology certificate.

Each returned native line interval has two checked planar parameter maps, in
canonical face-ID order. If the common line does not reach a retained endpoint
exactly, the cut can use the two endpoint positions as its origin and end at
parameters zero and one. This requires an exactly represented displacement and
proof that both endpoints lie on both original planes. Both maps use the
parameterization of the returned cut.
The incidence direction field is forward parameter traversal; later region
construction selects oriented boundary occurrences. These proposals can enter
`build_intersection_graph`, producing one native edge shared by the two incident
faces. This does not itself split source faces, classify opposite-body material
or construct a Boolean body. In particular, pair cuts can end inside an incident
face: cuts from other opposing faces must complete that face's construction graph.
Crossings/overlaps between cuts from other face pairs must still be reconciled.
Event/cut keys are local to this pair; a batch caller must remap those keys and
reconcile shared endpoint identities before aggregating multiple pair results.

`intersect_planar_face_pairs` now performs that bookkeeping for a caller-supplied
list of already-selected pairs. It sorts pairs by native face IDs, rejects
duplicates, gives each returned event and cut a unique batch ID, and shares the
spline-work, event and output-cut budgets across the batch. Reordering the input
list therefore produces the same graph identities. Native edge/vertex
attachments are preserved so the existing graph builder can join roots that
really share source topology. The collector deliberately does not choose which
faces should be paired, detect two cuts that cross or overlap in their middles,
or prove that the list covers the whole solid intersection. If any pair is
ambiguous, the batch publishes no partial results.

Review correction: aggregate event/cut limits apply to retained output, while
temporary border discovery retains the per-pair event cap. An exactly full
output can therefore still accept a later empty pair. Regressions now exercise
two contributing disjoint pairs with independently expected intervals, globally
unique graph keys, input reversal, save/reload and unchanged source data. They
also check later unresolved pairs and exhausted shared spline/output budgets
return no earlier output; ten retained events followed by an empty pair succeed,
while a sixth contributing pair exceeding that event cap fails atomically.

Spline visits/coefficient updates and event counts share explicit pair caps;
unique-edge caps apply per section. Each section accepts at most 4096 candidate
intervals, and the output has an explicit cut cap no greater than 4096. Source
validation/preparation retains separate costs. Boundary queries now accept zero
remaining spline budgets when all queried edges are analytic: the next actual
spline edge returns Limit before doing spline work. Positive world distance
tolerance is required for paired parameter-map validation. Any later failure
returns no earlier events or cuts, retaining diagnostic spline counters.

Tests extend `solid_spline_plane_test`: a spline-border face with a hole meets a
bounded opposing face with another hole. Four independently expected world
intervals remain after clipping against both. Both maps pass whole-interval
checks. The resulting paired cuts enter the shared native graph, preserve native
save/reload and leave source storage unchanged. Reversing operands produces the
same encoded graph. A two-pair batch (one intersecting, one disjoint) gives every
event/cut a unique ID and produces the same native graph when its input list is
reordered; duplicate pairs are rejected. Disjoint bounded regions return no cut,
unidentified matching endpoints remain unresolved, later cut-limit failures
return no partial graph inputs, and an analytic second face can run after all
spline work is consumed.

This is internal kernel work. The general curved Boolean operator, stored general
NURBS face surfaces and the motivating repeated cylinder union remain unfinished.

Verification (2026-11-11): rebuilt Blender, replay and all 26 native test targets
in the existing build_linux directory. All 26 native CTest programs passed
(126.66 seconds), along with nine Blender host checks (0.924 seconds for the Python
suite). `git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. These checks do not establish
general curved/NURBS Boolean coverage or interactive modeling performance.

Batch review verification: rebuilt `solid_spline_plane_test` and
`solid_intersection_graph_test`; both targeted CTest programs passed (0.72
seconds), including the contributing-pair, exact-cap and atomic-failure cases
above. These are the checks rerun after the output-cap correction; the 26-test
result above predates that correction.
Blender was rebuilt in the same `build_linux` directory; all nine Blender host
checks passed again (0.953 seconds for the Python suite). `git diff --check`
passed. Existing `boolean_face.cc` range-loop copy warnings remain unrelated to
this review.


## Exhaustive selection across operand face groups

`intersect_planar_face_groups` accepts two disjoint, duplicate-free native face-ID
groups and enumerates every cross-group pair. Each group is nonempty and limited
to 4096 entries; the Cartesian product must fit `max_pairs` (1..4096) before any
discovery starts. Product limits use division before multiplication. Native source,
face identities and planar support kinds are checked before enumeration. Unknown,
zero, repeated or shared IDs are invalid; unsupported curved faces are unresolved
and never omitted. Bodies elsewhere in the kernel are represented by face lists,
but this entry point does not certify closure or that supplied lists cover a body.

The enumerated pairs use the existing deterministic batch collector. Input group
ordering and operand reversal therefore preserve pair/cut/event ordering, native
border parameters and shared spline/output budgets. `PlanarFacePairBatch` now
reports `compared_pairs`, incremented before querying each selected pair and
retained on failure. A product-cap failure reports zero comparisons. Later
ambiguous pairs or exhausted cut/event/spline budgets return no partial geometry.
The initial selector does not cull pairs by sampled or approximate bounds; every
supplied cross pair is considered. Existing per-pair source validation is retained,
so this is a bounded baseline rather than a broad-phase performance optimization.

Regressions compare a one-by-three group (including a final empty pair at exact
pair and output caps) with an independently specified pair list and its native
encoded graph. Operand reversal produces the same result. A two-by-two fixture
checks all four selected pairs and six cuts against manual enumeration. Its two
coincident source occurrences test enumeration only, not coincident-face Boolean
handling. Other checks cover pre-discovery pair caps, late unresolved/output/work
failures, invalid group IDs, native persistence and immutable source geometry.
This is cut collection; shared graph reconstruction, opposite-body membership,
final closed-shell assembly and general curved Boolean dispatch remain separate.

Face-group verification: rebuilt Blender plus the intersection-graph, face-region,
spline-plane and edge-partition native targets in build_linux. All four targeted
CTest programs passed (32.64 seconds), including the independent enumeration,
exact caps, atomic late failures, persistence and input-preservation regressions.
All nine Blender host checks passed (0.906 seconds for the Python suite).
`git diff --check` passed. Only existing boolean_face.cc coedge-copy warnings
were reported. Blender remains `/home/molotovgirl/Desktop/build_linux/bin/blender`.
The general editor Boolean and repeated-cylinder union remain unfinished.

## Exact representable planar lines and border parameters

Plane/plane intersection now first attempts a coordinate-anchored native Line
using original plane frames. A dominant direction coordinate is one and the
matching origin coordinate is zero. Long-double estimates construct a candidate;
bounded expansion predicates on the ORIGINAL coefficients verify exact plane
incidence at t=0 and t=1 on BOTH supports. Since the expression is affine in t,
this certifies the complete line. The line is not required to have unit speed.
If coefficients are nonfinite or exact incidence cannot be established, the
existing normalized numerical construction remains available under its original
separation/angle policy. No rounded candidate acquires an exact certificate.

Line/plane border roots similarly try an estimate from exact offset/slope
expansions and accept it only when substitution into the original equation is
exactly zero. Existing near-parallel decisions, trim bounds and numerical fallback
remain in effect. This preserves representable boundary parameters that previously
picked up normalization error. It does not represent arbitrary rational roots or
provide general exact-coordinate storage.

Tests cover an oblique pair whose normalized normals lose incidence, operand
reversal, a support intersection at x=1/3 requiring the numerical fallback, and a
representable border root t=0.4375. In the existing overlapping-tetrahedron test,
the opt-in whole-face halfspace classifier now resolves eleven of twelve pieces
(four Inside, seven Outside). One wrapping face with a hole remains Unresolved:
its interior crosses opposing infinite support planes outside the bounded faces,
so the sufficient halfspace proof cannot decide it. This is not a complete
intersecting Boolean, and the editor dispatch and curved-chain case remain open.

Compatibility scope: both exact preferences are explicit intersector call options
(`prefer_exact_planar`, false by default). The native planar section/boundary
pipeline opts in. Established intersector callers keep their prior construction
and root parameterization. A broader native regression exposed an existing
multi-plane curved Boolean loop-closure dependency on that prior representation;
therefore the preference is not enabled globally.

Verification after compatibility scoping: rebuilt Blender and the intersection,
intersection-graph, face-selection, face-region, classification and native Boolean
test programs. All six CTest programs passed (40.17 seconds total), including the
multi-plane curved Boolean regression. All nine Blender host checks passed
(0.993 seconds for the Python suite). `git diff --check` passed. Blender is built
at `/home/molotovgirl/Desktop/build_linux/bin/blender`; nothing was pushed.


## Unified supplied analytic pair collection

`build_analytic_graph_batch` accepts Plane/Plane, Plane/Sphere and Plane/Cylinder
pairs together, including generator Lines. It normalizes Plane-first order
(and native ID order for Plane/Plane), carrying each chart with its face.
Reversed duplicates are rejected before discovery. Every supported pair runs
against the same immutable source, and one final `build_intersection_graph`
transaction reconciles original boundary attachments across all pairs.

The shared collector retains bounded raw event/cut and curved fitting budgets.
Plane/Plane pairs use the existing native planar section/projection path, with
the per-pair interval cap applied to their finite cuts; they consume no curved
fitting work. The existing per-pair boundary/spline discovery limits remain
per-pair. A later invalid, unresolved or limited pair returns no earlier graph.
An all-empty result preserves the input model. Curved/curved pairs are rejected.

This is explicit supplied-pair collection. It does not discover complete
operand pair coverage, reconcile mutual cut junctions, prove shared cross-scope
identities, reconstruct complete operands, assemble Booleans or wire the curved
path into the editor. Separate incident faces with unfinished slits still need
the other relevant cuts and matching endpoint identities.

Verification: expanded quadric checks passed for one shared batch containing a
Plane/Plane Line, Plane/Cylinder Conic and axial generator Line, with all paired
maps independently verified. Request and operand reversal produce identical
native allocation. Reversed duplicates, aggregate cut overflow, missing faces
and unsupported curved pairs reject atomically. The planar cut reconstructs
two native face regions. Mixed Sphere/Cylinder collection matches the existing
typed pipeline byte for byte; persistence, all-empty input preservation and
source immutability pass. Face-region and intersection-graph CTests passed in
1.26 s, and ten background Blender checks passed in 1.191 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
The cylinder-chain host case still expects unsupported operation. Nothing pushed.
