# Native selection of classified face regions

`select_boolean_face_regions` in `SOL_boolean.hh` / `boolean_selection.cc`
implements set-operation rules after partitioning and whole-region classification.

- Union retains outside regions from either operand.
- Intersection retains inside regions from either operand.
- First-minus-second retains first/outside and second/inside regions. Retained
  second-operand faces reverse `Face::orientation` to bound the new cavity.

The input `FaceRegionMembership` type is distinct from point classification.
The caller must establish uniform whole-region membership using complete resolved
intersections and explicit original operand ownership. No witness answer is
implicitly promoted to this type, and no completeness proof is invented here.
Boundary/coincident and unresolved regions fail atomically until a separate
coincidence policy is implemented. Unknown operation/operand values, missing or
repeated candidate faces and over-budget inputs fail too. At most 131072 candidates
participate. No primitive-chain recognition is involved.

The result contains only selected candidate faces in input order. It retains
all native source geometry, identities, trim intervals, UV curve pointers and
face metadata. Unused geometry remains in this intermediate Model. Original
noncandidate faces do not enter the selection. Kept/discarded/reversed identity
lists retain construction provenance. Subtraction reverses face orientation
without rewriting curve parameters or reversing its original coedge UV data.
Empty selection is intentional. Source/output `validate_source` checks do not
establish closure or exact set membership; this is not sewing or publication.

`solid_face_selection_test` uses strict containment of independently dimensioned
boxes to supply whole-face memberships without point inference. It checks union,
intersection and a subtraction cavity against known signed volumes, closed and
opposite edge incidences, material membership, retained native UV data, source
immutability and save/reload. Separate disjoint boxes check both-shell union,
first-only subtraction and empty intersection. Later unresolved/coincident labels,
invalid/missing/repeated ownership and identities, invalid operations, empty
requests and work limits exercise atomic failure/empty behavior.

`solid_face_regions_test` additionally uses synthetic whole-region labels to
check selection mechanics for all five native curve kinds on tilted/sheared
planes and for bounded sphere/cylinder faces with holes. These payload/orientation
checks do not assert an opposite-body intersection proof for those fixtures.

This stage is not dispatched from the Boolean operator. Complete general
intersections, uniform region classification, coincidence handling, periodic
charts, stored NURBS face surfaces and general sewing remain unfinished. The
motivating cylinder-chain example is still unsupported.

Verification (2026-11-11): rebuilt Blender/replay and all native targets. All 24
native CTest programs passed (14.30 seconds), along with nine existing Blender
host integration checks. `git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`.

Selection now repairs logical face-group anchors after filtering: a surviving
anchor keeps its ID; if absent, the lowest surviving member becomes the anchor.
This is required to preserve a valid group reference when the former first face
is discarded. Native assembly uses the same helper. Other metadata/IDs remain
unchanged. Closed native assembly and its checks are described in
NATIVE_ASSEMBLY.md; selection alone still does not establish closure.


## Whole planar regions with certified boundary exclusion

`classify_separated_planar_regions` supplies whole-region states only after
conservative bounds exclude contact between a connected planar candidate and
every bounded face of the closed opposite operand. Native curve interval bounds
enclose all outer/hole borders. Bounds are expanded outward by at least the world
tolerance and the maximum stored per-use correspondence tolerance, covering the
checked planar support boundary. Bounded planar material lies within the boundary
coordinate extrema. Each face is independently prepared through the native region
builder; exactly one connected material region and a checked interior witness are
required. Unsupported supports/curves or invalid geometry fail the entire request.

A pair is excluded by disjoint coordinate boxes or an outward long-double interval
plane test: the opposite box stays strictly to one side of the candidate plane,
or the candidate box stays strictly to one side of the opposite plane. The plane
normal is enclosed directly from original frame coefficients. An L1 normal bound
makes the world-distance margin conservative. Finite range failures do not supply
proof. Original curve/map correspondence checks remain the existing numerical
policy, so this is not a formal exact-arithmetic embedding certificate.

After EVERY opposite face is excluded, connectedness establishes uniform material
membership: the verified interior witness seeds a closed-body point query, and
only its Inside/Outside states become whole-face membership. Without the exclusion
proof the face stays Unresolved and no isolated witness answer is promoted.
Boundary/Uncertain seed states likewise remain Unresolved. This works for planar
faces with supported native spline/conic borders, not just convex polygon masks.
Opposite shell topology is checked; geometric embedding remains a valid-input
assumption. No curved faces, cut-boundary contacts or coincidence are solved here.

Queries retain candidate order/operand tags and cap the candidate/opposite product
(max_pairs 1..1048576), preparation at 4096 distinct faces and 1048576 arcs, and
existing per-request/shared region work budgets. Arc caps apply before copying
borders. All state output is atomic on invalid input, unsupported data or limits;
source geometry and the temporary reconstructed witness faces never change the
caller's model.

Regressions classify contained tetrahedron faces Inside and the surrounding and
distant faces Outside. An unpartitioned crossing face remains Unresolved and is
rejected by Boolean selection. Contained-object states drive union, intersection
and subtraction through native selection/closed assembly, with known volume
checks including a two-shell subtraction result. Tests retain candidate ordering,
reject repeated candidates and exhausted pair/preparation work, and preserve the
existing native persistence/source checks. These are internal contained/separated
case checks, not a general intersecting-body Boolean or geometric cavity proof.

Whole-planar classification verification: rebuilt Blender plus the native
intersection-graph, face-region, spline-plane, edge-partition and face-selection
targets in build_linux. All five targeted CTest programs passed (42.73 seconds),
including whole-face nested/disjoint states, crossing rejection, contained-object
operation selection/closed assembly/known volumes, order and budget checks.
All nine Blender host checks passed (1.078 seconds for the Python suite).
`git diff --check` passed. No warnings were reported in this incremental build.
Blender remains `/home/molotovgirl/Desktop/build_linux/bin/blender`. General
cut-boundary membership, curved Boolean discovery and editor integration are not
enabled by these internal contained/separated-case checks.

## Open-interior boundary contact through exact line halfspaces

`PlanarRegionClassificationOptions::allow_boundary_contact` is an opt-in extension
of the exclusion classifier. For a candidate with only native Line borders, exact
coefficient predicates establish that every trimmed line endpoint lies on its
stored planar support and that every endpoint lies in one closed halfspace of an
opposing face's support. At least one endpoint must be strictly off that opposing
plane. A nondegenerate planar material region lies in the convex hull of its
boundary, so its open interior cannot cross or lie on that opposing plane. Edges
and vertices on that plane are permitted. This proof does not require a convex
candidate or convex opposite solid. It is sufficient rather than exhaustive:
regions wrapping around several opposing support planes may remain unresolved.

The endpoint expression is evaluated from original plane frame, Line coefficients
and trim parameter; no rounded vertex position or distance-based snapping supplies
incidence. Bounded expansion arithmetic is shared with cut-junction predicates in
`exact_predicates.hh`. Nonfinite/range/expansion failures decline the proof.
`max_halfspace_visits` (1..16777216, default 1048576) bounds all endpoint-plane
predicates across the request; exhaustion fails atomically. Existing native bounds
remain the first exclusion path and support all previously accepted border kinds.
Exactly coplanar whole faces, mixed endpoint signs and unsupported border families
cannot acquire a contact proof. Point seeds must still resolve Inside/Outside.

These are whole OPEN-face membership states for selection. Boundary coincidence,
edge ownership, embedding and the final Boolean manifold remain separate checks.
The feature is internal and off by default; no editor dispatcher is enabled.

Regression coverage includes exact straight-border contact (Inside only with the
opt-in), a real crossing of 1e-12 model units (Unresolved despite a 1e-9 tolerance),
coincident whole faces (Unresolved), candidate reversal and atomic predicate-cap
failure. In the existing overlapping-tetrahedron partition the second operand
receives one Inside and two Outside states; four pieces remain Unresolved. The
first retains its three clear Outside faces and two Unresolved pieces. Generated
cut-line coefficients can have small rounded support residuals, so exact
coplanarity deliberately declines some otherwise expected cut-piece proofs.
Wrapping faces and those residuals are not resolved by this stage.

Verification: rebuilt Blender and the three affected native test programs.
Intersection-graph, face-selection and face-region CTest programs all passed
(40.78 seconds total); all nine Blender host checks passed (1.120 seconds for
Python tests). `git diff --check` passed. The built application remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing was pushed.

Follow-up: exactly certified representable plane/plane lines and Line/plane border
parameters now remove avoidable normalization residuals in this tetrahedron case.
The first operand receives one Inside, three Outside and one Unresolved state;
the second receives three Inside and four Outside states. The one remaining
wrapping face with a hole still fails the sufficient support-halfspace proof.
See PLANAR_FACE_PAIRS.md for construction and numerical fallback details.

## Bounded opposing contacts contained in a convex hole

The opt-in boundary-contact classifier can now exclude an opposing planar face
when its plane contact lies entirely inside one convex hole of the candidate.
This is a sufficient geometric proof for a face that wraps around a void and
therefore cannot be separated from every opposing infinite support plane.

Both faces must have straight, exactly closed native borders. Every endpoint is
certified exactly on its own original support, and the evaluated endpoint's
double coordinates must equal the unrounded Line expression exactly. For the
opposing face, exact signs against the candidate plane must occupy one closed
halfspace with at least one strict sign. Its entire plane contact is therefore
contained in the convex hull of its zero-sign boundary endpoints. A whole
coplanar face or endpoints on both sides cannot use this proof.

A nondegenerate coordinate projection of the candidate plane is selected using
exact normal-component signs. Exact projected orientation predicates verify that
all vertices of a candidate hole occupy a consistent closed halfspace of every
hole edge, establishing convexity under the already checked simple-trim contract.
Every contact endpoint must occupy those same halfspaces. Their convex hull then
lies inside the closed hole, away from the candidate's open material interior.
No sampled midpoint or vertex proximity establishes this exclusion. Arithmetic
failure declines the proof; all preparation, support, convexity and containment
predicates share max_halfspace_visits and atomic cap failure. Prepared straight
borders are cached by face ID within the immutable request.

Nonconvex holes, contacts distributed across several holes, crossing opposite
faces, nonrepresentable endpoints and curved borders retain conservative fallback
or Unresolved. Other previously supported curve families keep the original bound
exclusion path. This is not general coincidence or curved-surface classification.

The overlapping tetrahedron regression now resolves all twelve candidates: four
Inside and eight Outside. Each of union, intersection and subtraction selects
native pieces, assembles one closed manifold shell and matches the independent
analytic overlap volume (1.75 cubed / 6). Removing the wrapping face's hole makes
its crossing material Unresolved again. Existing tiny-crossing, coincidence,
ordering, budget, persistence and source-immutability regressions remain enabled.

Verification: rebuilt Blender, intersection-graph, face-region and face-selection
targets. All three CTest programs passed (41.27 seconds total), including all
three intersecting-object operations with analytic volumes, filled-hole rejection
and existing contact/order/budget/storage checks. All nine Blender host checks
passed (1.222 seconds for the Python suite). `git diff --check` passed. Build
location: `/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing pushed.

## Polygon-hole contact segments, including inward corners

The boundary-contact proof now checks the actual opposing contact set rather than
requiring its entire convex hull to fit one convex hole. With a noncoplanar planar
opposing face on one closed side of the candidate plane, contacts consist only of
zero-sign boundary vertices and edges with two zero-sign endpoints. Each isolated
contact vertex may belong to any checked candidate hole; each complete contact
edge must fit a single hole. This permits straight polygon holes with inward
corners and independent contacts covered by different holes.

Exact projected winding/boundary predicates establish endpoint membership. Every
contact segment is checked against every hole edge for proper crossings, and hole
vertices in its open interior are conservatively rejected pending finer contact
partitioning. After all possible interior transitions have been excluded, an
exactly represented midpoint seeds uniform segment membership in the closed hole.
Two boundary endpoints alone are insufficient: a concave void can place both on
its boundary while leaving the entire open segment in material. Midpoint
coordinates are certified from the original exact endpoints; rounded midpoints
that fail this identity decline the proof. Boundary-collinear subsegments are
permitted when these checks establish complete containment. The midpoint is not
used without the complete segment/boundary checks, and no segment or face is
classified from sampling alone.

The existing exact native endpoint/support and checked simple-trim requirements
remain. Arithmetic uncertainty, interior vertex contacts, crossing opposing faces
and curved borders still decline this proof. All sign, winding, crossing and
midpoint predicates share max_halfspace_visits and atomic work-limit failure.

Regressions use a plane tangent to a tetrahedron along an edge: a nonconvex hole
fully covering that edge resolves Outside; moving its inward notch across the
edge stays Unresolved. Another case puts both endpoints on a hole boundary with
an exterior middle and must remain Unresolved. A contact through intermediate hole
vertices remains conservatively Unresolved. Independent contacts covered by two
holes resolve Outside. Existing planar operation/chain/volume/source/persistence
checks remain in the same regression program.

Polygon-hole verification: rebuilt Blender and the intersection-graph,
Boolean-contract and native-Boolean test programs. All three CTest programs
passed (1.76 seconds total), including the new contact segment/notch/boundary
and separate-hole cases plus existing operation, chain and geometry checks.
All ten Blender host checks passed (1.202 seconds for the Python suite), covering
selection, planar Boolean editing, extrusion and save/reload compatibility.
`git diff --check` passed. Blender remains at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing was pushed.
