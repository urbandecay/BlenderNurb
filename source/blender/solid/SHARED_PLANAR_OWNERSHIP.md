# Native shared planar region ownership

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
