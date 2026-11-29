# Native plane sections of bounded cylindrical faces

The periodic conic-section pipeline now serves stored Sphere and Cylinder
supports. Sphere entry points keep their support-kind contract; cylinder entry
points use the same implementation with cylindrical chart rules. The shared
result/options types are `PlanarQuadricSection`, `PlanarQuadricGraphOptions` and
`PlanarQuadricBatchOptions`; earlier sphere type names remain aliases for callers.
No stored schema or geometry representation changes occur.

## Discovery, maps and shared native edges

`section_planar_cylinder_faces` clips a complete native Plane/Cylinder ellipse to
both bounded source faces. It includes source outer and hole borders, preserves
original native parameters and uses the same complete-event periodic partition
and prepared material-query stages as sphere sections. Planar source borders are
still Line-only. The native Plane/Cylinder intersector already handles general
finite affine cylinder frames; no display mesh, circular approximation or curve
fitting replaces its spatial conic. Existing numerical intersector and trim
classification assumptions remain in force.

`build_planar_cylinder_graph` and `build_planar_cylinder_graph_batch` connect this
discovery to paired parameter maps and shared native graph construction. Single
and batch mapping/graph logic is shared with sphere paths. Cylinder angular charts
exclude full wraps; their axial coordinates can be any valid finite range and are
not limited to spherical latitudes. Fitting and whole-map checks retain their
world-space tolerances and global batch budgets. Parameter curves are auxiliary
geometric maps, not artist texture UVs. Empty results preserve the source Model;
late failures publish no partial graph.

## Crossing and multiway junctions

`discover_cylindrical_cut_crossings` uses the same Conic/incident-Plane crossing
finder, finite-trim ownership checks and native parameter attachments as the
spherical path. `QuadricCutCrossings` is the common result type, with the earlier
sphere type retained as an alias. Exact represented common-point witnesses can
join multiway roots on a shared cylindrical face: the incident support Line,
all cutting planes and the Cylinder implicit equation must pass the same exact
checks. Unknown nearby or nonrepresentable common points remain unresolved.
The regular source chart and all source/map validation contracts still apply.

## Limits

This extension handles periodic conic sections from planes crossing the cylinder
axis direction. A plane parallel to that direction produces generator Lines;
these remain Unresolved in this periodic-conic pipeline. Coincident boundaries,
tangencies, full angular wraps and chart stitching remain unsupported. There is
no Cylinder/Cylinder support intersection discovery here, no whole curved-body
classification or final Boolean assembly. The motivating cylinder-chain Boolean
is still unfinished.

## Checks

A native cylinder patch spans angles [-.8,.8] and axial values [-2,3], explicitly
covering heights outside spherical chart limits. A rectangular hole removes
angles [-.2,.2] at height zero; the retained conic intervals total 1.2 radians.
A plane z=.25*y gives the independently checked spatial conic z=.25*sin(t),
retained as a native Conic with checked maps on both faces.

Two plane sections produce one transverse junction and four reconstructed
cylindrical face regions. Three plane sections produce one exactly witnessed
junction at (1,0,0), six native edge fragments and six reconstructed regions.
Each internal fragment retains opposite uses on its two neighbours, and geometry
and maps survive native encode/decode. Batch request reversal is deterministic.
Other checks cover separated supports, untouched source geometry, fitting budget
failure, unsupported generator sections, full-wrap rejection and support-kind
validation at sphere entry points. A reflected, sheared, translated and scaled
copy retains the same hole-clip parameter extent and native oblique conic/maps.

Verification: rebuilt Blender and quadric, intersection-graph, face-region and
Boolean test programs. The quadric program passed all new cylinder, affine-frame,
map, four/six-region, persistence and restriction checks alongside existing sphere
coverage. The other three CTest programs passed in 1.92 s. Ten background Blender
editing/save/reload checks passed in 1.200 s. The cylinder-chain host check still
expects its unsupported failure, not a successful Cylinder/Cylinder Boolean.
Executable: `/home/molotovgirl/Desktop/build_linux/bin/blender`.


## Mixed surface batches

`PlanarQuadricFacePair` and `build_planar_quadric_graph_batch` collect a mixture
of Plane/Sphere and Plane/Cylinder requests against the same immutable Model.
The stored curved surface selects its section and chart rules. The typed batch
entry points retain their kind checks and use the same collector. Requests are
sorted by native face IDs, regardless of surface kind, before any IDs are
allocated. All cuts enter one graph transaction; independent Model copies are
never merged.

Raw events, cuts, fitting segments and fitting visits share aggregate limits
across both surface kinds. Unsupported supports, duplicate requests, invalid
charts and later work-limit failures return no graph. The regression combines a
cylinder patch with axial coordinates [-2,3] and a translated sphere patch with
latitude bounds [-.4,.4]. Both acquire native conic cuts and boundary partitions,
and each curved face reconstructs into two pieces. The graph survives storage;
reversed request order preserves encoded bytes. The checks also cover shared
cut/event limits, sphere-specific latitude rejection, unsupported support kinds,
duplicate pairs, typed/generic allocation agreement and source immutability.

This is mixed wire collection, not a Sphere/Cylinder intersection solver or
complete operand coverage. Mutual crossings, complete curved-face reconstruction,
whole-region classification and final Boolean publication still need orchestration
and additional geometry work. Cylinder/Cylinder discovery remains unfinished.

Mixed-batch verification: `solid_quadric_test` passed with the new regression;
rebuilt intersection-graph, face-region and Boolean tests passed (three CTests,
1.67 s). Blender rebuilt successfully at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
No new editor dispatch was added in this stage.


## Exact axial generator support decisions

`intersect_plane_cylinder_generators` now provides an internal support-level
entry point for stored affine Cylinders and axial Planes. Original-coefficient
expansions require an exactly zero axial projection, then classify
G=A^2+B^2-C^2: negative is separated, zero one tangent generator, positive two
crossing generators. A nonzero original axial projection is Uncertain here;
invalid frames/planes or bounded arithmetic failure return nullopt. No distance
band, normalized normal or trigonometric inversion decides branch existence.

Rounded line coordinates are constructed directly from the radial quadratic:
x=(-C*A +/- sqrt(G)*(-B))/(A^2+B^2),
y=(-C*B +/- sqrt(G)*A)/(A^2+B^2).
Coefficient estimates and the root enter only coordinate construction. Scale
normalization bounds the numerical work. Each generated direction is the
original Cylinder w. Nonfinite output, unresolved positive discriminant
estimates, failed `curve_on_quadric` default dimensionless residual check, or
collapsed distinct branch origins return Uncertain with no curves. Coordinates
are not exact topology or identity witnesses and later clipping must validate
their native border attachments and parameter maps.

The existing `intersect_surfaces(..., prefer_exact_planar=true)` route opts into
this support decision for exactly axial stored Cylinder sections. A nonzero
original axial term cannot fall into the numerical generator branch merely
because its normalized dot product rounded to zero. Legacy default behavior and
conic extrusion support routing retain their previous contract. Exact contact
metadata does not authorize a tangent Boolean topology decision.

Kernel tests cover diametral/offset sections, exact tangent contact, adjacent-
double miss/crossing, complete line support validation, common shear, tiny
nonzero axial slope, unrepresentable/collapsed construction and invalid frames.
Intersector tests verify opt-in routing and deterministic operand reversal.
`section_planar_cylinder_faces` still accepts Conics only: clipping both generator
Lines against bounded faces, shared event ownership, paired maps, graph building
and editor Booleans remain unfinished. This stage does not fix the cylinder chain.

Verification: rebuilt Blender plus quadric, surface-intersection, face-region and
intersection-graph test programs. Quadric and surface-intersection programs
passed; face-region/graph CTests passed in 1.21 s. Ten background Blender checks
passed in 1.101 s, with the cylinder-chain case still expecting unsupported
operation. The build reported existing Coedge-copy warnings in boolean_face.cc;
no generator/intersector compiler warnings occurred. `git diff --check` passed.
Executable rebuilt at `/home/molotovgirl/Desktop/build_linux/bin/blender`.
Nothing pushed. Bounded generator clipping and general curved Booleans remain
unfinished.


## Bounded axial generator clipping

`section_planar_cylinder_generators` now clips both crossing generator Lines
against a bounded native Plane and Cylinder face. This is a separate multi-branch
API; the existing periodic-Conic API and graph builders retain their contract.
The caller supplies a finite regular Cylinder chart. Every curved coedge must
have an explicit map, and `build_chart_regions` must reconstruct exactly one
resolved outer-minus-holes face in that chart before clipping can publish cuts.
This check applies even to analytic borders handled by older classification
shortcuts. The temporary reconstructed model is discarded.
The new result shares endpoint events across two `CylinderGeneratorSection`
records, each retaining its native Line and increasing retained intervals.

Complete planar-Line boundary/quadric discovery and curved-boundary/plane
discovery run before material queries. Both source outer and hole borders are
included. Their total edge/event work shares the caller budgets; native spline
counters come from the curved border query. Existing native vertex IDs alone
canonicalize endpoints and accumulate attachments. No coincident-position merge
creates identity. Each event must agree numerically with exactly one generator;
ambiguous/no branch, tangent/coincident borders, isolated contacts or unresolved
ordering reject the complete result.

All accepted contacts partition each unbounded Line. The bounded resolved trim
contract puts exterior rays outside source material; every finite open interval
is queried against both prepared face regions. Only Inside/Inside intervals
survive. Boundary/Uncertain states fail atomically. Intervals use original Line
parameters and endpoint event IDs with all native edge/parameter attachments.
Both branch records remain even if one has no retained intervals. max_segments
caps total candidate finite intervals, including discarded intervals, across both
branches. A positive world distance tolerance is required. Source validation,
regular chart, correspondence, root and trim-query numerical assumptions remain
those of the existing boundary and face-classification APIs.

Regressions exercise one retained generator, holes in both faces yielding three
material stretches, combined border/interval quota failures, unjoined coincident
endpoint ambiguity, tangent rejection, separated supports, missing chart maps,
common affine shear, retained attachments and source immutability. This supersedes
the earlier support-only stage's clipping limitation. Paired map creation, shared
intersection graph integration, cut crossing/reconstruction and editor Boolean
publication remain unfinished; this does not fix the cylinder-chain case.

Verification: rebuilt Blender and the quadric, face-region and intersection-graph
programs. Expanded quadric checks passed after fixing explicit chart/map
preparation exposed by the missing-map regression. New clipping tests retain
one generator and three material stretches with holes in both source faces;
source attachments, ambiguity, tangency, separation, shared limits and common
shear passed. Face-region/graph CTests passed in 1.14 s. Ten background Blender
checks passed in 1.062 s; the cylinder-chain check still expects unsupported
operation. Existing Coedge-copy warnings in boolean_face.cc remain. Build:
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
Nothing pushed. Map/graph/editor integration and general curved Booleans remain
unfinished.


## Generator paired maps and shared graph integration

The common Plane/quadric mapper now selects bounded generator clipping for
exactly axial stored Cylinder pairs, using original-coefficient projection
predicates. Other pairs retain the existing periodic-Conic discovery. A shared
list of native Curve/interval records then feeds the existing paired-map fitter
and one graph transaction. Native spatial Lines stay Lines; each carries verified
maps onto the planar and curved source faces. Native edge parameters, endpoint
attachments, regular chart requirements and shared fitting limits are retained.
Generator spans require real endpoint events; only Conics may create the earlier
closed-loop seam event. Empty retained intervals preserve the source unchanged.

Single Cylinder graph construction, typed Cylinder batches and mixed quadric
batches all use this mapper. They can collect both generator Lines and Conics
with deterministic pair ordering, aggregate event/cut/fitting caps and atomic
failure in later pairs. There is no fallback from unresolved generator clipping
to a guessed Conic. The existing Conic-only section API retains its original
contract; graph construction chooses the appropriate section API.

Regressions check one and three retained Line cuts, both checked incidence maps,
save/reload, common shear, mixed Line/Conic batch determinism and shared typed/
generic allocation, fitting exhaustion, later tangent failure and source
immutability. A per-face reconstruction check splits the single-generator
Cylinder wall into two regions using the SAME native cut edge with opposite
traversal. The paired planar face is not reconstructed from that incomplete slit;
a complete operand graph must include all other incident cuts before a complete
batch can reconstruct both faces. No incomplete whole-face batch is accepted.

This supersedes the preceding stage's paired-map/graph limitation. Mutual
Line/Conic cut crossings on curved faces, complete operand cut coverage,
classification/assembly and editor integration remain unfinished. Collecting a
mixed batch does not establish those crossings. The cylinder chain is not fixed.

Verification: rebuilt Blender and the quadric, face-region and intersection-graph
programs. Expanded quadric tests passed: native Line cuts retain verified paired
maps, reload, survive common shear, share deterministic typed/generic mixed
batch allocation, reject fitting/late-contact failures and split the Cylinder
wall into two opposite uses of one shared native cut edge. The initial test
incorrectly used complete-graph reconstruction with only one incident face;
it was corrected to the intended per-face reconstruction API, preserving the
complete-batch coverage requirement. Face-region/graph CTests passed in 1.73 s;
ten background Blender checks passed in 2.495 s, with the cylinder chain still
expecting unsupported operation. `git diff --check` passed. Executable:
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing pushed.
Curved-face mutual crossing discovery, complete operand reconstruction/assembly
and editor Boolean integration remain unfinished.


## Generator/Conic crossings and native junctions

The shared curved-cut crossing pipeline now handles native generator-Line/Conic
pairs on Cylinder faces. The Line is selected as the first curve regardless of
cut-ID order, intersected against the Conic's incident Plane with exact planar
Line predicates, then checked against the Conic's conditioned inversion and
finite native trim. Linear parameter uncertainty uses world distance divided by
native speed plus arithmetic range allowance; angular bounds stay on Conics.
Endpoint identity, transversality, map validation and atomic budgets retain the
existing curved-cut contract. This is finite-cut crossing discovery, not
Cylinder/Cylinder support intersection discovery.

Existing multiway reconciliation now accepts shared Line branches: repeated
native parameters use their proper linear uncertainty bound. Several nearby
pair roots can form one junction only through a shared cut and the existing
unique representable witness exactly on all original incident Planes and the
shared quadric. Proximity alone creates no identity. Other multiway positions,
tangencies and unresolved endpoints remain unproved.

Line/Line pairs need no new event only when identical native parameterizations
have a strictly separated trim gap (an exact coordinate gap exceeds four world
tolerances), share an existing endpoint identity at adjacent trims, or distinct
parallel supports have exact distance greater than four world tolerances. The
parallel proof tests cross(u,v)=0 and |delta cross u|^2 > 16*tol^2*|u|^2 using
original coefficients. It reserves 64 shared visit units. Near/coincident or
unhandled Line/Line ownership fails closed.

Regression graphs combine a generator and Conic at (1,0,0), partition to four
native fragments and reconstruct four Cylinder regions. A generator plus two
Conics uses one common three-attachment junction, partitions to six fragments
and reconstructs six regions. Generic quadric discovery shares the result.
Separated generator trims, both parallel generator branches, and a late pair
budget failure are checked. Complete paired-face/operand reconstruction still
requires all source incidences and cuts. This stage supersedes the earlier mixed
crossing limitation for the supported transverse cases; general contacts,
coincidence, support discovery, assembly and editor Boolean use remain unfinished.

Verification: rebuilt Blender and the quadric, face-region and intersection-graph
programs. Expanded quadric checks passed, including a generator/Conic junction
partitioned into four fragments/four reconstructed Cylinder regions; a shared
three-cut witness partitioned into six fragments/six regions; common affine
shear; typed/generic discovery; separated collinear trims; distinct parallel
branches; and atomic late pair-budget failure. Counts describe test fixtures,
not an algorithmic maximum. Face-region/graph CTests passed in 1.27 s; ten
background Blender checks passed in 1.243 s. The cylinder-chain host case still
expects unsupported operation. `git diff --check` passed. Executable:
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing pushed. General
support intersection discovery, full operand assembly and editor use remain
unfinished.

## Finite generator separation across native parameterizations

Line/Line crossing exclusion now tests finite trim coordinate bounds directly,
without requiring identical native origins, speeds or parameter directions.
For each world coordinate the extrema are the native trim endpoints, ordered by
the sign of the original Line direction. Exact product-sum predicates compare
the unevaluated origin + direction*parameter expressions with four world
tolerances of clearance. Rounded endpoint evaluation never establishes a gap.
This sufficient box separation proof also works after affine shear; failure
falls through to the existing exact parallel-support clearance proof. Existing
shared endpoint handling, unresolved near/coincident ownership and the fixed
64-visit pair reservation remain intact. No new junction identity is inferred.

Regression graphs independently shift and rescale three separated generator
trims, including a negative parameter direction, then verify both input orders,
common shear, insufficient-clearance rejection, atomic visit limits and source
immutability. Each changed cut retains newly verified paired surface maps.
The expanded quadric program and intersection-graph CTest passed; ten background
Blender checks passed. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
case still expects unsupported operation. Complete support discovery, Boolean
assembly and curved editor use remain unfinished. Nothing pushed.


## Existing shared generator endpoint across independent parameters

Line/Line crossing discovery now accepts adjacent finite cut pieces described
with different native origins, speeds and parameter directions when their
connection is already proved by the stored topology. A common endpoint vertex
ID is required. Exact original-coefficient product sums must put both native
endpoints exactly at that vertex; a world coordinate must then put the two
remaining endpoints strictly on opposite sides. Linear monotonicity confines
the interiors to opposite open slabs, excluding every other shared point.
No event or new identity is created. This replaces the former identical-
parameter endpoint shortcut and retains the 64-visit pair reservation.

Shared identity alone, rounded near incidence, or overlapping intervals do not
pass this proof. Such cases retain unresolved ownership unless an independent
separation proof succeeds. The test fixture reuses the original cut-to-border
endpoint IDs: allocating coincident new IDs correctly leaves a slit and is not
a valid reconstruction test. Complete operand support discovery and curved
editor Boolean integration remain unfinished.

Verification: expanded quadric checks passed for independent shifted/reversed
Line parameters, both cut orders and common affine shear. The connected two-
piece cut reconstructs two native Cylinder wall regions. Separate coincident
vertex IDs, a shared vertex offset within source validation tolerance, and
same-side overlapping pieces all reject with unresolved endpoint ownership.
Source bytes remain unchanged. Intersection-graph CTest and ten background
Blender checks passed. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
The cylinder-chain host case still expects unsupported operation. Nothing pushed.


## Parallel Cylinder/Cylinder support intersection

`intersect_parallel_cylinders` adds an actual curved/curved support primitive
for affine Cylinders with exactly identical radial axes and exactly parallel
nonzero axial directions. Axial scale/sign may differ. It uses original-
coefficient determinants to express the radial center offset homogeneously,
without rounding the origin difference or inverting a rounded frame. Let D be
the frame determinant and Nx,Ny the two radial offset numerators. Exact
R=Nx^2+Ny^2 decides coincidence; exact G=4*D^2-R distinguishes separation,
tangency and two generator branches. No distance/angle snapping decides these
states. Other valid radial frames or nonparallel axes remain Uncertain.

Only construction uses rounded determinant estimates and a square root: local
intersection positions are the radial midpoint plus/minus its perpendicular
half-chord. Native Line direction is the canonical first Cylinder's original
axial vector. Both complete support checks must pass at the existing
dimensionless residual policy. Nonfinite or collapsed constructions return
Uncertain with no earlier Line. Lexicographic origin/axis ordering makes the
result coefficients deterministic under operand reversal. Invalid geometry or
bounded exact-arithmetic failure returns no result.

The opt-in `intersect_surfaces(...,prefer_exact_planar=true)` route calls this
primitive for stored Cylinder pairs; legacy dispatch is unchanged. These are
unbounded support Lines. No finite face clipping, boundary event ownership,
paired Cylinder maps, shell reconstruction, Boolean publication or editor
dispatch is added. Automatic operand discovery still rejects an unexcluded
curved pair until that complete bounded pipeline exists.

Verification: expanded quadric checks passed for coincidence, two branches,
tangency and separation, including adjacent-double offsets on either side of
contact. Native support checks pass on both Cylinders; exact represented
3-4-5 intersections retain zero implicit residual under common affine shear
and translation, including reversed/scaled axial direction. Operand reversal
preserves coefficients. Axial-only origin shifts preserve coincidence; tiny
nonparallel axes, near-equal radial frames, collapsed large-origin construction
and invalid singular frames do not invent curves. The surface-intersection
CTest passed with opt-in/reversed dispatch and unchanged legacy behavior; the
intersection-graph CTest and ten background Blender checks passed. Blender
rebuilt at `/home/molotovgirl/Desktop/build_linux/bin/blender`;
`git diff --check` passed. Finite Cylinder/Cylinder face clipping and topology
remain unfinished; the cylinder-chain host case still expects unsupported
operation. Nothing pushed.


## Bounded parallel Cylinder face sections

`parallel_cylinder_radical_plane` constructs the equal-implicit-power Plane
for distinct matching-radial-frame parallel Cylinder supports. A rounded midpoint
and radial tangent only propose its coefficients. Original homogeneous radial
offset numerators Nx,Ny and R=Nx^2+Ny^2 verify the Plane origin by
2*(Nx*Px+Ny*Py)-R=0 and both tangent vectors by Nx*Px+Ny*Py=0. Rank is checked
with exact minors. Unrepresentable construction, coincidence, unsupported frames
or bounded arithmetic failure return no Plane. The Plane is not added to Model.

`section_parallel_cylinder_faces` verifies both regular charts, all stored maps
and complete source trim regions, then intersects BOTH native face boundaries
with that exactly verified radical Plane. The two support generators are clipped
using complete border events, native vertex identity, unique branch assignment,
finite interval ordering and inside/inside trim queries. Source spline border
queries use the existing bounded native Plane intersector. Positive distance
and regular angular charts are required. Tangencies, coincident borders, unknown
ordering/identity, missing maps or later limits publish no partial section.
Separated supports still validate the source trim regions before returning empty.

The existing Plane/Cylinder clipping tail was factored into the shared
`clip_generator_material` helper, preserving its prior contact, budget and
identity contract. Candidate interval caps cover discarded intervals as well.
This adds finite native Line sections and original boundary attachments only;
paired Cylinder maps, graph collection, complete face reconstruction and Boolean
assembly remain separate. A radical Plane that cannot be verified exactly
remains unresolved, even when rounded support Lines can be constructed.

Verification: four native programs passed. New bounded Cylinder/Cylinder
fixtures retain two spans of total native length eight; a native hole splits one
branch into two, giving three spans of length 7.5. Both results survive operand
reversal, and the holed result survives common affine shear/translation. Every
retained span has original native edge attachments. Event/interval caps, missing
maps, coincident/tangent supports and an unrepresentable radical midpoint return
no partial data; separated supports return empty after validation. Exact radical
Plane incidence is checked on represented support Lines before and after shear.
The expanded quadric program also passes prior Plane/Cylinder generator
regressions after the shared-helper refactor. Three related CTests passed in
1.49 s and ten background Blender checks passed in 1.391 s. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
Cylinder paired maps, graph collection, full Boolean assembly and editor use
remain unfinished. The cylinder-chain host case still expects unsupported
operation. Nothing pushed.


## Paired Cylinder maps and shared native graph edges

The unified analytic pair collector now accepts matching-frame parallel
Cylinder/Cylinder pairs. Supported finite generator sections receive two
independently verified face-space maps under the same shared fitting caps,
then enter the existing single boundary-event graph transaction. Spatial curves
remain native Lines; source boundary attachments determine endpoint allocation.
Cylinder pairs normalize by native face ID with charts following their faces,
so operand reversal uses the same collection/fitting order. Duplicate pairs and
late fitting/cut/event failures still publish no partial graph.

Automatic operand collection now forwards unexcluded Cylinder/Cylinder pairs
to this bounded path. Unsupported frames, tangency, coincidence or an
unrepresentable radical Plane remain unresolved. Sphere-related unsupported
curved pairs still fail. The curved-cut crossing stage can prove Line/Line
separation with Cylinder-only incidences; that proof needs no incident Plane.
Line/Conic and multiway support restrictions otherwise remain unchanged.

This constructs paired native wire cuts and enables eligible per-face splitting.
Every incident face still needs complete cuts: a cut ending inside another face
is a slit until the other operand faces contribute their intersections. Complete
solid reconstruction/classification/assembly and editor publication remain
separate, and no cylinder-chain success is implied.

Verification: four native programs passed. Plain and holed Cylinder sections
produce two/three paired native Line cuts with every map independently verified.
Graphs survive operand reversal, common affine shear and persistence. Automatic
operand collection matches supplied-pair allocation byte for byte. Cylinder-only
Line incidences prove their mutual separation without Plane uses. When the
second wall covers the first wall's entire axial extent, the first wall
reconstructs three native regions, including a hole crossing a generator.
Insufficient fitting work returns no graph; source bytes remain unchanged.
Three related CTests passed in 1.70 s and ten background Blender checks passed
in 2.113 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
Complete incident-face cut coverage, closed solid assembly, general contact
identity and editor integration remain unfinished. The cylinder-chain host case
still expects unsupported operation. Nothing pushed.


## Cylinder-only generator crossings with Conic cuts

A native Line from a Cylinder/Cylinder pair no longer needs an incident Plane
to cross a Conic on a shared Cylinder face. The Conic must still have its
original incident Plane. Line/Plane roots use the existing exact planar path,
then conditioned Conic inversion, finite trim ownership and transversality
checks apply. Existing Line/Line separation rules are unchanged.

Repeated discoveries involving a Line without a Plane first try the bounded
exact-native junction witness. The common-support fallback can choose a second
original incident Plane from the other attachments, then retains the existing
exact Quadric/Plane witness and unique-root checks. Native Lines with no Plane
must pass exact original-coordinate incidence at that witness, plus numerical
correspondence; no missing Plane is dereferenced or guessed.

Events discovered on different curved faces can join only through the existing
exact native-attachment witness. This handles two maps/face incidences of one
shared Cylinder intersection edge. Multiple nearby candidate events and unknown
identity still reject; input graph geometry/parameters are never rewritten.
All added scans and proof work consume the caller's remaining visit budget.
This does not supply missing cap cuts, solve general contact or publish a solid.

Verification: four native programs passed. A supplied graph combines two
Cylinder/Cylinder generator Lines, two Conic cuts on the first Cylinder and a
Conic cut on the second. Discovery retains three shared junctions at represented
positions (3,4,0), (3,-4,0) and (3,-4,-1), with four/three/two original
attachments respectively. Cross-face discoveries join without a proximity weld.
Native partitioning produces fourteen fragments and three vertices; the first
wall reconstructs nine native regions and survives persistence. Reordered cut
records preserve discovery, a late two-event cap clears earlier output, and
source bytes remain unchanged. Complete resolution reaches the expected
remaining face-slit failure rather than an incident-Plane restriction.
Three related CTests passed in 1.66 s and ten background Blender checks passed
in 2.406 s; the expanded quadric program also passed its older regressions.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`;
`git diff --check` passed. Whole-solid cut coverage, general contact identity,
complete curved Boolean assembly and editor integration remain unfinished.
The cylinder-chain host case still expects unsupported operation. Nothing pushed.


## Exact reconciliation of independent generator border events

Nearby border events on one generator branch can now share an endpoint through
an exact intersection witness. A native Conic border Plane supplies a proposed
Line parameter; the original Line/Plane equation must vanish exactly and its
axial slope must be nonzero, proving uniqueness. The resulting represented Line
point must satisfy exact original-coordinate incidence. Every attached Conic
then requires exact Plane/ellipse incidence and numerical native-angle
correspondence; every attached Line requires exact coordinate incidence at its
original parameter. Unsupported borders, nonrepresentable points/parameters and
unknown identity remain unresolved. Different existing vertex IDs are not
aliased; a retained existing vertex must have exactly the witness coordinates.

The common clipping helper coalesces only proved events, retains both original
edge attachments, compacts local IDs and orders intervals again before material
queries. Nearness merely selects candidates; unequal nearby border Planes cannot
pass the proof. This handles supported equal-height Cylinder border events and
allows both incident walls to reconstruct when their cut coverage is complete.
Raw boundary event caps still bound discovery work before coalescence.

BoundaryPlaneOptions now has `max_junction_visits` for this exact reconciliation,
default 1048576 and bounded above by 16777216; zero disables the optional proof.
Exhaustion returns Limit without partial events/sections. Pure border queries
validate the policy but do not consume this separate proof budget. Existing
native-vertex identity rules remain, and no geometry/parameter/vertex position
is rewritten in the immutable source. General algebraic (unrepresented) border
witnesses and arbitrary vertex alias ownership remain separate.

Verification: four native programs passed. Matching-height radius-five Cylinder
fixtures use represented 3-4-5 branch points. Eight independently discovered cap
contacts become four proved endpoints, each retaining both original native edge
attachments. Both incident walls reconstruct six regions (three each), including
a common affine shear/translation; maps, operand reversal, persistence and source
immutability pass. A hole crossing one generator still leaves the opposite wall
slit unresolved when its missing hole-wall cuts are not supplied. A 1e-10 height
mismatch remains unresolved, disabled proof work does not merge, and proof-budget
exhaustion returns no partial data. Older Plane/Cylinder and unequal-height
regressions pass. Three related CTests passed in 1.61 s and ten background Blender
checks passed in 1.922 s. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
Unrepresented algebraic witnesses, general vertex alias ownership, complete
closed-solid coverage/assembly and editor use remain unfinished. The cylinder-
chain host case still expects unsupported operation. Nothing pushed.

## Common cap identity with rounded radial coordinates

The generator-border proof also supports roots whose radial coordinates are not
exactly representable. The existing represented-point proof remains available.
If exact ellipse membership of that stored point fails, a separate certificate
checks the original source constraints instead: both supports must be matching
parallel Cylinders with an exactly representable radical Plane; the assigned
generator must lie exactly in that Plane. Every attached border must be a Conic
owned by exactly one of the two faces, have exactly its Cylinder's radial axes,
and have a center offset exactly parallel to its Cylinder axis. Thus each whole
Conic is an exact radial Cylinder section, independent of its stored angle.
All attached sections must lie in one exact transverse Plane, and both source
faces must be represented among the attachments.

These constraints define the same pair of cap roots. The clipping stage's
existing unique generator-branch assignment selects the shared root; rounded
spatial coordinates do not establish identity. Original angle/trim/range and
world correspondence checks remain required. The Line/cap intersection parameter
and stored Line point still need exact incidence under the earlier policy.
Original curves, parameters and vertices remain unchanged. Different nearby cap
Planes or merely near-equal radial axes cannot use this certificate. All extra
face-border scanning and predicate work shares max_junction_visits.

Regression fixtures use radius-one Cylinders at three different offsets. Their
stored branch points explicitly fail exact Cylinder membership, exercising this
new route. Clipping retains four endpoints with two original attachments each
and two finite length-five spans. Paired graphs, automatic pair discovery,
operand reversal, verified maps, both-wall reconstruction into six native
regions, persistence and source immutability are checked. A 1e-10 height mismatch
and a one-ULP change to one original Conic radius remain unresolved with no
partial output. This is a restricted constraint certificate, not a general
algebraic-point representation or an arbitrary surface intersection solver.
Whole-solid coverage/assembly and editor dispatch remain unfinished.

Verification: the expanded quadric program, three related native CTests and
ten background Blender checks passed. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
Nothing pushed.

## Curved cap borders through bounded conic sections

Plane/Cylinder periodic sections now accept elliptic Conic borders on the planar
face. They use the shared native Conic/quadric interval isolator for every curved
outer/hole border, then the existing complete event partition and both-face trim
queries select retained arcs. Boundary event output still includes discarded wall
seam contacts; only retained segments become cuts. Conic isolation work is passed
through both generator and periodic section results and shared across face pairs.

A radius-one circular cap offset by one unit retains an arc of native angular
length 2*pi/3. An intersecting quarter-radius Conic hole removes the middle of
that arc, leaving two retained spans. Two cap/side-wall pairs build shared native
Conic cuts under an exact aggregate isolation budget. A cap reconstructs into two
native regions and persists; operand/pair reversal is deterministic. Disabled,
starved, late aggregate and event limits reject atomically, preserving the source.
The standalone curve tests also cover tilted and affine transformed quadrics.

This removes the straight-border restriction for these supported section queries.
It does not resolve coincident cap faces, border/cut overlap ownership, arbitrary
vertex aliases, closed-solid cut completeness or curved Boolean editor dispatch.
The original cylinder-chain operation remains unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Exact generator endpoint meeting a Conic interior

Curved cut discovery can now retain an existing generator endpoint as a junction
in the interior of a transverse Conic cut. The root must equal an original Line
trim endpoint exactly, its stored native vertex must equal the represented root,
and original Line coordinate predicates must vanish. The point must also satisfy
the original Conic Plane and implicit ellipse exactly; the retained Conic angle
still needs the existing checked interior/range/correspondence rules. Near-end
interior roots are never snapped, and proximity alone supplies no identity.

The emitted event explicitly retains the Line endpoint vertex. Native graph
partitioning leaves that Line intact and splits the Conic using the same vertex,
without allocating a duplicate point. Work is charged to the shared junction
budget and later failure clears earlier events. A multiway candidate involving
an endpoint remains unresolved pending a joint attachment proof; it cannot enter
the older interior-event merge path and silently lose endpoint ownership.

Regression coverage uses the represented (3,4,0) point on a radius-five Cylinder,
with a Cylinder/Cylinder generator and a Plane/Cylinder Conic. It checks one
endpoint junction, three retained cut fragments, no extra vertex, persistence,
reversed Line traversal/cut order, immutable source, near-end interior rejection,
a one-ULP off-Conic endpoint rejection and bounded work. General unrepresented
endpoint witnesses, multiway endpoint identity, complete closed-solid assembly
and curved editor dispatch remain unfinished. The original cylinder-chain host
case still expects unsupported operation.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Generator endpoint identity from original surface constraints

The endpoint-to-Conic proof now has an alternate route when the stored point's
radial coordinates are rounded. The generator must have two incident Cylinder
supports, including the current shared face support. Recomputing their supported
parallel intersection must yield two transverse branches; the native Line must
have exactly one branch's original origin and direction coefficients. Numerical
proximity cannot substitute for this correspondence.

The entire native Conic must be a section of the shared Cylinder: differences
between its center/radial axes and the Cylinder's original center/radial axes must
be exactly parallel to the Cylinder axis. Original-coefficient cross-product
predicates verify this, without rounded subtraction. Axial terms in both radial
axes are allowed, covering supported oblique sections as well as flat caps.
Together the original branch and section constraints identify their common root
without requiring its stored radial coordinates to satisfy an exact ellipse
equation. This retains the support intersector's checked rounded-construction
policy; it does not add a general algebraic-point representation.

The preceding native endpoint equality, exact Line-coordinate and Conic-Plane
incidence, numerical angular correspondence, strict interior Conic ownership and
transversality checks remain required. All extra predicate and reconstruction
work uses the existing junction budget. Multiway endpoint joins and unsupported
surface/parameter frames remain unresolved.

Regression fixtures use radius-one Cylinders at offsets 1, 1.25 and 1.5, each with
flat and slanted sections. They explicitly exercise rounded radial points, reuse
the original endpoint, partition the Conic into two pieces without a new vertex,
and check persistence, reversed cut order/Line traversal and source immutability.
A one-ULP change to the native generator is rejected. Complete solid assembly,
arbitrary endpoint identities, general NURBS surface storage and curved editor
dispatch remain unfinished. The cylinder-chain host case remains unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Multiway endpoint junctions with one existing native vertex

Several individually proved generator-endpoint/Conic-interior discoveries can
now form one junction. Each incoming discovery first passes the existing exact
point or original surface-branch proof. Joining requires the same nonzero native
vertex ID and identical retained position. A bounded union retains every native
edge/parameter attachment and rejects any different parameter on a repeated edge.
Distinct vertex IDs and mixtures with an unproved interior event remain unresolved;
proximity still only finds candidates. This does not add vertex aliasing.

Repeated discoveries consume proof/attachment work but count as one output event.
The existing partition transaction uses that endpoint for every incident fragment.
Late budget exhaustion clears all earlier events. The older interior-event merge
path remains separate and cannot discard a known endpoint identity.

Six rounded-coordinate fixtures (three cylinder offsets, flat and oblique caps)
now include two generator trims sharing an original endpoint and a transverse
Conic. They exercise three original attachments at one event under max_events=1,
four joined native fragments, no duplicated vertex, persistence and discovery
order reversal. With cuts continued to the wall borders, the same graph rebuilds
the complete first wall into four native regions. Coincident but distinct native
vertex IDs reject, and a late proof-work limit returns no partial data. Source
geometry remains immutable. Whole closed-solid cut coverage/assembly, unknown
endpoint aliases, general NURBS surface storage and curved editor dispatch remain
unfinished; the original cylinder-chain host case is still unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Preserving an existing endpoint across discovery scopes

The shared reconcile_exact_cut_events routine now accepts a proved native
endpoint alongside interior cut attachments. It still requires an identical
edge/parameter shared by the discoveries. Endpoint IDs are collected from exact
native trim bounds, and an explicitly supplied event vertex must be backed by
such an attachment in that event. More than one endpoint ID rejects; no alias
is invented. The existing vertex position must equal the represented witness.

Every Line/Conic attachment still passes original-coefficient point incidence.
For a known endpoint, a Line in either discovery can supply the exact point for
Conic Plane/ellipse checks at nonzero angles; the ordinary interior-only route
retains its two-Line-discovery requirement. Native parameters stay in their
original trims, and numerical Conic-angle correspondence remains checked. The
result preserves both the first event ID and the existing endpoint vertex.
All validation and attachment scans use the shared visit budget.

This connects the existing planar mixed-stage and planar/curved scope joins to
native endpoint partitioning. The regression fixture uses a represented (3,4,0)
Cylinder point at a nonzero Conic angle, with one generator trimmed to end there.
Both scopes discover the junction, reconcile three original attachments and
partition five native fragments without duplicating its vertex. Coverage includes
inferred endpoint identity, invalid unbacked vertex IDs, persistence, work limits
and source immutability. The complete incident-face pipeline must reach its
remaining reconstruction/slit rejection under a one-event quota; this does not
publish an incomplete solid. General rounded witnesses across scopes, unknown
endpoint aliases, full closed-solid assembly, NURBS surface storage and curved
editor dispatch remain unfinished. The cylinder-chain host case remains unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Rounded endpoint identity across planar and curved discoveries

The shared cut-event join can now use the same original generator/section proof
as curved endpoint discovery when a represented point is not exactly on its
ellipse. The proof was moved to the internal generator_identity.hh helper so the
two paths use one implementation. It retains exact original radial/axial
constraints, matching regenerated Cylinder branch coefficients and bounded work.

This route requires one known native endpoint and an attached generator ending
at that vertex. Its two incident Cylinders must include the attached Conic's
Cylinder support. Every other attachment is still checked: exact Line coordinate
incidence, exact Conic Plane incidence, original trim ownership and numerical
angular correspondence. Different parameters on a repeated attachment or distinct
endpoint IDs remain unresolved. Each attached Conic must independently pass its
point or section proof; knowing one vertex does not exempt later curves.

Six fixtures use three ordinary unit-cylinder overlaps with flat and oblique
sections. Planar and curved discovery run separately on the supplied graph, then
join three attachments at the original rounded endpoint and partition five native
fragments without an extra vertex. Tests cover event order, persistence, late
work exhaustion, altered generator coefficients and immutable input. The added
planar Line has paired planar maps; no source surfaces are approximated or stored
curves converted. This is limited to matching original branch/section constraints.
General surface/curve families, unknown endpoint aliases, complete closed-solid
assembly and curved editor use remain unfinished. The original cylinder-chain
host case is still unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Exact corner aliases in complete Plane/quadric sections

Periodic Plane/Sphere and Plane/Cylinder section clipping can now join distinct
native corner vertices through a proved common intersection. First, all events
with the same existing vertex ID are collected, preserving every original border
attachment. A second bounded pass considers events at identical represented
positions. Both existing vertex positions must equal that point, and exact
original Plane and quadric predicates must put it on both cutting supports.

Every attachment must be a native Line trim endpoint whose stored vertex also
has that position. Exact original-coordinate expressions must agree at each
retained parameter. Unsupported borders, nonrepresentable constraints or any
mismatch reject instead of joining. Candidate position equality alone establishes
no identity. The canonical event retains all original endpoint attachments, so
the existing graph reconciliation transaction records/remaps the proved native
vertex aliases and checks against collapsing an original edge. Source geometry
is immutable, and failures clear the complete section output.

The optional proof shares BoundaryPlaneOptions.max_junction_visits across all
corner joins; zero disables new aliases and exhaustion returns Limit. Raw border
edge/event caps remain in force before coalescence. Regular material clipping,
paired map verification and complete incident-face reconstruction remain required.
No overlap, tangent or whole-solid ownership decision is bypassed.

The new fixture uses two distinct vertices for each represented (3,+/-4,0)
cap/wall corner. Eight boundary contacts coalesce into two events with four
original border attachments each. A paired native graph records two vertex
aliases and one Conic cut. The complete two-face pipeline rebuilds both the cap
and wall into two regions apiece (four faces total), with persistence, reversed
operand allocation and source immutability checked. A one-ULP vertex mismatch,
disabled proof work and exhaustion reject without partial results. Rounded corner
aliases, Conic/spline border ownership, full closed-solid assembly and curved
editor dispatch remain unfinished. The original cylinder-chain host check is
still unsupported.

## Exact zero-parameter Conic endpoints and curved corner borders

Native Conic/quadric root isolation now accepts a transverse trim endpoint at
parameter zero when exact original coordinates prove origin+u equals the stored
point and exact quadric predicates put that point on the support. The interval
search must first prove a monotone subinterval with a nonzero derivative and a
resolved other boundary. It then retains the proved endpoint as the only root
of that subinterval. Tangency, coincidence, other endpoint angles and unproved
incidence keep their earlier unresolved policy. The existing Conic/Conic search
shares the machinery but does not enable this endpoint exception.

The endpoint proof and its postchecks consume the existing Conic visit budget.
Original parameters, traversal order and root quotas are retained; later failures
clear all parameters. No endpoint is proximity-snapped. Plane/quadric corner
reconciliation also accepts such zero-parameter Conic border attachments, checking
original origin+u coordinates alongside the existing exact Line endpoint checks.
The original Plane/quadric point constraints and native vertex equality remain
required before any alias can enter the graph transaction.

A second cap fixture uses two native ellipse arcs and one straight chord. Its
corner points (3,+/-4,0) are parameter-zero endpoints on the respective arc frames.
Boundary discovery retains them, the corner proof joins the independently stored
wall/cap vertices, and complete two-face reconstruction produces four native faces
with persistence and unchanged source. Direct curve tests cover the transverse
endpoint, descending traversal, a one-ULP near-endpoint mismatch and exhaustion
inside the endpoint proof. The preceding straight-border fixture still checks
operand reversal, disabled/limited alias work and mismatched stored vertices.
This does not resolve arbitrary angular endpoints, rounded corner aliases,
spline borders, overlap ownership, full closed-solid assembly or curved editor
integration. The original cylinder-chain host case remains unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Native rational quadratic borders against affine quadrics

Added intersect_rational_quadratic_quadric for positive-weight native rational
quadratic Bezier trims in [0,1]. Original control points are projected through
interval affine-frame equations and retained in homogeneous Bernstein form.
The Sphere equation uses three coordinates and the Cylinder equation two;
sum(N_i^2)-W^2 gives a quartic numerator with its derivative. No ellipse fitting,
control-point rewrite, stored curve conversion or viewport sampling is used.

It shares the bounded transverse root search with Conics. Positive weights give
a whole-domain control-hull world-speed bound, used for root reconstruction
uncertainty. Transverse endpoints 0/1 are retained only when the original pole,
native evaluation and exact quadric predicate agree. Tangencies, unresolved trim
ownership, conditioning, invalid evaluation and exhausted budgets produce no
partial parameters. This remains numerical interval isolation under the existing
arithmetic assumptions, not an unrestricted exact-topology certificate.

Quadric face-boundary queries now accept RationalQuadratic edges and charge them
to the existing shared max_conic_visits budget, preserving its diagnostic field
name. The complete original outer/hole border scan and periodic section material
selection remain in place. Other spline curve families and general stored NURBS
surfaces remain unsupported here.

Direct tests cover four independently checked parabola/circle crossings, unequal
weights, descending traversal, excluded trims, spatial Sphere coordinates,
common affine transformation, exact pole endpoints, tangent rejection, invalid
weights/domains and visit/root exhaustion. A planar face with a rational straight
bottom border retains the expected finite spherical section arc and original
source data; aggregate curved-work exhaustion is atomic. This adds a rational
Bezier border primitive and clipping support, not complete NURBS surface Boolean
assembly or editor dispatch. The original cylinder-chain host case is unfinished.

Rational root reconstruction additionally encloses the original homogeneous
Cartesian curve at each rounded parameter. It checks the actual returned 3D
point against that enclosure, combining evaluation error with root-bracket
uncertainty. Constant control coordinates retain their exact constant bounds;
proved native pole endpoints need no approximate reconstruction. A translated,
scaled fixture near coordinate 1e18 rejects with no roots when representable
world spacing cannot meet the requested tolerance. This prevents a precise
parameter bracket from disguising an inaccurate Cartesian evaluation.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Stored one-span quadratic NURBS borders in their original knot domains

Added intersect_quadratic_bspline_quadric for stored degree-2 rational B-spline
curves with three poles and one clamped knot span. It uses an arithmetic view of
the original Bezier control net, while all returned parameters and Cartesian
checks use the native edge domain and spline evaluator. Knots, poles, weights,
curve kinds and stored parameter maps are never rewritten. Other spline layouts
are explicitly unsupported; they are not silently truncated to a single span.
Layout checks precede bounded payload validation, avoiding scans of unsupported
large control nets in this specialized entry point.

The shared homogeneous quadric equation receives an interval affine mapping from
native knot parameters to the Bezier span coordinate, formed from the original
knot endpoints. Derivatives and whole-domain world-speed bounds include that
parameter scale. Exact original pole endpoints may retain their native knot
parameters; interior roots require strict trim ownership and combined world
evaluation/root-bracket error bounds. Native parameter spacing that cannot meet
tolerance returns Uncertain without partial roots. The same numerical interval
assumptions and shared max_conic_visits budget apply to these borders.

Direct regressions compare four weighted-curve crossings in native domains 2..7
and -3.25..-0.875, including descending traversal, subtrim exclusion, pole endpoint
ownership, immutable payloads, work limits, unsupported multiple spans and coarse
native parameter resolution. A planar source face with a stored NURBS bottom
border retains two original-parameter contacts and the expected finite spherical
section arc, with original data and native persistence checked. This connects a
limited real stored NURBS curve layout to boundary discovery and clipping; it is
not general NURBS surface storage or complete NURBS Boolean assembly. Multiple
spans/degrees, broader endpoint ownership, full closed-solid assembly and curved
editor dispatch remain unfinished. The original cylinder-chain case is unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Multiple stored quadratic NURBS spans and shared-knot ownership

Added intersect_bspline_quadric for clamped positive-weight degree-2 B-splines
with multiple nonuniform/repeated knot spans. Homogeneous de Boor extraction
retains interval Bernstein coefficients for local quadric coordinates, world
coordinates and weights on every span. It does not fit curves, insert stored
knots or round an extracted control net back into native data. Original native
parameters, control points, knots and parameter maps remain unchanged.

Each span gets a positive-weight control-hull speed bound in its original knot
scale. Complete transverse root isolation and native Cartesian reconstruction
are checked before results are retained. Root, span and visit limits are shared
over the entire curve; raw boundary queries charge the existing curved-work
budget and output-event quota. One-span inputs retain the earlier fast path.
The input-control-net cap bounds validation work for unsupported large layouts.

A shared double-knot pole root can be retained when original pole/quadric
incidence is exact and native evaluation agrees. When inside the queried edge,
both incident spans must independently prove nonzero derivatives with the same
crossing sign. Their common native knot parameter produces one root, including
under a one-root output quota. Opposite signs at a knot are an unresolved touch;
unknown/simple-knot root ownership, unclamped ends and higher degrees remain
unsupported. Neighboring distinct roots are never proximity-welded.

Tests cover simple and nonuniform spans equivalent to an independently checked
parabola, eight crossings over two spans, unequal weights, 3D Sphere coordinates,
descending/subset trims, shared-knot crossings, knot touches and late aggregate
work/root/span exhaustion. A stored two-span NURBS border clips a bounded planar
face correctly, including reversed traversal, native parameters and persistence.
Source data remains immutable. General NURBS surfaces, broader knot ownership,
closed-solid assembly and curved editor dispatch remain unfinished; the original
cylinder-chain host case is still unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Stored NURBS borders through cubic degree

The multi-span quadric intersector now handles clamped positive-weight stored
B-splines of degrees 1, 2 and 3. A shared degree-aware homogeneous de Boor and
Bernstein evaluator replaces the quadratic-only coefficient layout. Quadric
numerators can have up to 2*degree roots per span, including six for cubic spans;
aggregate curve quotas still apply. The world-speed bound uses 2*degree times
the positive-weight control-hull bound in the original knot scale. The degree
cap keeps per-node and per-span work bounded without changing stored curve data.

Fully repeated interior knots identify their original pole at every supported
degree: single knots for degree 1, double for degree 2, triple for degree 3.
Exact pole incidence and consistent one-sided transverse derivatives remain
required for an interior shared root. Other ambiguous knot/endpoint ownership,
coarse parameter/world precision and quotas continue to fail atomically. Native
pole endpoint checks, traversal order and source-data immutability are preserved.

New direct fixtures cover six cubic crossings checked against an independent
sextic equation, unequal weights, cubic knot insertion equivalence, descending
trims, non-unit native knot domains, 3D Sphere coordinates, triple-knot ownership,
root exhaustion and degree-one rational curves. A native cubic NURBS border
passes complete boundary discovery and finite planar-face section clipping with
save/reload and unchanged source payload. Existing quadratic multi-span, Conic,
corner and graph reconstruction checks remain in the native regression programs.
This broadens curve-border intersection support; it does not add stored NURBS
surfaces, arbitrary degree/knot ownership, full closed-solid assembly or curved
editor dispatch. The original cylinder-chain operation remains unfinished.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Smooth and partially repeated knot crossings from exact curve equations

Interior knot ownership no longer requires an original control pole. A bounded
exact-expansion homogeneous de Boor evaluator retains rational node denominators
from the original knots and weights, avoiding rounded divisions. At a native
span endpoint it substitutes the resulting homogeneous point directly into the
original affine Sphere/Cylinder equation. Cofactors, determinant, origin shifts
and squared residual use original coefficients; only an exact zero establishes
the knot root. Arithmetic range/expansion failure stays Uncertain. Every exact
product and accumulation shares the curve's existing visit budget.

Known pole knots retain their simpler proof. At other knots, each incident span
must still prove a nonzero derivative with the same crossing sign. One original
native knot parameter identifies the shared result. "Exact" now describes that
parameter, not necessarily its Cartesian coordinates: all returned points pass
world reconstruction checks, including knot roots. Known poles use their actual
pole coordinates; other knot points use the interval homogeneous world enclosure.
Large-coordinate reconstruction can therefore reject an exact parameter root.

New tests cover a smooth quadratic knot at true point (3/5,4/5), whose stored
Cartesian evaluation explicitly fails exact point-on-quadric membership. The
original homogeneous curve equation proves its crossing, which is retained once
under a one-root quota and reversed traversal. Cubic simple/double knot cases,
a weight perturbation, aggregate work exhaustion, source immutability and
unrepresentable world accuracy are checked. A planar NURBS-border face finds the
same interior knot and retains the expected complete spherical section arc,
with persistence and atomic work-limit failure. Tangencies, unresolved incidence,
higher curve degrees, NURBS surface storage, closed-solid Boolean assembly and
curved editor dispatch remain unfinished. The cylinder-chain case is unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Native rational edge endpoints inside knot spans

Native RationalQuadratic and supported degree-1..3 B-spline trims now retain a
transverse endpoint crossing inside a knot span when the original homogeneous
curve equation proves exact Sphere/Cylinder incidence. The bounded exact de Boor
predicate used for knot roots now also accepts the original edge trim parameter.
A single rational quadratic span uses the same predicate through an arithmetic
view of its original poles, weights and knot domain. No stored knot insertion,
curve fitting, parameter normalization or Cartesian point snapping occurs.

Only original trim endpoints and span boundaries can use this exception. Root
isolation must still prove a monotone interval with a nonzero derivative and a
resolved opposite endpoint. Shared interior knots still need consistent proofs
from both incident spans. A retained trim endpoint only requires the part of the
curve inside its native edge. All returned Cartesian points, including original
pole endpoints, pass the world evaluation tolerance. Exact parameter identity
does not excuse unrepresentable world coordinates. Products and accumulations
share the existing aggregate curved-work budget; late failure clears all roots.

Direct regressions cover the true rational point (3/5,4/5), whose native Cartesian
evaluation is explicitly not exactly on the unit quadric. Both halves retain the
same original endpoint parameter, including reversed traversal, non-unit knot
domains, single/multiple spans, linear/cubic curves and the specialized quadratic
entry point. Nearby perturbed endpoints are not snapped; excluded roots, work
exhaustion, source immutability and large-coordinate reconstruction are checked.

Three planar-face fixtures use the actual native partition_edges transaction to
split a rational quadratic, one-span NURBS and multi-span NURBS border inside a
span. Both replacement edges retain their original curve and shared vertex. Border
discovery keeps both endpoint attachments; section clipping must canonicalize
that existing vertex once and retain the independently expected spherical arc.
Native persistence and late aggregate failure are checked. This supports reuse
of exactly provable trimmed borders; arbitrary approximate endpoint roots,
tangencies, general NURBS surface storage, full closed-solid Boolean assembly
and curved editor dispatch remain unfinished. The original cylinder-chain host
case is still unsupported.

Verification: five native test programs and ten background Blender checks passed.
The new direct endpoint regression was first confirmed failing against the old
implementation. Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`;
whitespace checks passed. Nothing pushed.


## Diagonal border provenance and original-surface search

Parallel-cylinder cap identity now uses the original regenerated intersection
branch rather than requiring rounded branch coordinates to satisfy an exact
auxiliary radical-Plane equation. If the auxiliary Plane itself is not
representable, complete border discovery queries the original opposing Cylinder
surfaces under shared isolation limits. Original native geometry remains
unchanged. Generator junction and isolation work is charged to aggregate graph
budgets. See `CYLINDER_BORDER_PROVENANCE.md` for proof requirements and limits.
Diagonal/translated pair and repeated-operation regressions, plus an actual
three-body diagonal editor test, cover the new behavior. General NURBS surfaces,
rotated/oblique cuts and some overlapping multiway/scope cases remain unfinished.


Verification for diagonal border provenance: all 29 native CTest programs passed
(261.64 seconds), including the added diagonal/translated set-membership,
persistence, display-closure, shared-work and repeated-operation regressions.
All 23 background Blender checks passed (23.895 seconds), including the new
three-cylinder diagonal Union with independent expected volume, selection,
movement and native save/reload. Existing editing/primitive compatibility,
undo/redo, cap extrusion and failure replay checks also passed.

Blender, replay and every native test executable were rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin`. Changed-file and git diff whitespace
checks and Python compilation passed. Source data remains immutable in the new
success/failure tests. This does not resolve every multiway overlap: the tightly
overlapping (.5,.3) repeated-three-body probe still reports unresolved cross-scope
cut identity, while the tested diagonal (1.25,.5) sequence succeeds. Broader
rotated/oblique cuts, general tangent ownership and stored general NURBS surfaces
remain unfinished. The fresh-primitive editor compatibility route is unchanged.
Nothing pushed.
