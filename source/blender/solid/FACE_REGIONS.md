# Native face construction from resolved boundaries

`build_planar_regions` and `build_planar_regions_batch` turn already resolved,
classified planar material borders into native `Face` records. The source model
already contains their edges, vertices and support curves. The builder projects
boundaries into the plane chart, invokes shared material-loop grouping, and
creates the corresponding outer/hole topology.

All existing geometry is retained. No source face is implicitly deleted. Input
boundaries must be simple, disjoint and noncrossing, with material on the left
in the support chart. Intersection discovery, face/operand classification and
reconciliation of geometric crossings/touches are upstream requirements. This
is neither a closed-shell certificate nor a complete Boolean solver.

The builder preserves source edge/vertex/surface identities, original curve
parameters and native geometry kinds. Optional stored per-occurrence UV curves
use affine projection into the plane, preserving spline poles, knots and weights.
Existing parameter curves are checked and retained, including their own tolerance.
World correspondence tolerance is converted into a conservative chart tolerance
using the inverse plane-frame scale. Face orientation is supplied explicitly;
it does not alter the chart's material-boundary convention.

The result contains new face IDs and batch offsets associating each request with
its faces. Existing source groups and faces are preserved; newly constructed
regions have independent group IDs (zero). Source-face ancestry and material/UV
transfer still need a higher-level operation history map.

## Transaction and limits

Batch construction validates the source once, copies it once and validates the
completed result. A failed later request returns no model from earlier requests.
No partial result is published. Request count, boundary count, arc count, winding
work and identity allocation are bounded. Unsupported supports, bad references,
invalid UV correspondence, unresolved grouping and identity overflow fail explicitly.
Empty inputs preserve the source and return no new faces.

The planar parameter-curve factory now also accepts already validated curve/edge/
plane definitions, avoiding full-model validation per projected boundary. Its
original Model-based wrapper still validates source data.

## Production integration

The native planar Boolean assembler now builds all its support planes and native
edge loops, then submits one face batch. Shared reconstruction replaces the old
face-creation loop and hole assignment. This avoids a separate full-model copy
and validation for each plane. The legacy adapter omits newly stored UV curves,
so ordinary planar results remain accepted by current editing/display paths.
The general builder can retain that data for the future trimmed-face pipeline.

The new tilted/sheared plane checks found a source-validation bug: after validating
a spline's actual poles, the old planar check fell through into checks for its
unused analytic fields. This falsely rejected valid spline faces on translated
or tilted planes. That fallthrough is now fixed.

## Checks and remaining work

`solid_face_regions_test` covers all five native curve kinds on a translated,
tilted/sheared plane, both face orientations, preservation of topology and UV
parameterization, persistence, immutable inputs, legacy output policy and
retention/rejection of supplied parameter curves. Nested annuli/islands and
multiple support charts check ownership and batch offsets. Later-request failure,
empty transactions, missing data, invalid nesting, work limits and identity
overflow are covered.

Native curved support UV correspondence and bounded sphere/cylinder chart
construction have since been added; see `CURVED_PARAMETER_CURVES.md`.
Classification of raw arrangement cycles, periodic stitching, surface intersection
completeness, shell reconstruction and stored NURBS surfaces remain unfinished. This change does not make the previously reported
curved Boolean chain succeed.

Shared UV joins include both neighboring correspondence errors plus source join
roundoff. A regression checks valid parameter curves shifted to opposite sides
of the same spatial vertex. Verification: all 21 native Solid test programs and
nine Blender Boolean host checks passed. Blender and the replay utility were
rebuilt in `/home/molotovgirl/Desktop/build_linux`.

## Constructing all regions of a resolved graph

`build_face_partition` connects `partition_uv_regions` to native face construction.
Its graph contains one occurrence of each native edge, including the already
partitioned source boundaries and interior cuts. Arc ordering and input reversed
flags do not classify material. Plane UV curves may be projected; curved inputs
must supply verified UV curves within a supported regular sphere/cylinder chart.

Every bounded arrangement region becomes a native face, with its disconnected
inner cycles as holes. The two sides of an interior cut use the very same native
edge with opposite coedge traversal, preserving its curve support, parameter
interval, endpoint identities and UV payloads. No duplicate cut geometry or
sampled replacement is constructed. Existing source faces are retained, group
metadata defaults to zero, and face orientation uses the request option. The
batch implementation uses `FaceRegionRequest::partition_graph` and retains its
immutable validation, global work limits and atomic failure behavior.

This output is deliberately intermediate. It includes interiors of source voids
as bounded regions too. Source-trim filtering, other-body classification, shell
ownership/sewing, attribute transfer and operator publication remain required.
Full wraps, sphere poles, slits and unresolved graph events remain unsupported.

Native checks construct two adjacent faces sharing a spline cut on a tilted,
sheared plane, and inner/outer faces on sphere/cylinder charts. They check edge
identity, opposite traversal, retained UV payloads, source immutability, native
storage round trips, all five curve kinds, duplicate-edge rejection and work
limits. These checks do not enable new Boolean dispatcher surface combinations.

The intersection-graph checks also pass resolved edge/vertex events and native
Line/Cubic/RationalQuadratic/BSpline cuts through one batched reconstruction on
two perpendicular planes. Each plane produces two pieces, all retaining the
same 3D cut edge and its original per-face parameter curves. Reload retains the
result. Original faces remain in this intermediate model; the four incidences
are not asserted to form a closed Boolean shell.

Verification on 2026-11-11: rebuilt Blender and all 23 native test programs;
all 23 CTest programs and nine existing Blender host integration checks passed.
The build remains `/home/molotovgirl/Desktop/build_linux/bin/blender`.
No new Boolean operator surface combinations are enabled by this stage.

## Splitting a source face while retaining its holes

`split_face_regions` now combines a source face's remapped original boundaries
with supplied already reconciled cut coedges. Graph mode can also name a
`FaceRegionRequest::source_face`; all of that face's trim edges must exist in the
graph on the same support. The common builder maps those source trims into UV
arcs and calls `partition_trimmed_uv_regions` before native face construction.
It appends only source material, avoiding new faces inside original holes or
outside the original face. The convenience split function preserves source face
orientation. Existing faces and wire geometry remain in the intermediate model;
new face groups still default to zero pending attribute/history integration.

The split remains immutable and atomic, and retains native cut-edge identities,
UV curve payloads and original intervals. It currently accepts the same planar
and bounded regular sphere/cylinder charts as the face builder. Sphere poles,
full periodic wraps, slits and unresolved graph events still need additional work.
It does not classify against another body or sew/publish a Boolean shell.

Checks split bounded sphere/cylinder source faces with holes, including one cut
inside material and another entirely inside a void. Exactly the two material
pieces survive, with original orientation and persistent geometry/UV data. Planar
checks discard cuts entirely within a source annular hole and reject omitted
source trim boundaries. The event-to-cut-to-face integration checks now include
source-face material filtering on both incident planes for all four native cut
support fixtures. Source models remain unchanged; save/reload retains the pieces.

Verification after source trim integration (2026-11-11): rebuilt Blender/replay
and all native targets; all 23 native CTest programs passed (13.19 seconds), as
did nine existing Blender host checks. `git diff --check` passed. The executable
remains `/home/molotovgirl/Desktop/build_linux/bin/blender`. No new Boolean
operator surface combinations or general cylinder-chain support are enabled.

## Optional interior points on native face pieces

`FaceRegionOptions::generate_witnesses` enables verified UV interior points during
construction. Partition/grouping and all witness trials share the request's visit
budget and the batch's global budget. Returned `FaceRegionResult::witnesses` pairs
each opting-in face identity with its UV point and analytic world position on the
supported Plane/Sphere/Cylinder surface. These are transient construction records;
they do not alter the persistent Model schema or artist texture UVs. Requests
without this option do not run the point search. A later failed search/evaluation
returns no partial model or witness records.

Native checks request points for neighboring planar faces sharing a spline cut
and for source-filtered sphere/cylinder pieces with holes and reversed orientation.
Points avoid source holes, refer to the correct new faces and agree with the
independent parametric support evaluator. Native source geometry/UV data still
survive save/reload. World-distance clearance and opposite-body classification
are not inferred from chart clearance. A whole-face keep/discard decision requires
complete intersections and boundary/coincidence handling before publication.

Verification after optional witness integration (2026-11-11): rebuilt Blender,
replay and all native targets. All 23 native CTest programs and nine existing
Blender host integration checks passed; `git diff --check` passed. The executable
remains `/home/molotovgirl/Desktop/build_linux/bin/blender`. The general Boolean
operator and the cylinder-chain example are still unfinished.

## Opposite-body queries for constructed face points

`classify_face_witnesses` now connects construction records to the existing native
closed-body point classifier. It requires one original generated witness per new
face, validates source topology/references, checks analytic cached positions, and
returns point states in construction face order even if witness records were
reordered. Missing/duplicate face or witness identities, stale cached positions,
unsupported opposite geometry or failed queries return no partial classifications.
The caller must use an unaltered construction result: cache validation does not
repeat the interior-witness proof or certify arbitrary caller-modified metadata.

`classify_body_points` prepares selected opposite face supports and closure once
for the batch. It retains the existing ray parity/contact logic, tolerance policy
and retries, preserving Inside/Outside/Boundary/Uncertain separately. Every point
is checked before queries start. Empty batches still check opposite body and
policy; batches are capped at 131072 points. The single-point API delegates to
this common implementation so the existing classification regressions exercise
it as well. Supported opposite geometry is still Plane/Cylinder/conic Extrusion
with Line/Conic trims. This does not expand general curved/NURBS classification.

Checks connect generated spline-bounded planar pieces to a closed opposite solid,
verify independently known chart-coordinate point membership and stable face
identity/order, and reject missing, repeated or stale construction records. Batch
checks cover mixed definite/contact/uncertain states, a bad later point, absent
or repeated opposite faces, point limits and empty unsupported-body queries.
The spline fixture deliberately does not assert a complete intersection with the
opposite solid: its classifications are POINT states only. Whole-face selection,
coincident boundaries, shell sewing and Boolean publication are still pending.

Verification after opposite-body point-query integration (2026-11-11): rebuilt
Blender/replay and all native targets. All 23 native CTest programs and nine
existing Blender host integration checks passed. `git diff --check` passed. Build
location remains `/home/molotovgirl/Desktop/build_linux/bin/blender`. No general
Boolean dispatcher or cylinder-chain coverage is enabled by these point queries.

## Reconstruct incident faces from shared cut graphs

`split_intersection_faces` now takes an already resolved `IntersectionGraphResult`
and one request per incident source face. It gathers each remapped outer boundary,
all holes and all shared cut incidences, preserves the original face orientation,
and calls the existing batch region builder once. Requests provide individual
regular charts and region options; output offsets follow their order. The source
graph and original faces remain intact. Checked maps and native edge geometry
are retained by every new occurrence.

Requests must cover every incident face exactly once. Missing or repeated faces,
inconsistent cut-edge records, one-sided cuts and repeated seam occurrences fail
explicitly. Limits are 4096 faces, 131072 cuts and 1048576 total boundary/cut arc
occurrences, in addition to existing region/fitting budgets. A later region
failure returns no earlier pieces. Crossings, overlaps, tangent junctions and
slits still need upstream resolution; completeness is a caller precondition.
This function does not infer a complete graph from isolated face-pair proposals.

`solid_intersection_graph_test` connects native line, cubic, rational quadratic
and B-spline cuts through event reconciliation to this entry point. Each of two
incident planes becomes two faces sharing the original cut edge in opposite
directions. Output matches independently assembled batch requests; witnesses,
save/reload, source immutability and later-policy/metadata failures are checked.
Final whole-region opposite-body classification, original-face retirement and
shell assembly remain separate; this entry point does not enable the general
Boolean editor path or repeated cylinder unions.

Verification: rebuilt Blender plus the spline-plane, intersection-graph and
face-region native targets in `/home/molotovgirl/Desktop/build_linux`. All three
targeted CTest programs passed (32.05 seconds). The intersection-graph program
was rebuilt and passed again after adding opposite source-face orientation
coverage. Nine Blender host checks passed (0.997 seconds for the Python suite),
and `git diff --check` passed. These checks cover this intermediate construction
step, not complete general curved Booleans or interactive performance.


## Automatic planar face-group reconstruction transaction

`split_planar_face_groups` now connects exhaustive operand pair collection,
shared boundary-event/cut graph construction, native line-cut crossing discovery,
cut subdivision and all incident face-region reconstruction. Its options retain
the existing bounded stage policies and require matching positive world distance
tolerances. The final fragment count must also fit max_cuts. No intermediate
model escapes if collection, graph construction, crossing discovery, subdivision
or reconstruction fails. Empty cut collections return the unchanged native model,
no replacement requests and offsets={0}. Discovery/crossing policy validation
still runs on the empty path. Region visit policy is checked before discovery.

The result contains one final region model, sorted source face IDs corresponding
to offsets, final shared cuts and source-cut-to-fragment mappings. Boundary-event
changes and subsequent cut-junction changes retain separate vertex, alias and
edge-partition provenance; their IDs refer to successive stages, not a flattened
history. Faces without cuts remain in the model and need no replacement interval.
Original affected faces also remain until later Boolean membership/retirement.
No stored curves, artist UVs or original supports are refit or sampled to assemble
this transaction. Optional region witnesses retain their point-only contract.

The integration regression uses three open planar patches with shared native
boundary endpoint identities. Two cross-group sections cross at one interior
junction. Expected output is four quadrants on the first patch and two pieces
on each opposing patch: eight faces, four cut fragments and one new junction.
It checks independently connected stages, operand/order reversal, provenance,
persistence, witnesses and immutable input. Empty intersections return unchanged
source, while pair, junction work, fragment and region limits fail atomically.
Mismatched stage distance tolerances are invalid. Open patches isolate the local
transaction and do not establish closed-body Boolean correctness. Coincident and
overlapping cuts, slits, curved supports, body membership and shell assembly
remain outside this transaction's resolved scope.

Planar pipeline verification: rebuilt Blender and the four affected native targets
in build_linux. All four targeted CTest programs passed (32.94 seconds), including
the full collection/crossing/subdivision/reconstruction fixture and late failures.
All nine Blender host checks passed (0.982 seconds for the Python suite).
`git diff --check` passed. No warnings were reported in the final incremental
build log. Blender remains `/home/molotovgirl/Desktop/build_linux/bin/blender`.
These checks establish the stated local planar reconstruction behavior, not
closed-body Boolean membership or repeated-cylinder union support.


## Complete operand candidate lists after planar splitting

`PlanarFaceGroupRegions::operands` now records every candidate face for each of
the two input operands. An `OperandFacePiece` stores its current face ID and
original source-face ID. Each original contributes either its entire reconstructed
region interval or itself if no cut affected it. Old faces replaced by new pieces
are excluded from candidate lists but remain in the intermediate model for later
retirement. Untouched faces may already have remapped boundary edges from the
shared topology transaction; their face identities remain stable. Faces outside
both operand inputs stay in the model without entering either candidate list.

Candidate order is deterministic: original source IDs sorted within each operand,
then construction order within that source's region interval. Reversing operands
swaps ownership lists while preserving the native region model. An empty cut batch
returns both original operand lists rather than losing ownership. A reconstructed
source with no retained region is rejected instead of silently disappearing.
The new max_faces option (1..131072, default 131072) bounds both candidate lists
in aggregate, counting untouched faces as well as new pieces. Exhausting it at
any point returns no partial result. This is an output cap; each construction
stage retains its own existing work cap.

Regressions verify four pieces from each operand at an exact combined face cap,
source ownership for all eight pieces, exclusion of replaced originals and native
face lookup. Reversed operands swap these tags exactly. A mixed split/untouched
operand contributes five versus four candidates while retaining identical native
region geometry. Nine candidates fail an eight-face cap. Empty intersections
preserve input ownership but still obey face caps and reject invalid limits.
Ownership is construction metadata, not inside/outside classification or a stored
history format. Whole-region membership, old-face retirement and final shell
assembly remain unfinished.

Operand ownership verification: rebuilt Blender and all four affected native test
targets in build_linux. All four targeted CTest programs passed (33.01 seconds),
including exact/overflow aggregate face caps, untouched geometry, ownership tags,
operand reversal and empty intersection behavior. All nine Blender host checks
passed (0.891 seconds for the Python suite). `git diff --check` passed. No warnings
were reported in the final incremental build log. Blender remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Whole-face membership,
closed-solid Boolean assembly and repeated cylinder unions remain unfinished.


## Closed operand topology mode

`PlanarFaceGroupRegionOptions::require_closed_operands` opts into closed manifold
topology checks before intersection work and after complete candidate collection.
The existing native face assembler verifies paired/oppositely oriented edge uses
and connected corner fans for each operand independently. The operands are not
combined into one assembly during this check: shared cut edges occur on both
objects before Boolean selection. A later failed check returns no result.

Input connected-component counts are retained and must match the corresponding
post-partition shell counts. `PlanarFaceGroupRegions::operand_shells` reports the
post-partition candidate face IDs by component only in this opt-in mode. The
original geometry remains in the region model; the topology-only assembler's
pruned copies are temporary verification inputs and are not substituted for it.
Empty intersection batches undergo the same before/after checks and return both
shell lists. Default open-patch construction behavior remains available.

The closed regression builds tetrahedra from four planar triangular faces with
shared native edge/vertex identities. One translated operand intersects the
other across three sections. The expected local partition contains eight new
face regions and three cuts; complete operands retain five and seven faces,
respectively, with one closed connected component each. A volume diagnostic
compares each operand before/after with its known 64/6 volume. Reversed operands,
disjoint closed inputs, missing input faces, inconsistent orientations, native
persistence and source immutability are covered. These are topology/volume
regressions, not a proof of embedding, self-intersection freedom, containment,
whole-face membership or a completed union/intersection/subtraction. Cavity
ownership and final shell selection remain separate work.

Closed-operand verification: rebuilt Blender and all four affected native test
targets in build_linux. All four targeted CTest programs passed (32.48 seconds),
including intersecting closed tetrahedra, preserved topology and volume diagnostics,
operand reversal, disjoint inputs and invalid input boundary/orientation checks.
All nine Blender host checks passed (1.013 seconds for the Python suite).
`git diff --check` passed. No warnings were reported in this incremental build.
Blender remains `/home/molotovgirl/Desktop/build_linux/bin/blender`. This tests
closed operand partitioning, not a finished Boolean or cylinder-chain union.
