# Native assembly from shared intersection topology

`assemble_native_faces` assembles selected faces from one reconciled source Model.
It preserves native identities, supports, trimmed parameters, spline payloads and
per-coedge UV data. It does not use the legacy sew helper's proximity merging or
curve matching, and it does not reparameterize or snap source geometry. Shared
edges and vertices must already have been reconciled by the intersection graph.
Equal coordinates with different native IDs remain different topology.

Closed mode requires each retained edge to have exactly two uses, with opposite
coedge sense multiplied by Face::orientation. Open mode allows a single edge use,
while retaining opposite-orientation and manifold-fan checks. Face corners are
joined across paired physical edge endpoints, including closed edges and repeated
seam occurrences. Every native vertex must have one connected corner fan; an open
border vertex must have zero or two boundary ports. Two closed components sharing
only a native vertex therefore fail despite all edges individually having two
uses. Slits/nonmanifold contacts must be resolved upstream.

Connected face components are returned as shell ID lists. These establish edge
connectivity, not outer/cavity ownership, geometric embedding or nonzero volume.
Self-intersection, coincident shells and set membership need separate geometric
checks. No new operator path or general Boolean completeness assertion is enabled.

Unused edges, endpoint vertices, surfaces and curves are removed. Surface profile
curves remain even when not directly referenced by a retained boundary edge.
Logical face groups retain their original anchor if it survives; otherwise the
lowest surviving member becomes the anchor. Selection now uses the same group
repair, avoiding an invalid reference when its former anchor was discarded.
Other face metadata and IDs remain unchanged. No new IDs are allocated; next_id
is retained. Empty assembly has no geometry or shells. Source/output validation
uses validate_source, so extended curve/UV data do not enter a legacy display gate.
Inputs remain immutable, later failures return no partial result, and policy caps
are 131072 faces and 1048576 coedge occurrences.

Checks extend solid_face_selection_test and solid_face_regions_test:
- Contained-box union/intersection and subtraction cavity retain independently
  known volumes, orientation, closed incidences, UV pointers and save/reload data.
- Disjoint shells stay separate; empty assembly prunes all unused geometry.
- A conic cylinder exercises seam occurrences and closed native edges.
- A closed body with a native spline edge preserves its immutable spline payload.
- Shared spline-cut planar faces and bounded sphere/cylinder patches retain UV
  boundaries and holes in open mode, and fail closed mode as expected.
- Missing/duplicate faces, open boundaries, inconsistent edge directions, three
  edge uses, vertex-only shell joins, limits and absent group anchors are covered.

General intersection discovery, complete uniform region classification, periodic
chart reconstruction, stored NURBS face surfaces and geometric shell ownership
remain unfinished. The motivating cylinder-chain Boolean is still unsupported.

Verification (2026-11-11): rebuilt Blender/replay and all native targets. All 24
native CTest programs and nine existing Blender host integration checks passed.
`git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. General Boolean operator
integration and the cylinder-chain example remain unfinished.

## Atomic internal planar Boolean operation

`boolean_planar_face_groups` connects the native planar discovery, event graph,
mutual cut partition, face reconstruction, whole-region classification, selection
and closed native assembly stages. Inputs are two nonempty disjoint face-ID groups
in a shared immutable Model and an explicit Union/Subtract/Intersect operation.
`PlanarBooleanOptions` contains partition and classification limits; mandatory
closed-input topology checks and the supported boundary-contact proofs are enabled
by the operation. Partition and classification world-distance tolerances must
match, and the partition's own three-stage tolerance agreement still applies.

Every candidate from both operands is classified against the other's complete
candidate boundary. Unresolved membership is rejected by selection, with a stage
prefix in the error. Only after both classifications and final closed assembly
succeed is a pruned NativeFaceAssembly returned. Empty intersection is a successful
empty assembly. Unrelated source geometry is omitted, as in native selection and
assembly; object combination and native ID remapping are upstream responsibilities.
No intermediate partial result or source mutation is published on any failure.

This is an internal supported planar operation, not an unrestricted CAD Boolean
or an editor dispatcher. Pair discovery still rejects unresolved coincidence,
tangency and overlapping cut configurations. Classification remains sufficient
rather than exhaustive, with exact straight-border halfspace/convex-hole proofs
and conservative general-border bounds. Stored curved supports and general NURBS
faces are outside this entry point. Valid embedded input remains an assumption;
closed topology does not certify geometric self-intersection or cavity ownership.

Regressions call the atomic entry point for overlapping tetrahedra under all
three operations and check closed shells against independently derived volumes.
A union result is reused as the first operand against a third overlapping solid
for union, intersection and subtraction; each chained result is checked for one
closed shell, analytic volume, persistence round-trip and source immutability.
The fixture's first and third solids are disjoint, making the chained union
volume 3*(64/6)-2*(1.75^3/6) without a triple-overlap term. The operation also
covers contained operands (including subtraction's two shell boundaries), disjoint
union components, successful empty intersection, mandatory closed-input rejection,
inconsistent policies and atomic classification-cap failure. These are supported
planar examples, not a claim of unrestricted chaining or curved Boolean support.

Atomic-planar verification: rebuilt Blender and intersection-graph, face-selection
and face-region test targets in build_linux. All three CTest programs passed
(41.38 seconds total), including atomic and chained operations, analytic volumes,
storage and failure cases. All nine Blender host checks passed (0.981 seconds for
the Python suite). `git diff --check` passed. Application path remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing was pushed.

## Solid editor adapter for planar regions

The existing `boolean_bodies_result` planar/straight-border branch now attempts
`boolean_planar_face_groups`. A successful result is reported through the distinct
`planar_regions` kernel path. If that operation cannot resolve a configuration,
the established planar solver remains the fallback and reports its existing path.
Curved routes and the existing stored-map/B-spline input gates remain in effect.
The supported new route is therefore reachable through the existing Solid solver.

For this map-free, straight-border planar editor input, the adapter removes only
derived output coedge parameter curves after the rich internal operation has
completed its proofs and assembly. Those affine maps can be reconstructed from
the unchanged native Line curves and Plane supports. IDs, edges, vertices, trims,
holes and support geometry are preserved. The internal rich operation retains
all its parameter maps. Final editor representation and closed-boundary validation
still run before result publication; arbitrary curved/NURBS data is not passed
through this adapter. The new solve is included in the partition/classification
stage timing, with the existing reconstruction timing retained for compatibility.

Editor verification: rebuilt Blender, replay tool and the intersection-graph,
Boolean-contract and native-Boolean regression programs. All three programs now
pass. The broader Boolean test exposed its volume helper ignoring Face::orientation;
that helper now applies the stored orientation in its independent boundary-volume
sum, matching native B-rep semantics. Existing display/manifold/volume regressions
then passed. The ten Blender host checks passed (1.161 seconds), including a new
nested-box union followed by selecting/extruding the top face and save/reload.
Kernel traces confirm `planar_regions` for that union and the existing through-hole
subtraction/reload test. Final `git diff --check` passed. Blender remains at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; nothing was pushed.

User access: the existing Solid solver option now attempts this supported planar
route automatically. Unresolved planar configurations use the established planar
fallback. There is no separate new solver menu entry and curved cylinder chains
remain unsupported by the new operation.
