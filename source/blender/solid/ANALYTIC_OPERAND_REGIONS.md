# Complete operand ownership after analytic face reconstruction

`prepare_analytic_operand_regions` connects a supplied shared intersection graph
with complete face lists for both operands. It reconstructs all incident faces
through `resolve_analytic_cut_faces`, then emits every replacement piece and all
untouched faces. Each emitted piece carries its original source face identity
and source chart. Replaced originals remain in the intermediate model but never
appear in the candidate operand lists. Sources are sorted by native identity so
caller face order does not affect reconstruction or ownership order.

Input groups must be nonempty, disjoint, unique, contain at most 4096 total faces,
and use Plane, Sphere or Cylinder supports. Curved faces require explicit charts.
Charts of untouched faces are carried, not independently certified regular;
subsequent analytic classification validates them. Reconstruction policies use
matching positive tolerances and bounded visit/face limits. Every supplied cut
must have distinct incident faces owned by the operands. An interior face
contributes two reconstructed border uses; a declared source-boundary face
contributes one. Each operand must contribute exactly two uses. Ordinary cuts
therefore retain one interior incidence per operand, while a reused boundary
can join its cap and neighboring wall to an opposing interior face. Missing,
unowned, repeated or unbalanced incidences and unsupported supports fail
without output. Source-boundary roles must match original native topology.

Closed operand topology is required by default, both in the boundary-partitioned
input graph model and after reconstruction. Each operand must retain its shell
component count. Open-face tooling can explicitly disable those checks; such a
result is intermediate face topology and cannot be treated as a closed solid.
Native assembly's existing incidence, orientation and vertex-fan checks apply.
They do not certify geometric embedding or cavity ownership.

An empty cut graph retains every original face and uses offsets `{0}`. Complete
candidate lists share one face budget, including untouched faces and all new
pieces. Late face-budget or closure failures return no earlier result. Boundary
transaction changes from the supplied graph are kept separately from the cut
junction changes, since these name successive models. No original source model
is mutated.

The caller still owns discovery completeness. This function cannot establish
that a graph contains every intersection branch between operands. It does not
infer whole-face membership from a point, select Boolean material, remove stored
originals, or publish an editor Boolean. The general curved intersections,
contact ownership, chart stitching and cylinder-chain case remain unfinished.

Checks cover complete closed overlapping-box operands with both replaced and
untouched faces, native support identity, shell counts, deterministic source
ordering, storage, source immutability and late output-cap failure. A native
Plane/Sphere closed cut exercises inherited curved charts and all replacement
pieces in explicitly open-face mode; the default closed-operand mode rejects
those open patches. Additional checks reject missing charts, same-operand cut
incidences and duplicate/shared ownership. Uncut nested and disjoint curved
solids retain both closed operand lists.

Verification: rebuilt face-selection and quadric native test programs passed,
including the new closed and curved operand checks. Rebuilt face-region and
Boolean programs passed two CTests in 1.26 s. Ten background Blender checks
passed in 1.457 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
contract still expects the existing unsupported-operation error. No editor
routing or storage schema change; nothing pushed.

## Shared boundary-root estimates before native edge partitioning

Analytic batch collection now retains each raw event's original pair of support
surface IDs until boundary identity reconciliation. A shared interior Conic-border
root discovered by a Cylinder/Cylinder generator and by a Plane/Cylinder section
can receive slightly different numerical parameter estimates. Publishing those
estimates separately creates two vertices and an artificial tiny border edge;
joining the cut endpoints afterward cannot safely collapse that stored edge.

The new internal boundary_root_identity.hh stage runs before graph allocation
and edge partitioning. It proves an original matching-Cylinder branch from the
generator's unchanged coefficients, verifies the source border and section against
opposite original radial frames and the same exact Plane, and checks a nonzero
Line/Plane slope at the generator's retained endpoint. Original Line coordinates
must reproduce the represented witness exactly. Conservative reconstruction and
other-branch separation checks exclude ambiguous numerical constructions. This
uses the existing rounded generator/section construction contract; it is not a
new exact algebraic-coordinate or general surface-intersection certificate.

Every nearby discovery of that source-border root must have supported original
surface-pair provenance, a single interior attachment, no existing endpoint
vertex, checked world reconstruction and a compatible nonwrapping native angle.
An unrelated context or unsupported attachment leaves the entire root cluster
unchanged. On success, all discoveries keep their event IDs and use the original
generator discovery's parameter estimate and witness. The native source curve,
knots, edge bounds, vertex IDs and stored geometry are not rewritten. The existing
graph then allocates one vertex and partitions the original border once. Work
across the reconciliation stage is bounded by max_junction_visits; zero disables
the proof. A later work failure discards the complete batch result.

Direct regressions distinguish a proved one-ULP estimate difference from nearby
but altered source-ellipse coefficients, altered generator branch coefficients,
wrong opposing-surface provenance and an additional unrelated root context.
Disabled/limited proof work and immutable source geometry are checked. The closed-
solid regression now passes complete curved crossing discovery without extra
junctions, in addition to its earlier complete planar crossing checks.

## Preserve original border traversal during face reconstruction

Complete operand rebuilding then exposed a separate orientation loss: UV material
cycles are normalized with material on their left, while a native source face may
use the opposite outer/hole traversal with the same face orientation flag. Face
reconstruction now recovers their relationship from original edge occurrences,
checks consistent complete source-border coverage, and reverses all output loops
when required. It retains the source orientation flag, paired parameter curves,
source border directions and opposite uses of internal cuts. No approximate area
or sampled normal decides this relationship. This work shares the existing face
request/batch visit budgets and is accounted before optional witness generation.

Regression coverage includes both source border directions and both orientation
flags on a native NURBS-cut planar face, with witness and source immutability
checks. The two overlapping closed Cylinder operands now reconstruct completely:
seven native face pieces per operand, each still one closed shell, with original
orientation flags and save/reload checked. This is the first successful complete
operand reconstruction for this closed intersecting-curved fixture; it is not a
published whole-solid Boolean or editor dispatch.

The complete union probe now advances to:
'Analytic graph Boolean has unresolved whole-region membership for face 97'.
Whole-region classification/selection is the next blocker for that fixture.
The scratch probe is /tmp/closed_cylinder_probe.cc and must be relinked after
static-library changes. Root identities for other surface families, native source
endpoints/multi-attachment corners, broader NURBS borders in this reconciliation
stage, general NURBS surface storage, the original cylinder-chain host operation
and curved editor integration remain unfinished.

Verification: seven native test programs, including the larger face-selection
and quadric regressions, and ten background Blender checks passed. The endpoint
identity failure and subsequent closed-shell orientation failure were each
confirmed before their respective fixes. Complete closed operand rebuilding,
negative provenance/geometry cases and original border-direction regressions
passed. Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace
checks passed. Nothing pushed.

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
