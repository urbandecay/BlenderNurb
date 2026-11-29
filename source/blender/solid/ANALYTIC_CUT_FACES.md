# Atomic analytic cut-face reconstruction

`resolve_analytic_cut_faces` connects supported crossing discovery, native edge
partitioning and reconstruction of every incident face in one immutable operation.
Input is an existing shared cut graph, not raw Boolean operands. The function
retains original curves, native parameters, paired maps and source face orientation.

Requests must cover every incident face exactly once. Plane, regular Sphere and
regular Cylinder supports are accepted; curved requests require explicit charts.
Each request's reconstruction tolerance must match the positive crossing tolerance.
Unsupported supports, missing or repeated faces, inconsistent tolerances and
unrequested incidences fail before construction.

Supplied graphs can opt into `junctions_already_resolved` during face and
operand reconstruction. This accepts stored spline faces with explicit regular
charts. The input must have already resolved every crossing, overlap and
boundary contact into native vertices. Reconstruction still validates the
paired spatial and UV maps, incidence, topology and work budgets. It retains
the same native cut edge on both incident faces and preserves the separate
parameter curves and ancestry. This option is a reconstruction contract.
It does not discover intersections or prove classification against a spline
body. Automatic pair discovery keeps its existing crossing stage.

Preflight enumerates pairs sharing requested faces, deduplicates their scope and
checks the aggregate candidate budget. Planar mixed crossing discovery runs first,
then the shared Sphere/Cylinder crossing path with remaining pair/event/visit
quotas. Preflight and cross-stage event checks consume the crossing visit budget.
A pair appearing in both planar and curved scopes needs a common-identity proof.
Disjoint trims of one original Line/Conic carrier can now pass with a root-free
certificate; overlapping or independent carriers still need further proof. Shared
pairs count once, while actual discovery work in both scopes is charged in full.
Nearby junctions join only through the supported exact native attachment proof;
position alone never joins event identities. All individual stage restrictions
and numerical assumptions still apply, including planar-only Line/Line incidences.

Resolved events partition native cut edges and propagate every subdivision to all
incident uses. Reconstruction then covers all requested faces in one batch. Any
later slit, chart, map, winding or budget failure discards the complete result.
There is no partial face result. Reconstruction retains its own existing region
visit/arc limits; the crossing visit quota does not replace those limits.

Output includes reconstructed faces/maps, source face IDs in request order,
request offsets, current cut incidences, fragment provenance, and junction vertex/
alias/edge-partition changes. Original source faces remain in the intermediate
model. Region membership, original-face retirement, embedding and closed-solid
assembly are still required before a Boolean can be published.

## Checks

The two-Line/two-ellipse planar fixture passes through the entire operation:
thirteen junctions produce thirty cut fragments and sixteen regions on each of
the two paired planar fixtures. Offsets and source provenance are retained, and
geometry/maps survive native encode/decode. Fragment limits, omitted opposite
faces, mismatched tolerances and crossing exhaustion return no result. Sources
remain unchanged.

A closed Plane/Sphere cut reconstructs both incident faces into four regions and
preserves a negative source orientation. Missing curved charts are rejected.
A mixed Sphere/Cylinder graph whose curved faces can be partitioned but whose
incident planar cuts remain slits is rejected as a whole. These fixtures do not
establish a completed curved-body Boolean or general surface intersection coverage.

## Pending

General surface-pair discovery, complete operand branch coverage, ambiguous
cross-scope and multiway identities, tangent/overlap topology, periodic chart
stitching, stored NURBS surfaces, whole-region classification and final Boolean
assembly remain pending. The cylinder-chain case is still unsupported.

Verification: the rebuilt dedicated conic and expanded quadric programs passed,
including the complete planar pipeline, closed Plane/Sphere result and a checked
failure at the final face-reconstruction stage for mixed curved planar slits.
Rebuilt intersection-graph, face-region and Boolean programs passed three CTests
in 1.86 s. Ten background Blender editing/save/reload checks passed in 1.290 s.
Blender rebuilt at `/home/molotovgirl/Desktop/build_linux/bin/blender`.
`git diff --check` passed. No editor dispatch or stored schema changed; the
cylinder-chain host contract still expects its unsupported-operation failure.


## Supplied analytic pairs through complete incident-face reconstruction

`split_analytic_face_pairs` connects the unified supported-pair collector to
`resolve_analytic_cut_faces` in one immutable operation. The caller supplies
face pairs and their charts; the wrapper derives all actual incident requests
in native face-ID order, avoiding omitted cut incidences. Each curved source
face must use one exactly consistent regular chart across its pair occurrences.
Plane charts are ignored when deriving reconstruction requests.

Collection, crossing resolution and face reconstruction require matching
positive world tolerances. Existing stage work/cut limits remain; a separate
aggregate output face cap bounds the final candidate list. Cut policy validation
is shared with the direct graph resolver and runs even for empty discovery.
An all-empty collection returns unchanged source bytes, no replacement faces
and offsets {0}. Late failures return no earlier face pieces.

The result preserves original boundary changes separately from junction
partition changes and retains original source faces in the intermediate model.
It does not prove complete operand pair coverage, classify pieces, retire
originals, sew Boolean shells or integrate the curved pipeline into the editor.
Unfinished slits, ambiguous contacts and cross-scope junction identity gaps
retain the existing resolver's failure behavior.

Verification: expanded quadric checks passed. A supplied Plane/Sphere pair
produces exactly the existing direct-resolver native model. A mixed closed
curved cut plus Plane/Plane cut reconstructs all four incident faces into eight
regions, with two cut edges. Pair/operand reversal preserves native allocation;
source bytes and persistence remain intact. Aggregate face-cap failures,
conflicting curved charts and incomplete slits return no result. Empty discovery
preserves the source and still rejects mismatched tolerances/invalid crossing
policy. Face-region and intersection-graph CTests plus ten background Blender
checks passed. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
The cylinder-chain host case still expects unsupported operation. Nothing pushed.


## Exact native attachment identity across discovery scopes

`reconcile_exact_cut_events` joins already validated interior discoveries only
when they share an identical native cut-edge/parameter attachment and every
attachment has exactly the same represented native curve point. Coordinate
product sums use original Line coefficients and parameters, or original Conic
coefficients at parameter zero (cos=1, sin=0). Unevaluated exact sums must equal
the chosen represented witness; rounded native evaluation alone is insufficient.
No nearby-point average, curve reparameterization or new support fitting occurs.
Endpoint events, arbitrary Conic angles, unsupported curves, differing shared
parameters and nonrepresentable witnesses remain unresolved.

The helper retains the first event ID, sorts the union of native attachments and
charges all graph/attachment/coordinate scans to the caller's remaining visit
budget. Later failure publishes no event. It is used for repeated Line/Conic
discoveries, mixed planar discovery stages and planar-versus-curved discovery
scopes. Several nearby candidate junctions remain ambiguous. Input graph/events
must already satisfy discovery validation; the helper establishes this specific
identity, not complete cut coverage or general curve intersection correctness.

Mixed planar and analytic cross-scope aggregate event limits now count proved
joined events once. The stage-local discovery caps remain; a stage may use the
existing one-event probe when the aggregate quota is full. A genuinely new
event still fails before append when the aggregate cap is exhausted. Pair and
visit limits are unchanged, and no uncertain identity can free event capacity.

Planar Line/Line discovery now verifies opposite Sphere/Cylinder incidences
while generating candidate pairs only from shared Plane faces. Previously it
rejected a generator Line even when the queried crossing was planar. Every
incidence remains paired and map-verified; arbitrary other support kinds still
fail. No curved-face Line/Line crossing search is added by this change.

Verification: expanded quadric checks passed. A represented (1,0,0) junction
found by planar Line/Line, planar Line/Conic and Cylinder Line/Conic discovery
retains three native attachments and one identity, partitions three cuts into
six fragments and reconstructs four Cylinder wall regions. Repeated Line/Conic
discovery on another exact Line retains one three-attachment event; mixed
stages retain all four attachments. A single-event quota accepts these proved
identities. Different shared native parameters and exhausted visit budgets
return no event, and source bytes remain unchanged. The full analytic resolver
now reaches the expected incomplete planar-face slit failure rather than
rejecting the proved cross-scope junction. This is not a successful whole-solid
Boolean. Face-region/graph CTests and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`;
`git diff --check` passed. The cylinder-chain host case still expects unsupported
operation. Nothing pushed.


## Nonzero Conic angles with a shared exact Line witness

Exact event reconciliation now prefers a shared Line attachment over a shared
Conic when both are present. The original Line parameter must still agree
identically between discoveries. Every Line attachment retains original-
coefficient exact coordinate incidence. With that Line anchor, a Conic at a
nonzero native angle is accepted only when the represented witness lies exactly
on its original support plane and implicit ellipse. The implicit radial support
uses original Conic axes and a conditioned constructed transverse axis; exact
coplanarity makes the radial equation independent of that transverse choice.

The stored Conic angle is retained and checked numerically against the witness
in world distance, within the existing prevalidated discovery branch/conditioning
contract, one-turn trim limit and angular range. Angle evaluation does not
establish identity. Each implicit proof reserves 32 additional shared visit
units. An unchanged Conic at parameter zero keeps the former exact coordinate
proof; without a shared Line, general angles remain unresolved. No source curve,
map, parameter or topology is rewritten. This supersedes the zero-angle-only
restriction above for this shared-Line case.

Verification: expanded quadric checks passed with a radius-five Conic cut
whose nonzero native angle corresponds to represented point (3,4,0). Planar
and curved discoveries join through their shared exact Line, retain three
attachments and partition into six fragments with one native junction. The
Cylinder wall reconstructs four regions. A one-double-step change to the
ellipse axis rejects exact support incidence; an incorrect angle rejects the
numerical correspondence; insufficient implicit-proof work returns Limit with
no event. Source bytes remain unchanged. Face-region/graph CTests passed in
1.20 s and ten background Blender checks passed in 1.229 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
General junction identity, complete cut coverage, full assembly and curved
editor integration remain unfinished. The cylinder-chain host case still
expects unsupported operation. Nothing pushed.


## Independent exact Line witnesses sharing a Conic attachment

Event reconciliation no longer requires the Line itself to be the common edge
for nonzero Conic angles. Both already validated discoveries must contain at
least one Line attachment, while an identical native edge/parameter attachment
remains required between them (that shared edge can be the Conic). A deterministic
Line supplies the represented witness. Every attached Line parameter must
evaluate EXACTLY to it using original coefficient predicates, and every Conic
must satisfy the existing exact plane/ellipse and numerical angular
correspondence checks. Thus each discovery has its own exact Line anchor at the
same point; proximity and a shared approximate angle alone cannot join them.

A common Line remains the preferred anchor. If either event has no Line,
nonzero-angle implicit identity remains unsupported. The former zero-angle
coordinate proof remains available. No new geometry or parameters are fitted or
rewritten, native attachment provenance is retained and scans/proofs consume
the same caller visit budget. This supersedes the shared-Line-only restriction
above for discoveries that each supply an exact native Line point.

Verification: expanded quadric checks passed. Two different native Lines at
(3,4,0) join through a shared nonzero-angle Conic attachment in either event
order. A Line point displaced by 1e-10 remains unresolved despite lying within
the world tolerance. Repeated planar Line/Conic discovery now returns one
three-attachment event at that angle; mixed discovery retains four attachments
under a single-event quota. Partition produces eight fragments and one native
junction, with persistence and unchanged input bytes verified. Face-region/graph
CTests and ten background Blender checks passed. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
Full Boolean assembly, general Conic-only identity, complete cut coverage and
curved editor use remain unfinished. The cylinder-chain host case still expects
unsupported operation. Nothing pushed.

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

## Exact rational/NURBS corners in complete Plane/quadric sections

The periodic Plane/Sphere-or-Cylinder corner join now supports native positive-
weight RationalQuadratic and supported degree-1..3 stored B-spline border
attachments. A shared internal spline_identity.hh helper extracts the original
homogeneous de Boor point with exact bounded expansions and retained rational
node denominators. Coordinate differences Hxyz - point*Hw must vanish exactly;
rounded Cartesian evaluation never establishes identity. Quadric knot/trim
incidence and rational corner equality now share that same homogeneous evaluator.
The original represented point must still lie exactly on both cutting supports,
all native vertex positions must match, and all retained attachments must be
native edge endpoints. Existing Line and parameter-zero Conic proofs remain.

A corner join now also checks completeness against every queried native boundary
edge incident to either aliased vertex. The endpoint index is constructed lazily
once per section and shares max_junction_visits with all subsequent joins and
exact arithmetic. Every incident endpoint must already have an independently
retained event attachment at its original parameter. No missing root is invented.
This closes a gap where one border's rounded endpoint matched a corner but its
true endpoint missed the quadric: another incident border could previously hide
the missing contact. Exhaustion or any mismatch rejects the entire section.

Regressions use four cap border layouts: a trimmed RationalQuadratic, a trimmed
one-span NURBS curve in its original non-unit domain, a multi-span quadratic
NURBS curve, and a cubic NURBS curve. Each completes section clipping, publishes
two proved native vertex aliases and one cut, and reconstructs both source faces
into four native faces. Original attachments, persistence, source immutability,
operand reversal and shared work limits are checked. A one-ULP original pole
change keeps the same rounded Cartesian corner yet must reject the join. Direct
coordinate-identity tests independently check that remainder for both rational
curve kinds and verify the third coordinate is not omitted.

This broadens supported border geometry and closes an incomplete-contact corner
case. It does not resolve rounded algebraic corner witnesses, arbitrary angular
Conic endpoints, tangent/overlap ownership, general NURBS surface storage, full
closed-solid Boolean assembly or curved editor dispatch. The original cylinder-
chain host case remains unsupported.

Verification: five native test programs and ten background Blender checks passed.
The new corner regression was first confirmed failing against the preceding
implementation. Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`;
whitespace checks passed. Nothing pushed.

## Finite identical-ellipse fragments in planar cut discovery

Planar Conic/Conic crossing discovery now distinguishes finite nonoverlapping
fragments of an identical original elliptic frame from coincident support
curves requiring overlap ownership. Original origin/u/v coefficients must be
identical. Every relevant periodic image of both native trim ranges is compared
with bounded exact expansion signs, without rounding a shifted endpoint into a
new parameter. The comparison uses the native evaluator's double period and
existing numerical geometry conventions; it is not a formal transcendental
certificate. Source curves, trims and paired maps are never rewritten.

Each trim is limited to one native period and the existing bounded angular
range. Interior overlap remains unresolved. Endpoint-only contact requires an
already shared native vertex and checked world reconstruction; no new vertex or
alias is created. Exact distinct phases whose represented endpoints are too close
remain unresolved. A fixed five-image window covers every possible overlap for
these bounded trims. All comparisons, endpoint checks and candidate visits share
the caller's existing aggregate junction-work budget. Later failure clears all
earlier events. Other elliptic frames retain the existing complete-trim solver.

New graph regressions cover adjacent and separated fragments, two halves of a
closed ellipse, the 0/2*pi seam, reversed native trims/cut order, circular and
elliptic frames, overlapping periodic images, nearby endpoints, separate endpoint
identities, unequal frames, persistence and work exhaustion. Two joined halves
complete native reconstruction on both incident planar faces, yielding four
faces with the original elliptic cuts.

A new solid_closed_analytic_test fixture uses two complete overlapping closed
Cylinder solids, each with regular wall charts and shared native cap edges.
Both inputs first pass closed-shell assembly. Complete operand discovery retains
two native Line generators and four native Conic arcs; complete planar crossing
discovery now accepts both cap-fragment pairs without inventing junctions.
Operand reversal, persistence, immutable source data and shared pair/work limits
are checked. This is an integration check of discovery in real closed-solid
context, not a successful whole-solid Boolean.

A separate complete reconstruction probe now gets past the formerly failing
planar coincident-Conic stage. It reaches the next rejection instead:
'Analytic curved crossings: Curved crossing endpoint contact needs an identity
proof'. A generator and a cap arc can have independently discovered endpoint
vertices for the same underlying support root. Those identities and their
original boundary parameters must be reconciled before closed-solid rebuilding
can succeed. The scratch probe is /tmp/closed_cylinder_probe.cc and must be
relinked after static-library changes. General curved Boolean assembly, the
original cylinder-chain host operation, NURBS surface storage and curved editor
dispatch remain unfinished.

Verification: six native test programs (including the new closed-solid discovery
program) and ten background Blender checks passed. The adjacent-ellipse graph
regression was confirmed failing against the previous implementation before the
fix. The complete reconstruction probe advances to the documented curved
endpoint-identity rejection. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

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


## Root-free shared carriers across Plane and curved scopes

The resolver now validates the source model and unique cut identities before
checking cross-scope pairs. `shared_curve_trims.hh` certifies disjoint trims of one
original native Line/Conic without creating roots, aliases or geometry. Conic
windows must be strictly shorter than one native period. Nearby endpoints must
already share the same native parameter and vertex; copied carriers and close
but unequal parameters do not establish identity. Both scoped discoverers keep
their existing checks. A common pair consumes one aggregate pair allowance, and
all actual scoped/proof visits consume the shared work allowance. Unknown
cross-scope pairs continue to fail atomically.

See `CYLINDER_BORDER_PROVENANCE.md` for the repeated tight-overlap regression,
reconstruction/persistence checks, editor coverage and remaining limitations.
Earlier verification entries above describe historical stages; supported native
parallel-cylinder repeats now reach complete Boolean assembly and editor dispatch.
