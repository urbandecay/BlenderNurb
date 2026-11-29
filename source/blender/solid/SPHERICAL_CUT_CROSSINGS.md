# Transverse conic junctions on sphere and cylinder faces

`discover_spherical_cut_crossings` discovers crossings between native Conic cut
edges sharing a stored Sphere face. Each cut must also have a verified incident
Plane map. Input cut identities, native edges, distinct face incidences and whole-
interval maps are checked first. The immutable input is an intermediate wire graph,
not a completed Boolean body. Standalone or general spline intersections are not
implemented here.

For each unique candidate cut pair, the first trimmed conic is intersected with
the second cut's incident support plane using the accepted native edge/plane
intersector. A scaled Gram system recovers the second conic parameter, and finite
trim ownership, world reconstruction, radial residual, frame conditioning and
transversality are checked. Conic intervals span at most one turn and parameters
stay within the correspondence evaluator's angular range. These are checked
numerical constructions with existing intersector assumptions, not exact topology
predicates or a formal intersection certificate. Coordinates and parameters remain
rounded doubles.

Only clear interior transverse crossings create new events. The two attachments
use current cut-edge IDs and original conic parameters. Existing shared endpoint
identities need no new vertex. Exactly identical parameterizations with disjoint
trims strictly inside one turn can exclude overlap; an exact common parameter and
already shared endpoint ID preserve an existing adjacent-arc junction. Unknown
coincident supports/overlaps, tangencies, near-endpoint contacts, insufficient
precision, unsupported supports and ambiguous periodic cases remain Unresolved.

Nearby output points never merge by position. A second event within twice the
world tolerance of an earlier event triggers the common-support witness check
described below. Without that witness the complete request stays Unresolved. No
proximity snap or source curve modification occurs. Later failures clear all
output events while retaining diagnostic counts.

The API shares the planar crossing options/result status vocabulary. At most
131072 cut records, 1048576 compared pairs, 1000000 events and 16777216 incidence/
candidate/junction visits are permitted, with smaller caller budgets respected.
Candidate pairs shared through multiple spherical face incidences are compared
once. Pair order follows external intersection IDs, independent of graph record
order. This function does not establish complete operand face-pair coverage,
resolve arbitrary cut overlaps, classify resulting faces or assemble solid shells.

## Graph and face reconstruction checks

A bounded spherical patch is crossed by an equatorial section and a meridian
section from two planar faces. Discovery returns one event near independently
known position (1,0,0), with two native cut-edge attachments. The existing
`partition_intersection_graph` splits both conics into four native edge fragments
using one junction vertex. The existing face-region builder then reconstructs
four spherical regions; each fragment remains shared by two regions with opposite
coedge traversal. Geometry and maps survive native encode/decode.

Other checks cover already shared neighbouring conic endpoints, deterministic
request reordering, work exhaustion without partial output, immutable source and
a witnessed three-way meeting, plus nearby distinct contacts that clear earlier
pair events when they cannot be proved identical. A shortened
meridian cut beginning above the equator checks that intersections of unbounded
supports do not leak into disjoint finite trims. The spatial conics and all source
parameters remain native throughout.

Verification: rebuilt Blender plus quadric, intersection-graph, face-region and
Boolean test programs. The quadric program passed the new junction, finite-trim
and existing mapped graph checks. The other three CTest programs passed in 2.02 s.
Ten background Blender editing/save/reload checks passed in 1.287 s. The cylinder-
chain host case continues to check its expected unsupported failure; it does not
establish a successful curved-chain Boolean. Executable:
`/home/molotovgirl/Desktop/build_linux/bin/blender`.

## Exactly represented common support points

A multiway junction can now join pair events when they share an original native
cut branch on the same spherical face and have a uniquely identified representable
point exactly on every participating support. Shared-branch parameters must agree
within the conditioned angular band; no parameter averaging or location-only
identity is performed. Independent nearby events remain unresolved.

Candidate construction intersects the original incident planes to get a Line.
Exact expansion checks of its plane equations at parameters zero and one establish
whole-Line incidence on both planes, because those equations are linear. A rounded
fallback Line without these identities is rejected. The bounded exact Line/quadric
solver then supplies the sphere roots, and the other root must be excluded with a
conservative world construction allowance. A candidate is accepted only if
`point_quadric_sign` is exactly zero and every original incident plane has exact
zero residual at that candidate. Original conic evaluations still need to agree
with the point under the request's world tolerance.

`point_quadric_sign` uses homogeneous affine frame numerators and the squared
frame determinant to evaluate the implicit sign with bounded exact expansions.
It reports negative/zero/positive without an inverse-frame rounding or a distance
band, and rejects invalid frames/arithmetic failures. It supports Sphere and
Cylinder frames. The typed sphere and cylinder crossing entry points now share
this junction implementation; each collects incidences of its requested kind.

The common point becomes the event position and each native cut edge retains one
original parameter attachment. Further pair events can extend that same identity;
all incidence/predicate work shares the existing junction-visit cap. Exactness
applies to the represented support point, not to every constructed conic
coefficient or parameter. Overall cut construction and map checks remain numerical.

The three-plane fixture shares point (1,0,0) exactly. It now returns one event with
three attachments, partitions three native conics into six fragments and builds
six spherical face regions with shared opposite fragment uses. Reordered graph
records give the same point and attachments, and one output-event slot suffices.
Native geometry/maps persist through encode/decode. Moving one cutting plane by
1e-10 model units leaves nearby but distinct roots and returns no partial events.
A true common point with coordinates involving sqrt(.5) also stays unresolved:
it cannot supply an exactly represented support point in this implementation.
General rational/algebraic common-point witnesses remain future work.

Point-sign checks cover adjacent-double inside/on/outside contacts, the stored
binary .6/.8 near miss, singular frames, and reflected/sheared Sphere/Cylinder
frames across scales 1e-200 to 1e200.

Multiway verification: rebuilt Blender and four native test programs. The quadric
program passed the exact point-sign, three-way/six-region, nearby-distinct and
nonrepresentable-witness checks. Intersection-graph, face-region and Boolean CTest
programs all passed (1.97 s). Ten background Blender editing/save/reload checks
passed (1.142 s). The full curved Boolean and cylinder-chain operation remain
unfinished; the host chain check still expects the unsupported failure contract.
Executable: `/home/molotovgirl/Desktop/build_linux/bin/blender`.


## Mixed curved-face crossing requests

`discover_quadric_cut_crossings` collects supported conic pairs sharing either
Sphere or Cylinder faces in one request. The typed entry points keep their
original scope and share the same implementation. Face IDs select the traversal
order; original intersection IDs order pairs within each face. All incidence,
pair, event and junction work shares one set of limits across both surface kinds.
Late failures clear every output event, including events from a different kind.
Nearby junctions on distinct source faces remain unresolved; a geometric position
alone does not establish a shared native identity.

The mixed regression starts with two Plane/Cylinder sections and two translated
Plane/Sphere sections in the same Model. Each curved face has one crossing; the
combined request returns two events with current native edge attachments. One
partition transaction produces eight Conic fragments and two junction vertices.
Reconstructing each curved face yields four regions with opposite shared fragment
uses and persistent geometry/maps. Graph record reversal must retain event IDs,
positions and attachments. Aggregate event/pair limits must discard earlier
output. A third, offset sphere section creates nearby distinct contacts; the
entire request must stay unresolved, discarding the earlier cylinder event.

This function only covers cut pairs sharing a Sphere or Cylinder source face.
Conic pairs sharing only a Plane are not resolved by this API. Its result is not
complete clearance of the graph, complete operand coverage, a general curved
surface intersection solver or a Boolean body. Those steps remain pending.

Verification: rebuilt and passed `solid_quadric_test` with the mixed crossing,
partition, reconstruction, persistence, deterministic ordering, aggregate-cap and
late-contact cases. Rebuilt intersection-graph, face-region and Boolean programs
passed three CTests in 2.38 s. Blender rebuilt successfully at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; ten background editing and
save/reload checks passed in 1.085 s. The cylinder-chain contract still expects
its unsupported-operation failure. `git diff --check` passed. No editor dispatch
or persisted schema was changed by this stage.


## Identical Conic cuts across angular zero

The identical-parameter Conic exclusion no longer requires both finite trims
to lie strictly between zero and 2*pi. It accepts an arbitrary common angular
window within the existing numeric range when exact product-sum comparison
proves that the union extent is less than the represented period minus twice
the larger conditioning/parameter allowance. That unused angular guard keeps
remote ends apart across the periodic seam. This remains part of the existing
numerical Conic contract, not an exact transcendental evaluation certificate.

Within that injective window, an exact parameter gap must exceed the larger
angular allowance, or the adjacent endpoint parameters must be identical and
carry the same existing native vertex ID. These cases publish no new event.
The gap comparison now uses original parameter product sums as well. Unknown
endpoint identities, near gaps, overlaps and ambiguous multi-turn windows
remain unresolved. No modulo parameter normalization or proximity weld occurs.
This does not recognize differently rotated parameterizations of one Conic,
solve arbitrary coincident curves, or implement Cylinder/Cylinder discovery.

Verification: expanded quadric checks passed with adjacent native Conic pieces
[-.8,0] and [0,.8] sharing one vertex, reversed cut order and edge traversal,
a resolved separated pair spanning angular zero, common affine shear and
reconstruction into two Cylinder wall regions. Unjoined coincident endpoint
IDs, gaps inside the uncertainty band, same-turn overlap and overlapping images
whose second trim is offset by either plus or minus one full turn all remain
Unresolved without events. Source bytes remain unchanged. Intersection-graph
CTest and ten background Blender checks passed. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
The cylinder-chain host case still expects unsupported operation. Full support
discovery, assembly and curved editor use remain unfinished. Nothing pushed.


## Exact reversal of the native Conic parameter

Common-frame trim comparison also accepts Conics with identical original
origins and cosine axes and exactly opposite sine axes: b(t)=a(-t). Only exact
stored coefficient equality establishes this relation. The second trim bounds
are sign-reversed and reordered for comparison; endpoint identity lookup maps
the common parameter back to its original native sign. The guarded single-turn
window, strict finite gap and existing shared endpoint rules then apply.
Spatial curves, maps, edge parameters and source topology are never rewritten,
and successful exclusion produces no new event. Both choices of reference
Conic use the same proof. Near-equal axes, arbitrary phase rotations and other
coincident parameterizations remain outside this equivalence rule. Existing
whole-map verification, pair quotas and atomic failure behavior remain.

Verification: expanded quadric checks passed with reversed sine-axis frames,
shared zero-angle endpoint identity, disjoint finite trims, either reference
frame (intersection-ID order), common affine shear and reconstruction into two
Cylinder wall regions. Separate coincident vertices, uncertain gaps, overlap
and full-turn shifted physical overlap remain Unresolved. An adjacent-double
change to one sine-axis coefficient also remains Unresolved rather than being
accepted as exact equivalence. Native source bytes stay unchanged.
Intersection-graph CTest and ten background Blender checks passed. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; `git diff --check` passed.
The cylinder-chain host case still expects unsupported operation. Complete
curved support discovery, Boolean assembly and editor use remain unfinished.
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
