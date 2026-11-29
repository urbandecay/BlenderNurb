# Verified native geometry through common transforms

A complete native transform can retain the authored model and its ordered affine
moves as an immutable `AffineSource`. Current native vertices, curves, supports,
trims and faces remain present for editing and display. Objects, selection IDs,
face groups and the Outliner keep their existing representation.

This addresses a representation problem: baking a shared rotation into separate
floating-point coefficients can make originally coplanar caps appear slightly
separated. The original construction supplies information that cannot safely be
recovered by treating all nearby planes as equal.

## Verification and solving

`recover_affine_source` decodes a flat authored source, replays EVERY complete
transform with the same geometry routine, and compares the complete canonical
flat encoding with the current model. This checks geometry, IDs, next-ID state,
trims, surface references, face orientation, groups and incidence. Selection is
independent. A changed coefficient or topology invalidates the record. No hash
alone, proximity fit, support snap or scene/primitive pattern establishes identity.

A verified common frame enters the existing Boolean solver in authored
coordinates. The result is mapped through the ordered transforms and passes
native editing and closed-boundary validation before publication. Unsupported
local solves remain failures; the frame is not a mesh fallback or a second solver.
Existing numerical/discovery policies operate in authored coordinates; mapped
geometry is independently checked by the existing output gates. This adds no
claim of exact algebraic-coordinate storage or general embedding certification.

The editor recovers the complete frame BEFORE extracting/remapping operands.
The complete fold, active cutter, preserved bodies and unselected geometry stay
in that frame, including the established fresh-primitive compatibility route.
Publication maps the complete result back once and retains its new authored
model. Native API diagnostics report frame steps and verification/mapping work
separately from local solve stages. Editor traces also identify common-frame use.
Failure captures record the actual local kernel request when a frame is active.

## Editing and storage

Complete-model transforms establish/extend the ordered transform record.
Identity transforms preserve existing data. Duplication and certified translations
of complete independent components can preserve it by constructing a NEW authored
snapshot, as described below. Other partial transforms discard it. Other edits
that change the encoded source cannot use an old record: recovery rejects the
mismatch, and storage omits the stale optional record while retaining geometry.
Independent per-component transform histories and propagation through arbitrary
topology edits are not implemented. Data without an authentic frame keeps the
prior strict native solving path.

Flat existing sources retain versions 6/9. A verified stored reference uses
version 10, containing complete current geometry, the flat authored source and
ordered matrices. The reader independently replays the stored construction and
rejects mismatches. References cannot nest. New builds read existing older
sources; older builds cannot decode version-10 records. Exporting a flat source
omits the optional construction reference, preserving geometry but losing this
additional solving information.

References are capped at 16 MiB of authored source, 64 affine steps and 1,048,576
record-visits for replay. Stored data keeps the existing 128 MiB outer bound.
Oversized/stale optional records are omitted; invalid stored records fail
atomically. Matrices must be finite/invertible and every projected model must
pass the existing native editing gate. This currently covers the legacy editable
families; it does not enable stored general NURBS surfaces or richer editing.

## Finite-cut incidence cleanup

The staged editor regression also exposed an existing collector issue. Coplanar
queries can produce candidate intersection events that no published finite cut
uses. Keeping those witnesses in the batch could partition an original wrapped
Conic at two estimates of one root and create a tiny sliver.

The analytic batch now retains only events referenced by actual cut endpoints
before root reconciliation and native partitioning. Surviving event IDs, native
attachments, coordinates, cut IDs and parameters stay unchanged. Source models
are immutable. Discovery work remains charged even for discarded candidates;
incidence filtering consumes the same aggregate junction allowance. Missing cut
endpoints fail. Direct graph APIs retain their existing explicit-event contract.
No proximity merge or new cylinder-chain dispatch is introduced.

The regression recreates a four-face native two-arc union with a wrapped angular
interval, then combines it with a fresh body. It tests all three set operations
in both orders, independent disk membership, absence of sliver edges and immutable
input. This checks the legacy representation independently of common-frame use.


Verification: all 30 native CTest programs passed against the final library
(255.63 seconds; zero failures). The dedicated affine-source program covers
planar and curved solids under ordered rotation, shear/reflection and translation;
all three set operations in both orders; independent transformed membership;
closed display; immutable input; persisted source/selection; stale coefficients;
partial-edit invalidation; nested/oversized histories; checksummed false matrices;
and singular output mapping. The Boolean contract also covers the legacy wrapped
two-arc result with a fresh body in both orders for all set operations, with
independent membership and no sliver edges.

All 26 background Blender checks passed (31.724 seconds). The added real editor
workflow rotates three diagonally offset cylinders, unions only the first pair,
preserves the third, saves/reopens, unions the remaining body, verifies known
volume/manifold display and edit selection in one object, and moves the result.
Trace output confirms recovery of its common transform before both operations.
Prior primitive/planar/cylinder/ellipse/cutter, save/reload, movement, cap-extrusion,
undo/redo and failure-capture/replay checks also passed.

Blender, replay and all native tests were rebuilt. The app is
`/home/molotovgirl/Desktop/build_linux/bin/blender`; use the existing Solid solver.
Changed-file/git whitespace checks and Python compilation passed. Complete native
transforms establish the new reference; partial/stale edits cannot reuse it.
Version-10 records require the new reader. Raw baked geometry without a verified
reference retains prior strict behavior. General NURBS surfaces, broader contacts
and general intersection coverage remain unfinished. Nothing pushed.


## Duplication and verified component translations

Duplication first verifies the complete current reference, copies the selected
native elements in authored coordinates with the existing ID/selection allocator,
and projects the complete result back. The new authored snapshot includes the
copies. Existing geometry and copied geometry keep one common outer frame. If
this optional preservation cannot complete, the existing coordinate duplication
runs and discards the obsolete record. No new storage version is needed.

A partial translation can preserve the common frame only for complete, isolated
topological components. Edges cannot have a mixture of selected/unselected
endpoints, faces must include all loops, and curves/surfaces cannot be shared
between moving and untouched data. Extrusion, ruled and cone profile dependencies
are included in support ownership. Deformations and shared-support edits retain
the existing editing path and discard this optional reference.

For a translation, the ordered frame's linear part A must satisfy
A * authored_delta == requested_delta. A numerical inverse may propose a scalar
vector, but expansion arithmetic on the ORIGINAL ordered coefficients must prove
the complete equality. No near-zero component is snapped into place. Translations
that commute with the frame can verify directly. Unrepresentable or unresolved
pullbacks cannot preserve the record.

The independent authored components then translate coherently, including support
profiles, and the result is projected through the unchanged common frame. Its
actual point fields must follow the requested translation within 64 machine
epsilons relative to EACH requested coordinate displacement. Zero-motion axes
stay exact, and untouched point/direction data remain unchanged. There is no
absolute modelling-tolerance floor. This prevents large authored coordinates
from swallowing a small representable move in current coordinates. A failed
motion check uses the ordinary coordinate edit with no retained reference.

This preserves references for the proved complete-component moves, not arbitrary
partial rotations, deformations, fresh-geometry insertion or all translations.
Those operations remain governed by their existing editing/solving contracts.


Verification for copy/move preservation: all 30 native CTest programs passed
(248.46 seconds; zero failures). The expanded affine-source program covers planar
and curved duplication under ordered rotation, shear/reflection and translation;
certified current-space moves; unchanged original data; preserved active IDs;
native save/reload; all three Boolean operations in both operand orders;
independent material queries; and closed display. New negative cases cover an
unrepresentable inverse, mixed edge deformation, shared Plane support and a
small representable move that would disappear at a huge authored offset.
The original stale/nested/oversized/false-record and singular-map guards pass.

All 27 background Blender checks passed (34.387 seconds). The added editor case
starts with a tilted Boolean result, duplicates it, moves the copy, saves/reopens,
then unions the two compound bodies and a preserved third body. It checks the
known five-disk union volume, manifold display, edit selection and one-object
state. Traces confirm the preserved common frame after copying/moving/reload and
successful native analytic folds. The prior 26 host checks also pass.

Blender, replay and all native test executables were rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin`. New-file/git whitespace checks and
Python compilation passed. Storage stays at the existing version 10 for valid
records; no new object type, solver menu, external dependency or mesh fallback
was introduced. Preservation remains conditional on verified isolated component
translations; other editing behavior remains available through the prior path.
General NURBS surfaces and wider intersection/contact coverage remain unfinished.
Nothing pushed.


## Verified vertex and edge sweeps

Vector extrusion of selected native vertices and edges can now retain a verified
common frame. The requested offset must have an exactly proved pullback through
the original ordered matrices. The existing extrusion routine constructs the
new rails, shifted boundaries and sheets in authored coordinates; the complete
result then passes the normal projection and validation gates.

Before retaining the result, the complete prefix of pre-existing geometry and
topology must match the original flat encoding byte for byte. New endpoints and
point-valued shifted curve data must follow the requested current-coordinate
displacement using the same displacement-relative bounds as certified moves.
Rail origins and directions must exactly match the original vertex and requested
offset. Directions and rational weights on shifted curves remain unchanged.
This rejects both lost tiny motions and numerically unrepresentable inverses.
Preservation failure uses ordinary coordinate extrusion with the obsolete
reference explicitly cleared. No mutation of the input is allowed.

This is vertex/edge vector sweeping only. Face-region/cap extrusion, independent
new sketch insertion, richer spline editing and general NURBS surface Booleans
remain outside this change. Storage and the Solid solver menu are unchanged.

Sweep continuation verification: all 30 native CTest programs passed; all 28
background Blender checks passed (33.873 seconds). The new kernel cases cover
point, Line and Conic sweeps through ordered rotation/shear/reflection/translation,
independent sheet interior positions, repeated sweeps, persisted active selection,
immutable input, tiny-motion loss and unproved inverse guards. The new editor
case covers a rotated edge, vector extrusion, save/reopen and a second extrusion,
with native counts, positions and edge selection checked. Blender, replay and
all native test executables were rebuilt in `/home/molotovgirl/Desktop/build_linux`.
Whitespace and Python compilation checks passed. Nothing committed or pushed.


## Verified face-region vector extrusion

The ordinary native face-region extrusion runs first. With a verified incoming
common frame, the requested offset must also have an exact authored pullback.
A second extrusion runs on the flat authored model, and its result is projected
through the original ordered frame. The entire flat encoding, INCLUDING selected
IDs and the active element, must equal the ordinary result byte for byte before
the new authored reference is attached. The published ordinary geometry itself
is unchanged. No coefficient snapping or near-surface equivalence is accepted.

This covers topology replacement and support compaction without assuming that
new records merely append to the old arrays. It also protects untouched geometry,
face orientation, groups, trims and shared supports. Failed proof leaves the
ordinary successful extrusion with its obsolete reference cleared. The decoded
authored model has no reference, so preservation cannot recurse through history.

The cached interactive face-region path verifies history once when the user
confirms the extrusion. It recomputes the ordinary native edit from the original
source and the final double-precision offset, then publishes through the existing
session adapter. Mouse updates keep the existing cached preview path. Specialized
normal/manifold/individual-face methods and standalone profile extrusion are
outside this preservation contract.

Preservation is deliberately conditional. Even equivalent constructions can
differ in stored coefficients: for example a translated curved wall can have
a different unused Extrusion origin during replay. Such a result keeps its
ordinary editable geometry, without the optional common frame. General sketch
insertion, per-component histories and general NURBS surface Booleans remain
unfinished. No storage layout, solver menu or object representation changed.

Face-extrusion continuation verification: all 30 native CTest programs passed;
all 29 background Blender checks passed (37.831 seconds). New kernel checks
cover reflected/sheared/scaled box and cylinder caps, independent material
queries, closed display, saved active selection, repeated extrusion, cached
preview/final geometry equality, immutable input, copy/move followed by union,
and nonidentical-construction rejection with ordinary editable/reloadable output.
The editor regression rotates a Boolean result, extrudes its cap, saves/reopens,
extrudes again and checks volume, manifold display and selected cap coordinates.
Interactive confirmation was compiled and its kernel preview/final agreement
checked; a GUI mouse-confirm event was not automated. Blender, replay and all
native tests were rebuilt at `/home/molotovgirl/Desktop/build_linux/bin`.
Whitespace and Python compilation checks passed. Nothing committed or pushed.


## Newly created unused extrusion origins

Face-region extrusion can now retain a common frame after translations when
the previous mismatch was the origin field of a newly generated Extrusion
support. The native surface equation is profile(t) + u*v, so this particular
field does not define its points or derivatives. Existing support records and
all geometric coefficients retain their original values.

On newly allocated Extrusion supports only (IDs at or above the input next-ID),
the authored unused origin can be replaced by a candidate inverse image of the
ordinary result's origin. Reverse numerical affine inversion only proposes the
candidate. Expansion arithmetic must prove its exact forward image through
EVERY original ordered matrix, including translations. Original world geometry
is never changed. The existing full byte comparison of flat geometry, topology
and selection still gates publication, and storage replay independently checks
the resulting reference. A changed geometric coefficient cannot be hidden by
this adjustment. Surface visits are bounded by the existing common-frame work
allowance. Unproved inverse images or nonidentical replay retain the ordinary
editable extrusion without a common reference.

This supersedes the earlier translated-curved-wall example of unconditional
reference rejection; rejection still applies when the unused-field inverse
cannot be proved or any other result data differs. No tolerance-based repair,
source snapping, new storage version or new geometric surface family is added.

Translated-face continuation verification: all 30 native CTest programs passed;
all 30 background Blender checks passed (41.123 seconds). Native tests now cover
cap extrusion of translated boxes/cylinders under reflection, shear and scale,
repeated extrusion, cached preview/final equality, immutable ordinary geometry,
saved active selection and copy/move/union with independent material queries.
Negative checks reject a changed real curve coefficient and an unrepresentable
unused-origin inverse while preserving ordinary editable/reloadable geometry.
The new Blender case rotates and translates a Boolean result before cap
extrusion, save/reload and repeated extrusion, checking volume, manifold display
and selected cap positions. Blender, replay and all native tests were rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin`. Whitespace and Python compilation
checks passed. Nothing committed or pushed. General NURBS surfaces and sketch
insertion into a preserved common frame remain unfinished.


## Verified appended native drawing data

`preserve_append_source(before, after)` can retain the verified common frame
when an edit appends only native vertices, analytic curves and edges. Existing
geometry/topology must match a complete byte-checked prefix, surfaces and faces
cannot change, and new IDs must follow the original allocation counter. Both
vertices and point-valued curve coefficients require exact point pullbacks;
direction coefficients require exact vector pullbacks through the original
ordered transforms. Rational-quadratic weights remain unchanged. The existing
legacy gate excludes stored B-spline editing and general NURBS surfaces.

The new authored records use the actual inserted IDs, endpoint references,
curve supports and trims. The full authored model is projected through the
unchanged common frame; its complete flat encoding must equal the ordinary
current-coordinate result before metadata is attached. Prefix edits, unknown
identities, unrepresentable inverse images, invalid topology or nonidentical
replay cannot establish a frame. Failure clears optional stale history and
leaves ordinary current geometry alone. Work and reference-size caps remain
the existing common-frame limits.

The single-interval `append_curve` API preserves caller selection accumulation
and insertion failure atomicity when a reference is present. The Blender native
drawing commit also verifies the complete batch, covering polyline/polygon
insertion and the direct arc/circle/ellipse record allocator, including focus
vertices. Display sampling and original endpoint snapping rules stay unchanged.
This is native wire insertion only; profile filling/solid extrusion from a newly
inserted sketch and general NURBS Boolean support need further propagation work.

Append continuation verification: all 30 native CTest programs passed; all 31
background Blender checks passed (43.716 seconds). New native checks cover Line,
Conic, Cubic and RationalQuadratic insertion through reflected/sheared/scaled/
translated frames, independent curve samples, immutable current data, selection
accumulation, save/reload, subsequent edge sweeping, endpoint identity, atomic
insertion failure, stale-history rejection, unrepresentable inverse rejection,
and later unions of planar/curved solids with independent material queries.
The editor regression draws lines, arcs, circles and ellipses on an existing
reflected/scaled/translated solid, sweeps the new edges, saves/reloads and sweeps
again; it checks native counts, original vertex positions and selected top-edge
coordinates. Drawing batches verify once at publication. Blender, replay and
all native tests were rebuilt in `/home/molotovgirl/Desktop/build_linux/bin`.
Whitespace and Python compilation checks passed. The first editor run exposed
incorrect test assumptions about tessellated edge counts and the ellipse
selection threshold; these were corrected before the passing final run.
Nothing committed or pushed. Profile filling/extrusion propagation and general
NURBS surface Booleans remain unfinished.
