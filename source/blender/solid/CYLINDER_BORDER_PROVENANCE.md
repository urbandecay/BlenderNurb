# Parallel-cylinder border provenance and original-surface discovery

The cap-border identity proof now uses the original two-Cylinder generator
construction. Each incident Conic must retain the original Cylinder radial axes,
have a verified axial center displacement, and share an exact transverse cap
Plane. The generator's coefficients must match a branch regenerated from the
original support pair. Existing branch assignment, native trim ranges, exact
Line/cap-Plane incidence, native-vertex checks and numeric reconstruction remain.
Rounded generator coordinates are no longer required to satisfy a separate exact
radical-Plane equation. This reuses `generator_section_identity`; no proximity
alone identifies a root, and no original support, vertex or trim is rewritten.

A representable, exactly verified radical Plane still provides the inexpensive
complete border search. If that auxiliary Plane cannot be represented, discovery
queries each face's ORIGINAL borders against the OPPOSING original Cylinder.
Native Line/Conic/rational/NURBS quadric isolation keeps its existing bounded
numerical and endpoint policies. Both queries share edge/event/isolation budgets;
late failure exposes no partial events or sections. Native edge/parameter sorting
keeps accepted events independent of operand order. Tangencies, coincident borders
and unsupported contacts still fail explicitly. The strict radical-Plane API and
its unrepresentable-midpoint rejection are unchanged.

Cylinder sections now expose junction proof visits, retained on failure, and the
mapper charges them to the complete batch's shared junction allowance. Opposing
surface root-isolation visits also reach the batch Conic allowance, even if no
material cut is retained. Plane/Cylinder generator mapping propagates its reported
junction work too. Bounds and original geometry are unchanged; this does not
silently accept a rounded cutting Plane or provide a mesh fallback.

Regression additions exercise diagonal and translated support pairs under all
three set operations and both operand orders, independent analytic point
membership, display closure, native persistence, source immutability, repeated
operations, original border attachments and exact finite generator extent. Tests
cover shared proof/isolation exhaustion and isolation work across two face-pair
requests. The editor regression unions three diagonally offset cylinders, checks
known volume and edit selection, moves the result and reloads its native storage.

This is still bounded numerical construction under the native intersection and
libm assumptions, not exact algebraic-coordinate storage. Tightly overlapping
three-body configurations can still encounter unresolved cross-scope cut identity.
Rotated/oblique trim coverage, general tangencies and stored general NURBS surfaces
remain unfinished. The editor's existing primitive-pair compatibility path is
unchanged; the new checks exercise the actual analytic-region API and multi-body
editor dispatch.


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

## Shared native-carrier trims across support classes

The tightly overlapping repeated Union at (0,0), (.5,.3), (1,.6) initially
stopped in analytic cut-face preflight. Its first offending pair consisted of
adjacent trims of ONE original Conic, already sharing their native parameter and
vertex. Both trims appeared together on a cap Plane and a Cylinder wall. There
was no interior crossing whose identity needed reconciliation.

`shared_curve_trims.hh` now supplies a conservative root-free certificate for
original Line/Conic carriers. Curve IDs must match, trim interiors must not
overlap, and Conic trims must fit inside one strictly subperiodic parameter
window. Nearby endpoints must already share their exact native parameter and
vertex. Copied curves, overlapping intervals, nearby unequal parameters, periodic
stitching and unsupported carrier families do not qualify. No new geometry or
coordinate/vertex aliases are constructed by this certificate.

Analytic cut preflight validates the native model and cut IDs before using this
provenance. Certified pairs may pass through both scoped discoverers, which
retain their own validation and crossing policies. Shared pairs count once
against the global spatial pair limit; actual proof/discovery visits in BOTH
scopes still count against the same work limit. All other unresolved cross-scope
pairs continue to fail. A later partition/reconstruction failure publishes no
partial result.

Regression additions reconstruct a shared Plane/Cylinder boundary without new
edges, curves, vertices or junction aliases, with a one-pair allowance. Reversed
cut order must produce identical native storage; visit exhaustion must fail
atomically. An independently copied but geometrically identical carrier must
remain rejected. Additional checks reject overlapping/periodic trims and nearby
unequal endpoint parameters. Tight repeated native Booleans exercise all three
set operations in both orders, independent point membership, display closure,
native round-trip storage and immutable operands. The editor case checks the
three-body Union's expected volume, manifold display, selection, translation and
native save/reload. This is original-edge provenance, not a cylinder-chain
recognizer or new primitive dispatch. General cross-scope root identities,
rotated/oblique coverage, tangent ownership and stored NURBS surfaces remain
unfinished.


Verification for shared native-carrier scope ownership: all 29 native CTest
programs passed (273.86 seconds), including complete tight repeated set operations
in both orders and the atomic shared-carrier reconstruction/negative tests.
All 24 background Blender checks passed (31.864 seconds), including tight
three-body Union with expected volume, manifold display, selection, translation
and native save/reload. An additional scratch probe completed successive Unions
through six tightly overlapping cylinders, validating each native result and
building its display. That probe is evidence for this configuration, not a proof
of arbitrary chains, intersections, contacts or surface families.

Blender, replay and every native test executable were rebuilt. The app is
`/home/molotovgirl/Desktop/build_linux/bin/blender`; use the existing Solid solver.
Git diff whitespace checks, changed untracked-file whitespace checks and Python
compilation passed. No stored schema or solver menu changed. Original source
geometry remains immutable. General cross-scope root identities, rotated/oblique
coverage, tangent ownership and stored general NURBS surfaces remain unfinished.
Nothing pushed.
