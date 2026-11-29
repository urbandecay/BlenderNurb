# Editable native analytic Boolean bridge

The existing Solid solver now reaches the internal analytic trimmed-face Boolean
through `boolean_bodies_result` when both operands need the analytic-region path.
Kernel diagnostics report `analytic_regions` and `analytic_solve`; failure capture
and replay therefore exercise the same operation as the editor. The operation
remains inside the existing Solid object, edit-mode selection, session publication
and undo/storage machinery. No OCCT, mesh Boolean, modifier or new object type is
introduced by this bridge.

`boolean_partition_periodic_face_charts` converts native Conic extrusions to their
equivalent Cylinder support and partitions full-wrap wall charts, updating shared
cap borders in the same native edge transaction. Its explicit face ancestry maps
every result face to the original face, including unchanged faces. Operand ownership
never comes from face group labels or geometric proximity. The older periodic
partition API delegates to this transaction. Additional identity allocation checks
reject exhaustion atomically.

The adapter creates transient per-occurrence maps on regular Cylinder faces.
Original elliptic rim parameters supply an angular branch; native generator Lines
supply axial coordinates. Candidate affine UV Lines must pass complete-interval
spatial correspondence, with shared preparation limits. Angular/axial bounds over
the actual native intervals establish a finite regular chart. Unsupported borders,
oblique rims needing richer maps, ill-conditioned frames or unresolved chart lifts
fail explicitly. No endpoint sample is promoted to correspondence or completeness.
The complete analytic collector still owns intersection coverage, reconstruction,
material classification, shared ownership and closed assembly.

Auxiliary maps generated inside this private transaction are removed from its
result, preserving spatial curve/support coefficients and native parameters. They
are geometric maps, not artist texture UVs. The result must independently pass the
existing editing/display validator's whole-curve support checks. This allows
selection, transforms, duplication and native storage without broadly opening
unfinished general surface editing gates. Stored general spline surfaces and
unsupported contact cases remain unfinished.

Fresh primitive pairs retain the established analytic primitive implementation.
Support-pair intersections alone do not establish full trimmed-face coverage;
rerouting all such pairs exposed regressions in rotated/offset cases during
compatibility testing. The new general path handles multi-body selections and
previously Booleaned operands that the primitive recognizer cannot represent.
A failed general solve is never retried through the primitive path.

Commutative multi-body Unions prioritize remaining operands by overlap and distance
of their native boundary-curve boxes. These bounds only choose the fold order;
every operand still enters complete solving. This avoids first attempting the
far end of a connected group, which can produce a standalone tangent or disjoint
intermediate with harder contact/scope requirements. Other operation/cutter orders
remain unchanged. A late failure still cancels the complete editor transaction.
The heuristic is independent of surface/object pattern and certifies neither
separation nor material membership. The underlying arbitrary-order multi-shell
bridge/contact restrictions remain unfinished.

Regression additions cover fresh editable cylinders under all three operations
and operand orders, known analytic membership, display manifold edges, transient
map removal, exact periodic ancestry, repeated operations and source immutability.
The existing clipped-curve fixture still encounters an unresolved coincident planar
section; it now records an honest Failed result from the attempted analytic path.
Host checks exercise three-body Union, selection/mode, movement, native save/reload,
reusing duplicated Booleaned geometry, undo/redo, and diagnostic replay/immutable failure on
an unsupported nonparallel chain. General NURBS Boolean support is not complete.


## Verified editor result

All 29 native CTest programs passed against the final library (275.01 seconds),
including the updated editor-facing Boolean contract and periodic ancestry/late
identity-exhaustion checks. All 22 background Blender checks passed (26.698
seconds): prior planar/cylinder/ellipse/cutter compatibility plus new three-body
Unions at both tested spacings, movement, native save/reload, duplicated compound
result reuse, cap extrusion with expected volume, one-object/edit-mode selection,
undo/redo and failure capture/replay with unchanged source. Trace output confirms
`analytic_regions` on multi-body and compound-result requests. Fresh primitive
pairs retain their existing editor shortcut; the new general solver is not a
replacement for all of that shortcut's face/contact coverage yet.

Blender, Boolean replay and every native test executable were rebuilt. The app is
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Restart that executable to
try Edit Mode -> select three overlapping cylinders -> Boolean Union -> Solid.
No new solver menu item or modifier is needed. Changed source/Python whitespace,
Python compilation and git diff whitespace checks passed. General NURBS surface
storage/operations, richer editor maps, broader rotated/oblique/contact coverage
and arbitrary-order multi-shell bridging remain unfinished. Nothing pushed.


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
