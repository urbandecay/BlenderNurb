# Original-equation Line/Plane root brackets

`line_plane_root.hh` isolates the unique root of an original native Line and
Plane equation. Expansion predicates retain original coefficients when forming
its constant and slope. A long-double quotient proposes a double parameter;
original-equation signs certify either an exact parameter or a bracket between
adjacent doubles. At most eight neighboring steps are attempted. Parallel,
coincident, nonfinite and unresolved arithmetic cases return no isolated root.
All proof visits are reported through the caller's bounded callback.

`isolated_line_plane_parameter` matches an already stored approximation only
when its parameter lies inside that certified bracket and the bracket's complete
world-space extent fits the requested tolerance. A nearby parameter outside the
bracket does not qualify. This helper establishes no identity between different
curves, planes, branches or trim occurrences.

## Consumers and identity

Native `intersect_edge_plane` uses the bracket proposal when its existing
`prefer_exact_planar` flag is enabled. Previously, it accepted an original-equation
parameter only when a double exactly represented the root. Otherwise it retained
the normalized-dot-product quotient, which could round a small nonzero constant
to zero. The default parameterization, early Line/Plane classification policy,
Conic/spline discovery, and unsupported arithmetic fallback remain unchanged.

Cylinder generator clipping now uses the same original-equation construction.
A nonrepresentable parameter or rounded Cartesian point may pass only with the
existing regenerated two-support branch and exact common transverse cap-Plane
certificate. The original radial axes, axial displacements, support identities,
trim ranges, native endpoint identities and numerical reconstruction remain
checked. Differing nearby planes, changed radial axes, unrelated curves, unknown
branches and ambiguous branch assignment do not qualify. The bracket's extent
must fit world tolerance. Only transient event estimates change; original native
geometry remains immutable.

Reused-boundary root reconciliation likewise accepts a generator parameter
inside the original cap Plane's certified root bracket. Exact common Plane,
original generator/Conic provenance, full incidence/context checks, branch
separation, parameter bands and transactional work limits still apply. It no
longer requires the rounded Cartesian point to equal the unevaluated Line
expression exactly. The separate single-attachment boundary reconciliation and
generic exact event-join APIs retain their stricter contracts.

## Coverage and limits

This fixes the tested commonly tilted parallel-cylinder overlap and allows a
prior result to enter another Boolean. It is a shared Line/Plane construction
rule, not an angle-specific dispatch or geometry transform into a special frame.
It does not solve arbitrary rotated or oblique configurations. A commonly tilted
pair with diagonal (.5,.3) offset still encounters an earlier unresolved planar
section. General cross-scope root identities, tangent ownership, unsupported
surface pairs, general periodic stitching and stored NURBS surfaces remain
unfinished. Native coordinates are still bounded numerical constructions, not a
new exact algebraic-coordinate storage format.

## Carrying the root through edited face boundaries

The actual editor regression exposed a second rounding issue after the initial
tilted Union: a generator endpoint's numerical UV height could sit just beyond a
cap level, although its existing native vertex already belonged to that rim.
Coordinate-level cap discovery now prepares only original Conic rim vertices
with exactly matching radial axes and original axial height expressions. A
Line endpoint may use such an existing vertex only if its native parameter lies
in the original Plane root bracket and its carrier exactly matches a regenerated
branch of the two incident original Cylinder supports. Reconstruction, complete
map/chart checks, native endpoint identities and global proof visits still apply.
No nearby vertices are merged, and an altered generator coefficient cannot use
this certificate. Unknown contacts continue through the existing rejection path.

The editor adapter also prefers exactly represented axial heights/speeds over
inverse-frame dot products when ALL original coordinate equations verify the
candidate. This preserves original map parameters through common transforms.
Unproved scalar candidates retain the existing complete-interval-checked
numerical maps. No spatial curves, supports, stored parameters or schema change.


Verification: all 29 native test programs passed against the final production
library. The complete final suite passed 28 programs; its added negative fixture
initially altered a generator that did not require the new proof. The corrected
fixture uses the editor-captured transform coefficients and alters both original
branches, forcing the intended identity check. Its full Boolean contract program
then passed directly and through CTest --rerun-failed (61.30 seconds; zero failed).
No production logic was relaxed to make that fixture pass. Tests cover original
rational root containment, adjacent-double bounds, invalid/parallel/coincident
inputs, proof exhaustion, tilted pair/repeated operations in both operand orders,
independent material membership, display closure, persistence, unchanged sources
and rejection of near-but-altered original generator coefficients.

All 25 background Blender checks passed (27.729 seconds), including the actual
tilted three-body Union, expected volume, closed/manifold display, selection,
translation and native save/reload. Its original failed editor request was
captured and then replayed successfully for Union, Intersect and Subtract. A
scratch copy with both original generator coefficients perturbed remains rejected.
The broader prior planar/cylinder/ellipse/cutter, undo/redo and failure-replay
checks also passed.

Blender, replay and all native test executables were rebuilt. The app remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`; select the existing Solid
solver. Changed-file/git whitespace checks and Python compilation passed. No
stored schema, artist UV handling or solver menu was changed. General tilted/
diagonal contact coverage, general cross-scope root identity, tangent ownership
and stored NURBS surfaces remain unfinished. Nothing pushed.


Later coverage: new complete native transforms can preserve a verified authored
source frame, avoiding the loss of original coplanarity in the tested tilted and
diagonal workflow. See `AFFINE_SOURCE.md`. Raw manually baked coefficients without
that record still use this document's strict original-equation contracts.
