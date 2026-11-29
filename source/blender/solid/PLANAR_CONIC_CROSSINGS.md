# Elliptic cut crossings on planar faces

`intersect_coplanar_conics` intersects two bounded native elliptical Conics on a
supplied Plane. `discover_planar_conic_crossings` applies that search to paired
cut edges sharing planar source faces, returning original edge/parameter
attachments for the existing partition and face-region transactions. Spatial
curves remain native Conics; original control data and geometric maps are retained.
This is independent of which surface or object generated the elliptic section.

## Complete bounded search under numerical assumptions

Exact expansion checks require both original conic origins and axis coefficients
to lie on the supplied plane. The second conic's affine Gram inverse maps the
first conic's origin/cosine/sine coefficients into its radial coordinates. Roots
of x(theta)^2 + y(theta)^2 - 1 are searched over the entire first trim.

Long-double outward interval arithmetic encloses projection, residual and
angular derivative expressions. Sine/cosine enclosures include interior extrema
and an allowance for platform-libm error. These are checked numerical assumptions,
not a formal exact trig/topology certificate. Ill-conditioned frames, arithmetic
range failure and insufficient angular resolution stay unresolved.

A residual interval excluding zero discards a whole interval. A derivative with
one strict sign proves monotonicity: equal strict endpoint signs exclude roots;
opposite signs isolate exactly one. Other intervals subdivide only at checked
non-roots, so a root at a binary split is neither dropped nor reported twice.
Refinement preserves strict sign brackets. Narrow brackets may have no interior
double; their rounded representative must retain strict source-trim ownership
and pass native/world reconstruction. Diagnostic bracket endpoints are doubles,
not exact topology identities.

Refinement aims at both requested world tolerance and ULP-scale native endpoint
accuracy. Graph publication additionally checks agreement with the second curve
against a stricter margin than the existing source validator. The validator's
endpoint policy is unchanged. Conditioned second-curve angle bounds account for
frame conditioning and the whole isolating bracket before trim inclusion or
exclusion. Returned roots follow the first edge's traversal direction.

Tangencies, coincident supports, ambiguous endpoints, nearby roots, exhausted
budgets and unproved plane incidence return no partial roots/events. Maximum
root count is four. At graph level pair/event/visit limits cover the whole request;
pairs shared by multiple planar incidences are solved once. Graph record order
does not change event IDs or native parameter attachments. Unknown multiway
identities stay unresolved rather than being welded by position.

## Checks

The dedicated `solid_conic_test` covers analytically known two-circle intersections,
four crossings of orthogonal ellipses, operand swapping, descending trims,
separation, nesting, both finite trims, tangency, coincidence, map/graph work
limits, affine shear/reflection, unsupported multi-turn input and exact plane
incidence. The graph fixture pairs two coincident planar source faces for each
cut; this deliberately checks candidate deduplication, and is not a closed solid.

Four junctions partition two closed Conics into ten native edge fragments,
including their retained seam vertices. Reconstructing a source face produces
six regions, each internal fragment having opposite uses on its neighbouring
regions. Geometry and maps survive native persistence. A later coincident cut
must clear all four earlier events. Source models remain immutable.

## Remaining work

This covers Conic/Conic pairs sharing a Plane. It does not discover general
surface-pair intersections, combine all crossing APIs into a complete mixed graph
proof, resolve tangent/overlap or arbitrary multiway identities, classify whole
curved regions or assemble a published Boolean. Cylinder/Cylinder discovery,
periodic chart stitching and general stored NURBS surfaces remain pending.

Verification: the dedicated conic test passed all primitive, graph, six-region,
persistence, aggregate-limit and late-overlap cases. Rebuilt quadric,
intersection-graph, face-region and Boolean programs passed four CTests in
48.54 s, including the existing straight/elliptic and mixed curved regressions.
Ten background Blender editing/save/reload checks passed in 1.110 s. Blender
rebuilt successfully at `/home/molotovgirl/Desktop/build_linux/bin/blender`.
`git diff --check` passed. No editor dispatch or storage schema was added;
the cylinder-chain host contract still expects its unsupported-operation error.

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


## External endpoint contact and local tangent order (2026-11-16)

See `CONIC_ENDPOINT_CONTACTS.md` for the native quarter-turn Conic endpoint
certificate and exact second-order ordering of supported tangent fans. The
evenly spaced and previous non-tangent accumulations now pass all three Boolean
operations in both operand orders through six solids, reusing each saved/reloaded
Union result at the next step. The proof preserves original source data and refuses
nearby independent phases/coefficients. Pinched planar-region and unknown tangent
restrictions remain. General NURBS surface storage and Blender editor dispatch
are still unfinished.


Verification for endpoint contact/tangent order: all 29 native programs passed
(286.66 seconds), including the expanded closed-analytic test (153.97 seconds).
All 10 background Blender checks passed (2.158 seconds). Blender/replay and every
native test executable were rebuilt. Changed-file/diff whitespace checks passed.
Executable: `/home/molotovgirl/Desktop/build_linux/bin/blender`. This does not add
general tangent solid-solid support or editor dispatch; stored general NURBS
surfaces and broader intersection/contact coverage remain unfinished. Nothing
pushed. See `CONIC_ENDPOINT_CONTACTS.md` for the exact scope and restrictions.
