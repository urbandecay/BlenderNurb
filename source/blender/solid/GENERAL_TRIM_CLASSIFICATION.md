# Native planar and bounded-quadric trim classification

The native point classifier now accepts regular, simple planar trimming regions
with all stored curve kinds: Line, Conic, Cubic, RationalQuadratic and BSpline.
A face using a general curve prepares an immutable UV trimming context once.
Whole-source validation checks stored curve/UV data. Missing planar UV curves
are projected with their original kinds, degree/knots/weights and parameters;
existing UV data are retained and already checked by source validation. Closed
body batches validate extended source once, then prepare per-face supports once.

`UVTrimClassifier` in SOL_uv_arrangement.hh / uv_regions.cc owns snapshots of its
native arcs and loops. Preparation uses the resolved outer-minus-holes partition
checks, requires one simple source region and every arc used once, and retains the
existing noncrossing input contract. Queries use interval-bounded native winding
against the outer and holes. Source traversal orientation can differ; material
membership is outer interior minus all holes. No sampled polygon, source fitting
or parameter change is involved. Copies share immutable context; original caller
buffers and curve values can be destroyed or replaced without changing queries.

The planar support inverse recovers UV coordinates from known support points.
World query tolerance, mapping roundoff and spatial/UV correspondence allowances
are conservatively scaled into the chart. Success means the query is inside or
outside the trimming region away from the unresolved border band. Contacts with
general borders remain Uncertain: an exact boundary certificate is not inferred
from a close point. Invalid/unsupported context data fail; a query winding budget
limit yields Uncertain in the native geometry classifier. Public prepared queries
retain their status and visit counts. Preparation/query graph and winding caps
remain those of the shared UV modules.

The existing analytic line/conic route remains for faces that do not need general
trim handling. Explicit Cylinder and Sphere supports additionally accept general
borders through the bounded chart paths described below. Conic Extrusion supports
retain their analytic line/conic route. Stored NURBS face surfaces still need
further classifier work. Exact support
membership is separate from trim membership: the trim-only API requires the
caller to have already established support membership. The full face API retains
its existing conservative support-contact policy.

Checks cover all five native planar curve kinds on sheared/tilted supports,
inside/outside trim queries and unresolved contacts, a prepared NURBS hole,
context immutability, invalid/default contexts, tolerance/work limits, and whole
closed bodies using weighted multi-span degree-one spline borders or descending
cubic borders. Known box membership is independently specified; a missing planar
UV curve is derived, while an incorrect stored UV curve causes atomic failure.
The general Boolean dispatcher, complete intersections, whole-region membership,
shell containment and the motivating cylinder-chain operation remain unfinished.

Verification (2026-11-11): rebuilt Blender/replay and all native targets. All 24
native CTest programs passed (16.16 seconds), along with nine existing Blender
host integration checks. `git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The general Boolean operator
and cylinder-chain example remain unfinished.


## General borders on bounded cylinder charts

A native Cylinder face containing non-Line/Conic spatial borders now uses the same
prepared native UV trimming context. Every outer/hole coedge must supply a checked
parameter curve; cylindrical UV data are not guessed by planar projection. Whole
source validation establishes the spatial/UV correspondence before preparation.

The inverse affine cylinder frame recovers angular and axial coordinates. Angle
is unwrapped to the branch nearest the conservative chart center, retaining
per-face seam occurrences. Bounds over all native parameter intervals must fit
inside a finite angular span strictly smaller than a full wrap. Full or
discontinuous wraps and missing UV data fail explicitly, rather than being silently
stitched or flattened. Charts may be shifted by complete turns. The world-to-chart
uncertainty factor includes affine-frame and angular distortion, correspondence
allowances and numerical roundoff. General border contacts remain Uncertain.
All-Line/Conic spatial borders keep the existing analytic route.

Weighted B-spline interval bounds now intersect the interval de Boor enclosure
with the active positive-weight pole hull on each span. Both enclosures contain
the native curve. This avoids inventing a huge angular range for a constant-angle
weighted spline, while retaining original supports, knots and trim parameters.
The tighter bounds also serve the existing general curve-bound consumers.

Checks include sheared/scaled cylinder patches with a rational spline meridian,
outer borders and holes; known material/void/outside queries; unresolved contacts;
a full-turn coordinate shift; missing UV rejection; discontinuous-wrap rejection;
and save/reload. A complete cylinder is first partitioned into existing bounded
periodic charts, then given a real weighted spline edge with matching per-face UV
curves. Batched inside/outside body queries retain the independently known cylinder
membership. A constant-angle weighted spline bound and the existing multiple-span,
repeated/unclamped-knot interval checks cover the pole-hull refinement.

This extends point/trim classification, not complete surface intersection
discovery or whole-region membership. Full-sphere pole coverage and NURBS face support, periodic
chart construction for arbitrary input, coincidence handling, shell containment
and the general Boolean dispatcher remain unfinished. No cylinder-chain special
case or new general Boolean operator coverage was added.

Verification after bounded-cylinder support (2026-11-11): rebuilt Blender/replay
and all native targets. All 24 native CTest programs passed (36.57 seconds), along
with nine existing Blender host integration checks. `git diff --check` passed.
The executable remains `/home/molotovgirl/Desktop/build_linux/bin/blender`.
The cylinder-chain Boolean remains unfinished.


## Regular bounded sphere charts and spherical body queries

Sphere supports now use the inverse affine frame, including scaled/sheared
ellipsoids represented by that frame. All outer/hole borders must supply checked
parameter curves. Every face is prepared in a finite longitude span smaller than
a full turn, with latitude strictly between the poles. Missing maps, charts beyond
the pole limits and full/discontinuous wraps fail explicitly. Longitude is
unwrapped to its chart branch, and latitude uses atan2(z,hypot(x,y)). Query points
at an unresolved pole return Uncertain. World-to-chart allowances include inverse
frame conditioning, angular distortion and the chart's minimum cosine latitude.

Support-contact checks use x*x+y*y+z*z-1, its world gradient and a quadratic
remainder in the uncertainty radius. Body rays solve the corresponding native
quadratic and filter roots against the prepared face borders. Existing ray retry,
contact and parity rules remain: unresolved roots/trim contacts do not count as
definite crossings. No whole-face uniformity or intersection completeness is
inferred from these point states.

Checks cover affine sphere patches with holes, inside/material/void/outside
queries, uncertain border contacts, full-turn longitude shifts, absent-map and
pole-chart rejection, a large uncertainty radius at the support center, and a
native spline meridian approximation whose complete spatial/UV correspondence is
verified at the existing tolerance. That approximation is test input only; the
classifier does not fit or replace source geometry.

A complete affine spherical band, closed by planar caps and split into regular
longitude charts, checks assembly, independently known material membership,
support contacts, source immutability and save/reload. This is a spherical-surface
body query, not a full-sphere pole-chart implementation. General pole atlas
construction, NURBS face surfaces, missing intersections, coincident surfaces,
whole-region classification and the general Boolean operator remain unfinished.

Verification after regular sphere support (2026-11-11): rebuilt Blender/replay
and all native targets. All 24 native CTest programs passed (49.73 seconds),
along with nine existing Blender host integration checks. The closed sphere and
cylinder query fixture was then extended with negative-longitude interior points,
rebuilt and passed again. `git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. General Boolean operator
integration and the cylinder-chain example remain unfinished.


## Opposite radial generator exclusion (2026-11-16)

Analytic Line/Conic cylinder trim classification casts axial rays in the query's
meridian plane. A reused boundary generator can lie on the opposite half of that
same plane. Previously its coincident Line made both ray directions unresolved,
even though it cannot intersect either query ray. This also blocked complete
parallel-cylinder section clipping in a longer repeated Boolean.

The classifier now attempts a bounded exact half-space proof before treating a
coincident or unresolved Line as a ray obstruction. It evaluates the two radial
cofactor coordinates of the original affine Cylinder frame, for the query point
and both original Line trim endpoints. Exact expansions establish that their
radial dot products are strictly negative at both endpoints. The inverse-frame
determinant would be squared in that dot product, so no inverse rounding or
orientation assumption is needed. Linearity then excludes the complete finite
Line from the query's radial half-space. Failed arithmetic or a nonnegative
endpoint leaves the existing unresolved behavior intact. No Conic is skipped
by this proof, and native contact classification still runs first.

This uses the shared analytic Cylinder/Conic-extrusion classifier; it does not
recognize cylinder chains or modify source geometry, maps, tolerance, storage,
selection, or editor dispatch. Focused regressions cover outside and inside
queries, both axial directions, a sheared/reflected affine frame, single/batch
agreement, real boundary and uncertain near-boundary contacts, persistence and
source immutability. The original simple fixture fails against the prior library.

The accumulated-solid regression now exercises three through six solids. At
each addition, Union, Intersection and Subtract run in both operand orders, with
closed-shell checks, native face counts, independent analytic set membership,
source immutability and persistence. Each next addition uses a saved/reloaded
union result. These are test sizes, not solver limits. The separate evenly spaced
endpoint-tangency case remains unresolved; general NURBS surface storage and
Blender editor integration remain unfinished.


Verification for the radial exclusion change: all 29 native CTest programs
passed (205.79 seconds), including the expanded closed-analytic program (84.61
seconds). All 10 background Blender checks passed (1.302 seconds). Blender,
Boolean replay and every native test executable were rebuilt against the updated
library. Changed-file and git diff whitespace checks passed. The rebuilt Blender
is `/home/molotovgirl/Desktop/build_linux/bin/blender`. The original evenly
spaced endpoint contact, general NURBS surface storage and editor dispatch remain
unfinished. Nothing pushed.
