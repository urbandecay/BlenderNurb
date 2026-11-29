# Native spline borders against a plane

`intersect_spline_plane` accounts for every active knot span of a native
positive-weight rational B-spline edge, through degree 32. It keeps the original
spatial curve, knots, weights and trim parameterization. No source curve fitting,
polyline conversion, source knot insertion or external geometry kernel is used.

The solver applies scalar homogeneous de Boor recurrence to the plane equation,
retaining each span's numerator in Bernstein form. Positive weights give a
nonzero denominator and a conservative lower bound. Bernstein sign variation
excludes root-free intervals or establishes a single simple open-interval root;
otherwise de Casteljau subdivision continues. Interval operations round outward
in long double, with exact scalar identities retained where established. A
direct homogeneous-point de Boor check can establish an endpoint root obscured
by coefficient-conversion uncertainty. Projection happens after this point check
so uncertain common normal factors do not destroy exact coordinate cancellation.

The mathematical root-count test follows the Bernstein form of Descartes' rule,
described in [Eigenwillig, Sharma and Yap, *Almost Tight Recursion Tree Bounds
for the Descartes Method*](https://cs.nyu.edu/~exact/doc/descartes.pdf), sections
2.1–2.2. This implementation supplies its own bounded interval arithmetic and
native spline conversion; it does not implement the paper's bit-complexity
analysis or arbitrary-precision algebra.

`Complete` is returned only after all requested spans/subintervals are resolved.
Exact endpoint/knot/dyadic roots have equal lower/upper original parameters.
For an accepted simple root, a nonzero isolating bracket contains one root; the
representative parameter stays strictly inside it. The bracket must be narrow
relative to its original span/parameter scale and its complete plane-distance
bound must satisfy the requested world tolerance. Zero tolerance accepts only
established exact parameter roots. Repeated endpoint factors are removed without
changing remaining open-interval roots. Opposite sides of a shared knot retain
one parameter; same-side contacts and established repeated roots are flagged.
Distinct approximate roots are never joined by distance or parameter proximity.

The numerical guarantee is conditional on the outward floating-point arithmetic;
this is not a machine-checked or exact-rational geometric certificate. Ambiguous
signs, unresolved nondyadic tangencies, unrepresentable root parameters and
exhausted work return no partial roots. An established wholly coplanar edge is
Coincident; partly coplanar edges are Unresolved because a point list cannot
represent their overlap. The defaults cap subdivision visits at 65536 and
coefficient updates at 4194304, with explicit larger-policy limits. Source
validation has separate costs; source poles are capped at 131072.

The existing `intersect_edge_plane` now dispatches B-spline borders to this
solver. Complete results preserve the old edge-plane interface; unresolved or
limited searches become Uncertain with no partial parameters. Other curve
families retain their existing analytic policies.

## Face borders, holes and shared topology

`intersect_face_boundaries_plane` validates the immutable source once and queries
all outer/hole borders of supplied native faces. Shared edges and paired seam
occurrences are solved once, in native ID order. Spline work caps are shared
across the whole batch, and separate edge/event/occurrence limits are enforced.
Original edge parameters, evaluated native positions and existing endpoint IDs
become `IntersectionEvent` attachments. Coincident whole borders remain listed
for a later overlap decision. Reordering face requests does not change event
identity or repeat shared spline work. A later failure publishes no earlier
events or edge states, retaining diagnostic spline counters.

These events feed `reconcile_intersection_events` and `partition_edges` directly.
Tests exercise actual spline-faced borders with a hole and reversed neighboring
uses: every face receives matching native subdivisions, including retained
parameter maps. Native save/reload preserves those records. Periodic seam
parameters remain separate occurrences attached to the same native vertex.

This queries borders against an unbounded plane. It does not intersect every
possible surface pair, classify a bounded opposing plane face, discover an
interior closed surface branch, resolve overlaps, connect cut intervals, or
construct a Boolean result. The general operator and repeated cylinder union
remain unfinished. Stored general NURBS face surfaces and editor/display
integration are still separate unfinished stages.

## Checks

`solid_spline_plane_test` covers three/six-root cubic borders, degrees 1/2/7/16/32,
positive nonuniform weights, unclamped and repeated knots, nonbinary trimmed
domains, exact endpoint/interior contacts, same-side and crossing knot contacts,
adjacent-double knot spans, two thin crossings and an irrational simple root.
Wholly/partly coplanar edges, separated near-contact curves, unresolved nondyadic
tangency, zero-tolerance parameter underflow, plane-frame scaling, oblique
translated planes and explicit visit/coefficient caps are checked. Additional
checks connect discovered roots to shared native topology and persistence, then
exercise real outer/hole face batches, reversed shared uses, periodic seams,
coincident borders, event/edge caps, shared spline budgets and later failures.

Verification (2026-11-11): rebuilt Blender, the replay tool and all 26 native test
targets in the existing build_linux directory. All 26 native CTest programs passed
(127.30 seconds), along with nine Blender host checks (0.967 seconds for the Python
suite). `git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. These checks do not establish
general curved/NURBS Boolean coverage or interactive modeling performance.
