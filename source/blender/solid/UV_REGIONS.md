# Grouping native UV material boundaries

`group_uv_regions` groups already classified, oriented material boundaries into
outer loops and holes. The input has material on the left. It returns indices
into the original loops, preserving native curves, parameters and identities.
Nested material boundaries must alternate: outer, hole, island, island hole.
Each hole is assigned to its immediate enclosing positive boundary. Disjoint
islands produce independent regions.

The input must already be partitioned, noncrossing, disjoint simple loops using
every arc exactly once. Shared vertex identities, repeated arcs, slits, broken
connections and unresolved witness proximity fail. Geometric crossings/touches
with separate identities are an upstream precondition, not certified here.
This stage does not determine material membership in the other Boolean operand.
Raw arrangement cycles include both sides of edges; they need classification
and internal-edge reconciliation before being passed to this stage.

Point location sums angular changes around a witness. A curve interval is
accepted only when its conservative axis-aligned enclosure excludes that point
and its tolerance neighborhood. The curve and endpoint chord then lie in one
convex set avoiding the witness, preserving winding. Otherwise the original
parameter interval is subdivided. Native source geometry is never replaced by
these calculation chords. Integer winding consistency is checked numerically.

Orientation uses nearby witnesses on each side of a regular curve point, with
explicit failure when they cannot be resolved. Pairwise containment establishes
nesting and immediate ownership. Contradictory material orientation, ambiguous
parents and holes without enclosing outers fail without partial regions.

All point-location subdivisions share one work budget, and containment is capped
at 4096 loops. Close boundaries, singular points, nonfinite bounds and exhausted
work are explicit uncertainty/limit outcomes. This is numerical geometry using
outward interval arithmetic and the existing trigonometric enclosure margin,
not a formal exact-arithmetic certificate. Periodic charts, poles and unbounded
regions need additional handling.

## Curve interval bounds

`bound_curve` in `surface_bounds.cc` exposes interval enclosures for all five
native curve kinds. Rational quadratics now use interval homogeneous evaluation
and a positive denominator bound. B-spline spans use interval de Boor evaluation
with positive weight bounds, including non-clamped knots. Bounds tighten within
a span, rather than retaining the complete control hull at every subdivision.
Only active spans are visited. Input curve data must already be validated.
Existing surface bounds reuse these improved curve enclosures.

## Production integration

The native planar Boolean assembler passes its classified material loops into
this shared grouping stage. Returned ownership replaces its independent signed
area/point-containment hole assignment. Existing collinear simplification and
native topology assembly continue using the original loop indices. This changes
reconstruction infrastructure; it adds no general curved/curved Boolean family.

## Checks

The UV arrangement test now includes nested circular and NURBS boundaries,
islands inside holes, disjoint islands, shuffled loop input, invalid nesting,
work exhaustion, omitted arcs and slit rejection. All five native curve kinds
can bound a region. Separate enclosure checks cover rational curves, tight
subintervals, repeated/simple knot transitions, non-clamped ends, descending
intervals, exact knot endpoints and out-of-domain rejection.

Verification: all 20 native Solid test programs passed with the expanded region
and enclosure checks. Nine Blender Boolean host checks passed after rebuilding
Blender and the replay utility in `/home/molotovgirl/Desktop/build_linux`.
General curved/curved Boolean publication and interactive chaining remain unfinished.

## Raw graph region partition

`partition_uv_regions` now accepts the resolved graph before material boundaries
have been selected. It invokes the shared boundary walker, checks each cycle for
repeated vertex occurrences, and uses the same interval-bounded winding procedure
to determine orientation. Positive cycles bound regions, including neighboring
regions sharing a cut arc or vertex. A negative cycle is the exterior border of
its connected graph component. It becomes a hole of the innermost containing
positive cycle of a different component; its own component cannot own it.
Unowned negative cycles border the unbounded exterior and create no region.
Thus nested rings create all disks/annuli, rather than alternating material and
void as `group_uv_regions` does for already classified material boundaries.

The result retains both directed sides of every native arc in `cycles`, with
`regions` indexing those cycles. It does not classify the source face's holes,
other-body material, or Boolean operation. Callers must do so before publication.
A slit or other nonsimple boundary cycle returns Uncertain, even though the lower
level walker can represent its two paired occurrences. Tangent ordering, periodic
charts and crossing/overlap reconciliation retain their upstream requirements.
The algorithm relies on that resolved noncrossing input contract; it does not
certify it. Interval bounds use numerical margins, not formal exact arithmetic.
The global winding budget covers orientation and containment, with at most 4096
cycles; unsuccessful calls contain neither partial cycles nor partial regions.

Checks cover a shared divider, four-way graph, descending parameter intervals,
a native NURBS divider, nested conic/NURBS rings, an internal ring on one side of
a divided face, reordered input, empty graphs, invalid tolerance, work exhaustion
and explicit rejection of slits. These are arrangement checks, not whole Boolean
solid correctness checks.

## Filtering source-face material through region adjacency

`partition_trimmed_uv_regions` now builds all bounded graph regions and retains
only the part belonging to one source face. The caller supplies its original
outer loop followed by its holes, using already partitioned graph arcs.

Each directed arc side obtains its region owner, including hole cycles and the
unbounded exterior. Adjacency is propagated from that exterior with inside=false.
Crossing a source trim arc toggles inside/outside; crossing an internal cut keeps
the same state. Every reached region must agree with all incoming constraints.
The source loops' bounded winding orientations also establish absolute material
sides: the outer contains material, while holes contain void. Both sides of every
source trim arc must agree with those declarations. An outside hole or nested
holes therefore fail instead of creating an unintended material island.

This source-region decision uses topology rather than an interior point sample.
It relies on the upstream crossing-free, fully reconciled graph contract. Trim
loops must be simple and disjoint, with each trim arc present once. Repeated or
missing references, disconnected/open trims, contradictory sides, unsupported
slits and unresolved winding return no partial cycles or regions. Every bounded
region must be reachable from the exterior in the dual graph. Native geometry
and both directed cycle occurrences remain unchanged, including discarded void
borders. The winding budget is shared with partition/orientation, not reset.

Checks include a four-by-four grid crossing a square source hole (12 material
cells, four void cells), reversed source trim traversal, nested conic/NURBS cuts,
cuts outside the original face and inside source holes, outside/nested-hole
rejection, absent references and budget exhaustion after raw partition succeeds.
This filters the source face only; opposite-body solid classification is pending.

## Interior witnesses for later opposite-body classification

`find_uv_region_witnesses` now finds one interior point for each already resolved,
grouped region. Trial points follow left offsets of native outer-edge tangents.
The same interval-bounded winding procedure verifies that a candidate lies inside
the positive outer and outside every hole, with UV clearance from those borders.
Unsuccessful trials classify nothing; a centroid or sampled polygon is not used.
The function keeps a global visit budget, tries other arc positions/edges when
needed and returns no partial points on later failure. Narrow unresolved regions
return Uncertain or Limit, never an invented interior point. Loop references,
closure, repeated vertices and repeated directed arc sides are checked. Validation
uses at most the two directed occurrences of each bounded input arc.

Inputs must satisfy the existing simple, grouped, noncrossing graph contract;
these checks do not establish complete surface intersection discovery or chart
regularity. A successful point does not prove uniform opposite-body classification
across a face. That conclusion needs a complete resolved intersection arrangement,
plus explicit treatment of coincident/boundary regions. Clearance is in chart
coordinates; world-distance clearance needs support distortion bounds.

Checks cover conic/NURBS annuli whose center lies in a hole, all five native curve
kinds, failure of a tolerance-sized annular gap, missing/repeated loop occurrences,
empty requests and failure after one successful region when the global budget
runs out. No partial points survive that failure.
