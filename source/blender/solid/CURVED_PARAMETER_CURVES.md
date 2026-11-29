# Curved-face parameter correspondence

`check_parameter_curve` checks that the spatial edge curve C(t) and the mapped
parameter curve S(U(t),V(t)) agree over the entire original edge interval.
Reversal changes traversal only. The check returns Verified, Mismatch,
InvalidInput, Unresolved or Limit; only Verified permits stored correspondence.

Plane supports retain their existing coefficient/control-point bound. Other
current native supports use outward interval arithmetic on normalized derivatives
through order six. At an interval center, the checker bounds the first six Taylor
coefficients of the difference. An interval evaluation bounds the sixth derivative
remainder. If the resulting complete-interval norm is below the stored world
space tolerance, that interval is accepted. Otherwise it is subdivided, or a
center residual establishes mismatch. Endpoint/midpoint agreement alone never
establishes success.

Spatial and UV B-spline knot breaks are split explicitly so the remainder stays
inside one smooth span. Positive rational weight bounds keep denominators
resolved where possible. Spline surface profiles are currently unresolved;
stored NURBS surfaces still require their own source representation. The evaluator
covers the existing native plane, extrusion, sphere, cylinder, cone, ruled and
blend support conventions. It neither fits curves nor creates intersections.

The source validator now uses this check for stored face parameter curves.
Sphere/cylinder occurrences with verified UV correspondence use that explicit
world tolerance instead of requiring an additional exact quadric identity of the
spatial curve. Unparameterized quadratic-support boundaries retain their existing
algebraic check. Legacy editing/display still rejects stored UV data explicitly.

These are numerical enclosures using long double, outward arithmetic and a libm
margin, not a formal exact-arithmetic certificate. Invalid domains, unresolved
rational denominators, arithmetic outside numerical range and exhausted work
never establish successful correspondence. No root completeness or valid solid
volume is implied by a correct edge/face mapping.

## Shared curved face construction

`build_chart_regions` and `build_face_regions_batch` extend the existing shared
face builder to bounded regular sphere/cylinder charts with supplied UV curves.
They use the same material-loop grouping, native topology construction and atomic
batch publication as the planar path. Curved boundaries must supply parameter
curves; nonlinear UV projection is not guessed. Each boundary is checked against
its support and its explicit chart domain before grouping.

Charts span less than a full angular wrap, and sphere charts exclude poles.
Periodic stitching and singular charts remain unfinished. A conservative inverse
frame/angle scale converts world correspondence tolerance into chart join
tolerance. Full wraps, missing UV curves, unsupported supports and boundaries
outside the chart fail. Existing source geometry and per-occurrence UV identities
are retained. Ordinary planar Boolean output still uses the legacy adapter policy.
This adds kernel construction capability, not a new accepted curved Boolean family.

## Checks

`solid_parameter_correspondence_test` covers all current curved support evaluators,
affine/sheared frames, descending trims, periodic UV offsets, wrong interiors
with matching endpoints, wrong interiors matching endpoints and midpoint,
NURBS knot transitions, missing profiles, invalid UV geometry and work limits.
A full-wrap cylinder source keeps different UV maps for the two seam occurrences
through an edge split and source persistence, while legacy display stays gated.

The face-region test now reconstructs spherical and cylindrical patches with
holes through the same builder, checks a subsequent boundary split and native
save/reload, and rejects missing maps, full wraps, sphere poles and chart escapes.
The complete curved/curved Boolean operation, automatic chart stitching, stored
NURBS surfaces and general intersection/classification integration remain unfinished.

Verification: all 22 native Solid test programs and nine Blender Boolean host
checks passed after rebuilding Blender, the replay utility and all native test
executables in `/home/molotovgirl/Desktop/build_linux`. These checks cover the
new kernel construction/storage paths; they do not establish a complete curved
Boolean operator or interactive display/editing for the new UV data.

## Equal-weight spline span identity

The correspondence jet evaluator now recognizes exactly equal active spline
weights. Positive B-spline partition of unity makes their normalized homogeneous
denominator identically one on that knot span; it is no longer differentiated as
an uncertain rational expression. When the supplied parameter is linear, derivative
orders above the spline degree are also identically zero on the span. Nonlinear
parameter composition retains its higher derivative terms. Equality uses exact
stored weights, not an approximate-weight threshold. Knot breaks and all interval
and tolerance checks are retained; general rational spans retain the rational path.

The spherical spline-meridian fixture checks whole-curve correspondence under a
512-visit budget, avoiding the former excessive refinement of this polynomial
case. The focused face-region program fell from 182.09 seconds to 33.18 seconds,
with the same geometric tolerance (the newer test also checks the explicit work
budget). This is validation test timing, not a Boolean-operation benchmark or a
formal interval-proof claim. All existing weighted/nonuniform spline cases remain
part of the regression suite.

## Exact sparse interval identities

The Taylor-jet interval operators now preserve algebraic identities involving
exact singleton zero, one and minus one. Adding zero or multiplying by one does
not round a pre-existing enclosure again. Multiplying a finite interval by exact
zero produces exact zero, so structural zero derivatives do not acquire artificial
width. Negation swaps and negates bounds exactly. Nonzero arithmetic retains its
outward rounding; no approximate-zero threshold is introduced. Zero multiplication
with nonfinite bounds retains the general unresolved path, and division checks
for a denominator spanning zero before simplifying a zero numerator.

A matched before/after native map-construction trial used the same closed
Plane/Sphere conic, charts, budgets and 1e-6 tolerance. It returned Verified with
858 visited intervals, 53 fitted segments and reported bound 9.99852e-7 in both
versions. One local timing changed from 9.66316 s to .183726 s. This measures that
map construction only, not a complete Boolean or a broad performance guarantee.

The closed-loop graph/face-splitting regression now passes at 1e-9 map tolerance,
restoring the original tighter target. It includes both face splits, shared edge
uses, source orientation and save/reload. Its quadric test program took 10.84 s.
A separate spherical latitude excursion matches endpoint and midpoint samples but
still returns Mismatch, checking that real small terms are not erased. Existing
rational/nonuniform spline, hidden-interior-error and exhausted-budget checks pass.

Verification: rebuilt Blender and five native programs. Parameter fitting,
correspondence, face regions, quadrics and Booleans all passed; after strengthening
the closed-loop tolerance and adding the latitude regression, the two changed test
programs passed again (10.99 s total). Ten background Blender checks passed
(1.246 s). Binary: `/home/molotovgirl/Desktop/build_linux/bin/blender`.

## Sparse finite derivative arithmetic in correspondence checking

Profiling the expanded oblique-cylinder regression under the debugger found
`check_parameter_curve` in both fitting and repeated model validation, spending
time in interval Taylor-jet multiplication and spline evaluation. Multiplication
now bounds its convolution by each finite input jet's highest nonzero derivative.
It preserves the order of all contributing products/additions and omits only
structural zeros covered by the existing exact finite interval identities.
Nonfinite or invalid interval inputs retain the original full convolution,
including unresolved zero-times-infinity behavior. No small derivative is
rounded to zero, and derivative order remains six.

A finite constant-denominator jet quotient now divides each numerator
coefficient directly. The recursive terms that were removed are exactly zero.
A nonfinite result falls back to the original recursive quotient, preserving its
failure behavior. Denominator checks, outward rounding, map tolerance, adaptive
subdivision, visit caps and whole-interval acceptance policy are unchanged.

Focused local benchmark: fit a native planar circular rim onto the tilted affine
Cylinder with tolerance 1e-6. Before/after fit time was 0.180909 / 0.112183 s;
five correspondence checks were 0.430118 / 0.251932 s. Both fits reported Verified,
712 visits, 26 segments and bound 9.7217101527425548e-7. Each old/new check reported
Verified, 342 visits and the same bound. These single-run wall times describe
this map workload (roughly 40% less time), not all Booleans or an interactive
performance guarantee. Full oblique regression runtime is tracked separately.

Verification: rebuilt parameter-fit and correspondence programs passed two CTests
in 1.84 s, covering missed interior deviations, rational spline maps, descending
parameters, tight bounds, quota failures, invalid input, persistence and source
immutability. Rebuilt face-region and Boolean programs passed two CTests in
1.45 s. The full expanded face-selection program passed original and sheared
oblique-cylinder cases in 253.07 s; repeated validation still warrants further
performance work. Ten background Blender checks passed in 1.576 s. Blender
rebuilt at `/home/molotovgirl/Desktop/build_linux/bin/blender`.
`git diff --check` passed. No editor routing or stored schema changed; general
curved Booleans and the cylinder chain remain unfinished. Nothing pushed.
