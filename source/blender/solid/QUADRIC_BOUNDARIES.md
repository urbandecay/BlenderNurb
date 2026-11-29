# General boundaries on quadratic supports

`curve_on_quadric` checks native edge supports against the affine sphere or
cylinder equation. The policy bounds a dimensionless implicit residual in the
surface's local frame; it is not a distance tolerance in Blender units.

Conics use the five Fourier coefficients of the squared-radius equation.
Lines and cubics use homogeneous polynomial coefficient bounds after changing
the trimmed parameter interval to [-1,1]. Rational quadratics use the positive
weight bound on [0,1]. Clamped rational B-splines are extracted into rational
Bezier spans by knot insertion. Bernstein product coefficients bound each
span's homogeneous implicit residual, divided by a positive lower weight bound.
Common rational weight scaling is normalized before products. All arithmetic
uses long double with an arithmetic allowance; these checks are numerical
validation bounds, not formal exact-arithmetic certificates.

The conic and spline checks cover their whole supports/domains, a stronger
condition than just the edge trim. Unsupported extraction, nonfinite results,
exhausted work or inconclusive residual bounds return false. Unclamped splines
and rational quadratics trimmed outside [0,1] remain unsupported. Spline degree,
control counts and knot-refinement work are bounded.

Both the general source validator and legacy sphere/cylinder validator use the
same support test. General sphere faces no longer require three/four edges or
forbid holes. Stored spline trims are allowed on spheres and cylinders when
they pass the support test. Arbitrary trim layout and stored spline data remain
excluded from the legacy editing/display paths until those paths support them.
Stored face parameter curves now use the shared whole-interval correspondence
checker. A verified parameter map supplies its explicit world tolerance;
unparameterized sphere/cylinder edges still use the algebraic support test.
See `CURVED_PARAMETER_CURVES.md` for current scope and numerical limits.

Support membership is only one part of face validity. This check does not prove
that boundaries do not cross, determine which spherical region they enclose,
construct UV charts, orient a shell or solve a Boolean. Sphere poles, chart
seams and general trim reconstruction still need integration. No cylinder-chain
special case or additional successful Boolean family was introduced.

The old sphere test sampled only five points. A conic with axes (1,0,0) and
(.6,.8,0) passes all five cardinal-point samples, but its squared radius is 1.6
at pi/4. The new Fourier bound rejects it, including through source validation.

`solid_quadric_test` covers that independent regression, small circles, rational
arcs and common weight scaling, affine/sheared/reflected frames, polynomial and
oblique cylinder trims, a multi-span NURBS circle, spline extraction across a
simple interior knot, off-support curves, invalid policy/frame data and explicit
unclamped rejection. It also checks repeated subdivision and source storage for
spherical faces with holes and spherical NURBS trims, preserving immutable input.

Verification: all 20 native Solid test programs and nine Blender Boolean host
checks passed. Blender and the replay utility were rebuilt in the existing
`/home/molotovgirl/Desktop/build_linux` directory.

## Native Line intersections with affine sphere/cylinder supports

`intersect_line_quadric` computes a trimmed native straight edge against an
UNBOUNDED stored Sphere or Cylinder support, including nonuniform scale, shear,
reflection and translation. It returns original edge parameters in traversal
order, using the same point/separated/coincident/uncertain result states as the
edge/plane intersector. This does not classify a bounded curved face, construct
intersection curves, split topology, or publish a Boolean result. It is internal
curved-discovery infrastructure; the cylinder-chain Boolean remains unsupported.

The affine frame inverse is kept homogeneous: exact triple-product numerators
express local line coordinates, and the frame determinant clears the denominator.
The equation is sum((P_i+Q_i*t)^2)-det^2=0, with three coordinates for a sphere
and two radial coordinates for a cylinder. Bounded expansion arithmetic retains
original coefficient remainders through construction of A, B, C and B^2-4AC.
Thus determinant singularity, coincidence and discriminant/contact signs do not
come from rounded local-coordinate dot products. A line along a cylinder's wall
is Coincident; an axial line strictly inside its volume has no wall intersection.
No world-distance proximity band or snapping supplies an exact contact decision.

Stable quadratic estimates only initialize root searches. Exact polynomial and
derivative signs certify root branches and adjacent-double brackets; exact
rational-midpoint signs choose the nearest parameter, with ties choosing the
smaller value. Tangencies use the exact discriminant and a derivative-root
bracket. Exact polynomial endpoint identities retain representable trim roots.
Adjacent-double brackets establish trim ownership before quotient rounding, so
exterior roots cannot be rounded into the interval. A nonexact interior root
whose rounded parameter equals a trim endpoint is Uncertain: boundary-event
callers must not infer native vertex incidence from that rounded equality.
Distinct intersections lacking distinct certified parameters likewise return no
partial roots. Bounded expansion storage and at most sixteen root-cell corrections
per root limit work; arithmetic/range/precision failures return Uncertain with
empty parameters. Invalid/unsupported geometry returns nullopt with an error.

Regressions cover two crossings, exact and nonrepresentable-parameter tangencies,
ascending/descending trims, exact endpoints, neighboring-double trim ownership,
rounded false endpoint incidence, adjacent-double near-tangent misses/crossings,
rounded oblique squared-norm contacts, exact cylinder generators, interior axial
lines, affine sheared/reflected frames at scales 1e-200 through 1e200, tiny native
line directions and distinct roots that collapse in double parameter storage.
Singular frames and degenerate trims are rejected. No caller geometry is mutated.

Line/quadric verification: rebuilt Blender and quadric, intersection,
intersection-graph and native-Boolean test programs. All four CTest programs
passed (1.83 seconds total), including new curved-edge contact/precision/trim
regressions. All ten Blender host checks passed (1.256 seconds for the Python
suite); these verify existing editor compatibility, not a new curved Boolean
operation. `git diff --check` passed. Build location remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing was pushed.

## Shared face-border discovery against curved supports

`intersect_face_boundaries_quadric` connects the native Line/quadric intersector
to the existing immutable face-border collection and intersection-event format.
Requested faces may contribute outer, hole and repeated shared/seam occurrences;
each unique edge is solved once in native ID order. Original edge parameters,
exact native endpoint identities, per-edge tangent flags and whole-edge
coincidence records are retained. Source face/curve data is validated once, and
the affine target frame has a finite exact nonzero determinant before collection.
Only stored Sphere/Cylinder targets and native Line borders are supported here;
other border kinds fail Unresolved instead of disappearing from the query.

Plane and quadric discovery now share collection, validation, edge/event budgets,
position construction and atomic failure cleanup. The plane intersector and its
spline policies retain their original dispatch. Quadric predicates introduce no
distance band or snapping; tolerance options are validated but do not change exact
quadric root/contact decisions. Late unsupported, ambiguous or limited edges
return no earlier events, edge states or coincidence records. No source geometry
is mutated. Shared native vertices are reconciled by the existing graph stage;
nearby positions do not supply an alias decision.

Tests discover two sphere crossings on an edge shared by adjacent planar faces,
then feed those events into `build_intersection_graph`. Both face boundaries gain
the same three replacement native edges. Exact endpoint/tangent occurrences
reconcile to the same two existing vertices without partitioning those edges.
An affine cylinder query reports four entire coincident generators. Hole borders
produce four independently checked circle intersections. Face ordering, duplicate
requests, late unsupported Cubic borders, event exhaustion, unchanged source and
partitioned-model persistence are covered.

Resolved here means complete coverage of the REQUESTED BORDER EDGES only. A curved
intersection can form a closed loop wholly inside a face without touching any
border. Empty border events therefore do not prove surface/face separation.
Bounded opposite-face clipping, interior branches, full intersection curves,
tangent/coincident topology and final curved Boolean assembly remain separate;
the motivating cylinder chain is still unsupported by the new general solver.

Curved-border discovery verification: rebuilt Blender plus quadric, intersection,
intersection-graph and native-Boolean targets. All four CTest programs passed
(1.84 seconds total). All ten Blender host checks passed (1.355 seconds for the
Python suite), verifying existing editor compatibility rather than a new curved
Boolean operation. `git diff --check` passed. Build location remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing was pushed.

## Plane/affine-sphere sections clipped to planar material

`section_planar_face_sphere` now connects complete Line-border quadric discovery
with the native analytic Plane/Sphere conic and prepared planar trim queries.
The input face must have simple resolved outer-minus-holes trims and only native
Line borders. The opposing sphere is an unbounded affine support, not a bounded
sphere face. Source geometry is immutable.

Existing endpoint IDs alone canonicalize duplicate border occurrences. All other
events remain distinct. A scaled Gram solve recovers each event's conic angle;
frame conditioning, spatial reconstruction, radial residual and cyclic angular
spacing must pass numerical checks. These constructions and trim queries use the
existing numerical policy; this is not an exact-arithmetic topology certificate.
Tangent borders, isolated tangent support contacts, uncertain ordering and
unsupported input return no partial curve, events or segments.

Accepted events partition the complete periodic conic into open intervals. Each
interval is located in face material with a prepared trim-query batch. Cyclic
intervals can end above `2*pi`, preserving the same conic parameterization without
adding a fake seam vertex. When no border contacts exist, the entire closed conic
is queried as one connected component: an interior loop survives, while loops
outside the outer boundary or inside holes are excluded. The absence of border
crossings alone is never interpreted as separation. A whole retained loop has
parameters `[0,2*pi]` and zero event IDs; later topology must supply its seam.

The existing unique-edge/event caps remain active. A separate candidate-interval
cap is 1..4096, including intervals subsequently discarded. Every later failure
clears all outputs. This stage does not create edges, split faces, clip against
bounded curved trims, fit paired maps, resolve tangency topology, support curved
source borders or publish a curved Boolean. Cylinder chains remain unsupported.

Regressions independently check a semicircle crossing the periodic seam, the
`4*pi/3` angular extent left by a rectangular hole, a complete interior loop,
exterior loops, a small face wholly inside the sphere, a loop excluded by a hole,
an affine ellipse and a reflected/sheared/tilted semicircle. Support separation,
point/border tangencies, interval limits and source immutability are checked too.

Section verification: rebuilt Blender plus quadric, intersection, intersection-
graph and native Boolean test programs. All four CTest programs passed (1.57 s),
and all ten background Blender editing/save/reload contract checks passed
(1.171 s). The curved-chain host case still checks the expected unsupported
failure and immutable source; it is not a successful cylinder-chain Boolean.
Executable: `/home/molotovgirl/Desktop/build_linux/bin/blender`.

## Clipping against both bounded Plane/Sphere faces

`section_planar_sphere_faces` extends the same periodic section pipeline to a
stored planar face and a stored spherical face. It discovers planar Line borders
against the sphere and all accepted native spherical borders against the plane.
The latter uses the existing edge/plane numerical policies, including bounded
spline isolation. Both border event sets partition the same analytic conic before
prepared trim queries select intervals lying inside both source faces. A curved
face's holes therefore remove arcs even when the planar face surrounds the entire
intersection loop. Original edge parameters and native endpoint identities remain
attached to every event; distinct nearby events are not welded.

The spherical face needs checked per-occurrence UV maps and a finite regular
chart excluding poles and a full angular wrap. Unsupported charts, missing maps,
coincident borders, tangencies, ambiguous event ordering and uncertain trim
queries return no partial section. Edge/event budgets cover both border queries
(the sum of their occurrences is conservatively capped); spline work applies to
the spherical-border query because planar source borders are restricted to Line.
At most 4096 candidate intervals are queried, including discarded intervals.
Returned events include endpoints of discarded arcs. Source data is immutable.

Regressions use an equatorial spherical patch spanning longitudes [-.8,.8], with
a hole spanning [-.2,.2]. A surrounding planar face keeps two arcs with total
angle 1.2 radians; an upper half-plane face keeps one arc of .6 radians. Paired
maps generated by the existing map pipeline carry the discovered two arcs into
`build_intersection_graph`: two native Conic edges each serve both source faces,
with opposite supplied incidences, while four spherical borders split at their
original parameters. The resulting wire Model persists through encode/decode.
Combined event limits, missing spherical maps, invalid face pairs and immutable
source behavior are checked separately.

The production section API does not yet choose paired maps or coedge directions,
reconstruct face regions, resolve contacts or publish a curved Boolean. The graph
connection is exercised through existing mapping/construction APIs in the native
regression, with caller-supplied regular charts and directions. Closed-loop seam
handling, general curved pairs and cylinder-chain editor Booleans remain pending.

Bounded-pair verification: rebuilt Blender and four native test programs. The
quadric program passed with the new clipping/mapping/graph regressions, and the
intersection, intersection-graph and Boolean CTest programs all passed (1.67 s).
All ten background Blender editing/save/reload checks passed (1.234 s); the
curved-chain case continues to check the expected unsupported failure contract.
Executable: `/home/molotovgirl/Desktop/build_linux/bin/blender`.

## Atomic mapped graph construction

`build_planar_sphere_graph` connects bounded pair discovery, paired UV-map
construction and shared native graph publication in one immutable operation.
The caller supplies plane/sphere regular map charts; these rectangles do not
replace face material trims. The positive discovery distance is also the map and
graph tolerance. Fitting visits and segment counts are shared across all cuts
and both maps (at most 1048576 visits and 4096 fitted segments); discovery's own
border and candidate-interval caps still apply. Late map or graph failure returns
no earlier edges. Empty retained cuts return an unchanged source Model and no
allocated graph events, including when discarded border contacts exist.

A whole retained closed conic gets one explicit unattached seam event at its
original start parameter. Both ends use that identity; no proximity join or source
curve fitting is performed. The spatial edge remains a native Conic while the
auxiliary curved-face map can be a verified spline. Incidence reversed flags are
placeholders for arrangement construction, whose traversal ignores those flags;
they are not Boolean shell orientation decisions. Full periodic chart stitching
and poles remain unsupported.

A pair of bounded faces can leave a slit ending inside one source face. Such a
wire graph needs cuts from other operand faces before region construction. The
new graph operation deliberately returns construction data; the existing region
builder rejects unresolved slits. Closed intersection loops wholly inside both
regular charts can proceed through the existing shared face reconstruction.

The closed-loop regression uses a plane at x=.9 and a spherical patch around the
positive x direction, so the entire small circle lies inside a regular chart and
avoids angular seams and poles. Initially it completed at 1e-6 model-unit map
tolerance; a 1e-9 trial was stopped after exceeding two minutes during mapping.
After the sparse interval identity improvement described below, the complete
regression now passes at 1e-9, including both face splits and persistence. This
still does not establish interactive performance for unrestricted inputs.

The completed closed-loop regression reconstructs four regions, two per source
face. Each support has one inner region and one surrounding region with a hole.
Both sides retain the same native Conic edge with opposite coedge traversal, and
the planar source's -1 orientation survives. Per-occurrence maps and native Model
geometry persist through encode/decode. A separate incomplete slit is rejected,
a later map-budget failure returns no graph, and empty cuts/source immutability
are checked.

Graph-stage verification: rebuilt Blender plus quadric, face-region, intersection-
graph and Boolean test programs. All four native programs passed; the latter
three CTest programs took 33.89 s. All ten background Blender editing/save/reload
checks passed (1.178 s). This initial verification used 1e-6 map tolerance; the
subsequent tighter verification is recorded below. Full curved Boolean publication
and the cylinder-chain case remain unfinished. Build executable:
`/home/molotovgirl/Desktop/build_linux/bin/blender`.

## Tighter closed-loop verification after sparse interval arithmetic

The parameter-correspondence interval operators now preserve exact zero/unit
identities while retaining outward rounding for other operations. See
`CURVED_PARAMETER_CURVES.md` for the arithmetic contract and matched map timing.
The closed-loop regression now uses 1e-9 map tolerance and passes the entire path:
discovery, paired maps, native closed edge, both face partitions and persistence.
The quadric test program took 10.84 s. A previous stopped 1e-9 attempt remains a
historical result, superseded by this completed tighter regression. General curved
solid Boolean publication, periodic stitching and cylinder chains remain pending.

## Curved graph collection across multiple face pairs

`build_planar_sphere_graph_batch` collects bounded Plane/Sphere pairs against the
same immutable source, fits each pair's maps and reconciles all original boundary
attachments in one graph transaction. The single-pair operation and batch share
the same internal discovery/map implementation. No independently allocated Models
are merged. Events are renumbered as external graph keys; original edge/parameter
attachments and native endpoint IDs decide actual vertex identity. Positions do
not supply a proximity join.

Requests are sorted by planar/spherical face IDs for deterministic native entity
allocation. Repeated pairs fail even if they specify different charts. Pair and
cut counts are each capped at 4096. Raw event count (before identity reconciliation)
and fitting segments/visits are global; edge, spline-discovery and candidate-
interval budgets remain per pair. Each map uses the remaining global fitting
budget. Late discovery, map, budget or graph failure publishes no earlier pairs.
Fully empty cuts return the unchanged source Model without graph vertices.

The regression uses two neighbouring planar faces sharing a straight native edge.
Each contributes one equatorial arc crossing a bounded spherical patch. Both arcs
use the same new vertex at (1,0,0), reconciled through their shared source-edge
parameter. Four spherical-border root occurrences reconcile to two boundary
subdivisions; the common planar border is partitioned once. The combined two-arc
chain splits the spherical face into two regions, with the same two native Conic
edges used oppositely on both sides and no false hole. The planar faces still
have incomplete cuts; a complete solid's other operand faces must supply those
remaining boundaries before whole-operand reconstruction.

Request reversal retains the same native Model bytes. Combined event/cut/map caps,
late chart failure, duplicate pairs, empty batches of separated pairs, persistence
and immutable input are checked. This batch returns intermediate wire cuts. It
does not discover mutual cut/cut crossings, resolve overlaps or tangencies, prove
complete operand pair coverage or assemble a Boolean result. All those remain
required before publishing curved solids; unrestricted cylinder chains and NURBS
surface storage remain pending.

Batch verification: rebuilt Blender and quadric, face-region, intersection-graph
and Boolean test programs. The quadric program passed all new batch and existing
closed-loop checks; the other three CTest programs passed in 1.67 s. Ten background
Blender editing/save/reload checks passed in 1.277 s. The cylinder-chain host case
still checks its expected unsupported failure. Executable:
`/home/molotovgirl/Desktop/build_linux/bin/blender`.

## Native elliptic Conic borders against affine quadrics

Boundary discovery now accepts native elliptic Conics as well as Lines against
Sphere/Cylinder supports. The new intersect_conic_quadric primitive uses the
original full affine frame to form interval local-coordinate equations. Each
coordinate is constant + cosine*cos(t) + sine*sin(t); the Sphere equation uses
three coordinates, the Cylinder equation two. This covers tilted Conics without
constructing an approximate Plane/quadric section or adding an artificial seam.

Root isolation is shared with the existing coplanar Conic/Conic intersector:
whole-interval exclusion, derivative bounds, checked subdivision and transverse
sign-changing brackets. Retained original parameters are strictly interior to
the native trim, in traversal order, and have bounded world reconstruction
uncertainty. Numerical interval/trig work retains the existing platform-libm
assumptions; this is not an exact topology certificate. Tangency, coincidence,
endpoint ownership, unresolved conditioning or nearby distinct roots return
Uncertain with no partial parameters. Unsupported curve families remain
Unresolved in the face-boundary query.

BoundaryPlaneOptions.max_conic_visits defaults to 131072, is bounded above by
1048576, and may be zero to disable Conic isolation while allowing Line queries.
Work is shared across all unique requested borders and across paired-graph
collection, including queries which retain no arcs. Diagnostic conic_visits
survives atomic failure. Exhaustion returns Limit without earlier edge/event
results; direct primitive results also expose a limited flag. This adds no
storage schema, geometry conversion, vertex welding or editor dispatch.

Regression coverage includes four-root ellipses, native parameter reversal and
trim exclusion, three-dimensional Conic/Sphere intersections, a reflected/sheared
full affine frame, separation, tangency, coincidence, native endpoint ambiguity,
visit/root limits and multiple-turn rejection. Cap-level tests cover full circular
borders, Conic holes, bounded retained arcs, paired graph maps, reversed pair and
operand ordering, two native planar cap regions, save/reload and source immutability.
Shared pair work and late event limits reject without partial results.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Exact zero-parameter Conic endpoints and curved corner borders

Native Conic/quadric root isolation now accepts a transverse trim endpoint at
parameter zero when exact original coordinates prove origin+u equals the stored
point and exact quadric predicates put that point on the support. The interval
search must first prove a monotone subinterval with a nonzero derivative and a
resolved other boundary. It then retains the proved endpoint as the only root
of that subinterval. Tangency, coincidence, other endpoint angles and unproved
incidence keep their earlier unresolved policy. The existing Conic/Conic search
shares the machinery but does not enable this endpoint exception.

The endpoint proof and its postchecks consume the existing Conic visit budget.
Original parameters, traversal order and root quotas are retained; later failures
clear all parameters. No endpoint is proximity-snapped. Plane/quadric corner
reconciliation also accepts such zero-parameter Conic border attachments, checking
original origin+u coordinates alongside the existing exact Line endpoint checks.
The original Plane/quadric point constraints and native vertex equality remain
required before any alias can enter the graph transaction.

A second cap fixture uses two native ellipse arcs and one straight chord. Its
corner points (3,+/-4,0) are parameter-zero endpoints on the respective arc frames.
Boundary discovery retains them, the corner proof joins the independently stored
wall/cap vertices, and complete two-face reconstruction produces four native faces
with persistence and unchanged source. Direct curve tests cover the transverse
endpoint, descending traversal, a one-ULP near-endpoint mismatch and exhaustion
inside the endpoint proof. The preceding straight-border fixture still checks
operand reversal, disabled/limited alias work and mismatched stored vertices.
This does not resolve arbitrary angular endpoints, rounded corner aliases,
spline borders, overlap ownership, full closed-solid assembly or curved editor
integration. The original cylinder-chain host case remains unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Native rational quadratic borders against affine quadrics

Added intersect_rational_quadratic_quadric for positive-weight native rational
quadratic Bezier trims in [0,1]. Original control points are projected through
interval affine-frame equations and retained in homogeneous Bernstein form.
The Sphere equation uses three coordinates and the Cylinder equation two;
sum(N_i^2)-W^2 gives a quartic numerator with its derivative. No ellipse fitting,
control-point rewrite, stored curve conversion or viewport sampling is used.

It shares the bounded transverse root search with Conics. Positive weights give
a whole-domain control-hull world-speed bound, used for root reconstruction
uncertainty. Transverse endpoints 0/1 are retained only when the original pole,
native evaluation and exact quadric predicate agree. Tangencies, unresolved trim
ownership, conditioning, invalid evaluation and exhausted budgets produce no
partial parameters. This remains numerical interval isolation under the existing
arithmetic assumptions, not an unrestricted exact-topology certificate.

Quadric face-boundary queries now accept RationalQuadratic edges and charge them
to the existing shared max_conic_visits budget, preserving its diagnostic field
name. The complete original outer/hole border scan and periodic section material
selection remain in place. Other spline curve families and general stored NURBS
surfaces remain unsupported here.

Direct tests cover four independently checked parabola/circle crossings, unequal
weights, descending traversal, excluded trims, spatial Sphere coordinates,
common affine transformation, exact pole endpoints, tangent rejection, invalid
weights/domains and visit/root exhaustion. A planar face with a rational straight
bottom border retains the expected finite spherical section arc and original
source data; aggregate curved-work exhaustion is atomic. This adds a rational
Bezier border primitive and clipping support, not complete NURBS surface Boolean
assembly or editor dispatch. The original cylinder-chain host case is unfinished.

Rational root reconstruction additionally encloses the original homogeneous
Cartesian curve at each rounded parameter. It checks the actual returned 3D
point against that enclosure, combining evaluation error with root-bracket
uncertainty. Constant control coordinates retain their exact constant bounds;
proved native pole endpoints need no approximate reconstruction. A translated,
scaled fixture near coordinate 1e18 rejects with no roots when representable
world spacing cannot meet the requested tolerance. This prevents a precise
parameter bracket from disguising an inaccurate Cartesian evaluation.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Stored one-span quadratic NURBS borders in their original knot domains

Added intersect_quadratic_bspline_quadric for stored degree-2 rational B-spline
curves with three poles and one clamped knot span. It uses an arithmetic view of
the original Bezier control net, while all returned parameters and Cartesian
checks use the native edge domain and spline evaluator. Knots, poles, weights,
curve kinds and stored parameter maps are never rewritten. Other spline layouts
are explicitly unsupported; they are not silently truncated to a single span.
Layout checks precede bounded payload validation, avoiding scans of unsupported
large control nets in this specialized entry point.

The shared homogeneous quadric equation receives an interval affine mapping from
native knot parameters to the Bezier span coordinate, formed from the original
knot endpoints. Derivatives and whole-domain world-speed bounds include that
parameter scale. Exact original pole endpoints may retain their native knot
parameters; interior roots require strict trim ownership and combined world
evaluation/root-bracket error bounds. Native parameter spacing that cannot meet
tolerance returns Uncertain without partial roots. The same numerical interval
assumptions and shared max_conic_visits budget apply to these borders.

Direct regressions compare four weighted-curve crossings in native domains 2..7
and -3.25..-0.875, including descending traversal, subtrim exclusion, pole endpoint
ownership, immutable payloads, work limits, unsupported multiple spans and coarse
native parameter resolution. A planar source face with a stored NURBS bottom
border retains two original-parameter contacts and the expected finite spherical
section arc, with original data and native persistence checked. This connects a
limited real stored NURBS curve layout to boundary discovery and clipping; it is
not general NURBS surface storage or complete NURBS Boolean assembly. Multiple
spans/degrees, broader endpoint ownership, full closed-solid assembly and curved
editor dispatch remain unfinished. The original cylinder-chain case is unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Multiple stored quadratic NURBS spans and shared-knot ownership

Added intersect_bspline_quadric for clamped positive-weight degree-2 B-splines
with multiple nonuniform/repeated knot spans. Homogeneous de Boor extraction
retains interval Bernstein coefficients for local quadric coordinates, world
coordinates and weights on every span. It does not fit curves, insert stored
knots or round an extracted control net back into native data. Original native
parameters, control points, knots and parameter maps remain unchanged.

Each span gets a positive-weight control-hull speed bound in its original knot
scale. Complete transverse root isolation and native Cartesian reconstruction
are checked before results are retained. Root, span and visit limits are shared
over the entire curve; raw boundary queries charge the existing curved-work
budget and output-event quota. One-span inputs retain the earlier fast path.
The input-control-net cap bounds validation work for unsupported large layouts.

A shared double-knot pole root can be retained when original pole/quadric
incidence is exact and native evaluation agrees. When inside the queried edge,
both incident spans must independently prove nonzero derivatives with the same
crossing sign. Their common native knot parameter produces one root, including
under a one-root output quota. Opposite signs at a knot are an unresolved touch;
unknown/simple-knot root ownership, unclamped ends and higher degrees remain
unsupported. Neighboring distinct roots are never proximity-welded.

Tests cover simple and nonuniform spans equivalent to an independently checked
parabola, eight crossings over two spans, unequal weights, 3D Sphere coordinates,
descending/subset trims, shared-knot crossings, knot touches and late aggregate
work/root/span exhaustion. A stored two-span NURBS border clips a bounded planar
face correctly, including reversed traversal, native parameters and persistence.
Source data remains immutable. General NURBS surfaces, broader knot ownership,
closed-solid assembly and curved editor dispatch remain unfinished; the original
cylinder-chain host case is still unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Stored NURBS borders through cubic degree

The multi-span quadric intersector now handles clamped positive-weight stored
B-splines of degrees 1, 2 and 3. A shared degree-aware homogeneous de Boor and
Bernstein evaluator replaces the quadratic-only coefficient layout. Quadric
numerators can have up to 2*degree roots per span, including six for cubic spans;
aggregate curve quotas still apply. The world-speed bound uses 2*degree times
the positive-weight control-hull bound in the original knot scale. The degree
cap keeps per-node and per-span work bounded without changing stored curve data.

Fully repeated interior knots identify their original pole at every supported
degree: single knots for degree 1, double for degree 2, triple for degree 3.
Exact pole incidence and consistent one-sided transverse derivatives remain
required for an interior shared root. Other ambiguous knot/endpoint ownership,
coarse parameter/world precision and quotas continue to fail atomically. Native
pole endpoint checks, traversal order and source-data immutability are preserved.

New direct fixtures cover six cubic crossings checked against an independent
sextic equation, unequal weights, cubic knot insertion equivalence, descending
trims, non-unit native knot domains, 3D Sphere coordinates, triple-knot ownership,
root exhaustion and degree-one rational curves. A native cubic NURBS border
passes complete boundary discovery and finite planar-face section clipping with
save/reload and unchanged source payload. Existing quadratic multi-span, Conic,
corner and graph reconstruction checks remain in the native regression programs.
This broadens curve-border intersection support; it does not add stored NURBS
surfaces, arbitrary degree/knot ownership, full closed-solid assembly or curved
editor dispatch. The original cylinder-chain operation remains unfinished.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Smooth and partially repeated knot crossings from exact curve equations

Interior knot ownership no longer requires an original control pole. A bounded
exact-expansion homogeneous de Boor evaluator retains rational node denominators
from the original knots and weights, avoiding rounded divisions. At a native
span endpoint it substitutes the resulting homogeneous point directly into the
original affine Sphere/Cylinder equation. Cofactors, determinant, origin shifts
and squared residual use original coefficients; only an exact zero establishes
the knot root. Arithmetic range/expansion failure stays Uncertain. Every exact
product and accumulation shares the curve's existing visit budget.

Known pole knots retain their simpler proof. At other knots, each incident span
must still prove a nonzero derivative with the same crossing sign. One original
native knot parameter identifies the shared result. "Exact" now describes that
parameter, not necessarily its Cartesian coordinates: all returned points pass
world reconstruction checks, including knot roots. Known poles use their actual
pole coordinates; other knot points use the interval homogeneous world enclosure.
Large-coordinate reconstruction can therefore reject an exact parameter root.

New tests cover a smooth quadratic knot at true point (3/5,4/5), whose stored
Cartesian evaluation explicitly fails exact point-on-quadric membership. The
original homogeneous curve equation proves its crossing, which is retained once
under a one-root quota and reversed traversal. Cubic simple/double knot cases,
a weight perturbation, aggregate work exhaustion, source immutability and
unrepresentable world accuracy are checked. A planar NURBS-border face finds the
same interior knot and retains the expected complete spherical section arc,
with persistence and atomic work-limit failure. Tangencies, unresolved incidence,
higher curve degrees, NURBS surface storage, closed-solid Boolean assembly and
curved editor dispatch remain unfinished. The cylinder-chain case is unsupported.

Verification: five native test programs and ten background Blender checks passed.
Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.

## Native rational edge endpoints inside knot spans

Native RationalQuadratic and supported degree-1..3 B-spline trims now retain a
transverse endpoint crossing inside a knot span when the original homogeneous
curve equation proves exact Sphere/Cylinder incidence. The bounded exact de Boor
predicate used for knot roots now also accepts the original edge trim parameter.
A single rational quadratic span uses the same predicate through an arithmetic
view of its original poles, weights and knot domain. No stored knot insertion,
curve fitting, parameter normalization or Cartesian point snapping occurs.

Only original trim endpoints and span boundaries can use this exception. Root
isolation must still prove a monotone interval with a nonzero derivative and a
resolved opposite endpoint. Shared interior knots still need consistent proofs
from both incident spans. A retained trim endpoint only requires the part of the
curve inside its native edge. All returned Cartesian points, including original
pole endpoints, pass the world evaluation tolerance. Exact parameter identity
does not excuse unrepresentable world coordinates. Products and accumulations
share the existing aggregate curved-work budget; late failure clears all roots.

Direct regressions cover the true rational point (3/5,4/5), whose native Cartesian
evaluation is explicitly not exactly on the unit quadric. Both halves retain the
same original endpoint parameter, including reversed traversal, non-unit knot
domains, single/multiple spans, linear/cubic curves and the specialized quadratic
entry point. Nearby perturbed endpoints are not snapped; excluded roots, work
exhaustion, source immutability and large-coordinate reconstruction are checked.

Three planar-face fixtures use the actual native partition_edges transaction to
split a rational quadratic, one-span NURBS and multi-span NURBS border inside a
span. Both replacement edges retain their original curve and shared vertex. Border
discovery keeps both endpoint attachments; section clipping must canonicalize
that existing vertex once and retain the independently expected spherical arc.
Native persistence and late aggregate failure are checked. This supports reuse
of exactly provable trimmed borders; arbitrary approximate endpoint roots,
tangencies, general NURBS surface storage, full closed-solid Boolean assembly
and curved editor dispatch remain unfinished. The original cylinder-chain host
case is still unsupported.

Verification: five native test programs and ten background Blender checks passed.
The new direct endpoint regression was first confirmed failing against the old
implementation. Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`;
whitespace checks passed. Nothing pushed.

## Exact rational/NURBS corners in complete Plane/quadric sections

The periodic Plane/Sphere-or-Cylinder corner join now supports native positive-
weight RationalQuadratic and supported degree-1..3 stored B-spline border
attachments. A shared internal spline_identity.hh helper extracts the original
homogeneous de Boor point with exact bounded expansions and retained rational
node denominators. Coordinate differences Hxyz - point*Hw must vanish exactly;
rounded Cartesian evaluation never establishes identity. Quadric knot/trim
incidence and rational corner equality now share that same homogeneous evaluator.
The original represented point must still lie exactly on both cutting supports,
all native vertex positions must match, and all retained attachments must be
native edge endpoints. Existing Line and parameter-zero Conic proofs remain.

A corner join now also checks completeness against every queried native boundary
edge incident to either aliased vertex. The endpoint index is constructed lazily
once per section and shares max_junction_visits with all subsequent joins and
exact arithmetic. Every incident endpoint must already have an independently
retained event attachment at its original parameter. No missing root is invented.
This closes a gap where one border's rounded endpoint matched a corner but its
true endpoint missed the quadric: another incident border could previously hide
the missing contact. Exhaustion or any mismatch rejects the entire section.

Regressions use four cap border layouts: a trimmed RationalQuadratic, a trimmed
one-span NURBS curve in its original non-unit domain, a multi-span quadratic
NURBS curve, and a cubic NURBS curve. Each completes section clipping, publishes
two proved native vertex aliases and one cut, and reconstructs both source faces
into four native faces. Original attachments, persistence, source immutability,
operand reversal and shared work limits are checked. A one-ULP original pole
change keeps the same rounded Cartesian corner yet must reject the join. Direct
coordinate-identity tests independently check that remainder for both rational
curve kinds and verify the third coordinate is not omitted.

This broadens supported border geometry and closes an incomplete-contact corner
case. It does not resolve rounded algebraic corner witnesses, arbitrary angular
Conic endpoints, tangent/overlap ownership, general NURBS surface storage, full
closed-solid Boolean assembly or curved editor dispatch. The original cylinder-
chain host case remains unsupported.

Verification: five native test programs and ten background Blender checks passed.
The new corner regression was first confirmed failing against the preceding
implementation. Rebuilt `/home/molotovgirl/Desktop/build_linux/bin/blender`;
whitespace checks passed. Nothing pushed.
