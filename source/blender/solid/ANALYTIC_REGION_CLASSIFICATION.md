# Whole-region classification on supported curved faces

`classify_separated_analytic_regions` proves uniform membership for connected
Plane, regular Sphere and regular Cylinder face regions when conservative bounds
exclude every bounded face of the opposite closed body. Only after that exclusion
does a verified interior witness seed Inside or Outside for the whole region.
Overlapping boxes now trigger bounded surface-chart subdivision. Every child
pair must be excluded or proved empty of its own face material before a face can
resolve; remaining overlaps and contacts
stay Unresolved, regardless of the witness's state.

Each curved face needs stored, verified geometric parameter maps and an explicit
regular chart. The complete UV borders must fit strictly within its conservative
chart bounds; choose charts with clearance for outward rounding. Face-region
preparation validates supported chart regularity, simple outer-minus-holes trims
and one connected region per face, under the existing native trim contract.
Conflicting charts, absent maps, unsupported surfaces and malformed or disconnected
regions fail without partial states.

Planar bounds use conservative native border-curve bounds: bounded planar material
lies inside their convex hull. Curved bounds use the WHOLE surface image of a
rectangle enclosing all complete UV border curves. These are conservative native
curve bounds over complete edge intervals, including holes, rather than endpoint
or sampled estimates. The cover stays inside the supplied validated regular chart;
it removes unused chart margins without editing that chart or any source records.
Spatial border bounds cannot enclose a curved interior in general. A bounded simple
UV region whose entire border lies in a convex rectangle has its bounded interior
there too. Native support bounds enclose the full surface image of that rectangle,
including interior bulges. Bounds are padded for
world tolerance and stored map correspondence errors; numerical map, winding,
surface-bound and body-ray assumptions remain those of the existing APIs.

The opposite group is checked for closed manifold topology, accepted trims and
supported body-ray classification. Its faces are prepared once along with the
candidates. Pair and region preparation limits span the request. Input geometry
is immutable. Output uses existing ClassifiedFaceRegion ownership/membership,
so native Union, Intersect and Subtract selection can consume resolved states.
Those states do not by themselves constitute a selected closed Boolean body.

## Checks

A sphere patch and cylinder patch inside a box classify Inside; a distant sphere
patch classifies Outside. Their states feed existing native face selection rules,
including reversed second-operand faces for subtraction. A sphere patch has all
spatial borders at x <= cos(1.4), yet its interior reaches x=1 through a box wall
at x=.5. It must remain Unresolved. This guards against both border-only bounds
and witness-only membership. A distant cylinder patch also classifies Outside
against a closed affine spherical band with planar caps.

Missing charts, a later missing map, open opposite bodies and comparison budget
exhaustion return no states. Source data remains byte-identical.

## Limits

Broad box overlaps are refined on either curved side by bisecting the UV border-cover
rectangle and recomputing conservative native support bounds. Both children cover
the parent and must clear the other face or be proven empty of native trim material.
A sample alone never discards a tile. Every
child retains the original world/map-error padding. The original chart and source
geometry stay intact. The larger spatial box is split first; the longer UV axis
is bisected without a gap. This handles false spatial box overlaps such as a
cylinder wall passing outside a box corner, and a planar face outside a spherical
band but within its broad spatial bounds.

`max_bound_visits` (default 16384, maximum 1048576) counts all pair-tree visits
across the request, including already separated root pairs. Exhaustion returns no
states. `max_bound_depth` (default 16, maximum 32) bounds each pair tree; zero
uses only the initial trim-cover boxes, and unresolved leaves keep that candidate
Unresolved. A later failure cannot publish earlier candidates. New regressions
compare coarse versus refined results in both examples, cover global visit
exhaustion after an earlier distant candidate, invalid policies and immutable
source geometry. The existing actual sphere/wall crossing must stay Unresolved.

Rectangular UV covers can still include unused surface inside the trim envelope,
causing unresolved cases, including many faces adjacent
to Boolean cut boundaries. This stage has no general curved boundary-contact, coincident-face ownership or
whole-body assembly proof.
General NURBS support, complete curved surface-pair discovery, periodic seams and
the motivating cylinder-chain Boolean remain pending. No editor dispatch changes.

Verification: the rebuilt face-selection test passed the new analytic classification,
selection, curved-body and bulge cases alongside its existing native checks.
Rebuilt face-region and Boolean programs passed two CTests in 1.23 s. Ten
background Blender editing/save/reload checks passed in 1.149 s. Blender rebuilt
at `/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
The cylinder-chain host contract still expects its unsupported-operation error.

Adaptive refinement verification: rebuilt face-selection tests passed both new
coarse-versus-refined separation fixtures, global budget/invalid policy checks,
source immutability and the existing actual-crossing regression. Rebuilt
face-region and Boolean tests passed two CTests in 1.21 s. Ten background Blender
checks passed with the rebuilt binary at
`/home/molotovgirl/Desktop/build_linux/bin/blender`; the cylinder-chain check
still expects the unsupported-operation error. `git diff --check` passed.

## Tight UV border-cover regressions

A narrow sphere patch and cylinder patch lie wholly outside a box, but their
loose caller charts extend through the box wall. With subdivision disabled, both
now resolve Outside, with the same result from tighter supplied charts. Their
original loose support boxes are independently checked to overlap the box wall.
Patches inside a box, near its top cap, resolve Inside even though unused chart
area extends through that cap. A patch that really crosses the cap remains
Unresolved. A chart that clips actual UV borders is still rejected. Existing
interior-bulge and adaptive-refinement cases remain part of the same program.
The guarantee uses the existing validated simple connected native UV-region and
parameter-correspondence contracts; it is not an exact embedding certificate.

Tight-cover verification: rebuilt face-selection program passed the new outside,
inside, chart-invariance, clipped-chart and real-crossing cases plus its prior
checks. Rebuilt face-region and Boolean programs passed two CTests in 1.58 s.
Ten background Blender checks passed in 1.248 s using the rebuilt binary at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain check
still expects its unsupported-operation error. `git diff --check` passed.

## Empty tiles outside native trims

The prepared UV trim classifier now supports whole-rectangle membership. It first
excludes EVERY complete border curve from the closed rectangle, using conservative
curve bounds and interval bisection where broad bounds overlap. All child intervals
must clear the rectangle. Curve recursion stops at depth 24; unresolved contact or
loose bounds return Uncertain, not an empty tile. Only after border exclusion does
center winding establish uniform material membership over the connected rectangle.
The prepared simple, bounded, resolved outer-minus-holes contract still applies.

Analytic region classification prepares immutable native UV trims for each curved
face, and can discard a tile proven wholly outside its own material, on either
side of a pair. Surface charts, native edges and trims remain intact. Every retained
tile keeps its existing padded support bounds. `max_trim_visits` defaults to
262144 (maximum 16777216), spanning all rectangle border and winding queries in the
request; exhaustion fails atomically. This query budget is separate from face
preparation and the surface-box budget.

A small box intersects a cylinder support entirely inside a rectangular UV hole.
Coarse support bounds stay unresolved; refinement with empty-tile exclusion
resolves the face Outside. Filling the hole restores real material intersection
and must remain Unresolved. The global trim work cap and source immutability are
checked. Direct whole-rectangle tests cover a native NURBS ring's hole, material
and exterior; border-crossing and touching rectangles stay Uncertain, and invalid
rectangles/work exhaustion fail explicitly. These are NURBS trimming CURVES, not
stored NURBS surface support or a complete curved Boolean.

Empty-tile verification: four rebuilt CTests (face selection, face regions, UV
arrangement, Boolean) passed in 2.84 s. Ten background Blender checks passed in
1.093 s using the rebuilt binary at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
contract still expects the unsupported-operation error. `git diff --check` passed.

## Optional affine chart halfspace contact

`allow_boundary_contact` defaults to false. When enabled, a candidate may meet an
opposite Plane only along its own border if an exact coefficient proof excludes
its entire open interior. This accepts native Line borders and positive-weight BSpline/RationalQuadratic
control hulls on a Plane support, or a Cylinder support whose radial axes have exactly zero
projection on the opposing plane normal. The resulting plane equation is affine
in UV. Complete Line border intervals or whole positive-weight control hulls
must share one nonzero side, allowing zero control/endpoint signs; the affine
gradient must be nonzero.
The bounded open material lies inside that endpoint hull. Thus its interior cannot
meet the plane. This is a support equation proof, not a cylinder-chain shortcut.

Original plane/support/UV coefficients and edge parameters feed bounded expansion
arithmetic; no rounded reconstructed endpoint, sampled curve or angle tolerance
creates zero. Nonzero radial terms, unsupported UV curve kinds, coincident supports,
arithmetic failure and mixed endpoint sides do not establish contact. Existing
map correspondence, native trim, winding and witness assumptions still apply;
this exact scalar sign proof is not an exact B-rep embedding certificate. Only
the candidate's open interior is certified; result edge ownership and assembly
remain separate requirements. Every opposite boundary pair must still clear.

`max_halfspace_visits` defaults to 1048576 (maximum 16777216), spanning coefficient
and endpoint/control predicates across the request. Exhaustion returns no states. This
is separate from box, trim and preparation work. Tests include an inside wall
ending on a box cap, an outside wall ending on its floor, a genuine crossing,
source immutability, disabled policy and exhaustion. A dyadic affine shear and
axis permutation preserve accepted states. A tiny radial tilt is not treated as
zero. A different slant leaves another boundary pair's boxes overlapping. With strict
plane-bound exclusion disabled, it must remain Unresolved despite its proven cap
contact. The following extension resolves those otherwise false box overlaps.
No editor dispatch changed.

Plane-contact verification: three rebuilt CTests (face selection, face regions,
Boolean) passed in 3.65 s, including the new accepted contact and conservative
rejection cases. Ten background Blender checks passed in 1.328 s using the rebuilt
binary at `/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain
host contract still expects its unsupported-operation error. `git diff --check`
passed. The new contact policy is internal and opt-in; editor behavior is unchanged.

## Strict separation from an opposing plane

`use_plane_bounds` defaults to true. After two padded tile boxes overlap, the
classifier can exclude the entire box on one side from a native Plane on the
other side. It evaluates the plane equation at all eight stored box corners,
using exact expansion signs of the original plane coefficients and corner
coordinates. All signs must be nonzero and agree. Linear extrema occur at box
corners, so this excludes every enclosed surface point, including interior bulges,
from the entire unbounded plane and consequently its bounded face. A zero sign,
mixed signs or arithmetic failure does not establish separation. No orientation,
normal normalization, angular epsilon or sampled source approximation is used.

This test is symmetric and runs at roots and refined tiles, for any already
supported bounded face. It uses the existing request-wide `max_halfspace_visits`
quota shared with optional affine chart contact proofs. Its separation is strict
and retains all prior world/map-error padding; it does not authorize boundary
contact or depend on `allow_boundary_contact`. Bounds, map, winding and body-ray
assumptions remain unchanged. Future surface kinds still require their own
validated native bounds, trim preparation and body-query support.

Regressions: a spherical patch inside a slanted box resolves Inside with no
subdivision or contact permission; disabling plane bounds leaves its broad box
overlap Unresolved. A planar candidate in x+y=2.2 resolves Outside a closed unit
spherical band, using opposite curved bounds against the candidate plane; its
spatial box overlaps the spherical face boxes. The prior slanted cylinder contact
fixture now resolves Inside/Outside through a combination of strict wall exclusion
and the opt-in cap-contact proof, while the genuinely crossing wall remains
Unresolved. Budget exhaustion is atomic and both new fixtures preserve source
geometry. This remains internal classification, not curved Boolean publication.

Strict plane-bound verification: three rebuilt CTests (face selection, face regions,
Boolean) passed in 2.87 s, including both pair directions, slanted contact
composition, genuine crossing, disabled policy, work exhaustion and immutable
source checks. Ten background Blender checks passed in 1.237 s using the rebuilt
binary at `/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain
host contract still expects its unsupported-operation error. `git diff --check`
passed. No editor dispatch changed.

## Positive-weight curved border contact

The optional affine chart halfspace proof now accepts native BSpline and
RationalQuadratic parameter borders. Every original control point feeds the exact
affine plane expression and must have the same weak side as all other borders.
Native spline validation establishes strictly positive finite weights. B-spline
edge trims must stay in the active knot domain; rational quadratic trims must lie
in [0,1] and have positive weights. The rational convex-hull property bounds the
entire border, including its interior excursions. The existing nonconstant
affine-function/open-region argument then excludes the material interior from
the plane. Line endpoints retain their original exact parameter arithmetic.

The proof deliberately uses every original spline pole, even for a smaller trim.
A loose control hull may reject an otherwise safe border. No rounded extraction,
curve fitting, knot changes, sampled polylines or source mutation is introduced.
Conic parameter curves use the conservative full-support rectangle described
below; Cubic borders use exact restricted-polynomial controls. Native
map, trim and body-ray assumptions remain the same; this is not a full exact
embedding or result assembly certificate. The shared global halfspace quota also
counts every control-point predicate. General stored NURBS surfaces remain absent.

New fixtures have genuinely curved planar patch borders stored as native NURBS
and rational quadratics, with matching spatial and UV weights/poles. Top-border
contact at a box cap resolves Inside only with the contact policy enabled. Borders
whose endpoints stay below the cap but whose middles rise through it must stay
Unresolved. Equivalent NURBS maps on existing cylindrical contact/crossing patches
preserve Inside/Outside/Unresolved decisions. Save/reload of curved borders
preserves the same states; work exhaustion and source immutability are checked.

Control-hull contact verification: three rebuilt CTests (face selection, face
regions, Boolean) passed in 3.17 s. They include curved native NURBS and rational
quadratic contact/crossing borders, cylindrical NURBS maps, storage round trips,
source immutability and budget checks alongside prior classifications. Ten
background Blender checks passed in 1.138 s using the rebuilt binary at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
contract still expects the unsupported-operation error. `git diff --check`
passed. No editor dispatch or storage schema changed.

## Native cubic trim contact

The optional affine chart halfspace rule now accepts native Cubic parameter
borders over their actual finite edge trim, including descending intervals. It
composes the plane equation with the original UV power polynomial using exact
expansion arithmetic, then evaluates four restricted Bernstein ordinates by
checking their positive threefold multiples:

- `3F(a)`
- `3F(a) + (b-a)F'(a)`
- `3F(b) - (b-a)F'(b)`
- `3F(b)`

Here `a,b` are the original edge parameters. Every scalar must share the same weak
side as the remaining borders. Horner evaluation, derivative coefficients and
products retain exact expansion remainders. The implementation expands `b-a` as
separate products, avoiding a rounded parameter difference, and never divides by
three or creates rounded replacement control points. Convexity of the Bernstein
basis over the traversal interval bounds the whole cubic border. The existing
nonconstant affine-function/open-region argument then excludes the face interior.
Global predicates count coefficient and ordinate work. Arithmetic failure cannot
certify contact. Loose Bernstein controls remain conservative and may leave a
noncrossing border unresolved; no polynomial root solver is introduced.

Regression patches include genuinely cubic borders with nonzero third-degree
terms and an exactly coplanar cap edge. Safe contact resolves Inside, while a
third-degree border rising through a cap between below-cap endpoints remains
Unresolved. Equivalent original edge parameterizations [0,1], [2,4] and [4,2]
produce identical classifications. Disabled contact policy, shared predicate
limits, immutable source geometry and save/reload remain covered. This extends
native border handling, not stored NURBS surfaces or general Boolean assembly.

Cubic contact verification: three rebuilt CTests (face selection, face regions,
Boolean) passed in 3.73 s. Native cubic cap contact and genuine third-degree
interior crossings were checked over unit, shifted and descending parameter
intervals, including disabled policy, storage and prior regression cases. Ten
background Blender checks passed in 1.479 s using the rebuilt binary at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
contract still expects its unsupported-operation error. `git diff --check`
passed. No editor dispatch or storage schema changed.

## Native circular and elliptical parameter-border contact

Native Conic parameter curves now participate in the optional affine chart
halfspace proof. The composed scalar plane equation is
`C + A*cos(t) + B*sin(t)`, with C, A and B retained as exact expansions of original
plane, support and parameter-curve coefficients. Since both trigonometric terms
lie in [-1,1], the four values `C +/- A +/- B` enclose the entire native conic
support and every trimmed interval of it. All four must share the same weak side
as other borders; the existing nonzero affine gradient/open-material argument
then excludes the face interior from the plane. The implementation never rounds
origin-plus-axes into synthetic points, normalizes axes, evaluates trig samples
or changes native analytic curves. The global halfspace quota counts coefficient
and corner predicates. Arithmetic failure cannot establish contact.

This deliberately independent sine/cosine rectangle can be loose. An ellipse
centered at height 3.5 with both height coefficients .3125 actually stays below
height 4, but its rectangle reaches 4.125. The coarse test must remain Unresolved.
The proof neither solves conic roots nor claims tight trim-specific ranges.

Fixtures cover a circular cap contact, an ellipse with descending edge parameters,
an outside ellipse touching a box floor, a sheared ellipse with both height
coefficients nonzero, a crossing between below-cap seam endpoints, and an
overshoot of 2^-40 that must not become exact contact despite world tolerance.
The loose-rectangle case remains Unresolved. Disabled policy, source immutability,
work exhaustion and save/reload are covered.

All five currently stored parameter-curve kinds now have a conservative bound
route in this limited affine chart contact proof: Line, Conic, Cubic,
RationalQuadratic and BSpline. This does not establish all contacts, nonlinear
support equations, general curved Booleans, stored NURBS surfaces or editor
publication. Existing numerical map, trim and body-ray assumptions still apply.

Conic contact verification: three rebuilt CTests (face selection, face regions,
Boolean) passed in 3.73 s. They include circular/elliptical cap and floor contact,
sheared axes, descending native parameters, actual crossings, tiny overshoot,
conservative loose support bounds, persistence, source immutability and quota
checks. Ten background Blender checks passed in 1.425 s using the rebuilt binary
at `/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
contract still expects its unsupported-operation error. `git diff --check` passed.
No editor dispatch or storage schema changed.

## Strict interior boxes against curved support boundaries

`use_quadric_bounds` defaults to true. After padded boxes overlap, a tile may be
excluded from a native affine Sphere/Cylinder boundary by proving all eight of
its box corners strictly inside that support's solid implicit region. Exact
`point_quadric_sign` evaluates original support coefficients and stored corner
coordinates without a rounded inverse frame or a tolerance-based zero. Affine
balls and solid infinite cylinders are convex: the convex hull of finitely many
strict interior corners stays strictly interior. This excludes the whole padded
box from the unbounded support surface and consequently its bounded face.

This is symmetric, running at roots and refined tiles, and preserves existing
world/map-error padding. Positive signs are NEVER used as an outside-box proof: a
box can have all outside corners while enclosing or crossing the curved support.
Zero, positive or unresolved signs do not certify exclusion. No boundary contact
is authorized and `allow_boundary_contact` is independent. Clearing one curved
support does not label material; every bounded opposite face still needs to clear,
and the existing closed-body point query determines Inside/Outside only afterward.
The numerical bounds/map/trim/body-ray assumptions remain unchanged.

`max_quadric_visits` defaults to 1048576 (maximum 16777216) and counts corner
predicates globally across the request. Exhaustion fails atomically, without
partial membership states. It is independent of the plane, trim and box budgets.

New regressions cover small Sphere and Cylinder patches inside a closed spherical
band, with coarse overlapping boxes and subdivision disabled. A radius-two
exterior Cylinder patch has a box overlapping the band boxes, but those band
boxes all lie inside its cylinder support: the reverse proof resolves Outside.
A large planar face cuts the sphere at its equator even though all spatial box
corners are outside; it must remain Unresolved. Disabling the proof leaves the
three separated cases Unresolved. A shared dyadic shear preserves all four
expected states. Source immutability and global work exhaustion are checked.

The older cylinder-around-box-corner fixture also resolves directly through
convex interior exclusion of the opposing box faces. Its original adaptive
subdivision regression now explicitly disables this alternative proof, retaining
independent coverage of both methods. No shape-chain recognition or editor
dispatch was added. General curved intersections and Boolean assembly remain
pending.

Convex quadric-bound verification: three rebuilt CTests (face selection, face
regions, Boolean) passed in 3.59 s, including forward/reverse proof, Sphere and
Cylinder supports, sheared frames, positive-corner crossing rejection, disabled
policy, quota exhaustion and source immutability. Ten background Blender checks
passed in 1.031 s using the rebuilt binary at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
contract still expects its unsupported-operation error. `git diff --check`
passed. No editor dispatch or storage schema changed.

## Convex quadratic lower bounds for whole outside boxes

`box_outside_quadric` now supplies a strict exterior proof for native affine
Sphere/Cylinder supports. For the original homogeneous quadratic
`Q(p)=sum(r_i(p)^2)-det^2`, let c be the rounded finite box midpoint. The affine
function `L(p)=sum(2*r_i(c)*r_i(p)-r_i(c)^2)-det^2` satisfies
`Q(p)-L(p)=sum((r_i(p)-r_i(c))^2)>=0`. All coordinates, products and differences
retain exact expansion remainders from the original support and stored reference
coordinates. No rounded inverse or normal is used. Positivity of L at all eight
box corners proves positivity over the whole box and consequently strict exterior
separation from the curved support. The rounded reference point is safe because
the algebraic lower-bound identity holds for ANY c.

This uses the lower affine function at corners, NOT positive Q corner signs. A
box surrounding or crossing a sphere remains unproved despite outside corners.
Contact and inconclusive loose lower bounds also return false; invalid finite
data, reversed bounds, singular frames or arithmetic failure return nullopt.
Degenerate finite boxes are accepted. The classifier tries strict interior
convexity first, then this exterior test, on either side and at refined tiles.
It retains all existing padding and charges eight quadric budget units for each
exterior attempt even if that attempt stops early. Exhaustion remains atomic.
No contact permission or editor dispatch was added.

Direct native kernel checks cover Sphere and Cylinder diagonal exterior boxes,
boxes crossing the support with outside corners, exact contact, adjacent-double
strict separation, loose lower bounds, reversed bounds and singular frames. A
small diagonal Sphere patch now resolves Outside the spherical band with zero
subdivision, including after a common affine shear. The x+y=2.2 planar patch can
also resolve Outside with plane exclusion disabled. Its independent plane-only
regression and the older opposite-curved subdivision fixture disable quadric
proofs so their original algorithms remain exercised. The equatorial crossing
face remains Unresolved. General Boolean publication remains pending.

Exterior quadric-bound verification: the rebuilt native quadric program passed
its new whole-box primitive cases and existing curved-intersection checks. Three
additional rebuilt CTests (face selection, face regions, Boolean) passed in
3.62 s. Ten background Blender checks passed in 1.082 s using the rebuilt binary
at `/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
contract still expects its unsupported-operation error. `git diff --check` passed.
No editor dispatch or storage schema changed.

## Convex curved-support contact for planar open interiors

The opt-in `allow_boundary_contact` policy now permits a planar candidate to
meet a Sphere/Cylinder support along its border when its complete border is
proved contained in that support's closed convex solid. This is a one-sided
inside proof; it does not accept outside polygon corners as proof of exterior
separation. It does not apply to a curved candidate, arbitrary coincident faces
or unsupported borders.

`curve_in_closed_quadric` checks native Line trims and full elliptic Conic
supports against the original homogeneous affine quadric equation. Lines use
exact implicit values at the original curve parameters, without first rounding
world coordinates. Nonpositive endpoint values and convexity contain the whole
segment, including reversed trims. Conics substitute original origin and axes
into twice the implicit equation:

`2Q(t) = C + A cos(t) + B sin(t) + D cos(2t) + E sin(2t)`.

All sixteen `C +/- A +/- B +/- D +/- E` values must be nonpositive, using bounded
exact expansions throughout. The coefficient rectangle conservatively contains
the whole support, regardless of the stored trim. Loose bounds can reject a
valid contained curve. Unsupported curve kinds return false (unproved); invalid
supported data, singular frames and bounded arithmetic failure return no proof.
No sampled point, rounded inverse, tolerance contact band or positional weld is
used. Existing source/map/trim validation remains numerical.

The prepared bounded planar material lies in the convex hull of its complete
border, including holes. If every border lies in a closed convex quadric solid,
so does the whole face. Its OPEN interior is strictly inside: the positive
semidefinite implicit quadratic cannot attain a maximum at an interior planar
point unless constant on that plane. A nonsingular Sphere has no nullspace and
a nonsingular solid Cylinder has only a one-dimensional nullspace, so neither
is constant on a nondegenerate two-dimensional plane. Thus the open face cannot
cross or lie on that curved support, even when border contact is allowed.
Only after excluding every opposing boundary does the existing verified interior
witness seed whole-face membership against the closed opposite body.

The shared request quadric budget reserves two units for each native Line and
sixteen for each Conic attempt, even on an early failed proof. Any exhaustion
fails the request without earlier states. Strict/default classification and the
separated analytic Boolean coordinator continue to reject contact.

Checks include planar native diamonds and full circular disks against closed
spherical-band and cylindrical-band operands; exact border contact resolves
Inside only under opt-in contact policy. A tiny radial overshoot remains
Unresolved. Native persistence, unchanged sources and budget failure are checked.
Direct native tests distinguish original line endpoints from rounded world
positions, adjacent-double conic overshoot, reversed trims, affine shear, sphere
axial extent versus the unbounded cylinder axis, and singular frames.
General curved candidate contact, full curved intersection discovery, final
cut-piece Boolean assembly and the cylinder chain remain pending.

Verification of this addition: rebuilt native quadric and face-selection test
programs passed. The first integration fixture lacked its planar support frame;
that fixture was corrected and the rebuilt face-selection program passed all
contact, strict, crossing, limit and persistence checks. Rebuilt face-region and
Boolean programs passed two CTests in 1.50 s. Ten background Blender checks passed
in 1.388 s. Blender rebuilt at `/home/molotovgirl/Desktop/build_linux/bin/blender`.
The cylinder-chain host check still expects unsupported-operation failure.
No editor dispatch, stored schema or texture UV transfer changed. Nothing pushed.

## Shared straight planar boundary contacts

Straight planar one-sided proofs now use original spatial Line parameters and
exact endpoint-on-support and endpoint-halfspace predicates. This handles faces
without stored parameter curves without manufacturing projected contact points.
A second proof handles a nonconvex candidate crossing the other's support plane:
the OTHER planar polygon must lie weakly on one side of the candidate plane, with
at least one strict sign, and every remaining contact must belong to the
candidate's native boundary. Contact endpoints require common native vertex IDs;
entire on-plane edges require common native edge IDs. Every participating Line
endpoint must be exactly on its own support and exactly equal its stored native
vertex, checked with expansions before using identities. No proximity test or
rounded endpoint equality establishes incidence.

The other polygon's OPEN interior then stays strictly off the candidate plane;
its boundary contacts lie only on the candidate boundary. Thus the candidate's
open material avoids the whole bounded opposing face. Entire coplanarity and
opposing polygons spanning both sides remain unproved. The proof checks holes
as well as outer loops. Prepared connected trim assumptions still apply. Cached
straight-border data are immutable, and all exact predicate work consumes the
request's existing shared halfspace quota.

The complete supplied-graph Boolean test exercises a face with a rectangular
hole against cut pieces from a box entering the solid. A separately reidentified
but geometrically identical opposing boundary edge must remain Unresolved even
when the opposite operand remains topologically closed. The two-L-shaped-face
fixture, where BOTH pieces straddle the other's plane, is also explicitly kept
Unresolved; this proof does not establish general finite contact intervals.

## Complete finite straight-planar contact intervals

The two-L-shaped-face limitation above now has a conservative finite contact
partition. Both prepared faces must have straight planar borders, exact native
endpoint coordinates and exact support incidence. For each border against the
other plane, all zero endpoints and all strict sign-changing crossings are
collected. Crossing parameters must be exactly certified on the original Line,
strictly inside its trim, with exactly representable world coordinates. A
rounded approximation does not qualify. Entire coplanarity remains unresolved.

The common-line points are ordered by a varying world coordinate. Equal scalar
coordinates require equal complete exact positions. These are proof witnesses;
no event allocation, topology alias or positional weld occurs. Exact projected
polygon winding classifies every isolated contact and an exactly representable
midpoint in every consecutive open interval, including outer-minus-holes
material. Complete border contacts establish that winding cannot change within
an interval; this is not inference from isolated samples. Bounded polygons have
no line material beyond the extreme contact points.

Any candidate open material meeting the opposite closed face prevents exclusion.
Shared boundary intervals require a common native edge covering the WHOLE
interval, checked in all world coordinates. Isolated common boundary points
require a common edge or vertex identity. Separately owned but geometrically
identical contacts remain unresolved. Exact arithmetic failure, nonrepresentable
roots/midpoints, coincidence or work exhaustion yields no proof. All preparation,
contact collection, winding and identity predicates consume the request's
existing shared halfspace work limit; existing source/trim numerical contracts
remain applicable.

All three supplied-graph Boolean operations now pass the overlapping-box
regression whose two L-shaped pieces straddle the opposing support planes.
Expected volume and closed shell checks verify final material assembly. Axis
permutation and an affine shear exercise the same proof without shape/axis
branches. Missing cuts and separately reidentified contact edges continue to be
rejected. This adds no curved/curved support discovery or editor routing.

Verification of the finite-contact addition: the rebuilt face-selection program
passed all three L-shaped Boolean operations, affine variants and the existing
unjoined-edge, missing-cut, contact, quota and persistence regressions. Rebuilt
face-region and Boolean programs passed two CTests in 1.35 s. Ten background
Blender editing/save/reload checks passed in 1.127 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
The cylinder-chain host test still expects unsupported-operation failure; no
editor dispatch or stored schema changed. Nothing pushed.

## Oblique plane contact on regular cylindrical faces

The opt-in open-interior contact policy now has a spatial-border proof for
regular Cylinder candidates against Plane supports. In the native cylinder chart,
the plane equation is `F(u,v)=C+A cos(u)+B sin(u)+D v`. Exact original-coefficient
predicates must establish `D != 0`, so F has no stationary interior point. If all
complete borders have one weak sign and at least one strict sign, compactness
places the extrema on those borders. The open material then has that strict
sign, even when border curves meet the cutting plane. This covers oblique planes
whose equations are nonlinear in the angular coordinate; no special body shape
or cylinder-chain branch is introduced.

Native spatial Line borders use original endpoint parameters, Conics use all
four exact `C +/- A +/- B` coefficient corners over the entire support, and
positive-weight BSpline/RationalQuadratic borders use original control hulls.
Spline trims must fit the active domain; rational quadratic trims stay in [0,1].
Loose support/hull bounds, mixed signs, zero axial projection, unsupported curve
kinds and arithmetic failure provide no proof. Entire zero borders remain
unresolved. Predicate work shares the request halfspace limit. Source curves,
parameter maps and topology remain immutable; no rounded endpoint sampling,
curve conversion, topology weld or tolerated plane snapping establishes contact.
Existing numerical native support/map/trim preparation assumptions still apply.

The regression constructs a tilted affine Cylinder and two native patches with
a shared planar conic rim. Missing maps are fitted and verified by the existing
chart-region builder. Against a closed box, the lower patch resolves Inside and
the upper Outside under contact policy; the uncut patch crossing the plane
remains Unresolved. Strict policy leaves both contact patches Unresolved.
A common affine shear preserves all decisions; quota failure, storage and source
immutability are checked. This verifies curved cut-piece classification; no
complete curved-body Boolean or Cylinder/Cylinder discovery is claimed.

Verification: expanded face-selection program passed original and sheared
inside/outside/crossing cases, strict-policy decisions and quota failure. The
initial shear fixture kept the original world-distance map allowances after
stretching the geometry; its validation failed. The corrected fixture scales
those allowances by a conservative transform norm and explicitly validates both
source models. Fitted parameter curves remain immutable. The expanded native
program takes several minutes; that runtime needs profiling before interactive
integration. Rebuilt face-region and Boolean programs passed two CTests in
1.48 s; ten Blender editing/save/reload checks passed in 1.370 s. Blender rebuilt
at `/home/molotovgirl/Desktop/build_linux/bin/blender`. No editor routing or
stored schema changed; the cylinder-chain host contract remains an expected
unsupported operation. Nothing pushed.

## Native cubic spatial borders on cylindrical cut pieces

The nonzero-axial-derivative Cylinder/Plane proof now covers Cubic borders as
well as Line, Conic, RationalQuadratic and BSpline borders. It composes the
original spatial cubic coefficients with the original plane equation using
bounded exact expansions. The common `cubic_bernstein_ordinates` helper restricts
the resulting scalar power polynomial to the original trim and returns three
times its four Bernstein ordinates. All ordinates must share the same weak side
as the other complete borders. A positive scale avoids division by three; the
trim difference is expanded as separate products, without rounding `b-a`.

The existing UV cubic halfspace proof now uses that same helper. Endpoint/control
ordering and predicate charges are retained. Arbitrary finite forward, reverse
and shifted trims remain supported; loose control hulls and expansion failures
establish no proof. No endpoint/midpoint sampling or curve conversion is used.
This completes a conservative route for every currently stored native curve kind
in the oblique Cylinder/Plane border proof, subject to each kind's restrictions.
It does not add a new stored surface type or general curved contact.

The oblique-cylinder fixture now uses native cubic generator curves with
`v(t)=t+k*t*(t-a)*(t-b)` and exact endpoints. They have nonzero cubic terms,
monotone interiors, explicit checked cubic parameter curves and both forward and
reversed original trims. Lower, upper and crossing patches retain the same
inside/outside/unresolved expectations, including affine shear, strict policy,
quota and persistence checks. Existing UV regressions cover real interior
overshoot and unit/shifted/reversed cubic parameterizations through the shared
helper. General curved-body Boolean assembly and cylinder chains remain pending.

Verification of the cubic addition: rebuilt face-selection program passed in
233.70 s, including genuine cubic generator borders, original/sheared inside,
outside and crossing cases, strict mode, quotas, persistence and the existing
UV cubic unit/shifted/reversed trim and overshoot regressions. The rebuilt
quadric program passed. Rebuilt face-region and Boolean programs passed two
CTests in 1.42 s; ten background Blender checks passed in 1.816 s. Blender rebuilt
at `/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
This regression remains a several-minute native program; no new interactive
editor capability or general curved-body Boolean is claimed. Nothing pushed.

## Spherical plane contact with excluded stationary points

The shared curved-border Plane proof now also accepts regular Sphere candidates
when BOTH stationary points of that plane equation on the complete affine sphere
are proved outside the padded box enclosing the whole candidate material. This
is sufficient to rule out an interior minimum, maximum or zero with one-sided
complete borders. Boxes containing an extremum remain unproved, including an
extremum on the box; no witness-only border argument is accepted.

`sphere_plane_extrema_outside_box` computes exact expansion coefficients
`alpha_i = (plane.u cross plane.v) dot sphere.axis_i`, `H=sum(alpha_i^2)` and
`N_j=sum(sphere.axis_i[j]*alpha_i)`. The two stationary coordinates are
`sphere.origin[j] +/- N_j/sqrt(H)`. Their ordering against each original box bound
is decided from exact signs and squared comparisons, with both operand signs
checked BEFORE squaring. No approximate square root, inverse frame or extrema
position is constructed. Both extrema must be strictly excluded along at least
one box coordinate. Degenerate supports/planes, reversed/nonfinite boxes and
bounded expansion failure return no proof. Classification reserves 32 shared
halfspace predicate units for each stationary-point exclusion attempt.

The existing native spatial-border check is reused for all five curve kinds.
Conic bounds now optionally use exact sign strips: cosine in [0,1] for trims in
[-1,1], sine in [0,1] for trims in [0,3], sine in [-1,0] for trims in [-3,0]. These
follow from 1 < pi/2 and 3 < pi, use only integer coefficient corners, and fall
back to [-1,1] elsewhere. Descending trims use their original min/max; no rounded
trigonometric endpoint or angular wrapping establishes a sign. The strips remain
conservative and can leave valid trimmed arcs unresolved.

Kernel checks cover axis and irrational diagonal extrema, both sign branches,
exact and adjacent-double box contact, and singular inputs. Integration checks
use spherical latitude patches meeting a box cap: the lower patch is Inside,
the upper Outside, and a patch crossing the plane stays Unresolved. Strict mode
still rejects contact. A common affine shear preserves decisions; work limits,
storage and source immutability are checked. Native support/parameter-map/trim
validation retains its existing numerical assumptions. At this stage, spherical contact with any extremum in the box was unproved;
the subsequent safe-sign extension below relaxes that restriction. General
curved/curved discovery, complete curved-body assembly and the cylinder chain
remain unfinished.

Verification of the spherical addition: expanded face-selection program passed
in 226.12 s, including spherical inside/outside/crossing and original/sheared
cases, strict policy, quota failure, persistence and source immutability. An
explicit contact-enabled bulge regression (all borders on one side but an
interior extremum crossing the plane) remains Unresolved. The rebuilt quadric
program passed axis/irrational/negative-branch/extrema-contact checks. Rebuilt
face-region and Boolean programs passed two CTests in 1.49 s; ten background
Blender checks passed in 1.651 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
No editor routing or stored schema change; general curved Booleans and the
cylinder-chain host case remain unfinished. Nothing pushed.


## Safe stationary points inside a spherical material bound

The optional curved/plane boundary proof now also admits stationary points
strictly on the same side as the complete native border. For an affine sphere,
write the plane equation as C + alpha dot q on the unit sphere, with
H = sum(alpha_i^2) > 0. Its stationary values are C +/- sqrt(H). Their exact
signs follow from the signs of C and C^2-H; no rounded root, normal, inverse
frame or evaluated extremum enters the decision.

`sphere_plane_extrema_on_side_or_outside_box` requires each extremum either to
have the requested strict sign or to be strictly outside the existing complete
padded material bound. Zero extrema still require box exclusion. The classifier
first proves the complete border weakly one-sided with a nonzero sign, then
checks stationary points with that same sign. Thus a safe interior extremum no
longer blocks the proof, while a hidden wrong-side bulge remains unproved. The
bounded algebraic work reserves 48 shared halfspace policy visits. Default
strict mode and the separated no-cut coordinator retain their contact policy.

Primitive regressions distinguish safe/wrong-side interior extrema, both
branches, exact tangent contact, adjacent-double crossing/separation, irrational
stationary values, reversed plane orientation and common affine shear. The old
box-exclusion primitive retains its strict contract. A duplicated earlier test
block was removed. This extends an internal classification proof; it does not
add surface-pair discovery, stored NURBS surfaces or editor curved Booleans.

Verification: rebuilt Blender and four native test programs. Quadric checks
passed; face-selection checks passed in 235.99 s, including contact-enabled
hidden bulge, original/sheared spherical cases, strict mode and quota failure.
Face-region and Boolean CTests passed in 1.51 s. Ten background Blender checks
passed in 1.646 s (the cylinder-chain check still expects the unsupported
operation error). `git diff --check` passed. Executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing pushed.


## Correlated full-conic plane bounds

The spatial border proof for curved/plane pieces now tries an exact whole-Conic
side bound before the existing trimmed sin/cos rectangles. For
F(t)=C+A*cos(t)+B*sin(t), a nonzero C with C^2-A^2-B^2 >= 0 proves every
point weakly on the sign(C) side, with some strict points on every nonempty
parameter interval. This preserves correlation between sine and cosine; e.g.
C=5,A=3,B=4 has exact tangency although the independent rectangle crosses.

`conic_plane_support_side` returns -1/+1 for that weak side, zero for unproved
crossing/coplanarity, and nullopt for invalid data or bounded arithmetic failure.
Original coefficients and exact expansions decide the inequality. No root,
trigonometric sample, approximate normal or distance band supplies the sign.
Both curve and plane frames must be nondegenerate. Whole-support tangency is
permitted only as a boundary bound; the complete face proof must still exclude
zero/wrong-side interior stationary points. A failed full-support inequality
falls back to the existing conservative trimmed-arc rectangles. Arithmetic
failure fails the face proof closed. The attempt reserves 16 shared halfspace
policy visits per Conic; native topology and storage are untouched.

Regressions cover correlated 3/4/5 tangency on both sides, adjacent-double
crossing/separation, a tiny secondary amplitude whose square must not vanish,
coplanarity, irrational amplitude, plane reversal, common affine shear and
invalid frames/nonfinite input. This remains an internal classification step.
General curved intersection discovery, complete curved assembly, stored NURBS
surfaces and the cylinder chain remain unfinished.

Verification: rebuilt Blender and all four affected/related native test programs.
Quadric tests passed; face-selection passed in 246.08 s, including contact-enabled
hidden-bulge and original/sheared sphere/cylinder cases, strict mode and quotas.
Face-region and Boolean CTests passed in 1.71 s. Ten background Blender checks
passed in 2.931 s; the cylinder-chain check still expects unsupported operation.
Executable: `/home/molotovgirl/Desktop/build_linux/bin/blender`.
`git diff --check` passed. No editor routing/schema change. Nothing pushed.


## Strict support separation for axial-parallel cylinder/plane pairs

`cylinder_plane_support_strict_side` proves strict separation of an entire
unbounded affine Cylinder from a Plane. It requires an exactly zero axial
projection and the strict radial inequality C^2>A^2+B^2. Tangency and every
nonzero axial projection remain unproved. The correlated radial calculation
shares the existing Conic implementation, with strict equality handling; no
rounded normal, root or tolerance creates a parallel plane or clearance.

The whole-face classifier attempts this support proof in either operand
orientation when `use_plane_bounds` is enabled, reserving 32 shared halfspace
visits per eligible pair. It precedes optional boundary contact proofs and is
valid in the default strict mode: neither support can intersect, so no trim or
interior stationary-point reasoning is required for this pair. Other proofs may
still resolve pairs where this attempt is unproved. It does not discover cuts.

A whole-face regression places a cylinder patch beside a diagonal prism wall
x+y=1.5, with overlapping coarse boxes. With quadric proofs disabled and bound
subdivision depth zero, plane support separation must classify Outside; disabling
plane proofs must leave it Unresolved. Common affine shear, quota exhaustion,
source immutability and storage round trip are checked. Primitive tests include
exact 3/4/5 tangency, both strict sides, adjacent-double clearance/crossing, tiny
nonzero axial slope and degenerate frames. General curved intersection discovery,
complete curved assembly, stored NURBS surfaces and the cylinder chain remain
unfinished; no editor routing or storage schema change.

Verification: Blender and four native test programs rebuilt without compiler
warnings. Quadric checks passed. The new whole-face regression also passed in
isolation (including common shear, disabled proof and quota rejection), then the
full face-selection program passed in 173.93 s. Face-region and Boolean CTests
passed in 1.19 s; ten background Blender checks passed in 1.402 s. The
cylinder-chain host check still expects unsupported operation. Build:
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
Nothing pushed; general curved Booleans remain unfinished.


## Shared whole-support plane bound for affine quadrics

The earlier cylinder-only API has been replaced by
`quadric_plane_support_strict_side`, handling native affine Sphere and Cylinder
supports. It computes exact plane projections alpha on the original frame and
compares C^2 with sum(alpha_i^2). Sphere uses all three bounded coordinates;
Cylinder uses its radial two only when its axial projection is exactly zero.
This is the support-function bound of an affine unit sphere/circle. Tangency
never supplies strict clearance. An invertible frame and nonzero projected
normal are required; nonfinite data, invalid types and arithmetic failures
return nullopt. Arbitrarily small nonzero cylinder axial terms stay unproved.

Both quadric types and the earlier Conic border bound share the exact squared
norm/sign calculation, retaining the different strict/weak contracts. The
whole-face classifier now attempts the common support proof in both operand
orientations under `use_plane_bounds`, reserving the same 32 shared policy units.
Default strict mode can clear the pair without subdividing the curved chart or
classifying contacts; full source/trim validation still precedes classification.

Whole-face diagonal-prism regressions now cover Sphere and Cylinder patches,
both original and sheared, with overlapping coarse boxes and all refinement and
quadric-box proofs disabled. Enabling plane proofs must resolve Outside;
disabling them must remain Unresolved. Quotas and persistence remain checked.
A three-axis 3/4/12/13 affine sphere regression tests exact tangency,
adjacent-double clearance/crossing, both sides and common shear; changing that
support to an unbounded cylinder must invalidate axial clearance. Existing
cylinder and weak Conic tests retain their contracts. This is classification
work, not curved-pair intersection discovery or completed curved Boolean assembly.

Verification: rebuilt Blender and four native test programs without compiler
warnings. Quadric tests passed, including three-axis sphere tangency/clearance
and unchanged cylinder/Conic contracts. Both whole-face diagonal-prism fixtures
passed in isolation, including sheared geometry, disabled proof and quota checks.
Full face-selection passed in 178.29 s. Face-region/Boolean CTests passed in
1.85 s; ten background Blender checks passed in 2.523 s. The cylinder-chain host
check still expects unsupported operation. Executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
Nothing pushed. General curved Booleans remain unfinished.


## Strict curved/curved support separation on a witness axis

`quadric_supports_separated_on_axis` handles entire affine Sphere/Cylinder
supports. A supplied finite nonzero direction n is a witness proposal, never
an assumed normal or an intersection result. Project the original frames:
D=n dot (center2-center1), Hk=sum((n dot frame_ki)^2). Sphere uses all three
axes; Cylinder requires exact zero axial projection and uses its radial two.
Then |D| > sqrt(H1)+sqrt(H2) strictly separates the full projection intervals.
The bounded exact predicate first requires T=D^2-H1-H2 > 0, then
T^2 > 4*H1*H2. Both checks are necessary before squaring. No rounded root,
normalization, inverse frame or tolerance band establishes separation. Touching,
poor witness directions, crossing and nonzero unbounded axial projections are
unproved; invalid frames/axes and arithmetic failures return nullopt.

The classifier proposes the rounded difference of stored centers as its axis;
the predicate still computes D and frame projections from original coefficients
and that supplied axis. Coincident centers/nonfinite or zero witness directions
skip this attempt. Under `use_quadric_bounds`, each eligible pair reserves 64
shared quadric policy visits. This precedes finite-box refinement and proves
strict clearance in either operand orientation. Other geometric proofs retain
their fallbacks. It is conservative: no complete separating-axis search and no
claim that every separated pair will be recognized by this single proposal.

Tests cover diagonal overlapping boxes, poor/reversed witness axes, exact and
adjacent-double touching/crossing, unequal radii, sphere/cylinder and
cylinder/cylinder pairs, tiny unbounded axial slopes, singular frames and a
common shear with an explicitly transformed witness. A whole spherical face
opposite a closed spherical band must classify Outside at refinement depth zero;
disabling quadric proofs leaves it Unresolved, and tiny work quotas fail
atomically. Source/storage round trip is unchanged. This adds strict separation,
not curved/curved intersection discovery, contact ownership or Boolean assembly.

Verification: Blender and four native test programs rebuilt without compiler
warnings. Quadric tests passed, including exact and adjacent-double projected
gaps, both supported types, poor/reversed axes and transformed affine witness.
The new whole-face curved/curved fixture passed in isolation. Full face-selection
passed in 160.58 s, retaining hidden-bulge, original/sheared contact, strict mode,
quota and persistence regressions. Face-region/Boolean CTests passed in 1.52 s;
ten background Blender checks passed in 1.459 s. The cylinder-chain check still
expects unsupported operation. `git diff --check` passed. Executable:
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Nothing pushed.
General curved Booleans remain unfinished.

## Complete automatic discovery through closed Boolean assembly

The inside/outside blocker was an orchestration gap. Automatic operand collection
already resolves every opposing source-face pair or proves it separated, rejects
unsupported/uncertain branches, and builds their complete finite cuts. Closed
operand reconstruction then partitions those cuts into connected native regions.
The supplied-graph classifier did not retain that guarantee and tried to establish
boundary clearance independently for every rebuilt face. In particular, L-shaped
Cylinder regions straddle the other unbounded Cylinder below its finite cap, while
their real finite intersections are already shared native borders. Conservative
box/halfspace clearance correctly remained unresolved for that supplied-graph path.

boolean_analytic_face_groups now uses a private complete-discovery path, directly
and synchronously after its own successful automatic collection. It still requires
closed input and rebuilt operands. An additional coverage check requires every
retained cut fragment to occur as two opposite native border uses on the rebuilt
pieces of EACH original incident face, with one owner per operand. Missing,
retired, singly used or inconsistent cuts cannot authorize classification.

Under the existing numerical discovery and valid embedded-solid contracts, this
complete cut coverage establishes that no opposing boundary crosses a connected
region's open interior. A checked interior witness can therefore determine its
uniform Inside/Outside value. Witness preparation validates each connected trim
and preserves original supports/charts; body queries use the complete closed
opposing operand. Boundary/Uncertain witnesses fail instead of receiving an
invented side. Selection and native closed-shell assembly/pruning still run for
every operation, including intentional empty results.

The coverage choice is a private implementation enum. It is not a public option,
stored graph flag or persisted shape property. boolean_analytic_cut_graph always
uses the independent whole-region clearance path for caller-supplied graphs;
missing/altered/stale graphs cannot acquire the automatic guarantee. A shared
internal analytic_classification_policy.hh validator keeps all policy validation
identical between paths. Connected-region/witness budgets, pair quotas, numerical
policies, source validation and closure checks remain enforced. Optional box
clearance can be disabled after successful complete discovery without losing its
separate constructive coverage guarantee.

The closed analytic regression now completes Union, Intersect and Subtract on
the two overlapping closed Cylinder operands, in BOTH operand orders. Each result
is one closed native shell: 8 Union faces, 6 Intersect faces, and 7 Subtract faces.
Seventy-two points per operation/order (432 total) match independent analytic
Cylinder set-membership equations. Native Line/Conic curves, save/reload and
immutable input data are retained. This is the first end-to-end intersecting
curved-solid Boolean fixture in this internal automatic pipeline.

Negative regressions retain failure for incomplete pair discovery, disabled
curved-border discovery, open operands, classification pair/witness-work limits,
invalid policy, supplied graphs with omitted cuts or altered maps, and coincident
caps lacking overlap ownership. The earlier coefficient/provenance/root-identity
and border-orientation regressions still run in the same program. These checks
establish the tested workflow, not general curved-surface Boolean completeness.

The original equal-height cylinder-chain case still needs coincident face/region
ownership; equal-height overlapping caps deliberately remain unresolved. Broader
curved/curved surface families, native general NURBS surface storage, broader
intersection root identity and Blender editor dispatch remain unfinished. The
strict supplied-graph classifier also retains its current curved contact limits.
The automatic entry point must be used to exercise complete-discovery membership.

Verification: seven native test programs and ten background Blender checks passed.
The end-to-end curved Boolean regression was confirmed failing against the
preceding implementation. All six operation/order combinations now pass closed
assembly and 432 independent analytic membership checks, along with the negative
coverage/policy/coincidence tests. The supplied-graph whole-region and larger
quadric/face-selection regressions still pass. Rebuilt
`/home/molotovgirl/Desktop/build_linux/bin/blender`; whitespace checks passed.
Nothing pushed.
