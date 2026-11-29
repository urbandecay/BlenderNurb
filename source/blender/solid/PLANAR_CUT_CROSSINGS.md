# Automatic crossings between planar native line cuts

`discover_planar_cut_crossings` discovers transverse crossings between native
Line cut edges that share incident planar faces, including established native
endpoint incidences. It returns native edge
IDs and original curve parameters as `IntersectionEvent` attachments. Those events
feed `partition_intersection_graph`, whose fragments then feed
`split_intersection_faces`. This completes that internal path without requiring
the caller to supply the point of an ordinary interior line crossing.

Source geometry and every cut incidence/map are checked before solving. Native
cut IDs determine traversal order. Pairs are enumerated per incident face and
deduplicated, so sharing multiple faces does not duplicate a crossing. Conservative
world bounds first exclude separated finite trims. For remaining candidates,
outward long-double interval operations enclose a two-coordinate line solve using
the strongest direction determinant. Root intervals exclude out-of-trim support
crossings; accepted interior roots must be clear of endpoints and have small
world-space construction uncertainty. Both evaluated 3D curves must agree within
the requested world tolerance. The first curve supplies the position, with no
averaging, geometry replacement or positional welding.

This follows a numerical tolerance policy; it is not a formal exact-arithmetic
certificate of B-rep topology. Original input face-pair trimming and source
correspondence assumptions still apply. Candidate lines with parallel/uncertain
directions (except proved collinear contacts, separated collinear trims and
separated parallel supports below), overlapping bounds
requiring overlap decisions, unestablished contacts
near endpoints and unsupported curve/surface types return Unresolved. Existing
transverse shared endpoint contacts can remain unchanged only when their stored
vertex and evaluated curve positions agree at the requested tolerance. Distinct
endpoint identities are never merged by proximity. A new endpoint incidence
requires expansion predicates establishing that the ORIGINAL native line
endpoint expression lies on the other line in all three coordinates. The code
retains product/sum remainders and fails if their arithmetic range is insufficient.
The established endpoint parameter must also lie inside the enclosed root interval,
and its stored vertex must agree at the requested world tolerance. One incident
endpoint produces a T event that reuses its vertex and subdivides the other edge.
Two established incident endpoints produce an explicit identity-reconciliation
event, selecting the lowest stored vertex ID and checking every stored position.
Rounded position equality alone never establishes this incidence. The predicate
establishes a local endpoint relation, not complete or exact B-rep topology.
Repeated parameter keys on a shared cut can now establish a multiway junction
when expansion predicates prove that their exact rational line roots describe
one common point in three coordinates. Rounded parameter or point equality alone
does not prove this relation. Near but distinct exact roots remain unresolved;
their stored proximity is never sufficient to join them. Collinear adjacent
fragments are not resolved by the shared transverse endpoint rule.

Candidate reports carry a disjoint-set identity graph. A later pair can join two
previously separate report components through shared exact parameter keys and
the coefficient predicates. Attachments are deduplicated by original edge ID;
each edge keeps its own parameter. The lowest existing endpoint ID supplies a
stored vertex when present; otherwise the earliest canonical report supplies
the position. Every incident curve and stored endpoint is checked against that
position at the requested tolerance. Unrelated reports are never joined solely
because their positions coincide. Final event IDs and attachment order are
deterministic for reordered cut records.

Each accepted pair now retains its original line-root numerator and denominator
as bounded expansions. Roots on a repeated edge must satisfy exact cross-product
equality of their ratios. Cross-curve point equality clears denominators before
checking all three native coordinate expressions. No quotient division or double
root representative participates in that identity predicate. This resolves true
1/3-parameter junctions and different denominators at one point, while retaining
the original double representatives for native subdivision. Interval construction
and world-position tolerances still validate those stored values. Expressions
are limited to 256 expansion terms; insufficient range/capacity stays Unresolved.
Witnesses are transient solver metadata and do not change Model storage.

Stored root representatives now use exact nearest-cell certification instead of
rounding the midpoint of each independently computed root interval. An expansion
estimate proposes a double; exact signs of `2*N - D*lower - D*upper` compare the
root against adjacent-double midpoints without rounding those midpoints. At
most 16 correction steps find a certified nearest finite value; ties choose the
smaller numerical value, and interior zero representatives normalize to +0.
Arithmetic/range limits remain Unresolved. This makes equivalent rational roots
select the same parameter independently of report enclosure bias, denominator
sign or scaling. Enclosure-width, trim clearance, world-construction and vertex
checks still apply. Native endpoint parameters retain their established identity
checks and original stored values. No source curve moves to fit the representative.

Results are atomic: a later ambiguous pair or exhausted limit removes all earlier
events while retaining diagnostic comparison counts. Event IDs are local to the
discovery transaction. Default caps are 262144 distinct candidate pairs and 131072
events, with configurable maxima of one million each. Input cuts are capped at
131072, incidences at 524288, and pair enumeration occurrences (including duplicate
face occurrences) at four times the pair cap. Root proximity queries use ordered
maps. Candidate/merged attachment visits share `max_junction_visits` (default
1048576, maximum 16777216), including final output visits. Intermediate reports
are bounded by pair/work caps and may exceed the FINAL event cap before transitive
merging. Final unique events must fit max_events, with at most four times that
many total attachments, matching event reconciliation's policy. A final one-event
cap therefore permits two intermediate components that are proved to be one
four-cut junction. Validation and complete native map checks have separate costs. Empty cuts
still validate the model and options.

Checks in `solid_intersection_graph_test` connect automatic discovery to native
subdivision and face reconstruction. A known X fixture yields the same encoded
junction and four quadrants per planar occurrence as manually supplied roots.
Translated/sheared 3D frames, descending native trims, cut-record order, two
separate crossings, finite-trim exclusion and separated parallel bounds are
covered. Endpoint tests cover native trim parameter .5, descending trims, affine
3D frames, deterministic record order, a stored endpoint reused without allocating
a second vertex, explicit endpoint aliases and three reconstructed face regions
per planar occurrence. Saving/reloading preserves the resulting geometry.
Other checks reject overlaps, near-parallel cuts, unestablished near-endpoint
contacts, nearby distinct roots, unestablished multiway witnesses, projected-only 3D intersections,
unsupported curves, invalid maps/tolerances and exhausted event/pair caps. Source
geometry remains unchanged. Coincident face occurrences in the X fixture test
construction only; they do not establish Boolean coincidence handling.

A cancellation regression uses the native expression `1 - 10 * .1`: ordinary
double evaluation rounds it to zero, while its exact input-coefficient value is
nonzero. That apparent endpoint contact remains Unresolved. This specifically
checks that the incidence predicate does not substitute rounded coordinate or
distance equality for the original curve relation.

Multiway regressions connect three native cuts through automatic discovery to
one junction, six cut fragments and six reconstructed regions per planar
occurrence. The result matches independently supplied crossing roots. They check
input ordering, an affine 3D frame, source immutability and persistence. A mixed
interior/endpoint junction reuses its stored vertex and reconstructs four regions
per occurrence. Sparse incidences across five planar face records require a
transitive merge of two intermediate event components; the resulting one event
retains all four cuts at an exact final output cap. Five-cut junctions check
attachment limits, while exhausted visit budgets return no partial events.

Rational-witness tests reconstruct six regions per occurrence from three cuts
meeting at native parameter 1/3, preserve save/reload and source data, and retain
the same topology under record reversal and affine 3D frames. Mixed 1/3, 1/5 and
1/7 parameters establish the same junction. A tiny origin offset creates distinct
exact roots whose double representatives coincide; this fails atomically, as
does a nonzero third-coordinate mismatch below the position tolerance. These
checks establish local line-junction identity only, not complete Boolean topology.

Nearest-cell regressions use known exact roots halfway between adjacent doubles,
including positive/negative parameters and an odd lower significand. They verify
the chosen lower tie value, one shared junction/six fragments, reordered report
stability, native save/reload and unchanged input. A stricter world tolerance
rejects representatives whose unavoidable rounding error is too large. These
fixtures are discovery/subdivision checks; their wire endpoints are not connected
to source borders for face reconstruction. Explicit vector-based fixture setup
avoids a GCC 14 internal compiler crash in temporary aggregate construction.

This is internal kernel work. Complete curved intersections, overlap/tangency
handling, stored general NURBS faces, whole-region classification, final shell
assembly and the general editor Boolean path remain unfinished. Repeated cylinder
unions are not enabled by this stage.

Initial interior-crossing verification: rebuilt Blender and the native intersection-graph, face-region,
edge-partition and spline-plane test targets in the existing build_linux folder.
All four targeted CTest programs passed (33.52 seconds). All nine Blender host
checks passed (1.361 seconds for the Python suite). `git diff --check` passed.
The executable remains `/home/molotovgirl/Desktop/build_linux/bin/blender`.
These checks cover the stated planar cut-discovery scope, not complete curved
Boolean coverage or interactive performance.

Endpoint-incidence verification: rebuilt Blender and all four affected native
targets. The four targeted CTest programs passed (33.56 seconds), including T
reconstruction, reversed trims, affine frames, explicit aliases, source/storage
preservation and the rounded-incidence rejection. Nine Blender host checks passed
(0.984 seconds for the Python suite). `git diff --check` passed. The build stays
in `/home/molotovgirl/Desktop/build_linux/bin/blender`; this does not establish
general curved Boolean or interactive modeling coverage.

Initial multiway-junction verification (before rational witnesses): rebuilt Blender plus the intersection-graph,
face-region, spline-plane and edge-partition native targets. All four targeted
CTest programs passed (31.95 seconds), including transitive merging at an exact
final cap, five-cut attachment limits and the unestablished 1/3-witness rejection.
All nine Blender host checks passed (0.843 seconds for the Python suite).
`git diff --check` passed. No general Boolean editor dispatch is enabled by this
stage; the executable remains in `/home/molotovgirl/Desktop/build_linux/bin`.

Rational-witness verification: rebuilt Blender and all four affected native test
targets. All four targeted CTest programs passed (32.76 seconds), including the
new fractional-root reconstruction and false-merge rejections. All nine Blender
host checks passed (0.894 seconds for the Python suite). `git diff --check`
passed. General curved Boolean coverage and interactive modeling performance
remain outside these checks.

Nearest-representative verification: rebuilt Blender and the four affected
native targets. All four targeted CTest programs passed (33.60 seconds), including
the new midpoint, ordering, persistence and strict-tolerance checks. All nine
Blender host checks passed (0.933 seconds for the Python suite).
`git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. These checks do not establish
complete curved Boolean coverage or interactive modeling performance.


Collinear fragments with exactly one already shared native endpoint can now be
resolved without new events. Bounded expansion predicates require exactly parallel
support directions and equality of the original endpoint coefficient expressions
in all three coordinates. Signs of a nonzero direction component and the original
trim ordering establish that the finite trims extend to opposite sides. This
excludes an overlap without subtracting or multiplying potentially extreme trim
values. Both evaluated endpoints must also agree with the stored vertex at the
requested world tolerance. Distinct vertex identities, same-side overlaps,
near-parallel bends and sub-tolerance coefficient mismatches remain Unresolved.
Arithmetic limits do not authorize proximity welding. This path uses the existing
pair budget and a fixed number of bounded predicates per pair.

Regression coverage rediscovers already subdivided X graphs in axis-aligned and
affine 3D frames, compares unchanged native models after another partition pass,
reconstructs four regions per occurrence and checks persistence. Separate fixtures
check different support origins/scales, reversed direction, descending trims,
record order, shared-endpoint overlap rejection, distinct endpoint identities,
near-parallel bends and an exact coefficient mismatch of 1e-20 despite a shared
vertex. No general overlap merging or editor dispatch is added.

Adjacent-fragment verification: rebuilt Blender and the four affected native
targets in build_linux. All four targeted CTest programs passed (31.73 seconds),
and all nine Blender host checks passed (0.849 seconds for the Python suite).
`git diff --check` passed. No new compiler warnings were reported in this build.
The executable remains `/home/molotovgirl/Desktop/build_linux/bin/blender`.
The cylinder-chain failure remains an expected unsupported case in the host
contract checks, not a successful curved Boolean regression.


Finite collinear separation now complements shared-endpoint recognition. When
coarse axis bounds cannot exclude a pair, exact bounded expansion predicates can
prove parallel directions, a common support line, endpoint order and a strictly
positive gap between the nearest trim endpoints. Their exact squared distance is
compared with the requested world tolerance squared. Only a strictly larger gap
is excluded; equality, a smaller gap, overlap, insufficient arithmetic range and
any already shared endpoint identity remain unresolved through this route.
Thus an exact gap in the original coefficient expressions cannot be confused
with a rounded endpoint contact. Each pair adds a fixed number of bounded
predicates and retains the existing pair/work caps. No curve or vertex moves.

The diagonal regression has an exact 3-4-5 gap, with each coordinate below world
tolerance while its length is just above it. Tests compare equality and both
neighboring double tolerances, reverse trims and records, use an affine 3D frame,
retain native persistence and unchanged input, and combine separation with an
independent crossing that must still subdivide its two cuts. These checks cover
finite collinear separation, not overlapping-edge merging or curved discovery.

Finite-gap verification: rebuilt Blender and the four affected native test
targets in build_linux. All four targeted CTest programs passed (32.53 seconds),
including strict tolerance boundary comparisons and the mixed crossing case.
All nine Blender host checks passed (0.943 seconds for the Python suite).
`git diff --check` passed. Existing boolean_face.cc coedge-copy warnings remain;
no warnings originated from the changed code. Blender remains at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. These checks do not establish
complete curved Boolean coverage or successful repeated cylinder unions.


Exactly parallel support lines can now be excluded even when their coordinate
bounds overlap. Bounded expansion predicates first prove parallelism from the
original direction coefficients. They then evaluate the sign of
`|(Ob-Oa) x Ua|^2 - tolerance^2 * |Ua|^2` without rounding origin differences,
closest points, square roots or a distance quotient. A strictly positive result
proves that all finite trims on the supports are separated by more than world
tolerance. The predicate refuses pairs sharing any native endpoint ID. Equality,
smaller gaps, nonparallel directions and arithmetic range/capacity failures retain
the unresolved policy. This adds a fixed number of bounded predicates per pair;
input maps and existing pair/work caps still apply. Geometry is unchanged.

Parallel-support regressions use an exact perpendicular 3-4-5 offset and different
support direction signs/scales. They test equality and adjacent double tolerances,
descending trims, reversed support construction order, affine 3D frames, unchanged
source and native save/reload. A third transverse line must still produce two
roots and seven native fragments. A later event cap must clear both events.
Existing near-parallel and coincident-cut regressions remain unresolved. These
checks do not resolve coincident supports or overlapping finite trims.

Parallel-support verification: rebuilt Blender and the four affected native test
targets in build_linux. All four targeted CTest programs passed (32.48 seconds),
including the neighboring tolerance comparisons, mixed crossing/subdivision and
atomic event-cap failure. All nine Blender host checks passed (0.891 seconds for
the Python suite). `git diff --check` passed. Build warnings were the existing
boolean_face.cc coedge-copy warnings, with none from the changed code. Blender
remains `/home/molotovgirl/Desktop/build_linux/bin/blender`. The host suite checks
the existing unsupported cylinder-chain failure, not a successful general union.


Exact collinear endpoint contacts now use the common junction/event path even
when their native vertex IDs differ. The former shared-ID-only helper is replaced
by a bounded endpoint contact query: prove exactly parallel directions, select
opposite outgoing trim directions without arithmetic on parameter differences,
and check original endpoint expressions for exact 3D equality. It yields original
endpoint parameters as exact rational witnesses with denominator one. Stored
vertex and curve world checks still apply. A previously shared valid endpoint
needs no event; distinct IDs create an explicit event that native reconciliation
can alias. No positional weld or overlap merging is introduced.

Collinear contacts participate in the existing root-owner maps, exact rational
witness comparisons, transitive event reconciliation and work/output budgets.
Thus a third transverse cut meeting the contact can become part of the same
junction. Original curves, maps and trim parameters remain native. Failure in
any later pair, witness or budget clears all earlier output events.

Regressions join distinct endpoints with reversed supports and descending trims,
check a single alias without extra fragments, preserve source/storage and compare
record order and affine 3D placement. A boundary-connected X with two independently
stored center endpoints and one transverse cut yields one three-attachment event,
one alias, four fragments and four reconstructed quadrants per planar occurrence.
A small reconciliation budget fails atomically. A 1e-20 gap remains unresolved,
along with same-side overlaps and near-parallel bends. This supersedes the earlier
policy that every collinear contact with distinct endpoint identities remained
unresolved; overlapping finite cuts and general curved discovery are unfinished.

Collinear-contact verification: rebuilt Blender and all four affected native test
targets in build_linux. All four targeted CTest programs passed (33.57 seconds),
including explicit endpoint aliases, mixed X reconstruction and work limits.
All nine Blender host checks passed (0.976 seconds for the Python suite).
`git diff --check` passed. Only existing boolean_face.cc coedge-copy warnings
were reported. Blender remains `/home/molotovgirl/Desktop/build_linux/bin/blender`.
The general editor Boolean dispatch remains unchanged and repeated cylinder
union is still an explicitly unsupported host contract case.


Finite parallel trim separation now replaces the collinear-only finite-gap
helper. After proving exact parallelism and rejecting shared endpoint identities,
endpoint order along the first support direction follows from original trim
ordering and direction signs. Exact expansion dot products compare projection
ranges. Disjoint ranges put the minimum at the corresponding nearest endpoints;
overlapping or touching ranges use perpendicular support distance. The endpoint
branch includes the full 3D displacement, so nearby supports with well-separated
finite ends can now resolve. All comparisons retain original coefficients and
use strict squared-distance versus tolerance-squared signs. No rounded endpoint
projection, square root or quotient establishes separation. Arithmetic limits
stay unresolved, and endpoint contact discovery still follows this step when
separation cannot be proved.

This is one finite parallel-segment distance policy for coincident and distinct
supports, replacing the earlier independent collinear-gap and parallel-support
calls. Support distance is now an internal branch after the common parallelism,
topology and projection checks. Existing pair caps and bounded expansion capacity
still bound the added work. Native geometry and schema are unchanged.

Regressions use direction (3,4) and endpoint displacement (4,3)*unit: nearest
endpoint distance is exactly 5*unit while perpendicular support distance is only
1.4*unit. A second displacement (-4,3)*unit tests exactly touching projection
ranges. Equality and neighboring double tolerances, reversed support direction,
scaling, construction order, descending trims, affine placement, immutable input
and native reload are checked. Prior overlapping-projection support tests ensure
large endpoint distances do not falsely exclude nearby parallel cuts. Existing
mixed crossing, collinear-contact reconstruction and budget tests still apply.

Finite-parallel verification: rebuilt Blender and the four affected native test
targets in build_linux. All four targeted CTest programs passed (33.45 seconds),
including finite-endpoint distances, touching/overlapping projection ranges,
tolerance boundary checks and prior contact/face reconstruction regressions.
All nine Blender host checks passed (1.157 seconds for the Python suite).
`git diff --check` passed. Build warnings remained the existing boolean_face.cc
coedge-copy warnings. Blender remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. Repeated cylinder unions and
the general Boolean editor path remain unfinished.
