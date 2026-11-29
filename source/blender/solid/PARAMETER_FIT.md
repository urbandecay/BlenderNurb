# Verified auxiliary parameter-curve generation

`fit_parameter_curve` generates a face-space map for an unchanged native spatial
edge on Plane, Cylinder or Sphere supports. It does not fit, replace, tessellate
or allocate identities for 3D source geometry. Original edge parameters remain
in use, including negative domains and descending traversal. The caller supplies
a finite regular chart. Full angular wraps, sphere poles, unsupported surface
families and unresolved inverse coordinates return no partial map.

Planar projection keeps the native curve kind and parameters. Curved supports
recover angle/axial or longitude/latitude coordinates through the inverse affine
frame. Native spatial derivatives give candidate UV derivatives. Source B-spline
knot breaks are split first; one-sided derivative samples respect derivative
jumps. A straight-map candidate is checked across the complete edge first. Other
maps use adaptive cubic Hermite spans, stored as one native degree-three B-spline
with positive equal weights and explicit knot breaks.

Samples propose candidates only. Each accepted span must stay within the chart
(up to numeric roundoff) and pass the existing whole-interval spatial-versus-
surface(parameter-curve) check at the requested world tolerance. Rejected or
unresolved spans subdivide while budgets permit. A joined spline receives a final
complete-interval check before publication. This uses the existing numerical
Taylor enclosures and margins, not an exact-arithmetic geometric certificate.
In particular, endpoint/midpoint agreement alone cannot publish a successful fit.

Maximum segments and correspondence visits cover all rejected candidates and the
final map. Defaults are 512 spans and 65536 visits, with explicit upper limits.
Source definition validation and curve evaluations retain their existing separate
costs; counters are not wall-time guarantees. Unsupported/off-surface input,
out-of-chart edges, precision exhaustion and exhausted work limits return no
partial Curve. Failed attempts preserve the visited count for diagnostics.
Plane fast-path max_bound=0 does not expose its coefficient/control-point bound;
it is not an assertion of exactly zero error. Stored coedges use the requested
positive tolerance, not that diagnostic field, as their correspondence policy.

This constructs an auxiliary map only. It does not discover intersections, trim
an edge to a face, stitch chart jumps, certify crossing-free topology or certify
endpoint tangent ordering. Those existing resolved regular graph requirements
remain the caller's responsibility before face construction/publication.

`map_intersection_curve` applies this generator to both incident supports in one
transaction, with combined segment/visit limits and no partial map publication.
See ANALYTIC_CUT_MAPS.md for analytic Plane/Sphere support discovery and the
checked connection from generated maps to shared native intersection-graph edges.

## Native face construction integration

`FaceRegionOptions::generate_missing_parameter_curves` enables this generator for
missing Cylinder/Sphere maps in a supplied regular chart. Generated maps are
stored on output coedges and receive the requested world tolerance. Existing maps
remain validated and retained. Explicit fitting visits share the request/batch
visit caps with grouping and witness searches. Input/output source validation
remains mandatory and has its existing separate validation costs. The transaction
returns no faces when a later map or check fails. Opting in does not change the
native support/curve/edge/vertex records or their identities. The option is an
internal kernel API, not a new redo-panel solver or enabled general Boolean path.

## Checks

`solid_parameter_fit_test` checks cylinder rings, reversed parameters, full-turn
chart shifts, sphere latitude/meridian edges, original spline knot breaks and a
derivative jump. An exact oblique cylindrical section needs a nonlinear UV map:
it passes complete correspondence checks, and its generated face carries spline
maps while preserving its original 3D conics. Native construction, interior-point
queries and save/reload are checked. Plane conics keep their kind. Off-surface
edges, narrow/outside charts, full wraps, pole charts, invalid domains/policy and
segment/verification exhaustion return no successful partial map.

`solid_face_regions_test` generates missing maps for bounded affine sphere and
cylinder faces with holes. It checks native geometry identity/count preservation,
full correspondence of every generated occurrence, interior witnesses, point
queries, source immutability, shared budget failure and persistent source data.
The general Boolean operator and motivating cylinder-chain example remain
unfinished; this stage supplies maps those later stages require.

Verification (2026-11-11): rebuilt Blender/replay and all native targets. All 25
native CTest programs passed (82.72 seconds), along with nine existing Blender
host integration checks. `git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The full general Boolean
operator and motivating cylinder-chain case remain unfinished.
