# Native general-curve source milestone

Native `CurveKind::BSpline` stores an immutable `RationalBSplineCurve` payload.
`bspline_curve` validates and snapshots degrees, knots, poles and positive weights.
`evaluate` and `tangent` use the native rational spline evaluator. Degree is
bounded to 32 in persisted data to bound the local basis computation. Invalid or
out-of-domain evaluations return nonfinite coordinates and cannot pass source
validation.

Each `Coedge` may store its own native curve in face parameter space, with
geometry in `(u,v,0)`. Line, conic, cubic, rational quadratic and B-spline supports
are retained directly. It uses the same parameter as the 3D edge support; reversal affects
traversal only. This gives the representation a distinct place for each occurrence
of an edge, including two sides of a seam. No artist texture UV map is implied.

The planar correspondence validator accepts planar supports. For a
3D spline and its parameter curve, degrees, knots and positive weights must match;
the affine plane maps every parameter control point to its spatial control point
within the stored tolerance. The common rational basis then bounds the complete
curve discrepancy by the largest control-point discrepancy. Analytic curves use
complete-interval coefficient bounds; rational quadratic curves use matching
positive Bernstein weights and their control-point bound on [0,1]. Linear spatial
edges also retain compatibility with older matching clamped linear spline trims.
Structural validation checks
active parameter domains, finite tolerances, flat UV poles, topology and references.

`SOL_parameter_curves.hh` / `parameter_curves.cc` provide projection into scaled
or sheared plane charts. They preserve native geometry kinds and original curve
parameters, including rational weights and knot vectors. Poorly conditioned
frames and projections exceeding the correspondence budget fail explicitly.

Clamped spline boundaries on spheres and cylinders now pass a full-support
homogeneous coefficient check through `SOL_quadric.hh`. They can be partitioned
and stored as general source geometry. Sweeping a stored spline curve to define
an extrusion, cone or ruled support still requires separate validation.
Stored UV curves on native curved supports now have whole-interval correspondence
checks; bounded sphere/cylinder charts can also reconstruct faces. General
arrangements, periodic stitching and display remain incomplete. See
`CURVED_PARAMETER_CURVES.md`.

## Persistence and legacy paths

`encode` uses schema 9 for flat source with spline curves or parameter curves and
schema 10 for verified affine source. Ordinary flat geometry retains its exact
version 6 layout. `decode` accepts versions 1 through 11. Version 8's spline-only
parameter curves migrate to native B-spline payloads. Spline arrays have record and byte limits, finite
value checks and bounded degrees. Files containing the new data require the new
reader. Immutable shared geometry is copied by value ownership during decode, not
aliased to another model's mutable source.

`validate_source` validates the extended storage representation. Existing editing
and display paths continue to use `validate`, which rejects stored spline/parameter
data explicitly. The native Boolean entry point identifies these as Unsupported
after checking source structure. They are not mislabeled as malformed input, and
old algorithms do not gain permission to treat splines as conics. Retiring these
guards requires implementing the corresponding editing/display/Boolean stages.

The remaining general Boolean work includes general curved-face parameter
correspondence outside the supported charts, adaptive trimmed-face display,
complete intersection graph discovery, UV face arrangements, classification,
shell/body reconstruction and ancestry. The tracing and candidate-cover modules
are not currently publishing geometry through the Blender operator.

`solid_source_spline_test` checks snapshots, source and parameter-curve round trips,
geometry/derivative preservation, invalid correspondence, domains, weights,
missing payloads, checksum/truncation handling, degree limits, version 6 planar
faces and explicit legacy validation rejection.

Verification of the native UV-curve extension: all 18 native Solid CTest programs
and nine Blender Boolean host checks passed after rebuilding the library,
diagnostic replay tool, test binaries and Blender. Source checks include all five
native curve kinds in sheared/scaled plane frames, preservation of parameters and
weights, version 8 UV migration, version 6 compatibility and an incorrect conic
interior whose endpoints still match. The executable is
`/home/molotovgirl/Desktop/build_linux/bin/blender`. This checks source/storage integration;
general curved Boolean publication and interactive chaining remain unfinished.

## Stored spline surfaces

`SurfaceKind::BSpline` owns an immutable rational tensor-product control net.
Source version 11 stores both expanded knot vectors, degrees, dimensions, poles
and positive weights. Existing geometry continues to use its previous layouts.
The native chart evaluator and conservative bounds use the original knot domain.

Every spline-face coedge needs a spatial edge and a UV curve with the same
parameter. The validator proves their correspondence over the interval with
outward Taylor bounds and tensor de Boor evaluation on active spans. Each
boundary loop must also join at its stored UV endpoints. Intervals crossing
knots are subdivided under the verification budget. An interval that cannot be
isolated to its knot spans can be rejected even when the trim is geometrically
valid.

The face-region builder accepts spline supports when supplied a regular, injective
chart in the active knot domain. It can group verified boundaries into faces and
split those faces along already resolved cuts, retaining the native shared edge
and assigning holes to the appropriate regions. It requires exact shared UV
endpoints and evaluates region witnesses directly on the spline. The UV topology
uses chart precision independently of the spatial trim tolerance. The caller
supplies chart regularity and cut discovery. Spline body classification, Boolean
assembly and editor display still require additional work.
