# Signed volume estimates for native planar shells

`measure_native_shell_volumes` in `SOL_boolean.hh` / `boolean_shell_volume.cc`
first runs closed shared-ID native assembly, then measures each edge-connected
shell separately. It currently accepts planar face supports with Line, Conic,
Cubic or degree-one B-spline boundaries. Other supports and higher-order/rational
curve families fail explicitly; a later unsupported shell returns no earlier
partial measurements. This is a staged diagnostic, not a general solid validator.

For each planar face, the implementation integrates the native boundary area
vector and evaluates its divergence-theorem contribution relative to a shell-local
reference point. Native polynomials are integrated on a centered parameter range,
conics use their analytic trigonometric integral, and degree-one positive rational
B-spline spans use their exact straight-span identity. Knot breaks and descending
trim intervals are retained. Spline spans are not sampled approximations of curved
geometry. Face orientation, reversed coedges and hole traversal affect the sign.
No viewport tessellation or mesh conversion is used.

Long-double arithmetic and a local reference reduce cancellation at large world
origins. The reported numerical allowance includes arithmetic work, frame
conditioning and a source-roundoff scale margin. It is an engineering estimate,
NOT a formal interval enclosure, exact arithmetic result or full bound on geometry
error. Positive/Negative are estimated orientation diagnostics only. Values within
the allowance or the caller's explicit absolute volume tolerance are Unresolved.
This diagnostic is not yet used to publish or accept a Boolean body.

A negative shell can represent a cavity, or an incorrectly oriented independent
shell. Sign alone cannot establish ownership. Nonzero signed volume also does not
prove an embedded boundary: a self-intersecting shell can have nonzero volume.
Shell containment, coincidence, self-intersection, complete general intersections
and whole-region classification remain separate requirements. Curved-shell flux
and general rational/NURBS integration are not implemented here.

Measurement uses one global 1048576 span/knot-visit budget, in addition to native
assembly's face/coedge caps. Nonfinite tolerance, arithmetic range overflow,
unsupported data or invalid topology produce no partial result. Empty selection
returns no measurements. Native source and metadata remain unchanged.

Checks in solid_face_selection_test cover independently known contained-box
union/intersection/cavity volumes, negative cavity orientation, explicit volume
tolerance, global orientation reversal, large world translation, small shells,
descending cubic trims, native degree-one spline trims, and a planar cap split by
a closed native conic. A topologically closed doubled sheet has unresolved zero
volume. Open boundaries and unsupported curved shell surfaces fail explicitly.

The degree-one spline fixture includes multiple native knot spans and unequal
positive weights; its geometry and measured volume remain unchanged. Verification
(2026-11-11): rebuilt Blender/replay and all native targets. All 24 native CTest
programs passed (16.17 seconds), along with nine existing Blender host integration
checks. `git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. General operator integration
and the cylinder-chain example are still unfinished.
