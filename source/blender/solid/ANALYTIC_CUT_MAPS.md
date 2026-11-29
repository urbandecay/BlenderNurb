# Analytic support cuts and paired native maps

`intersect_surfaces` now includes Plane/Sphere pairs, including affine ellipsoids.
In the sphere's local frame the equations are `q.q = 1` and `a.q = d`.
The sign of `a.a - d*d` distinguishes a complete ellipse, an isolated contact
point and separation. Expansion arithmetic retains the original stored plane
axes, sphere frame and origins, including the origin subtraction. A nonzero
discriminant is not rounded into exact tangency. Operand swapping retains the
same curve construction. No triangle mesh or sampled 3D curve is substituted.

Exact contact uses `SurfaceIntersectionState::Points`, one rounded position and
`tangent=true`, with no curve. This is not a topology vertex or a zero-radius
conic. Near contact within the supplied world distance tolerance is Uncertain.
Singular/ill-conditioned frames and unrepresentable constructions also remain
Uncertain; invalid/nonfinite inputs return an error. The signed expansion
predicate and the returned geometry have different guarantees: coordinates are
rounded doubles. Complete conic plane/quadric coefficient checks reject lost
constructions using the caller's tolerance plus a geometry-scale arithmetic
allowance. These checks are numerical bounds, not exact geometric certificates.

The resulting conic covers the untrimmed support intersection. Face borders,
curve crossings and chart seams still need resolution before topology creation.
Plane/Sphere support completeness does not claim completeness for other pairs.
The existing Plane/Plane and Plane/Cylinder paths keep their current behavior.

`map_intersection_curve` takes a caller-supplied, already trimmed native edge,
two supports and two regular charts. It creates both auxiliary parameter curves
through `fit_parameter_curve`, retaining the spatial curve and its original
parameters. Plane maps retain their native kind; supported curved maps use
verified native candidates. Segment and correspondence-visit caps cover both
maps together. A failure on the second support returns neither map while keeping
the diagnostic work counters. Input validation/evaluation retain the generator's
existing separate costs. The reported planar max_bound=0 does not expose its
coefficient bound and is not an exact zero-error assertion.

The caller supplies source-face trim membership, chart partitions, event
identities and coedge traversal before passing maps to `build_intersection_graph`.
No inference of complete cuts, face membership or tangent ordering is made from
map success. Full wraps and sphere poles remain excluded from regular charts.

Checks extend three existing test programs:

- `solid_intersection_test`: round and affine sections, complete support
  membership, operand swapping, isolated tangency, near contact, adjacent-double
  discriminants with zero tolerance, oblique coefficient-rounding cases,
  plane-frame scaling, tiny geometry, invalid/singular frames and
  lost construction at large world offsets.
- `solid_parameter_fit_test`: an actual analytic tilted Plane/Sphere cut needs
  a nonlinear sphere map and a native planar conic map. Both pass independent
  complete-interval checks. Reversed operands/domains, later failures and combined
  visit/segment caps are covered.
- `solid_intersection_graph_test`: a complete analytic sphere section is split
  into two caller-provided regular chart intervals. Generated incident maps become
  shared native conic edges with common event vertices on both faces. Source
  immutability and native save/reload preserve the cuts and maps.

This is internal kernel work. The Boolean operator has no new dispatcher path,
and the motivating repeated cylinder union remains unsupported. Complete general
curved intersections, coincidence/tangency handling, automatic charts, uniform
region membership, stored NURBS face surfaces and final shell containment remain
unfinished.

Verification (2026-11-11): rebuilt Blender/replay and all 25 native test targets
in the existing build_linux directory. All 25 native CTest programs passed
(127.08 seconds), along with nine Blender host integration checks (0.974 seconds
for the Python suite). `git diff --check` passed. These are correctness checks,
not an interactive Boolean performance benchmark. The executable is
`/home/molotovgirl/Desktop/build_linux/bin/blender`.
