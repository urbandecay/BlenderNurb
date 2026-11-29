# Native Conic endpoint contact and tangent ordering

The native planar cut collector can now prove one class of external elliptic
endpoint contact. Both source Conics must lie exactly on the shared original
Plane. Original trim endpoints must be native quarter-turn phases (within one
positive or negative period); nearby parameters are never rounded into phases.
Symbolic origin/radial coefficients must give one exact common point, original
endpoint derivatives must be exactly parallel, and the two ellipse centers must
lie on strictly opposite sides of that common supporting tangent. Strict convexity
of each affine ellipse then excludes any other intersection of these two full
supports. This proof is independent of the objects that generated the curves.

The point, tangent and second derivative are stored transiently as a native
endpoint jet in `native_endpoint_jet.hh`. Exact expansions compare original
coefficients, avoiding a rounded origin-plus-radius comparison. A represented
original source vertex must supply the point witness; all participating original
endpoint evaluations and vertex positions must agree within the requested world
tolerance. Endpoint attachments retain original edge IDs and native parameters.
Normal graph reconciliation aliases the proven common endpoints, without fitting
new supports, changing source intervals or manufacturing tiny fragments. All
candidate/proof work shares the collector's existing junction budget; event
limits and atomic failure remain in force. A nearby earlier junction must also
share an original native endpoint identity; a valid pair proof cannot certify
independent nearby junctions. A late ambiguous contact clears all earlier events.

Quarter turns follow this kernel's existing double-precision Conic angular and
periodic conventions. Evaluator reconstruction is still checked numerically.
This is not a formal exact transcendental-coordinate certificate. Arbitrary
phase tangencies, overlap, internal tangency, general spline contacts, unrepresented
point witnesses, insufficient reconstruction accuracy and uncertain arithmetic
remain unsupported. A one-ULP change in original ellipse separation or endpoint
phase is not silently treated as the certified case.

## Following touching borders

`build_uv_cycles` now orders a resolved tangent fan using signed second-order
separation. Available jets cover native Lines and the supported Conic endpoints.
Each candidate must have exactly the same symbolic point and exactly the same
outgoing tangent direction. Signed curvature order is evaluated by exact products
of original first/second derivatives and positive squared tangent components;
no square roots, normalized-derivative subtraction or sampled chords decide it.
Straight tangents have zero curvature. Equal second-order separation still needs
higher derivatives and returns Uncertain. Other unsupported or merely nearby
points/directions also remain unresolved.

Angular sorting first chooses a gap in the cyclic fan, keeping a tangent group
together across the +/-pi seam. Every directed native arc occurrence is still
walked once. The existing max-arc policy bounds sorting, and exact predicates
retain their expansion/range bounds. This determines local cyclic order only;
complete intersections, source trim membership and regular material-region
reconstruction are separate obligations. In particular, two externally tangent
disks still have a pinched exterior, so their standalone planar overlay remains
unsupported. The region simplicity guard was not removed.

## Regression coverage

Focused tests exercise external contact on circular and affine reflected/sheared
elliptic supports, original endpoint attachments, one native alias with no extra
edges/curves, operand order, work exhaustion, source immutability and persistence.
One-ULP gaps, overlaps and non-cardinal trim phases must still fail. A separate
regression checks two individually proved contacts in independent scopes that
remain too close without common native identity; discovery must reject them
atomically. This regression failed before the global junction guard was applied. UV tests
require the two touching ellipses to keep separate interior cycles, in both trim
directions and input orders. A straight tangent's two slits stay in the exterior.
Nearby independent points and phases, and unresolved equal tangents, remain
negative cases.

The closed-analytic regression now runs both non-tangent and evenly spaced
accumulations through six solids. Each intermediate saved/reloaded Union becomes
the next operand; Union, Intersection and Subtract run in both operand orders.
Checks require a closed shell, expected native face counts, independent analytic
inside/outside set membership (including points close to the contact), source
immutability and persistence. Test counts are not solver limits. No scene-pattern
chain dispatch, mesh fallback, OCCT dependency, source schema or editor dispatch
was added. General stored NURBS surfaces and Blender editor integration remain
unfinished.


## Verified result (2026-11-16)

All 29 native CTest programs passed (286.66 seconds), including the expanded
closed-analytic test (153.97 seconds). Both retained non-tangent and evenly spaced
accumulations complete Union, Intersection and Subtract in both operand orders
for three through six solids, with 3,840 independent repeated-result membership
queries, closed-shell/face-count checks, immutable inputs, and native persistence.
Each subsequent operation starts from the previous saved/reloaded Union.

All 10 background Blender editing/contract checks passed (2.158 seconds).
Blender, Boolean replay and every native test executable were rebuilt against
the final library. Whitespace checks passed. Executable:
`/home/molotovgirl/Desktop/build_linux/bin/blender`.

These examples resolve endpoint contacts between retained planar subdivisions;
this is not general tangent solid-solid Boolean support. Arbitrary-phase/internal
tangencies, higher-order contacts, broader surface pairs, stored general NURBS
surfaces and editor integration remain unfinished. The live editor's existing
curved-chain contract still expects its unsupported-operation error because it
does not dispatch this new internal solver yet. Nothing pushed.
