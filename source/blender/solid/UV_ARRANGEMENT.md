# Shared UV boundary traversal

`SOL_uv_arrangement.hh` / `uv_arrangement.cc` build directed boundary cycles
from an already partitioned graph in one surface chart. The algorithm uses
native curve endpoint tangents to order outgoing occurrences, then follows
the clockwise neighbor of each incoming twin to retain the region on the left.
No surface-type recognition or sampled source geometry is involved.

Every arc retains its identity and original native curve interval. Both sides
are visited exactly once. A full closed circle retains its closed interval;
a dangling slit remains two occurrences of an edge on the same region boundary.
Regular spline cut edges use their analytic derivatives. Singular endpoints or
ambiguous outgoing tangents return Uncertain with no partial cycles. Missing
references, repeated identities and endpoint disagreement are rejected. Graph
size is bounded before allocating the traversal data.

The input contract matters: every geometric crossing must already be a shared
vertex, and overlapping arcs must already be reconciled. This traversal does
not prove those facts. Its output includes exterior cycles, and disconnected
cycles have not yet been grouped into faces with holes. Periodic chart stitching,
singular charts and material classification remain separate requirements.

## First production integration

The existing native planar Boolean assembler now projects its already partitioned
straight boundary arcs into a local plane chart and uses this shared traversal.
It retains its existing manifold-boundary check and the directed material boundary
from classification. It selects cycles in that boundary direction, then continues
through its existing hole ownership, topology assembly and validation. It verifies
that every original directed arc survives reconstruction.

This replaces the assembler's separate boundary-walk implementation. It does
not expand the operation's accepted surface combinations. Curved/curved Boolean
results, general spline-face splitting and the user's cylinder-chain case still
require the intersection, trim and reconstruction stages to be integrated.

## Checks

`solid_uv_arrangement_test` covers a face divider with independently known signed
areas, a four-way crossing supplied with shared topology and reversed input order,
a native spline divider, a singular spline endpoint, a complete periodic circle,
a paired slit, invalid references/identities/endpoints, tangent ambiguity, empty
success and graph limits. Each successful graph must use every arc exactly once
in each direction.

The automatic surface-search checks in `solid_parametric_test` now cover known
plane intersections, source candidate provenance, separated charts, unresolved
coincidence, exhausted correction budget and automatically found interior closed
sphere sections. These tests do not certify discovery of every possible branch.

Stored parameter curves now preserve all native curve kinds, including conics
with their original parameters. The representation still needs
general curved-face correspondence, complete shared intersection events, region
classification and hole grouping. This module is boundary traversal, not the
complete face-splitting Boolean operator.

Verification: all 18 native Solid CTest programs passed after rebuilding all
targets. Nine Blender host checks passed: seven existing Boolean integration
cases and two operator contract checks, including failed-operation capture/replay.
The rebuilt executable remains `/home/molotovgirl/Desktop/build_linux/bin/blender`.

## Material-loop grouping

`group_uv_regions` is now a separate shared stage for already classified simple
material boundaries. It groups holes with their immediate enclosing outer and
supports nested islands. The planar Boolean assembler now uses it instead of
its own area/containment assignment. Raw graph cycles are not directly classified
material boundaries. See `UV_REGIONS.md` for point location, interval bounds,
preconditions and explicit limits. General curved-face splitting remains unfinished.


## External endpoint contact and local tangent order (2026-11-16)

See `CONIC_ENDPOINT_CONTACTS.md` for the native quarter-turn Conic endpoint
certificate and exact second-order ordering of supported tangent fans. The
evenly spaced and previous non-tangent accumulations now pass all three Boolean
operations in both operand orders through six solids, reusing each saved/reloaded
Union result at the next step. The proof preserves original source data and refuses
nearby independent phases/coefficients. Pinched planar-region and unknown tangent
restrictions remain. General NURBS surface storage and Blender editor dispatch
are still unfinished.


Verification for endpoint contact/tangent order: all 29 native programs passed
(286.66 seconds), including the expanded closed-analytic test (153.97 seconds).
All 10 background Blender checks passed (2.158 seconds). Blender/replay and every
native test executable were rebuilt. Changed-file/diff whitespace checks passed.
Executable: `/home/molotovgirl/Desktop/build_linux/bin/blender`. This does not add
general tangent solid-solid support or editor dispatch; stored general NURBS
surfaces and broader intersection/contact coverage remain unfinished. Nothing
pushed. See `CONIC_ENDPOINT_CONTACTS.md` for the exact scope and restrictions.
