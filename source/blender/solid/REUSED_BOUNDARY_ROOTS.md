# Common-support identity for reused native border roots

## Reused border roots from common support constraints

The automatic collector now reconciles supported multi-attachment event reports
before the one native graph allocation. The evidence is an ORIGINAL transverse
two-Cylinder generator branch plus an exact common Plane, not coordinate proximity.
Original generator coefficients are regenerated and compared; both branches must
remain distinguishable. Every attached original Conic must have the matching
radial coefficients of exactly one incident Cylinder and lie exactly in that
Plane. All source-edge parameters stay inside their original trims and within
checked angular/world reconstruction bounds. Native endpoint identities and
unsupported extra support constraints are not silently absorbed.

Each incident reused cut must retain its original source curve and source-edge
identity. Native source boundary/interior roles, traversal, owning curved and
planar faces, and every event's actual support context are checked. Planar contexts
can have different source IDs but must be exactly coplanar. A candidate with an
unknown edge, mismatched Plane, different generator/Conic coefficients or existing
unproved vertex identity leaves that root group unchanged. All attached source
edges need matching reused boundary endpoint evidence.

The original generator query supplies one canonical parameter estimate per source
edge. Accepted events retain their own event IDs; their numerical point/parameter
estimates are reconciled, and every corresponding reused cut start/end instruction
follows the same original parameter. Otherwise graph construction would reintroduce
the discarded estimate as a second attachment and create tiny artificial fragments.
Stored source supports, vertices and edge trims remain immutable. This is bounded
numerical construction backed by common original support/branch identity, not a
formal exact algebraic-coordinate certificate.

Changes are staged across events and cut instructions. Final interval ordering and
noncollapse checks run before one commit. Work exhaustion leaves both raw arrays
unchanged. Proof work shares the collector's junction budget with the existing
single-attachment identity stage; zero disables this optional proof. Original
single-attachment behavior remains available for its prior supported cases.

The planar Conic crossing stage also gains a bounded full-support fallback when a
finite-trim query cannot resolve an endpoint. A root near one trim endpoint can be
excluded if the OTHER finite trim is proved not to reach it. A contact within both
trims still needs its original shared native identity; nearby independent endpoint
IDs remain unresolved. Both search attempts and final trimming count against the
same work budget. Full-support periodic seam contacts, tangencies and unsupported
conditioning continue to fail explicitly. The cross-scope completeness guard was
retained; eliminating spurious tiny fragments resolves the tested scope conflict.

Equal-height overlapping Cylinders now complete Union, Intersection and Subtract
in both operand orders, producing one closed shell (10 Union faces, 6 Intersection
or Subtract faces with the current regular charts). A previous Boolean result can
also serve as the next operand: the non-tangent three-solid fixture completes all
three operations in both orders (16/6/12 faces, with 6 for reverse subtraction).
Two grids supply 864 additional independent analytic membership checks, alongside
native persistence and immutable-source checks. Tests also cover cut order,
canonical event/cut endpoint agreement, original support perturbations, incorrect
context, changed generator coefficients, disabled/exhausted proofs and atomicity.

The original evenly spaced three-cylinder fixture still encounters an unproved
existing endpoint contact; longer repeated cases can encounter unresolved generator
trim membership. These are mathematical/contact or coverage restrictions, not an
object-count dispatch or hard-coded chain-size limit. No scene-pattern, mesh fallback,
OCCT, general NURBS surface storage or editor dispatch was added.

Verification: all eight native test programs passed after the final common-root
and finite-trim changes, including the equal-height and repeated-Boolean analytic
membership regressions. Ten background Blender checks passed. Blender and the
Boolean replay utility were rebuilt at `/home/molotovgirl/Desktop/build_linux/bin`.
Changed source and diff whitespace checks passed. The unproved endpoint case,
broader repeated-trim coverage, general NURBS surfaces and editor integration
remain unfinished. Nothing pushed.
