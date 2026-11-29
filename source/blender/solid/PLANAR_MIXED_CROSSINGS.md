# One planar crossing transaction for straight and elliptic cuts

`discover_planar_mixed_cut_crossings` coordinates native Line/Line, Line/Conic
and Conic/Conic crossing discovery against one immutable cut graph. It validates
all input identities, paired incidences and parameter maps, then enumerates and
deduplicates pairs sharing planar source faces. Original curve coefficients,
parameters and native IDs remain unchanged.

Candidate pair counts and work budgets span the whole request. Stages run in
Line/Line, Line/Conic, Conic/Conic order, with remaining budgets passed onward.
Preflight and cross-stage event checks also consume the aggregate visit budget.
Events receive one deterministic sequence of local IDs. Graph record reordering
does not change that sequence. Existing exact Line junction witnesses and the
elliptic stages' numerical assumptions remain in effect.

A filled event quota can still accept a later stage that proves separation. A
temporary extra event is rejected before publication. Any stage's failure clears
all earlier output. Nearby events from different stages require a common-identity
proof; this API currently returns Unresolved instead of joining them by position.
Unknown overlaps and mixed multiway contacts remain conservative failures.

## Checks

Two Lines and two crossing ellipses on paired planar fixtures produce six unique
candidate pairs: one Line/Line, four Line/Conic and one Conic/Conic pair. They
produce thirteen junctions, thirty native edge fragments and sixteen planar
regions. Every internal fragment retains opposite uses on neighbouring regions;
geometry and maps survive native storage. Candidate deduplication spans repeated
planar incidences. The planar fixtures are not closed Boolean operands.

Additional checks cover exact event quotas, aggregate pair/event/visit failures,
request order, immutable source geometry, an empty later stage after the event
quota is filled, and a later unresolved junction clearing an earlier Line/Line
event. A graph containing only Conics also succeeds through this coordinator.

## Limits

Input cut kinds must be native Lines or elliptical Conics. The existing Line/Line
stage still requires all of its Line incidences to be planar. Pairs sharing only
curved source faces are outside this API's scope. Unknown endpoint, tangent,
overlap and multiway cases retain the individual stages' restrictions. This is
planar cut-graph discovery, not complete operand face-pair discovery, whole-face
classification or a published Boolean. General curved intersections, periodic
charts and stored NURBS surfaces remain pending.

Verification: rebuilt and passed the dedicated conic program with all mixed
transaction cases. Rebuilt intersection-graph, face-region, quadric and Boolean
programs passed four CTests in 53.44 s. Ten background Blender editing/save/reload
checks passed in 1.839 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
No editor dispatch or stored schema changed in this stage. The cylinder-chain
host contract still expects its unsupported-operation failure.
