# Shared native edge partition

`partition_edges` applies already resolved intersection events to an immutable
source model. It subdivides trimmed edge intervals on their existing native
support curves, then replaces every occurrence in outer boundaries, holes and
seams in one transaction. Reversed occurrences reverse the segment order while
retaining their own parameter curve and tolerance. Face and support identities
remain unchanged. Replacement edge identities are returned in source traversal
order for later ancestry/selection transfer.

Events can supply an existing source vertex to join independently resolved
intersections. Zero allocates a curve point. Duplicate events at the same exact
parameter coalesce; conflicting vertex identities fail. Distinct nearby
parameters remain distinct. Sorting is deterministic and supports descending
trims. This stage neither discovers roots nor merges nearby intersections by
position. Shared event identities must be reconciled upstream.

Both source and output pass `validate_source`. Incorrect shared vertex positions,
invalid domains and identity overflow fail without returning a partial model.
Event counts and added face occurrences have explicit limits. Validation remains
limited by the current representation: ruled and cone faces that require fixed
boundary templates can reject otherwise meaningful subdivision. Stored spline
trims and parameter curves still need curved-face validation and display support.

The existing full-wrap chart preparation and body/plane section preparation now
use this transaction instead of separate edge-splitting implementations. Their
intersection and region-classification coverage is unchanged. This is shared
topology infrastructure for general face splitting; the curved/curved Boolean
operator and the reported chain example are still unfinished.

`solid_edge_partition_test` checks all five stored curve kinds, ascending and
descending trims, exact parameter/support preservation, duplicate and reordered
events, reversed neighboring faces, holes, closed seams, shared intersection
vertices, repeated subdivision, parameter-curve retention, serialization,
immutable inputs, invalid events, work limits and identity overflow. Existing
body-plane and periodic-chart tests exercise both production integrations.

Verification: all 19 native Solid test programs passed, followed by nine Blender
host checks. Additional tests for independent neighboring UV charts and paired
slit occurrences also passed. Blender was rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`.

General source sphere boundaries now support arbitrary edge counts and holes,
and clamped spline boundaries on spheres/cylinders can pass full-support
validation. The transaction is tested on repeated spherical trim subdivision
and stored NURBS boundaries as well. Ruled/cone/blend/extrusion template
restrictions and general curved parameter-curve validation are still outstanding.
