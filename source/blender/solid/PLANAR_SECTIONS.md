# Native planar face sections

`section_planar_face` connects complete accepted boundary discovery to material
intervals on the analytic plane/plane intersection line. Input is a bounded
stored planar face with simple resolved outer-minus-hole trims. Native spline,
conic and other supported border curves retain their original parameters.

The routine discovers all requested border events through
`intersect_face_boundaries_plane`. Whole coincident borders and reported tangent
contacts remain unresolved. Existing native endpoint IDs canonicalize shared
corner/seam events, retaining every original edge/parameter attachment. Different
native identities are never merged by proximity. Event positions must agree
with the native line and shared endpoint positions. Ambiguous interval ordering
and gaps inside the requested numerical uncertainty band fail explicitly.

Ordered events partition the line into bounded candidate intervals. One batch
of native trim queries locates their interior points, retaining only intervals
inside source material and excluding holes. This uses accepted complete border
discovery and the simple resolved source-trim contract; midpoint agreement alone
does not establish a valid partition. It is a numerical construction under the
existing intersectors' policies, not an exact-arithmetic topology certificate or
proof of opposite-body/whole-face membership. Approximate roots and input trim
regularity still impose the existing limitations. At most 4096 candidate
intervals are accepted; any later failure returns no line, events or segments.
Spline diagnostic counters remain available. Original source geometry is immutable.

`classify_face_trim_points` validates the source and prepares one face's support
and general UV trimming context once for a batch, preserving point order and
Inside/Outside/Boundary/Uncertain states. Invalid later inputs return no partial
states. Empty batches still validate input policy and the stored face/support.
As with the single trim-only query, callers establish support membership first.
The 131072-point cap and existing per-query winding limits bound work; source
preparation/validation retains its separate costs.

Output segments reference endpoint event IDs and increasing original parameters
of the native line. These events can enter shared graph reconciliation. Bounded
opposing-face clipping, paired cut incidences, face-piece construction, geometric
shell containment and Boolean operator publication remain separate. General
curved surface pairs, stored NURBS face surfaces, and the repeated cylinder union
remain unfinished; no new redo-panel behavior is enabled by this internal API.

Checks extend `solid_spline_plane_test`: a real cubic spline face intersected by
a plane yields three material spans after excluding a rectangular hole. Expected
world interval endpoints, event provenance, native graph reconciliation and batch
trim states are checked. Those discovered segments also feed native edge creation
and `split_face_regions`: three resulting native faces share the original cut
edges with opposite traversals, have verified interior witnesses and survive
save/reload while the original source remains unchanged. This is an internal
pipeline check, not an enabled editor/operator route.
Circular sections retain both seam parameter attachments
on one native endpoint. Tangencies, coincident borders/faces, separated supports,
candidate interval caps, missing faces and invalid later batch points are covered.

Verification (2026-11-11): rebuilt Blender, replay and all 26 native targets in
the existing build_linux directory. All 26 native CTest programs passed (129.09
seconds), along with nine Blender host checks (0.992 seconds for the Python
suite). `git diff --check` passed. The executable remains
`/home/molotovgirl/Desktop/build_linux/bin/blender`. These checks do not establish
general curved/NURBS Boolean coverage or interactive modeling performance.
