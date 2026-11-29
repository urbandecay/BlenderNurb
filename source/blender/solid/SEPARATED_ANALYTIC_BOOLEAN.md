# Closed analytic Booleans with strictly separated boundaries

`boolean_separated_analytic_face_groups` joins whole-region classification,
Boolean face selection and closed native assembly for two complete closed
analytic operands in one immutable native model. It constructs a full selected
model for cases that need no new cuts, including supported disjoint and nested
solids. This is an internal API requiring caller-supplied regular charts and
verified parameter maps for curved faces, not an editor operator.

The function checks nonempty bounded inputs, operation, distinct face ownership
and closed manifold input topology. Each operand is classified against the other
with the existing analytic whole-region proofs, then every state must resolve
Inside or Outside. Native Union/Intersect/Subtract selection retains or reverses
faces according to those states. Final closed assembly validates edge/vertex fan
incidence, groups shells and prunes unused geometry. Empty intersections produce
an intentional empty native model. Unowned source faces are omitted, as in the
existing planar group Boolean. Retained native face/support/edge identities and
parameter curves are preserved; no tessellation or mesh Boolean is used.

All work is local until the final result. Invalid groups, missing charts, open
operands, unsupported geometry, work exhaustion, unresolved membership, selection
failure or final closure failure return no model. Strict separation is required:
`allow_boundary_contact` must remain false, since this path does not discover
cuts or establish shared boundary ownership. Touching and intersecting bodies can
remain unresolved and are rejected atomically. Loose conservative bounds can also
reject geometrically separated inputs; there is no guessing fallback.

The classification policy is the same in both directions, and its work limits
apply separately to each operand pass. They are not a single shared request-wide
quota for this wrapper. Each classification pass retains its own preparation and
query caps. The wrapper limits total owned faces to 4096; other native validation,
selection and assembly limits also apply. Valid embedded input solids are assumed.
The existing map, interval, trim/winding and body-query numerical contracts remain;
this does not prove arbitrary self-intersection, shell embedding or cavity
ownership beyond those contracts. No storage schema, object type, editor dispatch,
selection behavior, Outliner behavior or undo path changes here.

## Regression cases

Two closed spherical bands with planar caps are either separated in space or
strictly nested at a shared center. All three operations construct complete closed
results in both cases. Disjoint Union retains two shells; disjoint Intersect is
empty; disjoint Subtract retains the first shell. Nested Union retains the outer
shell; nested Intersect retains the inner shell; nested Subtract retains both
shells with the inner faces reversed for the cavity. Point classifications of
result material/cavity/exterior substantiate these results, alongside shell and
face counts. Native analytic Conic curves and original face/support/edge/map
identities are retained. Every output survives native storage round trips; the
input model stays byte-identical.

Open operands, missing curved charts, shared face ownership, enabled contact
policy and predicate exhaustion fail without results. Overlapping spherical bands
requiring cuts fail; tangent curved contact also fails. These are controlled
native fixtures, not proof of general curved Boolean completeness. Plane/Sphere/
Cylinder are the supported classifier surfaces. General curved intersections,
cut-face operand ownership, stored general NURBS surfaces and editor integration
remain pending. The motivating overlapping cylinder-chain Boolean remains
unfinished.

Verification: three rebuilt CTests (face selection, face regions, Boolean) passed
in 15.40 s. They include all six disjoint/nested operation results, cavity and
material queries, intentional empty output, analytic curve and native identity
preservation, persistence and atomic rejection cases. Ten background Blender
checks passed in 2.158 s using the rebuilt binary at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. The cylinder-chain host
contract still expects its unsupported-operation error. `git diff --check`
passed. Nothing pushed.
