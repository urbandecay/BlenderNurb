# Straight and elliptic cuts on a planar face

`discover_planar_line_conic_crossings` discovers native Line/Conic cut crossings
on shared Plane faces. This fills a different gap from conic crossings on a shared
Sphere or Cylinder: a flat face can carry both a straight cut from another plane
and an elliptic section from a curved surface. All input cut identities, paired
incidences and whole-interval maps are checked before discovery.

The original Line and Conic coefficients must have exact incidence on their
shared plane. Expansion signs of the linear plane equation at parameters zero and
one certify this without constructing rounded comparison points. The conic's
own affine radial equation then describes its ellipse. A temporary Cylinder frame
with the original conic origin/u/v and a transverse axis supplies that equation
to the existing exact Line/quadric root solver. No source surface, object or mesh
is created or converted. This construction is independent of which kind of object
originally produced the elliptic cut.

The bounded solver decides support roots and contacts using exact coefficient
predicates and checked adjacent-double root brackets. Native curve coordinates,
angular inversion and resulting event positions remain numerical constructions.
Scaled Gram inversion checks conditioning and radial/world residuals. Periodic
trim ownership, endpoint spacing and transversality are checked before publishing
current native edge/parameter attachments. Ambiguity is Unresolved, not a snap.

Tangencies, unproved endpoint contacts, nearby or multiway roots, ill-conditioned
frames and exceeded budgets clear all output events. Already shared endpoints
can be retained when native parameters and vertex identity establish the contact.
Plane and external intersection IDs determine traversal order. Each candidate
pair is processed once even when it has several shared planar incidences. Options
and aggregate pair/event/visit limits match the other crossing discovery APIs.

This entry point covers only mixed Line/Conic pairs. It does not resolve Conic/
Conic, Line/Line or general spline pairs, establish complete graph clearance,
classify face regions or publish a Boolean. Exact shared-plane requirements are
conservative: rounded near-incidence may remain unresolved even with valid maps.

## Regression coverage

A closed native Plane/Sphere ellipse lies inside a bounded planar face. A second
plane contributes a straight cut crossing the ellipse twice, at independently
known coordinates (.9, +/-sqrt(.18), .1). The combined graph is constructed by
appending to the existing graph Model and retaining its native cut edges, never
by merging independently allocated models.

The discovery output partitions both curves into six native edge fragments and
reconstructs four planar regions. Every internal fragment has two opposite region
uses. Geometry and maps survive encode/decode. Other checks cover clear separation,
exact tangency rejection, finite conic-trim exclusion, a reflected and sheared
ellipse, graph record reordering, aggregate event exhaustion without partial roots
and immutable source data.

Verification: rebuilt and passed `solid_quadric_test`, including the affine case
with its previously fitted map-error bounds scaled by a conservative transform
norm. The requested crossing tolerance was unchanged. Rebuilt intersection-graph,
face-region and Boolean test programs passed three CTests in 1.83 s. Ten background
Blender editing/save/reload checks passed in 1.045 s. Blender rebuilt at
`/home/molotovgirl/Desktop/build_linux/bin/blender`. `git diff --check` passed.
The cylinder-chain host contract still expects its unsupported-operation error.
This stage adds no editor dispatch or stored schema changes.
