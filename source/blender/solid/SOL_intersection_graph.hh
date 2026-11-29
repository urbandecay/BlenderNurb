/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_edge_partition.hh"
#include "SOL_intersections.hh"
#include "SOL_parametric.hh"

namespace blender::solid {
struct RoundedSplinePlaneRoot {
  Id plane = 0;
  double lower = 0, upper = 0;
  /** Use the rounded exact Cartesian point of an affine root. */
  bool canonical_affine = false;
  bool operator==(const RoundedSplinePlaneRoot &) const = default;
};
enum class RoundedLineRootSource {
  SplineChart,
  AffineIsoline,
  SectionCurve,
};
struct RoundedIsolineRoot {
  double lower, upper;
  int varying_axis, projection_axis;
  /** The original section plane when the fixed chart parameter rounded.
   * Otherwise use the fence through the native rim and projection axis. */
  Id plane = 0;
  /** The bracket belongs to the varying chart coordinate for SplineChart,
   * the fixed chart coordinate for AffineIsoline, or the curve parameter for
   * SectionCurve. */
  RoundedLineRootSource source = RoundedLineRootSource::SplineChart;
};
struct RoundedLineSplinePoint {
  std::shared_ptr<const RationalBSplineCurve> section;
  double parameter = 0;
  /** Original face support and chart point, when the section controls rounded. */
  Id support = 0;
  Vec3 uv;
  /** Adjacent original chart parameters enclosing an exact rational root. */
  std::optional<RoundedIsolineRoot> isoline_root = std::nullopt;
};
struct RoundedLineConicPoint {
  Id edge = 0;
  double parameter = 0;
  /** Enclosures used to identify this root in another original face query. */
  double line_lower = 0, line_upper = 0;
  double conic_lower = 0, conic_upper = 0;
  bool operator==(const RoundedLineConicPoint &) const = default;
};
struct EdgeIntersectionParameter {
  Id edge = 0;
  double parameter = 0;
  /** A rounded interior Line attachment. Without a curve witness the stored
   * position itself must be the exact point. */
  bool rounded_line_point = false;
  /** Identity of a simple isolated crossing before its parameter was rounded. */
  std::optional<RoundedSplinePlaneRoot> rounded_spline_root = std::nullopt;
  /** An exact section sample whose Cartesian coordinates can require rounding. */
  std::optional<RoundedLineSplinePoint> rounded_line_spline = std::nullopt;
  /** Transverse root shared by a saved two-plane rim and an original conic. */
  std::optional<RoundedLineConicPoint> rounded_line_conic = std::nullopt;
  /** The second native Line trim of a transverse crossing whose Cartesian
   * coordinates or split parameters required rounding. Both trims attest it. */
  Id crossing_line = 0;
  /** Original quadric support proving the double root on this Line trim. */
  Id tangent_quadric = 0;
};
struct IntersectionEvent {
  /** External event identity, independent of native entity IDs. */
  Id id = 0;
  Vec3 position;
  std::vector<EdgeIntersectionParameter> attachments;
  /** Optional existing native vertex. Edge endpoints imply this automatically. */
  Id vertex = 0;
  /** A proved positive-length overlap of two existing straight borders. Its
   * endpoints can divide native borders even without a new interior cut. */
  bool straight_border_contact = false;
};
struct IntersectionVertex {
  Id event = 0, canonical_event = 0, vertex = 0;
};
struct VertexAlias {
  Id source = 0, vertex = 0;
};
struct IntersectionCurveUse {
  Id face = 0;
  bool reversed = false;
  std::shared_ptr<const Curve> parameter_curve;
  double tolerance = 1e-9;
  /** This edge already occurs once in the original face border. */
  bool source_boundary = false;
};
struct IntersectionCurve {
  Id id = 0;
  Curve curve;
  double start = 0, end = 1;
  Id first_event = 0, last_event = 0;
  std::vector<IntersectionCurveUse> uses;
  /** Reuse this native edge/trim; zero allocates a new interior edge. */
  Id source_edge = 0;
};
struct IntersectionFaceArc {
  Id face = 0;
  Coedge use;
  bool source_boundary = false;
};
struct IntersectionCut {
  Id intersection = 0, edge = 0;
  std::vector<IntersectionFaceArc> uses;
};
struct IntersectionCutFragment {
  Id source = 0, intersection = 0;
};
struct IntersectionGraphResult {
  Model model;
  std::vector<IntersectionVertex> vertices;
  std::vector<VertexAlias> aliases;
  std::vector<EdgePartition> partitions;
  std::vector<IntersectionCut> cuts = {};
  /** Raw input cut -> published cut, including merged/one-to-many reused trims.
   * Local to build_intersection_graph; later partition stages use fragments. */
  std::vector<IntersectionCutFragment> cut_sources = {};
};
struct IntersectionGraphPartition {
  /** Vertices, aliases and partitions describe this transaction only. */
  IntersectionGraphResult graph;
  std::vector<IntersectionCutFragment> fragments;
};
struct PlanarCutCrossingOptions {
  double distance_tolerance = 1e-9, angle_tolerance = 1e-12;
  size_t max_pairs = 262144, max_events = 131072;
  /** Candidate/merged attachment visits, including final output, 1..16777216. */
  size_t max_junction_visits = 1048576;
  /** The complete native graph also checks crossings in each spline chart. */
  bool allow_spline_incidence = false;
  /** Complete operand reconstruction can temporarily share an exact planar contact between
   * separate corner fans. The original fans are checked again before Boolean assembly. */
  bool resolve_exact_endpoint_sectors = false;
};
struct PlanarCutCrossings {
  enum class Status { Resolved, InvalidInput, Unresolved, Limit };
  Status status = Status::InvalidInput;
  std::vector<IntersectionEvent> events;
  size_t compared_pairs = 0, junction_visits = 0;
  std::string message;
};
/** Join two already-discovered cut events only through an identical
 * native edge/parameter attachment and exact original-curve point incidence on
 * every attachment. Supports Lines and Conics at parameter zero. If EACH event
 * has a Line attachment, exact common Line points and Conic plane/ellipse
 * incidence also accept other angles (the shared edge can be the Conic);
 * those angles retain a numerical correspondence check. One existing endpoint
 * may instead anchor the proof with a Line from either event: that vertex must
 * be backed by a native endpoint attachment and equal the exact witness point.
 * Every attachment still needs original-curve incidence; different endpoint IDs
 * are never aliased. A known endpoint also permits a matching original Cylinder
 * generator/section proof in place of exact represented ellipse membership;
 * Line coordinates and Conic Plane incidence still require exact agreement.
 * The joined event retains the endpoint. Input graph
 * and events must have passed discovery validation. No support/parameter fitting,
 * endpoint aliases or proximity identity. Success returns one event retaining
 * the first ID; failure returns none. All scans share the supplied visit cap. */
PlanarCutCrossings reconcile_exact_cut_events(
    const IntersectionGraphResult &source, const IntersectionEvent &first,
    const IntersectionEvent &second, double tolerance, size_t max_visits);
/** Discover transverse crossings of native Line cuts sharing planar
 * source faces. Returns original edge parameters for partition_intersection_graph.
 * Other incidences may be verified Sphere/Cylinder maps; only shared Plane
 * incidences generate candidate pairs.
 * Uses outward interval arithmetic for projected roots and finite trim exclusion;
 * verifies constructed positions in world space. Exact expansion predicates can
 * establish native endpoint-on-line incidences for T or endpoint junctions;
 * these reuse existing vertices rather than proximity snapping. Already shared
 * transverse endpoints remain unchanged. Collinear trims sharing one native
 * endpoint also remain unchanged when exact endpoint equality and opposite trim
 * directions establish that their only common point is that endpoint. Distinct
 * endpoint identities can produce an explicit alias event under the same exact
 * contact proof, reusing the common bounded multiway reconciliation path. Finite
 * parallel trim separation uses exact projection ordering to select a nearest
 * endpoint pair or overlapping projection ranges. Exact squared-distance
 * predicates exclude only gaps strictly larger than world tolerance, with no
 * shared vertex. This covers coincident and distinct parallel supports alike.
 * Unestablished near-endpoint contacts, other parallel/overlapping candidate
 * bounds, nearby distinct roots and unsupported
 * geometry remain explicitly unresolved. Repeated roots can form one multiway
 * junction only when exact rational line-root witnesses establish a common 3D
 * point before quotient rounding. Stored parameters remain doubles and must pass
 * construction tolerances. Exact midpoint predicates select nearest finite
 * representatives, with half-way ties toward the smaller value; rounded point
 * or parameter equality is insufficient to join roots.
 * No proximity weld, sampled geometry, face trimming or whole-body completeness
 * proof occurs. Any later failure returns no earlier events. */
PlanarCutCrossings discover_planar_cut_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options = {});
/** Transverse native Line/Conic pairs sharing a Plane face. Exact plane
 * coefficient checks and the bounded exact Line/quadric solver establish roots
 * of the conic's own affine radial equation. Original conics/maps are retained;
 * trim inversion and point construction remain checked numerical operations.
 * Only finite, resolved interior crossings or already shared endpoints succeed.
 * A known shared endpoint can widen the temporary Line search trim; isolated
 * roots must match both original endpoint parameters and the same checked native
 * vertex. Every remaining root still needs strict original-trim ownership.
 * Tangencies, new endpoint contacts, nearby/multiway roots, ill-conditioned
 * frames and work limits return no partial events. Pair/event/visit limits span
 * the whole request. Only mixed Line/Conic pairs are covered: Line/Line,
 * Conic/Conic and other curve pairs require separate discovery. Resolved or empty
 * output is not a completeness certificate for the input graph or operands. */
PlanarCutCrossings discover_planar_line_conic_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options = {});
/** Elliptic Conic/Conic pairs sharing a Plane. Uses the bounded complete-trim
 * search in intersect_coplanar_conics, retaining current native edge parameters.
 * Same paired-map validation and aggregate pair/event/visit budgets as the mixed
 * Line/Conic entry point. Known shared native endpoint IDs can reuse isolated
 * full-support roots after BOTH original parameter trims, native positions and
 * transverse incidence agree. Other interior roots are still discovered. A full
 * support root at the search seam remains unresolved. Tangencies, overlaps, unknown endpoint identities and
 * nearby/multiway roots remain unresolved, with all events cleared on failure.
 * Numerical interval/libm assumptions apply; this is not an exact certificate.
 * Other curve kinds and pairs sharing only curved faces are outside this API's
 * scope. Results still require complete graph orchestration and reconstruction. */
PlanarCutCrossings discover_planar_conic_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options = {});
/** Coordinate Line/Line, Line/Conic and Conic/Conic crossings sharing Plane
 * faces against the same immutable graph. All native maps and identities are
 * validated, candidate pairs deduplicated, and aggregate pair/event/visit limits
 * apply across stages. Empty later stages may succeed at an exact event quota.
 * Nearby junctions from different stages require an additional identity proof
 * and currently fail atomically; no positional weld occurs. Existing stage
 * numeric/contact restrictions apply, including planar-only Line/Line incidences.
 * Other curve kinds are unsupported. Curved-face-only pairs, full surface-pair
 * coverage, classification and Boolean publication remain outside this API. */
PlanarCutCrossings discover_planar_mixed_cut_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options = {});
struct QuadricCutCrossings {
  using Status = PlanarCutCrossings::Status;
  Status status = Status::InvalidInput;
  std::vector<IntersectionEvent> events;
  size_t compared_pairs = 0, junction_visits = 0;
  std::string message;
};
using SphericalCutCrossings = QuadricCutCrossings;
/** Transverse interior crossings of native Conic cuts sharing a Sphere face,
 * each with a verified incident Plane map. Uses accepted numerical edge/plane
 * roots and checked conic inversion; this is not an exact topology certificate.
 * Output retains current cut-edge parameters for partition_intersection_graph.
 * Existing shared endpoints remain joined. Unknown endpoint contacts, tangencies,
 * overlaps and ill-conditioned frames stay unresolved. Multiway roots can join
 * only through a shared cut branch and a uniquely identified representable point
 * exactly on all original incident planes and the shared sphere. Other nearby
 * roots remain unresolved; proximity alone never establishes an identity.
 * No proximity weld or source mutation. Late failures clear all output events.
 * Same pair/event/visit caps as planar crossing discovery apply. */
SphericalCutCrossings discover_spherical_cut_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options = {});
/** Native Conic/Conic and generator-Line/Conic crossings on cylindrical faces.
 * Generator-Line/Line exclusion also accepts paired Cylinder-only incidences.
 * A generator Line needs no Plane incidence; its opposing Conic still does.
 * Shared common-support witness rules apply to multiway identity. Strictly
 * separated parallel Lines or coordinate-separated finite Line trims need no
 * new event; near/coincident ownership stays unresolved. Same atomic limits.
 * This does not discover Cylinder/Cylinder surface intersections. */
QuadricCutCrossings discover_cylindrical_cut_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options = {});
/** Discover supported conic/generator crossings on ALL Sphere and Cylinder face incidences
 * in one immutable request. Same numerical construction, exact common-support
 * witness and atomic failure rules as the typed entry points above. Event IDs,
 * pair/event/visit budgets and nearby-junction checks span both surface kinds.
 * Face IDs and intersection IDs determine traversal order. Junctions on distinct
 * faces require the exact native-attachment witness; proximity alone cannot join
 * them. Unknown cross-face identity remains unresolved.
 * This only covers pairs sharing a Sphere or Cylinder face. It does not resolve
 * conic crossings sharing only a Plane, general surface intersections or complete
 * operand coverage. An empty event list is not a whole-graph clearance proof. */
QuadricCutCrossings discover_quadric_cut_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options = {});
/** Apply ALREADY RESOLVED crossings to native cut edges and propagate every
 * subdivision to its incident face records, preserving native curves and maps.
 * Event attachments use current model edge IDs and original curve parameters;
 * IDs belong to this event transaction, independently of earlier event batches.
 * Returned cut IDs are fresh local keys; fragments maps each to its input key.
 * Boundary attachments update all original outer/hole occurrences too. No
 * intersection discovery, proximity welding or completeness proof is performed.
 * A later failure publishes no model or cut fragments. */
std::optional<IntersectionGraphPartition> partition_intersection_graph(
    const IntersectionGraphResult &source,
    std::span<const IntersectionEvent> events,
    double tolerance = 1e-9,
    std::string *error = nullptr,
    size_t max_events = 131072,
    size_t max_cuts = 131072);

enum class BoundaryPlaneStatus { Resolved, InvalidInput, Unresolved, Limit };
struct BoundaryPlaneOptions {
  IntersectionTolerance tolerance;
  size_t max_edges = 131072, max_events = 131072;
  /** Zero disables spline work; purely analytic border queries can still run. */
  size_t max_spline_visits = 65536, max_spline_coefficient_updates = 4194304;
  /** Exact generator-border identity work; zero disables this optional proof. */
  size_t max_junction_visits = 1048576;
  /** Shared conic, rational quadratic and NURBS quadric isolation work. */
  size_t max_conic_visits = 131072;
  /** Give strict finite-trim separation priority for potentially enclosed operands. */
  bool prefer_finite_separation = false;
  /** Start spline-pair discovery with verified intersections on the original trims. */
  bool prefer_trimmed_spline_contours = false;
};
struct BoundaryPlaneEdge {
  Id edge = 0;
  EdgePlaneIntersection intersection;
  /** Original parameter brackets for double Conic/Cylinder rim contacts. */
  std::vector<std::array<double, 2>> tangent_intervals = {};
  /** Isolating brackets for transverse conic/quadric roots, in native trim order. */
  std::vector<std::array<double, 2>> conic_intervals = {};
};
struct BoundaryPlaneIntersections {
  BoundaryPlaneStatus status = BoundaryPlaneStatus::InvalidInput;
  /** Unique requested native boundary edges, in native ID order. */
  std::vector<BoundaryPlaneEdge> edges;
  /** Original edge parameters and evaluated positions, ready for reconciliation.
   * Shared endpoint identities are retained; proximity never joins event keys. */
  std::vector<IntersectionEvent> events;
  /** Whole boundary edges on the plane need a separate overlap decision. */
  std::vector<Id> coincident_edges;
  size_t spline_visits = 0, spline_coefficient_updates = 0;
  size_t conic_visits = 0;
  std::string message;
};
/** Discover boundary events against an UNBOUNDED plane for native source faces.
 * Outer loops, holes, shared edges and seam occurrences are included. A shared
 * edge is solved once across the batch, retaining original curve parameters and
 * native vertex identities. Source validation runs once; spline construction /
 * isolation budgets are shared across every queried spline edge. Legacy analytic
 * curve families retain their existing intersection policy. No input mutation.
 * A later ambiguous/invalid/limited edge returns no earlier events or edge states.
 * Resolved means the accepted intersectors resolved every requested border edge;
 * it does NOT classify a bounded opposing plane face, discover interior branches,
 * construct cuts, or resolve coincident borders. At most 4096 face requests and
 * 1048576 boundary occurrences are accepted. Output can feed the shared event
 * graph; face-piece and opposite-body classification remain separate. */
BoundaryPlaneIntersections intersect_face_boundaries_plane(
    const Model &source,
    std::span<const Id> faces,
    const Surface &plane,
    BoundaryPlaneOptions options = {});

/** Discover native Line, elliptic-Conic, positive-weight RationalQuadratic and
 * clamped degree-1..3 B-spline
 * border events against an UNBOUNDED affine Sphere or
 * Cylinder. Shares plane-query collection, limits, deterministic edge ordering,
 * original parameter/native endpoint identities and atomic failure semantics.
 * All requested outer/hole/seam edge occurrences are covered; each unique edge
 * is solved once. Other border curve kinds return Unresolved, never skipped.
 * Exact Line predicates distinguish crossing/tangent/coincident contacts;
 * rounded false endpoint incidence and unresolved roots fail without partial data.
 * The existing result structs are shared: tangent flags remain on edge records,
 * and coincident_edges identifies whole edges on the quadric. Tolerance options
 * do not snap quadric roots or introduce a proximity band. Curved borders use bounded
 * numerical interval isolation under platform-libm assumptions; tangent,
 * coincident and unresolved endpoint contacts remain Unresolved. A shared
 * max_conic_visits budget covers all supported curved edges, with diagnostic
 * work retained after atomic failure. Positive distance tolerance is required.
 * This does not clip a bounded opposite face, discover interior-only branches,
 * construct full surface cuts, decide tangent/overlap topology or publish a Boolean. */
BoundaryPlaneIntersections intersect_face_boundaries_quadric(
    const Model &source, std::span<const Id> faces, const Surface &quadric,
    BoundaryPlaneOptions options = {});

struct PlanarSectionSegment {
  double start = 0, end = 0;
  Id first_event = 0, last_event = 0;
  /** Original native border represented by this interval, if any. */
  Id source_edge = 0;
  /** Endpoints ordered in world space when the angular bounds overlap. */
  bool local_conic_parameter = false;
};
struct PlanarFaceSection {
  BoundaryPlaneStatus status = BoundaryPlaneStatus::InvalidInput;
  std::optional<Curve> curve;
  /** Canonical endpoint events with all original border attachments retained. */
  std::vector<IntersectionEvent> events;
  /** Increasing parameters of the native line in the face interior or on a certified border. */
  std::vector<PlanarSectionSegment> segments;
  size_t spline_visits = 0, spline_coefficient_updates = 0;
  size_t junction_visits = 0;
  std::string message;
};
/** Cut a bounded planar source face by an unbounded plane. Source trims must be
 * simple, resolved outer-minus-holes boundaries. Discover every border crossing,
 * canonicalize ONLY existing shared endpoint IDs, order on the analytic support
 * line, and locate intervals with one prepared trim-query batch. Native supports
 * and parameters remain intact. Unresolved border contacts, uncertain ordering
 * or later classification failures publish no partial section.
 * This uses the existing numerical intersector policies and source trim contract;
 * it is not an exact-arithmetic topology or whole-face membership certificate.
 * When provided, the opposing face can certify clearance from a coincident
 * border, let the pair retain a certified straight border or account for an
 * exact conic tangency when clipping the pair. Paired incidences, face splitting
 * and shell assembly occur separately. */
PlanarFaceSection section_planar_face(
    const Model &source, Id face, const Surface &plane,
    BoundaryPlaneOptions options = {}, size_t max_segments = 4096, Id opposing_face = 0);

/** Native Plane/affine-Sphere-or-Cylinder conic clipped to a planar face with
 * Line, Conic or positive-weight RationalQuadratic
 * borders. Complete border discovery precedes interval trim queries, including
 * a whole closed loop when no border crossings exist. Numerical conic inversion
 * and ordering are checked conservatively; this is not exact topology proof.
 * Tangencies, coincident borders, ambiguous ordering and unsupported borders
 * return no partial result. No opposite bounded-face clipping or publication. */
struct PlanarQuadricSection {
  BoundaryPlaneStatus status = BoundaryPlaneStatus::InvalidInput;
  std::optional<Curve> curve;
  std::vector<IntersectionEvent> events;
  /** Increasing conic parameters. A wrapping arc can end above 2*pi. A whole
   * loop is [0,2*pi] with both event IDs zero; it needs later seam topology. */
  std::vector<PlanarSectionSegment> segments;
  /** Finite native carriers when the support section has no periodic parameter. */
  std::vector<std::pair<Curve, PlanarSectionSegment>> open_spans;
  size_t conic_visits = 0, junction_visits = 0;
  size_t spline_visits = 0, spline_coefficient_updates = 0;
  size_t trim_visits = 0;
  std::string message;
  /** A regular conic needs the original neighboring rim to resolve its trim. */
  bool coincident_border = false;
};
using PlanarSphereSection = PlanarQuadricSection;
PlanarSphereSection section_planar_face_sphere(
    const Model &source, Id face, const Surface &sphere,
    BoundaryPlaneOptions options = {}, size_t max_segments = 4096);

/** Clip the complete native Plane/Sphere conic to BOTH bounded source faces.
 * Planar borders may be Lines or elliptic Conics; spherical borders use the accepted native
 * edge/plane policies, including their numerical assumptions. Spherical trim
 * location requires checked UV maps and a regular chart excluding poles and a
 * full wrap. All border events partition the common periodic conic before
 * material queries on both faces. Event and edge budgets cover both borders;
 * spline budgets apply to the spherical border query. An exact straight
 * border tangency can bound a retained arc when a transverse border of
 * the other face has the same exact contact. Other retained tangencies,
 * coincidence, ambiguous event order and limits fail atomically.
 * Events retain all original attachments, including discarded arc endpoints.
 * No paired map construction, graph publication or Boolean reconstruction. */
PlanarSphereSection section_planar_sphere_faces(
    const Model &source, Id plane_face, Id sphere_face,
    BoundaryPlaneOptions options = {}, size_t max_segments = 4096);
/** Same complete periodic-conic clipping for a bounded Plane/Cylinder pair.
 * Includes oblique elliptical sections. Axial plane sections producing generator
 * Lines and coincident borders stay unresolved. Planar borders may
 * be Lines or elliptic Conics; cylinder trims use the existing checked-chart/analytic classification
 * contract. Generated maps require regular charts excluding full wraps. Existing
 * numerical section assumptions and atomic budgets apply. */
PlanarQuadricSection section_planar_cylinder_faces(
    const Model &source, Id plane_face, Id cylinder_face,
    BoundaryPlaneOptions options = {}, size_t max_segments = 4096);

/** Clip a regular section of a cone to both native face trims. */
PlanarQuadricSection section_planar_cone_faces(
    const Model &source, Id plane_face, Id cone_face, const SurfaceDomain &chart,
    BoundaryPlaneOptions options = {}, size_t max_segments = 4096, size_t max_trim_visits = 131072);

struct CylinderGeneratorSection {
  Curve curve;
  /** Reused rims name their source edge and keep that edge's parameters. */
  std::vector<PlanarSectionSegment> segments;
};
struct PlanarCylinderGeneratorSections {
  BoundaryPlaneStatus status = BoundaryPlaneStatus::InvalidInput;
  /** Shared event IDs: existing native vertices, exact generator/border
   * witnesses or verified common cap/branch constraints establish identity;
   * proximity alone never does. */
  std::vector<IntersectionEvent> events;
  /** Support branches, including any that have no retained material. */
  std::vector<CylinderGeneratorSection> sections;
  size_t spline_visits = 0, spline_coefficient_updates = 0;
  size_t conic_visits = 0;
  /** Original branch/section identity proof work, retained after later failure. */
  size_t junction_visits = 0;
  std::string message;
};
/** Clip an exactly axial Plane/Cylinder section to both bounded faces.
 * Complete accepted border discovery partitions each branch before trim queries.
 * A tangent generator at a native quarter turn uses exact transverse cap roots
 * and original affine wall trim maps. A coincident wall border is reused when
 * its finite incidence and bounded material are proved. Ambiguous ordering,
 * unproved endpoints, unsupported trims and exhausted limits leave no partial
 * section. Positive distance tolerance and the total candidate interval limit
 * apply across all branches. Graph publication and face splitting are separate. */
PlanarCylinderGeneratorSections section_planar_cylinder_generators(
    const Model &source,Id plane_face,Id cylinder_face,SurfaceDomain cylinder_chart,
    BoundaryPlaneOptions options = {},size_t max_segments = 4096);
/** Clip matching-frame parallel Cylinder generator branches to BOTH regular
 * faces. Uses an exactly verified radical Plane when representable; otherwise
 * queries original borders against the opposing Cylinder under shared Conic
 * isolation limits. Requires complete native border events and checked original
 * charts/maps. Shared limits and atomic failure
 * semantics match Plane/Cylinder clipping. No paired map/graph/Boolean output. */
PlanarCylinderGeneratorSections section_parallel_cylinder_faces(
    const Model &source,Id first,Id second,std::array<SurfaceDomain,2> charts,
    BoundaryPlaneOptions options = {},size_t max_segments = 4096);

struct PlanarFacePairCuts {
  BoundaryPlaneStatus status = BoundaryPlaneStatus::InvalidInput;
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  size_t spline_visits = 0, spline_coefficient_updates = 0;
  size_t junction_visits = 0;
  std::string message;
};
/** Clip verified plane/spline sections to both faces and allocate shared
 * native cut edges. The caller supplies a regular, injective spline chart
 * that covers its simple, resolved outer/hole trims.
 * The spline chart requires straight UV borders. Planar borders must be
 * native lines and, like the section controls, must lie exactly on the plane.
 * Planar clipping uses an injective world-coordinate projection, with the
 * original planar UV frame retained for the checked output maps.
 * The section's varying degree must be <= 3. Transverse roots need exact
 * section parameters. An exact spatial point on an original planar Line trim
 * can use a checked rounded border parameter. Coincidence, corners and
 * ambiguous contacts stay unresolved. Coinciding crossings from opposite faces need exact agreement
 * with the same spatial point. The graph retains paired UV maps and boundary
 * subdivisions. Cuts may end on just one face's trim, leaving reconstruction
 * of the other face to the surrounding graph. */
std::optional<IntersectionGraphResult> build_spline_plane_face_graph(
    const Model &source, Id spline_face, Id plane_face, const SurfaceDomain &chart,
    BoundaryPlaneOptions options = {}, std::string *error = nullptr);
/** Intersect two bounded planar source faces, including native spline borders
 * and holes, using their accepted numerical sections. Retain only line intervals
 * in BOTH source regions; create one cut with two checked parameter maps per
 * interval. Face IDs canonicalize operand order. Endpoint identity is merged
 * only for existing shared native vertex IDs, never by proximity. Ambiguous
 * contacts/ordering, coincidences and later failures return no partial cuts.
 * Positive distance tolerance required for map validation. Spline work and event
 * caps are shared across the pair; edge caps apply to each section. At most 4096
 * candidate intervals per section and max_cuts <= 4096 output cuts. Source
 * validation/preparation retain separate costs. Simple resolved source trims and
 * all section numerical assumptions apply. Returned uses have forward parameter
 * traversal; face-region construction determines its own oriented boundary uses.
 * Output can feed build_intersection_graph. Other face pairs must still reconcile
 * cut crossings/events before global topology; this is not a Boolean body. */
PlanarFacePairCuts intersect_planar_faces(
    const Model &source, Id first, Id second,
    BoundaryPlaneOptions options = {}, size_t max_cuts = 4096);
struct PlanarFacePairBatch {
  BoundaryPlaneStatus status = BoundaryPlaneStatus::InvalidInput;
  /** Event and cut IDs are unique across this batch, unlike single-pair results. */
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  size_t spline_visits = 0, spline_coefficient_updates = 0;
  size_t junction_visits = 0;
  /** Face pairs actually queried, retained even when later work fails. */
  size_t compared_pairs = 0;
  std::string message;
};
/** Collect already-selected bounded planar face pairs in deterministic face-ID
 * order. Per-pair IDs are remapped to unique batch IDs; edge/vertex attachments
 * retain native identity so build_intersection_graph can reconcile shared roots.
 * Spline work and retained event/cut counts have batch-wide caps. Temporary
 * border events retain each pair's own max_events cap; max_edges is per section.
 * Accepts 1..4096 distinct pairs and max_cuts in 1..65536 (4096 per pair).
 * Pair selection,
 * coincident/overlapping cut resolution and whole-body completeness remain the
 * caller's responsibility. Failure returns no partial events/cuts. */
PlanarFacePairBatch intersect_planar_face_pairs(
    const Model &source,
    std::span<const std::array<Id, 2>> face_pairs,
    BoundaryPlaneOptions options = {},
    size_t max_cuts = 16384);
/** Enumerate every cross-group planar face pair, then collect cuts through the
 * same batch-wide work/output budgets as intersect_planar_face_pairs. Bodies in
 * the native kernel are supplied as face-ID groups; this API does not certify
 * closure or classify body membership. Groups must be nonempty, disjoint and
 * duplicate-free, with at most 4096 faces each. max_pairs is in 1..4096; exceeding
 * the Cartesian pair cap fails before discovery. Unknown IDs are invalid;
 * unsupported curved faces are unresolved and never silently omitted. Ordering
 * and operand reversal preserve the selected pair set. A later unresolved pair
 * or exhausted budget publishes no earlier events/cuts. No broad-phase omission,
 * overlap resolution, graph reconstruction or editor dispatch is performed. */
PlanarFacePairBatch intersect_planar_face_groups(
    const Model &source,
    std::span<const Id> first,
    std::span<const Id> second,
    BoundaryPlaneOptions options = {},
    size_t max_cuts = 16384,
    size_t max_pairs = 4096);
/** Apply ALREADY RESOLVED intersection events in one immutable topology transaction.
 * Equal source edge/parameter pairs and existing shared vertex identities reconcile
 * event keys. Multiple native endpoint identities explicitly joined by an event use
 * the lowest native ID; all edge references are remapped together. No positional
 * proximity weld or averaging occurs. Unattached events can represent interior
 * intersection vertices for later cut-curve construction.
 *
 * Positions/attachments must agree within the caller's tolerance. Output must also
 * pass the existing native source endpoint checks, which can be stricter. Source
 * curves are never moved to accommodate approximate roots. Every boundary occurrence
 * is subdivided through partition_edges, preserving native supports/parameters/UVs.
 * Events and aliases remain recorded; periodic endpoint parameters are not discarded.
 * This is graph reconciliation, not intersection discovery or completeness proof.
 * Failure publishes no model. Attachment work is capped at four times max_events. */
std::optional<IntersectionGraphResult> reconcile_intersection_events(
    const Model &source,
    std::span<const IntersectionEvent> events,
    double tolerance = 1e-9,
    std::string *error = nullptr,
    size_t max_events = 131072);
/** Append ALREADY RESOLVED native cut curves after reconciling their event graph.
 * Ordinary cuts allocate one shared native edge. A nonzero source_edge instead
 * reuses its original curve and the requested native trim, attaching endpoint
 * events before one global boundary subdivision. Existing source border roles
 * must be declared and preserve traversal and any original parameter chart.
 * Additional events may produce multiple cuts: the first keeps the input ID,
 * further keys start above the largest input ID in deterministic traversal order.
 * Source-edge partitions retain native ancestry; no geometric fitting occurs.
 * Overlapping reports of the SAME original native edge are combined after its
 * one global subdivision. Repeated face incidences must agree on boundary role,
 * traversal and original parameter chart; cut_sources retains all raw labels.
 * Independent coincident supports/edges are never merged by geometry proximity.
 * At least two distinct source faces and checked UV maps are required per cut.
 * Native curve kinds/parameters and each seam occurrence are preserved. Returned
 * incidences are construction data; source face loops are only remapped at boundary
 * events, not split into regions here. Cuts must be resolved against existing
 * overlaps and classified against source face trims. Known mutual cut crossings
 * can subsequently enter partition_intersection_graph; complete partitioning is
 * required before face-region reconstruction, not certified by this wire stage.
 * Partial search traces are not publishable inputs to this API. The result is an
 * intermediate graph with wire cuts, not a Boolean body or completeness certificate.
 * A failed later curve publishes no earlier vertices/edges. */
std::optional<IntersectionGraphResult> build_intersection_graph(
    const Model &source,
    std::span<const IntersectionEvent> events,
    std::span<const IntersectionCurve> cuts,
    double tolerance = 1e-9,
    std::string *error = nullptr,
    size_t max_events = 131072);
}  // namespace blender::solid
