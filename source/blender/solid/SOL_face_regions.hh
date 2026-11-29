/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_geometry.hh"
#include "SOL_parametric.hh"
#include "SOL_classify.hh"
#include "SOL_boolean.hh"
#include "SOL_intersection_graph.hh"
#include "SOL_uv_arrangement.hh"
#include <map>
#include <span>

namespace blender::solid {
struct FaceRegionOptions {
  int orientation = 1;
  bool store_parameter_curves = true;
  double tolerance = 1e-9;
  size_t max_visits = 262144;
  /** Optional verified UV interior points, sharing the request's winding budget. */
  bool generate_witnesses = false;
  /** Opt-in generation of missing Cylinder/Sphere/Cone UV curves in the supplied chart.
   * Stored on output coedges; fitting and winding share request/batch visit caps. */
  bool generate_missing_parameter_curves = false;
  /** Zero selects the first verified candidate. Later candidates use other border samples. */
  size_t witness_index = 0;
  /** Complete intersection graphs can use a strictly interior witness without nominal clearance. */
  bool allow_narrow_witness = false;
};
struct FaceRegionWitness {
  Id face = 0;
  SurfaceUV uv{};
  /** Analytic support evaluation. Clearance is verified in UV, not world distance. */
  Vec3 position;
};
/** Checked material walks at touching rings, keyed by reconstructed face.
 * Every use names an original native edge. This information is transient. */
using FaceMaterialWalks = std::map<Id, std::vector<std::vector<UVArcUse>>>;

struct FaceRegionResult {
  Model model;
  /** New face identities, in outer-loop input order. Existing geometry is retained. */
  std::vector<Id> faces;
  /** Request i owns faces[offsets[i]..offsets[i+1]). Includes a final sentinel. */
  std::vector<size_t> offsets;
  /** Construction metadata for requests opting in; not persisted in Model storage.
   * A witness does not establish uniform other-body classification over the face. */
  std::vector<FaceRegionWitness> witnesses;
  FaceMaterialWalks material_walks;
};
struct FaceRegionRequest {
  Id surface = 0;
  std::span<const std::vector<Coedge>> boundaries;
  FaceRegionOptions options;
  /** Required on curved supports; a finite regular chart excluding seams/poles. */
  std::optional<SurfaceDomain> domain = std::nullopt;
  /** Treat boundaries as arc buckets of a resolved graph and construct ALL bounded
   * regions. Every native edge occurs once; supplied traversal direction is ignored.
   * Includes interiors of source holes: material classification remains upstream. */
  bool partition_graph = false;
  /** Optional source face for graph mode: keep only its original outer-minus-holes
   * material. Every remapped source boundary edge must be present in the graph. */
  Id source_face = 0;
};
using PlanarFaceRequest = FaceRegionRequest;
/** Append native faces from ALREADY RESOLVED, CLASSIFIED planar material boundaries.
 * All edges must exist in source. Loops are simple, disjoint, noncrossing and material
 * lies on their left in the support's chart. Crossings/touches and intersection events
 * must be reconciled upstream. Empty input appends no faces; no original face is removed.
 *
 * Preserves edge/vertex/support identities and native curve parameterizations. Existing
 * per-occurrence parameter curves are retained and checked. Optional derived UV curves
 * use an exact affine projection, including spline poles/weights/knots. The legacy
 * Boolean adapter can omit new stored UV data until editing/display supports it.
 * Source/output validation and grouping complete before publishing an immutable result.
 * This is face construction, not solid classification, sewing or a complete Boolean. */
std::optional<FaceRegionResult> build_planar_regions(
    const Model &source,
    Id surface,
    std::span<const std::vector<Coedge>> boundaries,
    FaceRegionOptions options = {},
    std::string *error = nullptr);
/** Batch form: validate/copy the immutable model once for all supports. A later
 * failed request publishes no faces from earlier requests. At most 4096 requests,
 * 1048576 total arc occurrences and 16777216 combined fitting/point-location
 * visits are allowed. Existing input/output validity checks remain separate. */
std::optional<FaceRegionResult> build_planar_regions_batch(
    const Model &source,
    std::span<const PlanarFaceRequest> requests,
    std::string *error = nullptr);
/** Shared reconstruction on planes and bounded regular Sphere, Cylinder, Cone and BSpline
 * charts. The caller supplies a single regular, injective chart. Spline boundaries
 * need explicit verified parameter curves and exact UV endpoint joins. Their
 * trims and requested chart lie inside the active knot domain.
 * Sphere, Cylinder and Cone can opt into UV curve generation. Full wraps and
 * poles require stitching upstream. Existing geometry is retained. */
std::optional<FaceRegionResult> build_chart_regions(
    const Model &source,
    Id surface,
    SurfaceDomain domain,
    std::span<const std::vector<Coedge>> boundaries,
    FaceRegionOptions options = {},
    std::string *error = nullptr);
std::optional<FaceRegionResult> build_face_regions_batch(
    const Model &source,
    std::span<const FaceRegionRequest> requests,
    std::string *error = nullptr);
/** Construct every bounded region from an already partitioned single-chart graph.
 * Each edge must occur exactly once in graph; ordering and reversed flags do not
 * determine material. Both sides of an internal cut retain the same native edge
 * with opposite traversal. Original faces are retained. The result is intermediate
 * face topology, NOT a Boolean solid: filter source voids and classify against the
 * other body before sewing/publishing. Planes allow projected UV curves; bounded
 * curved charts require UV curves and a domain. Slits, ambiguous
 * cycles, crossings/overlaps not resolved upstream and periodic stitching are not
 * handled. All validation/limits of build_face_regions_batch apply. */
std::optional<FaceRegionResult> build_face_partition(
    const Model &source,
    Id surface,
    std::span<const Coedge> graph,
    std::optional<SurfaceDomain> domain = std::nullopt,
    FaceRegionOptions options = {},
    std::string *error = nullptr);
/** Split one source face using already reconciled cuts. Its remapped outer/hole
 * edges are included automatically; cuts must be additional unique edges in the
 * same regular chart. Keeps only source-face material and preserves its orientation.
 * Retains the original face; this intermediate result still needs opposite-body
 * classification, original-face retirement and shell sewing before publication. */
std::optional<FaceRegionResult> split_face_regions(
    const Model &source,
    Id face,
    std::span<const Coedge> cuts,
    std::optional<SurfaceDomain> domain = std::nullopt,
    FaceRegionOptions options = {},
    std::string *error = nullptr);
struct IntersectionGraphResult;
struct PlanarQuadricGraphOptions {
  BoundaryPlaneOptions discovery;
  /** Plane chart, then regular curved chart. These bound maps, not material. */
  std::array<SurfaceDomain,2> charts;
  size_t max_intervals = 4096;
  /** Shared fitting budgets across every cut and both face maps. */
  size_t max_map_segments = 4096, max_map_visits = 1048576;
};
using PlanarSphereGraphOptions = PlanarQuadricGraphOptions;
/** Discover a bounded Plane/Sphere pair, fit both maps and append shared native
 * wire cuts atomically. Uses discovery.distance as the positive map/graph
 * tolerance. A whole closed loop receives one explicit shared seam event;
 * periodic chart stitching and poles remain unsupported. Incidence directions
 * are construction placeholders; face reconstruction determines loop traversal.
 * Empty cuts return an unchanged model. Originals remain; the result still needs
 * complete multi-face graphs, region splitting, classification and assembly. */
std::optional<IntersectionGraphResult> build_planar_sphere_graph(
    const Model &source, Id plane_face, Id sphere_face,
    PlanarSphereGraphOptions options = {}, std::string *error = nullptr);
/** Native Plane/Cylinder periodic-conic sections, paired maps and shared edges,
 * and exactly axial generator-Line sections, with the same atomic construction
 * contract. Cylinder axial chart coordinates are unrestricted finite values;
 * angular wraps remain unsupported. This does not intersect cylindrical supports. */
std::optional<IntersectionGraphResult> build_planar_cylinder_graph(
    const Model &source, Id plane_face, Id cylinder_face,
    PlanarQuadricGraphOptions options = {}, std::string *error = nullptr);
struct PlanarSphereFacePair {
  Id plane_face = 0, sphere_face = 0;
  std::array<SurfaceDomain,2> charts;
};
struct PlanarQuadricBatchOptions {
  static constexpr size_t max_total_map_segments = 16384;
  BoundaryPlaneOptions discovery;
  size_t max_pairs = 4096, max_cuts = 4096, max_intervals = 4096;
  /** Shared fitting allowance. An individual face pair is still limited to 4096 segments. */
  size_t max_map_segments = 4096, max_map_visits = 1048576;
  /** Shared conservative subchart checks for unsupported spline pairs. */
  size_t max_surface_box_visits = 98304;
  /** Sorted temporary planar face IDs in a contact-only probe. */
  std::span<const Id> planar_contact_projections;
  /** Optional Boolean caller's flag. A non-null pointer enables independent
   * spline pair collection and reports its use so later proof can retry. */
  bool *used_parallel_spline_pairs = nullptr;
};
using PlanarSphereBatchOptions = PlanarQuadricBatchOptions;
struct PlanarCylinderFacePair {
  Id plane_face = 0, cylinder_face = 0;
  std::array<SurfaceDomain,2> charts;
};
/** Collect bounded Plane/Sphere pairs against one immutable source and reconcile
 * their original boundary attachments in ONE graph transaction. Pair IDs are
 * sorted for deterministic allocation; repeated pairs fail. Raw event, cut and
 * fitting budgets cover the whole batch. Edge/spline discovery caps and interval
 * caps apply per pair. At most 4096 pairs/cuts are allowed. Charts bound maps.
 * Failure in a later pair publishes no earlier graph. A fully empty batch result
 * preserves the source. This is wire construction, not cut/cut intersection
 * discovery: mutual crossings, overlaps and complete multi-face coverage must
 * still be resolved before reconstruction. No Boolean body is published. */
std::optional<IntersectionGraphResult> build_planar_sphere_graph_batch(
    const Model &source, std::span<const PlanarSphereFacePair> pairs,
    PlanarSphereBatchOptions options = {}, std::string *error = nullptr);
/** Plane/Cylinder version of the shared atomic multi-pair collection pipeline.
 * Periodic Conics and axial generator Lines share all batch budgets. */
std::optional<IntersectionGraphResult> build_planar_cylinder_graph_batch(
    const Model &source, std::span<const PlanarCylinderFacePair> pairs,
    PlanarQuadricBatchOptions options = {}, std::string *error = nullptr);
struct PlanarQuadricFacePair {
  Id plane_face = 0, quadric_face = 0;
  /** Plane chart followed by the chart of the stored Sphere or Cylinder. */
  std::array<SurfaceDomain,2> charts;
};
/** Collect a mixture of Plane/Sphere and Plane/Cylinder conic/generator pairs in one graph
 * transaction. The stored curved support selects the section and chart policy;
 * other support kinds fail. Same deterministic ordering, aggregate budgets and
 * atomic failure contract as the typed batches above. This does not discover
 * Sphere/Cylinder or Cylinder/Cylinder intersections or mutual cut crossings. */
std::optional<IntersectionGraphResult> build_planar_quadric_graph_batch(
    const Model &source, std::span<const PlanarQuadricFacePair> pairs,
    PlanarQuadricBatchOptions options = {}, std::string *error = nullptr);
struct AnalyticFacePair {
  std::array<Id,2> faces{};
  /** Charts follow face order; Plane charts are unused for Plane/Plane cuts. */
  std::array<SurfaceDomain,2> charts;
};
/** Collect Plane/Plane, Plane/Sphere, Plane/Cylinder, supported Plane/BSpline
 * and matching-frame parallel Cylinder/Cylinder pairs in ONE graph. Spline
 * pairs retain exact border attachments and share root work across the
 * batch. Exactly coplanar planar
 * pairs emit reused original-border interfaces, including existing adjacent face
 * occurrences, before the one global graph transaction. Coplanar crossing work
 * shares the discovery junction budget, trim work shares the map-visit budget,
 * and at most 262144 coplanar border pairs are compared across the batch.
 * Reports of the same original source edge are combined after global subdivision;
 * conflicting roles/charts and independent coincident edge copies still fail.
 * Coordinate-level Cylinder borders and Sphere equators can reuse original
 * native Conics when exact Line-UV signs prove a one-sided trim and a coplanar
 * native neighbor supplies clipping. Other coincident sections stay unresolved.
 * Operand order is normalized internally with charts following their faces;
 * reversed duplicates fail. Uses the existing per-pair discovery contracts and
 * aggregate event/cut/fitting budgets. Unsupported curved pairs fail
 * atomically. This is supplied-pair wire collection, not complete pair discovery,
 * cut crossing resolution, Boolean assembly or editor integration. */
std::optional<IntersectionGraphResult> build_analytic_graph_batch(
    const Model &source, std::span<const AnalyticFacePair> pairs,
    PlanarQuadricBatchOptions options = {}, std::string *error = nullptr);
struct IntersectionFaceRegionRequest {
  Id face = 0;
  std::optional<SurfaceDomain> domain = std::nullopt;
  FaceRegionOptions options;
  /** A cutter face can contribute checked cut incidences without being split. */
  bool reconstruct = true;
};
/** Reconstruct the requested source faces of an already resolved shared cut graph
 * in one immutable batch. Requests must cover each incident face exactly once;
 * offsets follow the order of requests marked for reconstruction.
 * Collect remapped outer/hole boundaries and all
 * cut incidences automatically, retaining source orientation and shared edges.
 * Cuts must already form complete, mutually partitioned noncrossing face graphs.
 * Unresolved slits/junctions fail; no face pieces are published after a later
 * failure. Curved faces need regular charts. Originals remain in the intermediate
 * model: opposite-body classification, retirement and shell assembly follow. */
std::optional<FaceRegionResult> split_intersection_faces(
    const IntersectionGraphResult &graph,
    std::span<const IntersectionFaceRegionRequest> requests,
    std::string *error = nullptr);
namespace detail {
struct PlanarFaceRefinement {
  Id face;
  Coedge use;
};
/** Face-local subdivision edges refine the chart without introducing new
 * intersections or sharing ownership with the opposite operand. */
std::optional<FaceRegionResult> split_intersection_faces(
    const IntersectionGraphResult &graph,
    std::span<const IntersectionFaceRegionRequest> requests,
    std::span<const PlanarFaceRefinement> refinements,
    std::string *error);
}  // namespace detail

struct PlanarFaceGroupRegionOptions {
  BoundaryPlaneOptions discovery;
  PlanarCutCrossingOptions crossings;
  FaceRegionOptions regions;
  size_t max_cuts = 16384, max_pairs = 4096;
  /** Total candidate faces across both operands, including untouched faces. */
  size_t max_faces = 131072;
  /** Opt in to closed manifold topology checks before and after partitioning.
   * Does not certify embedding, volume, containment or Boolean membership. */
  bool require_closed_operands = false;
};
struct IntersectionStageChanges {
  std::vector<IntersectionVertex> vertices;
  std::vector<VertexAlias> aliases;
  std::vector<EdgePartition> partitions;
};
struct AnalyticCutFaceOptions {
  PlanarCutCrossingOptions crossings;
  size_t max_fragments = 131072;
  /** Only for supplied graphs whose cut crossings, overlaps and boundary
   * contacts have already been resolved into shared native vertices. */
  bool junctions_already_resolved = false;
};
struct AnalyticCutFaceRegions {
  FaceRegionResult regions;
  /** Source face for each request/offset interval, in caller order. */
  std::vector<Id> source_faces;
  std::vector<IntersectionCut> cuts;
  std::vector<IntersectionCutFragment> fragments;
  IntersectionStageChanges junction_changes;
  size_t compared_pairs = 0, junction_visits = 0;
};
/** Resolve supported cut crossings on Plane, regular Sphere and Cylinder faces,
 * partition native edges, then reconstruct the selected faces atomically.
 * With no faces marked for reconstruction, only the verified cut graph is returned.
 * Requests must cover every incident face exactly once, with matching positive
 * tolerances. Shared crossing limits include preflight and cross-stage checks.
 * Ambiguous cross-scope pair/junction identities remain unresolved. Unknown
 * slits, contacts, charts or later face failures return no earlier face pieces.
 * Original source faces remain. Input cuts must already cover the required
 * surface branches; this does not discover surface intersections, prove whole
 * operand coverage, classify regions or assemble a Boolean. Stage restrictions
 * apply, including native Line/Conic kinds and planar Line/Line incidences.
 * Mixed Plane/BSpline graphs resolve exact interior crossings and shared
 * endpoints on spline charts for Line/Line, Line/BSpline and pairs of spline
 * maps with a proved common coordinate.
 * The supplied junctions_already_resolved mode verifies incidence/maps and
 * assumes noncrossing graph interiors. */
std::optional<AnalyticCutFaceRegions> resolve_analytic_cut_faces(
    const IntersectionGraphResult &graph,
    std::span<const IntersectionFaceRegionRequest> requests,
    AnalyticCutFaceOptions options = {}, std::string *error = nullptr);
struct AnalyticPairRegionOptions {
  PlanarQuadricBatchOptions collection;
  AnalyticCutFaceOptions cuts;
  FaceRegionOptions regions;
  size_t max_faces = 131072;
};
struct AnalyticPairFaceRegions {
  AnalyticCutFaceRegions partition;
  IntersectionStageChanges boundary_changes;
};
/** Collect supplied supported pairs, resolve their cut crossings and reconstruct
 * ALL incident faces in one atomic operation. Curved faces need one consistent
 * regular chart across their pair occurrences. Requests are derived in native
 * face-ID order. Matching positive tolerances and aggregate face/cut/work limits
 * apply. Empty discovery returns the unchanged source and no replacement faces.
 * Unresolved slits and cross-scope identities still fail. Originals remain;
 * complete operand coverage, classification, shell assembly and editor use follow. */
std::optional<AnalyticPairFaceRegions> split_analytic_face_pairs(
    const Model &source, std::span<const AnalyticFacePair> pairs,
    AnalyticPairRegionOptions options = {}, std::string *error = nullptr);
struct OperandFacePiece {
  Id face = 0, source = 0;
};
struct PlanarFaceGroupRegions {
  FaceRegionResult regions;
  /** Complete candidate face lists for the two input operands. Each source face
   * contributes all of its new regions, or itself when untouched. Sources are
   * sorted within each operand; originals replaced by regions are excluded here
   * but retained in regions.model. These are ownership tags, not membership. */
  std::array<std::vector<OperandFacePiece>,2> operands;
  /** Populated only when closed checks are requested; one list per component.
   * Connectivity does not establish cavity ownership or geometric validity. */
  std::array<std::vector<std::vector<Id>>,2> operand_shells;
  /** Source face for each regions.offsets interval, sorted by native ID.
   * Faces without cuts remain in the model and have no replacement interval. */
  std::vector<Id> source_faces;
  std::vector<IntersectionCut> cuts;
  std::vector<IntersectionCutFragment> fragments;
  /** Stage-local identities are kept separately; edge IDs name successive models. */
  IntersectionStageChanges boundary_changes, junction_changes;
};
/** Collect all cross-group planar cuts, build the native graph, discover/split
 * mutual line-cut crossings and reconstruct every affected source face atomically.
 * Discovery, crossing and region distance tolerances must match and be positive.
 * Caps from every stage apply; generated fragments also fit max_cuts. Returns no
 * partial model after any failed stage. Empty cuts return the unchanged source,
 * no source_faces/cuts and regions.offsets={0}; operand lists retain all input
 * face identities. max_faces (1..131072) bounds both complete operand lists.
 * All originals remain in output.
 * This is intermediate topology: groups need not be closed bodies; membership,
 * original-face retirement, overlap/cavity resolution and shell assembly follow.
 * Unresolved overlaps, slits, tangencies and curved supports fail explicitly.
 * No point witness is promoted to whole-face membership or an editor result. */
std::optional<PlanarFaceGroupRegions> split_planar_face_groups(
    const Model &source,
    std::span<const Id> first,
    std::span<const Id> second,
    PlanarFaceGroupRegionOptions options = {},
    std::string *error = nullptr);
struct PlanarRegionClassificationOptions {
  ClassificationTolerance tolerance;
  size_t max_pairs = 262144, max_region_visits = 262144;
  /** Permit boundary contact when exact Line endpoint halfspaces exclude the
   * connected planar region's open interior from each opposing support plane.
   * Also permits opposite-plane contact vertices/edges proved inside candidate
   * polygon holes, including nonconvex holes. Exact coplanarity/representable endpoints are
   * required for this hole proof; coincident whole faces remain unresolved. */
  bool allow_boundary_contact = false;
  size_t max_halfspace_visits = 1048576;
};
/** Whole-region membership only when conservative native bounds prove that a
 * connected planar candidate stays clear of EVERY bounded opposite face.
 * Box separation and outward interval plane tests establish boundary exclusion;
 * a verified interior point then seeds the uniform state. Opt-in straight-border
 * halfspaces may exclude only the OPEN interior, allowing boundary contact.
 * Otherwise shared/touching/crossing
 * bounds remain Unresolved, never promoted from a point answer. Both face sets
 * require planar, checked connected trims; the opposite operand must be closed.
 * Accepts all boundable native border curves. At most 4096 distinct requested
 * faces and max_pairs (1..1048576) candidate/opposite comparisons. All source
 * geometry is immutable; invalid/unsupported input or limits return no states.
 * This excludes intersections conservatively; it does not solve contacts or
 * prove embedding/cavity ownership. No editor Boolean result is published. */
std::optional<std::vector<ClassifiedFaceRegion>> classify_separated_planar_regions(
    const Model &source, std::span<const Id> candidates, std::span<const Id> opposite,
    BooleanOperand operand = BooleanOperand::First,
    PlanarRegionClassificationOptions options = {}, std::string *error = nullptr);
struct AnalyticFaceRegion {
  Id face = 0;
  std::optional<SurfaceDomain> domain = std::nullopt;
};
/** Discover all supported cross-operand face pairs in one graph.
 * Groups must be disjoint and
 * nonempty; curved faces need regular charts. Missing Plane charts are derived
 * from bounded native trim projections (at most 1048576 border occurrences).
 * The cross-product is bounded by max_pairs. The surviving pairs share the
 * exact collection, event, cut and fitting caps. If either group has curved faces,
 * checked complete-face bounds and exact support predicates may exclude pairs.
 * Pairs involving a spline and another curved face can also be excluded by a
 * complete cover of separated subchart bounds.
 * Cylinder pairs with verified generator or regular cuts and supported spline
 * sections can produce bounded cuts. Rectangular spline and quadric trims can
 * share verified, entirely interior closed contours. Other unexcluded curved
 * pairs fail. Does not
 * require closed operands, classify pieces or publish a Boolean. */
std::optional<IntersectionGraphResult> build_analytic_operand_graph(
    const Model &source,std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,PlanarQuadricBatchOptions options = {},
    std::string *error = nullptr);
struct AnalyticOperandPiece {
  AnalyticFaceRegion region;
  Id source = 0;
};
struct AnalyticOperandRegionOptions {
  AnalyticCutFaceOptions cuts;
  FaceRegionOptions regions;
  size_t max_faces = 131072;
  /** Disable only for intermediate open-face tooling. */
  bool require_closed_operands = true;
};
struct AnalyticOperandRegions {
  AnalyticCutFaceRegions partition;
  /** Complete lists: every source contributes all replacements, or itself.
   * Sorted by source ID; replacement order follows reconstruction offsets.
   * Membership and original-face retirement are not established here. */
  std::array<std::vector<AnalyticOperandPiece>,2> operands;
  std::array<std::vector<std::vector<Id>>,2> operand_shells;
  IntersectionStageChanges boundary_changes;
};
/** Reconstruct an already supplied cross-operand cut graph and collect complete
 * operand ownership, preserving each source chart on all replacement pieces.
 * Each operand must contribute two border uses per cut: one interior
 * incidence or two existing source-boundary incidences.
 * Plane/regular Sphere/Cylinder, or verified spline charts on mixed Plane/BSpline graphs.
 * Closed topology and unchanged shell counts
 * are required by default before/after reconstruction. Untouched curved charts
 * are carried without a regularity proof; later classification validates them.
 * Empty cuts retain all faces. Any stage/ownership/budget/closure failure returns
 * no result. Does NOT prove that supplied cuts cover all surface intersections,
 * classify material, or publish a Boolean. Graph model is the boundary-partitioned
 * source; graph transaction changes remain available separately in the result. */
std::optional<AnalyticOperandRegions> prepare_analytic_operand_regions(
    const IntersectionGraphResult &graph, std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second, AnalyticOperandRegionOptions options = {},
    std::string *error = nullptr);
struct AnalyticRegionClassificationOptions {
  ClassificationTolerance tolerance;
  size_t max_pairs = 262144, max_region_visits = 262144;
  size_t max_bound_visits = 16384, max_bound_depth = 16;
  size_t max_trim_visits = 262144;
  /** Permit boundary-only plane contact when its equation is exactly affine
   * over a native Plane/Cylinder UV chart. All stored parameter curve kinds
   * have conservative one-sided bounds. Conics use the full support rectangle;
   * BSpline/RationalQuadratic use positive-weight control hulls. Cubic controls
   * cover the original edge trim using exact scalar Bernstein coefficients.
   * Also permits planar open interiors when all complete native Line/Conic
   * borders lie in a convex closed Sphere/solid Cylinder. Exact endpoint or
   * Fourier bounds allow boundary contact; loose bounds remain unresolved.
   * Hulls must be one-sided; zero signs are permitted on the boundary plane. */
  bool allow_boundary_contact = false;
  /** Strict separation of padded tile bounds from a native Plane on either side. */
  bool use_plane_bounds = true;
  size_t max_halfspace_visits = 1048576;
  /** Strict Sphere/Cylinder separation: interior corner convexity or a positive
   * tangent lower bound over the whole box. Outside corners alone prove nothing. */
  bool use_quadric_bounds = true;
  size_t max_quadric_visits = 1048576;
};
/** Whole-region membership for connected Plane/regular Sphere/Cylinder faces,
 * only after bounds or supported open-interior proofs exclude EVERY opposite
 * boundary face. Curved
 * bounds cover the surface image of a rectangle enclosing complete UV borders,
 * including its curved interior. Checked native maps must fit inside supplied
 * charts; preparation validates regularity and
 * connected outer-minus-holes material. The opposite face group must be closed.
 * Overlapping bounds are refined with a conservative rectangular surface cover;
 * every child must exclude the other boundary or be proven outside its own trim.
 * Native Plane equations can strictly exclude a padded box on either side, using
 * exact nonzero corner signs. Convex Sphere/Cylinder interiors can exclude a
 * whole padded box using strictly inside corner signs. Positive convex-quadratic
 * tangent lower bounds can exclude whole outside boxes. Neither permits contact.
 * Whole-rectangle trim queries exclude every border before using winding.
 * Depth exhaustion leaves Unresolved;
 * bound and trim visit budgets span the request; exhaustion returns no states.
 * Existing numerical map/bound/winding/ray assumptions apply; a point alone never proves uniform membership.
 * At most 4096 prepared faces and 1048576 candidate/opposite comparisons; failures
 * return no states. Optional affine chart halfspaces permit boundary-only plane
 * contact; general curved contact and published Boolean assembly remain pending. */
std::optional<std::vector<ClassifiedFaceRegion>> classify_separated_analytic_regions(
    const Model &source, std::span<const AnalyticFaceRegion> candidates,
    std::span<const AnalyticFaceRegion> opposite,
    BooleanOperand operand = BooleanOperand::First,
    AnalyticRegionClassificationOptions options = {}, std::string *error = nullptr);
/** Closed-input checks and supported boundary-contact proofs are always enabled. */
struct PlanarBooleanOptions {
  PlanarFaceGroupRegionOptions partition;
  PlanarRegionClassificationOptions classification;
};
/** Internal atomic planar Boolean for two nonempty, disjoint face-ID groups in
 * one immutable model. Always checks closed operand topology, discovers/splits
 * every planar pair, proves whole open-face membership (including supported
 * boundary contacts), selects faces and assembles/prunes closed native shells.
 * Returns an intentional empty model for an empty set-operation result. Other
 * source faces are omitted; callers combine/reindex separate objects upstream.
 * All stage budgets apply. Classification and partition distance policies must
 * match. Any unsupported cut, unresolved membership or closure failure publishes
 * no result. Valid embedded input solids are assumed; geometric self-intersection,
 * arbitrary coincidence, curved supports and editor dispatch remain separate. */
std::optional<NativeFaceAssembly> boolean_planar_face_groups(
    const Model &source, std::span<const Id> first, std::span<const Id> second,
    BooleanOperation operation, PlanarBooleanOptions options = {}, std::string *error = nullptr);
struct AnalyticGraphBooleanOptions {
  AnalyticOperandRegionOptions partition;
  /** Limits apply separately to each operand classification pass. Supported
   * open-interior contact proofs and closed operand checks are always enabled. */
  AnalyticRegionClassificationOptions classification;
  /** Native-cycle, exact Plane and canonical-map ownership proof work. */
  size_t max_shared_region_visits = 1048576;
};
/** Internal atomic Boolean from a supplied cross-operand intersection graph.
 * Reconstructs both complete closed operands, proves whole open-face membership
 * against EVERY opposing boundary, selects and assembles/prunes closed shells.
 * Retires replaced originals from candidate lists and all unselected model data
 * from output. Intentional empty results are supported. Matching distance
 * policies are required. Unsupported cuts/contact/membership, limits or failed
 * closure return no result. Valid embedded solids and native numerical contracts
 * apply. This does not discover missing surface branches, prove embedding or
 * resolve general curved contact. Caller supplies original regular charts/maps.
 * No editor dispatch or general Cylinder/Cylinder intersection is added. */
std::optional<NativeFaceAssembly> boolean_analytic_cut_graph(
    const IntersectionGraphResult &graph,std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,BooleanOperation operation,
    AnalyticGraphBooleanOptions options = {},std::string *error = nullptr);
struct AnalyticFaceGroupBooleanOptions {
  PlanarQuadricBatchOptions collection;
  AnalyticGraphBooleanOptions boolean;
};
/** Internal supported-family Boolean from complete face groups: automatic
 * cross-pair discovery followed by closed reconstruction, whole-region
 * classification, selection and assembly. Complete automatic pair coverage and
 * connected closed reconstruction establish membership uniformity; checked
 * interior witnesses then select its Inside/Outside value. Supplied graphs
 * cannot claim this guarantee through boolean_analytic_cut_graph. Complete
 * matching native planar outer/hole cycles, exact Plane incidence and canonical
 * maps can prove shared-region identity separately. Oriented shared boundaries
 * receive explicit ownership decisions; remaining regions still need resolved
 * Inside/Outside witnesses. Unmatched boundary/uncertain witnesses,
 * unsupported/unresolved pairs and failed closure return
 * no result. Stage restrictions and matching distance policies still apply.
 * No general curved/curved intersection, general NURBS or editor dispatch added. */
std::optional<NativeFaceAssembly> boolean_analytic_face_groups(
    const Model &source,std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,BooleanOperation operation,
    AnalyticFaceGroupBooleanOptions options = {},std::string *error = nullptr);
struct SeparatedAnalyticBooleanOptions {
  /** These limits apply separately to each operand's classification pass.
   * Boundary contact must remain disabled: shared-boundary ownership is not
   * established by this no-cut pipeline. */
  AnalyticRegionClassificationOptions classification;
};
/** Internal atomic Boolean for two nonempty closed analytic face groups whose
 * boundaries can be proved strictly separated. Groups have disjoint face IDs in
 * one immutable model; curved faces need their original regular charts/maps.
 * Classifies both complete operands, selects native faces, then assembles/prunes
 * closed shells. Empty intersection is intentional. Any unresolved membership,
 * invalid operand, unsupported geometry or failed assembly publishes no model.
 * No cuts, contact ownership, cavity embedding proof or editor dispatch added.
 * Valid embedded input solids and the existing native numerical contracts apply. */
std::optional<NativeFaceAssembly> boolean_separated_analytic_face_groups(
    const Model &source,std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,BooleanOperation operation,
    SeparatedAnalyticBooleanOptions options = {},std::string *error = nullptr);
struct FaceWitnessClassification {
  Id face = 0;
  PointClassification state = PointClassification::Uncertain;
};
/** Query every constructed face witness against a selected opposite body.
 * Requires an unaltered construction result with exactly one witness per new face.
 * Validates source/identities and cached analytic positions, prepares the opposite
 * body once and returns point states in pieces.faces order. Boundary/Uncertain
 * remain explicit. Unsupported opposite surfaces/trims or invalid data return no
 * partial results. This classifies POINTS: complete intersections and coincidence
 * handling are required before treating these states as whole-face membership.
 * No face selection, deletion, sewing or Boolean publication occurs here. */
std::optional<std::vector<FaceWitnessClassification>> classify_face_witnesses(
    const FaceRegionResult &pieces,
    const Model &opposite,
    const std::vector<Id> &opposite_faces,
    ClassificationTolerance tolerance = {},
    std::string *error = nullptr);
}  // namespace blender::solid
