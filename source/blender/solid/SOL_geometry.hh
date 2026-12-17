/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <memory>
#include <string>
#include <vector>
#include <span>

/* Independent analytic solid kernel. This interface has no dependency on Blender's curve,
 * surface, mesh, edit-data or evaluation implementations. Host adapters own those concerns. */
namespace blender::solid {

using Id = uint64_t;

struct Vec3 {
  double x = 0, y = 0, z = 0;
  double &operator[](int i)
  {
    assert(i >= 0 && i < 3);
    return i == 0 ? x : i == 1 ? y : z;
  }
  double operator[](int i) const
  {
    assert(i >= 0 && i < 3);
    return i == 0 ? x : i == 1 ? y : z;
  }
  friend bool operator==(const Vec3 &, const Vec3 &) = default;
};
Vec3 operator+(Vec3 a, Vec3 b);
Vec3 operator-(Vec3 a, Vec3 b);
Vec3 operator*(Vec3 a, double b);
Vec3 operator/(Vec3 a, double b);
double dot(Vec3 a, Vec3 b);
Vec3 cross(Vec3 a, Vec3 b);
double length(Vec3 a);

struct RationalBSplineCurve;
struct RationalBSplineSurface;
enum class CurveKind : uint8_t { Line, Conic, Cubic, RationalQuadratic, BSpline };

/** Line: origin + u*t. Conic: origin + u*cos(t) + v*sin(t).
 * Independent axes retain exact ellipse/shear geometry under affine object transforms.
 * Circle and ellipse are analytic entities, with no control net, knots, weights or fitting. */
struct Curve {
  Id id = 0;
  CurveKind kind = CurveKind::Line;
  Vec3 origin, u, v;
  /** Cubic: origin + u*t + v*t*t + w*t*t*t.
   * RationalQuadratic: origin/u/v are three points and w holds their weights. */
  Vec3 w;
  /** Immutable native spline payload. Only BSpline uses this field. Copies share
   * immutable geometry; edits allocate a new payload. Other kinds retain their exact data. */
  std::shared_ptr<const RationalBSplineCurve> spline = nullptr;
  friend bool operator==(const Curve &, const Curve &) = default;
};

struct Vertex {
  Id id = 0;
  Vec3 position;
};

struct Edge {
  Id id = 0, curve = 0;
  std::array<Id, 2> vertices{};
  double start = 0, end = 1;
};

struct Coedge {
  Id edge = 0;
  bool reversed = false;
  /** Optional face-space curve, using the SAME parameter as the 3D edge curve.
   * Geometry lies in (u,v,0); reversal changes traversal, not the parameter mapping.
   * Separate seam occurrences can carry different UV curves for the same edge. */
  std::shared_ptr<const Curve> parameter_curve = nullptr;
  double parameter_tolerance = 1e-9;
};

enum class SurfaceKind : uint8_t { Plane, Extrusion, Sphere, Cylinder, Blend, Ruled, Cone, BSpline };

/** Plane: origin + u*s + v*t. Extrusion: curve(start + (end-start)*s) + u*t.
 * Cone: apex at origin, linearly ruled to an elliptic carrier curve.
 * A face on it can have an elliptic or rational quadratic rim. A second
 * rim can bound the other side in place of the apex. */
struct Surface {
  Id id = 0;
  SurfaceKind kind = SurfaceKind::Plane;
  Vec3 origin, u, v;
  Id curve = 0;
  double start = 0, end = 1;
  /** Sphere: x*x+y*y+z*z=1. Cylinder: x*x+y*y=1.
   * Both use the affine frame origin + u*x + v*y + w*z. */
  Vec3 w;
  /** Analytic conic/Hermite corner: conic(theta) +
   * (cos(theta) - blend_cot*sin(theta))*polynomial(v). */
  std::array<Vec3, 4> blend{};
  double blend_cot = 0, blend_v_start = 0, blend_v_end = 1;
  /** Ruled surface between curve and other_curve; start/end trim the profile parameter. */
  Id other_curve = 0;
  bool reverse_first = false, reverse_second = false;
  /** Immutable tensor-product support. Only BSpline uses this field. */
  std::shared_ptr<const RationalBSplineSurface> spline = nullptr;
  friend bool operator==(const Surface &, const Surface &) = default;
};

struct Face {
  Id id = 0, surface = 0;
  std::vector<Coedge> outer;
  std::vector<std::vector<Coedge>> holes;
  int orientation = 1;
  /** First physical face of one logical surface patch; zero means this face alone. */
  Id group = 0;
};

struct AffineSource;
struct Model {
  Id next_id = 1;
  std::vector<Vertex> vertices;
  std::vector<Curve> curves;
  std::vector<Edge> edges;
  std::vector<Surface> surfaces;
  std::vector<Face> faces;
  /** Optional verified common transform reference; stale records are ignored. */
  std::shared_ptr<const AffineSource> affine_source = nullptr;
};

struct Selection {
  std::vector<Id> vertices, edges, faces;
  int mode = 1;
  Id active = 0;
};

Selection normalize_selection(const Model &model, Selection selection);

/** Retain a verified common frame after appending only vertices/curves/edges.
 * Existing records must be unchanged and exact pullbacks must replay the full
 * result. Failure clears optional history, leaving current geometry unchanged. */
bool preserve_append_source(const Model &before, Model &after);

Vec3 evaluate(const Curve &curve, double parameter);
Vec3 tangent(const Curve &curve, double parameter);
Vec3 evaluate_blend(const Surface &surface, double theta, double v);
Vec3 blend_theta_tangent(const Surface &surface, double theta, double v);
Vec3 blend_v_direction(const Surface &surface, double v);
Vec3 evaluate_cone(const Surface &surface, const Curve &base, double theta, double v);
Vec3 cone_normal(const Surface &surface, const Curve &base, double theta);
Vec3 evaluate_ruled(
    const Surface &surface, const Curve &first, const Curve &last, double u, double v);
Vec3 ruled_normal(
    const Surface &surface, const Curve &first, const Curve &last, double u, double v);
const Vertex *vertex(const Model &model, Id id);
const Curve *curve(const Model &model, Id id);
const Edge *edge(const Model &model, Id id);
const Surface *surface(const Model &model, Id id);
const Face *face(const Model &model, Id id);

std::optional<Curve> line(Vec3 start, Vec3 end, std::string *error = nullptr);
std::optional<Curve> circle(Vec3 center, Vec3 start, Vec3 normal, std::string *error = nullptr);
std::optional<Curve> circle_through(Vec3 a, Vec3 through, Vec3 b, std::string *error = nullptr);
std::optional<Curve> ellipse(Vec3 center, Vec3 u, Vec3 v, std::string *error = nullptr);
/** Validate and snapshot a general native rational B-spline curve. */
std::optional<Curve> bspline_curve(const RationalBSplineCurve &spline,
                                  std::string *error = nullptr);
/** Validate and snapshot a native rational B-spline surface in its knot domain. */
std::optional<Surface> bspline_surface(const RationalBSplineSurface &spline,
                                      std::string *error = nullptr);

/** Append an analytic interval, sharing explicitly supplied endpoint identities. Zero means
 * allocate a new endpoint. A closed interval may reuse its own first endpoint. */
bool append_curve(Model &model,
                  Curve curve,
                  double start,
                  double end,
                  Id start_vertex,
                  Id end_vertex,
                  bool closed,
                  Selection *result,
                  std::string *error = nullptr);

struct Profile {
  Model model;
  Id face = 0;
  Vec3 normal;
  bool attached = false;
};
/** Boundary capping is for Fill. Extrusion must leave open rims as element selections so
 * they extend as surfaces rather than becoming temporary closed-solid profiles. */
std::optional<Profile> prepare_profile(const Model &source,
                                       const Selection &selection,
                                       std::string *error = nullptr,
                                       bool allow_boundary_cap = false);

struct Affine {
  std::array<Vec3, 3> columns{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  Vec3 translation;
};

struct EditedFaceSource {
  Id face, source;
  /** A copied or moved face uses this map to recover its original coordinates. A generated
   * face with no correspondence can still inherit the source face's material. */
  std::optional<Affine> placement = std::nullopt;
};

struct EditResult {
  Model model;
  Selection selection;
  std::vector<EditedFaceSource> face_sources = {};
};
class ValidatedModel;
std::optional<EditResult> extrude(const Profile &profile,
                                  double distance,
                                  std::string *error = nullptr);
/** Sweep selected source vertices into edges, or selected source edges into analytic sheets. */
std::optional<EditResult> extrude_elements(const Model &model,
                                           Selection selection,
                                           Vec3 offset,
                                           std::string *error = nullptr,
                                           const ValidatedModel *validation = nullptr);
/** Batch the remaining steps of a translated planar cap on a closed body.
 * Returns no value when the caller should use ordinary per-step extrusion. */
std::optional<EditResult> repeat_planar_cap(const Model &model,
                                             Selection selection,
                                             Vec3 offset,
                                             int steps);
enum class MergeMode { Center, First, Last, Cursor, Distance, Collapse };
using DuplicateIds = std::vector<std::pair<Id, Id>>;
/** Copy selected topology with independent identities and shared supports within the copy. */
std::optional<EditResult> duplicate_elements(const Model &model,
                                             Selection selection,
                                             std::string *error = nullptr,
                                             const ValidatedModel *validation = nullptr);
/** Also return the original and copied identities for display reuse. */
std::optional<EditResult> duplicate_elements(const Model &model,
                                             Selection selection,
                                             std::string *error,
                                             const ValidatedModel *validation,
                                             DuplicateIds *r_ids);
std::optional<EditResult> merge_vertices(const Model &model,
                                         Selection selection,
                                         MergeMode mode,
                                         Vec3 cursor = {},
                                         double threshold = 1e-4,
                                         std::string *error = nullptr);
/** Exact planar bevel by half-space construction, including multi-edge corner intersections. */
enum class BevelCornerStyle { Sharp, Patch };
/** Source-face layout used for rounded three-face corner patches. */
enum class CornerTopology { Quads, Triangles };
/** Safe spatial radius around a selected convex planar hole rim with perpendicular walls.
 * The input must describe the closed shell around the opening. */
std::optional<double> planar_hole_bevel_clearance(const Model &model,
                                                  std::span<const Id> edges);
/** Fillet selected edges, faces, or selected corners with one to 32 subdivisions.
 * Wire corners bounded by two straight edges produce exact circular arcs. Vertex-only fillets
 * on closed bodies currently support corners bounded by three planar faces. */
std::optional<EditResult> fillet(const Model &model,
                                 Selection selection,
                                 double width,
                                 int subdivisions,
                                 std::string *error = nullptr,
                                 bool vertices_only = false,
                                 std::string *warning = nullptr,
                                 CornerTopology corner_topology = CornerTopology::Quads);
std::optional<EditResult> chamfer(const Model &model,
                                  Selection selection,
                                  double width,
                                  bool vertices_only = false,
                                  std::string *error = nullptr,
                                  BevelCornerStyle corner_style = BevelCornerStyle::Sharp);
/** Disconnect selected elements in place, copying only shared boundary topology. */
std::optional<EditResult> split_elements(const Model &model,
                                         Selection selection,
                                         std::string *error = nullptr);
/** Remove selected partitions on common supports from an editable candidate. */
void dissolve_partitions(Model &model, Selection &selection, bool all, bool curves);
enum class DeleteMode { Vertices, Edges, Faces, OnlyFaces };
std::optional<EditResult> delete_elements(const Model &model,
                                          Selection selection,
                                          DeleteMode mode,
                                          std::string *error = nullptr);
/** Rebuild exact planes for straight boundaries after component edits; split warped polygons. */
bool refit_linear_faces(Model &model, std::string *error = nullptr);
bool validate(const Model &model, std::string *error = nullptr);
/** Storage/general-pipeline validation. Legacy editing algorithms use validate(), which
 * explicitly rejects not-yet-integrated spline geometry instead of interpreting it as conics. */
bool validate_source(const Model &model, std::string *error = nullptr);
bool validate_body(const Model &model, Id seed_face, std::string *error = nullptr);
bool validate_source_body(const Model &model, Id seed_face, std::string *error = nullptr);

namespace detail {

/** Reuse a successful source validation for nested read-only queries on this thread.
 * The source must stay immutable until the scope ends. */
class ScopedSourceValidation {
 public:
  explicit ScopedSourceValidation(const Model &source, std::string *error = nullptr);
  explicit ScopedSourceValidation(const ValidatedModel &source);
  /** Validate this exact model and capture spline trim bounds for its immutable snapshot. */
  ScopedSourceValidation(const Model &source, std::vector<double> &bounds, std::string *error);
  /** Share the proof with a worker that only reads the same source during its lifetime. */
  ScopedSourceValidation(const Model &source, const ScopedSourceValidation &verified);
  ~ScopedSourceValidation();
  ScopedSourceValidation(const ScopedSourceValidation &) = delete;
  ScopedSourceValidation &operator=(const ScopedSourceValidation &) = delete;
  bool valid() const { return source_ != nullptr; }

 private:
  const Model *previous_;
  const Model *source_;
};

}  // namespace detail

/** Validation certificate for an immutable source snapshot. The owner must not retain
 * mutable aliases. A certificate cannot be reused for another model pointer. */
class ValidatedModel {
  std::shared_ptr<const Model> model_;
  std::shared_ptr<const std::vector<double>> spline_bounds_;
  bool validate_append_impl(const Model &model,
                            std::string *error,
                            std::vector<double> *spline_bounds) const;
  explicit ValidatedModel(std::shared_ptr<const Model> model) : model_(std::move(model)) {}
  static ValidatedModel from_validated_extrusion(
      std::shared_ptr<const Model> model,
      std::shared_ptr<const std::vector<double>> spline_bounds = {})
  {
    assert(model);
    ValidatedModel validated(std::move(model));
    validated.spline_bounds_ = std::move(spline_bounds);
    return validated;
  }
  friend class PreparedExtrusion;
  friend class PreparedFaceRegionExtrusion;
 public:
  static std::optional<ValidatedModel> create(std::shared_ptr<const Model> model,
                                             std::string *error = nullptr);
  /** Decode a storage payload and retain the certificate made by its source checks. */
  static std::optional<ValidatedModel> decode(const uint8_t *data,
                                             size_t size,
                                             Selection &r_selection,
                                             std::string *error = nullptr);
  /** Recheck appended records after verifying that the original records are unchanged. */
  static std::optional<ValidatedModel> create_appended(std::shared_ptr<const Model> model,
                                                      const ValidatedModel &source,
                                                      std::string *error = nullptr);
  bool validate_append(const Model &model, std::string *error = nullptr) const;
  const Model &model() const { return *model_; }
  const std::shared_ptr<const Model> &shared_model() const { return model_; }
  std::span<const double> spline_trim_bounds() const
  {
    return spline_bounds_ ? std::span<const double>(*spline_bounds_) : std::span<const double>{};
  }
  /** Commit a checked spline edit directly into immutable storage. Retain the trim
   * bounds produced while validating the result for the next edit. */
  std::optional<ValidatedModel> transform_spline_components(Selection &selection,
                                                             const Affine &matrix,
                                                             std::string *error) const;
  bool matches(const std::shared_ptr<const Model> &model) const { return model == model_; }
};

/** An authored native model and its common, ordered affine transforms. Recovery
 * requires a bounded replay matching every current coefficient, ID and trim. */
struct AffineSourceFrame {
  Model model;
  std::vector<Affine> transforms;
};
std::optional<AffineSourceFrame> recover_affine_source(const Model &model);
std::optional<Model> apply_affine_source(const Model &local,std::span<const Affine> transforms,
                                        std::string *error = nullptr);
/** Exact affine component edits. Straight boundaries refit planes and split warped polygons;
 * partial conic and curved-surface deformation needs an explicit construction rule. */
std::optional<EditResult> transform_selected(const Model &model,
                                             Selection selection,
                                             const Affine &transform,
                                             std::string *error = nullptr);
std::optional<EditResult> transform_validated_spline_components(
    const ValidatedModel &source, Selection selection, const Affine &matrix, std::string *error);
std::optional<EditResult> translate_validated_spline_components(
    const ValidatedModel &source, Selection selection, Vec3 translation, std::string *error);

/** Recognize a translated cap joined to fixed boundaries by extrusion walls. */
std::optional<std::vector<Id>> extrusion_cap_wall_surfaces(const Model &model,
                                                         const Selection &selection);

struct DisplayMesh {
  bool has_analytic_normals = true;
  std::vector<Vec3> positions;
  std::vector<std::array<int, 2>> edges;
  std::vector<std::vector<int>> polygons;
  std::vector<Id> vertex_source, edge_source, face_source;
  /** Physical face, before aliasing patches for selection through a shared logical ID. */
  std::vector<Id> face_patch;
  std::vector<std::vector<Vec3>> corner_normals;
  /** Original surface parameters, indexed by display polygon and corner. Empty polygons
   * have no chart coordinates. Shared seam vertices may have distinct per-face parameters. */
  std::vector<std::vector<std::array<double, 2>>> corner_parameters;
};
/** Update cached cap samples and exact wall normals after a cap translation. */
std::optional<DisplayMesh> translated_cap_samples(const Model &source,
                                                  const Selection &selection,
                                                  const Model &result,
                                                  const DisplayMesh &samples,
                                                  Vec3 translation,
                                                  std::string *error = nullptr);
/** Extrude connected caps along angle-weighted vertex normals without splitting shared vertices. */
std::optional<EditResult> extrude_region_normals(const Model &model,
                                                Selection selection,
                                                double distance,
                                                bool even_offset,
                                                std::string *error = nullptr);
/** Extrude each selected analytic face separately, using one offset per selected face. */
std::optional<EditResult> extrude_individual_normals(const Model &model,
                                                    Selection selection,
                                                    double distance,
                                                    std::string *error = nullptr);
std::optional<EditResult> extrude_faces_individually(const Model &model,
                                                     Selection selection,
                                                     const std::vector<Vec3> &offsets,
                                                     std::string *error = nullptr);
/** Extrude a face region and dissolve new side seams against coplanar neighboring faces. */
std::optional<EditResult> extrude_manifold(const Model &model,
                                           Selection selection,
                                           Vec3 offset,
                                           std::string *error = nullptr);
/** Derived display only: planar faces have boundary polygons, conic walls have strips and
 * corner blends have sampled patches. Display samples never become source geometry. */
std::optional<DisplayMesh> tessellate(const Model &model,
                                      int circle_segments = 64,
                                      std::string *error = nullptr,
                                      bool calculate_normals = true);

/** Tessellate an already checked immutable snapshot without repeating validation. */
std::optional<DisplayMesh> tessellate(const ValidatedModel &model,
                                      int circle_segments = 64,
                                      std::string *error = nullptr,
                                      bool calculate_normals = true);

struct SplineDisplayCache;
/** A custom target can refine the segment count in up to five passes. */
struct BudgetDisplayCache {
  static constexpr int max_passes = 5;
  std::array<std::shared_ptr<const SplineDisplayCache>, max_passes> passes;
  struct Measurement {
    int segments = 0;
    int triangles = 0;
  };
  std::array<Measurement, max_passes> measurements{};
  int chosen = -1;
};
std::shared_ptr<const DisplayMesh> tessellate_budget_preview(
    const ValidatedModel &model, int percent, int target, bool adaptive,
    bool calculate_normals, int reference_triangles, BudgetDisplayCache &cache);

/** Replay the density search for a verified append of straight wires or planar walls. */
std::optional<DisplayMesh> append_budget_preview(const Model &source,
                                                 const ValidatedModel &appended,
                                                 const DisplayMesh &samples,
                                                 int target,
                                                 int &reference,
                                                 BudgetDisplayCache &cache,
                                                 const DisplayMesh *full_display = nullptr);

/** Single-pass sampling relative to the default display density. */
std::optional<DisplayMesh> tessellate_detail(const ValidatedModel &model,
                                             int percent,
                                             bool calculate_normals);

/** Display-only target. Topology and shared trim requirements take precedence. */
std::optional<DisplayMesh> tessellate_budget(const ValidatedModel &model,
                                             int target,
                                             bool adaptive,
                                             bool calculate_normals,
                                             int reference_triangles);
/** Reuse spline face samples across successive previews with identical chart boundaries. */
std::shared_ptr<const DisplayMesh> tessellate_preview(
    const ValidatedModel &model,
    std::shared_ptr<const SplineDisplayCache> &cache,
    std::string *error = nullptr,
    bool calculate_normals = true);

/** Extend matching 64-segment samples after a certified append edit. */
std::optional<DisplayMesh> tessellate_appended(const Model &source,
                                               const Model &appended,
                                               const DisplayMesh &samples);

/** Append display samples for exact copies of complete connected pieces. */
std::optional<DisplayMesh> copy_display_components(const Model &source,
                                                    const DisplayMesh &display,
                                                    const DuplicateIds &ids);

/** Versioned, bounded, endian-independent source storage. Display data is never serialized. */
std::vector<uint8_t> encode(const Model &model, const Selection &selection);
std::optional<EditResult> decode(const uint8_t *data, size_t size, std::string *error = nullptr);

}  // namespace blender::solid
