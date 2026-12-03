/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_geometry.hh"
#include <span>

namespace blender::solid {
enum class BooleanOperation { Union, Subtract, Intersect };
enum class BooleanOperand { First, Second };
/** Whole-region membership supplied by a complete intersection/classification
 * stage. Kept distinct from PointClassification: a witness answer alone must
 * not be promoted to this type without proving uniform membership. */
enum class FaceRegionMembership { Inside, Outside, Boundary, Unresolved };
struct ClassifiedFaceRegion {
  Id face = 0;
  BooleanOperand operand = BooleanOperand::First;
  FaceRegionMembership membership = FaceRegionMembership::Unresolved;
};
struct BooleanFaceSelection {
  Model model;
  std::vector<Id> kept, discarded, reversed;
};
/** Select already partitioned/classified native faces by set-operation rules.
 * The caller must establish uniform whole-region membership, complete cuts and
 * original operand ownership. No classification or completeness is inferred here.
 * Union keeps outside faces, intersection keeps inside faces; subtraction keeps
 * first/outside and second/inside, reversing the latter's Face::orientation.
 * Boundary/coincident and unresolved regions fail atomically pending a separate
 * resolution policy. Candidates must be unique existing faces; only kept candidate
 * faces appear in the result. Native geometry, IDs, UV payloads and face metadata
 * are retained; absent logical patch anchors rebase to their lowest surviving face.
 * Unused geometry is retained too. Empty selection is intentional.
 * This intermediate selection does not sew, establish closure or publish a solid.
 * At most 131072 candidates; inputs remain immutable even on later failure. */
std::optional<BooleanFaceSelection> select_boolean_face_regions(
    const Model &source,
    std::span<const ClassifiedFaceRegion> regions,
    BooleanOperation operation,
    std::string *error = nullptr);


/** Empty is an intentional set-operation result. Unsuccessful results never contain a model.
 * NumericalUncertainty is used only by algorithms which identify that condition explicitly;
 * legacy helper failures are reported as Failed rather than guessed from error messages. */
enum class BooleanStatus {
  Success,
  Empty,
  Unsupported,
  InvalidInput,
  NumericalUncertainty,
  Failed
};
enum class BooleanPath {
  None,
  EmptyOperand,
  Planar,
  CurvedPlanar,
  PlanarRegions,
  AnalyticRegions,
  SMLib,
};
enum class BooleanStage {
  InputValidation,
  OperandValidation,
  Preparation,
  CurvedPlanarSolve,
  AnalyticSolve,
  PartitionClassification,
  Reconstruction,
  OutputValidation,
};
struct BooleanTiming {
  BooleanStage stage;
  double milliseconds;
};
struct BooleanDiagnostics {
  BooleanPath path = BooleanPath::None;
  size_t first_face_count = 0, second_face_count = 0, result_face_count = 0;
  /** At most one record per stage. Omitted stages were not entered, not measured as zero. */
  std::vector<BooleanTiming> timings;
  /** Common-frame verification/mapping work, separate from local solve stages. */
  size_t source_frame_steps = 0;
  double source_frame_milliseconds = 0;
};
struct BooleanFaceSource {
  Id face = 0;
  Id source = 0;
};
struct BooleanResult {
  BooleanStatus status = BooleanStatus::Failed;
  std::optional<Model> model;
  std::string message;
  BooleanDiagnostics diagnostics;
  /** Authored face for each retained region whose origin the solver tracked. */
  std::vector<BooleanFaceSource> face_sources;
  bool succeeded() const
  {
    return model.has_value() &&
           (status == BooleanStatus::Success || status == BooleanStatus::Empty);
  }
};
const char *boolean_status_name(BooleanStatus status);
const char *boolean_path_name(BooleanPath path);
const char *boolean_stage_name(BooleanStage stage);

/** Native operation contract. Inputs are immutable. Validate operand closure before solving and
 * validate all output boundaries before returning Success/Empty. This establishes topology and
 * representation checks; it is not a certificate of set membership for arbitrary geometry.
 * The planar fallback can retain separate boundaries for authored faces with surface attributes. */
BooleanResult boolean_bodies_result(const Model &source,
                                    std::span<const Id> first,
                                    std::span<const Id> second,
                                    BooleanOperation operation,
                                    bool preserve_source_faces = false);
/** Choose the backend at the operator boundary. Automatic may use a compiled
 * accelerator after native input checks and still requires native output checks. */
enum class BooleanBackend { Native, Automatic };
bool has_smlib_boolean();
BooleanResult boolean_bodies_result(const Model &source,
                                    std::span<const Id> first,
                                    std::span<const Id> second,
                                    BooleanOperation operation,
                                    bool preserve_source_faces,
                                    BooleanBackend backend);
/** Difference and Intersection against the same closed operands in that order.
 * The first result must succeed before the Intersection is attempted. Both
 * pieces receive the same validation as separate Boolean operations. */
std::array<BooleanResult, 2> split_closed_bodies_results(const Model &source,
                                                         std::span<const Id> first,
                                                         std::span<const Id> second,
                                                         bool preserve_source_faces = false);
std::array<BooleanResult, 2> split_closed_bodies_results(const Model &source,
                                                         std::span<const Id> first,
                                                         std::span<const Id> second,
                                                         bool preserve_source_faces,
                                                         BooleanBackend backend);
struct NativeFaceAssembly {
  Model model;
  /** Connected boundary components by shared edge identity; cavity ownership and
   * geometric embedding are not inferred from connectivity alone. */
  std::vector<std::vector<Id>> shells;
  /** Analytic partition ancestry, before mapping back from any prepared charts. */
  std::vector<BooleanFaceSource> face_sources;
};
/** Assemble selected native faces from one reconciled shared-ID source graph.
 * Preserves identities, curve parameters, UV payloads and support geometry. No
 * proximity weld, fitting, or reparameterization joins unrelated edges/vertices.
 * Closed mode requires paired opposite edge uses and one connected corner fan
 * at each vertex. Open mode permits manifold borders, retaining the same fan and
 * orientation checks. Vertex-only joins of separate shells are rejected.
 * Unused geometry is removed; logical face groups rebase if their anchor is absent.
 * Empty input yields empty native geometry. Source is immutable, failures atomic.
 * At most 131072 faces and 1048576 coedge occurrences. This checks topology only:
 * self-intersections, shell containment, coincidence, volume and set membership
 * need separate checks before publication. Legacy display/edit gates still apply. */
std::optional<NativeFaceAssembly> assemble_native_faces(
    const Model &source,
    std::span<const Id> faces,
    bool require_closed = true,
    std::string *error = nullptr);
enum class ShellVolumeSign { Positive, Negative, Unresolved };
struct NativeShellVolume {
  std::vector<Id> faces;
  double signed_volume = 0;
  /** Numerical allowance, NOT a formal interval certificate or geometry error bound. */
  double numerical_allowance = 0;
  ShellVolumeSign sign = ShellVolumeSign::Unresolved;
};
/** Measure signed volumes of topologically closed PLANAR native shells.
 * Uses native boundary integrals for Line/Conic/Cubic and degree-one B-spline
 * trims, including unequal positive spline weights and original descending trims.
 * Other surface/curve families fail explicitly without partial measurements.
 * Local reference points and long-double arithmetic reduce origin cancellation;
 * reported allowances include numerical scale and a source roundoff margin.
 * Values within the allowance or caller's absolute volume tolerance are Unresolved.
 * This is an estimate and orientation diagnostic, not an embedding, containment,
 * self-intersection, nonzero-volume or set-membership certificate. Negative shells
 * may bound cavities; ownership cannot be inferred from sign alone.
 * Empty selection returns empty measurements. No input is modified. */
std::optional<std::vector<NativeShellVolume>> measure_native_shell_volumes(
    const Model &source,
    std::span<const Id> faces,
    double volume_tolerance = 0,
    std::string *error = nullptr);
struct BooleanFaceSplit {
  Model model;
  std::vector<Id> negative, positive;
};
/** Assemble independently trimmed native faces with shared vertex/edge topology.
 * Tolerance is an explicit caller policy; zero requires identical positions.
 * Closed mode rejects missing, duplicate, or inconsistently oriented uses. */
std::optional<Model> boolean_sew_faces(std::span<const Model> pieces,
                                       double tolerance,
                                       bool require_closed = true,
                                       std::string *error = nullptr);
/** Create bounded analytic charts for full-wrap cylindrical walls. Shared cap
 * edges are split in the same topology transaction. Source stays immutable. */
std::optional<Model> boolean_partition_periodic_faces(const Model &source,
                                                      std::string *error = nullptr);
struct PeriodicFaceParent { Id face = 0,source = 0; };
struct PeriodicFacePartition {
  Model model;
  /** Every resulting face records its original source face, including untouched faces. */
  std::vector<PeriodicFaceParent> parents;
};
/** Same periodic chart transaction, with explicit ancestry for operand ownership. */
std::optional<PeriodicFacePartition> boolean_partition_periodic_face_charts(
    const Model &source, std::string *error = nullptr, bool split_cones = false);
/** Bridge legacy editable Line/Conic Plane/Cylinder bodies to the internal
 * trimmed analytic solver. Converts Conic extrusions and partitions full wraps
 * without changing spatial supports. Derived maps are transient; only a closed
 * result passing legacy editing/display validation is returned. Source remains
 * immutable; unsupported map construction/contact publishes no partial result. */
std::optional<NativeFaceAssembly> boolean_editor_analytic_bodies(
    const Model &source,std::span<const Id> first,std::span<const Id> second,
    BooleanOperation operation,std::string *error = nullptr);
std::optional<BooleanFaceSplit> boolean_split_face_by_plane(const Model &source,
                                                            Id face,
                                                            const Surface &plane,
                                                            std::string *error = nullptr);

/** Split a bounded planar face with native line/conic boundaries by a plane.
 * Produces trimmed faces sharing section edges; never fits or samples curves.
 * The returned model contains only these face pieces, not a closed solid. */
std::optional<BooleanFaceSplit> boolean_split_planar_face(const Model &source,
                                                          Id face,
                                                          const Surface &plane,
                                                          std::string *error = nullptr);
/** Intersect, split, classify and rebuild native boundaries. Inputs are complete closed
 * bodies identified by source faces. The source is immutable, including on failure. */
std::optional<Model> boolean_bodies(const Model &source,
                                    std::span<const Id> first,
                                    std::span<const Id> second,
                                    BooleanOperation operation,
                                    std::string *error = nullptr);
}  // namespace blender::solid
