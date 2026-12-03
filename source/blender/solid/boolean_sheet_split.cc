/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_sheet_split.hh"

#include "SOL_parameter_curves.hh"
#include "affine_source_internal.hh"
#include "analytic_operand_internal.hh"
#include "boolean_rounded_box.hh"
#include "regular_surface_cuts.hh"
#include "sheet_groups.hh"
#ifdef WITH_SOLID_SMLIB
#  include "boolean_smlib.hh"
#endif

#include <algorithm>
#include <iterator>
#include <limits>

namespace blender::solid {
namespace {

std::optional<SurfaceDomain> full_spline_chart(const Surface &support)
{
  const auto knots = spline_domain(*support.spline);
  return knots ? std::optional(SurfaceDomain{{(*knots)[0].min, (*knots)[1].min},
                                             {(*knots)[0].max, (*knots)[1].max}}) :
                 std::nullopt;
}

std::optional<SurfaceDomain> bounded_sheet_chart(const Model &model,
                                                 Face &face,
                                                 const IdIndex<Edge> &edges,
                                                 const IdIndex<Curve> &curves,
                                                 size_t &cylinder_visits,
                                                 size_t &fit_work)
{
  const Surface &support = *surface(model, face.surface);
  switch (support.kind) {
    case SurfaceKind::Plane:
      return {};
    case SurfaceKind::BSpline:
      if (const auto trim = detail::rectangular_native_trim_domain(model, face)) {
        return trim;
      }
      if (const auto chart = full_spline_chart(support)) {
        return chart;
      }
      break;
    case SurfaceKind::Cylinder:
      return detail::prepare_cylinder_trim_chart(model, face, cylinder_visits);
    case SurfaceKind::Cone:
    case SurfaceKind::Sphere: {
      std::string message;
      const auto complete_maps = support.kind == SurfaceKind::Cone ? complete_conical_trim_maps :
                                                                   complete_spherical_trim_maps;
      const auto domain = complete_maps(face, support, edges, curves, fit_work, &message);
      if (domain) {
        return domain;
      }
      throw std::runtime_error(message);
    }
    default:
      break;
  }
  throw std::runtime_error("The sheet split needs a bounded native surface chart");
}

using namespace detail;

struct SheetOperands {
  Model model;
  std::map<Id, Id> ancestry;
  std::vector<Id> target_ids, cutter_ids;
  std::vector<AnalyticFaceRegion> target, cutter;
};

std::optional<SheetOperands> prepare_sheet_operands(const Model &source,
                                                   std::span<const Id> target,
                                                   std::span<const Id> cutter,
                                                   std::string *error)
{
  std::vector<Id> selected(target.begin(), target.end());
  selected.insert(selected.end(), cutter.begin(), cutter.end());
  auto operands = assemble_native_faces(source, selected, false, error);
  if (!operands) {
    return {};
  }
  auto periodic = boolean_partition_periodic_face_charts(operands->model, error, true);
  if (!periodic) {
    return {};
  }
  SheetOperands result;
  result.model = std::move(periodic->model);
  const std::set<Id> original_target(target.begin(), target.end());
  std::set<Id> target_faces;
  for (const PeriodicFaceParent &parent : periodic->parents) {
    result.ancestry.emplace(parent.face, parent.source);
    if (original_target.contains(parent.source)) {
      result.target_ids.push_back(parent.face);
      target_faces.insert(parent.face);
    }
    else {
      result.cutter_ids.push_back(parent.face);
    }
  }
  const IdIndex<Edge> edges(result.model.edges);
  const IdIndex<Curve> curves(result.model.curves);
  size_t cylinder_visits = 0, fit_work = 1048576;
  for (Face &face : result.model.faces) {
    const auto domain = bounded_sheet_chart(result.model, face, edges, curves, cylinder_visits,
                                            fit_work);
    (target_faces.contains(face.id) ? result.target : result.cutter).push_back({face.id, domain});
  }
  return result;
}

enum class SheetOperation { Section, OpenSplit, CappedSplit };
enum class SheetSplitStage { Preparation, Discovery, Partition };

std::optional<AnalyticCutFaceRegions> partition_sheet_faces(const SheetOperands &operands,
                                                            SheetOperation operation,
                                                            std::string *error,
                                                            SheetSplitStage *stage = nullptr)
{
  if (stage) {
    *stage = SheetSplitStage::Discovery;
  }
  std::array<std::span<const AnalyticFaceRegion>, 2> groups{operands.target, operands.cutter};
  PlanarQuadricBatchOptions policy;
  bool used_parallel = false;
  if (operation == SheetOperation::Section) {
    const IdIndex<Face> faces(operands.model.faces);
    const IdIndex<Surface> surfaces(operands.model.surfaces);
    std::array<size_t, 2> spline_counts{};
    size_t trim_controls = 0;
    for (int side = 0; side < 2; ++side) {
      for (const AnalyticFaceRegion &region : groups[side]) {
        const Face &boundary = *faces.at(region.face);
        if (surfaces.at(boundary.surface)->kind == SurfaceKind::BSpline) {
          ++spline_counts[side];
          count_operand_spline_trim_controls(boundary, trim_controls);
        }
      }
    }
    scale_operand_pair_work(policy,
                            {groups[0].size(), groups[1].size()},
                            spline_counts,
                            trim_controls,
                            spline_counts[0] || spline_counts[1]);
    policy.used_parallel_spline_pairs = &used_parallel;
  }
  std::string discovery_error;
  const auto discover = [&]() {
    return build_analytic_operand_graph(
        operands.model, groups[0], groups[1], policy, &discovery_error);
  };
  auto graph = discover();
  std::array<std::vector<AnalyticFaceRegion>, 2> wider_groups;
  if (!graph) {
    bool widened = false;
    for (int side = 0; side < 2; ++side) {
      wider_groups[side].assign(groups[side].begin(), groups[side].end());
      for (AnalyticFaceRegion &region : wider_groups[side]) {
        const Surface &support = *surface(operands.model,
                                          face(operands.model, region.face)->surface);
        if (support.kind == SurfaceKind::BSpline) {
          const auto chart = full_spline_chart(support);
          if (chart && (region.domain->min != chart->min || region.domain->max != chart->max)) {
            region.domain = *chart;
            widened = true;
          }
        }
      }
    }
    if (widened) {
      // A section can reach an exact trim boundary where the finite chart
      // has no room to prove continuation. Retry on the original support
      // with the same authored trims and finite cutter.
      groups = {wider_groups[0], wider_groups[1]};
      graph = discover();
    }
  }
  if (!graph && std::ranges::all_of(groups, [&](const auto &group) {
        return std::ranges::any_of(group, [&](const AnalyticFaceRegion &region) {
          const Face *boundary = face(operands.model, region.face);
          return surface(operands.model, boundary->surface)->kind == SurfaceKind::BSpline;
        });
      }))
  {
    // A branch can run from one authored rim crossing to another. Search
    // the rims first to reserve work for certifying the complete branch.
    policy.discovery.prefer_trimmed_spline_contours = true;
    // Keep enough subdivisions for a continuous cut across two different
    // original spline parameterizations after isolating their rim crossings.
    policy.max_surface_box_visits = std::max(
        policy.max_surface_box_visits, 2 * PlanarQuadricBatchOptions{}.max_surface_box_visits);
    graph = discover();
  }
  if (!graph) {
    if (error) {
      *error = std::move(discovery_error);
    }
    return {};
  }
  if (stage) {
    *stage = SheetSplitStage::Partition;
  }
  const auto resolve = [&](const IntersectionGraphResult &cut_graph) {
    if (cut_graph.cuts.empty()) {
      throw std::runtime_error(operation == SheetOperation::Section ?
                                   "The surfaces have no bounded intersection curve" :
                                   "The cutter does not divide the target");
    }
    std::set<Id> incident;
    for (const IntersectionCut &cut : cut_graph.cuts) {
      for (const IntersectionFaceArc &use : cut.uses) {
        incident.insert(use.face);
      }
    }
    std::vector<IntersectionFaceRegionRequest> requests;
    for (int side = 0; side < 2; ++side) {
      const bool cutter = side == 1;
      FaceRegionOptions options;
      options.generate_witnesses = cutter && operation == SheetOperation::CappedSplit;
      const bool reconstruct = operation == SheetOperation::CappedSplit ||
                               (!cutter && operation == SheetOperation::OpenSplit);
      for (const AnalyticFaceRegion &region : groups[side]) {
        if (incident.contains(region.face)) {
          requests.push_back({region.face, region.domain, options, reconstruct});
        }
      }
    }
    return resolve_analytic_cut_faces(cut_graph, requests, {}, error);
  };
  auto result = resolve(*graph);
  if (!result && used_parallel) {
    /* Discovery already retries a failed graph. Allow serial proofs to repair
     * different enclosures if reconciliation fails during Section as well. */
    policy.used_parallel_spline_pairs = nullptr;
    if (auto serial_graph = discover()) {
      if (error) {
        error->clear();
      }
      return resolve(*serial_graph);
    }
  }
  return result;
}

std::optional<std::vector<SheetSplitPiece>> assemble_sheet_pieces(
    const Model &rebuilt,
    std::span<const BooleanFaceSource> pieces,
    SheetGroups &groups,
    const bool require_closed,
    std::string *error)
{
  std::map<size_t, std::vector<BooleanFaceSource>> components;
  for (size_t i = 0; i < pieces.size(); ++i) {
    components[groups.root(i)].push_back(pieces[i]);
  }
  if (components.size() < 2) {
    throw std::runtime_error("The cutter does not separate the target into independent pieces");
  }
  std::vector<SheetSplitPiece> result;
  for (auto &[root, faces] : components) {
    std::vector<Id> ids;
    for (const BooleanFaceSource &origin : faces) {
      ids.push_back(origin.face);
    }
    auto piece = assemble_native_faces(rebuilt, ids, require_closed, error);
    if (!piece) {
      return {};
    }
    if (piece->shells.size() != 1) {
      throw std::runtime_error("Sheet Split could not assemble an independent piece");
    }
    result.push_back({std::move(piece->model), std::move(faces)});
  }
  return result;
}

}  // namespace

std::optional<std::vector<SheetSplitPiece>> split_open_sheet(const Model &source,
                                                            std::span<const Id> target,
                                                            std::span<const Id> cutter,
                                                            std::string *error)
try {
  const ScopedParameterCurveProofs parameter_proofs;
  const auto target_sheet = assemble_native_faces(source, target, false, error);
  const auto cutter_sheet = assemble_native_faces(source, cutter, false, error);
  if (!target_sheet || target_sheet->shells.size() != 1 || !cutter_sheet ||
      cutter_sheet->shells.size() != 1)
  {
    throw std::runtime_error("Select two connected manifold surface components");
  }
  if (assemble_native_faces(source, target, true)) {
    throw std::runtime_error("Make an open sheet the target of Sheet Split");
  }
  const auto operands = prepare_sheet_operands(source, target, cutter, error);
  if (!operands) {
    return {};
  }
  const auto partition = partition_sheet_faces(*operands, SheetOperation::OpenSplit, error);
  if (!partition) {
    return {};
  }
  const Model &rebuilt = partition->regions.model;
  auto pieces = sheet_pieces(*partition, operands->target_ids);
  for (BooleanFaceSource &piece : pieces) {
    piece.source = operands->ancestry.at(piece.source);
  }
  const auto seams = sheet_seams(*partition);
  const auto edges = sheet_edge_uses(rebuilt, pieces);
  SheetGroups groups(pieces.size());
  groups.connect_away_from_seams(edges, seams);
  for (const Id seam : seams) {
    const auto found = edges.find(seam);
    if (found != edges.end() && found->second.size() == 2 &&
        groups.root(found->second[0].face) == groups.root(found->second[1].face))
    {
      throw std::runtime_error("The cutter leaves a slit in the sheet without separating it");
    }
  }
  return assemble_sheet_pieces(rebuilt, pieces, groups, false, error);
}
catch (const std::exception &failure) {
  if (error) {
    *error = failure.what();
  }
  return {};
}

std::optional<Model> section_surface_components(const Model &source,
                                                std::span<const Id> first,
                                                std::span<const Id> second,
                                                std::string *error)
{
  bool used_smlib;
  return section_surface_components(source, first, second, error, BooleanBackend::Native,
                                    used_smlib);
}

std::optional<Model> section_surface_components(const Model &source,
                                                std::span<const Id> first,
                                                std::span<const Id> second,
                                                std::string *error,
                                                [[maybe_unused]] BooleanBackend backend,
                                                bool &r_used_smlib)
try {
  r_used_smlib = false;
  const ScopedParameterCurveProofs parameter_proofs;
#ifdef WITH_SOLID_SMLIB
  if (backend == BooleanBackend::Automatic) {
    if (auto accelerated = detail::try_smlib_section(source, first, second)) {
      r_used_smlib = true;
      return accelerated;
    }
  }
#endif
  const auto a = assemble_native_faces(source, first, false, error);
  const auto b = assemble_native_faces(source, second, false, error);
  if (!a || a->shells.size() != 1 || !b || b->shells.size() != 1) {
    throw std::runtime_error("Select two connected manifold surface components");
  }
  if (auto rounded = detail::section_aligned_rounded_boxes(source, first, second)) {
    if (error) {
      error->clear();
    }
    return rounded;
  }
  const auto operands = prepare_sheet_operands(source, first, second, error);
  if (!operands) {
    return {};
  }
  const auto partition = partition_sheet_faces(*operands, SheetOperation::Section, error);
  if (!partition) {
    return {};
  }
  const Model &rebuilt = partition->regions.model;
  const IdIndex<Edge> edges(rebuilt.edges);
  const IdIndex<Vertex> vertices(rebuilt.vertices);
  const IdIndex<Curve> curves(rebuilt.curves);
  std::set<Id> retained_edges, retained_vertices, retained_curves;
  Model wire;
  wire.next_id = rebuilt.next_id;
  for (const auto &cut : partition->cuts) {
    const Edge &edge = *edges.at(cut.edge);
    if (!retained_edges.insert(edge.id).second) {
      continue;
    }
    wire.edges.push_back(edge);
    if (retained_curves.insert(edge.curve).second) {
      wire.curves.push_back(*curves.at(edge.curve));
    }
    for (const Id vertex : edge.vertices) {
      if (retained_vertices.insert(vertex).second) {
        wire.vertices.push_back(*vertices.at(vertex));
      }
    }
  }
  if (wire.edges.empty()) {
    throw std::runtime_error("The surfaces have no bounded intersection curve");
  }
  if (!validate_source(wire, error)) {
    return {};
  }
  return wire;
}
catch (const std::exception &failure) {
  if (error) {
    *error = failure.what();
  }
  return {};
}

static std::optional<std::vector<SheetSplitPiece>> split_body_with_sheet_in_frame(
    const Model &source,
    const std::span<const Id> target,
    const std::span<const Id> cutter,
    const std::optional<int> target_orientation,
    std::string *error,
    SheetSplitStage &stage)
try {
  if (target.empty() || cutter.empty()) {
    throw std::runtime_error("Select a closed target solid and an open cutter sheet");
  }
  if (!assemble_native_faces(source, target, true, error)) {
    return {};
  }
  if (const auto open = assemble_native_faces(source, cutter, false, error);
      !open || open->shells.size() != 1 || assemble_native_faces(source, cutter, true))
  {
    throw std::runtime_error("Select one connected open cutter sheet");
  }
  auto operands = prepare_sheet_operands(source, target, cutter, error);
  if (!operands) {
    return {};
  }
  Model &prepared = operands->model;
  const auto &target_ids = operands->target_ids;
  const auto &cutter_ids = operands->cutter_ids;
  const auto &ancestry = operands->ancestry;
  const auto orientation = target_orientation ? target_orientation :
                                                classify_shell_orientation(prepared, target_ids);
  if (orientation == -1) {
    const std::set<Id> target_faces(target_ids.begin(), target_ids.end());
    for (Face &face : prepared.faces) {
      if (target_faces.contains(face.id)) {
        face.orientation = -face.orientation;
      }
    }
  }
  auto partition = partition_sheet_faces(*operands, SheetOperation::CappedSplit, error, &stage);
  if (!partition) {
    return {};
  }
  Model &rebuilt = partition->regions.model;
  auto pieces = sheet_pieces(*partition, target_ids);
  for (BooleanFaceSource &piece : pieces) {
    piece.source = ancestry.at(piece.source);
  }
  const auto cutter_pieces = sheet_pieces(*partition, cutter_ids);
  const auto seams = sheet_seams(*partition);
  const auto target_edges = sheet_edge_uses(rebuilt, pieces);
  const auto cutter_edges = sheet_edge_uses(rebuilt, cutter_pieces);
  SheetGroups cutter_groups(cutter_pieces.size());
  cutter_groups.connect_away_from_seams(cutter_edges, seams);

  // A cap can touch the original cutter border only where that border is
  // itself on the cut. This keeps the result bounded by the authored sheet.
  std::vector<bool> touches_section(cutter_pieces.size()), has_open_border(cutter_pieces.size());
  for (const auto &[edge, uses] : cutter_edges) {
    for (const SheetFaceUse &use : uses) {
      const size_t group = cutter_groups.root(use.face);
      if (seams.contains(edge)) {
        touches_section[group] = true;
      }
      else if (uses.size() != 2) {
        has_open_border[group] = true;
      }
    }
  }
  std::map<Id, Vec3> witnesses;
  for (const auto &witness : partition->regions.witnesses) {
    witnesses.emplace(witness.face, witness.position);
  }
  std::vector<Vec3> points;
  std::vector<size_t> point_groups;
  for (size_t i = 0; i < cutter_pieces.size(); ++i) {
    const size_t group = cutter_groups.root(i);
    if (touches_section[group] && !has_open_border[group]) {
      const auto witness = witnesses.find(cutter_pieces[i].face);
      if (witness != witnesses.end()) {
        points.push_back(witness->second);
        point_groups.push_back(group);
      }
    }
  }
  if (points.empty()) {
    throw std::runtime_error("The cutter sheet does not cover a complete section of the solid");
  }
  const auto membership = classify_body_points(
      prepared, target_ids, points, {}, error);
  if (!membership) {
    return {};
  }
  std::vector<std::optional<PointClassification>> cap_states(cutter_pieces.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const auto state = (*membership)[i];
    auto &group = cap_states[point_groups[i]];
    if ((state != PointClassification::Inside &&
         state != PointClassification::Outside) ||
        (group && *group != state))
    {
      throw std::runtime_error("Could not verify which parts of the sheet cap the solid");
    }
    group = state;
  }
  std::vector<std::optional<std::array<size_t, 2>>> cap_copies(cutter_pieces.size());
  std::vector<Face> copies;
  const IdIndex<Face> indexed_faces(rebuilt.faces);
  for (size_t i = 0; i < cutter_pieces.size(); ++i) {
    if (cap_states[cutter_groups.root(i)] != PointClassification::Inside) {
      continue;
    }
    const auto &origin = cutter_pieces[i];
    Face cap = *indexed_faces.at(origin.face);
    cap_copies[i] = std::array{pieces.size(), pieces.size() + 1};
    for (int side = 0; side < 2; ++side) {
      if (rebuilt.next_id == std::numeric_limits<Id>::max()) {
        throw std::runtime_error("Solid Split exhausted its face identities");
      }
      cap.id = rebuilt.next_id++;
      pieces.push_back({cap.id, ancestry.at(origin.source)});
      copies.push_back(cap);
      cap.orientation = -cap.orientation;
    }
  }
  rebuilt.faces.insert(rebuilt.faces.end(),
                       std::make_move_iterator(copies.begin()),
                       std::make_move_iterator(copies.end()));
  SheetGroups groups(pieces.size());
  groups.connect_away_from_seams(target_edges, seams);
  for (const auto &[edge, uses] : cutter_edges) {
    if (!seams.contains(edge) && uses.size() == 2 &&
        cap_copies[uses[0].face] && cap_copies[uses[1].face])
    {
      for (int side = 0; side < 2; ++side) {
        groups.join((*cap_copies[uses[0].face])[side], (*cap_copies[uses[1].face])[side]);
      }
    }
  }
  for (const Id seam : seams) {
    const auto solid_uses = target_edges.find(seam), sheet_uses = cutter_edges.find(seam);
    if (solid_uses == target_edges.end() || solid_uses->second.size() != 2 ||
        sheet_uses == cutter_edges.end())
    {
      throw std::runtime_error("The section does not divide the solid boundary");
    }
    const SheetFaceUse *cap = nullptr;
    for (const SheetFaceUse &use : sheet_uses->second) {
      if (cap_copies[use.face]) {
        if (cap) {
          throw std::runtime_error("A section edge has more than one interior cap");
        }
        cap = &use;
      }
    }
    const auto &uses = solid_uses->second;
    if (!cap || uses[0].sense == uses[1].sense) {
      throw std::runtime_error("The cutter sheet does not cover a complete section of the solid");
    }
    for (const SheetFaceUse &use : uses) {
      const int side = use.sense == cap->sense ? 1 : 0;
      groups.join(use.face, (*cap_copies[cap->face])[side]);
    }
  }
  for (const auto &cap : cap_copies) {
    if (cap && groups.root((*cap)[0]) == groups.root((*cap)[1])) {
      throw std::runtime_error("The sheet cuts the solid without separating it into pieces");
    }
  }
  return assemble_sheet_pieces(rebuilt, pieces, groups, true, error);
}
catch (const std::exception &failure) {
  if (error) {
    *error = failure.what();
  }
  return {};
}

std::optional<std::vector<SheetSplitPiece>> split_body_with_sheet(
    const Model &source,
    std::span<const Id> target,
    std::span<const Id> cutter,
    std::optional<int> target_orientation,
    std::string *error)
try {
  const detail::ScopedParameterCurveProofs parameter_proofs;
  SheetSplitStage centered_stage = SheetSplitStage::Preparation;
  SheetSplitStage world_stage = SheetSplitStage::Preparation;
  std::string centered_error;
  const auto split_centered = [&]() -> std::optional<std::vector<SheetSplitPiece>> {
    const auto frame = detail::center_spline_sheet_operands(source, target, cutter);
    if (!frame) {
      return {};
    }
    auto pieces = split_body_with_sheet_in_frame(
        frame->model, target, cutter, target_orientation, &centered_error, centered_stage);
    if (!pieces) {
      return {};
    }
    for (SheetSplitPiece &piece : *pieces) {
      auto projected = apply_affine_source(piece.model, frame->transforms, &centered_error);
      if (!projected) {
        return {};
      }
      std::vector<Id> ids;
      ids.reserve(projected->faces.size());
      for (const Face &face : projected->faces) {
        ids.push_back(face.id);
      }
      if (!assemble_native_faces(*projected, ids, true, &centered_error)) {
        return {};
      }
      piece.model = std::move(*projected);
    }
    if (error) {
      error->clear();
    }
    return pieces;
  };

  const Face *sheet = cutter.size() == 1 ? face(source, cutter.front()) : nullptr;
  const Surface *support = sheet ? surface(source, sheet->surface) : nullptr;
  const bool planar_sheet = support && support->kind == SurfaceKind::Plane;
  if (planar_sheet) {
    // Distant coordinates can exhaust section discovery before reaching a
    // viable chart. An exact common translation keeps the finite sheet.
    if (auto pieces = split_centered()) {
      return pieces;
    }
  }
  auto pieces = split_body_with_sheet_in_frame(
      source, target, cutter, target_orientation, error, world_stage);
  if (pieces) {
    return pieces;
  }
  if (!planar_sheet) {
    if (auto centered = split_centered()) {
      return centered;
    }
  }
  // Once a frame has proved the complete intersection graph, its partition
  // can explain a geometric failure that the other frame never reached.
  if (error && centered_stage > world_stage && !centered_error.empty()) {
    *error = std::move(centered_error);
  }
  return {};
}
catch (const std::exception &failure) {
  if (error && error->empty()) {
    *error = failure.what();
  }
  return {};
}

}  // namespace blender::solid
