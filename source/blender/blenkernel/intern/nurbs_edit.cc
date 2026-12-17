/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <cstring>
#include <limits>

#include "BLI_listbase.h"

#include "BKE_curve.hh"
#include "BKE_nurbs_edit.hh"
#include "BKE_nurbs_legacy_edit.hh"
#include "BKE_nurbs_mesh.hh"
#include "BKE_nurbs_topology.hh"

namespace blender::bke::nurbs {

namespace detail {
struct EditStateStorage {
  MEM_CXX_CLASS_ALLOC_FUNCS("NURBS Edit State");

  std::shared_ptr<const NurbsGeometry> geometry;
  SelectionState selection;
  uint64_t revision;

  EditStateStorage(EditSnapshot snapshot, const uint64_t revision)
      : geometry(std::move(snapshot.geometry)),
        selection(std::move(snapshot.selection)),
        revision(revision)
  {
  }
  EditStateStorage(std::shared_ptr<const NurbsGeometry> geometry,
                   SelectionState selection,
                   const uint64_t revision)
      : geometry(std::move(geometry)), selection(std::move(selection)), revision(revision)
  {
  }
};
}  // namespace detail

/* Validated geometry has unique IDs. Checking a selection only needs membership,
 * never the vertex-to-edge and edge-to-face adjacency tables. */
static bool selection_on_valid_geometry(const NurbsGeometry &geometry,
                                        const SelectionState &selection,
                                        std::string *r_error)
{
  const auto present = [](const auto &elements, const auto &selected) {
    int64_t remaining = selected.size();
    if (remaining == 0) {
      return true;
    }
    for (const auto &element : elements) {
      if (selected.contains(element.id) && --remaining == 0) {
        return true;
      }
    }
    return false;
  };
  const bool vertices = present(geometry.vertices, selection.vertices);
  const bool edges = present(geometry.edges, selection.edges);
  const bool faces = present(geometry.faces, selection.faces);
  return control_point_selection_validate(geometry, selection, r_error) &&
         selection_validate(selection, [&](const ElementRef element) {
           switch (element.domain) {
             case ElementDomain::Vertex:
               return vertices;
             case ElementDomain::Edge:
               return edges;
             case ElementDomain::Face:
               return faces;
           }
           return false;
         }, r_error);
}

static bool source_validate(const NurbsGeometry &geometry,
                            const SelectionState &selection,
                            std::string *r_error)
{
  if (geometry.stored_selection != nullptr) {
    if (r_error) {
      *r_error = "NURBS edit snapshots must keep selection in the live selection state";
    }
    return false;
  }
  return geometry_validate_structure(geometry, r_error) &&
         selection_on_valid_geometry(geometry, selection, r_error);
}

static bool snapshot_validate(const EditSnapshot &snapshot, std::string *r_error)
{
  if (!snapshot.geometry) {
    if (r_error != nullptr) {
      *r_error = "NURBS edit snapshot has no source geometry";
    }
    return false;
  }
  return source_validate(*snapshot.geometry, snapshot.selection, r_error);
}

static EditSnapshot snapshot_copy(const EditSnapshot &snapshot)
{
  EditSnapshot copy;
  copy.geometry.reset(geometry_copy(snapshot.geometry.get()));
  copy.selection = snapshot.selection;
  return copy;
}

std::optional<ExtractedEditSelection> extract_edit_selection(const ReadSnapshot &source,
                                                             std::string *r_error)
{
  if (r_error) {
    r_error->clear();
  }
  const SelectionState &selection = source.selection();
  if (selection.vertices.is_empty() && selection.edges.is_empty() && selection.faces.is_empty()) {
    return std::nullopt;
  }
  const auto normalized = selection_flush(source.geometry(), selection, selection.mode, r_error);
  if (!normalized) {
    return std::nullopt;
  }
  if (normalized->vertices != selection.vertices || normalized->edges != selection.edges ||
      normalized->faces != selection.faces)
  {
    if (r_error) {
      *r_error = "NURBS extraction requires a normalized component-mode selection";
    }
    return std::nullopt;
  }
  const Vector<int64_t> vertices(selection.vertices.begin(), selection.vertices.end());
  const Vector<int64_t> edges(selection.edges.begin(), selection.edges.end());
  const Vector<int64_t> faces(selection.faces.begin(), selection.faces.end());
  auto extraction = extract_components(source.geometry(), {vertices, edges, faces}, r_error);
  if (!extraction) {
    return std::nullopt;
  }
  auto extracted_selection = selection_remap_closure(source.geometry(),
                                                     *extraction->extracted.geometry,
                                                     selection,
                                                     extraction->extracted.source_to_copy,
                                                     selection.mode,
                                                     r_error);
  if (!extracted_selection) {
    return std::nullopt;
  }
  ExtractedEditSelection result;
  result.remainder = {std::move(extraction->remainder), {}};
  result.remainder.selection.mode = selection.mode;
  result.extracted = {std::move(extraction->extracted.geometry), std::move(*extracted_selection)};
  result.source_to_copy = std::move(extraction->extracted.source_to_copy);
  if (!snapshot_validate(result.remainder, r_error) ||
      !snapshot_validate(result.extracted, r_error))
  {
    return std::nullopt;
  }
  return result;
}

OwnedGeometry geometry_from_edit_snapshot(const EditSnapshot &snapshot, std::string *r_error)
{
  if (!snapshot_validate(snapshot, r_error)) {
    return nullptr;
  }
  OwnedGeometry geometry(geometry_copy(snapshot.geometry.get()));
  geometry->stored_selection = selection_to_storage(snapshot.selection, r_error);
  if (!geometry->stored_selection || !geometry_validate_structure(*geometry, r_error)) {
    return nullptr;
  }
  return geometry;
}

std::optional<EditSnapshot> edit_snapshot_from_topology_result(TopologyEditResult result,
                                                               const SelectionState &previous,
                                                               const SelectionMode mode,
                                                               std::string *r_error)
{
  if (!result.geometry) {
    if (r_error) {
      *r_error = "NURBS topology operation returned no source geometry";
    }
    return std::nullopt;
  }
  SelectionState selected;
  selected.mode = mode;
  if (flag_is_set(mode, SelectionMode::Vertex)) {
    selected.vertices.add_multiple(result.vertices);
  }
  if (flag_is_set(mode, SelectionMode::Edge)) {
    selected.edges.add_multiple(result.edges);
  }
  if (flag_is_set(mode, SelectionMode::Face)) {
    selected.faces.add_multiple(result.faces);
  }
  auto normalized = selection_flush(*result.geometry, selected, mode, r_error);
  if (!normalized) {
    return std::nullopt;
  }
  auto mapped = [&](ElementRef element) -> std::optional<ElementRef> {
    element.id = result.source_to_result.lookup_default(element.id, element.id);
    if (element.id && flag_is_set(mode, SelectionMode(1 << int(element.domain))) &&
        selection_contains(*normalized, element))
    {
      return element;
    }
    return std::nullopt;
  };
  for (const ElementRef element : previous.history) {
    if (auto replacement = mapped(element)) {
      if (!normalized->history.contains(*replacement)) {
        normalized->history.append(*replacement);
      }
    }
  }
  if (previous.active) {
    normalized->active = mapped(*previous.active);
  }
  if (!normalized->active) {
    if (flag_is_set(mode, SelectionMode::Face) && !result.faces.is_empty()) {
      normalized->active = ElementRef{ElementDomain::Face, result.faces.last()};
    }
    else if (flag_is_set(mode, SelectionMode::Edge) && !result.edges.is_empty()) {
      normalized->active = ElementRef{ElementDomain::Edge, result.edges.last()};
    }
    else if (flag_is_set(mode, SelectionMode::Vertex) && !result.vertices.is_empty()) {
      normalized->active = ElementRef{ElementDomain::Vertex, result.vertices.last()};
    }
  }
  if (normalized->active && !normalized->history.contains(*normalized->active)) {
    normalized->history.append(*normalized->active);
  }
  EditSnapshot snapshot{std::move(result.geometry), std::move(*normalized)};
  if (!snapshot_validate(snapshot, r_error)) {
    return std::nullopt;
  }
  return snapshot;
}

ReadSnapshot::ReadSnapshot(std::shared_ptr<const detail::EditStateStorage> state)
    : state_(std::move(state))
{
}

const NurbsGeometry &ReadSnapshot::geometry() const
{
  return *state_->geometry;
}

const SelectionState &ReadSnapshot::selection() const
{
  return state_->selection;
}

uint64_t ReadSnapshot::revision() const
{
  return state_->revision;
}

EditSnapshot ReadSnapshot::copy_for_edit() const
{
  return {OwnedGeometry(geometry_copy(state_->geometry.get())), state_->selection};
}

EditData::EditData(EditSnapshot snapshot)
    : current_(new detail::EditStateStorage(std::move(snapshot), 1))
{
}

std::unique_ptr<EditData> EditData::create(const NurbsGeometry &geometry,
                                           const SelectionState &selection,
                                           std::string *r_error)
{
  if (!geometry_validate_structure(geometry, r_error)) {
    return nullptr;
  }
  return copy_validated_geometry(geometry, selection, r_error);
}

std::unique_ptr<EditData> EditData::copy_validated_geometry(const NurbsGeometry &geometry,
                                                            const SelectionState &selection,
                                                            std::string *r_error)
{
  if (!selection_on_valid_geometry(geometry, selection, r_error)) {
    return nullptr;
  }
  EditSnapshot snapshot;
  snapshot.geometry.reset(geometry_copy(&geometry));
  selection_storage_free(snapshot.geometry->stored_selection);
  snapshot.geometry->stored_selection = nullptr;
  snapshot.selection = selection;
  return std::unique_ptr<EditData>(new EditData(std::move(snapshot)));
}

std::unique_ptr<EditData> EditData::create(EditSnapshot snapshot, std::string *r_error)
{
  if (!snapshot_validate(snapshot, r_error)) {
    return nullptr;
  }
  return std::unique_ptr<EditData>(new EditData(std::move(snapshot)));
}

const NurbsGeometry &EditData::geometry() const
{
  return *current_->geometry;
}

const SelectionState &EditData::selection() const
{
  return current_->selection;
}

uint64_t EditData::revision() const
{
  return read_snapshot().revision();
}

ReadSnapshot EditData::read_snapshot() const
{
  std::scoped_lock lock(mutex_);
  return ReadSnapshot(current_);
}

EditSnapshot EditData::snapshot() const
{
  return read_snapshot().copy_for_edit();
}

bool EditData::commit(EditSnapshot candidate,
                      const uint64_t expected_revision,
                      std::string *r_error)
{
  return commit_impl(std::move(candidate), expected_revision, nullptr, r_error);
}

bool EditData::commit(EditSnapshot candidate,
                      const ReadSnapshot &expected_state,
                      std::string *r_error)
{
  return commit_impl(
      std::move(candidate), expected_state.revision(), expected_state.state_.get(), r_error);
}

bool EditData::commit_impl(EditSnapshot candidate,
                           const uint64_t expected_revision,
                           const detail::EditStateStorage *expected_state,
                           std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  auto matches = [&]() {
    return expected_revision == current_->revision &&
           current_->revision != std::numeric_limits<uint64_t>::max() &&
           (expected_state == nullptr || expected_state == current_.get());
  };
  auto stale = [&]() {
    if (r_error != nullptr) {
      *r_error =
          "NURBS edit candidate has a stale source state, edit lifetime or exhausted revision";
    }
    return false;
  };
  {
    std::scoped_lock lock(mutex_);
    if (!matches()) {
      return stale();
    }
  }
  if (!snapshot_validate(candidate, r_error)) {
    return false;
  }
  std::shared_ptr<const detail::EditStateStorage> next(
      new detail::EditStateStorage(std::move(candidate), expected_revision + 1));
  std::shared_ptr<const ObjectEvaluation> previous_evaluation;
  {
    std::scoped_lock lock(mutex_);
    if (!matches()) {
      return stale();
    }
    current_.swap(next);
    previous_evaluation.swap(prepared_evaluation_);
  }
  /* Release the previous state outside the lock; readers may still retain it. */
  return true;
}

bool EditData::commit_selection(SelectionState selection,
                                const ReadSnapshot &expected_state,
                                std::string *r_error)
{
  if (!selection_on_valid_geometry(expected_state.geometry(), selection, r_error)) {
    return false;
  }
  std::shared_ptr<const ObjectEvaluation> previous_evaluation;
  std::scoped_lock lock(mutex_);
  if (current_ != expected_state.state_ ||
      current_->revision == std::numeric_limits<uint64_t>::max())
  {
    if (r_error) {
      *r_error = "NURBS selection has a stale source state or exhausted revision";
    }
    return false;
  }
  current_ = std::make_shared<detail::EditStateStorage>(
      current_->geometry, std::move(selection), current_->revision + 1);
  previous_evaluation.swap(prepared_evaluation_);
  return true;
}

bool EditData::commit_evaluated(std::shared_ptr<const ObjectEvaluation> candidate,
                                const ReadSnapshot &expected_state,
                                std::string *r_error)
{
  if (r_error) {
    r_error->clear();
  }
  if (!candidate || !candidate->error.empty() || !candidate->result || !candidate->result->mesh) {
    if (r_error) {
      *r_error = "NURBS prepared edit requires a successful owned display evaluation";
    }
    return false;
  }
  const ReadSnapshot &source = candidate->result->source;
  /* ReadSnapshot can only retain a state accepted by create/commit. Geometry and selection are
   * immutable for that state's lifetime, so validating this same snapshot again is redundant. */
  std::scoped_lock lock(mutex_);
  if (current_ != expected_state.state_ ||
      current_->revision == std::numeric_limits<uint64_t>::max())
  {
    if (r_error) {
      *r_error = "NURBS evaluated candidate has a stale source state or exhausted revision";
    }
    return false;
  }
  current_ = std::make_shared<detail::EditStateStorage>(source.state_->geometry,
                                                        source.selection(),
                                                        current_->revision + 1);
  prepared_evaluation_.swap(candidate);
  return true;
}

std::shared_ptr<const ObjectEvaluation> EditData::prepared_evaluation(
    const ReadSnapshot &source) const
{
  std::scoped_lock lock(mutex_);
  return prepared_evaluation_ &&
                 &prepared_evaluation_->result->source.geometry() == &source.geometry() ?
             prepared_evaluation_ :
             nullptr;
}

bool EditData::restore(const EditSnapshot &snapshot, std::string *r_error)
{
  if (!snapshot_validate(snapshot, r_error)) {
    return false;
  }
  const ReadSnapshot expected = read_snapshot();
  return commit(snapshot_copy(snapshot), expected, r_error);
}

size_t snapshot_memory_size(const EditSnapshot &snapshot)
{
  size_t bytes = sizeof(EditSnapshot) + snapshot.selection.vertices.size_in_bytes() +
                 snapshot.selection.edges.size_in_bytes() +
                 snapshot.selection.faces.size_in_bytes() +
                 snapshot.selection.control_points.size() * sizeof(CurveControlPointRef) +
                 size_t(snapshot.selection.history.capacity()) * sizeof(ElementRef);
  if (!snapshot.geometry) {
    return bytes;
  }
  const NurbsGeometry &geometry = *snapshot.geometry;
  bytes += sizeof(NurbsGeometry);
  for (const NurbsCurveGeometry &curve : geometry.curves) {
    bytes += sizeof(curve) + size_t(curve.points_num) * sizeof(NurbsControlPoint) +
             size_t(curve.knots_num) * sizeof(double);
  }
  for (const NurbsSurfaceGeometry &surface : geometry.surfaces) {
    bytes += sizeof(surface) + size_t(surface.points_num) * sizeof(NurbsControlPoint) +
             (size_t(surface.knots_u_num) + size_t(surface.knots_v_num)) * sizeof(double);
  }
  bytes += size_t(geometry.vertices.count()) * sizeof(NurbsTopologyVertex) +
           size_t(geometry.edges.count()) * sizeof(NurbsTopologyEdge);
  for (const NurbsTopologyFace &face : geometry.faces) {
    bytes += sizeof(face);
    for (const NurbsTopologyLoop &loop : face.loops) {
      bytes += sizeof(loop) + size_t(loop.edge_uses.count()) * sizeof(NurbsTopologyEdgeUse);
    }
  }
  return bytes;
}

bool curve_validate_source(const Curve &curve, std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  auto fail = [&](const char *message) {
    if (r_error != nullptr) {
      *r_error = message;
    }
    return false;
  };
  if (curve.nurbs_eval_source != nullptr) {
    return fail("An evaluated NURBS source lease is not a writable Curve owner");
  }
  const EditData *edit = curve.editnurb == nullptr ? nullptr : curve.editnurb->nurbs_edit;
  if (curve.nurbs_geometry == nullptr) {
    return edit == nullptr ? true : fail("NURBS edit source has no persistent owner payload");
  }
  if (!ELEM(curve.ob_type, OB_CURVES_LEGACY, OB_SURF) || !curve.nurb.is_empty() || curve.key ||
      (curve.editnurb != nullptr && !curve.editnurb->nurbs.is_empty()))
  {
    return fail(
        "NURBS source conflicts with legacy splines, shape keys or an unsupported owner type");
  }
  if (curve.editnurb != nullptr && edit == nullptr) {
    return fail("NURBS source has incompatible legacy edit data");
  }
  /* A live edit source is authoritative and only publishes validated immutable snapshots.
   * Keep the owner checks above, but do not rebuild a topology index merely to revalidate a
   * snapshot which has not changed. Its older persistent cache may be replaced during flush. */
  if (edit != nullptr) {
    return true;
  }
  return geometry_validate_structure(*curve.nurbs_geometry, r_error);
}

bool geometry_display_inputs_equal(const NurbsGeometry &a, const NurbsGeometry &b)
{
  const auto equal_list = []<typename T>(
                              const ListBaseT<T> &left, const ListBaseT<T> &right, const auto &equal) {
    const T *x = static_cast<const T *>(left.first);
    const T *y = static_cast<const T *>(right.first);
    for (; x && y; x = x->next, y = y->next) {
      if (x->id != y->id || !equal(*x, *y)) {
        return false;
      }
    }
    return !x && !y;
  };
  const auto equal_buffer = [](const auto *x, const auto *y, const int count) {
    return count == 0 || std::memcmp(x, y, sizeof(*x) * count) == 0;
  };
  if (a.next_id != b.next_id ||
      !equal_list(a.vertices, b.vertices, [&](const auto &x, const auto &y) {
        return equal_buffer(&x.tolerance, &y.tolerance, 1) && equal_buffer(x.position, y.position, 3);
      }) ||
      !equal_list(a.edges, b.edges, [&](const auto &x, const auto &y) {
        return x.curve_id == y.curve_id && equal_buffer(&x.tolerance, &y.tolerance, 1) &&
               equal_buffer(x.vertex_ids, y.vertex_ids, 2) &&
               equal_buffer(x.parameter_range, y.parameter_range, 2);
      }) ||
      !equal_list(a.curves, b.curves, [&](const auto &x, const auto &y) {
        return x.dimension == y.dimension && x.order == y.order &&
               x.knots_num == y.knots_num && x.points_num == y.points_num &&
               equal_buffer(x.knots, y.knots, x.knots_num) &&
               equal_buffer(x.points, y.points, x.points_num);
      }) ||
      !equal_list(a.surfaces, b.surfaces, [&](const auto &x, const auto &y) {
        return x.points_u == y.points_u && x.points_v == y.points_v &&
               x.order_u == y.order_u && x.order_v == y.order_v &&
               x.knots_u_num == y.knots_u_num && x.knots_v_num == y.knots_v_num &&
               x.points_num == y.points_num && x.texture_projection == y.texture_projection &&
               equal_buffer(x.texture_domain, y.texture_domain, 2) &&
               equal_buffer(x.knots_u, y.knots_u, x.knots_u_num) &&
               equal_buffer(x.knots_v, y.knots_v, x.knots_v_num) &&
               equal_buffer(x.points, y.points, x.points_num);
      }))
  {
    return false;
  }
  const auto equal_use = [&](const NurbsTopologyEdgeUse &x, const NurbsTopologyEdgeUse &y) {
    return x.edge_id == y.edge_id && x.pcurve_id == y.pcurve_id && equal_buffer(&x.tolerance, &y.tolerance, 1) &&
           x.reversed == y.reversed && x.flag == y.flag;
  };
  const auto equal_loop = [&](const NurbsTopologyLoop &x, const NurbsTopologyLoop &y) {
    return x.is_inner == y.is_inner && equal_list(x.edge_uses, y.edge_uses, equal_use);
  };
  return equal_list(a.faces, b.faces, [&](const auto &x, const auto &y) {
    return x.surface_id == y.surface_id && x.orientation == y.orientation &&
           equal_buffer(&x.tolerance, &y.tolerance, 1) && x.material_index == y.material_index &&
           equal_list(x.loops, y.loops, equal_loop);
  });
}

std::unique_ptr<EvaluationSource> curve_eval_source_capture(const Curve &curve)
{
  return curve_eval_source_capture(curve, nullptr);
}

std::unique_ptr<EvaluationSource> curve_eval_source_capture(const Curve &curve,
                                                           const ReadSnapshot *previous)
{
  if (curve.nurbs_eval_source != nullptr) {
    return std::make_unique<EvaluationSource>(*curve.nurbs_eval_source);
  }
  const EditData *edit = curve.editnurb == nullptr ? nullptr : curve.editnurb->nurbs_edit;
  if (curve.nurbs_geometry == nullptr && edit == nullptr) {
    return nullptr;
  }
  auto result = std::make_unique<EvaluationSource>();
  if (!curve_validate_source(curve, &result->error)) {
    return result;
  }
  if (edit != nullptr) {
    result->snapshot = edit->read_snapshot();
    result->prepared_evaluation = edit->prepared_evaluation(*result->snapshot);
  }
  else {
    const auto selection = selection_from_storage(curve.nurbs_geometry->stored_selection,
                                                  &result->error);
    if (!selection) {
      return result;
    }
    /* The owner has passed the full structure and stored selection checks above.
     * Retain immutable storage only after comparing the entire source, including IDs,
     * material slots, UV domains and the ordering of every edge use. A new state
     * is required even on a hit so stale snapshot identities can never match it. */
    if (previous && geometry_display_inputs_equal(*curve.nurbs_geometry, previous->geometry())) {
      if (!selection_on_valid_geometry(*curve.nurbs_geometry, *selection, &result->error)) {
        return result;
      }
      result->snapshot = ReadSnapshot(std::shared_ptr<const detail::EditStateStorage>(
          new detail::EditStateStorage(previous->state_->geometry, *selection, 1)));
      return result;
    }
    const auto state = EditData::copy_validated_geometry(*curve.nurbs_geometry, *selection, &result->error);
    if (!state) {
      return result;
    }
    result->snapshot = state->read_snapshot();
  }
  return result;
}

bool curve_edit_begin(Curve &curve, std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  auto fail = [&](const char *message) {
    if (r_error != nullptr) {
      *r_error = message;
    }
    return false;
  };
  if (curve.nurbs_geometry == nullptr) {
    return fail("Curve has no NURBS source payload");
  }
  if (!curve_validate_source(curve, r_error)) {
    return false;
  }
  if (curve.editnurb != nullptr) {
    return fail("Curve already owns edit data");
  }
  const auto selection = selection_from_storage(curve.nurbs_geometry->stored_selection, r_error);
  if (!selection) {
    return false;
  }
  std::unique_ptr<EditData> edit = EditData::copy_validated_geometry(*curve.nurbs_geometry, *selection, r_error);
  if (!edit) {
    return false;
  }
  EditNurb *editnurb = MEM_new<EditNurb>(__func__);
  editnurb->nurbs_edit = edit.release();
  curve.editnurb = editnurb;
  return true;
}

bool curve_edit_flush_to_id(Curve &curve, std::string *r_error)
{
  if (r_error != nullptr) {
    r_error->clear();
  }
  auto fail = [&](const char *message) {
    if (r_error != nullptr) {
      *r_error = message;
    }
    return false;
  };
  if (!curve_validate_source(curve, r_error)) {
    return false;
  }
  if (curve.editnurb == nullptr || curve.editnurb->nurbs_edit == nullptr) {
    return fail("Curve has no NURBS edit source");
  }
  const NurbsGeometry &source = curve.editnurb->nurbs_edit->geometry();
  if (!geometry_validate_structure(source, r_error)) {
    return false;
  }
  OwnedGeometry copy(geometry_copy(&source));
  copy->stored_selection = selection_to_storage(curve.editnurb->nurbs_edit->selection(), r_error);
  if (copy->stored_selection == nullptr || !geometry_validate_structure(*copy, r_error)) {
    return false;
  }
  geometry_free(curve.nurbs_geometry);
  curve.nurbs_geometry = copy.release();
  curve.editnurb->needs_flush_to_id = 0;
  return true;
}

namespace {

static bool tagged_owner_check(const Curve &curve, std::string *r_error)
{
  if (curve.nurbs_eval_source != nullptr || curve.key != nullptr || curve.adt != nullptr ||
      !ELEM(curve.ob_type, OB_SURF, OB_CURVES_LEGACY) || curve.bevobj || curve.taperobj ||
      curve.offset != 1.0f || curve.extrude != 0 || curve.bevel_radius != 0)
  {
    if (r_error) {
      *r_error =
          "Component modes cannot yet preserve this source's shape keys, animation, "
          "offsets or bevels";
    }
    return false;
  }
  return true;
}

static std::optional<Vector<uint8_t>> tagged_source_stamp(const Curve &curve)
{
  const bool regular = legacy_regular_surface_source_check(curve.editnurb->nurbs);
  Vector<uint8_t> bytes;
  auto append = [&](const void *data, const size_t size) {
    const int64_t start = bytes.size();
    bytes.resize(start + size);
    if (size) {
      std::memcpy(bytes.data() + start, data, size);
    }
  };
  append(&curve.id.session_uid, sizeof(curve.id.session_uid));
  append(&curve.ob_type, sizeof(curve.ob_type));
  append(&curve.flag, sizeof(curve.flag));
  size_t controls = 0;
  for (const Nurb &nurb : curve.editnurb->nurbs) {
    const bool point = nurb.pntsu == 1 && nurb.pntsv == 1;
    if (!regular && (!nurb.bp ||
        (!point && (nurb.pntsu != 2 || nurb.orderu != 2 || !ELEM(nurb.pntsv, 1, 2) ||
                    !nurb.knotsu || (nurb.pntsv == 2 && (nurb.orderv != 2 || !nurb.knotsv))))))
    {
      return std::nullopt;
    }
    const size_t count = size_t(nurb.pntsu) * nurb.pntsv;
    controls += count;
    if (regular && controls > 131072) {
      return std::nullopt;
    }
    append(&nurb, sizeof(nurb));
    append(nurb.bp, sizeof(BPoint) * count);
    if (!point) {
      append(nurb.knotsu, sizeof(float) * (regular ? KNOTSU(&nurb) : 4));
      if (regular || nurb.pntsv == 2) {
        append(nurb.knotsv, sizeof(float) * (regular ? KNOTSV(&nurb) : 4));
      }
    }
  }
  return bytes;
}

}  // namespace

std::optional<PreparedCurveSource> curve_edit_prepare_tagged(const Curve &curve,
                                                             const SelectionMode mode,
                                                             std::string *r_error,
                                                             const bool allow_regular_surfaces)
{
  if (r_error) {
    r_error->clear();
  }
  if (!tagged_owner_check(curve, r_error)) {
    return std::nullopt;
  }
  if (curve.nurbs_geometry || !curve.editnurb || curve.editnurb->nurbs_edit) {
    if (r_error) {
      *r_error = "Source is not an editable tagged NURBS prototype";
    }
    return std::nullopt;
  }
  for (const Nurb &nurb : curve.editnurb->nurbs) {
    if ((nurb.resolu && nurb.resolu != curve.resolu) ||
        (nurb.resolv && nurb.resolv != curve.resolv))
    {
      if (r_error) {
        *r_error = "Component modes cannot yet preserve per-spline preview resolutions";
      }
      return std::nullopt;
    }
  }
  const bool regular = allow_regular_surfaces &&
                       legacy_regular_surface_source_check(curve.editnurb->nurbs);
  auto snapshot = regular ?
                      legacy_regular_surface_import_edit(curve.editnurb->nurbs, curve.actnu, r_error) :
                      legacy_topology_import_edit(curve.editnurb->nurbs, r_error);
  if (!snapshot) {
    return std::nullopt;
  }
  if (!regular && curve.actnu >= 0 && curve.actvert >= 0) {
    if (const auto *active = static_cast<const Nurb *>(
            BLI_findlink(&curve.editnurb->nurbs, curve.actnu)))
    {
      if (curve.actvert < active->pntsu * active->pntsv) {
        constexpr int point_to_corner[4] = {0, 1, 3, 2};
        const int corner = active->pntsv == 2 ? point_to_corner[curve.actvert] : curve.actvert;
        const int64_t id = active->topology_vertex_ids[corner];
        if (snapshot->selection.vertices.contains(id)) {
          snapshot->selection.active = ElementRef{ElementDomain::Vertex, id};
          snapshot->selection.history.append(*snapshot->selection.active);
        }
      }
    }
  }
  auto selected = selection_change_mode(*snapshot->geometry, snapshot->selection, mode, r_error);
  if (!selected) {
    return std::nullopt;
  }
  snapshot->selection = std::move(*selected);
  auto stamp = tagged_source_stamp(curve);
  if (!stamp) {
    return std::nullopt;
  }
  PreparedCurveSource result;
  result.owner = &curve;
  result.legacy_edit = curve.editnurb;
  result.legacy_stamp = std::move(*stamp);
  result.active_spline = curve.actnu;
  result.active_point = curve.actvert;
  result.persistent = geometry_from_edit_snapshot(*snapshot, r_error);
  result.edit = EditData::create(*snapshot->geometry, snapshot->selection, r_error);
  if (!result.persistent || !result.edit) {
    return std::nullopt;
  }
  SurfacePreviewOptions options;
  options.boundary.segments_per_span = std::max(curve.resolu, curve.resolv);
  options.interior_subdivisions = std::max(curve.resolu, curve.resolv);
  if (!evaluate_mesh(result.edit->read_snapshot(), options, r_error)) {
    return std::nullopt;
  }
  return result;
}

bool curve_edit_commit_tagged(Curve &curve, PreparedCurveSource candidate, std::string *r_error)
{
  if (r_error) {
    r_error->clear();
  }
  if (!tagged_owner_check(curve, r_error)) {
    return false;
  }
  if (candidate.owner != &curve || candidate.legacy_edit != curve.editnurb || !curve.editnurb ||
      curve.editnurb->nurbs_edit || curve.nurbs_geometry ||
      candidate.active_spline != curve.actnu || candidate.active_point != curve.actvert ||
      !candidate.edit || !candidate.persistent)
  {
    if (r_error) {
      *r_error = "NURBS source changed since component-mode entry was prepared";
    }
    return false;
  }
  const auto stamp = tagged_source_stamp(curve);
  if (!stamp || stamp->as_span() != candidate.legacy_stamp.as_span()) {
    if (r_error) {
      *r_error = "NURBS source changed since component-mode entry was prepared";
    }
    return false;
  }
  BKE_curve_editNurb_keyIndex_free(&curve.editnurb->keyindex);
  BKE_nurbList_free(&curve.editnurb->nurbs);
  BKE_nurbList_free(&curve.nurb);
  curve.nurbs_geometry = candidate.persistent.release();
  curve.editnurb->nurbs_edit = candidate.edit.release();
  curve.actnu = curve.actvert = CU_ACT_NONE;
  return true;
}

bool curve_edit_restore_native(Curve &curve, const EditSnapshot &snapshot, std::string *r_error)
{
  if (!snapshot.geometry || !curve.editnurb || curve.nurbs_eval_source || curve.key ||
      !(legacy_topology_source_check(curve.editnurb->nurbs) ||
        legacy_regular_surface_source_check(curve.editnurb->nurbs)))
  {
    if (r_error) {
      *r_error = "Native undo transition requires the original legacy NURBS owner";
    }
    return false;
  }
  auto edit = EditData::create(*snapshot.geometry, snapshot.selection, r_error);
  auto persistent = geometry_from_edit_snapshot(snapshot, r_error);
  if (!edit || !persistent) {
    return false;
  }
  BKE_curve_editNurb_keyIndex_free(&curve.editnurb->keyindex);
  BKE_nurbList_free(&curve.editnurb->nurbs);
  BKE_nurbList_free(&curve.nurb);
  geometry_free(curve.nurbs_geometry);
  curve.nurbs_geometry = persistent.release();
  curve.editnurb->nurbs_edit = edit.release();
  return true;
}

bool curve_edit_restore_tagged(Curve &curve, const ListBaseT<Nurb> &snapshot, std::string *r_error)
{
  const bool regular = legacy_regular_surface_source_check(snapshot);
  if (!curve.editnurb || !curve.editnurb->nurbs_edit || curve.nurbs_eval_source || curve.key ||
      !(regular || legacy_topology_source_check(snapshot)))
  {
    if (r_error) {
      *r_error = "Legacy undo transition requires a supported NURBS snapshot";
    }
    return false;
  }
  // Import validates the geometry/IDs, while the undo list retains all original attributes.
  if (regular) {
    if (!legacy_regular_surface_import_edit(snapshot, -1, r_error)) {
      return false;
    }
  }
  else if (const OwnedGeometry checked(geometry_from_tagged_legacy(snapshot, nullptr, r_error));
           !checked) {
    return false;
  }
  ListBaseT<Nurb> persistent = {nullptr, nullptr};
  BKE_nurbList_duplicate(&persistent, &snapshot);
  MEM_delete(curve.editnurb->nurbs_edit);
  curve.editnurb->nurbs_edit = nullptr;
  geometry_free(curve.nurbs_geometry);
  curve.nurbs_geometry = nullptr;
  BKE_nurbList_free(&curve.nurb);
  curve.nurb = persistent;
  return true;
}

}  // namespace blender::bke::nurbs
