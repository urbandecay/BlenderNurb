/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_solid_host.hh"
#include "SOL_parameter_curves.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <unordered_map>
#include <unordered_set>

#include "MEM_guardedalloc.h"

#include "DNA_mesh_types.h"
#include "DNA_scene_types.h"
#include "DNA_solid_types.h"

#include "BKE_attribute.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "bmesh.hh"

#include "BLO_read_write.hh"

#include "display_mesh_edges.hh"

namespace blender::bke::solid_host {
namespace {
/* The edit cage and the selected viewport budget usually have different sizes.
 * Keep at most one retired allocation for each. Never mutate an active sample. */
struct DisplayBuffers {
  std::mutex mutex;
  std::unique_ptr<solid::DisplayMesh> retired[2];
};

// Evaluated copies share immutable samples with their source. Never hold the
// lock during tessellation or publish this preview as the editable cage.
struct BudgetSamples {
  std::mutex mutex;
  std::shared_ptr<DisplayBuffers> buffers = std::make_shared<DisplayBuffers>();
  solid::BudgetDisplayCache cache;
  std::weak_ptr<const solid::Model> owner;
  std::shared_ptr<const solid::DisplayMesh> selected;
  /* One material-free mesh for the selected layout. Attribute storage is shared
   * with evaluated instances until the first writer. */
  std::shared_ptr<Mesh> layout;
  solid::Selection layout_selection;
  int percent = 0, target = 0, reference = 0;
  bool adaptive = false;
};
struct Runtime {
  std::shared_ptr<BudgetSamples> budget = std::make_shared<BudgetSamples>();
  std::optional<solid::ValidatedModel> validation;
  std::shared_ptr<const solid::Model> model;
  std::shared_ptr<const solid::DisplayMesh> display_samples;
  std::shared_ptr<const solid::SplineDisplayCache> spline_display_cache;
  solid::Selection selection;
  std::string error;
};

Runtime &ensure(const SolidStorage &storage)
{
  auto &mutable_storage = const_cast<SolidStorage &>(storage);
  if (!mutable_storage.runtime) {
    auto *runtime = new Runtime;
    if (storage.bytes_num > 0) {
      runtime->validation = solid::ValidatedModel::decode(storage.bytes,
                                                        size_t(storage.bytes_num),
                                                        runtime->selection,
                                                        &runtime->error);
    }
    if (runtime->validation) {
      runtime->model = runtime->validation->shared_model();
    }
    else if (runtime->error.empty()) {
      runtime->error = "Analytic source storage is missing or invalid";
    }
    mutable_storage.runtime = runtime;
  }
  return *static_cast<Runtime *>(mutable_storage.runtime);
}

int2 split_id(solid::Id id)
{
  return {int32_t(uint32_t(id)), int32_t(uint32_t(id >> 32))};
}
}  // namespace

std::shared_ptr<const solid::DisplayMesh> budget_samples(
    const Mesh &mesh, const solid::ValidatedModel &model, int percent, int target,
    bool adaptive, bool analytic, int reference)
{
  auto &shared = *ensure(*mesh.solid_storage).budget;
  solid::BudgetDisplayCache cache;
  {
    std::lock_guard lock(shared.mutex);
    if (shared.selected && shared.owner.lock() == model.shared_model() &&
        shared.percent == percent && shared.target == target && shared.reference == reference &&
        shared.adaptive == adaptive && shared.selected->has_analytic_normals == analytic)
    {
      return shared.selected;
    }
    cache = shared.cache;
  }
  auto result = solid::tessellate_budget_preview(
      model, percent, target, adaptive, analytic, reference, cache);
  if (result) {
    std::lock_guard lock(shared.mutex);
    std::swap(shared.cache, cache);
    shared.owner = model.shared_model();
    shared.percent = percent;
    shared.target = target;
    shared.reference = reference;
    shared.adaptive = adaptive;
    shared.layout.reset();
    shared.selected = result->polygons.size() <= 200000 ? result : nullptr;
  }
  return result;
}

std::shared_ptr<solid::DisplayMesh> copy_display_for_transform(
    const Mesh &mesh, const solid::DisplayMesh &source, const bool budget)
{
  if (source.polygons.size() < 512 || source.polygons.size() > 65536 ||
      source.positions.size() > 100000 || source.edges.size() > 200000)
  {
    return std::make_shared<solid::DisplayMesh>(source);
  }
  size_t corners = 0;
  for (const auto &polygon : source.polygons) {
    corners += polygon.size();
  }
  if (corners > 200000) {
    return std::make_shared<solid::DisplayMesh>(source);
  }
  const auto &buffers = ensure(*mesh.solid_storage).budget->buffers;
  std::unique_ptr<solid::DisplayMesh> display;
  {
    std::lock_guard lock(buffers->mutex);
    display = std::move(buffers->retired[budget]);
  }
  if (display && display->polygons.size() == source.polygons.size()) {
    /* Vector assignment reuses the nested per-face allocations. Copy all attributes
     * and parameters even if face count stayed the same across a topology edit. */
    *display = source;
  }
  else {
    display = std::make_unique<solid::DisplayMesh>(source);
  }
  auto retire = [weak = std::weak_ptr(buffers), budget](solid::DisplayMesh *data) {
    std::unique_ptr<solid::DisplayMesh> ownership(data);
    if (auto live = weak.lock()) {
      std::lock_guard lock(live->mutex);
      ownership.swap(live->retired[budget]);
    }
  };
  return std::shared_ptr<solid::DisplayMesh>(display.release(), std::move(retire));
}

void transport_budget_samples(
    const Mesh &mesh,
    const std::shared_ptr<const solid::Model> &original,
    FunctionRef<std::shared_ptr<const solid::DisplayMesh>(
        const std::shared_ptr<const solid::DisplayMesh> &)> transport)
{
  const Runtime &runtime = ensure(*mesh.solid_storage);
  BudgetSamples &shared = *runtime.budget;
  std::shared_ptr<const solid::DisplayMesh> samples;
  {
    std::lock_guard lock(shared.mutex);
    if (shared.owner.lock() != original || !shared.selected) {
      return;
    }
    samples = shared.selected;
  }
  /* A dependency graph copy may have published another detail level in the meantime. */
  auto moved = transport(samples);
  if (moved) {
    const bool same_layout = moved->positions.size() == samples->positions.size() &&
                             moved->has_analytic_normals == samples->has_analytic_normals &&
                             moved->edges == samples->edges &&
                             moved->polygons == samples->polygons &&
                             moved->vertex_source == samples->vertex_source &&
                             moved->edge_source == samples->edge_source &&
                             moved->face_source == samples->face_source &&
                             moved->face_patch == samples->face_patch;
    std::lock_guard lock(shared.mutex);
    if (shared.owner.lock() == original && shared.selected == samples) {
      shared.owner = runtime.model;
      if (!same_layout) {
        shared.layout.reset();
      }
      shared.selected = std::move(moved);
    }
  }
}

void append_budget_samples(const Mesh &mesh, const std::shared_ptr<const solid::Model> &original)
{
  const Runtime &runtime = ensure(*mesh.solid_storage);
  BudgetSamples &shared = *runtime.budget;
  std::shared_ptr<const solid::DisplayMesh> samples;
  solid::BudgetDisplayCache cache;
  int reference, target;
  {
    std::lock_guard lock(shared.mutex);
    if (shared.owner.lock() != original || !shared.selected || !runtime.validation) {
      return;
    }
    samples = shared.selected;
    cache = shared.cache;
    reference = shared.reference;
    target = shared.target;
  }
  auto result = solid::append_budget_preview(
      *original, *runtime.validation, *samples, target, reference, cache, runtime.display_samples.get());
  if (result) {
    auto display = std::make_shared<const solid::DisplayMesh>(std::move(*result));
    std::lock_guard lock(shared.mutex);
    if (shared.owner.lock() == original && shared.selected == samples) {
      shared.owner = runtime.model;
      shared.reference = reference;
      shared.cache = std::move(cache);
      shared.layout.reset();
      shared.selected = std::move(display);
    }
  }
}

SolidStorage *storage_create(solid::Model model, solid::Selection selection, std::string *error)
{
  auto validated = solid::ValidatedModel::create(
      std::make_shared<const solid::Model>(std::move(model)), error);
  if (!validated)
    return nullptr;
  auto *storage = MEM_new<SolidStorage>(__func__);
  auto *runtime = new Runtime;
  runtime->model = validated->shared_model();
  runtime->validation = std::move(validated);
  runtime->selection = solid::normalize_selection(*runtime->model, std::move(selection));
  storage->runtime = runtime;
  return storage;
}

SolidStorage *storage_copy(const SolidStorage *source)
{
  if (!source)
    return nullptr;
  auto *copy = MEM_new<SolidStorage>(__func__);
  copy->revision = source->revision;
  const Runtime &runtime = ensure(*source);
  if (!runtime.model) {
    copy->bytes_num = source->bytes_num;
    copy->bytes = source->bytes ? MEM_dupalloc(source->bytes) : nullptr;
  }
  copy->runtime = new Runtime(runtime);
  return copy;
}

void storage_free(SolidStorage *storage)
{
  if (!storage)
    return;
  delete static_cast<Runtime *>(storage->runtime);
  MEM_SAFE_DELETE(storage->bytes);
  MEM_delete(storage);
}

void storage_write(BlendWriter *writer, const SolidStorage &storage)
{
  const auto &runtime = ensure(storage);
  // Undo and scheduled autosaves can run synchronously during a mode change.
  // Reuse only proofs belonging to the exact immutable source being written.
  solid::detail::ScopedParameterCurveProofs proofs;
  if (runtime.validation && runtime.validation->matches(runtime.model)) {
    proofs.reuse_verified_spline_trims(*runtime.validation);
  }
  std::vector<uint8_t> encoded = runtime.model ? solid::encode(*runtime.model, runtime.selection) :
                                                 std::vector<uint8_t>();
  SolidStorage saved = storage;
  saved.runtime = nullptr;
  if (!encoded.empty()) {
    saved.bytes = encoded.data();
    saved.bytes_num = encoded.size();
  }
  BLO_write_generated_pointer_tag(writer, saved.bytes);
  writer->write_struct_at_address(&storage, &saved);
  writer->write_uint8_array(saved.bytes_num, saved.bytes);
}

void storage_read(BlendDataReader *reader, SolidStorage &storage)
{
  storage.runtime = nullptr;
  if (storage.bytes_num < 0 || storage.bytes_num > (128 << 20) ||
      !BLO_read_array(reader, &storage.bytes, storage.bytes_num))
  {
    storage.bytes = nullptr;
    storage.bytes_num = 0;
  }
  /* Preserve failure explicitly. A corrupt analytic payload must not become an editable mesh. */
  if (ensure(storage).model) {
    MEM_SAFE_DELETE(storage.bytes);
    storage.bytes_num = 0;
  }
}

std::optional<Snapshot> read(const Mesh &mesh, std::string *error)
{
  if (!mesh.solid_storage) {
    if (error)
      *error = "Object has no analytic solid source";
    return {};
  }
  const auto &runtime = ensure(*mesh.solid_storage);
  if (!runtime.model) {
    if (error)
      *error = runtime.error;
    return {};
  }
  return Snapshot{runtime.model,
                  runtime.selection,
                  mesh.solid_storage->revision,
                  runtime.display_samples,
                  runtime.validation};
}

std::shared_ptr<const solid::SplineDisplayCache> read_spline_display_cache(const Mesh &mesh)
{
  return mesh.solid_storage ? ensure(*mesh.solid_storage).spline_display_cache : nullptr;
}

std::optional<Snapshot> read_edit(const Mesh &mesh, std::string *error)
{
  auto source = read(mesh, error);
  if (!source || !mesh.runtime->edit_mesh)
    return source;
  const BMesh &bm = *mesh.runtime->edit_mesh->bm;
  auto &selection = source->selection;
  selection.mode = bm.selectmode & 4 ? 4 : bm.selectmode & 2 ? 2 : 1;
  std::unordered_set<solid::Id> unrepresented;
  if (selection.mode == 2) {
    unrepresented.insert(selection.edges.begin(), selection.edges.end());
  }
  auto read_domain =
      [&](const CustomData &data, int iter_type, const char *name, std::vector<solid::Id> &ids) {
        const int offset = CustomData_get_offset_named(&data, CD_PROP_INT32_2D, name);
        if (offset < 0) {
          ids.clear();
          return;
        }
        struct Counts {
          int total = 0, selected = 0;
        };
        std::unordered_map<solid::Id, Counts> counts;
        BMIter iter;
        BMElem *element;
        BM_ITER_MESH (element, &iter, const_cast<BMesh *>(&bm), iter_type) {
          const auto *value = static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(element, offset));
          const solid::Id id = uint64_t(uint32_t(value->x)) | (uint64_t(uint32_t(value->y)) << 32);
          if (id) {
            auto &count = counts[id];
            count.total++;
            count.selected += BM_elem_flag_test(element, BM_ELEM_SELECT) != 0;
          }
        }
        std::vector<solid::Id> selected_ids;
        const std::unordered_set<solid::Id> previous(ids.begin(), ids.end());
        for (const auto &[id, count] : counts) {
          if (iter_type == BM_EDGES_OF_MESH) {
            unrepresented.erase(id);
          }
          const bool was_selected = previous.contains(id);
          if ((was_selected && count.selected == count.total) ||
              (!was_selected && count.selected > 0))
            selected_ids.push_back(id);
        }
        ids = std::move(selected_ids);
        std::sort(ids.begin(), ids.end());
      };
  /* Normalization derives the other domains from the active one. A periodic edge
   * hidden inside a logical face is the one exception: its selected endpoints and
   * its previous selection determine whether to retain it. */
  if (selection.mode == 4) {
    read_domain(bm.pdata, BM_FACES_OF_MESH, ".solid_face_id", selection.faces);
  }
  else if (selection.mode == 1) {
    read_domain(bm.vdata, BM_VERTS_OF_MESH, ".solid_vertex_id", selection.vertices);
  }
  else {
    read_domain(bm.edata, BM_EDGES_OF_MESH, ".solid_edge_id", selection.edges);
    if (!unrepresented.empty() &&
        CustomData_get_offset_named(&bm.edata, CD_PROP_INT32_2D, ".solid_edge_id") >= 0)
    {
      bool read_vertices = false;
      for (const solid::Edge &edge : source->model->edges) {
        if (!unrepresented.contains(edge.id)) {
          continue;
        }
        if (!read_vertices) {
          read_domain(bm.vdata, BM_VERTS_OF_MESH, ".solid_vertex_id", selection.vertices);
          read_vertices = true;
        }
        const auto selected = [&](solid::Id id) {
          return std::binary_search(selection.vertices.begin(), selection.vertices.end(), id);
        };
        if (selected(edge.vertices[0]) && selected(edge.vertices[1])) {
          selection.edges.push_back(edge.id);
        }
      }
    }
  }
  /* The source stores sorted IDs in the active domain. BMesh owns the ordered
   * history, and only the last item carrying an analytic ID sets the active ID. */
  for (const BMEditSelection *item = static_cast<const BMEditSelection *>(bm.selected.first); item;
       item = item->next)
  {
    const CustomData &domain = item->htype == BM_VERT ? bm.vdata :
                               item->htype == BM_EDGE ? bm.edata :
                                                        bm.pdata;
    const char *name = item->htype == BM_VERT ? ".solid_vertex_id" :
                       item->htype == BM_EDGE ? ".solid_edge_id" :
                                                ".solid_face_id";
    const int offset = CustomData_get_offset_named(&domain, CD_PROP_INT32_2D, name);
    if (offset < 0)
      continue;
    const int2 &value = *static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(item->ele, offset));
    const solid::Id id = uint64_t(uint32_t(value.x)) | (uint64_t(uint32_t(value.y)) << 32);
    if (!id)
      continue;
    selection.active = id;
  }
  selection = solid::normalize_selection(*source->model, std::move(selection));
  return source;
}

void sync_edit_selection(Mesh &mesh)
{
  auto source = read_edit(mesh);
  if (!source || !mesh.runtime->edit_mesh)
    return;
  /* read_edit has already normalized the component selection against this exact
   * immutable model. Do not rebuild the same topology index for a second normalization.
   * Retain the normal publication path for an uncertified or replaced source. */
  auto &runtime = ensure(*mesh.solid_storage);
  if (source->validation && source->validation->matches(source->model) &&
      runtime.model == source->model && source->revision == mesh.solid_storage->revision &&
      source->revision != std::numeric_limits<uint64_t>::max())
  {
    runtime.selection = source->selection;
    runtime.error.clear();
    mesh.solid_storage->revision++;
  }
  else if (!publish(mesh, *source, source->revision, nullptr)) {
    return;
  }
  BMesh &bm = *mesh.runtime->edit_mesh->bm;
  auto source_id = [](const BMElem *element, int offset) -> solid::Id {
    if (offset < 0)
      return 0;
    const auto &id = *static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(element, offset));
    return uint64_t(uint32_t(id.x)) | (uint64_t(uint32_t(id.y)) << 32);
  };
  const int v_offset = CustomData_get_offset_named(
      &bm.vdata, CD_PROP_INT32_2D, ".solid_vertex_id");
  const int e_offset = CustomData_get_offset_named(&bm.edata, CD_PROP_INT32_2D, ".solid_edge_id");
  const int f_offset = CustomData_get_offset_named(&bm.pdata, CD_PROP_INT32_2D, ".solid_face_id");
  BMIter iter;
  BMVert *v;
  BMEdge *e;
  BMFace *f;
  const std::unordered_set<solid::Id> faces(source->selection.faces.begin(),
                                            source->selection.faces.end());
  /* Select All on a fully surfaced display is already synchronized if each polygon
   * is selected by its source and there are no hidden or loose elements. Prove that
   * all lower domains are covered before skipping the deselect and propagation. */
  if (bm.selectmode == SCE_SELECT_FACE && bm.totface > 0 && bm.totfacesel == bm.totface &&
      bm.totedgesel == bm.totedge && bm.totvertsel == bm.totvert)
  {
    const auto already_selected = [&]() {
      BM_ITER_MESH (f, &iter, &bm, BM_FACES_OF_MESH) {
        if (!BM_elem_flag_test(f, BM_ELEM_SELECT) || BM_elem_flag_test(f, BM_ELEM_HIDDEN) ||
            !faces.contains(source_id(reinterpret_cast<BMElem *>(f), f_offset)))
        {
          return false;
        }
      }
      BM_ITER_MESH (e, &iter, &bm, BM_EDGES_OF_MESH) {
        if (!e->l || !BM_elem_flag_test(e, BM_ELEM_SELECT) || BM_elem_flag_test(e, BM_ELEM_HIDDEN))
        {
          return false;
        }
      }
      BM_ITER_MESH (v, &iter, &bm, BM_VERTS_OF_MESH) {
        if (!v->e || !BM_elem_flag_test(v, BM_ELEM_SELECT) || BM_elem_flag_test(v, BM_ELEM_HIDDEN))
        {
          return false;
        }
      }
      return true;
    };
    if (already_selected()) {
      return;
    }
  }
  /* Deselecting the sampled display also clears BMesh selection history. Keep its ordered
   * elements so source-selection synchronization preserves the native active white highlight. */
  std::vector<BMElem *> history;
  for (const BMEditSelection *item = static_cast<const BMEditSelection *>(bm.selected.first); item;
       item = item->next)
  {
    history.push_back(item->ele);
  }
  BM_mesh_elem_hflag_disable_all(&bm, BM_VERT | BM_EDGE | BM_FACE, BM_ELEM_SELECT, false);
  if (source->selection.vertices.empty() && source->selection.edges.empty() &&
      source->selection.faces.empty())
  {
    /* The full deselect above clears history and all three selection counters. */
    return;
  }
  const std::unordered_set<solid::Id> vertices(source->selection.vertices.begin(),
                                               source->selection.vertices.end());
  const std::unordered_set<solid::Id> edges(source->selection.edges.begin(),
                                            source->selection.edges.end());
  BM_ITER_MESH (v, &iter, &bm, BM_VERTS_OF_MESH)
    if (vertices.contains(source_id(reinterpret_cast<BMElem *>(v), v_offset)))
      BM_vert_select_set(&bm, v, true);
  BM_ITER_MESH (e, &iter, &bm, BM_EDGES_OF_MESH)
    if (edges.contains(source_id(reinterpret_cast<BMElem *>(e), e_offset)))
      BM_edge_select_set(&bm, e, true);
  BM_ITER_MESH (f, &iter, &bm, BM_FACES_OF_MESH)
    if (faces.contains(source_id(reinterpret_cast<BMElem *>(f), f_offset)))
      BM_face_select_set(&bm, f, true);
  /* In pure face mode the setters already propagate to vertices and edges and
   * maintain the counts. Vertex, edge and mixed modes still require upward flushing. */
  if (bm.selectmode != SCE_SELECT_FACE) {
    BM_mesh_select_mode_flush(&bm);
  }
  for (BMElem *element : history) {
    if (BM_elem_flag_test(element, BM_ELEM_SELECT)) {
      BM_select_history_store(&bm, element);
    }
  }
}

bool publish(Mesh &mesh, Snapshot candidate, uint64_t expected, std::string *error)
{
  return publish(mesh, std::move(candidate), expected, nullptr, error);
}

bool publish(Mesh &mesh,
             Snapshot candidate,
             uint64_t expected,
             std::shared_ptr<const solid::SplineDisplayCache> spline_cache,
             std::string *error)
{
  if (!mesh.solid_storage || mesh.solid_storage->revision != expected || !candidate.model ||
      expected == std::numeric_limits<uint64_t>::max())
  {
    if (error && error->empty())
      *error = "Analytic source changed before the edit could be committed";
    return false;
  }
  auto &runtime = ensure(*mesh.solid_storage);
  if (!candidate.validation || !candidate.validation->matches(candidate.model)) {
    candidate.validation = candidate.model == runtime.model && runtime.validation ?
                               runtime.validation :
                               solid::ValidatedModel::create(candidate.model, error);
    if (!candidate.validation)
      return false;
  }
  if (candidate.model != runtime.model ||
      (candidate.display_samples && candidate.display_samples != runtime.display_samples))
  {
    runtime.display_samples = std::move(candidate.display_samples);
    runtime.spline_display_cache = std::move(spline_cache);
  }
  runtime.model = std::move(candidate.model);
  runtime.validation = std::move(candidate.validation);
  runtime.selection = solid::normalize_selection(*runtime.model, std::move(candidate.selection));
  runtime.error.clear();
  mesh.solid_storage->revision++;
  return true;
}

bool transform_mesh(Mesh &mesh, const float4x4 &matrix, std::string *error)
{
  if (mesh.runtime->edit_mesh) {
    if (error)
      *error =
          "Use component transforms in Edit Mode, or exit Edit Mode before transforming the "
          "datablock";
    return false;
  }
  auto source = read(mesh, error);
  if (!source)
    return false;
  solid::Selection all;
  for (const auto &v : source->model->vertices)
    all.vertices.push_back(v.id);
  solid::Affine affine;
  for (int i = 0; i < 3; ++i)
    affine.columns[i] = {matrix[i].x, matrix[i].y, matrix[i].z};
  affine.translation = {matrix.location().x, matrix.location().y, matrix.location().z};
  auto transformed = solid::transform_selected(*source->model, std::move(all), affine, error);
  if (!transformed)
    return false;
  Snapshot next{std::make_shared<const solid::Model>(std::move(transformed->model)),
                source->selection,
                source->revision};
  auto display = display_mesh(next, 64, error, display_uses_analytic_normals(mesh));
  if (!display || !publish(mesh, next, source->revision, error))
    return false;
  BKE_mesh_nomain_to_mesh(display.release(), &mesh, nullptr, false);
  return true;
}

bool display_is_flat(const Mesh &mesh)
{
  if (mesh.runtime->edit_mesh) {
    const BMesh &bm = *mesh.runtime->edit_mesh->bm;
    BMIter iter;
    BMFace *face;
    if (!bm.totface)
      return false;
    BM_ITER_MESH (face, &iter, const_cast<BMesh *>(&bm), BM_FACES_OF_MESH) {
      if (BM_elem_flag_test(face, BM_ELEM_SMOOTH))
        return false;
    }
    return true;
  }
  const auto sharp = mesh.attributes().lookup<bool>("sharp_face", AttrDomain::Face);
  if (!mesh.faces_num || !sharp)
    return false;
  for (int i = 0; i < mesh.faces_num; ++i)
    if (!sharp.varray[i])
      return false;
  return true;
}

bool display_uses_analytic_normals(const Mesh &mesh)
{
  if (mesh.runtime->edit_mesh) {
    const BMesh &bm = *mesh.runtime->edit_mesh->bm;
    return !CustomData_has_layer_named(&bm.vdata, CD_PROP_BOOL, ".solid_blender_normals");
  }
  return !mesh.attributes().contains(".solid_blender_normals");
}

bool set_display_shading(Mesh &mesh, const bool smooth, std::string *error, const bool analytic)
{
  if (!analytic) {
    auto attributes = mesh.attributes_for_write();
    attributes.remove("custom_normal");
    if (!attributes.contains(".solid_blender_normals"))
      attributes.add<bool>(".solid_blender_normals", AttrDomain::Point, AttributeInitValue(true));
    mesh_smooth_set(mesh, smooth, true);
    return true;
  }
  std::shared_ptr<const solid::DisplayMesh> samples;
  if (smooth) {
    const auto source = read(mesh, error);
    if (!source)
      return false;
    samples = source->display_samples;
    if (!samples || !samples->has_analytic_normals) {
      auto generated = solid::tessellate(*source->model, 64, error);
      if (!generated)
        return false;
      samples = std::make_shared<const solid::DisplayMesh>(std::move(*generated));
      Runtime &runtime = ensure(*mesh.solid_storage);
      runtime.display_samples = samples;
      runtime.spline_display_cache.reset();
    }
    size_t corners = 0;
    for (const auto &polygon : samples->corner_normals)
      corners += polygon.size();
    if (corners != size_t(mesh.corners_num)) {
      if (error)
        *error = "Solid display topology does not match its analytic normals";
      return false;
    }
  }
  mesh.attributes_for_write().remove(".solid_blender_normals");
  auto normals = mesh.attributes_for_write().lookup_or_add_for_write_span<float3>(
      "custom_normal", AttrDomain::Corner);
  if (smooth) {
    int corner = 0;
    for (const auto &polygon : samples->corner_normals)
      for (const auto &n : polygon)
        normals.span[corner++] = float3(n.x, n.y, n.z);
  }
  else {
    const auto faces = mesh.faces();
    const auto face_normals = mesh.face_normals_true();
    for (const int i : faces.index_range())
      normals.span.slice(faces[i]).fill(face_normals[i]);
  }
  normals.finish();
  mesh_smooth_set(mesh, smooth, true);
  return true;
}

void MeshDeleter::operator()(Mesh *mesh) const
{
  if (mesh)
    BKE_id_free(nullptr, mesh);
}

static bool store_positions(Mesh &mesh, const solid::DisplayMesh &display, std::string *error)
{
  auto positions = mesh.vert_positions_for_write();
  for (const int i : positions.index_range()) {
    const auto &p = display.positions[i];
    const double limit = std::numeric_limits<float>::max();
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        std::abs(p.x) > limit || std::abs(p.y) > limit || std::abs(p.z) > limit)
    {
      if (error)
        *error = "Analytic display exceeds the viewport coordinate range";
      return false;
    }
    positions[i] = float3(p.x, p.y, p.z);
  }
  return true;
}

static bool store_corner_normals(Mesh &mesh, const solid::DisplayMesh &display)
{
  int64_t count = 0;
  for (const auto &polygon : display.corner_normals) {
    count += polygon.size();
  }
  if (count != mesh.corners_num || !count) {
    return false;
  }
  /* Already normalized in the analytic evaluator. Write each output once. */
  auto normals = mesh.attributes_for_write().lookup_or_add_for_write_only_span<float3>(
      "custom_normal", AttrDomain::Corner);
  int i = 0;
  for (const auto &polygon : display.corner_normals) {
    for (const auto &n : polygon) {
      normals.span[i++] = float3(n.x, n.y, n.z);
    }
  }
  normals.finish();
  return true;
}

OwnedMesh display_mesh(const Snapshot &source,
                       int circle_segments,
                       std::string *error,
                       const bool analytic_normals)
{
  if (!source.model)
    return {};
  const bool reuse_samples = source.display_samples && circle_segments == 64 &&
                             source.display_samples->has_analytic_normals == analytic_normals;
  const auto sampled = reuse_samples ? std::optional<solid::DisplayMesh>{} :
                                      solid::tessellate(
                                          *source.model, circle_segments, error, analytic_normals);
  const solid::DisplayMesh *display = reuse_samples ? source.display_samples.get() :
                                     sampled ? &*sampled : nullptr;
  if (!display)
    return {};
  int corners = 0;
  for (const auto &polygon : display->polygons)
    corners += int(polygon.size());
  Vector<int2> edges;
  edges.reserve(display->edges.size() + corners / 2);
  for (const auto &edge : display->edges) {
    edges.append({edge[0], edge[1]});
  }
  Array<int> corner_edges;
  const bool built = build_display_edges(
      display->positions.size(), corners, edges, corner_edges, [&](const auto &add) {
        for (const auto &polygon : display->polygons) {
          for (const int j : IndexRange(polygon.size())) {
            if (!add(polygon[j], polygon[j + 1 == polygon.size() ? 0 : j + 1])) {
              return false;
            }
          }
        }
        return true;
      });
  OwnedMesh mesh(BKE_mesh_new_nomain(
      display->positions.size(), edges.size(), display->polygons.size(), corners));
  if (!store_positions(*mesh, *display, error)) {
    return {};
  }
  mesh->edges_for_write().copy_from(edges);
  if (built) {
    mesh->corner_edges_for_write().copy_from(corner_edges);
  }
  auto offsets = mesh->face_offsets_for_write();
  auto corner_verts = mesh->corner_verts_for_write();
  int offset = 0;
  for (const int i : mesh->faces().index_range()) {
    offsets[i] = offset;
    for (int v : display->polygons[i])
      corner_verts[offset++] = v;
  }
  if (!offsets.is_empty())
    offsets.last() = offset;
  auto attributes = mesh->attributes_for_write();
  auto v_id = attributes.lookup_or_add_for_write_span<int2>(".solid_vertex_id", AttrDomain::Point);
  auto e_id = attributes.lookup_or_add_for_write_span<int2>(".solid_edge_id", AttrDomain::Edge);
  auto f_id = attributes.lookup_or_add_for_write_span<int2>(".solid_face_id", AttrDomain::Face);
  auto v_select = attributes.lookup_or_add_for_write_span<bool>(".select_vert", AttrDomain::Point);
  auto e_select = attributes.lookup_or_add_for_write_span<bool>(".select_edge", AttrDomain::Edge);
  auto f_select = attributes.lookup_or_add_for_write_span<bool>(".select_poly", AttrDomain::Face);
  auto face_dot = attributes.lookup_or_add_for_write_span<bool>(".solid_face_dot",
                                                                AttrDomain::Face);
  face_dot.span.fill(false);
  std::unordered_map<solid::Id, std::vector<int>> face_aliases;
  for (int i = 0; i < int(display->face_source.size()); ++i)
    face_aliases[display->face_source[i]].push_back(i);
  for (const auto &[id, aliases] : face_aliases)
    if (id && !aliases.empty())
      face_dot.span[aliases[aliases.size() / 2]] = true;

  /* Selection membership is queried per display element; avoid rescanning a large
   * face/edge selection for each sampled polygon and boundary. */
  const std::unordered_set<solid::Id> selected_vertices(source.selection.vertices.begin(),
                                                      source.selection.vertices.end());
  const std::unordered_set<solid::Id> selected_edges(source.selection.edges.begin(),
                                                   source.selection.edges.end());
  const std::unordered_set<solid::Id> selected_faces(source.selection.faces.begin(),
                                                   source.selection.faces.end());
  for (const int i : v_id.span.index_range()) {
    v_id.span[i] = split_id(display->vertex_source[i]);
    v_select.span[i] = display->vertex_source[i] &&
                       selected_vertices.contains(display->vertex_source[i]);
  }
  /* Interior triangulation edges have no native ID or selection. */
  e_id.span.drop_front(display->edge_source.size()).fill(int2(0));
  e_select.span.drop_front(display->edge_source.size()).fill(false);
  for (const int i : IndexRange(display->edge_source.size())) {
    e_id.span[i] = split_id(display->edge_source[i]);
    e_select.span[i] = display->edge_source[i] && selected_edges.contains(display->edge_source[i]);
  }
  for (const int i : f_id.span.index_range()) {
    f_id.span[i] = split_id(display->face_source[i]);
    f_select.span[i] = display->face_source[i] && selected_faces.contains(display->face_source[i]);
  }
  if (display->face_patch != display->face_source) {
    auto patch_ids = attributes.lookup_or_add_for_write_span<int2>(".solid_face_patch_id",
                                                                  AttrDomain::Face);
    for (const int i : patch_ids.span.index_range()) {
      patch_ids.span[i] = split_id(display->face_patch[i]);
    }
    patch_ids.finish();
  }
  /* Sampling vertices inherit source edge/face display selection, but retain ID zero:
   * they can never become independent source points when selection is read back. */
  for (size_t i = 0; i < display->edges.size(); ++i) {
    if (display->edge_source[i] && selected_edges.contains(display->edge_source[i])) {
      for (int v : display->edges[i])
        v_select.span[v] = true;
    }
  }
  for (size_t i = 0; i < display->polygons.size(); ++i) {
    if (display->face_source[i] && selected_faces.contains(display->face_source[i])) {
      for (int v : display->polygons[i])
        v_select.span[v] = true;
    }
  }
  v_id.finish();
  e_id.finish();
  f_id.finish();
  v_select.finish();
  e_select.finish();
  f_select.finish();
  face_dot.finish();
  if (!built) {
    mesh_calc_edges(*mesh, true, false);
  }
  if (!analytic_normals) {
    attributes.add<bool>(".solid_blender_normals", AttrDomain::Point, AttributeInitValue(true));
    return mesh;
  }
  store_corner_normals(*mesh, *display);
  return mesh;
}

OwnedMesh budget_display_mesh(const Mesh &mesh, const Snapshot &source)
{
  if (!source.model || !source.display_samples) {
    return {};
  }
  BudgetSamples &shared = *ensure(*mesh.solid_storage).budget;
  const auto &samples = source.display_samples;
  const bool analytic = samples->has_analytic_normals;
  const auto &selection = source.selection;
  std::shared_ptr<Mesh> layout;
  {
    std::lock_guard lock(shared.mutex);
    const auto &stored = shared.layout_selection;
    if (shared.selected == samples && shared.layout && stored.vertices == selection.vertices &&
        stored.edges == selection.edges && stored.faces == selection.faces)
    {
      layout = shared.layout;
    }
  }
  if (layout) {
    OwnedMesh result(BKE_mesh_copy_for_eval(*layout));
    if (!store_positions(*result, *samples, nullptr)) {
      return {};
    }
    result->tag_positions_changed();
    if (!analytic || store_corner_normals(*result, *samples)) {
      return result;
    }
  }
  auto result = display_mesh(source, 64, nullptr, analytic);
  if (result && result->faces_num >= 512 && result->corners_num <= 600000 &&
      result->verts_num <= 200000 && result->edges_num <= 600000)
  {
    /* Copy before the caller adds object-specific materials, shading and UVs. */
    std::shared_ptr<Mesh> fresh(BKE_mesh_copy_for_eval(*result), MeshDeleter{});
    std::lock_guard lock(shared.mutex);
    if (shared.selected == samples) {
      shared.layout = std::move(fresh);
      shared.layout_selection = selection;
    }
  }
  return result;
}

OwnedMesh display_mesh_after_read(Mesh &mesh, Snapshot source, std::string *error)
{
  if (!source.validation ||
      std::ranges::none_of(source.model->surfaces, [](const solid::Surface &surface) {
        return surface.kind == solid::SurfaceKind::BSpline;
      }))
  {
    return display_mesh(source, 64, error);
  }
  std::shared_ptr<const solid::SplineDisplayCache> cache;
  source.display_samples = solid::tessellate_preview(*source.validation, cache, error);
  if (!source.display_samples) {
    return nullptr;
  }
  auto display = display_mesh(source, 64, error);
  if (display) {
    Runtime &runtime = ensure(*mesh.solid_storage);
    runtime.display_samples = std::move(source.display_samples);
    runtime.spline_display_cache = std::move(cache);
  }
  return display;
}

}  // namespace blender::bke::solid_host
