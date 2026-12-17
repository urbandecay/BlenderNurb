/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "extrusion.hh"
#include "id_index.hh"
#include "BLI_vector.hh"
#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <unordered_map>
#include <unordered_set>

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"
#include "DNA_windowmanager_types.h"
#include "DNA_workspace_types.h"

#include "BLI_bit_vector.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_listbase_iterator.hh"
#include "BLI_math_geom.h"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.h"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_string.h"

#include "BKE_attribute.hh"
#include "BKE_context.hh"
#include "BKE_global.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_editmesh_cache.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "BKE_mesh_wrapper.hh"
#include "BKE_object_types.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"
#include "BKE_solid_host.hh"
#include "BKE_unit.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"

#include "ED_mesh.hh"
#include "ED_numinput.hh"
#include "ED_object.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_solid.hh"
#include "ED_transform.hh"
#include "ED_util.hh"
#include "ED_view3d.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"

#include "WM_api.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"

#include "curve_intern.hh"

namespace blender {
namespace ed::solid_editor {

constexpr float solid_bevel_mouse_pixel_margin = 5.0f;

struct AppearanceBackup {
  BMEditMesh *edit;
  std::string active_uv;
  std::string render_uv;

  explicit AppearanceBackup(const Mesh &mesh)
      : edit(BKE_editmesh_copy(mesh.runtime->edit_mesh.get())),
        active_uv(mesh.active_uv_map_name()),
        render_uv(mesh.default_uv_map_name())
  {
    BKE_editmesh_looptris_calc(edit);
  }

  ~AppearanceBackup()
  {
    BKE_editmesh_free_data(edit);
    MEM_delete(edit);
  }
};

static bool has_appearance(const Mesh &mesh)
{
  const BMEditMesh *edit = mesh.runtime->edit_mesh.get();
  return edit && (mesh.totcol > 1 ||
                  CustomData_has_layer(&edit->bm->ldata, CD_PROP_FLOAT2));
}

bool edit_poll(bContext *C)
{
  const Object *object = CTX_data_edit_object(C);
  return object && object->type == OB_MESH && id_cast<const Mesh *>(object->data)->solid_storage;
}

/* A rigid preview must move every vertex of the selected connected pieces.
 * Shared analytic supports need extra handling when the source is committed. */
static bool complete_components(const bke::solid_host::Snapshot &source, bool &shared_support)
{
  const auto &m = *source.model;
  const std::unordered_set<solid::Id> vertices(source.selection.vertices.begin(),
                                               source.selection.vertices.end());
  if (vertices.empty())
    return false;
  std::unordered_map<solid::Id, bool> edges, curves, surfaces;
  auto record_use = [&](auto &map, solid::Id id, bool moving) {
    const auto [it, inserted] = map.emplace(id, moving);
    shared_support |= !inserted && it->second != moving;
  };
  for (const auto &e : m.edges) {
    const bool moving = vertices.contains(e.vertices[0]);
    if (moving != vertices.contains(e.vertices[1]))
      return false;
    record_use(curves, e.curve, moving);
    edges[e.id] = moving;
  }
  for (const auto &f : m.faces) {
    if (f.outer.empty())
      return false;
    const bool moving = edges.at(f.outer.front().edge);
    auto same = [&](const auto &loop) {
      return std::all_of(
          loop.begin(), loop.end(), [&](const auto &use) { return edges.at(use.edge) == moving; });
    };
    if (!same(f.outer) || !std::all_of(f.holes.begin(), f.holes.end(), same))
      return false;
    record_use(surfaces, f.surface, moving);
  }
  for (const auto &surface : m.surfaces) {
    if (!surfaces.contains(surface.id))
      continue;
    for (solid::Id curve : {surface.curve, surface.other_curve})
      if (curve && (!curves.contains(curve) || curves.at(curve) != surfaces.at(surface.id)))
        shared_support = true;
  }
  return true;
}

Session::Session(Object &object, bke::solid_host::Snapshot source)
    : object_(&object), source_(std::move(source)), revision_(source_.revision)
{
  bool shared_support = false;
  const bool complete = source_.selection.vertices.size() == source_.model->vertices.size() ||
                        complete_components(source_, shared_support);
  /* Stored spline and trim geometry can copy a shared support on translation. */
  shared_translation_only_ = complete && shared_support && !solid::validate(*source_.model);
  rigid_selection_ = complete && (!shared_support || shared_translation_only_);
  if (!rigid_selection_ && source_.selection.mode == 4) {
    const auto &model = *source_.model;
    const auto walls = solid::extrusion_cap_wall_surfaces(model, source_.selection);
    if (walls && std::any_of(walls->begin(), walls->end(), [&](solid::Id id) {
          return solid::surface(model, id)->kind == solid::SurfaceKind::Extrusion;
        })) {
      extrusion_cap_translation_ = true;
      return;
    }
    const solid::IdIndex<solid::Vertex> vertices(model.vertices);
    const solid::IdIndex<solid::Edge> edges(model.edges);
    const solid::IdIndex<solid::Curve> curves(model.curves);
    const solid::IdIndex<solid::Surface> surfaces(model.surfaces);
    const std::unordered_set<solid::Id> selected(source_.selection.vertices.begin(),
                                                source_.selection.vertices.end());
    std::unordered_map<solid::Id, int> curve_uses;
    for (const auto &edge : model.edges)
      ++curve_uses[edge.curve];
    for (const auto &edge : model.edges)
      if ((selected.contains(edge.vertices[0]) || selected.contains(edge.vertices[1])) &&
          (curves.at(edge.curve)->kind != solid::CurveKind::Line ||
           curve_uses.at(edge.curve) != 1))
        return;
    for (const auto &face : model.faces) {
      bool affected = false;
      for (const auto &use : face.outer)
        for (auto id : edges.at(use.edge)->vertices)
          affected |= selected.contains(id);
      for (const auto &hole : face.holes)
        for (const auto &use : hole)
          for (auto id : edges.at(use.edge)->vertices)
            affected |= selected.contains(id);
      if (!affected)
        continue;
      if (!face.holes.empty() || face.outer.size() < 3 || face.outer.size() > 4 ||
          surfaces.at(face.surface)->kind != solid::SurfaceKind::Plane) {
        planar_faces_.clear();
        return;
      }
      std::vector<PlanarPoint> points;
      for (const auto &use : face.outer) {
        const auto &edge = *edges.at(use.edge);
        if (curves.at(edge.curve)->kind != solid::CurveKind::Line) {
          planar_faces_.clear();
          return;
        }
        const auto id = edge.vertices[use.reversed ? 1 : 0];
        points.push_back({vertices.at(id)->position, selected.contains(id)});
      }
      planar_faces_.push_back(std::move(points));
    }
  }
}

Session::~Session()
{
  if (partial_cache_)
    BM_mesh_partial_destroy(partial_cache_);
}

std::unique_ptr<Session> Session::begin(bContext *C, std::string *error)
{
  if (!edit_poll(C)) {
    if (error)
      *error = "Enter Edit Mode on an analytic solid sketch";
    return {};
  }
  return begin(*CTX_data_edit_object(C), error);
}

std::unique_ptr<Session> Session::begin(Object &object, std::string *error)
{
  if (object.type != OB_MESH || !id_cast<Mesh *>(object.data)->solid_storage ||
      !id_cast<Mesh *>(object.data)->runtime->edit_mesh)
  {
    if (error) {
      *error = "The transform requires editable analytic solids";
    }
    return {};
  }
  auto source = bke::solid_host::read_edit(*id_cast<Mesh *>(object.data), error);
  if (!source)
    return {};
  return std::unique_ptr<Session>(new Session(object, std::move(*source)));
}

/* Keep mesh transform's existing edit topology when the independently evaluated source
 * produces the same connectivity. Coordinates and analytic normals still come from the
 * current source, so repeated transforms never accumulate display-coordinate drift. */
static bool update_display_vertices(Mesh &mesh,
                                   const solid::DisplayMesh &display,
                                   bool apply,
                                   bool topology_validated = false)
{
  if (!mesh.runtime->edit_mesh)
    return false;
  BMesh *bm = mesh.runtime->edit_mesh->bm;
  if (bm->totvert != display.positions.size() || bm->totface != display.polygons.size())
    return false;
  const int normal_offset = CustomData_get_offset_named(
      &bm->ldata, CD_PROP_FLOAT3, "custom_normal");

  BM_mesh_elem_table_ensure(bm, BM_VERT | BM_FACE);
  BM_mesh_elem_index_ensure(bm, BM_VERT);
  if (!topology_validated) {
    for (const auto &p : display.positions) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          std::abs(p.x) > FLT_MAX || std::abs(p.y) > FLT_MAX || std::abs(p.z) > FLT_MAX)
        return false;
    }
    for (size_t i = 0; i < display.polygons.size(); ++i) {
      BMFace *f = BM_face_at_index(bm, int(i));
      const auto &polygon = display.polygons[i];
      if (f->len != polygon.size() ||
          (normal_offset >= 0 && display.corner_normals[i].size() != polygon.size()))
        return false;
      BMLoop *loop = BM_FACE_FIRST_LOOP(f);
      for (int v : polygon) {
        if (BM_elem_index_get(loop->v) != v)
          return false;
        loop = loop->next;
      }
    }
  }
  if (!apply)
    return true;
  for (size_t i = 0; i < display.positions.size(); ++i) {
    const auto &p = display.positions[i];
    copy_v3_v3(BM_vert_at_index(bm, int(i))->co, float3(p.x, p.y, p.z));
  }
  for (size_t i = 0; normal_offset >= 0 && i < display.polygons.size(); ++i) {
    BMFace *face = BM_face_at_index(bm, int(i));
    float flat_normal[3];
    const bool flat = !BM_elem_flag_test(face, BM_ELEM_SMOOTH);
    if (flat)
      BM_face_calc_normal(face, flat_normal);
    BMLoop *loop = BM_FACE_FIRST_LOOP(face);
    for (const auto &n : display.corner_normals[i]) {
      copy_v3_v3(BM_ELEM_CD_GET_FLOAT_P(loop, normal_offset),
                 flat ? float3(flat_normal) : float3(n.x, n.y, n.z));
      loop = loop->next;
    }
  }
  return true;
}

static void redraw_bevel(bContext *C, Mesh &mesh, bool same_triangles);

/* A bevel can keep the last published edit mesh while the width moves within the
 * same topology. Verify the exact native geometry before touching the displayed vertices.
 * The complete source and display are published when the user confirms. */
class BevelPreview {
  bke::solid_host::Snapshot base_;
  const BMesh *bmesh_;
  std::unordered_map<solid::Id, int> points_;
  std::unordered_map<solid::Id, int> faces_;
  std::unordered_set<solid::Id> sampled_edges_;
  BMPartialUpdate *partial_ = nullptr;
  std::vector<bool> partial_mask_;
  std::unordered_set<solid::Id> previous_faces_;

  static bool same_loop(const std::vector<solid::Coedge> &a, const std::vector<solid::Coedge> &b)
  {
    const auto same_use = [](const solid::Coedge &a, const solid::Coedge &b) {
      return a.edge == b.edge && a.reversed == b.reversed &&
             a.parameter_curve == b.parameter_curve && a.parameter_tolerance == b.parameter_tolerance;
    };
    if (a.size() != b.size()) {
      return false;
    }
    if (a.empty()) {
      return true;
    }
    const auto start = std::ranges::find_if(b, [&](const auto &use) { return same_use(a[0], use); });
    return start != b.end() && std::equal(start, b.end(), a.begin(), same_use) &&
           std::equal(b.begin(), start, a.end() - (start - b.begin()), same_use);
  }

  /* Tessellate the exact moving patches with the normal edit-cage sampler.
   * Keep the existing cage only when the original samples, connectivity and
   * source identities prove a one-to-one correspondence. */
  static std::optional<solid::DisplayMesh> patch_samples(
      const solid::Model &model, const std::unordered_set<solid::Id> &patches, bool analytic)
  {
    solid::Model local;
    local.next_id = model.next_id;
    std::unordered_set<solid::Id> vertices, edges, curves, surfaces;
    for (const auto &face : model.faces) {
      if (!patches.contains(face.id)) {
        continue;
      }
      if (face.group || !face.holes.empty()) {
        return {};
      }
      local.faces.push_back(face);
      surfaces.insert(face.surface);
      for (const auto &use : face.outer) {
        edges.insert(use.edge);
      }
    }
    for (const auto &s : model.surfaces) {
      if (surfaces.contains(s.id)) {
        if (s.kind == solid::SurfaceKind::Ruled) {
          curves.insert(s.curve);
          curves.insert(s.other_curve);
        }
        else if (s.kind != solid::SurfaceKind::Plane) {
          return {};
        }
        local.surfaces.push_back(s);
      }
    }
    for (const auto &edge : model.edges) {
      if (edges.contains(edge.id)) {
        local.edges.push_back(edge);
        vertices.insert(edge.vertices.begin(), edge.vertices.end());
        curves.insert(edge.curve);
      }
    }
    for (const auto &curve : model.curves) {
      if (curves.contains(curve.id)) {
        if (curve.kind != solid::CurveKind::Line &&
            curve.kind != solid::CurveKind::RationalQuadratic)
        {
          return {};
        }
        local.curves.push_back(curve);
      }
    }
    for (const auto &vertex : model.vertices) {
      if (vertices.contains(vertex.id)) {
        local.vertices.push_back(vertex);
      }
    }
    return solid::tessellate(local, 64, nullptr, analytic);
  }

  using Positions = std::vector<std::pair<int, float3>>;

  bool update_patches(BMesh &bm,
                      const solid::Model &after,
                      const std::unordered_set<solid::Id> &patches,
                      Positions &positions,
                      std::optional<solid::DisplayMesh> &patch,
                      std::vector<int> &polygons) const
  {
    const auto &samples = *base_.display_samples;
    const auto reference = patch_samples(*base_.model, patches, samples.has_analytic_normals);
    if (!reference) {
      return false;
    }
    patch = patch_samples(after, patches, samples.has_analytic_normals);
    if (!patch || reference->face_patch != patch->face_patch ||
        reference->vertex_source != patch->vertex_source || reference->edges != patch->edges ||
        reference->edge_source != patch->edge_source || reference->polygons != patch->polygons)
    {
      return false;
    }
    for (size_t i = 0; i < samples.face_patch.size(); ++i) {
      if (patches.contains(samples.face_patch[i])) {
        polygons.push_back(int(i));
      }
    }
    if (polygons.size() != patch->polygons.size() ||
        (samples.has_analytic_normals && patch->corner_normals.size() != polygons.size()))
    {
      return false;
    }
    std::vector<int> mapped(patch->positions.size(), -1);
    BM_mesh_elem_index_ensure(&bm, BM_VERT);
    for (size_t i = 0; i < polygons.size(); ++i) {
      const int index = polygons[i];
      const auto &poly = samples.polygons[index];
      BMFace *face = BM_face_at_index(&bm, index);
      if (samples.face_patch[index] != patch->face_patch[i] ||
          poly.size() != patch->polygons[i].size() || face->len != poly.size() ||
          (samples.has_analytic_normals && patch->corner_normals[i].size() != poly.size()))
      {
        return false;
      }
      BMLoop *loop = BM_FACE_FIRST_LOOP(face);
      for (size_t j = 0; j < poly.size(); ++j, loop = loop->next) {
        const int local = patch->polygons[i][j], global = poly[j];
        if (BM_elem_index_get(loop->v) != global ||
            reference->positions[local] != samples.positions[global] ||
            reference->vertex_source[local] != samples.vertex_source[global] ||
            (mapped[local] != -1 && mapped[local] != global))
        {
          return false;
        }
        mapped[local] = global;
      }
    }
    /* Original source vertices were already checked above. Only the additional
     * samples on curves and in ruled faces need a second set of positions. */
    for (size_t i = 0; i < mapped.size(); ++i) {
      if (mapped[i] == -1) {
        return false;
      }
      if (patch->vertex_source[i]) {
        continue;
      }
      const auto p = patch->positions[i];
      const float3 value(p.x, p.y, p.z);
      if (!std::isfinite(value.x) || !std::isfinite(value.y) || !std::isfinite(value.z)) {
        return false;
      }
      if (value != float3(BM_vert_at_index(&bm, mapped[i])->co)) {
        positions.emplace_back(mapped[i], value);
      }
    }
    return true;
  }

 public:
  BevelPreview(bke::solid_host::Snapshot base, const BMesh &bmesh)
      : base_(std::move(base)), bmesh_(&bmesh)
  {
    const solid::DisplayMesh &samples = *base_.display_samples;
    for (size_t i = 0; i < samples.vertex_source.size(); ++i) {
      if (samples.vertex_source[i]) {
        points_.emplace(samples.vertex_source[i], i);
      }
    }
    for (size_t i = 0; i < samples.face_patch.size(); ++i) {
      const auto [item, inserted] = faces_.emplace(samples.face_patch[i], i);
      if (!inserted) {
        item->second = -1;
      }
    }
    std::unordered_set<solid::Id> single_edges;
    for (const solid::Id id : samples.edge_source) {
      if (!single_edges.insert(id).second) {
        sampled_edges_.insert(id);
      }
    }
  }

  ~BevelPreview()
  {
    if (partial_) {
      BM_mesh_partial_destroy(partial_);
    }
  }

  bool update(bContext *C, Mesh &mesh, const solid::EditResult &candidate, bool rounded)
  {
    const solid::Model &before = *base_.model;
    const solid::Model &after = candidate.model;
    const solid::Selection &selection = candidate.selection;
    if (selection.mode != base_.selection.mode || selection.active != base_.selection.active ||
        !std::ranges::is_permutation(selection.vertices, base_.selection.vertices) ||
        !std::ranges::is_permutation(selection.edges, base_.selection.edges) ||
        !std::ranges::is_permutation(selection.faces, base_.selection.faces) ||
        before.vertices.size() != after.vertices.size() ||
        before.edges.size() != after.edges.size() || before.faces.size() != after.faces.size() ||
        !mesh.runtime->edit_mesh || mesh.runtime->edit_mesh->bm != bmesh_)
    {
      return false;
    }
    BMesh &bm = *mesh.runtime->edit_mesh->bm;
    const solid::DisplayMesh &samples = *base_.display_samples;
    if (bm.totvert != samples.positions.size() || bm.totface != samples.polygons.size()) {
      return false;
    }
    BM_mesh_elem_table_ensure(&bm, BM_VERT | BM_FACE);
    const solid::IdIndex<solid::Vertex> vertices(after.vertices);
    std::unordered_set<solid::Id> moved;
    std::vector<std::pair<int, float3>> positions;
    for (const solid::Vertex &v : before.vertices) {
      if (!vertices.contains(v.id) || !points_.contains(v.id)) {
        return false;
      }
      const solid::Vec3 p = vertices.at(v.id)->position;
      if (v.position != p) {
        moved.insert(v.id);
      }
      const int index = points_.at(v.id);
      const float3 next(p.x, p.y, p.z);
      if (!std::isfinite(next.x) || !std::isfinite(next.y) || !std::isfinite(next.z)) {
        return false;
      }
      if (next != float3(BM_vert_at_index(&bm, index)->co)) {
        positions.emplace_back(index, next);
      }
    }
    const solid::IdIndex<solid::Edge> edges(after.edges);
    const solid::IdIndex<solid::Curve> old_curves(before.curves), curves(after.curves);
    std::unordered_set<solid::Id> changed_edges;
    for (const solid::Edge &old : before.edges) {
      if (!edges.contains(old.id)) {
        return false;
      }
      const solid::Edge &edge = *edges.at(old.id);
      if (old.vertices != edge.vertices) {
        return false;
      }
      const solid::Curve &a = *old_curves.at(old.curve), &b = *curves.at(edge.curve);
      if (old.start == edge.start && old.end == edge.end && a == b &&
          !moved.contains(edge.vertices[0]) && !moved.contains(edge.vertices[1]))
      {
        continue;
      }
      if (!rounded && (a.kind != solid::CurveKind::Line || b.kind != solid::CurveKind::Line ||
                       sampled_edges_.contains(edge.id)))
      {
        return false;
      }
      changed_edges.insert(edge.id);
    }
    const solid::IdIndex<solid::Face> faces(after.faces);
    const solid::IdIndex<solid::Surface> old_surfaces(before.surfaces), surfaces(after.surfaces);
    std::unordered_set<solid::Id> changed_faces;
    std::vector<std::pair<int, float3>> normals;
    for (const solid::Face &old : before.faces) {
      if (!faces.contains(old.id)) {
        return false;
      }
      const solid::Face &face = *faces.at(old.id);
      if (old.group != face.group || old.orientation != face.orientation ||
          !same_loop(old.outer, face.outer) ||
          !std::ranges::equal(old.holes, face.holes, same_loop))
      {
        return false;
      }
      const solid::Surface &a = *old_surfaces.at(old.surface), &b = *surfaces.at(face.surface);
      const auto geometry_changed = [&](const auto &loop) {
        return std::ranges::any_of(loop, [&](const auto &use) {
          return changed_edges.contains(use.edge);
        });
      };
      const bool changed = a != b || geometry_changed(face.outer) ||
                           std::ranges::any_of(face.holes, geometry_changed);
      if (!changed && !previous_faces_.contains(face.id)) {
        for (const solid::Id id : {a.curve, a.other_curve}) {
          if (id && (!curves.contains(id) || *old_curves.at(id) != *curves.at(id))) {
            return false;
          }
        }
        continue;
      }
      if (rounded) {
        changed_faces.insert(face.id);
        continue;
      }
      const auto index = faces_.find(face.id);
      if (a.kind != solid::SurfaceKind::Plane || b.kind != solid::SurfaceKind::Plane ||
          index == faces_.end() || index->second < 0 || !face.holes.empty() ||
          samples.polygons[index->second].size() != face.outer.size())
      {
        return false;
      }
      for (const solid::Coedge &use : face.outer) {
        if (curves.at(edges.at(use.edge)->curve)->kind != solid::CurveKind::Line) {
          return false;
        }
      }
      solid::Vec3 normal = solid::cross(b.u, b.v);
      const double length = solid::length(normal);
      if (!(length > 0) || !std::isfinite(length)) {
        return false;
      }
      normal = normal / length * face.orientation;
      normals.emplace_back(index->second, float3(normal.x, normal.y, normal.z));
      if (changed) {
        changed_faces.insert(face.id);
      }
    }
    std::optional<solid::DisplayMesh> patch;
    std::vector<int> polygons;
    if (rounded && !update_patches(bm, after, changed_faces, positions, patch, polygons)) {
      return false;
    }
    BitVector<> mask(bm.totvert, false);
    std::vector<bool> dirty(bm.totvert, false);
    for (const auto &[index, position] : positions) {
      mask[index].set();
      dirty[index] = true;
    }
    if (!partial_ || dirty != partial_mask_) {
      if (partial_) {
        BM_mesh_partial_destroy(partial_);
      }
      partial_ = BM_mesh_partial_create_from_verts(bm, {true, true}, mask, int(positions.size()));
      partial_mask_ = std::move(dirty);
    }
    for (const auto &[index, position] : positions) {
      copy_v3_v3(BM_vert_at_index(&bm, index)->co, position);
    }
    const int normal_offset = CustomData_get_offset_named(&bm.ldata, CD_PROP_FLOAT3, "custom_normal");
    for (const auto &[index, normal] : normals) {
      if (normal_offset < 0) {
        break;
      }
      BMFace *face = BM_face_at_index(&bm, index);
      float3 value = normal;
      if (!BM_elem_flag_test(face, BM_ELEM_SMOOTH)) {
        BM_face_calc_normal(face, value);
      }
      BMLoop *loop = BM_FACE_FIRST_LOOP(face);
      do {
        copy_v3_v3(BM_ELEM_CD_GET_FLOAT_P(loop, normal_offset), value);
      } while ((loop = loop->next) != BM_FACE_FIRST_LOOP(face));
    }
    if (normal_offset >= 0 && patch && patch->has_analytic_normals) {
      for (size_t i = 0; i < polygons.size(); ++i) {
        BMFace *face = BM_face_at_index(&bm, polygons[i]);
        BMLoop *loop = BM_FACE_FIRST_LOOP(face);
        const bool flat = !BM_elem_flag_test(face, BM_ELEM_SMOOTH);
        float flat_normal[3];
        if (flat) {
          BM_face_calc_normal(face, flat_normal);
        }
        for (const auto &n : patch->corner_normals[i]) {
          copy_v3_v3(BM_ELEM_CD_GET_FLOAT_P(loop, normal_offset),
                     flat ? float3(flat_normal) : float3(n.x, n.y, n.z));
          loop = loop->next;
        }
      }
    }
    previous_faces_ = std::move(changed_faces);
    /* The cage topology can be stable even when a polygon changes its
     * diagonal. Only reuse GPU indices if the affected triangles still match. */
    BMEditMesh &edit = *mesh.runtime->edit_mesh;
    const bool have_triangles = !edit.looptris.is_empty();
    Vector<std::array<BMLoop *, 3>> triangles;
    const auto collect = [&]() {
      Vector<std::array<BMLoop *, 3>> result;
      for (BMFace *f : partial_->faces) {
        const int offset = BM_elem_index_get(BM_FACE_FIRST_LOOP(f)) - 2 * BM_elem_index_get(f);
        result.extend(edit.looptris.as_span().slice(offset, f->len - 2));
      }
      return result;
    };
    if (have_triangles) {
      BM_mesh_elem_index_ensure(&bm, BM_LOOP | BM_FACE);
      triangles = collect();
    }
    BKE_editmesh_looptris_and_normals_calc_with_partial(&edit, partial_);
    redraw_bevel(C, mesh, have_triangles && triangles == collect());
    return true;
  }
};

/* Invert the affine frame of conic sweeps so a new sample of the actual surface
 * interpolates between old angular and axial coordinates rather than their chords. */
struct CylinderUVChart {
  solid::Vec3 origin;
  std::array<solid::Vec3, 3> inverse;
  double radius, height;

  static std::optional<CylinderUVChart> from_face(const solid::Model &model,
                                                  const solid::Face &face)
  {
    const solid::Surface &surface = *solid::surface(model, face.surface);
    solid::Vec3 origin = surface.origin, u = surface.u, v = surface.v, w = surface.w;
    if (surface.kind == solid::SurfaceKind::Extrusion) {
      const solid::Curve &curve = *solid::curve(model, surface.curve);
      if (curve.kind != solid::CurveKind::Conic) {
        return {};
      }
      origin = curve.origin;
      u = curve.u;
      v = curve.v;
      w = surface.u;
    }
    else if (surface.kind != solid::SurfaceKind::Cylinder) {
      return {};
    }
    const solid::Vec3 x = cross(v, w), y = cross(w, u), z = cross(u, v);
    const double determinant = dot(u, x);
    if (determinant == 0 || !std::isfinite(determinant)) {
      return {};
    }
    const double radius = std::sqrt(length(u) * length(v)), height = length(w);
    if (!(radius > 0 && height > 0 && std::isfinite(radius) && std::isfinite(height))) {
      return {};
    }
    return CylinderUVChart{
        origin, {x / determinant, y / determinant, z / determinant}, radius, height};
  }

  float3 project(const float3 &point) const
  {
    const solid::Vec3 p = solid::Vec3{point.x, point.y, point.z} - origin;
    return {float(radius * std::atan2(dot(p, inverse[1]), dot(p, inverse[0]))),
            float(height * dot(p, inverse[2])),
            0.0f};
  }

  double period() const
  {
    return 2 * std::numbers::pi * radius;
  }
};

struct FaceAppearance {
  struct SourceCoordinates {
    solid::Vec3 origin;
    std::array<solid::Vec3, 3> inverse_rows;
  };

  solid::Id source;
  bool inherit_uv = true;
  std::optional<SourceCoordinates> source_coordinates = std::nullopt;
  /** Signed source axes in a recharted spherical support, numbered from one. */
  std::optional<std::array<int, 3>> sphere_axes = std::nullopt;
  bool new_face = false;

  float3 source_point(const float3 &point) const
  {
    if (!source_coordinates) {
      return point;
    }
    const auto &transform = *source_coordinates;
    const auto &axes = transform.inverse_rows;
    const solid::Vec3 p{point.x, point.y, point.z};
    const solid::Vec3 q = p - transform.origin;
    return float3(
        solid::dot(q, axes[0]), solid::dot(q, axes[1]), solid::dot(q, axes[2]));
  }
};

static std::unordered_map<solid::Id, FaceAppearance> appearance_faces(
    const solid::Model &source,
    const solid::Model &result,
    const FaceOrigins *origins,
    std::span<const solid::EditedFaceSource> edited_faces)
{
  std::unordered_map<solid::Id, FaceAppearance> faces;
  if (origins) {
    for (const auto &[face, origin] : *origins) {
      faces.emplace(face, FaceAppearance{origin});
    }
    return faces;
  }
  const solid::IdIndex<solid::Face> source_faces(source.faces), result_faces(result.faces);
  const solid::IdIndex<solid::Surface> source_surfaces(source.surfaces),
      result_surfaces(result.surfaces);
  const solid::IdIndex<solid::Curve> source_curves(source.curves), result_curves(result.curves);
  const auto same_curve = [&](solid::Id id) {
    return id == 0 || (source_curves.contains(id) && result_curves.contains(id) &&
                       *source_curves.at(id) == *result_curves.at(id));
  };
  for (const solid::Face &face : result.faces) {
    if (!source_faces.contains(face.id)) {
      continue;
    }
    const solid::Surface &before = *source_surfaces.at(source_faces.at(face.id)->surface);
    const solid::Surface &after = *result_surfaces.at(face.surface);
    const bool same_support = before == after && same_curve(before.curve) &&
                              same_curve(before.other_curve);
    faces.emplace(face.id, FaceAppearance{face.id, same_support});
  }
  for (const solid::EditedFaceSource &face : edited_faces) {
    if (!source_faces.contains(face.source) || !result_faces.contains(face.face)) {
      continue;
    }
    FaceAppearance mapping{face.source, false};
    mapping.new_face = face.face != face.source;
    if (face.placement) {
      const auto &[a, b, c] = face.placement->columns;
      const solid::Vec3 x = solid::cross(b, c);
      const double determinant = solid::dot(a, x);
      if (determinant != 0 && std::isfinite(determinant)) {
        mapping.inherit_uv = true;
        mapping.source_coordinates = FaceAppearance::SourceCoordinates{
            face.placement->translation,
            {x / determinant, solid::cross(c, a) / determinant, solid::cross(a, b) / determinant}};
      }
    }
    faces.insert_or_assign(face.face, mapping);
  }
  return faces;
}

struct AppearanceChart {
  double u_origin = 0, v_origin = 0;
  double u_span = 1, v_span = 1;
  double period = 0;

  static std::optional<AppearanceChart> for_surface(const solid::Surface &surface)
  {
    if (surface.kind == solid::SurfaceKind::Sphere || surface.kind == solid::SurfaceKind::Cone) {
      return AppearanceChart{0, 0, 1, 1, 2 * std::numbers::pi};
    }
    if (surface.kind == solid::SurfaceKind::BSpline && surface.spline) {
      if (const auto domain = solid::spline_domain(*surface.spline)) {
        const auto &[u, v] = *domain;
        const double width = u.max - u.min, height = v.max - v.min;
        if (width > 0 && height > 0 && std::isfinite(width) && std::isfinite(height)) {
          return AppearanceChart{u.min, v.min, width, height, 0};
        }
      }
    }
    return std::nullopt;
  }

  float3 project(const std::array<double, 2> &uv) const
  {
    const double u = (uv[0] - u_origin) / u_span;
    return float3(period > 0 ? std::remainder(u, period) : u, (uv[1] - v_origin) / v_span, 0);
  }
};

/* The edit mesh may have been saved by an earlier build or reordered since
 * tessellation. Use the cached chart only after matching the physical face and
 * every current polygon corner to its sample. Match the cyclic loop order even
 * when BMesh starts its loop at a different corner. */
static std::optional<size_t> match_polygon_samples(const BMFace &face,
                                                   const solid::DisplayMesh &samples,
                                                   size_t polygon)
{
  if (polygon >= samples.polygons.size() || samples.polygons[polygon].size() != size_t(face.len)) {
    return std::nullopt;
  }
  const std::vector<int> &vertices = samples.polygons[polygon];
  const auto matches_corner = [&](const BMLoop &loop, size_t index) {
    const solid::Vec3 p = samples.positions[vertices[index]];
    return float3(loop.v->co) == float3(p.x, p.y, p.z);
  };
  const BMLoop *first = BM_FACE_FIRST_LOOP(&face);
  std::optional<size_t> match;
  for (size_t i = 0; i < vertices.size(); ++i) {
    if (!matches_corner(*first, i)) {
      continue;
    }
    const BMLoop *loop = first->next;
    size_t steps = 1;
    for (; steps < vertices.size(); ++steps, loop = loop->next) {
      if (!matches_corner(*loop, (i + steps) % vertices.size())) {
        break;
      }
    }
    if (steps == vertices.size()) {
      if (match) {
        return std::nullopt;
      }
      match = i;
    }
  }
  return match;
}

static std::optional<std::array<int, 3>> sphere_chart_axes(const solid::Surface &before,
                                                         const solid::Surface &after)
{
  if (before.kind != solid::SurfaceKind::Sphere || after.kind != solid::SurfaceKind::Sphere ||
      before.origin != after.origin)
  {
    return {};
  }
  const std::array original_axes{before.u, before.v, before.w};
  const std::array new_axes{after.u, after.v, after.w};
  std::array<int, 3> result{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      if (original_axes[i] == new_axes[j]) {
        result[i] = j + 1;
        break;
      }
      if (original_axes[i] == new_axes[j] * -1) {
        result[i] = -(j + 1);
        break;
      }
    }
    if (!result[i]) {
      return {};
    }
  }
  return result;
}

static solid::Vec3 sphere_direction(const std::array<double, 2> &uv,
                                    const std::array<int, 3> &axes)
{
  const double radial = std::cos(uv[1]);
  const solid::Vec3 current{radial * std::cos(uv[0]),
                           radial * std::sin(uv[0]),
                           std::sin(uv[1])};
  solid::Vec3 original;
  for (int i = 0; i < 3; ++i) {
    const int axis = axes[i];
    original[i] = current[std::abs(axis) - 1] * (axis > 0 ? 1 : -1);
  }
  return original;
}

struct SphericalTextureMap {
  int polar_axis;
  double2 origin, value, u_rate, v_rate;
  double error;

  static std::optional<double2> parameter(solid::Vec3 q, const int polar_axis)
  {
    const double x = q[(polar_axis + 1) % 3];
    const double y = q[(polar_axis + 2) % 3];
    const double radial = std::hypot(x, y);
    if (radial <= 64 * std::numeric_limits<double>::epsilon()) {
      return {};
    }
    return double2(std::atan2(y, x), std::atan2(q[polar_axis], radial));
  }

  double2 evaluate(const double2 uv) const
  {
    const double2 offset = uv - origin;
    return value + u_rate * offset.x + v_rate * offset.y;
  }
};

/* A painted angular UV map can be affine in a different spherical chart
 * than the current trim. Verify the affine map against the original loops.
 * Arbitrary painted data continues to use the source triangles. */
static std::optional<SphericalTextureMap> fit_spherical_texture(
    const std::vector<std::pair<solid::Vec3, double2>> &samples)
{
  std::optional<SphericalTextureMap> best;
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<std::pair<double2, double2>> values;
    values.reserve(samples.size());
    double scale = 1;
    for (const auto &[direction, uv] : samples) {
      if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) {
        return {};
      }
      if (const auto parameter = SphericalTextureMap::parameter(direction, axis)) {
        values.emplace_back(*parameter, uv);
        scale = std::max({scale, std::abs(uv.x), std::abs(uv.y)});
      }
    }
    if (values.size() < 4) {
      continue;
    }
    const auto &[origin, value] = values.front();
    const auto delta = [&](const auto &pair) { return pair.first - origin; };
    const auto first = std::ranges::max_element(values, {}, [&](const auto &pair) {
      return math::length_squared(delta(pair));
    });
    const double2 a = delta(*first);
    const auto area = [&](const auto &pair) {
      const double2 b = delta(pair);
      return a.x * b.y - a.y * b.x;
    };
    const auto second = std::ranges::max_element(values, {}, [&](const auto &pair) {
      return std::abs(area(pair));
    });
    const double determinant = area(*second);
    if (std::abs(determinant) <= 1e-10) {
      continue;
    }
    const double2 b = delta(*second);
    const double2 da = first->second - value, db = second->second - value;
    SphericalTextureMap candidate{axis,
                                  origin,
                                  value,
                                  (da * b.y - db * a.y) / determinant,
                                  (db * a.x - da * b.x) / determinant,
                                  0};
    for (const auto &[parameter, uv] : values) {
      const double2 offset = candidate.evaluate(parameter) - uv;
      candidate.error = std::max({candidate.error, std::abs(offset.x), std::abs(offset.y)});
    }
    if (candidate.error <= 6e-6 * scale && (!best || candidate.error < best->error)) {
      best = candidate;
    }
  }
  return best;
}

/* Appearance lives on the editable display mesh. Sample only the original face
 * identified by native topology or editing ancestry, including on shared supports. */
static void transfer_appearance(const BMEditMesh &edit,
                                StringRef active_uv,
                                StringRef render_uv,
                                bke::solid_host::Snapshot &source_snapshot,
                                const solid::Model &result_model,
                                const FaceOrigins *origins,
                                std::span<const solid::EditedFaceSource> edited_faces,
                                const solid::DisplayMesh &samples,
                                Mesh &result)
{
  BMesh &bm = *edit.bm;
  const solid::Model &source_model = *source_snapshot.model;
  const int uv_count = CustomData_number_of_layers(&bm.ldata, CD_PROP_FLOAT2);
  auto mappings = appearance_faces(source_model, result_model, origins, edited_faces);
  const int patch_offset = CustomData_get_offset_named(
      &bm.pdata, CD_PROP_INT32_2D, ".solid_face_patch_id");
  const int id_offset = patch_offset >= 0 ? patch_offset :
      CustomData_get_offset_named(&bm.pdata, CD_PROP_INT32_2D, ".solid_face_id");
  if (id_offset < 0) {
    return;
  }
  const auto native_face_id = [&](const BMFace &face) {
    const int2 &value = *static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(&face, id_offset));
    return uint64_t(uint32_t(value.x)) | (uint64_t(uint32_t(value.y)) << 32);
  };
  struct Triangle {
    std::array<BMLoop *, 3> loops;
    std::array<float3, 3> points;
  };
  struct SourceFace {
    std::vector<Triangle> triangles;
    std::optional<CylinderUVChart> chart;
    std::optional<AppearanceChart> native_chart;
    std::vector<std::optional<SphericalTextureMap>> sphere_textures;
    std::unique_ptr<BVHTree, decltype(&BLI_bvhtree_free)> tree{nullptr, BLI_bvhtree_free};
    int material = 0;
    bool varying_material = false;
    bool has_polygon = false;
    bool planar = false;
    bool need_samples = false;
    bool spherical = false;

    float3 project(const float3 &point) const
    {
      return chart ? chart->project(point) : point;
    }

    float3 unwrap(float3 point, const float3 &reference) const
    {
      const double turn = period();
      if (turn > 0) {
        point.x = float(reference.x + std::remainder(double(point.x) - reference.x, turn));
      }
      return point;
    }

    double period() const
    {
      return use_chart_triangles() ? native_chart->period : chart ? chart->period() : 0;
    }

    bool use_chart_triangles() const
    {
      return native_chart && !spherical;
    }
  };
  std::unordered_map<solid::Id, SourceFace> sources;
  const solid::IdIndex<solid::Face> native_faces(source_model.faces);
  const solid::IdIndex<solid::Face> result_faces(result_model.faces);
  const solid::IdIndex<solid::Surface> source_surfaces(source_model.surfaces),
      result_surfaces(result_model.surfaces);
  const solid::IdIndex<solid::Curve> source_curves(source_model.curves),
      result_curves(result_model.curves);
  const auto same_chart = [&](solid::Surface before, solid::Surface after) {
    const auto same_profile = [&](solid::Id a, solid::Id b) {
      if (!a || !b) {
        return a == b;
      }
      solid::Curve first = *source_curves.at(a), second = *result_curves.at(b);
      first.id = second.id = 0;
      return first == second;
    };
    if (!same_profile(before.curve, after.curve) ||
        !same_profile(before.other_curve, after.other_curve))
    {
      return false;
    }
    before.curve = after.curve = before.other_curve = after.other_curve = 0;
    before.id = after.id = 0;
    return before == after;
  };
  for (auto &[face, mapping] : mappings) {
    const auto [entry, inserted] = sources.try_emplace(mapping.source);
    entry->second.need_samples |= mapping.inherit_uv;
    if (inserted && native_faces.contains(mapping.source)) {
      const solid::Face &original = *native_faces.at(mapping.source);
      const solid::Surface &surface = *source_surfaces.at(original.surface);
      entry->second.planar = surface.kind == solid::SurfaceKind::Plane;
      entry->second.spherical = surface.kind == solid::SurfaceKind::Sphere;
      if (!entry->second.planar) {
        entry->second.chart = CylinderUVChart::from_face(source_model, original);
        if (!samples.corner_parameters.empty()) {
          entry->second.native_chart = AppearanceChart::for_surface(surface);
        }
      }
    }
    if (entry->second.native_chart && mapping.inherit_uv) {
      const solid::Surface &before = *source_surfaces.at(native_faces.at(mapping.source)->surface);
      if (mapping.source_coordinates || !result_faces.contains(face)) {
        entry->second.native_chart.reset();
      }
      else {
        const solid::Surface &after = *result_surfaces.at(result_faces.at(face)->surface);
        if (!same_chart(before, after)) {
          mapping.sphere_axes = sphere_chart_axes(before, after);
          if (!mapping.sphere_axes) {
            entry->second.native_chart.reset();
          }
        }
      }
    }
  }
  for (size_t i = 0; i < samples.corner_parameters.size(); ++i) {
    const auto mapping = mappings.find(samples.face_patch[i]);
    if (mapping == mappings.end() || !mapping->second.inherit_uv) {
      continue;
    }
    auto &chart = sources.at(mapping->second.source).native_chart;
    const auto &parameters = samples.corner_parameters[i];
    if (chart && (parameters.size() != samples.polygons[i].size() ||
                  !std::ranges::all_of(parameters, [&](const auto &uv) {
                    const float3 p = chart->project(uv);
                    return std::isfinite(p.x) && std::isfinite(p.y);
                  })))
    {
      chart.reset();
    }
  }
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    const auto found = sources.find(native_face_id(*face));
    if (found == sources.end()) {
      continue;
    }
    SourceFace &entry = found->second;
    entry.varying_material |= entry.has_polygon && entry.material != face->mat_nr;
    entry.material = face->mat_nr;
    entry.has_polygon = true;
  }
  std::unordered_map<const BMLoop *, std::array<double, 2>> source_parameters;
  if (std::ranges::any_of(sources, [&](const auto &entry) {
        return entry.second.native_chart && entry.second.need_samples &&
               (uv_count || entry.second.varying_material);
      }))
  {
    if (!source_snapshot.display_samples) {
      if (auto sampled = solid::tessellate(source_model, 64, nullptr, samples.has_analytic_normals))
      {
        source_snapshot.display_samples =
            std::make_shared<const solid::DisplayMesh>(std::move(*sampled));
      }
    }
    const auto *original = source_snapshot.display_samples.get();
    BM_mesh_elem_index_ensure(&bm, BM_FACE);
    BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
      const auto found = sources.find(native_face_id(*face));
      if (found == sources.end() || !found->second.native_chart ||
          (!uv_count && !found->second.varying_material))
      {
        continue;
      }
      SourceFace &entry = found->second;
      const size_t i = size_t(BM_elem_index_get(face));
      const auto start = original && i < original->corner_parameters.size() &&
                                 original->face_patch[i] == found->first &&
                                 original->corner_parameters[i].size() == size_t(face->len) ?
                             match_polygon_samples(*face, *original, i) :
                             std::nullopt;
      if (!start) {
        entry.native_chart.reset();
        continue;
      }
      const auto &parameters = original->corner_parameters[i];
      const BMLoop *loop = BM_FACE_FIRST_LOOP(face);
      for (size_t j = 0; j < parameters.size(); ++j, loop = loop->next) {
        const auto &parameter = parameters[(*start + j) % parameters.size()];
        const float3 p = entry.native_chart->project(parameter);
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
          entry.native_chart.reset();
          break;
        }
        source_parameters.emplace(loop, parameter);
      }
    }
  }
  const auto add_triangle = [&](SourceFace &entry, const std::array<BMLoop *, 3> &loops) {
    const auto project = [&](const BMLoop *loop) {
      return entry.use_chart_triangles() ?
                 entry.native_chart->project(source_parameters.at(loop)) :
                                  entry.project(float3(loop->v->co));
    };
    const float3 a = project(loops[0]);
    const float3 b = entry.unwrap(project(loops[1]), a);
    const float3 c = entry.unwrap(project(loops[2]), a);
    if (!entry.use_chart_triangles() || math::cross(b - a, c - a).z != 0) {
      entry.triangles.push_back({loops, {a, b, c}});
    }
  };
  if (uv_count || std::ranges::any_of(sources, [](const auto &entry) {
        return entry.second.varying_material;
      }))
  {
    for (const std::array<BMLoop *, 3> &loops : edit.looptris) {
      const auto found = sources.find(native_face_id(*loops[0]->f));
      if (found != sources.end() && found->second.need_samples &&
          (uv_count || found->second.varying_material))
      {
        add_triangle(found->second, loops);
      }
    }
    std::unordered_set<solid::Id> degenerate_charts;
    for (auto &[id, entry] : sources) {
      if (entry.use_chart_triangles() && entry.need_samples && entry.triangles.empty()) {
        entry.native_chart.reset();
        degenerate_charts.insert(id);
      }
    }
    if (!degenerate_charts.empty()) {
      for (const std::array<BMLoop *, 3> &loops : edit.looptris) {
        const solid::Id id = native_face_id(*loops[0]->f);
        if (degenerate_charts.contains(id)) {
          add_triangle(sources.at(id), loops);
        }
      }
    }
  }
  for (auto &[id, entry] : sources) {
    if (entry.triangles.empty()) {
      continue;
    }
    entry.tree.reset(BLI_bvhtree_new(int(entry.triangles.size()), 0.0f, 4, 6));
    for (const int i : IndexRange(entry.triangles.size())) {
      const Triangle &tri = entry.triangles[i];
      BLI_bvhtree_insert(entry.tree.get(), i, tri.points[0], 3);
    }
    BLI_bvhtree_balance(entry.tree.get());
  }
  const auto nearest_triangle = [](SourceFace &entry, const float3 &point) -> const Triangle * {
    if (!entry.tree) {
      return nullptr;
    }
    BVHTreeNearest nearest{};
    nearest.index = -1;
    nearest.dist_sq = FLT_MAX;
    const auto find = [&](const float3 &query) {
      BLI_bvhtree_find_nearest(
          entry.tree.get(),
          query,
          &nearest,
          [](void *data, int i, const float co[3], BVHTreeNearest *nearest) {
            const auto &p = static_cast<const SourceFace *>(data)->triangles[i].points;
            float3 closest;
            closest_on_tri_to_point_v3(closest, co, p[0], p[1], p[2]);
            const float distance = len_squared_v3v3(closest, co);
            if (distance < nearest->dist_sq) {
              nearest->dist_sq = distance;
              nearest->index = i;
              copy_v3_v3(nearest->co, closest);
            }
          },
          &entry);
    };
    find(point);
    if (entry.period() > 0 && nearest.dist_sq > 0) {
      const float3 period(float(entry.period()), 0, 0);
      find(point - period);
      find(point + period);
    }
    return nearest.index < 0 ? nullptr : &entry.triangles[nearest.index];
  };
  using namespace bke;
  MutableAttributeAccessor attributes = result.attributes_for_write();
  auto materials = attributes.lookup_or_add_for_write_span<int>("material_index", AttrDomain::Face);
  std::vector<SpanAttributeWriter<float2>> uv_layers;
  std::vector<int> uv_offsets;
  for (int i = 0; i < uv_count; ++i) {
    const char *name = CustomData_get_layer_name(&bm.ldata, CD_PROP_FLOAT2, i);
    uv_offsets.push_back(CustomData_get_offset_named(&bm.ldata, CD_PROP_FLOAT2, name));
    uv_layers.push_back(attributes.lookup_or_add_for_write_span<float2>(name, AttrDomain::Corner));
  }
  if (uv_count) {
    for (auto &[id, entry] : sources) {
      if (!entry.spherical || !entry.native_chart || entry.triangles.empty()) {
        continue;
      }
      const solid::Surface &sphere = *source_surfaces.at(native_faces.at(id)->surface);
      const solid::Vec3 x = solid::cross(sphere.v, sphere.w);
      const double determinant = solid::dot(sphere.u, x);
      if (determinant == 0 || !std::isfinite(determinant)) {
        continue;
      }
      const std::array inverse{x / determinant,
                               solid::cross(sphere.w, sphere.u) / determinant,
                               solid::cross(sphere.u, sphere.v) / determinant};
      std::unordered_set<const BMLoop *> seen;
      std::vector<std::pair<const BMLoop *, solid::Vec3>> directions;
      for (const Triangle &triangle : entry.triangles) {
        for (const BMLoop *loop : triangle.loops) {
          if (seen.insert(loop).second) {
            const float3 p(loop->v->co);
            const solid::Vec3 d = solid::Vec3{p.x, p.y, p.z} - sphere.origin;
            directions.emplace_back(loop,
                                    solid::Vec3{solid::dot(d, inverse[0]),
                                                solid::dot(d, inverse[1]),
                                                solid::dot(d, inverse[2])});
          }
        }
      }
      std::vector<std::pair<solid::Vec3, double2>> points;
      points.reserve(directions.size());
      for (const int offset : uv_offsets) {
        points.clear();
        for (const auto &[loop, direction] : directions) {
          points.emplace_back(direction, double2(*BM_ELEM_CD_GET_FLOAT2_P(loop, offset)));
        }
        entry.sphere_textures.push_back(fit_spherical_texture(points));
      }
      if (std::ranges::none_of(entry.sphere_textures, [](const auto &fit) { return bool(fit); })) {
        entry.sphere_textures.clear();
      }
    }
  }
  const auto positions = result.vert_positions();
  const auto corners = result.corner_verts();
  const auto faces = result.faces();
  for (const int i : faces.index_range()) {
    const auto origin = mappings.find(samples.face_patch[i]);
    if (origin == mappings.end()) {
      continue;
    }
    const FaceAppearance &mapping = origin->second;
    SourceFace &entry = sources.at(mapping.source);
    materials.span[i] = entry.material;
    const IndexRange face_corners = faces[i];
    if (!mapping.inherit_uv && mapping.new_face && uv_count) {
      const solid::Face &native = *result_faces.at(samples.face_patch[i]);
      const solid::Surface &surface = *result_surfaces.at(native.surface);
      // Generated planar extrusion walls have an authored frame spanning
      // the base edge and the full sweep. Use it for the new texture island.
      if (surface.kind == solid::SurfaceKind::Plane) {
        const solid::Vec3 normal = solid::cross(surface.u, surface.v);
        const double area_squared = solid::dot(normal, normal);
        if (area_squared > 0 && std::isfinite(area_squared)) {
          for (const int corner : face_corners) {
            const float3 p = positions[corners[corner]];
            const solid::Vec3 d = solid::Vec3{p.x, p.y, p.z} - surface.origin;
            const float2 uv(
                solid::dot(solid::cross(d, surface.v), normal) / area_squared,
                solid::dot(solid::cross(surface.u, d), normal) / area_squared);
            for (auto &layer : uv_layers) {
              layer.span[corner] = uv;
            }
          }
        }
      }
      else if (surface.kind == solid::SurfaceKind::Extrusion && surface.start != surface.end) {
        if (auto chart = CylinderUVChart::from_face(result_model, native)) {
          float3 center(0.0f);
          for (const int corner : face_corners) {
            center += positions[corners[corner]];
          }
          const double angle = chart->project(center / float(face_corners.size())).x / chart->radius;
          const double middle = (surface.start + surface.end) / 2;
          const double turn = 2 * std::numbers::pi;
          const double branch = angle + turn * std::round((middle - angle) / turn);
          for (const int corner : face_corners) {
            const float3 p = chart->project(positions[corners[corner]]);
            const double u = branch + std::remainder(p.x / chart->radius - branch, turn);
            const float2 uv(std::clamp((u - surface.start) / (surface.end - surface.start),
                                       0.0,
                                       1.0),
                            std::clamp(p.y / chart->height, 0.0, 1.0));
            for (auto &layer : uv_layers) {
              layer.span[corner] = uv;
            }
          }
        }
      }
    }
    if (!mapping.inherit_uv || !entry.tree) {
      continue;
    }
    const auto sample_corner = [&](const int corner) {
      return entry.use_chart_triangles() ?
                 entry.native_chart->project(
                     samples.corner_parameters[i][corner - face_corners.start()]) :
                 entry.project(mapping.source_point(positions[corners[corner]]));
    };
    float3 center(0.0f);
    if (entry.use_chart_triangles()) {
      const float3 reference = sample_corner(face_corners.start());
      for (const int corner : face_corners) {
        center += entry.unwrap(sample_corner(corner), reference);
      }
      center /= float(face_corners.size());
    }
    else {
      for (const int corner : face_corners) {
        center += positions[corners[corner]];
      }
      center = entry.project(mapping.source_point(center / float(face_corners.size())));
    }
    if (entry.varying_material) {
      if (const Triangle *tri = nearest_triangle(entry, center)) {
        materials.span[i] = tri->loops[0]->f->mat_nr;
      }
    }
    for (const int corner : face_corners) {
      const float3 point = sample_corner(corner);
      const float3 inside = entry.unwrap(center, point);
      /* Select the interior side of any seam and evaluate at the exact corner. */
      const Triangle *tri = nearest_triangle(entry, point + (inside - point) * 1e-5f);
      if (!tri) {
        continue;
      }
      const auto &[a, b, c] = tri->points;
      const float3 sample = entry.unwrap(point, a);
      float3 texture_point = sample, weights;
      if (!entry.planar && !entry.use_chart_triangles()) {
        closest_on_tri_to_point_v3(texture_point, sample, a, b, c);
      }
      /* The true curved border of a planar face may extend beyond its old
       * display chords. Evaluate the selected triangle's affine UV map there. */
      interp_weights_tri_v3(weights, a, b, c, texture_point);
      const solid::Vec3 direction = entry.sphere_textures.empty() ?
                                       solid::Vec3{} :
                                       sphere_direction(
                                           samples.corner_parameters[i][corner - face_corners.start()],
                                           mapping.sphere_axes.value_or(std::array{1, 2, 3}));
      for (const int layer : IndexRange(uv_count)) {
        if (!entry.sphere_textures.empty()) {
          if (const auto &map = entry.sphere_textures[layer]) {
            if (const auto uv = SphericalTextureMap::parameter(direction, map->polar_axis)) {
              uv_layers[layer].span[corner] = float2(map->evaluate(*uv));
              continue;
            }
          }
        }
        float2 uv(0.0f);
        for (int k = 0; k < 3; ++k) {
          uv += float2(*BM_ELEM_CD_GET_FLOAT2_P(tri->loops[k], uv_offsets[layer])) * weights[k];
        }
        uv_layers[layer].span[corner] = uv;
      }
    }
  }
  materials.finish();
  for (auto &layer : uv_layers) {
    layer.finish();
  }
  result.uv_maps_active_set(active_uv);
  result.uv_maps_default_set(render_uv);
}

static bool replace_display(bContext *C,
                            Object &object,
                            bke::solid_host::Snapshot candidate,
                            uint64_t &revision,
                            std::string *error,
                            bool reuse_topology = false,
                            BMPartialUpdate **partial_cache = nullptr,
                            std::vector<bool> *partial_mask = nullptr,
                            const FaceOrigins *face_origins = nullptr,
                            bke::solid_host::Snapshot *appearance_source = nullptr,
                            std::span<const solid::EditedFaceSource> edited_faces = {},
                            std::unique_ptr<AppearanceBackup> *appearance_backup = nullptr,
                            std::shared_ptr<const solid::SplineDisplayCache> *spline_cache = nullptr)
{
  Mesh &mesh = *id_cast<Mesh *>(object.data);
  candidate.selection = solid::normalize_selection(*candidate.model,
                                                   std::move(candidate.selection));
  const auto profile_start = std::chrono::steady_clock::now();
  if (!candidate.validation || !candidate.validation->matches(candidate.model)) {
    solid::detail::ScopedParameterCurveProofs proofs;
    if (appearance_source && appearance_source->validation &&
        appearance_source->validation->matches(appearance_source->model))
    {
      proofs.reuse_verified_spline_trims(*appearance_source->validation);
    }
    candidate.validation = solid::ValidatedModel::create(candidate.model, error);
  }
  if (!candidate.validation)
    return false;
  const bool analytic = bke::solid_host::display_uses_analytic_normals(mesh);
  if (!candidate.display_samples || candidate.display_samples->has_analytic_normals != analytic) {
    if (spline_cache) {
      candidate.display_samples = solid::tessellate_preview(
          *candidate.validation, *spline_cache, error, analytic);
    }
    else if (auto samples = solid::tessellate(*candidate.validation, 64, error, analytic)) {
      candidate.display_samples = std::make_shared<const solid::DisplayMesh>(std::move(*samples));
    }
    if (!candidate.display_samples) {
      return false;
    }
  }
  const bool reused = reuse_topology &&
                      update_display_vertices(mesh, *candidate.display_samples, false);
  const bool restore_appearance = !reused && appearance_source && appearance_backup &&
                                  *appearance_backup && candidate.model == appearance_source->model;
  bke::solid_host::OwnedMesh display;
  if (restore_appearance) {
    const AppearanceBackup &backup = **appearance_backup;
    BMeshToMeshParams params{};
    display.reset(BKE_mesh_from_bmesh_nomain(backup.edit->bm, &params, &mesh));
    display->uv_maps_active_set(backup.active_uv);
    display->uv_maps_default_set(backup.render_uv);
  }
  else if (!reused) {
    display = bke::solid_host::display_mesh(candidate, 64, error, analytic);
  }
  const BMEditMesh *edit = mesh.runtime->edit_mesh.get();
  const bool painted = has_appearance(mesh);
  // A later modal step can rebuild even when the first step reuses topology.
  // Preserve the original coordinates and paint before publishing any preview.
  if (painted && reuse_topology && appearance_backup && !*appearance_backup) {
    *appearance_backup = std::make_unique<AppearanceBackup>(mesh);
  }
  const AppearanceBackup *backup = appearance_backup ? appearance_backup->get() : nullptr;
  if (display && !restore_appearance && appearance_source && edit && (painted || backup)) {
    transfer_appearance(backup ? *backup->edit : *edit,
                        backup ? StringRef(backup->active_uv) : StringRef(mesh.active_uv_map_name()),
                        backup ? StringRef(backup->render_uv) : StringRef(mesh.default_uv_map_name()),
                        *appearance_source,
                        *candidate.model,
                        face_origins,
                        edited_faces,
                        *candidate.display_samples,
                        *display);
  }
  const auto profile_display = std::chrono::steady_clock::now();
  if ((!reused && !display) ||
      !bke::solid_host::publish(
          mesh, candidate, revision, spline_cache ? *spline_cache : nullptr, error))
  {
    return false;
  }
  ++revision;
  const auto profile_publish = std::chrono::steady_clock::now();
  if (partial_cache && reused) {
    BMesh &bm = *mesh.runtime->edit_mesh->bm;
    BitVector<> mask(bm.totvert, false);
    std::vector<bool> changed(bm.totvert, false);
    int count = 0;
    for (int i = 0; i < bm.totvert; ++i) {
      const auto &p = candidate.display_samples->positions[i];
      const float3 next(p.x, p.y, p.z);
      if (next != float3(BM_vert_at_index(&bm, i)->co)) {
        mask[i].set();
        changed[i] = true;
        ++count;
      }
    }
    if (!*partial_cache || changed != *partial_mask) {
      if (*partial_cache)
        BM_mesh_partial_destroy(*partial_cache);
      BMPartialUpdate_Params params{};
      params.do_normals = true;
      params.do_tessellate = true;
      *partial_cache = BM_mesh_partial_create_from_verts(bm, params, mask, count);
      *partial_mask = std::move(changed);
    }
  }
  else if (partial_cache && *partial_cache) {
    BM_mesh_partial_destroy(*partial_cache);
    *partial_cache = nullptr;
    partial_mask->clear();
  }
  if (reused)
    update_display_vertices(mesh, *candidate.display_samples, true, true);
  if (!reused)
    BKE_mesh_nomain_to_mesh(display.release(), &mesh, &object, false);
  CTX_data_scene(C)->toolsettings->selectmode = candidate.selection.mode;
  if (!reused) {
    EDBM_mesh_make(&object, candidate.selection.mode, false);
    /* Rebuilding the display mesh loses BMesh selection history. Restore the active source
     * element so the native overlay distinguishes it from the rest of the selection. */
    BMesh *bm = mesh.runtime->edit_mesh->bm;
    const bool face_mode = candidate.selection.mode == SCE_SELECT_FACE;
    const bool edge_mode = candidate.selection.mode == SCE_SELECT_EDGE;
    const CustomData &data = face_mode ? bm->pdata : edge_mode ? bm->edata : bm->vdata;
    const char *name = face_mode ? ".solid_face_id" :
                       edge_mode ? ".solid_edge_id" : ".solid_vertex_id";
    const int offset = CustomData_get_offset_named(&data, CD_PROP_INT32_2D, name);
    if (offset >= 0 && candidate.selection.active) {
      BMIter iter;
      BMElem *element;
      BM_ITER_MESH (element, &iter, bm,
                    face_mode ? BM_FACES_OF_MESH : edge_mode ? BM_EDGES_OF_MESH : BM_VERTS_OF_MESH)
      {
        const int2 &value = *static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(element, offset));
        const solid::Id id = uint64_t(uint32_t(value.x)) | (uint64_t(uint32_t(value.y)) << 32);
        if (id == candidate.selection.active && BM_elem_flag_test(element, BM_ELEM_SELECT)) {
          BM_select_history_store(bm, element);
          if (face_mode) {
            BM_mesh_active_face_set(bm, reinterpret_cast<BMFace *>(element));
          }
          break;
        }
      }
    }
  }
  const auto profile_bmesh = std::chrono::steady_clock::now();
  EDBMUpdate_Params update{};
  const bool partial = partial_cache && *partial_cache && reused;
  if (partial)
    BKE_editmesh_looptris_and_normals_calc_with_partial(mesh.runtime->edit_mesh.get(),
                                                        *partial_cache);
  update.calc_looptris = !partial;
  update.calc_normals = !partial;
  update.is_destructive = !reused;
  EDBM_update(&mesh, &update);
  if (std::getenv("BLENDER_SOLID_PROFILE")) {
    const auto now = std::chrono::steady_clock::now();
    auto ms = [](auto a, auto b) {
      return std::chrono::duration<double, std::milli>(b - a).count();
    };
    fprintf(stderr,
            "SOLID_DISPLAY_PROFILE display_ms=%.3f publish_ms=%.3f rebuild_ms=%.3f update_ms=%.3f "
            "reused_topology=%d\n",
            ms(profile_start, profile_display),
            ms(profile_display, profile_publish),
            ms(profile_publish, profile_bmesh),
            ms(profile_bmesh, now),
            int(reused));
  }
  if (std::getenv("BLENDER_BEVEL_PROFILE")) {
    const solid::Model &model = *candidate.model;
    const solid::DisplayMesh &samples = *candidate.display_samples;
    const BMesh &bm = *mesh.runtime->edit_mesh->bm;
    fprintf(stderr,
            "SOLID_DISPLAY_COUNTS object=%s source_v=%zu source_e=%zu source_f=%zu "
            "sample_v=%zu sample_boundary_e=%zu sample_f=%zu mesh_v=%d mesh_e=%d mesh_f=%d "
            "edit_v=%d edit_e=%d edit_f=%d\n",
            object.id.name + 2,
            model.vertices.size(),
            model.edges.size(),
            model.faces.size(),
            samples.positions.size(),
            samples.edges.size(),
            samples.polygons.size(),
            mesh.verts_num,
            mesh.edges_num,
            mesh.faces_num,
            bm.totvert,
            bm.totedge,
            bm.totface);
  }
  DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY | ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, &mesh);
  WM_event_add_notifier(C, NC_GEOM | ND_SELECT, &mesh);
  return true;
}

static void record_affine_face_sources(solid::EditResult &result,
                                       const bke::solid_host::Snapshot &source,
                                       const solid::Affine &affine)
{
  const auto &model = *source.model;
  const solid::IdIndex<solid::Face> originals(model.faces);
  const solid::IdIndex<solid::Edge> edges(model.edges);
  const std::unordered_set<solid::Id> selected(source.selection.vertices.begin(),
                                               source.selection.vertices.end());
  const bool whole_model = selected.size() == model.vertices.size();
  const auto whole_loop = [&](const std::vector<solid::Coedge> &loop) {
    return std::ranges::all_of(loop, [&](const solid::Coedge &use) {
      const solid::Edge &edge = *edges.at(use.edge);
      return selected.contains(edge.vertices[0]) && selected.contains(edge.vertices[1]);
    });
  };
  for (const solid::Face &face : result.model.faces) {
    if (!originals.contains(face.id)) {
      continue;
    }
    const solid::Face &original = *originals.at(face.id);
    if (whole_model || (whole_loop(original.outer) &&
                        std::ranges::all_of(original.holes, whole_loop)))
    {
      result.face_sources.push_back({face.id, original.id, affine});
    }
  }
}

static solid::Id display_source_id(const auto *element, int layer)
{
  const int2 &id = *static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(element, layer));
  return uint64_t(uint32_t(id.x)) | (uint64_t(uint32_t(id.y)) << 32);
}

static void set_display_source_id(auto *element, int layer, solid::Id id)
{
  *static_cast<int2 *>(BM_ELEM_CD_GET_VOID_P(element, layer)) = {
      int32_t(uint32_t(id)), int32_t(uint32_t(id >> 32))};
}

/* Appending an isolated straight edge adds no loops. Keep all existing faces and
 * insert the new source IDs ahead of the display-only vertices and interior edges,
 * in exactly the order used by a full tessellation. */
static bool append_loose_edge(bContext *C,
                              Mesh &mesh,
                              const bke::solid_host::Snapshot &source,
                              const bke::solid_host::Snapshot &candidate,
                              uint64_t &revision)
{
  if (!mesh.runtime->edit_mesh || mesh.key || has_appearance(mesh) ||
      !candidate.display_samples || candidate.selection.mode != SCE_SELECT_EDGE ||
      candidate.selection.edges.size() != 1 || candidate.selection.vertices.size() != 2 ||
      candidate.model->vertices.size() != source.model->vertices.size() + 2 ||
      candidate.model->edges.size() != source.model->edges.size() + 1 ||
      candidate.model->faces.size() != source.model->faces.size() ||
      candidate.model->edges.back().id != candidate.selection.edges.front())
  {
    return false;
  }
  const auto &samples = *candidate.display_samples;
  BMesh &bm = *mesh.runtime->edit_mesh->bm;
  const auto &edge = candidate.model->edges.back();
  if (samples.has_analytic_normals != bke::solid_host::display_uses_analytic_normals(mesh) ||
      samples.positions.size() != size_t(bm.totvert) + 2 ||
      samples.polygons.size() != size_t(bm.totface) || samples.edges.empty() ||
      samples.edges.size() > size_t(bm.totedge) + 1 || samples.edge_source.back() != edge.id)
  {
    return false;
  }
  const int first = int(source.model->vertices.size());
  const int edge_index = int(samples.edges.size() - 1);
  const auto &ends = samples.edges.back();
  if (first > bm.totvert || std::min(ends[0], ends[1]) != first ||
      std::max(ends[0], ends[1]) != first + 1)
  {
    return false;
  }
  const int v_layer = CustomData_get_offset_named(&bm.vdata, CD_PROP_INT32_2D, ".solid_vertex_id");
  const int e_layer = CustomData_get_offset_named(&bm.edata, CD_PROP_INT32_2D, ".solid_edge_id");
  const int f_layer = CustomData_get_offset_named(&bm.pdata, CD_PROP_INT32_2D, ".solid_face_id");
  const int marker = CustomData_get_offset_named(&bm.vdata, CD_PROP_BOOL, ".solid_blender_normals");
  if (v_layer < 0 || e_layer < 0 || f_layer < 0) {
    return false;
  }
  const auto position = [&](const int i) {
    const auto &p = samples.positions[i];
    return float3(p.x, p.y, p.z);
  };
  for (const int i : {first, first + 1}) {
    const auto &p = samples.positions[i];
    if (samples.vertex_source[i] != candidate.model->vertices[i].id ||
        !ELEM(samples.vertex_source[i], edge.vertices[0], edge.vertices[1]) ||
        !(std::abs(p.x) <= FLT_MAX && std::abs(p.y) <= FLT_MAX && std::abs(p.z) <= FLT_MAX))
    {
      return false;
    }
  }
  /* Earlier component edits may have used a different ordering. Verify the
   * actual BMesh against the new samples before touching any geometry. */
  BM_mesh_elem_index_ensure(&bm, BM_VERT | BM_EDGE);
  const auto mapped = [&](BMVert *v) {
    const int i = BM_elem_index_get(v);
    return i < first ? i : i + 2;
  };
  BMIter iter;
  BMVert *v;
  BM_ITER_MESH (v, &iter, &bm, BM_VERTS_OF_MESH) {
    const int i = mapped(v);
    if (display_source_id(v, v_layer) != samples.vertex_source[i] || position(i) != float3(v->co)) {
      return false;
    }
  }
  BMEdge *e;
  BM_ITER_MESH (e, &iter, &bm, BM_EDGES_OF_MESH) {
    const int i = BM_elem_index_get(e);
    if (display_source_id(e, e_layer) != (i < edge_index ? samples.edge_source[i] : 0) ||
        (i < edge_index && (mapped(e->v1) != samples.edges[i][0] ||
                            mapped(e->v2) != samples.edges[i][1])))
    {
      return false;
    }
  }
  BMFace *face;
  int index;
  BM_ITER_MESH_INDEX (face, &iter, &bm, BM_FACES_OF_MESH, index) {
    const auto &poly = samples.polygons[index];
    if (display_source_id(face, f_layer) != samples.face_source[index] ||
        size_t(face->len) != poly.size())
    {
      return false;
    }
    BMLoop *loop = BM_FACE_FIRST_LOOP(face);
    for (const int member : poly) {
      if (mapped(loop->v) != member) {
        return false;
      }
      loop = loop->next;
    }
  }

  if (!bke::solid_host::publish(mesh, candidate, revision, nullptr)) {
    return false;
  }
  ++revision;
  BM_mesh_elem_hflag_disable_all(&bm, BM_ALL_NOLOOP, BM_ELEM_SELECT, false);
  BM_select_history_clear(&bm);
  BM_mesh_active_face_set(&bm, nullptr);
  BMVert *added[2];
  for (int i = 0; i < 2; i++) {
    added[i] = BM_vert_create(&bm, position(first + i), nullptr, BM_CREATE_NOP);
    set_display_source_id(added[i], v_layer, samples.vertex_source[first + i]);
    if (marker >= 0) {
      *static_cast<bool *>(BM_ELEM_CD_GET_VOID_P(added[i], marker)) = true;
    }
    normalize_v3_v3(added[i]->no, added[i]->co);
  }
  BMEdge *added_edge = BM_edge_create(
      &bm, added[ends[0] - first], added[ends[1] - first], nullptr, BM_CREATE_NOP);
  BM_elem_flag_enable(added_edge, BM_ELEM_SMOOTH);
  set_display_source_id(added_edge, e_layer, edge.id);
  BM_edge_select_set(&bm, added_edge, true);
  if (candidate.selection.active == edge.id) {
    BM_select_history_store(&bm, added_edge);
  }
  /* Allocation can reuse holes in either pool. Map by actual iteration order. */
  Array<uint> vertices(bm.totvert), edges(bm.totedge);
  int old = 0;
  BM_ITER_MESH_INDEX (v, &iter, &bm, BM_VERTS_OF_MESH, index) {
    if (v == added[0] || v == added[1]) {
      vertices[index] = first + (v == added[1]);
    }
    else {
      vertices[index] = old < first ? old : old + 2;
      ++old;
    }
  }
  old = 0;
  BM_ITER_MESH_INDEX (e, &iter, &bm, BM_EDGES_OF_MESH, index) {
    if (e == added_edge) {
      edges[index] = edge_index;
    }
    else {
      edges[index] = old < edge_index ? old : old + 1;
      ++old;
    }
  }
  BM_mesh_remap(&bm, vertices.data(), edges.data(), nullptr);
  bm.selectmode = mesh.runtime->edit_mesh->selectmode = SCE_SELECT_EDGE;
  CTX_data_scene(C)->toolsettings->selectmode = SCE_SELECT_EDGE;
  EDBMUpdate_Params update{};
  update.is_destructive = true;
  EDBM_update(&mesh, &update);
  /* The edit cage shares the BMesh, but the evaluated Solid owns a snapshot. */
  DEG_id_tag_update(&mesh.id, ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, &mesh);
  WM_event_add_notifier(C, NC_GEOM | ND_SELECT, &mesh);
  if (std::getenv("BLENDER_SOLID_PROFILE")) {
    fprintf(stderr, "SOLID_LOOSE_EDGE appended\n");
  }
  return true;
}

bool Session::apply(bContext *C,
                    solid::EditResult candidate,
                    std::string *error,
                    bool reuse_topology,
                    const solid::Affine *affine,
                    std::shared_ptr<const solid::DisplayMesh> samples,
                    const FaceOrigins *face_origins,
                    bool try_append)
{
  if (affine && !face_origins && candidate.face_sources.empty() &&
      has_appearance(*id_cast<Mesh *>(object_->data)))
  {
    record_affine_face_sources(candidate, source_, *affine);
  }
  bke::solid_host::Snapshot next{std::make_shared<const solid::Model>(std::move(candidate.model)),
                                 std::move(candidate.selection),
                                 revision_};
  next.display_samples = std::move(samples);
  if (try_append && source_.validation) {
    next.validation = solid::ValidatedModel::create_appended(next.model, *source_.validation);
    if (!next.validation) {
      next.display_samples.reset();
    }
    else if (!next.display_samples && source_.display_samples) {
      if (auto appended = solid::tessellate_appended(
              *source_.model, *next.model, *source_.display_samples))
      {
        next.display_samples = std::make_shared<const solid::DisplayMesh>(std::move(*appended));
      }
    }
  }
  if (reuse_topology && affine) {
    const auto &m = *affine;
    const auto &a = m.columns[0], &b = m.columns[1], &c = m.columns[2];
    const double det = solid::dot(a, solid::cross(b, c));
    const double orthogonal_error = std::abs(solid::dot(a, a) - 1) +
                                    std::abs(solid::dot(b, b) - 1) +
                                    std::abs(solid::dot(c, c) - 1) + std::abs(solid::dot(a, b)) +
                                    std::abs(solid::dot(a, c)) + std::abs(solid::dot(b, c));
    if (det > 0 && orthogonal_error < 1e-6) {
      /* Loaded files have no runtime samples. Keep the immutable starting
       * samples in this modal session too, otherwise every mouse movement
       * tessellates the entire source again. */
      const bool analytic = bke::solid_host::display_uses_analytic_normals(
          *id_cast<Mesh *>(object_->data));
      if (!source_.display_samples || source_.display_samples->has_analytic_normals != analytic) {
        auto samples = solid::tessellate(*source_.model, 64, error, analytic);
        if (!samples)
          return false;
        source_.display_samples = std::make_shared<const solid::DisplayMesh>(std::move(*samples));
      }
      auto samples = std::make_shared<solid::DisplayMesh>(*source_.display_samples);
      for (solid::Vec3 &p : samples->positions)
        p = a * p.x + b * p.y + c * p.z + m.translation;
      const solid::Vec3 na = solid::cross(b, c) / det, nb = solid::cross(c, a) / det,
                        nc = solid::cross(a, b) / det;
      for (auto &polygon : samples->corner_normals)
        for (solid::Vec3 &n : polygon) {
          n = na * n.x + nb * n.y + nc * n.z;
          n = n / solid::length(n);
        }
      next.display_samples = std::move(samples);
    }
  }
  const bool certified_append = try_append && source_.validation && next.validation;
  const bool partial = affine && !reuse_topology;
  if (!partial && partial_cache_) {
    BM_mesh_partial_destroy(partial_cache_);
    partial_cache_ = nullptr;
    partial_mask_.clear();
  }
  bool applied = false;
  if (certified_append && !reuse_topology && !affine && !reuse_spline_display_ &&
      next.selection.mode == SCE_SELECT_EDGE && next.selection.edges.size() == 1)
  {
    next.selection = solid::normalize_selection(*next.model, std::move(next.selection));
    applied = append_loose_edge(C, *id_cast<Mesh *>(object_->data), source_, next, revision_);
  }
  if (!applied) {
    applied = replace_display(C,
                              *object_,
                              std::move(next),
                              revision_,
                              error,
                              reuse_topology || partial,
                              partial ? &partial_cache_ : nullptr,
                              partial ? &partial_mask_ : nullptr,
                              face_origins,
                              &source_,
                              candidate.face_sources,
                              &appearance_backup_,
                              reuse_spline_display_ ? &spline_display_cache_ : nullptr);
  }
  if (applied && certified_append) {
    bke::solid_host::append_budget_samples(*id_cast<Mesh *>(object_->data), source_.model);
  }
  if (applied) {
    display_restored_ = false;
  }
  return applied;
}

void Session::reuse_spline_display()
{
  reuse_spline_display_ = std::ranges::any_of(source_.model->surfaces, [](const auto &surface) {
    return surface.kind == solid::SurfaceKind::BSpline;
  });
  if (reuse_spline_display_) {
    source_spline_display_cache_ = bke::solid_host::read_spline_display_cache(
        *id_cast<Mesh *>(object_->data));
    spline_display_cache_ = source_spline_display_cache_;
  }
}

const solid::ValidatedModel *Session::validate_source(std::string *error)
{
  if (!source_.validation || !source_.validation->matches(source_.model)) {
    source_.validation = solid::ValidatedModel::create(source_.model, error);
  }
  return source_.validation ? &*source_.validation : nullptr;
}

bool Session::apply(bContext *C,
                    bke::solid_host::Snapshot candidate,
                    std::string *error,
                    bool reuse_topology,
                    std::span<const solid::EditedFaceSource> face_sources)
{
  const bool partial_reuse = reuse_topology;
  if (!partial_reuse && partial_cache_) {
    BM_mesh_partial_destroy(partial_cache_);
    partial_cache_ = nullptr;
    partial_mask_.clear();
  }
  candidate.revision = revision_;
  const bool applied = replace_display(C,
                         *object_,
                         std::move(candidate),
                         revision_,
                         error,
                         reuse_topology,
                         partial_reuse ? &partial_cache_ : nullptr,
                         partial_reuse ? &partial_mask_ : nullptr,
                         nullptr,
                         &source_,
                         face_sources,
                         &appearance_backup_,
                         spline_display_cache());
  if (applied) {
    display_restored_ = false;
  }
  return applied;
}

/* The Solid result and its samples are already checked. Use the native IDs to install
 * just the replaced planar faces and their boundaries into the current edit BMesh. */
static bool patch_extrusion_display(
    bContext *C,
    Mesh &mesh,
    const bke::solid_host::Snapshot &source,
    const bke::solid_host::Snapshot &candidate,
    const std::span<const solid::EditedFaceSource> face_sources,
    const std::shared_ptr<const solid::SplineDisplayCache> &spline_cache,
    uint64_t &revision,
    std::string &error)
{
  if (!mesh.runtime->edit_mesh || mesh.key || has_appearance(mesh) || face_sources.empty() ||
      source.selection.mode != SCE_SELECT_FACE || source.selection.faces.empty() ||
      candidate.selection.mode != SCE_SELECT_FACE || !candidate.display_samples ||
      !candidate.validation || !candidate.validation->matches(candidate.model))
  {
    return false;
  }
  const auto current = bke::solid_host::read(mesh, &error);
  if (!current || current->revision != revision) {
    return false;
  }
  BMesh &bm = *mesh.runtime->edit_mesh->bm;
  const int vertex_layer = CustomData_get_offset_named(&bm.vdata, CD_PROP_INT32_2D,
                                                       ".solid_vertex_id");
  const int edge_layer = CustomData_get_offset_named(&bm.edata, CD_PROP_INT32_2D, ".solid_edge_id");
  const int face_layer = CustomData_get_offset_named(&bm.pdata, CD_PROP_INT32_2D, ".solid_face_id");
  const int patch_layer = CustomData_get_offset_named(&bm.pdata, CD_PROP_INT32_2D,
                                                      ".solid_face_patch_id");
  const int dot_layer = CustomData_get_offset_named(&bm.pdata, CD_PROP_BOOL, ".solid_face_dot");
  const int normal_layer = CustomData_get_offset_named(&bm.ldata, CD_PROP_FLOAT3, "custom_normal");
  const int blender_normals = CustomData_get_offset_named(&bm.vdata, CD_PROP_BOOL,
                                                          ".solid_blender_normals");
  if (vertex_layer < 0 || edge_layer < 0 || face_layer < 0 || dot_layer < 0 ||
      candidate.display_samples->has_analytic_normals != (normal_layer >= 0))
  {
    return false;
  }

  const solid::IdIndex<solid::Face> old_faces(current->model->faces);
  const solid::IdIndex<solid::Surface> old_surfaces(current->model->surfaces);
  const solid::IdIndex<solid::Face> new_faces(candidate.model->faces);
  const solid::IdIndex<solid::Surface> new_surfaces(candidate.model->surfaces);
  const solid::IdIndex<solid::Edge> new_edges(candidate.model->edges);
  const solid::IdIndex<solid::Vertex> new_vertices(candidate.model->vertices);
  const std::unordered_set<solid::Id> selected(source.selection.faces.begin(),
                                              source.selection.faces.end());
  auto changed_faces = selected;
  for (const solid::EditedFaceSource &face : face_sources) {
    if (!selected.contains(face.source) || face.face < source.model->next_id) {
      return false;
    }
    changed_faces.insert(face.face);
  }

  std::unordered_map<solid::Id, BMFace *> old_display_faces;
  std::unordered_map<solid::Id, BMEdge *> edit_edges;
  std::unordered_map<solid::Id, BMVert *> edit_vertices;
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    const solid::Id id = display_source_id(face, face_layer);
    if (!changed_faces.contains(id)) {
      continue;
    }
    if (!old_faces.contains(id) || (patch_layer >= 0 && display_source_id(face, patch_layer) != id) ||
        !old_display_faces.emplace(id, face).second)
    {
      return false;
    }
    const solid::Face &original = *old_faces.at(id);
    if (original.group || !original.holes.empty() ||
        old_surfaces.at(original.surface)->kind != solid::SurfaceKind::Plane ||
        face->len != int(original.outer.size()))
    {
      return false;
    }
    BMIter loop_iter;
    BMLoop *loop;
    BM_ITER_ELEM (loop, &loop_iter, face, BM_LOOPS_OF_FACE) {
      const solid::Id vertex = display_source_id(loop->v, vertex_layer);
      const solid::Id edge = display_source_id(loop->e, edge_layer);
      if (!vertex || !edge) {
        return false;
      }
      edit_vertices.try_emplace(vertex, loop->v);
      edit_edges.try_emplace(edge, loop->e);
    }
  }
  for (const solid::Id id : changed_faces) {
    if (old_faces.contains(id) != old_display_faces.contains(id)) {
      return false;
    }
  }
  /* Curved neighbors can change their sampling at a shared rim. A planar neighbor
   * with a native straight edge keeps its existing display vertices and loops. */
  for (const auto &[id, edge] : edit_edges) {
    BMIter adjacent_iter;
    BMFace *adjacent;
    BM_ITER_ELEM (adjacent, &adjacent_iter, edge, BM_FACES_OF_EDGE) {
      const solid::Id neighbor = display_source_id(adjacent, patch_layer >= 0 ? patch_layer :
                                                                               face_layer);
      if (!changed_faces.contains(neighbor) &&
          (!new_edges.contains(id) || !old_faces.contains(neighbor) ||
           old_surfaces.at(old_faces.at(neighbor)->surface)->kind != solid::SurfaceKind::Plane))
      {
        return false;
      }
    }
  }
  for (const auto &[id, vertex] : edit_vertices) {
    if (!new_vertices.contains(id)) {
      BMIter edge_iter;
      BMEdge *edge;
      BM_ITER_ELEM (edge, &edge_iter, vertex, BM_EDGES_OF_VERT) {
        const solid::Id edge_id = display_source_id(edge, edge_layer);
        if (!edit_edges.contains(edge_id) || new_edges.contains(edge_id)) {
          return false;
        }
      }
    }
  }

  const solid::DisplayMesh &display = *candidate.display_samples;
  struct Polygon {
    solid::Id id;
    size_t sample;
    Vector<solid::Id, 4> vertices;
    Vector<solid::Id, 4> edges;
  };
  const auto edge_key = [](int a, int b) {
    return (uint64_t(uint32_t(std::min(a, b))) << 32) | uint32_t(std::max(a, b));
  };
  std::vector<Polygon> polygons;
  std::unordered_map<solid::Id, float3> positions;
  std::unordered_set<solid::Id> matched;
  std::unordered_map<uint64_t, solid::Id> rims;
  for (size_t i = 0; i < display.polygons.size(); ++i) {
    const solid::Id id = display.face_patch[i];
    if (!changed_faces.contains(id)) {
      continue;
    }
    const auto &indices = display.polygons[i];
    const solid::Face &native = *new_faces.at(id);
    if (id != display.face_source[i] || native.group || !native.holes.empty() ||
        new_surfaces.at(native.surface)->kind != solid::SurfaceKind::Plane ||
        indices.size() != native.outer.size() || !matched.insert(id).second ||
        (normal_layer >= 0 && display.corner_normals[i].size() != indices.size()))
    {
      return false;
    }
    Polygon &patch = polygons.emplace_back(Polygon{id, i});
    for (size_t j = 0; j < indices.size(); ++j) {
      const int point = indices[j];
      const solid::Id vertex = display.vertex_source[point];
      const solid::Vec3 p = display.positions[point];
      if (!vertex || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          std::abs(p.x) > FLT_MAX || std::abs(p.y) > FLT_MAX || std::abs(p.z) > FLT_MAX)
      {
        return false;
      }
      const float3 position(p.x, p.y, p.z);
      if (vertex < source.model->next_id &&
          (!edit_vertices.contains(vertex) || float3(edit_vertices.at(vertex)->co) != position))
      {
        return false;
      }
      patch.vertices.append(vertex);
      positions.try_emplace(vertex, position);
      rims.try_emplace(edge_key(point, indices[(j + 1) % indices.size()]), 0);
    }
  }
  for (const solid::Id id : changed_faces) {
    if (new_faces.contains(id) != matched.contains(id)) {
      return false;
    }
  }
  for (size_t i = 0; i < display.edges.size(); ++i) {
    const auto &edge = display.edges[i];
    if (const auto found = rims.find(edge_key(edge[0], edge[1])); found != rims.end()) {
      if (!display.edge_source[i] || found->second) {
        return false;
      }
      found->second = display.edge_source[i];
    }
  }
  for (Polygon &patch : polygons) {
    const auto &indices = display.polygons[patch.sample];
    for (size_t i = 0; i < indices.size(); ++i) {
      const solid::Id edge = rims.at(edge_key(indices[i], indices[(i + 1) % indices.size()]));
      if (!edge || (edge < source.model->next_id && !edit_edges.contains(edge))) {
        return false;
      }
      patch.edges.append(edge);
    }
  }

  /* BMesh allocates only the changed elements. Its element order may differ from the
   * sampler's order, so publish the native source and retain the spline patch cache. */
  bke::solid_host::Snapshot next = candidate;
  next.display_samples.reset();
  if (!bke::solid_host::publish(mesh, std::move(next), revision, spline_cache, &error)) {
    return false;
  }
  ++revision;
  for (const auto &[id, old_face] : old_display_faces) {
    BM_face_kill(&bm, old_face);
  }
  for (const auto &[id, edge] : edit_edges) {
    if (!new_edges.contains(id)) {
      BM_edge_kill(&bm, edge);
    }
  }
  for (const auto &[id, vertex] : edit_vertices) {
    if (!new_vertices.contains(id)) {
      BM_vert_kill(&bm, vertex);
    }
  }
  for (const auto &[id, position] : positions) {
    const auto it = edit_vertices.find(id);
    if (it != edit_vertices.end()) {
      copy_v3_v3(it->second->co, position);
    }
    else {
      BMVert *vertex = BM_vert_create(&bm, position, nullptr, BM_CREATE_NOP);
      set_display_source_id(vertex, vertex_layer, id);
      if (blender_normals >= 0) {
        *static_cast<bool *>(BM_ELEM_CD_GET_VOID_P(vertex, blender_normals)) = true;
      }
      edit_vertices.emplace(id, vertex);
    }
  }
  BM_mesh_elem_hflag_disable_all(&bm, BM_ALL_NOLOOP, BM_ELEM_SELECT, false);
  BMFace *active = nullptr;
  for (const Polygon &patch : polygons) {
    Vector<BMVert *, 4> vertices;
    Vector<BMEdge *, 4> edges;
    for (const solid::Id id : patch.vertices) {
      vertices.append(edit_vertices.at(id));
    }
    for (const int i : patch.edges.index_range()) {
      const solid::Id id = patch.edges[i];
      const auto [entry, inserted] = edit_edges.try_emplace(id, nullptr);
      if (inserted) {
        BMEdge *edge = BM_edge_create(&bm,
                                      vertices[i],
                                      vertices[(i + 1) % vertices.size()],
                                      nullptr,
                                      BM_CREATE_NOP);
        set_display_source_id(edge, edge_layer, id);
        BM_elem_flag_enable(edge, BM_ELEM_SMOOTH);
        entry->second = edge;
      }
      edges.append(entry->second);
    }
    face = BM_face_create(&bm, vertices.data(), edges.data(), vertices.size(), nullptr, BM_CREATE_NOP);
    BM_elem_flag_enable(face, BM_ELEM_SMOOTH);
    set_display_source_id(face, face_layer, patch.id);
    if (patch_layer >= 0) {
      set_display_source_id(face, patch_layer, patch.id);
    }
    *static_cast<bool *>(BM_ELEM_CD_GET_VOID_P(face, dot_layer)) = true;
    if (normal_layer >= 0) {
      BMLoop *loop = BM_FACE_FIRST_LOOP(face);
      for (const solid::Vec3 normal : display.corner_normals[patch.sample]) {
        copy_v3_v3(BM_ELEM_CD_GET_FLOAT_P(loop, normal_layer), float3(normal.x, normal.y, normal.z));
        loop = loop->next;
      }
    }
    if (std::ranges::find(candidate.selection.faces, patch.id) != candidate.selection.faces.end()) {
      BM_face_select_set(&bm, face, true);
      if (patch.id == candidate.selection.active) {
        active = face;
      }
    }
  }
  BM_mesh_active_face_set(&bm, active);
  if (active) {
    BM_select_history_store(&bm, active);
  }
  bm.selectmode = SCE_SELECT_FACE;
  mesh.runtime->edit_mesh->selectmode = SCE_SELECT_FACE;
  CTX_data_scene(C)->toolsettings->selectmode = SCE_SELECT_FACE;
  EDBMUpdate_Params update{};
  update.calc_looptris = true;
  update.calc_normals = true;
  update.is_destructive = true;
  EDBM_update(&mesh, &update);
  /* The edit cage shares the BMesh, but the evaluated Solid owns a snapshot. */
  DEG_id_tag_update(&mesh.id, ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, &mesh);
  WM_event_add_notifier(C, NC_GEOM | ND_SELECT, &mesh);
  if (std::getenv("BLENDER_SOLID_PROFILE")) {
    fprintf(stderr, "SOLID_EXTRUSION_PATCH faces=%zu\n", polygons.size());
  }
  return true;
}

bool Session::apply_extrusion(bContext *C,
                              bke::solid_host::Snapshot candidate,
                              std::string &error,
                              bool reuse_topology,
                              std::span<const solid::EditedFaceSource> face_sources)
{
  Mesh &mesh = *id_cast<Mesh *>(object_->data);
  if (patch_extrusion_display(
          C, mesh, source_, candidate, face_sources, spline_display_cache_, revision_, error))
  {
    local_extrusion_display_ = true;
    display_restored_ = false;
    return true;
  }
  const bool applied = apply(C, std::move(candidate), &error, reuse_topology, face_sources);
  if (applied) {
    local_extrusion_display_ = false;
  }
  return applied;
}

/* Complete rigid components and convex straight planar face translations can update the
 * visible BMesh exactly. Source construction and validation are deferred to confirmation. */
bool Session::can_preview_affine(const solid::Affine &m) const
{
  if (revision_ != source_.revision || (!rigid_selection_ && !extrusion_cap_translation_ && planar_faces_.empty()))
    return false;
  const auto &a = m.columns[0], &b = m.columns[1], &c = m.columns[2];
  if (shared_translation_only_ && m.columns != solid::Affine{}.columns)
    return false;
  if (!rigid_selection_) {
    if (a != solid::Vec3{1, 0, 0} || b != solid::Vec3{0, 1, 0} ||
        c != solid::Vec3{0, 0, 1})
      return false;
    for (const auto &face : planar_faces_) {
      auto point = [&](size_t i) {
        return face[i].position + (face[i].moving ? m.translation : solid::Vec3{});
      };
      solid::Vec3 normal, original;
      double scale = 1;
      for (size_t i = 1; i + 1 < face.size(); ++i) {
        normal = normal + solid::cross(point(i) - point(0), point(i + 1) - point(0));
        original = original + solid::cross(face[i].position - face[0].position,
                                           face[i + 1].position - face[0].position);
        scale = std::max(scale, solid::length(point(i)));
      }
      const double length = solid::length(normal);
      if (!(length > 0) || !std::isfinite(length) || solid::dot(normal, original) <= 0)
        return false;
      for (size_t i = 0; i < face.size(); ++i)
        if (std::abs(solid::dot(point(i) - point(0), normal) / length) >
            1024 * std::numeric_limits<double>::epsilon() * scale)
          return false;
      /* Existing triangle indices remain valid for convex planar triangles/quads. */
      for (size_t i = 0; i < face.size(); ++i)
        if (!(solid::dot(solid::cross(point((i + 1) % face.size()) - point(i),
                                     point((i + 2) % face.size()) - point((i + 1) % face.size())),
                         normal) > 0))
          return false;
    }
  }
  const double error = std::abs(solid::dot(a, a) - 1) + std::abs(solid::dot(b, b) - 1) +
                       std::abs(solid::dot(c, c) - 1) + std::abs(solid::dot(a, b)) +
                       std::abs(solid::dot(a, c)) + std::abs(solid::dot(b, c));
  return solid::dot(a, solid::cross(b, c)) > 0 && error < 1e-6 && std::isfinite(m.translation.x) &&
         std::isfinite(m.translation.y) && std::isfinite(m.translation.z);
}

static bool redraw_extrusion_view(bContext *C)
{
  const wmWindowManager *wm = CTX_wm_manager(C);
  const bScreen *screen = CTX_wm_screen(C);
  const ScrArea *area = CTX_wm_area(C);
  ARegion *region = CTX_wm_region(C);
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (!wm || !screen || !area || !region || !rv3d || wm->windows.first != wm->windows.last) {
    return false;
  }
  for (const ScrArea &other : screen->areabase) {
    if (other.spacetype == SPACE_VIEW3D && &other != area) {
      return false;
    }
  }
  for (const ARegion &other : area->regionbase) {
    if (other.regiontype == RGN_TYPE_WINDOW && &other != region) {
      return false;
    }
  }
  /* The evaluated edit mesh already shares the updated BMesh. Reset Workbench's
   * accumulated image for this region without an additional depsgraph update. */
  rv3d->rflag |= RV3D_GPULIGHT_UPDATE;
  ED_region_tag_redraw_no_rebuild(region);
  return true;
}

static void affine_display_update(
    bContext *C,
    Mesh &mesh,
    const bool update_normals = true,
    const eMeshBatchDirtyMode dirty = BKE_MESH_BATCH_DIRTY_RIGID_TRANSFORM,
    Object *owner = nullptr,
    const bool direct_redraw = false)
{
  /* Reuse evaluated geometry only when it directly shares this BMesh and
   * no modifier, dependent geometry or render engine needs geometry evaluation. */
  Object *object = owner ? owner : CTX_data_edit_object(C);
  const View3D *view = CTX_wm_view3d(C);
  Object *evaluated_object = nullptr;
  Mesh *evaluated = nullptr;
  bool eligible = view && ELEM(view->shading.type, OB_WIRE, OB_SOLID) && object &&
                  object->modifiers.first == nullptr;
  if (eligible) {
    const Depsgraph *depsgraph = CTX_data_depsgraph_pointer(C);
    evaluated_object = DEG_get_evaluated(depsgraph, object);
    evaluated = evaluated_object ? id_cast<Mesh *>(evaluated_object->data) : nullptr;
    eligible = evaluated && evaluated != &mesh &&
               evaluated->runtime->wrapper_type == ME_WRAPPER_TYPE_BMESH &&
               evaluated->runtime->edit_mesh &&
               evaluated->runtime->edit_mesh->bm == mesh.runtime->edit_mesh->bm &&
               (!evaluated->runtime->edit_data ||
                evaluated->runtime->edit_data->vert_positions.is_empty());
    if (eligible)
      DEG_foreach_dependent_ID(depsgraph, &mesh.id, [&](ID *id) {
        if (id != &mesh.id && id != &object->id && GS(id->name) != ID_SCE)
          eligible = false;
      });
  }
  if (eligible) {
    if (mesh.runtime->edit_mesh->looptris.is_empty())
      BKE_editmesh_looptris_calc(mesh.runtime->edit_mesh.get());
    if (update_normals) {
      EDBM_mesh_normals_update(mesh.runtime->edit_mesh.get());
    }
    if (dirty == BKE_MESH_BATCH_DIRTY_EXTRUSION_CAP) {
      mesh.tag_positions_changed_uniformly();
      evaluated->tag_positions_changed_uniformly();
      if (evaluated->runtime->edit_data) {
        evaluated->runtime->edit_data->face_centers = {};
      }
    }
    else {
      mesh.tag_positions_changed();
      evaluated->tag_positions_changed();
      BKE_mesh_wrapper_tag_positions_changed(evaluated);
    }
    const auto bounds = evaluated->bounds_min_max();
    object->runtime->bounds_eval = bounds;
    evaluated_object->runtime->bounds_eval = bounds;
    BKE_mesh_batch_cache_dirty_tag(&mesh, dirty);
    BKE_mesh_batch_cache_dirty_tag(evaluated, dirty);
    if ((dirty == BKE_MESH_BATCH_DIRTY_EXTRUSION_CAP || direct_redraw) &&
        redraw_extrusion_view(C))
    {
      return;
    }
    /* Workbench may reuse its completed shaded image until the depsgraph changes.
     * A transform evaluation refreshes that image without changing the object matrix
     * or re-evaluating independent geometry. A redraw notifier alone is insufficient. */
    DEG_id_tag_update(&object->id, ID_RECALC_TRANSFORM);
    WM_event_add_notifier(C, NC_GEOM | ND_DATA, &mesh);
    if (std::getenv("BLENDER_SOLID_PROFILE"))
      fprintf(stderr, "SOLID_GPU_REUSE\n");
    return;
  }
  EDBMUpdate_Params update{};
  update.calc_looptris = update_normals || mesh.runtime->edit_mesh->looptris.is_empty();
  update.calc_normals = update_normals;
  update.is_destructive = false;
  EDBM_update(&mesh, &update);
  DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY | ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, &mesh);
}

/* Interactive G/R/S rounds visible edit coordinates after each operation. The direct
 * delta operator starts from the immutable double precision samples. When the two have
 * diverged, prove the vertex correspondence by source identity and oriented face loops.
 * Loose samples without a vertex ID cannot be identified this way. */
static bool display_sample_order_matches(BMesh &bm, const solid::DisplayMesh &samples)
{
  const int vertex_layer = CustomData_get_offset_named(
      &bm.vdata, CD_PROP_INT32_2D, ".solid_vertex_id");
  const int face_layer = CustomData_get_offset_named(
      &bm.pdata, CD_PROP_INT32_2D, ".solid_face_id");
  if (vertex_layer < 0 || face_layer < 0 || samples.positions.size() != size_t(bm.totvert) ||
      samples.vertex_source.size() != size_t(bm.totvert) ||
      samples.polygons.size() != size_t(bm.totface) ||
      samples.face_source.size() != size_t(bm.totface))
  {
    return false;
  }
  BM_mesh_elem_table_ensure(&bm, BM_VERT | BM_FACE);
  BM_mesh_elem_index_ensure(&bm, BM_VERT);
  for (int i = 0; i < bm.totvert; i++) {
    BMVert *vertex = BM_vert_at_index(&bm, i);
    if (display_source_id(vertex, vertex_layer) != samples.vertex_source[i] ||
        (!samples.vertex_source[i] && !BM_vert_find_first_loop(vertex)))
    {
      return false;
    }
  }
  for (int i = 0; i < bm.totface; i++) {
    BMFace *face = BM_face_at_index(&bm, i);
    const auto &polygon = samples.polygons[i];
    if (display_source_id(face, face_layer) != samples.face_source[i] ||
        polygon.size() != size_t(face->len))
    {
      return false;
    }
    BMLoop *loop = BM_FACE_FIRST_LOOP(face);
    for (const int vertex : polygon) {
      if (BM_elem_index_get(loop->v) != vertex) {
        return false;
      }
      loop = loop->next;
    }
  }
  return true;
}

static void redraw_bevel(bContext *C, Mesh &mesh, const bool same_triangles)
{
  /* Like a rigid edit, a width drag with identical triangles can retain
   * the index buffers. Refresh all position and normal buffers either way. */
  affine_display_update(C,
                        mesh,
                        false,
                        same_triangles ? BKE_MESH_BATCH_DIRTY_RIGID_TRANSFORM :
                                         BKE_MESH_BATCH_DIRTY_ALL, nullptr,
                        true);
}

bool Session::preview_affine(bContext *C,
                             const solid::Affine &m,
                             std::string *error,
                             const bool use_source_samples)
{
  Mesh &mesh = *id_cast<Mesh *>(object_->data);
  if (!can_preview_affine(m) || !mesh.runtime->edit_mesh)
    return false;
  const auto start = std::chrono::steady_clock::now();
  BMesh *bm = mesh.runtime->edit_mesh->bm;
  const int normal_offset = CustomData_get_offset_named(
      &bm->ldata, CD_PROP_FLOAT3, "custom_normal");
  const bool update_normals = !rigid_selection_ || display_matrix_.columns != solid::Affine{}.columns ||
                              m.columns != solid::Affine{}.columns;

  BM_mesh_elem_table_ensure(bm, display_positions_.empty() || update_normals ? BM_VERT | BM_FACE :
                                                                            BM_VERT);
  if (display_positions_.empty()) {
    if (source_.selection.vertices.size() != source_.model->vertices.size()) {
      BM_mesh_elem_index_ensure(bm, BM_VERT);
      display_position_mask_.resize(bm->totvert, false);
      const std::unordered_set<solid::Id> selected_vertices(source_.selection.vertices.begin(),
                                                            source_.selection.vertices.end());
      const std::unordered_set<solid::Id> selected_edges(source_.selection.edges.begin(),
                                                         source_.selection.edges.end());
      const std::unordered_set<solid::Id> selected_faces(source_.selection.faces.begin(),
                                                         source_.selection.faces.end());
      auto offset = [](CustomData &data, const char *name) {
        return CustomData_get_offset_named(&data, CD_PROP_INT32_2D, name);
      };
      auto id = [](const auto *element, int offset) -> solid::Id {
        if (offset < 0)
          return 0;
        const auto &value = *static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(element, offset));
        return uint64_t(uint32_t(value.x)) | (uint64_t(uint32_t(value.y)) << 32);
      };
      const int vo = offset(bm->vdata, ".solid_vertex_id"),
                eo = offset(bm->edata, ".solid_edge_id"), fo = offset(bm->pdata, ".solid_face_id");
      for (int i = 0; i < bm->totvert; ++i)
        display_position_mask_[i] = selected_vertices.contains(id(BM_vert_at_index(bm, i), vo));
      BMIter iter;
      BMEdge *e;
      BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH)
        if (selected_edges.contains(id(e, eo))) {
          display_position_mask_[BM_elem_index_get(e->v1)] = true;
          display_position_mask_[BM_elem_index_get(e->v2)] = true;
        }
      for (int i = 0; i < bm->totface; ++i) {
        BMFace *f = BM_face_at_index(bm, i);
        const bool moving = selected_faces.contains(id(f, fo));
        BMLoop *loop = BM_FACE_FIRST_LOOP(f);
        do {
          display_normal_mask_.push_back(moving);
          if (moving)
            display_position_mask_[BM_elem_index_get(loop->v)] = true;
        } while ((loop = loop->next) != BM_FACE_FIRST_LOOP(f));
      }
    }
    /* Keep the original visible coordinates even for a direct delta, so a failed
     * validation can restore the exact pre-operation display. */
    display_positions_.reserve(bm->totvert);
    for (int i = 0; i < bm->totvert; ++i) {
      const float *p = BM_vert_at_index(bm, i)->co;
      display_positions_.push_back({p[0], p[1], p[2]});
    }
  }
  const auto *samples = use_source_samples ? source_.display_samples.get() : nullptr;
  if (use_source_samples) {
    if (!samples || samples->positions.size() != display_positions_.size()) {
      return false;
    }
    const bool same_positions = std::equal(
        samples->positions.begin(),
        samples->positions.end(),
        display_positions_.begin(),
        [](const solid::Vec3 &a, const solid::Vec3 &b) {
          return float(a.x) == b.x && float(a.y) == b.y && float(a.z) == b.z;
        });
    if (!same_positions && !display_sample_order_matches(*bm, *samples)) {
      return false;
    }
  }
  const auto &input_positions = samples ? samples->positions : display_positions_;
  // A rigid motion preserves triangle indices and geometric normals up to rotation.
  // Capture the original normals once, alongside positions, to avoid cumulative drift.
  const bool whole = rigid_selection_ && display_position_mask_.empty();
  const size_t corners = normal_offset >= 0 ? size_t(bm->totloop) : 0;
  const size_t normal_count = corners + (whole ? size_t(bm->totvert) + bm->totface : 0);
  if (display_positions_.size() != bm->totvert ||
      (update_normals && !display_normals_.empty() && display_normals_.size() != normal_count))
    return false;
  if (extrusion_cap_translation_) {
    const bool analytic = bke::solid_host::display_uses_analytic_normals(mesh);
    if (!source_.display_samples || source_.display_samples->has_analytic_normals != analytic) {
      auto samples = solid::tessellate(*source_.model, 64, error, analytic);
      if (!samples)
        return false;
      source_.display_samples = std::make_shared<const solid::DisplayMesh>(std::move(*samples));
    }
    /* Only the swept wall normals change during a cap translation. Keep exact source
     * construction and validation at confirmation, as for the planar display preview. */
    solid::Model walls = *source_.model;
    const auto wall_ids = solid::extrusion_cap_wall_surfaces(*source_.model, source_.selection);
    if (!wall_ids)
      return false;
    const std::unordered_set<solid::Id> wall_supports(wall_ids->begin(), wall_ids->end());
    for (solid::Surface &support : walls.surfaces) {
      if (!wall_supports.contains(support.id))
        continue;
      if (support.kind == solid::SurfaceKind::Extrusion) {
        support.u = support.u + m.translation;
      }
      else {
        const auto f = std::find_if(walls.faces.begin(), walls.faces.end(), [&](const auto &face) {
          return face.surface == support.id;
        });
        if (f == walls.faces.end())
          return false;
        const auto &base = *solid::edge(walls, f->outer[0].edge);
        const auto &top = *solid::edge(walls, f->outer[2].edge);
        const auto origin = solid::vertex(walls, base.vertices[0])->position;
        const auto along = solid::vertex(walls, base.vertices[1])->position - origin;
        const auto across = solid::vertex(walls, top.vertices[0])->position - origin;
        const double sign = solid::dot(solid::cross(along, across),
                                        solid::cross(support.u, support.v)) < 0 ? -1 : 1;
        support.u = along;
        support.v = (across + m.translation) * sign;
      }
    }
    auto samples = solid::translated_cap_samples(*source_.model,
                                                source_.selection,
                                                walls,
                                                *source_.display_samples,
                                                m.translation,
                                                error);
    if (!samples || !update_display_vertices(mesh, *samples, true))
      return false;
    display_matrix_ = m;
    display_preview_ = true;
    display_restored_ = false;
    affine_display_update(C, mesh, true, BKE_MESH_BATCH_DIRTY_RIGID_TRANSFORM, object_);
    if (std::getenv("BLENDER_SOLID_PROFILE"))
      fprintf(stderr, "SOLID_CURVED_CAP_DRAG update_ms=%.3f\n",
              std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
    return true;
  }
  const auto &a = m.columns[0], &b = m.columns[1], &c = m.columns[2];
  const auto direction = [&](const solid::Vec3 &p) {
    return solid::Vec3{a.x * p.x + b.x * p.y + c.x * p.z,
                       a.y * p.x + b.y * p.y + c.y * p.z,
                       a.z * p.x + b.z * p.y + c.z * p.z};
  };
  const auto position = [&](const solid::Vec3 &p) {
    const auto q = direction(p);
    return solid::Vec3{q.x + m.translation.x, q.y + m.translation.y, q.z + m.translation.z};
  };
  /* Reject overflow before changing any displayed coordinate. */
  for (size_t i = 0; i < display_positions_.size(); ++i) {
    if (!display_position_mask_.empty() && !display_position_mask_[i])
      continue;
    const auto p = position(input_positions[i]);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        std::abs(p.x) > FLT_MAX || std::abs(p.y) > FLT_MAX || std::abs(p.z) > FLT_MAX)
    {
      if (error)
        *error = "Solid transform exceeds display coordinate range";
      return false;
    }
  }
  const bool capture = update_normals && display_normals_.empty();
  if (capture) {
    display_normals_.reserve(normal_count);
  }
  // Packed in vertex order followed by each face and its corners. Capture and
  // rotate in one pass, including on the first mouse event.
  size_t index = 0;
  const auto rotate_normal = [&](float *target, const bool moving) {
    if (capture) {
      display_normals_.push_back({target[0], target[1], target[2]});
    }
    const auto &original = display_normals_[index++];
    if (!moving) {
      return;
    }
    const auto n = direction(original);
    copy_v3_v3(target, float3(n.x, n.y, n.z));
  };
  for (int i = 0; i < bm->totvert; ++i) {
    if (!display_position_mask_.empty() && !display_position_mask_[i])
      continue;
    const auto p = position(input_positions[i]);
    BMVert *v = BM_vert_at_index(bm, i);
    copy_v3_v3(v->co, float3(p.x, p.y, p.z));
    if (whole && update_normals) {
      rotate_normal(v->no, true);
    }
  }
  for (int i = 0; update_normals && (whole || normal_offset >= 0) && i < bm->totface; ++i) {
    BMFace *f = BM_face_at_index(bm, i);
    if (whole) {
      rotate_normal(f->no, true);
      if (normal_offset < 0) {
        continue;
      }
    }
    bool deformed = false;
    if (!rigid_selection_) {
      BMLoop *l = BM_FACE_FIRST_LOOP(f);
      do {
        deformed |= display_position_mask_[BM_elem_index_get(l->v)];
      } while ((l = l->next) != BM_FACE_FIRST_LOOP(f));
      if (deformed)
        BM_face_calc_normal(f, f->no);
    }
    BMLoop *loop = BM_FACE_FIRST_LOOP(f);
    do {
      const bool moving = display_normal_mask_.empty() || display_normal_mask_[index];
      float *target = BM_ELEM_CD_GET_FLOAT_P(loop, normal_offset);
      rotate_normal(target, moving && !deformed);
      if (deformed) {
        copy_v3_v3(target, f->no);
      }
    } while ((loop = loop->next) != BM_FACE_FIRST_LOOP(f));
  }
  display_matrix_ = m;
  display_preview_ = true;
  display_restored_ = false;
  affine_display_update(
      C, mesh, update_normals && !whole, BKE_MESH_BATCH_DIRTY_RIGID_TRANSFORM, object_);
  if (std::getenv("BLENDER_SOLID_PROFILE"))
    fprintf(stderr,
            "%s update_ms=%.3f\n",
            rigid_selection_ ? "SOLID_AFFINE_DRAG" : "SOLID_PLANAR_DRAG",
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                .count());
  return true;
}

/** Carry the double-precision display samples and analytic normals through a rigid edit so
 * subsequent edits can reuse the sampling. */
static std::shared_ptr<const solid::DisplayMesh> rigid_display_samples(
    const Mesh &mesh,
    const bool budget,
    const bke::solid_host::Snapshot &source,
    const solid::Model &transformed,
    const solid::Affine &matrix)
{
  if (!source.display_samples) {
    return {};
  }
  auto display = bke::solid_host::copy_display_for_transform(mesh, *source.display_samples, budget);
  const bool all = source.selection.vertices.size() == source.model->vertices.size();
  std::vector<bool> moved;
  std::unordered_set<solid::Id> faces;
  if (!all) {
    moved.resize(display->positions.size());
    const std::unordered_set<solid::Id> vertices(source.selection.vertices.begin(),
                                                 source.selection.vertices.end());
    const std::unordered_set<solid::Id> edges(source.selection.edges.begin(),
                                              source.selection.edges.end());
    faces.insert(source.selection.faces.begin(), source.selection.faces.end());
    for (size_t i = 0; i < display->positions.size(); ++i) {
      moved[i] = vertices.contains(display->vertex_source[i]);
    }
    for (size_t i = 0; i < display->edges.size(); ++i) {
      if (edges.contains(display->edge_source[i])) {
        const auto [a, b] = display->edges[i];
        moved[a] = moved[b] = true;
      }
    }
  }
  const auto &[a, b, c] = matrix.columns;
  const double det = solid::dot(a, solid::cross(b, c));
  const auto na = solid::cross(b, c) / det, nb = solid::cross(c, a) / det,
             nc = solid::cross(a, b) / det;
  const bool rotate = display->has_analytic_normals && matrix.columns != solid::Affine{}.columns;
  if (!all || rotate) {
    for (size_t i = 0; i < display->polygons.size(); ++i) {
      if (!all) {
        if (!faces.contains(display->face_source[i])) {
          continue;
        }
        for (const int point : display->polygons[i]) {
          moved[point] = true;
        }
      }
      if (rotate) {
        for (auto &normal : display->corner_normals[i]) {
          const auto n = na * normal.x + nb * normal.y + nc * normal.z;
          const double size = solid::length(n);
          if (size > 0) {
            normal = n / size;
          }
        }
      }
    }
  }
  const solid::IdIndex<solid::Vertex> target_vertices(transformed.vertices);
  for (size_t i = 0; i < display->positions.size(); ++i) {
    if (const solid::Id id = display->vertex_source[i]) {
      display->positions[i] = target_vertices.at(id)->position;
    }
    else if (all || moved[i]) {
      const auto p = display->positions[i];
      display->positions[i] = a * p.x + b * p.y + c * p.z + matrix.translation;
    }
  }
  return display;
}

std::optional<solid::EditResult> Session::transformed(const solid::Affine &matrix,
                                                       std::string *error) const
{
  /* Only the immutable input has a certificate. Any deformed candidate must
   * still pass its own checks before it can be displayed or committed. */
  std::optional<solid::detail::ScopedSourceValidation> checked;
  if (source_.validation && source_.validation->matches(source_.model)) {
    checked.emplace(*source_.validation);
  }
  return solid::transform_selected(*source_.model, source_.selection, matrix, error);
}

bool Session::commit_affine(bContext *C, std::string *error)
{
  if (!display_preview_)
    return true;
  solid::detail::ScopedParameterCurveProofs parameter_proofs;
  const auto start = std::chrono::steady_clock::now();
  const bool validated_components = rigid_selection_ && source_.validation &&
      source_.validation->matches(source_.model) &&
      !source_.validation->spline_trim_bounds().empty() &&
      (!source_.model->affine_source ||
       source_.selection.vertices.size() == source_.model->vertices.size()) &&
      (display_matrix_.columns != solid::Affine{}.columns ||
       display_matrix_.translation != solid::Vec3{});
  if (!validated_components && source_.validation && source_.validation->matches(source_.model)) {
    parameter_proofs.reuse_verified_spline_trims(*source_.validation);
  }
  bke::solid_host::Snapshot next{};
  next.revision = revision_;
  if (validated_components) {
    next.selection = source_.selection;
    next.validation = source_.validation->transform_spline_components(
        next.selection, display_matrix_, error);
    if (!next.validation) {
      return false;
    }
    next.model = next.validation->shared_model();
  }
  else {
    auto result = transformed(display_matrix_, error);
    if (!result) {
      return false;
    }
    if (!rigid_selection_) {
      /* Reconcile the display with the checked source once, on confirmation. */
      if (!apply(C, std::move(*result), error))
        return false;
      display_preview_ = false;
      if (std::getenv("BLENDER_SOLID_PROFILE"))
        fprintf(stderr,
                "SOLID_PLANAR_COMMIT update_ms=%.3f\n",
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                    .count());
      return true;
    }
    next.model = std::make_shared<const solid::Model>(std::move(result->model));
    next.selection = std::move(result->selection);
  }
  Mesh &mesh = *id_cast<Mesh *>(object_->data);
  next.display_samples = rigid_display_samples(mesh, false, source_, *next.model, display_matrix_);
  const auto committed_model = next.model;
  if (!bke::solid_host::publish(mesh, std::move(next), revision_, error))
    return false;
  bke::solid_host::transport_budget_samples(mesh, source_.model, [&](const auto &samples) {
    bke::solid_host::Snapshot sampled{source_.model, source_.selection, revision_, samples};
    return rigid_display_samples(mesh, true, sampled, *committed_model, display_matrix_);
  });
  ++revision_;
  display_preview_ = false;
  /* The same BMesh already occupies the confirmed position. Do not replace it. */
  DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY | ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, &mesh);
  return true;
}

bool Session::restore(bContext *C, std::string *error)
{
  if (partial_cache_) {
    BM_mesh_partial_destroy(partial_cache_);
    partial_cache_ = nullptr;
    partial_mask_.clear();
  }
  if (!display_preview_ && (display_restored_ || revision_ == source_.revision))
    return true;
  if (display_preview_) {
    solid::Affine identity;
    identity.columns = {solid::Vec3{1, 0, 0}, solid::Vec3{0, 1, 0}, solid::Vec3{0, 0, 1}};
    if (!preview_affine(C, identity, error))
      return false;
    /* Translations leave the normals in place. Restore the original floats only
     * when a preview captured them for a rotation or deformation. */
    if (!display_normals_.empty() && (!rigid_selection_ || !display_position_mask_.empty())) {
      Mesh &mesh = *id_cast<Mesh *>(object_->data);
      BMesh *bm = mesh.runtime->edit_mesh->bm;
      const int offset = CustomData_get_offset_named(&bm->ldata, CD_PROP_FLOAT3, "custom_normal");
      BLI_assert(offset < 0 || display_normals_.size() == bm->totloop);
      size_t index = 0;
      for (int i = 0; offset >= 0 && i < bm->totface; ++i) {
        BMFace *f = BM_face_at_index(bm, i);
        BMLoop *loop = BM_FACE_FIRST_LOOP(f);
        do {
          const auto n = display_normals_[index++];
          copy_v3_v3(BM_ELEM_CD_GET_FLOAT_P(loop, offset), float3(n.x, n.y, n.z));
        } while ((loop = loop->next) != BM_FACE_FIRST_LOOP(f));
      }
    }
    display_preview_ = false;
    display_restored_ = true;
    return true;
  }
  if (reuse_spline_display_ && source_.display_samples) {
    spline_display_cache_ = source_spline_display_cache_;
  }
  const bool restored = replace_display(C,
                         *object_,
                         source_,
                         revision_,
                         error,
                         false,
                         nullptr,
                         nullptr,
                         nullptr,
                         &source_,
                         {},
                         &appearance_backup_,
                         reuse_spline_display_ ? &spline_display_cache_ : nullptr);
  display_restored_ = restored;
  return restored;
}

}  // namespace ed::solid_editor

namespace {

static double3 host_point(const solid::Vec3 &p)
{
  return {p.x, p.y, p.z};
}

static std::optional<solid::EditResult> bevel_result(const bke::solid_host::Snapshot &source,
                                                     double width,
                                                     bool vertices_only,
                                                     std::string *error,
                                                     int subdivisions,
                                                     solid::CornerTopology corner_topology,
                                                     std::string *warning = nullptr)
{
  solid::detail::ScopedParameterCurveProofs parameter_proofs;
  if (source.validation && source.validation->matches(source.model)) {
    parameter_proofs.reuse_verified_spline_trims(*source.validation);
  }
  if (subdivisions > 0) {
    return solid::fillet(
        *source.model,
        source.selection,
        width,
        subdivisions,
        error,
        vertices_only,
        warning,
        corner_topology);
  }
  return solid::chamfer(*source.model, source.selection, width, vertices_only, error);
}

static wmOperatorStatus sketch_add_exec(bContext *C, wmOperator *op)
{
  const int type = RNA_enum_get(op->ptr, "type");
  const double size = RNA_float_get(op->ptr, "size");
  solid::Model model;
  solid::Selection selection;
  std::string error;
  if (type == 3) {
    auto c = solid::circle({0, 0, 0}, {size, 0, 0}, {0, 0, 1}, &error);
    if (!c || !solid::append_curve(model, *c, 0, 2 * M_PI, 0, 0, true, &selection, &error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  else if (type) {
    const std::vector<solid::Vec3> points = type == 1 ?
                                                std::vector<solid::Vec3>{{-size, 0, 0},
                                                                         {size, 0, 0}} :
                                                std::vector<solid::Vec3>{{-size, -size, 0},
                                                                         {size, -size, 0},
                                                                         {size, size, 0},
                                                                         {-size, size, 0},
                                                                         {-size, -size, 0}};
    solid::Id previous = 0, first = 0;
    for (size_t i = 1; i < points.size(); ++i) {
      auto c = solid::line(points[i - 1], points[i], &error);
      solid::Selection added;
      if (!c || !solid::append_curve(model,
                                     *c,
                                     0,
                                     1,
                                     previous,
                                     type == 2 && i + 1 == points.size() ? first : 0,
                                     false,
                                     &added,
                                     &error))
      {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
      if (!first)
        first = added.vertices.front();
      previous = added.vertices.back();
      selection.vertices.insert(
          selection.vertices.end(), added.vertices.begin(), added.vertices.end());
    }
  }
  selection = solid::normalize_selection(model, std::move(selection));
  auto *storage = bke::solid_host::storage_create(std::move(model), std::move(selection), &error);
  if (!storage) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  float location[3], rotation[3];
  ushort local_view_bits;
  bool enter_editmode;
  ed::object::add_generic_get_opts(
      C, op, 'Z', location, rotation, nullptr, &enter_editmode, &local_view_bits, nullptr);
  Object *object = ed::object::add_type(
      C, OB_MESH, "SolidSketch", location, rotation, false, local_view_bits);
  Mesh &mesh = *id_cast<Mesh *>(object->data);
  mesh.solid_storage = storage;
  auto display = bke::solid_host::display_mesh(*bke::solid_host::read(mesh), 64, &error);
  if (!display) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  BKE_mesh_nomain_to_mesh(display.release(), &mesh, object, false);
  CTX_data_scene(C)->toolsettings->selectmode = 1;
  if (!ed::object::editmode_enter_ex(CTX_data_main(C), CTX_data_scene(C), object, 0, op->reports))
    return OPERATOR_CANCELLED;
  DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY | ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, object);
  WM_event_add_notifier(C, NC_SCENE | ND_MODE, nullptr);
  if (CTX_wm_area(C) && CTX_wm_area(C)->spacetype == SPACE_VIEW3D) {
    WM_toolsystem_ref_set_by_id(C, type <= 1 ? "builtin.nurbs_draw_line" : "builtin.select_box");
  }
  return OPERATOR_FINISHED;
}

static bool solid_edit_poll(bContext *C)
{
  return ed::solid_editor::edit_poll(C);
}

static std::optional<solid::Profile> prepare(const ed::solid_editor::Session &session,
                                             std::string &error,
                                             const bool allow_boundary_cap = false)
{
  const auto &source = session.source();
  if (!allow_boundary_cap && source.selection.mode == 2 && source.selection.edges.size() == 1) {
    const auto *edge = solid::edge(*source.model, source.selection.edges.front());
    if (edge && edge->vertices[0] != edge->vertices[1]) {
      return {};
    }
  }
  solid::detail::ScopedParameterCurveProofs parameter_proofs;
  std::optional<solid::detail::ScopedSourceValidation> validated_source;
  if (source.validation && source.validation->matches(source.model)) {
    parameter_proofs.reuse_verified_spline_trims(*source.validation);
    validated_source.emplace(*source.validation);
  }
  return solid::prepare_profile(
      *source.model, source.selection, &error, allow_boundary_cap);
}

static solid::Selection selection_for_face(const solid::Model &model,
                                            const solid::Id face_id,
                                            const int mode)
{
  solid::Selection selection;
  selection.mode = mode & 4 ? 4 : mode & 2 ? 2 : 1;
  const solid::Face *face = solid::face(model, face_id);
  if (!face)
    return selection;
  if (selection.mode == 4) {
    selection.faces.push_back(face_id);
    selection.active = face_id;
    return selection;
  }
  auto select_boundary = [&](const std::vector<solid::Coedge> &loop) {
    for (const solid::Coedge &use : loop) {
      const solid::Edge *edge = solid::edge(model, use.edge);
      if (!edge)
        continue;
      if (selection.mode == 2) {
        selection.edges.push_back(edge->id);
      }
      else {
        selection.vertices.push_back(edge->vertices[0]);
        selection.vertices.push_back(edge->vertices[1]);
      }
    }
  };
  select_boundary(face->outer);
  for (const auto &hole : face->holes)
    select_boundary(hole);
  if (selection.mode == 2 && !selection.edges.empty())
    selection.active = selection.edges.back();
  else if (selection.mode == 1 && !selection.vertices.empty())
    selection.active = selection.vertices.back();
  return selection;
}

static wmOperatorStatus fill_exec(bContext *C, wmOperator *op)
{
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  auto profile = session ? prepare(*session, error, true) : std::nullopt;
  if (session && !profile) {
    const auto &source = session->source();
    solid::EditResult connected{*source.model, source.selection};
    std::vector<solid::Id> endpoints;
    if (source.selection.vertices.size() == 2 && source.selection.edges.empty())
      endpoints = source.selection.vertices;
    else if (source.selection.faces.empty()) {
      std::unordered_map<solid::Id, int> degree;
      for (solid::Id id : source.selection.edges)
        for (solid::Id v : solid::edge(*source.model, id)->vertices)
          degree[v]++;
      bool chain = true;
      for (auto [id, count] : degree) {
        if (count == 1)
          endpoints.push_back(id);
        else if (count != 2)
          chain = false;
      }
      if (!chain)
        endpoints.clear();
    }
    if (endpoints.size() == 2) {
      auto line = solid::line(solid::vertex(connected.model, endpoints[0])->position,
                              solid::vertex(connected.model, endpoints[1])->position,
                              &error);
      if (line && solid::append_curve(connected.model,
                                      *line,
                                      0,
                                      1,
                                      endpoints[0],
                                      endpoints[1],
                                      false,
                                      &connected.selection,
                                      &error))
      {
        if (source.selection.vertices.size() == 2) {
          if (!session->apply(C, std::move(connected), &error)) {
            BKE_report(op->reports, RPT_ERROR, error.c_str());
            return OPERATOR_CANCELLED;
          }
          return OPERATOR_FINISHED;
        }
        error.clear();
        profile = solid::prepare_profile(connected.model, connected.selection, &error, true);
      }
    }
  }
  solid::Selection selection;
  selection.mode = session->source().selection.mode;
  if (profile)
    selection = selection_for_face(profile->model, profile->face, selection.mode);
  if (!profile || !session->apply(C, {std::move(profile->model), std::move(selection)}, &error)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

static double distance_get(wmOperator *op)
{
  const std::string exact = RNA_string_get(op->ptr, "distance_exact");
  if (exact.empty()) {
    return RNA_float_get(op->ptr, "distance");
  }
  char *end;
  const double value = std::strtod(exact.c_str(), &end);
  if (end != exact.c_str() + exact.size()) {
    return NAN;
  }
  const float displayed = RNA_float_get(op->ptr, "distance");
  /* Keep double precision on replay, but honor a subsequent edit in the Adjust panel. */
  return float(value) == displayed ? value : double(displayed);
}

static std::optional<std::vector<solid::Vec3>> selected_face_normal_sums(
    const bke::solid_host::Snapshot &source, std::string *error)
{
  if (source.selection.faces.empty()) {
    if (error)
      *error = "Select one or more faces to extrude along their normals";
    return {};
  }

  std::optional<solid::DisplayMesh> generated_display;
  const solid::DisplayMesh *display = source.display_samples.get();
  auto display_has_selected_faces = [&]() {
    if (!display || display->face_source.size() != display->polygons.size())
      return false;
    std::unordered_set<solid::Id> missing(source.selection.faces.begin(),
                                          source.selection.faces.end());
    for (const solid::Id face_id : display->face_source)
      missing.erase(face_id);
    return missing.empty();
  };
  /* Display samples are runtime-only and may be absent after loading or after a source edit that
   * did not retain its tessellation cache. Rebuild them from the same immutable model used by the
   * extrusion, and also recover from a stale cache whose face IDs no longer cover the selection. */
  if (!display_has_selected_faces()) {
    generated_display = solid::tessellate(*source.model, 64, error);
    if (!generated_display)
      return {};
    display = &*generated_display;
  }
  if (!display_has_selected_faces()) {
    if (error)
      *error = "Could not map selected Solid faces to display samples for normal extrusion";
    return {};
  }

  std::vector<solid::Vec3> sums(source.selection.faces.size());
  std::vector<double> areas(source.selection.faces.size(), 0.0);
  std::vector<solid::Vec3> representatives(source.selection.faces.size());
  for (size_t polygon_index = 0; polygon_index < display->polygons.size(); ++polygon_index) {
    const auto found = std::find(source.selection.faces.begin(),
                                 source.selection.faces.end(),
                                 display->face_source[polygon_index]);
    if (found == source.selection.faces.end())
      continue;
    const std::vector<int> &polygon = display->polygons[polygon_index];
    if (polygon.size() < 3)
      continue;
    const solid::Vec3 origin = display->positions[size_t(polygon[0])];
    solid::Vec3 area_normal{};
    for (size_t i = 1; i + 1 < polygon.size(); ++i)
      area_normal = area_normal + solid::cross(
                                      display->positions[size_t(polygon[i])] - origin,
                                      display->positions[size_t(polygon[i + 1])] - origin);
    const double area = solid::length(area_normal) * .5;
    if (!(area > 0))
      continue;
    solid::Vec3 normal = area_normal / solid::length(area_normal);
    if (polygon_index < display->corner_normals.size() &&
        display->corner_normals[polygon_index].size() == polygon.size())
    {
      solid::Vec3 smooth_normal{};
      for (const solid::Vec3 corner_normal : display->corner_normals[polygon_index])
        smooth_normal = smooth_normal + corner_normal;
      if (solid::length(smooth_normal) > 0)
        normal = smooth_normal / solid::length(smooth_normal);
    }
    const size_t face_index = size_t(found - source.selection.faces.begin());
    if (areas[face_index] == 0)
      representatives[face_index] = normal;
    sums[face_index] = sums[face_index] + normal * area;
    areas[face_index] += area;
  }
  for (size_t i = 0; i < sums.size(); ++i) {
    if (areas[i] > 0 && solid::length(sums[i]) < areas[i] * 1e-10)
      sums[i] = representatives[i] * areas[i];
    if (!(areas[i] > 0) || !(solid::length(sums[i]) > 0)) {
      if (error)
        *error = "Could not calculate an analytic extrusion direction for every selected face";
      return {};
    }
  }
  return sums;
}

static std::optional<solid::EditResult> extrude_individual_faces(
    const bke::solid_host::Snapshot &source, const double distance, std::string *error)
{
  if (source.selection.faces.size() == 1) {
    auto result = solid::extrude_individual_normals(
        *source.model, source.selection, distance, error);
    if (result)
      return result;
    /* Some analytic supports have no exact parallel-offset construction. For
     * individual extrusion, a rigid cap moved along its sampled face normal is
     * still the same operation Blender performs on a mesh face. */
    if (error)
      error->clear();
  }

  const auto normal_sums = selected_face_normal_sums(source, error);
  if (!normal_sums)
    return {};
  std::vector<solid::Vec3> offsets;
  offsets.reserve(normal_sums->size());
  for (const solid::Vec3 normal : *normal_sums)
    offsets.push_back(normal * (distance / solid::length(normal)));
  return solid::extrude_faces_individually(
      *source.model, source.selection, offsets, error);
}

static void finish_sketch_extrusion(bContext *C)
{
  if (bToolRef *tool = WM_toolsystem_ref_from_context(C)) {
    if (STRPREFIX(tool->idname, "builtin.nurbs_draw_"))
      WM_toolsystem_ref_set_by_id(C, "builtin.select_box");
  }
}

static bool apply_profile_extrusion(bContext *C,
                                    ed::solid_editor::Session &session,
                                    solid::PreparedExtrusion::Preview result,
                                    int selection_mode,
                                    bool reuse_topology,
                                    std::string &error,
                                    bool local_preview = false)
{
  auto selection = selection_for_face(*result.model, result.selection.active, selection_mode);
  bke::solid_host::Snapshot candidate{std::move(result.model),
                                      std::move(selection),
                                      session.source().revision,
                                      std::move(result.samples),
                                      std::move(result.validation)};
  if (local_preview) {
    return session.apply_extrusion(
        C, std::move(candidate), error, reuse_topology, result.face_sources);
  }
  return session.apply(C, std::move(candidate), &error, reuse_topology, result.face_sources);
}

static bool apply_region_extrusion(bContext *C,
                                   ed::solid_editor::Session &session,
                                   solid::PreparedFaceRegionExtrusion::Preview result,
                                   std::string &error)
{
  bke::solid_host::Snapshot candidate{std::move(result.model),
                                      std::move(result.selection),
                                      session.source().revision,
                                      std::move(result.samples),
                                      std::move(result.validation)};
  return session.apply_extrusion(C, std::move(candidate), error, true, result.face_sources);
}

static wmOperatorStatus extrude_exec(bContext *C, wmOperator *op)
{
  std::string error;
  auto preview = ed::solid_editor::Session::begin(C, &error);
  auto profile = preview ? prepare(*preview, error) : std::nullopt;
  const int selection_mode = preview ? preview->source().selection.mode : 1;
  const int method = RNA_enum_get(op->ptr, "method");
  std::optional<solid::EditResult> result;
  float offset[3];
  RNA_float_get_array(op->ptr, "offset", offset);
  const bool vector_offset = !math::is_zero(float3(offset));
  const bool normals_method = method == 1 || method == 2;
  if (profile && !profile->attached && selection_mode == 4 && !vector_offset &&
      ELEM(method, 0, 1))
  {
    const auto *source = preview->validate_source(&error);
    const auto prepared = source ?
                              solid::PreparedExtrusion::create(
                                  std::move(*profile), *source, &error) :
                              std::nullopt;
    auto extrusion = prepared ? prepared->execute(distance_get(op), &error) : std::nullopt;
    preview->reuse_spline_display();
    if (!extrusion ||
        !apply_profile_extrusion(C, *preview, std::move(*extrusion), selection_mode, false, error))
    {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
    finish_sketch_extrusion(C);
    return OPERATOR_FINISHED;
  }
  if (preview && method == 3 && selection_mode == 4 &&
      !preview->source().selection.faces.empty())
  {
    solid::Vec3 manifold_offset{offset[0], offset[1], offset[2]};
    if (!vector_offset) {
      const auto normal_sums = selected_face_normal_sums(preview->source(), &error);
      if (normal_sums) {
        solid::Vec3 normal{};
        for (const solid::Vec3 sum : *normal_sums)
          normal = normal + sum;
        if (!(solid::length(normal) > 1e-12))
          normal = normal_sums->front();
        manifold_offset = normal * (distance_get(op) / solid::length(normal));
      }
    }
    if (solid::length(manifold_offset) > 0)
      result = solid::extrude_manifold(
          *preview->source().model, preview->source().selection, manifold_offset, &error);
  }
  else if (preview && method == 2 && selection_mode == 4 &&
      !preview->source().selection.faces.empty())
  {
    result = extrude_individual_faces(preview->source(), distance_get(op), &error);
  }
  else if (preview && method == 1 && profile && !profile->attached) {
    result = solid::extrude(*profile, distance_get(op), &error);
  }
  else if (preview && normals_method && selection_mode == 4 &&
           !preview->source().selection.faces.empty())
  {
    error.clear();
    result = method == 1 ?
        solid::extrude_region_normals(*preview->source().model,
                                      preview->source().selection,
                                      distance_get(op),
                                      RNA_boolean_get(op->ptr, "use_even_offset"), &error) :
        solid::extrude_individual_normals(*preview->source().model,
                                          preview->source().selection, distance_get(op), &error);
  }
  else if (preview && (vector_offset || !profile)) {
    error.clear();
    const auto *validation = selection_mode == 2 ? preview->validate_source(&error) : nullptr;
    result = solid::extrude_elements(*preview->source().model,
                                     preview->source().selection,
                                     vector_offset ? solid::Vec3{offset[0], offset[1], offset[2]} :
                                                     solid::Vec3{0, 0, distance_get(op)},
                                     &error, validation);
  }
  else if (preview && profile && profile->attached && selection_mode == 4)
    result = solid::extrude_elements(*preview->source().model,
                                     preview->source().selection,
                                     profile->normal * distance_get(op),
                                     &error);
  else if (profile)
    result = solid::extrude(*profile, distance_get(op), &error);
  if (result && profile && !vector_offset && method != 3 && method != 2)
    result->selection = selection_for_face(
        result->model, result->selection.active, selection_mode);
  if (result) {
    /* A changed shared rim can prevent appending the patch directly. Keep
     * all compatible spline faces available to the full display update. */
    preview->reuse_spline_display();
  }
  if (!result || !preview->apply(
                     C, std::move(*result), &error, false, nullptr, nullptr, nullptr,
                     selection_mode == 2)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  finish_sketch_extrusion(C);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus extrude_repeat_exec(bContext *C, wmOperator *op)
{
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  if (!session) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }

  const int steps = RNA_int_get(op->ptr, "steps");
  if (steps == 0)
    return OPERATOR_FINISHED;

  float offset[3];
  PropertyRNA *offset_property = RNA_struct_find_property(op->ptr, "offset");
  if (RNA_property_is_set(op->ptr, offset_property)) {
    RNA_property_float_get_array(op->ptr, offset_property, offset);
  }
  else if (const RegionView3D *rv3d = CTX_wm_region_view3d(C)) {
    normalize_v3_v3(offset, rv3d->persinv[2]);
  }
  else {
    offset[0] = 0;
    offset[1] = 0;
    offset[2] = 1;
  }
  mul_v3_fl(offset, RNA_float_get(op->ptr, "scale_offset"));
  const solid::Vec3 delta{offset[0], offset[1], offset[2]};

  const auto &source = session->source();
  solid::Model model = *source.model;
  solid::Selection selection = source.selection;
  std::unordered_map<solid::Id, solid::EditedFaceSource> face_sources;
  for (int i = 0; i < steps; ++i) {
    std::optional<solid::EditResult> next;
    bool used_profile = false;
    if (i == 0) {
      error.clear();
      auto profile = solid::prepare_profile(model, selection, &error);
      if (profile && !profile->attached) {
        used_profile = true;
        const double distance = solid::dot(delta, profile->normal);
        if (distance == 0) {
          error = "Repeated extrusion of a sketch needs an offset along its profile normal";
          break;
        }
        next = solid::extrude(*profile, distance, &error);
        if (next)
          next->selection = selection_for_face(
              next->model, next->selection.active, source.selection.mode);
      }
    }
    if (!used_profile) {
      error.clear();
      if (i == 1 && steps - i >= 2) {
        next = solid::repeat_planar_cap(model, selection, delta, steps - i);
      }
      if (next) {
        i = steps - 1;
      }
      else {
        next = solid::extrude_elements(model, selection, delta, &error);
      }
    }
    if (!next)
      break;
    for (solid::EditedFaceSource entry : next->face_sources) {
      if (const auto previous = face_sources.find(entry.source); previous != face_sources.end()) {
        entry.source = previous->second.source;
        if (entry.placement && previous->second.placement) {
          // Repeat uses only translated caps, so the displacements add in object space.
          entry.placement->translation = entry.placement->translation +
                                         previous->second.placement->translation;
        }
        else {
          entry.placement.reset();
        }
      }
      face_sources.insert_or_assign(entry.face, entry);
    }
    model = std::move(next->model);
    selection = std::move(next->selection);
  }

  std::vector<solid::EditedFaceSource> appearance;
  for (const solid::Face &face : model.faces) {
    if (const auto entry = face_sources.find(face.id); entry != face_sources.end()) {
      appearance.push_back(entry->second);
    }
  }
  if (error.empty() &&
      !session->apply(C, {std::move(model), std::move(selection), std::move(appearance)}, &error))
  {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  if (!error.empty()) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

/* Reuse the tessellation when the selected caps translate along the same sweep and
 * the surrounding display faces stretch along their existing rails. */
class ExtrusionDrag {
  struct Corner {
    BMVert *vertex;
    solid::Vec3 position;
  };

  BMesh *bmesh_;
  std::vector<Corner> corners_;
  BMFace *edge_wall_ = nullptr;
  solid::Vec3 initial_offset_;
  solid::Vec3 offset_;

  ExtrusionDrag(BMesh &bm, solid::Vec3 offset)
      : bmesh_(&bm), initial_offset_(offset), offset_(offset)
  {
  }

 public:
  // A single straight edge makes one quad. Its two new corners can follow
  // an unconstrained mouse offset without rebuilding the rest of the cage.
  static std::optional<ExtrusionDrag> create_edge(Mesh &mesh, solid::Vec3 offset)
  {
    BMesh &bm = *mesh.runtime->edit_mesh->bm;
    if (bm.totedgesel != 1 || bm.totvertsel != 2 || bm.totfacesel) {
      return {};
    }
    const auto current = bke::solid_host::read(mesh);
    if (!current || current->selection.edges.size() != 1) {
      return {};
    }
    const auto &model = *current->model;
    const auto *edge = solid::edge(model, current->selection.edges.front());
    if (!edge || solid::curve(model, edge->curve)->kind != solid::CurveKind::Line) {
      return {};
    }
    const int layer = CustomData_get_offset_named(&bm.vdata, CD_PROP_INT32_2D, ".solid_vertex_id");
    if (layer < 0) {
      return {};
    }
    BMIter iter;
    BMEdge *top;
    BM_ITER_MESH (top, &iter, &bm, BM_EDGES_OF_MESH) {
      if (!BM_elem_flag_test(top, BM_ELEM_SELECT)) {
        continue;
      }
      if (!BM_edge_is_boundary(top) || top->l->f->len != 4) {
        return {};
      }
      ExtrusionDrag drag(bm, offset);
      drag.edge_wall_ = top->l->f;
      for (BMVert *v : {top->v1, top->v2}) {
        const auto id = ed::solid_editor::display_source_id(v, layer);
        if (id != edge->vertices[0] && id != edge->vertices[1]) {
          return {};
        }
        drag.corners_.push_back({v, solid::vertex(model, id)->position});
      }
      return drag;
    }
    return {};
  }

  static std::optional<ExtrusionDrag> create(Mesh &mesh,
                                             const solid::DisplayMesh &display,
                                             solid::Vec3 offset,
                                             const bool local_display)
  {
    BMesh &bm = *mesh.runtime->edit_mesh->bm;
    if (bm.selectmode != SCE_SELECT_FACE || !bm.totfacesel ||
        bm.totvert != display.positions.size() || bm.totface != display.polygons.size())
    {
      return {};
    }
    const int vertex_layer = CustomData_get_offset_named(&bm.vdata, CD_PROP_INT32_2D,
                                                         ".solid_vertex_id");
    std::unordered_map<solid::Id, solid::Vec3> native_positions;
    if (local_display) {
      if (vertex_layer < 0) {
        return {};
      }
      for (size_t i = 0; i < display.vertex_source.size(); ++i) {
        if (const solid::Id id = display.vertex_source[i]) {
          native_positions.emplace(id, display.positions[i]);
        }
      }
    }
    else {
      BM_mesh_elem_index_ensure(&bm, BM_VERT);
    }
    const auto position = [&](const BMVert *vertex) -> std::optional<solid::Vec3> {
      if (!local_display) {
        return display.positions[BM_elem_index_get(vertex)];
      }
      const auto found = native_positions.find(ed::solid_editor::display_source_id(vertex,
                                                                                    vertex_layer));
      return found == native_positions.end() ? std::nullopt : std::optional(found->second);
    };
    std::unordered_set<BMVert *> moving;
    BMIter iter;
    BMFace *cap;
    BM_ITER_MESH (cap, &iter, &bm, BM_FACES_OF_MESH) {
      if (!BM_elem_flag_test(cap, BM_ELEM_SELECT)) {
        continue;
      }
      BMIter cap_iter;
      BMVert *vertex;
      BM_ITER_ELEM (vertex, &cap_iter, cap, BM_VERTS_OF_FACE) {
        moving.insert(vertex);
      }
    }
    ExtrusionDrag drag(bm, offset);
    drag.corners_.reserve(moving.size());
    std::unordered_set<const BMFace *> walls;
    for (BMVert *vertex : moving) {
      const auto p = position(vertex);
      if (!p || float3(vertex->co) != float3(p->x, p->y, p->z)) {
        return {};
      }
      BMIter vertex_iter;
      BMEdge *edge;
      BM_ITER_ELEM (edge, &vertex_iter, vertex, BM_EDGES_OF_VERT) {
        if (BM_edge_is_wire(edge)) {
          return {};
        }
      }
      BMFace *face;
      BM_ITER_ELEM (face, &vertex_iter, vertex, BM_FACES_OF_VERT) {
        if (!BM_elem_flag_test(face, BM_ELEM_SELECT)) {
          walls.insert(face);
        }
      }
      drag.corners_.push_back({vertex, *p});
    }
    const double sweep_length = solid::length(offset);
    const auto is_rail = [&](const BMLoop *top, const BMLoop *base) {
      const auto a = position(top->v), b = position(base->v);
      if (!a || !b) {
        return false;
      }
      const double epsilon = 128 * std::numeric_limits<double>::epsilon() *
                             std::max({sweep_length, solid::length(*a), solid::length(*b)});
      return epsilon < sweep_length * 1e-6 && solid::length(*a - *b - offset) <= epsilon;
    };
    for (const BMFace *wall : walls) {
      if (wall->len != 4) {
        return {};
      }
      const BMLoop *first = BM_FACE_FIRST_LOOP(wall);
      const BMLoop *top = first;
      while (!(moving.contains(top->v) && !moving.contains(top->prev->v))) {
        top = top->next;
        if (top == first) {
          return {};
        }
      }
      if (!moving.contains(top->next->v) || moving.contains(top->next->next->v) ||
          !is_rail(top, top->prev) || !is_rail(top->next, top->next->next))
      {
        return {};
      }
    }
    return drag;
  }

  bool moved() const
  {
    return offset_ != initial_offset_;
  }

  bool update(bContext *C, Mesh &mesh, solid::Vec3 offset)
  {
    const double scale = solid::length(initial_offset_) * solid::length(offset);
    if (!mesh.runtime->edit_mesh || mesh.runtime->edit_mesh->bm != bmesh_ ||
        !std::isfinite(scale) || (!edge_wall_ && (solid::dot(initial_offset_, offset) <= 0 ||
        solid::length(solid::cross(initial_offset_, offset)) >
            128 * std::numeric_limits<double>::epsilon() * scale)))
    {
      return false;
    }
    if (edge_wall_) {
      const auto span = corners_[1].position - corners_[0].position;
      if (!(solid::length(solid::cross(span, offset)) >
            256 * std::numeric_limits<double>::epsilon() * solid::length(span) * solid::length(offset))) {
        return false;
      }
    }
    if (offset == offset_) {
      return true;
    }
    const solid::Vec3 delta = offset - initial_offset_;
    for (const Corner &corner : corners_) {
      const solid::Vec3 position = corner.position + delta;
      if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z) ||
          std::abs(position.x) > FLT_MAX || std::abs(position.y) > FLT_MAX ||
          std::abs(position.z) > FLT_MAX || position == corner.position - initial_offset_)
      {
        return false;
      }
    }
    for (const Corner &corner : corners_) {
      const solid::Vec3 position = corner.position + delta;
      copy_v3_v3(corner.vertex->co, float3(position.x, position.y, position.z));
    }
    offset_ = offset;
    if (edge_wall_) {
      BM_face_normal_update(edge_wall_);
      const int layer = CustomData_get_offset_named(&bmesh_->ldata, CD_PROP_FLOAT3, "custom_normal");
      BMIter iter;
      BMLoop *loop;
      BM_ITER_ELEM (loop, &iter, edge_wall_, BM_LOOPS_OF_FACE) {
        BM_vert_normal_update(loop->v);
        if (layer >= 0) {
          copy_v3_v3(BM_ELEM_CD_GET_FLOAT_P(loop, layer), edge_wall_->no);
        }
      }
      ed::solid_editor::affine_display_update(C, mesh, false);
      if (std::getenv("BLENDER_SOLID_PROFILE")) {
        fprintf(stderr, "SOLID_EDGE_DRAG\n");
      }
      return true;
    }
    ed::solid_editor::affine_display_update(C, mesh, false, BKE_MESH_BATCH_DIRTY_EXTRUSION_CAP);
    return true;
  }
};

struct ExtrudeModal {
  MEM_CXX_CLASS_ALLOC_FUNCS("Solid extrusion");
  std::unique_ptr<ed::solid_editor::Session> preview;
  ARegion *region = nullptr;
  void *draw_handle_pixel = nullptr;
  std::optional<solid::PreparedExtrusion> profile;
  std::optional<ExtrusionDrag> extrusion_drag;
  std::optional<solid::PreparedFaceRegionExtrusion> region_extrusion;
  std::unique_ptr<ed::solid_editor::BevelPreview> bevel_preview;
  std::optional<solid::EditResult> pending_bevel;
  bool elements = false;
  bool bevel = false;
  bool vertices_only = false;
  bool normal_mouse = false;
  bool per_face_extrude = false;
  bool viewport_navigating = false;
  bool owns_edit_motion = false;
  bool even_offset_initial = false;
  int selection_mode = 1;
  int method = 0;
  int subdivisions = 0;
  solid::CornerTopology corner_topology = solid::CornerTopology::Quads;
  int axis = -1;
  solid::Vec3 extrusion_direction{0, 0, 1};
  std::vector<solid::Vec3> face_normals;
  solid::Vec3 offset;
  float depth = 1;
  NumInput num{};
  float2 initial_mouse;
  float2 direction = {0, 1};
  double units_per_pixel = 0;
  float bevel_center[2] = {};
  double bevel_start_length = 0;
  double bevel_start_offset = 0;
  double bevel_mouse_margin = 0;
  double bevel_units_per_pixel = 0;
  double bevel_last_valid_distance = 0;
  bool bevel_precision = false;
  bool bevel_snap = false;
  bool bevel_has_valid_preview = false;
  bool bevel_limit_reached = false;
  double distance = 0;
  bool valid = false;
  std::string error;
};

static void cleanup(bContext *C, wmOperator *op)
{
  auto *data = static_cast<ExtrudeModal *>(op->customdata);
  if (data && data->owns_edit_motion) {
    G.moving &= ~G_TRANSFORM_EDIT;
    DEG_id_tag_update(&id_cast<Mesh *>(data->preview->object().data)->id, ID_RECALC_GEOMETRY);
  }
  if (data && data->draw_handle_pixel && data->region) {
    ED_region_draw_cb_exit(data->region->runtime->type, data->draw_handle_pixel);
  }
  if (data && data->viewport_navigating && data->region && data->region->regiondata) {
    auto &view = *static_cast<RegionView3D *>(data->region->regiondata);
    view.rflag &= ~RV3D_NAVIGATING;
  }
  MEM_delete(data);
  op->customdata = nullptr;
  ED_workspace_status_text(C, nullptr);
  ED_region_tag_redraw(CTX_wm_region(C));
}

static void extrude_cancel(bContext *C, wmOperator *op)
{
  auto *data = static_cast<ExtrudeModal *>(op->customdata);
  if (data) {
    std::string error;
    if ((!data->bevel || data->bevel_has_valid_preview) &&
        !data->preview->restore(C, &error))
    {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
    }
    cleanup(C, op);
  }
}

static void update(bContext *C, wmOperator *op)
{
  auto &data = *static_cast<ExtrudeModal *>(op->customdata);
  data.error.clear();
  const auto &source = data.preview->source();
  const bool profile_bevel = data.bevel && std::getenv("BLENDER_BEVEL_PROFILE");
  const auto profile_start = profile_bevel ? std::chrono::steady_clock::now() :
                                             std::chrono::steady_clock::time_point{};
  std::optional<solid::PreparedExtrusion::Preview> extrusion;
  std::optional<solid::PreparedFaceRegionExtrusion::Preview> region_extrusion;
  std::optional<solid::EditResult> result;
  Mesh &mesh = *id_cast<Mesh *>(data.preview->object().data);
  const solid::Vec3 sweep = data.profile ? data.profile->normal() * data.distance : data.offset;
  const bool moved_cap = data.extrusion_drag && data.extrusion_drag->update(C, mesh, sweep);
  if (!moved_cap) {
    data.extrusion_drag.reset();
  }
  if (!moved_cap && data.profile) {
    extrusion = data.profile->preview(data.distance,
                                      bke::solid_host::display_uses_analytic_normals(mesh),
                                      &data.error,
                                      data.preview->spline_display_cache());
  }
  else if (!moved_cap && !data.bevel && data.elements) {
    if (source.selection.mode == 4 && !source.selection.faces.empty()) {
      if (data.method == 3) {
        result = solid::extrude_manifold(
            *source.model, source.selection, data.offset, &data.error);
      }
      else if (data.method == 1) {
        result = solid::extrude_region_normals(*source.model,
                                               source.selection,
                                               data.distance,
                                               RNA_boolean_get(op->ptr, "use_even_offset"),
                                               &data.error);
      }
      else if (data.per_face_extrude) {
        result = extrude_individual_faces(source, data.distance, &data.error);
      }
      else {
        if (!data.region_extrusion)
          data.region_extrusion = solid::PreparedFaceRegionExtrusion::create(
              source.model, source.selection, &data.error,
              source.validation ? &*source.validation : nullptr);
        if (data.region_extrusion)
          region_extrusion = data.region_extrusion->preview(
              data.offset,
              bke::solid_host::display_uses_analytic_normals(mesh),
              &data.error,
              data.preview->spline_display_cache());
      }
    }
    else {
      const auto *validation = source.selection.mode == 2 ?
                                   data.preview->validate_source(&data.error) :
                                   nullptr;
      result = solid::extrude_elements(
          *source.model, source.selection, data.offset, &data.error, validation);
    }
  }
  if (data.bevel && data.distance > 0) {
    result = bevel_result(source,
                          std::abs(data.distance),
                          data.vertices_only,
                          &data.error,
                          data.subdivisions,
                          data.corner_topology);
  }
  const auto kernel_end = profile_bevel ? std::chrono::steady_clock::now() :
                                          std::chrono::steady_clock::time_point{};
  const size_t result_vertices = profile_bevel && result ? result->model.vertices.size() : 0;
  const size_t result_edges = profile_bevel && result ? result->model.edges.size() : 0;
  const size_t result_faces = profile_bevel && result ? result->model.faces.size() : 0;
  /* Extrusion distances and bevel widths usually preserve connectivity. The adapter checks it and
   * rebuilds when segment counts or the generated boundary change. */
  if (moved_cap) {
    data.valid = true;
  }
  else if (extrusion) {
    const auto samples = extrusion->samples;
    data.valid = apply_profile_extrusion(
        C, *data.preview, std::move(*extrusion), data.selection_mode, true, data.error, true);
    if (data.valid && samples) {
      data.extrusion_drag = ExtrusionDrag::create(
          mesh, *samples, sweep, data.preview->has_local_extrusion_display());
    }
  }
  else if (region_extrusion) {
    const auto samples = region_extrusion->samples;
    data.valid = apply_region_extrusion(
        C, *data.preview, std::move(*region_extrusion), data.error);
    if (data.valid && data.method == 0 && samples) {
      data.extrusion_drag = ExtrusionDrag::create(
          mesh, *samples, sweep, data.preview->has_local_extrusion_display());
    }
  }
  else if (data.bevel && data.distance <= 0) {
    data.valid = !data.bevel_has_valid_preview || data.preview->restore(C, &data.error);
    if (data.valid) {
      data.bevel_preview.reset();
      data.pending_bevel.reset();
      data.bevel_has_valid_preview = false;
      data.bevel_limit_reached = false;
    }
  }
  else {
    bool candidate_valid = false;
    if (result) {
      Mesh &mesh = *id_cast<Mesh *>(data.preview->object().data);
      const bool local_bevel = data.bevel && data.owns_edit_motion && !mesh.key &&
                               !ed::solid_editor::has_appearance(mesh);
      if (local_bevel && data.bevel_preview &&
          data.bevel_preview->update(C, mesh, *result, data.subdivisions > 0))
      {
        data.pending_bevel = std::move(result);
        candidate_valid = true;
      }
      else {
        candidate_valid = data.preview->apply(C,
                                              std::move(*result),
                                              &data.error,
                                              true,
                                              nullptr,
                                              nullptr,
                                              nullptr,
                                              !data.bevel && source.selection.mode == 2);
        if (candidate_valid && !data.bevel && data.owns_edit_motion &&
            source.selection.edges.size() == 1)
        {
          data.extrusion_drag = ExtrusionDrag::create_edge(mesh, sweep);
        }
        if (data.bevel && candidate_valid) {
          data.bevel_preview.reset();
          data.pending_bevel.reset();
          if (local_bevel) {
            auto displayed = bke::solid_host::read(mesh);
            if (displayed && displayed->display_samples && mesh.runtime->edit_mesh) {
              data.bevel_preview = std::make_unique<ed::solid_editor::BevelPreview>(
                  std::move(*displayed), *mesh.runtime->edit_mesh->bm);
            }
          }
        }
      }
    }
    if (data.bevel && candidate_valid) {
      data.valid = true;
      data.bevel_has_valid_preview = true;
      data.bevel_last_valid_distance = data.distance;
      data.bevel_limit_reached = false;
    }
    else if (data.bevel && data.bevel_has_valid_preview) {
      /* Keep the last published bevel visible and confirmable when the requested width
       * exceeds the solid's geometric limit. Moving back to a valid width resumes updates. */
      data.valid = true;
      data.distance = data.bevel_last_valid_distance;
      data.bevel_limit_reached = true;
    }
    else {
      data.valid = candidate_valid;
    }
  }
  if (data.valid && (data.extrusion_drag || data.bevel_preview) && !data.viewport_navigating) {
    const View3D *view = CTX_wm_view3d(C);
    RegionView3D *rv3d = CTX_wm_region_view3d(C);
    if (view && rv3d && ELEM(view->shading.type, OB_SOLID, OB_WIRE) &&
        !(rv3d->rflag & RV3D_NAVIGATING))
    {
      /* Use Blender's interactive viewport sampling from the first preview. */
      rv3d->rflag |= RV3D_NAVIGATING;
      data.viewport_navigating = true;
    }
  }
  if (profile_bevel) {
    const auto profile_end = std::chrono::steady_clock::now();
    const double kernel_ms = std::chrono::duration<double, std::milli>(kernel_end - profile_start)
                                 .count();
    const double apply_ms = std::chrono::duration<double, std::milli>(profile_end - kernel_end)
                                .count();
    fprintf(stderr,
            "SOLID_BEVEL_UPDATE kernel_ms=%.3f apply_ms=%.3f total_ms=%.3f valid=%d "
            "width=%.9g segments=%d source_v=%zu source_e=%zu source_f=%zu "
            "result_v=%zu result_e=%zu result_f=%zu\n",
            kernel_ms,
            apply_ms,
            kernel_ms + apply_ms,
            data.valid,
            data.distance,
            data.subdivisions,
            source.model->vertices.size(),
            source.model->edges.size(),
            source.model->faces.size(),
            result_vertices,
            result_edges,
            result_faces);
  }
  if (!data.valid && (!data.bevel || !data.bevel_has_valid_preview)) {
    /* Do not leave a stale, apparently valid extrusion visible at a rejected distance. */
    std::string restore_error;
    if (!data.preview->restore(C, &restore_error)) {
      data.error = restore_error;
    }
  }
  char status[512];
  if (data.valid && data.bevel && data.bevel_limit_reached) {
    BLI_snprintf(
        status,
        sizeof(status),
        "Bevel / Fillet Solid: %.9g (last valid width) | Shift: Precision | Ctrl: Snap | "
        "Segments: %d (Wheel) | Enter: Keep | Esc: Cancel",
        data.distance,
        data.subdivisions);
  }
  else if (data.valid && data.bevel) {
    BLI_snprintf(
        status,
        sizeof(status),
        "Bevel / Fillet Solid: %.9g | Shift: Precision | Ctrl: Snap | "
        "Segments: %d (Wheel) | LMB/Enter: Confirm | Esc: Cancel",
        data.distance,
        data.subdivisions);
  }
  else if (data.valid) {
    BLI_snprintf(status,
                 sizeof(status),
                 "%s: %.9g | X/Y/Z: Axis | Ctrl: Snap | "
                 "LMB/Enter: Confirm | RMB/Esc: Cancel",
                 data.bevel ? "Bevel / Fillet Solid" : "Extrude Solid",
                 data.distance);
  }
  else {
    BLI_snprintf(status,
                 sizeof(status),
                 "%s: %s | Move mouse or type distance | Esc: Cancel",
                 data.bevel ? "Bevel / Fillet Solid" : "Extrude Solid",
                 data.error.c_str());
  }
  ED_workspace_status_text(C, status);
  if (moved_cap) {
    ED_region_tag_redraw_no_rebuild(CTX_wm_region(C));
  }
  else {
    ED_region_tag_redraw(CTX_wm_region(C));
  }
}

static wmOperatorStatus extrude_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (!CTX_wm_region_view3d(C)) {
    return extrude_exec(C, op);
  }
  std::string error;
  auto preview = ed::solid_editor::Session::begin(C, &error);
  const int method = RNA_enum_get(op->ptr, "method");
  /* Keep the source proofs through profile construction for fallback validation. */
  const solid::detail::ScopedParameterCurveProofs parameter_proofs;
  auto profile = preview ? prepare(*preview, error) : std::nullopt;
  if (preview && preview->source().selection.mode == 4 &&
      ((profile && profile->attached) || method == 2 || method == 3))
  {
    profile.reset();
    error.clear();
  }
  if (!preview || (!profile && preview->source().selection.vertices.empty())) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  auto *data = MEM_new<ExtrudeModal>(__func__);
  preview->reuse_spline_display();
  data->preview = std::move(preview);
  data->region = CTX_wm_region(C);
  data->elements = !profile;
  data->selection_mode = data->preview->source().selection.mode;
  data->method = method;
  data->even_offset_initial = RNA_boolean_get(op->ptr, "use_even_offset");
  if (method != 4 && data->selection_mode == 4 &&
      !data->preview->source().selection.faces.empty())
  {
    error.clear();
    const auto normal_sums = selected_face_normal_sums(data->preview->source(), &error);
    if (!normal_sums) {
      MEM_delete(data);
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
    solid::Vec3 total{};
    for (const solid::Vec3 normal : *normal_sums) {
      const solid::Vec3 unit = normal / solid::length(normal);
      data->face_normals.push_back(unit);
      total = total + normal;
    }
    if (solid::length(total) > 1e-12) {
      data->extrusion_direction = total / solid::length(total);
    }
    else {
      const auto active = std::find(data->preview->source().selection.faces.begin(),
                                    data->preview->source().selection.faces.end(),
                                    data->preview->source().selection.active);
      const size_t active_index = active == data->preview->source().selection.faces.end() ?
                                      0 :
                                      size_t(active -
                                             data->preview->source().selection.faces.begin());
      data->extrusion_direction = data->face_normals[active_index];
    }
    data->normal_mouse = true;
    data->per_face_extrude = method == 2;
  }
  float axis_direction[3];
  RNA_float_get_array(op->ptr, "axis_direction", axis_direction);
  if (!is_zero_v3(axis_direction)) {
    const float3 local_direction = math::transform_direction(
        data->preview->object().world_to_object(), float3(axis_direction));
    if (math::length_squared(local_direction) > 1e-20f) {
      const float3 unit_direction = math::normalize(local_direction);
      data->extrusion_direction = {unit_direction.x, unit_direction.y, unit_direction.z};
      data->normal_mouse = true;
      data->per_face_extrude = false;
    }
  }
  if (profile) {
    if (const auto *source = data->preview->validate_source(&error)) {
      data->profile = solid::PreparedExtrusion::create(std::move(*profile), *source, &error);
    }
    if (!data->profile) {
      MEM_delete(data);
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  data->initial_mouse = float2(event->mval);
  const double4x4 transform(data->preview->object().object_to_world());
  const auto &source = data->preview->source();
  const auto *vertex = solid::vertex(*source.model, source.selection.vertices.front());
  const float3 center(math::transform_point(transform, host_point(vertex->position)));
  const solid::Vec3 normal = data->normal_mouse ? data->extrusion_direction :
                             data->elements ? solid::Vec3{0, 0, 1} : data->profile->normal();
  const float3 direction(math::transform_direction(transform, host_point(normal)));
  data->depth = ED_view3d_calc_zfac(CTX_wm_region_view3d(C), center);
  const double scale = math::length(direction);
  data->units_per_pixel = ED_view3d_pixel_size(CTX_wm_region_view3d(C), center) / scale;
  float2 a, b;
  const float3 end = center + direction;
  if (ED_view3d_project_float_global(CTX_wm_region(C), center, a, V3D_PROJ_TEST_NOP) ==
          V3D_PROJ_RET_OK &&
      ED_view3d_project_float_global(CTX_wm_region(C), end, b, V3D_PROJ_TEST_NOP) ==
          V3D_PROJ_RET_OK &&
      math::distance(a, b) > 4)
  {
    data->direction = math::normalize(b - a);
    data->units_per_pixel = 1.0 / math::distance(a, b);
  }
  if (!std::isfinite(data->units_per_pixel) || data->units_per_pixel <= 0) {
    MEM_delete(data);
    BKE_report(
        op->reports, RPT_ERROR, "Extrude Solid requires a usable object and viewport scale");
    return OPERATOR_CANCELLED;
  }
  initNumInput(&data->num);
  data->num.flag |= NUM_USE_DOUBLE;
  data->num.idx_max = 0;
  data->num.unit_sys = CTX_data_scene(C)->unit.system;
  data->num.unit_type[0] = B_UNIT_LENGTH;
  data->num.val_inc[0] = 0.1f;
  /* A moving cap is updated in the edit cage. Use that same cage for shading
   * until cleanup restores the scene's tessellation budget on confirm or cancel. */
  if (!G.moving && ((data->elements && data->selection_mode == SCE_SELECT_EDGE) ||
                    data->selection_mode == SCE_SELECT_FACE || data->profile))
  {
    data->owns_edit_motion = true;
    G.moving |= G_TRANSFORM_EDIT;
  }
  op->customdata = data;
  ED_workspace_status_text(
      C, "Extrude Solid: Move mouse or type distance | LMB/Enter: Confirm | Esc: Cancel");
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus extrude_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &data = *static_cast<ExtrudeModal *>(op->customdata);
  if (!data.bevel && data.method == 1 &&
      ELEM(event->type, EVT_LEFTALTKEY, EVT_RIGHTALTKEY) &&
      ELEM(event->val, KM_PRESS, KM_RELEASE))
  {
    RNA_boolean_set(op->ptr, "use_even_offset",
                     data.even_offset_initial != (event->val == KM_PRESS));
    update(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (data.bevel && event->val == KM_PRESS && ELEM(event->type, WHEELUPMOUSE, WHEELDOWNMOUSE)) {
    data.subdivisions = std::clamp(
        data.subdivisions + (event->type == WHEELUPMOUSE ? 1 : -1), 0, 32);
    RNA_int_set(op->ptr, "segments", data.subdivisions);
    update(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val == KM_PRESS && ELEM(event->type, EVT_ESCKEY, RIGHTMOUSE)) {
    extrude_cancel(C, op);
    return OPERATOR_CANCELLED;
  }
  const bool release_confirm = !data.bevel && RNA_boolean_get(op->ptr, "release_confirm");
  if ((event->type == LEFTMOUSE &&
       event->val == (release_confirm ? KM_RELEASE : KM_PRESS)) ||
      (event->val == KM_PRESS && ELEM(event->type, EVT_RETKEY, EVT_PADENTER)))
  {
    if (!data.valid) {
      return OPERATOR_RUNNING_MODAL;
    }
    if (data.owns_edit_motion && data.elements && data.selection_mode == SCE_SELECT_EDGE &&
        data.extrusion_drag && data.extrusion_drag->moved())
    {
      const auto &source = data.preview->source();
      std::string error;
      const auto *validation = data.preview->validate_source(&error);
      auto final = solid::extrude_elements(
          *source.model, source.selection, data.offset, &error, validation);
      if (!final || !data.preview->apply(
                        C, std::move(*final), &error, true, nullptr, nullptr, nullptr, true)) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_RUNNING_MODAL;
      }
    }
    if (data.pending_bevel) {
      std::string error;
      if (!data.preview->apply(C, *data.pending_bevel, &error, true)) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_RUNNING_MODAL;
      }
    }
    if (data.profile && (data.profile->has_source_frame() ||
                         (data.extrusion_drag && data.extrusion_drag->moved())))
    {
      std::string error;
      auto final = data.profile->execute(data.distance, &error);
      if (final && data.preview->has_local_extrusion_display()) {
        const Mesh &mesh = *id_cast<Mesh *>(data.preview->object().data);
        const bool analytic = bke::solid_host::display_uses_analytic_normals(mesh);
        if (auto *cache = data.preview->spline_display_cache()) {
          final->samples = solid::tessellate_preview(*final->validation, *cache, &error, analytic);
        }
        else if (auto samples = solid::tessellate(*final->validation, 64, &error, analytic)) {
          final->samples = std::make_shared<const solid::DisplayMesh>(std::move(*samples));
        }
      }
      if (!final ||
          !apply_profile_extrusion(
              C, *data.preview, std::move(*final), data.selection_mode, false, error, true))
      {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_RUNNING_MODAL;
      }
    }
    else if (data.method == 0 && data.region_extrusion &&
             data.preview->source().model->affine_source)
    {
      const auto &source = data.preview->source();
      std::string error;
      auto final = solid::extrude_elements(*source.model,source.selection,data.offset,&error);
      if (!final || !data.preview->apply(C,std::move(*final),&error)) {
        BKE_report(op->reports,RPT_ERROR,error.c_str());
        return OPERATOR_RUNNING_MODAL;
      }
    }
    else if (data.method == 0 && data.region_extrusion && data.extrusion_drag &&
             data.extrusion_drag->moved())
    {
      std::string error;
      const Mesh &mesh = *id_cast<Mesh *>(data.preview->object().data);
      auto final = data.region_extrusion->preview(
          data.offset,
          bke::solid_host::display_uses_analytic_normals(mesh),
          &error,
          data.preview->spline_display_cache());
      if (!final || !apply_region_extrusion(C, *data.preview, std::move(*final), error)) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_RUNNING_MODAL;
      }
    }
    if (data.bevel)
      RNA_float_set(op->ptr, "offset", std::abs(data.distance));
    else {
      RNA_float_set(op->ptr, "distance", float(data.distance));
      char exact[64];
      BLI_snprintf(exact, sizeof(exact), "%.17g", data.distance);
      RNA_string_set(op->ptr, "distance_exact", exact);
      if (data.elements) {
        const float offset[3] = {float(data.offset.x), float(data.offset.y), float(data.offset.z)};
        RNA_float_set_array(op->ptr, "offset", offset);
      }
    }
    const bool extruded = !data.bevel;
    cleanup(C, op);
    if (extruded)
      finish_sketch_extrusion(C);
    return OPERATOR_FINISHED;
  }
  if (data.elements && event->val == KM_PRESS && ELEM(event->type, EVT_XKEY, EVT_YKEY, EVT_ZKEY)) {
    data.axis = event->type == EVT_XKEY ? 0 : event->type == EVT_YKEY ? 1 : 2;
    data.normal_mouse = false;
    data.per_face_extrude = false;
    data.method = 0;
    const auto &source = data.preview->source();
    const auto p = solid::vertex(*source.model, source.selection.vertices.front())->position;
    const float3 center = math::transform_point(data.preview->object().object_to_world(),
                                                float3(p.x, p.y, p.z));
    float3 axis(0);
    axis[data.axis] = 1;
    const float3 world_axis = math::transform_direction(data.preview->object().object_to_world(),
                                                        axis);
    float2 a, b;
    data.direction = {0, 1};
    data.units_per_pixel = ED_view3d_pixel_size(CTX_wm_region_view3d(C), center) /
                           math::length(world_axis);
    if (ED_view3d_project_float_global(CTX_wm_region(C), center, a, V3D_PROJ_TEST_NOP) ==
            V3D_PROJ_RET_OK &&
        ED_view3d_project_float_global(
            CTX_wm_region(C), center + world_axis, b, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK &&
        math::distance(a, b) > 4)
    {
      data.direction = math::normalize(b - a);
      data.units_per_pixel = 1.0 / math::distance(a, b);
    }
    data.offset = {};
    data.offset[data.axis] = data.distance;
    update(C, op);
  }
  else if (event->val == KM_PRESS && handleNumInput(C, &data.num, event)) {
    applyNumInput(&data.num, &data.distance);
    if (data.elements) {
      data.offset = data.normal_mouse ? data.extrusion_direction * data.distance :
                                       solid::Vec3{};
      if (!data.normal_mouse)
        data.offset[data.axis < 0 ? 2 : data.axis] = data.distance;
    }
    update(C, op);
  }
  else if (event->type == MOUSEMOVE && !hasNumInput(&data.num)) {
    if (data.bevel) {
      const double length = math::distance(float2(event->mval), float2(data.bevel_center));
      const bool precision = event->modifier & KM_SHIFT;
      const bool snap = event->modifier & KM_CTRL;
      if (precision != data.bevel_precision || snap != data.bevel_snap) {
        /* Rebase when a modifier changes so the preview does not jump. */
        data.bevel_start_offset = data.distance;
        data.bevel_start_length = length;
        data.bevel_mouse_margin = 0;
        data.bevel_precision = precision;
        data.bevel_snap = snap;
      }
      data.distance = std::max(
          0.0,
          data.bevel_start_offset +
              (length - data.bevel_start_length - data.bevel_mouse_margin) *
                  data.bevel_units_per_pixel * (data.bevel_precision ? 0.1 : 1.0));
      if (data.bevel_snap) {
        const double snap_step = data.bevel_precision ? 0.01 : 0.1;
        data.distance = std::round(data.distance / snap_step) * snap_step;
      }
      data.distance = std::min(data.distance, 1e6);
    }
    else {
      data.distance = math::dot(float2(event->mval) - data.initial_mouse, data.direction) *
                      data.units_per_pixel;
      if (event->modifier & KM_CTRL) {
        data.distance = std::round(data.distance * 10) / 10;
      }
      if (data.elements) {
        data.offset = {};
        if (data.normal_mouse)
          data.offset = data.extrusion_direction * data.distance;
        else if (data.axis >= 0)
          data.offset[data.axis] = data.distance;
        else {
          float3 delta;
          ED_view3d_win_to_delta(
              CTX_wm_region(C), float2(event->mval) - data.initial_mouse, data.depth, delta);
          const auto local = math::transform_direction(data.preview->object().world_to_object(),
                                                       delta);
          data.offset = {local.x, local.y, local.z};
          if (event->modifier & KM_CTRL)
            for (int i = 0; i < 3; ++i)
              data.offset[i] = std::round(data.offset[i] * 10) / 10;
          data.distance = solid::length(data.offset);
        }
      }
    }
    update(C, op);
  }
  return OPERATOR_RUNNING_MODAL;
}

/** Copy the derived BMesh when the native edit duplicates whole display components. A
 * partial face region still goes through tessellation because its rim visibility can change. */
static bool duplicate_edit_display(bContext *C,
                                   ed::solid_editor::Session &session,
                                   const solid::EditResult &result,
                                   const solid::DuplicateIds &copied_ids)
{
  const auto &source = session.source();
  Mesh &mesh = *id_cast<Mesh *>(session.object().data);
  if (!source.validation || !mesh.runtime->edit_mesh || copied_ids.empty() ||
      ed::solid_editor::has_appearance(mesh))
  {
    return false;
  }
  const std::unordered_map<solid::Id, solid::Id> ids(copied_ids.begin(), copied_ids.end());
  for (const solid::Face &face : source.model->faces) {
    const bool moving = ids.contains(face.id);
    const auto same_incidence = [&](const std::vector<solid::Coedge> &loop) {
      return std::ranges::all_of(loop, [&](const solid::Coedge &use) {
        return ids.contains(use.edge) == moving;
      });
    };
    if (!same_incidence(face.outer) || !std::ranges::all_of(face.holes, same_incidence) ||
        (moving && face.group && !ids.contains(face.group)))
    {
      return false;
    }
  }

  BMesh &bm = *mesh.runtime->edit_mesh->bm;
  const int vertex_id = CustomData_get_offset_named(&bm.vdata, CD_PROP_INT32_2D, ".solid_vertex_id");
  const int edge_id = CustomData_get_offset_named(&bm.edata, CD_PROP_INT32_2D, ".solid_edge_id");
  const int face_id = CustomData_get_offset_named(&bm.pdata, CD_PROP_INT32_2D, ".solid_face_id");
  const int patch_id = CustomData_get_offset_named(&bm.pdata, CD_PROP_INT32_2D, ".solid_face_patch_id");
  const auto read_id = [](const BMElem *element, const int offset) -> solid::Id {
    if (offset < 0) {
      return 0;
    }
    const auto &value = *static_cast<const int2 *>(BM_ELEM_CD_GET_VOID_P(element, offset));
    return uint64_t(uint32_t(value.x)) | (uint64_t(uint32_t(value.y)) << 32);
  };
  if (vertex_id < 0 || edge_id < 0 || face_id < 0) {
    return false;
  }

  /* The tessellated faces also use display-only vertices and edges with no source ID. */
  BM_mesh_elem_index_ensure(&bm, BM_VERT | BM_EDGE | BM_FACE);
  BitVector<> copied_vertices(bm.totvert);
  BitVector<> copied_edges(bm.totedge);
  BitVector<> copied_faces(bm.totface);
  Vector<BMVert *> vertices;
  Vector<BMEdge *> edges;
  Vector<BMFace *> faces;
  const auto add = [](auto *element, auto &marked, auto &elements) {
    const int index = BM_elem_index_get(element);
    if (!marked[index]) {
      marked[index].set();
      elements.append(element);
    }
  };
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    if (!ids.contains(read_id(reinterpret_cast<BMElem *>(face), patch_id >= 0 ? patch_id : face_id))) {
      continue;
    }
    if (BM_elem_flag_test(face, BM_ELEM_HIDDEN) ||
        !ids.contains(read_id(reinterpret_cast<BMElem *>(face), face_id)))
    {
      return false;
    }
    add(face, copied_faces, faces);
    BMIter loops;
    BMLoop *loop;
    BM_ITER_ELEM (loop, &loops, face, BM_LOOPS_OF_FACE) {
      add(loop->e, copied_edges, edges);
    }
  }
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    if (ids.contains(read_id(reinterpret_cast<BMElem *>(edge), edge_id))) {
      add(edge, copied_edges, edges);
    }
  }
  for (BMEdge *edge : edges) {
    if (BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
      return false;
    }
    BMIter radial;
    BMFace *adjacent;
    BM_ITER_ELEM (adjacent, &radial, edge, BM_FACES_OF_EDGE) {
      if (!copied_faces[BM_elem_index_get(adjacent)]) {
        return false;
      }
    }
    add(edge->v1, copied_vertices, vertices);
    add(edge->v2, copied_vertices, vertices);
  }
  BMVert *vertex;
  BM_ITER_MESH (vertex, &iter, &bm, BM_VERTS_OF_MESH) {
    if (ids.contains(read_id(reinterpret_cast<BMElem *>(vertex), vertex_id))) {
      add(vertex, copied_vertices, vertices);
    }
  }
  for (BMVert *vertex : vertices) {
    if (BM_elem_flag_test(vertex, BM_ELEM_HIDDEN)) {
      return false;
    }
    BMIter disk;
    BMEdge *adjacent;
    BM_ITER_ELEM (adjacent, &disk, vertex, BM_EDGES_OF_VERT) {
      if (!copied_edges[BM_elem_index_get(adjacent)]) {
        return false;
      }
    }
  }
  if (vertices.is_empty()) {
    return false;
  }

  bke::solid_host::Snapshot next{std::make_shared<const solid::Model>(result.model),
                                 result.selection,
                                 source.revision};
  next.validation = solid::ValidatedModel::create_appended(next.model, *source.validation);
  if (!next.validation) {
    return false;
  }
  BM_mesh_duplicate_components(bm, vertices, edges, faces);

  BMElem *active = nullptr;
  bool valid = true;
  const int active_type = next.selection.mode == SCE_SELECT_FACE ? BM_FACE :
                          next.selection.mode == SCE_SELECT_EDGE ? BM_EDGE :
                                                                   BM_VERT;
  const auto remap = [&](BMElem *item, const int offset) {
    if (const solid::Id old_id = read_id(item, offset)) {
      const auto mapped = ids.find(old_id);
      if (mapped == ids.end()) {
        valid = false;
        return solid::Id(0);
      }
      const solid::Id id = mapped->second;
      auto &value = *static_cast<int2 *>(BM_ELEM_CD_GET_VOID_P(item, offset));
      value = {int32_t(uint32_t(id)), int32_t(uint32_t(id >> 32))};
      return id;
    }
    return solid::Id(0);
  };
  const auto remap_domain = [&](auto &elements, const int offset) {
    for (auto *item : elements) {
      BMElem *element = reinterpret_cast<BMElem *>(item);
      const solid::Id id = remap(element, offset);
      if (element->head.htype == BM_FACE) {
        remap(element, patch_id);
      }
      if (id && id == next.selection.active && element->head.htype == active_type && !active) {
        active = element;
      }
    }
  };
  remap_domain(vertices, vertex_id);
  remap_domain(edges, edge_id);
  remap_domain(faces, face_id);
  if (!valid || !bke::solid_host::publish(mesh, next, source.revision, nullptr)) {
    for (BMVert *vertex : vertices) {
      BM_vert_kill(&bm, vertex);
    }
    return false;
  }
  BM_mesh_elem_hflag_disable_all(&bm, BM_ALL_NOLOOP, BM_ELEM_SELECT, false);
  for (BMVert *vertex : vertices) {
    BM_vert_select_set(&bm, vertex, true);
  }
  for (BMEdge *edge : edges) {
    BM_edge_select_set_noflush(&bm, edge, true);
  }
  for (BMFace *face : faces) {
    BM_face_select_set_noflush(&bm, face, true);
  }
  /* All three domains were set explicitly on disjoint complete components. */
  if (active && BM_elem_flag_test(active, BM_ELEM_SELECT)) {
    BM_select_history_store(&bm, active);
  }
  if (active_type == BM_FACE) {
    BM_mesh_active_face_set(&bm, reinterpret_cast<BMFace *>(active));
  }
  CTX_data_scene(C)->toolsettings->selectmode = next.selection.mode;
  EDBMUpdate_Params update{};
  update.calc_looptris = true;
  update.is_destructive = true;
  EDBM_update(&mesh, &update);
  /* The edit cage shares the BMesh, but the evaluated Solid owns a snapshot. */
  DEG_id_tag_update(&mesh.id, ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, &mesh);
  WM_event_add_notifier(C, NC_GEOM | ND_SELECT, &mesh);
  return true;
}

static wmOperatorStatus duplicate_exec(bContext *C, wmOperator *op)
{
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  solid::detail::ScopedParameterCurveProofs parameter_proofs;
  const auto *validation = session ? session->validate_source(&error) : nullptr;
  if (validation) {
    parameter_proofs.reuse_verified_spline_trims(*validation);
  }
  solid::DuplicateIds copied_ids;
  auto result = validation ? solid::duplicate_elements(*session->source().model,
                                                         session->source().selection,
                                                         &error,
                                                         validation,
                                                         &copied_ids) :
                             std::nullopt;
  if (result && duplicate_edit_display(C, *session, *result, copied_ids)) {
    return OPERATOR_FINISHED;
  }
  std::shared_ptr<const solid::DisplayMesh> samples;
  if (result && session->source().display_samples &&
      !ed::solid_editor::has_appearance(*id_cast<Mesh *>(session->object().data)))
  {
    if (auto display = solid::copy_display_components(
            *session->source().model, *session->source().display_samples, copied_ids))
    {
      samples = std::make_shared<const solid::DisplayMesh>(std::move(*display));
    }
  }
  if (!result || !session->apply(C, std::move(*result), &error, false, nullptr,
                                  std::move(samples), nullptr, true))
  {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus translate_delta_exec(bContext *C, wmOperator *op)
{
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  if (!session) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  float offset[3];
  RNA_float_get_array(op->ptr, "offset", offset);
  solid::Affine transform;
  transform.translation = {offset[0], offset[1], offset[2]};
  /* Use the same validated edit and cancellation path as G. The direct
   * operator otherwise rebuilds every display patch for a rigid offset. */
  if (session->can_preview_affine(transform) &&
      session->preview_affine(C, transform, &error, true))
  {
    if (session->commit_affine(C, &error)) {
      return OPERATOR_FINISHED;
    }
    session->restore(C, nullptr);
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  error.clear();
  auto result = session->transformed(transform, &error);
  if (!result || !session->apply(C, std::move(*result), &error)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus merge_exec(bContext *C, wmOperator *op)
{
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  if (!session)
    return OPERATOR_CANCELLED;
  const auto local = math::transform_point(session->object().world_to_object(),
                                           float3(CTX_data_scene(C)->cursor.location));
  auto result = solid::merge_vertices(*session->source().model,
                                      session->source().selection,
                                      solid::MergeMode(RNA_enum_get(op->ptr, "type")),
                                      {local.x, local.y, local.z},
                                      RNA_float_get(op->ptr, "threshold"),
                                      &error);
  if (!result || !session->apply(C, std::move(*result), &error)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}
static wmOperatorStatus bevel_exec(bContext *C, wmOperator *op)
{
  const bool profile_bevel = std::getenv("BLENDER_BEVEL_PROFILE");
  const auto profile_start = profile_bevel ? std::chrono::steady_clock::now() :
                                             std::chrono::steady_clock::time_point{};
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  const auto session_end = profile_bevel ? std::chrono::steady_clock::now() :
                                           std::chrono::steady_clock::time_point{};
  const bool vertices_only = session && (RNA_boolean_get(op->ptr, "vertices_only") ||
                                         session->source().selection.mode == 1);
  const auto corner_topology = solid::CornerTopology(
      RNA_enum_get(op->ptr, "corner_topology"));
  std::string warning;
  const auto kernel_start = profile_bevel ? std::chrono::steady_clock::now() :
                                            std::chrono::steady_clock::time_point{};
  auto result = session ? bevel_result(session->source(),
                                       RNA_float_get(op->ptr, "offset"),
                                       vertices_only,
                                       &error,
                                       RNA_int_get(op->ptr, "segments"),
                                       corner_topology,
                                       &warning) :
                          std::nullopt;
  const auto kernel_end = profile_bevel ? std::chrono::steady_clock::now() :
                                          std::chrono::steady_clock::time_point{};
  const size_t result_vertices = profile_bevel && result ? result->model.vertices.size() : 0;
  const size_t result_edges = profile_bevel && result ? result->model.edges.size() : 0;
  const size_t result_faces = profile_bevel && result ? result->model.faces.size() : 0;
  const size_t result_surfaces = profile_bevel && result ? result->model.surfaces.size() : 0;
  if (result) {
    session->reuse_spline_display();
  }
  const bool valid = result && session->apply(C, std::move(*result), &error);
  if (profile_bevel) {
    const auto profile_end = std::chrono::steady_clock::now();
    const double session_ms = std::chrono::duration<double, std::milli>(session_end - profile_start)
                                  .count();
    const double kernel_ms = std::chrono::duration<double, std::milli>(kernel_end - kernel_start)
                                 .count();
    const double apply_ms = std::chrono::duration<double, std::milli>(profile_end - kernel_end)
                                .count();
    fprintf(stderr,
            "SOLID_BEVEL_EXEC session_ms=%.3f kernel_ms=%.3f apply_ms=%.3f total_ms=%.3f "
            "valid=%d width=%.9g segments=%d source_s=%zu result_v=%zu result_e=%zu "
            "result_f=%zu result_s=%zu\n",
            session_ms,
            kernel_ms,
            apply_ms,
            std::chrono::duration<double, std::milli>(profile_end - profile_start).count(),
            valid,
            RNA_float_get(op->ptr, "offset"),
            RNA_int_get(op->ptr, "segments"),
            session ? session->source().model->surfaces.size() : 0,
            result_vertices,
            result_edges,
            result_faces,
            result_surfaces);
  }
  if (!valid) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  if (!warning.empty())
    BKE_report(op->reports, RPT_WARNING, warning.c_str());
  return OPERATOR_FINISHED;
}
static wmOperatorStatus bevel_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (!CTX_wm_region_view3d(C))
    return bevel_exec(C, op);
  const bool profile_bevel = std::getenv("BLENDER_BEVEL_PROFILE");
  const auto invoke_start = std::chrono::steady_clock::now();
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  const auto session_end = std::chrono::steady_clock::now();
  const bool vertices_only = session && (RNA_boolean_get(op->ptr, "vertices_only") ||
                                         session->source().selection.mode == 1);
  const auto corner_topology = solid::CornerTopology(
      RNA_enum_get(op->ptr, "corner_topology"));
  std::string warning;
  const auto kernel_start = std::chrono::steady_clock::now();
  auto check = session ? bevel_result(session->source(),
                                      RNA_float_get(op->ptr, "offset"),
                                      vertices_only,
                                      &error,
                                      RNA_int_get(op->ptr, "segments"),
                                      corner_topology,
                                      &warning) :
                         std::nullopt;
  const auto kernel_end = std::chrono::steady_clock::now();
  if (profile_bevel) {
    const double session_ms = std::chrono::duration<double, std::milli>(session_end - invoke_start)
                                  .count();
    const double preflight_ms = std::chrono::duration<double, std::milli>(kernel_end - kernel_start)
                                    .count();
    fprintf(stderr,
            "SOLID_BEVEL_INVOKE session_ms=%.3f preflight_ms=%.3f total_ms=%.3f valid=%d "
            "width=%.9g segments=%d\n",
            session_ms,
            preflight_ms,
            std::chrono::duration<double, std::milli>(kernel_end - invoke_start).count(),
            bool(check),
            RNA_float_get(op->ptr, "offset"),
            RNA_int_get(op->ptr, "segments"));
  }
  if (!check) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  if (!warning.empty())
    BKE_report(op->reports, RPT_WARNING, warning.c_str());
  auto *data = MEM_new<ExtrudeModal>(__func__);
  session->reuse_spline_display();
  data->preview = std::move(session);
  data->bevel = true;
  data->vertices_only = vertices_only;
  data->corner_topology = corner_topology;
  data->subdivisions = RNA_int_get(op->ptr, "segments");
  data->region = CTX_wm_region(C);
  float center3d[3];
  if (!ed::transform::calculateTransformCenter(
          C, V3D_AROUND_CENTER_MEDIAN, center3d, data->bevel_center))
  {
    MEM_delete(data);
    BKE_report(op->reports, RPT_ERROR, "Could not find the selected geometry center for bevel");
    return OPERATOR_CANCELLED;
  }
  data->bevel_start_length = math::distance(float2(event->mval), float2(data->bevel_center));
  data->bevel_mouse_margin = ed::solid_editor::solid_bevel_mouse_pixel_margin;
  const float object_scale = mat4_to_scale(data->preview->object().object_to_world().ptr());
  data->bevel_units_per_pixel = ED_view3d_pixel_size(
                                    CTX_wm_region_view3d(C), center3d) /
                                object_scale;
  if (!std::isfinite(data->bevel_units_per_pixel) || data->bevel_units_per_pixel <= 0) {
    MEM_delete(data);
    BKE_report(
        op->reports, RPT_ERROR, "Bevel Solid requires a usable object and viewport scale");
    return OPERATOR_CANCELLED;
  }
  initNumInput(&data->num);
  data->num.flag |= NUM_USE_DOUBLE;
  data->num.idx_max = 0;
  data->num.unit_sys = CTX_data_scene(C)->unit.system;
  data->num.unit_type[0] = B_UNIT_LENGTH;
  op->customdata = data;
  /* Width changes can move the edit cage without publishing a new solid until
   * confirmation. Shade that same cage throughout the drag, including segment
   * changes. The shared modal cleanup restores the viewport budget. */
  if (!G.moving) {
    data->owns_edit_motion = true;
    G.moving |= G_TRANSFORM_EDIT;
  }
  data->draw_handle_pixel = ED_region_draw_cb_activate(data->region->runtime->type,
                                                       ED_region_draw_mouse_line_cb,
                                                       data->bevel_center,
                                                       REGION_DRAW_POST_PIXEL);
  ED_workspace_status_text(C,
                           "Bevel / Fillet Solid: Move away from selection center to set width | "
                           "Shift: Precision | Ctrl: Snap | Wheel: Segments | "
                           "Enter: Confirm | Esc: Cancel");
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}
// A logical solid face can span several exact trimmed patches. Keep their
// parameterizations and topology for subsequent cutting and tessellation.
static wmOperatorStatus solid_dissolve_exec(bContext *C, wmOperator *op)
{
  using namespace solid;
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  if (!session) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  const Model &model = *session->source().model;
  const Selection &sel = session->source().selection;
  const bool all = RNA_boolean_get(op->ptr, "use_all") ||
                   (sel.faces.empty() && sel.edges.empty() && sel.vertices.empty());
  const bool curves = RNA_boolean_get(op->ptr, "use_curves");
  const double limit = RNA_float_get(op->ptr, "angle_limit");
  const std::unordered_set<Id> faces(sel.faces.begin(), sel.faces.end());
  const std::unordered_set<Id> edges(sel.edges.begin(), sel.edges.end());
  struct Side {
    const Face *face;
    const Coedge *use;
    const Surface *surface;
  };
  /* Keep the two incident sides inline. Preserve all uses of a non-manifold
   * edge so that the two-side eligibility test still excludes it. */
  const solid::IdIndex<Edge> edge_index(model.edges);
  const solid::IdIndex<Surface> surfaces(model.surfaces);
  std::vector<Vector<Side, 2>> uses(model.edges.size());
  std::unordered_map<Id, Id> parent;
  parent.reserve(model.faces.size());
  for (const Face &f : model.faces) {
    parent[f.id] = f.group ? f.group : f.id;
    const Surface *surface = surfaces.at(f.surface);
    const auto add = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &u : loop) {
        uses[edge_index.at(u.edge) - model.edges.data()].append({&f, &u, surface});
      }
    };
    add(f.outer);
    for (const auto &hole : f.holes) {
      add(hole);
    }
  }
  const auto root = [&](Id id) {
    while (parent.at(id) != id) {
      parent.at(id) = parent.at(parent.at(id));
      id = parent.at(id);
    }
    return id;
  };
  const auto normal = [&](const Side &side, const Edge &e, double t) -> Vec3 {
    const Surface &s = *side.surface;
    Vec3 n{};
    if (s.kind == SurfaceKind::Plane) {
      n = cross(s.u, s.v);
    }
    else if (s.kind == SurfaceKind::BSpline && side.use->parameter_curve) {
      const Vec3 uv = evaluate(*side.use->parameter_curve, t);
      if (const auto sample = evaluate_spline(*s.spline, uv.x, uv.y)) {
        n = cross(sample->u_derivative, sample->v_derivative);
      }
    }
    else if (s.kind == SurfaceKind::Ruled && !side.use->parameter_curve) {
      double x = (t - e.start) / (e.end - e.start);
      if (side.use->reversed) {
        x = 1 - x;
      }
      const auto i = side.use - side.face->outer.data();
      const double u = i == 0 ? x : i == 1 ? 1 : i == 2 ? 1 - x : 0;
      const double v = i == 0 ? 0 : i == 1 ? x : i == 2 ? 1 : 1 - x;
      n = ruled_normal(s, *curve(model, s.curve), *curve(model, s.other_curve),
                       std::lerp(s.start, s.end, u), v);
    }
    const double size = length(n);
    return size > 0 ? n * (side.face->orientation / size) : Vec3{};
  };
  using Pair = std::pair<Id, Id>;
  std::vector<Pair> candidates;
  std::unordered_map<Id, std::unordered_set<Id>> blocked;
  for (const Edge &e : model.edges) {
    const auto &sides = uses[&e - model.edges.data()];
    if (sides.size() != 2) {
      continue;
    }
    const Side &a = sides[0], &b = sides[1];
    const Id p = root(a.face->id), q = root(b.face->id);
    if (p == q) {
      continue;
    }
    const bool plane = a.surface->kind == SurfaceKind::Plane;
    bool join = (all || (sel.mode == SCE_SELECT_FACE ?
                             faces.contains(a.face->id) && faces.contains(b.face->id) :
                             edges.contains(e.id))) &&
                plane == (b.surface->kind == SurfaceKind::Plane) && (plane || curves);
    for (int i = 0; join && i < (plane ? 1 : 9); ++i) {
      const double t = std::lerp(e.start, e.end, i / 8.0);
      const Vec3 x = normal(a, e, t), y = normal(b, e, t);
      join = dot(x, y) > 0 && std::atan2(length(cross(x, y)), dot(x, y)) <= limit + 1e-10;
    }
    if (join) {
      candidates.emplace_back(p, q);
    }
    else {
      blocked[p].insert(q);
      blocked[q].insert(p);
    }
  }
  // Never swallow a protected crease by walking around it through smooth neighbors.
  for (const auto &[a, b] : candidates) {
    Id p = root(a), q = root(b);
    if (p == q || blocked[p].contains(q)) {
      continue;
    }
    if (blocked[p].size() < blocked[q].size()) {
      std::swap(p, q);
    }
    for (const Id id : blocked[q]) {
      blocked[id].erase(q);
      blocked[id].insert(p);
      blocked[p].insert(id);
    }
    blocked.erase(q);
    parent[q] = p;
  }
  Model result = model;
  result.affine_source.reset();
  std::unordered_set<Id> anchors;
  for (const Face &f : result.faces) {
    const Id anchor = root(f.id);
    if (anchor != f.id) {
      anchors.insert(anchor);
    }
  }
  for (Face &f : result.faces) {
    const Id anchor = root(f.id);
    if (anchors.contains(anchor)) {
      f.group = anchor;
    }
  }
  Selection selection = sel;
  solid::detail::ScopedParameterCurveProofs proofs;
  const auto &snapshot = session->source();
  if (snapshot.validation && snapshot.validation->matches(snapshot.model)) {
    proofs.reuse_verified_spline_trims(*snapshot.validation);
  }
  dissolve_partitions(result, selection, all, curves);
  const int removed_faces = int(model.faces.size() - result.faces.size());
  const int removed_edges = int(model.edges.size() - result.edges.size());
  const int removed_vertices = int(model.vertices.size() - result.vertices.size());
  if (!removed_edges) {
    BKE_report(op->reports, RPT_INFO, "No compatible solid divisions in selection");
    return OPERATOR_CANCELLED;
  }
  selection = normalize_selection(result, std::move(selection));
  session->reuse_spline_display();
  if (!session->apply(C, {std::move(result), std::move(selection)}, &error)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  BKE_reportf(op->reports,
              RPT_INFO,
              "Removed %d vertices, %d edges and %d face divisions",
              removed_vertices,
              removed_edges,
              removed_faces);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus edit_topology_exec(bContext *C, wmOperator *op, const bool split)
{
  std::string error;
  auto session = ed::solid_editor::Session::begin(C, &error);
  const auto *validation = session ? session->validate_source(&error) : nullptr;
  if (!validation) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  // Splitting and deleting preserve the charts of surviving faces.
  solid::detail::ScopedSourceValidation checked(*validation);
  solid::detail::ScopedParameterCurveProofs proofs;
  proofs.reuse_verified_spline_trims(*validation);
  const auto &source = session->source();
  session->reuse_spline_display();
  auto result = split ? solid::split_elements(*source.model, source.selection, &error) :
                        solid::delete_elements(*source.model,
                                               source.selection,
                                               solid::DeleteMode(RNA_enum_get(op->ptr, "type")),
                                               &error);
  if (!result || !session->apply(C, std::move(*result), &error)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus delete_exec(bContext *C, wmOperator *op)
{
  return edit_topology_exec(C, op, false);
}

static wmOperatorStatus split_exec(bContext *C, wmOperator *op)
{
  return edit_topology_exec(C, op, true);
}

}  // namespace

void SOLID_OT_sketch_add(wmOperatorType *ot)
{
  ot->name = "Add Solid Sketch";
  ot->idname = "SOLID_OT_sketch_add";
  ot->description = "Start an exact sketch; draw a closed profile and press E to extrude a solid";
  ot->exec = sketch_add_exec;
  ot->poll = ED_operator_objectmode;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem types[] = {
      {0, "EMPTY", 0, "Empty Sketch", "Start drawing an exact closed profile"},
      {1, "LINE", 0, "Line", "Start with an exact straight segment"},
      {2, "RECTANGLE", 0, "Rectangle", "Start with a closed rectangular profile"},
      {3, "CIRCLE", 0, "Circle", "Start with an exact circular profile"},
      {0, nullptr, 0, nullptr, nullptr}};
  RNA_def_enum(ot->srna, "type", types, 0, "Profile", "Initial sketch geometry");
  RNA_def_float_distance(ot->srna,
                         "size",
                         1,
                         1e-6f,
                         FLT_MAX,
                         "Size",
                         "Half-width of the line or rectangle, or radius of the circle",
                         0.01f,
                         100);
  ed::object::add_generic_props(ot, false);
}

void SOLID_OT_dissolve_limited(wmOperatorType *ot)
{
  ot->name = "Limited Dissolve";
  ot->idname = "SOLID_OT_dissolve_limited";
  ot->description = "Remove redundant solid edges and vertices on compatible surfaces. "
                    "With no selection, clean the entire solid";
  ot->exec = solid_dissolve_exec;
  ot->poll = solid_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_rotation(ot->srna, "angle_limit", 0, nullptr, 0, 1.569f,
                         "Max Angle", "Maximum change in surface normal across a seam",
                         0, 0.523599f);
  RNA_def_boolean(ot->srna, "use_curves", true, "Curved Surfaces", "Join tangent curved patches");
  RNA_def_boolean(ot->srna, "use_all", false, "Entire Solid", "Ignore the current selection");
}

void SOLID_OT_fill(wmOperatorType *ot)
{
  ot->name = "Fill Solid Sketch";
  ot->idname = "SOLID_OT_fill";
  ot->description = "Fill a closed planar sketch or cap an open planar face boundary";
  ot->exec = fill_exec;
  ot->poll = solid_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void SOLID_OT_extrude(wmOperatorType *ot)
{
  ot->name = "Extrude Solid";
  ot->idname = "SOLID_OT_extrude";
  ot->description =
      "Extrude vertices into edges, edges into surfaces, or a closed profile into a solid";
  ot->poll = solid_edit_poll;
  ot->exec = extrude_exec;
  ot->invoke = extrude_invoke;
  ot->modal = extrude_modal;
  ot->cancel = extrude_cancel;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_BLOCKING;
  static const EnumPropertyItem methods[] = {
      {0, "REGION", 0, "Region", "Extrude the selected connected region as one piece"},
      {1, "ALONG_NORMALS", 0, "Along Normals", "Extrude selected faces along their analytic normals"},
      {2, "INDIVIDUAL", 0, "Individual Faces", "Extrude each selected analytic face separately"},
      {3, "MANIFOLD", 0, "Manifold", "Extrude while preserving a closed analytic boundary"},
      {4, "CURSOR", 0, "Cursor Drag", "Move the extrusion freely in the viewport plane"},
      {0, nullptr, 0, nullptr, nullptr}};
  RNA_def_enum(ot->srna, "method", methods, 0, "Method", "Extrusion behavior");
  RNA_def_boolean(ot->srna, "use_even_offset", false, "Even Offset",
                  "Compensate shared vertex offsets for the angle between selected faces");
  PropertyRNA *release_confirm = RNA_def_boolean(
      ot->srna,
      "release_confirm",
      false,
      "Release Confirms",
      "Confirm the extrusion when the initiating drag is released");
  RNA_def_property_flag(release_confirm, PROP_HIDDEN | PROP_SKIP_SAVE);
  PropertyRNA *axis_direction = RNA_def_float_vector(
      ot->srna,
      "axis_direction",
      3,
      nullptr,
      -FLT_MAX,
      FLT_MAX,
      "Axis Direction",
      "World-space direction used by the extrusion gizmo",
      -1,
      1);
  RNA_def_property_flag(axis_direction, PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_float_distance(ot->srna,
                         "distance",
                         1,
                         -FLT_MAX,
                         FLT_MAX,
                         "Distance",
                         "Extrusion distance along the profile normal in object-local units",
                         -100,
                         100);
  PropertyRNA *prop = RNA_def_string(ot->srna,
                                     "distance_exact",
                                     nullptr,
                                     0,
                                     "Exact Distance",
                                     "Double precision modal distance for replay");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_float_vector(ot->srna,
                       "offset",
                       3,
                       nullptr,
                       -FLT_MAX,
                       FLT_MAX,
                       "Offset",
                       "Translation for vertex or edge extrusion in object-local coordinates",
                       -100,
                       100);
}

void SOLID_OT_extrude_individual(wmOperatorType *ot)
{
  SOLID_OT_extrude(ot);
  ot->name = "Extrude Individual Solid Faces";
  ot->idname = "SOLID_OT_extrude_individual";
  ot->description = "Extrude every selected face separately along its own normal";
  RNA_def_property_enum_default(RNA_struct_type_find_property(ot->srna, "method"), 2);
}

void SOLID_OT_extrude_repeat(wmOperatorType *ot)
{
  ot->name = "Repeat Solid Extrusion";
  ot->description = "Extrude selected analytic elements repeatedly by one exact offset";
  ot->idname = "SOLID_OT_extrude_repeat";
  ot->exec = extrude_repeat_exec;
  ot->poll = solid_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_int(ot->srna,
              "steps",
              10,
              0,
              1000000,
              "Steps",
              "Number of repeated extrusions",
              0,
              180);
  PropertyRNA *prop = RNA_def_float_vector_xyz(ot->srna,
                                               "offset",
                                               3,
                                               nullptr,
                                               -100000,
                                               100000,
                                               "Offset",
                                               "Per-step offset in object-local coordinates",
                                               -1000,
                                               1000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  RNA_def_float(ot->srna,
                "scale_offset",
                1.0f,
                0.0f,
                1e12f,
                "Scale Offset",
                "Scale the per-step offset",
                0.0f,
                100.0f);
}

void SOLID_OT_duplicate(wmOperatorType *ot)
{
  ot->name = "Duplicate Solid Elements";
  ot->idname = "SOLID_OT_duplicate";
  ot->description =
      "Duplicate selected source vertices, edges and faces with independent geometry";
  ot->poll = solid_edit_poll;
  ot->exec = duplicate_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void SOLID_OT_translate_delta(wmOperatorType *ot)
{
  ot->name = "Translate Solid Source by Delta";
  ot->idname = "SOLID_OT_translate_delta";
  ot->description =
      "Apply one incremental offset to selected analytic geometry during a modal tool";
  ot->poll = solid_edit_poll;
  ot->exec = translate_delta_exec;
  ot->flag = OPTYPE_INTERNAL;
  RNA_def_float_vector(ot->srna,
                       "offset",
                       3,
                       nullptr,
                       -FLT_MAX,
                       FLT_MAX,
                       "Offset",
                       "Incremental offset in object-local coordinates",
                       -100,
                       100);
}

void SOLID_OT_merge(wmOperatorType *ot)
{
  ot->name = "Merge Solid Vertices";
  ot->idname = "SOLID_OT_merge";
  ot->description = "Merge or weld analytic source vertices and rebuild their straight boundaries";
  ot->poll = solid_edit_poll;
  ot->exec = merge_exec;
  ot->invoke = WM_menu_invoke;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem types[] = {
      {0, "CENTER", 0, "At Center", "Merge at the average position"},
      {1, "FIRST", 0, "At First", "Merge at the first selected vertex"},
      {2, "LAST", 0, "At Last", "Merge at the active selected vertex"},
      {3, "CURSOR", 0, "At Cursor", "Merge at the 3D cursor"},
      {4, "DISTANCE", 0, "By Distance", "Weld selected vertices within the threshold"},
      {5, "COLLAPSE", 0, "Collapse", "Collapse each selected edge component"},
      {0, nullptr, 0, nullptr, nullptr}};
  ot->prop = RNA_def_enum(ot->srna, "type", types, 0, "Type", "Merge method");
  RNA_def_float_distance(
      ot->srna, "threshold", 1e-4f, 0, FLT_MAX, "Distance", "Weld threshold", 0, 1);
}
void SOLID_OT_bevel(wmOperatorType *ot)
{
  ot->name = "Bevel Solid";
  ot->idname = "SOLID_OT_bevel";
  ot->description =
      "Chamfer planar solid edges or round a shared network with analytic conic profiles";
  ot->poll = solid_edit_poll;
  ot->exec = bevel_exec;
  ot->invoke = bevel_invoke;
  ot->modal = extrude_modal;
  ot->cancel = extrude_cancel;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_GRAB_CURSOR_XY | OPTYPE_BLOCKING;
  RNA_def_float_distance(
      ot->srna,
      "offset",
      0.1f,
      1e-8f,
      FLT_MAX,
      "Width",
      "Width along adjacent faces in object-local units, matching the native bevel workflow",
      .001f,
      1);
  RNA_def_boolean(ot->srna,
                  "vertices_only",
                  false,
                  "Vertices Only",
                  "Bevel selected vertices instead of edges");
  RNA_def_int(ot->srna,
              "segments",
              0,
              0,
              32,
              "Segments",
              "0: flat chamfer; 1: exact curved fillet; higher values split the curved surfaces",
              0,
              8);
  static const EnumPropertyItem corner_topologies[] = {
      {0, "QUADS", 0, "Quads", "Use a quad-dominant layout for rounded corner patches"},
      {1, "TRIANGLES", 0, "Triangles", "Split rounded corner patches into triangles"},
      {0, nullptr, 0, nullptr, nullptr}};
  RNA_def_enum(ot->srna,
               "corner_topology",
               corner_topologies,
               0,
               "Corner Topology",
               "Odd segment counts require one triangle to keep the patch boundary matched");
}
void SOLID_OT_split(wmOperatorType *ot)
{
  ot->name = "Split Solid Selection";
  ot->idname = "SOLID_OT_split";
  ot->description = "Disconnect the selection in place so it can move independently in this object";
  ot->poll = solid_edit_poll;
  ot->exec = split_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void SOLID_OT_delete(wmOperatorType *ot)
{
  ot->name = "Delete Solid Elements";
  ot->idname = "SOLID_OT_delete";
  ot->description = "Delete source vertices, edges or faces";
  ot->poll = solid_edit_poll;
  ot->exec = delete_exec;
  ot->invoke = WM_menu_invoke;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem types[] = {
      {0, "VERT", 0, "Vertices", "Delete selected vertices and attached edges and faces"},
      {1, "EDGE", 0, "Edges", "Delete selected edges and attached faces"},
      {2, "FACE", 0, "Faces", "Delete selected faces and unused boundary elements"},
      {3, "ONLY_FACE", 0, "Only Faces", "Delete selected faces and retain their edges"},
      {0, nullptr, 0, nullptr, nullptr}};
  ot->prop = RNA_def_enum(ot->srna, "type", types, 0, "Type", "Elements to delete");
}

}  // namespace blender
