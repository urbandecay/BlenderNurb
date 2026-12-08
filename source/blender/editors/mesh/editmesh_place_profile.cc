/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <algorithm>
#include <charconv>
#include <cfloat>
#include <climits>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "BLI_listbase.h"
#include "BLI_map.hh"
#include "BLI_math_matrix.h"
#include "BLI_math_rotation.h"
#include "BLI_math_solvers.h"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_mesh.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "BLT_translation.hh"

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_workspace_types.h"

#include "GPU_immediate.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"

#include "ED_mesh.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"
#include "WM_api.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

constexpr char source_vertex_layer[] = ".place_profile.source";

struct Profile {
  Vector<float3> points;
  Vector<int2> edges;
  Vector<Vector<int>> faces;
  const Mesh *source_mesh = nullptr;
  int anchor = 0;
  int alternate = -1;
};

struct Placement {
  float3 origin;
  float3 right;
  float3 direction;
  float3 up;

  float3 transform(const float3 &point) const
  {
    return origin + right * point.x + direction * point.y + up * point.z;
  }
};

struct ProfileSelection {
  Vector<BMVert *> verts;
  Vector<BMEdge *> edges;
  Vector<BMFace *> faces;
  BMVert *anchor = nullptr;
  BMVert *alternate = nullptr;
};

static bool place_profile_poll(bContext *C)
{
  return ED_operator_editmesh(C) &&
         id_cast<Mesh *>(CTX_data_edit_object(C)->data)->solid_storage == nullptr;
}

static void update_edit_mesh(Mesh &mesh, const bool topology_changed)
{
  EDBMUpdate_Params params{};
  params.calc_looptris = params.calc_normals = params.is_destructive = topology_changed;
  EDBM_update(&mesh, &params);
}

static const IDProperty *profile_property(const Scene &scene)
{
  const IDProperty *root = scene.id.properties;
  return root ? IDP_GetPropertyTypeFromGroup(root, mesh_place_profile_property_name, IDP_GROUP) :
                nullptr;
}

static void save_profile(Scene &scene, Mesh &mesh, const Profile &profile)
{
  auto group = bke::idprop::create_group(mesh_place_profile_property_name);
  Vector<float> points;
  for (const float3 &point : profile.points) {
    points.extend(Span<float>(point, 3));
  }
  Vector<int> edges, faces;
  for (const int2 edge : profile.edges) {
    edges.append(edge.x);
    edges.append(edge.y);
  }
  for (const Vector<int> &face : profile.faces) {
    faces.append(int(face.size()));
    faces.extend(face);
  }
  IDP_AddToGroup(group.get(), bke::idprop::create("points", points.as_span()).release());
  IDP_AddToGroup(group.get(), bke::idprop::create("edges", edges.as_span()).release());
  IDP_AddToGroup(group.get(), bke::idprop::create("faces", faces.as_span()).release());
  IDP_AddToGroup(group.get(), bke::idprop::create("anchor", profile.anchor).release());
  IDP_AddToGroup(group.get(), bke::idprop::create("alternate", profile.alternate).release());
  IDP_AddToGroup(group.get(), bke::idprop::create("source_mesh", &mesh.id).release());
  IDP_ReplaceInGroup(IDP_EnsureProperties(&scene.id), group.release());
}

static std::optional<Profile> read_profile(const Scene &scene)
{
  const IDProperty *group = profile_property(scene);
  if (!group) {
    return {};
  }
  const IDProperty *points = IDP_GetPropertyTypeFromGroup(group, "points", IDP_ARRAY);
  const IDProperty *edges = IDP_GetPropertyTypeFromGroup(group, "edges", IDP_ARRAY);
  const IDProperty *faces = IDP_GetPropertyTypeFromGroup(group, "faces", IDP_ARRAY);
  const IDProperty *anchor = IDP_GetPropertyTypeFromGroup(group, "anchor", IDP_INT);
  const IDProperty *alternate = IDP_GetPropertyTypeFromGroup(group, "alternate", IDP_INT);
  const IDProperty *source = IDP_GetPropertyTypeFromGroup(group, "source_mesh", IDP_ID);
  if (!points || points->subtype != IDP_FLOAT || points->len < 6 || points->len % 3 || !edges ||
      edges->subtype != IDP_INT || edges->len % 2 || !faces || faces->subtype != IDP_INT ||
      !anchor || !alternate)
  {
    return {};
  }
  Profile result;
  const Span<float> coords(IDP_array_float_get(points), points->len);
  for (int i = 0; i < coords.size(); i += 3) {
    if (!std::isfinite(coords[i]) || !std::isfinite(coords[i + 1]) ||
        !std::isfinite(coords[i + 2]))
    {
      return {};
    }
    result.points.append(float3(coords.data() + i));
  }
  const IndexRange indices = result.points.index_range();
  result.anchor = IDP_int_get(anchor);
  result.alternate = IDP_int_get(alternate);
  if (!indices.contains(result.anchor) ||
      (result.alternate != -1 && !indices.contains(result.alternate)))
  {
    return {};
  }
  if (source && source->data.pointer) {
    const ID *id = static_cast<const ID *>(source->data.pointer);
    if (GS(id->name) == ID_ME) {
      result.source_mesh = id_cast<const Mesh *>(id);
    }
  }
  const Span<int> edge_indices(IDP_array_int_get(edges), edges->len);
  for (int i = 0; i < edge_indices.size(); i += 2) {
    const int a = edge_indices[i], b = edge_indices[i + 1];
    if (!indices.contains(a) || !indices.contains(b) || a == b) {
      return {};
    }
    result.edges.append({a, b});
  }
  Span<int> face_indices(IDP_array_int_get(faces), faces->len);
  while (!face_indices.is_empty()) {
    const int size = face_indices.first();
    if (size < 3 || size >= face_indices.size()) {
      return {};
    }
    const Span<int> corners = face_indices.slice(1, size);
    Set<int> unique;
    for (const int index : corners) {
      if (!indices.contains(index) || !unique.add(index)) {
        return {};
      }
    }
    result.faces.append(Vector<int>(corners));
    face_indices = face_indices.drop_front(size + 1);
  }
  return result;
}

static int source_offset(const BMesh &bm)
{
  return CustomData_get_offset_named(&bm.vdata, CD_PROP_INT32, source_vertex_layer);
}

static int &source_index(BMVert *vert, const int offset)
{
  return *static_cast<int *>(BM_ELEM_CD_GET_VOID_P(vert, offset));
}

static ProfileSelection selected_profile(BMesh &bm)
{
  ProfileSelection selection;
  Set<BMVert *> verts;
  BMIter iter;
  BMVert *vert;
  BM_ITER_MESH (vert, &iter, &bm, BM_VERTS_OF_MESH) {
    if (BM_elem_flag_test(vert, BM_ELEM_SELECT) && !BM_elem_flag_test(vert, BM_ELEM_HIDDEN)) {
      selection.verts.append(vert);
      verts.add_new(vert);
    }
  }
  if (selection.verts.size() < 2) {
    return {};
  }
  selection.anchor = selection.verts.first();
  if (const auto *active = static_cast<const BMEditSelection *>(bm.selected.last)) {
    if (active->htype == BM_VERT && verts.contains(reinterpret_cast<BMVert *>(active->ele))) {
      selection.anchor = reinterpret_cast<BMVert *>(active->ele);
    }
    else if (active->htype == BM_EDGE) {
      const auto *edge = reinterpret_cast<const BMEdge *>(active->ele);
      if (verts.contains(edge->v1) && verts.contains(edge->v2)) {
        selection.anchor = edge->v1;
        selection.alternate = edge->v2;
      }
    }
  }
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    if (BM_elem_flag_test(edge, BM_ELEM_SELECT) && verts.contains(edge->v1) &&
        verts.contains(edge->v2))
    {
      selection.edges.append(edge);
    }
  }
  BMFace *face;
  BM_ITER_MESH (face, &iter, &bm, BM_FACES_OF_MESH) {
    if (!BM_elem_flag_test(face, BM_ELEM_SELECT)) {
      continue;
    }
    BMIter corners;
    BMVert *corner;
    int count = 0;
    BM_ITER_ELEM (corner, &corners, face, BM_VERTS_OF_FACE) {
      count += verts.contains(corner);
    }
    if (count == face->len) {
      selection.faces.append(face);
    }
  }
  return selection;
}

static Profile profile_from_selection(const ProfileSelection &selection)
{
  Profile profile;
  Map<BMVert *, int> indices;
  for (BMVert *vert : selection.verts) {
    indices.add_new(vert, profile.points.size());
    profile.points.append(float3(vert->co));
  }
  profile.anchor = indices.lookup_default(selection.anchor, 0);
  profile.alternate = indices.lookup_default(selection.alternate, -1);
  for (BMEdge *edge : selection.edges) {
    profile.edges.append({indices.lookup(edge->v1), indices.lookup(edge->v2)});
  }
  for (BMFace *face : selection.faces) {
    Vector<int> corners;
    BMIter iter;
    BMVert *vert;
    BM_ITER_ELEM (vert, &iter, face, BM_VERTS_OF_FACE) {
      corners.append(indices.lookup(vert));
    }
    profile.faces.append(std::move(corners));
  }
  return profile;
}

static wmOperatorStatus store_profile_exec(bContext *C, wmOperator *op)
{
  Mesh &mesh = *id_cast<Mesh *>(CTX_data_edit_object(C)->data);
  BMesh &bm = *mesh.runtime->edit_mesh->bm;
  const ProfileSelection selection = selected_profile(bm);
  if (selection.verts.is_empty()) {
    BKE_report(op->reports, RPT_WARNING, "Select at least two vertices to store a profile");
    return OPERATOR_CANCELLED;
  }
  const Profile profile = profile_from_selection(selection);

  int offset = source_offset(bm);
  if (offset < 0 && CustomData_get_named_layer_index_notype(&bm.vdata, source_vertex_layer) < 0) {
    BM_data_layer_add_named(&bm, &bm.vdata, CD_PROP_INT32, source_vertex_layer);
    offset = source_offset(bm);
  }
  if (offset < 0) {
    BKE_report(op->reports, RPT_ERROR, "A mesh attribute already uses the profile source name");
    return OPERATOR_CANCELLED;
  }
  BMIter iter;
  BMVert *vert;
  BM_ITER_MESH (vert, &iter, &bm, BM_VERTS_OF_MESH) {
    source_index(vert, offset) = 0;
  }
  for (const int i : selection.verts.index_range()) {
    source_index(selection.verts[i], offset) = i + 1;
  }
  save_profile(*CTX_data_scene(C), mesh, profile);
  update_edit_mesh(mesh, false);
  BKE_report(op->reports, RPT_INFO, "Profile stored. Select target edges and click Place");
  return OPERATOR_FINISHED;
}

static Vector<float3> place_ready_profile(const Profile &profile,
                                          const int anchor,
                                          const float width_angle,
                                          const float height_angle)
{
  /* Rotate the best-fit plane into XZ about the selected anchor, then align its
   * first incident edge to the nearest vertical direction. */
  float3 center(0);
  for (const float3 &point : profile.points) {
    center += point / float(profile.points.size());
  }
  float covariance[3][3]{};
  for (const float3 &point : profile.points) {
    const float3 delta = point - center;
    for (const int i : IndexRange(3)) {
      for (const int j : IndexRange(3)) {
        covariance[i][j] += delta[i] * delta[j];
      }
    }
  }
  float eigenvalues[3], vectors[3][3], flatten[3][3];
  unit_m3(flatten);
  const float3 target_plane(0, 1, 0);
  if (profile.points.size() >= 3 &&
      BLI_eigen_solve_selfadjoint_m3(covariance, eigenvalues, vectors) &&
      eigenvalues[1] > std::max(eigenvalues[2] * 1e-7f, 0.0f))
  {
    const float3 normal(vectors[0]);
    const float3 nearest = normal.y < 0 ? -target_plane : target_plane;
    rotation_between_vecs_to_mat3(flatten, normal, nearest);
  }

  Vector<float3> points;
  for (const float3 &point : profile.points) {
    float3 flattened;
    mul_v3_m3v3(flattened, flatten, point - profile.points[anchor]);
    flattened.y = 0;
    points.append(flattened);
  }
  /* A straight profile perpendicular to XZ has no useful plane to flatten.
   * Keep its length along the vertical axis instead. */
  if (std::ranges::all_of(points, [](const float3 &p) { return p == float3(0); })) {
    for (const int i : points.index_range()) {
      points[i].z = profile.points[i].y - profile.points[anchor].y;
    }
  }
  int neighbor = INT_MAX;
  for (const int2 edge : profile.edges) {
    if (edge.x == anchor) {
      neighbor = std::min(neighbor, edge.y);
    }
    else if (edge.y == anchor) {
      neighbor = std::min(neighbor, edge.x);
    }
  }
  float correction = 0;
  if (points.index_range().contains(neighbor) && math::length_squared(points[neighbor]) > 1e-12f) {
    const float angle = std::atan2(points[neighbor].z, points[neighbor].x);
    constexpr float half_pi = float(M_PI_2);
    constexpr float circle = float(2.0 * M_PI);
    const float up = std::remainder(half_pi - angle, circle);
    const float down = std::remainder(-half_pi - angle, circle);
    correction = std::abs(up) <= std::abs(down) ? up : down;
  }
  float width[3][3], height[3][3];
  axis_angle_to_mat3_single(width, 'Y', width_angle - correction);
  axis_angle_to_mat3_single(height, 'X', height_angle);
  for (float3 &point : points) {
    mul_m3_v3(width, point);
    mul_m3_v3(height, point);
  }
  return points;
}

static Placement placement_frame(const BMVert &start,
                                  const BMVert &end,
                                  const float3 &approximate_up)
{
  const float3 direction = math::normalize(float3(end.co) - float3(start.co));
  float3 up = approximate_up - direction * math::dot(direction, approximate_up);
  if (math::length_squared(up) < 1e-12f) {
    const float3 basis = std::abs(direction.z) < .999f ? float3(0, 0, 1) : float3(0, 1, 0);
    up = basis - direction * math::dot(direction, basis);
  }
  up = math::normalize(up);
  return {float3(start.co), math::normalize(math::cross(up, direction)), direction, up};
}

static std::optional<Placement> edge_frame(const BMEdge &edge, const bool reverse)
{
  const BMVert &start = *(reverse ? edge.v2 : edge.v1);
  const BMVert &end = *(reverse ? edge.v1 : edge.v2);
  const float3 direction = math::normalize(float3(end.co) - float3(start.co));
  if (direction == float3(0)) {
    return {};
  }
  const float3 normal = edge.l ? float3(edge.l->f->no) :
                        std::abs(direction.z) < .999f ? float3(0, 0, 1) : float3(0, 1, 0);
  return placement_frame(start, end, math::cross(direction, normal));
}

static BMVert *shared_endpoint(const BMEdge &first, const BMEdge &second)
{
  return BM_vert_in_edge(&second, first.v1) ? first.v1 :
         BM_vert_in_edge(&second, first.v2) ? first.v2 : nullptr;
}

static std::optional<Placement> edge_pair_frame(BMEdge &first, BMEdge &second)
{
  BMVert *middle = shared_endpoint(first, second);
  if (!middle || &first == &second) {
    return {};
  }
  const BMVert &start = *BM_edge_other_vert(&first, middle);
  const float3 direction = float3(middle->co) - float3(start.co);
  const float3 up = float3(BM_edge_other_vert(&second, middle)->co) - float3(middle->co);
  if (math::length_squared(direction) <= 1e-16f || math::length_squared(up) <= 1e-16f) {
    return {};
  }
  return placement_frame(start, *middle, math::normalize(up));
}

static Vector<Placement> target_frames(BMesh &bm,
                                       const int source_layer,
                                       const bool custom_normal)
{
  Vector<BMEdge *> edges;
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, &bm, BM_EDGES_OF_MESH) {
    if (BM_elem_flag_test(edge, BM_ELEM_SELECT) && !BM_elem_flag_test(edge, BM_ELEM_HIDDEN) &&
        (source_layer < 0 || !source_index(edge->v1, source_layer) ||
         !source_index(edge->v2, source_layer)))
    {
      edges.append(edge);
    }
  }
  Vector<Placement> frames;
  if (custom_normal) {
    const auto *active = static_cast<const BMEditSelection *>(bm.selected.last);
    if (!active || edges.size() != 2) {
      return {};
    }
    BMEdge *first = edges[0], *second = edges[1];
    BMVert *middle = shared_endpoint(*first, *second);
    if (!middle) {
      return {};
    }
    if ((active->htype == BM_EDGE && active->ele == reinterpret_cast<BMElem *>(second)) ||
        (active->htype == BM_VERT &&
         active->ele == reinterpret_cast<BMElem *>(BM_edge_other_vert(second, middle))))
    {
      std::swap(first, second);
    }
    BMVert *start = BM_edge_other_vert(first, middle);
    if (!((active->htype == BM_EDGE && active->ele == reinterpret_cast<BMElem *>(first)) ||
          (active->htype == BM_VERT && bm.totvertsel == 3 &&
           active->ele == reinterpret_cast<BMElem *>(start))))
    {
      return {};
    }
    if (const auto frame = edge_pair_frame(*first, *second)) {
      frames.append(*frame);
    }
    return frames;
  }

  for (BMEdge *target : edges) {
    if (const auto frame = edge_frame(*target, false)) {
      frames.append(*frame);
    }
  }
  return frames;
}

/* Replace the original only when it is a detached profile. Shared mesh
 * geometry and changed source topology stay in place. */
static bool detached_profile(const Span<BMVert *> verts, const Profile &profile)
{
  const Set<BMVert *> all(verts);
  Set<BMEdge *> edges;
  Set<BMFace *> faces;
  for (BMVert *vert : verts) {
    BMIter iter;
    BMEdge *edge;
    BM_ITER_ELEM (edge, &iter, vert, BM_EDGES_OF_VERT) {
      if (!all.contains(BM_edge_other_vert(edge, vert))) {
        return false;
      }
      edges.add(edge);
    }
    BMFace *face;
    BM_ITER_ELEM (face, &iter, vert, BM_FACES_OF_VERT) {
      faces.add(face);
    }
  }
  if (edges.size() != profile.edges.size() || faces.size() != profile.faces.size()) {
    return false;
  }
  return std::ranges::all_of(profile.edges, [&](const int2 edge) {
    return BM_edge_exists(verts[edge.x], verts[edge.y]) != nullptr;
  });
}

static Vector<BMVert *> removable_source(BMesh &bm, const Profile &profile, const int offset)
{
  if (offset < 0) {
    return {};
  }
  Vector<BMVert *> vertices(profile.points.size(), nullptr);
  BMIter iter;
  BMVert *vert;
  BM_ITER_MESH (vert, &iter, &bm, BM_VERTS_OF_MESH) {
    const int marker = source_index(vert, offset);
    if (!marker) {
      continue;
    }
    const int i = marker - 1;
    if (!vertices.index_range().contains(i) || vertices[i] ||
        float3(vert->co) != profile.points[i])
    {
      return {};
    }
    vertices[i] = vert;
  }
  if (vertices.as_span().contains(nullptr) || !detached_profile(vertices, profile)) {
    return {};
  }
  return vertices;
}

static Vector<float3> placement_points(const Profile &profile, const wmOperator &op)
{
  const int anchor = RNA_boolean_get(op.ptr, "use_alt_anchor") && profile.alternate >= 0 ?
                         profile.alternate :
                         profile.anchor;
  return place_ready_profile(profile,
                             anchor,
                             RNA_float_get(op.ptr, "width_rotation"),
                             RNA_float_get(op.ptr, "height_rotation"));
}

static wmOperatorStatus apply_placement(Mesh &mesh,
                                        wmOperator *op,
                                        const Profile &profile,
                                        const Span<Placement> frames,
                                        const Span<BMVert *> source)
{
  BMEditMesh *em = mesh.runtime->edit_mesh.get();
  if (frames.size() * profile.points.size() > INT_MAX - em->bm->totvert) {
    BKE_report(op->reports, RPT_WARNING, "This placement would generate too many vertices");
    return OPERATOR_CANCELLED;
  }
  std::unique_ptr<BMesh, decltype(&BM_mesh_free)> staged(BM_mesh_copy(em->bm), BM_mesh_free);
  BMesh &bm = *staged;
  Vector<BMVert *> remove;
  if (!source.is_empty()) {
    BM_mesh_elem_table_ensure(&bm, BM_VERT);
    for (const BMVert *vert : source) {
      remove.append(BM_vert_at_index(&bm, BM_elem_index_get(vert)));
    }
  }
  const Vector<float3> points = placement_points(profile, *op);
  for (const Placement &frame : frames) {
    Vector<BMVert *> verts;
    for (const float3 &point : points) {
      const float3 local = frame.transform(point);
      verts.append(BM_vert_create(&bm, local, nullptr, BM_CREATE_NOP));
    }
    for (const int2 edge : profile.edges) {
      BM_edge_create(&bm, verts[edge.x], verts[edge.y], nullptr, BM_CREATE_NO_DOUBLE);
    }
    for (const Vector<int> &face : profile.faces) {
      Vector<BMVert *> corners;
      for (const int index : face) {
        corners.append(verts[index]);
      }
      if (!BM_face_create_verts(
              &bm, corners.data(), corners.size(), nullptr, BM_CREATE_NO_DOUBLE, true))
      {
        BKE_report(op->reports, RPT_WARNING, "Could not place the stored profile faces");
        return OPERATOR_CANCELLED;
      }
    }
  }
  for (BMVert *vert : remove) {
    BM_vert_kill(&bm, vert);
  }
  BM_mesh_free(em->bm);
  em->bm = staged.release();
  update_edit_mesh(mesh, true);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus place_stored_profile_exec(bContext *C, wmOperator *op)
{
  const auto profile = read_profile(*CTX_data_scene(C));
  if (!profile) {
    BKE_report(op->reports, RPT_WARNING, "Store a profile first");
    return OPERATOR_CANCELLED;
  }
  Mesh &mesh = *id_cast<Mesh *>(CTX_data_edit_object(C)->data);
  BMesh &bm = *mesh.runtime->edit_mesh->bm;
  const int offset = profile->source_mesh == &mesh ? source_offset(bm) : -1;
  const bool custom_normal = RNA_boolean_get(op->ptr, "custom_normal");
  const Vector<Placement> frames = target_frames(bm, offset, custom_normal);
  if (frames.is_empty()) {
    BKE_report(op->reports,
               RPT_WARNING,
               custom_normal ? N_("Select two connected edges with the start edge or vertex active") :
                               N_("Select one or more target edges"));
    return OPERATOR_CANCELLED;
  }
  return apply_placement(mesh, op, *profile, frames, removable_source(bm, *profile, offset));
}

struct PickedPlacement {
  ProfileSelection source;
  BMEdge *target = nullptr;
  BMEdge *helper = nullptr;
  bool reverse = false;
};

static void save_picks(BMesh &bm, wmOperator &op, const PickedPlacement &picks)
{
  BM_mesh_elem_index_ensure(&bm, BM_VERT | BM_EDGE | BM_FACE);
  const ProfileSelection &source = picks.source;
  const auto index = [](const auto *elem) { return elem ? BM_elem_index_get(elem) : -1; };
  std::string value;
  const auto append = [&](const int id) {
    value += std::to_string(id);
    value += ' ';
  };
  append(source.verts.size());
  append(source.edges.size());
  append(source.faces.size());
  append(index(source.anchor));
  append(index(source.alternate));
  append(index(picks.target));
  append(index(picks.helper));
  append(int(picks.reverse));
  for (BMVert *vert : source.verts) {
    append(index(vert));
  }
  for (BMEdge *edge : source.edges) {
    append(index(edge));
  }
  for (BMFace *face : source.faces) {
    append(index(face));
  }
  RNA_string_set(op.ptr, "picked_geometry", value.c_str());
}

static std::optional<PickedPlacement> read_picks(BMesh &bm, const wmOperator &op)
{
  const std::string encoded = RNA_string_get(op.ptr, "picked_geometry");
  Vector<int> data;
  for (const char *cursor = encoded.data(), *end = cursor + encoded.size(); cursor < end;) {
    int id;
    const auto [after, error] = std::from_chars(cursor, end, id);
    if (error != std::errc() || after == end || *after != ' ') {
      return {};
    }
    data.append(id);
    cursor = after + 1;
  }
  if (data.size() < 8) {
    return {};
  }
  const int nv = data[0], ne = data[1], nf = data[2];
  if (nv < 2 || ne < 0 || nf < 0 || int64_t(nv) + ne + nf != data.size() - 8) {
    return {};
  }
  const IndexRange vi(bm.totvert), ei(bm.totedge), fi(bm.totface);
  if (!vi.contains(data[3]) || (data[4] != -1 && !vi.contains(data[4])) ||
      !ei.contains(data[5]) || (data[6] != -1 && !ei.contains(data[6])))
  {
    return {};
  }

  BM_mesh_elem_table_ensure(&bm, BM_VERT | BM_EDGE | BM_FACE);
  PickedPlacement picks;
  ProfileSelection &source = picks.source;
  Set<BMVert *> verts;
  int cursor = 8;
  for (const int id : data.as_span().slice(cursor, nv)) {
    if (!vi.contains(id)) {
      return {};
    }
    BMVert *vert = BM_vert_at_index(&bm, id);
    if (!verts.add(vert)) {
      return {};
    }
    source.verts.append(vert);
  }
  cursor += nv;
  Set<BMEdge *> seen_edges;
  for (const int id : data.as_span().slice(cursor, ne)) {
    if (!ei.contains(id)) {
      return {};
    }
    BMEdge *edge = BM_edge_at_index(&bm, id);
    if (!verts.contains(edge->v1) || !verts.contains(edge->v2) || !seen_edges.add(edge)) {
      return {};
    }
    source.edges.append(edge);
  }
  cursor += ne;
  Set<BMFace *> seen_faces;
  for (const int id : data.as_span().slice(cursor, nf)) {
    if (!fi.contains(id)) {
      return {};
    }
    BMFace *face = BM_face_at_index(&bm, id);
    if (!seen_faces.add(face)) {
      return {};
    }
    BMIter iter;
    BMVert *vert;
    BM_ITER_ELEM (vert, &iter, face, BM_VERTS_OF_FACE) {
      if (!verts.contains(vert)) {
        return {};
      }
    }
    source.faces.append(face);
  }
  source.anchor = BM_vert_at_index(&bm, data[3]);
  source.alternate = data[4] == -1 ? nullptr : BM_vert_at_index(&bm, data[4]);
  if (!verts.contains(source.anchor) || (source.alternate && !verts.contains(source.alternate))) {
    return {};
  }
  picks.target = BM_edge_at_index(&bm, data[5]);
  picks.helper = data[6] == -1 ? nullptr : BM_edge_at_index(&bm, data[6]);
  picks.reverse = data[7] != 0;
  return picks;
}

static std::optional<Placement> picked_frame(const PickedPlacement &picks, const bool custom)
{
  if (!picks.target) {
    return {};
  }
  if (custom) {
    return picks.helper ? edge_pair_frame(*picks.target, *picks.helper) : std::nullopt;
  }
  return edge_frame(*picks.target, picks.reverse);
}

static wmOperatorStatus apply_picks(bContext *C, wmOperator *op, const PickedPlacement &picks)
{
  const bool custom = RNA_boolean_get(op->ptr, "custom_normal");
  const auto frame = picked_frame(picks, custom);
  if (!frame) {
    BKE_report(op->reports,
               RPT_WARNING,
               custom ? N_("Pick a target edge and a connected edge for Custom Normal") :
                        N_("Pick a valid target edge"));
    return OPERATOR_CANCELLED;
  }
  const Profile profile = profile_from_selection(picks.source);
  const auto overlaps = [&](const BMEdge *edge) {
    return edge && (picks.source.verts.as_span().contains(edge->v1) ||
                    picks.source.verts.as_span().contains(edge->v2));
  };
  const bool replace = !overlaps(picks.target) && !overlaps(picks.helper) &&
                       detached_profile(picks.source.verts, profile);
  Mesh &mesh = *id_cast<Mesh *>(CTX_data_edit_object(C)->data);
  return apply_placement(mesh,
                         op,
                         profile,
                         Span<Placement>(&*frame, 1),
                         replace ? picks.source.verts.as_span() : Span<BMVert *>{});
}

static wmOperatorStatus place_profile_exec(bContext *C, wmOperator *op)
{
  BMesh &bm = *BKE_editmesh_from_object(CTX_data_edit_object(C))->bm;
  const auto picks = read_picks(bm, *op);
  if (!picks) {
    BKE_report(op->reports, RPT_WARNING, "Pick a profile and target edge in the viewport");
    return OPERATOR_CANCELLED;
  }
  return apply_picks(C, op, *picks);
}

static ProfileSelection profile_at(BMEdge *edge, BMFace *face)
{
  ProfileSelection selection;
  if (face) {
    BMIter iter;
    BMLoop *corner;
    BM_ITER_ELEM (corner, &iter, face, BM_LOOPS_OF_FACE) {
      selection.verts.append(corner->v);
      selection.edges.append(corner->e);
    }
    selection.faces.append(face);
    selection.anchor = edge ? edge->v1 : selection.verts.first();
    selection.alternate = edge ? edge->v2 : nullptr;
  }
  else if (edge) {
    selection.anchor = edge->v1;
    selection.alternate = edge->v2;
    selection.verts = {edge->v1, edge->v2};
    selection.edges.append(edge);
    if (BM_edge_is_wire(edge)) {
      Set<BMVert *> visited(selection.verts);
      Set<BMEdge *> visited_edges{edge};
      for (int i = 0; i < selection.verts.size(); i++) {
        BMIter iter;
        BMEdge *linked;
        BM_ITER_ELEM (linked, &iter, selection.verts[i], BM_EDGES_OF_VERT) {
          if (BM_edge_is_wire(linked) && !BM_elem_flag_test(linked, BM_ELEM_HIDDEN) &&
              visited_edges.add(linked))
          {
            selection.edges.append(linked);
            BMVert *next = BM_edge_other_vert(linked, selection.verts[i]);
            if (visited.add(next)) {
              selection.verts.append(next);
            }
          }
        }
      }
    }
  }
  return selection;
}

struct PlaceModal {
  Object *object;
  BMesh *mesh;
  int3 sizes;
  ScrArea *area;
  ARegion *region;
  ARegionType *region_type;
  void *draw_handle = nullptr;
  ViewOpsData *navigation = nullptr;
  wmTimer *timer = nullptr;
  bool from_tool = false;

  PickedPlacement picks;
  Profile profile;
  Vector<float3> points;
  BMEdge *hover = nullptr;
  BMFace *hover_face = nullptr;
  bool hover_reversed = false;
  bool custom = false;
};

static bool placement_mesh_current(const bContext *C, const PlaceModal &data)
{
  if (CTX_data_edit_object(C) != data.object) {
    return false;
  }
  const BMEditMesh *em = BKE_editmesh_from_object(data.object);
  return em && em->bm == data.mesh &&
         int3(em->bm->totvert, em->bm->totedge, em->bm->totface) == data.sizes;
}

static bool is_place_tool_active(const bContext *C)
{
  const bToolRef *tool = WM_toolsystem_ref_from_context(C);
  return tool && StringRef(tool->idname) == "builtin.place_profile";
}

static bool hover_is_helper(const PlaceModal &data)
{
  return data.custom && data.picks.target != nullptr && data.picks.helper == nullptr;
}

static std::optional<Placement> visible_frame(const PlaceModal &data)
{
  if (const auto placed = picked_frame(data.picks, data.custom)) {
    return placed;
  }
  if (hover_is_helper(data)) {
    return data.hover ? edge_pair_frame(*data.picks.target, *data.hover) :
                        edge_frame(*data.picks.target, data.picks.reverse);
  }
  return data.hover && !data.picks.source.verts.is_empty() ?
             edge_frame(*data.hover, data.hover_reversed) :
             std::nullopt;
}

static void draw_placement(const bContext *C, ARegion *region, void *user_data)
{
  const auto &data = *static_cast<const PlaceModal *>(user_data);
  if (region != data.region || !placement_mesh_current(C, data)) {
    return;
  }
  const GPUDepthTest depth_test = GPU_depth_test_get();
  const float width = GPU_line_width_get();
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_matrix_push();
  GPU_matrix_mul(data.object->object_to_world().ptr());
  const uint attr = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);

  const auto draw_edges = [&](const Span<BMEdge *> edges, const float3 &color) {
    if (edges.is_empty()) {
      return;
    }
    immUniformColor3fv(color);
    immBegin(GPU_PRIM_LINES, edges.size() * 2);
    for (const BMEdge *edge : edges) {
      immVertex3fv(attr, edge->v1->co);
      immVertex3fv(attr, edge->v2->co);
    }
    immEnd();
  };
  GPU_line_width(2.0f * UI_SCALE_FAC);
  if (!data.picks.source.verts.is_empty() &&
      !BM_elem_flag_test(data.picks.source.verts.first(), BM_ELEM_SELECT))
  {
    draw_edges(data.picks.source.edges, {.98f, .56f, .22f});
  }
  if (data.hover_face) {
    immUniformColor3f(1.0f, .83f, .4f);
    immBegin(GPU_PRIM_LINE_LOOP, data.hover_face->len);
    BMIter iter;
    BMVert *vert;
    BM_ITER_ELEM (vert, &iter, data.hover_face, BM_VERTS_OF_FACE) {
      immVertex3fv(attr, vert->co);
    }
    immEnd();
  }
  if (data.hover) {
    draw_edges({data.hover}, {1.0f, .83f, .4f});
  }
  if (data.picks.target && data.picks.target != data.hover) {
    draw_edges({data.picks.target}, {.98f, .56f, .22f});
  }
  if (data.picks.helper && data.picks.helper != data.hover) {
    draw_edges({data.picks.helper}, {.98f, .56f, .22f});
  }
  if (const auto frame = visible_frame(data)) {
    if (!data.profile.edges.is_empty()) {
      immUniformColor3f(.82f, .85f, .87f);
      immBegin(GPU_PRIM_LINES, data.profile.edges.size() * 2);
      for (const int2 edge : data.profile.edges) {
        immVertex3fv(attr, frame->transform(data.points[edge.x]));
        immVertex3fv(attr, frame->transform(data.points[edge.y]));
      }
      immEnd();
    }
  }
  immUnbindProgram();
  GPU_line_width(width);
  GPU_matrix_pop();
  GPU_depth_test(depth_test);
}

static void update_placement_status(bContext *C, const PlaceModal &data)
{
  const char *message = IFACE_("Click a target edge  •  Esc: Cancel");
  if (data.picks.source.verts.is_empty()) {
    message = IFACE_("Click a profile edge or face  •  Esc: Cancel");
  }
  else if (hover_is_helper(data)) {
    message = IFACE_("Click a connected edge for Custom Normal  •  Esc: Cancel");
  }
  else if (data.picks.target) {
    message = IFACE_("Enter: Place Profile  •  Click: Change Target Edge  •  Esc: Cancel");
  }
  ED_workspace_status_text(C, message);
  ED_region_tag_redraw(data.region);
}

static void update_place_source(PlaceModal &data, const wmOperator &op, ProfileSelection selection)
{
  data.picks.source = std::move(selection);
  data.profile = profile_from_selection(data.picks.source);
  data.points = placement_points(data.profile, op);
}

static bool nearest_target_endpoint(const ViewContext &vc, const BMEdge &edge)
{
  float2 first, last;
  if (ED_view3d_project_float_object(vc.region, edge.v1->co, first, V3D_PROJ_TEST_CLIP_NEAR) !=
          V3D_PROJ_RET_OK ||
      ED_view3d_project_float_object(vc.region, edge.v2->co, last, V3D_PROJ_TEST_CLIP_NEAR) !=
          V3D_PROJ_RET_OK)
  {
    return false;
  }
  const float2 mouse(vc.mval[0], vc.mval[1]);
  return math::distance_squared(mouse, last) < math::distance_squared(mouse, first);
}

static void pick_placement(bContext *C, wmOperator &op, const wmEvent &event, const bool click)
{
  auto &data = *static_cast<PlaceModal *>(op.customdata);
  ViewContext vc = ED_view3d_viewcontext_init(C, CTX_data_ensure_evaluated_depsgraph(C));
  ED_view3d_viewcontext_init_object(&vc, data.object);
  vc.em = BKE_editmesh_from_object(data.object);
  if (!vc.em || vc.em->bm != data.mesh) {
    return;
  }
  ED_view3d_init_mats_rv3d(data.object, vc.rv3d);
  vc.mval[0] = event.xy[0] - data.region->winrct.xmin;
  vc.mval[1] = event.xy[1] - data.region->winrct.ymin;
  data.hover = nullptr;
  data.hover_face = nullptr;
  BKE_view_layer_synced_ensure(*vc.bmain, vc.scene, vc.view_layer);
  Base *base = BKE_view_layer_active_base_get(vc.view_layer);
  if (!base || base->object != data.object) {
    return;
  }
  const Span<Base *> bases(&base, 1);
  float distance = 12.0f * UI_SCALE_FAC;
  uint base_index = 0;
  BMEdge *edge = EDBM_edge_find_nearest_ex(
      &vc, &distance, nullptr, false, false, nullptr, bases, &base_index);
  if (data.picks.source.verts.is_empty()) {
    BMFace *face = edge && BM_edge_is_boundary(edge) ? edge->l->f : nullptr;
    if (face && BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
      face = nullptr;
    }
    if (!edge) {
      face = EDBM_face_find_nearest_ex(
          &vc, &distance, nullptr, true, false, false, nullptr, bases, &base_index);
    }
    data.hover_face = face;
    data.hover = face ? nullptr : edge;
    if (click && (edge || face)) {
      update_place_source(data, op, profile_at(edge, face));
      data.hover = nullptr;
      data.hover_face = nullptr;
    }
  }
  else if (edge && !data.picks.source.edges.as_span().contains(edge)) {
    if (hover_is_helper(data) && (event.modifier & KM_CTRL) == 0) {
      if (edge_pair_frame(*data.picks.target, *edge)) {
        data.hover = edge;
        if (click) {
          data.picks.helper = edge;
        }
      }
    }
    else {
      data.hover = edge;
      data.hover_reversed = nearest_target_endpoint(vc, *edge);
      if (click && edge_frame(*edge, data.hover_reversed)) {
        data.picks.target = edge;
        data.picks.helper = nullptr;
        data.picks.reverse = data.hover_reversed;
      }
    }
  }
  update_placement_status(C, data);
}

static void place_profile_stop(bContext *C, wmOperator *op)
{
  std::unique_ptr<PlaceModal> data(static_cast<PlaceModal *>(op->customdata));
  op->customdata = nullptr;
  if (!data) {
    return;
  }
  ED_region_draw_cb_exit(data->region_type, data->draw_handle);
  ED_view3d_navigation_free(C, data->navigation);
  if (data->timer) {
    WM_event_timer_remove(CTX_wm_manager(C), CTX_wm_window(C), data->timer);
  }
  if (CTX_wm_area(C) == data->area) {
    ED_area_tag_redraw(data->area);
  }
  ED_workspace_status_text(C, nullptr);
}

static bool read_place_tool_setting(bContext *C, wmOperator &op)
{
  if (bToolRef *tool = WM_toolsystem_ref_from_context(C)) {
    PointerRNA settings;
    WM_toolsystem_ref_properties_ensure_from_operator(tool, op.type, &settings);
    const bool custom = RNA_boolean_get(&settings, "custom_normal");
    RNA_boolean_set(op.ptr, "custom_normal", custom);
    RNA_boolean_set(op.ptr, "use_alt_anchor", RNA_boolean_get(&settings, "use_alt_anchor"));
    RNA_float_set(op.ptr, "width_rotation", RNA_float_get(&settings, "width_rotation"));
    RNA_float_set(op.ptr, "height_rotation", RNA_float_get(&settings, "height_rotation"));
    return custom;
  }
  return RNA_boolean_get(op.ptr, "custom_normal");
}

static wmOperatorStatus place_profile_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (!ED_operator_editmesh_region_view3d(C) || !event) {
    return place_profile_exec(C, op);
  }
  auto data = std::make_unique<PlaceModal>();
  data->object = CTX_data_edit_object(C);
  data->mesh = BKE_editmesh_from_object(data->object)->bm;
  data->sizes = {data->mesh->totvert, data->mesh->totedge, data->mesh->totface};
  data->area = CTX_wm_area(C);
  data->region = CTX_wm_region(C);
  data->region_type = data->region->runtime->type;
  data->from_tool = RNA_boolean_get(op->ptr, "from_tool") && is_place_tool_active(C);
  data->custom = data->from_tool ? read_place_tool_setting(C, *op) :
                                  RNA_boolean_get(op->ptr, "custom_normal");
  ProfileSelection selection = selected_profile(*data->mesh);
  if (!selection.verts.is_empty()) {
    update_place_source(*data, *op, std::move(selection));
  }
  data->draw_handle = ED_region_draw_cb_activate(
      data->region_type, draw_placement, data.get(), REGION_DRAW_POST_VIEW);
  data->navigation = ED_view3d_navigation_init(C, nullptr);
  if (data->from_tool) {
    data->timer = WM_event_timer_add(CTX_wm_manager(C), CTX_wm_window(C), TIMER, .1);
  }
  auto &state = *data;
  op->customdata = data.release();
  WM_event_add_modal_handler(C, op);
  if (event->type == LEFTMOUSE && RNA_boolean_get(op->ptr, "pick_on_invoke")) {
    pick_placement(C, *op, *event, true);
  }
  update_placement_status(C, state);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus place_profile_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &data = *static_cast<PlaceModal *>(op->customdata);
  if (CTX_wm_area(C) != data.area || CTX_wm_region(C) != data.region ||
      (data.from_tool && !is_place_tool_active(C)) || !placement_mesh_current(C, data))
  {
    place_profile_stop(C, op);
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  if (data.from_tool) {
    const bool custom = read_place_tool_setting(C, *op);
    if (custom != data.custom) {
      data.custom = custom;
      data.picks.helper = nullptr;
      data.hover = nullptr;
      update_placement_status(C, data);
    }
  }
  if (event->type == TIMER) {
    return OPERATOR_PASS_THROUGH;
  }
  const bool inside = ED_area_find_region_xy_visual(data.area, RGN_TYPE_ANY, event->xy) ==
                      data.region;
  if (event->val == KM_PRESS &&
      (event->type == EVT_ESCKEY || (inside && event->type == RIGHTMOUSE)))
  {
    place_profile_stop(C, op);
    return OPERATOR_CANCELLED;
  }
  if (!inside) {
    if (event->type == MOUSEMOVE && (data.hover || data.hover_face)) {
      data.hover = nullptr;
      data.hover_face = nullptr;
      ED_region_tag_redraw(data.region);
    }
    return OPERATOR_PASS_THROUGH;
  }
  if (ED_view3d_navigation_do(C, data.navigation, event, nullptr)) {
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == MOUSEMOVE) {
    pick_placement(C, *op, *event, false);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val != KM_PRESS) {
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == LEFTMOUSE) {
    pick_placement(C, *op, *event, true);
  }
  if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER) && picked_frame(data.picks, data.custom)) {
    save_picks(*data.mesh, *op, data.picks);
    /* Remove the drawing callback before applying, which replaces its BMesh. */
    PickedPlacement picks = std::move(data.picks);
    place_profile_stop(C, op);
    return apply_picks(C, op, picks);
  }
  return OPERATOR_RUNNING_MODAL;
}

static void register_place_settings(wmOperatorType *ot)
{
  ot->ui = [](bContext *, wmOperator *op) {
    ui::Layout &layout = *op->layout;
    layout.prop(op->ptr, "width_rotation", UI_ITEM_NONE, IFACE_("Width"), ICON_NONE);
    layout.prop(op->ptr, "height_rotation", UI_ITEM_NONE, IFACE_("Height"), ICON_NONE);
    const bool alt = RNA_boolean_get(op->ptr, "use_alt_anchor");
    layout.prop(op->ptr,
                "use_alt_anchor",
                ui::ITEM_R_TOGGLE,
                alt ? IFACE_("Anchor: Point B") : IFACE_("Anchor: Point A"),
                ICON_NONE);
  };
  RNA_def_boolean(ot->srna,
                  "custom_normal",
                  false,
                  "Custom Normal",
                  "Use the second connected edge to orient the profile on the first edge");
  RNA_def_boolean(ot->srna,
                  "use_alt_anchor",
                  false,
                  "Use Anchor B",
                  "Use the other endpoint of the active edge stored with the profile");
  PropertyRNA *width = RNA_def_float(ot->srna,
                                     "width_rotation",
                                     0,
                                     -FLT_MAX,
                                     FLT_MAX,
                                     "Width Rotation",
                                     "Rotate about the target edge",
                                     -float(M_PI),
                                     float(M_PI));
  RNA_def_property_subtype(width, PROP_ANGLE);
  RNA_def_property_ui_range(width, -M_PI, M_PI, 100 * M_PI / 12, 0);
  PropertyRNA *height = RNA_def_float(ot->srna,
                                      "height_rotation",
                                      0,
                                      -FLT_MAX,
                                      FLT_MAX,
                                      "Height Rotation",
                                      "Rotate about the profile width axis",
                                      -float(M_PI),
                                      float(M_PI));
  RNA_def_property_subtype(height, PROP_ANGLE);
  RNA_def_property_ui_range(height, -M_PI, M_PI, 100 * M_PI / 12, 0);
}

}  // namespace

void MESH_OT_store_place_profile(wmOperatorType *ot)
{
  ot->name = "Store Profile Shape";
  ot->idname = "MESH_OT_store_place_profile";
  ot->description = "Store the selected mesh profile using its active vertex or edge as the anchor";
  ot->poll = place_profile_poll;
  ot->exec = store_profile_exec;
  ot->flag = OPTYPE_UNDO;
}

void MESH_OT_place_stored_profile(wmOperatorType *ot)
{
  ot->name = "Place Stored Profile";
  ot->idname = "MESH_OT_place_stored_profile";
  ot->description = "Orient and place the stored profile on selected edges";
  ot->poll = place_profile_poll;
  ot->exec = place_stored_profile_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  register_place_settings(ot);
}

void MESH_OT_place_profile(wmOperatorType *ot)
{
  ot->name = "Place Profile";
  ot->idname = "MESH_OT_place_profile";
  ot->description = "Pick a profile and position it on a target edge in the viewport";
  ot->poll = place_profile_poll;
  ot->invoke = place_profile_invoke;
  ot->modal = place_profile_modal;
  ot->cancel = place_profile_stop;
  ot->exec = place_profile_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  register_place_settings(ot);
  RNA_def_property_flag(RNA_def_string(ot->srna, "picked_geometry", nullptr, 0, "", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(RNA_def_boolean(ot->srna, "from_tool", false, "", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(RNA_def_boolean(ot->srna, "pick_on_invoke", false, "", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
}

}  // namespace blender
