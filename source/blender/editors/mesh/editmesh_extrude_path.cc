/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include <algorithm>
#include <charconv>
#include <cmath>
#include <memory>
#include <string>

#include "BLI_array.hh"
#include "BLI_map.hh"
#include "BLI_math_color.h"
#include "BLI_math_geom.h"
#include "BLI_math_matrix.h"
#include "BLI_math_rotation.h"
#include "BLI_math_vector.hh"
#include "BLI_polyfill_2d.h"
#include "BLI_set.hh"
#include "BLI_string_ref.hh"
#include "BLI_vector.hh"

#include "DNA_material_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"
#include "DNA_workspace_types.h"

#include "BKE_context.hh"
#include "BKE_editmesh.hh"
#include "BKE_layer.hh"
#include "BKE_material.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"
#include "BKE_studiolight.h"

#include "BLT_translation.hh"

#include "GPU_immediate.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"

#include "ED_mesh.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_resources.hh"

#include "WM_api.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"
#include "wm_cursors.hh"

#include "mesh_intern.hh"

namespace blender {
namespace {

enum Output { Faces, Edges, Profiles };
constexpr StringRef tool_id = "builtin.extrude_along_path";
constexpr const char *option_names[] = {"use_rake", "use_fan", "flip_normals", "separate",
                                        "delete_path"};

struct Path {
  Vector<BMVert *> verts;
  bool closed = false;
  int anchor = 0;

  int segments() const
  {
    return closed ? verts.size() : std::max<int>(0, verts.size() - 1);
  }
};

struct ProfileEdge {
  BMEdge *edge;
  int2 verts;
  bool boundary;
  BMFace *face;
};

struct Profile {
  Vector<BMVert *> verts;
  Vector<ProfileEdge> edges;
  Vector<BMFace *> faces;
  Map<BMVert *, int> indices;
};

struct SweepFace {
  Vector<int, 4> verts;
  BMFace *example;
};

struct Sweep {
  Array<float3> positions;
  Vector<int2> lines;
  Vector<SweepFace> faces;
};

struct PreviewFace {
  float3 normal;
  IndexRange triangles;
};

struct SweepPreview {
  Sweep sweep;
  Vector<int3> triangles;
  Vector<PreviewFace> faces;
};

struct Settings {
  Output output;
  bool rake, fan, flip, separate, delete_path;

  explicit Settings(PointerRNA *ptr)
      : output(Output(RNA_enum_get(ptr, "output"))),
        rake(RNA_boolean_get(ptr, "use_rake")),
        fan(RNA_boolean_get(ptr, "use_fan")),
        flip(RNA_boolean_get(ptr, "flip_normals")),
        separate(RNA_boolean_get(ptr, "separate")),
        delete_path(RNA_boolean_get(ptr, "delete_path"))
  {
  }

  bool operator==(const Settings &) const = default;
};

struct ModalData {
  Object *object;
  BMesh *mesh;
  int3 topology_size;
  ScrArea *area;
  ARegion *region;
  ARegionType *region_type;
  void *draw_handle = nullptr;
  wmTimer *timer = nullptr;
  ViewOpsData *navigation = nullptr;
  bool from_tool = false;
  Vector<BMVert *> excluded_selection;
  Profile profile;
  Set<BMEdge *> profile_edges;
  Path path;
  Path hover;
  SweepPreview preview;
  bool pick_face = false;
  int hover_anchor = -1;
};

static int3 topology_size(const BMesh &bm)
{
  return {bm.totvert, bm.totedge, bm.totface};
}

static bool preview_mesh_is_current(const ModalData &data)
{
  const BMEditMesh *em = BKE_editmesh_from_object(data.object);
  return em != nullptr && em->bm == data.mesh && topology_size(*em->bm) == data.topology_size;
}

static Vector<BMVert *> selected_component(BMVert *seed)
{
  Vector<BMVert *> verts = {seed};
  Set<BMVert *> visited;
  visited.add_new(seed);
  for (int i = 0; i < verts.size(); i++) {
    BMIter iter;
    BMEdge *edge;
    BM_ITER_ELEM (edge, &iter, verts[i], BM_EDGES_OF_VERT) {
      if (BM_elem_flag_test(edge, BM_ELEM_SELECT) && !BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
        BMVert *neighbor = BM_edge_other_vert(edge, verts[i]);
        if (visited.add(neighbor)) {
          verts.append(neighbor);
        }
      }
    }
  }
  return verts;
}

static Profile selected_profile(BMesh *bm, const Span<BMVert *> excluded_selection)
{
  Profile profile;
  const Set<BMVert *> excluded(excluded_selection);

  BMIter iter;
  BMVert *vert;
  BM_ITER_MESH (vert, &iter, bm, BM_VERTS_OF_MESH) {
    if (BM_elem_flag_test(vert, BM_ELEM_SELECT) && !BM_elem_flag_test(vert, BM_ELEM_HIDDEN) &&
        !excluded.contains(vert))
    {
      profile.indices.add_new(vert, profile.verts.size());
      profile.verts.append(vert);
    }
  }

  Set<BMFace *> profile_faces;
  BMFace *face;
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    if (!BM_elem_flag_test(face, BM_ELEM_SELECT)) {
      continue;
    }
    BMIter vert_iter;
    BMVert *face_vert;
    bool all_in_profile = true;
    BM_ITER_ELEM (face_vert, &vert_iter, face, BM_VERTS_OF_FACE) {
      if (!profile.indices.contains(face_vert)) {
        all_in_profile = false;
        break;
      }
    }
    if (all_in_profile) {
      profile.faces.append(face);
      profile_faces.add_new(face);
    }
  }

  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!BM_elem_flag_test(edge, BM_ELEM_SELECT) || !profile.indices.contains(edge->v1) ||
        !profile.indices.contains(edge->v2))
    {
      continue;
    }
    BMIter face_iter;
    BMFace *example = nullptr;
    int attached_faces = 0;
    BM_ITER_ELEM (face, &face_iter, edge, BM_FACES_OF_EDGE) {
      if (profile_faces.contains(face)) {
        example = face;
        attached_faces++;
      }
    }
    profile.edges.append({edge,
                          int2(profile.indices.lookup(edge->v1),
                               profile.indices.lookup(edge->v2)),
                          attached_faces <= 1,
                          example});
  }
  return profile;
}

enum class PathEdges { Wire, Boundary, Mesh };

static bool follow_edge(BMEdge &edge, const PathEdges mode, const Set<BMEdge *> &excluded)
{
  if (BM_elem_flag_test(&edge, BM_ELEM_HIDDEN) || excluded.contains(&edge)) {
    return false;
  }
  switch (mode) {
    case PathEdges::Wire:
      return BM_edge_is_wire(&edge);
    case PathEdges::Boundary:
      return BM_edge_is_boundary(&edge);
    case PathEdges::Mesh:
      return !BM_edge_is_wire(&edge);
  }
  return false;
}

static PathEdges edge_path_mode(const BMEdge &edge)
{
  if (BM_edge_is_wire(&edge)) {
    return PathEdges::Wire;
  }
  if (BM_edge_is_boundary(&edge)) {
    return PathEdges::Boundary;
  }
  return PathEdges::Mesh;
}

/* Stop at a fork. The next click explicitly chooses which branch to add. */
static void trace_path(Vector<BMVert *> &verts,
                       Set<BMVert *> &seen,
                       const PathEdges mode,
                       const Set<BMEdge *> &excluded,
                       const BMVert *loop_start,
                       bool &closed)
{
  while (true) {
    BMVert *previous = verts[verts.size() - 2];
    BMVert *current = verts.last();
    BMVert *next = nullptr;
    BMIter iter;
    BMEdge *edge;
    BM_ITER_ELEM (edge, &iter, current, BM_EDGES_OF_VERT) {
      if (!follow_edge(*edge, mode, excluded)) {
        continue;
      }
      BMVert *neighbor = BM_edge_other_vert(edge, current);
      if (neighbor == previous) {
        continue;
      }
      if (next != nullptr) {
        return;
      }
      next = neighbor;
    }
    if (next == nullptr || !seen.add(next)) {
      closed = next != nullptr && next == loop_start && verts.size() >= 3;
      return;
    }
    verts.append(next);
  }
}

static Path path_from_edge(BMEdge &edge, const Set<BMEdge *> &excluded, const bool trace_chain)
{
  Path path;
  path.verts = {edge.v1, edge.v2};
  if (!trace_chain) {
    return path;
  }
  Set<BMVert *> seen;
  seen.add_multiple(path.verts);
  const PathEdges mode = edge_path_mode(edge);
  trace_path(path.verts, seen, mode, excluded, path.verts.first(), path.closed);
  if (!path.closed) {
    std::reverse(path.verts.begin(), path.verts.end());
    trace_path(path.verts, seen, mode, excluded, path.verts.first(), path.closed);
  }
  return path;
}

static bool path_contains_edge(const Path &path, const BMEdge &edge)
{
  for (const int i : IndexRange(path.segments())) {
    if (BM_verts_in_edge(path.verts[i], path.verts[(i + 1) % path.verts.size()], &edge)) {
      return true;
    }
  }
  return false;
}

static bool extend_path(Path &path,
                        BMEdge &edge,
                        const Set<BMEdge *> &excluded,
                        const bool trace_chain)
{
  if (path.closed || path.verts.is_empty() || path_contains_edge(path, edge)) {
    return false;
  }
  const bool prepend = BM_vert_in_edge(&edge, path.verts.first());
  if (!prepend && !BM_vert_in_edge(&edge, path.verts.last())) {
    return false;
  }
  BMVert *end = prepend ? path.verts.first() : path.verts.last();
  BMVert *opposite = prepend ? path.verts.last() : path.verts.first();
  BMVert *next = BM_edge_other_vert(&edge, end);
  if (next == opposite) {
    path.closed = path.verts.size() >= 3;
    return path.closed;
  }
  Set<BMVert *> seen;
  seen.add_multiple(path.verts);
  if (!seen.add(next)) {
    return false;
  }
  Vector<BMVert *> extension = {end, next};
  if (trace_chain) {
    trace_path(extension, seen, edge_path_mode(edge), excluded, opposite, path.closed);
  }
  if (prepend) {
    path.anchor += extension.size() - 1;
    std::reverse(extension.begin(), extension.end());
    extension.pop_last();
    extension.extend(path.verts);
    path.verts = std::move(extension);
  }
  else {
    path.verts.extend(extension.as_span().drop_front(1));
  }
  return true;
}

/* A chain must have exactly two endpoints or close into one loop. */
static Path order_path_edges(const Span<BMEdge *> edges)
{
  if (edges.is_empty()) {
    return {};
  }
  Map<BMVert *, Vector<BMVert *, 2>> neighbors;
  for (BMEdge *edge : edges) {
    neighbors.lookup_or_add_default(edge->v1).append(edge->v2);
    neighbors.lookup_or_add_default(edge->v2).append(edge->v1);
  }
  BMVert *first = edges.first()->v1;
  int ends = 0;
  for (const auto item : neighbors.items()) {
    if (item.value.size() > 2) {
      return {};
    }
    if (item.value.size() == 1) {
      first = item.key;
      ends++;
    }
  }
  if (ends != 0 && ends != 2) {
    return {};
  }
  Path path;
  path.closed = ends == 0;
  BMVert *previous = nullptr;
  for (BMVert *vert = first; vert != nullptr && path.verts.size() < neighbors.size();) {
    path.verts.append(vert);
    const auto &adjacent = neighbors.lookup(vert);
    BMVert *next = adjacent.first() != previous ? adjacent.first() :
                   adjacent.size() == 2 ? adjacent.last() : nullptr;
    if (next == first) {
      break;
    }
    previous = vert;
    vert = next;
  }
  return path.segments() == edges.size() ? std::move(path) : Path{};
}

struct SelectedPath {
  Path path;
  Vector<BMVert *> excluded;
  bool has_faces = false;
};

static SelectedPath selected_island_path(Vector<BMVert *> island)
{
  Vector<BMEdge *> selected, perimeter;
  Set<BMEdge *> visited;
  bool has_faces = false;
  for (BMVert *vert : island) {
    BMIter iter;
    BMEdge *edge;
    BM_ITER_ELEM (edge, &iter, vert, BM_EDGES_OF_VERT) {
      if (!BM_elem_flag_test(edge, BM_ELEM_SELECT) || BM_elem_flag_test(edge, BM_ELEM_HIDDEN) ||
          !visited.add(edge))
      {
        continue;
      }
      selected.append(edge);
      int face_count = 0;
      BMIter face_iter;
      BMFace *face;
      BM_ITER_ELEM (face, &face_iter, edge, BM_FACES_OF_EDGE) {
        face_count += BM_elem_flag_test(face, BM_ELEM_SELECT);
      }
      has_faces |= face_count != 0;
      if (face_count == 1) {
        perimeter.append(edge);
      }
    }
  }
  return {order_path_edges(has_faces ? perimeter.as_span() : selected.as_span()),
          std::move(island),
          has_faces};
}

/* A selected wire can share its first vertex with a filled profile. The
 * selected faces identify the profile, leaving the wire as the path. */
static SelectedPath selected_wire_from_filled_profile(BMesh *bm)
{
  Set<BMVert *> profile_verts;
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    if (BM_elem_flag_test(face, BM_ELEM_SELECT)) {
      BMIter corners;
      BMVert *vert;
      BM_ITER_ELEM (vert, &corners, face, BM_VERTS_OF_FACE) {
        profile_verts.add(vert);
      }
    }
  }
  if (profile_verts.is_empty()) {
    return {};
  }
  Vector<BMEdge *> wire;
  Set<BMVert *> shared, path_verts;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!BM_elem_flag_test(edge, BM_ELEM_SELECT) || BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
      continue;
    }
    const bool in_profile_a = profile_verts.contains(edge->v1);
    const bool in_profile_b = profile_verts.contains(edge->v2);
    if (!BM_edge_is_wire(edge)) {
      if (!in_profile_a || !in_profile_b) {
        return {};
      }
      continue;
    }
    if (in_profile_a && in_profile_b) {
      return {};
    }
    wire.append(edge);
    (in_profile_a ? shared : path_verts).add(edge->v1);
    (in_profile_b ? shared : path_verts).add(edge->v2);
  }
  if (shared.size() != 1 || path_verts.is_empty() ||
      profile_verts.size() + path_verts.size() != bm->totvertsel)
  {
    return {};
  }
  Vector<BMVert *> excluded;
  for (BMVert *vert : path_verts) {
    excluded.append(vert);
  }
  return {order_path_edges(wire), std::move(excluded), false};
}

/* A selected path must be a single chain or face perimeter on an island
 * distinct from the profile. The active selection breaks a tie between islands. */
static SelectedPath preselected_path(BMesh *bm)
{
  Vector<BMVert *> islands[2];
  int count = 0;
  BMIter iter;
  BMVert *vert;
  Set<BMVert *> visited;
  BM_ITER_MESH (vert, &iter, bm, BM_VERTS_OF_MESH) {
    if (!BM_elem_flag_test(vert, BM_ELEM_SELECT) || BM_elem_flag_test(vert, BM_ELEM_HIDDEN) ||
        visited.contains(vert))
    {
      continue;
    }
    if (count == 2) {
      return {};
    }
    islands[count] = selected_component(vert);
    visited.add_multiple(islands[count]);
    count++;
  }
  if (count == 1) {
    return selected_wire_from_filled_profile(bm);
  }
  if (count != 2) {
    return {};
  }
  SelectedPath first = selected_island_path(std::move(islands[0]));
  SelectedPath second = selected_island_path(std::move(islands[1]));
  if (first.has_faces != second.has_faces) {
    const SelectedPath &wire = first.has_faces ? second : first;
    if (wire.excluded.size() > 1) {
      return first.has_faces ? std::move(second) : std::move(first);
    }
  }

  const BMEditSelection *active = static_cast<const BMEditSelection *>(bm->selected.last);
  BMVert *profile_vert = nullptr;
  if (active != nullptr) {
    if (active->htype == BM_VERT) {
      profile_vert = reinterpret_cast<BMVert *>(active->ele);
    }
    else if (active->htype == BM_EDGE) {
      profile_vert = reinterpret_cast<BMEdge *>(active->ele)->v1;
    }
    else if (active->htype == BM_FACE) {
      profile_vert = BM_FACE_FIRST_LOOP(reinterpret_cast<BMFace *>(active->ele))->v;
    }
  }
  else if (BMFace *face = BM_mesh_active_face_get(bm, true, false)) {
    profile_vert = BM_FACE_FIRST_LOOP(face)->v;
  }
  if (first.excluded.as_span().contains(profile_vert) && second.excluded.size() > 1) {
    return second;
  }
  if (second.excluded.as_span().contains(profile_vert) && first.excluded.size() > 1) {
    return first;
  }
  if (first.path.verts.is_empty() != second.path.verts.is_empty()) {
    return first.path.verts.is_empty() ? std::move(second) : std::move(first);
  }
  return {};
}

static void choose_anchor(Path &path, const Profile &profile)
{
  if (profile.verts.is_empty()) {
    return;
  }
  float3 center(0);
  for (const BMVert *vert : profile.verts) {
    center += float3(vert->co);
  }
  center /= float(profile.verts.size());
  float nearest = FLT_MAX;
  for (const int i : path.verts.index_range()) {
    const float distance = math::distance_squared(center, float3(path.verts[i]->co));
    if (distance < nearest) {
      nearest = distance;
      path.anchor = i;
    }
  }
}

static float3 plane_normal(float3 incoming, float3 outgoing, const bool rake)
{
  if (rake) {
    incoming.z = outgoing.z = 0.0f;
  }
  return math::normalize(math::normalize(incoming) + math::normalize(outgoing));
}

static float3 profile_center(const Profile &profile)
{
  float3 center(0);
  for (const BMVert *vert : profile.verts) {
    center += float3(vert->co);
  }
  return center / float(profile.verts.size());
}

static float3 fan_direction(const float3 &previous, const float3 &last)
{
  const float3 direction = math::normalize(last);
  const float3 before = math::normalize(previous);
  return 2.0f * math::dot(before, direction) * direction - before;
}

/* Project the profile along each segment onto the angle-bisecting plane at the next
 * station. Propagate in both directions when the anchor is on an interior corner. */
static const char *sweep_geometry(const Profile &profile,
                                  const Path &path,
                                  const Settings &settings,
                                  Sweep &result)
{
  result = {};
  if (profile.verts.is_empty()) {
    return N_("Select a profile to extrude");
  }
  if (path.segments() == 0 || !path.verts.index_range().contains(path.anchor)) {
    return N_("Pick a path before extruding");
  }

  const int64_t profile_size = profile.verts.size();
  const int stations = int(path.verts.size());
  if (profile_size * stations > INT_MAX) {
    return N_("The profile and path generate too many vertices");
  }
  const IndexRange range(stations);
  const auto point = [&](const int station) { return float3(path.verts[station]->co); };
  const auto slot = [&](const int step, const int index) { return int(step * profile_size + index); };
  const auto following = [&](const int i) { return (i + 1) % stations; };

  Array<float3> directions(path.segments());
  for (const int i : directions.index_range()) {
    const float3 segment = point(following(i)) - point(i);
    if (math::length_squared(segment) == 0.0f) {
      return N_("The path contains a zero-length segment");
    }
    directions[i] = math::normalize(segment);
  }

  Array<float3> planes(stations);
  for (const int i : range) {
    float3 incoming;
    float3 outgoing;
    if (path.closed || (i > 0 && i < stations - 1)) {
      incoming = directions[(i + stations - 1) % stations];
      outgoing = directions[i];
    }
    else if (i == 0) {
      outgoing = directions.first();
      incoming = (settings.fan && stations > 2 && path.anchor != i) ?
                     fan_direction(directions[1], outgoing) :
                     outgoing;
    }
    else {
      incoming = directions.last();
      outgoing = (settings.fan && stations > 2 && path.anchor != i) ?
                     fan_direction(directions[directions.size() - 2], incoming) :
                     incoming;
    }
    planes[i] = plane_normal(incoming, outgoing, settings.rake);
    /* A vertical segment has no horizontal projection for Rake. */
    if (settings.rake && planes[i] == float3(0)) {
      planes[i] = plane_normal(incoming, outgoing, false);
    }
    if (planes[i] == float3(0)) {
      return N_("The path doubles back at a corner");
    }
  }

  result.positions.reinitialize(profile_size * stations);
  const float3 anchor_co = point(path.anchor);
  const float3 anchor_plane = planes[path.anchor];
  const bool at_open_end = !path.closed && (path.anchor == 0 || path.anchor == stations - 1);
  float3 anchor_direction = anchor_plane;
  if (!at_open_end) {
    const float3 to_profile = profile_center(profile) - anchor_co;
    const float3 before = directions[(path.anchor + stations - 1) % stations];
    const float3 after = directions[path.anchor];
    anchor_direction = math::dot(to_profile, -before) >= math::dot(to_profile, after) ?
                           before :
                           after;
    if (settings.rake) {
      anchor_direction.z = 0.0f;
    }
  }
  float anchor_divisor = math::dot(anchor_direction, anchor_plane);
  if (math::abs(anchor_divisor) < 1e-6f) {
    anchor_direction = anchor_plane;
    anchor_divisor = 1.0f;
  }
  for (const int i : profile.verts.index_range()) {
    const float3 co(profile.verts[i]->co);
    const float distance = math::dot(anchor_co - co, anchor_plane);
    result.positions[slot(path.anchor, i)] = co + (distance / anchor_divisor) * anchor_direction;
  }

  const auto project = [&](const int from, const int to, const float3 &direction) {
    const float3 normal = planes[to];
    const float divisor = math::dot(direction, normal);
    if (math::abs(divisor) < 1e-6f) {
      return false;
    }
    for (const int i : profile.verts.index_range()) {
      const float3 co = result.positions[slot(from, i)];
      result.positions[slot(to, i)] = co + (math::dot(point(to) - co, normal) / divisor) * direction;
    }
    return true;
  };
  for (int step = 1; step < (path.closed ? stations : stations - path.anchor); step++) {
    const int from = (path.anchor + step - 1) % stations;
    if (!project(from, following(from), directions[from])) {
      return N_("A profile section cannot be projected through this corner");
    }
  }
  if (!path.closed) {
    for (int i = path.anchor; i > 0; i--) {
      if (!project(i, i - 1, -directions[i - 1])) {
        return N_("A profile section cannot be projected through this corner");
      }
    }
  }

  const auto rail = [&](const int index) {
    for (const int i : directions.index_range()) {
      result.lines.append(int2(slot(i, index), slot(following(i), index)));
    }
  };
  if (settings.output == Edges) {
    for (const int i : profile.verts.index_range()) {
      rail(i);
    }
    return nullptr;
  }

  Array<bool> has_edge(profile_size, false);
  for (const ProfileEdge &edge : profile.edges) {
    const int a = edge.verts[0], b = edge.verts[1];
    has_edge[a] = has_edge[b] = true;
    if (settings.output == Profiles) {
      for (const int i : range) {
        result.lines.append(int2(slot(i, a), slot(i, b)));
      }
    }
    else if (edge.boundary) {
      for (const int i : directions.index_range()) {
        const int next = following(i);
        result.faces.append({{slot(i, a), slot(i, b), slot(next, b), slot(next, a)}, edge.face});
      }
    }
  }
  for (const int i : profile.verts.index_range()) {
    if (!has_edge[i]) {
      if (settings.output == Profiles) {
        for (const int j : range) {
          result.lines.append(int2(slot(j, i), slot(j, i)));
        }
      }
      else {
        rail(i);
      }
    }
  }
  for (const int i : range) {
    /* Faces sweeps the profile edges. A filled profile at the open start is
     * also projected there, as in the source tool. Profiles copies every section. */
    if (settings.output == Faces && (!at_open_end || i != path.anchor)) {
      continue;
    }
    for (BMFace *face : profile.faces) {
      SweepFace copy;
      copy.example = face;
      BMVert *vert;
      BMIter iter;
      BM_ITER_ELEM (vert, &iter, face, BM_VERTS_OF_FACE) {
        copy.verts.append(slot(i, profile.indices.lookup(vert)));
      }
      result.faces.append(std::move(copy));
    }
  }
  return nullptr;
}

static std::string vertex_indices(const Span<BMVert *> verts)
{
  std::string indices;
  for (BMVert *vert : verts) {
    indices += std::to_string(BM_elem_index_get(vert)) + ",";
  }
  return indices;
}

static void write_path(BMesh *bm,
                       PointerRNA *ptr,
                       const Path &path,
                       const Span<BMVert *> excluded_selection)
{
  BM_mesh_elem_index_ensure(bm, BM_VERT);
  RNA_string_set(ptr, "path", vertex_indices(path.verts).c_str());
  RNA_string_set(ptr, "excluded_selection", vertex_indices(excluded_selection).c_str());
  RNA_int_set(ptr, "anchor", path.anchor);
  RNA_boolean_set(ptr, "closed", path.closed);
}

static Vector<BMVert *> read_vertices(BMesh *bm, const StringRef indices)
{
  BM_mesh_elem_table_ensure(bm, BM_VERT);
  Vector<BMVert *> verts;
  Set<BMVert *> seen;
  const char *end = indices.data() + indices.size();
  for (const char *p = indices.data(); p < end;) {
    int index;
    const std::from_chars_result item = std::from_chars(p, end, index);
    if (item.ec != std::errc() || index < 0 || index >= bm->totvert ||
        (item.ptr != end && *item.ptr != ','))
    {
      return {};
    }
    BMVert *vert = BM_vert_at_index(bm, index);
    if (BM_elem_flag_test(vert, BM_ELEM_HIDDEN) || !seen.add(vert)) {
      return {};
    }
    verts.append(vert);
    p = item.ptr == end ? end : item.ptr + 1;
  }
  return verts;
}

static Path read_path(BMesh *bm, PointerRNA *ptr)
{
  Path path;
  path.anchor = RNA_int_get(ptr, "anchor");
  path.closed = RNA_boolean_get(ptr, "closed");
  path.verts = read_vertices(bm, RNA_string_get(ptr, "path"));
  if (path.verts.size() < (path.closed ? 3 : 2)) {
    return {};
  }
  for (const int i : IndexRange(path.segments())) {
    BMEdge *edge = BM_edge_exists(path.verts[i], path.verts[(i + 1) % path.verts.size()]);
    if (edge == nullptr || BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
      return {};
    }
  }
  return path;
}

static bool delete_loose_path(BMesh *bm, const Path &path, const Profile &profile)
{
  bool all_removed = true;
  for (const int i : IndexRange(path.segments())) {
    BMEdge *edge = BM_edge_exists(path.verts[i], path.verts[(i + 1) % path.verts.size()]);
    /* Killing an edge with radial faces would also delete those faces. A
     * picked face boundary is a reference, even when Delete Path is enabled. */
    if (edge == nullptr || !BM_edge_is_wire(edge) ||
        (profile.indices.contains(edge->v1) && profile.indices.contains(edge->v2)))
    {
      all_removed = false;
      continue;
    }
    BM_edge_kill(bm, edge);
  }
  for (BMVert *vert : path.verts) {
    if (vert->e == nullptr && !profile.indices.contains(vert)) {
      BM_vert_kill(bm, vert);
    }
  }
  return all_removed;
}

static wmOperatorStatus apply_sweep(bContext *C,
                                    wmOperator *op,
                                    Object &object,
                                    const Path &path,
                                    const Profile &profile,
                                    const Sweep &sweep,
                                    const Settings &settings)
{
  BMEditMesh *em = BKE_editmesh_from_object(&object);
  BMesh *bm = em->bm;
  const int profile_size = int(profile.verts.size());
  Array<BMVert *> verts(sweep.positions.size(), nullptr);
  EDBM_flag_disable_all(em, BM_ELEM_SELECT);
  const auto get_vert = [&](const int index) {
    BMVert *&vert = verts[index];
    if (vert == nullptr) {
      /* Sweep vertices are new even when a section coincides with the profile.
       * Separate controls object ownership; both modes leave the source mesh intact. */
      BMVert *example = profile.verts[index % profile_size];
      vert = BM_vert_create(bm, sweep.positions[index], example, BM_CREATE_NOP);
      BM_vert_select_set(bm, vert, true);
    }
    return vert;
  };
  for (const int2 line : sweep.lines) {
    BMVert *a = get_vert(line[0]);
    BMVert *b = get_vert(line[1]);
    if (a != b) {
      BM_edge_select_set(bm, BM_edge_create(bm, a, b, nullptr, BM_CREATE_NO_DOUBLE), true);
    }
  }
  for (const SweepFace &face : sweep.faces) {
    Vector<BMVert *, 4> corners;
    for (const int index : face.verts) {
      corners.append(get_vert(index));
    }
    BMFace *created = BM_face_create_verts(
        bm, corners.data(), corners.size(), face.example, BM_CREATE_NO_DOUBLE, true);
    if (created != nullptr) {
      BM_face_select_set(bm, created, true);
    }
  }
  if (!sweep.faces.is_empty()) {
    EDBM_op_callf(em, op, "recalc_face_normals faces=%hf", BM_ELEM_SELECT);
    if (settings.flip) {
      EDBM_op_callf(em, op, "reverse_faces faces=%hf flip_multires=%b", BM_ELEM_SELECT, true);
    }
  }
  if (settings.delete_path && !delete_loose_path(bm, path, profile)) {
    BKE_report(op->reports, RPT_INFO, "Kept path edges used by faces or the profile");
  }
  if (settings.separate && !edbm_separate_selected_active(C)) {
    BKE_report(op->reports, RPT_WARNING, "Extruded geometry could not be separated");
  }
  /* The temporary selection is used for normal processing and separation. */
  EDBM_flag_disable_all(em, BM_ELEM_SELECT);
  EDBMUpdate_Params params{};
  params.calc_looptris = true;
  params.calc_normals = true;
  params.is_destructive = true;
  EDBM_update(id_cast<Mesh *>(object.data), &params);
  return OPERATOR_FINISHED;
}

static void tessellate_preview(SweepPreview &preview)
{
  Vector<float3, 8> coords;
  Vector<float2, 8> projected;
  Vector<uint3, 8> tris;
  for (const SweepFace &face : preview.sweep.faces) {
    coords.clear();
    for (const int vert : face.verts) {
      coords.append(preview.sweep.positions[vert]);
    }
    float3 normal;
    normal_poly_v3(normal, reinterpret_cast<const float (*)[3]>(coords.data()), coords.size());
    const int64_t start = preview.triangles.size();
    if (coords.size() == 3) {
      preview.triangles.append(int3(face.verts[0], face.verts[1], face.verts[2]));
    }
    else if (normal != float3(0)) {
      float axis_matrix[3][3];
      axis_dominant_v3_to_m3_negate(axis_matrix, normal);
      projected.clear();
      for (const float3 &co : coords) {
        float2 uv;
        mul_v2_m3v3(uv, axis_matrix, co);
        projected.append(uv);
      }
      tris.resize(projected.size() - 2);
      BLI_polyfill_calc(reinterpret_cast<const float (*)[2]>(projected.data()),
                        projected.size(),
                        1,
                        reinterpret_cast<uint (*)[3]>(tris.data()));
      for (const uint3 &tri : tris) {
        preview.triangles.append(int3(face.verts[tri.x], face.verts[tri.y], face.verts[tri.z]));
      }
    }
    preview.faces.append({normal, IndexRange(start, preview.triangles.size() - start)});
  }
}

/* Use the Solid viewport's diffuse studio lighting for the temporary faces.
 * Material and render previews still use this lightweight viewport draw. */
static float3 preview_face_color(const View3DShading &shading,
                                Object &object,
                                const StudioLight *studio,
                                const float3 &normal,
                                const SweepFace &face)
{
  float3 color;
  if (shading.color_type == V3D_SHADING_SINGLE_COLOR) {
    color = float3(shading.single_color);
  }
  else if (shading.color_type == V3D_SHADING_OBJECT_COLOR) {
    color = float3(object.color);
  }
  else {
    const Material *material = face.example ?
                                   BKE_object_material_get(&object, face.example->mat_nr + 1) :
                                   nullptr;
    if (material == nullptr) {
      material = BKE_material_default_empty();
    }
    color = {material->r, material->g, material->b};
  }

  if (studio != nullptr && shading.light != V3D_LIGHTING_FLAT) {
    float3 diffuse(studio->light_ambient);
    for (const SolidLight &light : studio->light) {
      if (light.flag) {
        float3 direction(light.vec);
        if (shading.flag & V3D_SHADING_WORLD_ORIENTATION) {
          rotate_v3_v3v3fl(direction, direction, float3(0.0f, 0.0f, 1.0f), -shading.studiolight_rot_z);
        }
        const float wrap = light.smooth;
        const float wrapped = (math::dot(normal, direction) + wrap) / math::square(1.0f + wrap);
        diffuse += math::clamp(wrapped, 0.0f, 1.0f) * float3(light.col);
      }
    }
    color *= diffuse;
  }
  float3 srgb;
  linearrgb_to_srgb_v3_v3(srgb, color);
  return srgb;
}

static void draw_sweep_geometry(const ModalData &data, const View3D &v3d, const RegionView3D &rv3d)
{
  const SweepPreview &preview = data.preview;
  const Sweep &sweep = preview.sweep;
  const bool wire = v3d.shading.type == OB_WIRE;
  const bool xray = (v3d.shading.type == OB_SOLID && (v3d.shading.flag & V3D_SHADING_XRAY)) ||
                    (wire && (v3d.shading.flag & V3D_SHADING_XRAY_WIREFRAME));
  GPU_depth_test(xray ? GPU_DEPTH_NONE : GPU_DEPTH_LESS_EQUAL);
  GPU_depth_mask(!xray && !wire);
  GPU_blend(xray ? GPU_BLEND_ALPHA : GPU_BLEND_NONE);

  if (!wire && !preview.triangles.is_empty() && preview.triangles.size() <= INT_MAX / 3) {
    GPUVertFormat *format = immVertexFormat();
    const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    const uint col = GPU_vertformat_attr_add(format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
    const StudioLight *studio = BKE_studiolight_find(v3d.shading.studio_light, STUDIOLIGHT_TYPE_STUDIO);
    float normal_matrix[3][3];
    GPU_matrix_normal_get(normal_matrix);
    immBindBuiltinProgram(GPU_SHADER_3D_FLAT_COLOR);
    immBegin(GPU_PRIM_TRIS, 3 * preview.triangles.size());
    for (const int i : preview.faces.index_range()) {
      const PreviewFace &face = preview.faces[i];
      float3 normal;
      mul_v3_m3v3(normal, normal_matrix, face.normal);
      normal = math::normalize(normal);
      if (normal.z < 0.0f) {
        normal = -normal;
      }
      const float3 color = preview_face_color(
          v3d.shading, *data.object, studio, normal, sweep.faces[i]);
      const float4 rgba(color, xray ? v3d.shading.xray_alpha : 1.0f);
      for (const int tri : face.triangles) {
        for (const int corner : IndexRange(3)) {
          immAttr4fv(col, rgba);
          immVertex3fv(pos, sweep.positions[preview.triangles[tri][corner]]);
        }
      }
    }
    immEnd();
    immUnbindProgram();
  }

  GPU_depth_mask(false);
  GPU_blend(GPU_BLEND_NONE);
  float3 edge_color;
  ui::theme::get_color_3fv(TH_WIRE_EDIT, edge_color);

  int64_t line_count = sweep.lines.size();
  for (const SweepFace &face : sweep.faces) {
    line_count += face.verts.size();
  }
  if (line_count > 0 && line_count <= INT_MAX / 2) {
    GPU_matrix_push_projection();
    float projection[4][4];
    GPU_matrix_projection_get(projection);
    projection[3][2] -= GPU_polygon_offset_calc(projection, rv3d.dist, 1.0f);
    GPU_matrix_projection_set(projection);
    const uint pos = GPU_vertformat_attr_add(
        immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
    GPU_line_width(UI_SCALE_FAC);
    immUniformColor3fv(edge_color);
    immBegin(GPU_PRIM_LINES, 2 * line_count);
    for (const int2 line : sweep.lines) {
      immVertex3fv(pos, sweep.positions[line[0]]);
      immVertex3fv(pos, sweep.positions[line[1]]);
    }
    for (const SweepFace &face : sweep.faces) {
      for (const int i : face.verts.index_range()) {
        immVertex3fv(pos, sweep.positions[face.verts[i]]);
        immVertex3fv(pos, sweep.positions[face.verts[(i + 1) % face.verts.size()]]);
      }
    }
    immEnd();
    immUnbindProgram();
    GPU_matrix_pop_projection();
  }

  int64_t point_count = 0;
  for (const int2 line : sweep.lines) {
    point_count += line[0] == line[1];
  }
  if (point_count > 0 && point_count <= INT_MAX) {
    const uint pos = GPU_vertformat_attr_add(
        immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    immBindBuiltinProgram(GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA);
    float3 point_color;
    ui::theme::get_color_3fv(TH_VERTEX, point_color);
    immUniformColor3fv(point_color);
    immUniform1f("size", 5.0f * UI_SCALE_FAC);
    immBegin(GPU_PRIM_POINTS, point_count);
    for (const int2 line : sweep.lines) {
      if (line[0] == line[1]) {
        immVertex3fv(pos, sweep.positions[line[0]]);
      }
    }
    immEnd();
    immUnbindProgram();
  }
}

static void draw_sweep(const bContext *C, ARegion *region, void *user_data)
{
  const ModalData &data = *static_cast<ModalData *>(user_data);
  if (region != data.region || CTX_data_edit_object(C) != data.object ||
      !preview_mesh_is_current(data))
  {
    return;
  }
  const Path &path = data.path;
  const Path &hover = data.hover;
  if (path.verts.is_empty() && hover.verts.is_empty()) {
    return;
  }
  const View3D *v3d = CTX_wm_view3d(C);
  const auto *rv3d = static_cast<const RegionView3D *>(region->regiondata);
  if (v3d == nullptr || rv3d == nullptr) {
    return;
  }
  const GPUDepthTest depth_test = GPU_depth_test_get();
  const bool depth_mask = GPU_depth_mask_get();
  const GPUBlend blend = GPU_blend_get();
  const float line_width = GPU_line_width_get();
  GPU_matrix_push();
  GPU_matrix_mul(data.object->object_to_world().ptr());
  draw_sweep_geometry(data, *v3d, *rv3d);

  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  const auto draw_path = [&](const Path &wire, const float3 &color) {
    if (wire.segments() == 0) {
      return;
    }
    immUniformColor3fv(color);
    immBegin(wire.closed ? GPU_PRIM_LINE_LOOP : GPU_PRIM_LINE_STRIP, wire.verts.size());
    for (const BMVert *vert : wire.verts) {
      immVertex3fv(pos, vert->co);
    }
    immEnd();
  };
  GPU_line_width(2.0f * UI_SCALE_FAC);
  if (data.preview.sweep.positions.is_empty()) {
    draw_path(path, {0.98f, 0.56f, 0.22f});
  }
  GPU_depth_test(GPU_DEPTH_NONE);
  draw_path(hover, {1.0f, 0.83f, 0.4f});
  GPU_line_width(line_width);
  immUnbindProgram();

  const Path &anchor_path = path.verts.is_empty() ? hover : path;
  const uint point = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA);
  immUniformColor3f(1.0f, 0.71f, 0.25f);
  immUniform1f("size", 8.0f * UI_SCALE_FAC);
  immBegin(GPU_PRIM_POINTS, 1);
  immVertex3fv(point, anchor_path.verts[anchor_path.anchor]->co);
  immEnd();
  if (data.hover_anchor >= 0 && data.hover_anchor != path.anchor) {
    immUniformColor3f(1.0f, 0.93f, 0.65f);
    immBegin(GPU_PRIM_POINTS, 1);
    immVertex3fv(point, path.verts[data.hover_anchor]->co);
    immEnd();
  }
  immUnbindProgram();

  GPU_matrix_pop();
  GPU_blend(blend);
  GPU_depth_mask(depth_mask);
  GPU_depth_test(depth_test);
}

static bool sweep_poll(bContext *C)
{
  if (!ED_operator_editmesh(C)) {
    return false;
  }
  return id_cast<Mesh *>(CTX_data_edit_object(C)->data)->solid_storage == nullptr;
}

static wmOperatorStatus sweep_exec(bContext *C, wmOperator *op)
{
  Object &object = *CTX_data_edit_object(C);
  BMesh *bm = BKE_editmesh_from_object(&object)->bm;
  Path path = read_path(bm, op->ptr);
  Vector<BMVert *> excluded_selection;
  if (path.verts.is_empty() && RNA_string_get(op->ptr, "path").empty()) {
    SelectedPath selected = preselected_path(bm);
    path = std::move(selected.path);
    excluded_selection = std::move(selected.excluded);
    choose_anchor(path, selected_profile(bm, excluded_selection));
  }
  else {
    const std::string indices = RNA_string_get(op->ptr, "excluded_selection");
    excluded_selection = read_vertices(bm, indices);
    if (!indices.empty() && excluded_selection.is_empty()) {
      BKE_report(op->reports, RPT_ERROR, "The stored profile selection is no longer valid");
      return OPERATOR_CANCELLED;
    }
  }
  const Profile profile = selected_profile(bm, excluded_selection);
  const Settings settings(op->ptr);
  Sweep result;
  if (const char *error = sweep_geometry(profile, path, settings, result)) {
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }
  write_path(bm, op->ptr, path, excluded_selection);
  return apply_sweep(C, op, object, path, profile, result, settings);
}

static void sweep_stop(bContext *C, wmOperator *op)
{
  std::unique_ptr<ModalData> data(static_cast<ModalData *>(op->customdata));
  op->customdata = nullptr;
  if (!data) {
    return;
  }
  ED_region_draw_cb_exit(data->region_type, data->draw_handle);
  ED_view3d_navigation_free(C, data->navigation);
  if (data->timer != nullptr) {
    WM_event_timer_remove(CTX_wm_manager(C), CTX_wm_window(C), data->timer);
  }
  ED_workspace_status_text(C, nullptr);
  if (CTX_wm_window(C) != nullptr && !data->from_tool) {
    WM_cursor_modal_restore(CTX_wm_window(C));
  }
  if (CTX_wm_area(C) == data->area) {
    ED_area_tag_redraw(data->area);
  }
}

static bToolRef *active_sweep_tool(const bContext *C)
{
  bToolRef *tool = WM_toolsystem_ref_from_context(C);
  return tool != nullptr && tool_id == tool->idname ? tool : nullptr;
}

static void read_tool_settings(bToolRef &tool, wmOperator &op)
{
  PointerRNA props;
  WM_toolsystem_ref_properties_ensure_from_operator(&tool, op.type, &props);
  RNA_enum_set(op.ptr, "output", RNA_enum_get(&props, "output"));
  for (const char *name : option_names) {
    RNA_boolean_set(op.ptr, name, RNA_boolean_get(&props, name));
  }
}

static void save_tool_settings(bToolRef &tool, wmOperator &op)
{
  PointerRNA props;
  WM_toolsystem_ref_properties_ensure_from_operator(&tool, op.type, &props);
  RNA_enum_set(&props, "output", RNA_enum_get(op.ptr, "output"));
  for (const char *name : option_names) {
    RNA_boolean_set(&props, name, RNA_boolean_get(op.ptr, name));
  }
}

static void sweep_status(bContext *C, const ModalData &data)
{
  if (data.path.verts.is_empty()) {
    ED_workspace_status_text(C,
                             data.pick_face ?
                                 IFACE_("Click: Pick Face Boundary  •  B: Pick Edge Chain  •  Esc: Cancel") :
                                 IFACE_("Click: Pick Edge Chain or Face  •  Shift-Click: Pick One Edge  •  B: Pick Face Boundary  •  Esc: Cancel"));
  }
  else {
    ED_workspace_status_text(C, IFACE_("Enter: Apply  •  Click: Set Start or Extend Path  •  Shift-Click: Pick One Edge  •  Ctrl-Click: Replace Path  •  B: Face/Edge Pick  •  M: Output  •  R: Rake  •  F: Fan  •  N: Flip  •  S: Separate  •  D: Delete Path  •  Esc: Cancel"));
  }
}

static void refresh_preview(bContext *C, wmOperator *op, ModalData &data)
{
  const Path &path = data.path;
  if (path.segments() != 0) {
    data.preview = {};
    if (const char *error = sweep_geometry(data.profile, path, Settings(op->ptr), data.preview.sweep))
    {
      data.preview = {};
      ED_workspace_status_text(C, IFACE_(error));
    }
    else {
      tessellate_preview(data.preview);
      sweep_status(C, data);
    }
  }
  else {
    data.preview = {};
    sweep_status(C, data);
  }
  ED_region_tag_redraw(data.region);
}

static int hovered_anchor(const Path &path, const ViewContext &vc, const int mouse_position[2])
{
  int anchor = -1;
  float nearest = math::square(11.0f * UI_SCALE_FAC);
  const float2 mouse(mouse_position[0], mouse_position[1]);
  for (const int i : path.verts.index_range()) {
    float2 screen;
    if (ED_view3d_project_float_object(vc.region, path.verts[i]->co, screen, V3D_PROJ_TEST_CLIP_DEFAULT) ==
        V3D_PROJ_RET_OK)
    {
      const float distance = math::distance_squared(screen, mouse);
      if (distance < nearest) {
        nearest = distance;
        anchor = i;
      }
    }
  }
  return anchor;
}

static void pick_path(bContext *C, wmOperator *op, const wmEvent &event, const bool confirm)
{
  ModalData &data = *static_cast<ModalData *>(op->customdata);
  ViewContext vc = ED_view3d_viewcontext_init(C, CTX_data_ensure_evaluated_depsgraph(C));
  ED_view3d_viewcontext_init_object(&vc, data.object);
  vc.mval[0] = event.xy[0] - data.region->winrct.xmin;
  vc.mval[1] = event.xy[1] - data.region->winrct.ymin;

  data.hover = {};
  data.hover_anchor = -1;
  const bool replace = (event.modifier & KM_CTRL) != 0;
  const bool single_edge = (event.modifier & KM_SHIFT) != 0;
  if (!replace && !single_edge) {
    data.hover_anchor = hovered_anchor(data.path, vc, vc.mval);
    if (data.hover_anchor >= 0) {
      if (confirm) {
        data.path.anchor = data.hover_anchor;
        refresh_preview(C, op, data);
      }
      ED_region_tag_redraw(data.region);
      return;
    }
  }

  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*CTX_data_main(C), CTX_data_scene(C), view_layer);
  Base *base = BKE_view_layer_active_base_get(view_layer);
  if (base == nullptr || base->object != data.object) {
    return;
  }
  const Span<Base *> bases(&base, 1);
  float distance = 12.0f * UI_SCALE_FAC;
  uint base_index = 0;
  bool choosing_path = replace || data.path.verts.is_empty();
  Path candidate;
  const BMEdge *single_extension = nullptr;
  if (!data.pick_face) {
    BMEdge *edge = EDBM_edge_find_nearest_ex(
        &vc, &distance, nullptr, false, false, nullptr, bases, &base_index);
    if (edge != nullptr && !data.profile_edges.contains(edge)) {
      if (!choosing_path) {
        Path extended = data.path;
        if (extend_path(extended, *edge, data.profile_edges, !single_edge)) {
          candidate = std::move(extended);
          if (single_edge) {
            single_extension = edge;
          }
        }
      }
      if (candidate.verts.is_empty() && (choosing_path || single_edge)) {
        choosing_path = true;
        candidate = path_from_edge(*edge, data.profile_edges, !single_edge);
      }
    }
  }
  if ((choosing_path || single_edge) && candidate.verts.is_empty()) {
    BMFace *face = EDBM_face_find_nearest_ex(
        &vc, &distance, nullptr, true, false, false, nullptr, bases, &base_index);
    if (face != nullptr && !data.profile.faces.as_span().contains(face)) {
      choosing_path = true;
      BMIter iter;
      BMVert *vert;
      BM_ITER_ELEM (vert, &iter, face, BM_VERTS_OF_FACE) {
        candidate.verts.append(vert);
      }
      candidate.closed = true;
    }
  }
  if (!candidate.verts.is_empty()) {
    if (choosing_path) {
      choose_anchor(candidate, data.profile);
    }
    if (confirm) {
      data.path = std::move(candidate);
      refresh_preview(C, op, data);
    }
    else if (single_extension != nullptr) {
      data.hover.verts = {single_extension->v1, single_extension->v2};
    }
    else {
      data.hover = std::move(candidate);
    }
  }
  ED_region_tag_redraw(data.region);
}

static wmOperatorStatus sweep_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (!ED_operator_editmesh_region_view3d(C) || event == nullptr) {
    return sweep_exec(C, op);
  }
  Object *object = CTX_data_edit_object(C);
  BMesh *bm = BKE_editmesh_from_object(object)->bm;
  if (bm->totvertsel == 0) {
    BKE_report(op->reports, RPT_WARNING, "Select the profile before starting Extrude Along Path");
    return OPERATOR_CANCELLED;
  }
  auto data = std::make_unique<ModalData>();
  data->object = object;
  data->mesh = bm;
  data->topology_size = topology_size(*bm);
  data->area = CTX_wm_area(C);
  data->region = CTX_wm_region(C);
  data->region_type = data->region->runtime->type;
  if (RNA_boolean_get(op->ptr, "from_tool")) {
    if (bToolRef *tool = active_sweep_tool(C)) {
      data->from_tool = true;
      read_tool_settings(*tool, *op);
    }
  }
  SelectedPath selected = preselected_path(bm);
  data->path = std::move(selected.path);
  data->excluded_selection = std::move(selected.excluded);
  data->profile = selected_profile(bm, data->excluded_selection);
  for (const ProfileEdge &edge : data->profile.edges) {
    data->profile_edges.add_new(edge.edge);
  }
  choose_anchor(data->path, data->profile);
  data->draw_handle = ED_region_draw_cb_activate(
      data->region_type, draw_sweep, data.get(), REGION_DRAW_POST_VIEW);
  data->navigation = ED_view3d_navigation_init(C, nullptr);
  if (data->from_tool) {
    data->timer = WM_event_timer_add(CTX_wm_manager(C), CTX_wm_window(C), TIMER, 0.1);
  }
  else {
    WM_cursor_modal_set(CTX_wm_window(C), WM_CURSOR_CROSS);
  }
  op->customdata = data.release();
  ModalData &state = *static_cast<ModalData *>(op->customdata);
  refresh_preview(C, op, state);
  if (state.path.verts.is_empty() && event->type == LEFTMOUSE &&
      RNA_boolean_get(op->ptr, "pick_on_invoke"))
  {
    pick_path(C, op, *event, true);
  }
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus sweep_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  ModalData &data = *static_cast<ModalData *>(op->customdata);
  bToolRef *tool = data.from_tool ? active_sweep_tool(C) : nullptr;
  if (CTX_data_edit_object(C) != data.object || CTX_wm_area(C) != data.area ||
      CTX_wm_region(C) != data.region || (data.from_tool && tool == nullptr) ||
      !preview_mesh_is_current(data))
  {
    sweep_stop(C, op);
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  if (tool != nullptr) {
    const Settings previous(op->ptr);
    read_tool_settings(*tool, *op);
    if (previous != Settings(op->ptr)) {
      refresh_preview(C, op, data);
    }
  }
  if (event->type == TIMER) {
    return OPERATOR_PASS_THROUGH;
  }
  const bool inside = ED_area_find_region_xy_visual(data.area, RGN_TYPE_ANY, event->xy) ==
                      data.region;
  if (event->val == KM_PRESS && event->type == EVT_ESCKEY) {
    sweep_stop(C, op);
    return OPERATOR_CANCELLED;
  }
  if (!inside) {
    if (event->type == MOUSEMOVE && (!data.hover.verts.is_empty() || data.hover_anchor >= 0)) {
      data.hover = {};
      data.hover_anchor = -1;
      ED_region_tag_redraw(data.region);
    }
    /* Pass through to the tool header and its popovers while the preview is active. */
    return OPERATOR_PASS_THROUGH;
  }
  if (ED_view3d_navigation_do(C, data.navigation, event, nullptr)) {
    return OPERATOR_RUNNING_MODAL;
  }
  if (ELEM(event->type,
           MOUSEMOVE,
           EVT_LEFTSHIFTKEY,
           EVT_RIGHTSHIFTKEY,
           EVT_LEFTCTRLKEY,
           EVT_RIGHTCTRLKEY))
  {
    pick_path(C, op, *event, false);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val != KM_PRESS) {
    return OPERATOR_RUNNING_MODAL;
  }

  if (event->type == RIGHTMOUSE) {
    sweep_stop(C, op);
    return OPERATOR_CANCELLED;
  }
  const char *toggle = nullptr;
  switch (event->type) {
    case LEFTMOUSE:
      pick_path(C, op, *event, true);
      return OPERATOR_RUNNING_MODAL;
    case EVT_RETKEY:
    case EVT_PADENTER: {
      const Settings settings(op->ptr);
      Sweep result;
      if (const char *error = sweep_geometry(data.profile, data.path, settings, result)) {
        BKE_report(op->reports, RPT_WARNING, error);
        return OPERATOR_RUNNING_MODAL;
      }
      Object *object = data.object;
      write_path(BKE_editmesh_from_object(object)->bm, op->ptr, data.path, data.excluded_selection);
      const wmOperatorStatus status = apply_sweep(
          C, op, *object, data.path, data.profile, result, settings);
      sweep_stop(C, op);
      return status;
    }
    case EVT_BKEY:
      data.pick_face = !data.pick_face;
      pick_path(C, op, *event, false);
      sweep_status(C, data);
      return OPERATOR_RUNNING_MODAL;
    case EVT_MKEY:
      RNA_enum_set(op->ptr, "output", (RNA_enum_get(op->ptr, "output") + 1) % 3);
      break;
    case EVT_RKEY:
      toggle = "use_rake";
      break;
    case EVT_FKEY:
      toggle = "use_fan";
      break;
    case EVT_NKEY:
      toggle = "flip_normals";
      break;
    case EVT_SKEY:
      toggle = "separate";
      break;
    case EVT_DKEY:
      toggle = "delete_path";
      break;
    case MIDDLEMOUSE:
    case WHEELUPMOUSE:
    case WHEELDOWNMOUSE:
    case WHEELINMOUSE:
    case WHEELOUTMOUSE:
    case MOUSEPAN:
    case MOUSEZOOM:
    case MOUSESMARTZOOM:
    case NDOF_MOTION:
      return OPERATOR_PASS_THROUGH;
    default:
      return OPERATOR_RUNNING_MODAL;
  }

  if (toggle != nullptr) {
    RNA_boolean_set(op->ptr, toggle, !RNA_boolean_get(op->ptr, toggle));
  }
  if (tool != nullptr) {
    save_tool_settings(*tool, *op);
    ED_area_tag_redraw(data.area);
  }
  refresh_preview(C, op, data);
  return OPERATOR_RUNNING_MODAL;
}

}  // namespace

void MESH_OT_extrude_along_path(wmOperatorType *ot)
{
  static const EnumPropertyItem outputs[] = {
      {Faces, "FACES", 0, "Faces", "Build faces between the sections of the sweep"},
      {Edges, "EDGES", 0, "Edges", "Draw rails from the profile vertices along the path"},
      {Profiles, "PROFILES", 0, "Profiles", "Copy the profile geometry at each path vertex"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Extrude Along Path";
  ot->idname = "MESH_OT_extrude_along_path";
  ot->description = "Sweep the selected profile along an edge chain or face boundary";
  ot->poll = sweep_poll;
  ot->invoke = sweep_invoke;
  ot->exec = sweep_exec;
  ot->modal = sweep_modal;
  ot->cancel = sweep_stop;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_enum(ot->srna, "output", outputs, Faces, "Output", "Geometry created by the sweep");
  RNA_def_boolean(ot->srna, "use_rake", false, "Rake", "Use vertical profile planes on sloped paths");
  RNA_def_boolean(ot->srna, "use_fan", false, "Fan", "Continue the path's turn at the end of the sweep");
  RNA_def_boolean(ot->srna, "flip_normals", false, "Flip Normals", "Reverse the new faces");
  RNA_def_boolean(ot->srna, "separate", false, "Separate", "Put the disconnected sweep in its own object");
  RNA_def_boolean(ot->srna, "delete_path", false, "Delete Path", "Remove loose path edges after applying");
  RNA_def_property_flag(RNA_def_boolean(ot->srna, "pick_on_invoke", false, "", ""), PROP_HIDDEN);
  RNA_def_property_flag(RNA_def_string(ot->srna, "path", nullptr, 0, "", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(RNA_def_int(ot->srna, "anchor", 0, 0, INT_MAX, "", "", 0, INT_MAX),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(RNA_def_boolean(ot->srna, "closed", false, "", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(RNA_def_boolean(ot->srna, "from_tool", false, "", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_property_flag(RNA_def_string(ot->srna, "excluded_selection", nullptr, 0, "", ""),
                        PROP_HIDDEN | PROP_SKIP_SAVE);
}

}  // namespace blender
