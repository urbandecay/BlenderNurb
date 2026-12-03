/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "ED_nurbs.hh"
#include "ED_screen.hh"
#include "ED_solid.hh"
#include "SOL_boolean.hh"
#include "SOL_classify.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_parametric.hh"
#include "SOL_sheet_split.hh"
#include "SOL_boolean_replay.hh"
#include "SOL_unify.hh"
#include "curve_intern.hh"
#include "id_index.hh"
#include "solid_cylinder_boolean.hh"

#include "GEO_mesh_boolean.hh"
#include "GEO_mesh_triangulate.hh"

#include "BKE_attribute_filter.hh"
#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_editmesh.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "BKE_nurbs_boolean.hh"
#include "BKE_nurbs_edit.hh"
#include "BKE_nurbs_legacy_edit.hh"
#include "BKE_nurbs_mesh.hh"
#include "BKE_nurbs_topology.hh"
#include "BKE_report.hh"
#include "BKE_solid_host.hh"

#include "BLI_array.hh"
#include "BLI_index_mask.hh"
#include "BLI_listbase.h"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector.hh"
#include "BLI_offset_indices.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_windowmanager_types.h"

#include "MEM_guardedalloc.h"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_interface.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "bmesh.hh"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <span>
#include <unordered_map>
#include <unordered_set>
#include <variant>
#include <vector>

namespace blender::ed::solid_editor {
namespace {

using solid::Id;
using FaceSet = std::unordered_set<Id>;
using OwnedMesh = bke::solid_host::OwnedMesh;

using TraceClock = std::chrono::steady_clock;

constexpr int section_mode = 4;

bool boolean_trace_enabled()
{
  static const bool enabled = [] {
    const char *value = std::getenv("BLENDER_SOLID_BOOLEAN_TRACE");
    return value && value[0] != '\0' && !(value[0] == '0' && value[1] == '\0');
  }();
  return enabled;
}

double elapsed_milliseconds(const TraceClock::time_point start)
{
  return std::chrono::duration<double, std::milli>(TraceClock::now() - start).count();
}

const char *operation_name(const solid::BooleanOperation operation)
{
  switch (operation) {
    case solid::BooleanOperation::Union:
      return "union";
    case solid::BooleanOperation::Subtract:
      return "subtract";
    case solid::BooleanOperation::Intersect:
      return "intersect";
  }
  return "unknown";
}

void trace_ids(const char *name, const std::span<const Id> ids)
{
  constexpr size_t limit = 32;
  std::fprintf(stderr, ",\"%s\":[", name);
  for (size_t i = 0; i < std::min(ids.size(), limit); ++i) {
    std::fprintf(stderr, "%s%llu", i ? "," : "", static_cast<unsigned long long>(ids[i]));
  }
  std::fprintf(stderr, "],\"%s_truncated\":%s", name, ids.size() > limit ? "true" : "false");
}

void trace_kernel_result(const solid::BooleanResult &result,
                         const solid::BooleanOperation operation,
                         const std::span<const Id> first,
                         const std::span<const Id> second)
{
  if (!boolean_trace_enabled()) {
    return;
  }
  std::fprintf(stderr,
               "{\"kind\":\"solid_boolean_kernel\",\"operation\":\"%s\",\"status\":\"%s\","
               "\"path\":\"%s\",\"first_face_count\":%zu,\"second_face_count\":%zu,"
               "\"result_face_count\":%zu",
               operation_name(operation),
               solid::boolean_status_name(result.status),
               solid::boolean_path_name(result.diagnostics.path),
               result.diagnostics.first_face_count,
               result.diagnostics.second_face_count,
               result.diagnostics.result_face_count);
  std::fprintf(stderr,",\"source_frame_steps\":%zu,\"source_frame_ms\":%.6f",
               result.diagnostics.source_frame_steps,result.diagnostics.source_frame_milliseconds);
  trace_ids("first_face_ids", first);
  trace_ids("second_face_ids", second);
  constexpr size_t timing_limit = 16;
  std::fprintf(stderr, ",\"timings_ms\":[");
  const size_t timing_count = std::min(result.diagnostics.timings.size(), timing_limit);
  for (size_t i = 0; i < timing_count; ++i) {
    const solid::BooleanTiming &timing = result.diagnostics.timings[i];
    std::fprintf(stderr,
                 "%s{\"stage\":\"%s\",\"milliseconds\":%.6f}",
                 i ? "," : "",
                 solid::boolean_stage_name(timing.stage),
                 timing.milliseconds);
  }
  std::fprintf(stderr,
               "],\"timings_truncated\":%s}\n",
               result.diagnostics.timings.size() > timing_limit ? "true" : "false");
}

void trace_operator_result(const char *path,
                           const char *status,
                           const double total_ms,
                           const double publication_ms,
                           const Id active_element,
                           const std::span<const Id> active_ids,
                           const std::span<const Id> cutter_ids,
                           const int mode,
                           const int solver,
                           const bool swap,
                           const bool invert,
                           const bool keep,
                           const bool intersect_each,
                           const bool merge,
                           const bool limited_dissolve,
                           const bool dissolve_per_iteration)
{
  if (!boolean_trace_enabled()) {
    return;
  }
  std::fprintf(stderr,
               "{\"kind\":\"solid_boolean_operator\",\"path\":\"%s\",\"status\":\"%s\","
               "\"operation_mode\":%d,\"solver\":%d,\"active_element_id\":%llu,"
               "\"swap_subtract\":%s,\"invert_cutter\":%s,\"keep_cutter\":%s,"
               "\"intersect_with_cutter\":%s,\"merge_results\":%s,\"limited_dissolve\":%s,"
               "\"dissolve_per_iteration\":%s,\"total_ms\":%.6f,\"publication_ms\":%.6f",
               path,
               status,
               mode,
               solver,
               static_cast<unsigned long long>(active_element),
               swap ? "true" : "false",
               invert ? "true" : "false",
               keep ? "true" : "false",
               intersect_each ? "true" : "false",
               merge ? "true" : "false",
               limited_dissolve ? "true" : "false",
               dissolve_per_iteration ? "true" : "false",
               total_ms,
               publication_ms);
  trace_ids("selected_face_ids", active_ids);
  trace_ids("cutter_face_ids", cutter_ids);
  std::fprintf(stderr, "}\n");
}

/** A separate opt-in capture saves the exact kernel request in native coordinates. Diagnostic
 * I/O never changes the Boolean outcome. Analytic editor-only shortcuts do not use this format. */
void capture_boolean_failure(const solid::Model &source,
                             const std::vector<Id> &first,
                             const std::vector<Id> &second,
                             const solid::BooleanOperation operation)
{
  const char *directory = std::getenv("BLENDER_SOLID_BOOLEAN_CAPTURE_DIR");
  if (!directory || directory[0] == '\0') {
    return;
  }
  static std::atomic<uint64_t> serial{0};
  const uint64_t capture_index = serial.fetch_add(1);
  constexpr uint64_t capture_limit = 16;
  if (capture_index >= capture_limit) {
    if (capture_index == capture_limit) {
      std::fprintf(stderr, "{\"kind\":\"solid_boolean_capture\",\"status\":\"limit_reached\"}\n");
    }
    return;
  }
  try {
    const auto bytes = solid::encode_boolean_replay({source, first, second, operation});
    if (bytes.empty()) {
      std::fprintf(stderr, "{\"kind\":\"solid_boolean_capture\",\"status\":\"unencodable\"}\n");
      return;
    }
    const auto timestamp = std::chrono::system_clock::now().time_since_epoch().count();
    const std::string filename = "solid-boolean-" + std::to_string(timestamp) + "-" +
                                 std::to_string(capture_index) + ".solidbool";
    const std::filesystem::path folder(directory);
    std::filesystem::create_directories(folder);
    std::ofstream file(folder / filename, std::ios::binary);
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.write(reinterpret_cast<const char *>(bytes.data()), std::streamsize(bytes.size()));
    file.close();
    std::fprintf(stderr,
                 "{\"kind\":\"solid_boolean_capture\",\"status\":\"written\","
                 "\"file\":\"%s\",\"bytes\":%zu}\n",
                 filename.c_str(),
                 bytes.size());
  }
  catch (const std::exception &) {
    std::fprintf(stderr, "{\"kind\":\"solid_boolean_capture\",\"status\":\"write_failed\"}\n");
  }
}

OwnedMesh triangulate_nonplanar(OwnedMesh mesh, bool float_tolerance = false);

struct Component {
  std::vector<Id> faces;
  bool reverse_for_boolean = false;
  bool open_sheet = false;
};

std::vector<Component> components_for_faces(const solid::Model &model)
{
  std::unordered_map<Id, std::vector<Id>> edge_faces;
  for (const solid::Face &face : model.faces) {
    for (const solid::Coedge &use : face.outer) {
      edge_faces[use.edge].push_back(face.id);
    }
    for (const auto &hole : face.holes) {
      for (const solid::Coedge &use : hole) {
        edge_faces[use.edge].push_back(face.id);
      }
    }
  }
  std::unordered_map<Id, std::vector<Id>> neighbors;
  for (const auto &[edge_id, uses] : edge_faces) {
    UNUSED_VARS(edge_id);
    if (uses.size() == 2) {
      neighbors[uses[0]].push_back(uses[1]);
      neighbors[uses[1]].push_back(uses[0]);
    }
  }
  std::vector<Component> result;
  FaceSet visited;
  for (const solid::Face &face : model.faces) {
    if (!visited.insert(face.id).second) {
      continue;
    }
    Component component;
    std::vector<Id> stack{face.id};
    while (!stack.empty()) {
      const Id current = stack.back();
      stack.pop_back();
      component.faces.push_back(current);
      for (const Id neighbor : neighbors[current]) {
        if (visited.insert(neighbor).second) {
          stack.push_back(neighbor);
        }
      }
    }
    result.push_back(std::move(component));
  }
  return result;
}

struct SolidComponentSelection {
  std::vector<int> components;
  int active = -1;
};

/** A selected face, edge or vertex identifies the entire connected operand. */
SolidComponentSelection selected_solid_components(const solid::Model &model,
                                                  const solid::Selection &selection,
                                                  std::span<const Component> components)
{
  const FaceSet selected_faces(selection.faces.begin(), selection.faces.end());
  const FaceSet selected_edges(selection.edges.begin(), selection.edges.end());
  const FaceSet selected_vertices(selection.vertices.begin(), selection.vertices.end());
  const solid::IdIndex<solid::Face> faces(model.faces);
  const solid::IdIndex<solid::Edge> edges(model.edges);
  SolidComponentSelection result;
  for (const int i : IndexRange(components.size())) {
    const Component &component = components[i];
    FaceSet component_edges, component_vertices;
    for (const Id face_id : component.faces) {
      const solid::Face &f = *faces.at(face_id);
      auto add_loop = [&](const std::vector<solid::Coedge> &loop) {
        for (const solid::Coedge &use : loop) {
          component_edges.insert(use.edge);
          const solid::Edge *edge = edges.at(use.edge);
          component_vertices.insert(edge->vertices.begin(), edge->vertices.end());
        }
      };
      add_loop(f.outer);
      for (const auto &hole : f.holes)
        add_loop(hole);
    }
    const bool selected = std::any_of(component.faces.begin(),
                                      component.faces.end(),
                                      [&](Id id) { return selected_faces.contains(id); }) ||
                          std::any_of(component_edges.begin(),
                                      component_edges.end(),
                                      [&](Id id) { return selected_edges.contains(id); }) ||
                          std::any_of(component_vertices.begin(),
                                      component_vertices.end(),
                                      [&](Id id) { return selected_vertices.contains(id); });
    if (!selected) {
      continue;
    }
    result.components.push_back(i);
    if (result.active < 0 &&
        (std::ranges::find(component.faces, selection.active) != component.faces.end() ||
         component_edges.contains(selection.active) || component_vertices.contains(selection.active)))
    {
      result.active = i;
    }
  }
  return result;
}

OwnedMesh mesh_from_display(const solid::DisplayMesh &display,
                            const FaceSet &source_faces,
                            std::string *error)
{
  if (display.face_source.size() != display.polygons.size()) {
    if (error) {
      *error = "Solid display samples are missing source-face identities";
    }
    return {};
  }
  std::vector<int> included;
  int corners_num = 0;
  for (const int i : IndexRange(display.polygons.size())) {
    if (source_faces.contains(display.face_source[i]) && display.polygons[i].size() >= 3) {
      included.push_back(i);
      corners_num += display.polygons[i].size();
    }
  }
  if (included.empty()) {
    if (error) {
      *error = "The selected Solid body has no display faces";
    }
    return {};
  }

  std::vector<int> vertex_map(display.positions.size(), -1), source_vertices;
  for (const int polygon_index : included) {
    for (const int vertex : display.polygons[polygon_index]) {
      if (vertex < 0 || vertex >= int(display.positions.size())) {
        if (error) {
          *error = "Solid display mesh has an invalid vertex index";
        }
        return {};
      }
      if (vertex_map[vertex] == -1) {
        vertex_map[vertex] = source_vertices.size();
        source_vertices.push_back(vertex);
      }
    }
  }

  OwnedMesh mesh(BKE_mesh_new_nomain(source_vertices.size(), 0, included.size(), corners_num));
  MutableSpan<float3> positions = mesh->vert_positions_for_write();
  for (const int i : IndexRange(source_vertices.size())) {
    const solid::Vec3 p = display.positions[source_vertices[i]];
    positions[i] = float3(float(p.x), float(p.y), float(p.z));
  }
  MutableSpan<int> face_offsets = mesh->face_offsets_for_write();
  MutableSpan<int> corner_verts = mesh->corner_verts_for_write();
  int corner = 0;
  for (const int face_index : IndexRange(included.size())) {
    face_offsets[face_index] = corner;
    for (const int vertex : display.polygons[included[face_index]]) {
      corner_verts[corner++] = vertex_map[vertex];
    }
  }
  face_offsets.last() = corner;
  bke::mesh_calc_edges(*mesh, false, false);

  /* Keep planar polygons intact; curved display patches may need planar triangles. */
  return triangulate_nonplanar(std::move(mesh));
}

bool mesh_face_is_planar(const Mesh &mesh, const int face_index, const bool float_tolerance)
{
  const Span<float3> positions = mesh.vert_positions();
  const Span<int> corner_verts = mesh.corner_verts();
  const OffsetIndices<int> faces = mesh.faces();
  const IndexRange loop = faces[face_index];
  if (loop.size() < 3) {
    return false;
  }
  const float3 origin = positions[corner_verts[loop.start()]];
  const solid::Vec3 origin_d{double(origin.x), double(origin.y), double(origin.z)};
  solid::Vec3 normal{};
  double scale = 1.0;
  for (const int i : loop.index_range()) {
    const float3 a = positions[corner_verts[loop.start() + i]];
    const float3 b = positions[corner_verts[loop.start() + (i + 1) % loop.size()]];
    const solid::Vec3 a_d{double(a.x), double(a.y), double(a.z)};
    const solid::Vec3 b_d{double(b.x), double(b.y), double(b.z)};
    normal = normal + solid::cross(a_d - origin_d, b_d - origin_d);
    scale = std::max(scale, double(math::distance(a, origin)));
  }
  const double normal_length = solid::length(normal);
  if (!(normal_length > 1e-12)) {
    return false;
  }
  normal = normal / normal_length;
  for (const int i : loop.index_range()) {
    const float3 point = positions[corner_verts[loop.start() + i]];
    const solid::Vec3 point_d{double(point.x), double(point.y), double(point.z)};
    const solid::Vec3 delta = point_d - origin_d;
    const double tolerance =
        (float_tolerance ? 8 * double(std::numeric_limits<float>::epsilon()) :
                           256 * std::numeric_limits<double>::epsilon()) *
        std::max({1.0, double(math::length(origin)), double(math::length(point)), scale});
    if (std::abs(solid::dot(delta, normal)) > tolerance) {
      return false;
    }
  }
  return true;
}

OwnedMesh triangulate_nonplanar(OwnedMesh mesh, const bool float_tolerance)
{
  if (!mesh || mesh->faces_num == 0) {
    return mesh;
  }
  /* Preserve polygonal planar regions. Only split individual faces which cannot be represented
   * by an analytic plane after the solver has rounded their coordinates to float. */
  IndexMaskMemory memory;
  const IndexMask nonplanar = IndexMask::from_predicate(
      mesh->faces().index_range(), memory, [&](const int face) {
        return !mesh_face_is_planar(*mesh, face, float_tolerance);
      });
  const std::optional<Mesh *> triangulated = geometry::mesh_triangulate(
      *mesh,
      nonplanar,
      geometry::TriangulateNGonMode::Beauty,
      geometry::TriangulateQuadMode::Beauty,
      bke::AttributeFilter::default_filter());
  if (triangulated) {
    mesh.reset(*triangulated);
  }
  return mesh;
}

OwnedMesh limited_dissolve(OwnedMesh mesh, std::string *error)
{
  if (!mesh || mesh->faces_num == 0) {
    return mesh;
  }
  const BMAllocTemplate allocsize = BMALLOC_TEMPLATE_FROM_ME(mesh.get());
  BMeshCreateParams create_params{};
  create_params.use_toolflags = true;
  BMesh *bm = BM_mesh_create(&allocsize, &create_params);
  BMeshFromMeshParams from_params{};
  from_params.calc_face_normal = true;
  from_params.calc_vert_normal = true;
  BM_mesh_bm_from_me(bm, mesh.get(), &from_params);
  BM_mesh_elem_hflag_enable_all(bm, BM_VERT | BM_EDGE | BM_FACE, BM_ELEM_SELECT, false);
  /* The dissolve heap compares against -cosf(angle). At 1e-4f that rounds to -1 and even
   * exactly coplanar edges fail its strict comparison. Keep the threshold representable. */
  const bool success = BMO_op_callf(
      bm,
      BMO_FLAG_DEFAULTS,
      "dissolve_limit edges=%he verts=%hv angle_limit=%f use_dissolve_boundaries=%b delimit=%i",
      BM_ELEM_SELECT,
      BM_ELEM_SELECT,
      1e-3f,
      false,
      0);
  if (!success) {
    BM_mesh_free(bm);
    if (error) {
      *error = "Limited dissolve failed on the Boolean result";
    }
    return {};
  }
  BMeshToMeshParams to_params{};
  to_params.calc_object_remap = false;
  Mesh *result = BKE_mesh_from_bmesh_nomain(bm, &to_params, mesh.get());
  BM_mesh_free(bm);
  OwnedMesh dissolved(result);
  return triangulate_nonplanar(std::move(dissolved), true);
}

OwnedMesh run_boolean(const Mesh &target,
                      const Mesh &cutter,
                      const geometry::boolean::Operation operation,
                      const geometry::boolean::Solver solver,
                      const bool dissolve,
                      std::string *error)
{
  geometry::boolean::BooleanOpParameters params;
  params.boolean_mode = operation;
  params.no_self_intersections = true;
  params.no_nested_components = false;
  params.watertight = true;
  geometry::boolean::BooleanError boolean_error;
  const std::array<const Mesh *, 2> meshes = {&target, &cutter};
  const std::array<float4x4, 2> transforms = {float4x4::identity(), float4x4::identity()};
  const std::array<Array<short>, 2> material_remaps = {};
  Mesh *result = geometry::boolean::mesh_boolean(
      meshes, transforms, material_remaps, params, solver, nullptr, &boolean_error);
  if (boolean_error.type != geometry::boolean::BooleanErrorType::NoError) {
    if (error) {
      switch (boolean_error.type) {
        case geometry::boolean::BooleanErrorType::NonManifold:
          *error = "Selected Boolean bodies are not closed manifold solids";
          break;
        case geometry::boolean::BooleanErrorType::ResultTooBig:
          *error = "Boolean result exceeds the selected solver's size limit";
          break;
        case geometry::boolean::BooleanErrorType::SolverNotAvailable:
          *error = "Selected Boolean solver is unavailable in this build";
          break;
        case geometry::boolean::BooleanErrorType::UnknownError:
          *error = "Boolean solver failed to produce a result";
          break;
        case geometry::boolean::BooleanErrorType::NoError:
          break;
      }
    }
    if (result) {
      OwnedMesh cleanup(result);
    }
    return {};
  }
  OwnedMesh output(result);
  if (!output || output->faces_num == 0) {
    return output;
  }
  if (dissolve) {
    output = limited_dissolve(std::move(output), error);
    if (!output) {
      return {};
    }
  }
  return dissolve ? std::move(output) : triangulate_nonplanar(std::move(output));
}

struct EdgeKey {
  int a, b;
  friend bool operator==(const EdgeKey &, const EdgeKey &) = default;
};

struct EdgeKeyHash {
  size_t operator()(const EdgeKey &key) const
  {
    return (uint64_t(uint32_t(key.a)) << 32) | uint32_t(key.b);
  }
};

Id next_id(solid::Model &model)
{
  return model.next_id++;
}

bool append_mesh_result(solid::Model &model,
                        const Mesh &mesh,
                        const solid::Model &source,
                        std::string *error)
{
  /* Mesh solvers round to float. Reconstruct points on the original analytic planes in double
   * precision before creating source polygons; float rounding must not split a flat source face.
   */
  std::vector<solid::Vec3> positions;
  positions.reserve(mesh.verts_num);
  for (const float3 &point : mesh.vert_positions()) {
    const solid::Vec3 original{double(point.x), double(point.y), double(point.z)};
    solid::Vec3 corrected = original;
    std::vector<solid::Vec3> basis;
    for (const solid::Surface &plane : source.surfaces) {
      if (plane.kind != solid::SurfaceKind::Plane) {
        continue;
      }
      solid::Vec3 n = solid::cross(plane.u, plane.v);
      n = n / solid::length(n);
      const double tolerance = 8 * double(std::numeric_limits<float>::epsilon()) *
                               std::max(
                                   {1.0, solid::length(original), solid::length(plane.origin)});
      if (std::abs(solid::dot(original - plane.origin, n)) > tolerance) {
        continue;
      }
      solid::Vec3 direction = n;
      for (const solid::Vec3 &axis : basis) {
        direction = direction - axis * solid::dot(n, axis);
      }
      const double size = solid::length(direction);
      if (size < 1e-8) {
        continue;
      }
      direction = direction / size;
      corrected = corrected +
                  direction * (solid::dot(plane.origin - corrected, n) / solid::dot(direction, n));
      basis.push_back(direction);
      if (basis.size() == 3) {
        break;
      }
    }
    positions.push_back(corrected);
  }
  const Span<int> corner_verts = mesh.corner_verts();
  const OffsetIndices<int> faces = mesh.faces();
  std::vector<Id> vertex_ids(positions.size(), 0);
  std::unordered_map<EdgeKey, Id, EdgeKeyHash> edge_ids;
  for (const int face_index : faces.index_range()) {
    const IndexRange loop = faces[face_index];
    if (loop.size() < 3) {
      continue;
    }
    std::vector<int> ring(loop.size());
    for (const int i : loop.index_range()) {
      ring[i] = corner_verts[loop.start() + i];
      if (ring[i] < 0 || ring[i] >= int(positions.size())) {
        if (error) {
          *error = "Boolean solver returned an invalid face vertex";
        }
        return false;
      }
    }
    const solid::Vec3 p0 = positions[ring[0]];
    const solid::Vec3 origin{double(p0.x), double(p0.y), double(p0.z)};
    solid::Vec3 normal{};
    for (int i = 0; i < int(ring.size()); ++i) {
      const solid::Vec3 a = positions[ring[i]], b = positions[ring[(i + 1) % ring.size()]];
      const solid::Vec3 a_d{double(a.x), double(a.y), double(a.z)};
      const solid::Vec3 b_d{double(b.x), double(b.y), double(b.z)};
      normal = normal + solid::cross(a_d - origin, b_d - origin);
    }
    const double normal_size = solid::length(normal);
    if (!(normal_size > 1e-12)) {
      if (error) {
        *error = "Boolean result contains a degenerate face";
      }
      return false;
    }
    normal = normal / normal_size;
    solid::Vec3 u{};
    for (int i = 1; i < int(ring.size()); ++i) {
      const solid::Vec3 p = positions[ring[i]];
      u = solid::Vec3{double(p.x), double(p.y), double(p.z)} - origin;
      if (solid::length(u) > 1e-12) {
        break;
      }
    }
    if (!(solid::length(u) > 1e-12)) {
      if (error) {
        *error = "Boolean result contains a zero-length face boundary";
      }
      return false;
    }
    solid::Surface surface;
    surface.id = next_id(model);
    surface.kind = solid::SurfaceKind::Plane;
    surface.origin = origin;
    surface.u = u;
    surface.v = solid::cross(normal, u);
    model.surfaces.push_back(surface);

    solid::Face face;
    face.id = next_id(model);
    face.surface = surface.id;
    for (int i = 0; i < int(ring.size()); ++i) {
      const int a = ring[i], b = ring[(i + 1) % ring.size()];
      for (const int index : {a, b}) {
        if (vertex_ids[index] == 0) {
          vertex_ids[index] = next_id(model);
          const solid::Vec3 p = positions[index];
          model.vertices.push_back({vertex_ids[index], {p.x, p.y, p.z}});
        }
      }
      const EdgeKey key{std::min(a, b), std::max(a, b)};
      auto edge_it = edge_ids.find(key);
      if (edge_it == edge_ids.end()) {
        const solid::Vec3 a_pos = positions[key.a], b_pos = positions[key.b];
        solid::Curve curve;
        curve.id = next_id(model);
        curve.kind = solid::CurveKind::Line;
        curve.origin = {double(a_pos.x), double(a_pos.y), double(a_pos.z)};
        curve.u = {double(b_pos.x) - double(a_pos.x),
                   double(b_pos.y) - double(a_pos.y),
                   double(b_pos.z) - double(a_pos.z)};
        model.curves.push_back(curve);
        const Id edge_id = next_id(model);
        model.edges.push_back({edge_id, curve.id, {vertex_ids[key.a], vertex_ids[key.b]}, 0, 1});
        edge_it = edge_ids.emplace(key, edge_id).first;
      }
      face.outer.push_back({edge_it->second, a > b});
    }
    model.faces.push_back(std::move(face));
  }
  return true;
}

bool append_source_components(solid::Model &destination,
                              const solid::Model &source,
                              const FaceSet &face_ids,
                              const FaceSet &consumed_faces,
                              FaceOrigins *destination_origins = nullptr,
                              const FaceOrigins *source_origins = nullptr)
{
  FaceSet used_edges, used_vertices, used_curves, used_surfaces;
  FaceSet consumed_edges, consumed_vertices, consumed_curves, consumed_surfaces;
  for (const solid::Face &face : source.faces) {
    auto add_loop = [&](const std::vector<solid::Coedge> &loop) {
      for (const solid::Coedge &use : loop) {
        (consumed_faces.contains(face.id) ? consumed_edges : used_edges).insert(use.edge);
      }
    };
    add_loop(face.outer);
    for (const auto &hole : face.holes) {
      add_loop(hole);
    }
    (consumed_faces.contains(face.id) ? consumed_surfaces : used_surfaces).insert(face.surface);
  }
  for (const solid::Edge &edge : source.edges) {
    if (consumed_edges.contains(edge.id)) {
      consumed_vertices.insert(edge.vertices.begin(), edge.vertices.end());
      consumed_curves.insert(edge.curve);
    }
    else {
      used_edges.insert(edge.id);
      used_vertices.insert(edge.vertices.begin(), edge.vertices.end());
      used_curves.insert(edge.curve);
    }
  }
  for (const solid::Surface &surface : source.surfaces) {
    if (consumed_surfaces.contains(surface.id)) {
      if (surface.curve) {
        consumed_curves.insert(surface.curve);
      }
      if (surface.other_curve) {
        consumed_curves.insert(surface.other_curve);
      }
    }
    else {
      used_surfaces.insert(surface.id);
      if (surface.curve) {
        used_curves.insert(surface.curve);
      }
      if (surface.other_curve) {
        used_curves.insert(surface.other_curve);
      }
    }
  }
  for (const solid::Vertex &vertex : source.vertices) {
    if (!consumed_vertices.contains(vertex.id)) {
      used_vertices.insert(vertex.id);
    }
  }
  for (const solid::Curve &curve : source.curves) {
    if (!consumed_curves.contains(curve.id)) {
      used_curves.insert(curve.id);
    }
  }

  std::unordered_map<Id, Id> remap;
  for (const solid::Vertex &vertex : source.vertices) {
    if (used_vertices.contains(vertex.id)) {
      const Id id = next_id(destination);
      remap[vertex.id] = id;
      destination.vertices.push_back({id, vertex.position});
    }
  }
  for (const solid::Curve &curve : source.curves) {
    if (used_curves.contains(curve.id)) {
      const Id id = next_id(destination);
      remap[curve.id] = id;
      solid::Curve copy = curve;
      copy.id = id;
      destination.curves.push_back(copy);
    }
  }
  for (const solid::Surface &surface : source.surfaces) {
    if (!used_surfaces.contains(surface.id)) {
      continue;
    }
    const Id id = next_id(destination);
    remap[surface.id] = id;
    solid::Surface copy = surface;
    copy.id = id;
    if (copy.curve) {
      copy.curve = remap.at(copy.curve);
    }
    if (copy.other_curve) {
      copy.other_curve = remap.at(copy.other_curve);
    }
    destination.surfaces.push_back(copy);
  }
  for (const solid::Edge &edge : source.edges) {
    if (used_edges.contains(edge.id)) {
      const Id id = next_id(destination);
      remap[edge.id] = id;
      solid::Edge copy = edge;
      copy.id = id;
      copy.curve = remap.at(copy.curve);
      copy.vertices = {remap.at(copy.vertices[0]), remap.at(copy.vertices[1])};
      destination.edges.push_back(copy);
    }
  }
  for (const solid::Face &face : source.faces) {
    if (face_ids.contains(face.id)) {
      remap[face.id] = next_id(destination);
    }
  }
  for (const solid::Face &face : source.faces) {
    if (!face_ids.contains(face.id)) {
      continue;
    }
    solid::Face copy = face;
    copy.id = remap.at(face.id);
    if (destination_origins) {
      if (!source_origins) {
        destination_origins->emplace(copy.id, face.id);
      }
      else if (const auto origin = source_origins->find(face.id); origin != source_origins->end()) {
        destination_origins->emplace(copy.id, origin->second);
      }
    }
    copy.surface = remap.at(copy.surface);
    copy.group = face.group && remap.contains(face.group) ? remap.at(face.group) : 0;
    auto remap_loop = [&](std::vector<solid::Coedge> &loop) {
      for (solid::Coedge &use : loop) {
        use.edge = remap.at(use.edge);
      }
    };
    remap_loop(copy.outer);
    for (auto &hole : copy.holes) {
      remap_loop(hole);
    }
    destination.faces.push_back(std::move(copy));
  }
  return true;
}

bool validate_result(const solid::Model &model,
                     const FaceSet &boolean_faces,
                     std::string *error,
                     bool native = false)
{
  const auto validate_body = native ? solid::validate_source_body : solid::validate_body;
  std::optional<solid::detail::ScopedSourceValidation> verified;
  if (native) {
    verified.emplace(model, error);
  }
  if (native ? !verified->valid() : !solid::validate(model, error)) {
    return false;
  }
  for (const Component &component : components_for_faces(model)) {
    const bool is_boolean_result = std::any_of(
        component.faces.begin(), component.faces.end(), [&](const Id id) {
          return boolean_faces.contains(id);
        });
    if (is_boolean_result && !component.faces.empty() &&
        !validate_body(model, component.faces.front(), error))
    {
      return false;
    }
  }
  return true;
}

std::pair<long double, long double> boolean_overlap_score(
    const solid::SurfaceBounds &accumulated, const std::optional<solid::SurfaceBounds> &candidate)
{
  if (!candidate) {
    return {-1, -INFINITY};
  }
  long double overlap = 1, distance = 0;
  for (int axis = 0; axis < 3; ++axis) {
    const long double lower = std::max<long double>(candidate->min[axis], accumulated.min[axis]);
    const long double upper = std::min<long double>(candidate->max[axis], accumulated.max[axis]);
    overlap *= std::max(0.L, upper - lower);
    const long double gap = std::max({0.L,
                                     (long double)candidate->min[axis] - accumulated.max[axis],
                                     (long double)accumulated.min[axis] - candidate->max[axis]});
    distance += gap * gap;
  }
  return {overlap, -distance};
}

void extend_boolean_bounds(solid::SurfaceBounds &bounds, const solid::SurfaceBounds &other)
{
  for (int axis = 0; axis < 3; ++axis) {
    bounds.min[axis] = std::min(bounds.min[axis], other.min[axis]);
    bounds.max[axis] = std::max(bounds.max[axis], other.max[axis]);
  }
}

std::optional<solid::EditResult> native_boolean(const solid::Model &model,
                                                const std::vector<Component> &components,
                                                const std::vector<int> &selected,
                                                const int cutter_index,
                                                const solid::Selection &source_selection,
                                                wmOperator *op,
                                                std::string *error,
                                                const bool preserve_source_faces,
                                                FaceOrigins &face_origins,
                                                const solid::BooleanBackend backend,
                                                bool &r_used_smlib)
{
  // Recover the complete common frame BEFORE extracting or remapping bodies.
  // The whole fold, cutter preservation and unselected geometry stay together.
  if (const auto frame = solid::recover_affine_source(model)) {
    auto local = native_boolean(
        frame->model, components, selected, cutter_index, source_selection, op, error,
        preserve_source_faces, face_origins, backend, r_used_smlib);
    if (!local) return {};
    auto mapped = solid::apply_affine_source(local->model,frame->transforms,error);
    if (!mapped) return {};
    local->model = std::move(*mapped);
    if (boolean_trace_enabled())
      std::fprintf(stderr,"{\"kind\":\"solid_boolean_source_frame\",\"steps\":%zu}\n",
                   frame->transforms.size());
    return local;
  }
  using Operation = solid::BooleanOperation;
  struct Operand {
    solid::Model model;
    FaceOrigins origins;
  };
  const bool dissolve = !preserve_source_faces && RNA_boolean_get(op->ptr, "limited_dissolve");
  const bool dissolve_each = dissolve && RNA_boolean_get(op->ptr, "dissolve_per_iteration");
  const auto dissolve_planar_seams = [](Operand &operand) {
    if (operand.model.faces.empty()) {
      return;
    }
    std::map<Id, Id> merged_sources;
    auto simplified = solid::boolean_unify_coplanar_faces(operand.model, nullptr, &merged_sources);
    if (!simplified || merged_sources.empty()) {
      return;
    }
    FaceOrigins origins;
    for (const solid::Face &face : simplified->faces) {
      const auto merged = merged_sources.find(face.id);
      const Id previous = merged == merged_sources.end() ? face.id : merged->second;
      if (const auto origin = operand.origins.find(previous); origin != operand.origins.end()) {
        origins.emplace(face.id, origin->second);
      }
    }
    operand.model = std::move(*simplified);
    operand.origins = std::move(origins);
  };
  auto face_ids = [](const solid::Model &m) {
    FaceSet result;
    for (const solid::Face &face : m.faces)
      result.insert(face.id);
    return result;
  };
  auto body = [&](int index) {
    Operand result;
    FaceSet keep(components[index].faces.begin(), components[index].faces.end()), discard;
    for (const solid::Face &face : model.faces)
      if (!keep.contains(face.id))
        discard.insert(face.id);
    append_source_components(result.model, model, keep, discard, &result.origins);
    if (components[index].reverse_for_boolean) {
      for (solid::Face &face : result.model.faces) {
        face.orientation = -face.orientation;
      }
    }
    return result;
  };
  auto apply = [&](const Operand &a,
                   const Operand &b,
                   Operation operation,
                   std::optional<solid::BooleanReplay> *first_failure = nullptr,
                   Operand *split_inside = nullptr)
      -> std::optional<Operand> {
    solid::Model combined;
    FaceOrigins combined_origins;
    append_source_components(combined, a.model, face_ids(a.model), {}, &combined_origins, &a.origins);
    std::vector<Id> a_faces, b_faces;
    for (const solid::Face &face : combined.faces)
      a_faces.push_back(face.id);
    const size_t first = combined.faces.size();
    append_source_components(combined, b.model, face_ids(b.model), {}, &combined_origins, &b.origins);
    for (size_t i = first; i < combined.faces.size(); ++i)
      b_faces.push_back(combined.faces[i].id);
    const auto solve = [&](Operation kind) {
      return solid::boolean_bodies_result(
          combined, a_faces, b_faces, kind, preserve_source_faces, backend);
    };
    const auto finish = [&](Operation kind,
                            solid::BooleanResult solved) -> std::optional<Operand> {
      if (!solved.succeeded() && solved.diagnostics.path == solid::BooleanPath::AnalyticRegions) {
        solid::Model repaired;
        if (bke::nurbs::rechart_legacy_solid_round_corners(combined, repaired)) {
          auto retry = solid::boolean_bodies_result(
              repaired, a_faces, b_faces, kind, preserve_source_faces, backend);
          if (retry.succeeded()) {
            solved = std::move(retry);
          }
        }
      }
      r_used_smlib |= solved.diagnostics.path == solid::BooleanPath::SMLib;
      trace_kernel_result(solved, kind, a_faces, b_faces);
      if (!solved.succeeded()) {
        if (!first_failure) {
          capture_boolean_failure(combined, a_faces, b_faces, kind);
        }
        else if (!*first_failure) {
          const char *directory = std::getenv("BLENDER_SOLID_BOOLEAN_CAPTURE_DIR");
          if (directory && directory[0] != '\0') {
            first_failure->emplace(solid::BooleanReplay{
                std::move(combined), std::move(a_faces), std::move(b_faces), kind});
          }
        }
        if (error) {
          *error = solved.message.empty() ? "Native Solid Boolean failed" : solved.message;
        }
        return {};
      }
      Operand result{std::move(*solved.model), {}};
      for (const solid::BooleanFaceSource &entry : solved.face_sources) {
        if (const auto origin = combined_origins.find(entry.source); origin != combined_origins.end())
        {
          result.origins.emplace(entry.face, origin->second);
        }
      }
      if (dissolve_each) {
        dissolve_planar_seams(result);
      }
      return result;
    };
    if (!split_inside) {
      return finish(operation, solve(operation));
    }
    // The two Split pieces use the same cut graph and material classification.
    auto [outside, inside] = solid::split_closed_bodies_results(
        combined, a_faces, b_faces, preserve_source_faces, backend);
    // Retain each piece's ordinary recovery path if the shared solve fails.
    auto result = finish(Operation::Subtract,
                         outside.succeeded() ? std::move(outside) : solve(Operation::Subtract));
    if (!result) {
      return {};
    }
    auto inner = finish(Operation::Intersect,
                        inside.succeeded() ? std::move(inside) : solve(Operation::Intersect));
    if (!inner) {
      return {};
    }
    *split_inside = std::move(*inner);
    return result;
  };
  const int mode = RNA_enum_get(op->ptr, "operation_mode");
  if (mode == section_mode) {
    const int first = selected[0] == cutter_index ? selected[1] : selected[0];
    bool accelerated = false;
    const auto wire = solid::section_surface_components(
        model, components[first].faces, components[cutter_index].faces, error, backend, accelerated);
    r_used_smlib |= accelerated;
    if (!wire) {
      return {};
    }
    solid::EditResult result;
    result.model = model;
    result.selection.mode = 2;
    if (!append_source_components(result.model, *wire, {}, {}) ||
        !solid::validate_source(result.model, error))
    {
      return {};
    }
    for (size_t i = model.edges.size(); i < result.model.edges.size(); ++i) {
      result.selection.edges.push_back(result.model.edges[i].id);
    }
    result.selection.active = result.selection.edges.front();
    for (const solid::Face &face : model.faces) {
      face_origins.emplace(face.id, face.id);
    }
    return result;
  }
  const bool swap = RNA_boolean_get(op->ptr, "swap_subtract");
  const bool intersect_each = RNA_boolean_get(op->ptr, "intersect_with_cutter");
  const bool keep = RNA_boolean_get(op->ptr, "keep_cutter") && mode != 0 && !(mode == 1 && swap) &&
                    !(mode == 2 && !intersect_each);
  std::vector<Operand> outputs;
  const int sheet_target = selected[0] == cutter_index ? selected[1] : selected[0];
  const bool open_target = mode == 3 && components[sheet_target].open_sheet;
  if (mode == 3 && (open_target || components[cutter_index].open_sheet)) {
    const Component &target = components[sheet_target];
    const auto &cutter_faces = components[cutter_index].faces;
    auto pieces = open_target ? solid::split_open_sheet(model, target.faces, cutter_faces, error) :
                               solid::split_body_with_sheet(
                                   model, target.faces, cutter_faces,
                                   target.reverse_for_boolean ? std::optional(-1) : std::nullopt,
                                   error);
    if (!pieces) {
      return {};
    }
    for (solid::SheetSplitPiece &piece : *pieces) {
      Operand &output = outputs.emplace_back(Operand{std::move(piece.model), {}});
      for (const solid::BooleanFaceSource &entry : piece.face_sources) {
        output.origins.emplace(entry.face, entry.source);
      }
    }
  }
  else if (mode == 0 || (mode == 1 && swap) || (mode == 2 && !intersect_each)) {
    const Operand cutter = body(cutter_index);
    const Operation operation = mode == 0 ? Operation::Union :
                                mode == 2 || RNA_boolean_get(op->ptr, "invert_cutter") ?
                                            Operation::Intersect :
                                            Operation::Subtract;
    std::vector<int> pending;
    for (int index : selected) if (index != cutter_index) pending.push_back(index);
    auto bounds = [](const solid::Model &m) -> std::optional<solid::SurfaceBounds> {
      solid::SurfaceBounds box{{INFINITY,INFINITY,INFINITY},{-INFINITY,-INFINITY,-INFINITY}};
      for (const auto &e : m.edges) {
        const auto b = solid::bound_curve(*solid::curve(m,e.curve),e.start,e.end);
        if (!b) return {};
        for (int axis = 0; axis < 3; ++axis) {
          box.min[axis] = std::min(box.min[axis],b->min[axis]);
          box.max[axis] = std::max(box.max[axis],b->max[axis]);
        }
      }
      return m.edges.empty() ? std::nullopt : std::optional(box);
    };
    std::unordered_map<int,std::optional<solid::SurfaceBounds>> candidates;
    const bool retry = operation == Operation::Union && pending.size() > 1;
    if (retry) {
      for (int index : pending) {
        candidates.emplace(index, bounds(body(index).model));
      }
    }
    std::optional<solid::BooleanReplay> first_failure;
    const auto fold = [&](Operand result, std::vector<int> remaining) -> std::optional<Operand> {
      auto accumulated_bounds = retry && remaining.size() > 1 ? bounds(result.model) :
                                                               std::nullopt;
      while (!remaining.empty()) {
        size_t chosen = 0;
        if (accumulated_bounds && remaining.size() > 1) {
          const auto score = [&](int index) {
            return boolean_overlap_score(*accumulated_bounds, candidates.at(index));
          };
          for (size_t i = 1; i < remaining.size(); ++i) {
            if (score(remaining[i]) > score(remaining[chosen])) chosen = i;
          }
        }
        const int index = remaining[chosen];
        remaining.erase(remaining.begin() + chosen);
        auto next = apply(result, body(index), operation, retry ? &first_failure : nullptr);
        if (!next) return {};
        result = std::move(*next);
        // Bounds choose the order. Each operand still enters the full solver.
        if (accumulated_bounds && remaining.size() > 1) {
          const auto &b = candidates.at(index);
          if (!b) accumulated_bounds.reset();
          else extend_boolean_bounds(*accumulated_bounds, *b);
        }
      }
      return result;
    };
    auto result = fold(cutter, pending);
    if (!result && retry) {
      const std::string original_error = error ? *error : std::string();
      const int anchor = pending.front();
      pending.erase(pending.begin());
      // Union is associative. Make one alternate attempt from the original
      // operands, joining the active body last. Publish only a complete fold.
      result = fold(body(anchor), std::move(pending));
      if (result) {
        result = apply(*result, cutter, operation, &first_failure);
      }
      if (!result) {
        if (error) *error = original_error;
        if (first_failure) {
          capture_boolean_failure(first_failure->source,
                                  first_failure->first,
                                  first_failure->second,
                                  first_failure->operation);
        }
      }
      else if (error) {
        error->clear();
      }
    }
    if (!result) return {};
    outputs.push_back(std::move(*result));
  }
  else {
    const Operand cutter = body(cutter_index);
    for (const int index : selected) {
      if (index == cutter_index)
        continue;
      const Operand target = body(index);
      const Operation operation = mode == 2 || (mode == 1 &&
                                                RNA_boolean_get(op->ptr, "invert_cutter")) ?
                                      Operation::Intersect :
                                      Operation::Subtract;
      Operand inside;
      auto result = apply(target, cutter, operation, nullptr, mode == 3 ? &inside : nullptr);
      if (!result)
        return {};
      outputs.push_back(std::move(*result));
      if (mode == 3) {
        outputs.push_back(std::move(inside));
      }
    }
    if (mode != 3 && RNA_boolean_get(op->ptr, "merge_results") && outputs.size() > 1) {
      Operand merged = std::move(outputs.front());
      for (size_t i = 1; i < outputs.size(); ++i) {
        auto result = apply(merged, outputs[i], Operation::Union);
        if (!result)
          return {};
        merged = std::move(*result);
      }
      outputs.clear();
      outputs.push_back(std::move(merged));
    }
  }
  FaceSet preserve, discard;
  for (int index = 0; index < int(components.size()); ++index) {
    const bool consumed = std::find(selected.begin(), selected.end(), index) != selected.end();
    for (const Id id : components[index].faces)
      (consumed && !(keep && index == cutter_index) ? discard : preserve).insert(id);
  }
  solid::EditResult result;
  if (!append_source_components(result.model, model, preserve, discard, &face_origins))
    return {};
  const size_t first_vertex = result.model.vertices.size(), first_edge = result.model.edges.size(),
               first_face = result.model.faces.size();
  for (Operand &output : outputs) {
    if (dissolve && !dissolve_each) {
      dissolve_planar_seams(output);
    }
    if (!append_source_components(
            result.model, output.model, face_ids(output.model), {}, &face_origins, &output.origins))
    {
      return {};
    }
  }
  FaceSet generated;
  for (size_t i = first_face; i < result.model.faces.size(); ++i)
    generated.insert(result.model.faces[i].id);
  if (open_target) {
    const std::vector<Id> piece_faces(generated.begin(), generated.end());
    const auto assembled = solid::assemble_native_faces(result.model, piece_faces, false, error);
    if (!assembled || assembled->shells.size() != outputs.size()) {
      if (assembled && error) {
        *error = "Sheet Split could not retain all independent native pieces";
      }
      return {};
    }
  }
  else if (!validate_result(result.model, generated, error, true)) {
    return {};
  }
  result.selection.mode = source_selection.mode;
  for (size_t i = first_vertex; i < result.model.vertices.size(); ++i)
    result.selection.vertices.push_back(result.model.vertices[i].id);
  for (size_t i = first_edge; i < result.model.edges.size(); ++i)
    result.selection.edges.push_back(result.model.edges[i].id);
  for (size_t i = first_face; i < result.model.faces.size(); ++i)
    result.selection.faces.push_back(result.model.faces[i].id);
  const auto &active = result.selection.mode == 4 ? result.selection.faces :
                       result.selection.mode == 2 ? result.selection.edges :
                                                    result.selection.vertices;
  if (!active.empty())
    result.selection.active = active.front();
  return result;
}

geometry::boolean::Solver solver_from_rna(const int value)
{
  switch (value) {
    case 0:
      return geometry::boolean::Solver::Float;
    case 1:
      return geometry::boolean::Solver::MeshArr;
    case 2:
      return geometry::boolean::Solver::Manifold;
  }
  return geometry::boolean::Solver::MeshArr;
}

}  // namespace

static std::optional<Vector<bke::nurbs::LinkedComponents, 2>> selected_nurbs_boolean_components(
    const bke::nurbs::ReadSnapshot &source,
    const bke::nurbs::TopologyIndex &topology,
    std::string &error)
{
  using namespace bke::nurbs;
  const auto &selection = source.selection();
  Set<int64_t> edges = selection.edges;
  for (const int64_t vertex : selection.vertices) {
    edges.add_multiple(topology.edges_for_vertex(vertex));
  }
  Set<int64_t> faces = selection.faces;
  for (const int64_t edge : edges) {
    for (const EdgeUseReference &use : topology.uses_for_edge(edge)) {
      faces.add(use.face_id);
    }
  }
  Vector<LinkedComponents, 2> bodies;
  Set<int64_t> visited;
  for (const auto &face : source.geometry().faces) {
    if (visited.contains(face.id) || !faces.contains(face.id)) {
      continue;
    }
    auto body = find_linked_components(
        source.geometry(), {{}, {}, Span(&face.id, 1)}, LinkedConnectivity::FaceBoundaries, &error);
    if (!body) {
      return {};
    }
    visited.add_multiple(body->faces);
    bodies.append(std::move(*body));
    if (bodies.size() > 32) {
      error = "Too many native shells to verify cavity ownership";
      return {};
    }
  }
  return bodies;
}

static bool nurbs_boolean_active_component(const bke::nurbs::LinkedComponents &body,
                                           const bke::nurbs::SelectionState &selection)
{
  using namespace bke::nurbs;
  if (!selection.active) {
    return false;
  }
  const ElementRef active = *selection.active;
  switch (active.domain) {
    case ElementDomain::Vertex:
      return body.vertices.contains(active.id);
    case ElementDomain::Edge:
      return body.edges.contains(active.id);
    case ElementDomain::Face:
      return body.faces.contains(active.id);
  }
  return false;
}

struct NurbsSheetTrim {
  std::unique_ptr<nurbs::TopologyPreview> transaction;
  std::shared_ptr<const bke::nurbs::ObjectEvaluation> preview;
  bke::nurbs::OwnedGeometry split_geometry;
  Set<int64_t> pieces;
  Vector<int64_t> cutter;
  double geometry_error_bound;
};

struct SolidSheetTrim {
  std::unique_ptr<Session> transaction;
  std::vector<solid::SheetSplitPiece> pieces;
  FaceSet target;
  FaceSet cutter;
  std::unordered_map<Id, size_t> preview_faces;
};

using SheetTrimModal = std::variant<NurbsSheetTrim, SolidSheetTrim>;

static std::optional<solid::EditResult> solid_trim_candidate(
    const SolidSheetTrim &trim,
    std::span<const solid::SheetSplitPiece> pieces,
    const bool keep_cutter,
    std::string &error,
    std::unordered_map<Id, size_t> *preview_faces = nullptr)
{
  const solid::Model &original = *trim.transaction->source().model;
  FaceSet consumed = trim.target;
  if (!keep_cutter) {
    consumed.insert(trim.cutter.begin(), trim.cutter.end());
  }
  FaceSet remaining;
  for (const solid::Face &face : original.faces) {
    if (!consumed.contains(face.id)) {
      remaining.insert(face.id);
    }
  }
  solid::EditResult result;
  result.selection.mode = 4;
  if (!append_source_components(result.model, original, remaining, consumed)) {
    error = "Could not retain the original Solid geometry around the trim";
    return {};
  }
  for (const int index : IndexRange(pieces.size())) {
    const solid::Model &piece = pieces[index].model;
    FaceSet faces;
    for (const solid::Face &face : piece.faces) {
      faces.insert(face.id);
    }
    const size_t start = result.model.faces.size();
    if (!append_source_components(result.model, piece, faces, {})) {
      error = "Could not append a native trim piece";
      return {};
    }
    for (size_t i = start; i < result.model.faces.size(); ++i) {
      const Id id = result.model.faces[i].id;
      result.selection.faces.push_back(id);
      if (preview_faces) {
        preview_faces->emplace(id, index);
      }
    }
  }
  if (result.selection.faces.empty()) {
    error = "Trim Sheet could not retain a piece";
    return {};
  }
  result.selection.active = result.selection.faces.front();
  return result;
}

static void sheet_trim_status(bContext *C, wmOperator *op)
{
  ED_workspace_status_text(
      C,
      RNA_boolean_get(op->ptr, "keep_cutter") ?
          IFACE_("Click a piece to keep · K Remove Cutter · Esc Cancel") :
          IFACE_("Click a piece to keep · K Keep Cutter · Esc Cancel"));
}

static void sheet_trim_finish(bContext *C, wmOperator *op, const bool restore)
{
  auto *data = static_cast<SheetTrimModal *>(op->customdata);
  if (!data) {
    return;
  }
  if (restore) {
    std::string error;
    const bool restored = std::visit(
        [&](auto &trim) {
          using State = std::decay_t<decltype(trim)>;
          if constexpr (std::is_same_v<State, SolidSheetTrim>) {
            return trim.transaction->restore(C, &error);
          }
          else {
            return trim.transaction->cancel_preview(C, &error);
          }
        },
        *data);
    if (!restored) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
    }
  }
  ED_workspace_status_text(C, nullptr);
  MEM_delete(data);
  op->customdata = nullptr;
}

static wmOperatorStatus solid_sheet_trim_invoke(bContext *C, wmOperator *op)
{
  const auto fail = [&](const char *message) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  };
  std::string error;
  auto edit = Session::begin(C, &error);
  if (!edit) {
    return fail(error.c_str());
  }
  const auto &source = edit->source();
  const auto frame = solid::recover_affine_source(*source.model);
  const solid::Model &model = frame ? frame->model : *source.model;
  const std::vector<Component> components = components_for_faces(model);
  const auto selected = selected_solid_components(model, source.selection, components);
  if (selected.components.size() != 2) {
    return fail("Select the target sheet and its cutter in the same Solid object");
  }
  const int first = selected.components[0], second = selected.components[1];
  int cutter_index = selected.active;
  if (cutter_index < 0) {
    cutter_index = solid::assemble_native_faces(model, components[second].faces, true) ?
                       second :
                       first;
  }
  const std::vector<Id> &target = components[cutter_index == first ? second : first].faces;
  const std::vector<Id> &cutter = components[cutter_index].faces;
  auto pieces = solid::split_open_sheet(model, target, cutter, &error);
  if (!pieces) {
    return fail(error.c_str());
  }
  if (frame) {
    for (solid::SheetSplitPiece &piece : *pieces) {
      auto mapped = solid::apply_affine_source(piece.model, frame->transforms, &error);
      if (!mapped) {
        return fail(error.c_str());
      }
      piece.model = std::move(*mapped);
    }
  }

  SolidSheetTrim trim{
      std::move(edit),
      std::move(*pieces),
      FaceSet(target.begin(), target.end()),
      FaceSet(cutter.begin(), cutter.end()),
      {}};
  // Hide the cutter in the preview so the user can pick any resulting sheet piece.
  auto preview = solid_trim_candidate(trim, trim.pieces, false, error, &trim.preview_faces);
  if (!preview || !trim.transaction->apply(C, std::move(*preview), &error)) {
    return fail(error.c_str());
  }
  op->customdata = MEM_new<SheetTrimModal>(__func__, std::move(trim));
  sheet_trim_status(C, op);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus solid_sheet_trim_confirm(bContext *C,
                                                 wmOperator *op,
                                                 SolidSheetTrim &trim,
                                                 const int mval[2])
{
  std::string error;
  const auto pick = preview_face_under_cursor(
      C, trim.transaction->object(), [&](Id id) { return trim.preview_faces.contains(id); }, mval,
      error);
  if (!pick) {
    if (!error.empty()) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
    }
    return OPERATOR_RUNNING_MODAL;
  }
  const auto &piece = trim.pieces[trim.preview_faces.at(*pick)];
  auto result = solid_trim_candidate(
      trim, std::span(&piece, 1), RNA_boolean_get(op->ptr, "keep_cutter"), error);
  const bool committed = result && trim.transaction->apply(C, std::move(*result), &error);
  if (!committed) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
  }
  sheet_trim_finish(C, op, !committed);
  return committed ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
}

static wmOperatorStatus sheet_trim_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  using namespace bke::nurbs;
  const auto fail = [&](const char *message) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  };
  if (!CTX_wm_region_view3d(C)) {
    return fail("Trim Sheet requires a 3D View region");
  }
  if (edit_poll(C)) {
    return solid_sheet_trim_invoke(C, op);
  }
  std::string error;
  auto edit = nurbs::TopologyPreview::begin(C, &error);
  if (!edit) {
    return fail(error.c_str());
  }
  const auto &source = edit->source();
  const auto topology = TopologyIndex::build(source.geometry(), &error);
  if (!topology) {
    return fail(error.c_str());
  }
  auto bodies = selected_nurbs_boolean_components(source, *topology, error);
  if (!bodies) {
    return fail(error.c_str());
  }
  if (bodies->size() != 2) {
    return fail("Select the target sheet and its cutter in the same NURBS object");
  }
  if (nurbs_boolean_active_component((*bodies)[0], source.selection())) {
    std::swap((*bodies)[0], (*bodies)[1]);
  }
  const BooleanOperand target{(*bodies)[0].faces, {}}, cutter{(*bodies)[1].faces, {}};
  auto split = split_sheet_components(source.geometry(), target, cutter, true, &error);
  if (!split) {
    return fail(error.c_str());
  }
  // Show the partition without the cutter occluding a region the user can keep.
  auto visible = delete_components(
      *split->geometry, {{}, {}, cutter.faces}, DeleteMode::Faces, &error);
  if (!visible) {
    return fail(error.c_str());
  }
  OwnedGeometry split_geometry = std::move(split->geometry);
  split->geometry = std::move(visible->geometry);
  Set<int64_t> pieces(split->faces.as_span());
  const double geometry_error_bound = split->geometry_error_bound;
  auto snapshot = edit_snapshot_from_topology_result(
      std::move(*split), source.selection(), SelectionMode::Face, &error);
  if (!snapshot) {
    return fail(error.c_str());
  }
  const auto candidate = EditData::create(std::move(*snapshot), &error);
  if (!candidate) {
    return fail(error.c_str());
  }
  auto evaluation = std::make_shared<ObjectEvaluation>();
  evaluation->options = curve_preview_options(*id_cast<Curve *>(edit->object().data));
  evaluation->result = evaluate_mesh(candidate->read_snapshot(), evaluation->options, &error);
  if (!evaluation->result || !edit->update_evaluated_preview(C, evaluation, &error)) {
    return fail(error.c_str());
  }
  auto *data = MEM_new<SheetTrimModal>(__func__,
                                      NurbsSheetTrim{std::move(edit),
                                                     std::move(evaluation),
                                                     std::move(split_geometry),
                                                     std::move(pieces),
                                                     std::move((*bodies)[1].faces),
                                                     geometry_error_bound});
  op->customdata = data;
  sheet_trim_status(C, op);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus sheet_trim_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  using namespace bke::nurbs;
  auto &state = *static_cast<SheetTrimModal *>(op->customdata);
  if (event->val == KM_PRESS && ELEM(event->type, EVT_ESCKEY, RIGHTMOUSE)) {
    sheet_trim_finish(C, op, true);
    return OPERATOR_CANCELLED;
  }
  if (event->val == KM_PRESS && event->type == EVT_KKEY) {
    RNA_boolean_set(op->ptr, "keep_cutter", !RNA_boolean_get(op->ptr, "keep_cutter"));
    sheet_trim_status(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val == KM_PRESS && event->type == LEFTMOUSE && CTX_wm_region_view3d(C)) {
    if (auto *trim = std::get_if<SolidSheetTrim>(&state)) {
      return solid_sheet_trim_confirm(C, op, *trim, event->mval);
    }
    auto &data = std::get<NurbsSheetTrim>(state);
    std::string error;
    const auto &preview = *data.preview->result;
    const auto face = nurbs::topology_preview_face_under_cursor(
        C, data.transaction->object(), *preview.preview, data.pieces, event->mval, error);
    if (!face) {
      if (!error.empty()) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
      }
      return OPERATOR_RUNNING_MODAL;
    }
    const auto &geometry = *data.split_geometry;
    auto keep = find_linked_components(
        geometry, {{}, {}, Span(&*face, 1)}, LinkedConnectivity::FaceBoundaries, &error);
    if (!keep || !std::ranges::all_of(keep->faces, [&](const int64_t id) {
          return data.pieces.contains(id);
        }))
    {
      BKE_report(op->reports, RPT_ERROR,
                 error.empty() ? "Could not isolate the picked trim piece" : error.c_str());
      sheet_trim_finish(C, op, true);
      return OPERATOR_CANCELLED;
    }
    const Set<int64_t> kept_faces(keep->faces.as_span());
    Vector<int64_t> discard;
    for (const int64_t id : data.pieces) {
      if (!kept_faces.contains(id)) {
        discard.append(id);
      }
    }
    if (!RNA_boolean_get(op->ptr, "keep_cutter")) {
      discard.extend(data.cutter);
    }
    auto trimmed = delete_components(geometry, {{}, {}, discard}, DeleteMode::Faces, &error);
    if (!trimmed) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      sheet_trim_finish(C, op, true);
      return OPERATOR_CANCELLED;
    }
    TopologyEditResult result;
    result.geometry = std::move(trimmed->geometry);
    result.faces = std::move(keep->faces);
    result.geometry_error_bound = data.geometry_error_bound;
    const bool committed = data.transaction->commit(C, std::move(result), SelectionMode::Face, &error);
    if (!committed) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
    }
    sheet_trim_finish(C, op, !committed);
    return committed ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  if (ELEM(event->type, MIDDLEMOUSE, WHEELUPMOUSE, WHEELDOWNMOUSE, MOUSEMOVE, INBETWEEN_MOUSEMOVE,
           NDOF_MOTION, NDOF_BUTTON_MENU)) {
    return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
  }
  return OPERATOR_RUNNING_MODAL;
}

static bool nurbs_boolean_edit_poll(bContext *C)
{
  if (nurbs::topology_edit_poll(C)) {
    return true;
  }
  const Object *object = CTX_data_edit_object(C);
  if (!object || object->type != OB_SURF) {
    return false;
  }
  const Curve &curve = *id_cast<const Curve *>(object->data);
  return curve.editnurb &&
         bke::nurbs::legacy_regular_surface_source_check(curve.editnurb->nurbs);
}

static wmOperatorStatus solid_boolean_exec(bContext *C, wmOperator *op)
{
  const int requested_mode = RNA_enum_get(op->ptr, "operation_mode");
  if (nurbs_boolean_edit_poll(C)) {
    std::string error;
    const int mode = requested_mode;
    const bool section = mode == section_mode;
    const auto fail = [&](const char *message) {
      BKE_report(op->reports, RPT_ERROR, message);
      return OPERATOR_CANCELLED;
    };
    if (RNA_enum_get(op->ptr, "solver") != 3) {
      return fail("NURBS Boolean requires the Solid solver");
    }
    auto edit = nurbs::TopologyPreview::begin(C, &error, /*allow_regular_surfaces=*/true);
    if (!edit) {
      return fail(error.c_str());
    }
    using namespace bke::nurbs;
    const auto &source = edit->source().geometry();
    const auto &selection = edit->source().selection();
    const auto topology = TopologyIndex::build(source, &error);
    if (!topology) {
      return fail(error.c_str());
    }
    auto selected_bodies = selected_nurbs_boolean_components(edit->source(), *topology, error);
    if (!selected_bodies) {
      return fail(error.c_str());
    }
    auto bodies = std::move(*selected_bodies);
    Vector<std::optional<int>, 2> orientations;
    Set<int64_t> visited;
    for (const LinkedComponents &body : bodies) {
      visited.add_multiple(body.faces);
    }
    const int selected_shells = bodies.size();
    if (section && selected_shells != 2) {
      return fail("Select geometry on two NURBS surface components in the same object");
    }
    const auto is_open = [&](const LinkedComponents &body) {
      return std::ranges::any_of(body.edges, [&](int64_t id) {
        return topology->uses_for_edge(id).size() == 1;
      });
    };
    const auto split_with_open_operand = [&]() {
      return mode == 3 && bodies.size() == 2 && std::ranges::any_of(bodies, is_open);
    };
    const auto target_is_closed = [&]() {
      return !is_open(bodies[nurbs_boolean_active_component(bodies[0], selection) ? 1 : 0]);
    };
    int fixed_roots = selected_shells == 2 ? 2 : 0;
    if (mode == 0 && selected_shells > 2) {
      // Establish the picked bodies before considering hidden shells.
      const auto owners = boolean_cavity_shell_owners(source, bodies, 0, &error);
      if (!owners) {
        return fail(error.c_str());
      }
      Vector<LinkedComponents, 2> ordered;
      for (const int shell : bodies.index_range()) {
        if ((*owners)[shell].index == shell) {
          ordered.append(std::move(bodies[shell]));
        }
      }
      fixed_roots = ordered.size();
      for (const int shell : bodies.index_range()) {
        if ((*owners)[shell].index != shell) {
          ordered.append(std::move(bodies[shell]));
        }
      }
      bodies = std::move(ordered);
    }
    if (!section && (!split_with_open_operand() || target_is_closed()) && fixed_roots &&
        BLI_listbase_count(&source.faces) <= 4096)
    {
      // A cavity wall is usually hidden inside a picked exterior. Search
      // other closed shells in this edit object for verified ownership.
      for (const auto &face : source.faces) {
        if (visited.contains(face.id)) {
          continue;
        }
        auto shell = find_linked_components(
            source, {{}, {}, Span(&face.id, 1)}, LinkedConnectivity::FaceBoundaries, &error);
        if (!shell) {
          return fail(error.c_str());
        }
        visited.add_multiple(shell->faces);
        const bool closed = std::ranges::all_of(shell->edges, [&](int64_t id) {
          return topology->uses_for_edge(id).size() == 2;
        });
        if (closed) {
          bodies.append(std::move(*shell));
          if (bodies.size() > 32) {
            bodies.resize(selected_shells);
            break;
          }
        }
      }
    }
    if (bodies.size() > 2) {
      const auto owners = boolean_cavity_shell_owners(source, bodies, fixed_roots, &error);
      if (!owners) {
        return fail(error.c_str());
      }
      for (const int shell : owners->index_range()) {
        const BooleanShellOwner &group = (*owners)[shell];
        const int owner = group.index;
        if (owner != shell) {
          bodies[owner].faces.extend(bodies[shell].faces);
          bodies[owner].edges.extend(bodies[shell].edges);
          bodies[owner].vertices.extend(bodies[shell].vertices);
        }
        else if (!fixed_roots || shell < fixed_roots) {
          orientations.append(group.orientation);
        }
      }
      for (int shell = bodies.size() - 1; shell >= 0; --shell) {
        if ((*owners)[shell].index != shell || (fixed_roots && shell >= fixed_roots)) {
          bodies.remove(shell);
        }
      }
    }
    else {
      orientations.resize(bodies.size());
    }
    if (bodies.size() < 2 || (mode != 0 && bodies.size() != 2)) {
      return fail(mode == 0 ? "Select geometry on at least two closed NURBS bodies in the same object" :
                              "Select geometry on two closed NURBS bodies in the same object");
    }
    const bool sheet_split = split_with_open_operand();
    const bool split_solid_by_sheet = sheet_split && target_is_closed();
    Vector<BooleanOperand, 2> operands;
    Vector<std::optional<solid::SurfaceBounds>, 2> operand_bounds;
    int active_index = -1;
    for (const int index : bodies.index_range()) {
      operands.append({bodies[index].faces, orientations[index]});
      if (bodies.size() > 2) {
        solid::SurfaceBounds bounds{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};
        for (const int64_t id : bodies[index].vertices) {
          const auto &point = topology->vertex(id)->position;
          const solid::Vec3 position{point[0], point[1], point[2]};
          extend_boolean_bounds(bounds, {position, position});
        }
        operand_bounds.append(bodies[index].vertices.is_empty() ? std::nullopt : std::optional(bounds));
      }
      if (nurbs_boolean_active_component(bodies[index], selection)) {
        active_index = index;
      }
    }
    const bool keep_cutter = RNA_boolean_get(op->ptr, "keep_cutter");
    if (operands.size() == 2 && active_index == 0) {
      std::swap(operands.first(), operands.last());
    }
    else if (operands.size() > 2 && keep_cutter && active_index >= 0) {
      const BooleanOperand cutter = operands[active_index];
      const auto cutter_bounds = operand_bounds[active_index];
      operands.remove(active_index);
      operand_bounds.remove(active_index);
      operands.append(cutter);
      operand_bounds.append(cutter_bounds);
    }
    if (operands.size() > 2 && operand_bounds.first()) {
      // Bounds choose which body to try next. The full native solve still
      // establishes all material membership and verifies each closed boundary.
      solid::SurfaceBounds accumulated = *operand_bounds.first();
      const int end = operands.size() - int(keep_cutter);
      for (int index = 1; index < end; ++index) {
        int best = index;
        for (int other = index + 1; other < end; ++other) {
          if (boolean_overlap_score(accumulated, operand_bounds[other]) >
              boolean_overlap_score(accumulated, operand_bounds[best]))
          {
            best = other;
          }
        }
        if (!operand_bounds[best]) {
          break;
        }
        std::swap(operands[index], operands[best]);
        std::swap(operand_bounds[index], operand_bounds[best]);
        extend_boolean_bounds(accumulated, *operand_bounds[index]);
      }
    }
    auto operation = solid::BooleanOperation::Union;
    if (mode == 1) {
      operation = RNA_boolean_get(op->ptr, "invert_cutter") ? solid::BooleanOperation::Intersect :
                                                             solid::BooleanOperation::Subtract;
      if (RNA_boolean_get(op->ptr, "swap_subtract")) {
        std::swap(operands[0], operands[1]);
      }
    }
    else if (mode == 2) {
      operation = solid::BooleanOperation::Intersect;
    }
    const char *capture_directory = std::getenv("BLENDER_SOLID_BOOLEAN_CAPTURE_DIR");
    solid::BooleanReplay failure;
    solid::BooleanReplay *capture = capture_directory && *capture_directory ? &failure : nullptr;
    std::optional<TopologyEditResult> result;
    if (section) {
      result = section_components(source, operands[0], operands[1], &error);
    }
    else if (split_solid_by_sheet) {
      result = split_solid_with_sheet(source, operands[0], operands[1], keep_cutter, &error);
    }
    else if (sheet_split) {
      result = split_sheet_components(source, operands[0], operands[1], keep_cutter, &error);
    }
    else if (mode == 3) {
      result = split_solid_components(source, operands[0], operands[1], keep_cutter, &error, capture);
    }
    else {
      result = boolean_solid_components(source, operands[0], operands[1], operation,
                                        operands.size() == 2 && keep_cutter, &error, capture);
    }
    // Each pair updates a private candidate. Publish the complete union once
    // so selection, preview, and undo never see a partly processed group.
    for (int index = 2; result && index < operands.size(); ++index) {
      const auto &input = *result;
      auto joined = boolean_solid_components(*input.geometry,
                                             {input.faces, 1},
                                             operands[index],
                                             operation,
                                             index == operands.size() - 1 && keep_cutter,
                                             &error,
                                             capture,
                                             /*prefer_alternate_chart=*/true);
      if (joined) {
        joined->geometry_error_bound += input.geometry_error_bound;
      }
      result = std::move(joined);
    }
    if (!result && !failure.first.empty()) {
      capture_boolean_failure(failure.source, failure.first, failure.second, failure.operation);
    }
    if (!result) {
      return fail(error.c_str());
    }
    const double geometry_error_bound = result->geometry_error_bound;
    const SelectionMode result_mode = section ? SelectionMode::Edge : selection.mode;
    auto candidate = edit_snapshot_from_topology_result(
        std::move(*result), selection, result_mode, &error);
    if (!candidate) {
      return fail(error.c_str());
    }
    const auto candidate_edit = EditData::create(std::move(*candidate), &error);
    if (!candidate_edit) {
      return fail(error.c_str());
    }
    auto evaluation = std::make_shared<ObjectEvaluation>();
    evaluation->options = curve_preview_options(*id_cast<Curve *>(edit->object().data));
    evaluation->result = evaluate_mesh(candidate_edit->read_snapshot(), evaluation->options, &error);
    if (!evaluation->result ||
        !edit->commit_evaluated(C, std::move(evaluation), geometry_error_bound, &error))
    {
      return fail(error.c_str());
    }
    BKE_report(op->reports, RPT_INFO,
               section ? "Native NURBS Section complete" : "Native NURBS Boolean complete");
    return OPERATOR_FINISHED;
  }
  const bool section = requested_mode == section_mode;
  const TraceClock::time_point operator_start = TraceClock::now();
  std::string error;
  auto session = Session::begin(C, &error);
  if (!session) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  const bke::solid_host::Snapshot &source = session->source();
  const Mesh &source_mesh = *id_cast<Mesh *>(session->object().data);
  const bool preserve_source_faces = source_mesh.totcol > 1 ||
      CustomData_has_layer(&source_mesh.runtime->edit_mesh->bm->ldata, CD_PROP_FLOAT2);
  const int boolean_solver = section ? 3 : RNA_enum_get(op->ptr, "solver");
  std::optional<solid::detail::ScopedParameterCurveProofs> parameter_proofs;
  if (boolean_solver == 3) {
    /* Operand checks, native solving and publication can reuse proofs for the same trims. */
    parameter_proofs.emplace();
    if (source.validation && source.validation->matches(source.model)) {
      parameter_proofs->reuse_verified_spline_trims(*source.validation);
    }
  }
  const bool allow_sheet_operands = section || (boolean_solver == 3 && requested_mode == 3);
  const auto validate_body = boolean_solver == 3 ? solid::validate_source_body :
                                                   solid::validate_body;
  const auto source_frame = boolean_solver == 3 ?
      solid::recover_affine_source(*source.model) : std::nullopt;
  const solid::Model &model = source_frame ? source_frame->model : *source.model;
  std::optional<solid::detail::ScopedSourceValidation> verified_source;
  if (boolean_solver == 3) {
    verified_source.emplace(model, &error);
    if (!verified_source->valid()) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  if (source_frame && boolean_trace_enabled())
    std::fprintf(stderr,"{\"kind\":\"solid_boolean_source_frame\",\"steps\":%zu}\n",
                 source_frame->transforms.size());
  auto publish_native = [&](solid::EditResult result, const FaceOrigins *face_origins = nullptr) {
    if (source_frame) {
      auto mapped = solid::apply_affine_source(result.model,source_frame->transforms,&error);
      if (!mapped) return false;
      result.model = std::move(*mapped);
    }
    return session->apply(
        C, std::move(result), &error, false, nullptr, nullptr, face_origins, section);
  };
  std::vector<Component> components = components_for_faces(model);
  auto [selected_components, cutter_component] = selected_solid_components(
      model, source.selection, components);
  FaceSet consumed_faces;
  for (const int i : selected_components) {
    Component &component = components[i];
    if (!validate_body(model, component.faces.front(), &error)) {
      const auto open = allow_sheet_operands ?
                            solid::assemble_native_faces(model, component.faces, false) :
                            std::nullopt;
      if (!open || open->shells.size() != 1 ||
          solid::assemble_native_faces(model, component.faces, true))
      {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
      component.open_sheet = true;
      error.clear();
    }
    consumed_faces.insert(component.faces.begin(), component.faces.end());
  }
  if (selected_components.size() < 2) {
    BKE_report(op->reports, RPT_ERROR, allow_sheet_operands ?
                   "Select two disconnected surface components" :
                   "Select faces from at least two disconnected Solid bodies");
    return OPERATOR_CANCELLED;
  }
  if (section && selected_components.size() != 2) {
    BKE_report(op->reports, RPT_ERROR, "Select exactly two connected surface components");
    return OPERATOR_CANCELLED;
  }
  if (!section && boolean_solver == 3 && components.size() > 2 && components.size() <= 32 &&
      model.faces.size() <= 4096)
  {
    // Give the explicitly picked operands precedence over additional walls.
    std::vector<int> order = selected_components;
    const bool keep_selected_pair = selected_components.size() == 2;
    if (keep_selected_pair) {
      for (const int index : IndexRange(components.size())) {
        if (std::ranges::find(selected_components, index) == selected_components.end()) {
          order.push_back(index);
        }
      }
    }
    std::vector<std::vector<Id>> shells;
    shells.reserve(order.size());
    for (const int index : order) {
      shells.push_back(components[index].faces);
    }
    const auto ownership = solid::classify_cavity_shell_owners(
        model, shells, keep_selected_pair ? 2 : 0, &error);
    if (!ownership) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
    std::vector<int> owners(components.size());
    for (const int index : IndexRange(order.size())) {
      const size_t root = (*ownership)[index].index;
      const int shell = order[index], owner = order[root];
      owners[shell] = owner;
      if (shell != owner) {
        Component &body = components[owner];
        body.faces.insert(body.faces.end(),
                          components[shell].faces.begin(),
                          components[shell].faces.end());
        body.reverse_for_boolean = (*ownership)[root].orientation == -1;
        components[shell].faces.clear();
      }
    }
    std::vector<int> selected_bodies;
    consumed_faces.clear();
    for (const int shell : selected_components) {
      const int body = owners[shell];
      if (std::ranges::find(selected_bodies, body) == selected_bodies.end()) {
        selected_bodies.push_back(body);
        consumed_faces.insert(components[body].faces.begin(), components[body].faces.end());
      }
    }
    if (selected_bodies.size() < 2) {
      BKE_report(op->reports, RPT_ERROR, "Select geometry on at least two Solid bodies");
      return OPERATOR_CANCELLED;
    }
    selected_components = std::move(selected_bodies);
    if (cutter_component >= 0) {
      cutter_component = owners[cutter_component];
    }
  }
  if (cutter_component < 0) {
    const auto sheet = std::ranges::find_if(selected_components, [&](const int index) {
      return components[index].open_sheet;
    });
    cutter_component = sheet == selected_components.end() ? selected_components.front() : *sheet;
  }
  const bool open_operand = std::ranges::any_of(selected_components, [&](const int index) {
    return components[index].open_sheet;
  });
  if (open_operand && selected_components.size() != 2) {
    BKE_report(op->reports, RPT_ERROR, "Select exactly two connected surface components");
    return OPERATOR_CANCELLED;
  }
  const int trace_mode = RNA_enum_get(op->ptr, "operation_mode");
  const int trace_solver = boolean_solver;
  const bool trace_swap = RNA_boolean_get(op->ptr, "swap_subtract");
  const bool trace_invert = RNA_boolean_get(op->ptr, "invert_cutter");
  const bool trace_keep = RNA_boolean_get(op->ptr, "keep_cutter");
  const bool trace_intersect_each = RNA_boolean_get(op->ptr, "intersect_with_cutter");
  const bool trace_merge = RNA_boolean_get(op->ptr, "merge_results");
  const bool trace_limited_dissolve = RNA_boolean_get(op->ptr, "limited_dissolve");
  const bool trace_dissolve_per_iteration = RNA_boolean_get(op->ptr, "dissolve_per_iteration");
  std::vector<Id> trace_selected_ids;
  if (boolean_trace_enabled()) {
    for (const int index : selected_components) {
      trace_selected_ids.insert(
          trace_selected_ids.end(), components[index].faces.begin(), components[index].faces.end());
    }
  }
  const std::span<const Id> cutter_ids(components[cutter_component].faces);
  auto emit_operator_trace = [&](const char *path,
                                 const char *status,
                                 const TraceClock::time_point start,
                                 const double publication_ms) {
    if (!boolean_trace_enabled()) {
      return;
    }
    trace_operator_result(path,
                          status,
                          elapsed_milliseconds(start),
                          publication_ms,
                          source.selection.active,
                          trace_selected_ids,
                          cutter_ids,
                          trace_mode,
                          trace_solver,
                          trace_swap,
                          trace_invert,
                          trace_keep,
                          trace_intersect_each,
                          trace_merge,
                          trace_limited_dissolve,
                          trace_dissolve_per_iteration);
  };

  const bool planar_native =
      boolean_solver == 3 &&
      std::all_of(consumed_faces.begin(), consumed_faces.end(), [&](const Id id) {
        const solid::Face *f = solid::face(model, id);
        if (solid::surface(model, f->surface)->kind != solid::SurfaceKind::Plane)
          return false;
        auto linear = [&](const auto &loop) {
          return std::all_of(loop.begin(), loop.end(), [&](const auto &use) {
            return solid::curve(model, solid::edge(model, use.edge)->curve)->kind ==
                   solid::CurveKind::Line;
          });
        };
        return linear(f->outer) && std::all_of(f->holes.begin(), f->holes.end(), linear);
      });
  const auto run_native = [&](const char *path) {
    bool used_smlib = false;
    double publication_ms = 0.0;
    const auto attempt = [&](const solid::BooleanBackend backend) {
      FaceOrigins face_origins;
      auto result = native_boolean(model,
                                   components,
                                   selected_components,
                                   cutter_component,
                                   source.selection,
                                   op,
                                   &error,
                                   preserve_source_faces,
                                   face_origins,
                                   backend,
                                   used_smlib);
      if (!result) {
        return false;
      }
      const auto publication_start = TraceClock::now();
      const bool published = publish_native(std::move(*result), &face_origins);
      publication_ms += elapsed_milliseconds(publication_start);
      return published;
    };
    bool published = attempt(solid::BooleanBackend::Automatic);
    if (!published && used_smlib) {
      // A closed result can still fail display preparation. Publication
      // leaves the source intact on failure, so retry the original operands.
      error.clear();
      published = attempt(solid::BooleanBackend::Native);
    }
    emit_operator_trace(path, published ? "success" : "failed", operator_start, publication_ms);
    if (!published) {
      BKE_report(
          op->reports, RPT_ERROR, error.empty() ? "Native Solid Boolean failed" : error.c_str());
      return OPERATOR_CANCELLED;
    }
    BKE_report(op->reports, RPT_INFO,
               section ? "Native Solid Section complete" : "Native Solid Boolean complete");
    return OPERATOR_FINISHED;
  };
  if (planar_native) {
    return run_native("native_planar");
  }

  /* The mesh solver choices can keep compatible extrusion supports analytic. */
  if (boolean_solver != 3 && selected_components.size() == 2) {
    const int other = selected_components[0] == cutter_component ? selected_components[1] :
                                                                   selected_components[0];
    auto a = cylinder_boolean::recognize(model, components[other].faces);
    auto b = cylinder_boolean::recognize(model, components[cutter_component].faces);
    if (a && !b)
      b = cylinder_boolean::recognize_prism(model, components[cutter_component].faces, a->axis);
    else if (b && !a)
      a = cylinder_boolean::recognize_prism(model, components[other].faces, b->axis);
    if (a && b) {
      const int mode = RNA_enum_get(op->ptr, "operation_mode");
      const bool swap = RNA_boolean_get(op->ptr, "swap_subtract");
      const bool keep = RNA_boolean_get(op->ptr, "keep_cutter");
      if (mode == 1 && swap)
        std::swap(a, b);
      solid::Model result;
      FaceSet preserve;
      for (const solid::Face &f : model.faces) {
        const bool cutter = std::find(components[cutter_component].faces.begin(),
                                      components[cutter_component].faces.end(),
                                      f.id) != components[cutter_component].faces.end();
        if (!consumed_faces.contains(f.id) ||
            (keep && mode != 0 && !(mode == 1 && swap) &&
             !(mode == 2 && !RNA_boolean_get(op->ptr, "intersect_with_cutter")) && cutter))
          preserve.insert(f.id);
      }
      FaceSet discard;
      for (Id id : consumed_faces)
        if (!preserve.contains(id))
          discard.insert(id);
      if (!append_source_components(result, model, preserve, discard)) {
        emit_operator_trace("analytic_cylinder", "failed", operator_start, 0.0);
        BKE_report(op->reports, RPT_ERROR, "Could not preserve unselected Solid bodies");
        return OPERATOR_CANCELLED;
      }
      const size_t first_face = result.faces.size(), first_edge = result.edges.size(),
                   first_vert = result.vertices.size();
      int operation = mode;
      if (mode == 1 && RNA_boolean_get(op->ptr, "invert_cutter"))
        operation = 2;
      bool success;
      if (mode == 3) {
        success = cylinder_boolean::append(result, *a, *b, 1, &error) &&
                  cylinder_boolean::append(result, *a, *b, 2, &error);
      }
      else
        success = cylinder_boolean::append(result, *a, *b, operation, &error);
      FaceSet output_faces;
      for (size_t i = first_face; i < result.faces.size(); ++i)
        output_faces.insert(result.faces[i].id);
      if (!success || !validate_result(result, output_faces, &error)) {
        emit_operator_trace("analytic_cylinder", "failed", operator_start, 0.0);
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
      solid::Selection selection;
      selection.mode = source.selection.mode;
      for (size_t i = first_face; i < result.faces.size(); ++i)
        selection.faces.push_back(result.faces[i].id);
      for (size_t i = first_edge; i < result.edges.size(); ++i)
        selection.edges.push_back(result.edges[i].id);
      for (size_t i = first_vert; i < result.vertices.size(); ++i)
        selection.vertices.push_back(result.vertices[i].id);
      const auto &active = selection.mode == 4 ? selection.faces :
                           selection.mode == 2 ? selection.edges :
                                                 selection.vertices;
      if (!active.empty())
        selection.active = active.front();
      const TraceClock::time_point publication_start = TraceClock::now();
      const bool published = publish_native({std::move(result),std::move(selection)});
      const double publication_ms = elapsed_milliseconds(publication_start);
      emit_operator_trace(
          "analytic_cylinder", published ? "success" : "failed", operator_start, publication_ms);
      if (!published) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
      BKE_report(
          op->reports, RPT_INFO, "Solid Boolean complete; analytic cylinder surfaces preserved");
      return OPERATOR_FINISHED;
    }
  }

  if (boolean_solver == 3) {
    return run_native("native_general");
  }

  const solid::DisplayMesh *display = source.display_samples.get();
  std::optional<solid::DisplayMesh> generated;
  if (!display) {
    generated = solid::tessellate(model, 64, &error);
    if (!generated) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
    display = &*generated;
  }
  std::vector<OwnedMesh> body_meshes(components.size());
  for (const int component_index : selected_components) {
    const FaceSet ids(components[component_index].faces.begin(),
                      components[component_index].faces.end());
    body_meshes[component_index] = mesh_from_display(*display, ids, &error);
    if (!body_meshes[component_index]) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }

  const int mode = RNA_enum_get(op->ptr, "operation_mode");
  const geometry::boolean::Solver solver = solver_from_rna(RNA_enum_get(op->ptr, "solver"));
  const bool keep_cutter = RNA_boolean_get(op->ptr, "keep_cutter");
  const bool swap_subtract = RNA_boolean_get(op->ptr, "swap_subtract");
  const bool invert_cutter = RNA_boolean_get(op->ptr, "invert_cutter");
  const bool intersect_with_cutter = RNA_boolean_get(op->ptr, "intersect_with_cutter");
  const bool merge_results = RNA_boolean_get(op->ptr, "merge_results");
  const bool dissolve = RNA_boolean_get(op->ptr, "limited_dissolve");
  const bool dissolve_per_iteration = RNA_boolean_get(op->ptr, "dissolve_per_iteration");
  FaceSet curved_surfaces;
  for (const solid::Surface &surface : model.surfaces) {
    if (surface.kind != solid::SurfaceKind::Plane) {
      curved_surfaces.insert(surface.id);
    }
  }
  const bool has_curved_input = std::any_of(
      selected_components.begin(), selected_components.end(), [&](const int component_index) {
        return std::any_of(components[component_index].faces.begin(),
                           components[component_index].faces.end(),
                           [&](const Id face_id) {
                             const solid::Face *face = solid::face(model, face_id);
                             return face && curved_surfaces.contains(face->surface);
                           });
      });
  if (has_curved_input) {
    BKE_report(op->reports,
               RPT_ERROR,
               "This curved Boolean combination is not supported analytically yet; source "
               "geometry was kept");
    return OPERATOR_CANCELLED;
  }
  const bool use_limited_dissolve = dissolve && !has_curved_input;
  const bool cutter_is_consumed = (mode == 1 && swap_subtract) ||
                                  (mode == 2 && !intersect_with_cutter);
  const OwnedMesh &cutter = body_meshes[cutter_component];
  std::vector<int> targets;
  for (const int index : selected_components) {
    if (index != cutter_component) {
      targets.push_back(index);
    }
  }
  std::vector<OwnedMesh> outputs;
  auto apply = [&](const Mesh &target,
                   const Mesh &tool,
                   const geometry::boolean::Operation operation) {
    return run_boolean(
        target, tool, operation, solver, use_limited_dissolve && dissolve_per_iteration, &error);
  };
  auto add_output = [&](OwnedMesh mesh) {
    if (mesh && mesh->faces_num > 0) {
      outputs.push_back(std::move(mesh));
    }
  };
  auto union_outputs = [&]() -> bool {
    if (outputs.size() < 2) {
      return true;
    }
    OwnedMesh result = std::move(outputs.front());
    for (size_t i = 1; i < outputs.size(); ++i) {
      if (!result) {
        result = std::move(outputs[i]);
      }
      else if (outputs[i]) {
        result = apply(*result, *outputs[i], geometry::boolean::Operation::Union);
        if (!result && !error.empty()) {
          return false;
        }
      }
    }
    outputs.clear();
    add_output(std::move(result));
    return true;
  };

  if (mode == 0) {  // Union.
    OwnedMesh result(BKE_mesh_copy_for_eval(*cutter));
    for (const int target : targets) {
      result = apply(*result, *body_meshes[target], geometry::boolean::Operation::Union);
      if (!result && !error.empty()) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
    }
    add_output(std::move(result));
  }
  else if (mode == 1) {  // Subtract.
    const auto operation = invert_cutter ? geometry::boolean::Operation::Intersect :
                                           geometry::boolean::Operation::Difference;
    if (swap_subtract) {
      OwnedMesh result(BKE_mesh_copy_for_eval(*cutter));
      for (const int target : targets) {
        result = apply(*result, *body_meshes[target], operation);
        if (!result && !error.empty()) {
          BKE_report(op->reports, RPT_ERROR, error.c_str());
          return OPERATOR_CANCELLED;
        }
      }
      add_output(std::move(result));
    }
    else {
      for (const int target : targets) {
        OwnedMesh result = apply(*body_meshes[target], *cutter, operation);
        if (!result && !error.empty()) {
          BKE_report(op->reports, RPT_ERROR, error.c_str());
          return OPERATOR_CANCELLED;
        }
        add_output(std::move(result));
      }
      if (merge_results && !union_outputs()) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
    }
  }
  else if (mode == 2) {  // Intersect.
    if (intersect_with_cutter) {
      for (const int target : targets) {
        OwnedMesh result = apply(
            *body_meshes[target], *cutter, geometry::boolean::Operation::Intersect);
        if (!result && !error.empty()) {
          BKE_report(op->reports, RPT_ERROR, error.c_str());
          return OPERATOR_CANCELLED;
        }
        add_output(std::move(result));
      }
      if (merge_results && !union_outputs()) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
    }
    else {
      OwnedMesh result(BKE_mesh_copy_for_eval(*cutter));
      for (const int target : targets) {
        if (!result) {
          break;
        }
        result = apply(*result, *body_meshes[target], geometry::boolean::Operation::Intersect);
        if (!result && !error.empty()) {
          BKE_report(op->reports, RPT_ERROR, error.c_str());
          return OPERATOR_CANCELLED;
        }
      }
      add_output(std::move(result));
    }
  }
  else {  // Split.
    for (const int target : targets) {
      OwnedMesh outside = apply(
          *body_meshes[target], *cutter, geometry::boolean::Operation::Difference);
      if (!outside && !error.empty()) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
      add_output(std::move(outside));
      OwnedMesh inside = apply(
          *body_meshes[target], *cutter, geometry::boolean::Operation::Intersect);
      if (!inside && !error.empty()) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
      add_output(std::move(inside));
    }
  }

  if (use_limited_dissolve && !dissolve_per_iteration) {
    for (OwnedMesh &output : outputs) {
      output = limited_dissolve(std::move(output), &error);
      if (!output && !error.empty()) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
    }
  }

  solid::Model result_model;
  FaceSet preserve;
  for (const int component_index : IndexRange(components.size())) {
    const Component &component = components[component_index];
    const bool selected = std::all_of(component.faces.begin(),
                                      component.faces.end(),
                                      [&](const Id id) { return consumed_faces.contains(id); });
    const bool is_cutter = component_index == cutter_component;
    if (!selected || (keep_cutter && mode != 0 && !cutter_is_consumed && is_cutter)) {
      preserve.insert(component.faces.begin(), component.faces.end());
    }
  }
  FaceSet discarded_faces;
  for (const Id face_id : consumed_faces) {
    if (!preserve.contains(face_id)) {
      discarded_faces.insert(face_id);
    }
  }
  if (!append_source_components(result_model, model, preserve, discarded_faces)) {
    BKE_report(op->reports, RPT_ERROR, "Could not preserve unselected Solid bodies");
    return OPERATOR_CANCELLED;
  }
  const size_t preserved_face_count = result_model.faces.size();
  const size_t preserved_edge_count = result_model.edges.size();
  const size_t preserved_vertex_count = result_model.vertices.size();
  if (dissolve) {
    /* The Limited Dissolve preference is handled in the mesh workflow when an output can remain
     * planar. A non-planar dissolve would no longer be a valid analytic plane face. */
  }
  for (const OwnedMesh &output : outputs) {
    if (output && output->faces_num > 0 &&
        !append_mesh_result(result_model, *output, model, &error))
    {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  FaceSet boolean_faces;
  for (const size_t i :
       IndexRange::from_begin_end(preserved_face_count, result_model.faces.size()))
  {
    boolean_faces.insert(result_model.faces[i].id);
  }
  if (!validate_result(result_model, boolean_faces, &error)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  solid::Selection result_selection;
  result_selection.mode = source.selection.mode;
  for (size_t i = preserved_vertex_count; i < result_model.vertices.size(); ++i) {
    result_selection.vertices.push_back(result_model.vertices[i].id);
  }
  for (size_t i = preserved_edge_count; i < result_model.edges.size(); ++i) {
    result_selection.edges.push_back(result_model.edges[i].id);
  }
  for (size_t i = preserved_face_count; i < result_model.faces.size(); ++i) {
    result_selection.faces.push_back(result_model.faces[i].id);
  }
  const auto &active_ids = result_selection.mode == 4 ? result_selection.faces :
                           result_selection.mode == 2 ? result_selection.edges :
                                                        result_selection.vertices;
  if (!active_ids.empty()) {
    result_selection.active = active_ids.front();
  }
  if (!session->apply(C, {std::move(result_model), std::move(result_selection)}, &error)) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  if (dissolve && has_curved_input) {
    BKE_report(op->reports,
               RPT_WARNING,
               "Limited Dissolve was skipped because curved inputs are tessellated");
  }
  BKE_report(op->reports,
             RPT_INFO,
             has_curved_input ? "Solid Boolean complete; curved inputs were tessellated" :
                                "Solid Boolean complete");
  return OPERATOR_FINISHED;
}

static void solid_boolean_draw(bContext *C, wmOperator *op)
{
  ui::Layout &layout = *op->layout;
  layout.use_property_split_set(true);
  layout.use_property_decorate_set(false);
  layout.prop(op->ptr, "operation_mode", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  const int mode = RNA_enum_get(op->ptr, "operation_mode");
  if (mode == section_mode) {
    return;
  }
  if (nurbs_boolean_edit_poll(C)) {
    layout.prop(op->ptr, "keep_cutter", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    if (mode == 1) {
      layout.prop(op->ptr, "swap_subtract", UI_ITEM_NONE, std::nullopt, ICON_NONE);
      layout.prop(op->ptr, "invert_cutter", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
    return;
  }
  layout.prop(op->ptr, "solver", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  layout.prop(op->ptr, "keep_cutter", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  if (mode == 1) {
    layout.prop(op->ptr, "swap_subtract", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    layout.prop(op->ptr, "invert_cutter", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    layout.prop(op->ptr, "merge_results", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  else if (mode == 2) {
    layout.prop(op->ptr, "intersect_with_cutter", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    if (RNA_boolean_get(op->ptr, "intersect_with_cutter")) {
      layout.prop(op->ptr, "merge_results", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
  }
  if (mode != 3) {
    layout.prop(op->ptr, "limited_dissolve", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    if (RNA_boolean_get(op->ptr, "limited_dissolve")) {
      layout.prop(op->ptr, "dissolve_per_iteration", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
  }
  layout.separator();
  layout.label("Circular cylinders retain analytic surfaces", ICON_INFO);
}

}  // namespace blender::ed::solid_editor

namespace blender {

void CURVE_OT_trim_sheet(wmOperatorType *ot)
{
  ot->name = "Trim Sheet";
  ot->idname = "CURVE_OT_trim_sheet";
  ot->description = "Cut a native sheet and pick the part to keep in the viewport";
  ot->poll = [](bContext *C) { return ed::solid_editor::edit_poll(C) || ed::nurbs::topology_edit_poll(C); };
  ot->invoke = ed::solid_editor::sheet_trim_invoke;
  ot->modal = ed::solid_editor::sheet_trim_modal;
  ot->cancel = [](bContext *C, wmOperator *op) { ed::solid_editor::sheet_trim_finish(C, op, true); };
  ot->flag = OPTYPE_UNDO;
  RNA_def_boolean(ot->srna, "keep_cutter", true, "Keep Cutter", "Keep the original cutter");
}

static const EnumPropertyItem solid_boolean_operations[] = {
    {0, "UNION", 0, "Union", "Add the other selected bodies to the active body"},
    {1, "SUBTRACT", 0, "Subtract", "Subtract with the active body as cutter"},
    {2, "INTERSECT", 0, "Intersect", "Keep the common volume"},
    {3, "SPLIT", 0, "Split", "Divide the target solid or sheet and keep its pieces"},
    {ed::solid_editor::section_mode, "SECTION", 0, "Section",
     "Create editable curves where the selected surfaces intersect"},
    {0, nullptr, 0, nullptr, nullptr},
};

void SOLID_OT_boolean(wmOperatorType *ot)
{
  static const EnumPropertyItem solvers[] = {
      {3, "SOLID", 0, "Solid", "Native Solid Boolean preserving analytic surfaces and trim curves"},
      {0, "FLOAT", 0, "Float", "Fast, with limitations on overlapping geometry"},
      {1, "EXACT", 0, "Exact", "More robust for overlaps, but slower"},
      {2, "MANIFOLD", 0, "Manifold", "Fast solver for closed manifold bodies"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Boolean Solid Bodies";
  ot->idname = "SOLID_OT_boolean";
  ot->description = "Combine, cut, or intersect selected solids and operate on sheets";
  ot->poll = [](bContext *C) {
    return ed::solid_editor::edit_poll(C) || ed::solid_editor::nurbs_boolean_edit_poll(C);
  };
  ot->exec = ed::solid_editor::solid_boolean_exec;
  ot->ui = ed::solid_editor::solid_boolean_draw;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_enum(ot->srna, "operation_mode", solid_boolean_operations, 0, "Operation",
               "Boolean operation");
  RNA_def_enum(ot->srna, "solver", solvers, 3, "Solver", "Boolean solver");
  RNA_def_boolean(
      ot->srna, "keep_cutter", false, "Keep Cutter", "Keep the cutter alongside the result");
  RNA_def_boolean(ot->srna,
                  "swap_subtract",
                  false,
                  "Swap Cutter",
                  "Subtract the other selected bodies from the active body");
  RNA_def_boolean(ot->srna,
                  "invert_cutter",
                  false,
                  "Invert",
                  "For subtraction, keep the part inside the cutter instead");
  RNA_def_boolean(ot->srna,
                  "intersect_with_cutter",
                  false,
                  "Intersect with Cutter",
                  "Intersect each target with the active body separately");
  RNA_def_boolean(ot->srna,
                  "merge_results",
                  false,
                  "Merge Results",
                  "Union separate Boolean results together");
  RNA_def_boolean(ot->srna,
                  "limited_dissolve",
                  true,
                  "Limited Dissolve",
                  "Dissolve coplanar result edges where possible");
  RNA_def_boolean(ot->srna,
                  "dissolve_per_iteration",
                  true,
                  "Per Iteration",
                  "Dissolve after each Boolean instead of after all results");
}

}  // namespace blender
