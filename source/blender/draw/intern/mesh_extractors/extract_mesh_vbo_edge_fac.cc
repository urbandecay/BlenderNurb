/* SPDX-FileCopyrightText: 2021 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 */

#include <algorithm>

#include "BLI_math_vector.hh"

#include "BKE_attribute.hh"
#include "BKE_mesh_mapping.hh"

#include "GPU_capabilities.hh"

#include "draw_subdivision.hh"
#include "extract_mesh.hh"

namespace blender::draw {

struct MEdgeDataPrev {
  int corner_a;

  /* Data that represents:
   * - the index of the face of `corner_a` before the 2nd loop is found
   * - the index of the next radial corner after the 2nd loop is found */
  int data;
};

static constexpr float wire_cos_limit = 0.70710678f;
static constexpr float wire_cos_coplanar = 0.9999985f;
static constexpr float wire_cos_coarse_profile = 0.5f;
/* 1.0 is reserved to force-hide an edge. Factors are compared with the square root of
 * the slider value, so 0.35 leaves tangent boundaries visible down to about 0.12. */
static constexpr float wire_max_factor = 254.0f / 255.0f;
static constexpr float wire_transition_factor = 0.35f * wire_max_factor;
static constexpr float wire_profile_min_factor = 0.5f * wire_max_factor;

/**
 * Calculates a factor that is used to identify the minimum angle in the shader to display an edge.
 * NOTE: Keep the default range in sync with `subdiv_vbo_edge_fac_comp.glsl`.
 */
static float edge_factor_calc(const float cosine, const float cos_limit = wire_cos_limit)
{
  /* Map the selected range of face angles to the slider. */
  float fac = (cosine - cos_limit) / (1.0f - cos_limit);
  CLAMP(fac, 0.0f, 1.0f);
  return fac * wire_max_factor;
}

struct WireEdge {
  float cosine = 1.0f;
  int bend = 0;
  bool feature = false;
  bool profile = false;
  bool transition = false;
};

struct WireFace {
  float3 strip_axis = float3(0);
  int2 strip_bends = int2(-1);
  bool single_bend = false;
  bool plane_candidate = false;
};

static float3 wire_edge_midpoint(const MeshRenderData &mr, const int edge)
{
  const int2 verts = mr.edges[edge];
  return math::midpoint(mr.vert_positions[verts[0]], mr.vert_positions[verts[1]]);
}

/* Look for two distinct parallel bends across the region. A Boolean can notch a strip,
 * split a bend into several collinear segments, or split the strip into coplanar polygons. */
static WireFace classify_wire_region(const MeshRenderData &mr,
                                     const Span<WireEdge> wire_edges,
                                     const Span<float3> edge_axes,
                                     const Span<int> boundary,
                                     const bool has_coplanar_faces)
{
  WireFace info;
  info.plane_candidate = boundary.size() >= 4 || has_coplanar_faces;

  int bends = 0;
  for (const int edge : boundary) {
    const WireEdge &wire = wire_edges[edge];
    if (wire.bend != 0 && wire.cosine > wire_cos_coarse_profile && ++bends == 2) {
      break;
    }
  }
  info.single_bend = bends == 1;
  if (bends == 0) {
    return info;
  }

  /* A strip only has a few bend directions. This bounds the work on large cap polygons. */
  Vector<int, 8> directions;
  for (const int edge : boundary) {
    const WireEdge &wire = wire_edges[edge];
    if (wire.bend == 0 || wire.cosine <= wire_cos_coarse_profile) {
      continue;
    }
    const auto direction = std::find_if(directions.begin(), directions.end(), [&](const int other) {
      return wire_edges[other].bend == wire.bend &&
             math::abs(math::dot(edge_axes[edge], edge_axes[other])) > 0.996f;
    });
    if (direction == directions.end()) {
      if (directions.size() == 8) {
        info.strip_axis = float3(0);
        return info;
      }
      directions.append(edge);
      continue;
    }

    const int other = *direction;
    const float3 delta = wire_edge_midpoint(mr, edge) - wire_edge_midpoint(mr, other);
    if (math::length_squared(math::cross(edge_axes[other], delta)) <=
        1.0e-12f * math::length_squared(delta))
    {
      continue;
    }
    /* Two bending directions indicate a rounded patch, or a plane bounded by bevels. */
    if (info.strip_axis != float3(0) &&
        math::abs(math::dot(info.strip_axis, edge_axes[other])) < 0.996f)
    {
      info.strip_axis = float3(0);
      return info;
    }
    info.strip_axis = edge_axes[other];
    info.strip_bends = int2(other, edge);
  }

  /* A deep cut can leave a thin piece of the strip with an almost reversed face on one
   * side. Its boundary still identifies the strip direction along with the shallow bend. */
  if (info.strip_bends[0] == -1) {
    for (const int edge : boundary) {
      if (wire_edges[edge].cosine > -0.866f) {
        continue;
      }
      for (const int other : directions) {
        if (wire_edges[edge].bend == wire_edges[other].bend &&
            math::abs(math::dot(edge_axes[edge], edge_axes[other])) > 0.996f)
        {
          if (info.strip_axis != float3(0) &&
              math::abs(math::dot(info.strip_axis, edge_axes[other])) < 0.996f)
          {
            info.strip_axis = float3(0);
            return info;
          }
          info.strip_axis = edge_axes[other];
          info.strip_bends = int2(other, edge);
        }
      }
    }
  }

  if (info.strip_bends[0] != -1) {
    /* Find both sides of the strip even when a cut adds parallel edges in its interior. */
    const float3 across = math::cross(
        info.strip_axis,
        wire_edge_midpoint(mr, info.strip_bends[1]) - wire_edge_midpoint(mr, info.strip_bends[0]));
    const float3 origin = wire_edge_midpoint(mr, info.strip_bends[0]);
    const int bend = wire_edges[info.strip_bends[0]].bend;
    float min = 0.0f;
    float max = math::length_squared(across);
    for (const int edge : boundary) {
      if (wire_edges[edge].bend != bend || wire_edges[edge].cosine <= wire_cos_coarse_profile ||
          math::abs(math::dot(edge_axes[edge], info.strip_axis)) <= 0.996f)
      {
        continue;
      }
      const float offset = math::dot(math::cross(info.strip_axis,
                                                wire_edge_midpoint(mr, edge) - origin),
                                     across);
      if (offset < min) {
        min = offset;
        info.strip_bends[0] = edge;
      }
      if (offset > max) {
        max = offset;
        info.strip_bends[1] = edge;
      }
    }
  }
  return info;
}

static Array<WireFace> classify_wire_faces(const MeshRenderData &mr,
                                          const Span<WireEdge> wire_edges,
                                          const GroupedSpan<int> edge_to_corner,
                                          const Span<int> corner_to_face,
                                          const Span<float3> edge_axes)
{
  Array<WireFace> wire_faces(mr.faces_num);
  Array<int> face_region(mr.faces_num, -1);
  Vector<int> region;
  Vector<int> boundary;
  for (const int seed : mr.faces.index_range()) {
    if (face_region[seed] != -1) {
      continue;
    }
    region.clear();
    boundary.clear();
    region.append(seed);
    face_region[seed] = seed;
    for (int i = 0; i < region.size(); i++) {
      const int face = region[i];
      for (const int corner : mr.faces[face]) {
        const int edge = mr.corner_edges[corner];
        const Span<int> radial = edge_to_corner[edge];
        if (radial.size() == 2 && wire_edges[edge].cosine >= wire_cos_coplanar) {
          const int neighbor = corner_to_face[radial[radial[0] == corner ? 1 : 0]];
          if (face_region[neighbor] == seed) {
            continue;
          }
          /* Test against the region normal so that small normal differences cannot
           * accumulate around a finely faceted curve. */
          if (face_region[neighbor] == -1 &&
              math::dot(mr.face_normals[seed], mr.face_normals[neighbor]) >= wire_cos_coplanar)
          {
            face_region[neighbor] = seed;
            region.append(neighbor);
            continue;
          }
        }
        boundary.append(edge);
      }
    }
    const WireFace info = classify_wire_region(
        mr, wire_edges, edge_axes, boundary, region.size() > 1);
    for (const int face : region) {
      wire_faces[face] = info;
    }
  }
  return wire_faces;
}

struct WireStripSupport {
  float turn;
  bool interior;
};

static WireStripSupport wire_strip_support(const MeshRenderData &mr,
                                           const Span<WireEdge> wire_edges,
                                           const WireFace &strip,
                                           const int edge)
{
  const float3 first = wire_edge_midpoint(mr, strip.strip_bends[0]);
  const float3 across = math::cross(strip.strip_axis,
                                   wire_edge_midpoint(mr, strip.strip_bends[1]) - first);
  const float3 offset = math::cross(strip.strip_axis, wire_edge_midpoint(mr, edge) - first);
  const float position = math::safe_divide(math::dot(offset, across),
                                          math::length_squared(across));
  const int opposite = strip.strip_bends[position < 0.5f ? 1 : 0];
  return {1.0f - wire_edges[opposite].cosine, position > 0.001f && position < 0.999f};
}

static void preserve_wire_corners(const MeshRenderData &mr,
                                  const GroupedSpan<int> edge_to_corner,
                                  const Span<int> corner_to_face,
                                  const BitSpan optimal_display_edges,
                                  MutableSpan<WireEdge> wire_edges)
{
  Array<float3> edge_axes(mr.edges_num);
  threading::parallel_for(mr.edges.index_range(), 2048, [&](const IndexRange range) {
    for (const int edge : range) {
      const int2 verts = mr.edges[edge];
      edge_axes[edge] = math::normalize(mr.vert_positions[verts[1]] - mr.vert_positions[verts[0]]);
    }
  });
  const Array<WireFace> wire_faces = classify_wire_faces(
      mr, wire_edges, edge_to_corner, corner_to_face, edge_axes);

  Vector<int> features;
  const auto follows_strip = [&](const int face, const int edge) {
    return math::abs(math::dot(edge_axes[edge], wire_faces[face].strip_axis)) > 0.996f;
  };
  const auto is_plane = [&](const int face, const int joined_edge) {
    const WireFace &info = wire_faces[face];
    if (info.strip_axis != float3(0)) {
      return false;
    }
    if (info.plane_candidate) {
      return true;
    }
    if (mr.faces[face].size() != 3) {
      return false;
    }
    /* A triangular cap borders separate strips on all three sides. A strip that ends at
     * a point has only one strip neighbor, and its final crosswise edge is still a facet. */
    for (const int corner : mr.faces[face]) {
      const int edge = mr.corner_edges[corner];
      if (edge != joined_edge) {
        const Span<int> radial = edge_to_corner[edge];
        if (radial.size() != 2 ||
            !follows_strip(corner_to_face[radial[radial[0] == corner ? 1 : 0]], edge))
        {
          return false;
        }
      }
    }
    return true;
  };
  for (const int edge : mr.edges.index_range()) {
    WireEdge &wire = wire_edges[edge];
    if (wire.bend == 0 || (!optimal_display_edges.is_empty() && !optimal_display_edges[edge])) {
      continue;
    }
    const Span<int> corners = edge_to_corner[edge];
    const int face_index_a = corner_to_face[corners[0]];
    const int face_index_b = corner_to_face[corners[1]];
    const WireFace &face_a = wire_faces[face_index_a];
    const WireFace &face_b = wire_faces[face_index_b];
    const float3 &axis_a = face_a.strip_axis;
    const float3 &axis_b = face_b.strip_axis;
    const float alignment_a = math::abs(math::dot(edge_axes[edge], axis_a));
    const float alignment_b = math::abs(math::dot(edge_axes[edge], axis_b));
    const bool aligned_a = alignment_a > 0.996f;
    const bool aligned_b = alignment_b > 0.996f;
    /* A coarse facet can meet the next facet at 45 degrees. Identify it by the common
     * direction of bending in both strips so that the slider can still remove it. */
    wire.profile = wire.cosine > wire_cos_coarse_profile && aligned_a && aligned_b;
    bool abrupt = false;
    if (wire.profile) {
      abrupt = wire_strip_support(mr, wire_edges, face_a, edge).interior ||
               wire_strip_support(mr, wire_edges, face_b, edge).interior;
    }
    else if (wire.cosine > wire_cos_limit && aligned_a != aligned_b &&
        (aligned_a ? is_plane(face_index_b, edge) : is_plane(face_index_a, edge)))
    {
      const WireStripSupport support = wire_strip_support(
          mr, wire_edges, aligned_a ? face_a : face_b, edge);
      const float turn = 1.0f - wire.cosine;
      /* A plane tangent to a sampled curve meets it at a smaller angle than the facet
       * step. A cut can instead interrupt the middle of a strip or turn sharply away. */
      abrupt = support.interior || turn > 2.25f * support.turn;
      wire.transition = !abrupt && turn < 0.64f * support.turn;
    }
    /* The strips on either side of a miter bend around different axes. Their meeting edge
     * crosses both axes, even when its dihedral angle is shallow near the top of the bevel. */
    const bool miter = axis_a != float3(0) && axis_b != float3(0) &&
                       math::abs(math::dot(axis_a, axis_b)) < 0.966f &&
                       alignment_a < 0.866f && alignment_b < 0.866f;
    const bool isolated_fold = face_a.single_bend && face_b.single_bend;
    if (!wire.transition &&
        ((!wire.profile && wire.cosine <= wire_cos_limit) || miter || isolated_fold || abrupt))
    {
      wire.feature = true;
      features.append(edge);
    }
  }
  if (features.is_empty()) {
    return;
  }

  Array<int> vert_edge_offsets, vert_edge_indices;
  const GroupedSpan<int> vert_to_edge = bke::mesh::build_vert_to_edge_map(
      mr.edges, mr.verts_num, vert_edge_offsets, vert_edge_indices);

  /* Continue a crease through facets that meet at shallower angles. Require the continuation
   * to be the straightest choice in both directions at a vertex. */
  const auto continuation = [&](const int edge, const int vert) {
    const float3 incoming = mr.edges[edge][1] == vert ? edge_axes[edge] : -edge_axes[edge];
    float best_alignment = 0.819f; /* cos(35 degrees) */
    int best = -1;
    for (const int next : vert_to_edge[vert]) {
      if (next == edge || wire_edges[next].bend != wire_edges[edge].bend ||
          wire_edges[next].profile || wire_edges[next].transition ||
          (!optimal_display_edges.is_empty() && !optimal_display_edges[next]))
      {
        continue;
      }
      const float3 outgoing = mr.edges[next][0] == vert ? edge_axes[next] : -edge_axes[next];
      const float alignment = math::dot(incoming, outgoing);
      if (alignment > best_alignment) {
        best_alignment = alignment;
        best = next;
      }
    }
    return best;
  };
  for (int i = 0; i < features.size(); i++) {
    const int edge = features[i];
    for (const int vert : {mr.edges[edge][0], mr.edges[edge][1]}) {
      const int next = continuation(edge, vert);
      if (next != -1 && !wire_edges[next].feature && continuation(next, vert) == edge) {
        wire_edges[next].feature = true;
        features.append(next);
      }
    }
  }
}

static void extract_edge_factor_mesh(const MeshRenderData &mr, MutableSpan<float> vbo_data)
{
  const BitSpan optimal_display_edges = mr.mesh->runtime->subsurf_optimal_display_edges;
  const bke::AttributeAccessor attributes = mr.mesh->attributes();
  const VArraySpan<bool> sharp_edges = *attributes.lookup_or_default<bool>(
      "sharp_edge", bke::AttrDomain::Edge, false);
  const VArraySpan<int2> solid_edges = *attributes.lookup<int2>(".solid_edge_id",
                                                              bke::AttrDomain::Edge);
  const VArraySpan<float3> analytic_normals =
      solid_edges.is_empty() ? VArraySpan<float3>() :
                              VArraySpan<float3>(*attributes.lookup<float3>(
                                  "custom_normal", bke::AttrDomain::Corner));
  Array<bool> planar_faces;
  if (!analytic_normals.is_empty()) {
    planar_faces.reinitialize(mr.faces_num);
    threading::parallel_for(mr.faces.index_range(), 2048, [&](const IndexRange range) {
      for (const int face : range) {
        const Span<float3> normals = analytic_normals.slice(mr.faces[face]);
        planar_faces[face] = std::all_of(normals.begin(), normals.end(), [&](const float3 &n) {
          return math::length_squared(n - normals.first()) < 1.0e-10f;
        });
      }
    });
  }
  Array<int> edge_corner_offsets, edge_corner_indices;
  const GroupedSpan<int> edge_to_corner = bke::mesh::build_edge_to_corner_map(
      mr.corner_edges, mr.edges_num, edge_corner_offsets, edge_corner_indices);
  const Span<int> corner_to_face = mr.mesh->corner_to_face_map();
  Array<WireEdge> wire_edges(mr.edges_num);
  for (const int edge : mr.edges.index_range()) {
    const Span<int> corners = edge_to_corner[edge];
    WireEdge &wire = wire_edges[edge];
    wire.feature = corners.size() != 2;
    if (corners.size() != 2) {
      continue;
    }
    const int face = corner_to_face[corners[0]];
    const int other_face = corner_to_face[corners[1]];
    const float3 &normal = mr.face_normals[face];
    const float3 &other_normal = mr.face_normals[other_face];
    wire.cosine = math::dot(normal, other_normal);
    const int next = bke::mesh::face_corner_next(mr.faces[face], corners[0]);
    if (!analytic_normals.is_empty() && solid_edges[edge] != int2(0)) {
      /* For analytic solids use the normals at the seam itself. The geometric face normals
       * are only a tessellation approximation and can differ across a tangent join. */
      const int other_next = bke::mesh::face_corner_next(mr.faces[other_face], corners[1]);
      const bool same_winding = mr.corner_verts[corners[0]] == mr.corner_verts[corners[1]];
      const int match = same_winding ? corners[1] : other_next;
      const int match_next = same_winding ? other_next : corners[1];
      wire.cosine = math::min(math::dot(analytic_normals[corners[0]], analytic_normals[match]),
                              math::dot(analytic_normals[next], analytic_normals[match_next]));
      wire.feature |= wire.cosine < wire_cos_coplanar;
      /* Tangent cuts between curved patches are still facet lines. Keep the join only
       * where the curved surface ends at a plane. */
      wire.transition = wire.cosine >= wire_cos_coplanar &&
                        planar_faces[face] != planar_faces[other_face];
    }
    else if (analytic_normals.is_empty() && wire.cosine < wire_cos_coplanar) {
      const float3 direction = mr.vert_positions[mr.corner_verts[next]] -
                               mr.vert_positions[mr.corner_verts[corners[0]]];
      wire.bend = math::dot(math::cross(normal, other_normal), direction) > 0.0f ? 1 : -1;
    }
  }

  if (analytic_normals.is_empty()) {
    preserve_wire_corners(mr, edge_to_corner, corner_to_face, optimal_display_edges, wire_edges);
  }
  for (const int edge : mr.edges.index_range()) {
    const WireEdge &wire = wire_edges[edge];
    const float range = wire.profile ? wire_cos_coarse_profile : wire_cos_limit;
    float factor = edge_factor_calc(wire.cosine, range);
    if (wire.transition) {
      factor = wire_transition_factor;
    }
    else if (wire.profile || !analytic_normals.is_empty()) {
      factor = math::max(factor, wire_profile_min_factor);
    }
    /* Smoothing can mark parts of a rebuilt bevel sharp. Keep those shading splits out
     * of the wireframe when the geometry identifies them as internal facet edges. */
    if (wire.feature || (sharp_edges[edge] && !wire.profile)) {
      factor = 0.0f;
    }
    if (!optimal_display_edges.is_empty() && !optimal_display_edges[edge]) {
      factor = 1.0f;
    }
    for (const int corner : edge_to_corner[edge]) {
      vbo_data[corner] = factor;
    }
  }
}

static void extract_edge_factor_bm(const MeshRenderData &mr, MutableSpan<float> vbo_data)
{
  BMesh &bm = *mr.bm;
  threading::parallel_for(IndexRange(bm.totface), 2048, [&](const IndexRange range) {
    for (const int face_index : range) {
      const BMFace &face = *BM_face_at_index(&bm, face_index);
      const BMLoop *loop = BM_FACE_FIRST_LOOP(&face);
      for ([[maybe_unused]] const int i : IndexRange(face.len)) {
        const int index = BM_elem_index_get(loop);
        if (BM_edge_is_manifold(loop->e) && BM_elem_flag_test(loop->e, BM_ELEM_SMOOTH)) {
          const BMFace *other_face = loop->radial_next->f;
          vbo_data[index] = edge_factor_calc(math::dot(float3(bm_face_no_get(mr, &face)),
                                                      float3(bm_face_no_get(mr, other_face))));
        }
        else {
          vbo_data[index] = 0.0f;
        }
        loop = loop->next;
      }
    }
  });
}

gpu::VertBufPtr extract_edge_factor(const MeshRenderData &mr)
{
  static const GPUVertFormat format = GPU_vertformat_from_attribute("wd",
                                                                    gpu::VertAttrType::SFLOAT_32);
  gpu::VertBufPtr vbo = gpu::VertBufPtr(GPU_vertbuf_create_with_format(format));
  GPU_vertbuf_data_alloc(*vbo, mr.corners_num + mr.loose_indices_num);
  MutableSpan vbo_data = vbo->data<float>();
  if (mr.extract_type == MeshExtractType::Mesh) {
    extract_edge_factor_mesh(mr, vbo_data);
  }
  else {
    extract_edge_factor_bm(mr, vbo_data);
  }
  vbo_data.take_back(mr.loose_indices_num).fill(0.0f);
  return vbo;
}

static gpu::VertBuf *build_poly_other_map_vbo(const DRWSubdivCache &subdiv_cache)
{
  gpu::VertBuf *vbo = GPU_vertbuf_calloc();

  static const GPUVertFormat format = GPU_vertformat_from_attribute("poly_other",
                                                                    gpu::VertAttrType::SINT_32);

  GPU_vertbuf_init_with_format(*vbo, format);
  GPU_vertbuf_data_alloc(*vbo, subdiv_cache.num_subdiv_loops);
  MutableSpan vbo_data = vbo->data<int>();

  Array<MEdgeDataPrev> edge_data(subdiv_cache.num_subdiv_edges);
  Array<int> tmp_edge_corner_count(subdiv_cache.num_subdiv_edges, 0);
  int *subdiv_loop_subdiv_edge_index = subdiv_cache.subdiv_loop_subdiv_edge_index;

  for (int corner : IndexRange(subdiv_cache.num_subdiv_loops)) {
    const int edge = subdiv_loop_subdiv_edge_index[corner];
    const int quad = corner / 4;
    const int corner_count = tmp_edge_corner_count[edge]++;

    vbo_data[corner] = -1;
    if (corner_count == 0) {
      edge_data[edge].corner_a = corner;
      edge_data[edge].data = quad;
    }
    else if (corner_count == 1) {
      const int corner_a = edge_data[edge].corner_a;
      const int quad_a = edge_data[edge].data;
      vbo_data[corner_a] = quad;
      vbo_data[corner] = quad_a;
      edge_data[edge].data = corner;
    }
    else if (corner_count == 2) {
      const int corner_a = edge_data[edge].corner_a;
      const int corner_b = edge_data[edge].data;
      vbo_data[corner_a] = -1;
      vbo_data[corner_b] = -1;
    }
  }

  return vbo;
}

gpu::VertBufPtr extract_edge_factor_subdiv(const DRWSubdivCache &subdiv_cache,
                                           const MeshRenderData &mr,
                                           gpu::VertBuf &pos_nor)
{
  gpu::VertBufPtr vbo = gpu::VertBufPtr(GPU_vertbuf_create_on_device(
      GPU_vertformat_from_attribute("wd", gpu::VertAttrType::SFLOAT_32),
      subdiv_cache.num_subdiv_loops + subdiv_loose_edges_num(mr, subdiv_cache) * 2));

  if (mr.faces_num > 0) {
    gpu::VertBuf *poly_other_map = build_poly_other_map_vbo(subdiv_cache);

    draw_subdiv_build_edge_fac_buffer(
        subdiv_cache, &pos_nor, subdiv_cache.edges_draw_flag, poly_other_map, vbo.get());

    GPU_vertbuf_discard(poly_other_map);
  }

  const int loose_edges_num = subdiv_loose_edges_num(mr, subdiv_cache);
  if (loose_edges_num == 0) {
    return vbo;
  }

  /* Make sure buffer is active for sending loose data. */
  GPU_vertbuf_use(vbo.get());

  const int offset = subdiv_cache.num_subdiv_loops;
  const float values[2] = {1.0f, 1.0f};
  for (const int i : IndexRange(loose_edges_num)) {
    GPU_vertbuf_update_sub(vbo.get(), (offset + i * 2) * sizeof(float), sizeof(values), values);
  }
  return vbo;
}

}  // namespace blender::draw
