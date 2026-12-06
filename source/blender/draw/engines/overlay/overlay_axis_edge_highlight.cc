/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup overlay
 */

#include <array>
#include <cmath>

#include "BKE_attribute.hh"
#include "BKE_editmesh.hh"
#include "BKE_layer.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_wrapper.hh"
#include "BKE_object.hh"
#include "DEG_depsgraph_query.hh"

#include "GPU_immediate.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"

#include "overlay_axis_edge_highlight.hh"
#include "overlay_private.hh"

namespace blender::draw::overlay {

static bool clip_edge(Span<float4> planes, float3 &a, float3 &b)
{
  for (const float4 &plane : planes) {
    const float from = math::dot(plane, float4(a, 1.0f));
    const float to = math::dot(plane, float4(b, 1.0f));
    if (from < 0.0f && to < 0.0f) {
      return false;
    }
    if (from < 0.0f || to < 0.0f) {
      const float3 point = math::interpolate(a, b, from / (from - to));
      (from < 0.0f ? a : b) = point;
    }
  }
  return true;
}

void draw_axis_edge_highlight(Resources &resources, const State &state, const View &view)
{
  const View3DOverlay &overlay = state.overlay;
  if (!(overlay.flag & V3D_OVERLAY_AXIS_EDGES) || resources.is_selection() ||
      !state.object_active || state.object_active->type != OB_MESH)
  {
    return;
  }

  const Object &original = *state.object_active;
  const Object *object = DEG_get_evaluated(state.depsgraph, &original);
  if (!object || !BKE_object_is_visible_in_viewport(state.v3d, object)) {
    return;
  }

  const float4x4 &world = object->object_to_world();
  const float angle = overlay.axis_edge_angle > 0.0f ? overlay.axis_edge_angle :
                                                       View3DOverlay{}.axis_edge_angle;
  const float slope = std::tan(angle);
  const bool show_other = overlay.flag & V3D_OVERLAY_AXIS_EDGES_OTHER;
  const bool xray = overlay.flag & V3D_OVERLAY_AXIS_EDGES_XRAY;
  const Span<float4> clip_planes(&resources.clip_planes_buf[0], state.clipping_plane_count);
  /* X, Y, Z, then non-axis edges. Batch each color into a single draw. */
  std::array<Vector<float3>, 4> positions;
  const auto add_edge = [&](const float3 &a, const float3 &b) {
    const float3 direction = math::transform_direction(world, b - a);
    const float length_squared = math::length_squared(direction);
    if (!(length_squared > 0.0f)) {
      return;
    }

    int axis = math::dominant_axis(direction);
    const float side_a = direction[(axis + 1) % 3];
    const float side_b = direction[(axis + 2) % 3];
    const float limit = direction[axis] * slope;
    if (side_a * side_a + side_b * side_b > limit * limit) {
      if (!show_other) {
        return;
      }
      axis = 3;
    }

    float3 start = math::transform_point(world, a);
    float3 end = math::transform_point(world, b);
    if (clip_edge(clip_planes, start, end)) {
      positions[axis].append(start);
      positions[axis].append(end);
    }
  };

  const Mesh &original_mesh = *id_cast<const Mesh *>(original.data);
  const BMEditMesh *edit_mesh = (original.mode & OB_MODE_EDIT) ?
                                    original_mesh.runtime->edit_mesh.get() :
                                    nullptr;
  if (edit_mesh) {
    BMIter iter;
    BMEdge *edge;
    BM_ITER_MESH (edge, &iter, edit_mesh->bm, BM_EDGES_OF_MESH) {
      if (!BM_elem_flag_test(edge, BM_ELEM_HIDDEN)) {
        add_edge(float3(edge->v1->co), float3(edge->v2->co));
      }
    }
  }
  else if (Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf(object)) {
    BKE_mesh_wrapper_ensure_mdata(mesh);
    const Span<float3> verts = mesh->vert_positions();
    const Span<int2> edges = mesh->edges();
    const VArraySpan hide_edge = *mesh->attributes().lookup<bool>(".hide_edge",
                                                                  bke::AttrDomain::Edge);
    for (const int index : edges.index_range()) {
      if (hide_edge.is_empty() || !hide_edge[index]) {
        const int2 edge = edges[index];
        add_edge(verts[edge.x], verts[edge.y]);
      }
    }
  }
  if (positions[0].is_empty() && positions[1].is_empty() && positions[2].is_empty() &&
      positions[3].is_empty())
  {
    return;
  }

  static const float4 colors[] = {
      {1.0f, 0.08f, 0.08f, 1.0f},
      {0.08f, 1.0f, 0.12f, 1.0f},
      {0.12f, 0.35f, 1.0f, 1.0f},
      {0.65f, 0.65f, 0.65f, 0.28f},
  };

  gpu::FrameBuffer *previous_fb = GPU_framebuffer_active_get();
  const GPUBlend previous_blend = GPU_blend_get();
  const GPUDepthTest previous_depth_test = GPU_depth_test_get();
  const bool previous_depth_mask = GPU_depth_mask_get();
  GPU_framebuffer_bind(resources.overlay_output_fb);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_mask(false);
  GPU_depth_test(xray ? GPU_DEPTH_NONE : GPU_DEPTH_LESS_EQUAL);

  float4x4 projection = view.winmat();
  if (!xray) {
    /* Bias the lines toward the viewer in clip space without changing their screen positions. */
    for (int i = 0; i < 4; i++) {
      projection[i].z -= 2e-5f * projection[i].w;
    }
  }
  GPU_matrix_push();
  GPU_matrix_push_projection();
  GPU_matrix_set(view.viewmat().ptr());
  GPU_matrix_projection_set(projection.ptr());

  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_UNIFORM_COLOR);
  float viewport[4];
  GPU_viewport_size_get_f(viewport);
  immUniform2fv("viewportSize", &viewport[2]);
  const float width = overlay.axis_edge_width > 0.0f ? overlay.axis_edge_width :
                                                       View3DOverlay{}.axis_edge_width;
  immUniform1f("lineWidth", width * U.pixelsize);
  immUniform1i("lineSmooth", true);
  for (const int color : IndexRange(positions.size())) {
    if (positions[color].is_empty()) {
      continue;
    }
    immUniformColor4fv(colors[color]);
    immBegin(GPU_PRIM_LINES, positions[color].size());
    for (const float3 &point : positions[color]) {
      immVertex3fv(pos, point);
    }
    immEnd();
  }
  immUnbindProgram();

  GPU_matrix_pop_projection();
  GPU_matrix_pop();
  GPU_depth_test(previous_depth_test);
  GPU_depth_mask(previous_depth_mask);
  GPU_blend(previous_blend);
  GPU_framebuffer_bind(previous_fb);
}

}  // namespace blender::draw::overlay
