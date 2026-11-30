/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "BLI_map.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_set.hh"
#include "BLI_vector.hh"
#include "ED_solid.hh"
#include <functional>

namespace blender {
struct ARegion;
struct Depsgraph;
struct Scene;
struct ToolSettings;
struct View3D;
struct bContext;
struct Object;
struct NurbsGeometry;
namespace ed::nurbs {
class TopologyPreview;
}
namespace ed::transform {
struct SnapObjectContext;
struct SnapObjectParams;
}  // namespace ed::transform
}  // namespace blender

namespace blender::ed::exact_drawing {
struct Point {
  double3 position;
};
struct Curve {
  int64_t id = 0;
  std::function<std::optional<Point>(double)> sample;
};
struct Vertex {
  int64_t id = 0;
  double3 position;
};
struct Edge {
  int64_t id = 0, curve_id = 0;
  int64_t vertex_ids[2]{};
  double parameter_range[2]{};
};
struct Geometry {
  Vector<Vertex> vertices;
  Vector<Edge> edges;
  Vector<Curve> curves;
};
struct Selection {
  Set<int64_t> edges;
};
struct Snapshot {
  Geometry geometry_;
  Selection selection_;
  const Geometry &geometry() const
  {
    return geometry_;
  }
  const Selection &selection() const
  {
    return selection_;
  }
};
struct Index {
  const Geometry *geometry;
  static std::optional<Index> build(const Geometry &geometry)
  {
    return Index{&geometry};
  }
  const Vertex *vertex(int64_t id) const;
  const Edge *edge(int64_t id) const;
};
std::optional<Point> evaluate_curve(const Curve &curve, double t, std::string *error = nullptr);

bool mesh_edit_poll(bContext *C);
bool edit_poll(bContext *C);

/** Evaluate an associative annotation against the current independent source. */
std::optional<double3> annotation_anchor(const Object &object,
                                         int64_t vertex_id,
                                         int64_t edge_id,
                                         double parameter);

transform::SnapObjectParams snap_params_from_tool_settings(const ToolSettings &settings);
void snap_incremental(const Scene &scene,
                      const View3D &view,
                      const ARegion &region,
                      const ToolSettings &settings,
                      Span<double3> points,
                      float3 &position);
bool snap_to_volume(transform::SnapObjectContext *context,
                    Depsgraph *depsgraph,
                    const ARegion *region,
                    const View3D *view,
                    const ToolSettings &settings,
                    const transform::SnapObjectParams &params,
                    const float2 &mouse,
                    float3 &position);

/** Shared gesture code reads sketch geometry through this view. Meshes use Blender's live
 * edit-cage snapper and only need a snapshot of selected edges for tangent construction. */
class Source {
  std::unique_ptr<nurbs::TopologyPreview> legacy_;
  std::unique_ptr<solid_editor::Session> analytic_;
  Object *mesh_object_ = nullptr;
  Snapshot source_;

 public:
  ~Source();
  static std::unique_ptr<Source> begin(bContext *C,
                                       std::string *error = nullptr,
                                       int mesh_tangent_chains = 0);
  Object &object() const;
  bool analytic() const
  {
    return bool(analytic_);
  }
  bool mesh() const
  {
    return mesh_object_ != nullptr;
  }
  bool uses_analytic_support() const
  {
    return analytic() || mesh();
  }
  const Snapshot &source() const
  {
    return source_;
  }
  const NurbsGeometry *legacy_geometry() const;
  std::optional<int64_t> edge_under_cursor(bContext *C, const int mval[2]) const;
  bool erase_edges(bContext *C, Span<int64_t> edges, std::string &error);
  bool has_transform_selection() const;
  bool supports_transform_preview() const;
  bool transform_selection(bContext *C, const double4x4 &matrix, bool preview, std::string &error);
  void restore_transform(bContext *C);
};

struct MeshContact {
  int edge_index = -1;
  double parameter = 0;
  double3 position;
};

/** Add a wire and optional loose points to the active editable mesh. */
bool mesh_commit(Object &object,
                 Span<double3> points,
                 bool closed,
                 Span<double3> loose_points,
                 Span<MeshContact> contacts,
                 bool weld,
                 bool split_faces,
                 float weld_distance,
                 std::string &error);
}  // namespace blender::ed::exact_drawing
