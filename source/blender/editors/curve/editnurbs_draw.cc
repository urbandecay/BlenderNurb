/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 * Click drawing and construction overlays ported from radCAD.
 */

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include "BKE_context.hh"
#include "BKE_editmesh.hh"
#include "BKE_layer.hh"
#include "BKE_nurbs_construct.hh"
#include "BKE_nurbs_edit.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_nurbs_mesh.hh"
#include "BKE_nurbs_tessellate.hh"
#include "BKE_nurbs_topology_edit.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"
#include "BKE_unit.hh"
#include "BLI_listbase.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_rotation.hh"
#include "BLI_math_vector.h"
#include "BLI_math_vector.hh"
#include "BLT_translation.hh"
#include "bmesh.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_userdef_types.h"
#include "DNA_workspace_types.h"
#include "ED_gizmo_utils.hh"
#include "ED_mesh.hh"
#include "ED_mesh_sketch.hh"
#include "ED_numinput.hh"
#include "ED_nurbs.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_transform_snap_object_context.hh"
#include "ED_view3d.hh"
#include "GPU_immediate.hh"
#include "GPU_state.hh"
#include "MEM_guardedalloc.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface.hh"
#include "UI_resources.hh"
#include "WM_api.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"
#include "curve_intern.hh"
#include "exact_drawing.hh"
#include "mesh_sketch_annotations.hh"
#include "mesh_sketch_preferences.hh"

namespace blender {
namespace {
using namespace bke::nurbs;
using bke::nurbs::evaluate_curve;

/* Bind the const-reference constructor explicitly. Some bundled static C++ runtimes do
 * not provide the C++20 rvalue constructor; resolving that overload from a graphics driver's
 * shared runtime mixes ownership of its non-heap classic locale with this executable. */
class DrawingInput : public std::istringstream {
 public:
  explicit DrawingInput(const std::string &text) : std::istringstream(text) {}
};

struct NativeCenter {
  Object *object;
  double3 position;
  float3 normal;
  eSnapMode type;
};

enum class DrawNumericMode : uint8_t {
  Automatic,
  Length,
  Radius,
  Diameter,
  Sagitta,
  Angle,
  Segments,
  Width,
  Height,
};

struct RotationTarget {
  Object *object;
  BMesh *bmesh;
  double4x4 to_world;
  double4x4 to_local;
  Vector<std::pair<BMVert *, float3>> vertices;
};

struct DrawMeasurement {
  const char *label;
  double value;
  bool angle = false;
};

struct DrawData {
  std::unique_ptr<ed::exact_drawing::Source> source;
  ARegion *region = nullptr;
  std::string tool_id;
  ViewOpsData *navigation = nullptr;
  void *draw_handle = nullptr;
  ed::transform::SnapObjectContext *snap = nullptr;
  Vector<NativeCenter> centers;
  Vector<Object *> center_objects;
  eSnapMode cached_center_modes = SCE_SNAP_TO_NONE;
  Vector<double3> points;
  Vector<int64_t> point_vertices;
  int64_t current_vertex = 0;
  Vector<float3> wire;
  double3 current = double3(0);
  eSnapMode snap_type = SCE_SNAP_TO_NONE;
  float3 plane_origin, plane_normal;
  int axis = -1;
  std::optional<float3> shift_direction;
  std::optional<float3> line_preview_axis;
  float3 face_normal = float3(0, 0, 1);
  bool locked = true;
  bool spline = false;
  bool rotate = false;
  bool rotation_committed = false;
  double rotation_applied = 0;
  float3 rotation_axis_applied = float3(0);
  std::string rotation_error;
  Vector<RotationTarget> rotation_targets;
  int shape = 0; /* 1 ellipse, 2 polygon, 3 rectangle. */
  int shape_mode = 0;
  bool square = false;
  bool keep_foci = false;
  std::optional<double> width, height;
  Vector<double3> shape_points;
  int arc_mode = -1;
  bool circle = false;
  bool circle_input_radius = false;
  bool arc_compass_shift_left = false;
  bool arc_compass_shift_right = false;
  bool arc_compass_locked = false;
  DrawNumericMode numeric_mode = DrawNumericMode::Automatic;
  bool numeric_applying = false;
  bool numeric_hold = false;
  std::string numeric_label;
  int circle_solution = 0;
  bool circle_tangent_valid = false;
  double3 circle_solution_seed = double3(0);
  Vector<Vector<const ed::exact_drawing::Edge *>> circle_chains;
  Vector<double3> circle_contacts;
  Vector<ed::exact_drawing::MeshContact, 3> mesh_circle_contacts;
  double3 circle_center = double3(0);
  Vector<Vector<float3>> circle_curve_overlays;
  float3 arc_reference_normal = float3(0, 0, 1);
  bool arc_perpendicular = false;
  int arc_vertical_axis = -1;
  bool arc_free = false;
  double arc_previous_angle = 0;
  double arc_accumulated = 0;
  double arc_sweep = 0;
  double arc_compass_rotation = 0;
  double arc_compass_locked_rotation = 0;
  double arc_radius = 0;
  bool arc_valid = false;
  Vector<float3> arc_markers;
  Vector<DrawMeasurement, 2> measurements;
  const char *status_prompt = nullptr;
  const char *preview_error = nullptr;
  NumInput num{};
  double4x4 inverse;
};

namespace sketch = ed::mesh_sketch;

static const sketch::ToolPreferences *mesh_style(const DrawData &data)
{
  if (!data.source->mesh() && !data.rotate) {
    return nullptr;
  }
  const auto tool = data.rotate ? sketch::Tool::Rotate :
                    data.shape  ? sketch::Tool(int(sketch::Tool::Ellipse) + data.shape - 1) :
                    data.circle ? sketch::Tool::Circle :
                    data.arc_mode >= 0 ? sketch::Tool::Arc :
                                         sketch::Tool::Line;
  return &sketch::tool_preferences(tool, data.shape ? data.shape_mode : data.arc_mode);
}

static int measurement_precision(const DrawData &data)
{
  return data.source->mesh() || data.rotate ? sketch::global_preferences().decimal_precision : 3;
}

static double angle_increment(wmOperator *op, const DrawData &data)
{
  if (data.arc_mode == 0 && !data.circle) {
    if (const auto *style = mesh_style(data)) {
      return style->angle_increment;
    }
  }
  return RNA_float_get(op->ptr, "angle_increment");
}

static bool show_measurements(const wmOperator *op, const DrawData &data)
{
  if (const auto *style = mesh_style(data)) {
    return style->show_measurements;
  }
  return (!data.shape && data.arc_mode < 0) || RNA_boolean_get(op->ptr, "show_measurements");
}

static bool draw_handle_numeric_event(bContext *C, DrawData &data, const wmEvent *event)
{
  /* With no numeric entry active, Backspace undoes a construction point. NumInput's
   * empty-Backspace reset would otherwise consume that event and start a fake entry. */
  if (event->type == EVT_BACKSPACEKEY && data.numeric_mode == DrawNumericMode::Automatic &&
      !hasNumInput(&data.num))
    return false;
  return handleNumInput(C, &data.num, event);
}

static bool is_spline(const wmOperator *op)
{
  return STREQ(op->type->idname, "CURVE_OT_draw_spline");
}

static bool is_arc(const wmOperator *op)
{
  return STREQ(op->type->idname, "CURVE_OT_draw_arc");
}

static bool is_rotate(const wmOperator *op)
{
  return STREQ(op->type->idname, "VIEW3D_OT_mesh_sketch_rotate");
}

static bool is_circle(const wmOperator *op)
{
  return STREQ(op->type->idname, "CURVE_OT_draw_circle");
}

static bool exact_draw_poll(bContext *C);

static int shape_type(const wmOperator *op)
{
  return STREQ(op->type->idname, "CURVE_OT_draw_ellipse")   ? 1 :
         STREQ(op->type->idname, "CURVE_OT_draw_polygon")   ? 2 :
         STREQ(op->type->idname, "CURVE_OT_draw_rectangle") ? 3 :
                                                              0;
}

static int draw_segment_minimum(
    const bool analytic, const bool mesh, const bool circle, const int shape, const int arc_mode)
{
  if (shape == 1 || circle) {
    return mesh ? 3 : analytic ? 1 : 4;
  }
  if (shape == 2) {
    return 3;
  }
  if (shape == 3) {
    return 4;
  }
  if (arc_mode >= 0) {
    return analytic || mesh ? 1 : 0;
  }
  return 1;
}

static void draw_clamp_segment_count(wmOperator *op, const bool analytic, const bool mesh = false)
{
  if (!is_spline(op) && !is_arc(op) && !is_circle(op) && !shape_type(op)) {
    return;
  }
  const bool circle = is_circle(op);
  const int shape = shape_type(op);
  const int arc_mode = is_arc(op) || circle ? RNA_enum_get(op->ptr, "mode") : -1;
  const int minimum = draw_segment_minimum(analytic, mesh, circle, shape, arc_mode);
  RNA_int_set(op->ptr,
              "preview_points",
              std::clamp(RNA_int_get(op->ptr, "preview_points"), minimum, 256));
}

static double arc_sweep_get(wmOperator *op)
{
  const double value = RNA_float_get(op->ptr, "sweep");
  DrawingInput input(RNA_string_get(op->ptr, "sweep_exact"));
  double exact;
  if ((input >> exact) && std::isfinite(exact) && float(exact) == float(value)) {
    return exact;
  }
  return std::abs(value) == float(2 * M_PI) ? std::copysign(2 * M_PI, value) : value;
}

/* Construct in world coordinates, then transform the rational coefficients to object space.
 * This preserves a circular world-space arc even under nonuniform object scale and shear. */
static OwnedCurve arc_support(const Span<double3> points,
                              const int mode,
                              const double3 &normal,
                              const double sweep,
                              const double4x4 &inverse,
                              std::string &error)
{
  if (points.size() != (mode == 0 ? 2 : 3)) {
    error = "Place the arc construction points";
    return nullptr;
  }
  OwnedCurve curve;
  if (mode == 0) {
    const double3 radial = points[1] - points[0];
    double3 n = math::normalize(normal);
    /* Viewport plane normals are floats. Remove only their storage roundoff along the radius. */
    if (math::length_squared(radial) > 0 && std::abs(math::dot(math::normalize(radial), n)) < 1e-6)
    {
      n = math::normalize(n - radial * (math::dot(radial, n) / math::length_squared(radial)));
    }
    curve = circular_arc(points[0], points[1], n, sweep, &error);
  }
  else {
    double3 through = points[2];
    if (mode == 1) {
      const double3 chord = points[1] - points[0];
      const double3 side = math::normalize(math::cross(normal, chord));
      const double3 midpoint = (points[0] + points[1]) / 2;
      through = midpoint + side * math::dot(through - midpoint, side);
    }
    curve = circular_arc_through_points(points[0], through, points[1], &error);
  }
  if (curve) {
    for (int i = 0; i < curve->points_num; i++) {
      const double3 local = math::transform_point(inverse, double3(curve->points[i].position));
      std::copy_n(&local.x, 3, curve->points[i].position);
    }
  }
  return curve;
}

/* RCAD circle construction inputs become an exact closed rational support. */
static OwnedCurve circle_support(const Span<double3> points,
                                 const int mode,
                                 const double3 &normal,
                                 const double4x4 &inverse,
                                 std::string &error)
{
  if (points.size() != (mode == 2 ? 3 : 2)) {
    error = "Place the circle construction points";
    return nullptr;
  }
  double3 center = points[0], start = points[1], n = normal;
  if (mode == 1) {
    center = (points[0] + points[1]) / 2;
    start = points[0];
  }
  else if (mode == 2) {
    const double3 a = points[1] - points[0], b = points[2] - points[0];
    const double3 cross = math::cross(a, b);
    const double area_squared = math::length_squared(cross);
    if (area_squared <= 1e-20 * math::length_squared(a) * math::length_squared(b)) {
      error = "Place three distinct, noncollinear circle points";
      return nullptr;
    }
    center += (math::length_squared(a) * math::cross(b, cross) +
               math::length_squared(b) * math::cross(cross, a)) /
              (2 * area_squared);
    start = points[0];
    n = math::normalize(cross);
  }
  const std::array<double3, 2> radius = {center, start};
  return arc_support(radius, 0, n, 2 * M_PI, inverse, error);
}

/* Convert a geometric angle to the parameter of our four rational quadratic
 * quarter spans. Uniform parameters are not uniformly spaced circle angles. */
static double circle_parameter_at_angle(const double angle)
{
  if (angle >= 2 * M_PI) {
    return 0;
  }
  const int quarter = std::clamp(int(angle / (M_PI / 2)), 0, 3);
  const double local_angle = angle - quarter * (M_PI / 2);
  const double sine = std::sin(local_angle / 2);
  const double t = sine / (sine + std::sin((M_PI / 2 - local_angle) / 2));
  return (quarter + t) / 4;
}

static double drawing_angle(double parameter, double sweep);

static Vector<double> mesh_circle_contact_divisions(const Span<double> contacts, const int count)
{
  const double turn = 2 * M_PI;
  Vector<double, 3> angles;
  for (const double t : contacts) {
    angles.append(drawing_angle(t, turn));
  }
  Vector<double, 3> widths;
  Vector<int, 3> divisions;
  Vector<double, 3> remainder;
  Vector<int, 3> order;
  const int extra = std::max(0, count - int(angles.size()));
  int unassigned = extra;
  for (const int i : angles.index_range()) {
    const double next = i + 1 < angles.size() ? angles[i + 1] : angles.first() + turn;
    const double width = next - angles[i];
    const double estimate = extra * width / turn;
    const int assigned = int(estimate);
    widths.append(width);
    divisions.append(1 + assigned);
    remainder.append(estimate - assigned);
    order.append(i);
    unassigned -= assigned;
  }
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    if (remainder[a] != remainder[b]) {
      return remainder[a] > remainder[b];
    }
    if (widths[a] != widths[b]) {
      return widths[a] > widths[b];
    }
    return a < b;
  });
  for (int i = 0; i < unassigned; i++) {
    divisions[order[i]]++;
  }
  Vector<double> parameters;
  for (const int i : angles.index_range()) {
    for (int j = 0; j < divisions[i]; j++) {
      const double angle = angles[i] + widths[i] * j / divisions[i];
      parameters.append(circle_parameter_at_angle(std::fmod(angle, turn)));
    }
  }
  return parameters;
}

/* Preview and commit use exactly the same source parameter divisions. Optional
 * tangency contacts are replay data; the regular divisions follow Segments. */
static std::optional<Vector<double>> circle_divisions(wmOperator *op, const bool mesh = false)
{
  Vector<double> parameters;
  const int count = RNA_int_get(op->ptr, "preview_points");
  if (RNA_enum_get(op->ptr, "mode") >= 3 && RNA_boolean_get(op->ptr, "anchor_tangent_markers")) {
    DrawingInput input(RNA_string_get(op->ptr, "tangent_parameters"));
    double t;
    int contacts = 0;
    while (input >> t) {
      if (!std::isfinite(t) || t < 0 || t >= 1 || ++contacts > 3) {
        return std::nullopt;
      }
      parameters.append(t);
    }
    if (!input.eof()) {
      return std::nullopt;
    }
  }
  const bool redistribute = mesh && !parameters.is_empty();
  if (!redistribute) {
    for (int i = 0; i < count; i++) {
      parameters.append(circle_parameter_at_angle(2 * M_PI * i / count));
    }
  }
  if (redistribute) {
    for (double &t : parameters) {
      if (1 - t <= 1e-10) {
        t = 0;
      }
    }
  }
  std::sort(parameters.begin(), parameters.end());
  Vector<double> unique;
  for (const double t : parameters) {
    if ((unique.is_empty() || t - unique.last() > 1e-10) && 1 - t > 1e-10) {
      unique.append(t);
    }
  }
  if (redistribute) {
    return mesh_circle_contact_divisions(unique, count);
  }
  return unique;
}

/* Convert an absolute swept angle to the parameter of an exact rational arc.
 * Its constructor uses equal-angle quadratic spans, but their parameter speed
 * is not constant. */
static double arc_parameter_at_angle(const NurbsCurveGeometry &support, const double angle)
{
  const int spans = (support.points_num - 1) / 2;
  const double span_angle = 2 * std::acos(std::clamp(support.points[1].weight, 0.0, 1.0));
  if (angle >= span_angle * spans) {
    return 1;
  }
  if (span_angle < 1e-8) {
    return angle / (span_angle * spans);
  }
  const double span_position = angle / span_angle;
  const int span = std::clamp(int(span_position), 0, spans - 1);
  const double local_angle = angle - span * span_angle;
  const double a = std::sin(local_angle / 2);
  const double b = std::sin((span_angle - local_angle) / 2);
  return (span + a / (a + b)) / spans;
}

/* Center Arc keeps its initial count of segments distributed across the sweep
 * until count * 90 degrees. Once that window is complete, the NURBS quarter
 * points stay in place and later quarter points are added as the sweep grows. */
static Vector<double> arc_divisions(const NurbsCurveGeometry &support,
                                    const int count,
                                    const bool center_arc)
{
  const int spans = (support.points_num - 1) / 2;
  const double span_angle = 2 * std::acos(std::clamp(support.points[1].weight, 0.0, 1.0));
  const double total_angle = spans * span_angle;
  const int segments = std::max(0, count);
  Vector<double> parameters;
  parameters.append(0);

  const bool quarter_steps = segments == 0 ||
                             (center_arc && total_angle > segments * (M_PI / 2) + 1e-10);
  if (quarter_steps) {
    for (double angle = M_PI / 2; angle < total_angle - 1e-10; angle += M_PI / 2) {
      parameters.append(arc_parameter_at_angle(support, angle));
    }
  }
  else {
    for (int i = 1; i < segments; i++) {
      parameters.append(arc_parameter_at_angle(support, total_angle * i / segments));
    }
  }
  parameters.append(1);
  return parameters;
}

static wmOperatorStatus arc_exec(bContext *C, wmOperator *op);
static wmOperatorStatus shape_exec(bContext *C, wmOperator *op);
static void shape_preview(wmOperator *op);
static void arc_update(bContext *C, wmOperator *op, const wmEvent *event);
static void circle_update(wmOperator *op);
static void draw_apply_segment_input(wmOperator *op);
static std::array<double3, 2> arc_plane_axes(const double3 &normal);

static OwnedCurve draw_support(const Span<double3> points,
                               const bool spline,
                               const bool cv,
                               const int degree,
                               std::string &error)
{
  if (points.size() < 2 || points.size() > 256) {
    error = "Place between 2 and 256 points";
    return nullptr;
  }
  const int p = spline ? std::min<int>(degree, points.size() - 1) : 1;
  if (spline && !cv) {
    Vector<CurveFitPoint> fit;
    double length = 0;
    fit.append({0, points[0]});
    for (int i = 1; i < points.size(); i++) {
      length += math::distance(points[i - 1], points[i]);
      fit.append({length, points[i]});
    }
    if (length <= 0) {
      error = "Points must be distinct";
      return nullptr;
    }
    for (auto &point : fit) {
      point.parameter /= length;
    }
    CurveFitOptions options;
    double scale = 1;
    for (const auto &point : points) {
      scale = std::max(scale, double(math::length(point)));
    }
    options.max_point_error = scale * 1e-10;
    auto result = interpolate_freeform_curve(fit, p, options, &error);
    return result ? std::move(result->curve) : nullptr;
  }
  OwnedCurve curve(MEM_new<NurbsCurveGeometry>(__func__));
  curve->order = p + 1;
  curve->points_num = points.size();
  curve->knots_num = points.size() + p + 1;
  curve->points = MEM_new_array<NurbsControlPoint>(curve->points_num, __func__);
  curve->knots = MEM_new_array<double>(curve->knots_num, __func__);
  for (const int i : points.index_range()) {
    std::copy_n(&points[i].x, 3, curve->points[i].position);
  }
  for (int i = 0; i < curve->knots_num; i++) {
    curve->knots[i] = i <= p ? 0 : i >= points.size() ? 1 : double(i - p) / (points.size() - p);
  }
  return curve;
}

/* Analytic drawing support uses the same construction gestures and replay parameters as
 * the established tools. Only this compatibility parameter is normalized; the solid source
 * stores real angular intervals and closed-form line/conic coefficients. */
struct DrawingSupport {
  std::function<std::optional<ed::exact_drawing::Point>(double)> sample;
  std::optional<solid::Curve> analytic;
  double sweep = 0;
  int spans = 0;
};
static solid::Vec3 kernel_point(const double3 &p)
{
  return {p.x, p.y, p.z};
}
static double3 host_point(const solid::Vec3 &p)
{
  return {p.x, p.y, p.z};
}
static double drawing_angle(const double parameter, const double sweep)
{
  const int spans = std::max(1, int(std::ceil(std::abs(sweep) / (M_PI / 2))));
  const double angle = std::abs(sweep) / spans;
  const double position = std::clamp(parameter, 0.0, 1.0) * spans;
  const int span = std::min(int(position), spans - 1);
  const double t = position - span;
  return std::copysign(
      span * angle + 2 * std::atan2(t * std::sin(angle / 2), 1 - t + t * std::cos(angle / 2)),
      sweep);
}
static std::optional<ed::exact_drawing::Point> evaluate_curve(const DrawingSupport &support,
                                                              double t,
                                                              std::string * = nullptr)
{
  return support.sample(t);
}
static std::unique_ptr<DrawingSupport> analytic_support(solid::Curve curve, double sweep)
{
  auto result = std::make_unique<DrawingSupport>();
  result->analytic = curve;
  result->sweep = sweep;
  result->spans = std::max(1, int(std::ceil(std::abs(sweep) / (M_PI / 2))));
  result->sample = [curve, sweep](double t) -> std::optional<ed::exact_drawing::Point> {
    return ed::exact_drawing::Point{host_point(solid::evaluate(curve, drawing_angle(t, sweep)))};
  };
  return result;
}
static std::unique_ptr<DrawingSupport> native_support(OwnedCurve support)
{
  if (!support)
    return {};
  auto result = std::make_unique<DrawingSupport>();
  if (support->points_num >= 3 && support->order == 3) {
    result->spans = (support->points_num - 1) / 2;
    result->sweep = (support->points_num - 1) *
                    std::acos(std::clamp(support->points[1].weight, 0.0, 1.0));
  }
  std::shared_ptr<NurbsCurveGeometry> owner(std::move(support));
  result->sample = [owner](double t) -> std::optional<ed::exact_drawing::Point> {
    const auto p = bke::nurbs::evaluate_curve(*owner, t);
    return p ? std::optional<ed::exact_drawing::Point>(ed::exact_drawing::Point{p->position}) :
               std::nullopt;
  };
  return result;
}
static std::unique_ptr<DrawingSupport> drawing_arc(const bool analytic,
                                                   const Span<double3> points,
                                                   const int mode,
                                                   const double3 &normal,
                                                   const double sweep,
                                                   const double4x4 &inverse,
                                                   std::string &error)
{
  if (!analytic)
    return native_support(arc_support(points, mode, normal, sweep, inverse, error));
  if (points.size() != (mode == 0 ? 2 : 3)) {
    error = "Place the arc construction points";
    return {};
  }
  std::optional<solid::Curve> curve;
  double total = sweep;
  if (mode == 0)
    curve = solid::circle(
        kernel_point(points[0]), kernel_point(points[1]), kernel_point(normal), &error);
  else {
    double3 through = points[2];
    if (mode == 1) {
      const double3 side = math::normalize(math::cross(normal, points[1] - points[0]));
      const double3 midpoint = (points[0] + points[1]) / 2;
      through = midpoint + side * math::dot(through - midpoint, side);
    }
    curve = solid::circle_through(
        kernel_point(points[0]), kernel_point(through), kernel_point(points[1]), &error);
    if (curve) {
      const solid::Vec3 radial = kernel_point(points[1]) - curve->origin;
      total = std::atan2(solid::dot(radial, curve->v), solid::dot(radial, curve->u));
      if (total <= 0)
        total += 2 * M_PI;
    }
  }
  if (!curve || !std::isfinite(total) || std::abs(total) < 1e-12 || std::abs(total) > 64 * M_PI) {
    if (error.empty())
      error = "Arc sweep must be finite and nonzero";
    return {};
  }
  curve->origin = kernel_point(math::transform_point(inverse, host_point(curve->origin)));
  curve->u = kernel_point(math::transform_direction(inverse, host_point(curve->u)));
  curve->v = kernel_point(math::transform_direction(inverse, host_point(curve->v)));
  return analytic_support(*curve, total);
}
static std::unique_ptr<DrawingSupport> drawing_circle(const bool analytic,
                                                      const Span<double3> points,
                                                      const int mode,
                                                      const double3 &normal,
                                                      const double4x4 &inverse,
                                                      std::string &error)
{
  if (!analytic)
    return native_support(circle_support(points, mode, normal, inverse, error));
  if (points.size() != (mode == 2 ? 3 : 2)) {
    error = "Place the circle construction points";
    return {};
  }
  double3 center = points[0], start = points[1], n = normal;
  if (mode == 1) {
    center = (points[0] + points[1]) / 2;
    start = points[0];
  }
  else if (mode == 2) {
    const auto c = solid::circle_through(
        kernel_point(points[0]), kernel_point(points[1]), kernel_point(points[2]), &error);
    if (!c)
      return {};
    center = host_point(c->origin);
    start = points[0];
    n = math::normalize(math::cross(host_point(c->u), host_point(c->v)));
  }
  const std::array<double3, 2> radius = {center, start};
  return drawing_arc(true, radius, 0, n, 2 * M_PI, inverse, error);
}
static std::unique_ptr<DrawingSupport> drawing_path(const bool analytic,
                                                    const Span<double3> points,
                                                    const bool spline,
                                                    const bool cv,
                                                    const int degree,
                                                    std::string &error)
{
  if (!analytic)
    return native_support(draw_support(points, spline, cv, degree, error));
  if (spline || points.size() < 2 || points.size() > 256) {
    error = spline ? "Freeform splines belong to the separate NURBS tools" :
                     "Place between 2 and 256 points";
    return {};
  }
  auto result = std::make_unique<DrawingSupport>();
  result->sample =
      [points = Vector<double3>(points)](double t) -> std::optional<ed::exact_drawing::Point> {
    const double position = std::clamp(t, 0.0, 1.0) * (points.size() - 1);
    const int i = std::min(int(position), int(points.size() - 2));
    return ed::exact_drawing::Point{math::interpolate(points[i], points[i + 1], position - i)};
  };
  return result;
}
static Vector<double> arc_divisions(const DrawingSupport &support,
                                    const int count,
                                    const bool center_arc)
{
  const double total = std::abs(support.sweep);
  const int segments = support.analytic ? std::max(1, count) : std::max(0, count);
  Vector<double> result;
  result.append(0);
  const bool quarter = !support.analytic &&
                       (segments == 0 ||
                        (center_arc && total > segments * (M_PI / 2) + 1e-10));
  auto parameter = [&](double angle) {
    const int spans = support.spans ? support.spans :
                                      std::max(1, int(std::ceil(total / (M_PI / 2))));
    const double a = total / spans;
    const int span = std::min(int(angle / a), spans - 1);
    const double local = angle - span * a;
    const double x = std::sin(local / 2), y = std::sin((a - local) / 2);
    return (span + x / (x + y)) / spans;
  };
  if (quarter) {
    for (double a = M_PI / 2; a < total - 1e-10; a += M_PI / 2)
      result.append(parameter(a));
  }
  else
    for (int i = 1; i < segments; ++i)
      result.append(parameter(total * i / segments));
  result.append(1);
  return result;
}

static Vector<double3> read_points(wmOperator *op)
{
  Vector<double3> points;
  DrawingInput input(RNA_string_get(op->ptr, "points"));
  double3 point;
  while (input >> point.x >> point.y >> point.z) {
    points.append(point);
  }
  return points;
}

static void ensure_native_centers(bContext *C, DrawData &data, const eSnapMode modes)
{
  const eSnapMode missing = eSnapMode(
      modes & (SCE_SNAP_TO_FACE_MIDPOINT | SCE_SNAP_TO_EDGE_MIDPOINT) & ~data.cached_center_modes);
  if (missing == SCE_SNAP_TO_NONE) {
    return;
  }
  data.cached_center_modes |= missing;
  ViewLayer *layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*CTX_data_main(C), CTX_data_scene(C), layer);
  for (Base &base : *BKE_view_layer_object_bases_get(layer)) {
    Object *object = base.object;
    if (!BASE_VISIBLE(CTX_wm_view3d(C), &base))
      continue;
    if (object->type == OB_MESH && id_cast<const Mesh *>(object->data)->solid_storage) {
      const auto source = bke::solid_host::read(*id_cast<const Mesh *>(object->data));
      if (!source)
        continue;
      const double4x4 transform(object->object_to_world());
      data.center_objects.append_non_duplicates(object);
      if (missing & SCE_SNAP_TO_EDGE_MIDPOINT) {
        for (const auto &edge : source->model->edges) {
          const auto &curve = *solid::curve(*source->model, edge.curve);
          /* Arc-length midpoint on the analytic world curve, including nonuniform scale. */
          auto length_to = [&](double t) {
            double length = 0;
            auto previous = math::transform_point(transform,
                                                  host_point(solid::evaluate(curve, edge.start)));
            for (int i = 1; i <= 128; ++i) {
              const auto p = math::transform_point(
                  transform,
                  host_point(solid::evaluate(curve, edge.start + (t - edge.start) * i / 128)));
              length += math::distance(previous, p);
              previous = p;
            }
            return length;
          };
          const double half = length_to(edge.end) / 2;
          double a = 0, b = 1;
          for (int i = 0; i < 32; ++i) {
            const double m = (a + b) / 2;
            if (length_to(edge.start + (edge.end - edge.start) * m) < half)
              a = m;
            else
              b = m;
          }
          const auto p = math::transform_point(
              transform,
              host_point(
                  solid::evaluate(curve, edge.start + (edge.end - edge.start) * (a + b) / 2)));
          data.centers.append({object, p, float3(0), SCE_SNAP_TO_EDGE_MIDPOINT});
        }
      }
      if (missing & SCE_SNAP_TO_FACE_MIDPOINT) {
        if (const auto display = solid::tessellate(*source->model, 128)) {
          for (const auto &face : source->model->faces) {
            const auto &surface = *solid::surface(*source->model, face.surface);
            if (surface.kind == solid::SurfaceKind::Extrusion) {
              const auto &curve = *solid::curve(*source->model, surface.curve);
              const double t = (surface.start + surface.end) / 2;
              const auto center = solid::evaluate(curve, t) + surface.u * 0.5;
              const auto tangent = math::transform_direction(transform,
                                                             host_point(solid::tangent(curve, t)));
              const auto sweep = math::transform_direction(transform, host_point(surface.u));
              const auto normal = math::normalize(math::cross(
                                      tangent * (surface.end - surface.start), sweep)) *
                                  face.orientation;
              data.centers.append({object,
                                   math::transform_point(transform, host_point(center)),
                                   float3(normal),
                                   SCE_SNAP_TO_FACE_MIDPOINT});
              continue;
            }
            if (surface.kind == solid::SurfaceKind::Cone) {
              const auto &curve = *solid::curve(*source->model, surface.curve);
              const double t = (surface.start + surface.end) / 2;
              const auto base = solid::evaluate(curve, t);
              const auto center = (base + surface.origin) * 0.5;
              const auto tangent = math::transform_direction(transform,
                                                             host_point(solid::tangent(curve, t)));
              const auto generator = math::transform_direction(
                  transform, host_point(surface.origin - base));
              const auto normal = math::normalize(math::cross(tangent, generator)) *
                                  face.orientation;
              data.centers.append({object,
                                   math::transform_point(transform, host_point(center)),
                                   float3(normal),
                                   SCE_SNAP_TO_FACE_MIDPOINT});
              continue;
            }
            const double3 reference = math::normalize(
                math::cross(math::transform_direction(transform, host_point(surface.u)),
                            math::transform_direction(transform, host_point(surface.v))));
            double area = 0;
            double3 center(0), normal(0);
            for (size_t i = 0; i < display->polygons.size(); ++i) {
              if (display->face_source[i] != face.id)
                continue;
              const auto &polygon = display->polygons[i];
              for (size_t j = 1; j + 1 < polygon.size(); ++j) {
                const auto a = math::transform_point(transform,
                                                     host_point(display->positions[polygon[0]]));
                const auto b = math::transform_point(transform,
                                                     host_point(display->positions[polygon[j]]));
                const auto c = math::transform_point(
                    transform, host_point(display->positions[polygon[j + 1]]));
                const auto cross = math::cross(b - a, c - a);
                const double weight = math::dot(cross, reference);
                area += weight;
                center += (a + b + c) * (weight / 3);
                normal += cross;
              }
            }
            if (std::abs(area) > 0)
              data.centers.append({object,
                                   center / area,
                                   float3(math::normalize(normal)),
                                   SCE_SNAP_TO_FACE_MIDPOINT});
          }
        }
      }
      continue;
    }
    if (!ELEM(object->type, OB_CURVES_LEGACY, OB_SURF))
      continue;
    const auto captured = curve_eval_source_capture(*id_cast<Curve *>(object->data));
    const NurbsGeometry *geometry = object == &data.source->object() ?
                                        data.source->legacy_geometry() :
                                    captured && captured->snapshot ?
                                        &captured->snapshot->geometry() :
                                        nullptr;
    if (!geometry) {
      continue;
    }
    if (!data.center_objects.contains(object)) {
      data.center_objects.append(object);
    }
    const double4x4 transform(object->object_to_world());
    if (missing & SCE_SNAP_TO_EDGE_MIDPOINT) {
      for (const auto &edge : geometry->edges) {
        for (const auto &curve : geometry->curves) {
          if (curve.id != edge.curve_id) {
            continue;
          }
          const auto point = curve_length_midpoint(
              curve, double2(edge.parameter_range), transform);
          if (point) {
            data.centers.append({object, *point, float3(0), SCE_SNAP_TO_EDGE_MIDPOINT});
          }
          break;
        }
      }
    }
    if ((missing & SCE_SNAP_TO_FACE_MIDPOINT) && !geometry->faces.is_empty()) {
      const auto preview = tessellate_surfaces(
          *geometry, curve_preview_options(*id_cast<Curve *>(object->data)));
      if (!preview) {
        continue;
      }
      for (const auto &face : geometry->faces) {
        for (const auto &surface : geometry->surfaces) {
          if (surface.id != face.surface_id) {
            continue;
          }
          const auto center = surface_area_center(surface, face.id, *preview, transform);
          if (center) {
            const auto d = evaluate_surface_differential(surface, center->parameter);
            float3 normal(0);
            if (d) {
              normal = float3(math::normalize(
                  math::cross(math::transform_direction(transform, d->tangent_u),
                              math::transform_direction(transform, d->tangent_v))));
            }
            data.centers.append({object, center->position, normal, SCE_SNAP_TO_FACE_MIDPOINT});
          }
          break;
        }
      }
    }
  }
}

static bool center_target_allowed(const bContext *C,
                                  const Object &object,
                                  const Object &active,
                                  const eSnapTargetOP flags)
{
  if ((flags & SCE_SNAP_TARGET_NOT_ACTIVE) && &object == &active) {
    return false;
  }
  const bool edited = object.mode & OB_MODE_EDIT;
  if ((flags & SCE_SNAP_TARGET_NOT_EDITED) && edited && &object != &active) {
    return false;
  }
  if ((flags & SCE_SNAP_TARGET_NOT_NONEDITED) && !edited) {
    return false;
  }
  if (flags & SCE_SNAP_TARGET_ONLY_SELECTABLE) {
    const Base *base = BKE_view_layer_base_find(CTX_data_view_layer(C),
                                                const_cast<Object *>(&object));
    if (!base || !(base->flag & BASE_SELECTABLE)) {
      return false;
    }
  }
  return true;
}

static std::optional<float3> draw_constraint_axis(const DrawData &data)
{
  if (data.arc_free) {
    return std::nullopt;
  }
  if (data.axis == 3) {
    if (math::length_squared(data.face_normal) > 1e-12f) {
      return math::normalize(data.face_normal);
    }
    return std::nullopt;
  }
  if (data.axis >= 0) {
    float3 axis(0.0f);
    axis[data.axis] = 1.0f;
    return axis;
  }
  if (data.shift_direction && math::length_squared(*data.shift_direction) > 1e-12f) {
    return math::normalize(*data.shift_direction);
  }
  return std::nullopt;
}

static double3 constrain_to_axis(const double3 &anchor,
                                 const double3 &position,
                                 const float3 &axis)
{
  const double3 direction(axis);
  return anchor + direction * math::dot(position - anchor, direction);
}

static bool position_on_draw_constraint(const DrawData &data,
                                        const double3 &position,
                                        const std::optional<float3> &axis_override = std::nullopt)
{
  if (data.points.is_empty() || (data.arc_mode >= 0 && data.points.size() == 2)) {
    return true;
  }
  const std::optional<float3> axis = axis_override ? axis_override : draw_constraint_axis(data);
  if (!axis) {
    return true;
  }
  const double3 anchor = data.points.last();
  const double3 projected = constrain_to_axis(anchor, position, *axis);
  const double tolerance = 1e-6 * std::max(1.0, math::distance(anchor, position));
  return math::distance(projected, position) <= tolerance;
}

static std::optional<float3> infer_axis_from_cursor(const ARegion &region,
                                                    const float2 &mouse,
                                                    const double3 &start,
                                                    const float tolerance)
{
  float2 start_screen;
  if (ED_view3d_project_float_global(&region, float3(start), start_screen, V3D_PROJ_TEST_NOP) !=
      V3D_PROJ_RET_OK)
  {
    return std::nullopt;
  }
  float2 screen_direction = mouse - start_screen;
  if (math::length_squared(screen_direction) < 1.0f) {
    return std::nullopt;
  }
  screen_direction = math::normalize(screen_direction);

  const float3 axes[3] = {float3(1, 0, 0), float3(0, 1, 0), float3(0, 0, 1)};
  float best_alignment = -1.0f;
  std::optional<float3> best_axis;
  for (const float3 &axis : axes) {
    float2 axis_screen;
    if (ED_view3d_project_float_global(
            &region, float3(start + double3(axis)), axis_screen, V3D_PROJ_TEST_NOP) !=
        V3D_PROJ_RET_OK)
    {
      continue;
    }
    float2 projected_axis = axis_screen - start_screen;
    if (math::length_squared(projected_axis) < 1e-8f) {
      continue;
    }
    projected_axis = math::normalize(projected_axis);
    const float alignment = std::abs(math::dot(screen_direction, projected_axis));
    if (alignment > best_alignment) {
      best_alignment = alignment;
      best_axis = axis;
    }
  }
  if (best_alignment < std::cos(tolerance * float(M_PI) / 180.0f)) {
    return std::nullopt;
  }
  return best_axis;
}

static bool solid_drawing_commit(bContext *C, wmOperator *op, int kind, std::string &error);
static bool mesh_drawing_commit(bContext *C, wmOperator *op, std::string &error);

static wmOperatorStatus draw_exec(bContext *C, wmOperator *op)
{
  if (shape_type(op)) {
    return shape_exec(C, op);
  }
  if (is_arc(op) || is_circle(op)) {
    return arc_exec(C, op);
  }
  std::string error;
  if (ed::exact_drawing::mesh_edit_poll(C)) {
    if (!mesh_drawing_commit(C, op, error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  else if (ed::solid_editor::edit_poll(C)) {
    if (!solid_drawing_commit(C, op, 0, error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  else {
    auto source = ed::nurbs::TopologyPreview::begin(C, &error);
    Vector<double3> points = read_points(op);
    if (source && !is_spline(op) && points.size() >= 2) {
      const double3 delta = points.last() - points[points.size() - 2];
      const double length = math::length(
          math::transform_direction(double4x4(source->object().object_to_world()), delta));
      const float requested = RNA_float_get(op->ptr, "segment_length");
      if (length > 0 && requested > 0 && requested != float(length)) {
        points.last() = points[points.size() - 2] + delta * (double(requested) / length);
      }
    }
    auto support = draw_support(points,
                                is_spline(op),
                                RNA_enum_get(op->ptr, "method") == 1,
                                RNA_int_get(op->ptr, "degree"),
                                error);
    if (!source || !support) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
    TopologyEditResult result;
    result.geometry.reset(geometry_copy(&source->source().geometry()));
    auto &geometry = *result.geometry;
    support->id = is_spline(op) ? geometry.next_id++ : 0;
    const int64_t curve_id = support->id;
    /* Every polyline corner is a source vertex. A spline has one authoritative support,
     * with source vertices at its ends; its coefficients remain curve data. */
    Vector<double> parameters;
    if (!is_spline(op)) {
      for (int i = 0; i < points.size(); i++) {
        parameters.append(double(i) / (points.size() - 1));
      }
    }
    else {
      const int segments = std::clamp(RNA_int_get(op->ptr, "preview_points"), 1, 256);
      for (int i = 0; i <= segments; i++) {
        parameters.append(double(i) / segments);
      }
    }
    Vector<int64_t> references;
    DrawingInput refs(RNA_string_get(op->ptr, "vertex_references"));
    int64_t ref;
    while (refs >> ref) {
      references.append(ref);
    }
    auto index = TopologyIndex::build(geometry);
    int64_t previous = 0;
    double previous_gap = 0;
    const bool closed_line = !is_spline(op) && points.size() > 3 &&
                             points.first() == points.last();
    for (const int i : parameters.index_range()) {
      const auto evaluated = evaluate_curve(*support, parameters[i], &error);
      if (!evaluated) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
      int64_t vertex_id;
      double gap = 0;
      const int point_index = is_spline(op) ? (i == 0                     ? 0 :
                                               i == parameters.size() - 1 ? points.size() - 1 :
                                                                            -1) :
                                              i;
      const NurbsTopologyVertex *anchor = point_index >= 0 && references.size() == points.size() &&
                                                  index ?
                                              index->vertex(references[point_index]) :
                                              nullptr;
      if (anchor && double3(anchor->position) == points[point_index]) {
        vertex_id = anchor->id;
        gap = math::distance(double3(anchor->position), evaluated->position);
        result.vertices.append(vertex_id);
      }
      else if (closed_line && i == parameters.size() - 1) {
        vertex_id = result.vertices.first();
      }
      else {
        auto *vertex = MEM_new<NurbsTopologyVertex>(__func__);
        vertex->id = geometry.next_id++;
        std::copy_n(&evaluated->position.x, 3, vertex->position);
        BLI_addtail(&geometry.vertices, vertex);
        result.vertices.append(vertex->id);
        vertex_id = vertex->id;
      }
      if (previous) {
        auto *edge = MEM_new<NurbsTopologyEdge>(__func__);
        edge->id = geometry.next_id++;
        edge->vertex_ids[0] = previous;
        edge->vertex_ids[1] = vertex_id;
        edge->curve_id = curve_id;
        edge->tolerance = std::max(previous_gap, gap);
        edge->parameter_range[0] = parameters[i - 1];
        edge->parameter_range[1] = parameters[i];
        if (!is_spline(op)) {
          auto segment = draw_support(points.as_span().slice(i - 1, 2), false, false, 1, error);
          segment->id = geometry.next_id++;
          edge->curve_id = segment->id;
          edge->parameter_range[0] = 0;
          edge->parameter_range[1] = 1;
          BLI_addtail(&geometry.curves, segment.release());
        }
        BLI_addtail(&geometry.edges, edge);
        result.edges.append(edge->id);
      }
      previous = vertex_id;
      previous_gap = gap;
    }
    if (is_spline(op)) {
      BLI_addtail(&geometry.curves, support.release());
    }
    if (!source->commit(C, std::move(result), SelectionMode::Vertex, &error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  if (bToolRef *tool = WM_toolsystem_ref_from_context(C)) {
    if (STREQ(tool->idname,
              is_spline(op) ? "builtin.nurbs_draw_spline" : "builtin.nurbs_draw_line"))
    {
      PointerRNA settings;
      WM_toolsystem_ref_properties_ensure_ex(tool, op->type->idname, op->type->srna, &settings);
      RNA_enum_set(&settings, "method", RNA_enum_get(op->ptr, "method"));
      RNA_int_set(&settings, "degree", RNA_int_get(op->ptr, "degree"));
      if (is_spline(op)) {
        RNA_int_set(&settings, "preview_points", RNA_int_get(op->ptr, "preview_points"));
      }
      RNA_boolean_set(&settings, "use_axis_snap", RNA_boolean_get(op->ptr, "use_axis_snap"));
    }
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus arc_exec(bContext *C, wmOperator *op)
{
  const bool mesh = ed::exact_drawing::mesh_edit_poll(C);
  draw_clamp_segment_count(op, ed::solid_editor::edit_poll(C), mesh);
  std::string error;
  if (mesh) {
    if (!mesh_drawing_commit(C, op, error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  else if (ed::solid_editor::edit_poll(C)) {
    if (!solid_drawing_commit(C, op, is_circle(op) ? 2 : 1, error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  else {
    auto source = ed::nurbs::TopologyPreview::begin(C, &error);
    if (!source) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
    bool invertible;
    const double4x4 transform(source->object().object_to_world());
    const double4x4 inverse = math::invert(transform, invertible);
    if (!invertible) {
      BKE_report(op->reports, RPT_ERROR, "Drawing requires an invertible object transform");
      return OPERATOR_CANCELLED;
    }
    Vector<double3> points = read_points(op);
    for (double3 &point : points) {
      point = math::transform_point(transform, point);
    }
    float normal[3];
    RNA_float_get_array(op->ptr, "plane_normal", normal);
    auto support = is_circle(op) ? circle_support(points,
                                                  RNA_enum_get(op->ptr, "mode"),
                                                  double3(normal),
                                                  inverse,
                                                  error) :
                                   arc_support(points,
                                               RNA_enum_get(op->ptr, "mode"),
                                               double3(normal),
                                               arc_sweep_get(op),
                                               inverse,
                                               error);
    if (!support) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
    TopologyEditResult result;
    result.geometry.reset(geometry_copy(&source->source().geometry()));
    auto &geometry = *result.geometry;
    support->id = geometry.next_id++;
    const auto index = TopologyIndex::build(geometry);
    int64_t refs[2] = {0, 0};
    DrawingInput references(RNA_string_get(op->ptr, "vertex_references"));
    references >> refs[0] >> refs[1];
    /* Preview divisions become shared source endpoints on the exact support. */
    const bool circle = is_circle(op);
    Vector<double> parameters = arc_divisions(*support,
                                              RNA_int_get(op->ptr, "preview_points"),
                                              !circle && RNA_enum_get(op->ptr, "mode") == 0);
    if (circle) {
      const auto divisions = circle_divisions(op);
      if (!divisions) {
        BKE_report(op->reports, RPT_ERROR, "Invalid circle tangency divisions");
        return OPERATOR_CANCELLED;
      }
      parameters = *divisions;
    }
    const int vertex_count = parameters.size();
    Vector<int64_t> vertices(vertex_count, 0);
    Vector<double> tolerances(vertex_count, 0);
    for (int i = 0; i < vertex_count; i++) {
      const auto evaluated = evaluate_curve(*support, parameters[i]);
      if (!evaluated) {
        BKE_report(op->reports, RPT_ERROR, "Cannot evaluate a circular segment endpoint");
        return OPERATOR_CANCELLED;
      }
      const double3 point = evaluated->position;
      const bool end = !circle && i == vertex_count - 1;
      const auto *anchor = index && (i == 0 || end) ? index->vertex(refs[end ? 1 : 0]) : nullptr;
      const double gap = anchor ? math::distance(point, double3(anchor->position)) : 0;
      if (end && double3(support->points[0].position) ==
                     double3(support->points[support->points_num - 1].position))
      {
        vertices[i] = vertices[0];
        tolerances[i] = tolerances[0];
      }
      else if (anchor && gap <= 1e-10 * std::max(1.0, double(math::length(point)))) {
        vertices[i] = anchor->id;
        tolerances[i] = gap;
      }
      else {
        auto *vertex = MEM_new<NurbsTopologyVertex>(__func__);
        vertex->id = geometry.next_id++;
        std::copy_n(&point.x, 3, vertex->position);
        BLI_addtail(&geometry.vertices, vertex);
        vertices[i] = vertex->id;
      }
      result.vertices.append_non_duplicates(vertices[i]);
    }
    const int edge_count = circle ? vertex_count : vertex_count - 1;
    for (int i = 0; i < edge_count; i++) {
      const int next = circle ? (i + 1) % vertex_count : i + 1;
      auto *edge = MEM_new<NurbsTopologyEdge>(__func__);
      edge->id = geometry.next_id++;
      edge->curve_id = support->id;
      edge->vertex_ids[0] = vertices[i];
      edge->vertex_ids[1] = vertices[next];
      edge->parameter_range[0] = parameters[i];
      edge->parameter_range[1] = i + 1 == vertex_count ? 1 : parameters[i + 1];
      edge->tolerance = std::max(tolerances[i], tolerances[next]);
      result.edges.append(edge->id);
      BLI_addtail(&geometry.edges, edge);
    }
    BLI_addtail(&geometry.curves, support.release());
    if (!source->commit(C, std::move(result), SelectionMode::Vertex, &error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  if (bToolRef *tool = WM_toolsystem_ref_from_context(C)) {
    if (STREQ(tool->idname,
              is_circle(op) ? "builtin.nurbs_draw_circle" : "builtin.nurbs_draw_arc"))
    {
      PointerRNA settings;
      WM_toolsystem_ref_properties_ensure_ex(tool, op->type->idname, op->type->srna, &settings);
      RNA_enum_set(&settings, "mode", RNA_enum_get(op->ptr, "mode"));
      if (is_circle(op)) {
        for (const char *name : {"show_source_curves", "show_tangents", "anchor_tangent_markers"})
        {
          RNA_boolean_set(&settings, name, RNA_boolean_get(op->ptr, name));
        }
        float color[4];
        RNA_float_get_array(op->ptr, "tangent_color", color);
        RNA_float_set_array(&settings, "tangent_color", color);
        RNA_float_set(&settings, "source_width", RNA_float_get(op->ptr, "source_width"));
      }
      for (const char *name : {"show_compass",
                               "use_axis_colors",
                               "show_measurements",
                               "use_axis_snap",
                               "use_angle_snap"})
      {
        RNA_boolean_set(&settings, name, RNA_boolean_get(op->ptr, name));
      }
      for (const char *name : {"compass_size", "preview_points", "preview_point_size"}) {
        RNA_int_set(&settings, name, RNA_int_get(op->ptr, name));
      }
      for (const char *name : {"angle_increment", "axis_color_dim"}) {
        RNA_float_set(&settings, name, RNA_float_get(op->ptr, name));
      }
      for (const char *name : {"overlay_color", "start_color", "end_color"}) {
        float color[4];
        RNA_float_get_array(op->ptr, name, color);
        RNA_float_set_array(&settings, name, color);
      }
    }
  }
  return OPERATOR_FINISHED;
}

/* Ellipses retain an exact rational support. Polygon and rectangle corners are
 * shared topology vertices, with a degree-one support for each straight side. */
static OwnedCurve ellipse_support(const Span<double3> points, std::string &error)
{
  if (points.size() != 3) {
    error = "Place both ellipse axes";
    return nullptr;
  }
  const double3 x = points[1] - points[0], y = points[2] - points[0];
  if (math::length(x) < 1e-9 || math::length(y) < 1e-9) {
    error = "Ellipse axes must have nonzero length";
    return nullptr;
  }
  auto curve = circular_arc(double3(0), double3(1, 0, 0), double3(0, 0, 1), 2 * M_PI, &error);
  if (curve) {
    for (int i = 0; i < curve->points_num; i++) {
      const double3 p(curve->points[i].position);
      const double3 q = points[0] + x * p.x + y * p.y;
      std::copy_n(&q.x, 3, curve->points[i].position);
    }
  }
  return curve;
}

static std::unique_ptr<DrawingSupport> drawing_ellipse(bool analytic,
                                                       Span<double3> points,
                                                       std::string &error)
{
  if (!analytic)
    return native_support(ellipse_support(points, error));
  if (points.size() != 3) {
    error = "Place both ellipse axes";
    return {};
  }
  const auto curve = solid::ellipse(kernel_point(points[0]),
                                    kernel_point(points[1] - points[0]),
                                    kernel_point(points[2] - points[0]),
                                    &error);
  return curve ? analytic_support(*curve, 2 * M_PI) : nullptr;
}

static bool mesh_arc_closed(const DrawingSupport &support)
{
  return std::abs(std::abs(support.sweep) - 2 * M_PI) < 0.001;
}

static bool mesh_drawing_commit(bContext *C, wmOperator *op, std::string &error)
{
  Object &object = *CTX_data_edit_object(C);
  const double4x4 transform(object.object_to_world());
  bool invertible;
  const double4x4 inverse = math::invert(transform, invertible);
  if (!invertible) {
    error = "Drawing requires an invertible object transform";
    return false;
  }
  Vector<double3> points = read_points(op);
  Vector<double3> loose_points;
  Vector<ed::exact_drawing::MeshContact, 3> contacts;
  const bool circle = is_circle(op), arc = is_arc(op);
  const int shape = shape_type(op);
  bool closed = circle || shape != 0;
  if (circle || arc || shape == 1) {
    std::unique_ptr<DrawingSupport> support;
    if (shape == 1) {
      support = drawing_ellipse(true, points, error);
    }
    else {
      for (double3 &point : points) {
        point = math::transform_point(transform, point);
      }
      float normal[3];
      RNA_float_get_array(op->ptr, "plane_normal", normal);
      const int mode = RNA_enum_get(op->ptr, "mode");
      support = circle ?
                    drawing_circle(true, points, mode, double3(normal), inverse, error) :
                    drawing_arc(
                        true, points, mode, double3(normal), arc_sweep_get(op), inverse, error);
    }
    if (!support) {
      return false;
    }

    int count = RNA_int_get(op->ptr, "preview_points");
    Vector<double> divisions;
    if (circle) {
      auto parameters = circle_divisions(op, true);
      if (!parameters) {
        error = "Invalid circle tangency divisions";
        return false;
      }
      divisions = std::move(*parameters);
      if (RNA_enum_get(op->ptr, "mode") >= 3 && RNA_boolean_get(op->ptr, "anchor_tangent_markers"))
      {
        DrawingInput input(RNA_string_get(op->ptr, "mesh_tangent_contacts"));
        ed::exact_drawing::MeshContact contact;
        while (input >> contact.edge_index) {
          if (!(input >> contact.parameter >> contact.position.x >> contact.position.y >>
                contact.position.z) ||
              contacts.size() >= 3)
          {
            error = "Invalid mesh tangency contacts";
            return false;
          }
          contacts.append(contact);
        }
        if (!input.eof()) {
          error = "Invalid mesh tangency contacts";
          return false;
        }
      }
    }
    else if (arc) {
      closed = mesh_arc_closed(*support);
      if (closed) {
        count = std::max(3, count);
      }
      divisions = arc_divisions(*support, count, RNA_enum_get(op->ptr, "mode") == 0);
      if (closed) {
        divisions.remove_last();
      }
    }
    else {
      for (int i = 0; i < count; i++) {
        divisions.append(circle_parameter_at_angle(2 * M_PI * i / count));
      }
      if (RNA_boolean_get(op->ptr, "keep_foci")) {
        DrawingInput input(RNA_string_get(op->ptr, "foci"));
        double3 focus;
        while (input >> focus.x >> focus.y >> focus.z) {
          loose_points.append(focus);
        }
        if (!input.eof()) {
          error = "Invalid ellipse focus coordinates";
          return false;
        }
      }
    }
    points.clear();
    for (const double t : divisions) {
      points.append(evaluate_curve(*support, t)->position);
    }
  }
  else if (shape != 0) {
    if (points.size() < 4 || points.first() != points.last()) {
      error = "A polygon or rectangle needs a closed boundary";
      return false;
    }
    points.remove_last();
  }
  else {
    if (points.size() < 2 || points.size() > 256) {
      error = "Place between 2 and 256 points";
      return false;
    }
    const double3 delta = points.last() - points[points.size() - 2];
    const double length = math::length(math::transform_direction(transform, delta));
    const double requested = RNA_float_get(op->ptr, "segment_length");
    if (length > 0 && requested > 0 && float(length) != float(requested)) {
      points.last() = points[points.size() - 2] + delta * (requested / length);
    }
  }
  const auto &prefs = sketch::global_preferences();
  const bool use_global = RNA_boolean_get(op->ptr, "use_global_weld");
  const auto use_flag = [&](const char *name, bool setting) {
    return !use_global && RNA_struct_property_is_set(op->ptr, name) ?
               RNA_boolean_get(op->ptr, name) :
               setting;
  };
  const float weld_distance = !use_global &&
                                      RNA_struct_property_is_set(op->ptr, "mesh_weld_distance") ?
                                  RNA_float_get(op->ptr, "mesh_weld_distance") :
                                  prefs.weld_distance;
  return ed::exact_drawing::mesh_commit(object,
                                        points,
                                        closed,
                                        loose_points,
                                        contacts,
                                        use_flag("mesh_weld", prefs.auto_weld),
                                        use_flag("mesh_split_faces", prefs.weld_to_faces),
                                        weld_distance,
                                        error);
}

static bool solid_drawing_commit(bContext *C, wmOperator *op, const int kind, std::string &error)
{
  auto session = ed::solid_editor::Session::begin(C, &error);
  if (!session)
    return false;
  solid::EditResult result{*session->source().model, {}};
  auto &model = result.model;
  // Check the complete drawing batch once at publication, rather than replaying
  // the old solid separately for every segment of a polyline.
  model.affine_source.reset();
  auto &selection = result.selection;
  Vector<double3> points = read_points(op);
  std::vector<solid::Id> refs;
  DrawingInput reference_input(RNA_string_get(op->ptr, "vertex_references"));
  solid::Id id;
  while (reference_input >> id)
    refs.push_back(id);
  const double4x4 transform(session->object().object_to_world());
  bool invertible;
  const auto inverse = math::invert(transform, invertible);
  if (!invertible) {
    error = "Drawing requires an invertible object transform";
    return false;
  }
  if (kind == 0 || kind == 4) {
    if ((kind == 0 && (points.size() < 2 || points.size() > 256)) ||
        (kind == 4 && (points.size() < 4 || points.first() != points.last())))
    {
      error = kind == 0 ? "Place between 2 and 256 points" :
                          "A polygon or rectangle needs a closed boundary";
      return false;
    }
    if (kind == 0) {
      const double3 delta = points.last() - points[points.size() - 2];
      const double length = math::length(math::transform_direction(transform, delta));
      const double requested = RNA_float_get(op->ptr, "segment_length");
      if (length > 0 && requested > 0 && float(requested) != float(length))
        points.last() = points[points.size() - 2] + delta * (requested / length);
    }
    const bool closed = points.size() > 3 && points.first() == points.last();
    solid::Id previous = 0, first = 0;
    if (model.next_id > std::numeric_limits<solid::Id>::max() - 3 * points.size() - 4) {
      error = "Drawing exhausted native Solid identities";
      return false;
    }
    for (int i = 1; i < points.size(); ++i) {
      const solid::Vec3 start_point = kernel_point(points[i - 1]);
      const solid::Vec3 end_point = kernel_point(points[i]);
      auto c = solid::line(start_point, end_point, &error);
      if (!c) {
        return false;
      }
      auto anchor = [&](int index) -> solid::Id {
        if (refs.size() == size_t(points.size())) {
          const solid::Vertex *v = solid::vertex(model, refs[index]);
          if (v && host_point(v->position) == points[index]) {
            return v->id;
          }
        }
        const solid::Id vertex_id = model.next_id++;
        model.vertices.push_back({vertex_id, kernel_point(points[index])});
        return vertex_id;
      };
      if (!previous)
        previous = anchor(i - 1);
      const solid::Id end = closed && i + 1 == points.size() ? first : anchor(i);
      double start_parameter = 0, end_parameter = 1;
      if (solid::evaluate(*c, end_parameter) != end_point) {
        for (int axis = 0; axis < 3; ++axis) {
          if (c->u[axis] != 0 && c->u[(axis + 1) % 3] == 0 && c->u[(axis + 2) % 3] == 0) {
            // Use the coordinate as the parameter. Subtracting two authored
            // coordinates and adding the resulting length back can round the end.
            c->origin[axis] = 0;
            c->u[axis] = 1;
            start_parameter = start_point[axis];
            end_parameter = end_point[axis];
            break;
          }
        }
      }
      if (!solid::append_curve(
              model, *c, start_parameter, end_parameter, previous, end, false, &selection, &error))
        return false;
      if (!first)
        first = model.edges.back().vertices[0];
      previous = model.edges.back().vertices[1];
    }
  }
  else {
    const bool circle = kind == 2, ellipse = kind == 3;
    std::unique_ptr<DrawingSupport> support;
    if (ellipse)
      support = drawing_ellipse(true, points, error);
    else {
      for (auto &p : points)
        p = math::transform_point(transform, p);
      float normal[3];
      RNA_float_get_array(op->ptr, "plane_normal", normal);
      support = circle ? drawing_circle(true,
                                        points,
                                        RNA_enum_get(op->ptr, "mode"),
                                        double3(normal),
                                        inverse,
                                        error) :
                         drawing_arc(true,
                                     points,
                                     RNA_enum_get(op->ptr, "mode"),
                                     double3(normal),
                                     arc_sweep_get(op),
                                     inverse,
                                     error);
    }
    if (!support || !support->analytic)
      return false;
    Vector<double> parameters;
    if (ellipse) {
      const int count = RNA_int_get(op->ptr, "preview_points");
      if (count < 1 || count > 256) {
        error = "Invalid ellipse divisions";
        return false;
      }
      for (int i = 0; i < count; ++i)
        parameters.append(circle_parameter_at_angle(2 * M_PI * i / count));
    }
    else if (circle) {
      const auto divisions = circle_divisions(op);
      if (!divisions || divisions->is_empty()) {
        error = "Invalid circle tangency divisions";
        return false;
      }
      parameters = *divisions;
    }
    else
      parameters = arc_divisions(
          *support, RNA_int_get(op->ptr, "preview_points"), RNA_enum_get(op->ptr, "mode") == 0);
    auto curve = *support->analytic;
    curve.id = model.next_id++;
    model.curves.push_back(curve);
    std::vector<solid::Id> vertices;
    for (int i = 0; i < parameters.size(); ++i) {
      const auto p = solid::evaluate(curve, drawing_angle(parameters[i], support->sweep));
      const bool end = !circle && !ellipse && i + 1 == parameters.size();
      const solid::Vertex *anchor = !ellipse && (i == 0 || end) && refs.size() >= 2 ?
                                        solid::vertex(model, refs[end ? 1 : 0]) :
                                        nullptr;
      solid::Id vertex_id = 0;
      const double tolerance = 128 * std::numeric_limits<double>::epsilon() *
                               std::max(1.0, solid::length(p));
      if (anchor && solid::length(p - anchor->position) <= tolerance)
        vertex_id = anchor->id;
      else if (end && !vertices.empty() &&
               solid::length(p - solid::vertex(model, vertices.front())->position) <= tolerance)
        vertex_id = vertices.front();
      else {
        vertex_id = model.next_id++;
        model.vertices.push_back({vertex_id, p});
      }
      vertices.push_back(vertex_id);
      selection.vertices.push_back(vertex_id);
    }
    const int edges = circle || ellipse ? parameters.size() : parameters.size() - 1;
    for (int i = 0; i < edges; ++i) {
      const int next = (i + 1) % parameters.size();
      const solid::Id edge = model.next_id++;
      model.edges.push_back({edge,
                             curve.id,
                             {vertices[i], vertices[next]},
                             drawing_angle(parameters[i], support->sweep),
                             i + 1 == parameters.size() ?
                                 support->sweep :
                                 drawing_angle(parameters[i + 1], support->sweep)});
      selection.edges.push_back(edge);
    }
    if (ellipse && RNA_boolean_get(op->ptr, "keep_foci")) {
      DrawingInput input(RNA_string_get(op->ptr, "foci"));
      solid::Vec3 p;
      while (input >> p.x >> p.y >> p.z) {
        const auto vertex = model.next_id++;
        model.vertices.push_back({vertex, p});
        selection.vertices.push_back(vertex);
      }
      if (!input.eof()) {
        error = "Invalid ellipse focus coordinates";
        return false;
      }
    }
  }
  if (session->source().model->affine_source)
    solid::preserve_append_source(*session->source().model,model);
  return session->apply(C, std::move(result), &error);
}

static wmOperatorStatus shape_exec(bContext *C, wmOperator *op)
{
  const bool mesh = ed::exact_drawing::mesh_edit_poll(C);
  draw_clamp_segment_count(op, ed::solid_editor::edit_poll(C), mesh);
  std::string error;
  if (mesh) {
    if (!mesh_drawing_commit(C, op, error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  else if (ed::solid_editor::edit_poll(C)) {
    if (!solid_drawing_commit(C, op, shape_type(op) == 1 ? 3 : 4, error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  else {
    auto source = ed::nurbs::TopologyPreview::begin(C, &error);
    const Vector<double3> points = read_points(op);
    const bool ellipse = shape_type(op) == 1;
    OwnedCurve support = ellipse ? ellipse_support(points, error) :
                                   draw_support(points.as_span().take_front(
                                                    std::min<int>(2, points.size())),
                                                false,
                                                false,
                                                1,
                                                error);
    if (!source || !support) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
    TopologyEditResult result;
    result.geometry.reset(geometry_copy(&source->source().geometry()));
    auto &geometry = *result.geometry;
    const int count = ellipse ? RNA_int_get(op->ptr, "preview_points") : points.size() - 1;
    if (ellipse) {
      support->id = geometry.next_id++;
    }
    Vector<int64_t> vertices;
    Vector<double> parameters;
    for (int i = 0; i < count; i++) {
      const double t = ellipse ? circle_parameter_at_angle(2 * M_PI * i / count) :
                                 double(i) / count;
      const auto point = evaluate_curve(*support, t, &error);
      if (!point) {
        BKE_report(op->reports, RPT_ERROR, error.c_str());
        return OPERATOR_CANCELLED;
      }
      auto *vertex = MEM_new<NurbsTopologyVertex>(__func__);
      vertex->id = geometry.next_id++;
      const double3 position = ellipse ? point->position : points[i];
      std::copy_n(&position.x, 3, vertex->position);
      BLI_addtail(&geometry.vertices, vertex);
      vertices.append(vertex->id);
      result.vertices.append(vertex->id);
      parameters.append(t);
    }
    for (int i = 0; i < count; i++) {
      auto *edge = MEM_new<NurbsTopologyEdge>(__func__);
      edge->id = geometry.next_id++;
      edge->vertex_ids[0] = vertices[i];
      edge->vertex_ids[1] = vertices[(i + 1) % count];
      edge->curve_id = support->id;
      edge->parameter_range[0] = parameters[i];
      edge->parameter_range[1] = i + 1 == count ? 1 : parameters[i + 1];
      if (!ellipse) {
        auto segment = draw_support(points.as_span().slice(i, 2), false, false, 1, error);
        segment->id = geometry.next_id++;
        edge->curve_id = segment->id;
        edge->parameter_range[0] = 0;
        edge->parameter_range[1] = 1;
        BLI_addtail(&geometry.curves, segment.release());
      }
      BLI_addtail(&geometry.edges, edge);
      result.edges.append(edge->id);
    }
    if (ellipse) {
      BLI_addtail(&geometry.curves, support.release());
    }
    if (ellipse && RNA_boolean_get(op->ptr, "keep_foci")) {
      DrawingInput foci(RNA_string_get(op->ptr, "foci"));
      double3 position;
      while (foci >> position.x >> position.y >> position.z) {
        auto *vertex = MEM_new<NurbsTopologyVertex>(__func__);
        vertex->id = geometry.next_id++;
        std::copy_n(&position.x, 3, vertex->position);
        BLI_addtail(&geometry.vertices, vertex);
        result.vertices.append(vertex->id);
      }
    }
    if (!source->commit(C, std::move(result), SelectionMode::Vertex, &error)) {
      BKE_report(op->reports, RPT_ERROR, error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  if (bToolRef *tool = WM_toolsystem_ref_from_context(C)) {
    PointerRNA settings;
    WM_toolsystem_ref_properties_ensure_ex(tool, op->type->idname, op->type->srna, &settings);
    RNA_enum_set(&settings, "mode", RNA_enum_get(op->ptr, "mode"));
    RNA_int_set(&settings, "preview_points", RNA_int_get(op->ptr, "preview_points"));
    RNA_boolean_set(&settings, "keep_foci", RNA_boolean_get(op->ptr, "keep_foci"));
  }
  return OPERATOR_FINISHED;
}

static bool shape_three_points(const DrawData &data)
{
  return (data.shape == 1 && data.shape_mode != 3) || (data.shape == 3 && data.shape_mode == 2);
}

static void shape_preview(wmOperator *op)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  data.wire.clear();
  data.arc_markers.clear();
  data.shape_points.clear();
  data.arc_valid = false;
  data.measurements.clear();
  data.status_prompt = nullptr;
  if (data.points.is_empty()) {
    return;
  }
  const int mode = data.shape_mode;
  const double3 anchor = data.points[0];
  const double3 normal = math::normalize(double3(data.plane_normal));
  auto [x, y] = arc_plane_axes(normal);
  double3 target = data.current - normal * math::dot(data.current - anchor, normal);
  data.current = target;
  const double3 second = data.points.size() > 1 ? data.points[1] : target;
  const double3 bridge = second - anchor;
  const bool oriented = (data.shape == 1 && mode != 3) || data.shape == 2 ||
                        (data.shape == 3 && mode == 2);
  if (oriented && math::length(bridge) > 1e-9) {
    x = math::normalize(bridge);
    y = math::normalize(math::cross(normal, x));
  }
  const bool initial = shape_three_points(data) && data.points.size() == 1;
  const bool mesh_ellipse = data.source->mesh() && data.shape == 1;
  auto add_measurement = [&](const char *label, const double length) {
    data.measurements.append({label, length});
  };
  if (initial) {
    data.wire = {float3(anchor), float3(second)};
    if (data.shape == 1) {
      data.status_prompt = mode == 1 ? "Place second focus" : "Place major axis";
      add_measurement(mode == 1 ? "Focus Distance" : "Diameter",
                      math::length(bridge) * (mode == 0 ? 2 : 1));
    }
    else {
      data.status_prompt = "Place first edge";
      add_measurement("Width", math::length(bridge));
    }
    return;
  }
  double3 center = anchor;
  double rx = 0, ry = 0;
  if (data.shape == 1) {
    if (mode == 3) {
      const double dx = math::dot(target - anchor, x), dy = math::dot(target - anchor, y);
      center += x * (dx / 2) + y * (dy / 2);
      rx = std::abs(dx) / 2;
      ry = std::abs(dy) / 2;
    }
    else {
      center = mode == 0 ? anchor : (anchor + second) / 2;
      rx = math::length(bridge) * (mode == 0 ? 1 : 0.5);
      const double minor = math::dot(target - center, y);
      ry = std::abs(minor);
      if (mode != 1) {
        data.current = center + y * minor;
      }
      if (mode == 1) {
        rx = (math::distance(target, anchor) + math::distance(target, second)) / 2;
        ry = std::sqrt(std::max(0.0, rx * rx - math::length_squared(bridge) / 4));
      }
    }
    data.shape_points = {center, center + x * rx, center + y * ry};
    std::string error;
    auto support = drawing_ellipse(data.source->uses_analytic_support(), data.shape_points, error);
    if (support) {
      const int count = RNA_int_get(op->ptr, "preview_points");
      for (int i = 0; i < count; i++) {
        const double a = 2 * M_PI * i / count;
        data.arc_markers.append(float3(center + x * (rx * std::cos(a)) + y * (ry * std::sin(a))));
      }
      if (data.source->mesh()) {
        data.wire = data.arc_markers;
        data.wire.append(data.arc_markers.first());
      }
      else {
        for (int i = 0; i <= 192; i++) {
          if (const auto p = evaluate_curve(*support, double(i) / 192)) {
            data.wire.append(float3(p->position));
          }
        }
      }
      data.arc_valid = true;
    }
  }
  else if (data.shape == 2) {
    int count = RNA_int_get(op->ptr, "preview_points");
    if (mode == 3 && count % 2 == 0) {
      count = std::min(255, count + 1);
      RNA_int_set(op->ptr, "preview_points", count);
    }
    rx = math::length(bridge);
    double angle = 0;
    if (mode == 1) {
      rx /= std::cos(M_PI / count);
      angle = -M_PI / count;
    }
    else if (mode == 2) {
      rx /= 2 * std::sin(M_PI / count);
      center = (anchor + second) / 2 - y * (rx * std::cos(M_PI / count));
      x = math::normalize(anchor - center);
      y = math::normalize(math::cross(normal, x));
    }
    else if (mode == 3) {
      rx /= 1 + std::cos(M_PI / count);
      center = anchor + x * rx;
      x = -x;
      y = -y;
    }
    for (int i = 0; i < count; i++) {
      const double a = angle + 2 * M_PI * i / count;
      data.shape_points.append(center + rx * (x * std::cos(a) + y * std::sin(a)));
    }
  }
  else {
    double dx = mode == 2 ? math::length(bridge) : math::dot(target - anchor, x);
    double dy = math::dot(target - anchor, y);
    const double factor = mode == 0 ? 0.5 : 1;
    if (data.width) {
      dx = *data.width * factor;
    }
    if (data.height) {
      dy = *data.height * factor;
    }
    if (data.square && mode != 2) {
      const double side = data.width  ? std::abs(*data.width) * factor :
                          data.height ? std::abs(*data.height) * factor :
                                        std::max(std::abs(dx), std::abs(dy));
      dx = std::copysign(side, dx);
      dy = std::copysign(side, dy);
    }
    rx = std::abs(dx) / factor;
    ry = std::abs(dy) / factor;
    const double3 a = mode == 0 ? anchor - x * dx - y * dy : anchor;
    const double3 u = x * (dx / factor), v = y * (dy / factor);
    data.shape_points = {a, a + u, a + u + v, a + v};
    if (std::abs(dx * dy) < 1e-18) {
      data.shape_points.clear();
    }
  }
  if (data.shape != 1 && !data.shape_points.is_empty() && rx > 1e-9) {
    data.shape_points.append(data.shape_points[0]);
    for (int i = 0; i < data.shape_points.size(); i++) {
      data.wire.append(float3(data.shape_points[i]));
      if (i + 1 < data.shape_points.size()) {
        data.arc_markers.append(float3(data.shape_points[i]));
      }
    }
    data.arc_valid = true;
  }
  if (mesh_ellipse && mode != 3) {
    if (mode == 1) {
      add_measurement("Focus Distance", math::length(bridge));
    }
    else {
      add_measurement("Diameter", 2 * rx);
      add_measurement("Minor Radius", ry);
    }
    return;
  }
  if (data.shape == 1) {
    add_measurement("Major Radius", rx);
    add_measurement("Minor Radius", ry);
  }
  else if (data.shape == 2) {
    if (mode == 1 || mode == 2) {
      add_measurement(mode == 1 ? "Apothem" : "Side Length", math::length(bridge));
    }
    else {
      add_measurement("Radius", rx);
    }
  }
  else {
    add_measurement("Width", rx);
    add_measurement("Height", ry);
  }
}

static void rotate_mesh_selection(DrawData &data, const double angle)
{
  if (angle == 0 && data.rotation_applied == 0) {
    return;
  }
  const double3 pivot = data.points.first();
  const double3 normal = math::normalize(double3(data.plane_normal));
  const double3x3 rotation = math::from_rotation<double3x3>(
      math::AxisAngleBase(normal, math::AngleRadianBase(angle)));
  for (const RotationTarget &target : data.rotation_targets) {
    BMEditMesh *edit = BKE_editmesh_from_object(target.object);
    if (!edit || edit->bm != target.bmesh) {
      continue;
    }
    for (const auto &[vert, original] : target.vertices) {
      const float3 position = angle == 0 ?
                                  original :
                                  float3(math::transform_point(
                                      target.to_local,
                                      pivot + rotation * (math::transform_point(
                                                              target.to_world, double3(original)) -
                                                          pivot)));
      copy_v3_v3(vert->co, position);
    }
    EDBMUpdate_Params update{};
    update.calc_looptris = true;
    update.calc_normals = true;
    EDBM_update(id_cast<Mesh *>(target.object->data), &update);
  }
  data.rotation_applied = angle;
}

static bool rotate_native_selection(bContext *C, DrawData &data, const double angle, bool preview)
{
  if (angle == data.rotation_applied &&
      (angle == 0 || data.rotation_axis_applied == data.plane_normal))
  {
    data.rotation_error.clear();
    return true;
  }
  if (angle == 0) {
    data.source->restore_transform(C);
  }
  else {
    const double3 pivot = data.points.first();
    const double3 axis = math::normalize(double3(data.plane_normal));
    const auto rotation = math::from_rotation<double4x4>(
        math::AxisAngleBase(axis, math::AngleRadianBase(angle)));
    double4x4 around_pivot = rotation;
    around_pivot.location() = pivot - math::transform_direction(rotation, pivot);
    const double4x4 world(data.source->object().object_to_world());
    if (!data.source->transform_selection(
            C, data.inverse * around_pivot * world, preview, data.rotation_error))
    {
      return false;
    }
  }
  data.rotation_applied = angle;
  data.rotation_axis_applied = data.plane_normal;
  data.rotation_error.clear();
  return true;
}

static void rebuild_preview(wmOperator *op)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  data.preview_error = nullptr;
  if (data.rotate) {
    data.arc_valid = data.points.size() == 2 && std::abs(data.arc_sweep) > 1e-9;
    if (data.source->mesh()) {
      rotate_mesh_selection(data, data.arc_valid ? data.arc_sweep : 0);
    }
    return;
  }
  if (data.shape) {
    shape_preview(op);
    return;
  }
  data.wire.clear();
  data.arc_markers.clear();
  data.arc_valid = false;
  Vector<double3> points = data.points;
  if (points.is_empty() || math::distance(points.last(), data.current) > 1e-9) {
    points.append(data.current);
  }
  if (points.size() < 2) {
    return;
  }
  std::string error;
  if (data.arc_mode < 0) {
    for (double3 &point : points) {
      point = math::transform_point(data.inverse, point);
    }
  }
  const bool analytic_support = data.source->uses_analytic_support();
  auto support = data.circle        ? drawing_circle(analytic_support,
                                              points,
                                              data.arc_mode,
                                              double3(data.plane_normal),
                                              double4x4::identity(),
                                              error) :
                 data.arc_mode >= 0 ? drawing_arc(analytic_support,
                                                  data.arc_mode == 0 && points.size() > 2 ?
                                                      points.as_span().take_front(2) :
                                                      points.as_span(),
                                                  data.arc_mode,
                                                  double3(data.plane_normal),
                                                  data.arc_sweep,
                                                  double4x4::identity(),
                                                  error) :
                                      drawing_path(analytic_support,
                                                   points,
                                                   data.spline,
                                                   RNA_enum_get(op->ptr, "method") == 1,
                                                   RNA_int_get(op->ptr, "degree"),
                                                   error);
  if (!support) {
    if (data.arc_mode > 0 && data.points.size() == 2) {
      data.preview_error = "Move the third point off the chord";
    }
    if (data.arc_mode >= 0) {
      for (const double3 &point : points) {
        data.wire.append(float3(point));
      }
    }
    return;
  }
  if (data.arc_mode >= 0) {
    data.arc_valid = true;
    int markers = RNA_int_get(op->ptr, "preview_points");
    const bool closed_mesh_arc = data.source->mesh() && !data.circle && mesh_arc_closed(*support);
    if (closed_mesh_arc) {
      markers = std::max(3, markers);
    }
    for (const double parameter :
         arc_divisions(*support, markers, !data.circle && data.arc_mode == 0))
    {
      if (const auto point = evaluate_curve(*support, parameter)) {
        data.arc_markers.append(float3(point->position));
      }
    }
    if (closed_mesh_arc && !data.arc_markers.is_empty()) {
      data.arc_markers.last() = data.arc_markers.first();
    }
    if (!data.circle && data.arc_mode == 0) {
      data.arc_radius = math::distance(points[0], points[1]);
    }
    else {
      const auto a = evaluate_curve(*support, 0);
      const auto b = evaluate_curve(*support, data.circle ? 0.25 : 0.5);
      const auto c = evaluate_curve(*support, data.circle ? 0.5 : 1);
      if (a && b && c) {
        const double3 ab = b->position - a->position, ac = c->position - a->position;
        const double area = math::length(math::cross(ab, ac));
        data.arc_radius = area > 0 ? math::length(ab) * math::length(ac) *
                                         math::distance(b->position, c->position) / (2 * area) :
                                     0;
      }
    }
    if (data.circle) {
      const auto a = evaluate_curve(*support, 0);
      const auto b = evaluate_curve(*support, 0.25);
      const auto c = evaluate_curve(*support, 0.5);
      if (a && b && c) {
        const double3 center = (a->position + c->position) / 2;
        const double3 x = math::normalize(a->position - center);
        const double3 y = math::normalize(b->position - center);
        std::ostringstream contacts;
        contacts << std::setprecision(17);
        if (data.arc_mode >= 3 && RNA_boolean_get(op->ptr, "anchor_tangent_markers")) {
          for (const double3 &contact : data.circle_contacts) {
            const double3 radial = contact - center;
            const double angle = std::atan2(math::dot(radial, y), math::dot(radial, x));
            contacts << circle_parameter_at_angle(angle < 0 ? angle + 2 * M_PI : angle) << ' ';
          }
        }
        RNA_string_set(op->ptr, "tangent_parameters", contacts.str().c_str());
        data.arc_markers.clear();
        if (const auto divisions = circle_divisions(op, data.source->mesh())) {
          for (const double t : *divisions) {
            if (const auto point = evaluate_curve(*support, t)) {
              data.arc_markers.append(float3(point->position));
            }
          }
        }
        if (!data.arc_markers.is_empty()) {
          data.arc_markers.append(data.arc_markers[0]);
        }
      }
    }
    if (data.source->mesh() && (!data.circle || data.arc_mode < 3)) {
      data.wire = data.arc_markers;
      return;
    }
  }
  else if (data.spline) {
    const int segments = std::clamp(RNA_int_get(op->ptr, "preview_points"), 1, 256);
    const double4x4 transform(data.source->object().object_to_world());
    for (int i = 1; i < segments; i++) {
      if (const auto point = evaluate_curve(*support, double(i) / segments)) {
        data.arc_markers.append(float3(math::transform_point(transform, point->position)));
      }
    }
  }
  const int samples = data.arc_mode >= 0 ? 128 : std::max<int>(2, (points.size() - 1) * 16);
  for (int i = 0; i <= samples; i++) {
    if (auto point = evaluate_curve(*support, double(i) / samples)) {
      data.wire.append(data.arc_mode >= 0 ? float3(point->position) :
                                            float3(math::transform_point(
                                                double4x4(data.source->object().object_to_world()),
                                                point->position)));
    }
  }
}

static float4 draw_axis_color(const double3 &direction,
                              const float4 &fallback,
                              const bool enabled,
                              const float dim)
{
  if (enabled && math::length_squared(direction) > 1e-12) {
    const double3 n = math::abs(math::normalize(direction));
    if (n.x > 0.9999) {
      return float4(dim, 0.1f * dim, 0.1f * dim, 1);
    }
    if (n.y > 0.9999) {
      return float4(0.1f * dim, 0.7f * dim, 0.1f * dim, 1);
    }
    if (n.z > 0.9999) {
      return float4(0.2f * dim, 0.5f * dim, dim, 1);
    }
  }
  return fallback;
}

static void draw_sketch_points(const Span<float3> points, const float4 &color, const float size)
{
  if (points.is_empty()) {
    return;
  }
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA);
  immUniform1f("size", size * U.pixelsize);
  immUniform4fv("color", color);
  immBegin(GPU_PRIM_POINTS, points.size());
  for (const float3 &point : points) {
    immVertex3fv(pos, point);
  }
  immEnd();
  immUnbindProgram();
}

static void draw_mesh_line_overlay(const DrawData &data, const sketch::ToolPreferences &style)
{
  const float4 black(0, 0, 0, 1);
  const auto depth = GPU_depth_test_get();
  const bool depth_write = GPU_depth_mask_get();
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_depth_mask(false);
  Vector<float3> points;
  for (const double3 &point : data.points) {
    points.append(float3(point));
  }
  if (points.is_empty() || points.last() != float3(data.current)) {
    points.append(float3(data.current));
  }
  if (points.size() > 1) {
    const uint pos = GPU_vertformat_attr_add(
        immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_UNIFORM_COLOR);
    float viewport[4];
    GPU_viewport_size_get_f(viewport);
    immUniform2fv("viewportSize", &viewport[2]);
    immUniform1f("lineWidth", U.pixelsize);
    if (data.points.size() > 1) {
      immUniformColor4fv(black);
      immBegin(GPU_PRIM_LINE_STRIP, data.points.size());
      for (const double3 &point : data.points) {
        immVertex3fv(pos, float3(point));
      }
      immEnd();
    }
    if (points.size() > data.points.size()) {
      const float4 color = data.line_preview_axis ?
                               draw_axis_color(double3(*data.line_preview_axis),
                                               black,
                                               style.axis_colors,
                                               sketch::global_preferences().axis_brightness) :
                               black;
      immUniformColor4fv(color);
      immBegin(GPU_PRIM_LINES, 2);
      immVertex3fv(pos, points[points.size() - 2]);
      immVertex3fv(pos, points.last());
      immEnd();
    }
    immUnbindProgram();
  }
  draw_sketch_points(points, black, style.vertex_size);
  GPU_depth_mask(depth_write);
  GPU_depth_test(depth);
}

/* RCAD's compass has a fixed screen diameter, a ticked outer circle, two inner
 * circular segments closed by chords, and a center cross. Only its in-plane
 * orientation rotates: the drawing plane and its axis color remain authoritative. */
static void draw_arc_overlay(wmOperator *op, ARegion *region)
{
  const auto &data = *static_cast<const DrawData *>(op->customdata);
  const auto *style = mesh_style(data);
  const bool hovering = data.points.is_empty();
  const bool center_arc = !data.shape && !data.circle && data.arc_mode == 0;
  if (hovering && !(style && center_arc && style->show_compass)) {
    return;
  }
  const float4 black(0, 0, 0, 1);
  float4 fallback;
  if (style) {
    fallback = style->guide_color;
  }
  else {
    RNA_float_get_array(op->ptr, "overlay_color", &fallback.x);
  }
  const bool axis_colors = style ? style->axis_colors :
                                   RNA_boolean_get(op->ptr, "use_axis_colors");
  const float dim = style ? sketch::global_preferences().axis_brightness :
                            RNA_float_get(op->ptr, "axis_color_dim");
  auto aligned_color = [&](const double3 &direction, const float4 &other) {
    return draw_axis_color(direction, other, axis_colors, dim);
  };
  const auto [x, y] = arc_plane_axes(double3(data.plane_normal));
  const double3 n = math::normalize(double3(data.plane_normal));
  const auto *rv3d = static_cast<const RegionView3D *>(region->regiondata);
  const auto depth = GPU_depth_test_get();
  const auto blend = GPU_blend_get();
  GPU_blend(GPU_BLEND_ALPHA);
  const bool depth_write = GPU_depth_mask_get();
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_depth_mask(false);
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_UNIFORM_COLOR);
  float viewport[4];
  GPU_viewport_size_get_f(viewport);
  immUniform2fv("viewportSize", &viewport[2]);
  immUniform1f("lineWidth", std::max(1.0f, U.pixelsize));
  auto draw_lines = [&](const Span<float3> vertices, const float4 &color) {
    if (vertices.is_empty()) {
      return;
    }
    immUniformColor4fv(color);
    immBegin(GPU_PRIM_LINES, vertices.size());
    for (const float3 &point : vertices) {
      immVertex3fv(pos, point);
    }
    immEnd();
  };
  auto guide = [&](const double3 &a, const double3 &b, const float4 &color) {
    const std::array<float3, 2> vertices = {float3(a), float3(b)};
    draw_lines(vertices, color);
  };
  auto finish_overlay = [&]() {
    GPU_depth_mask(depth_write);
    GPU_depth_test(depth);
    GPU_blend(blend);
  };
  /* RCAD draws the compass only in draw_preview_1point. Endpoint arc modes
   * have chord/height/through-point guides, never a compass at either stage. */
  if (center_arc && (style ? style->show_compass : RNA_boolean_get(op->ptr, "show_compass")))
  {
    const double3 center = hovering ? data.current : data.points[0];
    const float3 position(center);
    const int size = style ? style->compass_size : RNA_int_get(op->ptr, "compass_size");
    const double radius = ED_view3d_pixel_size(rv3d, &position.x) * size * 0.5 * U.pixelsize;
    Vector<float3> compass;
    auto point = [&](const double angle, const double r) {
      const double a = angle + data.arc_compass_rotation;
      return float3(center + (x * std::cos(a) + y * std::sin(a)) * r);
    };
    auto segment = [&](const float3 &a, const float3 &b) {
      compass.append(a);
      compass.append(b);
    };
    for (int i = 0; i < 72; i++) {
      segment(point(2 * M_PI * i / 72, radius), point(2 * M_PI * (i + 1) / 72, radius));
    }
    const double increment = angle_increment(op, data);
    const int ticks = std::max(1, int(std::round(2 * M_PI / increment)));
    for (int i = 0; i < ticks; i++) {
      const double angle = 2 * M_PI * i / ticks;
      segment(point(angle, radius), point(angle, radius * (110.0 / 120.0)));
    }
    for (const double start : {20.0, 200.0}) {
      for (int i = 0; i < 48; i++) {
        segment(point((start + 140.0 * i / 48) * M_PI / 180, radius * 2 / 3),
                point((start + 140.0 * (i + 1) / 48) * M_PI / 180, radius * 2 / 3));
      }
      segment(point(start * M_PI / 180, radius * 2 / 3),
              point((start + 140) * M_PI / 180, radius * 2 / 3));
    }
    segment(float3(center - x * radius / 12), float3(center + x * radius / 12));
    segment(float3(center - y * radius / 12), float3(center + y * radius / 12));
    draw_lines(compass, aligned_color(n, black));
  }
  if (hovering) {
    immUnbindProgram();
    finish_overlay();
    return;
  }
  const double3 first = data.points[0];
  Vector<float3> dots;
  auto marker = [&](const double3 &point) { dots.append(float3(point)); };
  if (data.circle && data.arc_mode >= 3) {
    float4 cyan;
    RNA_float_get_array(op->ptr, "tangent_color", &cyan.x);
    if (style ? style->show_source_curves : RNA_boolean_get(op->ptr, "show_source_curves")) {
      const float width = style ? style->source_width : RNA_float_get(op->ptr, "source_width");
      immUniform1f("lineWidth", width * U.pixelsize);
      for (const auto &curve : data.circle_curve_overlays) {
        for (int i = 1; i < curve.size(); i++) {
          guide(double3(curve[i - 1]), double3(curve[i]), style ? style->source_color : cyan);
        }
      }
    }
    if (style ? (data.arc_mode == 3 && style->show_tangency_guides) :
                RNA_boolean_get(op->ptr, "show_tangents"))
    {
      immUniform1f("lineWidth", U.pixelsize);
      for (const double3 &contact : data.circle_contacts) {
        guide(data.circle_center, contact, float4(1, 0.8f, 0, 1));
      }
    }
    immUniform1f("lineWidth", U.pixelsize);
  }
  else if (data.shape) {
    const double3 end = data.points.size() == 1 ? data.current : data.points[1];
    if (style && data.shape == 1 && data.shape_mode == 3) {
      const double3 diagonal = data.current - first;
      const double3 width = x * math::dot(diagonal, x);
      const double3 height = y * math::dot(diagonal, y);
      const std::array<double3, 4> corners = {
          first, first + width, first + width + height, first + height};
      for (int i = 0; i < 4; i++) {
        guide(corners[i], corners[(i + 1) % 4], style->corners_color);
      }
    }
    else if (data.shape == 1 && data.shape_mode == 3 && data.shape_points.size() == 3) {
      const double3 center = data.shape_points[0];
      const double3 u = data.shape_points[1] - center, v = data.shape_points[2] - center;
      const std::array<double3, 4> corners = {
          center - u - v, center + u - v, center + u + v, center - u + v};
      for (int i = 0; i < 4; i++) {
        guide(corners[i], corners[(i + 1) % 4], style ? style->corners_color : float4(0, 1, 0, 1));
      }
    }
    else if (data.shape == 1 && data.shape_mode == 0) {
      const double3 opposite = first * 2 - end;
      guide(opposite, end, aligned_color(end - first, fallback));
      if (style) {
        marker(first);
        marker(opposite);
        marker(end);
      }
      if (data.points.size() > 1) {
        guide(first, data.current, aligned_color(data.current - first, fallback));
      }
    }
    else if (data.shape == 1 && data.shape_mode == 1 && data.points.size() > 1) {
      if (style) {
        marker(first);
        marker(end);
      }
      const float4 color = style ? style->foci_color : float4(0, 1, 0, 1);
      guide(first, data.current, color);
      guide(end, data.current, color);
    }
    else if (data.shape == 1 && data.shape_mode == 2) {
      guide(first, end, aligned_color(end - first, fallback));
      if (style) {
        marker(first);
      }
      if (data.points.size() > 1) {
        const double3 center = (first + end) / 2;
        guide(center, data.current, aligned_color(data.current - center, fallback));
      }
    }
    else if (data.shape != 3 || (data.shape_mode == 2 && data.points.size() == 1)) {
      guide(first, end, aligned_color(end - first, fallback));
      if (style) {
        marker(first);
        marker(data.current);
      }
    }
    else if (style && data.shape_mode != 2) {
      marker(first);
      marker(data.current);
    }
  }
  else if (data.circle) {
    const double3 end = data.points.size() == 1 ? data.current : data.points[1];
    const float4 neutral = !style && data.arc_mode == 2 ? float4(0.5f, 0.5f, 0.5f, 0.5f) :
                                                          fallback;
    guide(first, end, aligned_color(end - first, neutral));
    if (data.points.size() == 2) {
      guide(end, data.current, aligned_color(data.current - end, neutral));
    }
  }
  else if (data.arc_mode == 0) {
    float4 start_color, end_color;
    if (style) {
      start_color = style->start_color;
      end_color = style->end_color;
    }
    else {
      RNA_float_get_array(op->ptr, "start_color", &start_color.x);
      RNA_float_get_array(op->ptr, "end_color", &end_color.x);
    }
    guide(first, data.points.size() == 1 ? data.current : data.points[1], start_color);
    if (data.points.size() == 2) {
      guide(first, data.current, end_color);
    }
  }
  else {
    const double3 end = data.points.size() == 1 ? data.current : data.points[1];
    guide(first, end, aligned_color(end - first, fallback));
    if (data.points.size() == 2) {
      const double3 anchor = data.arc_mode == 1 ? (first + end) / 2 : end;
      guide(anchor, data.current, aligned_color(data.current - anchor, fallback));
    }
  }
  if (style && data.arc_mode >= 0 && data.arc_mode < 3 && (!data.circle || data.arc_mode > 0) &&
      data.snap_type != SCE_SNAP_TO_NONE && data.current != data.points.last())
  {
    guide(data.points.last(), data.current, style->pointer_color);
  }
  const bool tangent = data.circle && data.arc_mode >= 3;
  if (data.arc_valid && data.wire.size() >= 2 &&
      !(style && tangent && !style->show_tangency_guides))
  {
    float4 curve_color = black;
    if (style && tangent) {
      curve_color = style->tangent_circle_color;
      immUniform1f("lineWidth", style->tangent_circle_width * U.pixelsize);
    }
    else if (tangent) {
      RNA_float_get_array(op->ptr, "tangent_color", &curve_color.x);
      immUniform1f("lineWidth", RNA_float_get(op->ptr, "source_width") * U.pixelsize);
    }
    if (style && data.shape == 3) {
      curve_color = axis_colors ? black : fallback;
    }
    immUniformColor4fv(curve_color);
    immBegin(GPU_PRIM_LINE_STRIP, data.wire.size());
    for (const float3 &point : data.wire) {
      immVertex3fv(pos, point);
    }
    immEnd();
  }
  if (tangent && (!style || style->show_tangency_guides) && data.arc_markers.size() > 1) {
    immUniform1f("lineWidth", U.pixelsize);
    for (int i = 1; i < data.arc_markers.size(); i++) {
      guide(double3(data.arc_markers[i - 1]),
            double3(data.arc_markers[i]),
            style ? style->preview_geometry_color : black);
    }
  }
  /* Match circle previews and native endpoint display: point size is measured
   * in screen pixels, independent of the plane orientation and view zoom. */
  /* Match the addon's stage-specific construction markers. Center arcs use
   * their compass cross and sampled arc markers; 3 Point has no moving dot
   * until the chord has been placed. */
  if ((!style && data.shape) || (data.circle && data.arc_mode < 3) ||
      (!data.circle && data.arc_mode > 0))
  {
    for (const double3 &point : data.points) {
      marker(point);
    }
    if (data.circle || (data.arc_mode == 1 && data.points.size() == 1)) {
      marker(data.current);
    }
  }
  if (!style || !tangent || style->show_tangency_guides) {
    dots.extend(data.arc_markers);
  }
  immUnbindProgram();
  draw_sketch_points(dots,
                     style && tangent ? style->preview_geometry_color : black,
                     style ? style->vertex_size : RNA_int_get(op->ptr, "preview_point_size"));
  finish_overlay();
}

static bool draw_has_segment_input(const DrawData &data)
{
  return !data.rotate && (data.spline || data.arc_mode >= 0 || ELEM(data.shape, 1, 2));
}

static const char *draw_radius_input_label(const DrawData &data)
{
  if (data.rotate || data.shape == 3) {
    return nullptr;
  }
  if (data.shape == 1) {
    if (data.shape_mode == 3 || (data.shape_mode == 1 && data.points.size() > 1)) {
      return nullptr;
    }
    return data.shape_mode == 1 ? "Focus Distance" : "Minor Radius";
  }
  if (data.shape == 2) {
    return "Radius";
  }
  if (data.circle) {
    return data.arc_mode <= 1 && data.points.size() == 1 ? "Radius" : nullptr;
  }
  if (data.arc_mode == 0) {
    return "Radius";
  }
  if (data.arc_mode == 1) {
    return data.points.size() > 1 ? "Sagitta" : "Chord";
  }
  return data.arc_mode >= 0 || data.spline ? "Length" : nullptr;
}

static const char *draw_status_name(const DrawData &data)
{
  if (data.shape) {
    return data.shape == 1 ? "Ellipse" : data.shape == 2 ? "Polygon" : "Rectangle";
  }
  if (data.rotate) {
    return "Rotate";
  }
  if (data.circle) {
    return data.arc_mode == 0 ? "Center Circle" :
           data.arc_mode == 1 ? "2 Point Circle" :
           data.arc_mode == 2 ? "3 Point Circle" :
           data.arc_mode == 3 ? "Circle Tangent to 2 Curves" :
                                "Circle Tangent to 3 Curves";
  }
  if (data.arc_mode >= 0) {
    return data.arc_mode == 0 ? "Center Arc" : data.arc_mode == 1 ? "2 Point Arc" : "3 Point Arc";
  }
  return data.spline ? "Curve Interpolation" : "Line";
}

static void draw_shortcuts(WorkspaceStatus &status, const DrawData &data)
{
  const bool tangent = data.circle && data.arc_mode >= 3;
  const bool path = !data.shape && data.arc_mode < 0;
  status.item(path ? "Add Point" : "Place Point", ICON_MOUSE_LMB);
  status.item(path ? "Finish" : "Confirm", ICON_MOUSE_RMB, ICON_EVENT_RETURN);
  status.item("Cancel", ICON_EVENT_ESC);
  if (const char *label = draw_radius_input_label(data)) {
    status.item(label, ICON_EVENT_R);
  }
  if (draw_has_segment_input(data)) {
    status.item(data.shape == 2 ? "Sides" : "Segments", ICON_EVENT_S);
  }
  if (!tangent && (path || data.points.size() > 1)) {
    status.item("Undo Point", ICON_EVENT_BACKSPACE);
  }
  if (path) {
    status.item("", ICON_EVENT_X);
    status.item("Axis", ICON_EVENT_Y, ICON_EVENT_Z);
    status.item("Normal", ICON_EVENT_N);
    status.item("Direction", ICON_EVENT_SHIFT);
    status.item("Lock Plane", ICON_EVENT_L);
    if (data.spline) {
      status.item("Fit Points / CVs", ICON_EVENT_TAB);
    }
  }
  else if (tangent) {
    status.item("Make Points Tangent", ICON_EVENT_T);
    if (data.arc_mode == 4) {
      status.item("Next Solution", ICON_EVENT_TAB);
    }
  }
  else if (data.shape) {
    status.item("Perpendicular", ICON_EVENT_P);
    if (data.shape == 3) {
      status.item("Width", ICON_EVENT_X);
      status.item("Height", ICON_EVENT_Y);
      if (data.shape_mode != 2) {
        status.item("Square", ICON_EVENT_SHIFT);
      }
    }
    else {
      status.item("Plane", ICON_EVENT_X, ICON_EVENT_Y);
      if (data.shape == 1 && ELEM(data.shape_mode, 0, 2)) {
        status.item("Major Diameter", ICON_EVENT_D);
      }
      if (data.shape == 1 && data.shape_mode == 1) {
        status.item("Keep Foci", ICON_EVENT_K);
      }
      if (data.shape == 2 && data.shape_mode == 1) {
        status.item("Apothem", ICON_EVENT_A);
      }
      if (data.shape == 2 && data.shape_mode >= 2) {
        status.item("Length", ICON_EVENT_L);
      }
    }
  }
  else {
    if (data.points.size() == 1 && data.arc_mode == 1) {
      status.item(data.circle ? "Diameter" : "Chord", ICON_EVENT_D);
    }
    else if (data.points.size() > 1 && !data.circle) {
      if (data.arc_mode == 0) {
        status.item(data.rotate ? "Angle" : "Sweep", ICON_EVENT_A);
      }
      else if (data.arc_mode == 1) {
        status.item("Sagitta", ICON_EVENT_D, ICON_EVENT_H);
      }
    }
    status.item("Perpendicular", ICON_EVENT_P);
    status.item("", ICON_EVENT_X);
    status.item("Axis / Plane", ICON_EVENT_Y, ICON_EVENT_Z);
    status.item("Angle Snap", ICON_EVENT_C);
    if (data.points.size() == 1) {
      status.item("Lock Plane", ICON_EVENT_L);
      status.item("Normal", ICON_EVENT_N);
    }
    status.item("Free", ICON_EVENT_ALT);
  }
  status.item("Toggle Snap", ICON_EVENT_CTRL);
}

static std::string format_draw_measurement(const DrawData &data,
                                           const UnitSettings &units,
                                           const DrawMeasurement &measurement)
{
  const int precision = measurement_precision(data);
  const std::string label = std::string(measurement.label) + ": ";
  if (!measurement.angle) {
    return label + sketch::format_length(units, measurement.value, precision);
  }
  const auto *style = mesh_style(data);
  const bool radians = style ? style->radians : units.system_rotation == USER_UNIT_ROT_RADIANS;
  std::ostringstream text;
  text << label << std::fixed << std::setprecision(precision);
  if (radians) {
    text << measurement.value << " rad";
  }
  else {
    text << measurement.value * 180 / M_PI << "°";
  }
  return text.str();
}

static void update_draw_status(bContext *C, wmOperator *op)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  WorkspaceStatus status(C);
  Vector<std::string, 8> fields;
  const UnitSettings &units = CTX_data_scene(C)->unit;
  const bool show_keys = sketch::global_preferences().show_hotkeys;
  const bool staged = !data.shape && data.arc_mode >= 0;
  fields.append(draw_status_name(data));
  const bool has_input = hasNumInput(&data.num);
  const bool numeric = data.numeric_mode != DrawNumericMode::Automatic || has_input;
  if (numeric) {
    const char *label = data.numeric_label.c_str();
    if (data.numeric_mode == DrawNumericMode::Automatic) {
      label = data.rotate ? (data.points.size() > 1 ? "Angle" : "Reference Length") :
              data.circle && data.arc_mode == 1 ?
                  (data.circle_input_radius ? "Radius" : "Diameter") :
              data.circle && data.arc_mode == 2 ? "Distance" :
              data.arc_mode == 2 && data.points.size() > 1 ? "Distance" :
              data.arc_mode == 2 ? "Chord" :
              draw_radius_input_label(data);
      if (!label) {
        label = "Length";
      }
    }
    char value[NUM_STR_REP_LEN] = "";
    if (has_input) {
      outputNumInput(&data.num, value, units);
    }
    fields.append(std::string(label ? label : "Value") + ": " +
                  (has_input ? value : "Type a value"));
  }
  else {
    const bool show_dimensions = show_measurements(op, data);
    if (data.status_prompt) {
      fields.append(data.status_prompt);
    }
    if (data.preview_error) {
      fields.append(data.preview_error);
    }
    if (!data.rotation_error.empty()) {
      fields.append(data.rotation_error);
    }
    if (show_dimensions) {
      for (const DrawMeasurement &measurement : data.measurements) {
        fields.append(format_draw_measurement(data, units, measurement));
      }
      if (staged && data.arc_valid && !data.rotate &&
          (data.points.size() > 1 || (data.circle && data.arc_mode >= 3)))
      {
        fields.append(format_draw_measurement(data, units, {"Radius", data.arc_radius}));
      }
      if (!data.shape && data.arc_mode < 0) {
        fields.append(format_draw_measurement(
            data, units, {"Length", math::distance(data.points.last(), data.current)}));
      }
    }
    if (draw_has_segment_input(data)) {
      const int segments = staged && data.arc_valid && !data.arc_markers.is_empty() ?
                               int(data.arc_markers.size()) - 1 :
                               RNA_int_get(op->ptr, "preview_points");
      fields.append(std::string(data.shape == 2 ? "Sides: " : "Segments: ") +
                    std::to_string(segments));
    }
    if (data.square) {
      fields.append("Square");
    }
  }
  sketch::add_status_readout(C, status, fields);
  if (show_keys) {
    if (numeric) {
      status.item("Apply", ICON_MOUSE_RMB, ICON_EVENT_RETURN);
      status.item("Cancel", ICON_EVENT_ESC);
    }
    else {
      draw_shortcuts(status, data);
    }
  }
}

static void draw_preview(const bContext *C, ARegion *region, void *arg)
{
  const auto &data = *static_cast<const DrawData *>(static_cast<wmOperator *>(arg)->customdata);
  if (region != data.region || (!data.tool_id.empty() && data.tool_id != sketch::active_tool_id(C))) {
    return;
  }
  const auto *style = mesh_style(data);
  const auto previous_blend = GPU_blend_get();
  GPU_blend(GPU_BLEND_ALPHA);
  if (data.arc_mode >= 0 || data.shape) {
    draw_arc_overlay(static_cast<wmOperator *>(arg), region);
  }
  else if (style) {
    draw_mesh_line_overlay(data, *style);
  }
  else {
    const uint pos = GPU_vertformat_attr_add(
        immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
    immUniformColor4f(1.0f, 0.55f, 0.15f, 1.0f);
    if (data.wire.size() >= 2) {
      immBegin(GPU_PRIM_LINE_STRIP, data.wire.size());
      for (const float3 &point : data.wire) {
        immVertex3fv(pos, point);
      }
      immEnd();
    }
    if (!data.points.is_empty()) {
      GPU_point_size(6.0f);
      immBegin(GPU_PRIM_POINTS, data.points.size());
      for (const double3 &point : data.points) {
        immVertex3fv(pos, float3(point));
      }
      immEnd();
      GPU_point_size(1.0f);
    }
    if (!data.arc_markers.is_empty()) {
      immUniformColor4f(0.05f, 0.05f, 0.05f, 1.0f);
      GPU_point_size(4.0f * U.pixelsize);
      immBegin(GPU_PRIM_POINTS, data.arc_markers.size());
      for (const float3 &point : data.arc_markers) {
        immVertex3fv(pos, point);
      }
      immEnd();
      GPU_point_size(1.0f);
    }
    immUnbindProgram();
  }
  if (style && data.points.is_empty() && data.arc_mode > 0 && (!data.circle || data.arc_mode <= 2))
  {
    const auto depth = GPU_depth_test_get();
    const bool depth_write = GPU_depth_mask_get();
    GPU_depth_test(GPU_DEPTH_NONE);
    GPU_depth_mask(false);
    const float3 point(data.current);
    draw_sketch_points({&point, 1}, float4(0, 0, 0, 1), style->vertex_size);
    GPU_depth_mask(depth_write);
    GPU_depth_test(depth);
  }
  GPU_blend(previous_blend);

  /* Use Blender's standard snap glyphs so the preview gives the same visual feedback as
   * viewport mesh snapping. The draw utility expects view matrices to already be active, as
   * they are for this REGION_DRAW_POST_VIEW callback. */
  if (data.snap_type != SCE_SNAP_TO_NONE) {
    uchar snap_color[4] = {
        255, uchar(data.arc_mode >= 0 ? 204 : 255), uchar(data.arc_mode >= 0 ? 0 : 255), 255};
    const bool custom_marker = style && data.arc_mode >= 0 && data.arc_mode < 3 &&
                               (!data.circle || data.arc_mode > 0);
    if (custom_marker) {
      for (int i = 0; i < 4; i++) {
        snap_color[i] = uchar(std::lround(255 * style->snap_marker_color[i]));
      }
      const auto blend = GPU_blend_get();
      GPU_blend(GPU_BLEND_ALPHA);
      const uint pos = GPU_vertformat_attr_add(
          immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
      immBindBuiltinProgram(GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA);
      immUniform1f("size", style->snap_marker_size * U.pixelsize);
      immUniform4fv("color", &style->snap_marker_color.x);
      immBegin(GPU_PRIM_POINTS, 1);
      immVertex3fv(pos, float3(data.current));
      immEnd();
      immUnbindProgram();
      GPU_blend(blend);
    }
    ED_view3d_cursor_snap_draw_util(static_cast<RegionView3D *>(region->regiondata),
                                    nullptr,
                                    float3(data.current),
                                    SCE_SNAP_TO_NONE,
                                    data.snap_type,
                                    snap_color,
                                    snap_color);
    if (data.snap_type == SCE_SNAP_TO_GRID) {
      /* Blender's standard snap glyph intentionally omits grid targets. Draw a small cross in
       * the view plane so grid and increment snaps are still visible during drawing. */
      RegionView3D *rv3d = static_cast<RegionView3D *>(region->regiondata);
      const float3 center(data.current);
      const float3 right(rv3d->viewinv[0]);
      const float3 up(rv3d->viewinv[1]);
      const float size = 4.0f * U.pixelsize * ED_view3d_pixel_size(rv3d, &center.x);
      GPU_blend(GPU_BLEND_ALPHA);
      GPU_line_smooth(true);
      GPU_line_width(1.5f);
      const uint pos = GPU_vertformat_attr_add(
          immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
      immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
      immUniformColor4ubv(snap_color);
      immBegin(GPU_PRIM_LINES, 4);
      immVertex3fv(pos, center - right * size);
      immVertex3fv(pos, center + right * size);
      immVertex3fv(pos, center - up * size);
      immVertex3fv(pos, center + up * size);
      immEnd();
      immUnbindProgram();
      GPU_line_smooth(false);
      GPU_blend(GPU_BLEND_NONE);
    }
    GPU_line_width(1.0f);
  }
}

static void draw_exit(bContext *C, wmOperator *op)
{
  auto *data = static_cast<DrawData *>(op->customdata);
  if (!data) {
    return;
  }
  if (data->rotate && !data->rotation_committed) {
    if (data->source->mesh()) {
      rotate_mesh_selection(*data, 0);
    }
    else if (data->rotation_applied != 0) {
      data->source->restore_transform(C);
    }
  }
  ED_region_draw_cb_exit(data->region->runtime->type, data->draw_handle);
  if (data->navigation) {
    ED_view3d_navigation_free(C, data->navigation);
  }
  ed::transform::snap_object_context_destroy(data->snap);
  ED_region_tag_redraw(data->region);
  sketch::clear_status(C);
  MEM_delete(data);
  op->customdata = nullptr;
}

static wmOperatorStatus draw_commit_and_exit(bContext *C, wmOperator *op)
{
  draw_exit(C, op);
  return draw_exec(C, op);
}

static void update_mouse(bContext *C,
                         wmOperator *op,
                         const wmEvent *event,
                         const bool tag_redraw = true)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  if (data.numeric_applying && data.numeric_mode == DrawNumericMode::Segments) {
    draw_apply_segment_input(op);
    rebuild_preview(op);
    if (tag_redraw) {
      ED_region_tag_redraw(data.region);
    }
    return;
  }
  /* Typing edits the pending value only. Keep the construction at its last
   * accepted position until Enter applies the input. */
  const bool pending = data.numeric_mode != DrawNumericMode::Automatic || hasNumInput(&data.num);
  if ((pending && !data.numeric_applying) ||
      (data.numeric_hold && !pending && ELEM(event->type, LEFTMOUSE, EVT_RETKEY, EVT_PADENTER)))
  {
    if (tag_redraw) {
      ED_region_tag_redraw(data.region);
    }
    return;
  }
  data.numeric_hold = false;
  data.arc_free = data.arc_mode >= 0 && (event->modifier & KM_ALT);
  auto *v3d = CTX_wm_view3d(C);
  const Scene *scene = CTX_data_scene(C);
  const ToolSettings *tool_settings = scene->toolsettings;
  draw_apply_segment_input(op);
  const eSnapMode snap_mode = eSnapMode(tool_settings->snap_mode);
  const bool use_snap = bool(tool_settings->snap_flag & SCE_SNAP) !=
                        bool(event->modifier & KM_CTRL);
  float3 origin, direction, target;
  ED_view3d_win_to_ray(data.region, float2(event->mval), origin, direction);
  const float denominator = math::dot(direction, data.plane_normal);
  /* A nominally edge-on orthographic view still has float rotation roundoff. Avoid
   * intersecting an arc's floor plane millions of units away in that case. */
  if (std::abs(denominator) > (data.arc_mode >= 0 ? 1e-5f : 1e-8f)) {
    target = origin +
             direction * (math::dot(data.plane_origin - origin, data.plane_normal) / denominator);
  }
  else {
    ED_view3d_win_to_3d(v3d, data.region, data.plane_origin, float2(event->mval), target);
  }
  if (!data.points.is_empty() && !(event->modifier & KM_SHIFT)) {
    data.shift_direction.reset();
  }
  const float snap_strength = data.source->mesh() || data.rotate ?
                                  sketch::global_preferences().snap_strength :
                                  6.0f;
  const float snap_limit = 2.0f * snap_strength * U.pixelsize;
  const bool linear_constraints = (data.shape && data.shape != 3 &&
                                   !(data.shape == 1 && data.shape_mode == 3) &&
                                   data.points.size() == 1) ||
                                  (!data.shape &&
                                   (data.arc_mode < 0 ||
                                    (!(data.circle && data.arc_mode >= 3) &&
                                     data.points.size() == 1 && !(event->modifier & KM_ALT))));
  if (!data.points.is_empty() && linear_constraints) {
    const float3 anchor(data.points.last());
    if (!(event->modifier & KM_SHIFT)) {
      data.shift_direction.reset();
    }
    else if (!data.shift_direction) {
      /* Shift locks to the axis the cursor is already approaching when it is close to X/Y/Z,
       * matching radCAD's Shift behavior. Only fall back to the raw cursor direction when no
       * world axis is a clear screen-space match. */
      if (data.axis >= 0) {
        data.shift_direction = draw_constraint_axis(data);
      }
      else if (RNA_boolean_get(op->ptr, "use_axis_snap")) {
        data.shift_direction = infer_axis_from_cursor(
            *data.region, float2(event->mval), double3(anchor), snap_strength);
      }
      if (!data.shift_direction && math::length_squared(target - anchor) > 1e-12f) {
        data.shift_direction = math::normalize(target - anchor);
      }
    }
  }
  bool snapped = false;
  std::optional<float3> inferred_axis;
  data.snap_type = SCE_SNAP_TO_NONE;
  float3 snap_location(target);
  float snap_distance = snap_limit;
  eSnapMode snap_result = SCE_SNAP_TO_NONE;
  eSnapMode object_snap_modes = eSnapMode(
      snap_mode & (SCE_SNAP_TO_GEOM | SCE_SNAP_TO_GRID | SCE_SNAP_INDIVIDUAL_NEAREST));
  /* Projecting a placed point onto a face is the face snap mode for this tool. The transform
   * individual-project mode operates on a transformed source element, which a drawing point
   * does not have. */
  if (snap_mode & SCE_SNAP_INDIVIDUAL_PROJECT) {
    object_snap_modes |= SCE_SNAP_TO_FACE;
  }
  if (object_snap_modes & SCE_SNAP_TO_EDGE_MIDPOINT) {
    object_snap_modes &= ~SCE_SNAP_TO_EDGE;
  }
  if (use_snap) {
    ensure_native_centers(C, data, object_snap_modes);
  }
  std::optional<double3> native_center_position;
  ed::transform::SnapObjectParams snap_params = ed::exact_drawing::snap_params_from_tool_settings(
      *tool_settings);
  snap_params.grid_size = ED_view3d_grid_view_scale(scene, v3d, data.region, nullptr);
  float3 previous_point;
  const float *previous_point_ptr = nullptr;
  if (!data.points.is_empty()) {
    previous_point = float3(data.points.last());
    previous_point_ptr = previous_point;
  }
  const float3 initial_snap_point(target);
  const float *initial_snap_point_ptr = nullptr;
  if (object_snap_modes & SCE_SNAP_INDIVIDUAL_NEAREST) {
    initial_snap_point_ptr = &initial_snap_point.x;
  }
  /* Blender's snap API uses one geometry representation per query. Keep vertex/edge snapping on
   * the live edit cage, but query faces (and other surface-based targets) against the evaluated
   * surface. In Edit Mode, Blender intentionally skips face raycasts on NURBS surfaces unless
   * SNAP_GEOM_FINAL is requested. */
  eSnapMode evaluated_snap_modes = eSnapMode(
      object_snap_modes &
      (SCE_SNAP_TO_FACE | SCE_SNAP_TO_FACE_MIDPOINT | SCE_SNAP_INDIVIDUAL_NEAREST));
  if (evaluated_snap_modes & SCE_SNAP_TO_FACE_MIDPOINT) {
    /* Face Center is a precise target: don't let Face or Face Nearest turn it into an arbitrary
     * point on the surface when the cursor isn't close enough to a face center. */
    evaluated_snap_modes = SCE_SNAP_TO_FACE_MIDPOINT;
  }
  eSnapMode edit_snap_modes = eSnapMode(object_snap_modes &
                                        ~(SCE_SNAP_TO_FACE | SCE_SNAP_TO_FACE_MIDPOINT |
                                          SCE_SNAP_INDIVIDUAL_NEAREST | SCE_SNAP_TO_GRID));
  eSnapMode evaluated_snap_modes_with_grid = evaluated_snap_modes;
  if (evaluated_snap_modes == SCE_SNAP_TO_NONE) {
    edit_snap_modes |= eSnapMode(object_snap_modes & SCE_SNAP_TO_GRID);
  }
  else {
    evaluated_snap_modes_with_grid |= eSnapMode(object_snap_modes & SCE_SNAP_TO_GRID);
  }
  if (use_snap && object_snap_modes != SCE_SNAP_TO_NONE) {
    float3 normal(0);
    const Object *snap_object = nullptr;
    const float3 unsnapped_target(target);
    Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
    if (edit_snap_modes != SCE_SNAP_TO_NONE) {
      snap_result = ed::transform::snap_object_project_view3d_ex(data.snap,
                                                                 depsgraph,
                                                                 data.region,
                                                                 v3d,
                                                                 edit_snap_modes,
                                                                 &snap_params,
                                                                 nullptr,
                                                                 float2(event->mval),
                                                                 previous_point_ptr,
                                                                 &snap_distance,
                                                                 target,
                                                                 normal,
                                                                 nullptr,
                                                                 &snap_object,
                                                                 nullptr,
                                                                 nullptr);
    }
    if (snap_result == SCE_SNAP_TO_NONE && evaluated_snap_modes_with_grid != SCE_SNAP_TO_NONE) {
      ed::transform::SnapObjectParams evaluated_params = snap_params;
      evaluated_params.edit_mode_type = ed::transform::SNAP_GEOM_FINAL;
      /* Drawing onto a surface should work from either side, regardless of the global snap
       * backface-culling preference. Keep this override local to the evaluated-surface query. */
      evaluated_params.use_backface_culling = false;
      snap_result = ed::transform::snap_object_project_view3d_ex(data.snap,
                                                                 depsgraph,
                                                                 data.region,
                                                                 v3d,
                                                                 evaluated_snap_modes_with_grid,
                                                                 &evaluated_params,
                                                                 initial_snap_point_ptr,
                                                                 float2(event->mval),
                                                                 previous_point_ptr,
                                                                 &snap_distance,
                                                                 target,
                                                                 normal,
                                                                 nullptr,
                                                                 &snap_object,
                                                                 nullptr,
                                                                 nullptr);
    }
    if (data.source->analytic() && snap_object &&
        DEG_get_original(snap_object) == &data.source->object() &&
        (snap_result & (SCE_SNAP_TO_VERTEX | SCE_SNAP_TO_EDGE | SCE_SNAP_TO_EDGE_MIDPOINT)))
    {
      snap_result = SCE_SNAP_TO_NONE;
      target = unsnapped_target;
      normal = float3(0);
    }
    if (snap_object && (snap_result & (SCE_SNAP_TO_FACE_MIDPOINT | SCE_SNAP_TO_EDGE_MIDPOINT)) &&
        data.center_objects.contains(const_cast<Object *>(DEG_get_original(snap_object))))
    {
      snap_result = SCE_SNAP_TO_NONE;
      target = unsnapped_target;
      normal = float3(0);
    }
    /* Linear locks project the picked target, matching constrained mesh translation.
     * Other construction constraints still require a target on the construction. */
    if (!linear_constraints && snap_result != SCE_SNAP_TO_NONE &&
        !position_on_draw_constraint(data, double3(target)))
    {
      snap_result = SCE_SNAP_TO_NONE;
      target = unsnapped_target;
      normal = float3(0);
      snap_distance = snap_limit;
    }
    float center_distance = snap_result != SCE_SNAP_TO_NONE ? snap_distance : snap_limit;
    float center_depth = snap_result != SCE_SNAP_TO_NONE ? math::dot(target - origin, direction) :
                                                           FLT_MAX;
    for (const NativeCenter &center : data.centers) {
      if (!(snap_mode & center.type) ||
          !center_target_allowed(
              C, *center.object, data.source->object(), snap_params.snap_target_select) ||
          (!linear_constraints && !position_on_draw_constraint(data, center.position)))
      {
        continue;
      }
      float2 screen;
      if (ED_view3d_project_float_global(
              data.region, float3(center.position), screen, V3D_PROJ_TEST_CLIP_DEFAULT) !=
          V3D_PROJ_RET_OK)
      {
        continue;
      }
      const float distance = math::distance(screen, float2(event->mval));
      const float depth = math::dot(float3(center.position) - origin, direction);
      if (depth < 0 || distance > center_distance + 1e-4f ||
          (std::abs(distance - center_distance) <= 1e-4f && depth >= center_depth))
      {
        continue;
      }
      center_depth = depth;
      center_distance = snap_distance = distance;
      native_center_position = center.position;
      target = float3(center.position);
      normal = center.normal;
      snap_result = center.type;
    }
    if ((data.source->mesh() || (snap_mode & SCE_SNAP_TO_EDGE)) &&
        !(v3d->flag2 & V3D_HIDE_OVERLAYS))
    {
      float guide_distance = snap_result == SCE_SNAP_TO_NONE ? snap_limit : center_distance;
      float3 guide;
      if (sketch::snap_construction_line(
              *scene, *data.region, float2(event->mval), guide_distance, guide) &&
          (linear_constraints || position_on_draw_constraint(data, double3(guide))))
      {
        target = guide;
        normal = float3(0);
        native_center_position.reset();
        snap_result = SCE_SNAP_TO_EDGE;
      }
    }
    snapped = snap_result != SCE_SNAP_TO_NONE;
    if (snapped) {
      data.snap_type = snap_result;
      snap_location = target;
    }
    if (snapped && math::length_squared(normal) > 0) {
      data.face_normal = math::normalize(normal);
    }
    if (snapped && (data.points.is_empty() || !data.locked) && math::length_squared(normal) > 0) {
      data.plane_normal = math::normalize(normal);
      data.plane_origin = target;
      if ((data.arc_mode >= 0 || data.shape) && data.points.size() < 2 && !data.arc_perpendicular)
      {
        data.arc_reference_normal = data.plane_normal;
      }
    }
  }
  if (use_snap && !snapped && (snap_mode & SCE_SNAP_TO_VOLUME)) {
    snapped = ed::exact_drawing::snap_to_volume(data.snap,
                                                CTX_data_ensure_evaluated_depsgraph(C),
                                                data.region,
                                                v3d,
                                                *tool_settings,
                                                snap_params,
                                                float2(event->mval),
                                                target);
    if (snapped) {
      data.snap_type = SCE_SNAP_TO_VOLUME;
      snap_location = target;
      data.face_normal = float3(0.0f, 0.0f, 1.0f);
    }
  }
  if (!data.points.is_empty() && linear_constraints) {
    const float3 anchor(data.points.last());
    if (const std::optional<float3> axis = draw_constraint_axis(data)) {
      const float projection = math::dot(direction, *axis);
      const float denominator_axis = 1 - projection * projection;
      float distance = math::dot(target - anchor, *axis);
      if (!snapped && denominator_axis > 1e-8f) {
        distance = (math::dot(origin - anchor, *axis) -
                    projection * math::dot(origin - anchor, direction)) /
                   denominator_axis;
      }
      else if (!snapped && denominator_axis <= 1e-8f) {
        /* A view ray parallel to the constrained line cannot determine its depth. Preserve the
         * last preview's position along the line instead of letting the endpoint jump. */
        distance = math::dot(float3(data.current) - anchor, *axis);
      }
      target = anchor + *axis * distance;
    }
    else if (!snapped && RNA_boolean_get(op->ptr, "use_axis_snap")) {
      inferred_axis = infer_axis_from_cursor(
          *data.region, float2(event->mval), double3(anchor), snap_strength);
      if (inferred_axis) {
        const float projection = math::dot(direction, *inferred_axis);
        const float denominator_axis = 1.0f - projection * projection;
        if (denominator_axis > 1e-8f) {
          const float distance = (math::dot(origin - anchor, *inferred_axis) -
                                  projection * math::dot(origin - anchor, direction)) /
                                 denominator_axis;
          target = anchor + *inferred_axis * distance;
        }
      }
    }
  }
  data.current = native_center_position.value_or(double3(target));
  data.current_vertex = 0;
  std::optional<float3> active_axis = linear_constraints ? draw_constraint_axis(data) :
                                                           std::nullopt;
  if (!active_axis) {
    active_axis = inferred_axis;
  }
  if (data.arc_mode < 0 && !data.shape) {
    data.line_preview_axis = active_axis;
  }
  if (!data.points.is_empty()) {
    if (active_axis) {
      data.current = constrain_to_axis(data.points.last(), data.current, *active_axis);
    }
  }
  if (use_snap && !snapped && (snap_mode & SCE_SNAP_TO_INCREMENT)) {
    float3 incremented(data.current);
    ed::exact_drawing::snap_incremental(
        *scene, *v3d, *data.region, *tool_settings, data.points, incremented);
    data.current = double3(incremented);
    if (math::distance_squared(float3(data.current), float3(target)) > 1e-12f) {
      data.snap_type = SCE_SNAP_TO_GRID;
      snap_location = incremented;
    }
  }
  /* Increment/grid snapping is evaluated after the pointer constraint, but the constraint must
   * remain authoritative. In particular, absolute grid snapping must not move the endpoint off
   * the locked X/Y/Z or Shift direction line. */
  if (!data.points.is_empty()) {
    if (active_axis) {
      data.current = constrain_to_axis(data.points.last(), data.current, *active_axis);
    }
  }
  // Prefer native endpoints over vertices of the display tessellation.
  const bool can_snap_active_object = !(snap_params.snap_target_select &
                                        SCE_SNAP_TARGET_NOT_ACTIVE);
  if (use_snap) {
    float best = snap_limit;
    if (snap_result != SCE_SNAP_TO_NONE) {
      best = snap_distance;
    }
    const double4x4 transform(data.source->object().object_to_world());
    if ((snap_mode & SCE_SNAP_TO_EDGE) && !(snap_mode & SCE_SNAP_TO_EDGE_MIDPOINT) &&
        can_snap_active_object)
    {
      const auto hit = data.source->edge_under_cursor(C, event->mval);
      if (hit) {
        const auto index = ed::exact_drawing::Index::build(data.source->source().geometry());
        const auto *edge = index ? index->edge(*hit) : nullptr;
        const ed::exact_drawing::Curve *curve = nullptr;
        if (edge) {
          for (const auto &support : data.source->source().geometry().curves) {
            if (support.id == edge->curve_id) {
              curve = &support;
              break;
            }
          }
        }
        if (curve) {
          auto distance_at = [&](const double t) {
            const auto point = evaluate_curve(*curve, t);
            float2 screen;
            if (!point || ED_view3d_project_float_global(
                              data.region,
                              float3(math::transform_point(transform, point->position)),
                              screen,
                              V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK)
            {
              return FLT_MAX;
            }
            return math::distance(screen, float2(event->mval));
          };
          const double a = edge->parameter_range[0], b = edge->parameter_range[1];
          int nearest = 0;
          float distance = FLT_MAX;
          for (int i = 0; i <= 32; i++) {
            const float value = distance_at(a + (b - a) * i / 32.0);
            if (value < distance) {
              distance = value;
              nearest = i;
            }
          }
          double left = a + (b - a) * std::max(0, nearest - 1) / 32.0;
          double right = a + (b - a) * std::min(32, nearest + 1) / 32.0;
          for (int i = 0; i < 24; i++) {
            const double u = (2 * left + right) / 3, v = (left + 2 * right) / 3;
            if (distance_at(u) < distance_at(v)) {
              right = v;
            }
            else {
              left = u;
            }
          }
          const double t = (left + right) / 2;
          const float edge_distance = distance_at(t);
          if (const auto evaluation = evaluate_curve(*curve, t)) {
            const double3 edge_position = math::transform_point(transform, evaluation->position);
            if (edge_distance < best &&
                (linear_constraints ||
                 position_on_draw_constraint(data, edge_position, inferred_axis)))
            {
              best = edge_distance;
              data.current = edge_position;
              data.snap_type = SCE_SNAP_TO_EDGE;
              snap_location = float3(data.current);
            }
          }
        }
      }
    }
    if (snap_mode & SCE_SNAP_TO_VERTEX) {
      for (const double3 &point : data.points) {
        float2 screen;
        if (ED_view3d_project_float_global(
                data.region, float3(point), screen, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK)
        {
          const float distance = math::distance(screen, float2(event->mval));
          if (distance < best &&
              (linear_constraints || position_on_draw_constraint(data, point, inferred_axis)))
          {
            best = distance;
            data.current = point;
            data.snap_type = SCE_SNAP_TO_POINT;
            snap_location = float3(point);
          }
        }
      }
      if (can_snap_active_object) {
        for (const auto &vertex : data.source->source().geometry().vertices) {
          const double3 world = math::transform_point(transform, double3(vertex.position));
          float2 screen;
          if (ED_view3d_project_float_global(
                  data.region, float3(world), screen, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK)
          {
            const float distance = math::distance(screen, float2(event->mval));
            /* Keep the native vertex identity when Blender's generic snap found the same
             * point at an equal screen distance. */
            if (distance <= best + 1e-4f &&
                (linear_constraints || position_on_draw_constraint(data, world, inferred_axis)))
            {
              best = distance;
              data.current = world;
              data.current_vertex = position_on_draw_constraint(data, world, inferred_axis) ?
                                        vertex.id :
                                        0;
              data.snap_type = SCE_SNAP_TO_POINT;
              snap_location = float3(world);
            }
          }
        }
      }
    }
  }
  /* Native candidates are chosen after the generic picker. Apply the lock to those too,
   * and keep snap feedback at the constrained result. A projected target is not a weld. */
  if (!data.points.is_empty() && active_axis) {
    data.current = constrain_to_axis(data.points.last(), data.current, *active_axis);
    if (data.snap_type != SCE_SNAP_TO_NONE) {
      snap_location = float3(
          constrain_to_axis(data.points.last(), double3(snap_location), *active_axis));
    }
  }
  if (!data.shape && !data.points.is_empty() && hasNumInput(&data.num) &&
      data.numeric_mode != DrawNumericMode::Segments &&
      (data.arc_mode < 0 || (data.points.size() == 1 && !(data.circle && data.arc_mode >= 3))))
  {
    data.current_vertex = 0;
    double3 delta = data.current - data.points.last();
    if ((!data.circle && data.arc_mode == 0) || data.arc_mode == 2) {
      const double3 n = math::normalize(double3(data.plane_normal));
      delta -= n * math::dot(delta, n);
    }
    double length = math::length(delta);
    applyNumInput(&data.num, &length);
    if (data.circle && data.arc_mode == 1 && data.circle_input_radius) {
      length *= 2;
    }
    double3 direction = math::length_squared(delta) > 0 ? math::normalize(delta) :
                                                          double3(1, 0, 0);
    if (math::length_squared(delta) == 0 && data.axis >= 0) {
      direction = data.axis == 3 ? double3(data.face_normal) : double3(0);
      if (data.axis < 3) {
        direction[data.axis] = 1;
      }
    }
    data.current = data.points.last() + direction * length;
  }
  if (data.arc_mode >= 0) {
    if (data.circle) {
      circle_update(op);
    }
    else {
      arc_update(C, op, event);
    }
  }
  if (data.snap_type != SCE_SNAP_TO_NONE) {
    const double snap_tolerance = 1e-6 * std::max(1.0, double(math::length(snap_location)));
    if (math::distance(data.current, double3(snap_location)) > snap_tolerance) {
      /* Axis constraints and numeric input can move the preview off the snap target. Don't show
       * a snap marker in that case. */
      data.snap_type = SCE_SNAP_TO_NONE;
    }
  }
  rebuild_preview(op);
  if (data.rotate && !data.source->mesh() && data.source->supports_transform_preview()) {
    rotate_native_selection(C, data, data.arc_valid ? data.arc_sweep : 0, true);
  }
  if (tag_redraw) {
    ED_region_tag_redraw(data.region);
  }
}

struct DrawSnapGizmo {
  wmGizmo gizmo;
  ed::transform::SnapObjectContext *snap;
};

static void draw_snap_gizmo_setup(wmGizmo *gizmo)
{
  reinterpret_cast<DrawSnapGizmo *>(gizmo)->snap = ed::transform::snap_object_context_create();
  gizmo->flag |= WM_GIZMO_HIDDEN_KEYMAP;
}

static void draw_snap_gizmo_free(wmGizmo *gizmo)
{
  ed::transform::snap_object_context_destroy(reinterpret_cast<DrawSnapGizmo *>(gizmo)->snap);
}

/* Tool-owned hover gizmo. Query the same unanchored point used by draw_invoke,
 * without starting a modal operation or creating source geometry. */
static void draw_snap_hover(const bContext *context, wmGizmo *gizmo)
{
  bContext *C = const_cast<bContext *>(context);
  bToolRef *tool = WM_toolsystem_ref_from_context(C);
  ARegion *region = CTX_wm_region(C);
  const auto *rv3d = CTX_wm_region_view3d(C);
  const wmEvent *event_state = CTX_wm_window(C)->runtime->eventstate;
  if (!tool || !rv3d || !event_state || (rv3d->rflag & RV3D_NAVIGATING) || !exact_draw_poll(C)) {
    return;
  }
  wmEvent event = *event_state;
  event.mval[0] = event.xy[0] - region->winrct.xmin;
  event.mval[1] = event.xy[1] - region->winrct.ymin;
  if (event.mval[0] < 0 || event.mval[1] < 0 || event.mval[0] >= region->winx ||
      event.mval[1] >= region->winy)
  {
    return;
  }
  auto *snap = reinterpret_cast<DrawSnapGizmo *>(gizmo)->snap;
  if (STREQ(tool->idname, "builtin.mesh_sketch_dimension")) {
    if (ED_area_find_region_xy_visual(CTX_wm_area(C), RGN_TYPE_ANY, event.xy) == region) {
      sketch::draw_dimension_hover(C, snap, event);
    }
    return;
  }
  const bool guide = STREQ(tool->idname, "builtin.mesh_sketch_guide");
  if (guide || STREQ(tool->idname, "builtin.mesh_sketch_erase")) {
    sketch::draw_edge_hover(C, snap, float2(event.mval), guide);
    return;
  }
  const char *operator_id =
      STREQ(tool->idname, "builtin.nurbs_draw_line")      ? "CURVE_OT_draw_line" :
      STREQ(tool->idname, "builtin.nurbs_draw_spline")    ? "CURVE_OT_draw_spline" :
      STREQ(tool->idname, "builtin.nurbs_draw_arc")       ? "CURVE_OT_draw_arc" :
      STREQ(tool->idname, "builtin.nurbs_draw_ellipse")   ? "CURVE_OT_draw_ellipse" :
      STREQ(tool->idname, "builtin.nurbs_draw_polygon")   ? "CURVE_OT_draw_polygon" :
      STREQ(tool->idname, "builtin.nurbs_draw_rectangle") ? "CURVE_OT_draw_rectangle" :
      STREQ(tool->idname, "builtin.nurbs_draw_circle")    ? "CURVE_OT_draw_circle" :
      STREQ(tool->idname, "builtin.mesh_sketch_rotate")   ? "VIEW3D_OT_mesh_sketch_rotate" :
                                                            nullptr;
  if (!operator_id) {
    return;
  }
  for (const char *id : {"CURVE_OT_draw_line",
                         "CURVE_OT_draw_spline",
                         "CURVE_OT_draw_arc",
                         "CURVE_OT_draw_circle",
                         "CURVE_OT_draw_ellipse",
                         "CURVE_OT_draw_polygon",
                         "CURVE_OT_draw_rectangle",
                         "VIEW3D_OT_mesh_sketch_rotate"})
  {
    if (WM_operator_find_modal_by_type(CTX_wm_window(C), WM_operatortype_find(id, false))) {
      return;
    }
  }
  const auto *settings = CTX_data_scene(C)->toolsettings;
  if (bool(settings->snap_flag & SCE_SNAP) == bool(event.modifier & KM_CTRL) &&
      !ed::exact_drawing::mesh_edit_poll(C))
  {
    return;
  }
  DrawData data;
  data.source = ed::exact_drawing::Source::begin(C, nullptr);
  if (!data.source) {
    return;
  }
  bool invertible;
  data.inverse = math::invert(double4x4(data.source->object().object_to_world()), invertible);
  if (!invertible) {
    return;
  }
  PointerRNA properties;
  wmOperator op{};
  op.type = WM_operatortype_find(operator_id, true);
  WM_toolsystem_ref_properties_ensure_ex(tool, op.type->idname, op.type->srna, &properties);
  op.ptr = &properties;
  op.customdata = &data;
  data.rotate = is_rotate(&op);
  data.spline = is_spline(&op);
  data.circle = is_circle(&op);
  data.shape = shape_type(&op);
  data.shape_mode = data.shape ? RNA_enum_get(op.ptr, "mode") : 0;
  data.arc_mode = data.rotate ? 0 :
                  is_arc(&op) || data.circle ? RNA_enum_get(op.ptr, "mode") : -1;
  data.region = region;
  data.plane_origin = CTX_data_scene(C)->cursor.location;
  data.plane_normal = (data.arc_mode >= 0 || data.shape) ?
                          float3(0, 0, 1) :
                          math::normalize(float3(rv3d->viewinv[2]));
  data.snap = snap;
  update_mouse(C, &op, &event, false);
  draw_preview(C, region, &op);
}

static int draw_snap_hover_test_select(bContext *C, wmGizmo *, const int[2])
{
  ED_region_tag_redraw_editor_overlays(CTX_wm_region(C));
  return -1; /* Feedback never captures a drawing click. */
}

static void draw_snap_hover_setup(const bContext *, wmGizmoGroup *group)
{
  WM_gizmo_new("VIEW3D_GT_nurbs_draw_snap", group, nullptr);
}

static void arc_num_reset(bContext *C, DrawData &data)
{
  initNumInput(&data.num);
  data.num.idx_max = 0;
  data.num.unit_sys = CTX_data_scene(C)->unit.system;
  data.num.unit_type[0] = data.arc_mode == 0 && data.points.size() == 2 ? B_UNIT_ROTATION :
                                                                          B_UNIT_LENGTH;
  data.num.flag |= NUM_USE_DOUBLE;
  data.numeric_mode = DrawNumericMode::Automatic;
  data.numeric_label.clear();
}

static void draw_num_input_begin(bContext *C,
                                 DrawData &data,
                                 const DrawNumericMode mode,
                                 const char *label)
{
  initNumInput(&data.num);
  data.num.idx_max = 0;
  data.num.unit_sys = CTX_data_scene(C)->unit.system;
  data.num.unit_type[0] = mode == DrawNumericMode::Angle    ? B_UNIT_ROTATION :
                          mode == DrawNumericMode::Segments ? B_UNIT_NONE :
                                                              B_UNIT_LENGTH;
  if (mode == DrawNumericMode::Segments) {
    data.num.val_flag[0] |= NUM_NO_FRACTION;
  }
  data.num.flag |= NUM_USE_DOUBLE;
  data.numeric_mode = mode;
  data.numeric_label = label;
}

static void draw_apply_segment_input(wmOperator *op)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  if (data.numeric_mode != DrawNumericMode::Segments || !hasNumInput(&data.num)) {
    return;
  }
  double count = RNA_int_get(op->ptr, "preview_points");
  if (!applyNumInput(&data.num, &count)) {
    return;
  }
  const int minimum = draw_segment_minimum(
      data.source->analytic(), data.source->mesh(), data.circle, data.shape, data.arc_mode);
  RNA_int_set(op->ptr, "preview_points", std::clamp(int(std::lround(count)), minimum, 256));
}

static double3 arc_project(const DrawData &data, const double3 &point)
{
  const double3 normal = math::normalize(double3(data.plane_normal));
  return point - normal * math::dot(point - data.points[0], normal);
}

static std::array<double3, 2> arc_plane_axes(const double3 &normal)
{
  const double3 n = math::normalize(normal);
  const double3 reference = std::abs(n.x) < 0.99 ? double3(1, 0, 0) : double3(0, 1, 0);
  const double3 y = math::normalize(math::cross(n, reference));
  return {math::normalize(math::cross(y, n)), y};
}

static void arc_set_chord_plane(DrawData &data)
{
  const double3 chord = math::normalize(data.points[1] - data.points[0]);
  double3 normal(data.arc_reference_normal);
  if (data.arc_perpendicular) {
    normal = math::cross(chord, normal);
  }
  normal -= chord * math::dot(chord, normal);
  if (math::length_squared(normal) < 1e-8) {
    /* Vertical chord: choose the reference-plane axis facing the view most directly. */
    const auto [x, y] = arc_plane_axes(double3(data.arc_reference_normal));
    const auto *rv3d = static_cast<RegionView3D *>(data.region->regiondata);
    const double3 view(rv3d->viewinv[2]);
    normal = data.arc_vertical_axis == 0                                 ? x :
             data.arc_vertical_axis == 1                                 ? y :
             std::abs(math::dot(x, view)) > std::abs(math::dot(y, view)) ? x :
                                                                           y;
    normal -= chord * math::dot(chord, normal);
  }
  data.plane_normal = float3(math::normalize(normal));
  data.plane_origin = float3(data.points[0]);
}

static void arc_update(bContext * /*C*/, wmOperator *op, const wmEvent *event)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  if (data.points.is_empty()) {
    return;
  }
  const double3 original = data.current;
  /* Endpoint chords may leave the initial plane through snapping or axis constraints.
   * Once the chord is fixed, use a plane containing it. */
  if (data.arc_mode == 0 || data.points.size() == 2) {
    data.current = arc_project(data, data.current);
  }
  const bool free = event->modifier & KM_ALT;
  const bool geometry_snap = data.snap_type != SCE_SNAP_TO_NONE &&
                             data.snap_type != SCE_SNAP_TO_GRID;
  const double increment = angle_increment(op, data);
  auto snap_angle = [&](const double angle) {
    if (free || geometry_snap || !RNA_boolean_get(op->ptr, "use_angle_snap")) {
      return angle;
    }
    const double nearest = std::round(angle / increment) * increment;
    return std::abs(nearest - angle) < 6 * M_PI / 180 ? nearest : angle;
  };
  if (data.points.size() == 1 && data.arc_mode == 0 && data.axis < 0 && !data.shift_direction &&
      (!hasNumInput(&data.num) || data.numeric_mode == DrawNumericMode::Segments))
  {
    const auto [x, y] = arc_plane_axes(double3(data.plane_normal));
    const double3 radial = data.current - data.points[0];
    const double angle = snap_angle(std::atan2(math::dot(radial, y), math::dot(radial, x)));
    data.current = data.points[0] +
                   math::length(radial) * (x * std::cos(angle) + y * std::sin(angle));
  }
  const auto [compass_x, compass_y] = arc_plane_axes(double3(data.plane_normal));
  const double3 compass_direction = (data.points.size() == 2 ? data.points[1] : data.current) -
                                    data.points[0];
  if (data.arc_compass_locked) {
    data.arc_compass_rotation = data.arc_compass_locked_rotation;
  }
  else if (math::length_squared(compass_direction) > 1e-20) {
    data.arc_compass_rotation = std::atan2(math::dot(compass_direction, compass_y),
                                           math::dot(compass_direction, compass_x));
  }
  if (data.points.size() == 2) {
    if (data.arc_mode == 0) {
      if (data.numeric_mode == DrawNumericMode::Radius && hasNumInput(&data.num)) {
        const double3 x = math::normalize(data.points[1] - data.points[0]);
        const double3 y = math::normalize(math::cross(double3(data.plane_normal), x));
        double radius = math::distance(data.points[0], data.points[1]);
        applyNumInput(&data.num, &radius);
        radius = std::abs(radius);
        data.points[1] = data.points[0] + x * radius;
        if (data.point_vertices.size() > 1) {
          data.point_vertices[1] = 0;
        }
        data.current_vertex = 0;
        data.arc_radius = radius;
        data.current = data.points[0] +
                       radius * (x * std::cos(data.arc_sweep) + y * std::sin(data.arc_sweep));
      }
      else {
        const double3 x = math::normalize(data.points[1] - data.points[0]);
        const double3 y = math::normalize(math::cross(double3(data.plane_normal), x));
        const double3 radial = data.current - data.points[0];
        const double raw = std::atan2(math::dot(radial, y), math::dot(radial, x));
        if (math::length_squared(radial) > 1e-20) {
          data.arc_accumulated = std::clamp(
              data.arc_accumulated + std::remainder(raw - data.arc_previous_angle, 2 * M_PI),
              -2 * M_PI,
              2 * M_PI);
          data.arc_previous_angle = raw;
        }
        /* RCAD snaps angles in the drawing-plane basis, including when the start was
         * geometry-snapped between angular increments. Keep that offset in the sweep. */
        const auto [plane_x, plane_y] = arc_plane_axes(double3(data.plane_normal));
        const double start_angle = std::atan2(math::dot(x, plane_y), math::dot(x, plane_x));
        data.arc_sweep = snap_angle(data.arc_accumulated + start_angle) - start_angle;
        if (hasNumInput(&data.num) && data.numeric_mode != DrawNumericMode::Segments) {
          applyNumInput(&data.num, &data.arc_sweep);
        }
        data.arc_sweep = std::clamp(data.arc_sweep, -2 * M_PI, 2 * M_PI);
        data.current = data.points[0] +
                       math::distance(data.points[0], data.points[1]) *
                           (x * std::cos(data.arc_sweep) + y * std::sin(data.arc_sweep));
      }
    }
    else if (data.arc_mode == 1) {
      const double3 chord = data.points[1] - data.points[0];
      const double3 midpoint = (data.points[0] + data.points[1]) / 2;
      const double3 side = math::normalize(math::cross(double3(data.plane_normal), chord));
      double height = math::dot(data.current - midpoint, side);
      const double current_side = height < 0 ? -1.0 : 1.0;
      const double half_chord = math::length(chord) / 2;
      if (!free && !geometry_snap && RNA_boolean_get(op->ptr, "use_angle_snap") &&
          std::abs(std::abs(height) - half_chord) < math::length(chord) * 0.06)
      {
        height = std::copysign(half_chord, height);
      }
      if (hasNumInput(&data.num) && data.numeric_mode != DrawNumericMode::Segments) {
        applyNumInput(&data.num, &height);
        if (ELEM(data.numeric_mode, DrawNumericMode::Radius, DrawNumericMode::Sagitta)) {
          height = std::copysign(std::abs(height), current_side);
        }
      }
      data.current = midpoint + side * height;
    }
    else if (hasNumInput(&data.num) && data.numeric_mode != DrawNumericMode::Segments) {
      const double3 delta = data.current - data.points[0];
      double length = math::length(delta);
      applyNumInput(&data.num, &length);
      if (math::length_squared(delta) > 0) {
        data.current = data.points[0] + math::normalize(delta) * length;
      }
    }
  }
  if (math::distance(original, data.current) > 1e-8) {
    data.current_vertex = 0;
  }
  DrawMeasurement measurement;
  if (data.points.size() == 1) {
    measurement = {data.rotate ? "Reference Length" : data.arc_mode == 0 ? "Radius" : "Chord",
                   math::distance(data.points[0], data.current)};
  }
  else if (data.arc_mode == 0) {
    measurement = {data.rotate ? "Angle" : "Sweep", data.arc_sweep, true};
  }
  else if (data.arc_mode == 1) {
    const double3 midpoint = (data.points[0] + data.points[1]) / 2;
    const double3 side = math::normalize(
        math::cross(double3(data.plane_normal), data.points[1] - data.points[0]));
    measurement = {"Sagitta", math::dot(data.current - midpoint, side)};
  }
  else {
    measurement = {"Chord", math::distance(data.points[0], data.points[1])};
  }
  data.status_prompt = data.points.size() == 1 ?
                          (data.rotate        ? "Place reference point (2/3)" :
                           data.arc_mode == 0 ? "Place start / radius (2/3)" :
                                                "Place end (2/3)") :
                          (data.rotate        ? "Confirm angle (3/3)" :
                           data.arc_mode == 0 ? "Place sweep (3/3)" :
                           data.arc_mode == 1 ? "Place bulge (3/3)" :
                                                "Place point on arc (3/3)");
  data.measurements.clear();
  data.measurements.append(measurement);
}

static void arc_compass_update_shift_lock(DrawData &data, const wmEvent *event)
{
  if (event->type == EVT_LEFTSHIFTKEY) {
    if (event->val == KM_PRESS) {
      data.arc_compass_shift_left = true;
    }
    else if (event->val == KM_RELEASE) {
      data.arc_compass_shift_left = false;
    }
  }
  else if (event->type == EVT_RIGHTSHIFTKEY) {
    if (event->val == KM_PRESS) {
      data.arc_compass_shift_right = true;
    }
    else if (event->val == KM_RELEASE) {
      data.arc_compass_shift_right = false;
    }
  }
  else if (!(event->modifier & KM_SHIFT)) {
    /* Also recover if Shift was released while the pointer was outside the 3D View region. */
    data.arc_compass_shift_left = false;
    data.arc_compass_shift_right = false;
  }
  else if (!data.arc_compass_shift_left && !data.arc_compass_shift_right) {
    /* The tool can be activated while Shift is already held. */
    data.arc_compass_shift_left = true;
  }

  const bool center_arc = !data.shape && !data.circle && data.arc_mode == 0 && !data.rotate;
  const bool locked = center_arc &&
                      (data.arc_compass_shift_left || data.arc_compass_shift_right);
  if (locked && !data.arc_compass_locked) {
    data.arc_compass_locked_rotation = data.arc_compass_rotation;
  }
  data.arc_compass_locked = locked;
}

static wmOperatorStatus arc_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER) && event->val == KM_PRESS &&
      (data.numeric_mode == DrawNumericMode::Segments ||
       (data.numeric_mode != DrawNumericMode::Automatic && !hasNumInput(&data.num)) ||
       (data.points.size() > 1 && hasNumInput(&data.num))))
  {
    if (hasNumInput(&data.num)) {
      update_mouse(C, op, event);
    }
    arc_num_reset(C, data);
    data.numeric_hold = true;
    ED_region_tag_redraw(data.region);
    return OPERATOR_RUNNING_MODAL;
  }
  const bool confirm = ELEM(event->type, LEFTMOUSE, EVT_RETKEY, EVT_PADENTER) &&
                       event->val == KM_PRESS;
  if (confirm) {
    update_mouse(C, op, event);
    if (data.points.size() == 1) {
      if (math::distance(data.points[0], data.current) <= 1e-9) {
        return OPERATOR_RUNNING_MODAL;
      }
      data.points.append(data.current);
      data.point_vertices.append(data.current_vertex);
      if (data.arc_mode != 0) {
        arc_set_chord_plane(data);
      }
      data.locked = true;
      data.axis = -1;
      data.shift_direction.reset();
      data.arc_previous_angle = data.arc_accumulated = data.arc_sweep = 0;
      arc_num_reset(C, data);
      data.numeric_hold = false;
      update_mouse(C, op, event);
      return OPERATOR_RUNNING_MODAL;
    }
    if (data.rotate) {
      const bool changed = data.arc_valid;
      if (changed && !data.source->mesh() &&
          !rotate_native_selection(C, data, data.arc_sweep, false))
      {
        BKE_report(op->reports, RPT_WARNING, data.rotation_error.c_str());
        return OPERATOR_RUNNING_MODAL;
      }
      data.rotation_committed = changed;
      draw_exit(C, op);
      return changed ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
    }
    Vector<double3> points = data.points;
    if (data.arc_mode != 0) {
      points.append(data.current);
    }
    std::string error;
    if (!drawing_arc(data.source->uses_analytic_support(),
                     points,
                     data.arc_mode,
                     double3(data.plane_normal),
                     data.arc_sweep,
                     data.inverse,
                     error))
    {
      BKE_report(op->reports, RPT_WARNING, error.c_str());
      return OPERATOR_RUNNING_MODAL;
    }
    std::ostringstream input;
    input << std::setprecision(17);
    const auto index = ed::exact_drawing::Index::build(data.source->source().geometry());
    for (const int i : points.index_range()) {
      const auto *vertex = i < data.point_vertices.size() && index ?
                               index->vertex(data.point_vertices[i]) :
                               nullptr;
      const double3 local = vertex && math::distance(
                                          math::transform_point(
                                              double4x4(data.source->object().object_to_world()),
                                              double3(vertex->position)),
                                          points[i]) <= 1e-10 ?
                                double3(vertex->position) :
                                math::transform_point(data.inverse, points[i]);
      input << local.x << ' ' << local.y << ' ' << local.z << '\n';
    }
    RNA_string_set(op->ptr, "points", input.str().c_str());
    RNA_float_set_array(op->ptr, "plane_normal", &data.plane_normal.x);
    RNA_float_set(op->ptr, "sweep", float(data.arc_sweep));
    std::ostringstream sweep;
    sweep << std::setprecision(17) << data.arc_sweep;
    RNA_string_set(op->ptr, "sweep_exact", sweep.str().c_str());
    std::ostringstream references;
    references << data.point_vertices[data.arc_mode == 0 ? 1 : 0] << ' '
               << (data.arc_mode == 0 ? data.current_vertex : data.point_vertices[1]);
    RNA_string_set(op->ptr, "vertex_references", references.str().c_str());
    return draw_commit_and_exit(C, op);
  }
  if (event->val == KM_PRESS && draw_handle_numeric_event(C, data, event)) {
    update_mouse(C, op, event);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val == KM_PRESS) {
    if (event->type == EVT_BACKSPACEKEY && data.points.size() > 1) {
      data.points.remove_last();
      data.point_vertices.remove_last();
      data.plane_normal = data.arc_reference_normal;
      data.arc_sweep = data.arc_accumulated = data.arc_previous_angle = 0;
      arc_num_reset(C, data);
    }
    else if (event->type == EVT_LKEY && data.points.size() == 1) {
      data.locked = !data.locked;
      if (data.locked) {
        data.arc_reference_normal = data.plane_normal;
      }
    }
    else if (event->type == EVT_PKEY) {
      data.arc_perpendicular = !data.arc_perpendicular;
      if (data.points.size() == 2) {
        const double3 chord = math::normalize(data.points[1] - data.points[0]);
        if (std::abs(math::dot(chord, double3(data.arc_reference_normal))) > 0.99) {
          /* For a vertical chord, P alternates its two reference-plane orientations. */
          const double3 x = arc_plane_axes(double3(data.arc_reference_normal))[0];
          data.arc_vertical_axis = std::abs(math::dot(x, double3(data.plane_normal))) > 0.5 ? 1 :
                                                                                              0;
        }
        arc_set_chord_plane(data);
      }
      else {
        const double3 chord = data.current - data.points[0];
        const double3 n = math::cross(chord, double3(data.arc_reference_normal));
        if (data.arc_perpendicular && math::length_squared(n) > 1e-12) {
          data.plane_normal = float3(math::normalize(n));
        }
        else {
          data.plane_normal = data.arc_reference_normal;
        }
      }
      data.arc_previous_angle = data.arc_accumulated = data.arc_sweep = 0;
    }
    else if (ELEM(event->type, EVT_XKEY, EVT_YKEY, EVT_ZKEY)) {
      const int axis = event->type == EVT_XKEY ? 0 : event->type == EVT_YKEY ? 1 : 2;
      if (data.points.size() == 2 || data.arc_mode == 0) {
        double3 normal(0);
        normal[axis] = 1;
        const double3 bridge = data.points.size() == 2 ? data.points[1] - data.points[0] :
                                                         double3(0);
        if (math::length_squared(bridge) == 0 ||
            std::abs(math::dot(math::normalize(bridge), normal)) < 1e-6)
        {
          data.plane_normal = float3(normal);
          if (data.points.size() == 1) {
            data.arc_reference_normal = data.plane_normal;
            data.arc_perpendicular = false;
          }
        }
        data.arc_previous_angle = data.arc_accumulated = data.arc_sweep = 0;
      }
      else {
        data.axis = data.axis == axis ? -1 : axis;
      }
    }
    else if (event->type == EVT_NKEY && data.points.size() == 1) {
      data.axis = data.axis == 3 ? -1 : 3;
    }
  }
  if (event->type == MOUSEMOVE || event->val == KM_PRESS ||
      ELEM(event->type, EVT_LEFTSHIFTKEY, EVT_RIGHTSHIFTKEY))
  {
    update_mouse(C, op, event);
    return OPERATOR_RUNNING_MODAL;
  }
  return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
}

static const ed::exact_drawing::Curve *find_curve(const ed::exact_drawing::Geometry &geometry,
                                                  const int64_t id)
{
  for (const auto &curve : geometry.curves) {
    if (curve.id == id) {
      return &curve;
    }
  }
  return nullptr;
}

/* Selected native edges replace RCAD's mesh-chain Catmull-Rom reconstruction.
 * Projection refines parameters on the original rational supports, never on display wires. */
static bool circle_load_chains(DrawData &data, std::string &error)
{
  const auto &snapshot = data.source->source();
  const auto &geometry = snapshot.geometry();
  Vector<const ed::exact_drawing::Edge *> pending;
  for (const auto &edge : geometry.edges) {
    if (snapshot.selection().edges.contains(edge.id)) {
      pending.append(&edge);
    }
  }
  while (!pending.is_empty()) {
    Vector<const ed::exact_drawing::Edge *> chain;
    chain.append(pending.pop_last());
    for (int i = 0; i < chain.size(); i++) {
      for (int j = pending.size() - 1; j >= 0; j--) {
        const auto *a = chain[i], *b = pending[j];
        if (ELEM(a->vertex_ids[0], b->vertex_ids[0], b->vertex_ids[1]) ||
            ELEM(a->vertex_ids[1], b->vertex_ids[0], b->vertex_ids[1]))
        {
          chain.append(b);
          pending.remove_and_reorder(j);
        }
      }
    }
    data.circle_chains.append(std::move(chain));
  }
  const int count = data.arc_mode == 3 ? 2 : 3;
  if (data.circle_chains.size() != count) {
    error = count == 2 ? "Select two separate native curve chains for Tangent to 2 Curves" :
                         "Select three separate native curve chains for Tangent to 3 Curves";
    return false;
  }
  const double4x4 transform(data.source->object().object_to_world());
  Vector<double3> plane_points;
  for (const auto &chain : data.circle_chains) {
    for (const auto *edge : chain) {
      const auto *curve = find_curve(geometry, edge->curve_id);
      if (!curve) {
        return false;
      }
      Vector<float3> overlay;
      for (int i = 0; i <= 32; i++) {
        const double t = edge->parameter_range[0] +
                         (edge->parameter_range[1] - edge->parameter_range[0]) * i / 32;
        const auto sample = evaluate_curve(*curve, t);
        if (!sample) {
          return false;
        }
        const double3 world = math::transform_point(transform, sample->position);
        overlay.append(float3(world));
        plane_points.append(world);
      }
      data.circle_curve_overlays.append(std::move(overlay));
    }
  }
  double3 normal(0);
  const double3 origin = plane_points[0];
  double3 direction(0);
  for (const double3 &point : plane_points) {
    if (math::length_squared(point - origin) > math::length_squared(direction)) {
      direction = point - origin;
    }
  }
  for (const double3 &point : plane_points) {
    const double3 cross = math::cross(direction, point - origin);
    if (math::length_squared(cross) > math::length_squared(normal)) {
      normal = cross;
    }
  }
  if (math::length_squared(normal) < 1e-20) {
    error = "Tangent curves must define a common plane";
    return false;
  }
  normal = math::normalize(normal);
  const double scale = std::max(1.0, math::length(direction));
  for (const double3 &point : plane_points) {
    if (std::abs(math::dot(point - origin, normal)) > scale * 1e-6) {
      error = "Tangent circle construction requires coplanar curves";
      return false;
    }
  }
  data.circle_solution_seed = double3(0);
  for (const double3 &point : plane_points) {
    data.circle_solution_seed += point / plane_points.size();
  }
  data.plane_origin = float3(origin);
  data.plane_normal = data.arc_reference_normal = float3(normal);
  return true;
}

static double3 circle_contact(const DrawData &data,
                              const int chain_index,
                              const double3 &center,
                              const bool farthest = false,
                              double *tangent_error = nullptr,
                              ed::exact_drawing::MeshContact *mesh_contact = nullptr)
{
  const auto &geometry = data.source->source().geometry();
  const double4x4 transform(data.source->object().object_to_world());
  double best = farthest ? -DBL_MAX : DBL_MAX;
  double3 contact(0);
  for (const auto *edge : data.circle_chains[chain_index]) {
    const auto *curve = find_curve(geometry, edge->curve_id);
    auto position = [&](const double t) {
      return math::transform_point(transform, evaluate_curve(*curve, t)->position);
    };
    auto score = [&](const double t) {
      const double distance = math::length_squared(position(t) - center);
      return farthest ? -distance : distance;
    };
    const double lo = edge->parameter_range[0], hi = edge->parameter_range[1];
    double parameter = lo, best_score = DBL_MAX;
    for (int i = 0; i <= 64; i++) {
      const double t = lo + (hi - lo) * i / 64;
      const double value = score(t);
      if (value < best_score) {
        best_score = value;
        parameter = t;
      }
    }
    double a = std::max(lo, parameter - (hi - lo) / 64);
    double b = std::min(hi, parameter + (hi - lo) / 64);
    for (int j = 0; j < 32; j++) {
      const double l = a + (b - a) / 3, r = b - (b - a) / 3;
      if (score(l) < score(r)) {
        b = r;
      }
      else {
        a = l;
      }
    }
    for (const double t : {lo, (a + b) / 2, hi}) {
      const double3 point = position(t);
      const double distance = math::length_squared(point - center);
      if ((farthest && distance > best) || (!farthest && distance < best)) {
        best = distance;
        contact = point;
        if (mesh_contact) {
          *mesh_contact = {int(edge->id - 1), t, evaluate_curve(*curve, t)->position};
        }
        if (tangent_error) {
          const double h = (hi - lo) * 1e-6;
          const double3 tangent = position(std::min(hi, t + h)) - position(std::max(lo, t - h));
          *tangent_error = math::length_squared(tangent) > 0 && distance > 0 ?
                               std::abs(math::dot(math::normalize(tangent),
                                                  math::normalize(center - point))) :
                               1;
        }
      }
    }
  }
  return contact;
}

static bool circle_solve_tangent(DrawData &data, const double3 &seed)
{
  const auto [x, y] = arc_plane_axes(double3(data.plane_normal));
  const double3 n = math::normalize(double3(data.plane_normal));
  double3 center = seed - n * math::dot(seed - double3(data.plane_origin), n);
  static constexpr int signs[8][3] = {{1, 1, 1},
                                      {-1, -1, -1},
                                      {1, 1, -1},
                                      {1, -1, 1},
                                      {-1, 1, 1},
                                      {-1, -1, 1},
                                      {-1, 1, -1},
                                      {1, -1, -1}};
  auto contact = [&](const int i, const double3 &c) {
    return circle_contact(data, i, c, data.arc_mode == 4 && signs[data.circle_solution][i] < 0);
  };
  for (int iteration = 0; iteration < 40; iteration++) {
    const double3 a = contact(0, center), b = contact(1, center);
    const double ra = math::distance(center, a), rb = math::distance(center, b);
    if (ra < 1e-9 || rb < 1e-9) {
      return false;
    }
    if (data.arc_mode == 3) {
      const double3 diff = b - a;
      const double3 rail = math::cross(diff, n);
      if (math::length_squared(rail) < 1e-18) {
        return false;
      }
      const double3 mid = (a + b) / 2;
      const double3 next = mid +
                           rail * (math::dot(center - mid, rail) / math::length_squared(rail));
      if (math::distance(center, next) < 1e-9) {
        break;
      }
      center = next;
    }
    else {
      const double3 c = contact(2, center);
      const double rc = math::distance(center, c);
      if (rc < 1e-9) {
        return false;
      }
      const double f = rb - ra, g = rc - ra;
      if (std::max(std::abs(f), std::abs(g)) < 1e-8 * std::max(1.0, ra)) {
        break;
      }
      const double3 df = (center - b) / rb - (center - a) / ra;
      const double3 dg = (center - c) / rc - (center - a) / ra;
      const double a00 = math::dot(df, x), a01 = math::dot(df, y);
      const double a10 = math::dot(dg, x), a11 = math::dot(dg, y);
      const double det = a00 * a11 - a01 * a10;
      if (std::abs(det) < 1e-12) {
        return false;
      }
      const double3 step = x * ((-f * a11 + g * a01) / det) + y * ((-g * a00 + f * a10) / det);
      center += step * 0.8;
      if (!std::isfinite(math::length_squared(center))) {
        return false;
      }
    }
  }
  data.circle_contacts.clear();
  data.mesh_circle_contacts.clear();
  double radius = 0;
  for (const int i : data.circle_chains.index_range()) {
    double tangent_error = 1;
    const bool farthest = data.arc_mode == 4 && signs[data.circle_solution][i] < 0;
    ed::exact_drawing::MeshContact mesh_contact;
    const double3 point = circle_contact(
        data, i, center, farthest, &tangent_error, data.source->mesh() ? &mesh_contact : nullptr);
    if (tangent_error > 1e-4) {
      data.circle_contacts.clear();
      return false;
    }
    data.circle_contacts.append(point);
    if (data.source->mesh()) {
      data.mesh_circle_contacts.append(mesh_contact);
    }
    radius += math::distance(center, data.circle_contacts.last()) / data.circle_chains.size();
  }
  for (const double3 &p : data.circle_contacts) {
    if (std::abs(math::distance(center, p) - radius) > 1e-6 * std::max(1.0, radius)) {
      data.circle_contacts.clear();
      return false;
    }
  }
  data.circle_center = center;
  data.arc_radius = radius;
  data.current = center + x * radius;
  data.points[0] = center;
  return radius > 1e-8;
}

static void circle_update(wmOperator *op)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  if (data.points.is_empty()) {
    return;
  }
  data.measurements.clear();
  if (data.arc_mode >= 3) {
    /* The addon holds the three-curve solution while the pointer moves. Tab
     * solves the next contact configuration from the source curves again. */
    if (data.arc_mode == 3 || !data.circle_tangent_valid) {
      data.circle_tangent_valid = circle_solve_tangent(
          data, data.arc_mode == 4 ? data.circle_solution_seed : data.current);
    }
    if (!data.circle_tangent_valid) {
      data.circle_contacts.clear();
      data.mesh_circle_contacts.clear();
      data.current = data.points[0];
      data.status_prompt = "No tangent solution";
    }
    else {
      data.points[0] = data.circle_center;
      data.current = data.circle_center +
                     arc_plane_axes(double3(data.plane_normal))[0] * data.arc_radius;
      data.status_prompt = data.arc_mode == 3 ? "Move center" : nullptr;
    }
    return;
  }
  /* Circle planes follow the live radius/diameter before the last placement. */
  if (data.points.size() == 1) {
    const double3 bridge = data.current - data.points[0];
    const double3 up(data.arc_reference_normal);
    if (math::length_squared(bridge) > 1e-16) {
      const double3 dir = math::normalize(bridge);
      if (data.arc_perpendicular || std::abs(math::dot(dir, up)) > 0.995) {
        double3 normal = math::cross(dir, up);
        if (math::length_squared(normal) < 1e-12) {
          const auto [x, y] = arc_plane_axes(up);
          const auto *rv3d = static_cast<RegionView3D *>(data.region->regiondata);
          const double3 view(rv3d->viewinv[2]);
          normal = data.arc_vertical_axis == 0                                 ? x :
                   data.arc_vertical_axis == 1                                 ? y :
                   std::abs(math::dot(view, x)) > std::abs(math::dot(view, y)) ? x :
                                                                                 y;
        }
        data.plane_normal = float3(math::normalize(normal));
      }
      else {
        data.plane_normal = data.arc_reference_normal;
      }
    }
    data.current = arc_project(data, data.current);
  }
  else if (data.arc_mode == 2) {
    /* RCAD's three-point circle lets the third point establish its plane. */
    const double3 n = math::cross(data.points[1] - data.points[0], data.current - data.points[0]);
    if (math::length_squared(n) > 1e-16 && !data.arc_perpendicular) {
      data.plane_normal = float3(math::normalize(n));
    }
    data.current = arc_project(data, data.current);
  }
  data.status_prompt = data.points.size() == 2 ? "Place third point (3/3)" :
                      data.arc_mode == 0      ? "Place radius (2/2)" :
                      data.arc_mode == 1      ? "Place diameter endpoint (2/2)" :
                                                "Place second point (2/3)";
  if (data.points.size() == 1) {
    data.measurements.append(
        {data.arc_mode == 0 ? "Radius" : data.arc_mode == 1 ? "Diameter" : "Chord",
         math::distance(data.points[0], data.current)});
  }
}

static wmOperatorStatus circle_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER) && event->val == KM_PRESS &&
      (hasNumInput(&data.num) || data.numeric_mode != DrawNumericMode::Automatic))
  {
    if (hasNumInput(&data.num)) {
      update_mouse(C, op, event);
    }
    arc_num_reset(C, data);
    data.numeric_hold = true;
    ED_region_tag_redraw(data.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val == KM_PRESS && ELEM(event->type, LEFTMOUSE, EVT_RETKEY, EVT_PADENTER)) {
    update_mouse(C, op, event);
    if (data.arc_mode >= 3 && !data.circle_tangent_valid) {
      BKE_report(op->reports, RPT_WARNING, "No valid tangent circle to confirm");
      return OPERATOR_RUNNING_MODAL;
    }
    if (data.arc_mode == 2 && data.points.size() == 1) {
      if (math::distance(data.current, data.points[0]) <= 1e-9) {
        return OPERATOR_RUNNING_MODAL;
      }
      data.points.append(data.current);
      data.point_vertices.append(data.current_vertex);
      data.locked = true;
      data.axis = -1;
      arc_set_chord_plane(data);
      arc_num_reset(C, data);
      data.numeric_hold = false;
      update_mouse(C, op, event);
      return OPERATOR_RUNNING_MODAL;
    }
    Vector<double3> points = data.points;
    points.append(data.current);
    std::string error;
    if (!drawing_circle(data.source->uses_analytic_support(),
                        points,
                        data.arc_mode,
                        double3(data.plane_normal),
                        data.inverse,
                        error))
    {
      BKE_report(op->reports, RPT_WARNING, error.c_str());
      return OPERATOR_RUNNING_MODAL;
    }
    std::ostringstream input;
    input << std::setprecision(17);
    for (const double3 &world : points) {
      const double3 local = math::transform_point(data.inverse, world);
      input << local.x << ' ' << local.y << ' ' << local.z << '\n';
    }
    RNA_string_set(op->ptr, "points", input.str().c_str());
    RNA_float_set_array(op->ptr, "plane_normal", &data.plane_normal.x);
    if (data.source->mesh() && data.arc_mode >= 3 &&
        RNA_boolean_get(op->ptr, "anchor_tangent_markers"))
    {
      std::ostringstream contacts;
      contacts << std::setprecision(17);
      for (const ed::exact_drawing::MeshContact &contact : data.mesh_circle_contacts) {
        contacts << contact.edge_index << ' ' << contact.parameter << ' ' << contact.position.x
                 << ' ' << contact.position.y << ' ' << contact.position.z << '\n';
      }
      RNA_string_set(op->ptr, "mesh_tangent_contacts", contacts.str().c_str());
    }
    const int64_t seam = data.arc_mode == 0 ? data.current_vertex : data.point_vertices[0];
    std::ostringstream references;
    references << (data.arc_mode >= 3 ? 0 : seam) << ' ' << (data.arc_mode >= 3 ? 0 : seam);
    RNA_string_set(op->ptr, "vertex_references", references.str().c_str());
    return draw_commit_and_exit(C, op);
  }
  if (event->val == KM_PRESS && draw_handle_numeric_event(C, data, event)) {
    update_mouse(C, op, event);
    return OPERATOR_RUNNING_MODAL;
  }
  if (data.arc_mode >= 3 && event->type == EVT_TKEY && event->val == KM_PRESS) {
    RNA_boolean_set(
        op->ptr, "anchor_tangent_markers", !RNA_boolean_get(op->ptr, "anchor_tangent_markers"));
    rebuild_preview(op);
    ED_region_tag_redraw(data.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (data.arc_mode >= 3) {
    if (event->type == EVT_TABKEY && event->val == KM_PRESS && data.arc_mode == 4) {
      data.circle_solution = (data.circle_solution + 1) % 8;
      data.circle_tangent_valid = false;
    }
    if (event->type == MOUSEMOVE || event->val == KM_PRESS) {
      update_mouse(C, op, event);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  /* Plane locking, perpendicular toggling, axis keys and numeric length entry share
   * the native arc input path. Confirmation above has circle-specific stage counts. */
  if (ELEM(event->type, EVT_XKEY, EVT_YKEY, EVT_ZKEY) && event->val == KM_PRESS &&
      data.points.size() == 1)
  {
    const int axis = event->type == EVT_XKEY ? 0 : event->type == EVT_YKEY ? 1 : 2;
    const double3 bridge = data.current - data.points[0];
    if (math::length_squared(bridge) > 1e-16 &&
        std::abs(math::dot(math::normalize(bridge), double3(data.arc_reference_normal))) > 0.99 &&
        axis < 2)
    {
      data.arc_vertical_axis = axis;
    }
    else {
      data.axis = data.axis == axis ? -1 : axis;
    }
    update_mouse(C, op, event);
    return OPERATOR_RUNNING_MODAL;
  }
  return arc_modal(C, op, event);
}

static wmOperatorStatus draw_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  const RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (!rv3d) {
    BKE_report(op->reports, RPT_ERROR, "Start sketch drawing in the 3D View");
    return OPERATOR_CANCELLED;
  }
  std::string error;
  const int circle_mode = is_circle(op) ? RNA_enum_get(op->ptr, "mode") : 0;
  auto source = ed::exact_drawing::Source::begin(
      C, &error, circle_mode >= 3 ? circle_mode - 1 : 0);
  if (!source) {
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  auto *data = MEM_new<DrawData>(__func__);
  data->source = std::move(source);
  data->tool_id = sketch::active_tool_id(C);
  data->rotate = is_rotate(op);
  if (data->rotate && data->source->mesh()) {
    for (Object *object : BKE_view_layer_array_from_objects_in_edit_mode_unique_data(
             *CTX_data_main(C), CTX_data_scene(C), CTX_data_view_layer(C), CTX_wm_view3d(C)))
    {
      BMEditMesh *edit = BKE_editmesh_from_object(object);
      if (!edit || edit->bm->totvertsel == 0) {
        continue;
      }
      const double4x4 to_world(object->object_to_world());
      bool invertible;
      const double4x4 to_local = math::invert(to_world, invertible);
      if (!invertible) {
        MEM_delete(data);
        BKE_report(op->reports, RPT_ERROR, "Rotation requires an invertible object transform");
        return OPERATOR_CANCELLED;
      }
      RotationTarget target{object, edit->bm, to_world, to_local, {}};
      BMIter iter;
      BMVert *vert;
      BM_ITER_MESH (vert, &iter, edit->bm, BM_VERTS_OF_MESH) {
        if (BM_elem_flag_test(vert, BM_ELEM_SELECT) && !BM_elem_flag_test(vert, BM_ELEM_HIDDEN)) {
          target.vertices.append({vert, float3(vert->co)});
        }
      }
      if (!target.vertices.is_empty()) {
        data->rotation_targets.append(std::move(target));
      }
    }
    if (data->rotation_targets.is_empty()) {
      MEM_delete(data);
      BKE_report(op->reports, RPT_INFO, "Select mesh geometry to rotate");
      return OPERATOR_CANCELLED;
    }
  }
  else if (data->rotate && !data->source->has_transform_selection()) {
    MEM_delete(data);
    BKE_report(op->reports, RPT_INFO, "Select geometry to rotate");
    return OPERATOR_CANCELLED;
  }
  if (data->source->mesh()) {
    RNA_boolean_set(op->ptr, "use_global_weld", true);
  }
  data->spline = is_spline(op);
  data->shape = shape_type(op);
  data->shape_mode = data->shape ? RNA_enum_get(op->ptr, "mode") : 0;
  data->keep_foci = data->shape == 1 && data->shape_mode == 1 &&
                    RNA_boolean_get(op->ptr, "keep_foci");
  data->circle = is_circle(op);
  if (data->circle) {
    data->locked = false;
  }
  data->arc_mode = data->rotate ? 0 :
                   is_arc(op) || data->circle ? RNA_enum_get(op->ptr, "mode") : -1;
  draw_clamp_segment_count(op, data->source->analytic(), data->source->mesh());
  bool invertible;
  data->inverse = math::invert(double4x4(data->source->object().object_to_world()), invertible);
  if (!invertible) {
    MEM_delete(data);
    BKE_report(op->reports, RPT_ERROR, "Drawing requires an invertible object transform");
    return OPERATOR_CANCELLED;
  }
  initNumInput(&data->num);
  data->num.idx_max = 0;
  data->num.unit_sys = CTX_data_scene(C)->unit.system;
  data->num.unit_type[0] = B_UNIT_LENGTH;
  data->num.flag |= NUM_USE_DOUBLE;
  data->region = CTX_wm_region(C);
  data->plane_origin = CTX_data_scene(C)->cursor.location;
  data->plane_normal = (data->arc_mode >= 0 || data->shape) ?
                           float3(0, 0, 1) :
                           math::normalize(float3(rv3d->viewinv[2]));
  data->snap = ed::transform::snap_object_context_create();
  data->navigation = ED_view3d_navigation_init(C, nullptr);
  op->customdata = data;
  data->draw_handle = ED_region_draw_cb_activate(
      data->region->runtime->type, draw_preview, op, REGION_DRAW_POST_VIEW);
  if (data->circle && data->arc_mode >= 3 && !circle_load_chains(*data, error)) {
    draw_exit(C, op);
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  update_mouse(C, op, event);
  data->points.append(data->current);
  data->point_vertices.append(data->current_vertex);
  data->plane_origin = float3(data->current);
  data->arc_reference_normal = data->plane_normal;
  if (data->arc_mode >= 0) {
    if (data->circle) {
      circle_update(op);
    }
    else {
      arc_update(C, op, event);
    }
  }
  rebuild_preview(op);
  update_draw_status(C, op);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static bool draw_numeric_shortcut(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (event->val != KM_PRESS) {
    return false;
  }
  auto &data = *static_cast<DrawData *>(op->customdata);
  if (data.numeric_mode != DrawNumericMode::Automatic || hasNumInput(&data.num)) {
    return false;
  }
  DrawNumericMode mode = DrawNumericMode::Automatic;
  const char *label = nullptr;
  if (event->type == EVT_CKEY && data.arc_mode >= 0) {
    RNA_boolean_set(op->ptr, "use_angle_snap", !RNA_boolean_get(op->ptr, "use_angle_snap"));
    update_mouse(C, op, event);
    return true;
  }
  if (event->type == EVT_RKEY) {
    label = draw_radius_input_label(data);
    if (label) {
      mode = DrawNumericMode::Radius;
      if (data.circle && data.arc_mode == 1) {
        data.circle_input_radius = true;
      }
    }
  }
  else if (event->type == EVT_SKEY && draw_has_segment_input(data)) {
    mode = DrawNumericMode::Segments;
    label = "Segments";
  }
  else if (event->type == EVT_DKEY && data.circle && data.arc_mode == 1 && data.points.size() == 1)
  {
    mode = DrawNumericMode::Diameter;
    data.circle_input_radius = false;
    label = "Diameter";
  }
  else if (event->type == EVT_DKEY && !data.circle && data.arc_mode == 1 &&
           data.points.size() == 1)
  {
    mode = DrawNumericMode::Length;
    label = "Chord";
  }
  else if (event->type == EVT_DKEY && !data.circle && data.arc_mode == 1 &&
           data.points.size() == 2)
  {
    mode = DrawNumericMode::Sagitta;
    label = "Sagitta";
  }
  else if (event->type == EVT_AKEY && !data.circle && data.arc_mode == 0 &&
           data.points.size() == 2)
  {
    mode = DrawNumericMode::Angle;
    label = "Angle";
  }
  else if (event->type == EVT_HKEY && !data.circle && data.arc_mode == 1 &&
           data.points.size() == 2)
  {
    mode = DrawNumericMode::Sagitta;
    label = "Sagitta";
  }
  if (mode == DrawNumericMode::Automatic) {
    return false;
  }
  draw_num_input_begin(C, data, mode, label);
  ED_region_tag_redraw(data.region);
  return true;
}

static void shape_plane(DrawData &data)
{
  double3 normal(data.arc_reference_normal);
  if (data.arc_perpendicular) {
    if (data.points.size() > 1) {
      normal = math::cross(data.points[1] - data.points[0], normal);
    }
    else {
      const auto axes = arc_plane_axes(normal);
      const auto *rv3d = static_cast<const RegionView3D *>(data.region->regiondata);
      const double3 view(rv3d->viewinv[2]);
      normal = data.arc_vertical_axis == 0                                             ? axes[0] :
               data.arc_vertical_axis == 1                                             ? axes[1] :
               std::abs(math::dot(view, axes[0])) > std::abs(math::dot(view, axes[1])) ? axes[0] :
                                                                                         axes[1];
    }
  }
  if (math::length_squared(normal) > 1e-12) {
    data.plane_normal = float3(math::normalize(normal));
  }
}

static wmOperatorStatus shape_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  const bool enter = event->val == KM_PRESS && ELEM(event->type, EVT_RETKEY, EVT_PADENTER);
  const bool pending = data.numeric_mode != DrawNumericMode::Automatic || hasNumInput(&data.num);
  if (pending) {
    if (enter) {
      double value = 0;
      if (applyNumInput(&data.num, &value)) {
        const auto mode = data.numeric_mode;
        value = std::abs(value);
        if (mode == DrawNumericMode::Segments) {
          RNA_int_set(op->ptr,
                      "preview_points",
                      std::clamp(int(std::lround(value)),
                                 draw_segment_minimum(data.source->analytic(),
                                                      data.source->mesh(),
                                                      data.circle,
                                                      data.shape,
                                                      data.arc_mode),
                                 256));
        }
        else if (mode == DrawNumericMode::Width || mode == DrawNumericMode::Height) {
          auto [x, y] = arc_plane_axes(double3(data.plane_normal));
          if (data.shape_mode == 2) {
            const double3 edge = (data.points.size() > 1 ? data.points[1] : data.current) -
                                 data.points[0];
            if (math::length(edge) > 1e-9) {
              x = math::normalize(edge);
              y = math::normalize(math::cross(double3(data.plane_normal), x));
            }
          }
          const double sign = math::dot(data.current - data.points[0],
                                        mode == DrawNumericMode::Width ? x : y);
          (mode == DrawNumericMode::Width ? data.width : data.height) = std::copysign(value, sign);
          if (data.shape_mode == 2 && data.points.size() == 1 && mode == DrawNumericMode::Width) {
            const double3 delta = data.current - data.points[0];
            const double3 x = math::length(delta) > 1e-9 ?
                                  math::normalize(delta) :
                                  arc_plane_axes(double3(data.plane_normal))[0];
            data.points.append(data.points[0] + x * value);
            data.point_vertices.append(0);
          }
        }
        else if (data.shape == 1) {
          const double3 anchor = data.points[0];
          auto [x, y] = arc_plane_axes(double3(data.plane_normal));
          const double3 delta = (data.points.size() > 1 ? data.points[1] : data.current) - anchor;
          if (math::length(delta) > 1e-9) {
            x = math::normalize(delta);
            y = math::normalize(math::cross(double3(data.plane_normal), x));
          }
          if (data.shape_mode == 1 || mode == DrawNumericMode::Diameter) {
            const double length = mode == DrawNumericMode::Diameter && data.shape_mode == 0 ?
                                      value / 2 :
                                      value;
            if (data.points.size() == 1) {
              data.points.append(anchor + x * length);
              data.point_vertices.append(0);
            }
            else {
              data.points[1] = anchor + x * length;
            }
          }
          else {
            if (data.points.size() == 1) {
              data.points.append(data.current);
              data.point_vertices.append(0);
            }
            const double3 center = data.shape_mode == 0 ? anchor : (anchor + data.points[1]) / 2;
            data.current = center + y * value;
          }
        }
        else {
          const double3 delta = data.current - data.points[0];
          const double3 x = math::length(delta) > 1e-9 ?
                                math::normalize(delta) :
                                arc_plane_axes(double3(data.plane_normal))[0];
          data.current = data.points[0] + x * value;
        }
        data.current_vertex = 0;
        data.snap_type = SCE_SNAP_TO_NONE;
      }
      arc_num_reset(C, data);
      data.numeric_hold = true;
      rebuild_preview(op);
      ED_region_tag_redraw(data.region);
      return OPERATOR_RUNNING_MODAL;
    }
    if (event->val == KM_PRESS && event->type != LEFTMOUSE) {
      draw_handle_numeric_event(C, data, event);
      ED_region_tag_redraw(data.region);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val == KM_PRESS) {
    DrawNumericMode mode = DrawNumericMode::Automatic;
    const char *label = "Length";
    if (event->type == EVT_SKEY && draw_has_segment_input(data)) {
      mode = DrawNumericMode::Segments;
      label = data.shape == 2 ? "Sides" : "Segments";
      }
    else if (data.shape == 3 && ELEM(event->type, EVT_XKEY, EVT_YKEY)) {
      mode = event->type == EVT_XKEY ? DrawNumericMode::Width : DrawNumericMode::Height;
      label = event->type == EVT_XKEY ? "Width" : "Height";
    }
    else if (event->type == EVT_RKEY && draw_radius_input_label(data)) {
      mode = DrawNumericMode::Radius;
      label = draw_radius_input_label(data);
    }
    else if (event->type == EVT_DKEY && data.shape == 1 && ELEM(data.shape_mode, 0, 2)) {
      mode = DrawNumericMode::Diameter;
      label = "Major diameter";
    }
    else if ((event->type == EVT_AKEY && data.shape == 2 && data.shape_mode == 1) ||
             (event->type == EVT_LKEY && data.shape == 2 && data.shape_mode >= 2))
    {
      mode = DrawNumericMode::Length;
      label = data.shape_mode == 1 ? "Apothem" : "Length";
    }
    if (mode != DrawNumericMode::Automatic) {
      draw_num_input_begin(C, data, mode, label);
      ED_region_tag_redraw(data.region);
      return OPERATOR_RUNNING_MODAL;
    }
    if (event->type == EVT_PKEY) {
      data.arc_perpendicular = !data.arc_perpendicular;
      shape_plane(data);
    }
    else if (ELEM(event->type, EVT_XKEY, EVT_YKEY) && data.shape != 3) {
      data.arc_vertical_axis = event->type == EVT_XKEY ? 0 : 1;
      shape_plane(data);
    }
    else if (event->type == EVT_LKEY) {
      data.locked = !data.locked;
    }
    else if (event->type == EVT_KKEY && data.shape == 1 && data.shape_mode == 1) {
      data.keep_foci = !data.keep_foci;
      RNA_boolean_set(op->ptr, "keep_foci", data.keep_foci);
    }
    else if (ELEM(event->type, EVT_LEFTSHIFTKEY, EVT_RIGHTSHIFTKEY) && data.shape == 3 &&
             data.shape_mode != 2)
    {
      data.square = !data.square;
    }
    else if (event->type == EVT_BACKSPACEKEY && data.points.size() > 1) {
      data.points.remove_last();
      data.point_vertices.remove_last();
      data.width.reset();
      data.height.reset();
    }
    else if (event->type == LEFTMOUSE || enter) {
      update_mouse(C, op, event);
      if (shape_three_points(data) && data.points.size() == 1) {
        if (math::distance(data.current, data.points[0]) > 1e-9) {
          data.points.append(data.current);
          data.point_vertices.append(data.current_vertex);
          shape_plane(data);
          data.numeric_hold = false;
          rebuild_preview(op);
          ED_region_tag_redraw(data.region);
        }
        return OPERATOR_RUNNING_MODAL;
      }
      if (!data.arc_valid) {
        return OPERATOR_RUNNING_MODAL;
      }
      std::ostringstream points;
      points << std::setprecision(17);
      for (const double3 &world : data.shape_points) {
        const double3 local = math::transform_point(data.inverse, world);
        points << local.x << ' ' << local.y << ' ' << local.z << '\n';
      }
      RNA_string_set(op->ptr, "points", points.str().c_str());
      if (data.keep_foci && data.points.size() > 1) {
        std::ostringstream foci;
        foci << std::setprecision(17);
        for (const double3 &world : data.points) {
          const double3 local = math::transform_point(data.inverse, world);
          foci << local.x << ' ' << local.y << ' ' << local.z << '\n';
        }
        RNA_string_set(op->ptr, "foci", foci.str().c_str());
      }
      return draw_commit_and_exit(C, op);
    }
    else if (((data.shape == 2) ||
              (data.shape == 1 && data.shape_mode != 3 &&
               !(data.shape_mode == 1 && data.points.size() > 1)) ||
              (data.shape == 3 && data.square)) &&
             draw_handle_numeric_event(C, data, event))
    {
      /* Direct typing chooses the same stage-dependent default as radCAD. */
      data.numeric_mode = data.shape == 3 ? DrawNumericMode::Width :
                          data.shape == 1 && data.points.size() == 1 && data.shape_mode != 1 ?
                                            DrawNumericMode::Diameter :
                                            DrawNumericMode::Radius;
      data.numeric_label = data.shape == 3 ? "Width" : "Size";
      ED_region_tag_redraw(data.region);
      return OPERATOR_RUNNING_MODAL;
    }
  }
  if (event->type == MOUSEMOVE || event->val == KM_PRESS) {
    update_mouse(C, op, event);
  }
  return OPERATOR_RUNNING_MODAL;
}

static void draw_sync_tool_settings(bContext *C, wmOperator *op, DrawData &data)
{
  bToolRef *tool = WM_toolsystem_ref_from_context(C);
  PointerRNA tool_properties;
  if (!tool || !WM_toolsystem_ref_properties_get_from_operator(
                   tool, op->type, &tool_properties))
  {
    return;
  }

  if (data.shape || data.arc_mode >= 0) {
    if (RNA_struct_find_property(&tool_properties, "mode")) {
      const int mode = RNA_enum_get(&tool_properties, "mode");
      const int previous_mode = data.shape ? data.shape_mode : data.arc_mode;
      if (mode != previous_mode) {
        /* Keep the first picked location as the new construction's anchor, but discard later
         * points that belong to the mode which was active before the header button was clicked. */
        data.points.resize(std::min<int64_t>(1, data.points.size()));
        data.point_vertices.resize(std::min<int64_t>(1, data.point_vertices.size()));
        RNA_enum_set(op->ptr, "mode", mode);
        if (data.shape) {
          data.shape_mode = mode;
          data.keep_foci = data.shape == 1 && mode == 1 &&
                           RNA_boolean_get(&tool_properties, "keep_foci");
        }
        else {
          data.arc_mode = mode;
          if (data.circle) {
            data.circle_chains.clear();
            data.circle_curve_overlays.clear();
            data.circle_contacts.clear();
            data.mesh_circle_contacts.clear();
            data.circle_tangent_valid = false;
            data.circle_solution = 0;
            if (mode >= 3) {
              std::string error;
              if (!circle_load_chains(data, error)) {
                BKE_report(op->reports, RPT_WARNING, error.c_str());
              }
            }
          }
        }
        data.shape_points.clear();
        data.width.reset();
        data.height.reset();
        data.axis = -1;
        data.shift_direction.reset();
        data.arc_previous_angle = 0;
        data.arc_accumulated = 0;
        data.arc_sweep = 0;
        data.arc_valid = false;
        data.numeric_hold = false;
        data.circle_input_radius = false;
        data.square = false;
        data.measurements.clear();
        data.preview_error = nullptr;
        if (!data.points.is_empty()) {
          data.plane_origin = float3(data.points[0]);
        }
        data.arc_reference_normal = data.plane_normal;
        arc_num_reset(C, data);
      }
    }
  }

  if (data.spline && RNA_struct_find_property(&tool_properties, "method")) {
    const int method = RNA_enum_get(&tool_properties, "method");
    if (method != RNA_enum_get(op->ptr, "method")) {
      RNA_enum_set(op->ptr, "method", method);
    }
  }
}

static wmOperatorStatus draw_modal_event(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &data = *static_cast<DrawData *>(op->customdata);
  const bool mesh = data.source->mesh();
  if (data.tool_id != sketch::active_tool_id(C) ||
      CTX_data_edit_object(C) != &data.source->object())
  {
    draw_exit(C, op);
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  if (event->val == KM_PRESS && event->type == EVT_ESCKEY) {
    draw_exit(C, op);
    return OPERATOR_CANCELLED;
  }
  arc_compass_update_shift_lock(data, event);
  /* Include overlapping headers/toolbars when deciding which region owns input.
   * PASS_THROUGH alone lets regular UI handlers run; combining it with RUNNING_MODAL
   * stops dispatch before those handlers. The modal operator remains registered. */
  if (ED_area_find_region_xy_visual(CTX_wm_area(C), RGN_TYPE_ANY, event->xy) != data.region) {
    return OPERATOR_PASS_THROUGH;
  }
  draw_sync_tool_settings(C, op, data);
  wmEvent confirm;
  if (event->val == KM_PRESS &&
      (event->type == RIGHTMOUSE || (mesh && event->type == EVT_SPACEKEY)))
  {
    if (event->type == EVT_SPACEKEY) {
      const bool complete = data.shape || data.arc_mode >= 0 ? data.arc_valid :
                                                               data.points.size() >= 2;
      if (!complete) {
        return OPERATOR_RUNNING_MODAL;
      }
    }
    confirm = *event;
    confirm.type = EVT_RETKEY;
    event = &confirm;
  }
  data.numeric_applying = event->val == KM_PRESS && ELEM(event->type, EVT_RETKEY, EVT_PADENTER);
  const auto *rv3d = static_cast<const RegionView3D *>(data.region->regiondata);
  /* Keep wheel segment adjustment, while native navigation owns complete orbit,
   * pan and zoom gestures. Drawing inputs stay fixed until navigation finishes. */
  const bool segment_wheel = draw_has_segment_input(data) &&
                             ELEM(event->type, WHEELUPMOUSE, WHEELDOWNMOUSE) &&
                             !(event->modifier & KM_CTRL) && !(rv3d->rflag & RV3D_NAVIGATING);
  if (!segment_wheel && ED_view3d_navigation_do(C, data.navigation, event, nullptr)) {
    return OPERATOR_RUNNING_MODAL;
  }
  if (segment_wheel && event->val == KM_PRESS) {
    const int minimum = draw_segment_minimum(
        data.source->analytic(), data.source->mesh(), data.circle, data.shape, data.arc_mode);
    RNA_int_set(op->ptr,
                "preview_points",
                std::clamp(RNA_int_get(op->ptr, "preview_points") +
                               (event->type == WHEELUPMOUSE ? 1 : -1) *
                                   (data.shape == 2 && data.shape_mode == 3 ? 2 : 1),
                           minimum,
                           256));
    rebuild_preview(op);
    ED_region_tag_redraw(data.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (ELEM(event->type, MIDDLEMOUSE, WHEELUPMOUSE, WHEELDOWNMOUSE)) {
    return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
  }
  if (data.shape) {
    return shape_modal(C, op, event);
  }
  if (draw_numeric_shortcut(C, op, event)) {
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == LEFTMOUSE && event->val == KM_PRESS &&
      (data.numeric_mode != DrawNumericMode::Automatic || hasNumInput(&data.num)))
  {
    return OPERATOR_RUNNING_MODAL;
  }
  if (data.circle) {
    return circle_modal(C, op, event);
  }
  if (data.arc_mode >= 0) {
    return arc_modal(C, op, event);
  }
  if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER) && event->val == KM_PRESS &&
      data.numeric_mode != DrawNumericMode::Automatic && !hasNumInput(&data.num))
  {
    arc_num_reset(C, data);
    ED_region_tag_redraw(data.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER) && event->val == KM_PRESS &&
      data.numeric_mode == DrawNumericMode::Segments)
  {
    if (hasNumInput(&data.num)) {
      update_mouse(C, op, event);
    }
    initNumInput(&data.num);
    data.num.unit_sys = CTX_data_scene(C)->unit.system;
    data.num.unit_type[0] = B_UNIT_LENGTH;
    data.num.flag |= NUM_USE_DOUBLE;
    data.numeric_mode = DrawNumericMode::Automatic;
    data.numeric_label.clear();
    rebuild_preview(op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER) && event->val == KM_PRESS &&
      hasNumInput(&data.num))
  {
    update_mouse(C, op, event);
    if (math::distance(data.points.last(), data.current) > 1e-9 && data.points.size() < 256) {
      data.points.append(data.current);
      data.point_vertices.append(data.current_vertex);
    }
    initNumInput(&data.num);
    data.num.unit_sys = CTX_data_scene(C)->unit.system;
    data.num.unit_type[0] = B_UNIT_LENGTH;
    data.num.flag |= NUM_USE_DOUBLE;
    data.numeric_mode = DrawNumericMode::Automatic;
    data.numeric_label.clear();
    rebuild_preview(op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER) && event->val == KM_PRESS) {
    if (data.points.size() < 2) {
      draw_exit(C, op);
      return OPERATOR_CANCELLED;
    }
    /* Preview coordinates are world-space. Store authoritative local input at full double
     * precision so redo does not round-trip native geometry through stroke floats. */
    const double4x4 inverse = data.inverse;
    std::ostringstream points;
    points << std::setprecision(17);
    const auto index = ed::exact_drawing::Index::build(data.source->source().geometry());
    for (const int i : data.points.index_range()) {
      const auto *vertex = index ? index->vertex(data.point_vertices[i]) : nullptr;
      const double3 local = vertex ? double3(vertex->position) :
                                     math::transform_point(inverse, data.points[i]);
      points << local.x << ' ' << local.y << ' ' << local.z << '\n';
    }
    RNA_string_set(op->ptr, "points", points.str().c_str());
    const Vector<double3> local_points = read_points(op);
    if (!data.spline && local_points.size() > 1) {
      const double3 delta = local_points.last() - local_points[local_points.size() - 2];
      RNA_float_set(op->ptr,
                    "segment_length",
                    float(math::length(math::transform_direction(
                        double4x4(data.source->object().object_to_world()), delta))));
    }
    std::ostringstream references;
    for (const int64_t vertex : data.point_vertices) {
      references << vertex << ' ';
    }
    RNA_string_set(op->ptr, "vertex_references", references.str().c_str());
    return draw_commit_and_exit(C, op);
  }
  if (event->val == KM_PRESS && !data.points.is_empty() &&
      !(event->type == EVT_TABKEY && data.spline) && draw_handle_numeric_event(C, data, event))
  {
    update_mouse(C, op, event);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val == KM_PRESS) {
    if (ELEM(event->type, EVT_XKEY, EVT_YKEY, EVT_ZKEY)) {
      const int axis = event->type == EVT_XKEY ? 0 : event->type == EVT_YKEY ? 1 : 2;
      data.axis = data.axis == axis ? -1 : axis;
    }
    else if (event->type == EVT_NKEY) {
      data.axis = data.axis == 3 ? -1 : 3;
    }
    else if (event->type == EVT_LKEY) {
      data.locked = !data.locked;
    }
    else if (event->type == EVT_TABKEY && data.spline) {
      RNA_enum_set(op->ptr, "method", 1 - RNA_enum_get(op->ptr, "method"));
    }
    else if (event->type == EVT_BACKSPACEKEY) {
      if (data.points.size() > 1) {
        data.points.remove_last();
        data.point_vertices.remove_last();
      }
    }
    else if (event->type == LEFTMOUSE) {
      update_mouse(C, op, event);
      if (math::distance(data.points.last(), data.current) > 1e-9 && data.points.size() < 256) {
        data.points.append(data.current);
        data.point_vertices.append(data.current_vertex);
        data.axis = -1;
        data.shift_direction.reset();
        initNumInput(&data.num);
        data.num.unit_sys = CTX_data_scene(C)->unit.system;
        data.num.unit_type[0] = B_UNIT_LENGTH;
        data.num.flag |= NUM_USE_DOUBLE;
        data.numeric_mode = DrawNumericMode::Automatic;
        data.numeric_label.clear();
      }
    }
  }
  if (event->type == MOUSEMOVE || event->val == KM_PRESS) {
    update_mouse(C, op, event);
    return OPERATOR_RUNNING_MODAL;
  }
  return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
}

static wmOperatorStatus draw_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  const wmOperatorStatus result = draw_modal_event(C, op, event);
  if (result & OPERATOR_RUNNING_MODAL) {
    update_draw_status(C, op);
  }
  return result;
}

static bool exact_draw_poll(bContext *C)
{
  return ed::exact_drawing::edit_poll(C);
}

static void mesh_drawing_properties(wmOperatorType *ot)
{
  auto *prop = RNA_def_boolean(
      ot->srna, "use_global_weld", false, "Use Global Sketch Preferences", "");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_boolean(ot->srna,
                  "mesh_weld",
                  true,
                  "Auto Weld",
                  "Weld the drawn wire to nearby mesh vertices and intersecting edges");
  RNA_def_boolean(ot->srna,
                  "mesh_split_faces",
                  true,
                  "Weld to Faces",
                  "Split mesh faces where the sketch joins their boundaries");
  RNA_def_float_distance(ot->srna,
                         "mesh_weld_distance",
                         0.001f,
                         0.0001f,
                         FLT_MAX,
                         "Weld Distance",
                         "Distance in mesh coordinates used to join nearby geometry",
                         0.0001f,
                         0.1f);
}

static void draw_operator(wmOperatorType *ot, const bool spline)
{
  ot->name = spline ? "Draw NURBS Spline" : "Draw Line";
  ot->idname = spline ? "CURVE_OT_draw_spline" : "CURVE_OT_draw_line";
  ot->description = spline ? "Place fit points or control vertices to draw a native NURBS spline" :
                             "Place successive points to draw exact connected line segments";
  ot->poll = spline ? ed::nurbs::topology_edit_poll : exact_draw_poll;
  ot->invoke = draw_invoke;
  ot->exec = draw_exec;
  ot->modal = draw_modal;
  ot->cancel = draw_exit;
  ot->flag = OPTYPE_UNDO;
  auto *prop = RNA_def_string(
      ot->srna, "points", nullptr, 0, "Points", "Drawing input in local coordinates");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  prop = RNA_def_string(ot->srna,
                        "vertex_references",
                        nullptr,
                        0,
                        "Snapped Vertices",
                        "Explicit endpoint snap identities");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  static const EnumPropertyItem methods[] = {
      {0, "FIT_POINTS", 0, "Fit Points", "Curve passes through the placed points"},
      {1, "CONTROL_VERTICES", 0, "CVs", "Placed points form the NURBS control polygon"},
      {0, nullptr, 0, nullptr, nullptr}};
  prop = RNA_def_enum(ot->srna, "method", methods, 0, "Drawing Method", "");
  if (!spline) {
    RNA_def_property_flag(prop, PROP_HIDDEN);
  }
  prop = RNA_def_int(ot->srna,
                     "degree",
                     3,
                     1,
                     5,
                     "Degree",
                     "Spline degree, limited by the number of points",
                     1,
                     5);
  if (!spline) {
    RNA_def_property_flag(prop, PROP_HIDDEN);
  }
  else {
    RNA_def_int(ot->srna,
                "preview_points",
                32,
                1,
                256,
                "Segments",
                "Exact NURBS edge divisions used by the preview and committed spline",
                1,
                128);
  }
  if (!spline) {
    mesh_drawing_properties(ot);
    prop = RNA_def_float_distance(ot->srna,
                                  "segment_length",
                                  0,
                                  0,
                                  FLT_MAX,
                                  "Last Segment Length",
                                  "Adjust the final line segment along its drawn direction",
                                  0,
                                  100);
    RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  }
  RNA_def_boolean(
      ot->srna, "use_axis_snap", true, "Axis Inference", "Align near-axis segments to world axes");
}
static void arc_operator(wmOperatorType *ot, const bool circle = false)
{
  ot->name = circle ? "Draw Circle" : "Draw Arc";
  ot->idname = circle ? "CURVE_OT_draw_circle" : "CURVE_OT_draw_arc";
  ot->description =
      "Draw an exact circular arc by center and sweep, endpoints and bulge, or three points";
  ot->poll = exact_draw_poll;
  ot->invoke = draw_invoke;
  ot->exec = draw_exec;
  ot->modal = draw_modal;
  ot->cancel = draw_exit;
  /* Construction modes live in the active tool settings. Don't leave the last-operation redo
   * panel open after an interactive drawing tool finishes. */
  ot->flag = OPTYPE_UNDO;
  mesh_drawing_properties(ot);
  static const EnumPropertyItem modes[] = {
      {0, "CENTER", 0, "Center", "Center, start point, then signed sweep"},
      {1, "ENDPOINTS", 0, "2 Point", "Start and end points, then bulge height"},
      {2, "THREE_POINTS", 0, "3 Point", "Start and end points, then a point on the arc"},
      {0, nullptr, 0, nullptr, nullptr}};
  static const EnumPropertyItem circle_modes[] = {
      {0, "CENTER", 0, "Center", "Center and radius point"},
      {1, "DIAMETER", 0, "2 Point", "Opposite ends of the diameter"},
      {2, "THREE_POINTS", 0, "3 Point", "Three points on the circle"},
      {3,
       "TAN_TAN",
       0,
       "Tangent to 2 Curves",
       "Select two separate curve chains, then move and confirm the tangent circle"},
      {4,
       "TAN_TAN_TAN",
       0,
       "Tangent to 3 Curves",
       "Select three separate coplanar curve chains; Tab cycles tangent solutions"},
      {0, nullptr, 0, nullptr, nullptr}};
  RNA_def_enum(ot->srna, "mode", circle ? circle_modes : modes, 0, "Construction", "");
  if (circle) {
    ot->description =
        "Draw an exact circle by radius, diameter, three points or selected tangent curves";
    RNA_def_boolean(ot->srna,
                    "show_source_curves",
                    true,
                    "Source Curves",
                    "Show the selected native curves in cyan");
    RNA_def_boolean(ot->srna,
                    "show_tangents",
                    true,
                    "Tangency Guides",
                    "Show yellow center to contact radius guides");
    RNA_def_boolean(ot->srna,
                    "anchor_tangent_markers",
                    false,
                    "Tangent Markers",
                    "Include exact tangency contacts as circle endpoints; T toggles this");
    auto *contact_prop = RNA_def_string(ot->srna,
                                        "tangent_parameters",
                                        nullptr,
                                        0,
                                        "Tangent Parameters",
                                        "Source parameters of tangent endpoints for replay");
    RNA_def_property_flag(contact_prop, PROP_HIDDEN | PROP_SKIP_SAVE);
    contact_prop = RNA_def_string(ot->srna,
                                  "mesh_tangent_contacts",
                                  nullptr,
                                  0,
                                  "Mesh Tangency Contacts",
                                  "Source edge indices, parameters, and positions for replay");
    RNA_def_property_flag(contact_prop, PROP_HIDDEN | PROP_SKIP_SAVE);
    static const float cyan[4] = {0, 0.8f, 1, 0.5f};
    RNA_def_float_color(ot->srna, "tangent_color", 4, cyan, 0, 1, "Curve Color", "", 0, 1);
    RNA_def_float(ot->srna, "source_width", 2, 1, 10, "Curve Width", "", 1, 5);
  }
  auto *prop = RNA_def_string(
      ot->srna, "points", nullptr, 0, "Points", "Construction points in local coordinates");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  prop = RNA_def_string(ot->srna,
                        "vertex_references",
                        nullptr,
                        0,
                        "Snapped Vertices",
                        "Explicit endpoint snap identities");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  static const float normal[3] = {0, 0, 1};
  prop = RNA_def_float_vector(ot->srna,
                              "plane_normal",
                              3,
                              normal,
                              -1,
                              1,
                              "Plane Normal",
                              "World-space drawing plane normal",
                              -1,
                              1);
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  prop = RNA_def_float_rotation(ot->srna,
                                "sweep",
                                0,
                                nullptr,
                                -2 * M_PI,
                                2 * M_PI,
                                "Sweep",
                                "Signed center arc sweep",
                                -2 * M_PI,
                                2 * M_PI);
  prop = RNA_def_string(ot->srna,
                        "sweep_exact",
                        nullptr,
                        0,
                        "Exact Sweep",
                        "Full precision interactive sweep for replay");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_boolean(
      ot->srna, "use_axis_snap", true, "Axis Inference", "Align near-axis chords to world axes");
  RNA_def_boolean(ot->srna,
                  "use_angle_snap",
                  true,
                  "Angle Snapping",
                  "Snap near angle increments and semicircular bulges");
  prop = RNA_def_float_rotation(ot->srna,
                                "angle_increment",
                                0,
                                nullptr,
                                M_PI / 180,
                                M_PI,
                                "Angle Increment",
                                "Soft angular snapping increment",
                                M_PI / 180,
                                M_PI / 2);
  RNA_def_property_float_default(prop, M_PI / 12);
  RNA_def_boolean(ot->srna,
                  "show_compass",
                  true,
                  "Compass",
                  "Show the rotating drawing-plane compass for the Center arc");
  RNA_def_int(ot->srna,
              "compass_size",
              125,
              50,
              500,
              "Compass Size",
              "Screen diameter of the compass in pixels",
              50,
              500);
  RNA_def_boolean(ot->srna,
                  "use_axis_colors",
                  true,
                  "Axis Colors",
                  "Color the compass by its plane normal and guides by X, Y or Z alignment");
  RNA_def_float(ot->srna, "axis_color_dim", 1, 0, 1, "Axis Color Brightness", "", 0, 1);
  static const float overlay_color[4] = {0.1f, 0.1f, 0.1f, 1};
  static const float radius_color[4] = {0.2f, 0.8f, 0.2f, 1};
  RNA_def_float_color(ot->srna,
                      "overlay_color",
                      4,
                      overlay_color,
                      0,
                      1,
                      "Guide Color",
                      "Guide color when not aligned to an axis",
                      0,
                      1);
  RNA_def_float_color(ot->srna,
                      "start_color",
                      4,
                      radius_color,
                      0,
                      1,
                      "Start Radius",
                      "Center arc start radius color",
                      0,
                      1);
  RNA_def_float_color(ot->srna,
                      "end_color",
                      4,
                      radius_color,
                      0,
                      1,
                      "End Radius",
                      "Center arc end radius color",
                      0,
                      1);
  RNA_def_int(ot->srna,
              "preview_points",
              32,
              circle ? 1 : 0,
              256,
              "Segments",
              circle ? "Exact circular edges and shared endpoints; matches the preview divisions" :
                       "Arc edges and shared endpoints; zero uses 90 degree divisions",
              circle ? 1 : 0,
              128);
  RNA_def_int(ot->srna, "preview_point_size", 5, 1, 50, "Marker Size", "", 1, 20);
  RNA_def_boolean(ot->srna,
                  "show_measurements",
                  true,
                  "Measurements",
                  "Show live measurements in the header or status bar");
}
static void shape_operator(wmOperatorType *ot, const int shape)
{
  arc_operator(ot);
  ot->name = shape == 1 ? "Draw Ellipse" : shape == 2 ? "Draw Polygon" : "Draw Rectangle";
  ot->idname = shape == 1 ? "CURVE_OT_draw_ellipse" :
               shape == 2 ? "CURVE_OT_draw_polygon" :
                            "CURVE_OT_draw_rectangle";
  ot->description = "Draw exact geometry with radCAD construction modes";
  ot->exec = shape_exec;
  static const EnumPropertyItem ellipse_modes[] = {
      {0, "RADIUS", 0, "Radius", "Center, major radius, minor radius"},
      {1, "FOCI", 0, "Foci", "Two foci and a point on the ellipse; K keeps the foci"},
      {2, "ENDPOINTS", 0, "Endpoints", "Major axis endpoints, then minor radius"},
      {3, "CORNERS", 0, "Corners", "Opposite corners of the bounding rectangle"},
      {0, nullptr, 0, nullptr, nullptr}};
  static const EnumPropertyItem polygon_modes[] = {
      {0, "CENTER_CORNER", 0, "Center–Corner", "Center and a vertex"},
      {1, "CENTER_TANGENT", 0, "Center–Tangent", "Center and the midpoint of a side"},
      {2, "CORNER_CORNER", 0, "Corner–Corner", "Two adjacent vertices"},
      {3, "EDGE", 0, "Edge", "Vertex and opposite side midpoint; odd side count"},
      {0, nullptr, 0, nullptr, nullptr}};
  static const EnumPropertyItem rectangle_modes[] = {
      {0, "CENTER_CORNER", 0, "Center–Corner", "Center and a corner"},
      {1, "CORNER_CORNER", 0, "Corner–Corner", "Opposite corners"},
      {2, "THREE_POINTS", 0, "3 Point", "Two adjacent corners, then signed height"},
      {0, nullptr, 0, nullptr, nullptr}};
  auto *prop = RNA_struct_type_find_property(ot->srna, "mode");
  RNA_def_property_enum_items(prop,
                              shape == 1 ? ellipse_modes :
                              shape == 2 ? polygon_modes :
                                           rectangle_modes);
  prop = RNA_struct_type_find_property(ot->srna, "preview_points");
  RNA_def_property_int_default(prop, shape == 1 ? 32 : shape == 2 ? 6 : 4);
  RNA_def_property_range(prop, shape == 1 ? 1 : 3, 256);
  RNA_def_property_ui_text(
      prop, shape == 2 ? "Sides" : "Segments", "Preview and committed endpoints");
  if (shape == 3) {
    RNA_def_property_flag(prop, PROP_HIDDEN);
  }
  RNA_def_property_boolean_default(RNA_struct_type_find_property(ot->srna, "show_compass"), false);
  RNA_def_boolean(
      ot->srna, "keep_foci", false, "Keep Foci", "Keep the two ellipse foci as native vertices");
  prop = RNA_def_string(ot->srna, "foci", nullptr, 0, "Foci", "Local focus positions");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
}
}  // namespace

void VIEW3D_GT_nurbs_draw_snap(wmGizmoType *type)
{
  type->idname = "VIEW3D_GT_nurbs_draw_snap";
  type->struct_size = sizeof(DrawSnapGizmo);
  type->setup = draw_snap_gizmo_setup;
  type->free = draw_snap_gizmo_free;
  type->draw = draw_snap_hover;
  type->test_select = draw_snap_hover_test_select;
}

void VIEW3D_GGT_nurbs_draw_snap(wmGizmoGroupType *type)
{
  type->idname = "VIEW3D_GGT_nurbs_draw_snap";
  type->name = "Drawing Snap Preview";
  type->flag = WM_GIZMOGROUPTYPE_3D | WM_GIZMOGROUPTYPE_TOOL_FALLBACK_KEYMAP;
  type->gzmap_params.spaceid = SPACE_VIEW3D;
  type->gzmap_params.regionid = RGN_TYPE_WINDOW;
  type->poll = ED_gizmo_poll_or_unlink_delayed_from_tool;
  type->setup = draw_snap_hover_setup;
}

void CURVE_OT_draw_line(wmOperatorType *ot)
{
  draw_operator(ot, false);
}
void CURVE_OT_draw_arc(wmOperatorType *ot)
{
  arc_operator(ot);
}

void VIEW3D_OT_mesh_sketch_rotate(wmOperatorType *ot)
{
  arc_operator(ot);
  ot->name = "Sketch Rotate";
  ot->idname = "VIEW3D_OT_mesh_sketch_rotate";
  ot->description = "Rotate selected geometry about a placed pivot and reference direction";
  ot->poll = ed::exact_drawing::edit_poll;
  ot->exec = nullptr;
}
void CURVE_OT_draw_circle(wmOperatorType *ot)
{
  arc_operator(ot, true);
}
void CURVE_OT_draw_ellipse(wmOperatorType *ot)
{
  shape_operator(ot, 1);
}
void CURVE_OT_draw_polygon(wmOperatorType *ot)
{
  shape_operator(ot, 2);
}
void CURVE_OT_draw_rectangle(wmOperatorType *ot)
{
  shape_operator(ot, 3);
}
void CURVE_OT_draw_spline(wmOperatorType *ot)
{
  draw_operator(ot, true);
}
}  // namespace blender
