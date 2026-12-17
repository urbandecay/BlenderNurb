/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_geometry.hh"
#include "affine_source_internal.hh"
#include "SOL_spline.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "cone_chart.hh"
#include "id_index.hh"
#include "extrusion.hh"
#include "native_curve_area.hh"
#include "rational_quadratic.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <unordered_map>
#include <unordered_set>

namespace blender::solid {

constexpr double pi = std::numbers::pi;
constexpr double tau = 2 * pi;

Vec3 operator+(Vec3 a, Vec3 b)
{
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}
Vec3 operator-(Vec3 a, Vec3 b)
{
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}
Vec3 operator*(Vec3 a, double b)
{
  return {a.x * b, a.y * b, a.z * b};
}
Vec3 operator/(Vec3 a, double b)
{
  return a * (1 / b);
}
double dot(Vec3 a, Vec3 b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
Vec3 cross(Vec3 a, Vec3 b)
{
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
double length(Vec3 a)
{
  return std::hypot(a.x, a.y, a.z);
}

namespace {
void fail(std::string *error, const char *message)
{
  if (error) {
    *error = message;
  }
}
bool finite(Vec3 p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
bool near(Vec3 a, Vec3 b)
{
  if (!finite(a) || !finite(b))
    return false;
  return length(a - b) <=
         128 * std::numeric_limits<double>::epsilon() * std::max({1.0, length(a), length(b)});
}
std::array<double, 2> sin_cos(double angle)
{
  angle = std::remainder(angle, tau);
  if (angle == 0) {
    return {0, 1};
  }
  if (angle == pi / 2) {
    return {1, 0};
  }
  if (angle == -pi / 2) {
    return {-1, 0};
  }
  if (std::abs(angle) == pi) {
    return {0, -1};
  }
  return {std::sin(angle), std::cos(angle)};
}
template<typename T> const T *find(const std::vector<T> &items, Id id)
{
  const auto it = std::find_if(items.begin(), items.end(), [=](const T &v) { return v.id == id; });
  return it == items.end() ? nullptr : &*it;
}
struct Index {
  IdIndex<Vertex> vertices;
  IdIndex<Curve> curves;
  IdIndex<Edge> edges;
  IdIndex<Surface> surfaces;
  IdIndex<Face> faces;
  explicit Index(const Model &m, bool include_geometry = true)
      : vertices(m.vertices),
        curves(include_geometry ? IdIndex<Curve>(m.curves) : IdIndex<Curve>()),
        edges(m.edges),
        surfaces(include_geometry ? IdIndex<Surface>(m.surfaces) : IdIndex<Surface>()),
        faces(m.faces)
  {
  }
};
Id begin_vertex(const Edge &e, const Coedge &use)
{
  return e.vertices[use.reversed ? 1 : 0];
}
Id end_vertex(const Edge &e, const Coedge &use)
{
  return e.vertices[use.reversed ? 0 : 1];
}
/* Iterate the outer boundary and holes without allocating a temporary pointer vector. */
struct FaceLoops {
  const Face &face;
  struct Iterator {
    const Face &face;
    size_t index;
    const std::vector<Coedge> *operator*() const
    {
      return index == 0 ? &face.outer : &face.holes[index - 1];
    }
    Iterator &operator++()
    {
      ++index;
      return *this;
    }
    bool operator!=(const Iterator &other) const
    {
      return index != other.index;
    }
  };
  Iterator begin() const { return {face, 0}; }
  Iterator end() const { return {face, face.holes.size() + 1}; }
};
FaceLoops loops(const Face &face)
{
  return {face};
}
Vec3 area_integral(const Curve &c, double a, double b)
{
  if (c.kind == CurveKind::RationalQuadratic) {
    return detail::rational_quadratic_area(c, a, b);
  }
  if (c.kind == CurveKind::Cubic) {
    const std::array<Vec3, 4> coefficients{c.origin, c.u, c.v, c.w};
    Vec3 integral;
    for (int i = 0; i < 4; ++i)
      for (int j = 1; j < 4; ++j)
        integral = integral +
                   cross(coefficients[i], coefficients[j]) *
                       (double(j) * (std::pow(b, i + j) - std::pow(a, i + j)) / (i + j));
    return integral;
  }
  if (c.kind == CurveKind::Line) {
    return cross(evaluate(c, a), evaluate(c, b));
  }
  const auto x = sin_cos(a), y = sin_cos(b);
  return cross(c.origin, c.u * (y[1] - x[1]) + c.v * (y[0] - x[0])) + cross(c.u, c.v) * (b - a);
}
}  // namespace

const Vertex *vertex(const Model &m, Id id)
{
  return find(m.vertices, id);
}
const Curve *curve(const Model &m, Id id)
{
  return find(m.curves, id);
}
const Edge *edge(const Model &m, Id id)
{
  return find(m.edges, id);
}
const Surface *surface(const Model &m, Id id)
{
  return find(m.surfaces, id);
}
const Face *face(const Model &m, Id id)
{
  return find(m.faces, id);
}

Vec3 evaluate(const Curve &c, double t)
{
  if (c.kind == CurveKind::BSpline) {
    const auto p = c.spline ? evaluate_spline(*c.spline, t) : std::nullopt;
    const double invalid = std::numeric_limits<double>::quiet_NaN();
    return p ? p->position : Vec3{invalid, invalid, invalid};
  }
  if (c.kind == CurveKind::RationalQuadratic) {
    const double a = (1 - t) * (1 - t) * c.w.x, b = 2 * t * (1 - t) * c.w.y, d = t * t * c.w.z;
    return (c.origin * a + c.u * b + c.v * d) / (a + b + d);
  }
  if (c.kind == CurveKind::Cubic)
    return c.origin + (c.u + (c.v + c.w * t) * t) * t;
  if (c.kind == CurveKind::Line)
    return c.origin + c.u * t;
  const auto sc = sin_cos(t);
  return c.origin + c.u * sc[1] + c.v * sc[0];
}
Vec3 tangent(const Curve &c, double t)
{
  if (c.kind == CurveKind::BSpline) {
    const auto p = c.spline ? evaluate_spline(*c.spline, t) : std::nullopt;
    const double invalid = std::numeric_limits<double>::quiet_NaN();
    return p ? p->derivative : Vec3{invalid, invalid, invalid};
  }
  if (c.kind == CurveKind::RationalQuadratic) {
    const double a = (1 - t) * (1 - t) * c.w.x, b = 2 * t * (1 - t) * c.w.y, d = t * t * c.w.z;
    const double da = -2 * (1 - t) * c.w.x, db = (2 - 4 * t) * c.w.y, dd = 2 * t * c.w.z;
    return (c.origin * da + c.u * db + c.v * dd - evaluate(c, t) * (da + db + dd)) / (a + b + d);
  }
  if (c.kind == CurveKind::Cubic)
    return c.u + c.v * (2 * t) + c.w * (3 * t * t);
  if (c.kind == CurveKind::Line)
    return c.u;
  const auto sc = sin_cos(t);
  return c.v * sc[1] - c.u * sc[0];
}

std::optional<Curve> bspline_curve(const RationalBSplineCurve &spline, std::string *error)
{
  if (spline.degree > 32) {
    fail(error, "Stored spline degree exceeds the bounded evaluation limit of 32");
    return {};
  }
  if (!validate_spline(spline, error))
    return {};
  Curve result;
  result.kind = CurveKind::BSpline;
  result.spline = std::make_shared<const RationalBSplineCurve>(spline);
  if (error)
    error->clear();
  return result;
}

std::optional<Surface> bspline_surface(const RationalBSplineSurface &spline, std::string *error)
{
  if (spline.u_degree > 32 || spline.v_degree > 32) {
    fail(error, "Stored spline surface degree exceeds the limit of 32 per axis");
    return {};
  }
  if (!validate_spline(spline, error)) {
    return {};
  }
  Surface result;
  result.kind = SurfaceKind::BSpline;
  result.spline = std::make_shared<const RationalBSplineSurface>(spline);
  if (error) {
    error->clear();
  }
  return result;
}

Vec3 evaluate_blend(const Surface &s, double theta, double v)
{
  const Vec3 p = s.blend[0] + (s.blend[1] + (s.blend[2] + s.blend[3] * v) * v) * v;
  return s.origin + s.u * std::cos(theta) + s.v * std::sin(theta) +
         p * (std::cos(theta) - s.blend_cot * std::sin(theta));
}
Vec3 blend_theta_tangent(const Surface &s, double theta, double v)
{
  const Vec3 p = s.blend[0] + (s.blend[1] + (s.blend[2] + s.blend[3] * v) * v) * v;
  return s.v * std::cos(theta) - s.u * std::sin(theta) -
         p * (std::sin(theta) + s.blend_cot * std::cos(theta));
}
Vec3 blend_v_direction(const Surface &s, double v)
{
  return s.blend[1] + s.blend[2] * (2 * v) + s.blend[3] * (3 * v * v);
}

Vec3 evaluate_cone(const Surface &s, const Curve &base, const double theta, const double v)
{
  return evaluate(base, theta) * (1 - v) + s.origin * v;
}

Vec3 cone_normal(const Surface &s, const Curve &base, const double theta)
{
  return cross(tangent(base, theta), s.origin - evaluate(base, theta));
}

Vec3 evaluate_ruled(const Surface &s, const Curve &a, const Curve &b, double u, double v)
{
  return evaluate(a, s.reverse_first ? 1 - u : u) * (1 - v) +
         evaluate(b, s.reverse_second ? 1 - u : u) * v;
}
Vec3 ruled_normal(const Surface &s, const Curve &a, const Curve &b, double u, double v)
{
  const Vec3 first = evaluate(a, s.reverse_first ? 1 - u : u),
             last = evaluate(b, s.reverse_second ? 1 - u : u);
  const Vec3 du = tangent(a, s.reverse_first ? 1 - u : u) *
                      ((s.reverse_first ? -1 : 1) * (1 - v)) +
                  tangent(b, s.reverse_second ? 1 - u : u) * ((s.reverse_second ? -1 : 1) * v);
  return cross(du, last - first);
}

std::optional<Curve> line(Vec3 a, Vec3 b, std::string *error)
{
  if (!finite(a) || !finite(b) || a == b || !finite(b - a)) {
    fail(error, "A line needs two finite, distinct endpoints");
    return {};
  }
  return Curve{0, CurveKind::Line, a, b - a, {}};
}

std::optional<Curve> ellipse(Vec3 center, Vec3 u, Vec3 v, std::string *error)
{
  if (!finite(center) || !finite(u) || !finite(v) || !(length(cross(u, v)) > 0) ||
      !std::isfinite(length(cross(u, v))))
  {
    fail(error, "A conic needs a finite center and two independent axes");
    return {};
  }
  return Curve{0, CurveKind::Conic, center, u, v};
}

std::optional<Curve> circle(Vec3 center, Vec3 start, Vec3 normal, std::string *error)
{
  const Vec3 radial = start - center;
  const double radius = length(radial), nlen = length(normal);
  if (!(radius > 0) || !(nlen > 0) || !std::isfinite(radius) || !std::isfinite(nlen)) {
    fail(error, "A circle needs a nonzero radius and plane normal");
    return {};
  }
  normal = normal / nlen;
  const Vec3 axis = radial / radius;
  if (std::abs(dot(axis, normal)) > 1e-6) {
    fail(error, "The circle radius must lie in its plane");
    return {};
  }
  normal = normal - axis * dot(axis, normal);
  normal = normal / length(normal);
  return ellipse(center, radial, cross(normal, radial), error);
}

std::optional<Curve> circle_through(Vec3 a, Vec3 through, Vec3 b, std::string *error)
{
  const Vec3 u = through - a, v = b - a, n = cross(u, v);
  const double nn = dot(n, n);
  if (!(nn > 0) || !std::isfinite(nn)) {
    fail(error, "Three distinct noncollinear points are required");
    return {};
  }
  const Vec3 center = a + (cross(v, n) * dot(u, u) + cross(n, u) * dot(v, v)) / (2 * nn);
  return circle(center, a, n, error);
}

bool append_curve(Model &model,
                  Curve c,
                  double a,
                  double b,
                  Id va,
                  Id vb,
                  bool closed,
                  Selection *result,
                  std::string *error)
{
  if (model.affine_source) {
    Model ordinary = model; ordinary.affine_source.reset();
    Selection updated = result ? *result : Selection{};
    if (!append_curve(ordinary,c,a,b,va,vb,closed,result ? &updated : nullptr,error))
      return false;
    preserve_append_source(model,ordinary);
    model = std::move(ordinary);
    if (result) *result = std::move(updated);
    return true;
  }
  if (!std::isfinite(a) || !std::isfinite(b) || a == b || !finite(evaluate(c, a)) ||
      !finite(evaluate(c, b)) || model.next_id > std::numeric_limits<Id>::max() - 4)
  {
    fail(error, "Invalid analytic curve interval or exhausted source identities");
    return false;
  }
  const Vec3 start = evaluate(c, a), end = evaluate(c, b);
  const auto *first = va ? vertex(model, va) : nullptr;
  const auto *last = vb ? vertex(model, vb) : nullptr;
  if ((va && (!first || !near(first->position, start))) ||
      (vb && (!last || !near(last->position, end))) || (closed && !near(start, end)))
  {
    fail(error, "Snapped source endpoints do not agree with the analytic curve");
    return false;
  }
  if (!va) {
    va = model.next_id++;
    model.vertices.push_back({va, start});
  }
  if (closed)
    vb = va;
  if (!vb) {
    vb = model.next_id++;
    model.vertices.push_back({vb, end});
  }
  c.id = model.next_id++;
  const Id edge_id = model.next_id++;
  model.curves.push_back(c);
  model.edges.push_back({edge_id, c.id, {va, vb}, a, b});
  if (result) {
    if (std::find(result->vertices.begin(), result->vertices.end(), va) == result->vertices.end())
      result->vertices.push_back(va);
    if (std::find(result->vertices.begin(), result->vertices.end(), vb) == result->vertices.end())
      result->vertices.push_back(vb);
    result->edges.push_back(edge_id);
    result->active = edge_id;
  }
  return true;
}

static bool validate_cone_band(const Surface &support,
                               const Curve &base,
                               const Curve &rim,
                               double start,
                               double end,
                               bool pinched_start,
                               bool pinched_end)
{
  const auto frame = detail::ConeFrame::from(base, support.origin);
  if (!frame || rim.kind != CurveKind::Conic) {
    return false;
  }
  const Vec3 o = frame->local(rim.origin - support.origin);
  const Vec3 u = frame->local(rim.u), v = frame->local(rim.v);
  const double height = std::hypot(u.z, v.z);
  constexpr double tolerance = 2048 * std::numeric_limits<double>::epsilon();
  if (!(o.z - height > tolerance)) {
    return false;
  }
  // The five Fourier coefficients of x² + y² - z² must vanish on the entire rim.
  const auto form = [](Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y - a.z*b.z; };
  const double uu = form(u, u), vv = form(v, v);
  const double residual = std::abs(form(o, o) + (uu + vv) / 2) +
                          2 * (std::abs(form(o, u)) + std::abs(form(o, v))) +
                          std::abs(uu - vv) / 2 + std::abs(form(u, v));
  if (!(residual <= tolerance * (o.z - height) * (o.z - height))) {
    return false;
  }
  // Certify the direction of the rim around the apex and exclude extra turns.
  const auto det = [](Vec3 a, Vec3 b) { return a.x*b.y - a.y*b.x; };
  const double angular_speed = det(u, v);
  if (!(std::abs(angular_speed) > std::hypot(det(o, v), det(o, u))) ||
      ((angular_speed > 0) == (end > start)) != (support.end > support.start))
  {
    return false;
  }
  const double base_sweep = std::abs(support.end - support.start);
  const double rim_sweep = std::abs(end - start);
  if (base_sweep > tau + tolerance || rim_sweep > tau + tolerance ||
      (base_sweep >= tau - tolerance) != (rim_sweep >= tau - tolerance))
  {
    return false;
  }
  if (o.z + height >= 1 - tolerance) {
    if (height == 0) {
      return false;
    }
    const double peak = std::atan2(v.z, u.z), low = std::min(start, end);
    const double offset = std::remainder(peak - low, tau);
    const double distance = offset < 0 ? offset + tau : offset;
    if (distance > tolerance && distance < rim_sweep - tolerance) {
      return false; /* The rims cross or touch in the interior. */
    }
  }
  const Curve unit{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}};
  const auto matches = [&](double theta, double t, bool pinched) {
    const Vec3 cs = evaluate(unit, t);
    const Vec3 p = o + u * cs.x + v * cs.y;
    const bool height_valid = pinched ? std::abs(p.z - 1) <= tolerance : p.z < 1 - tolerance;
    return height_valid &&
           length(Vec3{p.x/p.z, p.y/p.z, 0} - evaluate(unit, theta)) <= tolerance;
  };
  return matches(support.start, start, pinched_start) && matches(support.end, end, pinched_end);
}

/** Stored controls are world-space points. Subtracting a translated apex
 * leaves an absolute rounding scale even on very short generators. */
static double cone_local_roundoff(const detail::ConeFrame &frame, Vec3 apex, Vec3 point)
{
  const Vec3 scale{std::abs(apex.x) + std::abs(point.x),
                   std::abs(apex.y) + std::abs(point.y),
                   std::abs(apex.z) + std::abs(point.z)};
  const auto row_error = [&](Vec3 row) {
    return std::abs(row.x) * scale.x + std::abs(row.y) * scale.y +
           std::abs(row.z) * scale.z;
  };
  return 32 * std::numeric_limits<double>::epsilon() *
         length(Vec3{row_error(frame.x), row_error(frame.y), row_error(frame.z)});
}

static bool validate_cone_rim(const Surface &support,
                              const detail::ConeFrame &frame,
                              const Curve &rim,
                              double start,
                              double end)
{
  constexpr double tolerance = 4096 * std::numeric_limits<double>::epsilon();
  const double sweep = support.end - support.start;
  const double sense = std::copysign(1., sweep);
  if (!detail::cone_rim_kind(rim.kind) || !(std::abs(sweep) < pi)) {
    return false;
  }
  const auto local = [&](Vec3 point) { return frame.local(point - support.origin); };
  const auto matches = [&](double t, double theta) {
    const Vec3 point = evaluate(rim, t);
    const Vec3 p = local(point);
    const double precision = cone_local_roundoff(frame, support.origin, point);
    return p.z > precision && p.z <= 1 + tolerance &&
           length(Vec3{p.x - p.z * std::cos(theta), p.y - p.z * std::sin(theta), 0}) <=
               tolerance * p.z + 2 * precision;
  };
  if (!matches(start, support.start) || !matches(end, support.end)) {
    return false;
  }
  const auto form = [](Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y - a.z * b.z; };
  const auto turn = [](Vec3 a, Vec3 b) { return a.x * b.y - a.y * b.x; };
  const double parameter_sense = std::copysign(1., end - start) * sense;
  if (rim.kind == CurveKind::Conic) {
    const Vec3 o = local(rim.origin), u = frame.local(rim.u), v = frame.local(rim.v);
    const double height = o.z - std::hypot(u.z, v.z);
    const double uu = form(u, u), vv = form(v, v);
    const double residual = std::abs(form(o, o) + (uu + vv) / 2) +
                            2 * (std::abs(form(o, u)) + std::abs(form(o, v))) +
                            std::abs(uu - vv) / 2 + std::abs(form(u, v));
    const double middle = (start + end) / 2;
    const double peak = middle + std::remainder(std::atan2(v.z, u.z) - middle, tau);
    const bool peak_fits = std::abs(peak - middle) >= std::abs(end - start) / 2 ||
                           o.z + std::hypot(u.z, v.z) <= 1 + tolerance;
    return height > 0 && residual <= tolerance * height * height && peak_fits &&
           turn(u, v) * parameter_sense > std::hypot(turn(o, v), turn(o, u)) &&
           std::abs(end - start) < tau;
  }
  if (std::min(start, end) < 0 || std::max(start, end) > 1) {
    return false;
  }
  const Vec3 a = local(rim.origin) * rim.w.x, b = local(rim.u) * rim.w.y,
             c = local(rim.v) * rim.w.z;
  if (!(a.z > 0 && b.z > 0 && c.z > 0) ||
      !(turn(a, b) * parameter_sense > 0 && turn(b, c) * parameter_sense > 0 &&
        turn(a, c) * parameter_sense > 0))
  {
    return false;
  }
  const std::array<long double, 3> height{a.z / rim.w.x, b.z / rim.w.y, c.z / rim.w.z};
  for (long double t : detail::rational_quadratic_extrema(rim, height)) {
    if (t > std::min(start, end) && t < std::max(start, end) &&
        detail::rational_quadratic_ordinate(rim, height, t) > 1 + tolerance)
    {
      return false;
    }
  }
  // The cone equation applied to the homogeneous Bézier point has degree
  // four. Propagate each control's rounding scale through its five coefficients.
  const double ea = cone_local_roundoff(frame, support.origin, rim.origin) * rim.w.x;
  const double eb = cone_local_roundoff(frame, support.origin, rim.u) * rim.w.y;
  const double ec = cone_local_roundoff(frame, support.origin, rim.v) * rim.w.z;
  const auto error = [&](Vec3 p, Vec3 q, double ep, double eq) {
    return tolerance * p.z * q.z + ep * length(q) + eq * length(p) + ep * eq;
  };
  return a.z > ea && b.z > eb && c.z > ec &&
         std::abs(form(a, a)) <= error(a, a, ea, ea) &&
         std::abs(form(a, b)) <= error(a, b, ea, eb) &&
         std::abs(form(a, c) + 2 * form(b, b)) <= error(a, c, ea, ec) + 2 * error(b, b, eb, eb) &&
         std::abs(form(b, c)) <= error(b, c, eb, ec) &&
         std::abs(form(c, c)) <= error(c, c, ec, ec);
}

static bool validate_cone_rim_order(const Surface &support,
                                    const Curve &base,
                                    const Curve &lower,
                                    const Curve &upper,
                                    const detail::ConeFrame &frame,
                                    const std::array<Vec3, 2> &bottom_ends,
                                    const std::array<Vec3, 2> &top_ends,
                                    bool pinched_start,
                                    bool pinched_end)
{
  const auto plane_in_chart = [&](const Curve &rim) -> std::optional<Vec3> {
    const auto [point, normal] = detail::cone_rim_plane(rim);
    const double distance = dot(point - support.origin, normal);
    if (distance == 0 || !std::isfinite(distance)) {
      return {};
    }
    return Vec3{dot(base.u, normal), dot(base.v, normal),
                dot(base.origin - support.origin, normal)} / distance;
  };
  const auto low_plane = plane_in_chart(lower), high_plane = plane_in_chart(upper);
  if (!low_plane || !high_plane) {
    return false;
  }
  // Along a fixed ray, the radius of a rim is the inverse of its normalized
  // plane equation. Both rim radii are positive, so this sinusoid must stay
  // positive between the interval endpoints.
  const Vec3 delta = *high_plane - *low_plane;
  const double tolerance = 4096 * std::numeric_limits<double>::epsilon() *
                           (length(*high_plane) + length(*low_plane));
  const auto separation = [&](double t) {
    return delta.z + delta.x * std::cos(t) + delta.y * std::sin(t);
  };
  // Compare radii directly at the stored ends. Subtracting inverse plane
  // distances there loses the small difference when a rim lies near the apex.
  const auto valid_end = [&](int i, bool pinched) {
    const Vec3 a = bottom_ends[i], b = top_ends[i];
    const Vec3 a_local = frame.local(a - support.origin), b_local = frame.local(b - support.origin);
    const double precision = cone_local_roundoff(frame, support.origin, a) +
                             cone_local_roundoff(frame, support.origin, b) +
                             4096 * std::numeric_limits<double>::epsilon() *
                                 (a_local.z + b_local.z);
    return pinched ? length(a_local - b_local) <= precision : a_local.z - b_local.z > precision;
  };
  if (!valid_end(0, pinched_start) || !valid_end(1, pinched_end)) {
    return false;
  }
  const double middle = (support.start + support.end) / 2;
  const double minimum_angle = middle +
                               std::remainder(std::atan2(-delta.y, -delta.x) - middle, tau);
  const double half = std::abs(support.end - support.start) / 2;
  return (!(pinched_start && pinched_end) || separation(middle) > tolerance) &&
         (std::abs(minimum_angle - middle) >= half || separation(minimum_angle) > tolerance);
}

static bool validate_impl(const Model &m, std::string *error, const Model *trusted_source = nullptr,
                          bool general = false, std::vector<double> *spline_bounds = nullptr)
{
  if (m.next_id == 0 || (trusted_source && m.next_id < trusted_source->next_id)) {
    fail(error, "Invalid source identity counter");
    return false;
  }
  if (trusted_source &&
      (m.vertices.size() < trusted_source->vertices.size() ||
       m.curves.size() < trusted_source->curves.size() ||
       m.edges.size() < trusted_source->edges.size() ||
       m.surfaces.size() < trusted_source->surfaces.size() ||
       (m.faces.size() < trusted_source->faces.size() &&
        trusted_source->faces.size() - m.faces.size() > 1)))
  {
    fail(error, "Extrusion result lost trusted source geometry");
    return false;
  }
  Index index(m);
  const size_t item_count = m.vertices.size() + m.curves.size() + m.edges.size() +
                            m.surfaces.size() + m.faces.size();
  const bool compact_ids = !trusted_source && m.next_id / 8 < item_count;
  std::vector<uint8_t> used_ids(compact_ids ? size_t(m.next_id) : 0, 0);
  std::unordered_set<Id> sparse_ids;
  if (trusted_source) {
    const size_t trusted_count = trusted_source->vertices.size() + trusted_source->curves.size() +
                                 trusted_source->edges.size() + trusted_source->surfaces.size() +
                                 trusted_source->faces.size();
    if (item_count < trusted_count) {
      fail(error, "Extrusion result lost trusted source geometry");
      return false;
    }
    sparse_ids.reserve(item_count - trusted_count);
  }
  else if (!compact_ids) {
    sparse_ids.reserve(item_count);
  }
  auto identity = [&](Id id) {
    /* IDs below the validated source counter belong to the trusted, immutable input. The
     * extrusion allocator gives every new entity a monotonically increasing ID after it. */
    if (trusted_source && id && id < trusted_source->next_id)
      return true;
    if (!id || id >= m.next_id)
      return false;
    if (trusted_source)
      return sparse_ids.insert(id).second;
    if (!compact_ids)
      return sparse_ids.insert(id).second;
    const bool fresh = !used_ids[id];
    used_ids[id] = 1;
    return fresh;
  };
  for (const auto &v : m.vertices) {
    if (trusted_source && v.id && v.id < trusted_source->next_id)
      continue;
    if (!identity(v.id) || !finite(v.position))
      goto invalid;
  }
  for (const auto &c : m.curves) {
    if (trusted_source && c.id && c.id < trusted_source->next_id)
      continue;
    if (c.kind == CurveKind::BSpline) {
      if (!general) {
        fail(error, "This editing/Boolean path does not yet support stored B-spline curves");
        return false;
      }
      if (!identity(c.id) || !finite(c.origin) || !finite(c.u) || !finite(c.v) ||
          !finite(c.w) || !c.spline || c.spline->degree > 32 ||
          !validate_spline(*c.spline, error))
        goto invalid;
      continue;
    }
    if (c.spline)
      goto invalid;
    if (!identity(c.id) || !finite(c.origin) || !finite(c.u) || !finite(c.v) || !finite(c.w) ||
        (c.kind != CurveKind::Line && c.kind != CurveKind::Conic && c.kind != CurveKind::Cubic &&
         c.kind != CurveKind::RationalQuadratic) ||
        (c.kind != CurveKind::RationalQuadratic && !(length(c.u) > 0)) ||
        (c.kind == CurveKind::RationalQuadratic &&
         (!(c.w.x > 0) || !(c.w.y > 0) || !(c.w.z > 0) || c.origin == c.v)) ||
        !std::isfinite(length(c.u)) ||
        (c.kind == CurveKind::Conic &&
         (!(length(cross(c.u, c.v)) > 0) || !std::isfinite(length(cross(c.u, c.v))))))
      goto invalid;
  }
  for (const auto &e : m.edges) {
    if (trusted_source && e.id && e.id < trusted_source->next_id)
      continue;
    if (!identity(e.id) || !index.curves.contains(e.curve) ||
        !index.vertices.contains(e.vertices[0]) || !index.vertices.contains(e.vertices[1]) ||
        !std::isfinite(e.start) || !std::isfinite(e.end) || !std::isfinite(e.end - e.start) ||
        e.start == e.end)
      goto invalid;
    const auto &c = *index.curves.at(e.curve);
    if (c.kind == CurveKind::BSpline) {
      const auto domain = spline_domain(*c.spline);
      if (!domain || std::min(e.start, e.end) < domain->min ||
          std::max(e.start, e.end) > domain->max)
        goto invalid;
    }
    if (c.kind == CurveKind::Conic && std::abs(e.end - e.start) > 64 * pi)
      goto invalid;
    if (!near(evaluate(c, e.start), index.vertices.at(e.vertices[0])->position) ||
        !near(evaluate(c, e.end), index.vertices.at(e.vertices[1])->position))
      goto invalid;
  }
  for (const auto &s : m.surfaces) {
    if (trusted_source && s.id && s.id < trusted_source->next_id)
      continue;
    if (s.kind == SurfaceKind::BSpline) {
      if (!general) {
        fail(error, "This editing or Boolean path does not yet support stored B-spline surfaces");
        return false;
      }
      if (!identity(s.id) || !s.spline || s.spline->u_degree > 32 || s.spline->v_degree > 32 ||
          !validate_spline(*s.spline, error) || s.curve || s.other_curve ||
          s.origin != Vec3{} || s.u != Vec3{} || s.v != Vec3{} || s.w != Vec3{} ||
          s.start != 0 || s.end != 1 || s.blend != std::array<Vec3, 4>{} ||
          s.blend_cot != 0 || s.blend_v_start != 0 || s.blend_v_end != 1 ||
          s.reverse_first || s.reverse_second)
        goto invalid;
      continue;
    }
    if (s.spline)
      goto invalid;
    if (general && (s.kind == SurfaceKind::Ruled || s.kind == SurfaceKind::Cone) &&
        index.curves.contains(s.curve) &&
        index.curves.at(s.curve)->kind == CurveKind::BSpline)
    {
      fail(error, "Spline profiles on ruled and conical surfaces are not yet supported");
      return false;
    }
    if (!identity(s.id) || !finite(s.origin) || !finite(s.u) || !finite(s.v) || !finite(s.w) ||
        (s.kind != SurfaceKind::Plane && s.kind != SurfaceKind::Extrusion &&
         s.kind != SurfaceKind::Sphere && s.kind != SurfaceKind::Cylinder &&
         s.kind != SurfaceKind::Blend && s.kind != SurfaceKind::Ruled &&
         s.kind != SurfaceKind::Cone) ||
        (s.kind == SurfaceKind::Ruled &&
         (!index.curves.contains(s.curve) || !index.curves.contains(s.other_curve) ||
          !std::isfinite(s.start) || !std::isfinite(s.end) || s.start == s.end)) ||
        (s.kind == SurfaceKind::Cone &&
         (!index.curves.contains(s.curve) || !std::isfinite(s.start) ||
          !std::isfinite(s.end) || s.start == s.end)) ||
        ((s.kind == SurfaceKind::Sphere || s.kind == SurfaceKind::Cylinder) &&
         !(std::abs(dot(s.u, cross(s.v, s.w))) > 0)) ||
        (s.kind == SurfaceKind::Plane &&
         (!(length(cross(s.u, s.v)) > 0) || !std::isfinite(length(cross(s.u, s.v))))) ||
        (s.kind == SurfaceKind::Extrusion &&
         (!index.curves.contains(s.curve) || !(length(s.u) > 0) || !std::isfinite(length(s.u)) ||
          !std::isfinite(s.start) || !std::isfinite(s.end) || s.start == s.end)))
      goto invalid;
  }
  if (general && !trusted_source) {
    detail::precheck_source_spline_trims(m);
  }
  for (const auto &f : m.faces) {
    if (trusted_source && f.id && f.id < trusted_source->next_id) {
      if (!identity(f.id) || (f.orientation != 1 && f.orientation != -1))
        goto invalid;
      continue;
    }
    if (!identity(f.id) || !index.surfaces.contains(f.surface) ||
        (f.orientation != 1 && f.orientation != -1) ||
        (f.group && (!index.faces.contains(f.group) || index.faces.at(f.group)->group != f.group)))
      goto invalid;
    const Surface &support = *index.surfaces.at(f.surface);
    const bool spline_face = support.kind == SurfaceKind::BSpline;
    for (const auto *loop : loops(f)) {
      if (loop->empty())
        goto invalid;
      Id first = 0, previous = 0;
      Vec3 first_uv, previous_uv;
      for (const Coedge &use : *loop) {
        if (!index.edges.contains(use.edge))
          goto invalid;
        const auto &e = *index.edges.at(use.edge);
        if (spline_face && !use.parameter_curve) {
          fail(error, "Stored spline faces require a parameter curve for every boundary edge");
          return false;
        }
        if (use.parameter_curve) {
          if (!general) {
            fail(error, "This editing path does not yet preserve stored face parameter curves");
            return false;
          }
          const auto &c = *index.curves.at(e.curve);
          const Curve *profile = index.curves.contains(support.curve) ?
              index.curves.at(support.curve) : nullptr;
          const Curve *other = index.curves.contains(support.other_curve) ?
              index.curves.at(support.other_curve) : nullptr;
          double bound;
          if (!detail::verify_source_parameter_curve(c,
                                                       *use.parameter_curve,
                                                       support,
                                                       e,
                                                       use.parameter_tolerance,
                                                       profile,
                                                       other,
                                                       spline_bounds && spline_face ? &bound : nullptr))
          {
            goto invalid;
          }
          if (spline_bounds && spline_face) {
            spline_bounds->push_back(bound);
          }
          if (spline_face) {
            const Vec3 start_uv = evaluate(*use.parameter_curve, use.reversed ? e.end : e.start);
            const Vec3 end_uv = evaluate(*use.parameter_curve, use.reversed ? e.start : e.end);
            if (!finite(start_uv) || !finite(end_uv) ||
                (previous && start_uv != previous_uv &&
                 !collapsed_spline_chart_join(
                     *support.spline, previous_uv, start_uv, index.vertices.at(previous)->position)))
            {
              fail(error, "Spline face boundary does not join in the parameter chart");
              return false;
            }
            if (!first) {
              first_uv = start_uv;
            }
            previous_uv = end_uv;
          }
        }
        const Id start = begin_vertex(e, use);
        if (previous && previous != start)
          goto invalid;
        if (!first)
          first = start;
        previous = end_vertex(e, use);
      }
      if (first != previous)
        goto invalid;
      if (spline_face && first_uv != previous_uv &&
          !collapsed_spline_chart_join(
              *support.spline, previous_uv, first_uv, index.vertices.at(first)->position))
      {
        fail(error, "Spline face boundary does not close in the parameter chart");
        return false;
      }
    }
    if (spline_face)
      continue;  // Every coedge's spatial correspondence was checked above.
    if (support.kind == SurfaceKind::Cone) {
      if (const auto domain = conical_trim_domain(f, index.edges)) {
        const Curve &base = *index.curves.at(support.curve);
        const auto frame = detail::ConeFrame::from(base, support.origin);
        if (base.kind != CurveKind::Conic || !frame) {
          goto invalid;
        }
        if (!detail::prepare_mapped_cone_trim(f, index.edges, *frame, *domain, error)) {
          return false;
        }
        continue;
      }
    }
    if (support.kind != SurfaceKind::Plane && support.kind != SurfaceKind::Sphere &&
        support.kind != SurfaceKind::Cylinder) {
      for (const auto *loop : loops(f))
        for (const Coedge &use : *loop)
          if (index.curves.at(index.edges.at(use.edge)->curve)->kind == CurveKind::BSpline &&
              !use.parameter_curve) {
            fail(error, "Stored spline trims on curved faces require parameter-space boundaries");
            return false;
          }
    }
    if (support.kind == SurfaceKind::Plane) {
      const Vec3 n = cross(support.u, support.v) / length(cross(support.u, support.v));
      for (const auto *loop : loops(f))
        for (const Coedge &use : *loop) {
          const Curve &c = *index.curves.at(index.edges.at(use.edge)->curve);
          const double tolerance =
              256 * std::numeric_limits<double>::epsilon() *
              std::max({1.0, length(support.origin), length(c.origin), length(c.u), length(c.v)});
          if (c.kind == CurveKind::BSpline) {
            // Fitted sections already proved that the lifted trim matches
            // the spatial spline over its range, at the stored tolerance.
            if (general && use.parameter_curve) {
              continue;
            }
            for (Vec3 p : c.spline->poles) {
              const double spline_tolerance = 256 * std::numeric_limits<double>::epsilon() *
                                              std::max({1., length(p), length(support.origin)});
              if (std::abs(dot(p - support.origin, n)) > spline_tolerance)
                goto invalid;
            }
            continue;
          }
          else if (c.kind == CurveKind::RationalQuadratic) {
            if (std::abs(dot(c.origin - support.origin, n)) > tolerance ||
                std::abs(dot(c.u - support.origin, n)) > tolerance ||
                std::abs(dot(c.v - support.origin, n)) > tolerance)
              goto invalid;
            continue;
          }
          if (std::abs(dot(c.origin - support.origin, n)) > tolerance ||
              std::abs(dot(c.u, n)) > tolerance ||
              (c.kind != CurveKind::Line && std::abs(dot(c.v, n)) > tolerance) ||
              (c.kind == CurveKind::Cubic && std::abs(dot(c.w, n)) > tolerance))
            goto invalid;
        }
    }
    else if (support.kind == SurfaceKind::Ruled) {
      if (f.outer.size() != 4 || !f.holes.empty())
        goto invalid;
      const Curve &a = *index.curves.at(support.curve), &b = *index.curves.at(support.other_curve);
      for (int i = 0; i < 4; ++i) {
        const Coedge &use = f.outer[i];
        const Edge &e = *index.edges.at(use.edge);
        for (double t : {0.0, .25, .5, .75, 1.0}) {
          const double u = support.start + (support.end - support.start) * (i == 0 ? t :
                                                                            i == 2 ? 1 - t :
                                                                            i == 1 ? 1 :
                                                                                     0);
          const double v = i == 0 ? 0 : i == 1 ? t : i == 2 ? 1 : 1 - t;
          const Vec3 actual = evaluate(*index.curves.at(e.curve),
                                       e.start + (e.end - e.start) * (use.reversed ? 1 - t : t));
          if (length(actual - evaluate_ruled(support, a, b, u, v)) >
              1e-8 * std::max(1.0, length(actual)))
            goto invalid;
        }
      }
    }
    else if (support.kind == SurfaceKind::Cone) {
      if (f.outer.size() < 2 || f.outer.size() > 4 || !f.holes.empty())
        goto invalid;
      const Curve &base = *index.curves.at(support.curve);
      if (base.kind != CurveKind::Conic)
        goto invalid;
      const Edge &first = *index.edges.at(f.outer.front().edge);
      const auto band = detail::cone_band_border(f, [&](Id id) {
        return detail::cone_rim_kind(index.curves.at(index.edges.at(id)->curve)->kind);
      });
      const Curve &bottom_curve = *index.curves.at(first.curve);
      const Curve *top_curve = band ? index.curves.at(index.edges.at(band->top.edge)->curve) :
                                     nullptr;
      if (bottom_curve.id != base.id || (top_curve && top_curve->kind != CurveKind::Conic)) {
        const auto frame = detail::ConeFrame::from(base, support.origin);
        const auto rim_matches = [&](Coedge use, bool top) {
          const Edge &e = *index.edges.at(use.edge);
          const bool reverse = use.reversed != top;
          return frame && validate_cone_rim(support, *frame, *index.curves.at(e.curve),
                                             reverse ? e.end : e.start, reverse ? e.start : e.end);
        };
        const auto is_line = [&](const Coedge *use) {
          return !use || index.curves.at(index.edges.at(use->edge)->curve)->kind == CurveKind::Line;
        };
        if (!rim_matches(f.outer.front(), false))
          goto invalid;
        if (band) {
          const auto endpoints = [&](Coedge use, bool top) {
            const Edge &e = *index.edges.at(use.edge);
            const Curve &c = *index.curves.at(e.curve);
            const bool reverse = use.reversed != top;
            return std::array{evaluate(c, reverse ? e.end : e.start),
                              evaluate(c, reverse ? e.start : e.end)};
          };
          if (!is_line(band->left) || !is_line(band->right) || !rim_matches(band->top, true) ||
              !validate_cone_rim_order(support, base, bottom_curve, *top_curve, *frame,
                                        endpoints(f.outer.front(), false), endpoints(band->top, true),
                                        !band->left, !band->right))
            goto invalid;
        }
        else {
          if (f.outer.size() != 3 || !is_line(&f.outer[1]) || !is_line(&f.outer[2]))
            goto invalid;
          const Coedge right = f.outer[1];
          const Edge &rail = *index.edges.at(right.edge);
          const Vec3 apex = index.vertices.at(rail.vertices[right.reversed ? 0 : 1])->position;
          if (apex != support.origin)
            goto invalid;
        }
        continue;
      }
      if (band) {
        const Coedge &bottom = f.outer[0], &top = band->top;
        const Edge &b = *index.edges.at(bottom.edge), &t = *index.edges.at(top.edge);
        const auto valid_rail = [&](const Coedge *use) {
          return !use || index.curves.at(index.edges.at(use->edge)->curve)->kind == CurveKind::Line;
        };
        if ((bottom.reversed ? b.end : b.start) != support.start ||
            (bottom.reversed ? b.start : b.end) != support.end ||
            !valid_rail(band->right) || !valid_rail(band->left) ||
            !validate_cone_band(support, base, *index.curves.at(t.curve),
                                top.reversed ? t.start : t.end,
                                top.reversed ? t.end : t.start, !band->left, !band->right))
        {
          goto invalid;
        }
        continue;
      }
      if (f.outer.size() != 3)
        goto invalid;
      for (int i = 0; i < 3; ++i) {
        const Coedge &use = f.outer[i];
        const Edge &e = *index.edges.at(use.edge);
        for (double t : {0.0, .25, .5, .75, 1.0}) {
          double theta, v;
          if (i == 0) {
            theta = support.start + (support.end - support.start) * t;
            v = 0;
          }
          else if (i == 1) {
            theta = support.end;
            v = t;
          }
          else {
            theta = support.start;
            v = 1 - t;
          }
          const Vec3 actual = evaluate(*index.curves.at(e.curve),
                                       e.start + (e.end - e.start) * (use.reversed ? 1 - t : t));
          if (length(actual - evaluate_cone(support, base, theta, v)) >
              1e-8 * std::max(1.0, length(actual)))
            goto invalid;
        }
      }
    }
    else if (support.kind == SurfaceKind::Blend) {
      if ((f.outer.size() != 3 && f.outer.size() != 4) || !f.holes.empty() ||
          !std::isfinite(support.blend_cot) || !std::isfinite(support.start) ||
          !std::isfinite(support.end) || support.start >= support.end ||
          !std::isfinite(support.blend_v_start) || !std::isfinite(support.blend_v_end) ||
          support.blend_v_start >= support.blend_v_end)
        goto invalid;
      for (Vec3 p : support.blend)
        if (!finite(p))
          goto invalid;
      const bool collapsed = f.outer.size() == 3;
      for (size_t i = 0; i < f.outer.size(); ++i) {
        const Coedge &use = f.outer[i];
        const Edge &e = *index.edges.at(use.edge);
        for (double fraction : {0.0, .25, .5, .75, 1.0}) {
          double theta, v;
          if (i == 0) {
            theta = support.start + (support.end - support.start) * fraction;
            v = support.blend_v_start;
          }
          else if (i == f.outer.size() - 1) {
            theta = support.start;
            v = support.blend_v_end + (support.blend_v_start - support.blend_v_end) * fraction;
          }
          else if (!collapsed && i == 1) {
            theta = support.end;
            v = support.blend_v_start + (support.blend_v_end - support.blend_v_start) * fraction;
          }
          else {
            theta = support.end + (support.start - support.end) * fraction;
            v = support.blend_v_end;
          }
          const Vec3 point = evaluate(*index.curves.at(e.curve),
                                      e.start + (e.end - e.start) *
                                                    (use.reversed ? 1 - fraction : fraction));
          if (length(point - evaluate_blend(support, theta, v)) >
              1e-8 * std::max(1.0, length(point)))
            goto invalid;
        }
      }
    }
    else if (support.kind == SurfaceKind::Sphere || support.kind == SurfaceKind::Cylinder) {
      // Legacy sphere editing/display still assumes its original patch templates.
      // The general source pipeline accepts arbitrary connected trim loops, including
      // holes, and checks every full edge interval against the support algebraically.
      if (!general && support.kind == SurfaceKind::Sphere &&
          ((f.outer.size() != 3 && f.outer.size() != 4) || !f.holes.empty()))
        goto invalid;
      for (const auto *loop : loops(f)) {
        for (const Coedge &use : *loop) {
          const Edge &e = *index.edges.at(use.edge);
          const Curve &c = *index.curves.at(e.curve);
          // A verified parameter curve establishes this occurrence's support
          // correspondence at its explicit world-space tolerance.
          if (general && use.parameter_curve)
            continue;
          if (!general && support.kind == SurfaceKind::Sphere &&
              c.kind != CurveKind::Conic && c.kind != CurveKind::RationalQuadratic)
            goto invalid;
          if (!curve_on_quadric(c, e, support))
            goto invalid;
        }
      }
    }
    else {
      if (f.outer.size() != 4 || !f.holes.empty() || f.outer[0].reversed || !f.outer[2].reversed)
        goto invalid;
      const Edge &bottom = *index.edges.at(f.outer[0].edge),
                 &top = *index.edges.at(f.outer[2].edge);
      const Curve &a = *index.curves.at(bottom.curve), &b = *index.curves.at(top.curve);
      auto parameter_agrees = [](double x, double y) {
        return std::abs(x - y) <= 128 * std::numeric_limits<double>::epsilon() *
                                      std::max({1.0, std::abs(x), std::abs(y)});
      };
      const Vec3 control_shift = a.kind == CurveKind::RationalQuadratic ? support.u : Vec3{};
      if (bottom.curve != support.curve || a.kind != b.kind ||
          !near(a.origin + support.u, b.origin) || !near(a.u + control_shift, b.u) ||
          !near(a.v + control_shift, b.v) || !near(a.w, b.w) ||
          !parameter_agrees(bottom.start, support.start) ||
          !parameter_agrees(bottom.end, support.end) ||
          !parameter_agrees(bottom.start, top.start) || !parameter_agrees(bottom.end, top.end))
        goto invalid;
      if (a.kind == CurveKind::BSpline) {
        if (!a.spline || !b.spline || a.spline->degree != b.spline->degree ||
            a.spline->knots != b.spline->knots || a.spline->weights != b.spline->weights ||
            a.spline->poles.size() != b.spline->poles.size())
          goto invalid;
        for (size_t i = 0; i < a.spline->poles.size(); ++i)
          if (!near(a.spline->poles[i] + support.u, b.spline->poles[i]))
            goto invalid;
      }
      for (size_t rail : {size_t(1), size_t(3)}) {
        const Edge &e = *index.edges.at(f.outer[rail].edge);
        if (index.curves.at(e.curve)->kind != CurveKind::Line)
          goto invalid;
      }
    }
  }
  return true;
invalid:
  fail(error, "Invalid analytic geometry, identity, boundary or source reference");
  return false;
}

bool validate(const Model &m, std::string *error)
{
  return validate_impl(m, error);
}

static thread_local const Model *validated_query_source = nullptr;

bool validate_source(const Model &m, std::string *error)
{
  return validated_query_source == &m || validate_impl(m, error, nullptr, true);
}

detail::ScopedSourceValidation::ScopedSourceValidation(const Model &source, std::string *error)
    : previous_(validated_query_source),
      source_(validate_source(source, error) ? &source : nullptr)
{
  if (source_) {
    validated_query_source = source_;
  }
}

detail::ScopedSourceValidation::ScopedSourceValidation(
    const Model &source, std::vector<double> &bounds, std::string *error)
    : previous_(validated_query_source),
      source_(validate_source_spline_bounds(source, bounds, error) ? &source : nullptr)
{
  if (source_) {
    validated_query_source = source_;
  }
}

detail::ScopedSourceValidation::ScopedSourceValidation(const ValidatedModel &source)
    : previous_(validated_query_source), source_(&source.model())
{
  validated_query_source = source_;
}

detail::ScopedSourceValidation::ScopedSourceValidation(
    const Model &source, const ScopedSourceValidation &verified)
    : previous_(validated_query_source), source_(verified.source_ == &source ? &source : nullptr)
{
  if (source_) {
    validated_query_source = source_;
  }
}

detail::ScopedSourceValidation::~ScopedSourceValidation()
{
  validated_query_source = previous_;
}

bool detail::validate_source_spline_bounds(const Model &model,
                                          std::vector<double> &bounds,
                                          std::string *error)
{
  return validate_impl(model, error, nullptr, true, &bounds);
}

static bool validate_extrusion_delta(const Profile &profile,
                                    const Model &result,
                                    std::string *error)
{
  const Model &source = profile.model;
  /* The fast check is valid only for an exact extrusion copy: all source entities remain the
   * original prefix except for deleting/reorienting the selected profile face. Verify that
   * assumption before trusting source validation for the unchanged geometry. */
  if (result.vertices.size() < source.vertices.size() || result.curves.size() < source.curves.size() ||
      result.edges.size() < source.edges.size() || result.surfaces.size() < source.surfaces.size())
  {
    fail(error, "Extrusion result lost trusted source geometry");
    return false;
  }
  for (size_t i = 0; i < source.vertices.size(); ++i)
    if (result.vertices[i].id != source.vertices[i].id ||
        result.vertices[i].position != source.vertices[i].position)
      goto invalid_source;
  for (size_t i = source.vertices.size(); i < result.vertices.size(); ++i)
    if (result.vertices[i].id < source.next_id)
      goto invalid_source;
  for (size_t i = 0; i < source.curves.size(); ++i) {
    const Curve &a = source.curves[i], &b = result.curves[i];
    if (a != b)
      goto invalid_source;
  }
  for (size_t i = source.curves.size(); i < result.curves.size(); ++i)
    if (result.curves[i].id < source.next_id)
      goto invalid_source;
  for (size_t i = 0; i < source.edges.size(); ++i) {
    const Edge &a = source.edges[i], &b = result.edges[i];
    if (a.id != b.id || a.curve != b.curve || a.vertices != b.vertices || a.start != b.start ||
        a.end != b.end)
      goto invalid_source;
  }
  for (size_t i = source.edges.size(); i < result.edges.size(); ++i)
    if (result.edges[i].id < source.next_id)
      goto invalid_source;
  for (size_t i = 0; i < source.surfaces.size(); ++i) {
    const Surface &a = source.surfaces[i], &b = result.surfaces[i];
    if (a != b)
      goto invalid_source;
  }
  for (size_t i = source.surfaces.size(); i < result.surfaces.size(); ++i)
    if (result.surfaces[i].id < source.next_id)
      goto invalid_source;
  {
    const IdIndex<Face> source_faces(source.faces);
    std::unordered_set<Id> seen_source_faces;
    seen_source_faces.reserve(source.faces.size());
    auto same_loop = [](const std::vector<Coedge> &a, const std::vector<Coedge> &b) {
      if (a.size() != b.size())
        return false;
      for (size_t i = 0; i < a.size(); ++i)
        if (a[i].edge != b[i].edge || a[i].reversed != b[i].reversed ||
            a[i].parameter_curve != b[i].parameter_curve ||
            a[i].parameter_tolerance != b[i].parameter_tolerance)
          return false;
      return true;
    };
    auto same_face_except_orientation = [&](const Face &a, const Face &b) {
      if (a.id != b.id || a.surface != b.surface || a.group != b.group ||
          !same_loop(a.outer, b.outer) || a.holes.size() != b.holes.size())
        return false;
      for (size_t i = 0; i < a.holes.size(); ++i)
        if (!same_loop(a.holes[i], b.holes[i]))
          return false;
      return true;
    };
    for (const Face &f : result.faces) {
      if (source_faces.contains(f.id)) {
        const Face &original = *source_faces.at(f.id);
        if ((f.id == profile.face && profile.attached) ||
            !same_face_except_orientation(original, f) ||
            (f.id != profile.face && f.orientation != original.orientation) ||
            (f.orientation != 1 && f.orientation != -1) || !seen_source_faces.insert(f.id).second)
          goto invalid_source;
      }
      else if (f.id < source.next_id) {
        goto invalid_source;
      }
    }
    for (const Face &f : source.faces)
      if (seen_source_faces.contains(f.id) == (f.id == profile.face && profile.attached))
        goto invalid_source;
  }
  return validate_impl(result, error, &source, true);

invalid_source:
  fail(error, "Extrusion changed trusted source geometry outside its profile face");
  return false;
}

std::optional<ValidatedModel> ValidatedModel::create(std::shared_ptr<const Model> model,
                                                      std::string *error)
{
  std::vector<double> bounds;
  if (!model || !detail::validate_source_spline_bounds(*model, bounds, error))
    return {};
  ValidatedModel result(std::move(model));
  if (!bounds.empty()) {
    result.spline_bounds_ = std::make_shared<const std::vector<double>>(std::move(bounds));
  }
  return result;
}

bool ValidatedModel::validate_append(const Model &result, std::string *error) const
{
  return validate_append_impl(result, error, nullptr);
}

bool ValidatedModel::validate_append_impl(const Model &result,
                                        std::string *error,
                                        std::vector<double> *spline_bounds) const
{
  const Model &source = *model_;
  const auto prefix = [&](const auto &before, const auto &after, auto same) {
    return before.size() <= after.size() &&
           std::equal(before.begin(), before.end(), after.begin(), same) &&
           std::all_of(after.begin() + before.size(), after.end(),
                       [&](const auto &item) { return item.id >= source.next_id; });
  };
  const auto same_loop = [](const std::vector<Coedge> &a, const std::vector<Coedge> &b) {
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](const auto &x,
                                                                                 const auto &y) {
      return x.edge == y.edge && x.reversed == y.reversed &&
             x.parameter_curve == y.parameter_curve && x.parameter_tolerance == y.parameter_tolerance;
    });
  };
  if (!prefix(source.vertices, result.vertices, [](const Vertex &a, const Vertex &b) {
        return a.id == b.id && a.position == b.position;
      }) ||
      !prefix(source.curves, result.curves, std::equal_to<Curve>()) ||
      !prefix(source.edges, result.edges, [](const Edge &a, const Edge &b) {
        return a.id == b.id && a.curve == b.curve && a.vertices == b.vertices &&
               a.start == b.start && a.end == b.end;
      }) ||
      !prefix(source.surfaces, result.surfaces, std::equal_to<Surface>()) ||
      !prefix(source.faces, result.faces, [&](const Face &a, const Face &b) {
        return a.id == b.id && a.surface == b.surface && a.orientation == b.orientation &&
               a.group == b.group && same_loop(a.outer, b.outer) && a.holes.size() == b.holes.size() &&
               std::equal(a.holes.begin(), a.holes.end(), b.holes.begin(), same_loop);
      }))
  {
    fail(error, "Append edit changed existing solid geometry");
    return false;
  }
  return validate_impl(result, error, &source, true, spline_bounds);
}

std::optional<ValidatedModel> ValidatedModel::create_appended(std::shared_ptr<const Model> model,
                                                            const ValidatedModel &source,
                                                            std::string *error)
{
  const auto existing = source.spline_trim_bounds();
  std::vector<double> bounds(existing.begin(), existing.end());
  if (bounds.empty()) {
    const IdIndex<Surface> supports(source.model().surfaces);
    for (const Face &face : source.model().faces) {
      if (supports.at(face.surface)->kind == SurfaceKind::BSpline) {
        for (const auto *loop : loops(face)) {
          bounds.insert(bounds.end(), loop->size(), std::numeric_limits<double>::infinity());
        }
      }
    }
  }
  if (!model || !source.validate_append_impl(*model, error, &bounds)) {
    return {};
  }
  ValidatedModel result(std::move(model));
  if (!bounds.empty()) {
    result.spline_bounds_ = std::make_shared<const std::vector<double>>(std::move(bounds));
  }
  return result;
}

std::optional<Profile> prepare_profile(const Model &source,
                                       const Selection &selected,
                                       std::string *error,
                                       const bool allow_boundary_cap)
{
  if (!validate_source(source, error))
    return {};
  Profile out;
  out.model = source;
  const Face *existing = nullptr;
  if (!selected.faces.empty()) {
    if (selected.faces.size() != 1 || !(existing = face(source, selected.faces[0])) ||
        surface(source, existing->surface)->kind != SurfaceKind::Plane)
    {
      fail(error, "Select one planar face or a closed sketch profile");
      return {};
    }
    out.face = existing->id;
    const auto &s = *surface(source, existing->surface);
    out.normal = cross(s.u, s.v);
    out.normal = out.normal / length(out.normal) * existing->orientation;
    int incidence = 0;
    for (const auto &f : source.faces) {
      for (const auto *loop : loops(f)) {
        for (const auto &use : *loop) {
          if (use.edge == existing->outer[0].edge)
            incidence++;
        }
      }
    }
    out.attached = incidence == 2;
    return out;
  }
  Index index(source);
  std::unordered_set<Id> pending(selected.edges.begin(), selected.edges.end());
  if (pending.empty() && !selected.vertices.empty()) {
    const std::unordered_set<Id> verts(selected.vertices.begin(), selected.vertices.end());
    for (const auto &e : source.edges) {
      if (verts.contains(e.vertices[0]) && verts.contains(e.vertices[1]))
        pending.insert(e.id);
    }
  }
  if (pending.empty()) {
    fail(error, "Select one complete closed sketch profile");
    return {};
  }
  std::vector<Coedge> boundary;
  const Edge *first = nullptr;
  for (const auto &e : source.edges)
    if (pending.contains(e.id)) {
      first = &e;
      break;
    }
  if (!first) {
    fail(error, "Unknown selected sketch edge");
    return {};
  }
  const Id start = first->vertices[0];
  Id current = start;
  while (!pending.empty()) {
    const Edge *next = nullptr;
    for (const auto &e : source.edges) {
      if (!pending.contains(e.id) || (e.vertices[0] != current && e.vertices[1] != current))
        continue;
      if (next && current != start) {
        fail(error, "A branched sketch does not define one profile");
        return {};
      }
      next = &e;
      if (boundary.empty())
        break;
    }
    if (!next) {
      fail(error, "Close the sketch boundary before extrusion");
      return {};
    }
    const Coedge use{next->id, next->vertices[0] != current};
    boundary.push_back(use);
    pending.erase(next->id);
    current = end_vertex(*next, use);
    if (current == start)
      break;
  }
  if (!pending.empty() || current != start) {
    fail(error, "Select one closed, unbranched sketch boundary");
    return {};
  }
  std::unordered_map<Id, double> conic_sweeps;
  for (const auto &use : boundary) {
    const Edge &e = *index.edges.at(use.edge);
    const CurveKind kind = index.curves.at(e.curve)->kind;
    if (kind == CurveKind::BSpline) {
      fail(error, "Filling a sketch with B-spline edges requires general profile construction");
      return {};
    }
    if (kind == CurveKind::Conic &&
        (conic_sweeps[e.curve] += std::abs(e.end - e.start)) > tau + 1e-12)
    {
      fail(error, "A closed profile cannot wind repeatedly around the same conic");
      return {};
    }
  }
  Vec3 area{};
  const Vec3 origin = index.vertices.at(start)->position;
  double scale = 0;
  for (const auto &use : boundary) {
    const auto &e = *index.edges.at(use.edge);
    const auto &c = *index.curves.at(e.curve);
    /* Subtract the same origin before integration to avoid large-translation cancellation. */
    Curve local = c;
    local.origin = local.origin - origin;
    if (c.kind == CurveKind::RationalQuadratic) {
      local.u = local.u - origin;
      local.v = local.v - origin;
    }
    area = area + area_integral(local, e.start, e.end) * (use.reversed ? -1 : 1);
    scale = std::max({scale,
                      length(c.origin - origin),
                      length(c.kind == CurveKind::RationalQuadratic ? local.u : c.u),
                      length(c.kind == CurveKind::RationalQuadratic ? local.v : c.v)});
  }
  if (!(length(area) > 0) || !finite(area)) {
    fail(error, "The sketch must enclose nonzero planar area");
    return {};
  }
  out.normal = area / length(area);
  const double tolerance = 256 * std::numeric_limits<double>::epsilon() * std::max(1.0, scale);
  int boundary_orientation = 0;
  int attached_edges = 0;
  int independent_edges = 0;
  for (const auto &use : boundary) {
    const auto &c = *index.curves.at(index.edges.at(use.edge)->curve);
    const Vec3 u = c.kind == CurveKind::RationalQuadratic ? c.u - origin : c.u;
    const Vec3 v = c.kind == CurveKind::RationalQuadratic ? c.v - origin : c.v;
    if (std::abs(dot(c.origin - origin, out.normal)) > tolerance ||
        std::abs(dot(u, out.normal)) > tolerance ||
        (c.kind != CurveKind::Line && std::abs(dot(v, out.normal)) > tolerance) ||
        (c.kind == CurveKind::Cubic && std::abs(dot(c.w, out.normal)) > tolerance))
    {
      fail(error, "Solid extrusion requires coplanar analytic sketch curves");
      return {};
    }
    int incident_faces = 0;
    for (const auto &f : source.faces) {
      for (const auto *loop : loops(f)) {
        for (const auto &item : *loop) {
          if (item.edge == use.edge) {
            if (++incident_faces > 1) {
              fail(error, "Fill can only cap an open face boundary, not an interior edge loop");
              return {};
            }
            const int required_orientation =
                -f.orientation * (item.reversed ? -1 : 1) * (use.reversed ? -1 : 1);
            if (boundary_orientation && boundary_orientation != required_orientation) {
              fail(error, "The open boundary does not have a consistent face orientation");
              return {};
            }
            boundary_orientation = required_orientation;
          }
        }
      }
    }
    if (incident_faces && !allow_boundary_cap) {
      fail(error, "Select a body face or an independent sketch");
      return {};
    }
    if (incident_faces)
      attached_edges++;
    else
      independent_edges++;
  }
  if (attached_edges && independent_edges) {
    fail(error, "Fill needs a complete open face boundary or an independent sketch");
    return {};
  }
  /* Straight boundaries have an analytic intersection test. Reject crossed or retraced
   * strokes before constructing a face; sampled viewport wires are not a validity test. */
  for (size_t i = 0; i < boundary.size(); ++i) {
    const Edge &a = *index.edges.at(boundary[i].edge);
    const Curve &ca = *index.curves.at(a.curve);
    if (ca.kind != CurveKind::Line)
      continue;
    const Vec3 p = evaluate(ca, a.start), r = evaluate(ca, a.end) - p;
    for (size_t j = i + 1; j < boundary.size(); ++j) {
      const Edge &b = *index.edges.at(boundary[j].edge);
      const Curve &cb = *index.curves.at(b.curve);
      if (cb.kind != CurveKind::Line)
        continue;
      const Vec3 q = evaluate(cb, b.start), s = evaluate(cb, b.end) - q;
      const double determinant = dot(cross(r, s), out.normal);
      const double roundoff = 256 * std::numeric_limits<double>::epsilon() * length(r) * length(s);
      const bool shared = a.vertices[0] == b.vertices[0] || a.vertices[0] == b.vertices[1] ||
                          a.vertices[1] == b.vertices[0] || a.vertices[1] == b.vertices[1];
      bool crossing = false;
      if (std::abs(determinant) > roundoff) {
        const double t = dot(cross(q - p, s), out.normal) / determinant;
        const double u = dot(cross(q - p, r), out.normal) / determinant;
        crossing = !shared && t >= 0 && t <= 1 && u >= 0 && u <= 1;
      }
      else if (length(cross(q - p, r)) <= tolerance * length(r)) {
        const double t = dot(q - p, r) / dot(r, r), u = t + dot(s, r) / dot(r, r);
        crossing = std::min(1.0, std::max(t, u)) - std::max(0.0, std::min(t, u)) >
                   tolerance / length(r);
      }
      if (crossing) {
        fail(error, "The sketch boundary crosses or retraces itself");
        return {};
      }
    }
  }
  Vec3 axis{1, 0, 0};
  if (std::abs(out.normal.x) > .8)
    axis = {0, 1, 0};
  Vec3 u = cross(axis, out.normal);
  u = u / length(u);
  const Vec3 v = cross(out.normal, u);
  if (out.model.next_id > std::numeric_limits<Id>::max() - 2) {
    fail(error, "Source identity budget exhausted");
    return {};
  }
  const Id plane = out.model.next_id++;
  out.face = out.model.next_id++;
  // Cross products can produce negative zero in axis-aligned bases. Store
  // geometric zeros consistently with affine replay's sums of vectors.
  out.model.surfaces.push_back({plane, SurfaceKind::Plane, origin, u + Vec3{}, v + Vec3{}, 0});
  out.model.faces.push_back(
      {out.face, plane, std::move(boundary), {}, boundary_orientation ? boundary_orientation : 1});
  if (source.affine_source) {
    detail::remember_affine_profile_fill(source, out);
  }
  return out;
}

static bool validate_body_topology(const Model &model, Id seed, std::string *error)
{
  Index index(model, false);
  if (!index.faces.contains(seed)) {
    fail(error, "Unknown body face");
    return false;
  }
  struct Use {
    Id face;
    int sense;
  };
  std::unordered_map<Id, std::vector<Use>> uses;
  uses.reserve(model.edges.size());
  for (const auto &f : model.faces) {
    for (const auto *loop : loops(f)) {
      for (const auto &use : *loop)
        uses[use.edge].push_back({f.id, f.orientation * (use.reversed ? -1 : 1)});
    }
  }
  std::unordered_set<Id> visited{seed};
  std::vector<Id> stack{seed};
  while (!stack.empty()) {
    const auto &f = *index.faces.at(stack.back());
    stack.pop_back();
    for (const auto *loop : loops(f)) {
      for (const auto &use : *loop) {
        const auto &adjacent = uses.at(use.edge);
        if (adjacent.size() != 2 || adjacent[0].sense == adjacent[1].sense) {
          fail(error, "The result is not a closed consistently oriented boundary");
          return false;
        }
        for (const auto &a : adjacent)
          if (visited.insert(a.face).second)
            stack.push_back(a.face);
      }
    }
  }
  return true;
}

bool validate_body(const Model &model, Id seed, std::string *error)
{
  return validate(model, error) && validate_body_topology(model, seed, error);
}

bool validate_source_body(const Model &model, Id seed, std::string *error)
{
  return validate_source(model, error) && validate_body_topology(model, seed, error);
}

Curve detail::translated_extrusion_curve(const Curve &curve, const Id id, const Vec3 offset)
{
  Curve translated = curve;
  translated.id = id;
  translated.origin = translated.origin + offset;
  if (translated.kind == CurveKind::BSpline) {
    auto spline = std::make_shared<RationalBSplineCurve>(*translated.spline);
    for (Vec3 &pole : spline->poles) {
      pole = pole + offset;
    }
    translated.spline = std::move(spline);
  }
  else if (translated.kind == CurveKind::RationalQuadratic) {
    translated.u = translated.u + offset;
    translated.v = translated.v + offset;
  }
  return translated;
}

bool detail::set_spline_extrusion_rim_parameters(Face &wall, const Edge &edge, std::string *error)
{
  const double interval = edge.end - edge.start;
  const double inverse_interval = 1 / interval;
  const double profile_offset = -edge.start / interval;
  if (!std::isfinite(inverse_interval) || !std::isfinite(profile_offset)) {
    fail(error, "Spline edge parameter range is too small for an extrusion chart");
    return false;
  }
  wall.outer[0].parameter_curve = std::make_shared<const Curve>(
      Curve{0, CurveKind::Line, {profile_offset, 0, 0}, {inverse_interval, 0, 0}});
  wall.outer[2].parameter_curve = std::make_shared<const Curve>(
      Curve{0, CurveKind::Line, {profile_offset, 1, 0}, {inverse_interval, 0, 0}});
  return true;
}

static std::optional<EditResult> extrude_impl(
    const Profile &profile,
    double distance,
    std::string *error,
    bool check_source,
    bool check_body = true)
{
  if (!std::isfinite(distance) || distance == 0 || !finite(profile.normal) ||
      !(length(profile.normal) > 0) || (check_source && !validate_source(profile.model, error)))
  {
    fail(error, "Extrusion needs a valid profile and finite nonzero distance");
    return {};
  }
  if (profile.attached && distance < 0) {
    fail(error, "An inward cut requires solid intersection and trimming");
    return {};
  }
  const auto *source_face = face(profile.model, profile.face);
  if (!source_face) {
    fail(error, "Unknown profile face");
    return {};
  }
  Index index(profile.model);
  if (index.surfaces.at(source_face->surface)->kind != SurfaceKind::Plane) {
    fail(error, "Extrusion needs a planar profile face");
    return {};
  }
  EditResult result;
  result.model = profile.model;
  result.model.affine_source.reset();
  auto &out = result.model;
  const Vec3 sweep = profile.normal * distance + Vec3{};
  std::unordered_map<Id, Id> vertices, curves, edges, rails;
  std::vector<Coedge> all = source_face->outer;
  for (const auto &hole : source_face->holes)
    all.insert(all.end(), hole.begin(), hole.end());
  if (profile.attached && source_face->group == source_face->id) {
    fail(error, "Extrusion would remove the face group anchor");
    return {};
  }
  if (out.next_id > std::numeric_limits<Id>::max() - 4 - all.size() * 10) {
    fail(error, "Extrusion source identities exhausted");
    return {};
  }
  for (const auto &use : all) {
    const auto &e = *index.edges.at(use.edge);
    for (Id id : e.vertices) {
      if (vertices.contains(id))
        continue;
      const Vec3 a = index.vertices.at(id)->position, b = a + sweep;
      if (a == b || !finite(b)) {
        fail(error, "Extrusion exceeds source precision or range");
        return {};
      }
      vertices[id] = out.next_id++;
      out.vertices.push_back({vertices[id], b});
      const Id c = out.next_id++;
      out.curves.push_back({c, CurveKind::Line, a, sweep, {}});
      rails[id] = out.next_id++;
      out.edges.push_back({rails[id], c, {id, vertices[id]}, 0, 1});
    }
    if (!curves.contains(e.curve)) {
      const Id id = out.next_id++;
      curves[e.curve] = id;
      out.curves.push_back(detail::translated_extrusion_curve(*index.curves.at(e.curve), id, sweep));
    }
    if (!edges.contains(e.id)) {
      edges[e.id] = out.next_id++;
      out.edges.push_back({edges[e.id],
                           curves[e.curve],
                           {vertices[e.vertices[0]], vertices[e.vertices[1]]},
                           e.start,
                           e.end});
    }
    const Id support = out.next_id++;
    const Curve &boundary_curve = *index.curves.at(e.curve);
    if (boundary_curve.kind == CurveKind::Line) {
      const Vec3 a = evaluate(boundary_curve, e.start), b = evaluate(boundary_curve, e.end);
      out.surfaces.push_back({support, SurfaceKind::Plane, a, b - a, sweep, 0});
    }
    else {
      out.surfaces.push_back(
          {support, SurfaceKind::Extrusion, {}, sweep, {}, e.curve, e.start, e.end});
    }
    const int sign = source_face->orientation * (use.reversed ? -1 : 1) * (distance < 0 ? -1 : 1);
    out.faces.push_back({out.next_id++,
                         support,
                         {{e.id, false},
                          {rails[e.vertices[1]], false},
                          {edges[e.id], true},
                          {rails[e.vertices[0]], true}},
                         {},
                         sign});
    if (boundary_curve.kind == CurveKind::BSpline &&
        !detail::set_spline_extrusion_rim_parameters(out.faces.back(), e, error))
    {
      return {};
    }
    result.face_sources.push_back({out.faces.back().id, source_face->id});
  }
  Surface support = *index.surfaces.at(source_face->surface);
  support.id = out.next_id++;
  support.origin = support.origin + sweep;
  out.surfaces.push_back(support);
  Face cap = *source_face;
  cap.id = out.next_id++;
  cap.surface = support.id;
  cap.orientation *= distance < 0 ? -1 : 1;
  for (auto *loop : [&]() {
         std::vector<std::vector<Coedge> *> ls{&cap.outer};
         for (auto &h : cap.holes)
           ls.push_back(&h);
         return ls;
       }())
    for (auto &use : *loop)
      use.edge = edges.at(use.edge);
  result.selection.mode = 4;
  result.selection.active = cap.id;
  result.selection.faces.push_back(cap.id);
  for (const auto &[old, id] : vertices)
    result.selection.vertices.push_back(id);
  for (const auto &[old, id] : edges)
    result.selection.edges.push_back(id);
  out.faces.push_back(cap);
  Affine cap_placement;
  cap_placement.translation = sweep;
  result.face_sources.push_back({cap.id, source_face->id, cap_placement});
  for (auto it = out.faces.begin(); it != out.faces.end(); ++it) {
    if (it->id != profile.face)
      continue;
    if (profile.attached)
      out.faces.erase(it);
    else
      it->orientation *= distance > 0 ? -1 : 1;
    break;
  }
  if (check_body && !validate_source_body(out, cap.id, error))
    return {};
  return result;
}

static std::optional<EditResult> extrude_with_source(const Profile &profile,
                                                     double distance,
                                                     std::string *error,
                                                     bool check_source,
                                                     bool check_body = true)
{
  auto result = extrude_impl(profile, distance, error, check_source, check_body);
  if (!result || !profile.model.affine_source) {
    return result;
  }
  auto frame = recover_affine_source(profile.model);
  if (!frame) {
    return result;
  }
  const auto sweep = detail::pullback_affine_vector(frame->transforms, profile.normal * distance);
  if (!sweep) {
    return result;
  }
  // The distance sign controls face orientation. The pullback supplies the
  // complete authored displacement, which need not follow the authored normal.
  const double sign = distance < 0 ? -1.0 : 1.0;
  Profile local{std::move(frame->model), profile.face, *sweep * sign, profile.attached};
  if (auto authored = extrude_impl(local, sign, nullptr, false)) {
    detail::remember_replayed_extrusion(
        *frame, profile.model.next_id, std::move(*authored), *result);
  }
  return result;
}

std::optional<EditResult> extrude(const Profile &profile, double distance, std::string *error)
{
  return extrude_with_source(profile, distance, error, true);
}

std::optional<PreparedExtrusion> PreparedExtrusion::create(Profile profile, std::string *error)
{
  if (!validate_source(profile.model, error))
    return {};
  return PreparedExtrusion(std::move(profile));
}

std::optional<PreparedExtrusion> PreparedExtrusion::create(Profile profile,
                                                          const ValidatedModel &source,
                                                          std::string *error)
{
  if (!source.validate_append(profile.model)) {
    return create(std::move(profile), error);
  }
  PreparedExtrusion prepared(std::move(profile));
  if (prepared.profile_.model.faces.size() == source.model().faces.size()) {
    // The sweep adds only planar and extrusion supports and may remove a planar cap.
    // The retained spline faces keep their original order and verified trim bounds.
    prepared.source_spline_bounds_ = source.spline_bounds_;
  }
  return prepared;
}

std::optional<EditResult> PreparedExtrusion::evaluate(double distance, std::string *error) const
{
  auto result = extrude_with_source(profile_, distance, error, false, false);
  if (!result || !validate_extrusion_delta(profile_, result->model, error) ||
      !validate_body_topology(result->model, result->selection.active, error))
  {
    return {};
  }
  return result;
}

std::optional<PreparedExtrusion::Preview> PreparedExtrusion::execute(double distance,
                                                                    std::string *error) const
{
  auto result = evaluate(distance, error);
  if (!result) {
    return {};
  }
  auto model = std::make_shared<const Model>(std::move(result->model));
  auto validation = ValidatedModel::from_validated_extrusion(model, source_spline_bounds_);
  return Preview{std::move(model),
                 std::move(result->selection),
                 std::move(validation),
                 nullptr,
                 std::move(result->face_sources)};
}

std::optional<PreparedExtrusion::Preview> PreparedExtrusion::preview(
    double distance,
    bool analytic,
    std::string *error,
    std::shared_ptr<const SplineDisplayCache> *spline_cache)
{
  /* The immutable input was validated before the modal tool started. Validate only the generated
   * delta; untouched source geometry retains its existing validation proof. */
  auto result = extrude_impl(profile_, distance, error, false, false);
  if (!result)
    return {};
  auto model = std::make_shared<const Model>(std::move(result->model));
  if (!validate_extrusion_delta(profile_, *model, error))
    return {};
  /* Extrusion distance changes coordinates, never IDs or incidence. Its sign can change
   * orientation, so verify positive and negative sweeps separately, then reuse the matching
   * topology proof for later modal updates. */
  const uint8_t sign_bit = distance > 0 ? 1 : 2;
  if (!(validated_distance_signs_ & sign_bit)) {
    if (!validate_body_topology(*model, result->selection.active, error))
      return {};
    validated_distance_signs_ |= sign_bit;
  }
  std::optional<ValidatedModel> validation =
      ValidatedModel::from_validated_extrusion(model, source_spline_bounds_);
  const Face &cap = *face(profile_.model, profile_.face);
  std::shared_ptr<const DisplayMesh> samples;
  /* A planar cap with one border and its straight-sweep walls have no interior samples.
   * Between updates with the same direction, only the cap's samples move. */
  if (display_cache_ && display_cache_->has_analytic_normals == analytic &&
      (distance > 0) == (sampled_distance_ > 0))
  {
    auto updated = std::make_shared<DisplayMesh>(*display_cache_);
    const IdIndex<Vertex> vertices(model->vertices);
    for (const int point : cap_points_) {
      updated->positions[point] = vertices.at(updated->vertex_source[point])->position;
    }
    /* The direction of the sweep is unchanged, but the rounded cross product
     * depends on its length. Match a fresh evaluation of every new wall. */
    if (analytic) {
      const IdIndex<Face> faces(model->faces);
      const IdIndex<Surface> surfaces(model->surfaces);
      for (size_t i = 0; i < updated->face_patch.size(); ++i) {
        const Id id = updated->face_patch[i];
        if (id >= profile_.model.next_id && id != result->selection.active) {
          const Face &wall = *faces.at(id);
          const Surface &plane = *surfaces.at(wall.surface);
          const Vec3 n = cross(plane.u, plane.v);
          const Vec3 normal = (n / length(n)) * wall.orientation;
          std::ranges::fill(updated->corner_normals[i], normal);
        }
      }
    }
    samples = std::move(updated);
  }
  else {
    if (spline_cache) {
      samples = tessellate_preview(*validation, *spline_cache, error, analytic);
    }
    else if (auto display = tessellate(*validation, 64, error, analytic)) {
      samples = std::make_shared<const DisplayMesh>(std::move(*display));
    }
    if (!samples) {
      return {};
    }
    if (cap.holes.empty()) {
      const auto found = std::ranges::find(samples->face_patch, result->selection.active);
      if (found != samples->face_patch.end()) {
        const size_t index = size_t(found - samples->face_patch.begin());
        if (std::ranges::find(found + 1, samples->face_patch.end(), *found) ==
            samples->face_patch.end())
        {
          /* Curved rims have samples between native vertices. Their mapped
           * positions and wall normals must be evaluated at the new sweep. */
          const auto &points = samples->polygons[index];
          const Index input(profile_.model);
          if (std::ranges::all_of(cap.outer, [&](const Coedge &use) {
                return input.curves.at(input.edges.at(use.edge)->curve)->kind == CurveKind::Line;
              }) &&
              std::ranges::all_of(points, [&](int i) { return samples->vertex_source[i] != 0; }))
          {
            cap_points_ = points;
            sampled_distance_ = distance;
            display_cache_ = samples;
          }
        }
      }
    }
  }
  return Preview{std::move(model),
                 std::move(result->selection),
                 std::move(validation),
                 std::move(samples),
                 std::move(result->face_sources)};
}

std::optional<std::vector<Id>> extrusion_cap_wall_surfaces(const Model &model,
                                                          const Selection &selection)
{
  if (selection.mode != 4 || selection.faces.empty())
    return {};
  const std::unordered_set<Id> selected(selection.vertices.begin(), selection.vertices.end());
  const Index index(model);
  std::vector<Id> walls;
  for (const Face &f : model.faces) {
    bool any = false, all = true;
    for (const auto *loop : loops(f))
      for (const Coedge &use : *loop)
        for (Id id : index.edges.at(use.edge)->vertices) {
          any |= selected.contains(id);
          all &= selected.contains(id);
        }
    if (!any || all)
      continue;
    const Surface &support = *index.surfaces.at(f.surface);
    if (!f.holes.empty() || f.outer.size() != 4 ||
        (support.kind != SurfaceKind::Plane && support.kind != SurfaceKind::Extrusion))
      return {};
    const Edge &bottom = *index.edges.at(f.outer[0].edge);
    const Edge &top = *index.edges.at(f.outer[2].edge);
    for (Id id : bottom.vertices)
      if (selected.contains(id))
        return {};
    for (Id id : top.vertices)
      if (!selected.contains(id))
        return {};
    for (int side : {1, 3})
      if (index.curves.at(index.edges.at(f.outer[side].edge)->curve)->kind != CurveKind::Line)
        return {};
    walls.push_back(f.surface);
  }
  if (walls.empty())
    return {};
  return walls;
}

std::optional<EditResult> transform_selected(const Model &model,
                                             Selection selection,
                                             const Affine &matrix,
                                             std::string *error)
{
  const auto transform_complete = [&]() -> std::optional<EditResult> {
    auto transformed = detail::transform_complete_geometry(model, matrix, error);
    if (!transformed) {
      return {};
    }
    detail::remember_affine_source(model, *transformed, matrix);
    return EditResult{std::move(*transformed), std::move(selection)};
  };
  std::string legacy_error;
  if (!validate(model, &legacy_error)) {
    const detail::ScopedParameterCurveProofs parameter_proofs;
    if (finite(matrix.translation) && validate_source(model, error)) {
      selection = normalize_selection(model, std::move(selection));
      const bool complete = selection.vertices.size() == model.vertices.size();
      if (!complete && (matrix.columns != Affine{}.columns || matrix.translation != Vec3{})) {
        bool handled = false;
        auto deformed = detail::deform_planar_subset(model, selection, matrix, error, handled);
        if (handled) {
          return deformed;
        }
      }
      if (matrix.columns != Affine{}.columns) {
        if (complete) {
          return transform_complete();
        }
        return detail::transform_source_components(model, std::move(selection), matrix, error);
      }
      if (matrix.translation == Vec3{}) return EditResult{model, std::move(selection)};
      if (!complete && model.affine_source) {
        if (auto framed = detail::translate_affine_components(model, selection, matrix.translation)) {
          return framed;
        }
      }
      auto moved = detail::translate_source_components(
          model, std::move(selection), matrix.translation, error);
      if (moved && complete) {
        detail::remember_affine_source(model, moved->model, matrix);
      }
      return moved;
    }
    if (error && error->empty()) *error = std::move(legacy_error);
    return {};
  }
  auto direction = [&](Vec3 p) {
    return matrix.columns[0] * p.x + matrix.columns[1] * p.y + matrix.columns[2] * p.z;
  };
  auto point = [&](Vec3 p) { return direction(p) + matrix.translation; };
  const double determinant = dot(matrix.columns[0], cross(matrix.columns[1], matrix.columns[2]));
  if (!std::isfinite(determinant) || determinant == 0 || !finite(matrix.translation)) {
    fail(error, "An analytic transform needs a finite invertible matrix");
    return {};
  }
  selection = normalize_selection(model, std::move(selection));
  if (matrix.columns == Affine{}.columns && matrix.translation == Vec3{})
    return EditResult{model,std::move(selection)};
  std::unordered_set<Id> selected(selection.vertices.begin(), selection.vertices.end());
  const bool translation = matrix.columns == Affine{}.columns;
  const auto cap_walls = translation ? extrusion_cap_wall_surfaces(model, selection) :
                                       std::nullopt;
  std::unordered_set<Id> swept_surfaces;
  std::unordered_set<Id> curves, surfaces, fixed_surfaces;
  bool needs_refit = false;
  const bool complete = selected.size() == model.vertices.size();
  if (complete) {
    return transform_complete();
  }
  if (translation && model.affine_source)
    if (auto framed = detail::translate_affine_components(model,selection,matrix.translation)) return framed;
  const Index index(model);
  for (const Face &f : model.faces) {
    if (complete) {
      surfaces.insert(f.surface);
      continue;
    }
    bool any = false, all = true;
    for (const auto *loop : loops(f))
      for (const Coedge &use : *loop) {
        for (Id v : index.edges.at(use.edge)->vertices) {
          any |= selected.contains(v);
          all &= selected.contains(v);
        }
      }
    if (any && !all) {
      if (cap_walls && index.surfaces.at(f.surface)->kind == SurfaceKind::Extrusion) {
        swept_surfaces.insert(f.surface);
        continue;
      }
      needs_refit = true;
      bool straight_plane = surface(model, f.surface)->kind == SurfaceKind::Plane &&
                            f.holes.empty();
      for (const Coedge &use : f.outer)
        straight_plane &= curve(model, edge(model, use.edge)->curve)->kind == CurveKind::Line;
      if (!straight_plane) {
        fail(error, "Partial curved-surface deformation needs an analytic construction rule");
        return {};
      }
    }
    if (all)
      surfaces.insert(f.surface);
    else if (translation && !any)
      fixed_surfaces.insert(f.surface);
  }
  struct CurveSelection { bool any = false, all = true; };
  std::unordered_map<Id, CurveSelection> curve_selection;
  bool partial_edge = false;
  for (const Edge &e : model.edges) {
    const bool first = selected.contains(e.vertices[0]), second = selected.contains(e.vertices[1]);
    auto &state = curve_selection[e.curve];
    state.any |= first || second;
    state.all &= first && second;
    partial_edge |= first != second;
  }
  if (translation && !partial_edge) {
    const bool shared_curve = std::any_of(curve_selection.begin(), curve_selection.end(),
                                          [](const auto &entry) {
      return entry.second.any && !entry.second.all;
    });
    const bool shared_surface = std::any_of(surfaces.begin(), surfaces.end(), [&](const Id id) {
      return fixed_surfaces.contains(id);
    });
    if (shared_curve || shared_surface) {
      // Different Boolean pieces can use one spatial support. Copy the
      // moving uses at edit time while retaining the original fixed uses.
      return detail::translate_source_components(model, std::move(selection), matrix.translation, error);
    }
  }
  for (const Curve &c : model.curves) {
    if (complete) {
      curves.insert(c.id);
      continue;
    }
    const auto [any, all] = curve_selection[c.id];
    if (any && !all && c.kind != CurveKind::Line) {
      fail(error, "Select the complete arc or conic to transform its exact axes");
      return {};
    }
    if (all && any)
      curves.insert(c.id);
  }
  EditResult result{model, std::move(selection)};
  result.model.affine_source.reset();
  for (Vertex &v : result.model.vertices)
    if (selected.contains(v.id))
      v.position = point(v.position);
  for (Curve &c : result.model.curves) {
    if (curves.contains(c.id)) {
      c.origin = point(c.origin);
      if (c.kind == CurveKind::RationalQuadratic) {
        c.u = point(c.u);
        c.v = point(c.v);
      }
      else {
        c.u = direction(c.u);
        c.v = direction(c.v);
        c.w = direction(c.w);
      }
    }
    else if (c.kind == CurveKind::Line) {
      const Edge *use = nullptr;
      for (const Edge &e : result.model.edges)
        if (e.curve == c.id &&
            (selected.contains(e.vertices[0]) || selected.contains(e.vertices[1])))
        {
          if (use) {
            fail(error, "Shared straight support needs a coordinated endpoint edit");
            return {};
          }
          use = &e;
        }
      if (use) {
        const Vec3 a = vertex(result.model, use->vertices[0])->position,
                   b = vertex(result.model, use->vertices[1])->position;
        c.u = (b - a) / (use->end - use->start);
        c.origin = a - c.u * use->start;
      }
    }
  }
  for (Surface &s : result.model.surfaces) {
    if (swept_surfaces.contains(s.id))
      s.u = s.u + matrix.translation;
    if (surfaces.contains(s.id)) {
      s.origin = point(s.origin);
      s.u = direction(s.u);
      s.v = direction(s.v);
      s.w = direction(s.w);
      for (Vec3 &coefficient : s.blend)
        coefficient = direction(coefficient);
    }
  }
  if (determinant < 0)
    for (Face &f : result.model.faces)
      if (surfaces.contains(f.surface))
        f.orientation = -f.orientation;
  /* Affine transforms already move complete support planes exactly. Rebuilding them
   * changes identities and ordering unnecessarily, and defeats display topology reuse. */
  if ((needs_refit && !refit_linear_faces(result.model, error)) || !validate(result.model, error))
    return {};
  return result;
}

Selection normalize_selection(const Model &model, Selection selection)
{
  /* Only one domain is authoritative. The remaining IDs will be rebuilt below. */
  selection.mode = selection.mode & 4 ? 4 : selection.mode & 2 ? 2 : 1;
  if (selection.mode != 1) {
    selection.vertices.clear();
  }
  if (selection.mode != 2) {
    selection.edges.clear();
  }
  if (selection.mode != 4) {
    selection.faces.clear();
  }
  if (!selection.active && selection.vertices.empty() && selection.edges.empty() &&
      selection.faces.empty())
  {
    return selection;
  }
  const Index index(model, false);
  auto clean = [](auto &ids, const auto &valid) {
    std::erase_if(ids, [&](Id id) { return !valid.contains(id); });
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  };
  clean(selection.vertices, index.vertices);
  clean(selection.edges, index.edges);
  clean(selection.faces, index.faces);
  /* Normalization expands IDs in loop traversal order. Use one byte per ID
   * for compact sources, retaining independent domain bits even when a group
   * aliases a face. A deleted or imported sparse ID must not size the array. */
  enum Domain : uint8_t { VertexBit = 1, EdgeBit = 2, FaceBit = 4, GroupBit = 8 };
  const size_t count = model.vertices.size() + model.edges.size() + model.faces.size();
  std::vector<uint8_t> flags(model.next_id / 8 < count ? size_t(model.next_id) : 0, 0);
  std::unordered_map<Id, uint8_t> sparse;
  if (flags.size() < count &&
      selection.faces.size() + selection.edges.size() + selection.vertices.size() > count / 16)
  {
    sparse.reserve(count);
  }
  const auto mark = [&](const Id id, const Domain bit) {
    uint8_t &value = id < flags.size() ? flags[id] : sparse[id];
    const bool fresh = !(value & bit);
    value |= bit;
    return fresh;
  };
  const auto has = [&](const Id id, const Domain bit) -> bool {
    if (id < flags.size()) {
      return flags[id] & bit;
    }
    const auto found = sparse.find(id);
    return found != sparse.end() && (found->second & bit);
  };
  if (selection.mode == 4) {
    for (const Id id : selection.faces) {
      const Face &face = *index.faces.at(id);
      mark(id, FaceBit);
      mark(face.group ? face.group : face.id, GroupBit);
    }
    for (const Face &face : model.faces) {
      if (has(face.group ? face.group : face.id, GroupBit) && mark(face.id, FaceBit)) {
        selection.faces.push_back(face.id);
      }
    }
  }
  for (const Id id : selection.vertices) {
    mark(id, VertexBit);
  }
  for (const Id id : selection.edges) {
    mark(id, EdgeBit);
  }
  const auto add = [&](auto &ids, const Domain bit, const Id id) {
    if (id && mark(id, bit)) {
      ids.push_back(id);
    }
  };
  if (selection.mode == 4) {
    for (Id id : selection.faces) {
      for (const auto *loop : loops(*index.faces.at(id))) {
        for (const Coedge &use : *loop) {
          if (index.edges.contains(use.edge))
            add(selection.edges, EdgeBit, use.edge);
        }
      }
    }
  }
  if (selection.mode == 2 || selection.mode == 4) {
    for (Id id : selection.edges)
      for (Id v : index.edges.at(id)->vertices)
        add(selection.vertices, VertexBit, v);
  }
  else {
    for (const Edge &e : model.edges) {
      if (has(e.vertices[0], VertexBit) && has(e.vertices[1], VertexBit))
        add(selection.edges, EdgeBit, e.id);
    }
  }
  if (selection.mode != 4) {
    for (const Face &f : model.faces) {
      bool all = !f.outer.empty();
      for (const auto *loop : loops(f))
        for (const auto &use : *loop)
          all &= has(use.edge, EdgeBit);
      if (all)
        selection.faces.push_back(f.id);
    }
  }
  if (selection.active && !index.vertices.contains(selection.active) &&
      !index.edges.contains(selection.active) && !index.faces.contains(selection.active))
    selection.active = 0;
  return selection;
}

}  // namespace blender::solid
