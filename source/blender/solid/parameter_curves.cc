/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "cone_chart.hh"
#include "id_index.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>

namespace blender::solid {
namespace {
bool finite(Vec3 p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
bool flat(const Curve &c)
{
  if (c.kind == CurveKind::BSpline)
    return c.spline && std::all_of(c.spline->poles.begin(), c.spline->poles.end(),
                                  [](Vec3 p) { return p.z == 0; });
  return c.origin.z == 0 && c.u.z == 0 &&
         (c.kind == CurveKind::Line || c.v.z == 0) &&
         (c.kind != CurveKind::Cubic || c.w.z == 0);
}
constexpr double chart_padding = 1e-8;

std::optional<SurfaceDomain> periodic_trim_domain(const Face &face, const IdIndex<Edge> &edges)
{
  SurfaceDomain domain{{INFINITY, INFINITY}, {-INFINITY, -INFINITY}};
  const auto cover = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      if (!use.parameter_curve) {
        return false;
      }
      const Edge &e = *edges.at(use.edge);
      const auto bounds = bound_curve(*use.parameter_curve, e.start, e.end);
      if (!bounds) {
        return false;
      }
      for (int axis = 0; axis < 2; ++axis) {
        domain.min[axis] = std::min(domain.min[axis], bounds->min[axis]);
        domain.max[axis] = std::max(domain.max[axis], bounds->max[axis]);
      }
    }
    return true;
  };
  if (!cover(face.outer) || !std::all_of(face.holes.begin(), face.holes.end(), cover)) {
    return {};
  }
  // Leave room for the numerical enclosures of section maps at the border.
  for (int axis = 0; axis < 2; ++axis) {
    if (!std::isfinite(domain.min[axis]) || !std::isfinite(domain.max[axis]) ||
        !(domain.min[axis] < domain.max[axis]))
    {
      return {};
    }
    domain.min[axis] -= chart_padding;
    domain.max[axis] += chart_padding;
  }
  constexpr double pi = std::numbers::pi;
  if (domain.max[0] - domain.min[0] >= 2 * pi - chart_padding ||
      std::max(std::abs(domain.min[0]), std::abs(domain.max[0])) > 1000000)
  {
    return {};
  }
  return domain;
}
}  // namespace

std::optional<SurfaceDomain> spherical_trim_domain(const Face &face, const IdIndex<Edge> &edges)
{
  const auto domain = periodic_trim_domain(face, edges);
  constexpr double half_pi = std::numbers::pi / 2;
  if (domain && domain->min[1] > -half_pi + chart_padding &&
      domain->max[1] < half_pi - chart_padding)
  {
    return domain;
  }
  return {};
}

std::optional<SurfaceDomain> conical_trim_domain(const Face &face, const IdIndex<Edge> &edges)
{
  const auto domain = periodic_trim_domain(face, edges);
  if (domain && domain->max[1] < 1) {
    return domain;
  }
  return {};
}

std::optional<SurfaceDomain> detail::conical_tip_domain(const Model &model, const Face &face)
{
  const Surface *s = surface(model, face.surface);
  if (!s || s->kind != SurfaceKind::Cone || face.outer.size() != 3 || !face.holes.empty() ||
      std::any_of(face.outer.begin(), face.outer.end(), [](const Coedge &use) {
        return bool(use.parameter_curve);
      }))
  {
    return {};
  }
  const Curve *carrier = curve(model, s->curve);
  if (!carrier || carrier->kind != CurveKind::Conic) {
    return {};
  }
  const Coedge &right = face.outer[1], &left = face.outer[2];
  const Edge &a = *edge(model, right.edge), &b = *edge(model, left.edge);
  const Id tip = a.vertices[right.reversed ? 0 : 1];
  if (tip != b.vertices[left.reversed ? 1 : 0] || vertex(model, tip)->position != s->origin ||
      curve(model, a.curve)->kind != CurveKind::Line || curve(model, b.curve)->kind != CurveKind::Line)
  {
    return {};
  }
  const Edge &rim = *edge(model, face.outer.front().edge);
  const Curve &border = *curve(model, rim.curve);
  const auto frame = ConeFrame::from(*carrier, s->origin);
  const auto world = cone_rim_kind(border.kind) ? bound_curve(border, rim.start, rim.end) :
                                                std::nullopt;
  if (!frame || !world) {
    return {};
  }
  Vec3 farthest;
  for (int axis = 0; axis < 3; ++axis) {
    farthest[axis] = frame->z[axis] >= 0 ? world->max[axis] : world->min[axis];
  }
  const double v = dot(carrier->origin - farthest, frame->z);
  const double error = 4096 * std::numeric_limits<double>::epsilon() *
                       (1 + length(frame->z) * (length(farthest) + length(carrier->origin)));
  const double u0 = std::min(s->start, s->end), u1 = std::max(s->start, s->end);
  if (!(u1 > u0 && u1 - u0 < 2 * std::numbers::pi && std::isfinite(v - error) && v - error < 1)) {
    return {};
  }
  return SurfaceDomain{{u0 - chart_padding, v - error}, {u1 + chart_padding, 1}};
}

std::optional<detail::MappedConeTrim> detail::prepare_mapped_cone_trim(
    const Face &face,
    const IdIndex<Edge> &edges,
    const ConeFrame &frame,
    SurfaceDomain domain,
    std::string *error)
{
  constexpr size_t max_arcs = 131072;
  std::vector<UVArc> arcs;
  std::vector<std::vector<UVArcUse>> loops;
  std::map<Id, UVVertex> anchors;
  double correspondence = 0;
  const auto add = [&](const std::vector<Coedge> &ring) {
    if (ring.size() > max_arcs - arcs.size()) {
      return false;
    }
    auto &loop = loops.emplace_back();
    for (const Coedge &use : ring) {
      const Edge &edge = *edges.at(use.edge);
      const Curve &map = *use.parameter_curve;
      const Vec3 first = evaluate(map, edge.start), last = evaluate(map, edge.end);
      anchors.try_emplace(edge.vertices[0], UVVertex{edge.vertices[0], {first.x, first.y}});
      anchors.try_emplace(edge.vertices[1], UVVertex{edge.vertices[1], {last.x, last.y}});
      const Id id = Id(arcs.size() + 1);
      arcs.push_back({id, map, edge.start, edge.end, edge.vertices[0], edge.vertices[1]});
      loop.push_back({id, use.reversed});
      correspondence = std::max(correspondence, use.parameter_tolerance);
    }
    return true;
  };
  if (face.holes.size() > 4095 || !add(face.outer) ||
      !std::all_of(face.holes.begin(), face.holes.end(), add))
  {
    if (error) {
      *error = "Mapped cone trim exceeds its boundary budget";
    }
    return {};
  }
  std::vector<UVVertex> vertices;
  vertices.reserve(anchors.size());
  for (const auto &[id, v] : anchors) {
    vertices.push_back(v);
  }
  // For two points in the chart the chord is at least
  // 2 * min(radius) * sin(angle_difference / 2) in the cone frame.
  const double span = domain.max[0] - domain.min[0];
  const double angular_factor = span / (2 * std::sin(span / 2) * (1 - domain.max[1]));
  const double inverse = std::hypot(angular_factor * std::hypot(length(frame.x), length(frame.y)),
                                    length(frame.z));
  const double uv_scale = std::max({1., std::abs(domain.min[0]), std::abs(domain.max[0]),
                                   std::abs(domain.min[1]), std::abs(domain.max[1])});
  const double tolerance = 2 * correspondence * inverse +
                           256 * std::numeric_limits<double>::epsilon() * uv_scale;
  const auto region = prepare_uv_trim_classifier(vertices, arcs, loops, tolerance, error);
  if (!region) {
    return {};
  }
  return MappedConeTrim{domain, *region, correspondence};
}

bool validate_planar_parameter_curve(const Curve &c, const Curve &uv,
                                      const Surface &s, const Edge &e, double tolerance)
{
  if (s.kind != SurfaceKind::Plane || !std::isfinite(tolerance) || tolerance <= 0 || !flat(uv))
    return false;
  Model check;
  check.next_id = 5;
  Curve support = uv;
  support.id = 1;
  check.curves.push_back(support);
  check.vertices = {{2, evaluate(uv, e.start)}, {3, evaluate(uv, e.end)}};
  check.edges = {{4, 1, {2, 3}, e.start, e.end}};
  // No faces here: this validates the curve/domain without recursively checking pcurves.
  if (!validate_source(check))
    return false;
  auto point = [&](Vec3 p) { return s.origin + s.u * p.x + s.v * p.y; };
  auto vector = [&](Vec3 p) { return s.u * p.x + s.v * p.y; };
  auto agrees = [&](Vec3 a, Vec3 b) {
    return finite(a) && finite(b) && length(a - b) <= tolerance;
  };
  // Retain compatibility with v8's clamped linear B-spline pcurves on line edges.
  if (c.kind == CurveKind::Line && uv.kind == CurveKind::BSpline) {
    const auto &p = *uv.spline;
    const auto domain = spline_domain(p);
    return domain && p.degree == 1 && p.poles.size() == 2 && p.weights[0] == p.weights[1] &&
           p.knots.size() == 4 && p.knots[0] == p.knots[1] && p.knots[2] == p.knots[3] &&
           agrees(point(p.poles[0]), evaluate(c, domain->min)) &&
           agrees(point(p.poles[1]), evaluate(c, domain->max));
  }
  if (c.kind == CurveKind::BSpline && c.spline && uv.kind == CurveKind::Line) {
    const auto &p = *c.spline;
    const auto domain = spline_domain(p);
    const auto [low, high] = std::minmax(e.start, e.end);
    // A clamped linear spline with equal weights has the same affine
    // parameterization as its chart line. The endpoint bounds cover the span.
    return domain && domain->min <= low && high <= domain->max && p.degree == 1 &&
           p.poles.size() == 2 && p.weights[0] == p.weights[1] &&
           p.knots[0] == p.knots[1] && p.knots[2] == p.knots[3] &&
           agrees(point(evaluate(uv, domain->min)), p.poles[0]) &&
           agrees(point(evaluate(uv, domain->max)), p.poles[1]);
  }
  if (c.kind != uv.kind)
    return false;
  if (c.kind == CurveKind::BSpline) {
    if (!c.spline || !uv.spline)
      return false;
    const auto &a = *c.spline, &b = *uv.spline;
    if (a.degree != b.degree || a.knots != b.knots || a.weights != b.weights ||
        a.poles.size() != b.poles.size())
      return false;
    for (size_t i = 0; i < a.poles.size(); ++i)
      if (!agrees(point(b.poles[i]), a.poles[i]))
        return false;
    return true;
  }
  if (c.kind == CurveKind::RationalQuadratic) {
    // A positive rational Bernstein basis bounds the complete curve by its poles
    // on [0,1]. Outside this domain that convex-hull certificate does not apply.
    return std::min(e.start, e.end) >= 0 && std::max(e.start, e.end) <= 1 && c.w == uv.w &&
           agrees(point(uv.origin), c.origin) && agrees(point(uv.u), c.u) &&
           agrees(point(uv.v), c.v);
  }
  const long double t = std::max(std::abs((long double)e.start), std::abs((long double)e.end));
  long double bound = length(point(uv.origin) - c.origin);
  if (c.kind == CurveKind::Conic) {
    bound += length(vector(uv.u) - c.u) + length(vector(uv.v) - c.v);
    // The coefficient bound covers the whole ellipse. A short arc can
    // have a much smaller error because its trigonometric terms cancel.
    return (std::isfinite(bound) && bound <= tolerance) ||
           detail::planar_conic_residual_within(c, uv, s, e, tolerance);
  }
  bound += length(vector(uv.u) - c.u) * t;
  if (c.kind == CurveKind::Cubic)
    bound += length(vector(uv.v) - c.v) * t * t + length(vector(uv.w) - c.w) * t * t * t;
  return std::isfinite(bound) && bound <= tolerance;
}

std::optional<Curve> planar_parameter_curve(const Model &source, Id edge_id, Id plane_id,
                                           double tolerance, std::string *error)
{
  if (!validate_source(source,error)) return {};
  const Edge *e = edge(source,edge_id);
  const Surface *s = surface(source,plane_id);
  if (!e || !s) {
    if (error) *error = "Parameter projection needs a native edge and plane";
    return {};
  }
  return planar_parameter_curve(*curve(source,e->curve),*e,*s,tolerance,error);
}

std::optional<Curve> planar_parameter_curve(const Curve &c, const Edge &trim,
                                           const Surface &plane, double tolerance,
                                           std::string *error)
{
  auto fail = [&](const char *message) -> std::optional<Curve> {
    if (error) *error = message;
    return {};
  };
  const Edge *e = &trim;
  const Surface *s = &plane;
  if (s->kind != SurfaceKind::Plane)
    return fail("Parameter projection needs a native edge and plane");
  const double lu = length(s->u), lv = length(s->v);
  if (!(lu > 0 && lv > 0) || !std::isfinite(lu) || !std::isfinite(lv))
    return fail("Plane parameter frame is singular or outside numeric range");
  const Vec3 u = s->u / lu, v = s->v / lv, n = cross(u, v);
  const double determinant = dot(n, n);
  if (!(determinant > 64 * std::numeric_limits<double>::epsilon()))
    return fail("Plane parameter frame is too poorly conditioned for projection");
  const Vec3 dual_u = cross(v, n), dual_v = cross(n, u);
  auto direction = [&](Vec3 p) {
    return Vec3{dot(p, dual_u) / determinant / lu,
                dot(p, dual_v) / determinant / lv, 0};
  };
  auto point = [&](Vec3 p) { return direction(p - s->origin); };
  Curve uv = c;
  uv.id = 0;
  if (c.kind == CurveKind::BSpline) {
    auto p = std::make_shared<RationalBSplineCurve>(*c.spline);
    for (Vec3 &pole : p->poles) pole = point(pole);
    uv.spline = std::move(p);
  }
  else if (c.kind == CurveKind::RationalQuadratic) {
    uv.origin = point(c.origin); uv.u = point(c.u); uv.v = point(c.v);
  }
  else {
    uv.origin = point(c.origin); uv.u = direction(c.u);
    if (c.kind != CurveKind::Line) uv.v = direction(c.v);
    if (c.kind == CurveKind::Cubic) uv.w = direction(c.w);
  }
  if (!validate_planar_parameter_curve(c, uv, *s, *e, tolerance))
    return fail("Projected parameter curve exceeds its complete-interval correspondence budget");
  if (error) error->clear();
  return uv;
}
}  // namespace blender::solid
