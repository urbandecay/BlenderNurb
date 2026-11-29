/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parametric.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace blender::solid {
namespace {
bool finite(Vec3 p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
bool valid_domain(const SurfaceDomain &d)
{
  for (int i = 0; i < 2; ++i) {
    if (!std::isfinite(d.min[i]) || !std::isfinite(d.max[i]) ||
        !std::isfinite(d.max[i] - d.min[i]) || !(d.max[i] > d.min[i]))
      return false;
  }
  return true;
}
bool contains(const SurfaceDomain &d, SurfaceUV uv)
{
  for (int i = 0; i < 2; ++i)
    if (!std::isfinite(uv[i]) || uv[i] < d.min[i] || uv[i] > d.max[i])
      return false;
  return true;
}
bool valid_options(const SurfaceTraceOptions &o)
{
  return std::isfinite(o.distance_tolerance) && o.distance_tolerance > 0 &&
         std::isfinite(o.chord_tolerance) && o.chord_tolerance > 0 &&
         std::isfinite(o.max_step) && std::isfinite(o.min_step) && o.min_step > 0 &&
         o.max_step >= o.min_step && std::isfinite(o.angle_tolerance) &&
         o.angle_tolerance > 0 && o.angle_tolerance < 1 && o.max_points >= 3 &&
         o.max_points <= 1000000 && o.max_iterations > 0 && o.max_iterations <= 256;
}
std::optional<SurfaceSample> checked(SurfaceSample s)
{
  if (!finite(s.position) || !finite(s.u_derivative) || !finite(s.v_derivative))
    return {};
  return s;
}

/* Work in normalized chart coordinates. Native parameters may have very different
 * scales (angles, distances and knot ranges); Newton's columns must reflect those scales. */
using Q = std::array<double, 4>;
double inner(const Q &a, const Q &b)
{
  double value = 0;
  for (int i = 0; i < 4; ++i)
    value += a[i] * b[i];
  return value;
}
Q subtract(Q a, const Q &b)
{
  for (int i = 0; i < 4; ++i)
    a[i] -= b[i];
  return a;
}
Q offset(Q a, const Q &b, double scale)
{
  for (int i = 0; i < 4; ++i)
    a[i] += b[i] * scale;
  return a;
}
bool inside(const Q &q)
{
  return std::all_of(q.begin(), q.end(), [](double t) {
    return std::isfinite(t) && t >= 0 && t <= 1;
  });
}
Q normalize_uv(const ParametricSurface &a,
               const ParametricSurface &b,
               SurfaceUV auv,
               SurfaceUV buv)
{
  Q q;
  for (int i = 0; i < 2; ++i) {
    q[i] = (auv[i] - a.domain.min[i]) / (a.domain.max[i] - a.domain.min[i]);
    q[i + 2] = (buv[i] - b.domain.min[i]) / (b.domain.max[i] - b.domain.min[i]);
  }
  return q;
}
SurfaceUV native_uv(const SurfaceDomain &d, double u, double v)
{
  return {std::lerp(d.min[0], d.max[0], u), std::lerp(d.min[1], d.max[1], v)};
}
struct Pair {
  SurfaceIntersectionPoint point;
  std::array<Vec3, 4> jacobian;
};
std::optional<Pair> sample_pair(const ParametricSurface &a,
                                const ParametricSurface &b,
                                const Q &q)
{
  if (!inside(q))
    return {};
  const SurfaceUV auv = native_uv(a.domain, q[0], q[1]);
  const SurfaceUV buv = native_uv(b.domain, q[2], q[3]);
  const auto av = a.evaluate(auv), bv = b.evaluate(buv);
  if (!av || !bv || !checked(*av) || !checked(*bv))
    return {};
  Pair p;
  // Keep one support point, not an average which lies on neither support.
  p.point = {auv, buv, av->position, length(av->position - bv->position)};
  p.jacobian = {av->u_derivative * (a.domain.max[0] - a.domain.min[0]),
                av->v_derivative * (a.domain.max[1] - a.domain.min[1]),
                bv->u_derivative * -(b.domain.max[0] - b.domain.min[0]),
                bv->v_derivative * -(b.domain.max[1] - b.domain.min[1])};
  if (!std::isfinite(p.point.residual) ||
      !std::all_of(p.jacobian.begin(), p.jacobian.end(), finite))
    return {};
  return p;
}
std::optional<Q> direction(const Pair &p, const SurfaceTraceOptions &o)
{
  std::array<Vec3, 4> j = p.jacobian;
  double scale = 0;
  for (Vec3 v : j)
    scale = std::max(scale, length(v));
  if (!(scale > 0) || !std::isfinite(scale))
    return {};
  for (Vec3 &v : j)
    v = v / scale;
  constexpr double rank_limit = 64 * std::numeric_limits<double>::epsilon();
  for (int i : {0, 2}) {
    const double a = length(j[i]), b = length(j[i + 1]);
    if (std::min(a, b) <= rank_limit * std::max(a, b))
      return {};
  }
  const Vec3 an = cross(j[0], j[1]), bn = cross(j[2], j[3]);
  const double al = length(an), bl = length(bn);
  if (!(al > 0 && bl > 0) || length(cross(an / al, bn / bl)) <= o.angle_tolerance)
    return {};
  Q t;
  for (int skip = 0; skip < 4; ++skip) {
    std::array<Vec3, 3> columns;
    int k = 0;
    for (int i = 0; i < 4; ++i)
      if (i != skip)
        columns[k++] = j[i];
    t[skip] = (skip % 2 ? -1 : 1) * dot(columns[0], cross(columns[1], columns[2]));
  }
  const double size = std::sqrt(inner(t, t));
  if (!(size > 0) || !std::isfinite(size))
    return {};
  for (double &v : t)
    v /= size;
  return t;
}

/* Small pivoted linear solve; row equilibration prevents a world-space residual row
 * overwhelming the dimensionless chart constraint (or vice versa). */
std::optional<Q> linear_solve(std::array<std::array<double, 5>, 4> m)
{
  for (auto &row : m) {
    double scale = 0;
    for (int j = 0; j < 4; ++j)
      scale = std::max(scale, std::abs(row[j]));
    if (!(scale > 0) || !std::isfinite(scale))
      return {};
    for (double &v : row)
      v /= scale;
  }
  for (int col = 0; col < 4; ++col) {
    int pivot = col;
    for (int row = col + 1; row < 4; ++row)
      if (std::abs(m[row][col]) > std::abs(m[pivot][col]))
        pivot = row;
    if (std::abs(m[pivot][col]) <= 64 * std::numeric_limits<double>::epsilon())
      return {};
    std::swap(m[col], m[pivot]);
    for (int row = col + 1; row < 4; ++row) {
      const double factor = m[row][col] / m[col][col];
      for (int j = col; j < 5; ++j)
        m[row][j] -= factor * m[col][j];
    }
  }
  Q x{};
  for (int i = 3; i >= 0; --i) {
    double rhs = m[i][4];
    for (int j = i + 1; j < 4; ++j)
      rhs -= m[i][j] * x[j];
    x[i] = rhs / m[i][i];
    if (!std::isfinite(x[i]))
      return {};
  }
  return x;
}

struct Corrected {
  SurfaceSolveStatus status = SurfaceSolveStatus::NoConvergence;
  Q q{};
  Pair pair{};
};
Corrected correct(const ParametricSurface &a,
                  const ParametricSurface &b,
                  Q q,
                  const Q &anchor,
                  const Q &constraint,
                  const SurfaceTraceOptions &o)
{
  for (int iteration = 0; iteration < o.max_iterations; ++iteration) {
    const auto p = sample_pair(a, b, q);
    if (!p)
      return {SurfaceSolveStatus::NoConvergence};
    const double r4 = inner(subtract(q, anchor), constraint);
    if (p->point.residual <= o.distance_tolerance && std::abs(r4) <= 1e-12) {
      if (!direction(*p, o))
        return {SurfaceSolveStatus::Singular};
      return {SurfaceSolveStatus::Converged, q, *p};
    }
    const auto av = a.evaluate(p->point.first), bv = b.evaluate(p->point.second);
    if (!av || !bv)
      return {SurfaceSolveStatus::NoConvergence};
    const Vec3 r = av->position - bv->position;
    std::array<std::array<double, 5>, 4> matrix{};
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 4; ++col)
        matrix[row][col] = p->jacobian[col][row];
      matrix[row][4] = -r[row];
    }
    for (int col = 0; col < 4; ++col)
      matrix[3][col] = constraint[col];
    matrix[3][4] = -r4;
    const auto delta = linear_solve(matrix);
    if (!delta)
      return {SurfaceSolveStatus::Singular};
    // Residuals in both spaces must improve together, using their requested accuracies.
    const double score = std::max(p->point.residual / o.distance_tolerance,
                                  std::abs(r4) / 1e-12);
    bool accepted = false;
    for (double damping = 1; damping >= 1.0 / 65536; damping *= .5) {
      Q next = offset(q, *delta, damping);
      for (double &t : next) {
        if (t >= -1e-14 && t <= 1 + 1e-14)
          t = std::clamp(t, 0., 1.);
      }
      const auto np = sample_pair(a, b, next);
      if (!np)
        continue;
      const double next_score = std::max(np->point.residual / o.distance_tolerance,
                                        std::abs(inner(subtract(next, anchor), constraint)) /
                                            1e-12);
      if (next_score < score) {
        q = next;
        accepted = true;
        break;
      }
    }
    if (!accepted)
      return {SurfaceSolveStatus::NoConvergence};
  }
  return {SurfaceSolveStatus::NoConvergence};
}
bool valid_request(const ParametricSurface &a,
                   const ParametricSurface &b,
                   SurfaceUV auv,
                   SurfaceUV buv,
                   const SurfaceTraceOptions &o)
{
  return valid_domain(a.domain) && valid_domain(b.domain) && a.evaluate && b.evaluate &&
         contains(a.domain, auv) && contains(b.domain, buv) && valid_options(o);
}
Corrected seed(const ParametricSurface &a,
               const ParametricSurface &b,
               SurfaceUV auv,
               SurfaceUV buv,
               const SurfaceTraceOptions &o)
{
  const Q q = normalize_uv(a, b, auv, buv);
  const auto p = sample_pair(a, b, q);
  if (!p)
    return {SurfaceSolveStatus::InvalidInput};
  const auto t = direction(*p, o);
  if (!t)
    return {SurfaceSolveStatus::Singular};
  return correct(a, b, q, q, *t, o);
}
SurfaceTraceEnd end_status(SurfaceSolveStatus s)
{
  switch (s) {
    case SurfaceSolveStatus::InvalidInput: return SurfaceTraceEnd::InvalidInput;
    case SurfaceSolveStatus::Singular: return SurfaceTraceEnd::Singular;
    case SurfaceSolveStatus::Limit: return SurfaceTraceEnd::Limit;
    default: return SurfaceTraceEnd::NoConvergence;
  }
}
struct Branch {
  SurfaceTraceEnd end = SurfaceTraceEnd::NoConvergence;
  std::vector<SurfaceIntersectionPoint> points;
  double deviation = 0;
};
Branch trace_direction(const ParametricSurface &a,
                       const ParametricSurface &b,
                       const Corrected &start,
                       int sign,
                       size_t limit,
                       const SurfaceTraceOptions &o)
{
  Branch branch;
  Corrected current = start;
  Q previous = *direction(start.pair, o);
  for (double &v : previous)
    v *= sign;
  const Q initial_direction = previous;
  double requested_step = o.max_step;
  double traveled = 0;
  while (branch.points.size() < limit) {
    auto t = direction(current.pair, o);
    if (!t) {
      branch.end = SurfaceTraceEnd::Singular;
      return branch;
    }
    if (inner(*t, previous) < 0)
      for (double &v : *t)
        v = -v;
    const double speed = length(current.pair.jacobian[0] * (*t)[0] +
                                current.pair.jacobian[1] * (*t)[1]);
    if (!(speed > 0) || !std::isfinite(speed)) {
      branch.end = SurfaceTraceEnd::Singular;
      return branch;
    }
    double h = requested_step / speed;
    bool accepted = false;
    for (int attempt = 0; attempt < 48; ++attempt, h *= .5) {
      double step = h;
      int boundary_axis = -1;
      for (int i = 0; i < 4; ++i) {
        if ((*t)[i] == 0)
          continue;
        const double distance = (((*t)[i] > 0 ? 1 : 0) - current.q[i]) / (*t)[i];
        if (distance <= step) {
          step = distance;
          boundary_axis = i;
        }
      }
      if (boundary_axis >= 0 && step * speed <= o.distance_tolerance) {
        Q boundary = current.q, boundary_constraint{};
        boundary[boundary_axis] = (*t)[boundary_axis] > 0 ? 1 : 0;
        boundary_constraint[boundary_axis] = 1;
        const auto endpoint = correct(a, b, boundary, boundary, boundary_constraint, o);
        if (endpoint.status != SurfaceSolveStatus::Converged) {
          branch.end = end_status(endpoint.status);
          return branch;
        }
        if (endpoint.q != current.q)
          branch.points.push_back(endpoint.pair.point);
        branch.end = SurfaceTraceEnd::Boundary;
        return branch;
      }
      if (step * speed < o.min_step && boundary_axis < 0)
        break;
      Q predicted = offset(current.q, *t, step), constraint = *t;
      if (boundary_axis >= 0) {
        predicted[boundary_axis] = (*t)[boundary_axis] > 0 ? 1 : 0;
        constraint = {};
        constraint[boundary_axis] = 1;
      }
      Corrected next = correct(a, b, predicted, predicted, constraint, o);
      if (next.status != SurfaceSolveStatus::Converged)
        continue;
      const double length_step = length(next.pair.point.position - current.pair.point.position);
      if (!(length_step > o.distance_tolerance) || length_step > o.max_step * 1.5)
        continue;
      Q middle;
      for (int i = 0; i < 4; ++i)
        middle[i] = (current.q[i] + next.q[i]) * .5;
      const auto mid = correct(a, b, middle, middle, *t, o);
      if (mid.status != SurfaceSolveStatus::Converged)
        continue;
      const double deviation = length(mid.pair.point.position -
                                      (current.pair.point.position * .5 +
                                       next.pair.point.position * .5));
      if (!std::isfinite(deviation) || deviation > o.chord_tolerance)
        continue;
      branch.deviation = std::max(branch.deviation, deviation);
      traveled += length_step;
      // Require UV agreement as well as world agreement: distinct parameter occurrences
      // at a seam or a self-intersection must not be silently welded into a closed curve.
      const Q gap = subtract(next.q, start.q);
      const double physical_gap = length(next.pair.point.position - start.pair.point.position);
      if (branch.points.size() > 7 && traveled > 4 * length_step &&
          physical_gap < length_step && std::sqrt(inner(gap, gap)) < 2 * step &&
          inner(*t, initial_direction) > .5)
      {
        // Closure is a separate segment and needs its own corrected midpoint check.
        Q closing_middle;
        for (int i = 0; i < 4; ++i)
          closing_middle[i] = (current.q[i] + start.q[i]) * .5;
        const auto closing = correct(a, b, closing_middle, closing_middle, *t, o);
        if (closing.status == SurfaceSolveStatus::Converged) {
          const double closing_error = length(closing.pair.point.position -
                                               (current.pair.point.position * .5 +
                                                start.pair.point.position * .5));
          if (closing_error <= o.chord_tolerance &&
              length(current.pair.point.position - start.pair.point.position) <=
                  1.5 * o.max_step)
          {
            branch.deviation = std::max(branch.deviation, closing_error);
            branch.points.push_back(start.pair.point);
            branch.end = SurfaceTraceEnd::Closed;
            return branch;
          }
        }
      }
      branch.points.push_back(next.pair.point);
      if (boundary_axis >= 0) {
        branch.end = SurfaceTraceEnd::Boundary;
        return branch;
      }
      current = next;
      previous = *t;
      requested_step = std::min(o.max_step, step * speed * 1.5);
      accepted = true;
      break;
    }
    if (!accepted) {
      branch.end = SurfaceTraceEnd::NoConvergence;
      return branch;
    }
  }
  branch.end = SurfaceTraceEnd::Limit;
  return branch;
}
}  // namespace

SurfaceSample evaluate_sphere_chart(const Surface &surface, SurfaceUV uv)
{
  const double cos_u = std::cos(uv[0]), sin_u = std::sin(uv[0]);
  const double cos_v = std::cos(uv[1]), sin_v = std::sin(uv[1]);
  const Vec3 radial = surface.u * cos_u + surface.v * sin_u;
  return {surface.origin + radial * cos_v + surface.w * sin_v,
          (surface.v * cos_u - surface.u * sin_u) * cos_v,
          surface.w * cos_v - radial * sin_v};
}

std::optional<ParametricSurface> parametric_surface(const Model &source,
                                                   Id id,
                                                   SurfaceDomain domain,
                                                   std::string *error)
{
  auto fail = [&](const char *message) -> std::optional<ParametricSurface> {
    if (error)
      *error = message;
    return {};
  };
  if (!valid_domain(domain))
    return fail("Parametric surface needs a finite nonempty chart");
  if (!validate_source(source, error))
    return {};
  const Surface *found = surface(source, id);
  if (!found)
    return fail("Parametric surface ID does not exist");
  const Surface s = *found;
  if (s.kind == SurfaceKind::BSpline) {
    const auto knots = spline_domain(*s.spline, error);
    if (!knots || domain.min[0] < (*knots)[0].min || domain.max[0] > (*knots)[0].max ||
        domain.min[1] < (*knots)[1].min || domain.max[1] > (*knots)[1].max)
      return fail("Spline chart lies outside the active knot domain");
  }
  // Retain only the support and its dependent curves, not an entire body snapshot.
  std::optional<Curve> first, last;
  if (s.kind == SurfaceKind::Extrusion || s.kind == SurfaceKind::Cone ||
      s.kind == SurfaceKind::Ruled)
    first = *curve(source, s.curve);
  if (s.kind == SurfaceKind::Ruled)
    last = *curve(source, s.other_curve);
  ParametricSurface result{domain, [s, first, last, domain](SurfaceUV uv)
                                      -> std::optional<SurfaceSample> {
    if (!contains(domain, uv))
      return {};
    const double u = uv[0], v = uv[1];
    SurfaceSample p;
    switch (s.kind) {
      case SurfaceKind::Plane:
        p = {s.origin + s.u * u + s.v * v, s.u, s.v};
        break;
      case SurfaceKind::Extrusion: {
        const double t = std::lerp(s.start, s.end, u);
        p = {evaluate(*first, t) + s.u * v, tangent(*first, t) * (s.end - s.start), s.u};
        break;
      }
      case SurfaceKind::Cylinder:
        p = {s.origin + s.u * std::cos(u) + s.v * std::sin(u) + s.w * v,
             s.v * std::cos(u) - s.u * std::sin(u), s.w};
        break;
      case SurfaceKind::Sphere:
        p = evaluate_sphere_chart(s, uv);
        break;
      case SurfaceKind::Cone:
        p = {evaluate_cone(s, *first, u, v), tangent(*first, u) * (1 - v),
             s.origin - evaluate(*first, u)};
        break;
      case SurfaceKind::Blend:
        p = {evaluate_blend(s, u, v), blend_theta_tangent(s, u, v),
             blend_v_direction(s, v) * (std::cos(u) - s.blend_cot * std::sin(u))};
        break;
      case SurfaceKind::Ruled: {
        const double a = s.reverse_first ? 1 - u : u, b = s.reverse_second ? 1 - u : u;
        p = {evaluate_ruled(s, *first, *last, u, v),
             tangent(*first, a) * ((s.reverse_first ? -1 : 1) * (1 - v)) +
                 tangent(*last, b) * ((s.reverse_second ? -1 : 1) * v),
             evaluate(*last, b) - evaluate(*first, a)};
        break;
      }
      case SurfaceKind::BSpline:
        return evaluate_spline(*s.spline, u, v);
    }
    return checked(p);
  }};
  Model supports;
  supports.next_id = source.next_id;
  supports.surfaces.push_back(s);
  if (first) supports.curves.push_back(*first);
  if (last) supports.curves.push_back(*last);
  result.bounds = [supports = std::move(supports), id, domain](SurfaceDomain sub)
      -> std::optional<SurfaceBounds> {
    if (!valid_domain(sub) || !contains(domain, sub.min) || !contains(domain, sub.max))
      return {};
    return bound_surface(supports, id, sub);
  };
  if (error)
    error->clear();
  return result;
}

std::optional<ParametricSurface> parametric_surface(const RationalBSplineSurface &source,
                                                   std::string *error)
{
  const auto d = spline_domain(source, error);
  if (!d)
    return {};
  auto owned = std::make_shared<const RationalBSplineSurface>(source);
  if (error)
    error->clear();
  return ParametricSurface{{{(*d)[0].min, (*d)[1].min}, {(*d)[0].max, (*d)[1].max}},
                           [owned](SurfaceUV uv) {
                             return evaluate_spline(*owned, uv[0], uv[1]);
                           },
                           [owned](SurfaceDomain d) {
                             return bound_surface(*owned, d);
                           }};
}

SurfaceInversion invert_surface_point(const ParametricSurface &s,
                                      Vec3 target,
                                      SurfaceUV uv,
                                      SurfaceTraceOptions o)
{
  if (!valid_domain(s.domain) || !s.evaluate || !contains(s.domain, uv) ||
      !valid_options(o) || !finite(target))
    return {};
  const double width = s.domain.max[0] - s.domain.min[0];
  const double height = s.domain.max[1] - s.domain.min[1];
  SurfaceUV q{(uv[0] - s.domain.min[0]) / width, (uv[1] - s.domain.min[1]) / height};
  double residual = 0;
  for (int iteration = 0; iteration < o.max_iterations; ++iteration) {
    uv = native_uv(s.domain, q[0], q[1]);
    const auto p = s.evaluate(uv);
    if (!p || !checked(*p))
      return {SurfaceSolveStatus::NoConvergence, uv, residual};
    const Vec3 r = p->position - target;
    residual = length(r);
    const Vec3 du = p->u_derivative * width, dv = p->v_derivative * height;
    const double lu = length(du), lv = length(dv);
    if (!(lu > 0 && lv > 0) || !std::isfinite(lu) || !std::isfinite(lv))
      return {SurfaceSolveStatus::Singular, uv, residual};
    if (std::min(lu, lv) <= 64 * std::numeric_limits<double>::epsilon() * std::max(lu, lv))
      return {SurfaceSolveStatus::Singular, uv, residual};
    // Two-column QR avoids squaring the condition number through normal equations.
    const Vec3 e0 = du / lu;
    const double along = dot(dv, e0);
    const Vec3 orthogonal = dv - e0 * along;
    const double l1 = length(orthogonal);
    if (!(l1 > o.angle_tolerance * lv))
      return {SurfaceSolveStatus::Singular, uv, residual};
    if (residual <= o.distance_tolerance)
      return {SurfaceSolveStatus::Converged, uv, residual};
    const double step_v = -dot(r, orthogonal / l1) / l1;
    const double step_u = (-dot(r, e0) - along * step_v) / lu;
    if (!std::isfinite(step_u) || !std::isfinite(step_v))
      return {SurfaceSolveStatus::NoConvergence, uv, residual};
    bool accepted = false;
    for (double damping = 1; damping >= 1.0 / 65536; damping *= .5) {
      SurfaceUV next{q[0] + damping * step_u, q[1] + damping * step_v};
      for (double &t : next)
        if (t >= -1e-14 && t <= 1 + 1e-14)
          t = std::clamp(t, 0., 1.);
      if (next[0] < 0 || next[0] > 1 || next[1] < 0 || next[1] > 1)
        continue;
      const auto np = s.evaluate(native_uv(s.domain, next[0], next[1]));
      if (np && checked(*np) && length(np->position - target) < residual) {
        q = next;
        accepted = true;
        break;
      }
    }
    if (!accepted)
      return {SurfaceSolveStatus::NoConvergence, uv, residual};
  }
  // Evaluate the accepted final iterate even when the iteration budget was just exhausted.
  uv = native_uv(s.domain, q[0], q[1]);
  const auto last = s.evaluate(uv);
  if (last && checked(*last))
    residual = length(last->position - target);
  return {SurfaceSolveStatus::NoConvergence, uv, residual};
}

SurfaceCorrection correct_surface_intersection(const ParametricSurface &a,
                                                const ParametricSurface &b,
                                                SurfaceUV auv,
                                                SurfaceUV buv,
                                                SurfaceTraceOptions o)
{
  if (!valid_request(a, b, auv, buv, o))
    return {};
  const auto r = seed(a, b, auv, buv, o);
  return {r.status, r.status == SurfaceSolveStatus::Converged ?
                        std::optional(r.pair.point) : std::nullopt};
}

SurfaceIntersectionTrace trace_surface_intersection(const ParametricSurface &a,
                                                     const ParametricSurface &b,
                                                     SurfaceUV auv,
                                                     SurfaceUV buv,
                                                     SurfaceTraceOptions o)
{
  SurfaceIntersectionTrace result;
  if (!valid_request(a, b, auv, buv, o))
    return result;
  const auto start = seed(a, b, auv, buv, o);
  if (start.status != SurfaceSolveStatus::Converged) {
    result.end = end_status(start.status);
    return result;
  }
  auto forward = trace_direction(a, b, start, 1, o.max_points - 1, o);
  result.max_midpoint_deviation = forward.deviation;
  if (forward.end == SurfaceTraceEnd::Closed) {
    result.points.push_back(start.pair.point);
    result.points.insert(result.points.end(), forward.points.begin(), forward.points.end());
    result.end = forward.end;
  }
  else if (forward.end != SurfaceTraceEnd::Boundary) {
    result.points.push_back(start.pair.point);
    result.points.insert(result.points.end(), forward.points.begin(), forward.points.end());
    result.end = forward.end;
  }
  else {
    const size_t remaining = o.max_points - 1 - forward.points.size();
    auto backward = trace_direction(a, b, start, -1, remaining, o);
    result.max_midpoint_deviation = std::max(result.max_midpoint_deviation, backward.deviation);
    result.points.assign(backward.points.rbegin(), backward.points.rend());
    result.points.push_back(start.pair.point);
    result.points.insert(result.points.end(), forward.points.begin(), forward.points.end());
    // A regular connected branch cannot be closed in just one direction and bounded
    // in the other. Preserve the samples but do not report contradictory completion.
    result.end = backward.end == SurfaceTraceEnd::Closed ?
                     SurfaceTraceEnd::NoConvergence : backward.end;
  }
  for (const auto &p : result.points)
    result.max_residual = std::max(result.max_residual, p.residual);
  return result;
}
}  // namespace blender::solid
