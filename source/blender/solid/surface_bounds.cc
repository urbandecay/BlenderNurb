/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parametric.hh"

#include "SOL_parameter_curves.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <unordered_map>

namespace blender::solid {
namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
struct Interval {
  double lo = 0, hi = 0;
  Interval() = default;
  Interval(double v) : lo(v), hi(v) {}
  Interval(double a, double b) : lo(a), hi(b) {}
};
Interval outward(double lo, double hi)
{
  return {std::nextafter(lo, -inf), std::nextafter(hi, inf)};
}
Interval operator+(Interval a, Interval b)
{
  return outward(a.lo + b.lo, a.hi + b.hi);
}
Interval operator-(Interval a, Interval b)
{
  return outward(a.lo - b.hi, a.hi - b.lo);
}
Interval operator*(Interval a, Interval b)
{
  const std::array<double, 4> values{a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi};
  if (std::any_of(values.begin(), values.end(), [](double v) { return std::isnan(v); }))
    return {-inf, inf};
  return outward(*std::min_element(values.begin(), values.end()),
                 *std::max_element(values.begin(), values.end()));
}
Interval divide(Interval a, Interval b)
{
  if (b.lo <= 0 && b.hi >= 0)
    return {-inf, inf};
  return a * outward(1 / b.hi, 1 / b.lo);
}
Interval trig(Interval a, bool cosine)
{
  constexpr double pi = std::numbers::pi;
  // For large arguments, libm argument reduction is not an interval proof. Retain
  // the full range rather than accidentally excluding a true extremum.
  if (!std::isfinite(a.lo) || !std::isfinite(a.hi) ||
      a.hi - a.lo >= 2 * pi || std::max(std::abs(a.lo), std::abs(a.hi)) > 1000000)
    return {-1, 1};
  const double shift = cosine ? 0 : pi / 2;
  const auto f = [cosine](double t) { return cosine ? std::cos(t) : std::sin(t); };
  double lo = std::min(f(a.lo), f(a.hi)), hi = std::max(f(a.lo), f(a.hi));
  // Expand the critical-point range to accommodate rounded pi and endpoint reduction.
  const double eps = 16 * std::numeric_limits<double>::epsilon() *
                     std::max({1., std::abs(a.lo), std::abs(a.hi)});
  const long long begin = (long long)std::ceil((a.lo - shift - eps) / pi);
  const long long end = (long long)std::floor((a.hi - shift + eps) / pi);
  for (long long k = begin; k <= end; ++k) {
    if (k % 2 == 0) hi = 1;
    else lo = -1;
  }
  // libm is not required to be correctly rounded. Use a wider enclosure than one ULP.
  return {std::max(-1., lo - 16 * std::numeric_limits<double>::epsilon()),
          std::min(1., hi + 16 * std::numeric_limits<double>::epsilon())};
}
using Point = std::array<Interval, 3>;
Point point(Vec3 p) { return {p.x, p.y, p.z}; }
Point operator+(Point a, Point b)
{
  for (int i = 0; i < 3; ++i) a[i] = a[i] + b[i];
  return a;
}
Point operator*(Point a, Interval t)
{
  for (auto &v : a) v = v * t;
  return a;
}

using HomogeneousInterval = std::array<Interval, 4>;

// For each admissible blend weight the expression is increasing in the two
// inputs. Its extreme values over the weight interval are at its endpoints.
Interval spline_mix(Interval a, Interval b, Interval weight)
{
  if (a.lo == a.hi && a.lo == b.lo && b.lo == b.hi) {
    return a;
  }
  auto interpolate = [&](double t) {
    return a * (Interval(1) - Interval(t)) + b * Interval(t);
  };
  const auto low = interpolate(weight.lo);
  const auto high = interpolate(weight.hi);
  if (!(low.lo <= low.hi && high.lo <= high.hi)) {
    return {-inf, inf};
  }
  return {std::min(low.lo, high.lo), std::max(low.hi, high.hi)};
}

bool restrict_spline_span(std::span<HomogeneousInterval> values,
                          const std::vector<double> &knots,
                          size_t span,
                          int degree,
                          Interval parameter)
{
  for (int r = 1; r <= degree; ++r) {
    for (int j = degree; j >= r; --j) {
      const size_t i = span - degree + j;
      const auto width = Interval(knots[i + degree - r + 1]) - Interval(knots[i]);
      if (!(width.lo > 0) || !std::isfinite(width.hi)) {
        return false;
      }
      auto weight = divide(parameter - Interval(knots[i]), width);
      // Every de Boor weight on its active span is in [0,1].
      weight.lo = std::max(0., weight.lo);
      weight.hi = std::min(1., weight.hi);
      if (!(weight.lo <= weight.hi)) {
        return false;
      }
      for (int axis = 0; axis < 4; ++axis) {
        values[j][axis] = spline_mix(values[j - 1][axis], values[j][axis], weight);
      }
    }
  }
  return true;
}

std::array<size_t, 2> covered_spans(const std::vector<double> &knots,
                                    size_t count,
                                    int degree,
                                    double low,
                                    double high)
{
  const auto first = knots.begin() + degree;
  const auto end = knots.begin() + count + 1;
  // Use the right span at the lower cut and the left span at the upper cut.
  // Internal knots are continuous, so either incident span encloses their value.
  return {size_t(std::upper_bound(first, end, low) - knots.begin() - 1),
          size_t(std::lower_bound(first, end, high) - knots.begin() - 1)};
}

std::optional<Point> restricted_surface_span(const RationalBSplineSurface &s,
                                             size_t u_span,
                                             size_t v_span,
                                             Interval u,
                                             Interval v,
                                             std::span<HomogeneousInterval> row,
                                             std::span<HomogeneousInterval> rows)
{
  const size_t first = (v_span - s.v_degree) * s.u_count + u_span - s.u_degree;
  double minimum = inf, maximum = 0;
  for (size_t j = 0; j < rows.size(); ++j) {
    for (size_t i = 0; i < row.size(); ++i) {
      const double weight = s.weights[first + j * s.u_count + i];
      minimum = std::min(minimum, weight);
      maximum = std::max(maximum, weight);
    }
  }
  for (size_t j = 0; j < rows.size(); ++j) {
    for (size_t i = 0; i < row.size(); ++i) {
      const size_t index = first + j * s.u_count + i;
      const double w = s.weights[index];
      const Interval weight = w == maximum ? Interval(1) : divide(Interval(w), Interval(maximum));
      for (int axis = 0; axis < 3; ++axis) {
        row[i][axis] = w == maximum ? Interval(s.poles[index][axis]) :
                                    Interval(s.poles[index][axis]) * weight;
      }
      row[i][3] = weight;
    }
    if (!restrict_spline_span(row, s.u_knots, u_span, s.u_degree, u)) {
      return {};
    }
    rows[j] = row.back();
  }
  if (!restrict_spline_span(rows, s.v_knots, v_span, s.v_degree, v)) {
    return {};
  }
  const auto &p = rows.back();
  Point result{p[0], p[1], p[2]};
  if (minimum != maximum) {
    // The denominator is also a convex combination of positive scaled weights.
    const Interval weight{std::max(p[3].lo, divide(Interval(minimum), Interval(maximum)).lo),
                          std::min(p[3].hi, 1.)};
    if (!(weight.lo > 0 && weight.lo <= weight.hi)) {
      return {};
    }
    for (auto &coordinate : result) {
      coordinate = divide(coordinate, weight);
    }
  }
  return result;
}

Point curve_bounds(const Curve &c, Interval t)
{
  if (c.kind == CurveKind::BSpline) {
    if (!c.spline) return {{{-inf, inf}, {-inf, inf}, {-inf, inf}}};
    const auto &s = *c.spline;
    if (s.degree < 1 || s.degree > 32 || s.poles.size() <= size_t(s.degree) ||
        s.weights.size() != s.poles.size() ||
        s.knots.size() != s.poles.size()+size_t(s.degree)+1 ||
        t.lo < s.knots[size_t(s.degree)] || t.hi > s.knots[s.poles.size()])
      return {{{-inf, inf}, {-inf, inf}, {-inf, inf}}};
    Point p{{{inf, -inf}, {inf, -inf}, {inf, -inf}}};
    const size_t first_span = std::min(s.poles.size()-1,size_t(
        std::upper_bound(s.knots.begin(),s.knots.end(),t.lo)-s.knots.begin()-1));
    const size_t last_span = std::min(s.poles.size()-1,size_t(
        std::upper_bound(s.knots.begin(),s.knots.end(),t.hi)-s.knots.begin()-1));
    for (size_t span = first_span; span <= last_span; ++span) {
      if (s.knots[span] == s.knots[span+1] || t.lo > s.knots[span+1] ||
          t.hi < s.knots[span]) continue;
      const Interval parameter{std::max(t.lo,s.knots[span]),std::min(t.hi,s.knots[span+1])};
      std::vector<HomogeneousInterval> values(size_t(s.degree)+1);
      double scale = 0;
      for (int j = 0; j <= s.degree; ++j)
        scale = std::max(scale,s.weights[span-size_t(s.degree)+size_t(j)]);
      double min_weight = inf, max_weight = 0;
      for (int j = 0; j <= s.degree; ++j) {
        const size_t index = span-size_t(s.degree)+size_t(j);
        const double w = s.weights[index];
        if (!(w > 0) || !std::isfinite(w))
          return {{{-inf,inf},{-inf,inf},{-inf,inf}}};
        const Interval weight = w == scale ? Interval(1) : divide(Interval(w), Interval(scale));
        min_weight = std::min(min_weight,weight.lo);
        max_weight = std::max(max_weight,weight.hi);
        for (int axis = 0; axis < 3; ++axis)
          values[size_t(j)][axis] = w == scale ? Interval(s.poles[index][axis]) :
                                               Interval(s.poles[index][axis]) * weight;
        values[size_t(j)][3] = weight;
      }
      if (!restrict_spline_span(values, s.knots, span, s.degree, parameter)) {
        return {{{-inf,inf},{-inf,inf},{-inf,inf}}};
      }
      // Positive rational B-spline basis bounds the denominator independently.
      Interval denominator = values.back()[3];
      denominator.lo = std::max(denominator.lo,min_weight);
      denominator.hi = std::min(denominator.hi,max_weight);
      if (denominator.lo > denominator.hi)
        return {{{-inf,inf},{-inf,inf},{-inf,inf}}};
      for (int axis = 0; axis < 3; ++axis) {
        Interval coordinate = min_weight == 1.0 && max_weight == 1.0 ?
                                  values.back()[axis] : divide(values.back()[axis], denominator);
        // Positive rational basis functions also enclose this span in the
        // active poles' convex hull. Intersect both conservative enclosures:
        // this retains tight constant coordinates despite rational dependence.
        double low = inf, high = -inf;
        for (int j = 0; j <= s.degree; ++j) {
          const double pole = s.poles[span-size_t(s.degree)+size_t(j)][axis];
          low = std::min(low,pole); high = std::max(high,pole);
        }
        const Interval hull = outward(low,high);
        coordinate.lo = std::max(coordinate.lo,hull.lo);
        coordinate.hi = std::min(coordinate.hi,hull.hi);
        if (coordinate.lo > coordinate.hi)
          return {{{-inf,inf},{-inf,inf},{-inf,inf}}};
        p[axis].lo = std::min(p[axis].lo,coordinate.lo);
        p[axis].hi = std::max(p[axis].hi,coordinate.hi);
      }
    }
    return p;
  }
  if (c.kind == CurveKind::Line) return point(c.origin) + point(c.u) * t;
  if (c.kind == CurveKind::Conic)
    return point(c.origin) + point(c.u) * trig(t, true) + point(c.v) * trig(t, false);
  if (c.kind == CurveKind::Cubic)
    return point(c.origin) + (point(c.u) + (point(c.v) + point(c.w) * t) * t) * t;
  {
    const Interval one_minus = Interval(1) - t;
    const Interval a = one_minus * one_minus * Interval(c.w.x);
    const Interval b = Interval(2) * t * one_minus * Interval(c.w.y);
    const Interval d = t * t * Interval(c.w.z);
    Interval denominator = a + b + d;
    if (t.lo >= 0 && t.hi <= 1) {
      denominator.lo = std::max(denominator.lo,std::min({c.w.x,c.w.y,c.w.z}));
      denominator.hi = std::min(denominator.hi,std::max({c.w.x,c.w.y,c.w.z}));
    }
    Point result;
    for (int i = 0; i < 3; ++i)
      result[i] = divide(Interval(c.origin[i]) * a + Interval(c.u[i]) * b +
                         Interval(c.v[i]) * d, denominator);
    return result;
  }
}
bool valid(SurfaceDomain d)
{
  for (int i = 0; i < 2; ++i)
    if (!std::isfinite(d.min[i]) || !std::isfinite(d.max[i]) ||
        !std::isfinite(d.max[i] - d.min[i]) || d.min[i] >= d.max[i]) return false;
  return true;
}
bool subset(SurfaceDomain inner, SurfaceDomain outer)
{
  if (!valid(inner) || !valid(outer)) return false;
  for (int i = 0; i < 2; ++i)
    if (inner.min[i] < outer.min[i] || inner.max[i] > outer.max[i]) return false;
  return true;
}
std::optional<SurfaceBounds> box(const Point &p)
{
  SurfaceBounds b;
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(p[i].lo) || !std::isfinite(p[i].hi) || p[i].lo > p[i].hi) return {};
    b.min[i] = p[i].lo; b.max[i] = p[i].hi;
  }
  return b;
}
bool finite_box(const SurfaceBounds &b)
{
  for (int i = 0; i < 3; ++i)
    if (!std::isfinite(b.min[i]) || !std::isfinite(b.max[i]) || b.min[i] > b.max[i]) return false;
  return true;
}
bool disjoint(const SurfaceBounds &a, const SurfaceBounds &b, double tolerance)
{
  for (int i = 0; i < 3; ++i) {
    // Outward rounding also applies to the caller's contact tolerance.
    if (a.min[i] > std::nextafter(b.max[i] + tolerance, inf) ||
        b.min[i] > std::nextafter(a.max[i] + tolerance, inf)) return true;
  }
  return false;
}
}  // namespace

struct detail::ScopedSplineCurveBounds::Cache {
  struct Key {
    const RationalBSplineCurve *spline;
    double start, end;

    bool operator==(const Key &other) const = default;
  };

  struct Hash {
    size_t operator()(const Key &key) const
    {
      size_t hash = std::hash<const RationalBSplineCurve *>{}(key.spline);
      for (const double parameter : {key.start, key.end}) {
        hash ^= std::hash<double>{}(parameter) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
      }
      return hash;
    }
  };

  struct Entry {
    std::weak_ptr<const RationalBSplineCurve> spline;
    std::optional<SurfaceBounds> bounds;
  };

  std::unordered_map<Key, Entry, Hash> entries;
};

thread_local detail::ScopedSplineCurveBounds::Cache *detail::ScopedSplineCurveBounds::current_ =
    nullptr;

detail::ScopedSplineCurveBounds::ScopedSplineCurveBounds()
{
  if (!current_) {
    owned_ = std::make_unique<Cache>();
    current_ = owned_.get();
  }
}

detail::ScopedSplineCurveBounds::~ScopedSplineCurveBounds()
{
  if (owned_) {
    current_ = nullptr;
  }
}

std::optional<SurfaceBounds> bound_curve(const Curve &c, double start, double end)
{
  if (!std::isfinite(start) || !std::isfinite(end) ||
      c.kind < CurveKind::Line || c.kind > CurveKind::BSpline)
    return {};
  const auto [low, high] = std::minmax(start, end);
  auto *cache = detail::ScopedSplineCurveBounds::current_;
  if (!cache || c.kind != CurveKind::BSpline || !c.spline) {
    return box(curve_bounds(c, {low, high}));
  }

  const detail::ScopedSplineCurveBounds::Cache::Key key{c.spline.get(), low, high};
  const auto found = cache->entries.find(key);
  // Reject entries whose original curve was destroyed, even if a new curve
  // uses the same address. The cache does not keep temporary control nets alive.
  if (found != cache->entries.end() && !found->second.spline.expired()) {
    return found->second.bounds;
  }
  auto result = box(curve_bounds(c, {low, high}));
  constexpr size_t max_entries = 32768;
  if (found != cache->entries.end() || cache->entries.size() < max_entries) {
    cache->entries.insert_or_assign(key, detail::ScopedSplineCurveBounds::Cache::Entry{c.spline, result});
  }
  return result;
}

std::optional<SurfaceBounds> bound_surface(const Model &m, Id id, SurfaceDomain d)
{
  if (!valid(d) || !validate_source(m)) return {};
  const Surface *sp = surface(m, id);
  if (!sp) return {};
  const auto &s = *sp;
  const Curve *a = curve(m, s.curve), *b = curve(m, s.other_curve);
  Interval u{d.min[0], d.max[0]}, v{d.min[1], d.max[1]};
  Point result;
  switch (s.kind) {
    case SurfaceKind::Plane:
      result = point(s.origin) + point(s.u) * u + point(s.v) * v; break;
    case SurfaceKind::Cylinder:
      result = point(s.origin) + point(s.u) * trig(u, true) +
               point(s.v) * trig(u, false) + point(s.w) * v; break;
    case SurfaceKind::Sphere:
      result = point(s.origin) + (point(s.u) * trig(u, true) +
               point(s.v) * trig(u, false)) * trig(v, true) + point(s.w) * trig(v, false); break;
    case SurfaceKind::Extrusion:
      if (!a) return {};
      result = curve_bounds(*a, Interval(s.start) + (Interval(s.end) - Interval(s.start)) * u) +
               point(s.u) * v; break;
    case SurfaceKind::Cone: {
      if (!a) return {};
      const Point base = curve_bounds(*a, u);
      // Use the same axial factor only once so a tip's bounds do not
      // extend far past its own rim and apex on a translated cone.
      for (int axis = 0; axis < 3; ++axis) {
        const Interval apex(s.origin[axis]);
        result[axis] = apex + (base[axis] - apex) * (Interval(1) - v);
      }
      break;
    }
    case SurfaceKind::Ruled:
      if (!a || !b) return {};
      result = curve_bounds(*a, s.reverse_first ? Interval(1) - u : u) * (Interval(1) - v) +
               curve_bounds(*b, s.reverse_second ? Interval(1) - u : u) * v; break;
    case SurfaceKind::Blend: {
      const Point polynomial = point(s.blend[0]) + (point(s.blend[1]) +
          (point(s.blend[2]) + point(s.blend[3]) * v) * v) * v;
      result = point(s.origin) + point(s.u) * trig(u, true) + point(s.v) * trig(u, false) +
               polynomial * (trig(u, true) - Interval(s.blend_cot) * trig(u, false)); break;
    }
    case SurfaceKind::BSpline:
      return bound_surface(*s.spline, d);
    default: return {};
  }
  return box(result);
}

std::optional<SurfaceBounds> bound_surface(const RationalBSplineSurface &s, SurfaceDomain d)
{
  const auto domain = spline_domain(s);
  if (!domain || !subset(d, {{(*domain)[0].min, (*domain)[1].min},
                             {(*domain)[0].max, (*domain)[1].max}})) return {};
  const auto [u_first, u_last] = covered_spans(s.u_knots, s.u_count, s.u_degree, d.min[0], d.max[0]);
  const auto [v_first, v_last] = covered_spans(s.v_knots, s.v_count, s.v_degree, d.min[1], d.max[1]);
  SurfaceBounds hull{{inf, inf, inf}, {-inf, -inf, -inf}};
  // The active poles enclose the surface independently of interval arithmetic.
  for (size_t v = v_first - s.v_degree; v <= v_last; ++v) {
    for (size_t u = u_first - s.u_degree; u <= u_last; ++u) {
      const Vec3 p = s.poles[v * s.u_count + u];
      for (int i = 0; i < 3; ++i) {
        hull.min[i] = std::min(hull.min[i], std::nextafter(p[i], -inf));
        hull.max[i] = std::max(hull.max[i], std::nextafter(p[i], inf));
      }
    }
  }
  if (!finite_box(hull)) return {};

  // Never require finer bounds for correctness. Keep the conservative hull
  // when the degree, span count or numerical conditioning makes refinement costly.
  constexpr size_t max_blends = 4096;
  if (s.u_degree > 32 || s.v_degree > 32) {
    return hull;
  }
  const size_t u = s.u_degree, v = s.v_degree;
  const size_t blends = (v + 1) * u * (u + 1) / 2 + v * (v + 1) / 2;
  const size_t u_spans = u_last - u_first + 1, v_spans = v_last - v_first + 1;
  if (u_spans > max_blends / blends / v_spans) {
    return hull;
  }
  std::vector<HomogeneousInterval> row(u + 1), rows(v + 1);
  SurfaceBounds result{{inf, inf, inf}, {-inf, -inf, -inf}};
  for (size_t j = v_first; j <= v_last; ++j) {
    if (s.v_knots[j] == s.v_knots[j + 1]) {
      continue;
    }
    for (size_t i = u_first; i <= u_last; ++i) {
      if (s.u_knots[i] == s.u_knots[i + 1]) {
        continue;
      }
      const Interval u_interval{std::max(d.min[0], s.u_knots[i]),
                                std::min(d.max[0], s.u_knots[i + 1])};
      const Interval v_interval{std::max(d.min[1], s.v_knots[j]),
                                std::min(d.max[1], s.v_knots[j + 1])};
      const auto enclosed = restricted_surface_span(s, i, j, u_interval, v_interval, row, rows);
      if (!enclosed) {
        return hull;
      }
      for (int axis = 0; axis < 3; ++axis) {
        const auto &coordinate = (*enclosed)[axis];
        if (!(coordinate.lo <= coordinate.hi)) {
          return hull;
        }
        result.min[axis] = std::min(result.min[axis], coordinate.lo);
        result.max[axis] = std::max(result.max[axis], coordinate.hi);
      }
    }
  }
  for (int axis = 0; axis < 3; ++axis) {
    result.min[axis] = std::max(result.min[axis], hull.min[axis]);
    result.max[axis] = std::min(result.max[axis], hull.max[axis]);
  }
  return finite_box(result) ? result : hull;
}

namespace {
SurfaceCandidates visit_surface_candidates(const ParametricSurface &a,
                                           const ParametricSurface &b,
                                           double resolution,
                                           double tolerance,
                                           size_t max_visits,
                                           bool collect_candidates)
{
  SurfaceCandidates result;
  if (!valid(a.domain) || !valid(b.domain) || !a.bounds || !b.bounds ||
      !std::isfinite(resolution) || resolution <= 0 || resolution > 1 ||
      !std::isfinite(tolerance) || tolerance < 0 || max_visits == 0 || max_visits > 1000000)
    return result;
  std::vector<SurfaceCandidate> pending{{a.domain, b.domain}};
  result.status = SurfaceCandidateStatus::Complete;
  while (!pending.empty()) {
    if (result.visited == max_visits) {
      result.status = SurfaceCandidateStatus::Limit;
      return result;
    }
    const SurfaceCandidate current = pending.back(); pending.pop_back();
    ++result.visited;
    const auto ab = a.bounds(current.first), bb = b.bounds(current.second);
    if (!ab || !bb || !finite_box(*ab) || !finite_box(*bb)) {
      result.status = SurfaceCandidateStatus::Unresolved;
      return result;
    }
    if (disjoint(*ab, *bb, tolerance)) continue;
    int axis = -1; double widest = resolution;
    for (int i = 0; i < 4; ++i) {
      const auto &d = i < 2 ? current.first : current.second;
      const auto &original = i < 2 ? a.domain : b.domain;
      const int k = i % 2;
      const double width = (d.max[k] - d.min[k]) / (original.max[k] - original.min[k]);
      if (width > widest) { widest = width; axis = i; }
    }
    if (axis < 0) {
      if (!collect_candidates) {
        result.status = SurfaceCandidateStatus::Unresolved;
        return result;
      }
      result.pairs.push_back(current);
      continue;
    }
    auto left = current, right = current;
    auto &ld = axis < 2 ? left.first : left.second;
    auto &rd = axis < 2 ? right.first : right.second;
    const int k = axis % 2;
    const double mid = ld.min[k] * .5 + ld.max[k] * .5;
    if (!(mid > ld.min[k] && mid < ld.max[k])) {
      result.status = SurfaceCandidateStatus::Unresolved;
      return result;
    }
    ld.max[k] = rd.min[k] = mid;
    pending.push_back(right); pending.push_back(left);
  }
  return result;
}
}  // namespace

SurfaceCandidates surface_candidates(const ParametricSurface &a, const ParametricSurface &b,
                                      double resolution, double tolerance, size_t max_visits)
{
  return visit_surface_candidates(a, b, resolution, tolerance, max_visits, true);
}

SurfaceSeparation prove_surface_separation(const ParametricSurface &a,
                                          const ParametricSurface &b,
                                          double resolution,
                                          double tolerance,
                                          size_t max_visits)
{
  const auto result = visit_surface_candidates(a, b, resolution, tolerance, max_visits, false);
  return {result.status, result.visited};
}
}  // namespace blender::solid
