/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_geometry.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "id_index.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <unordered_map>
#include <unordered_set>

namespace blender::solid {
namespace {
using Set = std::unordered_set<Id>;
using Loop = std::vector<Coedge>;

bool same_chart(const Surface &a, const Surface &b)
{
  if (a.kind != b.kind) {
    return false;
  }
  if (a.kind == SurfaceKind::BSpline) {
    const auto &x = *a.spline, &y = *b.spline;
    return x.u_degree == y.u_degree && x.v_degree == y.v_degree && x.u_count == y.u_count &&
           x.v_count == y.v_count && x.u_knots == y.u_knots && x.v_knots == y.v_knots &&
           x.weights == y.weights && x.poles == y.poles;
  }
  if (a.kind == SurfaceKind::Ruled) {
    return a.curve == b.curve && a.other_curve == b.other_curve &&
           a.reverse_first == b.reverse_first && a.reverse_second == b.reverse_second;
  }
  return a.kind == SurfaceKind::Plane && a.origin == b.origin && a.u == b.u && a.v == b.v;
}

// Neighboring patches sometimes store slightly different rounded UV values
// for the same vertex. Only adjust clamped chart endpoints. The full spatial
// correspondence is checked again by the normal solid publication path.
bool close_chart(Loop &boundary,
                 const IdIndex<Edge> &edges,
                 const IdIndex<Curve> &curves,
                 const Surface &surface)
{
  for (size_t i = 0; i < boundary.size(); ++i) {
    Coedge &a = boundary[i], &b = boundary[(i + 1) % boundary.size()];
    const Edge &x = *edges.at(a.edge), &y = *edges.at(b.edge);
    const double end = a.reversed ? x.start : x.end;
    const double start = b.reversed ? y.end : y.start;
    const Vec3 p = evaluate(*a.parameter_curve, end), q = evaluate(*b.parameter_curve, start);
    if (p == q) {
      continue;
    }
    if (!(length(p - q) <= 1e-9)) {
      return false;
    }
    const auto adjust = [&](Coedge &use, double t, Vec3 target) {
      Curve chart = *use.parameter_curve;
      if (chart.kind != CurveKind::BSpline) {
        return false;
      }
      RationalBSplineCurve s = *chart.spline;
      if (t == s.knots.front() && t == s.knots[s.degree]) {
        s.poles.front() = target;
      }
      else if (t == s.knots.back() && t == s.knots[s.poles.size()]) {
        s.poles.back() = target;
      }
      else {
        return false;
      }
      chart.spline = std::make_shared<const RationalBSplineCurve>(std::move(s));
      if (evaluate(chart, t) != target) {
        return false;
      }
      const Edge &edge = *edges.at(use.edge);
      const auto proof = check_parameter_curve(
          *curves.at(edge.curve), chart, surface, edge, use.parameter_tolerance);
      if (proof.status != ParameterCurveStatus::Verified) {
        return false;
      }
      use.parameter_curve = std::make_shared<const Curve>(std::move(chart));
      return true;
    };
    if (!adjust(b, start, p) && !adjust(a, end, q)) {
      return false;
    }
  }
  return true;
}

// Cancel opposing uses only within the same chart. Do not guess the nesting
// of multiple cycles or join across a pinched or non-manifold boundary.
bool stitch(const std::vector<Face *> &patches,
            const IdIndex<Curve> &curves,
            const IdIndex<Edge> &edges,
            const IdIndex<Surface> &surfaces,
            const std::unordered_map<Id, int> &incidence,
            Set &removed_edges,
            Set &removed_faces,
            std::unordered_map<Id, double> &ruled_ends,
            bool remap_chart = false)
{
  std::map<Id, Coedge> rim;
  Set seams;
  for (const Face *face : patches) {
    for (const Coedge &use : face->outer) {
      auto [it, added] = rim.emplace(use.edge, use);
      if (!added) {
        if (incidence.at(use.edge) != 2 || it->second.reversed == use.reversed) {
          return false;
        }
        seams.insert(use.edge);
        rim.erase(it);
      }
    }
  }
  if (seams.empty() || rim.size() < 3) {
    return false;
  }
  std::unordered_map<Id, Coedge> next;
  for (const auto &[id, use] : rim) {
    if (!next.emplace(edges.at(id)->vertices[use.reversed], use).second) {
      return false;
    }
  }
  Face *keep = patches.front();
  const bool ruled = surfaces.at(keep->surface)->kind == SurfaceKind::Ruled;
  Id first = rim.begin()->first;
  if (ruled) {
    keep = *std::min_element(patches.begin(), patches.end(), [&](auto a, auto b) {
      return surfaces.at(a->surface)->start < surfaces.at(b->surface)->start;
    });
    first = keep->outer.front().edge;
    if (!rim.contains(first)) {
      return false;
    }
  }
  const Id start = edges.at(first)->vertices[rim.at(first).reversed];
  Id point = start;
  Loop boundary;
  do {
    auto it = next.find(point);
    if (it == next.end()) {
      return false;
    }
    const Coedge use = it->second;
    next.erase(it);
    boundary.push_back(use);
    point = edges.at(use.edge)->vertices[!use.reversed];
  } while (point != start);
  const Surface &support = *surfaces.at(keep->surface);
  if (!next.empty() ||
      (support.spline && !remap_chart && !close_chart(boundary, edges, curves, support)))
  {
    return false;
  }
  if (ruled) {
    double end = surfaces.at(keep->surface)->start;
    for (const Face *face : patches) {
      end = std::max(end, surfaces.at(face->surface)->end);
    }
    ruled_ends.emplace(keep->surface, end);
  }
  keep->outer = std::move(boundary);
  for (const Face *face : patches) {
    if (face != keep) {
      removed_faces.insert(face->id);
    }
  }
  removed_edges.insert(seams.begin(), seams.end());
  return true;
}

// Recover a linear or rational quadratic span when the two pieces are its
// subdivisions. Verify all homogeneous controls by subdividing back, so an
// ordinary tangent join never gets replaced by a fitted arc.
std::optional<Curve> recover_span(const RationalBSplineCurve &x,
                                  const RationalBSplineCurve &y,
                                  double scale)
{
  const int n = x.degree;
  if (n > 2 || x.poles.size() != size_t(n + 1) || y.poles.size() != size_t(n + 1)) {
    return {};
  }
  const double lo = x.knots.front(), mid = x.knots.back(), hi = y.knots.back();
  const double t = (mid - lo) / (hi - lo);
  if (!(t > 0 && t < 1) || !std::isfinite(scale)) {
    return {};
  }
  RationalBSplineCurve out = x;
  std::fill(out.knots.begin() + n + 1, out.knots.end(), hi);
  out.poles.back() = y.poles.back();
  out.weights.back() = y.weights.back() * scale;
  for (int axis = 3; axis >= 0; --axis) {
    const auto coord = [axis](const RationalBSplineCurve &s, int i) {
      return axis == 3 ? s.weights[i] : s.weights[i] * s.poles[i][axis];
    };
    const double a = coord(x, 0), b = coord(y, n) * scale;
    const double eps = 64 * std::numeric_limits<double>::epsilon() *
                       std::max({std::abs(a), std::abs(b), std::abs(coord(x, n))});
    const auto equal = [eps](double first, double second) {
      return std::isfinite(eps) && std::abs(first - second) <= eps;
    };
    double joint = std::lerp(a, b, t);
    if (n == 2) {
      const double left = coord(x, 1), right = coord(y, 1) * scale;
      const double c = t >= .5 ? (left - (1 - t) * a) / t : (right - t * b) / (1 - t);
      if (!equal(std::lerp(a, c, t), left) || !equal(std::lerp(c, b, t), right)) {
        return {};
      }
      joint = std::lerp(left, right, t);
      if (axis == 3) {
        if (!(c > 0)) {
          return {};
        }
        out.weights[1] = c;
      }
      else {
        out.poles[1][axis] = c / out.weights[1];
      }
    }
    if (!equal(joint, coord(x, n)) || !equal(joint, coord(y, 0) * scale)) {
      return {};
    }
  }
  return bspline_curve(out);
}

// Elevate linear spans in homogeneous coordinates. Boolean trims can mix
// line segments with cubic splines on the very same straight boundary.
std::optional<Curve> elevate_linear(const RationalBSplineCurve &s, int degree)
{
  if (s.degree != 1 || degree < 2 || degree > 3 || s.poles.size() - 1 > 4095 / size_t(degree)) {
    return {};
  }
  RationalBSplineCurve out{degree, {s.knots.front()}, {}, {}};
  for (size_t i = 0; i + 1 < s.poles.size(); ++i) {
    for (int j = 0; j < degree; ++j) {
      const double t = double(j) / degree;
      const double a = (1 - t) * s.weights[i], b = t * s.weights[i + 1];
      out.poles.push_back(j == 0 ? s.poles[i] : (s.poles[i] * a + s.poles[i + 1] * b) / (a + b));
      out.weights.push_back(a + b);
      out.knots.push_back(s.knots[i + 1]);
    }
  }
  out.poles.push_back(s.poles.back());
  out.weights.push_back(s.weights.back());
  out.knots.insert(out.knots.end(), degree + 1, s.knots.back());
  return bspline_curve(out);
}

// Concatenate clamped pieces in the original parameter domain. A full
// interior knot retains both polynomial pieces without any sampled fit.
std::optional<Curve> join_curve(const Curve &a, const Curve &b, double lo, double mid, double hi)
{
  if (a.kind != CurveKind::BSpline || b.kind != CurveKind::BSpline) {
    if (a.kind == b.kind && a.origin == b.origin && a.u == b.u && a.v == b.v && a.w == b.w) {
      return a;
    }
    return {};
  }
  const auto &x = *a.spline, &y = *b.spline;
  if (x.degree != y.degree) {
    if (auto raised = elevate_linear(x, y.degree)) {
      return join_curve(*raised, b, lo, mid, hi);
    }
    if (auto raised = elevate_linear(y, x.degree)) {
      return join_curve(a, *raised, lo, mid, hi);
    }
    return {};
  }
  const int degree = x.degree;
  const auto clamped = [&](const auto &s, double l, double h) {
    return s.knots.front() == l && s.knots[degree] == l && s.knots[s.poles.size()] == h &&
           s.knots.back() == h;
  };
  if (!clamped(x, lo, mid) || !clamped(y, mid, hi) ||
      length(x.poles.back() - y.poles.front()) > 1e-12 || x.poles.size() + y.poles.size() > 4096)
  {
    return {};
  }
  const double scale = x.weights.back() / y.weights.front();
  if (auto single = recover_span(x, y, scale)) {
    return single;
  }
  RationalBSplineCurve s = x;
  s.knots.pop_back();
  s.knots.insert(s.knots.end(), y.knots.begin() + degree + 1, y.knots.end());
  for (size_t i = 1; i < y.poles.size(); ++i) {
    s.poles.push_back(y.poles[i]);
    s.weights.push_back(y.weights[i] * scale);
  }
  return bspline_curve(s);
}

struct Use {
  Loop *loop;
  size_t index;
};

// Put adjacent trims on a shared increasing domain. Reverse both the
// spatial curve and every face chart when the stored edge runs backwards.
std::optional<Curve> rebase(const Curve &source, double from, double to, double lo, double hi)
{
  if (source.kind == CurveKind::Line) {
    RationalBSplineCurve s{
        1, {lo, lo, hi, hi}, {evaluate(source, from), evaluate(source, to)}, {1, 1}};
    return bspline_curve(s);
  }
  if (source.kind != CurveKind::BSpline) {
    return {};
  }
  RationalBSplineCurve s = *source.spline;
  if (std::min(from, to) != s.knots.front() || std::max(from, to) != s.knots.back()) {
    return {};
  }
  if (from == lo && to == hi) {
    return source;
  }
  if (from > to) {
    std::reverse(s.poles.begin(), s.poles.end());
    std::reverse(s.weights.begin(), s.weights.end());
    std::reverse(s.knots.begin(), s.knots.end());
  }
  for (double &k : s.knots) {
    k = k == from ? lo : k == to ? hi : std::lerp(lo, hi, (k - from) / (to - from));
  }
  return bspline_curve(s);
}

bool join_pair(Model &model,
               Edge &a,
               Edge &b,
               const IdIndex<Curve> &curves,
               const std::vector<Use> &left,
               const std::vector<Use> &right,
               std::vector<Curve> &added)
{
  const bool flip_a = a.vertices[0] == b.vertices[0] || a.vertices[0] == b.vertices[1];
  const bool flip_b = b.vertices[1] == a.vertices[!flip_a];
  if (a.vertices[flip_a] == b.vertices[!flip_b] || a.vertices[0] == a.vertices[1] ||
      b.vertices[0] == b.vertices[1] || left.empty() || left.size() != right.size() ||
      left.size() > 2)
  {
    return false;
  }
  const Curve &x = *curves.at(a.curve), &y = *curves.at(b.curve);
  const double x0 = flip_a ? a.end : a.start, x1 = flip_a ? a.start : a.end;
  const double y0 = flip_b ? b.end : b.start, y1 = flip_b ? b.start : b.end;
  const Vec3 u = tangent(x, x1) * (x1 > x0 ? 1 : -1);
  const Vec3 v = tangent(y, y0) * (y1 > y0 ? 1 : -1);
  if (!(dot(u, v) > (1 - 1e-8) * length(u) * length(v))) {
    return false;
  }
  const bool aligned = x0 < x1 && x1 == y0 && y0 < y1;
  const double lo = aligned ? x0 : 0, mid = aligned ? x1 : std::abs(x1 - x0);
  const double hi = aligned ? y1 : mid + std::abs(y1 - y0);
  if (!(mid < hi && std::isfinite(hi))) {
    return false;
  }
  const auto combine = [&](const Curve &first, const Curve &second) -> std::optional<Curve> {
    if (aligned && first.kind == second.kind) {
      return join_curve(first, second, lo, mid, hi);
    }
    const auto l = rebase(first, x0, x1, lo, mid);
    const auto r = rebase(second, y0, y1, mid, hi);
    if (!l || !r) {
      return {};
    }
    return join_curve(*l, *r, lo, mid, hi);
  };
  std::vector<Coedge> replacements;
  for (const Use &use : left) {
    const Loop &loop = *use.loop;
    Coedge first = loop[use.index];
    first.reversed ^= flip_a;
    const Coedge &second =
        loop[(use.index + (first.reversed ? loop.size() - 1 : 1)) % loop.size()];
    if (loop.size() <= 3 || second.edge != b.id || (second.reversed != flip_b) != first.reversed ||
        bool(first.parameter_curve) != bool(second.parameter_curve))
    {
      return false;
    }
    Coedge replacement = first;
    if (first.parameter_curve) {
      auto chart = combine(*first.parameter_curve, *second.parameter_curve);
      if (!chart) {
        return false;
      }
      replacement.parameter_curve = std::make_shared<const Curve>(std::move(*chart));
      replacement.parameter_tolerance = std::min(first.parameter_tolerance,
                                                 second.parameter_tolerance);
    }
    replacements.push_back(replacement);
  }
  if (!aligned || a.curve != b.curve) {
    std::optional<Curve> joined;
    if (x.kind == CurveKind::Line && y.kind == CurveKind::Line) {
      // Keep straight carriers analytic for subsequent planar Booleans.
      Curve line = x;
      line.u = (evaluate(y, y1) - evaluate(x, x0)) / (hi - lo);
      line.origin = evaluate(x, x0) - line.u * lo;
      if (length(evaluate(line, mid) - evaluate(x, x1)) > 1e-12 ||
          length(evaluate(line, mid) - evaluate(y, y0)) > 1e-12)
      {
        return false;
      }
      joined = line;
    }
    else {
      joined = combine(x, y);
    }
    if (!joined || model.next_id == std::numeric_limits<Id>::max()) {
      return false;
    }
    a.curve = joined->id = model.next_id++;
    added.push_back(std::move(*joined));
  }
  a.vertices = {a.vertices[flip_a], b.vertices[!flip_b]};
  a.start = lo;
  a.end = hi;
  for (size_t i = 0; i < left.size(); ++i) {
    (*left[i].loop)[left[i].index] = replacements[i];
  }
  return true;
}
// Along a straight ruling a translated copy may use a different V origin
// and width. Keep U and take V from the exact axial coordinate of the edge.
std::optional<Curve> axial_map(
    const Curve &spatial, const Curve &map, const Edge &edge, Vec3 axis, double low, double width)
{
  auto v = [&](Vec3 p) { return (dot(p, axis) - low) / width; };
  auto path = rebase(spatial, edge.start, edge.end, edge.start, edge.end);
  if (!path || !map.spline || !(edge.start < edge.end)) {
    return {};
  }
  RationalBSplineCurve s = *path->spline;
  const auto &uv = *map.spline;
  const double u = uv.poles.front().x;
  const bool fixed = std::ranges::all_of(uv.poles,
                                         [&](Vec3 p) { return std::abs(u - p.x) < 1e-8; });
  if (fixed || (s.degree == uv.degree && s.poles.size() == uv.poles.size())) {
    for (size_t i = 0; i < s.poles.size(); ++i) {
      s.poles[i] = {fixed ? u : uv.poles[i].x, v(s.poles[i]), 0};
    }
    return bspline_curve(s);
  }
  // On a quadratic rim, U=t. Multiply by its rational weight polynomial
  // to put U and V on a common cubic Bernstein basis.
  if (s.degree == 2 && s.poles.size() == 3 && uv.degree == 1 && s.knots.front() == edge.start &&
      s.knots.back() == edge.end)
  {
    const double a = edge.start, b = edge.end;
    RationalBSplineCurve out{3, {a, a, a, a, b, b, b, b}, {}, {}};
    for (int i = 0; i <= 3; ++i) {
      const double x = i < 3 ? (3 - i) * s.weights[i] : 0;
      const double y = i > 0 ? i * s.weights[i - 1] : 0;
      const double left = v(s.poles[std::min(i, 2)]);
      const double right = v(s.poles[std::max(0, i - 1)]);
      out.weights.push_back((x + y) / 3);
      out.poles.push_back({(a * x + b * y) / (x + y), (left * x + right * y) / (x + y), 0});
    }
    return bspline_curve(out);
  }
  return {};
}

bool join_sweeps(const std::vector<Face *> &faces,
                 Surface &base,
                 const IdIndex<Surface> &surfaces,
                 const IdIndex<Curve> &curves,
                 const IdIndex<Edge> &edges,
                 const std::unordered_map<Id, int> &incidence,
                 Set &erased,
                 Set &discarded)
{
  if (!base.spline || base.spline->v_count != 2 || base.spline->v_degree != 1 ||
      base.spline->v_knots != std::vector<double>{0, 0, 1, 1})
  {
    return false;
  }
  RationalBSplineSurface patch = *base.spline;
  const size_t n = patch.u_count;
  const Vec3 direction = patch.poles[n] - patch.poles[0];
  if (!(length(direction) > 0)) {
    return false;
  }
  const Vec3 axis = direction / length(direction);
  double low = dot(patch.poles[0], axis), high = low;
  for (const Face *face : faces) {
    const auto &s = *surfaces.at(face->surface);
    if (!s.spline || face->orientation != faces.front()->orientation || !face->holes.empty()) {
      return false;
    }
    const auto &p = *s.spline;
    if (p.u_degree != patch.u_degree || p.v_degree != patch.v_degree ||
        p.u_knots != patch.u_knots || p.v_knots != patch.v_knots || p.weights != patch.weights)
    {
      return false;
    }
    for (size_t i = 0; i < 2 * n; ++i) {
      const Vec3 delta = p.poles[i] - patch.poles[i % n];
      if (length(cross(delta, axis)) > 1e-12 || p.weights[i] != p.weights[i % n] ||
          (i >= n && !(dot(p.poles[i] - p.poles[i - n], axis) > 0)))
      {
        return false;
      }
      low = std::min(low, dot(p.poles[i], axis));
      high = std::max(high, dot(p.poles[i], axis));
    }
  }
  for (size_t i = 0; i < 2 * n; ++i) {
    patch.poles[i] = patch.poles[i] + axis * ((i < n ? low : high) - dot(patch.poles[i], axis));
  }
  Surface support = base;
  support.spline = std::make_shared<const RationalBSplineSurface>(std::move(patch));
  Face result = *faces.front();
  auto local = faces;
  local.front() = &result;
  Set inner, removed;
  std::unordered_map<Id, double> ends;
  if (!stitch(local, curves, edges, surfaces, incidence, inner, removed, ends, true)) {
    return false;
  }
  for (Coedge &use : result.outer) {
    const Edge &e = *edges.at(use.edge);
    auto mapped = axial_map(*curves.at(e.curve), *use.parameter_curve, e, axis, low, high - low);
    if (!mapped) {
      return false;
    }
    RationalBSplineCurve chart = *mapped->spline;
    for (auto &p : chart.poles) {
      if (std::abs(p.y) < 1e-12) { p.y = 0; }
      if (std::abs(p.y - 1) < 1e-12) { p.y = 1; }
      if (std::abs(p.x) < 1e-12) {
        p.x = 0;
      }
      if (std::abs(p.x - 1) < 1e-12) {
        p.x = 1;
      }
    }
    mapped->spline = std::make_shared<const RationalBSplineCurve>(std::move(chart));
    use.parameter_curve = std::make_shared<const Curve>(std::move(*mapped));
  }
  if (!close_chart(result.outer, edges, curves, support)) {
    return false;
  }
  for (const Coedge &use : result.outer) {
    const Edge &e = *edges.at(use.edge);
    if (check_parameter_curve(
            *curves.at(e.curve), *use.parameter_curve, support, e, use.parameter_tolerance)
            .status != ParameterCurveStatus::Verified)
    {
      return false;
    }
  }
  base = std::move(support);
  *faces.front() = std::move(result);
  erased.insert(inner.begin(), inner.end());
  discarded.insert(removed.begin(), removed.end());
  return true;
}

}  // namespace

void dissolve_partitions(Model &model, Selection &selection, bool all, bool curves)
{
  const IdIndex<Surface> surfaces(model.surfaces);
  const IdIndex<Curve> source_curves(model.curves);
  const IdIndex<Edge> edges(model.edges);
  const Set selected(selection.faces.begin(), selection.faces.end());
  const Set selected_edges(selection.edges.begin(), selection.edges.end());
  std::unordered_map<Id, int> incidence, surface_uses;
  std::unordered_map<Id, Face *> neighbor;
  std::unordered_map<Id, Id> parent;
  auto root = [&](Id id) {
    while (parent.at(id) != id) {
      parent[id] = parent.at(parent.at(id));
      id = parent.at(id);
    }
    return id;
  };
  for (Face &face : model.faces) {
    parent[face.id] = face.id;
    ++surface_uses[face.surface];
    for (const auto &use : face.outer) {
      ++incidence[use.edge];
    }
    for (const auto &hole : face.holes) {
      for (const auto &use : hole) {
        ++incidence[use.edge];
      }
    }
  }
  for (Face &face : model.faces) {
    const Surface &support = *surfaces.at(face.surface);
    if (!face.group || !face.holes.empty() || (!curves && support.kind != SurfaceKind::Plane) ||
        (support.kind == SurfaceKind::Ruled && surface_uses[face.surface] != 1) ||
        (!all && selection.mode == 4 && !selected.contains(face.id)))
    {
      continue;
    }
    for (const Coedge &use : face.outer) {
      if (incidence[use.edge] != 2 ||
          (!all && selection.mode != 4 && !selected_edges.contains(use.edge)))
      {
        continue;
      }
      auto [it, fresh] = neighbor.emplace(use.edge, &face);
      if (fresh) {
        continue;
      }
      Face &other = *it->second;
      if (other.group == face.group && other.orientation == face.orientation &&
          same_chart(support, *surfaces.at(other.surface)))
      {
        parent[root(face.id)] = root(other.id);
      }
    }
  }
  std::map<Id, std::vector<Face *>> groups;
  for (Face &face : model.faces) {
    groups[root(face.id)].push_back(&face);
  }
  Set erased, discarded, points, boundary_edges;
  std::unordered_map<Id, double> ends;
  for (auto &[id, group] : groups) {
    if (group.size() > 1) {
      stitch(group, source_curves, edges, surfaces, incidence, erased, discarded, ends);
    }
  }
  for (Surface &s : model.surfaces) {
    if (ends.contains(s.id)) {
      s.end = ends.at(s.id);
    }
  }
  if (curves) {
    std::map<Id, std::vector<Face *>> sweeps;
    std::unordered_map<Id, Surface *> writable;
    for (Surface &s : model.surfaces) {
      writable.emplace(s.id, &s);
    }
    for (Face &f : model.faces) {
      if (f.group && !discarded.contains(f.id) && (all || selected.contains(f.id))) {
        sweeps[f.group].push_back(&f);
      }
    }
    for (auto &[id, faces] : sweeps) {
      if (faces.size() > 1 && surface_uses[faces.front()->surface] == 1) {
        join_sweeps(faces,
                    *writable.at(faces.front()->surface),
                    surfaces,
                    source_curves,
                    edges,
                    incidence,
                    erased,
                    discarded);
      }
    }
  }
  for (Id id : erased) {
    for (Id vertex : edges.at(id)->vertices) {
      points.insert(vertex);
    }
  }
  std::erase_if(model.faces, [&](const Face &f) { return discarded.contains(f.id); });
  std::erase_if(model.edges, [&](const Edge &e) { return erased.contains(e.id); });
  // If a former anchor was removed, keep the remaining patches selectable.
  std::unordered_map<Id, Id> anchors;
  for (const Face &face : model.faces) {
    if (face.group && discarded.contains(face.group)) {
      anchors.try_emplace(face.group, face.id);
    }
  }
  for (Face &face : model.faces) {
    if (anchors.contains(face.group)) {
      face.group = anchors.at(face.group);
    }
  }

  // Previously dissolved faces have no remaining seams. Include their
  // boundary vertices even when this pass did not merge any patches.
  for (const Face &f : model.faces) {
    const auto kind = surfaces.at(f.surface)->kind;
    if ((kind != SurfaceKind::BSpline || !curves) && kind != SurfaceKind::Plane) {
      continue;
    }
    if (all || (selection.mode == 4 && selected.contains(f.id))) {
      for (const Coedge &use : f.outer) {
        boundary_edges.insert(use.edge);
      }
    }
  }
  const Set selected_vertices(selection.vertices.begin(), selection.vertices.end());
  for (const Edge &edge : model.edges) {
    for (Id v : edge.vertices) {
      if (boundary_edges.contains(edge.id) ||
          (selection.mode != 4 && selected_vertices.contains(v)))
      {
        points.insert(v);
      }
    }
  }
  // Join disjoint pairs per pass. Never consume a junction with another
  // incident edge, including a loose wire or an edge of an unselected body.
  while (!points.empty()) {
    std::unordered_map<Id, std::vector<Edge *>> incident;
    std::unordered_map<Id, std::vector<Use>> uses;
    for (Edge &e : model.edges) {
      for (Id v : e.vertices) {
        if (points.contains(v)) {
          incident[v].push_back(&e);
        }
      }
    }
    const auto record = [&](Loop &loop) {
      for (size_t i = 0; i < loop.size(); ++i) {
        uses[loop[i].edge].push_back({&loop, i});
      }
    };
    for (Face &f : model.faces) {
      record(f.outer);
      for (auto &hole : f.holes) {
        record(hole);
      }
    }
    const IdIndex<Curve> carriers(model.curves);
    Set busy, drop;
    std::vector<Curve> added;
    for (const Vertex &v : model.vertices) {
      auto found = incident.find(v.id);
      if (found == incident.end() || found->second.size() != 2) {
        continue;
      }
      auto a = found->second[0], b = found->second[1];
      if (a == b || busy.contains(a->id) || busy.contains(b->id)) {
        continue;
      }
      if (a->vertices[0] == v.id) {
        std::swap(a, b);
      }
      if (join_pair(model, *a, *b, carriers, uses[a->id], uses[b->id], added)) {
        drop.insert(b->id);
        busy.insert(a->id);
        busy.insert(b->id);
      }
    }
    if (drop.empty()) {
      break;
    }
    erased.insert(drop.begin(), drop.end());
    model.curves.insert(model.curves.end(), added.begin(), added.end());
    std::erase_if(model.edges, [&](const Edge &edge) { return drop.contains(edge.id); });
    auto remove = [&](Loop &loop) {
      std::erase_if(loop, [&](const Coedge &use) { return drop.contains(use.edge); });
    };
    for (Face &f : model.faces) {
      remove(f.outer);
      for (auto &hole : f.holes) {
        remove(hole);
      }
    }
  }
  if (erased.empty()) {
    return;
  }
  Set carriers, supports;
  for (const Face &f : model.faces) {
    supports.insert(f.surface);
  }
  for (const Edge &edge : model.edges) {
    carriers.insert(edge.curve);
    points.erase(edge.vertices[0]);
    points.erase(edge.vertices[1]);
  }
  std::erase_if(model.vertices, [&](const Vertex &v) { return points.contains(v.id); });
  std::erase_if(model.surfaces, [&](const Surface &s) { return !supports.contains(s.id); });
  for (const Surface &s : model.surfaces) {
    carriers.insert(s.curve);
    carriers.insert(s.other_curve);
  }
  std::erase_if(model.curves, [&](const Curve &c) { return !carriers.contains(c.id); });
}
}  // namespace blender::solid
