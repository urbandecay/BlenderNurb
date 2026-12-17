/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_geometry.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "cone_chart.hh"
#include "conic_containment.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "planar_projection.hh"
#include "straight_trim_crossing.hh"
#include "spline_sampling.hh"

#include "BLI_delaunay_2d.hh"
#include "BLI_map.hh"
#include "BLI_task.h"
#include "BLI_task.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <limits>
#include <numbers>
#include <numeric>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace blender::solid {

enum class DisplayEarOrder { Sequential, Spaced, ShortestAngular };

/* Bridge inner loops only in display topology, then clip ears using existing
 * boundary sample indices. Analytic source curves and faces remain unchanged. */
static std::optional<std::vector<std::array<int, 3>>> triangulate_display_loops(
    std::vector<std::vector<int>> rings,
    const std::vector<Vec3> &positions,
    const Vec3 normal,
    DisplayEarOrder order = DisplayEarOrder::Sequential,
    bool exact_chart = false)
{
  if (rings.empty()) return {};
  double scale = 1;
  for (const auto &ring : rings)
    for (int i : ring) scale = std::max(scale, length(positions[i]));
  const double eps = exact_chart ? 0 : 256 * std::numeric_limits<double>::epsilon() * scale;
  auto side = [&](Vec3 a, Vec3 b, Vec3 p) { return dot(cross(b-a,p-a),normal); };
  const auto side_sign = [&](Vec3 a, Vec3 b, Vec3 p, double band) {
    if (exact_chart) {
      return detail::exact::product_sum_sign({{a.x, b.y}, {-a.x, p.y}, {b.x, p.y},
                                              {-b.x, a.y}, {p.x, a.y}, {-p.x, b.y}})
          .value_or(0);
    }
    const double value = side(a, b, p);
    return int(value > band) - int(value < -band);
  };
  auto area_sign = [&](const std::vector<int> &ring) {
    if (exact_chart) {
      detail::exact::Expansion total;
      for (size_t i = 0; i < ring.size(); ++i) {
        const Vec3 a = positions[ring[i]], b = positions[ring[(i + 1) % ring.size()]];
        const auto term = detail::exact::product_sum({{a.x, b.y}, {-a.y, b.x}});
        if (!term || !detail::exact::accumulate_scaled(total, *term, 1)) {
          return 0;
        }
      }
      return total.empty() ? 0 : int(total.back() > 0) - int(total.back() < 0);
    }
    double result = 0; const Vec3 origin = positions[ring.front()];
    for (size_t i=0; i<ring.size(); ++i)
      result += side(origin,positions[ring[i]],positions[ring[(i+1)%ring.size()]]);
    return int(result > 0) - int(result < 0);
  };
  const int outer_sign = area_sign(rings[0]);
  if (exact_chart && !outer_sign) return {};
  if (outer_sign < 0) std::reverse(rings[0].begin(),rings[0].end());
  for (size_t i=1; i<rings.size(); ++i)
    if (area_sign(rings[i]) > 0) std::reverse(rings[i].begin(),rings[i].end());
  const Vec3 x = (positions[rings[0][1]]-positions[rings[0][0]]) /
                 length(positions[rings[0][1]]-positions[rings[0][0]]);
  const Vec3 y = cross(normal,x);
  auto inside = [&](Vec3 p) {
    bool value = false;
    for (const auto &ring : rings)
      for (size_t i=0; i<ring.size(); ++i) {
        const Vec3 a=positions[ring[i]]-p, b=positions[ring[(i+1)%ring.size()]]-p;
        const double ay=dot(a,y), by=dot(b,y);
        if ((ay>0)!=(by>0) && 0 < dot(a,x)+(dot(b,x)-dot(a,x))*(-ay)/(by-ay)) value=!value;
      }
    return value;
  };
  auto intersects = [&](int ai,int bi,int ci,int di) {
    if (ai==ci || ai==di || bi==ci || bi==di) return false;
    const Vec3 a=positions[ai],b=positions[bi],c=positions[ci],d=positions[di];
    const double ab=length(b-a), cd=length(d-c);
    const int ac = side_sign(a, b, c, eps * ab), ad = side_sign(a, b, d, eps * ab);
    const int ca = side_sign(c, d, a, eps * cd), cb = side_sign(c, d, b, eps * cd);
    if (ac * ad < 0 && ca * cb < 0) return true;
    for (const Vec3 p : {c,d}) {
      const double t=dot(p-a,b-a)/dot(b-a,b-a);
      if (0 < t && t < 1 && (exact_chart ? side_sign(a, b, p, 0) == 0 :
                                         length(p - a - (b - a) * t) <= eps))
      {
        return true;
      }
    }
    return false;
  };
  const auto cuts_ring = [&](int a, int b, const std::vector<int> &ring) {
    for (size_t i = 0; i < ring.size(); ++i) {
      if (intersects(a, b, ring[i], ring[(i + 1) % ring.size()])) {
        return true;
      }
    }
    return false;
  };
  std::vector<int> polygon=rings[0];
  for (size_t hi=1; hi<rings.size(); ++hi) {
    const auto &hole=rings[hi];
    size_t outer_index=0,hole_index=0; double best=std::numeric_limits<double>::infinity();
    for (size_t h=0; h<hole.size(); ++h)
      for (size_t o=0; o<polygon.size(); ++o) {
        const int a=hole[h],b=polygon[o]; const double size=length(positions[b]-positions[a]);
        if (size>=best || size<=eps || !inside((positions[a]+positions[b])*.5)) continue;
        const bool blocked = std::any_of(rings.begin(), rings.end(),
                                         [&](const auto &ring) { return cuts_ring(a, b, ring); }) ||
                             cuts_ring(a, b, polygon);
        if (!blocked) { best=size;outer_index=o;hole_index=h; }
      }
    if (!std::isfinite(best)) return {};
    std::vector<int> joined(polygon.begin(),polygon.begin()+outer_index+1);
    for (size_t i=0;i<=hole.size();++i) joined.push_back(hole[(hole_index+i)%hole.size()]);
    joined.push_back(polygon[outer_index]);
    joined.insert(joined.end(),polygon.begin()+outer_index+1,polygon.end());
    polygon=std::move(joined);
  }
  std::vector<std::array<int,3>> triangles;
  triangles.reserve(polygon.size());
  /* Ears of long sampled trims normally cover just a few neighbors. Bound consecutive
   * runs in the original chart, preserving the clipping order and the exact tests at the
   * leaves. A bridge can repeat the same vertex, so track its remaining multiplicity. */
  struct ChartRange {
    Vec3 low, high;
    size_t begin, end;
    int left = -1, right = -1;
  };
  std::vector<ChartRange> ranges;
  std::vector<int> original;
  std::vector<int> remaining;
  const bool indexed = order == DisplayEarOrder::Spaced && !exact_chart &&
                       normal == Vec3{0, 0, 1} && polygon.size() >= 64 &&
                       positions.size() <= 4 * polygon.size() &&
                       std::isfinite(scale) && scale < 1e100;
  if (indexed) {
    original = polygon;
    remaining.resize(positions.size());
    ranges.reserve(polygon.size() / 2);
    const auto build = [&](auto &self, size_t begin, size_t end) -> int {
      const int node = int(ranges.size());
      const Vec3 first = positions[original[begin]];
      ChartRange box{first, first, begin, end};
      ranges.push_back(box);
      if (end - begin <= 12) {
        for (size_t i = begin; i < end; ++i) {
          const int index = original[i];
          ++remaining[index];
          for (int axis = 0; axis < 2; ++axis) {
            box.low[axis] = std::min(box.low[axis], positions[index][axis]);
            box.high[axis] = std::max(box.high[axis], positions[index][axis]);
          }
        }
      }
      else {
        const size_t middle = (begin + end) / 2;
        box.left = self(self, begin, middle);
        box.right = self(self, middle, end);
        for (int axis = 0; axis < 2; ++axis) {
          box.low[axis] = std::min(ranges[box.left].low[axis], ranges[box.right].low[axis]);
          box.high[axis] = std::max(ranges[box.left].high[axis], ranges[box.right].high[axis]);
        }
      }
      ranges[node] = box;
      return node;
    };
    build(build, 0, original.size());
  }
  size_t first_candidate = 0;
  while (polygon.size()>3) {
    if (order == DisplayEarOrder::ShortestAngular) {
      // A wide angular diagonal needs many splits on a cylinder. Start
      // with a narrow candidate to keep the same boundary and curvature
      // resolution with fewer interior triangles.
      double smallest = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < polygon.size(); ++i) {
        const Vec3 a = positions[polygon[(i + polygon.size() - 1) % polygon.size()]];
        const Vec3 b = positions[polygon[i]];
        const Vec3 c = positions[polygon[(i + 1) % polygon.size()]];
        const double width = std::max({a.x, b.x, c.x}) - std::min({a.x, b.x, c.x});
        if (width < smallest &&
            side_sign(a, b, c, eps * std::max(length(b - a), length(c - b))) > 0)
        {
          smallest = width;
          first_candidate = i;
        }
      }
    }
    bool clipped=false;
    for (size_t offset = 0; offset < polygon.size(); ++offset) {
      const size_t i = (first_candidate + offset) % polygon.size();
      const int ai=polygon[(i+polygon.size()-1)%polygon.size()],bi=polygon[i],ci=polygon[(i+1)%polygon.size()];
      const Vec3 a=positions[ai],b=positions[bi],c=positions[ci];
      const double ab = length(b - a), bc = length(c - b);
      if (side_sign(a, b, c, eps * std::max(ab, bc)) <= 0) continue;
      const double eab = eps * ab, ebc = eps * bc, eca = eps * length(a - c);
      const auto occupies = [&](int index) {
        if (index == ai || index == bi || index == ci) return false;
        const Vec3 p = positions[index];
        return side_sign(a, b, p, eab) >= 0 && side_sign(b, c, p, ebc) >= 0 &&
               side_sign(c, a, p, eca) >= 0 &&
               !(length(p - a) <= eps || length(p - b) <= eps || length(p - c) <= eps);
      };
      const auto occupied = [&](auto &self, const ChartRange &box) -> bool {
        /* For +Z charts the same rounded cross product is monotone along each axis.
         * Reject only if even its maximizing corner is strictly outside the band. */
        const auto outside = [&](Vec3 u, Vec3 v, double band) {
          const Vec3 corner{v.y > u.y ? box.low.x : box.high.x,
                            v.x > u.x ? box.high.y : box.low.y, 0};
          return side_sign(u, v, corner, band) < 0;
        };
        if (outside(a, b, eab) || outside(b, c, ebc) || outside(c, a, eca)) return false;
        if (box.left >= 0) {
          return self(self, ranges[box.left]) || self(self, ranges[box.right]);
        }
        for (size_t i = box.begin; i < box.end; ++i) {
          if (remaining[original[i]] && occupies(original[i])) return true;
        }
        return false;
      };
      if (indexed ? occupied(occupied, ranges.front()) :
                    std::any_of(polygon.begin(), polygon.end(), occupies))
      {
        continue;
      }
      if (indexed) --remaining[bi];
      triangles.push_back({ai,bi,ci});
      polygon.erase(polygon.begin() + i);
      if (order != DisplayEarOrder::Sequential) {
        // Spread ears along the outline to avoid a fan of long, thin triangles.
        first_candidate = (i + 1) % polygon.size();
      }
      clipped = true;
      break;
    }
    if (!clipped) return {};
  }
  if (polygon.size()==3) triangles.push_back({polygon[0],polygon[1],polygon[2]});
  return triangles;
}

using DisplayPaths = std::unordered_map<Id, std::vector<int>>;
using EdgeParameters = std::unordered_map<Id, std::vector<double>>;

struct SplineDisplayRectangle {
  // Bottom, right, top, left, each running in increasing chart coordinates.
  std::array<const Coedge *, 4> sides{};
  std::array<bool, 4> reversed{};
};

// Boolean cuts can leave many thin trims on the same quarter-cylinder.
// Count angular samples over the trimmed interval of each patch.
// Only reduce sampling for a single circular quadratic span with parallel rulings.
struct TrimRange {
  std::shared_ptr<const Curve> chart;
  double start, end, low, high;
};
using TrimRanges = std::unordered_map<Id, TrimRange>;

static int trimmed_round_segments(const Face &face,
                                  const RationalBSplineSurface &s,
                                  const IdIndex<Edge> &edges,
                                  const double angle_step,
                                  const int fallback,
                                  const TrimRanges *previous,
                                  TrimRanges *cache)
{
  if (s.u_degree != 2 || s.u_count != 3 || s.v_degree != 1 || s.v_count != 2 ||
      s.u_knots.front() != s.u_knots[2] || s.u_knots.back() != s.u_knots[3] ||
      s.v_knots.front() != s.v_knots[1] || s.v_knots.back() != s.v_knots[2] ||
      !face.holes.empty() || s.weights[0] != 1 || s.weights[2] != 1 ||
      std::abs(s.weights[1] - std::sqrt(.5)) > 1e-10)
  {
    return fallback;
  }
  const Vec3 rail = s.poles[3] - s.poles[0];
  const double size = length(rail);
  if (!(size > 0)) {
    return fallback;
  }
  const Vec3 axis = rail / size;
  const auto radial = [&](Vec3 v) { return v - axis * dot(axis, v); };
  const Vec3 a = radial(s.poles[1] - s.poles[0]);
  const Vec3 b = radial(s.poles[2] - s.poles[1]);
  const double radius = length(a);
  if (!(radius > 0) || std::abs(length(b) - radius) > 1e-8 * radius ||
      std::abs(dot(a, b)) > 1e-8 * radius * radius)
  {
    return fallback;
  }
  for (int i = 0; i < 3; ++i) {
    const Vec3 delta = s.poles[i + 3] - s.poles[i];
    if (s.weights[i] != s.weights[i + 3] || dot(delta, axis) <= 0 ||
        length(radial(delta)) > 1e-8 * radius)
    {
      return fallback;
    }
  }
  double low = INFINITY, high = -INFINITY;
  for (const Coedge &use : face.outer) {
    const Edge &edge = *edges.at(use.edge);
    if (!use.parameter_curve) {
      return fallback;
    }
    // A full positive-weight spline lies inside its control hull. For the
    // display density we only need a conservative U extent, not an interval
    // evaluation of every knot span. Partial trims still use restricted bounds.
    const Curve &chart = *use.parameter_curve;
    if (chart.kind == CurveKind::BSpline && chart.spline &&
        std::min(edge.start, edge.end) == chart.spline->knots.front() &&
        std::max(edge.start, edge.end) == chart.spline->knots.back())
    {
      for (Vec3 pole : chart.spline->poles) {
        low = std::min(low, pole.x);
        high = std::max(high, pole.x);
      }
      continue;
    }
    // The chart is immutable. A split or deletion only changes a few edge uses.
    if (previous) {
      const auto it = previous->find(use.edge);
      if (it != previous->end() && it->second.chart == use.parameter_curve &&
          it->second.start == edge.start && it->second.end == edge.end)
      {
        low = std::min(low, it->second.low);
        high = std::max(high, it->second.high);
        if (cache) {
          cache->insert_or_assign(use.edge, it->second);
        }
        continue;
      }
    }
    const auto bounds = bound_curve(*use.parameter_curve, edge.start, edge.end);
    if (!bounds) {
      return fallback;
    }
    if (cache) {
      cache->insert_or_assign(use.edge, TrimRange{use.parameter_curve, edge.start, edge.end,
                                                 bounds->min.x, bounds->max.x});
    }
    low = std::min(low, bounds->min.x);
    high = std::max(high, bounds->max.x);
  }
  // Peak angular speed of the rational quarter arc is 4 tan(pi/8).
  const double span = (high - low) / (s.u_knots[3] - s.u_knots[2]);
  const double count = span * (4 * (std::sqrt(2.) - 1)) / angle_step;
  return count > 0 && count < fallback ? std::max(4, int(std::ceil(count))) : fallback;
}

static int spline_ruling_segments(const RationalBSplineSurface &surface, int axis)
{
  const size_t stride = axis == 0 ? 1 : surface.u_count;
  const size_t step = axis == 0 ? surface.u_count : 1;
  const size_t profile_size = axis == 0 ? surface.v_count : surface.u_count;
  for (size_t i = 0; i < profile_size; ++i) {
    const size_t first = i * step, last = first + stride;
    if (surface.weights[first] != surface.weights[last]) {
      return 4;
    }
    for (int coordinate = 0; coordinate < 3; ++coordinate) {
      const auto difference = detail::exact::product_sum_sign({
          {surface.poles[last][coordinate]}, {-surface.poles[first][coordinate]},
          {-surface.poles[stride][coordinate]}, {surface.poles[0][coordinate]}});
      if (difference != 0) {
        return 4;
      }
    }
  }
  return 1;
}

static std::optional<SplineDisplayRectangle> spline_display_rectangle(
    const Face &face, const IdIndex<Edge> &edges)
{
  if (face.outer.size() != 4 || !face.holes.empty()) {
    return {};
  }
  std::array<Vec3, 4> starts, ends;
  std::array<int, 4> varying;
  Vec3 low{INFINITY, INFINITY, 0}, high{-INFINITY, -INFINITY, 0};
  for (int i = 0; i < 4; ++i) {
    const Coedge &use = face.outer[i];
    const Edge &edge = *edges.at(use.edge);
    if (!use.parameter_curve) {
      return {};
    }
    const Curve &map = *use.parameter_curve;
    const Vec3 a = starts[i] = evaluate(map, edge.start);
    const Vec3 b = ends[i] = evaluate(map, edge.end);
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y) ||
        (a.x == b.x) == (a.y == b.y))
    {
      return {};
    }
    const int axis = varying[i] = a.x == b.x ? 1 : 0;
    const int fixed = 1 - axis;
    if (map.kind == CurveKind::Line) {
      if (map.u[fixed] != 0) {
        return {};
      }
    }
    else if (map.kind == CurveKind::BSpline) {
      const auto &poles = map.spline->poles;
      const bool increasing = (a[axis] < b[axis]) == (edge.start < edge.end);
      if (!std::ranges::all_of(poles, [&](Vec3 p) { return p[fixed] == a[fixed]; }) ||
          !std::is_sorted(poles.begin(), poles.end(), [&](Vec3 left, Vec3 right) {
            return increasing ? left[axis] < right[axis] : left[axis] > right[axis];
          }))
      {
        return {};
      }
    }
    else {
      return {};
    }
    for (int coordinate = 0; coordinate < 2; ++coordinate) {
      low[coordinate] = std::min({low[coordinate], a[coordinate], b[coordinate]});
      high[coordinate] = std::max({high[coordinate], a[coordinate], b[coordinate]});
    }
  }
  SplineDisplayRectangle rectangle;
  for (int i = 0; i < 4; ++i) {
    const int axis = varying[i], fixed = 1 - axis;
    const Vec3 a = starts[i], b = ends[i];
    if (std::min(a[axis], b[axis]) != low[axis] || std::max(a[axis], b[axis]) != high[axis] ||
        (a[fixed] != low[fixed] && a[fixed] != high[fixed]))
    {
      return {};
    }
    const int side = axis == 0 ? (a.y == low.y ? 0 : 2) : (a.x == high.x ? 1 : 3);
    if (rectangle.sides[side]) {
      return {};
    }
    rectangle.sides[side] = &face.outer[i];
    rectangle.reversed[side] = a[axis] > b[axis];
  }
  return rectangle;
}

/** Keep one sampler alive for the duration of a rim traversal. */
class DisplayCurveSampler {
  const Curve &curve_;
  std::optional<detail::CurveSampler> spline_;

 public:
  explicit DisplayCurveSampler(const Curve &curve) : curve_(curve)
  {
    if (curve.kind == CurveKind::BSpline && curve.spline) {
      spline_.emplace(*curve.spline);
    }
  }

  Vec3 position(double t) const
  {
    if (!spline_) {
      return evaluate(curve_, t);
    }
    const auto value = spline_->sample(t);
    const double invalid = std::numeric_limits<double>::quiet_NaN();
    return value ? value->position : Vec3{invalid, invalid, invalid};
  }
};

static bool tessellate_spline_rectangle(const Face &face,
                                        const SplineDisplayRectangle &rectangle,
                                        const RationalBSplineSurface &surface,
                                        const IdIndex<Edge> &edges,
                                        const DisplayPaths &paths,
                                        const EdgeParameters &edge_parameters,
                                        bool calculate_normals,
                                        const auto &point,
                                        const auto &polygon)
{
  struct Sample {
    int index;
    SurfaceUV uv;
    Vec3 position, normal;
  };
  const detail::SurfaceSampler surface_sampler(surface);
  std::array<std::vector<Sample>, 4> boundary;
  for (int side = 0; side < 4; ++side) {
    const Coedge &use = *rectangle.sides[side];
    const Edge &edge = *edges.at(use.edge);
    const auto &path = paths.at(use.edge);
    const auto parameters = edge_parameters.find(use.edge);
    const DisplayCurveSampler rim(*use.parameter_curve);
    auto &samples = boundary[side];
    samples.reserve(path.size());
    for (size_t i = 0; i < path.size(); ++i) {
      const size_t index = rectangle.reversed[side] ? path.size() - 1 - i : i;
      const double t = parameters != edge_parameters.end() ? parameters->second[index] :
          std::lerp(edge.start, edge.end, double(index) / (path.size() - 1));
      const Vec3 uv = rim.position(t);
      samples.push_back({path[index], {uv.x, uv.y}, {}, {}});
    }
  }
  const auto matched = [&](int first, int second, int axis) {
    const auto &a = boundary[first], &b = boundary[second];
    if (a.size() != b.size()) {
      return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
      const double u = a[i].uv[axis], v = b[i].uv[axis];
      const double roundoff = 32 * std::numeric_limits<double>::epsilon() *
                              std::max({1., std::abs(u), std::abs(v)});
      if (!std::isfinite(u) || !std::isfinite(v) || std::abs(u - v) > roundoff ||
          (i && (!(a[i - 1].uv[axis] < u) || !(b[i - 1].uv[axis] < v))))
      {
        return false;
      }
    }
    return true;
  };
  const size_t columns = boundary[0].size(), rows = boundary[1].size();
  if (columns < 2 || rows < 2 || columns * rows > 65536 || !matched(0, 2, 0) ||
      !matched(1, 3, 1) || boundary[0].front().index != boundary[3].front().index ||
      boundary[0].back().index != boundary[1].front().index ||
      boundary[2].front().index != boundary[3].back().index ||
      boundary[2].back().index != boundary[1].back().index)
  {
    return false;
  }
  const std::set<int> corner_ids{boundary[0].front().index, boundary[0].back().index,
                                 boundary[2].front().index, boundary[2].back().index};
  if (corner_ids.size() != 4) {
    return false;
  }
  std::vector<Sample> grid;
  grid.reserve(columns * rows);
  for (size_t j = 0; j < rows; ++j) {
    for (size_t i = 0; i < columns; ++i) {
      Sample sample;
      if (j == 0 || j + 1 == rows) {
        sample = boundary[j == 0 ? 0 : 2][i];
      }
      else if (i == 0 || i + 1 == columns) {
        sample = boundary[i == 0 ? 3 : 1][j];
      }
      else {
        sample = {-1, {boundary[0][i].uv[0], boundary[3][j].uv[1]}, {}, {}};
      }
      if (sample.index < 0 || calculate_normals) {
        const auto surface_point = surface_sampler.sample(sample.uv[0], sample.uv[1]);
        if (!surface_point) {
          return false;
        }
        sample.position = surface_point->position;
        if (calculate_normals) {
          const Vec3 normal = cross(surface_point->u_derivative, surface_point->v_derivative);
          const double magnitude = length(normal);
          if (!(magnitude > 0) || !std::isfinite(magnitude)) {
            return false;
          }
          sample.normal = normal / magnitude;
        }
      }
      grid.push_back(sample);
    }
  }
  for (Sample &sample : grid) {
    if (sample.index < 0) {
      sample.index = point(sample.position, 0);
    }
  }
  for (size_t j = 0; j + 1 < rows; ++j) {
    for (size_t i = 0; i + 1 < columns; ++i) {
      const size_t corner = j * columns + i;
      const Sample &a = grid[corner], &b = grid[corner + 1];
      const Sample &c = grid[corner + columns + 1], &d = grid[corner + columns];
      polygon({a.index, b.index, c.index, d.index},
              calculate_normals ? std::vector<Vec3>{a.normal, b.normal, c.normal, d.normal} :
                                  std::vector<Vec3>{},
              face,
              {a.uv, b.uv, c.uv, d.uv});
    }
  }
  return true;
}

/** Seed the trim with evenly spaced interior samples before refining its triangulation.
 * Starting with only boundary ears can produce hundreds of narrow diagonals spanning the
 * trim. Splitting each diagonal independently creates far more vertices than the resolution
 * requires. The constrained triangulation keeps the shared edge intervals intact. */
/* These lookups do not determine output order. Vertices and triangles are
 * still emitted in the original chart and triangulator order. */
struct DisplayEdgeHash {
  size_t operator()(const std::pair<int, int> &edge) const
  {
    return (uint64_t(uint32_t(edge.first)) << 32) | uint32_t(edge.second);
  }
};

static std::optional<std::vector<std::array<int, 3>>> triangulate_spline_display_grid(
    const std::vector<std::vector<int>> &rings,
    const std::vector<std::pair<int, int>> &boundary,
    std::vector<Vec3> &chart,
    const Vec3 minimum,
    const Vec3 extent,
    const double step)
{
  if (!(step > 0) || !std::isfinite(step) || !(extent.x > 0) || !(extent.y > 0)) {
    return {};
  }
  const int columns = int(std::ceil(extent.x / step));
  const int rows = int(std::ceil(extent.y / step));
  if (columns < 2 || rows < 2) {
    return {};
  }
  const double scale = std::max(extent.x, extent.y);
  const auto normalize = [&](const Vec3 p) {
    return double2((p.x - minimum.x) / scale, (p.y - minimum.y) / scale);
  };
  std::vector<Vec3> samples;
  meshintersect::CDT_input<double> input;
  input.epsilon = 32 * std::numeric_limits<double>::epsilon();
  input.face = Array<Vector<int>>(rings.size());
  for (const size_t i : IndexRange(rings.size())) {
    input.face[i].extend(Span<int>(rings[i]));
  }
  struct Segment {
    Vec3 start, end, direction;
    double length_squared, min_y, max_y;
  };
  std::vector<Segment> segments;
  segments.reserve(boundary.size());
  for (const auto &[a, b] : boundary) {
    const Vec3 direction = chart[b] - chart[a];
    const double length_squared = dot(direction, direction);
    if (!(length_squared > 0) || !std::isfinite(length_squared)) {
      return {};
    }
    // These are the extrema of the same floating-point interpolation used for clearance.
    // Using the reconstructed endpoint keeps the row filter conservative under roundoff.
    const auto [lo, hi] = std::minmax({chart[a].y, chart[a].y + direction.y});
    segments.push_back({chart[a], chart[b], direction, length_squared, lo, hi});
  }

  const double clearance_squared = (step / 8) * (step / 8);
  std::vector<double> crossings;
  std::vector<const Segment *> nearby;
  crossings.reserve(segments.size());
  nearby.reserve(segments.size());
  for (int row = 0; row < rows; ++row) {
    const double y = minimum.y + (row + .5) * extent.y / rows;
    crossings.clear();
    nearby.clear();
    for (const Segment &segment : segments) {
      if ((segment.start.y > y) != (segment.end.y > y)) {
        crossings.push_back(std::lerp(segment.start.x,
                                      segment.end.x,
                                      (y - segment.start.y) / (segment.end.y - segment.start.y)));
      }
      const double dy = y - std::clamp(y, segment.min_y, segment.max_y);
      if (dy * dy <= clearance_squared) {
        nearby.push_back(&segment);
      }
    }
    std::ranges::sort(crossings);
    auto crossing = crossings.begin();
    for (int column = 0; column < columns; ++column) {
      const Vec3 p{minimum.x + (column + .5) * extent.x / columns, y, 0};
      while (crossing != crossings.end() && *crossing <= p.x) {
        ++crossing;
      }
      if ((crossings.end() - crossing) % 2 == 0) {
        continue;
      }
      const bool clear = std::ranges::none_of(nearby, [&](const Segment *segment) {
        const double t = std::clamp(
            dot(p - segment->start, segment->direction) / segment->length_squared, 0., 1.);
        const Vec3 distance = p - (segment->start + segment->direction * t);
        return dot(distance, distance) <= clearance_squared;
      });
      if (clear) {
        samples.push_back(p);
      }
    }
  }
  if (samples.empty()) {
    return {};
  }
  input.vert = Array<double2>(chart.size() + samples.size());
  for (const size_t i : IndexRange(chart.size())) {
    input.vert[i] = normalize(chart[i]);
  }
  for (const size_t i : IndexRange(samples.size())) {
    input.vert[chart.size() + i] = normalize(samples[i]);
  }
  const auto cdt = meshintersect::delaunay_2d_calc_for_surface(input);
  Array<int> indices(cdt.vert.size());
  for (const int i : cdt.vert.index_range()) {
    const auto &original = cdt.vert_orig[i];
    if (original.size() != 1 || original[0] >= input.vert.size() ||
        cdt.vert[i] != input.vert[original[0]])
    {
      return {};
    }
    indices[i] = original[0];
  }
  /* A boundary edge must occur once in the triangles and each interior edge twice.
   * Count the outside of the trim as its first incidence. This also detects missing
   * rim edges, with no second lookup for every interior edge. */
  Map<int2, int> incidence;
  incidence.reserve(cdt.face.size() * 2 + boundary.size());
  for (const auto &[a, b] : boundary) {
    incidence.add_new(int2(a, b), 1);
  }
  std::vector<bool> used(input.vert.size(), false);
  std::vector<std::array<int, 3>> triangles;
  triangles.reserve(cdt.face.size());
  for (const Vector<int> &face : cdt.face) {
    if (face.size() != 3) {
      return {};
    }
    const std::array<int, 3> tri{indices[face[0]], indices[face[1]], indices[face[2]]};
    const auto a = input.vert[tri[1]] - input.vert[tri[0]];
    const auto b = input.vert[tri[2]] - input.vert[tri[0]];
    if (!(a.x * b.y - a.y * b.x > 0)) {
      return {};
    }
    for (int i = 0; i < 3; ++i) {
      used[tri[i]] = true;
      const auto [first, last] = std::minmax(tri[i], tri[(i + 1) % 3]);
      ++incidence.lookup_or_add(int2(first, last), 0);
    }
    triangles.push_back(tri);
  }
  for (const int count : incidence.values()) {
    if (count != 2) {
      return {};
    }
  }
  if (std::find(used.begin(), used.end(), false) != used.end()) {
    return {};
  }
  chart.insert(chart.end(), samples.begin(), samples.end());
  return triangles;
}

/* Both sides of a shared edge use the same spatial vertices and parameter samples.
 * Build only the interior of the display face in its own surface chart. */
static bool tessellate_mapped_face(const Face &face,
                                   const SurfaceDomain &domain,
                                   const auto &sample_surface,
                                   const IdIndex<Edge> &edges,
                                   const DisplayPaths &paths,
                                   const EdgeParameters &edge_parameters,
                                   int resolution,
                                   bool calculate_normals,
                                   const auto &point,
                                   const auto &polygon,
                                   std::string *error,
                                   double cone_angle_step = 0,
                                   bool prefer_grid = false,
                                   const std::vector<std::vector<Id>> *owners = nullptr)
{
  const Vec3 origin{domain.min[0], domain.min[1], 0};
  const Vec3 extent{domain.max[0] - origin.x, domain.max[1] - origin.y, 0};
  const auto fail = [&](const char *message) {
    if (error) {
      *error = message;
    }
    return false;
  };
  if (!std::isfinite(extent.x) || !std::isfinite(extent.y)) {
    return fail("Surface chart exceeds the display coordinate range");
  }
  std::vector<Vec3> chart;
  std::vector<SurfaceUV> boundary_parameters;
  std::vector<int> display_indices;
  std::vector<std::vector<int>> rings;
  /* Each ring occurrence has its own index and every ring has at least three
   * vertices, so the undirected boundary pairs are already unique. */
  std::vector<std::pair<int, int>> boundary;
  // Several fitted openings can share one face. Retain their knot samples
  // on both incident faces so the display still closes along every border.
  constexpr size_t max_boundary_samples = 4096;
  auto append_ring = [&](const std::vector<Coedge> &uses) {
    std::vector<int> ring;
    for (const Coedge &use : uses) {
      const Edge &edge = *edges.at(use.edge);
      const auto &path = paths.at(use.edge);
      const DisplayCurveSampler rim(*use.parameter_curve);
      const auto samples = edge_parameters.find(use.edge);
      for (size_t i = 0; i + 1 < path.size(); ++i) {
        const size_t index = use.reversed ? path.size() - 1 - i : i;
        const double t = samples != edge_parameters.end() ?
                             samples->second[index] :
                             std::lerp(edge.start, edge.end, double(index) / (path.size() - 1));
        const Vec3 uv = rim.position(t);
        if (!std::isfinite(uv.x) || !std::isfinite(uv.y) || chart.size() >= max_boundary_samples) {
          return false;
        }
        ring.push_back(int(chart.size()));
        chart.push_back({(uv.x - origin.x) / extent.x, (uv.y - origin.y) / extent.y, 0});
        boundary_parameters.push_back({uv.x, uv.y});
        display_indices.push_back(path[index]);
      }
    }
    if (ring.size() < 3) {
      return false;
    }
    for (size_t i = 0; i < ring.size(); ++i) {
      boundary.push_back(std::minmax(ring[i], ring[(i + 1) % ring.size()]));
    }
    rings.push_back(std::move(ring));
    return true;
  };
  if (!append_ring(face.outer) ||
      !std::all_of(face.holes.begin(), face.holes.end(), append_ring))
  {
    return fail("Mapped face display boundary is invalid or exceeds its sample budget");
  }
  bool reverse = false;
  if (cone_angle_step > 0) {
    const auto &outer = rings.front();
    const Vec3 first = chart[outer.front()];
    long double area = 0;
    for (size_t i = 1; i + 1 < outer.size(); ++i) {
      const Vec3 a = chart[outer[i]] - first, b = chart[outer[i + 1]] - first;
      area += (long double)a.x * b.y - (long double)a.y * b.x;
    }
    if (area == 0) {
      return fail("Mapped face display has no oriented outer border");
    }
    reverse = area < 0;
  }
  Vec3 chart_min = chart.front(), chart_max = chart.front();
  for (const Vec3 &uv : chart) {
    for (int axis = 0; axis < 2; ++axis) {
      chart_min[axis] = std::min(chart_min[axis], uv[axis]);
      chart_max[axis] = std::max(chart_max[axis], uv[axis]);
    }
  }
  const Vec3 trim_extent = chart_max - chart_min;
  const size_t boundary_vertex_count = chart.size();
  /* Ring vertices are appended once per occurrence, including on seams.
   * Each has exactly one forward neighbor on its own boundary. */
  std::vector<int> successor(boundary_vertex_count);
  for (const auto &ring : rings) {
    for (size_t i = 0; i < ring.size(); ++i) {
      successor[ring[i]] = ring[(i + 1) % ring.size()];
    }
  }
  // Use the longest shared boundary span as a lower bound on the refinement step.
  // Interior splits cannot shorten a shared span.
  double step = std::max(trim_extent.x, trim_extent.y) / resolution;
  for (const auto &[a, b] : boundary) {
    step = std::max(step, length(chart[a] - chart[b]));
  }
  auto triangles = prefer_grid ?
                       triangulate_spline_display_grid(rings, boundary, chart, chart_min,
                                                       trim_extent, step) :
                       std::nullopt;
  if (!triangles) {
    // Keep the boundary-only path for narrow charts and trims with coincident samples.
    triangles = triangulate_display_loops(rings, chart, {0, 0, 1}, DisplayEarOrder::Spaced);
  }
  if (!triangles) {
    // A cut can leave a narrow face on a wide support chart. Scale the
    // finite trim for the triangulator and keep the original chart samples
    // for evaluating and refining the resulting triangles.
    auto normalized = chart;
    for (int axis = 0; axis < 2; ++axis) {
      const double low = chart_min[axis], width = trim_extent[axis];
      if (!(width > 0) || !std::isfinite(width)) {
        return fail("Mapped face trim loops could not be tessellated");
      }
      for (Vec3 &uv : normalized) {
        uv[axis] = (uv[axis] - low) / width;
      }
    }
    triangles = triangulate_display_loops(
        std::move(rings), normalized, {0, 0, 1}, DisplayEarOrder::Spaced);
    if (!triangles) {
      return fail("Mapped face trim loops could not be tessellated");
    }
  }
  const auto chart_parameter = [&](Vec3 uv) {
    return SurfaceUV{std::lerp(domain.min[0], domain.max[0], uv.x),
                     std::lerp(domain.min[1], domain.max[1], uv.y)};
  };
  const size_t seed_vertex_count = chart.size();
  constexpr size_t max_triangles = 65536;
  std::vector<std::array<int, 3>> refined;
  bool complete = false;
  double angular_step = cone_angle_step / extent.x;
  for (int attempt = 0; attempt < 7 && !complete; ++attempt, step *= 2, angular_step *= 2) {
    chart.resize(seed_vertex_count);
    refined = *triangles;
    std::unordered_map<std::pair<int, int>, int, DisplayEdgeHash> midpoints;
    size_t i = 0;
    while (i < refined.size()) {
      const auto tri = refined[i];
      int side = -1;
      double priority = 0;
      for (int j = 0; j < 3; ++j) {
        const int a = tri[j], b = tri[(j + 1) % 3];
        if (size_t(a) < boundary_vertex_count && size_t(b) < boundary_vertex_count &&
            (successor[a] == b || successor[b] == a))
        {
          continue;
        }
        const Vec3 difference = chart[a] - chart[b];
        const double distance = length(difference) / step;
        // A long straight generator costs no angular resolution. Refine across
        // the cone even when such a boundary edge sets a large chart step.
        const double angular = angular_step > 0 ? std::abs(difference.x) / angular_step : 0;
        const double length_ratio = std::max(distance, angular);
        // Give an interior diagonal between shared boundary samples a
        // face-local vertex rather than sharing it with an adjacent face.
        const bool boundary_diagonal = size_t(a) < boundary_vertex_count &&
                                       size_t(b) < boundary_vertex_count;
        /* At minimum density a diagonal can run across the whole patch. Only
         * split it when another face could create the same edge. */
        if (owners && boundary_diagonal) {
          const auto &other = (*owners)[display_indices[b]];
          const bool shared = std::ranges::any_of((*owners)[display_indices[a]], [&](Id id) {
            return id != face.id && std::ranges::find(other, id) != other.end();
          });
          if (!shared) {
            continue;
          }
        }
        if (length_ratio > priority && (boundary_diagonal || length_ratio > 1 + 1e-10)) {
          side = j;
          priority = length_ratio;
        }
      }
      if (side < 0) {
        ++i;
        continue;
      }
      if (refined.size() == max_triangles) {
        break;
      }
      const int a = tri[side], b = tri[(side + 1) % 3], c = tri[(side + 2) % 3];
      const auto [mid, inserted] = midpoints.emplace(std::minmax(a, b), int(chart.size()));
      if (inserted) {
        chart.push_back((chart[a] + chart[b]) * .5);
      }
      refined[i] = {a, mid->second, c};
      refined.push_back({mid->second, b, c});
    }
    // Retry at a coarser interior resolution if a thin triangulation would
    // exhaust the display budget. No unshared midpoint is ever published.
    complete = i == refined.size();
  }
  if (!complete) {
    return fail("Mapped face display exceeded its triangle budget");
  }

  std::vector<Vec3> normals;
  if (calculate_normals) {
    normals.resize(chart.size());
  }
  for (size_t i = calculate_normals ? 0 : boundary_vertex_count; i < chart.size(); ++i) {
    const auto sample = sample_surface(chart_parameter(chart[i]));
    if (!sample) {
      return false;
    }
    if (i >= boundary_vertex_count) {
      display_indices.push_back(point(sample->position, 0));
    }
    if (calculate_normals) {
      normals[i] = cross(sample->u_derivative, sample->v_derivative) * (reverse ? -1 : 1);
    }
  }
  for (const auto &tri : refined) {
    std::vector<int> indices = {
        display_indices[tri[0]], display_indices[tri[1]], display_indices[tri[2]]};
    if (reverse) {
      std::reverse(indices.begin(), indices.end());
    }
    std::vector<Vec3> corner_normals;
    if (calculate_normals) {
      corner_normals.reserve(3);
      for (const int vertex : tri) {
        const Vec3 normal = normals[vertex];
        const double size = length(normal);
        if (!(size > 0) || !std::isfinite(size)) {
          return fail("Mapped face has a degenerate display normal");
        }
        corner_normals.push_back(normal / size);
      }
      if (reverse) {
        std::reverse(corner_normals.begin(), corner_normals.end());
      }
    }
    std::vector<SurfaceUV> parameters;
    parameters.reserve(3);
    for (const int index : tri) {
      parameters.push_back(size_t(index) < boundary_vertex_count ? boundary_parameters[index] :
                                                                 chart_parameter(chart[index]));
    }
    if (reverse) {
      std::reverse(parameters.begin(), parameters.end());
    }
    polygon(std::move(indices), std::move(corner_normals), face, std::move(parameters));
  }
  return true;
}

static const Curve *planar_conic_outline(const Face &face,
                                         const IdIndex<Edge> &edges,
                                         const IdIndex<Curve> &curves)
{
  if (face.outer.empty() || face.holes.empty()) {
    return nullptr;
  }
  const Curve *conic = curves.at(edges.at(face.outer.front().edge)->curve);
  return conic->kind == CurveKind::Conic &&
                 std::all_of(face.outer.begin(), face.outer.end(), [&](const Coedge &use) {
                   return edges.at(use.edge)->curve == conic->id;
                 }) ?
             conic :
             nullptr;
}

static bool add_planar_conic_rim_samples(const Face &face,
                                        const Curve &conic,
                                        const IdIndex<Edge> &edges,
                                        const IdIndex<Vertex> &vertices,
                                        int segments,
                                        EdgeParameters &extra_samples)
{
  const Surface frame{0, SurfaceKind::Plane, conic.origin, conic.u, conic.v};
  const auto projection = detail::planar_projection(frame);
  if (!projection) {
    return false;
  }
  constexpr double period = 2 * std::numbers::pi;
  const double limit = std::cos(std::numbers::pi / segments);
  bool added = false;
  for (const auto &hole : face.holes) {
    for (const Coedge &use : hole) {
      const Edge &edge = *edges.at(use.edge);
      const Vec3 point = projection->project(vertices.at(edge.vertices[use.reversed])->position);
      const auto uv = projection->native_uv(frame, {point.x, point.y});
      const double radius = std::hypot(uv[0], uv[1]);
      if (!(limit <= radius && radius <= 1 + 1024 * std::numeric_limits<double>::epsilon())) {
        continue;
      }
      // A coarse chord of a convex rim can cut through a nearby hole.
      // Give both faces of the rim a sample at the hole endpoint's phase.
      const double phase = std::atan2(uv[1], uv[0]);
      for (const Coedge &outer : face.outer) {
        const Edge &border = *edges.at(outer.edge);
        const auto [low, high] = std::minmax(border.start, border.end);
        const double parameter = phase + period * std::round((std::midpoint(low, high) - phase) /
                                                             period);
        if (low < parameter && parameter < high) {
          extra_samples[border.id].push_back(parameter);
          added = true;
        }
      }
    }
  }
  return added;
}

static const Curve *add_matching_conic_rim_samples(const Face &face,
                                                    const IdIndex<Edge> &edges,
                                                    const IdIndex<Vertex> &vertices,
                                                    const IdIndex<Curve> &curves,
                                                    int segments,
                                                    const std::unordered_map<Id, int> &minimum_segments,
                                                    EdgeParameters &extra_samples)
{
  if (face.holes.size() > 1 || face.outer.size() > 128 ||
      (!face.holes.empty() && face.holes.front().size() > 128))
  {
    return nullptr;
  }
  std::array<const Curve *, 2> conics{};
  std::array<std::vector<Coedge>, 2> rings;
  const auto collect = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      const Curve *c = curves.at(edges.at(use.edge)->curve);
      if (c->kind == CurveKind::Line) {
        continue;
      }
      if (c->kind != CurveKind::Conic) {
        return false;
      }
      const int side = !conics[0] || conics[0] == c ? 0 : 1;
      if (conics[side] && conics[side] != c) {
        return false;
      }
      conics[side] = c;
      rings[side].push_back(use);
    }
    return true;
  };
  if (!collect(face.outer) || (!face.holes.empty() && !collect(face.holes.front())) ||
      !conics[0] || !conics[1])
  {
    return nullptr;
  }
  const Curve *outer = conics[0];
  if (!detail::strictly_contains_conic_disk(*outer, *conics[1])) {
    outer = conics[1];
    if (!detail::strictly_contains_conic_disk(*outer, *conics[0])) {
      return nullptr;
    }
  }
  // This also covers a cut ring, where both groups of curved arcs occur
  // in one boundary loop, connected by new straight section edges.
  EdgeParameters additions;
  for (int source = 0; source < 2; ++source) {
    const Curve &target = *conics[1 - source];
    const Surface frame{0, SurfaceKind::Plane, target.origin, target.u, target.v};
    const auto projection = detail::planar_projection(frame);
    if (!projection) {
      return nullptr;
    }
    for (const Coedge &use : rings[source]) {
      const Edge &edge = *edges.at(use.edge);
      constexpr double period = 2 * std::numbers::pi;
      const int regular_count = std::max(
          1, int(std::ceil(std::abs(edge.end - edge.start) / period * segments)));
      const auto minimum = minimum_segments.find(edge.id);
      const int count = minimum == minimum_segments.end() ? regular_count :
                                                             std::max(regular_count, minimum->second);
      for (int i = 0; i <= count; ++i) {
        const Vec3 stored = i == 0 || i == count ? vertices.at(edge.vertices[i != 0])->position :
                              evaluate(*conics[source], std::lerp(edge.start, edge.end, double(i) / count));
        const Vec3 point = projection->project(stored);
        const auto uv = projection->native_uv(frame, {point.x, point.y});
        const double radial = std::hypot(uv[0], uv[1]);
        if (!(radial > 0) || !std::isfinite(radial)) {
          return nullptr;
        }
        const double phase = std::atan2(uv[1], uv[0]);
        for (const Coedge &other : rings[1 - source]) {
          const Edge &border = *edges.at(other.edge);
          const auto [low, high] = std::minmax(border.start, border.end);
          const double parameter = phase + period * std::round((std::midpoint(low, high) - phase) /
                                                               period);
          if (low < parameter && parameter < high) {
            additions[border.id].push_back(parameter);
            break;
          }
        }
      }
    }
  }
  for (const auto &[id, points] : additions) {
    auto &target = extra_samples[id];
    target.insert(target.end(), points.begin(), points.end());
  }
  return additions.empty() ? nullptr : outer;
}

static std::optional<std::vector<std::array<int, 3>>> triangulate_close_planar_rim(
    std::vector<std::vector<int>> rings,
    const std::vector<Vec3> &positions,
    Vec3 center,
    Vec3 normal)
{
  // The analytic rim and hole can round to the same display coordinate.
  // Give the triangulator clearance in a temporary chart. The resulting
  // indices still reference the original shared spatial samples.
  constexpr double margin = 4096 * std::numeric_limits<double>::epsilon();
  std::vector<Vec3> chart;
  std::vector<int> world_indices;
  for (size_t i = 0; i < rings.size(); ++i) {
    for (int &index : rings[i]) {
      const Vec3 offset = positions[index] - center;
      chart.push_back(i == 0 ? offset * (1 + margin) : offset);
      world_indices.push_back(index);
      index = int(chart.size() - 1);
    }
  }
  auto triangles = triangulate_display_loops(
      std::move(rings), chart, normal, DisplayEarOrder::Spaced);
  if (!triangles) {
    return {};
  }
  for (auto &triangle : *triangles) {
    for (int &index : triangle) {
      index = world_indices[index];
    }
    const Vec3 a = positions[triangle[0]] - center;
    const Vec3 b = positions[triangle[1]] - center;
    const Vec3 c = positions[triangle[2]] - center;
    const double span = std::max(length(b - a), length(c - a));
    const double roundoff = 8 * margin * std::max({1., length(a), length(b), length(c)}) * span;
    if (dot(cross(b - a, c - a), normal) < -roundoff) {
      return {};
    }
  }
  return triangles;
}

/** Match added display samples on the two ends of an exact extrusion.
 * Gather each connected set before editing any of its sample lists. */
static void share_extrusion_rim_samples(const Model &model,
                                         const IdIndex<Edge> &edges,
                                         const IdIndex<Curve> &curves,
                                         const IdIndex<Surface> &surfaces,
                                         EdgeParameters &extra_samples)
{
  std::map<Id, std::vector<Id>> matching_rims;
  for (const Face &face : model.faces) {
    const Surface &wall = *surfaces.at(face.surface);
    if (wall.kind != SurfaceKind::Extrusion || face.outer.size() != 4 || !face.holes.empty()) {
      continue;
    }
    const Edge &a = *edges.at(face.outer[0].edge), &b = *edges.at(face.outer[2].edge);
    const Curve &ca = *curves.at(a.curve), &cb = *curves.at(b.curve);
    if (ca.kind == CurveKind::Conic && cb.kind == CurveKind::Conic && ca.u == cb.u &&
        ca.v == cb.v && a.start == b.start && a.end == b.end)
    {
      bool exact = true;
      for (int axis = 0; axis < 3; ++axis) {
        exact &= detail::exact::product_sum_sign(
                     {{ca.origin[axis]}, {wall.u[axis]}, {-cb.origin[axis]}}) == 0;
      }
      if (exact) {
        matching_rims[a.id].push_back(b.id);
        matching_rims[b.id].push_back(a.id);
      }
    }
  }
  std::set<Id> visited;
  for (const auto &rim : matching_rims) {
    const Id seed = rim.first;
    if (!visited.insert(seed).second) {
      continue;
    }
    std::vector<Id> group{seed};
    std::vector<double> common;
    for (size_t i = 0; i < group.size(); ++i) {
      const auto extra = extra_samples.find(group[i]);
      if (extra != extra_samples.end()) {
        common.insert(common.end(), extra->second.begin(), extra->second.end());
      }
      for (Id peer : matching_rims.at(group[i])) {
        if (visited.insert(peer).second) {
          group.push_back(peer);
        }
      }
    }
    if (!common.empty()) {
      std::ranges::sort(common);
      common.erase(std::unique(common.begin(), common.end()), common.end());
      for (Id rim : group) {
        extra_samples[rim] = common;
      }
    }
  }
}

struct SplineDisplayCache {
  /* Shared edge sampling depends on adjacent faces. Match the final chart inputs, including
   * the actual parameters chosen for each rim, before reusing a tessellated face. */
  struct Rim {
    Id edge;
    std::array<Id, 2> endpoints;
    double start, end;
    bool reversed;
    std::shared_ptr<const Curve> chart;
    std::vector<double> parameters;
    std::vector<int> points;
    /* At minimum detail another face can share a candidate diagonal.
     * Encode each point's owner count followed by its exact face IDs. */
    std::vector<Id> incidence;

    bool same_sampling(const Rim &other) const
    {
      return edge == other.edge && endpoints == other.endpoints && start == other.start &&
             end == other.end && reversed == other.reversed && chart == other.chart &&
             parameters == other.parameters && points.size() == other.points.size() &&
             incidence == other.incidence;
    }
  };
  struct Patch {
    std::shared_ptr<const RationalBSplineSurface> surface;
    int orientation;
    std::vector<std::vector<Rim>> loops;
    size_t first_point, last_point;
    size_t first_polygon, last_polygon;

    bool same_sampling(const Patch &other) const
    {
      return surface == other.surface && orientation == other.orientation &&
             std::ranges::equal(loops, other.loops, [](const auto &loop, const auto &other_loop) {
               return std::ranges::equal(loop, other_loop, &Rim::same_sampling);
             });
    }
  };
  int resolution = 0;
  // Exact repeat evaluations can also skip rebuilding the polygon arrays.
  std::weak_ptr<const Model> budget_source;
  int budget_segments = 0;
  bool budget_adaptive = false;
  TrimRanges ranges;
  std::unordered_map<Id, Patch> patches;
  std::shared_ptr<const DisplayMesh> samples;
};

static SplineDisplayCache::Patch spline_display_patch(
    const Face &face,
    const Surface &surface,
    const IdIndex<Edge> &edges,
    const DisplayPaths &paths,
    const EdgeParameters &edge_parameters,
    const DisplayMesh &mesh,
    const std::vector<std::vector<Id>> *owners)
{
  SplineDisplayCache::Patch patch{
      surface.spline, face.orientation, {}, mesh.positions.size(), 0, mesh.polygons.size(), 0};
  const auto add_loop = [&](const std::vector<Coedge> &loop) {
    auto &rims = patch.loops.emplace_back();
    rims.reserve(loop.size());
    for (const Coedge &use : loop) {
      const Edge &edge = *edges.at(use.edge);
      const auto parameters = edge_parameters.find(use.edge);
      rims.push_back({edge.id,
                      edge.vertices,
                      edge.start,
                      edge.end,
                      use.reversed,
                      use.parameter_curve,
                      parameters != edge_parameters.end() ? parameters->second :
                                                            std::vector<double>{},
                      paths.at(use.edge),
                      {}});
      if (owners) {
        auto &rim = rims.back();
        for (const int index : rim.points) {
          const auto &faces = (*owners)[index];
          rim.incidence.push_back(Id(faces.size()));
          rim.incidence.insert(rim.incidence.end(), faces.begin(), faces.end());
        }
      }
    }
  };
  add_loop(face.outer);
  for (const auto &hole : face.holes) {
    add_loop(hole);
  }
  return patch;
}

static void replay_spline_display_patch(const SplineDisplayCache::Patch &old,
                                         const SplineDisplayCache::Patch &patch,
                                         const DisplayMesh &samples,
                                         std::vector<int> &remap,
                                         const Face &face,
                                         const auto &point,
                                         const auto &append_polygon)
{
  for (size_t i = 0; i < patch.loops.size(); ++i) {
    const auto &loop = patch.loops[i];
    for (size_t j = 0; j < loop.size(); ++j) {
      const auto &from = old.loops[i][j].points;
      const auto &to = loop[j].points;
      for (size_t k = 0; k < from.size(); ++k) {
        remap[from[k]] = to[k];
      }
    }
  }
  for (size_t i = old.first_point; i < old.last_point; ++i) {
    remap[i] = point(samples.positions[i], 0);
  }
  for (size_t i = old.first_polygon; i < old.last_polygon; ++i) {
    std::vector<int> polygon = samples.polygons[i];
    for (int &index : polygon) {
      assert(remap[index] >= 0);
      index = remap[index];
    }
    // The cached polygons already have the final winding and oriented normals.
    append_polygon(std::move(polygon), samples.corner_normals[i], face,
                   samples.corner_parameters[i]);
  }
}

static std::optional<DisplayMesh> tessellate_impl(const Model &model,
                                                  int segments,
                                                  std::string *error,
                                                  bool calculate_normals,
                                                  bool refine_planar_rims,
                                                  bool &retry_planar_rims,
                                                  const SplineDisplayCache *previous,
                                                  SplineDisplayCache *cache,
                                                  bool adaptive,
                                                  bool budgeted,
                                                  int *deferred_triangles,
                                                  const std::unordered_map<Id, int> *line_sample_counts)
{
  if (deferred_triangles) {
    *deferred_triangles = 0;
  }
  const bool log_breakdown = std::getenv("BLENDER_BEVEL_PROFILE") != nullptr;
  segments = std::clamp(segments, budgeted ? 6 : 8, 4096);
  /* Source bevel divisions describe editable faces. Display sampling must still follow
   * their exact curved supports, even when a corner has only a few source quads. */
  if (std::any_of(model.surfaces.begin(), model.surfaces.end(), [](const Surface &s) {
        return s.kind == SurfaceKind::Sphere;
      }))
    segments = std::max(segments, budgeted ? 8 : 128);
  DisplayMesh mesh;
  mesh.has_analytic_normals = calculate_normals;
  std::unordered_map<Id, int> vertices;
  const IdIndex<Curve> curves(model.curves);
  const IdIndex<Surface> surfaces(model.surfaces);
  const IdIndex<Edge> edges(model.edges);
  std::optional<IdIndex<Vertex>> source_vertices;
  DisplayPaths paths;
  EdgeParameters edge_parameters;
  EdgeParameters extra_samples;
  std::map<Id, const Curve *> refined_planar_rims;
  std::vector<const Face *> planar_conic_faces;
  std::unordered_map<Id, bool> oversample_lines;
  std::unordered_map<Id, std::vector<Id>> edge_groups;
  std::unordered_map<Id, int> ruled_rails;
  std::unordered_map<Id, SplineDisplayRectangle> spline_rectangles;
  std::unordered_map<Id, int> spline_rails;
  std::unordered_map<Id, int> round_segments;
  std::unordered_set<Id> full_spline_sampling;
  std::unordered_map<Id, int> minimum_segments;
  /* Build the index before inspecting faces: the generic ID helpers scan the model. */
  vertices.reserve(model.vertices.size());
  paths.reserve(model.edges.size());
  edge_groups.reserve(model.edges.size());
  ruled_rails.reserve(model.edges.size());
  std::array<size_t, size_t(SurfaceKind::BSpline) + 1> source_faces_by_kind{};
  std::array<size_t, size_t(SurfaceKind::BSpline) + 1> display_faces_by_kind{};
  const int spline_resolution = std::clamp(segments / 4, budgeted ? 1 : 4, budgeted ? 64 : 32);
  if (cache) {
    cache->patches.clear();
    cache->resolution = spline_resolution;
  }
  if (previous && (previous->resolution != spline_resolution ||
                   previous->samples->has_analytic_normals != calculate_normals))
  {
    previous = nullptr;
  }
  if (previous && deferred_triangles) {
    /* A replacement support needs fresh triangulation. Keep the complete trial in this
     * case so a different winner does not cause a second expensive triangulation. */
    for (const Face &face : model.faces) {
      const Surface &surface = *surfaces.at(face.surface);
      if (surface.kind == SurfaceKind::BSpline) {
        const auto old = previous->patches.find(face.id);
        if (old == previous->patches.end() || old->second.surface != surface.spline) {
          deferred_triangles = nullptr;
          break;
        }
      }
    }
  }
  std::vector<int> cached_points;
  if (previous && !deferred_triangles) {
    cached_points.resize(previous->samples->positions.size(), -1);
  }
  const double cone_angle_step = 2 * std::numbers::pi / std::max(1, segments);
  const bool has_spline = std::any_of(model.surfaces.begin(), model.surfaces.end(), [](const Surface &s) {
    return s.kind == SurfaceKind::BSpline;
  });
  std::map<std::pair<int, int>, size_t> sphere_patch_histogram;
  for (const Face &f : model.faces) {
    const Surface &face_surface = *surfaces.at(f.surface);
    if (log_breakdown) {
      source_faces_by_kind[size_t(face_surface.kind)]++;
    }
    int round_count = spline_resolution;
    std::array<Id, 4> compact_rails{};
    if (face_surface.kind == SurfaceKind::BSpline) {
      const auto &spline = *face_surface.spline;
      if (adaptive) {
        round_count = trimmed_round_segments(f, spline, edges, cone_angle_step, spline_resolution,
                                              previous ? &previous->ranges : nullptr,
                                              cache ? &cache->ranges : nullptr);
      }
      if (round_count < spline_resolution) {
        round_segments.emplace(f.id, round_count);
      }
      const int ruling = spline.v_degree == 1 && spline.v_count == 2 ? 1 :
                         spline.u_degree == 1 && spline.u_count == 2 ? 0 : -1;
      const bool curved_section = spline.v_degree == 2 && spline.v_count == 3 &&
                                  spline.u_degree <= 2 && spline.u_count == spline.u_degree + 1;
      if (ruling >= 0 || curved_section) {
        if (const auto rectangle = spline_display_rectangle(f, edges)) {
          if (ruling >= 0) {
            spline_rectangles.emplace(f.id, *rectangle);
            const std::array<Id, 2> rails{rectangle->sides[ruling]->edge,
                                          rectangle->sides[ruling + 2]->edge};
            const auto straight = [&](Id id) {
              const Curve &curve = *curves.at(edges.at(id)->curve);
              return curve.kind == CurveKind::Line ||
                     detail::affine_spline_carrier(curve).has_value();
            };
            if (std::ranges::all_of(rails, straight)) {
              const int count = spline_ruling_segments(spline, ruling);
              for (int i = 0; i < 2; ++i) {
                compact_rails[i] = rails[i];
                spline_rails[rails[i]] = std::max(spline_rails[rails[i]], count);
              }
            }
          }
          if (curved_section) {
            const auto full_arc_weight = [&](const Id id) -> double {
              const Edge &edge = *edges.at(id);
              const Curve &curve = *curves.at(edge.curve);
              return curve.kind == CurveKind::RationalQuadratic &&
                             edge.start == 0 && edge.end == 1 && curve.w.x == 1 && curve.w.z == 1 ?
                         curve.w.y : 0;
            };
            const Id first = rectangle->sides[1]->edge, last = rectangle->sides[3]->edge;
            const double weight = full_arc_weight(first);
            if (weight > 0 && weight < 1 && weight == full_arc_weight(last)) {
              /* The two sides share the same rational arc span. Sample a fillet
               * made of shorter spans at the same angular density as a single span. */
              spline_rectangles.emplace(f.id, *rectangle);
              const int count = std::max(2, int(std::ceil(2 * std::acos(weight) / cone_angle_step)));
              compact_rails[2] = first;
              compact_rails[3] = last;
              for (const Id id : {first, last}) {
                spline_rails[id] = std::max(spline_rails[id], count);
              }
            }
          }
        }
      }
    }
    bool has_conic_border = false;
    auto record_edges = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        edge_groups[use.edge].push_back(f.group ? f.group : f.id);
        const CurveKind kind = curves.at(edges.at(use.edge)->curve)->kind;
        if (has_spline && face_surface.kind != SurfaceKind::Plane &&
            std::ranges::find(compact_rails, use.edge) == compact_rails.end())
        {
          // Both sides must agree on one shared path. Keep fitted and multi-span
          // borders at full density, including all their existing knot samples.
          const Curve &curve = *curves.at(edges.at(use.edge)->curve);
          if (round_count < spline_resolution &&
              (kind == CurveKind::Line ||
               (curve.spline && curve.spline->degree <= 2 &&
                curve.spline->poles.size() == size_t(curve.spline->degree + 1))))
          {
            spline_rails[use.edge] = std::max(spline_rails[use.edge], round_count);
          }
          else {
            full_spline_sampling.insert(use.edge);
          }
        }
        has_conic_border |= kind == CurveKind::Conic;
        if (face_surface.kind == SurfaceKind::Cone && kind == CurveKind::BSpline &&
            use.parameter_curve)
        {
          const Edge &edge = *edges.at(use.edge);
          if (const auto uv = bound_curve(*use.parameter_curve, edge.start, edge.end)) {
            const double angle = std::min(2 * std::numbers::pi, uv->max.x - uv->min.x);
            int &minimum = minimum_segments[use.edge];
            minimum = std::max(minimum, int(std::ceil(angle / cone_angle_step)));
          }
        }
        if ((face_surface.kind == SurfaceKind::Plane || segments < 8) && loop.size() < 3 &&
            kind != CurveKind::Line)
        {
          // Even a very short arc can bound real material against its chord.
          // Sample it here so both incident display faces share the extra points.
          int &minimum = minimum_segments[use.edge];
          minimum = std::max(minimum, 4 - int(loop.size()));
        }
        if (has_spline && face_surface.kind != SurfaceKind::Plane &&
            kind == CurveKind::Line)
        {
          /* Other legacy surface tessellators may depend on specific path counts. */
          if (face_surface.kind == SurfaceKind::BSpline) {
            oversample_lines.try_emplace(use.edge, true);
          }
          else {
            oversample_lines[use.edge] = false;
          }
        }
      }
    };
    record_edges(f.outer);
    for (const auto &hole : f.holes) {
      record_edges(hole);
    }
    if (has_conic_border && face_surface.kind == SurfaceKind::Plane &&
        (refine_planar_rims || f.holes.empty()))
    {
      planar_conic_faces.push_back(&f);
    }
    if (face_surface.kind == SurfaceKind::Cone && f.outer.size() == 2) {
      for (const Coedge &use : f.outer) {
        int &minimum = minimum_segments[use.edge];
        minimum = std::max(minimum, 2);
      }
    }
    if (face_surface.kind == SurfaceKind::Ruled && f.outer.size() == 4) {
      const Surface &s = face_surface;
      const Curve &a = *curves.at(s.curve), &b = *curves.at(s.other_curve);
      const Vec3 offset = evaluate(b, s.reverse_second ? 1 : 0) -
                          evaluate(a, s.reverse_first ? 1 : 0);
      const bool translated = a.kind == CurveKind::RationalQuadratic &&
                              b.kind == CurveKind::RationalQuadratic && a.w == b.w &&
                              length(b.u - a.u - offset) < 1e-11 &&
                              length(evaluate(b, s.reverse_second ? 0 : 1) -
                                     evaluate(a, s.reverse_first ? 0 : 1) - offset) < 1e-11;
      const bool bilinear = a.kind == CurveKind::Line && b.kind == CurveKind::Line;
      const int count = translated || bilinear ? 1 : 4;
      for (int side : {1, 3})
        ruled_rails[f.outer[side].edge] = std::max(ruled_rails[f.outer[side].edge], count);
    }
  }
  for (const Face *face : planar_conic_faces) {
    if (!source_vertices) {
      source_vertices.emplace(model.vertices);
    }
    const Curve *matched = add_matching_conic_rim_samples(
        *face, edges, *source_vertices, curves, segments, minimum_segments, extra_samples);
    if (matched) {
      refined_planar_rims.emplace(face->id, matched);
    }
    else if (refine_planar_rims) {
      const Curve *conic = planar_conic_outline(*face, edges, curves);
      if (conic && detail::touching_trim_vertices(*face, edges).empty() &&
          add_planar_conic_rim_samples(*face, *conic, edges, *source_vertices, segments, extra_samples))
      {
        refined_planar_rims.emplace(face->id, conic);
      }
    }
  }
  if (!extra_samples.empty()) {
    share_extrusion_rim_samples(model, edges, curves, surfaces, extra_samples);
  }
  auto point = [&](Vec3 p, Id id) {
    const int index = int(mesh.positions.size());
    mesh.positions.push_back(p);
    mesh.vertex_source.push_back(id);
    return index;
  };
  for (const auto &v : model.vertices)
    vertices[v.id] = point(v.position, v.id);
  for (const auto &e : model.edges) {
    const auto &c = *curves.at(e.curve);
    const auto oversample = oversample_lines.find(e.id);
    const bool spline_boundary = oversample != oversample_lines.end() && oversample->second;
    const int samples = c.kind == CurveKind::Cubic ?
                          std::max(2, int(std::ceil(std::abs(e.end - e.start) * segments / 4))) :
                      c.kind == CurveKind::RationalQuadratic ?
                          std::max(1, int(std::ceil(std::abs(e.end - e.start) * segments / 4))) :
                      c.kind == CurveKind::Line ?
                          (spline_boundary ? spline_resolution :
                           ruled_rails.contains(e.id) ? ruled_rails.at(e.id) : 1) :
                      c.kind == CurveKind::BSpline ? spline_resolution :
                          std::max(1, int(std::ceil(std::abs(e.end - e.start) /
                                                   (2 * std::numbers::pi) * segments)));
    const auto minimum = minimum_segments.find(e.id);
    const auto compact = spline_rails.find(e.id);
    const int edge_samples = compact != spline_rails.end() && !full_spline_sampling.contains(e.id) ?
                                 std::min(samples, compact->second) : samples;
    int count = minimum == minimum_segments.end() ? edge_samples :
                                                      std::max(edge_samples, minimum->second);
    if (c.kind == CurveKind::Line && line_sample_counts) {
      const auto saved = line_sample_counts->find(e.id);
      if (saved != line_sample_counts->end()) {
        count = saved->second;
      }
    }
    auto &path = paths[e.id];
    path.reserve(count + 1);
    path.push_back(vertices.at(e.vertices[0]));
    const auto extra = extra_samples.find(e.id);
    if (c.kind == CurveKind::BSpline || extra != extra_samples.end()) {
      auto &parameters = edge_parameters[e.id];
      parameters.push_back(e.start);
      for (int i = 1; i < count; ++i) {
        parameters.push_back(std::lerp(e.start, e.end, double(i) / count));
      }
      const auto [low, high] = std::minmax(e.start, e.end);
      if (c.kind == CurveKind::BSpline) {
        auto knot = std::upper_bound(c.spline->knots.begin(), c.spline->knots.end(), low);
        for (; knot != c.spline->knots.end() && *knot < high; ++knot) {
          parameters.push_back(*knot);
        }
      }
      if (extra != extra_samples.end()) {
        parameters.insert(parameters.end(), extra->second.begin(), extra->second.end());
      }
      parameters.push_back(e.end);
      std::sort(parameters.begin(), parameters.end());
      parameters.erase(std::unique(parameters.begin(), parameters.end()), parameters.end());
      if (e.start > e.end) {
        std::reverse(parameters.begin(), parameters.end());
      }
      // A supplemental sample can lie only a few rounding steps from an endpoint.
      // Keep the native endpoints and omit indistinguishable interior samples
      // in the one display path shared by both incident faces.
      const auto indistinguishable = [](Vec3 a, Vec3 b) {
        const double roundoff = 128 * std::numeric_limits<double>::epsilon() *
                                std::max({1., length(a), length(b)});
        return length(a - b) <= roundoff;
      };
      const Vec3 endpoint = mesh.positions[vertices.at(e.vertices[1])];
      const DisplayCurveSampler sampler(c);
      Vec3 previous = mesh.positions[path.front()];
      size_t kept = 1;
      for (size_t i = 1; i + 1 < parameters.size(); ++i) {
        const Vec3 sample = sampler.position(parameters[i]);
        if (indistinguishable(sample, previous) || indistinguishable(sample, endpoint)) {
          continue;
        }
        previous = sample;
        parameters[kept++] = parameters[i];
        path.push_back(point(sample, 0));
      }
      parameters[kept] = e.end;
      parameters.resize(kept + 1);
    }
    else {
      for (int i = 1; i < count; i++) {
        path.push_back(point(evaluate(c, std::lerp(e.start, e.end, double(i) / count)), 0));
      }
    }
    path.push_back(vertices.at(e.vertices[1]));
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      mesh.edges.push_back({path[i], path[i + 1]});
      const auto &groups = edge_groups[e.id];
      mesh.edge_source.push_back(groups.size() == 2 && groups[0] == groups[1] ? 0 : e.id);
    }
  }
  const size_t boundary_sample_count = mesh.positions.size();
  std::optional<std::vector<std::vector<Id>>> boundary_face_owners;
  const auto ensure_boundary_owners = [&]() {
    if (!boundary_face_owners) {
      boundary_face_owners.emplace(boundary_sample_count);
      for (const Face &face : model.faces) {
        const auto collect = [&](const std::vector<Coedge> &loop) {
          for (const Coedge &use : loop) {
            for (int index : paths.at(use.edge)) {
              auto &owners = (*boundary_face_owners)[index];
              if (owners.empty() || owners.back() != face.id) {
                owners.push_back(face.id);
              }
            }
          }
        };
        collect(face.outer);
        for (const auto &hole : face.holes) {
          collect(hole);
        }
      }
    }
  };
  if (spline_resolution == 1) {
    ensure_boundary_owners();
  }
  const auto append_polygon = [&](std::vector<int> points,
                                  std::vector<Vec3> normals,
                                  const Face &f,
                                  std::vector<SurfaceUV> parameters) {
    if (!parameters.empty() && mesh.corner_parameters.empty()) {
      mesh.corner_parameters.resize(mesh.polygons.size());
    }
    if (!mesh.corner_parameters.empty() || !parameters.empty()) {
      mesh.corner_parameters.push_back(std::move(parameters));
    }
    mesh.polygons.push_back(std::move(points));
    if (!calculate_normals)
      normals.clear();
    mesh.corner_normals.push_back(std::move(normals));
    mesh.face_source.push_back(f.group ? f.group : f.id);
    mesh.face_patch.push_back(f.id);
    if (log_breakdown) {
      display_faces_by_kind[size_t(surfaces.at(f.surface)->kind)]++;
    }
  };
  const auto polygon = [&](std::vector<int> points,
                           std::vector<Vec3> normals,
                           const Face &f,
                           std::vector<SurfaceUV> parameters = {}) {
    if (f.orientation < 0) {
      std::reverse(points.begin(), points.end());
      std::reverse(normals.begin(), normals.end());
      std::reverse(parameters.begin(), parameters.end());
      for (auto &n : normals) {
        n = n * -1;
      }
    }
    append_polygon(std::move(points), std::move(normals), f, std::move(parameters));
  };
  const auto sample_spline_face = [&](const Face &face,
                                       const RationalBSplineSurface &spline,
                                       const auto &append_point,
                                       const auto &append_face,
                                       std::string *message) {
    const auto &rectangles = std::as_const(spline_rectangles);
    const auto rectangle = rectangles.find(face.id);
    if (rectangle != rectangles.end() &&
        tessellate_spline_rectangle(face,
                                    rectangle->second,
                                    spline,
                                    edges,
                                    paths,
                                    edge_parameters,
                                    calculate_normals,
                                    append_point,
                                    append_face))
    {
      return true;
    }
    const SurfaceDomain domain{{spline.u_knots[spline.u_degree], spline.v_knots[spline.v_degree]},
                               {spline.u_knots[spline.u_count], spline.v_knots[spline.v_count]}};
    const detail::SurfaceSampler surface_sampler(spline, message);
    const auto sample = [&](SurfaceUV uv) {
      return surface_sampler.sample(uv[0], uv[1], message);
    };
    const auto &counts = std::as_const(round_segments);
    const auto count = counts.find(face.id);
    return tessellate_mapped_face(face,
                                  domain,
                                  sample,
                                  edges,
                                  paths,
                                  edge_parameters,
                                  count == counts.end() ? spline_resolution : count->second,
                                  calculate_normals,
                                  append_point,
                                  append_face,
                                  message,
                                  /*cone_angle_step=*/0,
                                  /*prefer_grid=*/true,
                                  spline_resolution == 1 ? &*boundary_face_owners : nullptr);
  };
  struct SplineFaceSamples {
    struct Polygon {
      std::vector<int> points;
      std::vector<Vec3> normals;
      std::vector<SurfaceUV> parameters;
    };
    size_t face_index;
    std::vector<Vec3> points;
    std::vector<Polygon> polygons;
    std::string error;
    bool complete = false;
  };
  // Each chart has its own interior and shares the already computed spatial rim.
  // Sample them independently and append by source face order for stable indices.
  std::vector<SplineFaceSamples> spline_faces;
  if (!cache && BLI_task_scheduler_num_threads() > 1) {
    constexpr size_t max_buffered_faces = 128;
    for (size_t i = 0; i < model.faces.size(); ++i) {
      if (surfaces.at(model.faces[i].surface)->kind == SurfaceKind::BSpline) {
        spline_faces.push_back({i});
        if (spline_faces.size() > max_buffered_faces) {
          spline_faces.clear();
          break;
        }
      }
    }
    if (spline_faces.size() < 8) {
      spline_faces.clear();
    }
    threading::parallel_for(IndexRange(spline_faces.size()), 1, [&](IndexRange range) {
      for (const int64_t i : range) {
        SplineFaceSamples &result = spline_faces[i];
        const Face &face = model.faces[result.face_index];
        const auto &spline = *surfaces.at(face.surface)->spline;
        const auto append_point = [&](Vec3 p, Id) {
          result.points.push_back(p);
          return -int(result.points.size());
        };
        const auto append_face = [&](std::vector<int> points,
                                     std::vector<Vec3> normals,
                                     const Face &,
                                     std::vector<SurfaceUV> parameters) {
          result.polygons.push_back(
              {std::move(points), std::move(normals), std::move(parameters)});
        };
        result.complete = sample_spline_face(
            face, spline, append_point, append_face, &result.error);
      }
    });
  }
  auto next_spline = spline_faces.begin();
  for (const auto &f : model.faces) {
    const auto &s = *surfaces.at(f.surface);
    bool compact_cylinder = false;
    if (s.kind == SurfaceKind::Cylinder && f.outer.size() == 4 && f.holes.empty()) {
      const Edge &a = *edges.at(f.outer[0].edge), &b = *edges.at(f.outer[2].edge);
      const Curve &ca = *curves.at(a.curve), &cb = *curves.at(b.curve);
      // The compact strip uses only the endpoints of its side edges.
      // Use the chart triangulation when an adjacent face shares more samples.
      compact_cylinder = ca.kind == CurveKind::Conic && cb.kind == CurveKind::Conic &&
                         !extra_samples.contains(a.id) && !extra_samples.contains(b.id) &&
                         paths.at(f.outer[1].edge).size() == 2 &&
                         paths.at(f.outer[3].edge).size() == 2;
      const Vec3 vw = cross(s.v, s.w), wu = cross(s.w, s.u), uv = cross(s.u, s.v);
      const double det = dot(s.u, vw);
      for (double fraction : {0., .25, .5, .75, 1.}) {
        if (!compact_cylinder) break;
        const double ta = a.start + (a.end - a.start) *
                                          (f.outer[0].reversed ? 1 - fraction : fraction);
        const double tb = b.start + (b.end - b.start) *
                                          (f.outer[2].reversed ? fraction : 1 - fraction);
        const Vec3 pa = evaluate(ca, ta), pb = evaluate(cb, tb), delta = pb - pa;
        compact_cylinder = std::abs(dot(delta, vw) / det) <= 1e-8 &&
                           std::abs(dot(delta, wu) / det) <= 1e-8 &&
                           dot(delta, uv) / det > 0;
      }
    }
    if (s.kind == SurfaceKind::BSpline) {
      const auto &spline = *s.spline;
      std::optional<SplineDisplayCache::Patch> patch;
      bool sampled = false;
      if (cache) {
        patch = spline_display_patch(f,
                                     s,
                                     edges,
                                     paths,
                                     edge_parameters,
                                     mesh,
                                     spline_resolution == 1 ? &*boundary_face_owners : nullptr);
        if (previous) {
          const auto old = previous->patches.find(f.id);
          if (old != previous->patches.end() && patch->same_sampling(old->second)) {
            if (deferred_triangles) {
              /* A density trial only needs the triangle count. This patch already passed
               * the usual exact rim, support, orientation and incidence checks. Its interior
               * points are private to this patch. Never publish this partial display. */
              for (size_t i = old->second.first_polygon; i < old->second.last_polygon; ++i) {
                *deferred_triangles += std::max(0, int(previous->samples->polygons[i].size()) - 2);
              }
            }
            else {
              replay_spline_display_patch(
                  old->second, *patch, *previous->samples, cached_points, f, point, append_polygon);
            }
            sampled = true;
          }
        }
      }
      if (next_spline != spline_faces.end()) {
        SplineFaceSamples &result = *next_spline++;
        if (!result.complete) {
          if (error) {
            *error = std::move(result.error);
          }
          return {};
        }
        const int first_point = int(mesh.positions.size());
        for (const Vec3 &p : result.points) {
          point(p, 0);
        }
        for (auto &face : result.polygons) {
          for (int &index : face.points) {
            if (index < 0) {
              index = first_point - index - 1;
            }
          }
          polygon(std::move(face.points), std::move(face.normals), f, std::move(face.parameters));
        }
        sampled = true;
      }
      if (!sampled && !sample_spline_face(f, spline, point, polygon, error)) {
        return {};
      }
      if (patch) {
        patch->last_point = mesh.positions.size();
        patch->last_polygon = mesh.polygons.size();
        cache->patches.emplace(f.id, std::move(*patch));
      }
    }
    else if (s.kind == SurfaceKind::Plane) {
      std::vector<int> boundary;
      for (const auto &use : f.outer) {
        const auto &path = paths.at(use.edge);
        for (size_t i = 0; i + 1 < path.size(); i++)
          boundary.push_back(path[use.reversed ? path.size() - 1 - i : i]);
      }
      if (boundary.size() < 3) {
        if (error)
          *error = "A planar face needs a nondegenerate boundary";
        return {};
      }
      const Vec3 normal = calculate_normals ? cross(s.u, s.v) / length(cross(s.u, s.v)) :
                                              Vec3{};
      if (f.holes.empty()) {
        polygon(boundary, std::vector<Vec3>(calculate_normals ? boundary.size() : 0, normal), f);
      }
      else {
        Vec3 support_normal = cross(s.u, s.v) / length(cross(s.u, s.v));
        const Vec3 anchor = mesh.positions[boundary.front()];
        double winding = 0;
        for (size_t i = 0; i < boundary.size(); ++i) {
          const Vec3 a = mesh.positions[boundary[i]] - anchor;
          const Vec3 b = mesh.positions[boundary[(i + 1) % boundary.size()]] - anchor;
          winding += dot(cross(a, b), support_normal);
        }
        // The triangulator orients every outer loop to its supplied normal.
        // Use the stored traversal, which can oppose the plane's own basis.
        if (winding < 0) {
          support_normal = support_normal * -1;
        }
        const auto append_samples = [&](std::vector<int> &ring, Id edge_id, bool reversed) {
          const auto &path = paths.at(edge_id);
          for (size_t i = 0; i + 1 < path.size(); ++i) {
            ring.push_back(path[reversed ? path.size() - 1 - i : i]);
          }
        };
        std::vector<std::vector<int>> rings;
        const auto contacts = detail::touching_trim_vertices(f, edges);
        if (contacts.empty()) {
          rings.push_back(std::move(boundary));
          for (const auto &hole : f.holes) {
            auto &ring = rings.emplace_back();
            for (const Coedge &use : hole) {
              append_samples(ring, use.edge, use.reversed);
            }
          }
        }
        else {
          if (!source_vertices) source_vertices.emplace(model.vertices);
          try {
            // Walk through the existing contact before adding any display
            // bridges. A bridge between touching rings can reuse a trim edge.
            const auto walks = detail::planar_material_border_walks(
                f, s, edges, curves, *source_vertices, contacts);
            for (const auto &walk : walks) {
              auto &ring = rings.emplace_back();
              for (const UVArcUse &use : walk) {
                append_samples(ring, use.arc, use.reversed);
              }
            }
          }
          catch (const std::exception &failure) {
            if (error) *error = failure.what();
            return {};
          }
        }
        auto triangles = triangulate_display_loops(rings, mesh.positions, support_normal);
        const auto refined = refined_planar_rims.find(f.id);
        if (!triangles && refined != refined_planar_rims.end()) {
          triangles = triangulate_close_planar_rim(
              std::move(rings), mesh.positions, refined->second->origin, support_normal);
        }
        if (!triangles) {
          retry_planar_rims = !refine_planar_rims && contacts.empty() &&
                              planar_conic_outline(f, edges, curves);
          if (error) *error = "Planar face inner loops could not be tessellated for display";
          return {};
        }
        for (const auto &triangle : *triangles)
          polygon({triangle[0],triangle[1],triangle[2]},
                  std::vector<Vec3>(calculate_normals ? 3 : 0, support_normal), f);
      }
    }
    else if (s.kind == SurfaceKind::Ruled) {
      auto oriented = [&](const Coedge &use, bool reverse) {
        auto path = paths.at(use.edge);
        if (use.reversed != reverse)
          std::reverse(path.begin(), path.end());
        return path;
      };
      const auto first = oriented(f.outer[0], false), last = oriented(f.outer[2], true),
                 left = oriented(f.outer[3], true), right = oriented(f.outer[1], false);
      if (first.size() != last.size() || left.size() != right.size()) {
        if (error)
          *error = "Ruled fillet boundary samples do not agree";
        return {};
      }
      const Curve &a = *curves.at(s.curve), &b = *curves.at(s.other_curve);
      const int rows = first.size() - 1, columns = left.size() - 1;
      std::vector<std::vector<int>> grid(rows + 1, std::vector<int>(columns + 1));
      for (int i = 0; i <= rows; ++i)
        for (int j = 0; j <= columns; ++j) {
          if (i == 0)
            grid[i][j] = left[j];
          else if (i == rows)
            grid[i][j] = right[j];
          else if (j == 0)
            grid[i][j] = first[i];
          else if (j == columns)
            grid[i][j] = last[i];
          else
            grid[i][j] = point(
                evaluate_ruled(
                    s, a, b, s.start + (s.end - s.start) * double(i) / rows, double(j) / columns),
                0);
        }
      for (int i = 0; i < rows; ++i)
        for (int j = 0; j < columns; ++j) {
          std::vector<int> points;
          std::vector<Vec3> normals;
          for (const auto &[r, c] : {std::pair{i, j},
                                     std::pair{i + 1, j},
                                     std::pair{i + 1, j + 1},
                                     std::pair{i, j + 1}})
          {
            Vec3 n = calculate_normals ?
                         ruled_normal(s, a, b, s.start + (s.end - s.start) * double(r) / rows,
                                      double(c) / columns) : Vec3{0, 0, 1};
            if (!(length(n) > 0)) {
              if (error)
                *error = "Degenerate ruled fillet tangent frame";
              return {};
            }
            points.push_back(grid[r][c]);
            if (calculate_normals)
              normals.push_back(n / length(n));
          }
          polygon(std::move(points), std::move(normals), f);
        }
    }
    else if (s.kind == SurfaceKind::Cone) {
      const Curve &base = *curves.at(s.curve);
      if (const auto domain = conical_trim_domain(f, edges)) {
        const auto sample = [&](SurfaceUV uv) -> std::optional<SurfaceSample> {
          return SurfaceSample{evaluate_cone(s, base, uv[0], uv[1]),
                               tangent(base, uv[0]) * (1 - uv[1]),
                               s.origin - evaluate(base, uv[0])};
        };
        if (!tessellate_mapped_face(f, *domain, sample, edges, paths, edge_parameters,
                                     spline_resolution, calculate_normals, point, polygon, error,
                                     cone_angle_step))
        {
          return {};
        }
        continue;
      }
      auto oriented = [&](const Coedge &use) {
        auto path = paths.at(use.edge);
        if (use.reversed)
          std::reverse(path.begin(), path.end());
        return path;
      };
      const auto base_path = oriented(f.outer[0]);
      const bool intrinsic_base = edges.at(f.outer[0].edge)->curve == s.curve;
      const auto frame = detail::ConeFrame::from(base, s.origin);
      if (!frame || base_path.size() < 2) {
        if (error) *error = "Cone has invalid display trims";
        return {};
      }
      const double sweep = std::abs(s.end - s.start);
      const double sense = s.end > s.start ? 1 : -1;
      const auto angle = [&](int index) {
        const Vec3 p = frame->local(mesh.positions[index] - s.origin);
        return std::atan2(p.y, p.x);
      };
      const auto rim_angles = [&](const std::vector<int> &path) {
        std::vector<double> angles(path.size());
        angles.back() = sweep;
        for (size_t i = 1; i + 1 < path.size(); ++i) {
          constexpr double tau = 2 * std::numbers::pi;
          const double t = std::remainder(sense * (angle(path[i]) - s.start), tau);
          angles[i] = t < 0 ? t + tau : t;
          if (!(angles[i] > angles[i - 1] && angles[i] < sweep)) {
            return std::vector<double>{};
          }
        }
        return angles;
      };
      const auto band = detail::cone_band_border(f, [&](Id id) {
        return detail::cone_rim_kind(curves.at(edges.at(id)->curve)->kind);
      });
      if (band) {
        const auto &lower = base_path;
        auto upper = oriented(band->top);
        std::reverse(upper.begin(), upper.end());
        if (upper.size() < 2) {
          if (error) *error = "Conical band has invalid display trims";
          return {};
        }
        const auto upper_angles = rim_angles(upper);
        const auto lower_angles = intrinsic_base ? std::vector<double>{} : rim_angles(lower);
        if (upper_angles.empty() || (!intrinsic_base && lower_angles.empty())) {
          if (error) *error = "Conical band display samples are out of angular order";
          return {};
        }
        const auto triangle = [&](int a, int b, int c) {
          std::vector<Vec3> normals;
          if (calculate_normals) {
            for (int id : {a, b, c}) {
              const Vec3 n = cone_normal(s, base, angle(id));
              normals.push_back(n * (sense / length(n)));
            }
          }
          polygon({a, b, c}, std::move(normals), f);
        };
        const auto fan = [&](const Coedge *use, int corner) {
          if (!use) {
            return;
          }
          const auto rail = oriented(*use);
          for (size_t i = 1; i < rail.size(); ++i) {
            triangle(rail[i - 1], rail[i], corner);
          }
        };
        // Walk both rims by cone angle. Their curve parameters usually
        // sample different rays. Keep each rim's existing boundary vertices.
        const size_t l = lower.size() - 1, u = upper.size() - 1;
        for (size_t i = 0, j = 0; i < l || j < u;) {
          const bool advance_lower = j == u ||
                                     (i < l && (intrinsic_base ? sweep * double(i + 1) / l :
                                                                  lower_angles[i + 1]) <=
                                                   upper_angles[j + 1]);
          if (i == 0 && j == 0) {
            fan(band->left, advance_lower ? lower[1] : upper[1]);
          }
          else if (advance_lower && i + 1 == l && j == u) {
            fan(band->right, lower[i]);
          }
          else if (!advance_lower && i == l && j + 1 == u) {
            fan(band->right, upper[j]);
          }
          else if (advance_lower) {
            triangle(lower[i], lower[i + 1], upper[j]);
          }
          else {
            triangle(lower[i], upper[j + 1], upper[j]);
          }
          if (advance_lower) {
            ++i;
          }
          else {
            ++j;
          }
        }
        continue;
      }
      const auto apex_path = oriented(f.outer[1]);
      if (base_path.size() < 2 || apex_path.size() < 2 ||
          base_path.back() != apex_path.front())
      {
        if (error)
          *error = "Conical fillet boundaries do not meet";
        return {};
      }
      const int apex = apex_path.back();
      const auto angles = intrinsic_base ? std::vector<double>{} : rim_angles(base_path);
      if (!intrinsic_base && angles.empty()) {
        if (error) *error = "Cone display samples are out of angular order";
        return {};
      }
      for (size_t i = 0; i + 1 < base_path.size(); ++i) {
        const double t0 = s.start + sense *
            (intrinsic_base ? sweep * double(i) / (base_path.size() - 1) : angles[i]);
        const double t1 = s.start + sense *
            (intrinsic_base ? sweep * double(i + 1) / (base_path.size() - 1) : angles[i + 1]);
        const double tm = (t0 + t1) * .5;
        const Vec3 n0 = cone_normal(s, base, t0), n1 = cone_normal(s, base, t1),
                   nm = cone_normal(s, base, tm);
        if (!(length(n0) > 0) || !(length(n1) > 0) || !(length(nm) > 0)) {
          if (error)
            *error = "Degenerate conical fillet normal";
          return {};
        }
        polygon({base_path[i], base_path[i + 1], apex},
                calculate_normals ?
                    std::vector<Vec3>{n0 / length(n0), n1 / length(n1), nm / length(nm)} :
                    std::vector<Vec3>{},
                f);
      }
    }
    else if (s.kind == SurfaceKind::Blend) {
      auto oriented = [&](const Coedge &use, bool reverse) {
        auto path = paths.at(use.edge);
        if (use.reversed != reverse)
          std::reverse(path.begin(), path.end());
        return path;
      };
      const auto side0 = oriented(f.outer.front(), false);
      const auto side1 = oriented(f.outer[f.outer.size() - 2], true);
      const auto top = oriented(f.outer.back(), true);
      const bool collapsed = f.outer.size() == 3;
      const auto bottom = collapsed ? std::vector<int>{} : oriented(f.outer[1], false);
      if (side0.size() != side1.size() || (!collapsed && top.size() != bottom.size())) {
        if (error)
          *error = "Corner blend boundary sampling does not agree";
        return {};
      }
      const int rows = side0.size() - 1, columns = top.size() - 1;
      std::vector<std::vector<int>> grid(rows + 1, std::vector<int>(columns + 1));
      for (int i = 0; i <= rows; ++i)
        for (int j = 0; j <= columns; ++j) {
          if (j == 0)
            grid[i][j] = side0[i];
          else if (j == columns)
            grid[i][j] = side1[i];
          else if (i == 0)
            grid[i][j] = top[j];
          else if (i == rows)
            grid[i][j] = collapsed ? side0.back() : bottom[j];
          else {
            const double theta = s.start + (s.end - s.start) * double(i) / rows,
                         v = s.blend_v_start +
                             (s.blend_v_end - s.blend_v_start) * double(j) / columns;
            grid[i][j] = point(evaluate_blend(s, theta, v), 0);
          }
        }
      for (int i = 0; i < rows; ++i)
        for (int j = 0; j < columns; ++j) {
          std::vector<int> points;
          std::vector<Vec3> normals;
          for (const auto &[r, c] : {std::pair{i, j},
                                     std::pair{i + 1, j},
                                     std::pair{i + 1, j + 1},
                                     std::pair{i, j + 1}})
          {
            if (!points.empty() && points.back() == grid[r][c])
              continue;
            const double theta = s.start + (s.end - s.start) * double(r) / rows,
                         v = s.blend_v_start +
                             (s.blend_v_end - s.blend_v_start) * double(c) / columns;
            Vec3 normal = calculate_normals ?
                              cross(blend_theta_tangent(s, theta, v), blend_v_direction(s, v)) :
                              Vec3{0, 0, 1};
            if (!(length(normal) > 0)) {
              if (error)
                *error = "Degenerate corner blend normal";
              return {};
            }
            points.push_back(grid[r][c]);
            if (calculate_normals)
              normals.push_back(normal / length(normal));
          }
          polygon(std::move(points), std::move(normals), f);
        }
    }
    else if (s.kind == SurfaceKind::Cylinder && !compact_cylinder)
    {
      // Unwrap the trim loops in the cylinder's own (theta, height) chart.
      // Triangles and refinement vertices belong exclusively to display data.
      const Vec3 vw = cross(s.v, s.w), wu = cross(s.w, s.u), uv = cross(s.u, s.v);
      const double det = dot(s.u, vw), period = 2 * std::numbers::pi;
      std::vector<Vec3> parameters;
      std::vector<int> display_indices;
      std::vector<std::vector<int>> rings;
      const std::map<Id, const Curve *> *authored_maps = nullptr;
      double center = 0;
      auto append_ring = [&](const std::vector<Coedge> &uses, bool hole) {
        std::vector<int> ring;
        double previous = 0;
        for (const Coedge &use : uses) {
          const auto &path = paths.at(use.edge);
          for (size_t i = 0; i + 1 < path.size(); ++i) {
            const size_t index = use.reversed ? path.size() - 1 - i : i;
            const int id = path[index];
            const Vec3 p = mesh.positions[id] - s.origin;
            double theta = std::atan2(dot(p, wu) / det, dot(p, vw) / det);
            if (!ring.empty()) theta += period * std::round((previous - theta) / period);
            double height = dot(p, uv) / det;
            if (authored_maps) {
              const Edge &edge = *edges.at(use.edge);
              const auto samples = edge_parameters.find(use.edge);
              const double t = samples == edge_parameters.end() ?
                                   std::lerp(edge.start, edge.end, double(index) / (path.size() - 1)) :
                                   samples->second[index];
              const Vec3 mapped = evaluate(*authored_maps->at(use.edge), t);
              theta = mapped.x + period * std::round((theta - mapped.x) / period);
              height = mapped.y;
              if (!std::isfinite(theta) || !std::isfinite(height)) {
                return false;
              }
            }
            previous = theta;
            ring.push_back(int(parameters.size()));
            parameters.push_back({theta, height, 0});
            display_indices.push_back(id);
          }
        }
        if (ring.size() < 3) return false;
        double mean = 0;
        for (int id : ring) mean += parameters[id].x / ring.size();
        if (hole) {
          const double shift = period * std::round((center - mean) / period);
          for (int id : ring) parameters[id].x += shift;
        }
        else center = mean;
        // A loop winding around the entire cylinder needs an explicit seam
        // connection in topology; do not invent one across the periodic chart.
        if (std::abs(parameters[ring.front()].x - parameters[ring.back()].x) > std::numbers::pi)
          return false;
        rings.push_back(std::move(ring));
        return true;
      };
      const auto contacts = detail::touching_trim_vertices(f, edges);
      const auto walks = detail::mapped_material_border_walks(f, edges, contacts, &model);
      const auto build_rings = [&]() {
        parameters.clear();
        display_indices.clear();
        rings.clear();
        if (walks) {
          for (const auto &walk : *walks) {
            std::vector<Coedge> boundary;
            boundary.reserve(walk.size());
            for (const UVArcUse &use : walk) {
              boundary.push_back({use.arc, use.reversed});
            }
            if (!append_ring(boundary, !rings.empty())) {
              return false;
            }
          }
          return true;
        }
        return append_ring(f.outer, false) &&
               std::all_of(f.holes.begin(), f.holes.end(), [&](const auto &hole) {
                 return append_ring(hole, true);
               });
      };
      if (!build_rings()) {
        if (error) *error = "Cylindrical trim loop needs a valid periodic chart";
        return {};
      }
      auto triangles = triangulate_display_loops(
          rings, parameters, {0, 0, 1}, DisplayEarOrder::ShortestAngular);
      if (!triangles) {
        // Inverse projection of the mesh samples can erase a narrow gap.
        // The original per-edge chart gives exact coordinates to the
        // orientation predicate while retaining the same spatial indices.
        std::map<Id, const Curve *> maps;
        const auto add_maps = [&](const auto &loop) {
          return std::all_of(loop.begin(), loop.end(), [&](const Coedge &use) {
            return use.parameter_curve &&
                   maps.emplace(use.edge, use.parameter_curve.get()).second;
          });
        };
        if (add_maps(f.outer) && std::all_of(f.holes.begin(), f.holes.end(), add_maps)) {
          authored_maps = &maps;
          if (build_rings()) {
            triangles = triangulate_display_loops(
                rings, parameters, {0, 0, 1}, DisplayEarOrder::ShortestAngular, true);
          }
        }
      }
      if (!triangles) {
        if (error) *error = "Cylindrical face trim loops could not be tessellated";
        return {};
      }
      double step = period / std::max(4, segments);
      ensure_boundary_owners();
      std::set<std::pair<int, int>> boundary_segments;
      // Retain boundary samples shared with neighboring faces. A rational arc
      // need not advance uniformly in theta under its native parameterization.
      for (const auto &ring : rings) {
        for (size_t i = 0; i < ring.size(); ++i) {
          const int a = ring[i], b = ring[(i + 1) % ring.size()];
          step = std::max(step, std::abs(parameters[a].x - parameters[b].x));
          boundary_segments.emplace(std::minmax(a, b));
        }
      }
      // Adjacent faces can independently draw a chord between the same two
      // sampled trim points. Give that interior edge a face-local midpoint
      // so Blender only joins the actual shared border segments.
      const auto shared_chord = [&](int a, int b) {
        const int first = display_indices[a], second = display_indices[b];
        if (size_t(first) >= boundary_sample_count || size_t(second) >= boundary_sample_count ||
            boundary_segments.contains(std::minmax(a, b)))
        {
          return false;
        }
        const auto &owners = (*boundary_face_owners)[second];
        return std::ranges::any_of((*boundary_face_owners)[first], [&](Id owner) {
          return owner != f.id && std::ranges::find(owners, owner) != owners.end();
        });
      };
      std::unordered_map<std::pair<int, int>, int, DisplayEdgeHash> midpoints;
      size_t cursor = 0;
      while (cursor < triangles->size()) {
        const auto tri = (*triangles)[cursor++];
        // A touching trim can visit one native display vertex twice in its
        // chart. A triangle spanning those two occurrences collapses in the
        // preview. Refining it would turn the collapsed side into a shared
        // edge with duplicate face incidences.
        if (display_indices[tri[0]] == display_indices[tri[1]] ||
            display_indices[tri[1]] == display_indices[tri[2]] ||
            display_indices[tri[2]] == display_indices[tri[0]])
        {
          continue;
        }
        int longest = 0;
        bool split_chord = false;
        for (int i = 0; i < 3; ++i) {
          if (shared_chord(tri[i], tri[(i + 1) % 3])) {
            longest = i;
            split_chord = true;
            break;
          }
          if (std::abs(parameters[tri[i]].x - parameters[tri[(i + 1) % 3]].x) >
              std::abs(parameters[tri[longest]].x - parameters[tri[(longest + 1) % 3]].x))
          {
            longest = i;
          }
        }
        const int a = tri[longest], b = tri[(longest + 1) % 3], c = tri[(longest + 2) % 3];
        if (split_chord || std::abs(parameters[a].x - parameters[b].x) > step * (1 + 1e-10)) {
          if (triangles->size() > 1000000) {
            if (error) *error = "Cylindrical display refinement exceeded its geometry budget";
            return {};
          }
          const std::pair<int, int> key = std::minmax(a, b);
          auto [it, added] = midpoints.emplace(key, int(parameters.size()));
          if (added) {
            const Vec3 q = (parameters[a] + parameters[b]) / 2;
            parameters.push_back(q);
            display_indices.push_back(point(s.origin + s.u * std::cos(q.x) +
                                                   s.v * std::sin(q.x) + s.w * q.y, 0));
          }
          const int mid = it->second;
          triangles->push_back({a, mid, c});
          triangles->push_back({mid, b, c});
          continue;
        }
        std::vector<Vec3> normals;
        std::vector<int> points;
        for (int id : tri) {
          points.push_back(display_indices[id]);
          if (calculate_normals) {
            const double theta = parameters[id].x;
            Vec3 normal = cross(s.u * -std::sin(theta) + s.v * std::cos(theta), s.w);
            normals.push_back(normal / length(normal));
          }
        }
        polygon(std::move(points), std::move(normals), f);
      }
    }
    else if (s.kind == SurfaceKind::Sphere) {
      if (const auto domain = spherical_trim_domain(f, edges)) {
        const auto sample = [&](SurfaceUV uv) -> std::optional<SurfaceSample> {
          return evaluate_sphere_chart(s, uv);
        };
        if (!tessellate_mapped_face(f, *domain, sample, edges, paths, edge_parameters,
                                   spline_resolution, calculate_normals, point, polygon, error))
        {
          return {};
        }
        continue;
      }
      if ((f.outer.size() != 3 && f.outer.size() != 4) || !f.holes.empty()) {
        if (error) {
          *error = "Spherical display requires triangular or quadrilateral patches";
        }
        return {};
      }
      const double det = dot(s.u, cross(s.v, s.w));
      auto local = [&](Vec3 p) {
        p = p - s.origin;
        return Vec3{dot(p, cross(s.v, s.w)) / det,
                    dot(p, cross(s.w, s.u)) / det,
                    dot(p, cross(s.u, s.v)) / det};
      };
      auto normal = [&](Vec3 q) {
        if (!calculate_normals)
          return Vec3{};
        Vec3 n = (cross(s.v, s.w) * q.x + cross(s.w, s.u) * q.y + cross(s.u, s.v) * q.z) /
                 std::abs(det);
        return n / length(n);
      };
      const auto sphere_parameters = [&](const std::vector<int> &points) {
        Vec3 radial{};
        for (int id : points) {
          radial = radial + local(mesh.positions[id]);
        }
        const double chart_angle = std::atan2(radial.y, radial.x);
        std::vector<SurfaceUV> parameters;
        parameters.reserve(points.size());
        for (int id : points) {
          const Vec3 q = local(mesh.positions[id]);
          const double radius = std::hypot(q.x, q.y);
          const double angle = radius > 64 * std::numeric_limits<double>::epsilon() ?
                                   std::atan2(q.y, q.x) : chart_angle;
          parameters.push_back({angle, std::atan2(q.z, radius)});
        }
        return parameters;
      };
      std::vector<int> boundary;
      for (const Coedge &use : f.outer) {
        const auto &path = paths.at(use.edge);
        for (size_t i = 0; i + 1 < path.size(); ++i)
          boundary.push_back(path[use.reversed ? path.size() - 1 - i : i]);
      }
      Vec3 center;
      for (int id : boundary)
        center = center + local(mesh.positions[id]);
      center = center / length(center);
      /* A fillet may already be split into hundreds of small spherical source
       * patches. Sampling every patch like a complete corner multiplies the
       * display density with each source subdivision. Scale interior sampling
       * by this patch's angular extent; shared boundary samples stay unchanged. */
      double extent = 0;
      for (int id : boundary) {
        Vec3 q = local(mesh.positions[id]);
        q = q / length(q);
        extent = std::max(extent, std::acos(std::clamp(dot(center, q), -1.0, 1.0)));
      }
      const int rings = std::max(1, int(std::ceil(extent * segments / (2 * std::numbers::pi))));
      if (log_breakdown) {
        sphere_patch_histogram[{rings, int(boundary.size())}]++;
      }
      /* Small analytic patches already subdivide the corner surface. Keep the
       * sampled boundary as one smooth display polygon instead of adding a center
       * vertex and fanning the patch into several display triangles. */
      if (rings == 1) {
        std::vector<Vec3> normals;
        normals.reserve(boundary.size());
        for (int id : boundary)
          if (calculate_normals)
            normals.push_back(normal(local(mesh.positions[id])));
        polygon(boundary, std::move(normals), f, sphere_parameters(boundary));
        continue;
      }
      const int center_id = point(s.origin + s.u * center.x + s.v * center.y + s.w * center.z, 0);
      std::vector<int> previous(boundary.size(), center_id);
      for (int ring = 1; ring <= rings; ++ring) {
        std::vector<int> current;
        for (int id : boundary) {
          if (ring == rings) {
            current.push_back(id);
            continue;
          }
          Vec3 q = center * (1 - double(ring) / rings) +
                   local(mesh.positions[id]) * (double(ring) / rings);
          q = q / length(q);
          current.push_back(point(s.origin + s.u * q.x + s.v * q.y + s.w * q.z, 0));
        }
        for (size_t i = 0; i < boundary.size(); ++i) {
          const size_t j = (i + 1) % boundary.size();
          std::vector<int> points = ring == 1 ?
                                        std::vector<int>{center_id, current[i], current[j]} :
                                        std::vector<int>{
                                            previous[i], current[i], current[j], previous[j]};
          std::vector<Vec3> normals;
          for (int id : points)
            if (calculate_normals)
              normals.push_back(normal(local(mesh.positions[id])));
          auto parameters = sphere_parameters(points);
          polygon(std::move(points), std::move(normals), f, std::move(parameters));
        }
        previous = std::move(current);
      }
    }
    else {
      if (f.outer.size() != 4 || !f.holes.empty()) {
        if (error)
          *error = "An extrusion wall needs its four analytic boundary uses";
        return {};
      }
      auto bottom = paths.at(f.outer[0].edge);
      auto top = paths.at(f.outer[2].edge);
      if (s.kind == SurfaceKind::Cylinder) {
        if (f.outer[0].reversed)
          std::reverse(bottom.begin(), bottom.end());
        if (!f.outer[2].reversed)
          std::reverse(top.begin(), top.end());
      }
      const auto &e = *edges.at(f.outer[0].edge);
      const auto &c = *curves.at(s.kind == SurfaceKind::Cylinder ? e.curve : s.curve);
      if (bottom.size() != top.size()) {
        if (error)
          *error = "Extrusion boundary parameterizations do not agree";
        return {};
      }
      const auto parameters = edge_parameters.find(e.id);
      for (size_t i = 0; i + 1 < bottom.size(); i++) {
        std::vector<Vec3> normals;
        for (size_t j : {i, i + 1, i + 1, i}) {
          const bool reversed = s.kind == SurfaceKind::Cylinder && f.outer[0].reversed;
          const double fraction = double(j) / (bottom.size() - 1);
          const double t = parameters != edge_parameters.end() ?
                               parameters->second[reversed ? bottom.size() - j - 1 : j] :
                               e.start + (e.end - e.start) * (reversed ? 1 - fraction : fraction);
          Vec3 n = calculate_normals ?
                       cross(tangent(c, t) * ((reversed ? -1 : 1) * (e.end - e.start)),
                             s.kind == SurfaceKind::Cylinder ? s.w : s.u) :
                       Vec3{0, 0, 1};
          double size = length(n);
          /* A curved wall can meet a rail tangentially at an endpoint. The
           * surface normal there is its one-sided limit, not a missing face. */
          const Vec3 sweep = s.kind == SurfaceKind::Cylinder ? s.w : s.u;
          if (calculate_normals &&
              size <= 1e-12 * length(tangent(c, t)) * std::abs(e.end - e.start) * length(sweep) &&
              (j == 0 || j + 1 == bottom.size()))
          {
            const double inside = fraction == 0 ? 1e-6 : 1 - 1e-6;
            const double limit_t = e.start + (e.end - e.start) * (reversed ? 1 - inside : inside);
            n = cross(tangent(c, limit_t) * ((reversed ? -1 : 1) * (e.end - e.start)), sweep);
            size = length(n);
          }
          if (!(size > 0)) {
            if (error)
              *error = "Degenerate extrusion wall normal";
            return {};
          }
          if (calculate_normals)
            normals.push_back(n / size);
        }
        polygon({bottom[i], bottom[i + 1], top[i + 1], top[i]}, std::move(normals), f);
      }
    }
  }
  if (log_breakdown) {
    static constexpr const char *kind_names[] = {
        "plane", "extrusion", "sphere", "cylinder", "blend", "ruled", "cone", "spline"};
    fprintf(stderr, "SOLID_TESSELLATION_BREAKDOWN");
    for (size_t i = 0; i < source_faces_by_kind.size(); ++i) {
      fprintf(stderr,
              " %s_source=%zu %s_display=%zu",
              kind_names[i],
              source_faces_by_kind[i],
              kind_names[i],
              display_faces_by_kind[i]);
    }
    fprintf(stderr, "\n");
    if (!sphere_patch_histogram.empty()) {
      fprintf(stderr, "SOLID_SPHERE_PATCH_HISTOGRAM");
      for (const auto &[key, count] : sphere_patch_histogram) {
        fprintf(stderr,
                " rings_%d_boundary_%d=%zu",
                key.first,
                key.second,
                count);
      }
      fprintf(stderr, "\n");
    }
  }
  return mesh;
}

static std::optional<DisplayMesh> tessellate_checked(const Model &model,
                                                      int segments,
                                                      std::string *error,
                                                      bool calculate_normals,
                                                      const SplineDisplayCache *previous = nullptr,
                                                      SplineDisplayCache *cache = nullptr,
                                                      bool adaptive = true,
                                                      bool budgeted = false,
                                                      int *deferred_triangles = nullptr,
                                                      const std::unordered_map<Id, int> *line_sample_counts = nullptr)
{
  bool retry = false;
  std::string message;
  auto mesh = tessellate_impl(
      model, segments, &message, calculate_normals, false, retry, previous, cache, adaptive, budgeted,
      deferred_triangles, line_sample_counts);
  if (!mesh && retry) {
    mesh = tessellate_impl(
        model, segments, &message, calculate_normals, true, retry, previous, cache, adaptive, budgeted,
        deferred_triangles, line_sample_counts);
  }
  if (!mesh && error) {
    *error = std::move(message);
  }
  return mesh;
}

std::optional<DisplayMesh> tessellate(const Model &model, int segments,
                                      std::string *error, bool calculate_normals)
{
  if (!validate_source(model, error))
    return {};
  return tessellate_checked(model, segments, error, calculate_normals);
}

std::optional<DisplayMesh> tessellate(const ValidatedModel &model, int segments,
                                      std::string *error, bool calculate_normals)
{
  return tessellate_checked(model.model(), segments, error, calculate_normals);
}

static int detail_segments(const ValidatedModel &model, const int percent)
{
  const auto &surfaces = model.model().surfaces;
  const bool sphere = std::any_of(surfaces.begin(), surfaces.end(), [](const Surface &s) {
    return s.kind == SurfaceKind::Sphere;
  });
  int segments = ((sphere ? 128 : 64) * percent + 50) / 100;
  /* Keep the analytic patch boundaries, using a single span per short trim at Low. */
  if (percent <= 25) {
    segments = sphere ? 12 : 6;
  }
  else if (percent < 100 && !sphere &&
      std::any_of(surfaces.begin(), surfaces.end(), [](const Surface &s) {
        return s.kind == SurfaceKind::BSpline;
      }))
  {
    segments = 8;
  }
  return segments;
}

static int count_display_triangles(const DisplayMesh &display)
{
  int count = 0;
  for (const auto &polygon : display.polygons) {
    count += std::max(0, int(polygon.size()) - 2);
  }
  return count;
}

template<typename Sample, typename Count = decltype(&count_display_triangles)>
static auto choose_display_density(const ValidatedModel &model, int percent, int target,
                                   int reference_triangles, const Sample &sample,
                                   Count count_triangles = count_display_triangles,
                                   BudgetDisplayCache *record = nullptr)
{
  if (percent > 0) {
    const int segments = detail_segments(model, percent);
    auto display = sample(segments, 0);
    return !display && segments < 8 ? sample(8, 0) : display;
  }
  // Refinement grows approximately quadratically. Measure actual triangles after each
  // pass, including n-gons, since trims, minimum ring counts and planar faces vary.
  int lo = 6, hi = 256;
  int segments = std::clamp(int(std::round(64 * std::sqrt(double(target) /
                              std::max(1, reference_triangles)))), lo, hi);
  decltype(sample(segments, 0)) best;
  int best_error = std::numeric_limits<int>::max();
  for (int pass = 0; pass < BudgetDisplayCache::max_passes && lo <= hi; ++pass) {
    auto display = sample(segments, pass);
    if (!display) {
      if (segments < 8 && hi >= 8) {
        segments = lo = 8;
        continue;
      }
      break;
    }
    const int count = count_triangles(*display);
    if (record) {
      record->measurements[pass] = {segments, count};
    }
    const int error = std::abs(target - count);
    if (error < best_error) {
      best_error = error;
      best = std::move(display);
      if (record) {
        record->chosen = pass;
      }
    }
    if (error <= target / 20 || count == 0) {
      break;
    }
    if (count > target) {
      hi = segments - 1;
    }
    else {
      lo = segments + 1;
    }
    if (lo > hi) {
      break;
    }
    segments = std::clamp(int(std::round(segments * std::sqrt(double(target) / count))), lo, hi);
  }
  return best;
}

std::optional<DisplayMesh> tessellate_detail(const ValidatedModel &model,
                                             const int percent,
                                             const bool calculate_normals)
{
  return choose_display_density(model, percent, 0, 0, [&](int segments, int) {
    return tessellate_checked(
        model.model(), segments, nullptr, calculate_normals, nullptr, nullptr, true, true);
  });
}

std::optional<DisplayMesh> tessellate_budget(const ValidatedModel &model,
                                             const int target,
                                             const bool adaptive,
                                             const bool calculate_normals,
                                             const int reference_triangles)
{
  return choose_display_density(model, 0, target, reference_triangles, [&](int segments, int) {
    return tessellate_checked(
        model.model(), segments, nullptr, calculate_normals, nullptr, nullptr, adaptive, true);
  });
}

std::shared_ptr<const DisplayMesh> tessellate_budget_preview(
    const ValidatedModel &model, int percent, int target, bool adaptive,
    bool calculate_normals, int reference_triangles, BudgetDisplayCache &cache)
{
  int used = 0;
  const auto saved = cache.passes;
  const int previous_winner = cache.chosen;
  struct Trial {
    std::shared_ptr<const DisplayMesh> display;
    int triangles;
  };
  const auto evaluate = [&](int segments, int pass, bool measure_only) -> std::optional<Trial> {
    used = std::max(used, pass + 1);
    auto &slot = cache.passes[pass];
    /* The search can visit the same grid at a different pass after an edit.
     * Reuse only the identical model at the identical requested settings.
     * For patch replay the effective spline grid and each actual rim must
     * match. Adaptive passes also depend on the unrounded angular step. */
    const int resolution = std::clamp(segments / 4, 1, 64);
    const SplineDisplayCache *previous = nullptr;
    int best = -1;
    const auto consider = [&](const auto &candidate) {
      if (!candidate || candidate->budget_adaptive != adaptive ||
          candidate->samples->has_analytic_normals != calculate_normals ||
          candidate->resolution != resolution)
      {
        return;
      }
      const bool exact = candidate->budget_segments == segments;
      const bool same_model = candidate->budget_source.lock() == model.shared_model();
      if (same_model && exact) {
        slot = candidate;
        best = 4;
        return;
      }
      /* Minimum-density patch keys include all neighboring face IDs. */
      if (adaptive && !exact) {
        return;
      }
      const int score = 2 * int(same_model) + int(exact);
      if (score > best) {
        previous = candidate.get();
        best = score;
      }
    };
    for (int i = 0; i < pass && best < 4; i++) {
      consider(cache.passes[i]);
    }
    for (const auto &candidate : saved) {
      if (best == 4) {
        break;
      }
      consider(candidate);
    }
    if (best == 4) {
      return Trial{slot->samples, count_display_triangles(*slot->samples)};
    }
    int deferred = 0;
    auto next = std::make_shared<SplineDisplayCache>();
    auto display = tessellate_checked(model.model(), segments, nullptr, calculate_normals,
                                       previous, next.get(), adaptive, true,
                                       measure_only && previous ? &deferred : nullptr);
    if (!display) {
      return {};
    }
    const int triangles = percent ? 0 : count_display_triangles(*display);
    if (deferred) {
      /* Preserve the previous complete cache entry. If this trial wins we will materialize
       * its full display using the same sampling controls below. */
      return Trial{nullptr, triangles + deferred};
    }
    auto samples = std::make_shared<const DisplayMesh>(std::move(*display));
    // Avoid retaining large intermediate meshes from high resolution searches.
    if (!next->patches.empty() && samples->polygons.size() <= 200000) {
      next->budget_source = model.shared_model();
      next->budget_segments = segments;
      next->budget_adaptive = adaptive;
      next->samples = samples;
      slot = std::move(next);
    }
    else {
      slot.reset();
    }
    return Trial{std::move(samples), triangles};
  };
  cache.chosen = -1;
  cache.measurements = {};
  auto result = choose_display_density(
      model, percent, target, reference_triangles,
      [&](int segments, int pass) {
        return evaluate(segments, pass, !percent && pass != previous_winner);
      },
      [](const Trial &trial) { return trial.triangles; }, &cache);
  if (result && !result->display) {
    const int pass = cache.chosen;
    result = evaluate(cache.measurements[pass].segments, pass, false);
  }
  for (int i = used; i < BudgetDisplayCache::max_passes; ++i) {
    cache.passes[i].reset();
  }
  return result ? result->display : nullptr;
}

std::shared_ptr<const DisplayMesh> tessellate_preview(
    const ValidatedModel &model,
    std::shared_ptr<const SplineDisplayCache> &cache,
    std::string *error,
    const bool calculate_normals)
{
  auto next = std::make_shared<SplineDisplayCache>();
  auto mesh = tessellate_checked(model.model(), 64, error, calculate_normals, cache.get(), next.get());
  if (!mesh) {
    return nullptr;
  }
  auto samples = std::make_shared<const DisplayMesh>(std::move(*mesh));
  next->samples = samples;
  cache = std::move(next);
  return samples;
}

static void order_display_points(DisplayMesh &result)
{
  // Match a full tessellation's vertex order so saved UVs and materials can
  // be reapplied when Blender rebuilds the display on file load.
  std::vector<int> remap(result.positions.size(), -1);
  std::vector<Vec3> positions;
  std::vector<Id> vertex_sources;
  positions.reserve(result.positions.size());
  vertex_sources.reserve(result.vertex_source.size());
  const auto order_point = [&](int index) {
    if (remap[index] == -1) {
      remap[index] = int(positions.size());
      positions.push_back(result.positions[index]);
      vertex_sources.push_back(result.vertex_source[index]);
    }
  };
  for (size_t i = 0; i < result.vertex_source.size(); ++i) {
    if (result.vertex_source[i]) {
      order_point(int(i));
    }
  }
  for (const auto &edge : result.edges) {
    order_point(edge[0]);
    order_point(edge[1]);
  }
  for (size_t i = 0; i < result.positions.size(); ++i) {
    order_point(int(i));
  }
  result.positions = std::move(positions);
  result.vertex_source = std::move(vertex_sources);
  for (auto &edge : result.edges) {
    edge = {remap[edge[0]], remap[edge[1]]};
  }
  for (auto &polygon : result.polygons) {
    for (int &vertex : polygon) {
      vertex = remap[vertex];
    }
  }
}

std::optional<DisplayMesh> copy_display_components(const Model &source,
                                                    const DisplayMesh &display,
                                                    const DuplicateIds &ids)
{
  if (display.positions.size() > size_t(std::numeric_limits<int>::max() / 2)) {
    return {};
  }
  const std::unordered_map<Id, Id> copied(ids.begin(), ids.end());
  // A partly copied face changes boundary incidence and can require a different sampling layout.
  for (const Face &face : source.faces) {
    const bool copy_face = copied.contains(face.id);
    const auto changes_incidence = [&](const std::vector<Coedge> &loop) {
      return std::any_of(loop.begin(), loop.end(), [&](const Coedge &use) {
        return copied.contains(use.edge) != copy_face;
      });
    };
    if (changes_incidence(face.outer) || std::ranges::any_of(face.holes, changes_incidence)) {
      return {};
    }
  }
  DisplayMesh result = display;
  std::vector<int> points(display.positions.size(), -1);
  const auto copy_point = [&](int i) {
    if (points[i] < 0) {
      const Id id = display.vertex_source[i];
      const auto found = copied.find(id);
      if (id && found == copied.end()) {
        return -1;
      }
      points[i] = int(result.positions.size());
      result.positions.push_back(display.positions[i]);
      result.vertex_source.push_back(id ? found->second : 0);
    }
    return points[i];
  };
  for (size_t i = 0; i < display.vertex_source.size(); ++i) {
    if (copied.contains(display.vertex_source[i])) {
      copy_point(int(i));
    }
  }
  std::vector<bool> on_copied_face(display.positions.size(), false);
  for (size_t i = 0; i < display.polygons.size(); ++i) {
    const auto patch = copied.find(display.face_patch[i]);
    if (patch == copied.end()) {
      continue;
    }
    const auto group = copied.find(display.face_source[i]);
    if (group == copied.end()) {
      return {};
    }
    std::vector<int> polygon;
    polygon.reserve(display.polygons[i].size());
    for (const int point : display.polygons[i]) {
      on_copied_face[point] = true;
      const int copy = copy_point(point);
      if (copy < 0) {
        return {};
      }
      polygon.push_back(copy);
    }
    result.polygons.push_back(std::move(polygon));
    result.face_source.push_back(group->second);
    result.face_patch.push_back(patch->second);
    result.corner_normals.push_back(display.corner_normals[i]);
    if (!display.corner_parameters.empty()) {
      result.corner_parameters.push_back(display.corner_parameters[i]);
    }
  }
  for (size_t i = 0; i < display.edges.size(); ++i) {
    const Id edge_id = display.edge_source[i];
    const auto found = copied.find(edge_id);
    const auto [first, last] = display.edges[i];
    // Hidden boundaries between two display patches have no selection ID.
    if (found != copied.end() || (!edge_id && on_copied_face[first] && on_copied_face[last])) {
      const int a = copy_point(first), b = copy_point(last);
      if (a < 0 || b < 0) {
        return {};
      }
      result.edges.push_back({a, b});
      result.edge_source.push_back(edge_id ? found->second : 0);
    }
  }
  order_display_points(result);
  return result;
}

std::optional<DisplayMesh> tessellate_appended(const Model &source,
                                               const Model &appended,
                                               const DisplayMesh &samples)
{
  if (source.faces.size() > appended.faces.size()) {
    return {};
  }
  Model patch;
  patch.next_id = appended.next_id;
  patch.faces.assign(appended.faces.begin() + source.faces.size(), appended.faces.end());
  std::unordered_set<Id> rims, supports, curves, vertices;
  for (const Face &face : patch.faces) {
    if (face.group && face.group < source.next_id) {
      return {};  // An existing logical face could change its display IDs.
    }
    supports.insert(face.surface);
    for (const Coedge &use : face.outer) {
      rims.insert(use.edge);
    }
    for (const auto &hole : face.holes) {
      for (const Coedge &use : hole) {
        rims.insert(use.edge);
      }
    }
  }
  for (const Surface &surface : appended.surfaces) {
    if (supports.contains(surface.id)) {
      patch.surfaces.push_back(surface);
      curves.insert(surface.curve);
      curves.insert(surface.other_curve);
    }
  }
  for (const Edge &edge : appended.edges) {
    if (edge.id >= source.next_id || rims.contains(edge.id)) {
      patch.edges.push_back(edge);
      curves.insert(edge.curve);
      vertices.insert(edge.vertices.begin(), edge.vertices.end());
    }
  }
  for (const Curve &curve : appended.curves) {
    if (curves.contains(curve.id)) {
      patch.curves.push_back(curve);
    }
  }
  for (const Vertex &vertex : appended.vertices) {
    if (vertex.id >= source.next_id || vertices.contains(vertex.id)) {
      patch.vertices.push_back(vertex);
    }
  }
  /* A planar wall does not tell us the density of an adjacent spline trim.
   * Reconstruct only straight shared paths and verify every coordinate and source
   * index below. Nonuniform or hidden paths require a full tessellation. */
  std::unordered_map<Id, int> rim_counts;
  const bool straight_walls = !patch.faces.empty() &&
      std::ranges::all_of(patch.faces, [](const Face &f) { return f.holes.empty(); }) &&
      std::ranges::all_of(patch.surfaces, [](const Surface &s) {
        return s.kind == SurfaceKind::Plane;
      }) &&
      std::ranges::all_of(patch.curves, [](const Curve &c) { return c.kind == CurveKind::Line; });
  if (straight_walls) {
    for (const Id id : rims) {
      if (id < source.next_id) {
        rim_counts.emplace(id, 0);
      }
    }
    if (!rim_counts.empty()) {
      for (const Id id : samples.edge_source) {
        if (auto it = rim_counts.find(id); it != rim_counts.end()) {
          ++it->second;
        }
      }
      for (const auto &[id, count] : rim_counts) {
        if (!count) {
          return {};
        }
      }
    }
  }
  const int segments = std::ranges::any_of(source.surfaces, [](const Surface &s) {
    return s.kind == SurfaceKind::Sphere;
  }) ? 128 : 64;
  auto added = tessellate_checked(patch,
                                  segments,
                                  nullptr,
                                  samples.has_analytic_normals,
                                  nullptr,
                                  nullptr,
                                  true,
                                  false,
                                  nullptr,
                                  rim_counts.empty() ? nullptr : &rim_counts);
  if (!added) {
    return {};
  }

  // Join existing edge samples and source vertices by identity. A shared rim with
  // different sample positions or visibility needs a full display rebuild.
  std::unordered_map<Id, int> old_vertices;
  for (size_t i = 0; i < samples.vertex_source.size(); ++i) {
    if (vertices.contains(samples.vertex_source[i])) {
      old_vertices.emplace(samples.vertex_source[i], int(i));
    }
  }
  std::unordered_map<Id, std::vector<std::array<int, 2>>> old_paths;
  for (size_t i = 0; i < samples.edges.size(); ++i) {
    if (rims.contains(samples.edge_source[i])) {
      old_paths[samples.edge_source[i]].push_back(samples.edges[i]);
    }
  }
  std::vector<int> remap(added->positions.size(), -1);
  const auto match_point = [&](int from, int to) {
    if (added->positions[from] != samples.positions[to] ||
        added->vertex_source[from] != samples.vertex_source[to] ||
        (remap[from] != -1 && remap[from] != to))
    {
      return false;
    }
    remap[from] = to;
    return true;
  };
  for (size_t i = 0; i < added->vertex_source.size(); ++i) {
    const Id id = added->vertex_source[i];
    if (id && id < source.next_id) {
      const auto found = old_vertices.find(id);
      if (found == old_vertices.end() || !match_point(int(i), found->second)) {
        return {};
      }
    }
  }
  std::unordered_map<Id, size_t> path_offsets;
  for (size_t i = 0; i < added->edges.size(); ++i) {
    const Id id = added->edge_source[i];
    if (id && id < source.next_id) {
      const auto path = old_paths.find(id);
      const size_t offset = path_offsets[id]++;
      if (path == old_paths.end() || offset >= path->second.size() ||
          !match_point(added->edges[i][0], path->second[offset][0]) ||
          !match_point(added->edges[i][1], path->second[offset][1]))
      {
        return {};
      }
    }
  }
  for (const auto &[id, path] : old_paths) {
    if (path_offsets[id] != path.size()) {
      return {};
    }
  }
  DisplayMesh result = samples;
  for (size_t i = 0; i < remap.size(); ++i) {
    if (remap[i] == -1) {
      remap[i] = int(result.positions.size());
      result.positions.push_back(added->positions[i]);
      result.vertex_source.push_back(added->vertex_source[i]);
    }
  }
  for (size_t i = 0; i < added->edges.size(); ++i) {
    const Id id = added->edge_source[i];
    if (!id || id >= source.next_id) {
      result.edges.push_back({remap[added->edges[i][0]], remap[added->edges[i][1]]});
      result.edge_source.push_back(id);
    }
  }
  if (!added->corner_parameters.empty()) {
    result.corner_parameters.resize(result.polygons.size());
  }
  for (size_t i = 0; i < added->polygons.size(); ++i) {
    for (int &vertex : added->polygons[i]) {
      vertex = remap[vertex];
    }
    result.polygons.push_back(std::move(added->polygons[i]));
    result.corner_normals.push_back(std::move(added->corner_normals[i]));
    result.face_source.push_back(added->face_source[i]);
    result.face_patch.push_back(added->face_patch[i]);
    if (!result.corner_parameters.empty() || !added->corner_parameters.empty()) {
      result.corner_parameters.push_back(added->corner_parameters.empty() ?
                                            std::vector<SurfaceUV>{} :
                                            std::move(added->corner_parameters[i]));
    }
  }

  order_display_points(result);
  return result;
}

std::optional<DisplayMesh> append_budget_preview(const Model &source,
                                                 const ValidatedModel &appended,
                                                 const DisplayMesh &samples,
                                                 const int target,
                                                 int &reference,
                                                 BudgetDisplayCache &cache,
                                                 const DisplayMesh *full_display)
{
  const Model &out = appended.model();
  const IdIndex<Curve> curves(out.curves);
  const IdIndex<Edge> edges(out.edges);
  const IdIndex<Surface> surfaces(out.surfaces);
  for (size_t i = source.edges.size(); i < out.edges.size(); ++i) {
    if (curves.at(out.edges[i].curve)->kind != CurveKind::Line) {
      return {};
    }
  }
  if (source.faces.size() > out.faces.size() || source.edges.size() > out.edges.size()) {
    return {};
  }
  const size_t walls = out.faces.size() - source.faces.size();
  std::unordered_map<Id, int> shared;
  bool touches_existing = false;
  for (size_t i = source.faces.size(); i < out.faces.size(); ++i) {
    const Face &face = out.faces[i];
    if (!face.holes.empty() || face.outer.size() != 4 ||
        surfaces.at(face.surface)->kind != SurfaceKind::Plane) {
      return {};
    }
    for (const Coedge &use : face.outer) {
      const Edge &edge = *edges.at(use.edge);
      if (curves.at(edge.curve)->kind != CurveKind::Line) {
        return {};
      }
      if (edge.id < source.next_id) {
        ++shared[edge.id];
      }
      touches_existing |= edge.vertices[0] < source.next_id || edge.vertices[1] < source.next_id;
    }
  }
  const bool spline_neighbors = touches_existing &&
      std::ranges::any_of(source.surfaces, [](const Surface &s) {
        return s.kind == SurfaceKind::BSpline;
      });
  /* The full-resolution edit cage and the budget trials can have different numbers
   * of samples on the very same straight trim. Each shared interior point contributes
   * one more corner (and therefore one more triangle) per incident planar wall. */
  const auto added_triangles = [&](const DisplayMesh &display) -> std::optional<int> {
    int count = int(walls) * 2;
    if (shared.empty()) {
      return count;
    }
    auto missing = shared;
    for (const Id edge : display.edge_source) {
      const auto found = shared.find(edge);
      if (found != shared.end() && !missing.erase(edge)) {
        count += found->second;
      }
    }
    return missing.empty() ? std::optional<int>(count) : std::nullopt;
  };
  const auto selected_delta = added_triangles(samples);
  if (!selected_delta) {
    return {};
  }
  /* Only the spline path below can prove a variable number of rim samples across
   * trials. Other supports retain the original four-corner wall requirement. */
  if (!spline_neighbors && !shared.empty() &&
      (*selected_delta != int(walls) * 2 || !full_display ||
       added_triangles(*full_display) != selected_delta))
  {
    return {};
  }
  int delta = *selected_delta;
  std::array<int, BudgetDisplayCache::max_passes> changes{};
  changes.fill(delta);
  if (spline_neighbors) {
    /* At the lowest resolution incident face identities can affect existing diagonals.
     * A missing or transported trial has no proof of its original sampling either. */
    if (!full_display) {
      return {};
    }
    const auto full_delta = added_triangles(*full_display);
    if (!full_delta) {
      return {};
    }
    delta = *full_delta;
    for (int i = 0; i < BudgetDisplayCache::max_passes; ++i) {
      const auto &pass = cache.passes[i];
      const int segments = cache.measurements[i].segments;
      if (!segments && (i != 0 || target > 0)) {
        continue;
      }
      if (!pass || pass->resolution <= 1 || pass->budget_source.lock().get() != &source ||
          (segments && pass->budget_segments != segments))
      {
        return {};
      }
      const auto change = added_triangles(*pass->samples);
      if (!change) {
        return {};
      }
      changes[i] = *change;
    }
  }
  if (target > 0 && walls > 0) {
    if (cache.chosen < 0) {
      return {};
    }
    bool complete = true;
    auto predict = [&](int segments, int pass) -> std::optional<int> {
      if (cache.measurements[pass].segments != segments) {
        complete = false;
        return {};
      }
      return pass;
    };
    const auto chosen = choose_display_density(
        appended, 0, target, reference + delta, predict,
        [&](int pass) { return cache.measurements[pass].triangles + changes[pass]; });
    if (!complete || !chosen || *chosen != cache.chosen || changes[*chosen] != *selected_delta) {
      return {};
    }
  }
  auto result = tessellate_appended(source, out, samples);
  if (!result || result->polygons.size() > 200000 ||
      result->polygons.size() != samples.polygons.size() + walls) {
    return {};
  }
  int actual = 0;
  for (size_t i = samples.polygons.size(); i < result->polygons.size(); ++i) {
    actual += int(result->polygons[i].size()) - 2;
  }
  if (actual != *selected_delta) {
    return {};
  }
  reference += delta;
  for (int i = 0; i < BudgetDisplayCache::max_passes; ++i) {
    if (cache.measurements[i].segments) {
      cache.measurements[i].triangles += changes[i];
    }
  }
  return result;
}

}  // namespace blender::solid
