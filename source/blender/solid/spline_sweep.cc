/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "spline_sweep.hh"

#include "SOL_spline.hh"
#include "affine_rim_recovery.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "line_plane_root.hh"
#include "planar_projection.hh"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>

namespace blender::solid::detail {
namespace {

bool clamped_bezier_axis(int degree, size_t count, const std::vector<double> &knots)
{
  return degree > 0 && count == size_t(degree + 1) && knots.size() == 2 * count &&
         knots.front() == knots[degree] && knots[count] == knots.back() &&
         knots.front() < knots.back();
}

bool shared_corner(const Model &source, const Face &first, const Face &second, Vec3 point, size_t &work)
{
  const auto lookup = [&](const Face &face, Id required) -> Id {
    const auto in_loop = [&](const std::vector<Coedge> &loop) -> Id {
      for (const Coedge &use : loop) {
        if (!work) {
          return 0;
        }
        --work;
        const Edge &border = *edge(source, use.edge);
        for (const Id id : border.vertices) {
          if (required ? id == required : vertex(source, id)->position == point) {
            return id;
          }
        }
      }
      return 0;
    };
    if (const Id id = in_loop(face.outer)) {
      return id;
    }
    for (const auto &hole : face.holes) {
      if (const Id id = in_loop(hole)) {
        return id;
      }
    }
    return 0;
  };
  const Id id = lookup(first, 0);
  return id && lookup(second, id);
}

struct BezierStratum {
  Vec3 minimum, maximum;
  int dimension;
  std::optional<std::array<Vec3, 2>> segment;
};

std::optional<std::array<BezierStratum, 9>> bezier_strata(const Surface &surface, size_t &work)
{
  if (surface.kind != SurfaceKind::BSpline || !surface.spline) {
    return {};
  }
  const auto &patch = *surface.spline;
  if (!clamped_bezier_axis(patch.u_degree, patch.u_count, patch.u_knots) ||
      !clamped_bezier_axis(patch.v_degree, patch.v_count, patch.v_knots) ||
      patch.poles.size() != patch.u_count * patch.v_count ||
      patch.weights.size() != patch.poles.size() ||
      patch.poles.size() > work / 9)
  {
    return {};
  }
  std::array<BezierStratum, 9> result;
  for (int v = 0; v < 3; ++v) {
    const size_t v_low = v == 2 ? patch.v_count - 1 : 0;
    const size_t v_high = v == 0 ? 0 : patch.v_count - 1;
    for (int u = 0; u < 3; ++u) {
      const size_t u_low = u == 2 ? patch.u_count - 1 : 0;
      const size_t u_high = u == 0 ? 0 : patch.u_count - 1;
      auto &part = result[3 * v + u];
      part.minimum = part.maximum = patch.poles[v_low * patch.u_count + u_low];
      part.dimension = int(u_low != u_high) + int(v_low != v_high);
      if (part.dimension == 1 && u_high - u_low + v_high - v_low == 1) {
        part.segment = {part.minimum, patch.poles[v_high * patch.u_count + u_high]};
      }
      for (size_t j = v_low; j <= v_high; ++j) {
        for (size_t i = u_low; i <= u_high; ++i) {
          --work;
          const size_t index = j * patch.u_count + i;
          const double weight = patch.weights[index];
          if (!std::isfinite(weight) || weight <= 0) {
            return {};
          }
          const Vec3 pole = patch.poles[index];
          for (int axis = 0; axis < 3; ++axis) {
            if (!std::isfinite(pole[axis])) {
              return {};
            }
            part.minimum[axis] = std::min(part.minimum[axis], pole[axis]);
            part.maximum[axis] = std::max(part.maximum[axis], pole[axis]);
          }
        }
      }
    }
  }
  return result;
}

bool is_saved_line_endpoint(const Curve &line, Vec3 point, double parameter, double tolerance)
{
  bool exact_parameter = true;
  for (int axis = 0; axis < 3; ++axis) {
    exact_parameter &= exact::product_sum_sign(
        {{point[axis]}, {-line.origin[axis]}, {-line.u[axis], parameter}}) == 0;
  }
  return exact_parameter || matches_rounded_line_endpoint(line, point, parameter, tolerance);
}

bool shared_straight_rims_cover(const Model &source,
                                const std::array<const Face *, 2> &faces,
                                Vec3 anchor,
                                int axis,
                                double low,
                                double high,
                                double tolerance,
                                size_t &work)
{
  std::set<Id> opposing_edges;
  const auto record_rims = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      if (!work) {
        return false;
      }
      --work;
      opposing_edges.insert(use.edge);
    }
    return true;
  };
  if (!record_rims(faces[1]->outer) || !std::ranges::all_of(faces[1]->holes, record_rims)) {
    return false;
  }
  std::vector<std::array<double, 2>> shared;
  const auto collect = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      if (!work) {
        return false;
      }
      --work;
      if (!opposing_edges.contains(use.edge)) {
        continue;
      }
      const Edge &rim = *edge(source, use.edge);
      const Curve &line = *curve(source, rim.curve);
      if (line.kind != CurveKind::Line) {
        continue;
      }
      const Vec3 first = vertex(source, rim.vertices[0])->position;
      const Vec3 last = vertex(source, rim.vertices[1])->position;
      bool on_isoline = true;
      for (int coordinate = 0; coordinate < 3; ++coordinate) {
        if (coordinate != axis) {
          on_isoline &= first[coordinate] == anchor[coordinate] &&
                        last[coordinate] == anchor[coordinate];
        }
      }
      if (on_isoline && is_saved_line_endpoint(line, first, rim.start, tolerance) &&
          is_saved_line_endpoint(line, last, rim.end, tolerance))
      {
        shared.push_back({std::min(first[axis], last[axis]), std::max(first[axis], last[axis])});
      }
    }
    return true;
  };
  if (!collect(faces[0]->outer) || !std::ranges::all_of(faces[0]->holes, collect)) {
    return false;
  }
  std::sort(shared.begin(), shared.end());
  double covered = low;
  for (const auto &[start, finish] : shared) {
    if (start > covered) {
      break;
    }
    covered = std::max(covered, finish);
    if (covered >= high) {
      return true;
    }
  }
  return false;
}

std::optional<std::array<Vec3, 2>> straight_planar_bounds(const Model &source,
                                                        const Face &face,
                                                        const Surface &plane,
                                                        double tolerance,
                                                        size_t &work)
{
  std::optional<std::array<Vec3, 2>> bounds;
  const auto include_loop = [&](const std::vector<Coedge> &loop) {
    for (const Coedge &use : loop) {
      const Edge *border = edge(source, use.edge);
      const Curve *line = border ? curve(source, border->curve) : nullptr;
      if (!line || line->kind != CurveKind::Line || work < 2) {
        return false;
      }
      work -= 2;
      for (int end = 0; end < 2; ++end) {
        const Vertex *point = vertex(source, border->vertices[end]);
        const double parameter = end ? border->end : border->start;
        if (!point || exact::line_plane_sign(plane, {0, CurveKind::Line, point->position}, 0) != 0) {
          return false;
        }
        const Vec3 position = point->position;
        if (!is_saved_line_endpoint(*line, position, parameter, tolerance)) {
          return false;
        }
        if (!bounds) {
          bounds = {{position, position}};
        }
        for (int axis = 0; axis < 3; ++axis) {
          (*bounds)[0][axis] = std::min((*bounds)[0][axis], position[axis]);
          (*bounds)[1][axis] = std::max((*bounds)[1][axis], position[axis]);
        }
      }
    }
    return true;
  };
  if (face.outer.empty() || !include_loop(face.outer)) {
    return {};
  }
  for (const auto &hole : face.holes) {
    if (!include_loop(hole)) {
      return {};
    }
  }
  return bounds;
}

using exact::Expansion;

struct ConicProofFailure {};

void accumulate_expansion(Expansion &sum, const Expansion &value, long double scale = 1)
{
  if (!exact::accumulate_scaled(sum, value, scale)) {
    throw ConicProofFailure{};
  }
}

Expansion product(const Expansion &a, const Expansion &b)
{
  Expansion result{0};
  for (long double term : b) {
    accumulate_expansion(result, a, term);
  }
  return result;
}

Expansion absolute(const Expansion &value)
{
  if (value.back() >= 0) {
    return value;
  }
  Expansion result{0};
  accumulate_expansion(result, value, -1);
  return result;
}

Expansion subtract(const Expansion &a, const Expansion &b)
{
  Expansion result = a;
  accumulate_expansion(result, b, -1);
  return result;
}

struct ProjectedNumerator {
  /** 2u, 2v, or 1-u²-v², plus a correction on the final Bernstein pole. */
  int basis;
  Expansion correction;
};

std::optional<ProjectedNumerator> match_projected_numerator(const RationalBSplineSurface &patch,
                                                            int coordinate,
                                                            double origin,
                                                            double extent)
{
  int exponent;
  if (std::frexp(std::abs(extent), &exponent) != .5) {
    return {};
  }
  for (int basis = 0; basis < 3; ++basis) {
    bool matches = true;
    Expansion correction;
    for (int v = 0; v < 3 && matches; ++v) {
      for (int u = 0; u < 3; ++u) {
        const size_t i = 3 * v + u;
        const double weight = 1 + (u == 2) + (v == 2);
        const long double expected = basis == 0 ? u : basis == 1 ? v : 1 - (u == 2) - (v == 2);
        if (patch.weights[i] != weight) {
          return {};
        }
        const auto difference = exact::product_sum(
            {{patch.poles[i][coordinate], weight}, {-origin, weight}, {-extent, expected}});
        if (!difference) {
          return {};
        }
        if (i == 8) {
          accumulate_expansion(correction, *difference, 1.L / extent);
        }
        else if (difference->back() != 0) {
          matches = false;
          break;
        }
      }
    }
    if (matches && subtract(absolute(correction), {1}).back() < 0) {
      return ProjectedNumerator{basis, std::move(correction)};
    }
  }
  return {};
}

/** Bound the sign of the exact homogeneous conic equation in the square.
 * Put W=1+u²+v², H=1-u²-v² and let A and B be the projected numerators
 * 2u and 2v, each with a correction proportional to u²v².
 * The signed equation is A²+B²-W²-d(W-A)(W-B), d>0. Its negative is
 * H² plus the conic's positive term, less the two correction terms.
 * A negative correction shrinks a nonnegative coordinate, so only the
 * positive parts reduce the lower bound. Clear all positive denominators. */
bool certify_projected_disk(const Expansion &a,
                             const Expansion &b,
                             const Expansion &d,
                             size_t &work)
{
  const Expansion positive_a = a.back() > 0 ? a : Expansion{0};
  const Expansion positive_b = b.back() > 0 ? b : Expansion{0};
  Expansion correction_square = product(positive_a, positive_a);
  accumulate_expansion(correction_square, product(positive_b, positive_b));
  struct Box {
    double u0, u1, v0, v1;
    int depth;
  };
  std::vector<Box> pending{{0, 1, 0, 1, 0}};
  while (!pending.empty()) {
    if (!work) {
      return false;
    }
    --work;
    const auto [u0, u1, v0, v1, depth] = pending.back();
    pending.pop_back();
    const Expansion u_squared = product({u1}, {u1});
    const Expansion v_squared = product({v1}, {v1});
    const Expansion uv_squared = product(u_squared, v_squared);
    Expansion low_a = v_squared, low_b = u_squared;
    accumulate_expansion(low_a, product({1 - u1}, {1 - u1}));
    accumulate_expansion(low_b, product({1 - v1}, {1 - v1}));
    accumulate_expansion(low_a, product(positive_a, uv_squared), -1);
    accumulate_expansion(low_b, product(positive_b, uv_squared), -1);
    if (low_a.back() < 0 || low_b.back() < 0) {
      return false;
    }
    Expansion lower = product(d, product(low_a, low_b));
    Expansion error = product(correction_square, uv_squared);
    accumulate_expansion(error, positive_a, 4 * u1);
    accumulate_expansion(error, positive_b, 4 * v1);
    accumulate_expansion(lower, product(error, uv_squared), -1);
    if (lower.back() > 0) {
      continue;
    }
    const Expansion h_low = subtract(subtract({1}, u_squared), v_squared);
    const Expansion h_high = subtract(subtract({1}, product({u0}, {u0})), product({v0}, {v0}));
    if (h_low.back() > 0) {
      accumulate_expansion(lower, product(h_low, h_low));
    }
    else if (h_high.back() < 0) {
      accumulate_expansion(lower, product(h_high, h_high));
    }
    if (lower.back() > 0) {
      continue;
    }
    if (depth == 16) {
      return false;
    }
    if (u1 - u0 >= v1 - v0) {
      const double middle = std::midpoint(u0, u1);
      pending.push_back({u0, middle, v0, v1, depth + 1});
      pending.push_back({middle, u1, v0, v1, depth + 1});
    }
    else {
      const double middle = std::midpoint(v0, v1);
      pending.push_back({u0, u1, v0, middle, depth + 1});
      pending.push_back({u0, u1, middle, v1, depth + 1});
    }
  }
  return true;
}

bool prove_conic_projection(const Model &source,
                            const Face &wall_face,
                            const Surface &wall,
                            const Face &patch_face,
                            const Surface &patch_support,
                            size_t &work)
{
  const auto sweep = axis_aligned_spline_sweep(wall);
  if (!sweep || patch_support.kind != SurfaceKind::BSpline || !patch_support.spline) {
    return false;
  }
  const auto &profile = *wall.spline, &patch = *patch_support.spline;
  constexpr std::array<double, 6> knots{0, 0, 0, 1, 1, 1};
  if (profile.u_degree != 2 || profile.weights[0] != 1 || profile.weights[2] != 1 ||
      patch.u_degree != 2 || patch.v_degree != 2 ||
      !std::ranges::equal(patch.u_knots, knots) || !std::ranges::equal(patch.v_knots, knots))
  {
    return false;
  }
  const auto d = exact::product_sum({{4, profile.weights[1], profile.weights[1]}, {-2}});
  if (!d || d->back() <= 0) {
    return false;
  }
  // The projected conic is defined by its two endpoint poles and the
  // corner of their control rectangle. Normalize its two axis extents.
  const Vec3 start = profile.poles[0], middle = profile.poles[1], end = profile.poles[2];
  int a = -1, b = -1;
  for (int coordinate = 0; coordinate < 3; ++coordinate) {
    if (start[coordinate] != middle[coordinate]) {
      if (a != -1) {
        return false;
      }
      a = coordinate;
    }
    if (end[coordinate] != middle[coordinate]) {
      if (b != -1) {
        return false;
      }
      b = coordinate;
    }
  }
  if (a == -1 || b == -1 || a == b) {
    return false;
  }
  const double range_a = middle[a] - start[a], range_b = middle[b] - end[b];
  if (exact::product_sum_sign({{middle[a]}, {-start[a]}, {-range_a}}) != 0 ||
      exact::product_sum_sign({{middle[b]}, {-end[b]}, {-range_b}}) != 0)
  {
    return false;
  }
  auto x = match_projected_numerator(patch, a, start[a], range_a);
  auto y = match_projected_numerator(patch, b, end[b], range_b);
  if (!x || !y || x->basis == y->basis) {
    return false;
  }
  if (x->basis > y->basis) {
    std::swap(x, y);
  }
  if (y->basis == 2) {
    // The omitted stereographic coordinate is 2u or 2v. Its square
    // supplies a strict term away from the corresponding chart side.
    const auto dx = absolute(x->correction), dy = absolute(y->correction);
    Expansion correction_bound{-4};
    accumulate_expansion(correction_bound, dx, 4);
    accumulate_expansion(correction_bound, dy, 2);
    accumulate_expansion(correction_bound, product(dx, dx));
    accumulate_expansion(correction_bound, product(dy, dy));
    if (correction_bound.back() >= 0) {
      return false;
    }
  }
  else if (!certify_projected_disk(x->correction, y->correction, *d, work)) {
    return false;
  }
  constexpr std::array<std::array<int, 2>, 3> contact_poles{{{2, 6}, {2, 0}, {6, 0}}};
  const auto [low, high] = std::minmax(sweep->interval[0], sweep->interval[1]);
  for (const int i : contact_poles[x->basis + y->basis - 1]) {
    const Vec3 point = patch.poles[i];
    if (low <= point[sweep->world_axis] && point[sweep->world_axis] <= high &&
        !shared_corner(source, wall_face, patch_face, point, work))
    {
      return false;
    }
  }
  return true;
}

}  // namespace

std::optional<int> axis_aligned_spline_ruling(const Surface &surface)
{
  if (surface.kind != SurfaceKind::BSpline || !surface.spline) {
    return {};
  }
  const auto &patch = *surface.spline;
  const size_t count = patch.u_count;
  if (!clamped_bezier_axis(patch.u_degree, count, patch.u_knots) || count > 128 ||
      patch.v_degree != 1 || patch.v_count != 2 ||
      patch.v_knots != std::vector<double>{0, 0, 1, 1})
  {
    return {};
  }
  const Vec3 first = patch.poles[0], last = patch.poles[count];
  const int axis = first.x != last.x ? 0 : first.y != last.y ? 1 : 2;
  const bool increasing = first[axis] < last[axis];
  std::array<bool, 2> monotone{true, true};
  for (size_t i = 0; i < count; ++i) {
    const Vec3 a = patch.poles[i], b = patch.poles[count + i];
    if (a[axis] == b[axis] || (a[axis] < b[axis]) != increasing ||
        a[(axis + 1) % 3] != b[(axis + 1) % 3] ||
        a[(axis + 2) % 3] != b[(axis + 2) % 3] ||
        patch.weights[i] != patch.weights[count + i])
    {
      return {};
    }
    for (int side = 0; side < 2; ++side) {
      const int coordinate = (axis + side + 1) % 3;
      const double begin = first[coordinate], end = patch.poles[count - 1][coordinate];
      monotone[side] &= begin != end;
      if (i) {
        const double previous = patch.poles[i - 1][coordinate];
        monotone[side] &= begin < end ? previous <= a[coordinate] : a[coordinate] <= previous;
      }
    }
  }
  return monotone[0] || monotone[1] ? std::optional(axis) : std::nullopt;
}

std::optional<AxisAlignedSplineSweep> axis_aligned_spline_sweep(const Surface &surface)
{
  const auto axis = axis_aligned_spline_ruling(surface);
  if (!axis) {
    return {};
  }
  const auto &patch = *surface.spline;
  const std::array interval{patch.poles[0][*axis], patch.poles[patch.u_count][*axis]};
  for (size_t i = 1; i < patch.u_count; ++i) {
    if (patch.poles[i][*axis] != interval[0] ||
        patch.poles[patch.u_count + i][*axis] != interval[1])
    {
      return {};
    }
  }
  return AxisAlignedSplineSweep{*axis, interval};
}

bool have_same_spline_sweep_profile(const Surface &first,
                                    const AxisAlignedSplineSweep &a,
                                    const Surface &second,
                                    const AxisAlignedSplineSweep &b)
{
  return a.world_axis == b.world_axis &&
         have_same_spline_ruling_profile(first, second, a.world_axis);
}

std::optional<AffineTrimRectangle> affine_trim_rectangle(const Model &model,
                                                        const Face &face,
                                                        size_t &work)
{
  if (!face.holes.empty() || face.outer.size() < 4 || face.outer.size() > 256 ||
      face.outer.size() > work / 16)
  {
    return {};
  }
  work -= 16 * face.outer.size();
  AffineTrimRectangle result{{{INFINITY, INFINITY}, {-INFINITY, -INFINITY}}, {}};
  std::vector<std::array<Vec3, 2>> endpoints(face.outer.size());
  for (size_t i = 0; i < face.outer.size(); ++i) {
    const Coedge &use = face.outer[i];
    const auto map = use.parameter_curve ? exact_affine_rim_map(*use.parameter_curve) : std::nullopt;
    const Edge *border = edge(model, use.edge);
    if (!map || !border) {
      return {};
    }
    for (int end = 0; end < 2; ++end) {
      const double t = end ? border->end : border->start;
      const Vec3 uv = evaluate(*map, t);
      endpoints[i][end] = uv;
      for (int axis = 0; axis < 2; ++axis) {
        if (!std::isfinite(uv[axis]) ||
            exact::product_sum_sign({{map->origin[axis]}, {map->u[axis], t}, {-uv[axis]}}) != 0)
        {
          return {};
        }
        result.domain.min[axis] = std::min(result.domain.min[axis], uv[axis]);
        result.domain.max[axis] = std::max(result.domain.max[axis], uv[axis]);
      }
    }
  }
  if (!(result.domain.min[0] < result.domain.max[0]) ||
      !(result.domain.min[1] < result.domain.max[1]))
  {
    return {};
  }
  for (size_t i = 0; i < endpoints.size(); ++i) {
    const auto &a = endpoints[i][0], &b = endpoints[i][1];
    const int fixed = a.x == b.x ? 0 : 1;
    const int along = 1 - fixed;
    const bool high = a[fixed] == result.domain.max[fixed];
    if (a[fixed] != b[fixed] || a[along] == b[along] ||
        (!high && a[fixed] != result.domain.min[fixed]))
    {
      return {};
    }
    result.sides[fixed][high].push_back(i);
  }
  for (int fixed = 0; fixed < 2; ++fixed) {
    const int along = 1 - fixed;
    const auto span = [&](size_t i) {
      return std::minmax({endpoints[i][0][along], endpoints[i][1][along]});
    };
    for (auto &side : result.sides[fixed]) {
      std::ranges::sort(side, {}, span);
      double covered = result.domain.min[along];
      for (const size_t i : side) {
        const auto [low, high] = span(i);
        if (low != covered) {
          return {};
        }
        covered = high;
      }
      if (covered != result.domain.max[along]) {
        return {};
      }
    }
  }
  return result;
}

std::optional<AxisAlignedSplineSweep> uniform_axis_aligned_spline_sweep(const Surface &surface)
{
  if (surface.kind != SurfaceKind::BSpline || !surface.spline) {
    return {};
  }
  const auto &patch = *surface.spline;
  const size_t count = patch.u_count;
  constexpr std::array<double, 4> sweep_knots{0, 0, 1, 1};
  if (count < 2 || count > 128 || patch.v_degree != 1 || patch.v_count != 2 ||
      patch.poles.size() != 2 * count || patch.weights.size() != patch.poles.size() ||
      !std::ranges::equal(patch.v_knots, sweep_knots))
  {
    return {};
  }
  const Vec3 first = patch.poles[0], last = patch.poles[count];
  const int axis = first.x != last.x ? 0 : first.y != last.y ? 1 : 2;
  if (first[axis] == last[axis]) {
    return {};
  }
  const int x = (axis + 1) % 3, y = (axis + 2) % 3;
  for (size_t i = 0; i < count; ++i) {
    const Vec3 a = patch.poles[i], b = patch.poles[i + count];
    if (a[axis] != first[axis] || b[axis] != last[axis] || a[x] != b[x] || a[y] != b[y] ||
        patch.weights[i] != patch.weights[i + count])
    {
      return {};
    }
  }
  return AxisAlignedSplineSweep{axis, {first[axis], last[axis]}};
}

bool have_same_spline_ruling_profile(const Surface &first, const Surface &second, int axis)
{
  const auto &x = *first.spline, &y = *second.spline;
  if (x.u_degree != y.u_degree || x.u_knots != y.u_knots ||
      x.u_count != y.u_count || x.weights != y.weights)
  {
    return false;
  }
  for (size_t i = 0; i < x.u_count; ++i) {
    for (int coordinate = 0; coordinate < 3; ++coordinate) {
      if (coordinate != axis && x.poles[i][coordinate] != y.poles[i][coordinate]) {
        return false;
      }
    }
  }
  return true;
}

/** Two swept charts can use different axial parameter origins and spans.
 * Compare maps after an exact lift along the common sweep coordinate. */
bool same_swept_parameter_map(const Curve &a,
                                     const Curve &b,
                                     const std::array<AxisAlignedSplineSweep, 2> &sweeps)
{
  const auto x = exact_affine_rim_map(a), y = exact_affine_rim_map(b);
  if (!x || !y || x->origin.x != y->origin.x || x->u.x != y->u.x) {
    return false;
  }
  const auto [a0, a1] = sweeps[0].interval;
  const auto [b0, b1] = sweeps[1].interval;
  return exact::product_sum_sign({{a0}, {-b0}, {a1, x->origin.y}, {-a0, x->origin.y},
                                  {-b1, y->origin.y}, {b0, y->origin.y}}) == 0 &&
         exact::product_sum_sign({{a1, x->u.y}, {-a0, x->u.y},
                                  {-b1, y->u.y}, {b0, y->u.y}}) == 0;
}

bool same_spline_sweep_station(const Surface &first,
                               const Curve &first_map,
                               const Surface &second,
                               const Curve &second_map)
{
  const auto a = uniform_axis_aligned_spline_sweep(first);
  const auto b = uniform_axis_aligned_spline_sweep(second);
  if (!a || !b || (a->interval[0] < a->interval[1]) != (b->interval[0] < b->interval[1]) ||
      !have_same_spline_sweep_profile(first, *a, second, *b))
  {
    return false;
  }
  const auto x = exact_affine_rim_map(first_map), y = exact_affine_rim_map(second_map);
  return x && y && x->u.y == 0 && y->u.y == 0 && x->u.x != 0 &&
         same_swept_parameter_map(*x, *y, {*a, *b});
}

bool spline_patches_need_no_boundary_cuts(const Model &source,
                                         const std::array<const Face *, 2> &faces,
                                         const std::array<const Surface *, 2> &surfaces,
                                         double tolerance,
                                         size_t &work)
{
  const auto first = bezier_strata(*surfaces[0], work);
  const auto second = bezier_strata(*surfaces[1], work);
  if (!first || !second) {
    return false;
  }
  for (const BezierStratum &a : *first) {
    for (const BezierStratum &b : *second) {
      if (!work) {
        return false;
      }
      --work;
      bool separated = false;
      for (int axis = 0; axis < 3; ++axis) {
        // At an interior point of each open chart stratum all its basis
        // functions are positive. A nonconstant coordinate therefore never
        // attains either extreme of its exact control hull.
        const bool touch = a.maximum[axis] == b.minimum[axis] || b.maximum[axis] == a.minimum[axis];
        const bool strict = a.minimum[axis] != a.maximum[axis] || b.minimum[axis] != b.maximum[axis];
        separated |= a.maximum[axis] < b.minimum[axis] || b.maximum[axis] < a.minimum[axis] ||
                     (touch && strict);
      }
      // A corner describes one spatial point. If it meets another
      // boundary, neither face needs an interior cut for that contact.
      const bool boundary_point = (!a.dimension && b.dimension < 2) ||
                                  (!b.dimension && a.dimension < 2);
      if (separated || boundary_point) {
        continue;
      }
      const auto line_axis = [](const BezierStratum &part) {
        int direction = -1;
        if (part.dimension == 1) {
          for (int axis = 0; axis < 3; ++axis) {
            if (part.minimum[axis] != part.maximum[axis]) {
              if (direction >= 0) {
                return -1;
              }
              direction = axis;
            }
          }
        }
        return direction;
      };
      const int x = line_axis(a), y = line_axis(b);
      if (x >= 0 && y >= 0 &&
          (x != y || shared_straight_rims_cover(source,
                                              faces,
                                              a.minimum,
                                              x,
                                              std::max(a.minimum[x], b.minimum[x]),
                                              std::min(a.maximum[x], b.maximum[x]),
                                              tolerance,
                                              work)))
      {
        continue;
      }
      return false;
    }
  }
  return true;
}

bool spline_plane_meets_only_at_boundary_points(const Model &source,
                                                const Face &spline_face,
                                                const Surface &spline,
                                                const Face &plane_face,
                                                const Surface &plane,
                                                double tolerance,
                                                size_t &work)
{
  const auto bounds = straight_planar_bounds(source, plane_face, plane, tolerance, work);
  const auto strata = bounds ? bezier_strata(spline, work) : std::nullopt;
  if (!strata) {
    return false;
  }
  for (const BezierStratum &part : *strata) {
    if (!work) {
      return false;
    }
    --work;
    bool separated = false;
    bool at_planar_boundary = false;
    int span_axes = 0;
    Curve line;
    line.origin = plane.origin;
    for (int axis = 0; axis < 3; ++axis) {
      const double low = (*bounds)[0][axis], high = (*bounds)[1][axis];
      const bool varies = part.minimum[axis] != part.maximum[axis];
      const bool touch = part.minimum[axis] == high || part.maximum[axis] == low;
      // An open Bézier stratum with positive weights remains strictly within
      // the extremes of each varying coordinate.
      separated |= part.minimum[axis] > high || part.maximum[axis] < low || (touch && varies);
      at_planar_boundary |= touch && !varies && low < high;
      span_axes += int(varies);
      line.u[axis] = int(varies);
    }
    if (separated) {
      continue;
    }
    if (!part.dimension &&
        (at_planar_boundary || shared_corner(source, spline_face, plane_face, part.minimum, work)))
    {
      continue;
    }
    // A straight boundary span can cross the plane at one point. A
    // constant extremal coordinate also puts this contact on the plane rim.
    if (part.dimension != 1 || !at_planar_boundary) {
      return false;
    }
    if (span_axes == 1) {
      const auto slope = exact::line_plane_sign(plane, line, 1);
      if (slope && *slope != 0) {
        continue;
      }
    }
    if (part.segment) {
      const auto height = [&](Vec3 point) {
        return exact::line_plane_value(plane, {0, CurveKind::Line, point}, 0);
      };
      auto first = height((*part.segment)[0]);
      const auto second = height((*part.segment)[1]);
      if (first && second && exact::accumulate_scaled(*first, *second, -1) && first->back() != 0) {
        continue;
      }
    }
    return false;
  }
  return true;
}

bool planar_trim_misses_spline_support_contact(const Model &source,
                                               const Surface &spline,
                                               const Face &plane_face,
                                               const Surface &plane,
                                               double tolerance,
                                               size_t &work)
{
  if (!spline.spline || plane_face.outer.empty() || spline.spline->poles.size() > work ||
      spline.spline->weights.size() != spline.spline->poles.size())
  {
    return false;
  }
  int spline_side = 0;
  std::vector<Vec3> contact;
  const auto &patch = *spline.spline;
  for (size_t i = 0; i < patch.poles.size(); ++i) {
    --work;
    const auto height = exact::line_plane_sign(plane, {0, CurveKind::Line, patch.poles[i]}, 0);
    if (!height || !std::isfinite(patch.weights[i]) || patch.weights[i] <= 0 ||
        (*height && spline_side && *height != spline_side))
    {
      return false;
    }
    if (*height) {
      spline_side = *height;
    }
    else {
      contact.push_back(patch.poles[i]);
    }
  }
  if (!spline_side || contact.empty() || contact.size() > work) {
    return false;
  }
  const auto projection = planar_projection(plane);
  if (!projection) {
    return false;
  }
  // All points of contact are convex combinations of zero-height poles.
  // Enclose those poles in a plane transverse to the original planar face.
  const Vec3 first = contact.front();
  const auto second = std::ranges::find_if(contact, [&](Vec3 p) { return p != first; });
  Surface fence{0, SurfaceKind::Plane, first,
                second == contact.end() ? plane.u : *second - first};
  fence.v[3 - projection->x - projection->y] = 1;
  const double normal_bound = 4 * std::max({std::abs(fence.u.x),
                                            std::abs(fence.u.y),
                                            std::abs(fence.u.z)});
  if (!std::isfinite(normal_bound) || normal_bound == 0) {
    return false;
  }
  for (const Vec3 p : contact) {
    --work;
    if (exact::line_plane_sign(fence, {0, CurveKind::Line, p}, 0) != 0) {
      return false;
    }
  }
  int trim_side = 0;
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  for (const Coedge &use : plane_face.outer) {
    if (!work) {
      return false;
    }
    --work;
    const Edge &rim = *edges.at(use.edge);
    const Curve &curve = *curves.at(rim.curve);
    const double padding = std::max(tolerance,
                                    use.parameter_curve ? use.parameter_tolerance : 0.);
    const auto strictly_to_one_side = [&](const Curve &line, double t) {
      if (!work) {
        return false;
      }
      --work;
      auto height = exact::line_plane_value(fence, line, t);
      if (!height || height->back() == 0) {
        return false;
      }
      const int side = height->back() < 0 ? -1 : 1;
      if ((trim_side && trim_side != side) ||
          !exact::accumulate_scaled(*height, exact::Expansion{normal_bound}, -side * padding) ||
          side * height->back() <= 0)
      {
        return false;
      }
      trim_side = side;
      return true;
    };
    if (curve.kind == CurveKind::Line) {
      if (!strictly_to_one_side(curve, rim.start) || !strictly_to_one_side(curve, rim.end)) {
        return false;
      }
    }
    else if (curve.kind == CurveKind::BSpline && curve.spline) {
      for (const Vec3 p : curve.spline->poles) {
        if (!strictly_to_one_side({0, CurveKind::Line, p}, 0)) {
          return false;
        }
      }
    }
    else {
      return false;
    }
  }
  // A linear functional attains its planar material extrema on the outer
  // loop. The padding also covers differences from the validated UV maps.
  return trim_side != 0;
}

bool shared_spline_sweep_rim_covers_plane_contact(const Model &source,
                                                  const Face &spline_face,
                                                  const Surface &spline,
                                                  const Face &plane_face,
                                                  const Surface &plane,
                                                  double profile_parameter,
                                                  double tolerance,
                                                  size_t &work)
{
  const auto sweep = axis_aligned_spline_sweep(spline);
  if (!sweep) {
    return false;
  }
  const auto &patch = *spline.spline;
  if (profile_parameter != patch.u_knots.front() && profile_parameter != patch.u_knots.back()) {
    return false;
  }
  const auto bounds = straight_planar_bounds(source, plane_face, plane, tolerance, work);
  if (!bounds) {
    return false;
  }
  const int axis = sweep->world_axis;
  const auto [begin, end] = std::minmax(sweep->interval[0], sweep->interval[1]);
  const double low = std::max(begin, (*bounds)[0][axis]);
  const double high = std::min(end, (*bounds)[1][axis]);
  if (high <= low) {
    return true;
  }
  const Vec3 anchor = profile_parameter == patch.u_knots.front() ? patch.poles.front() :
                                                                      patch.poles[patch.u_count - 1];
  // The planar outline's full bound includes all of its trimmed regions.
  // A continuous chain of shared edges must cover that entire possible span.
  return shared_straight_rims_cover(
      source, {&spline_face, &plane_face}, anchor, axis, low, high, tolerance, work);
}

bool spline_plane_contact_uses_resolved_rim(const Model &source,
                                           const Face &face,
                                           const Surface &spline,
                                           const Surface &plane,
                                           const std::set<Id> &resolved_edges,
                                           size_t &work)
{
  if (spline.kind != SurfaceKind::BSpline || !spline.spline) {
    return false;
  }
  const auto &patch = *spline.spline;
  if (!clamped_bezier_axis(patch.u_degree, patch.u_count, patch.u_knots) ||
      !clamped_bezier_axis(patch.v_degree, patch.v_count, patch.v_knots) ||
      patch.poles.size() > work)
  {
    return false;
  }
  int side = 0;
  unsigned containing_zeroes = 15, all_zero = 15;
  for (size_t j = 0; j < patch.v_count; ++j) {
    for (size_t i = 0; i < patch.u_count; ++i) {
      --work;
      const Vec3 pole = patch.poles[j * patch.u_count + i];
      const auto height = exact::line_plane_sign(plane, {0, CurveKind::Line, pole}, 0);
      if (!height || (*height && side && *height != side)) {
        return false;
      }
      const unsigned sides = (i == 0 ? 1u : 0u) | (i + 1 == patch.u_count ? 2u : 0u) |
                             (j == 0 ? 4u : 0u) | (j + 1 == patch.v_count ? 8u : 0u);
      if (*height) {
        side = *height;
        all_zero &= ~sides;
      }
      else {
        containing_zeroes &= sides;
      }
    }
  }
  const unsigned boundary = containing_zeroes & all_zero;
  if (!side || !boundary) {
    return false;
  }
  const int fixed = (boundary & 3u) ? 0 : 1, varying = 1 - fixed;
  const auto &fixed_knots = fixed == 0 ? patch.u_knots : patch.v_knots;
  const auto &varying_knots = fixed == 0 ? patch.v_knots : patch.u_knots;
  const double value = (boundary & 5u) ? fixed_knots.front() : fixed_knots.back();
  // Positive Bézier bases leave the plane everywhere except the identified
  // side. A resolved original rim must traverse that side from end to end.
  for (const Coedge &use : face.outer) {
    if (!work) {
      return false;
    }
    --work;
    if (!resolved_edges.contains(use.edge) || !use.parameter_curve) {
      continue;
    }
    const Edge &rim = *edge(source, use.edge);
    const Curve &map = *use.parameter_curve;
    const auto [low, high] = std::minmax(rim.start, rim.end);
    const double first = varying_knots.front(), last = varying_knots.back();
    if (map.kind == CurveKind::Line && map.origin[fixed] == value && !map.u[fixed]) {
      const bool reverse = map.u[varying] < 0;
      if (exact::product_sum_sign(
              {{map.origin[varying]}, {map.u[varying], low}, {-(reverse ? last : first)}}) == 0 &&
          exact::product_sum_sign(
              {{map.origin[varying]}, {map.u[varying], high}, {-(reverse ? first : last)}}) == 0)
      {
        return true;
      }
    }
    if (map.kind != CurveKind::BSpline || !map.spline || map.spline->poles.size() > work) {
      continue;
    }
    const auto &data = *map.spline;
    if (!clamped_bezier_axis(data.degree, data.poles.size(), data.knots) ||
        low != data.knots.front() || high != data.knots.back())
    {
      continue;
    }
    work -= data.poles.size();
    const double a = data.poles.front()[varying], b = data.poles.back()[varying];
    if (std::min(a, b) == first && std::max(a, b) == last &&
        std::ranges::all_of(data.poles, [&](Vec3 p) { return p[fixed] == value; }))
    {
      return true;
    }
  }
  return false;
}

bool spline_sweep_projection_meets_only_at_existing_corners(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &surfaces,
    size_t &work) try
{
  if (work < 64) {
    return false;
  }
  work -= 64;
  return prove_conic_projection(source, *faces[0], *surfaces[0], *faces[1], *surfaces[1], work) ||
         prove_conic_projection(source, *faces[1], *surfaces[1], *faces[0], *surfaces[0], work);
}
catch (const ConicProofFailure &) {
  return false;
}

}  // namespace blender::solid::detail
