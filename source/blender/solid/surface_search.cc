/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_surface_search.hh"
#include "SOL_spline.hh"
#include "SOL_uv_arrangement.hh"
#include "exact_predicates.hh"
#include "spline_identity.hh"
#include "spline_plane_face.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <utility>

namespace blender::solid {

namespace {
using Parameters = std::array<double, 4>;

bool valid(const SurfaceSearchOptions &o)
{
  const auto &t = o.tracing;
  return std::isfinite(o.parameter_resolution) && o.parameter_resolution > 0 &&
         o.parameter_resolution <= 1 && o.max_box_visits > 0 && o.max_box_visits <= 1000000 &&
         o.max_corrections > 0 && o.max_corrections <= 1000000 && o.max_traces > 0 &&
         o.max_traces <= 4096 && o.max_trace_points >= 3 && o.max_trace_points <= 1000000 &&
         o.max_association_checks > 0 && o.max_association_checks <= 16000000 &&
         std::isfinite(o.association_distance) && o.association_distance > 0 &&
         o.association_distance <= .01 && std::isfinite(t.distance_tolerance) &&
         t.distance_tolerance > 0 && std::isfinite(t.chord_tolerance) && t.chord_tolerance > 0 &&
         std::isfinite(t.max_step) && std::isfinite(t.min_step) && t.min_step > 0 &&
         t.max_step >= t.min_step && std::isfinite(t.angle_tolerance) && t.angle_tolerance > 0 &&
         t.angle_tolerance < 1 && t.max_points >= 3 && t.max_points <= 1000000 &&
         t.max_iterations > 0 && t.max_iterations <= 256;
}

Parameters normalized(const ParametricSurface &a,
                      const ParametricSurface &b,
                      const SurfaceIntersectionPoint &p)
{
  Parameters q;
  for (int k = 0; k < 2; ++k) {
    q[k] = (p.first[k] - a.domain.min[k]) / (a.domain.max[k] - a.domain.min[k]);
    q[k + 2] = (p.second[k] - b.domain.min[k]) / (b.domain.max[k] - b.domain.min[k]);
  }
  return q;
}

double segment_distance_squared(const Parameters &q, const Parameters &a, const Parameters &b)
{
  double denominator = 0, numerator = 0;
  for (int k = 0; k < 4; ++k) {
    denominator += (b[k] - a[k]) * (b[k] - a[k]);
    numerator += (q[k] - a[k]) * (b[k] - a[k]);
  }
  const double t = denominator > 0 ? std::clamp(numerator / denominator, 0., 1.) : 0;
  double distance = 0;
  for (int k = 0; k < 4; ++k) {
    const double d = q[k] - std::lerp(a[k], b[k], t);
    distance += d * d;
  }
  return distance;
}

using NormalizedTrace = std::vector<Parameters>;
std::optional<size_t> nearby(const Parameters &q,
                             const std::vector<NormalizedTrace> &traces,
                             double threshold,
                             size_t &checks,
                             size_t max_checks,
                             bool &exhausted)
{
  const double squared = threshold * threshold;
  for (size_t i = 0; i < traces.size(); ++i) {
    for (size_t j = 1; j < traces[i].size(); ++j) {
      if (checks == max_checks) {
        exhausted = true;
        return {};
      }
      ++checks;
      if (segment_distance_squared(q, traces[i][j - 1], traces[i][j]) <= squared)
        return i;
    }
  }
  return {};
}

SurfaceIntersectionPoint trial(const SurfaceCandidate &candidate, int attempt)
{
  // Trial zero is the cell center. Eight further trials move one parameter at a
  // time to its quarter/three-quarter location, without assuming a surface type.
  Parameters q{.5, .5, .5, .5};
  if (attempt > 0)
    q[(attempt - 1) / 2] = attempt % 2 ? .25 : .75;
  return {{std::lerp(candidate.first.min[0], candidate.first.max[0], q[0]),
           std::lerp(candidate.first.min[1], candidate.first.max[1], q[1])},
          {std::lerp(candidate.second.min[0], candidate.second.max[0], q[2]),
           std::lerp(candidate.second.min[1], candidate.second.max[1], q[3])},
          {},
          0};
}

}  // namespace

struct ProjectionAlignment {
  std::array<int, 2> axes;
  std::array<bool, 2> reversed;
  std::array<double, 2> weight_ratios;
  std::array<SplineDomain, 2> ranges;
  std::optional<RationalBSplineSurface> height_difference;
  double height_error;
};

/** Match the projected control net under an exact chart axis permutation.
 * Geometrically scaled Bernstein weights induce a positive projective
 * reparameterization of the corresponding coordinate. */
static std::optional<ProjectionAlignment> shared_injective_spline_projection(
    const std::array<SurfacePatch, 2> &charts, size_t &work)
{
  const Surface &first = charts[0].support, &second = charts[1].support;
  if (first.kind != SurfaceKind::BSpline || second.kind != SurfaceKind::BSpline ||
      !first.spline || !second.spline || first.spline == second.spline)
  {
    return {};
  }
  const auto &a = *first.spline, &b = *second.spline;
  if (a.poles.size() > work / 8 || a.poles.size() != b.poles.size()) {
    return {};
  }
  const auto native = spline_domain(a);
  if (!native || !validate_spline(b)) {
    return {};
  }
  const std::array counts{b.u_count, b.v_count};
  const std::array degrees{b.u_degree, b.v_degree};
  const std::array knots{&b.u_knots, &b.v_knots};
  const auto clamped_single_span = [](const std::vector<double> &knots,
                                      const SplineDomain &range,
                                      size_t count) {
    return knots.size() == 2 * count && knots[count - 1] == range.min &&
           knots.front() == range.min && knots[count] == range.max && knots.back() == range.max;
  };
  const auto matching_knots = [&work](const std::vector<double> &first,
                                 const std::vector<double> &second,
                                 const SplineDomain &range,
                                 bool reversed) {
    if (first.size() != second.size() || first.size() > work) {
      return false;
    }
    work -= first.size();
    if (!reversed) {
      return first == second;
    }
    for (size_t i = 0; i < first.size(); ++i) {
      const auto sign = detail::exact::product_sum_sign(
          {{first[i]}, {second[second.size() - 1 - i]}, {-range.min}, {-range.max}});
      if (sign != 0) {
        return false;
      }
    }
    return true;
  };
  for (int candidate = 0; candidate < 8 && a.poles.size() <= work; ++candidate) {
    const int swap = candidate & 1;
    const std::array axes{swap, 1 - swap};
    const std::array reversed{bool(candidate & 2), bool(candidate & 4)};
    const auto [u, v] = axes;
    if (a.u_count != counts[u] || a.v_count != counts[v] || a.u_degree != degrees[u] ||
        a.v_degree != degrees[v] ||
        !matching_knots(a.u_knots, *knots[u], (*native)[0], reversed[0]) ||
        !matching_knots(a.v_knots, *knots[v], (*native)[1], reversed[1]) ||
        a.poles.size() > work)
    {
      continue;
    }
    const auto second_index = [&](size_t i) {
      const size_t x = i % a.u_count, y = i / a.u_count;
      const size_t sx = reversed[0] ? a.u_count - 1 - x : x;
      const size_t sy = reversed[1] ? a.v_count - 1 - y : y;
      return swap ? sx * b.u_count + sy : sy * b.u_count + sx;
    };
    work -= a.poles.size();
    std::array<bool, 3> same{true, true, true};
    for (size_t i = 0; i < a.poles.size(); ++i) {
      for (int axis = 0; axis < 3; ++axis) {
        same[axis] &= a.poles[i][axis] == b.poles[second_index(i)][axis];
      }
    }
    if (std::count(same.begin(), same.end(), false) != 1) {
      continue;
    }
    const std::array sample{size_t(1), a.u_count};
    const bool identical_weights = [&] {
      for (size_t i = 0; i < a.poles.size(); ++i) {
        if (a.weights[i] != b.weights[second_index(i)]) {
          return false;
        }
      }
      return true;
    }();
    std::array ratios{1., 1.};
    bool matched = true;
    if (!identical_weights) {
      // Require the same positive factor between adjacent weight ratios on
      // each axis. The floating division only proposes a factor.
      const double reference_weight = b.weights[second_index(0)];
      for (int axis = 0; axis < 2; ++axis) {
        const size_t m = sample[axis];
        ratios[axis] = double((static_cast<long double>(b.weights[second_index(m)]) * a.weights[0]) /
                              (static_cast<long double>(a.weights[m]) * reference_weight));
        matched &= std::isfinite(ratios[axis]) && ratios[axis] > 0 &&
                   (ratios[axis] == 1 || clamped_single_span(*knots[axes[axis]],
                                                            (*native)[axis], counts[axes[axis]]));
      }
      for (size_t i = 1; matched && i < a.poles.size(); ++i) {
        const int axis = i % a.u_count != 0 ? 0 : 1;
        const size_t previous = i - sample[axis];
        matched &= detail::exact::product_sum_sign(
                       {{b.weights[second_index(i)], a.weights[previous]},
                        {-a.weights[i], b.weights[second_index(previous)], ratios[axis]}}) == 0;
      }
    }
    if (!matched) {
      continue;
    }
    SurfaceDomain combined;
    bool in_domain = true;
    for (int axis = 0; axis < 2; ++axis) {
      combined.min[axis] = std::min(charts[0].domain.min[axis], charts[1].domain.min[axes[axis]]);
      combined.max[axis] = std::max(charts[0].domain.max[axis], charts[1].domain.max[axes[axis]]);
      in_domain &= (*native)[axis].min <= combined.min[axis] &&
                   combined.max[axis] <= (*native)[axis].max;
      if (ratios[axis] != 1 || reversed[axis]) {
        combined.min[axis] = (*native)[axis].min;
        combined.max[axis] = (*native)[axis].max;
      }
    }
    if (!in_domain) {
      continue;
    }
    const int omitted = std::find(same.begin(), same.end(), false) - same.begin();
    auto projected = a;
    for (Vec3 &pole : projected.poles) {
      pole[omitted] = 0;
    }
    if (!prove_regular_spline_projection(projected, combined, work)) {
      if (a.poles.size() > work) {
        break;
      }
      continue;
    }
    if (ratios == std::array{1., 1.}) {
      return ProjectionAlignment{axes, reversed, ratios, *native, std::nullopt, 0};
    }
    // Once the charts have an identical injective projection, intersections
    // occur only where their remaining coordinate agrees. In the first chart
    // both lifts have the same positive weights. Their height difference is
    // the rational interpolation of the differences between the poles.
    double error = 0;
    auto heights = a;
    for (size_t i = 0; i < a.poles.size(); ++i) {
      const double height = a.poles[i][omitted] - b.poles[second_index(i)][omitted];
      if (!std::isfinite(height)) {
        return {};
      }
      heights.poles[i] = {height, 0, 0};
      const double upper = std::nextafter(height, INFINITY);
      const double lower = std::nextafter(height, -INFINITY);
      // Positive basis weights bound the interpolation error by the largest
      // coefficient error, including rounding the stored difference.
      error = std::max({error, upper - height, height - lower});
    }
    return ProjectionAlignment{axes, reversed, ratios, *native, std::move(heights), error};
  }
  return {};
}

static std::optional<std::array<double, 2>> projective_coordinate_bounds(
    const ProjectionAlignment &alignment, int axis, double x, bool inverse)
{
  const auto [lower, upper] = alignment.ranges[axis];
  const double ratio = alignment.weight_ratios[axis];
  const bool reverse = alignment.reversed[axis];
  if ((!reverse && ratio == 1) || x == lower || x == upper) {
    const double mapped = reverse ? (x == lower ? upper : lower) : x;
    return std::array{mapped, mapped};
  }
  // Express the map as a ratio of the weighted distances to the two
  // endpoints. Exchanging the input or output ends handles a reversed axis.
  const double a = inverse ? ratio : 1, b = inverse ? 1 : ratio;
  const bool reverse_input = !inverse && reverse, reverse_output = inverse && reverse;
  const double a_constant = reverse_input ? -lower : upper;
  const double b_constant = reverse_input ? upper : -lower;
  const double a_sign = reverse_input ? 1 : -1;
  const double b_sign = -a_sign;
  const double first_endpoint = reverse_output ? upper : lower;
  const double second_endpoint = reverse_output ? lower : upper;
  const auto numerator = detail::exact::product_sum({{first_endpoint, a, a_constant},
                                                     {first_endpoint, a, a_sign, x},
                                                     {second_endpoint, b, b_constant},
                                                     {second_endpoint, b, b_sign, x}});
  const auto denominator = detail::exact::product_sum(
      {{a, a_constant}, {a, a_sign, x}, {b, b_constant}, {b, b_sign, x}});
  const auto value = numerator && denominator ?
                         detail::exact::rounded_ratio(*numerator, *denominator) : std::nullopt;
  if (!value) {
    return {};
  }
  return std::array{std::max(lower, std::nextafter(*value, -INFINITY)),
                    std::min(upper, std::nextafter(*value, INFINITY))};
}

static SurfacePatchCoverage certify_patch_coverage(
    const std::array<SurfacePatch, 2> &charts,
    std::span<const SurfaceCandidate> arc_boxes,
    SurfacePatchCoverageOptions options,
    const std::array<const UVTrimClassifier *, 2> &trims,
    size_t *trim_work)
{
  using Status = SurfacePatchCoverageStatus;
  using Box = std::array<SurfaceDomain, 2>;
  SurfacePatchCoverage result;
  const Box domain{charts[0].domain, charts[1].domain};
  const auto valid_box = [](const Box &box) {
    for (const SurfaceDomain &side : box) {
      for (int axis = 0; axis < 2; ++axis) {
        const double width = side.max[axis] - side.min[axis];
        if (!(width > 0) || !std::isfinite(width)) {
          return false;
        }
      }
    }
    return true;
  };
  if (!valid_box(domain) || !options.max_boxes || options.max_boxes > 1000000 ||
      !options.max_comparisons || options.max_comparisons > 16000000 || options.max_depth < 1 ||
      options.max_depth > (trim_work ? 128 : 64))
  {
    return result;
  }
  const auto prove = [&](const Box &box) {
    auto pair = charts;
    pair[0].domain = box[0];
    pair[1].domain = box[1];
    return bound_surface_intersection_patch(pair);
  };
  std::vector<Box> boxes;
  boxes.reserve(std::min(arc_boxes.size(), options.max_boxes));
  for (const SurfaceCandidate &arc : arc_boxes) {
    if (result.visited == options.max_boxes) {
      result.status = Status::Limit;
      return result;
    }
    ++result.visited;
    const Box box{arc.first, arc.second};
    if (!valid_box(box) || prove(box).status != SurfacePatchStatus::RegularArc) {
      return result;
    }
    boxes.push_back(box);
  }
  const auto contains = [](const Box &outer, const Box &box) {
    for (int side = 0; side < 2; ++side) {
      for (int axis = 0; axis < 2; ++axis) {
        if (outer[side].min[axis] > box[side].min[axis] ||
            outer[side].max[axis] < box[side].max[axis])
        {
          return false;
        }
      }
    }
    return true;
  };

  struct CoverageNode {
    Box bounds;
    size_t first, last;
    size_t left = 0, right = 0;
  };
  std::vector<CoverageNode> index;
  const auto build_index = [&](const auto &self, size_t first, size_t last) -> size_t {
    Box bounds = boxes[first];
    for (size_t i = first + 1; i < last; ++i) {
      for (int s = 0; s < 2; ++s) {
        for (int k = 0; k < 2; ++k) {
          bounds[s].min[k] = std::min(bounds[s].min[k], boxes[i][s].min[k]);
          bounds[s].max[k] = std::max(bounds[s].max[k], boxes[i][s].max[k]);
        }
      }
    }
    const size_t id = index.size();
    index.push_back({bounds, first, last});
    if (last - first <= 8) {
      return id;
    }
    int axis = 0;
    double widest = 0;
    for (int k = 0; k < 4; ++k) {
      const int s = k / 2, a = k % 2;
      const double width = (bounds[s].max[a] - bounds[s].min[a]) /
                           (domain[s].max[a] - domain[s].min[a]);
      if (width > widest) {
        widest = width;
        axis = k;
      }
    }
    const int s = axis / 2, a = axis % 2;
    const size_t mid = first + (last - first) / 2;
    std::nth_element(boxes.begin() + first,
                     boxes.begin() + mid,
                     boxes.begin() + last,
                     [&](const Box &x, const Box &y) {
                       return std::midpoint(x[s].min[a], x[s].max[a]) <
                              std::midpoint(y[s].min[a], y[s].max[a]);
                     });
    const size_t left = self(self, first, mid);
    const size_t right = self(self, mid, last);
    index[id].left = left;
    index[id].right = right;
    return id;
  };
  if (boxes.size() > 8) {
    build_index(build_index, 0, boxes.size());
  }
  bool comparison_limit = false;
  const auto test_box = [&](const Box &outer, const Box &inner) {
    if (result.comparisons == options.max_comparisons) {
      comparison_limit = true;
      return false;
    }
    ++result.comparisons;
    return contains(outer, inner);
  };
  const auto scan = [&](size_t first, size_t last, const Box &inner) {
    for (size_t i = first; i < last && !comparison_limit; ++i) {
      if (test_box(boxes[i], inner)) {
        return true;
      }
    }
    return false;
  };
  // A group envelope can only exclude its children. Positive coverage is
  // still proved against an individual, previously certified arc box.
  const auto find_cover = [&](const auto &self, size_t id, const Box &inner) -> bool {
    const CoverageNode &node = index[id];
    if (!test_box(node.bounds, inner)) {
      return false;
    }
    if (!node.left) {
      return scan(node.first, node.last, inner);
    }
    return self(self, node.left, inner) || (!comparison_limit && self(self, node.right, inner));
  };

  struct Cell {
    Box box;
    int depth;
  };
  const size_t projection_budget = std::min(size_t(8192), (options.max_boxes - result.visited) / 8);
  size_t projection_work = projection_budget;
  const auto shared_projection = shared_injective_spline_projection(charts, projection_work);
  result.visited += projection_budget - projection_work;
  const bool projective_chart = shared_projection && shared_projection->height_difference;
  const auto align_enclosure = [&](Box &box) {
    if (!shared_projection) {
      return true;
    }
    const auto &projection = *shared_projection;
    Box narrowed = box;
    for (int axis = 0; axis < 2; ++axis) {
      const int other = projection.axes[axis];
      const bool reverse = projection.reversed[axis];
      const double second_low = reverse ? box[1].max[other] : box[1].min[other];
      const double second_high = reverse ? box[1].min[other] : box[1].max[other];
      const auto low = projective_coordinate_bounds(projection, axis, second_low, false);
      const auto high = projective_coordinate_bounds(projection, axis, second_high, false);
      if (!low || !high) {
        return true;
      }
      const double first_low = std::max(box[0].min[axis], (*low)[0]);
      const double first_high = std::min(box[0].max[axis], (*high)[1]);
      if (first_low > first_high) {
        return false;
      }
      const auto back_low = projective_coordinate_bounds(
          projection, axis, reverse ? first_high : first_low, true);
      const auto back_high = projective_coordinate_bounds(
          projection, axis, reverse ? first_low : first_high, true);
      if (!back_low || !back_high) {
        return true;
      }
      narrowed[0].min[axis] = first_low;
      narrowed[0].max[axis] = first_high;
      narrowed[1].min[other] = std::max(box[1].min[other], (*back_low)[0]);
      narrowed[1].max[other] = std::min(box[1].max[other], (*back_high)[1]);
      if (narrowed[1].min[other] > narrowed[1].max[other]) {
        return false;
      }
    }
    if (valid_box(narrowed)) {
      box = narrowed;
    }
    return true;
  };
  std::vector<Cell> pending{{domain, 0}};
  while (!pending.empty()) {
    if (result.visited == options.max_boxes) {
      result.status = Status::Limit;
      return result;
    }
    Cell cell = pending.back();
    pending.pop_back();
    ++result.visited;
    if (!align_enclosure(cell.box)) {
      ++result.excluded;
      continue;
    }
    Box enclosure = cell.box;
    if (projective_chart) {
      const auto height = bound_surface(*shared_projection->height_difference, cell.box[0]);
      if (height && (height->min.x > shared_projection->height_error ||
                     height->max.x < -shared_projection->height_error))
      {
        ++result.excluded;
        continue;
      }
      const auto roots = detail::bound_spline_height_band(*shared_projection->height_difference,
                                                           enclosure[0],
                                                           shared_projection->height_error);
      if (!roots) {
        ++result.excluded;
        continue;
      }
      enclosure[0] = *roots;
      if (!align_enclosure(enclosure)) {
        ++result.excluded;
        continue;
      }
    }
    else {
      const auto proof = prove(cell.box);
      if (proof.status == SurfacePatchStatus::Empty) {
        ++result.excluded;
        continue;
      }
      enclosure = proof.enclosure;
      if (!align_enclosure(enclosure)) {
        ++result.excluded;
        continue;
      }
    }
    // An accepted arc already accounts for this cell, regardless of which
    // part of the arc the caller has classified as material.
    const bool covered = index.empty() ? scan(0, boxes.size(), enclosure) :
                                         find_cover(find_cover, 0, enclosure);
    if (comparison_limit) {
      result.status = Status::Limit;
      return result;
    }
    if (covered) {
      ++result.covered;
      continue;
    }
    bool outside = false;
    for (int side = 0; trim_work && *trim_work && side < 2; ++side) {
      if (const UVTrimClassifier *trim = trims[side]) {
        const auto location = trim->classify_enclosure(
            enclosure[side].min, enclosure[side].max, *trim_work);
        *trim_work -= std::min(*trim_work, std::max(size_t(1), location.visited));
        if (location.status == UVArrangementStatus::Success && !location.inside) {
          outside = true;
          break;
        }
      }
    }
    if (outside) {
      ++result.excluded;
      continue;
    }
    if (cell.depth == options.max_depth) {
      result.status = Status::Unresolved;
      return result;
    }

    int split = -1;
    double location = 0, widest = 0;
    double contraction = 0;
    bool at_knot = false;
    for (int k = 0; k < (projective_chart ? 2 : 4); ++k) {
      const int side = k / 2, axis = k % 2;
      const double low = enclosure[side].min[axis], high = enclosure[side].max[axis];
      const double width = high - low;
      const double full_width = domain[side].max[axis] - domain[side].min[axis];
      const double old_width = cell.box[side].max[axis] - cell.box[side].min[axis];
      if (width < .75 * old_width) {
        contraction = std::max(contraction, (old_width - width) / full_width);
      }
      const double relative = width / full_width;
      const double middle = std::midpoint(low, high);
      const Surface &support = charts[side].support;
      if (support.kind == SurfaceKind::BSpline && support.spline) {
        const auto &knots = axis == 0 ? support.spline->u_knots : support.spline->v_knots;
        const auto knot = std::upper_bound(knots.begin(), knots.end(), low);
        if (knot != knots.end() && *knot < high && (!at_knot || relative > widest)) {
          // Splitting at an original knot keeps both closed subboxes covered
          // and makes single-span interval evaluation possible on each side.
          split = k;
          location = *knot;
          widest = relative;
          at_knot = true;
        }
      }
      if (support.kind == SurfaceKind::Plane &&
          charts[1 - side].support.kind == SurfaceKind::BSpline)
      {
        // The affine chart is determined by the spline point. Splitting it
        // independently repeats most of the expensive spline range work.
        continue;
      }
      if (!at_knot && relative > widest && low < middle && middle < high) {
        split = k;
        location = middle;
        widest = relative;
      }
    }
    // Both paths keep the entire contracted enclosure. If contraction only
    // narrowed an already thin coordinate, also subdivide the wider one
    // instead of spending another depth level on essentially the same cell.
    if (!at_knot && contraction > widest / 4) {
      pending.push_back({enclosure, cell.depth + 1});
      continue;
    }
    if (split < 0) {
      result.status = Status::Unresolved;
      return result;
    }
    Cell left{enclosure, cell.depth + 1}, right = left;
    left.box[split / 2].max[split % 2] = location;
    right.box[split / 2].min[split % 2] = location;
    if (shared_projection) {
      const auto &projection = *shared_projection;
      const int side = split / 2;
      const int axis = side == 0 ? split % 2 : projection.axes[split % 2];
      const int other_axis = side == 0 ? projection.axes[axis] : axis;
      const auto paired = projective_coordinate_bounds(projection, axis, location, side == 0);
      const bool reverse = projection.reversed[axis];
      auto &upper = (reverse ? right : left).box[1 - side].max[other_axis];
      auto &lower = (reverse ? left : right).box[1 - side].min[other_axis];
      // Retain a full chart interval when the mapped split is on or beyond
      // that child's endpoint. The next alignment can exclude it safely.
      if (paired && lower < (*paired)[1] && (*paired)[0] < upper) {
        upper = std::min(upper, (*paired)[1]);
        lower = std::max(lower, (*paired)[0]);
      }
    }
    pending.push_back(right);
    pending.push_back(left);
  }
  result.status = Status::Complete;
  return result;
}

SurfacePatchCoverage certify_surface_patch_coverage(
    const std::array<SurfacePatch, 2> &charts,
    std::span<const SurfaceCandidate> arc_boxes,
    SurfacePatchCoverageOptions options)
{
  return certify_patch_coverage(charts, arc_boxes, options, {}, nullptr);
}

SurfacePatchCoverage detail::certify_trimmed_surface_clearance(
    const std::array<SurfacePatch, 2> &charts,
    const std::array<const UVTrimClassifier *, 2> &trims,
    SurfacePatchCoverageOptions options,
    size_t &trim_work)
{
  return certify_trimmed_surface_coverage(charts, {}, trims, options, trim_work);
}

SurfacePatchCoverage detail::certify_trimmed_surface_coverage(
    const std::array<SurfacePatch, 2> &charts,
    std::span<const SurfaceCandidate> arc_boxes,
    const std::array<const UVTrimClassifier *, 2> &trims,
    SurfacePatchCoverageOptions options,
    size_t &trim_work)
{
  return certify_patch_coverage(charts, arc_boxes, options, trims, &trim_work);
}

bool detail::certify_spline_plane_clearance(const RationalBSplineSurface &spline,
                                            SurfaceDomain domain,
                                            const UVTrimClassifier *spline_trim,
                                            const Surface &plane,
                                            const ProjectedPlaneTrim &plane_trim,
                                            size_t &boxes,
                                            size_t &trim_work)
{
  const auto [x, y] = plane_trim.axes;
  if (plane.kind != SurfaceKind::Plane || x < 0 || x > 2 || y < 0 || y > 2 || x == y) {
    return false;
  }
  std::array<exact::Expansion, 3> normal;
  exact::Expansion offset{0};
  const auto prepare_height = [&]() {
    if (!boxes || trim_work < 8) {
      return false;
    }
    for (int axis = 0; axis < 3; ++axis) {
      --trim_work;
      const int a = (axis + 1) % 3, b = (axis + 2) % 3;
      auto coefficient = exact::product_sum({{plane.u[a], plane.v[b]},
                                             {-plane.u[b], plane.v[a]}});
      if (!coefficient || !exact::accumulate_scaled(offset, *coefficient, -plane.origin[axis])) {
        return false;
      }
      normal[axis] = std::move(*coefficient);
    }
    return true;
  };
  const bool has_height = prepare_height();
  const auto sign_at_extreme = [&](const SurfaceBounds &box, bool upper) -> std::optional<int> {
    --trim_work;
    auto value = offset;
    for (int axis = 0; axis < 3; ++axis) {
      // A linear height reaches its extremes at the corners chosen by the normal signs.
      const bool increasing = normal[axis].back() >= 0;
      const double coordinate = upper == increasing ? box.max[axis] : box.min[axis];
      if (!exact::accumulate_scaled(value, normal[axis], coordinate)) {
        return {};
      }
    }
    return (value.back() > 0) - (value.back() < 0);
  };
  const auto outside_plane = [&](const SurfaceBounds &box) {
    if (has_height && trim_work >= 2) {
      const auto low = sign_at_extreme(box, false);
      if (low && *low > 0) {
        return true;
      }
      const auto high = sign_at_extreme(box, true);
      if (low && high) {
        return *high < 0;
      }
    }
    // Check the original equation if the factored height exceeded exact arithmetic.
    if (trim_work < 8) {
      return false;
    }
    int side = 0;
    for (int corner = 0; corner < 8; ++corner) {
      --trim_work;
      Curve point;
      for (int axis = 0; axis < 3; ++axis) {
        point.origin[axis] = corner & (1 << axis) ? box.max[axis] : box.min[axis];
      }
      const int sign = exact::line_plane_sign(plane, point, 0).value_or(0);
      if (!sign || (side && side != sign)) {
        return false;
      }
      side = sign;
    }
    return true;
  };
  const auto outside_trim = [&](const UVTrimClassifier *region, SurfaceUV low, SurfaceUV high) {
    if (!region || !trim_work) {
      return false;
    }
    const auto proof = region->classify_enclosure(low, high, trim_work);
    trim_work -= std::min(trim_work, std::max(size_t(1), proof.visited));
    return proof.status == UVArrangementStatus::Success && !proof.inside;
  };
  struct Cell {
    SurfaceDomain chart;
    int depth;
  };
  std::vector<Cell> pending{{domain, 0}};
  while (!pending.empty() && boxes && trim_work >= 2) {
    --boxes;
    const Cell cell = pending.back();
    pending.pop_back();
    if (outside_trim(spline_trim, cell.chart.min, cell.chart.max)) {
      continue;
    }
    auto world = detail::bound_small_bezier_patch_hull(spline, cell.chart);
    if (!world) {
      world = bound_surface(spline, cell.chart);
    }
    if (!world) {
      return false;
    }
    if (const auto &bounds = plane_trim.bounds) {
      if (world->max[x] < bounds->min[0] || bounds->max[0] < world->min[x] ||
          world->max[y] < bounds->min[1] || bounds->max[1] < world->min[y])
      {
        continue;
      }
    }
    if (outside_plane(*world) || outside_trim(plane_trim.region,
                                              {world->min[x], world->min[y]},
                                              {world->max[x], world->max[y]}))
    {
      continue;
    }
    const double u = (cell.chart.max[0] - cell.chart.min[0]) / (domain.max[0] - domain.min[0]);
    const double v = (cell.chart.max[1] - cell.chart.min[1]) / (domain.max[1] - domain.min[1]);
    const int axis = u >= v ? 0 : 1;
    const double mid = std::midpoint(cell.chart.min[axis], cell.chart.max[axis]);
    if (cell.depth == 56 || !(cell.chart.min[axis] < mid && mid < cell.chart.max[axis])) {
      return false;
    }
    Cell low{cell.chart, cell.depth + 1}, high = low;
    low.chart.max[axis] = high.chart.min[axis] = mid;
    pending.push_back(high);
    pending.push_back(low);
  }
  return pending.empty();
}

static std::optional<std::vector<CurveSurfaceRootBounds>> collect_trim_surface_roots(
    const Curve &curve,
    std::array<double, 2> interval,
    const SurfacePatch &surface,
    const SurfacePatch *owner,
    size_t &work,
    const Surface *projection_plane = nullptr,
    int dropped_axis = -1,
    const UVTrimClassifier *trim = nullptr)
{
  const Surface &target = surface.support;
  if (curve.kind < CurveKind::Line || curve.kind > CurveKind::BSpline ||
      !(interval[0] < interval[1]) || !std::isfinite(interval[1] - interval[0]) ||
      (target.kind == SurfaceKind::BSpline && !target.spline))
  {
    return {};
  }
  const RationalBSplineCurve *spline = curve.kind == CurveKind::BSpline ? curve.spline.get() :
                                                                        nullptr;
  if (curve.kind == CurveKind::BSpline) {
    const auto domain = spline ? spline_domain(*spline) : std::nullopt;
    if (!domain || spline->degree > 32 || interval[0] < domain->min || domain->max < interval[1]) {
      return {};
    }
  }
  using Box = std::array<SurfaceDomain, 2>;
  const Box original{SurfaceDomain{{interval[0], 0}, {interval[1], 0}}, surface.domain};
  for (int axis = 0; axis < 2; ++axis) {
    const double span = surface.domain.max[axis] - surface.domain.min[axis];
    if (!(span > 0) || !std::isfinite(span)) {
      return {};
    }
  }
  const auto query_hull = [](const RationalBSplineSurface &data, SurfaceDomain area) {
    if (const auto restricted = detail::bound_small_bezier_patch_hull(data, area)) {
      return restricted;
    }
    return bound_surface(data, area);
  };
  const bool spline_owner = owner && owner->support.kind == SurfaceKind::BSpline &&
                            owner->support.spline;
  const bool affine_spline_trim = spline_owner && curve.kind == CurveKind::Line &&
                                  !owner->continue_boundary_spans &&
                                  !surface.continue_boundary_spans;
  // The original control hull need not contain the lift in the dropped axis.
  const auto target_bounds = !projection_plane && (spline || affine_spline_trim) &&
                                     target.kind == SurfaceKind::BSpline ?
                                 query_hull(*target.spline, surface.domain) : std::nullopt;
  Model owner_model;
  if (owner && target_bounds && !spline_owner) {
    owner_model.surfaces.push_back(owner->support);
    auto &support = owner_model.surfaces.back();
    support.id = owner_model.next_id++;
    if (owner->profile) {
      owner_model.curves.push_back(*owner->profile);
      owner_model.curves.back().id = support.curve = owner_model.next_id++;
    }
    if (owner->other_profile) {
      owner_model.curves.push_back(*owner->other_profile);
      owner_model.curves.back().id = support.other_curve = owner_model.next_id++;
    }
  }
  std::map<std::array<double, 4>, std::optional<SurfaceBounds>> chart_bounds;
  const auto bounds_for_chart = [&](const SurfaceDomain &chart) -> const SurfaceBounds * {
    const std::array key{chart.min[0], chart.min[1], chart.max[0], chart.max[1]};
    auto found = chart_bounds.find(key);
    constexpr size_t max_cached_chart_bounds = 4096;
    if (found == chart_bounds.end() && chart_bounds.size() < max_cached_chart_bounds) {
      found = chart_bounds.try_emplace(key, query_hull(*target.spline, chart)).first;
    }
    return found != chart_bounds.end() && found->second ? &*found->second : nullptr;
  };
  const bool use_world_bounds = !owner && target.kind == SurfaceKind::BSpline &&
                                !surface.continue_boundary_spans &&
                                (curve.kind == CurveKind::Line || projection_plane);
  std::map<std::array<double, 2>, std::optional<SurfaceBounds>> curve_bounds;
  const auto outside_curve = [&](const std::array<double, 2> &parameters,
                                 const SurfaceDomain &chart,
                                 int depth) {
    if (!use_world_bounds || depth < 3) {
      return false;
    }
    const SurfaceBounds *surface_bounds = bounds_for_chart(chart);
    if (!surface_bounds) {
      return false;
    }
    auto found = curve_bounds.find(parameters);
    constexpr size_t max_cached_curve_bounds = 4096;
    if (found == curve_bounds.end() && curve_bounds.size() < max_cached_curve_bounds) {
      found = curve_bounds.try_emplace(parameters, bound_curve(curve, parameters[0], parameters[1]))
                  .first;
    }
    if (found == curve_bounds.end() || !found->second) {
      return false;
    }
    const SurfaceBounds &bounds = *found->second;
    /* The planar lift alters only the omitted coordinate. A disjoint bound in
     * either preserved coordinate excludes the whole family before derivative proof. */
    for (int axis = 0; axis < 3; ++axis) {
      if (axis != dropped_axis &&
          (bounds.min[axis] > surface_bounds->max[axis] ||
           bounds.max[axis] < surface_bounds->min[axis]))
      {
        return true;
      }
    }
    return false;
  };
  const auto active_trim_hull = [&](double first, double last) -> std::optional<SurfaceBounds> {
    // Positive weights bound the whole interval by its active poles, even
    // across knots that the derivative proof must examine separately.
    const auto begin = spline->knots.begin() + spline->degree;
    const auto finish = spline->knots.begin() + spline->poles.size();
    const size_t first_span = std::upper_bound(begin, finish, first) - spline->knots.begin() - 1;
    const size_t last_span = std::lower_bound(begin, finish, last) - spline->knots.begin() - 1;
    if (last_span < first_span) {
      return {};
    }
    SurfaceBounds hull{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};
    for (size_t i = first_span - spline->degree; i <= last_span; ++i) {
      for (int axis = 0; axis < 3; ++axis) {
        hull.min[axis] = std::min(hull.min[axis], spline->poles[i][axis]);
        hull.max[axis] = std::max(hull.max[axis], spline->poles[i][axis]);
      }
    }
    if (owner) {
      const SurfaceDomain uv{{hull.min.x, hull.min.y}, {hull.max.x, hull.max.y}};
      const auto lifted = spline_owner ? query_hull(*owner->support.spline, uv) :
                                        bound_surface(owner_model, owner_model.surfaces.front().id, uv);
      if (!lifted) {
        return {};
      }
      hull = *lifted;
    }
    return hull;
  };
  std::map<std::array<double, 2>, std::optional<SurfaceBounds>> affine_trim_bounds;
  const auto affine_trim_hull = [&](double first, double last) -> std::optional<SurfaceBounds> {
    const std::array parameters{first, last};
    auto found = affine_trim_bounds.find(parameters);
    constexpr size_t max_cached_trim_bounds = 4096;
    if (found == affine_trim_bounds.end() && affine_trim_bounds.size() < max_cached_trim_bounds) {
      std::optional<SurfaceBounds> mapped;
      if (const auto uv = bound_curve(curve, first, last)) {
        // Trim containment was proved before entering the root search. Clipping
        // the outward interval to the owner chart removes only rounding slack.
        const SurfaceDomain area{
            {std::max(uv->min.x, owner->domain.min[0]), std::max(uv->min.y, owner->domain.min[1])},
            {std::min(uv->max.x, owner->domain.max[0]), std::min(uv->max.y, owner->domain.max[1])}};
        mapped = query_hull(*owner->support.spline, area);
      }
      found = affine_trim_bounds.emplace(parameters, mapped).first;
    }
    return found != affine_trim_bounds.end() ? found->second : std::nullopt;
  };
  const auto outside_target = [&](double first, double last, const SurfaceDomain &chart, int depth) {
    if (!target_bounds) {
      return false;
    }
    const auto hull = affine_spline_trim ? affine_trim_hull(first, last) :
                                          active_trim_hull(first, last);
    if (!hull) {
      return false;
    }
    const auto separated = [&](const SurfaceBounds &bounds) {
      for (int axis = 0; axis < 3; ++axis) {
        if (hull->max[axis] < bounds.min[axis] || bounds.max[axis] < hull->min[axis]) {
          return true;
        }
      }
      return false;
    };
    if (separated(*target_bounds)) {
      return true;
    }
    if ((!owner && spline->poles.size() <= size_t(spline->degree + 1)) ||
        surface.continue_boundary_spans || depth < 3)
    {
      return false;
    }
    // Subdivision of the trim reuses chart cells. Their certified bounds
    // often exclude a cell before its spline derivative calculation.
    const SurfaceBounds *bounds = bounds_for_chart(chart);
    return bounds && separated(*bounds);
  };
  const auto sweep_excludes = detail::make_spline_sweep_trim_exclusion(
      curve, surface, owner, projection_plane, dropped_axis);
  const auto chart_corner = [](const RationalBSplineSurface &spline,
                               const std::array<SplineDomain, 2> &dom,
                               SurfaceUV uv) -> std::optional<Vec3> {
    const std::array knots{&spline.u_knots, &spline.v_knots};
    const std::array count{spline.u_count, spline.v_count};
    std::array<size_t, 2> index;
    for (int axis = 0; axis < 2; ++axis) {
      const auto &k = *knots[axis];
      if (uv[axis] == dom[axis].min && k.front() == uv[axis]) {
        index[axis] = 0;
      }
      else if (uv[axis] == dom[axis].max && k.back() == uv[axis]) {
        index[axis] = count[axis] - 1;
      }
      else {
        return {};
      }
    }
    return spline.poles[index[1] * spline.u_count + index[0]];
  };
  // A fully clamped tensor-product corner evaluates to its original pole.
  // Exact pole equality at an affine trim endpoint establishes existence
  // before the subdivision needs to prove the root is unique.
  std::vector<CurveSurfaceRootBounds> anchors;
  if (owner && trim && !projection_plane && owner->support.kind == SurfaceKind::BSpline &&
      owner->support.spline && target.kind == SurfaceKind::BSpline && curve.kind == CurveKind::Line)
  {
    const auto a = spline_domain(*owner->support.spline), b = spline_domain(*target.spline);
    if (a && b) {
      for (double t : interval) {
        const Vec3 uv = evaluate(curve, t);
        if (detail::exact::product_sum_sign({{curve.origin.x}, {curve.u.x, t}, {-uv.x}}) != 0 ||
            detail::exact::product_sum_sign({{curve.origin.y}, {curve.u.y, t}, {-uv.y}}) != 0)
        {
          continue;
        }
        const auto corner = chart_corner(*owner->support.spline, *a, {uv.x, uv.y});
        if (!corner) {
          continue;
        }
        const size_t previous = anchors.size();
        for (double u : {(*b)[0].min, (*b)[0].max}) {
          for (double v : {(*b)[1].min, (*b)[1].max}) {
            const SurfaceUV other{u, v};
            if (chart_corner(*target.spline, *b, other) == corner &&
                surface.domain.min[0] <= u && u <= surface.domain.max[0] &&
                surface.domain.min[1] <= v && v <= surface.domain.max[1])
            {
              anchors.push_back({{t, t}, {other, other}});
            }
          }
        }
        if (anchors.size() != previous || !work) {
          continue;
        }
        const SurfaceBounds *bounds = bounds_for_chart(surface.domain);
        if (bounds && (corner->x < bounds->min.x || bounds->max.x < corner->x ||
                       corner->y < bounds->min.y || bounds->max.y < corner->y ||
                       corner->z < bounds->min.z || bounds->max.z < corner->z))
        {
          continue;
        }
        // The other support can contain this vertex in its interior.
        // Use numerical inversion only to propose coordinates, then check
        // equality on the original rational support before anchoring it.
        const ParametricSurface candidate_surface{surface.domain, [&](SurfaceUV uv) {
          if (!work) {
            return std::optional<SurfaceSample>{};
          }
          --work;
          return evaluate_spline(*target.spline, uv[0], uv[1]);
        }};
        SurfaceTraceOptions inversion;
        inversion.max_iterations = 16;
        const SurfaceUV seed{std::midpoint(surface.domain.min[0], surface.domain.max[0]),
                             std::midpoint(surface.domain.min[1], surface.domain.max[1])};
        const auto guess = invert_surface_point(candidate_surface, *corner, seed, inversion);
        if (guess.status != SurfaceSolveStatus::Converged) {
          continue;
        }
        struct ExactWorkLimit {};
        const auto exact_match = [&](SurfaceUV value) {
          try {
            const auto spend = [&]() {
              if (!work) {
                throw ExactWorkLimit{};
              }
              --work;
            };
            const auto point = detail::exact_spline_chart_point(
                *target.spline, {value[0], value[1], 0}, spend);
            if (!point) {
              return false;
            }
            for (int axis = 0; axis < 3; ++axis) {
              auto difference = (*point)[axis];
              if (!detail::exact::accumulate_scaled(difference, (*point)[3], -(*corner)[axis]) ||
                  difference.back() != 0)
              {
                return false;
              }
            }
            return true;
          }
          catch (const ExactWorkLimit &) {
            return false;
          }
        };
        // Try the inverse result, followed by nearby values on the native
        // chart. Only an exact evaluation can accept a rounded proposal.
        for (int bits : {0, 8, 16, 24, 32, 40, 48}) {
          SurfaceUV uv = guess.uv;
          if (bits) {
            for (int axis = 0; axis < 2; ++axis) {
              const double lo = (*b)[axis].min, hi = (*b)[axis].max;
              const double normalized = (uv[axis] - lo) / (hi - lo);
              const double fraction = std::ldexp(std::round(std::ldexp(normalized, bits)), -bits);
              uv[axis] = std::lerp(lo, hi, fraction);
            }
          }
          if (surface.domain.min[0] < uv[0] && uv[0] < surface.domain.max[0] &&
              surface.domain.min[1] < uv[1] && uv[1] < surface.domain.max[1] &&
              exact_match(uv))
          {
            anchors.push_back({{t, t}, {uv, uv}});
            break;
          }
        }
      }
    }
  }
  std::vector<bool> announced(anchors.size());
  struct Cell {
    Box box;
    int depth;
  };
  std::vector<Cell> pending{{original, 0}};
  std::vector<CurveSurfaceRootBounds> roots;
  std::vector<Box> root_domains;
  const auto encloses = [](const Box &outer, const Box &inner) {
    for (int k : {0, 2, 3}) {
      const int side = k / 2, axis = k % 2;
      if (inner[side].min[axis] < outer[side].min[axis] ||
          outer[side].max[axis] < inner[side].max[axis])
      {
        return false;
      }
    }
    return true;
  };
  const auto already_proved = [&](const Box &box) {
    for (const Box &known : root_domains) {
      if (!work) {
        return false;
      }
      --work;
      if (encloses(known, box)) {
        return true;
      }
    }
    return false;
  };
  const auto prove_boundary_root = [&](const Box &box) {
    if (!owner || !trim || projection_plane || target.kind != SurfaceKind::BSpline ||
        surface.continue_boundary_spans || !work)
    {
      return false;
    }
    const auto native_domain = spline_domain(*target.spline);
    if (!native_domain) {
      return false;
    }
    SurfacePatch continued = surface;
    for (int axis = 0; axis < 2; ++axis) {
      const bool lower = box[1].min[axis] == (*native_domain)[axis].min;
      const bool upper = box[1].max[axis] == (*native_domain)[axis].max;
      const double padding = 1e-9 * (original[1].max[axis] - original[1].min[axis]);
      continued.domain.min[axis] = std::max(
          lower ? -INFINITY : original[1].min[axis],
          std::nextafter(box[1].min[axis] - padding, -INFINITY));
      continued.domain.max[axis] = std::min(
          upper ? INFINITY : original[1].max[axis],
          std::nextafter(box[1].max[axis] + padding, INFINITY));
      continued.continue_boundary_spans |= lower || upper;
    }
    if (!continued.continue_boundary_spans) {
      return false;
    }
    const double padding = 1e-9 * (interval[1] - interval[0]);
    const std::array range{
        std::max(interval[0], std::nextafter(box[0].min[0] - padding, -INFINITY)),
        std::min(interval[1], std::nextafter(box[0].max[0] + padding, INFINITY))};
    --work;
    const auto proof = detail::bound_trim_surface_patch(curve, range, continued, owner);
    if (proof.status == SurfacePatchStatus::Empty) {
      return true;
    }
    if (proof.status != SurfacePatchStatus::UniqueRoot) {
      return false;
    }
    for (int k : {0, 2, 3}) {
      const int side = k / 2, axis = k % 2;
      if (proof.enclosure[side].max[axis] < box[side].min[axis] ||
          box[side].max[axis] < proof.enclosure[side].min[axis])
      {
        return true;
      }
    }
    const Box domain{SurfaceDomain{{range[0], 0}, {range[1], 0}}, continued.domain};
    // A neighboring cell can rediscover this root. Reuse the identity only
    // when a previously certified enclosure lies in the same sole-root box.
    bool known = already_proved(proof.enclosure);
    if (!known) {
      for (const auto &root : roots) {
        if (!work) {
          return false;
        }
        --work;
        const Box enclosure{SurfaceDomain{{root.parameter[0], 0}, {root.parameter[1], 0}},
                            root.chart};
        if (encloses(domain, enclosure)) {
          known = true;
          break;
        }
      }
    }
    if (!known) {
      roots.push_back({{proof.enclosure[0].min[0], proof.enclosure[0].max[0]}, proof.enclosure[1]});
    }
    root_domains.push_back(domain);
    return true;
  };
  const auto outside_trim = [&](const SurfaceDomain &enclosure) {
    if (!trim || !work) {
      return false;
    }
    const auto location = trim->classify_enclosure(
        enclosure.min, enclosure.max, std::min(work, size_t(256)));
    work -= std::min(work, location.visited);
    return location.status == UVArrangementStatus::Success && !location.inside;
  };
  while (!pending.empty()) {
    if (!work) {
      return {};
    }
    --work;
    const Cell cell = pending.back();
    pending.pop_back();
    if (already_proved(cell.box)) {
      continue;
    }
    if (outside_target(cell.box[0].min[0], cell.box[0].max[0], cell.box[1], cell.depth)) {
      continue;
    }
    auto patch = surface;
    patch.domain = cell.box[1];
    const std::array parameters{cell.box[0].min[0], cell.box[0].max[0]};
    if (outside_curve(parameters, cell.box[1], cell.depth) ||
        (sweep_excludes && sweep_excludes(parameters[0], parameters[1])))
    {
      continue;
    }
    const auto bound = projection_plane ?
        detail::bound_projected_planar_trim_patch(curve, parameters, *projection_plane,
                                                  dropped_axis, patch) :
        detail::bound_trim_surface_patch(curve, parameters, patch, owner);
    if (bound.status == SurfacePatchStatus::Empty) {
      continue;
    }
    const auto &enclosure = bound.enclosure;
    if (!anchors.empty() && cell.depth >= 3) {
      bool unique_anchor = false;
      for (size_t i = 0; i < anchors.size() && work; ++i) {
        const auto &anchor = anchors[i];
        const Box point{SurfaceDomain{{anchor.parameter[0], 0}, {anchor.parameter[1], 0}},
                        anchor.chart};
        if (!encloses(cell.box, point)) {
          continue;
        }
        --work;
        if (detail::prove_unique_anchored_trim_root(curve, parameters, patch, *owner)) {
          if (!announced[i]) {
            roots.push_back(anchor);
            announced[i] = true;
          }
          root_domains.push_back(cell.box);
          unique_anchor = true;
          break;
        }
      }
      if (unique_anchor) {
        continue;
      }
    }
    if (!owner && cell.depth >= 3 && outside_trim(enclosure[1])) {
      continue;
    }
    bool interior = bound.status == SurfacePatchStatus::UniqueRoot;
    for (int k : {0, 2, 3}) {
      interior &= cell.box[k / 2].min[k % 2] < enclosure[k / 2].min[k % 2] &&
                  enclosure[k / 2].max[k % 2] < cell.box[k / 2].max[k % 2];
    }
    if (interior) {
      if (!already_proved(enclosure)) {
        roots.push_back({{enclosure[0].min[0], enclosure[0].max[0]}, enclosure[1]});
      }
      continue;
    }
    if (cell.depth == 60) {
      if ((owner && outside_trim(enclosure[1])) || prove_boundary_root(cell.box)) {
        continue;
      }
      return {};
    }
    int split = -1;
    double location = 0, widest = 0;
    bool knot_partition = false, contracted = false;
    Box next = enclosure;
    for (int k : {0, 2, 3}) {
      const int side = k / 2, axis = k % 2;
      const double cell_low = cell.box[side].min[axis], cell_high = cell.box[side].max[axis];
      // A contracted affine coordinate can be almost exact before the other
      // coordinates have converged. Reserve enough interior for the next
      // uniqueness proof to tolerate outward interval evaluation.
      const double span = original[side].max[axis] - original[side].min[axis];
      const double margin = 512 * std::numeric_limits<double>::epsilon() *
                            std::max({std::abs(cell_low), std::abs(cell_high), span});
      const double low = std::max(cell_low, enclosure[side].min[axis] - margin);
      const double high = std::min(cell_high, enclosure[side].max[axis] + margin);
      next[side].min[axis] = low;
      next[side].max[axis] = high;
      const double width = high - low;
      const double relative = width / span;
      contracted |= width < .65 * (cell_high - cell_low);
      const std::vector<double> *knots = nullptr;
      if (side == 1 && target.kind == SurfaceKind::BSpline) {
        knots = axis == 0 ? &target.spline->u_knots : &target.spline->v_knots;
      }
      else if (side == 0 && spline) {
        knots = &spline->knots;
      }
      double candidate = std::lerp(low, high, .47);
      if (knots) {
        auto begin = knots->begin(), end = knots->end();
        if (side == 1 && surface.continue_boundary_spans) {
          const auto &data = *target.spline;
          const int degree = axis == 0 ? data.u_degree : data.v_degree;
          const size_t count = axis == 0 ? data.u_count : data.v_count;
          // The continued span goes through the outer knot. Keep it
          // inside the contraction box and still split at actual span changes.
          begin = std::upper_bound(begin, end, (*knots)[degree]);
          end = std::lower_bound(begin, end, (*knots)[count]);
        }
        const auto first = std::upper_bound(begin, end, low);
        const auto last = std::lower_bound(first, end, high);
        const bool continuous_target = side == 1 && !surface.continue_boundary_spans;
        if (continuous_target && first != last && *first == *(last - 1)) {
          // The derivative hull can cross one continuous target knot. Keep a
          // root there inside the search cell, where uniqueness can be proved.
          if (candidate == *first) {
            candidate = std::lerp(low, high, .53);
          }
          if (candidate == *first) {
            candidate = low;
          }
        }
        else if (first != last && (!knot_partition || relative > widest)) {
          split = k;
          const auto median = first + (last - first) / 2;
          location = *median;
          if (continuous_target) {
            // Split between two distinct knots so even a root on the median
            // knot can be handled by a later two-span derivative proof.
            const auto next = std::upper_bound(median, last, *median);
            const auto lower = next == last ? std::lower_bound(first, median, *median) - 1 :
                                              median;
            const auto upper = next == last ? median : next;
            const double between = std::midpoint(*lower, *upper);
            if (*lower < between && between < *upper) {
              location = between;
            }
          }
          widest = relative;
          knot_partition = true;
        }
      }
      // An off-center split avoids repeatedly landing on symmetry axes.
      if (!knot_partition && relative > widest && low < candidate && candidate < high) {
        split = k;
        location = candidate;
        widest = relative;
      }
    }
    if (contracted && !knot_partition) {
      pending.push_back({next, cell.depth + 1});
      continue;
    }
    if (split < 0) {
      if ((owner && outside_trim(enclosure[1])) || prove_boundary_root(cell.box)) {
        continue;
      }
      return {};
    }
    Cell left{next, cell.depth + 1}, right = left;
    left.box[split / 2].max[split % 2] = right.box[split / 2].min[split % 2] = location;
    pending.push_back(right);
    pending.push_back(left);
  }
  std::sort(roots.begin(), roots.end(), [](const auto &a, const auto &b) {
    return a.parameter < b.parameter;
  });
  return roots;
}

std::optional<std::vector<CurveSurfaceRootBounds>> bound_curve_surface_roots(
    const Curve &curve, std::array<double, 2> interval, const SurfacePatch &surface, size_t &work)
{
  return collect_trim_surface_roots(curve, interval, surface, nullptr, work);
}

std::optional<std::vector<CurveSurfaceRootBounds>> detail::bound_trimmed_surface_ray_roots(
    const Curve &ray,
    std::array<double, 2> interval,
    const SurfacePatch &surface,
    const UVTrimClassifier &trim,
    size_t &work)
{
  return collect_trim_surface_roots(ray, interval, surface, nullptr, work, nullptr, -1, &trim);
}

std::optional<std::vector<CurveSurfaceRootBounds>> detail::bound_projected_planar_trim_roots(
    const Curve &trim,
    std::array<double, 2> interval,
    const Surface &plane,
    int dropped_axis,
    const SurfacePatch &spline,
    size_t &work)
{
  if ((trim.kind != CurveKind::Line && trim.kind != CurveKind::BSpline) ||
      plane.kind != SurfaceKind::Plane ||
      spline.support.kind != SurfaceKind::BSpline || dropped_axis < 0 || dropped_axis >= 3)
  {
    return {};
  }
  return collect_trim_surface_roots(trim, interval, spline, nullptr, work, &plane, dropped_axis);
}

std::optional<std::vector<CurveSurfaceRootBounds>> bound_mapped_trim_surface_roots(
    const Curve &map,
    std::array<double, 2> interval,
    const SurfacePatch &owner,
    const SurfacePatch &target,
    size_t &work)
{
  if (owner.support.kind == SurfaceKind::BSpline) {
    if (!detail::spline_trim_in_chart(map, {0, 0, {}, interval[0], interval[1]}, owner.domain)) {
      return {};
    }
  }
  else {
    const auto uv = bound_curve(map, interval[0], interval[1]);
    if (!uv || !(owner.domain.min[0] <= uv->min.x && uv->max.x <= owner.domain.max[0] &&
                 owner.domain.min[1] <= uv->min.y && uv->max.y <= owner.domain.max[1]))
    {
      return {};
    }
  }
  return collect_trim_surface_roots(map, interval, target, &owner, work);
}

std::optional<std::vector<CurveSurfaceRootBounds>> bound_mapped_spline_surface_roots(
    const Curve &map,
    std::array<double, 2> interval,
    const Surface &owner,
    const SurfacePatch &surface,
    size_t &work,
    const UVTrimClassifier *target_trim)
{
  if (owner.kind != SurfaceKind::BSpline || !owner.spline) {
    return {};
  }
  const auto domain = spline_domain(*owner.spline);
  const Edge trim{0, 0, {}, interval[0], interval[1]};
  if (!domain ||
      !detail::spline_trim_in_chart(
          map, trim, {{(*domain)[0].min, (*domain)[1].min}, {(*domain)[0].max, (*domain)[1].max}}))
  {
    return {};
  }
  const SurfacePatch patch{owner, {{(*domain)[0].min, (*domain)[1].min},
                                   {(*domain)[0].max, (*domain)[1].max}}};
  return collect_trim_surface_roots(map, interval, surface, &patch, work, nullptr, -1, target_trim);
}

std::optional<std::vector<CurveSurfaceRootBounds>> detail::bound_quadric_trim_spline_roots(
    const Curve &map,
    std::array<double, 2> interval,
    const Surface &quadric,
    const SurfacePatch &spline,
    size_t &work,
    const Curve *profile)
{
  if ((map.kind != CurveKind::Line && map.kind != CurveKind::BSpline) ||
      (quadric.kind != SurfaceKind::Cylinder && quadric.kind != SurfaceKind::Sphere &&
       (quadric.kind != SurfaceKind::Cone || !profile)))
  {
    return {};
  }
  const SurfacePatch patch{quadric, {}, profile};
  return collect_trim_surface_roots(map, interval, spline, &patch, work);
}

static SurfaceIntersectionSearch search_intersections(const ParametricSurface &a,
                                                       const ParametricSurface &b,
                                                       SurfaceSearchOptions o,
                                                       bool first_proposal)
{
  SurfaceIntersectionSearch result;
  if (!valid(o) || !a.evaluate || !b.evaluate)
    return result;
  bool limit = false;
  result.status = SurfaceSearchStatus::Unresolved;
  std::vector<NormalizedTrace> normalized_traces;
  // Restrict the correction to each cell. A root outside a candidate is not
  // evidence that the candidate itself was searched successfully.
  ParametricSurface local_a = a, local_b = b;
  const auto search_candidate = [&](const SurfaceCandidate &candidate, size_t i) {
    local_a.domain = candidate.first;
    local_b.domain = candidate.second;
    SurfaceCorrection correction;
    bool singular = false;
    for (int attempt = 0; attempt < 9; ++attempt) {
      if (result.corrections == o.max_corrections) {
        result.status = SurfaceSearchStatus::Limit;
        return false;
      }
      const auto start = trial(candidate, attempt);
      ++result.corrections;
      correction = correct_surface_intersection(
          local_a, local_b, start.first, start.second, o.tracing);
      if (correction.status == SurfaceSolveStatus::Converged && correction.point)
        break;
      if (correction.status == SurfaceSolveStatus::InvalidInput) {
        result.status = SurfaceSearchStatus::InvalidInput;
        return false;
      }
      singular |= correction.status == SurfaceSolveStatus::Singular;
    }
    if (correction.status != SurfaceSolveStatus::Converged || !correction.point) {
      result.unresolved.push_back({i, correction.status, singular});
      result.processed_candidates = i + 1;
      return true;
    }
    result.processed_candidates = i + 1;
    SurfaceSearchSeed seed{*correction.point, i, {}};
    const Parameters q = normalized(a, b, seed.point);
    bool association_limit = false;
    seed.nearby_trace = nearby(q,
                               normalized_traces,
                               o.association_distance,
                               result.association_checks,
                               o.max_association_checks,
                               association_limit);
    if (association_limit) {
      result.seeds.push_back(std::move(seed));
      result.status = SurfaceSearchStatus::Limit;
      return false;
    }
    if (!seed.nearby_trace) {
      const size_t remaining = o.max_trace_points - result.trace_points;
      if (result.traces.size() >= o.max_traces || remaining < 3) {
        // Retain the corrected seed even when tracing it exceeds the work budget.
        result.seeds.push_back(std::move(seed));
        result.status = SurfaceSearchStatus::Limit;
        return false;
      }
      auto tracing = o.tracing;
      tracing.max_points = std::min(tracing.max_points, remaining);
      auto trace = trace_surface_intersection(a, b, seed.point.first, seed.point.second, tracing);
      result.trace_points += trace.points.size();
      const size_t index = result.traces.size();
      NormalizedTrace values;
      // Only regular branches reaching boundaries or closing a loop are useful for
      // proximity associations. Failed traces remain diagnostics and cannot mask seeds.
      if (trace.points.size() >= 2 &&
          (trace.end == SurfaceTraceEnd::Boundary || trace.end == SurfaceTraceEnd::Closed))
      {
        if (!first_proposal) {
          values.reserve(trace.points.size());
          for (const auto &p : trace.points) {
            values.push_back(normalized(a, b, p));
          }
        }
        seed.nearby_trace = index;
      }
      if (trace.end == SurfaceTraceEnd::Limit)
        limit = true;
      result.traces.push_back(std::move(trace));
      if (first_proposal && seed.nearby_trace) {
        result.seeds.push_back(std::move(seed));
        result.status = limit ? SurfaceSearchStatus::Limit : SurfaceSearchStatus::Partial;
        return false;
      }
      normalized_traces.push_back(std::move(values));
    }
    result.seeds.push_back(std::move(seed));
    return true;
  };
  if (first_proposal) {
    result.cover = detail::visit_surface_candidates_until(
        a, b, o.parameter_resolution, o.tracing.distance_tolerance, o.max_box_visits,
        search_candidate);
    limit |= result.cover.status == SurfaceCandidateStatus::Limit;
  }
  else {
    result.cover = surface_candidates(
        a, b, o.parameter_resolution, o.tracing.distance_tolerance, o.max_box_visits);
    limit = result.cover.status == SurfaceCandidateStatus::Limit;
    for (size_t i = 0; i < result.cover.pairs.size(); ++i) {
      if (!search_candidate(result.cover.pairs[i], i)) {
        break;
      }
    }
  }
  if (result.cover.status == SurfaceCandidateStatus::InvalidInput) {
    result.status = SurfaceSearchStatus::InvalidInput;
    return result;
  }
  if (result.cover.status == SurfaceCandidateStatus::Complete && result.cover.pairs.empty()) {
    result.status = SurfaceSearchStatus::Separated;
    return result;
  }
  if (result.status != SurfaceSearchStatus::Unresolved) {
    return result;
  }
  // Even if every candidate yielded a root, additional branches in a cell have
  // NOT been excluded. This status can never stand in for a complete Boolean solve.
  result.status = limit                ? SurfaceSearchStatus::Limit :
                  result.seeds.empty() ? SurfaceSearchStatus::Unresolved :
                                         SurfaceSearchStatus::Partial;
  return result;
}

SurfaceIntersectionSearch search_surface_intersections(const ParametricSurface &a,
                                                        const ParametricSurface &b,
                                                        SurfaceSearchOptions options)
{
  return search_intersections(a, b, options, false);
}

SurfaceIntersectionSearch detail::find_surface_intersection_proposal(const ParametricSurface &a,
                                                                     const ParametricSurface &b,
                                                                     SurfaceSearchOptions options)
{
  return search_intersections(a, b, options, true);
}

}  // namespace blender::solid
