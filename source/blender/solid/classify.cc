/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_classify.hh"
#include "SOL_boolean.hh"
#include "SOL_intersections.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "SOL_parametric.hh"
#include "SOL_quadric.hh"
#include "SOL_surface_search.hh"
#include "SOL_uv_arrangement.hh"
#include "cone_chart.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "planar_projection.hh"
#include "rational_quadratic.hh"
#include "spline_identity.hh"
#include "spline_chart_boundary.hh"
#include "spline_plane_face.hh"
#include "spline_plane_internal.hh"
#include "spline_sweep.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {

constexpr double period = 2 * std::numbers::pi;
constexpr double roundoff = 64 * std::numeric_limits<double>::epsilon();
using State = PointClassification;

bool finite(Vec3 v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void check_tolerance(ClassificationTolerance tolerance, Vec3 point)
{
  if (!finite(point) || !std::isfinite(tolerance.distance) || tolerance.distance < 0 ||
      !std::isfinite(tolerance.angle) || tolerance.angle < 0 || tolerance.angle >= 1)
    throw std::runtime_error(
        "Native classification needs finite points and nonnegative tolerances");
}

using detail::exact::Expansion;

/** Enclose an exact ratio by a double or its two adjacent neighbors. */
std::optional<std::array<double, 2>> projection_ratio_bounds(const Expansion &numerator,
                                                             const Expansion &denominator)
{
  const auto value = detail::exact::rounded_ratio(numerator, denominator);
  if (!value) {
    return {};
  }
  Expansion residual = numerator;
  if (!detail::exact::accumulate_scaled(residual, denominator, -*value)) {
    return {};
  }
  if (residual.back() == 0) {
    return std::array{*value, *value};
  }
  constexpr double infinity = std::numeric_limits<double>::infinity();
  const bool above = (residual.back() > 0) == (denominator.back() > 0);
  const double neighbor = std::nextafter(*value, above ? infinity : -infinity);
  return std::array{std::min(*value, neighbor), std::max(*value, neighbor)};
}

bool accumulate_projection_product(Expansion &sum,
                                   const Expansion &a,
                                   const Expansion &b,
                                   int sign = 1)
{
  for (long double term : b) {
    if (!detail::exact::accumulate_scaled(sum, a, sign * term)) {
      return false;
    }
  }
  return true;
}

struct SplineProjectionRow {
  Expansion offset{0};
  std::array<Expansion, 3> direction{{{0}, {0}, {0}}};
};

struct SplineAxisRemap {
  int axis;
  /** Increasing parameter pairs in the projected and original charts. */
  std::vector<std::pair<double, double>> knots;

  std::optional<std::array<double, 2>> inverse(double value) const
  {
    using namespace detail::exact;
    auto upper = std::upper_bound(knots.begin() + 1, knots.end() - 1, value,
                                  [](double x, const auto &knot) { return x < knot.first; });
    const auto [a, u] = *(upper - 1);
    const auto [b, v] = *upper;
    const auto numerator = product_sum({{value, v}, {-value, u}, {-a, v}, {b, u}});
    const auto denominator = product_sum({{b}, {-a}});
    return numerator && denominator ? projection_ratio_bounds(*numerator, *denominator) :
                                       std::nullopt;
  }
};

struct SplineProjection {
  std::array<int, 2> world_axes;
  int height;
  SurfaceDomain domain;
  std::array<SplineProjectionRow, 2> rows;
  Expansion determinant;
  std::array<double, 2> row_norms;
  double inverse_norm;
  Vec3 ray;
  bool identity;
  bool weighted_ray_locked = false;
  SurfaceUV chart_error{};
  std::optional<SplineAxisRemap> parameter_remap{};

  std::optional<SurfaceDomain> coordinates(Vec3 point, double radius) const
  {
    constexpr double infinity = std::numeric_limits<double>::infinity();
    const double x = point[world_axes[0]], y = point[world_axes[1]];
    SurfaceDomain result{{x, y}, {x, y}};
    if (!identity) {
      const std::array world{x, y, point[height]};
      for (int i = 0; i < 2; ++i) {
        Expansion numerator = rows[i].offset;
        for (int j = 0; j < 3; ++j) {
          if (!detail::exact::accumulate_scaled(numerator, rows[i].direction[j], world[j])) {
            return {};
          }
        }
        const auto bounds = projection_ratio_bounds(numerator, determinant);
        if (!bounds) {
          return {};
        }
        result.min[i] = (*bounds)[0];
        result.max[i] = (*bounds)[1];
      }
    }
    if (parameter_remap) {
      const int axis = parameter_remap->axis;
      const auto low = parameter_remap->inverse(result.min[axis]);
      const auto high = parameter_remap->inverse(result.max[axis]);
      if (!low || !high) return {};
      result.min[axis] = (*low)[0];
      result.max[axis] = (*high)[1];
    }
    for (int i = 0; i < 2; ++i) {
      if (radius != 0 || chart_error[i] != 0) {
        double extent = radius == 0 ? 0 : std::nextafter(row_norms[i] * radius, infinity);
        if (chart_error[i] != 0) {
          extent = std::nextafter(extent + chart_error[i], infinity);
        }
        result.min[i] = std::nextafter(result.min[i] - extent, -infinity);
        result.max[i] = std::nextafter(result.max[i] + extent, infinity);
      }
    }
    return result;
  }
};

// One world coordinate is (offset + direction[0]*u + direction[1]*v)
// divided by denominator. All four terms are retained exactly.
struct SplineWorldCoordinate {
  Expansion offset{0};
  std::array<Expansion, 2> direction{{{0}, {0}}};
  Expansion denominator{0};
};

struct WeightedSplineAffineFit {
  std::array<SplineWorldCoordinate, 3> coordinates;
  std::optional<std::array<Expansion, 3>> bend;
  std::optional<Vec3> cartesian_bend;
};

std::optional<Vec3> exact_spline_ray(const std::array<Expansion, 3> &residual,
                                    const Expansion &scale);

bool uniform_spline_weights(const RationalBSplineSurface &spline)
{
  return std::all_of(spline.weights.begin(), spline.weights.end(), [&](double weight) {
    return weight == spline.weights.front();
  });
}

/** Prove that the surface is affine in the chart up to displacement along
 * one fixed direction. With homogeneous coordinates N,W, each component of
 * N-W*affine is a polynomial of bidegree at most (p+1,q+1) on every knot
 * rectangle. Exact evaluations at p+2 by q+2 distinct nodes certify the
 * entire polynomial, including when the weights vary in both directions. */
std::optional<WeightedSplineAffineFit> weighted_spline_affine_fit(
    const RationalBSplineSurface &spline,
    const std::array<SplineDomain, 2> &domain,
    size_t *remaining_work = nullptr)
try {
  if (spline.u_degree > 3 || spline.v_degree > 3) {
    return {};
  }
  using namespace detail::exact;
  const std::array knots{&spline.u_knots, &spline.v_knots};
  const std::array counts{spline.u_count, spline.v_count};
  const std::array degrees{spline.u_degree, spline.v_degree};
  std::array<size_t, 2> first, last;
  for (int axis = 0; axis < 2; ++axis) {
    const auto &k = *knots[axis];
    first[axis] = std::upper_bound(k.begin(), k.end(), domain[axis].min) - k.begin() - 1;
    last[axis] = std::lower_bound(k.begin(), k.end(), domain[axis].max) - k.begin() - 1;
  }
  size_t visits = 1048576;
  const auto visit = [&](size_t count = 1) {
    if (remaining_work && *remaining_work < count) {
      *remaining_work = 0;
      throw std::runtime_error("Weighted spline projection exhausted the shared work budget");
    }
    if (visits < count) {
      throw std::runtime_error("Weighted spline projection exceeded its work limit");
    }
    visits -= count;
    if (remaining_work) *remaining_work -= count;
  };
  const auto sample = [&](size_t span_u, size_t span_v, double u, double v) {
    const std::array us{u, u, u}, vs{v, v, v};
    return detail::exact_homogeneous_blossom(
        *knots[1], span_v, std::span(vs).first(degrees[1]), [&](size_t row) {
          return detail::exact_homogeneous_blossom(
              *knots[0], span_u, std::span(us).first(degrees[0]), [&](size_t column) {
                const size_t index = row * counts[0] + column;
                return detail::exact_spline_control(spline.poles[index], spline.weights[index], visit);
              }, visit);
        }, visit);
  };
  const auto add = [&](Expansion &sum, const Expansion &value, long double factor) {
    visit(value.size());
    if (!accumulate_scaled(sum, value, factor)) {
      throw std::runtime_error("Weighted spline projection exceeded exact arithmetic range");
    }
  };
  const auto multiply_add = [&](Expansion &sum, const Expansion &a, const Expansion &b,
                               int sign = 1) {
    visit(a.size() * b.size());
    if (!accumulate_projection_product(sum, a, b, sign)) {
      throw std::runtime_error("Weighted spline projection exceeded exact arithmetic range");
    }
  };
  const auto multiply = [&](const Expansion &a, const Expansion &b) {
    Expansion result{0};
    multiply_add(result, a, b);
    return result;
  };
  const auto base = sample(first[0], first[1], domain[0].min, domain[1].min);
  const std::array end{sample(last[0], first[1], domain[0].max, domain[1].min),
                       sample(first[0], last[1], domain[0].min, domain[1].max)};
  std::array<Expansion, 2> width_scale;
  for (int axis = 0; axis < 2; ++axis) {
    Expansion width{domain[axis].max};
    add(width, {domain[axis].min}, -1);
    width_scale[axis] = multiply(width, end[axis][3]);
  }
  const auto scale = multiply(width_scale[0], width_scale[1]);
  const auto denominator = multiply(base[3], scale);
  WeightedSplineAffineFit fit;
  for (int axis = 0; axis < 3; ++axis) {
    auto &coordinate = fit.coordinates[axis];
    coordinate.denominator = denominator;
    coordinate.offset = multiply(base[axis], scale);
    for (int parameter = 0; parameter < 2; ++parameter) {
      Expansion delta = multiply(end[parameter][axis], base[3]);
      multiply_add(delta, base[axis], end[parameter][3], -1);
      coordinate.direction[parameter] = multiply(delta, width_scale[1 - parameter]);
      add(coordinate.offset, coordinate.direction[parameter], -domain[parameter].min);
    }
  }
  const auto nodes = [&](int axis, size_t span) {
    std::array<double, 5> values{};
    const auto &k = *knots[axis];
    const int intervals = degrees[axis] + 1;
    for (int i = 0; i <= intervals; ++i) {
      values[i] = std::lerp(k[span], k[span + 1], i == intervals ? 1.0 : i * .25);
      if (i && values[i] <= values[i - 1]) {
        throw std::runtime_error("Weighted spline projection span has too few distinct parameters");
      }
    }
    return values;
  };
  for (size_t sv = first[1]; sv <= last[1]; ++sv) {
    if ((*knots[1])[sv] == (*knots[1])[sv + 1]) {
      continue;
    }
    const auto vs = nodes(1, sv);
    for (size_t su = first[0]; su <= last[0]; ++su) {
      if ((*knots[0])[su] == (*knots[0])[su + 1]) {
        continue;
      }
      const auto us = nodes(0, su);
      for (double v : std::span(vs).first(degrees[1] + 2)) {
        for (double u : std::span(us).first(degrees[0] + 2)) {
          const auto point = sample(su, sv, u, v);
          std::array<Expansion, 3> residual;
          for (int axis = 0; axis < 3; ++axis) {
            const auto &coordinate = fit.coordinates[axis];
            Expansion affine = coordinate.offset;
            add(affine, coordinate.direction[0], u);
            add(affine, coordinate.direction[1], v);
            residual[axis] = multiply(point[axis], denominator);
            multiply_add(residual[axis], point[3], affine, -1);
          }
          const bool nonzero = std::any_of(residual.begin(), residual.end(), [](const Expansion &axis) {
            return axis.back() != 0;
          });
          if (nonzero && !fit.cartesian_bend) {
            // The physical displacement uses the common denominator of the
            // sampled and affine positions. Cancelling it can make the exact
            // ray representable even when the raw residual needs extra bits.
            const size_t work = point[3].size() * denominator.size();
            if (work <= visits && (!remaining_work || work <= *remaining_work)) {
              visit(work);
              Expansion scale{0};
              if (accumulate_projection_product(scale, point[3], denominator)) {
                fit.cartesian_bend = exact_spline_ray(residual, scale);
              }
            }
          }
          if (!fit.bend) {
            if (nonzero) {
              fit.bend = std::move(residual);
            }
            continue;
          }
          for (int axis = 0; axis < 3; ++axis) {
            const int j = (axis + 1) % 3, k = (axis + 2) % 3;
            Expansion cross = multiply(residual[j], (*fit.bend)[k]);
            multiply_add(cross, residual[k], (*fit.bend)[j], -1);
            if (cross.back() != 0) {
              return {};
            }
          }
        }
      }
    }
  }
  return fit;
}
catch (const std::runtime_error &) {
  return {};
}

/** Prove an affine Cartesian component from the equal-weight control net
 * and Greville knot sums without rounding either slope. */
std::optional<SplineWorldCoordinate> spline_world_coordinate(
    const RationalBSplineSurface &spline, int axis, std::optional<int> height, Vec3 ray,
    bool fit_only = false)
{
  using namespace detail::exact;
  if (height == axis) {
    return {};
  }
  // Project onto the height-zero plane after clearing the ray's height
  // component. The projected control coefficients need not fit in doubles.
  const bool oblique = height && ray[axis] != 0;
  auto coefficient = [&](size_t index) -> std::optional<Expansion> {
    const Vec3 pole = spline.poles[index];
    if (oblique) {
      return product_sum({{ray[*height], pole[axis]}, {-ray[axis], pole[*height]}});
    }
    return Expansion{pole[axis]};
  };
  const auto first_pole = coefficient(0);
  if (!first_pole) {
    return {};
  }
  struct AxisFit {
    Expansion slope{0};
    Expansion shift{0};
    Expansion span{1};
  };
  std::array<AxisFit, 2> fit;
  for (int parameter = 0; parameter < 2; ++parameter) {
    const size_t count = parameter == 0 ? spline.u_count : spline.v_count;
    const size_t stride = parameter == 0 ? 1 : spline.u_count;
    const size_t degree = parameter == 0 ? spline.u_degree : spline.v_degree;
    const auto &knots = parameter == 0 ? spline.u_knots : spline.v_knots;
    auto pole_span = coefficient((count - 1) * stride);
    if (!pole_span || !accumulate_scaled(*pole_span, *first_pole, -1)) {
      return {};
    }

    // Compare the reference row or column by cross multiplication. The
    // common degree cancels between the full and partial knot sums.
    auto &row = fit[parameter];
    const bool constant = pole_span->back() == 0;
    Expansion first_sum{0}, span{0}, step{0};
    if (!constant) {
      for (size_t k = 1; k <= degree; ++k) {
        if (!add_exact(first_sum, knots[k]) || !add_exact(span, knots[count - 1 + k])) {
          return {};
        }
      }
      if (!accumulate_scaled(span, first_sum, -1) || span.back() <= 0) {
        return {};
      }
    }
    for (size_t i = 1; !fit_only && i + 1 < count; ++i) {
      auto delta = coefficient(i * stride);
      if (!delta || !accumulate_scaled(*delta, *first_pole, -1)) {
        return {};
      }
      if (constant) {
        if (delta->back() != 0) {
          return {};
        }
        continue;
      }
      Expansion residual{0};
      if (!add_exact(step, -knots[i]) || !add_exact(step, knots[i + degree]) ||
          !accumulate_projection_product(residual, *delta, span) ||
          !accumulate_projection_product(residual, *pole_span, step, -1) ||
          residual.back() != 0)
      {
        return {};
      }
    }
    if (!constant) {
      if (!accumulate_scaled(row.slope, *pole_span, degree) ||
          !accumulate_projection_product(row.shift, *pole_span, first_sum, -1))
      {
        return {};
      }
      row.span = std::move(span);
    }
  }
  if (fit[0].slope.back() == 0 && fit[1].slope.back() == 0) {
    return {};
  }

  // Verify that every other row and column differs only by its expected offset.
  for (size_t v = 1; !fit_only && v < spline.v_count; ++v) {
    const auto row_start = coefficient(v * spline.u_count);
    if (!row_start) {
      return {};
    }
    for (size_t u = 1; u < spline.u_count; ++u) {
      if (!oblique) {
        const double value = spline.poles[v * spline.u_count + u][axis];
        const double along_u = spline.poles[u][axis];
        if ((value == along_u && row_start->back() == first_pole->back()) ||
            (value == row_start->back() && along_u == first_pole->back()))
        {
          continue;
        }
      }
      auto residual = coefficient(v * spline.u_count + u);
      const auto column_start = coefficient(u);
      if (!residual || !column_start ||
          !accumulate_scaled(*residual, *row_start, -1) ||
          !accumulate_scaled(*residual, *column_start, -1) ||
          !accumulate_scaled(*residual, *first_pole, 1) || residual->back() != 0)
      {
        return {};
      }
    }
  }
  SplineWorldCoordinate row;
  if (!accumulate_projection_product(row.denominator, fit[0].span, fit[1].span) ||
      !accumulate_projection_product(row.offset, row.denominator, *first_pole))
  {
    return {};
  }
  for (int i = 0; i < 2; ++i) {
    if (!accumulate_projection_product(row.offset, fit[i].shift, fit[1 - i].span) ||
        !accumulate_projection_product(row.direction[i], fit[i].slope, fit[1 - i].span))
    {
      return {};
    }
  }
  return row;
}

std::optional<SplineProjection> affine_spline_projection(
    const RationalBSplineSurface &spline,
    const std::array<SplineDomain, 2> &domain,
    std::optional<int> tilted_height = std::nullopt,
    Vec3 tilted_ray = {},
    const WeightedSplineAffineFit *weighted = nullptr,
    bool fit_only = false)
{
  auto projected_row = [&](int axis) -> std::optional<SplineWorldCoordinate> {
    if (!weighted) {
      return spline_world_coordinate(spline, axis, tilted_height, tilted_ray, fit_only);
    }
    if (tilted_height == axis) {
      return {};
    }
    const bool oblique = tilted_height && tilted_ray[axis] != 0;
    auto project = [&](const Expansion &coordinate, const Expansion &height,
                       Expansion &result) {
      using detail::exact::accumulate_scaled;
      result = {0};
      return accumulate_scaled(result, coordinate, tilted_ray[*tilted_height]) &&
             accumulate_scaled(result, height, -tilted_ray[axis]);
    };
    if (weighted->bend) {
      const auto &bend = *weighted->bend;
      Expansion residual = bend[axis];
      if ((oblique && !project(bend[axis], bend[*tilted_height], residual)) ||
          residual.back() != 0)
      {
        return {};
      }
    }
    auto row = weighted->coordinates[axis];
    if (oblique) {
      const auto &along_ray = weighted->coordinates[*tilted_height];
      const auto &coordinate = weighted->coordinates[axis];
      if (!project(coordinate.offset, along_ray.offset, row.offset) ||
          !project(coordinate.direction[0], along_ray.direction[0], row.direction[0]) ||
          !project(coordinate.direction[1], along_ray.direction[1], row.direction[1]))
      {
        return {};
      }
    }
    return row;
  };
  const std::array rows{projected_row(0), projected_row(1), projected_row(2)};
  constexpr double infinity = std::numeric_limits<double>::infinity();
  // Keep the same axial ray when a separate world axis still exists for
  // each parameter. Other certified pairs cover rotated or sheared charts.
  for (bool aligned_only : {true, false}) {
    for (int i = 0; i < 3; ++i) {
      for (int j = i + 1; j < 3; ++j) {
        const int height = 3 - i - j;
        if ((tilted_height && *tilted_height != height) || !rows[i] || !rows[j]) {
          continue;
        }
        const auto &world_x = *rows[i], &world_y = *rows[j];
        const auto &[a, b] = world_x.direction;
        const auto &[c, d] = world_y.direction;
        const bool oblique = tilted_ray[i] != 0 || tilted_ray[j] != 0;
        const bool axis_aligned = (b.back() == 0 && c.back() == 0) ||
                                  (a.back() == 0 && d.back() == 0);
        if (axis_aligned != aligned_only) {
          continue;
        }
        Expansion determinant{0};
        if (!accumulate_projection_product(determinant, a, d) ||
            !accumulate_projection_product(determinant, b, c, -1) || determinant.back() == 0)
        {
          continue;
        }

        // Apply Cramer's rule to the two exact equations. Each RHS has
        // its own denominator scale and offset from the Greville fit.
        std::array<SplineProjectionRow, 2> inverse;
        std::array<double, 2> norms{};
        for (int axis = 0; axis < 2; ++axis) {
          auto &row = inverse[axis];
          const Expansion &left = axis == 0 ? d : c, &right = axis == 0 ? b : a;
          const int sign = axis == 0 ? 1 : -1;
          Expansion x_coefficient{0}, y_coefficient{0};
          // If a world axis participates in the oblique projection, its
          // equation uses H * world[axis] - ray[axis] * world[height].
          const double x_scale = tilted_ray[i] == 0 ? 1 : tilted_ray[height];
          const double y_scale = tilted_ray[j] == 0 ? 1 : tilted_ray[height];
          if (!accumulate_projection_product(x_coefficient, left, world_x.denominator, sign) ||
              !accumulate_projection_product(y_coefficient, right, world_y.denominator, -sign) ||
              !accumulate_projection_product(row.offset, left, world_x.offset, -sign) ||
              !accumulate_projection_product(row.offset, right, world_y.offset, sign) ||
              !detail::exact::accumulate_scaled(row.direction[0], x_coefficient, x_scale) ||
              !detail::exact::accumulate_scaled(row.direction[1], y_coefficient, y_scale) ||
              !detail::exact::accumulate_scaled(row.direction[2], x_coefficient, -tilted_ray[i]) ||
              !detail::exact::accumulate_scaled(row.direction[2], y_coefficient, -tilted_ray[j]))
          {
            break;
          }
          std::array<double, 3> bounds{};
          for (int k = 0; k < 3; ++k) {
            const auto range = projection_ratio_bounds(row.direction[k], determinant);
            bounds[k] = range ? std::max(std::abs((*range)[0]), std::abs((*range)[1])) : infinity;
          }
          const auto [x, y, z] = bounds;
          norms[axis] = z == 0 && (x == 0 || y == 0) ?
                            std::max(x, y) :
                            std::nextafter(std::hypot(x, y, z) * (1 + roundoff), infinity);
        }
        if (norms[0] == 0 || norms[1] == 0) {
          continue;
        }
        const double norm = axis_aligned && !oblique ? std::max(norms[0], norms[1]) :
            std::nextafter(std::hypot(norms[0], norms[1]) * (1 + roundoff), infinity);
        if (!std::isfinite(norm)) {
          continue;
        }
        auto unit = [&](const Expansion &value) {
          Expansion residual = value;
          return detail::exact::accumulate_scaled(residual, determinant, -1) &&
                 residual.back() == 0;
        };
        const bool identity = !oblique && inverse[0].offset.back() == 0 &&
                              inverse[1].offset.back() == 0 &&
                              inverse[0].direction[1].back() == 0 &&
                              inverse[1].direction[0].back() == 0 &&
                              unit(inverse[0].direction[0]) && unit(inverse[1].direction[1]);
        Vec3 ray = tilted_ray;
        if (!oblique) {
          ray[height] = 1;
        }
        return SplineProjection{{i, j},
                                height,
                                {{domain[0].min, domain[1].min}, {domain[0].max, domain[1].max}},
                                std::move(inverse),
                                std::move(determinant),
                                norms,
                                norm,
                                ray,
                                identity,
                                weighted && weighted->bend.has_value()};
      }
    }
  }
  return {};
}

/** An affine control net has zero mixed differences and zero changes of
 * slope along its two Greville grids. A nonzero residual of a tilted graph
 * has the direction of the ray that keeps both chart coordinates fixed. */
std::optional<std::array<Expansion, 3>> spline_ray_residual(const RationalBSplineSurface &s,
                                                           bool dominant = false)
{
  using namespace detail::exact;
  auto residual = [&](auto component) -> std::array<Expansion, 3> {
    std::array<Expansion, 3> value;
    for (int axis = 0; axis < 3; ++axis) {
      auto term = component(axis);
      if (!term) {
        return {};
      }
      value[axis] = std::move(*term);
    }
    return value;
  };
  std::optional<std::array<Expansion, 3>> best;
  long double largest = 0;
  auto consider = [&](std::array<Expansion, 3> value) {
    if (value[0].empty()) return false;
    const long double size = std::max({std::abs(value[0].back()), std::abs(value[1].back()),
                                       std::abs(value[2].back())});
    if (size > largest) {
      largest = size;
      best = std::move(value);
      return !dominant;
    }
    return false;
  };
  for (size_t v = 1; v < s.v_count; ++v) {
    for (size_t u = 1; u < s.u_count; ++u) {
      const Vec3 p = s.poles[v * s.u_count + u];
      const Vec3 row = s.poles[v * s.u_count], column = s.poles[u], origin = s.poles.front();
      auto delta = residual([&](int i) {
        return product_sum({{p[i]}, {-row[i]}, {-column[i]}, {origin[i]}});
      });
      if (consider(std::move(delta))) return best;
    }
  }
  for (int axis = 0; axis < 2; ++axis) {
    const auto &knots = axis == 0 ? s.u_knots : s.v_knots;
    const size_t count = axis == 0 ? s.u_count : s.v_count;
    const size_t degree = axis == 0 ? s.u_degree : s.v_degree;
    const size_t stride = axis == 0 ? 1 : s.u_count;
    for (size_t k = 1; k + 1 < count; ++k) {
      const Vec3 a = s.poles[(k - 1) * stride], b = s.poles[k * stride];
      const Vec3 c = s.poles[(k + 1) * stride];
      const double high_a = knots[k + degree], low_a = knots[k];
      const double high_b = knots[k + degree + 1], low_b = knots[k + 1];
      auto delta = residual([&](int i) {
        return product_sum({{c[i], high_a}, {-c[i], low_a}, {-b[i], high_a}, {b[i], low_a},
                            {-b[i], high_b}, {b[i], low_b}, {a[i], high_b}, {-a[i], low_b}});
      });
      if (consider(std::move(delta))) return best;
    }
  }
  return best;
}

std::optional<SplineProjection> project_spline_along_ray(
    const RationalBSplineSurface &spline,
    const std::array<SplineDomain, 2> &domain,
    int height,
    Vec3 ray,
    const WeightedSplineAffineFit *weighted = nullptr)
{
  if (ray[height] <= 0 || !std::isfinite(length(ray))) {
    return {};
  }
  return affine_spline_projection(spline, domain, height, ray, weighted);
}

std::optional<Vec3> exact_spline_ray(const std::array<Expansion, 3> &residual,
                                    const Expansion &scale)
{
  Vec3 ray;
  for (int axis = 0; axis < 3; ++axis) {
    const auto range = projection_ratio_bounds(residual[axis], scale);
    if (!range || (*range)[0] != (*range)[1] || !std::isfinite((*range)[0])) {
      return {};
    }
    ray[axis] = (*range)[0];
  }
  return ray;
}

std::optional<SplineProjection> spline_projection_along_residual(
    const RationalBSplineSurface &spline,
    const std::array<SplineDomain, 2> &domain,
    const std::array<Expansion, 3> &residual,
    const WeightedSplineAffineFit *fit = nullptr)
{
  std::array<int, 3> axes{0, 1, 2};
  std::stable_sort(axes.begin(), axes.end(), [&](int a, int b) {
    return std::abs(residual[a].back()) > std::abs(residual[b].back());
  });
  int exponent;
  std::frexp(std::abs(residual[axes.front()].back()), &exponent);
  auto scaled_ray = exact_spline_ray(residual, {std::ldexp(1.L, exponent - 1)});
  if (!scaled_ray && fit && fit->bend && *fit->bend == residual) {
    scaled_ray = fit->cartesian_bend;
  }
  for (int height : axes) {
    if (residual[height].back() == 0) {
      break;
    }
    if (const auto ray = exact_spline_ray(residual, residual[height])) {
      if (auto projection = project_spline_along_ray(spline, domain, height, *ray, fit)) {
        return projection;
      }
    }
    if (scaled_ray) {
      // Keep another exact scaling of the ray when dividing by the height
      // would make one of its components nonrepresentable.
      const Vec3 ray = (*scaled_ray)[height] > 0 ? *scaled_ray : *scaled_ray * -1;
      if (auto projection = project_spline_along_ray(spline, domain, height, ray, fit)) {
        return projection;
      }
    }
  }
  return {};
}

/** Bound the error of the fitted inverse chart using its B-spline controls.
 * If its residual has Lipschitz constant below one, the projected surface
 * is injective. A full query enclosure inside the chart also proves existence
 * by applying the contraction to that enclosure. */
std::optional<SplineProjection> bounded_polynomial_projection(
    const RationalBSplineSurface &spline, const std::array<SplineDomain, 2> &domain)
{
  using namespace detail::exact;
  const std::array degrees{spline.u_degree, spline.v_degree};
  const std::array counts{spline.u_count, spline.v_count};
  const std::array knots{&spline.u_knots, &spline.v_knots};
  std::array<double, 2> derivative_widths{INFINITY, INFINITY};
  for (int axis = 0; axis < 2; ++axis) {
    if (degrees[axis] > detail::max_exact_spline_degree ||
        knots[axis]->front() != domain[axis].min || knots[axis]->back() != domain[axis].max)
    {
      return {};
    }
    const auto &knot = *knots[axis];
    for (size_t i = 1; i < counts[axis]; ++i) {
      const double width = std::nextafter(knot[i + degrees[axis]] - knot[i], 0.);
      if (!(width > 0)) return {};
      derivative_widths[axis] = std::min(derivative_widths[axis], width);
    }
  }
  const auto certify = [&](std::optional<SplineProjection> fit) -> std::optional<SplineProjection> {
    if (!fit) return {};
    constexpr double infinity = std::numeric_limits<double>::infinity();
    for (int axis = 0; axis < 2; ++axis) {
      const int degree = degrees[axis];
      const auto &row = fit->rows[axis];
      Expansion denominator;
      if (!accumulate_scaled(denominator, fit->determinant, degree)) return {};
      // The identity chart has Greville abscissae as its control values.
      // Keep the sums for degree times each abscissa exact.
      const auto &knot = *knots[axis];
      std::vector<Expansion> expected(counts[axis], Expansion{0});
      for (int k = 1; k <= degree; ++k) {
        if (!add_exact(expected[0], knot[k])) return {};
      }
      for (size_t i = 1; i < counts[axis]; ++i) {
        expected[i] = expected[i - 1];
        if (!add_exact(expected[i], -knot[i]) || !add_exact(expected[i], knot[i + degree]))
          return {};
      }
      double error = 0;
      for (size_t j = 0; j < counts[1]; ++j) {
        for (size_t i = 0; i < counts[0]; ++i) {
          const Vec3 pole = spline.poles[j * counts[0] + i];
          const std::array along{pole[fit->world_axes[0]], pole[fit->world_axes[1]], pole[fit->height]};
          const size_t index = axis == 0 ? i : j;
          Expansion numerator = row.offset, residual;
          for (int k = 0; k < 3; ++k) {
            if (!accumulate_scaled(numerator, row.direction[k], along[k])) return {};
          }
          if (!accumulate_scaled(residual, numerator, degree) ||
              !accumulate_projection_product(residual, fit->determinant, expected[index], -1))
          {
            return {};
          }
          const auto bounds = projection_ratio_bounds(residual, denominator);
          if (!bounds) return {};
          error = std::max({error, std::abs((*bounds)[0]), std::abs((*bounds)[1])});
        }
      }
      double lipschitz = 0;
      for (int direction = 0; direction < 2; ++direction) {
        // Adjacent residual controls differ by at most 2*error. Each
        // derivative control additionally scales by degree over a knot width.
        const double difference = std::nextafter(2 * degrees[direction] * error, infinity);
        lipschitz = std::nextafter(
            lipschitz + std::nextafter(difference / derivative_widths[direction], infinity),
            infinity);
      }
      if (!(lipschitz < .5)) return {};
      fit->chart_error[axis] = error;
    }
    return fit;
  };
  if (auto axial = certify(affine_spline_projection(spline, domain, {}, {}, nullptr, true))) {
    return axial;
  }
  const auto bend = spline_ray_residual(spline, true);
  if (!bend) return {};
  const auto magnitude = [&](int i) { return std::abs((*bend)[i].back()); };
  const int height = magnitude(0) >= magnitude(1) && magnitude(0) >= magnitude(2) ?
                         0 : magnitude(1) >= magnitude(2) ? 1 : 2;
  int exponent;
  std::frexp(magnitude(height), &exponent);
  const Expansion scale{std::ldexp(1.L, exponent - 1)};
  Vec3 ray;
  for (int axis = 0; axis < 3; ++axis) {
    const auto value = rounded_ratio((*bend)[axis], scale);
    if (!value) return {};
    ray[axis] = *value;
  }
  if (ray[height] < 0) ray = ray * -1;
  return certify(affine_spline_projection(spline, domain, height, ray, nullptr, true));
}

struct SplineBodyRay {
  int height;
  Vec3 direction;
};

/** A degree-one row interval can be reparameterized by moving its knots
 * without moving its poles. Try a strictly monotone coordinate of the row
 * endpoints, then prove an exact affine projection on that chart. The stored
 * surface and its trims continue to use the original parameters. */
std::optional<SplineProjection> piecewise_spline_projection(
    const RationalBSplineSurface &source,
    const std::array<SplineDomain, 2> &domain,
    std::optional<SplineBodyRay> requested_ray = {})
{
  using namespace detail::exact;
  const std::array degrees{source.u_degree, source.v_degree};
  const std::array counts{source.u_count, source.v_count};
  const std::array knots{&source.u_knots, &source.v_knots};
  for (int axis = 0; axis < 2; ++axis) {
    const auto &original = *knots[axis];
    const size_t count = counts[axis], stride = axis == 0 ? 1 : source.u_count;
    if (degrees[axis] != 1 || count < 3 || original.front() != domain[axis].min ||
        original.back() != domain[axis].max)
      continue;
    for (int world_axis = 0; world_axis < 3; ++world_axis) {
      const double a = source.poles.front()[world_axis];
      const double b = source.poles[(count - 1) * stride][world_axis];
      if (a == b) continue;
      const int direction = a < b ? 1 : -1;
      SplineAxisRemap remap{axis, {{a * direction, original[1]}}};
      double max_inverse_speed = 0;
      for (size_t k = 1; k < count; ++k) {
        const auto [from, low] = remap.knots.back();
        const double to = source.poles[k * stride][world_axis] * direction;
        const double high = original[k + 1];
        if (!(from < to && low < high)) break;
        const auto run = product_sum({{to}, {-from}});
        const auto rise = product_sum({{high}, {-low}});
        const auto bounds = run && rise ? projection_ratio_bounds(*rise, *run) : std::nullopt;
        if (!bounds) break;
        max_inverse_speed = std::max(max_inverse_speed, (*bounds)[1]);
        remap.knots.emplace_back(to, high);
      }
      if (remap.knots.size() != count) continue;
      auto projected = source;
      auto &new_knots = axis == 0 ? projected.u_knots : projected.v_knots;
      for (size_t k = 0; k < count; ++k) new_knots[k + 1] = remap.knots[k].first;
      new_knots.front() = new_knots[1];
      new_knots.back() = new_knots[count];
      auto new_domain = domain;
      new_domain[axis] = {new_knots.front(), new_knots.back()};
      auto projection = requested_ray ? project_spline_along_ray(
          projected, new_domain, requested_ray->height, requested_ray->direction) :
          affine_spline_projection(projected, new_domain);
      if (!projection && !requested_ray) {
        if (const auto residual = spline_ray_residual(projected)) {
          projection = spline_projection_along_residual(projected, new_domain, *residual);
        }
      }
      if (!projection) continue;
      const double row_norm = std::nextafter(projection->row_norms[axis] * max_inverse_speed,
                                             INFINITY);
      const double norm = std::nextafter(projection->inverse_norm *
                                             std::max(1.0, max_inverse_speed), INFINITY);
      if (!std::isfinite(row_norm) || !std::isfinite(norm)) continue;
      projection->domain = {{domain[0].min, domain[1].min}, {domain[0].max, domain[1].max}};
      projection->row_norms[axis] = row_norm;
      projection->inverse_norm = norm;
      projection->parameter_remap = std::move(remap);
      return projection;
    }
  }
  return {};
}

std::optional<SplineProjection> spline_projection(const RationalBSplineSurface &spline)
{
  const auto domain = spline_domain(spline);
  if (!domain) {
    return {};
  }
  std::optional<WeightedSplineAffineFit> weighted;
  if (!uniform_spline_weights(spline)) {
    weighted = weighted_spline_affine_fit(spline, *domain);
    if (!weighted) {
      return {};
    }
  }
  const auto *fit = weighted ? &*weighted : nullptr;
  if (auto projection = affine_spline_projection(spline, *domain, std::nullopt, {}, fit)) {
    return projection;
  }
  const auto residual = weighted ? weighted->bend : spline_ray_residual(spline);
  if (residual) {
    if (auto exact = spline_projection_along_residual(spline, *domain, *residual, fit)) {
      return exact;
    }
  }
  if (weighted) return {};
  if (auto piecewise = piecewise_spline_projection(spline, *domain)) return piecewise;
  return bounded_polynomial_projection(spline, *domain);
}

/** Reuse a common preferred ray if one exists. A curved spline with a
 * nonzero affine residual constrains any shared ray to that direction.
 * Affine faces can use another direction if its projection is regular. */
std::optional<SplineBodyRay> common_spline_ray(
    const Model &model, std::map<Id, SplineProjection> &projections)
{
  const SplineProjection &first = projections.begin()->second;
  if (std::all_of(projections.begin(), projections.end(), [&](const auto &entry) {
        return entry.second.ray == first.ray;
      }))
  {
    return SplineBodyRay{first.height, first.ray};
  }

  auto adopt = [&](SplineBodyRay ray) {
    std::map<Id, SplineProjection> changed;
    for (const auto &[id, projection] : projections) {
      if (projection.ray == ray.direction) {
        continue;
      }
      const auto &spline = *surface(model, id)->spline;
      const auto domain = spline_domain(spline);
      if (!domain) {
        return false;
      }
      std::optional<WeightedSplineAffineFit> weighted;
      if (!uniform_spline_weights(spline)) {
        weighted = weighted_spline_affine_fit(spline, *domain);
        if (!weighted) {
          return false;
        }
      }
      auto other = project_spline_along_ray(
          spline, *domain, ray.height, ray.direction, weighted ? &*weighted : nullptr);
      if (!other && !weighted) other = piecewise_spline_projection(spline, *domain, ray);
      if (!other) {
        return false;
      }
      changed.emplace(id, std::move(*other));
    }
    for (auto &[id, projection] : changed) {
      projections.at(id) = std::move(projection);
    }
    return true;
  };
  for (const auto &[id, projection] : projections) {
    const auto &spline = *surface(model, id)->spline;
    if (projection.weighted_ray_locked ||
        (uniform_spline_weights(spline) && spline_ray_residual(spline)))
    {
      const SplineBodyRay ray{projection.height, projection.ray};
      if (adopt(ray)) {
        return ray;
      }
      return {};
    }
  }
  // When no face fixes the direction, try simple directions with exact
  // coefficients. Every projection still needs its own nonsingularity proof.
  constexpr SplineBodyRay candidates[] = {
      {0,{1,0,0}}, {1,{0,1,0}}, {2,{0,0,1}},
      {0,{1,2,4}}, {0,{1,-2,4}}, {0,{1,2,-4}}, {0,{1,-2,-4}}};
  for (const SplineBodyRay ray : candidates) {
    if (adopt(ray)) {
      return ray;
    }
  }
  return {};
}

struct ConeRim {
  Vec3 origin, toward_apex;
};

struct ConeTrim {
  const Curve *carrier;
  ConeRim base;
  std::optional<ConeRim> upper;
  std::optional<SurfaceBounds> bounds;
  bool periodic;
  std::optional<detail::MappedConeTrim> mapped = {};
};

struct Support {
  Surface value;
  Vec3 normal, row_x, row_y, row_z;
  bool cylinder = false, sphere = false;
  bool ill_conditioned = false;
  std::optional<ConeTrim> cone;
  std::optional<SplineProjection> spline;
  std::optional<SurfaceDomain> spline_chart;
  std::optional<SurfaceBounds> spline_bounds;
  std::optional<detail::PlanarProjection> planar_trim_projection;
  std::optional<UVTrimClassifier> uv_trim;
  double uv_correspondence = 0;
  double uv_factor = 0, uv_angle_center = 0;

  Vec3 direction(Vec3 p) const
  {
    return {dot(p, row_x), dot(p, row_y), dot(p, row_z)};
  }
  Vec3 local(Vec3 p) const
  {
    return direction(p - value.origin);
  }
};

std::optional<Surface> as_affine_quadric(const Model &model, const Surface &support)
{
  if (support.kind == SurfaceKind::Cylinder || support.kind == SurfaceKind::Sphere) {
    return support;
  }
  if (support.kind != SurfaceKind::Extrusion) {
    return {};
  }
  const Curve *profile = curve(model, support.curve);
  if (!profile || profile->kind != CurveKind::Conic) {
    return {};
  }
  Surface cylinder = support;
  cylinder.kind = SurfaceKind::Cylinder;
  cylinder.origin = profile->origin;
  cylinder.u = profile->u;
  cylinder.v = profile->v;
  cylinder.w = support.u;
  return cylinder;
}

std::optional<SurfaceBounds> spline_trim_bounds(const Curve &map, const Edge &trim)
{
  if (map.kind == CurveKind::Line) {
    SurfaceBounds bounds;
    for (int axis = 0; axis < 2; ++axis) {
      const auto endpoint = [&](double t) -> std::optional<std::array<double, 2>> {
        const auto value = detail::exact::product_sum({{map.origin[axis]}, {map.u[axis], t}});
        return value ? projection_ratio_bounds(*value, {1}) : std::nullopt;
      };
      const auto start = endpoint(trim.start), end = endpoint(trim.end);
      if (!start || !end) {
        return bound_curve(map, trim.start, trim.end);
      }
      bounds.min[axis] = std::min((*start)[0], (*end)[0]);
      bounds.max[axis] = std::max((*start)[1], (*end)[1]);
    }
    return bounds;
  }

  auto bounds = bound_curve(map, trim.start, trim.end);
  if (bounds && map.kind == CurveKind::BSpline) {
    // The validated positive weights keep the UV curve inside its control
    // hull. Exact knot-line endpoints need no extra outward roundoff here.
    for (int axis = 0; axis < 2; ++axis) {
      const auto [lo, hi] = std::minmax_element(
          map.spline->poles.begin(), map.spline->poles.end(), [axis](Vec3 a, Vec3 b) {
            return a[axis] < b[axis];
          });
      bounds->min[axis] = std::max(bounds->min[axis], (*lo)[axis]);
      bounds->max[axis] = std::min(bounds->max[axis], (*hi)[axis]);
    }
  }
  return bounds;
}

Support support_for(const Model &model,
                    const Face &face,
                    bool *source_validated = nullptr,
                    const SplineProjection *projection = nullptr,
                    bool interval_spline = false)
{
  const Surface *source = surface(model, face.surface);
  if (!source)
    throw std::runtime_error("Native classification face references a missing surface");
  Support result;
  bool spline_chart_proved = true;
  result.value = *source;
  Surface &s = result.value;
  if (s.kind == SurfaceKind::Extrusion) {
    const auto quadric = as_affine_quadric(model, s);
    if (!quadric) {
      throw std::runtime_error("Native classification only supports conic extrusion surfaces");
    }
    s = *quadric;
  }
  if (!finite(s.origin) || !finite(s.u) || !finite(s.v) || !finite(s.w))
    throw std::runtime_error("Native classification surface has nonfinite coefficients");
  if (s.kind == SurfaceKind::Cone) {
    // The radial interval is valid only for a checked native cone face.
    std::string message;
    if (&face != blender::solid::face(model, face.id)) {
      Model copy = model;
      copy.faces = {face};
      copy.faces.front().group = 0;
      if (!validate_source(copy, &message)) {
        throw std::runtime_error(message);
      }
    }
    else if (!source_validated || !*source_validated) {
      if (!validate_source(model, &message)) {
        throw std::runtime_error(message);
      }
      if (source_validated) {
        *source_validated = true;
      }
    }
    const Curve &carrier = *curve(model, s.curve);
    const auto frame = detail::ConeFrame::from(carrier, s.origin);
    if (!frame) {
      result.ill_conditioned = true;
      return result;
    }
    result.row_x = frame->x;
    result.row_y = frame->y;
    result.row_z = frame->z;
    if (face.outer.front().parameter_curve) {
      const IdIndex<Edge> edges(model.edges);
      if (const auto chart = conical_trim_domain(face, edges)) {
        auto trim = detail::prepare_mapped_cone_trim(face, edges, *frame, *chart, &message);
        if (!trim) {
          throw std::runtime_error(message);
        }
        result.cone = ConeTrim{&carrier, {}, {}, bound_surface(model, s.id, *chart), false,
                               std::move(trim)};
        return result;
      }
    }
    const Edge &base = *edge(model, face.outer.front().edge);
    const auto border = detail::cone_band_border(face, [&](Id id) {
      return detail::cone_rim_kind(curve(model, edge(model, id)->curve)->kind);
    });
    const auto linear = [&](const Coedge *use) {
      return !use || curve(model, edge(model, use->edge)->curve)->kind == CurveKind::Line;
    };
    if (border ? !linear(border->left) || !linear(border->right) :
                 !linear(&face.outer[1]) || !linear(&face.outer[2]))
    {
      throw std::runtime_error("Native cone trim classification requires straight generators");
    }
    const double span = std::abs(s.end - s.start);
    const bool periodic = base.vertices[0] == base.vertices[1] &&
                          std::abs(span - period) <= roundoff * period;
    if (!(span <= period || periodic)) {
      throw std::runtime_error("Native cone trim classification requires a single angular sweep");
    }
    const auto rim = [&](Id id) -> std::optional<ConeRim> {
      const auto [origin, normal] = detail::cone_rim_plane(*curve(model, id));
      const double size = length(normal);
      const double offset = dot(normal, s.origin - origin);
      if (!(size > 0) || !std::isfinite(size) || offset == 0 || !std::isfinite(offset)) {
        return {};
      }
      return ConeRim{origin, normal * (std::copysign(1., offset) / size)};
    };
    const auto lower = rim(base.curve);
    const auto upper = border ? rim(edge(model, border->top.edge)->curve) : std::nullopt;
    if (!lower || (border && !upper)) {
      result.ill_conditioned = true;
      return result;
    }
    // Enclose the whole generator interval, including the source validator's
    // radial roundoff margin at the carrier. Rays missing this cover cannot
    // contribute a crossing of the trimmed cone.
    const SurfaceDomain chart{{std::min(s.start, s.end),
                               -4096 * std::numeric_limits<double>::epsilon()},
                              {std::max(s.start, s.end), 1}};
    result.cone = ConeTrim{&carrier, *lower, upper, bound_surface(model, s.id, chart), periodic};
    return result;
  }
  if (s.kind == SurfaceKind::Plane) {
    result.normal = cross(s.u, s.v);
    const double size = length(result.normal);
    if (!(size > 0) || !std::isfinite(size))
      throw std::runtime_error("Native classification found a degenerate plane");
    result.normal = result.normal / size;
    result.ill_conditioned = size <= roundoff * length(s.u) * length(s.v);
  }
  else if (s.kind == SurfaceKind::Cylinder || s.kind == SurfaceKind::Sphere) {
    result.cylinder = s.kind == SurfaceKind::Cylinder;
    result.sphere = s.kind == SurfaceKind::Sphere;
    const Vec3 vw = cross(s.v, s.w), wu = cross(s.w, s.u), uv = cross(s.u, s.v);
    const double determinant = dot(s.u, vw);
    if (determinant == 0 || !std::isfinite(determinant))
      throw std::runtime_error("Native classification found a degenerate quadric frame");
    result.row_x = vw / determinant;
    result.row_y = wu / determinant;
    result.row_z = uv / determinant;
    result.ill_conditioned = std::abs(determinant) <=
                             roundoff * length(s.u) * length(s.v) * length(s.w);
    if (!finite(result.row_x) || !finite(result.row_y) || !finite(result.row_z))
      throw std::runtime_error("Native classification cannot invert the quadric frame");
  }
  else if (s.kind == SurfaceKind::BSpline) {
    if (interval_spline && s.spline) {
      const auto domain = spline_domain(*s.spline);
      if (!domain)
        throw std::runtime_error("Native spline classification needs a valid knot domain");
      result.spline_chart = SurfaceDomain{{(*domain)[0].min, (*domain)[1].min},
                                          {(*domain)[0].max, (*domain)[1].max}};
      size_t work = 8192;
      spline_chart_proved = projection ||
                            prove_regular_spline_projection(*s.spline, *result.spline_chart, work);
      result.spline_bounds = bound_surface(*s.spline, *result.spline_chart);
      if (!result.spline_bounds)
        throw std::runtime_error("Native spline classification needs a bounded chart");
    }
    else if (projection) {
      result.spline = *projection;
    }
    else if (s.spline) {
      result.spline = spline_projection(*s.spline);
    }
    if (!result.spline && !result.spline_chart)
      throw std::runtime_error(
          "Native spline classification requires a proved regular UV projection");
  }
  else {
    throw std::runtime_error("Native point classification does not support this surface family");
  }
  const bool spline_support = s.kind == SurfaceKind::BSpline;
  bool general_trims = result.sphere || spline_support;
  auto check_loop = [&](const std::vector<Coedge> &loop) {
    if (loop.empty())
      throw std::runtime_error("Native classification found an empty face loop");
    Id first = 0, previous = 0;
    for (Coedge use : loop) {
      const Edge *e = edge(model, use.edge);
      const Curve *c = e ? curve(model, e->curve) : nullptr;
      if (!e || !c || !vertex(model, e->vertices[0]) || !vertex(model, e->vertices[1]))
        throw std::runtime_error("Native classification found an invalid trim reference");
      if (c->kind != CurveKind::Line && c->kind != CurveKind::Conic) general_trims = true;
      else if (!finite(c->origin) || !finite(c->u) || !finite(c->v) ||
               !std::isfinite(e->start) || !std::isfinite(e->end) || e->start == e->end ||
               !(length(c->u) > 0) ||
               (c->kind == CurveKind::Conic && !(length(cross(c->u,c->v)) > 0)))
        throw std::runtime_error("Native classification found a degenerate trim curve");
      const Id start = e->vertices[use.reversed ? 1 : 0];
      const Id end = e->vertices[use.reversed ? 0 : 1];
      if (previous && start != previous)
        throw std::runtime_error("Native classification found an unconnected face loop");
      if (!first)
        first = start;
      previous = end;
    }
    if (previous != first)
      throw std::runtime_error("Native classification found an open face loop");
  };
  check_loop(face.outer);
  for (const auto &hole : face.holes)
    check_loop(hole);
  if (general_trims) {
    if (source->kind != SurfaceKind::Plane && source->kind != SurfaceKind::Cylinder &&
        source->kind != SurfaceKind::Sphere && !spline_support)
      throw std::runtime_error("Native general trim classification requires a supported regular chart");
    std::string message;
    if ((!source_validated || !*source_validated) && !validate_source(model,&message))
      throw std::runtime_error(message);
    if (source_validated) *source_validated = true;
    if (source->kind == SurfaceKind::Plane) {
      const Vec3 n = cross(s.u,s.v);
      const double denominator = dot(n,n);
      result.row_x = cross(s.v,n)/denominator;
      result.row_y = cross(n,s.u)/denominator;
      if (!finite(result.row_x) || !finite(result.row_y))
        throw std::runtime_error("Native general trim chart cannot be inverted");
    }
    size_t arc_count = face.outer.size();
    if (arc_count > 131072 || face.holes.size() > 4095)
      throw std::runtime_error("Native general trim chart exceeds its boundary budget");
    for (const auto &hole : face.holes) {
      if (hole.size() > 131072-arc_count)
        throw std::runtime_error("Native general trim chart exceeds its arc budget");
      arc_count += hole.size();
    }
    std::vector<UVArc> arcs;
    std::vector<std::vector<UVArcUse>> loops;
    std::map<Id,UVVertex> vertices;
    std::optional<detail::SplineChartBoundary> spline_boundary;
    if (spline_support) {
      spline_boundary.emplace(model, *s.spline, vertices);
    }
    double world_scale = std::max(1.,length(s.origin)), uv_scale = 1;
    double angle_min = std::numeric_limits<double>::infinity();
    double angle_max = -std::numeric_limits<double>::infinity();
    double latitude_min = std::numeric_limits<double>::infinity();
    double latitude_max = -std::numeric_limits<double>::infinity();
    SurfaceDomain trim_chart{{INFINITY, INFINITY}, {-INFINITY, -INFINITY}};
    bool have_trim_bounds = result.spline_chart.has_value();
    auto project = [&](const std::vector<Coedge> &boundary) {
      loops.emplace_back();
      for (const Coedge &use : boundary) {
        const Edge &e = *edge(model,use.edge);
        const Curve &c = *curve(model,e.curve);
        double scale = std::max({world_scale,length(c.origin),length(c.u),length(c.v)});
        if (c.kind == CurveKind::Cubic) scale = std::max(scale,length(c.w));
        if (c.kind == CurveKind::BSpline)
          for (Vec3 pole : c.spline->poles) scale = std::max(scale,length(pole));
        world_scale = std::max(world_scale,scale);
        if ((result.cylinder || result.sphere || spline_support) && !use.parameter_curve)
          throw std::runtime_error(
              "General curved trim classification needs explicit UV curves on every border");
        const double correspondence = use.parameter_curve ? use.parameter_tolerance : 256*
            std::numeric_limits<double>::epsilon()*scale;
        const auto uv = use.parameter_curve ? std::optional<Curve>(*use.parameter_curve) :
            planar_parameter_curve(c,e,s,correspondence,&message);
        if (!uv) throw std::runtime_error(message);
        result.uv_correspondence = std::max(result.uv_correspondence,correspondence);
        if (have_trim_bounds) {
          if (const auto box = spline_trim_bounds(*uv, e)) {
            for (int axis = 0; axis < 2; ++axis) {
              trim_chart.min[axis] = std::min(trim_chart.min[axis], box->min[axis]);
              trim_chart.max[axis] = std::max(trim_chart.max[axis], box->max[axis]);
            }
          }
          else {
            have_trim_bounds = false;
          }
        }
        if (result.cylinder || result.sphere) {
          const auto bound = bound_curve(*uv,e.start,e.end);
          if (!bound) throw std::runtime_error("Curved trim chart could not be bounded");
          angle_min = std::min(angle_min,bound->min.x);
          angle_max = std::max(angle_max,bound->max.x);
          latitude_min = std::min(latitude_min,bound->min.y);
          latitude_max = std::max(latitude_max,bound->max.y);
        }
        const Vec3 first = evaluate(*uv,e.start), last = evaluate(*uv,e.end);
        uv_scale = std::max({uv_scale,std::abs(first.x),std::abs(first.y),std::abs(last.x),std::abs(last.y)});
        const auto add_vertex = [&](Id id, SurfaceUV uv) {
          if (spline_boundary) {
            return spline_boundary->add(id, uv);
          }
          vertices.emplace(id, UVVertex{id, uv});
          return id;
        };
        const Id start = add_vertex(e.vertices[0], {first.x, first.y});
        const Id end = add_vertex(e.vertices[1], {last.x, last.y});
        const Id id = Id(arcs.size()+1);
        arcs.push_back({id, *uv, e.start, e.end, start, end});
        loops.back().push_back({id,use.reversed});
      }
    };
    project(face.outer);
    for (const auto &hole : face.holes) project(hole);
    if (spline_boundary) {
      for (auto &loop : loops) {
        spline_boundary->close(arcs, loop);
      }
    }
    std::vector<UVVertex> chart_vertices;
    for (const auto &[id,v] : vertices) { (void)id; chart_vertices.push_back(v); }
    if (result.spline) {
      result.uv_factor = result.spline->inverse_norm;
    }
    else {
      result.uv_factor = std::hypot(length(result.row_x), length(result.row_y));
    }
    if (result.cylinder || result.sphere) {
      const double span = angle_max-angle_min;
      if (!std::isfinite(span) || span <= 0 || span >= period-1e-10 ||
          std::max(std::abs(angle_min),std::abs(angle_max)) > 1000000)
        throw std::runtime_error("General curved trims need a bounded chart excluding a full periodic wrap");
      result.uv_angle_center = angle_min+span/2;
      const double angular = std::max(std::numbers::pi/2,span/(2*std::sin(span/2)));
      double latitude_factor = 1;
      if (result.sphere) {
        if (latitude_min <= -std::numbers::pi/2+1e-10 ||
            latitude_max >= std::numbers::pi/2-1e-10)
          throw std::runtime_error("Sphere trim classification needs a regular chart excluding poles");
        latitude_factor = std::cos(std::max(std::abs(latitude_min),std::abs(latitude_max)));
      }
      result.uv_factor = std::hypot(result.uv_factor,length(result.row_z))*angular/latitude_factor;
    }
    if (!std::isfinite(result.uv_factor))
      throw std::runtime_error("Native trim chart exceeds numerical range");
    const double tolerance = (2*result.uv_correspondence+roundoff*world_scale)*result.uv_factor+
                             roundoff*uv_scale;
    result.uv_trim = prepare_uv_trim_classifier(chart_vertices,arcs,loops,tolerance,&message);
    if (!result.uv_trim && source->kind == SurfaceKind::Plane &&
        message == "UV graph has unresolved coincident outgoing tangents")
    {
      const auto projection = detail::planar_projection(s);
      if (projection) {
        size_t index = 0, used = 0;
        auto project_exact_trims = [&](const std::vector<Coedge> &boundary) {
          for (const Coedge &use : boundary) {
            const Curve &c = *curve(model, edge(model, use.edge)->curve);
            if (!detail::project_planar_arc(c, s, *projection, arcs[index++].curve,
                                            used, 1048576))
            {
              return false;
            }
          }
          return true;
        };
        if (project_exact_trims(face.outer) &&
            std::all_of(face.holes.begin(), face.holes.end(), project_exact_trims))
        {
          for (UVVertex &v : chart_vertices) {
            const Vec3 point = projection->project(vertex(model, v.id)->position);
            v.position = {point.x, point.y};
          }
          result.uv_trim = prepare_uv_trim_classifier(
              chart_vertices, arcs, loops, 2 * (result.uv_correspondence + roundoff * world_scale),
              &message);
          if (result.uv_trim) {
            result.planar_trim_projection = projection;
            result.uv_factor = 1;
          }
        }
      }
    }
    if (!result.uv_trim) throw std::runtime_error(message);
    bool narrowed_chart = false;
    if (have_trim_bounds) {
      // The validated trim loops enclose the face in this UV box. Keep rays
      // and near-boundary queries on the occupied part of the spline chart.
      // A regularity proof on the full chart also holds on this subset.
      for (int axis = 0; axis < 2; ++axis) {
        trim_chart.min[axis] = std::max(result.spline_chart->min[axis], trim_chart.min[axis]);
        trim_chart.max[axis] = std::min(result.spline_chart->max[axis], trim_chart.max[axis]);
      }
      if (trim_chart.min[0] < trim_chart.max[0] && trim_chart.min[1] < trim_chart.max[1] &&
          (trim_chart.min != result.spline_chart->min || trim_chart.max != result.spline_chart->max))
      {
        if (auto bounds = bound_surface(*s.spline, trim_chart)) {
          result.spline_bounds = *bounds;
          result.spline_chart = trim_chart;
          narrowed_chart = true;
        }
      }
    }
    if (!spline_chart_proved) {
      size_t work = 8192;
      spline_chart_proved =
          (spline_boundary && spline_boundary->has_pole() &&
           detail::prove_collapsed_spline_projection(*s.spline, *result.spline_chart, work)) ||
          (narrowed_chart && prove_regular_spline_projection(*s.spline, *result.spline_chart, work));
    }
  }
  if (!spline_chart_proved) {
    throw std::runtime_error("Native spline classification requires a proved regular UV projection");
  }
  return result;
}

/** The requested tolerance creates an uncertainty band, not a geometric merge rule.
 * Roundoff scales with the actual input arithmetic; there is no unit-size floor. */
double arithmetic_error(Vec3 point, Vec3 origin, double local_scale)
{
  return roundoff * (length(point) + length(origin) + local_scale);
}

State edge_contact(const Curve &c, const Edge &e, Vec3 point, ClassificationTolerance tolerance)
{
  const double low = std::min(e.start, e.end), high = std::max(e.start, e.end);
  double parameter;
  if (c.kind == CurveKind::Line) {
    const Vec3 delta = point - c.origin;
    parameter = dot(delta, c.u) / dot(c.u, c.u);
    parameter = std::clamp(parameter, low, high);
  }
  else {
    // Dual vectors avoid cancellation in a nearly dependent ellipse Gram determinant.
    const Vec3 n = cross(c.u, c.v);
    const double denominator = dot(n, n);
    const Vec3 delta = point - c.origin;
    const double x = dot(delta, cross(c.v, n)) / denominator;
    const double y = dot(delta, cross(n, c.u)) / denominator;
    parameter = std::atan2(y, x);
    parameter += period * std::ceil((low - parameter) / period);
    if (parameter > high) {
      const double a = length(point - evaluate(c, low));
      const double b = length(point - evaluate(c, high));
      parameter = a < b ? low : high;
    }
  }
  const double residual = length(point - evaluate(c, parameter));
  const double numerical = arithmetic_error(point, c.origin, length(c.u) + length(c.v));
  if (residual == 0)
    return State::Boundary;
  // Nonzero residuals, however small, cannot certify an exact contact. This is particularly
  // important for thin trims and close parallel faces whose separation is below tolerance.
  if (residual <= std::max(tolerance.distance, numerical))
    return State::Uncertain;
  return State::Outside;
}

State trim_contact(const Model &model,
                   const Face &face,
                   Vec3 point,
                   ClassificationTolerance tolerance)
{
  State result = State::Outside;
  auto check = [&](const std::vector<Coedge> &loop) {
    for (Coedge use : loop) {
      const Edge &e = *edge(model, use.edge);
      const State contact = edge_contact(*curve(model, e.curve), e, point, tolerance);
      if (contact == State::Boundary)
        result = State::Boundary;
      else if (contact == State::Uncertain && result != State::Boundary)
        result = contact;
    }
  };
  check(face.outer);
  for (const auto &hole : face.holes)
    check(hole);
  return result;
}

bool endpoint(const Edge &e, double t)
{
  const double eps =
      roundoff *
      std::max({std::abs(t), std::abs(e.start), std::abs(e.end), std::abs(e.end - e.start)});
  return std::abs(t - e.start) <= eps || std::abs(t - e.end) <= eps;
}

/** An axial ray stays in the query's radial half-space. A complete Line on the
 * opposite side cannot obstruct either ray, even if its supporting generator
 * belongs to the same meridian plane. Use original affine-frame coefficients:
 * the common inverse-frame determinant is squared in this dot product, so its
 * sign and conditioning cannot change the half-space decision. */
bool opposite_cylinder_line(const Surface &s, const Curve &line, const Edge &e, Vec3 query)
{
  if (line.kind != CurveKind::Line) return false;
  Surface x; x.origin = s.origin; x.u = s.v; x.v = s.w;
  Surface y; y.origin = s.origin; y.u = s.w; y.v = s.u;
  Curve point; point.origin = query;
  const auto qx = detail::exact::line_plane_value(x,point,0);
  const auto qy = detail::exact::line_plane_value(y,point,0);
  if (!qx || !qy) return false;
  for (double t : {e.start,e.end}) {
    const auto ex = detail::exact::line_plane_value(x,line,t);
    const auto ey = detail::exact::line_plane_value(y,line,t);
    if (!ex || !ey) return false;
    detail::exact::Expansion dot{0};
    for (long double term : *qx)
      if (!detail::exact::accumulate_scaled(dot,*ex,term)) return false;
    for (long double term : *qy)
      if (!detail::exact::accumulate_scaled(dot,*ey,term)) return false;
    if (!(dot.back() < 0)) return false;
  }
  // A linear functional strictly negative at both native trim endpoints is
  // strictly negative throughout that finite Line. No proximity weld is used.
  return true;
}

State cone_trim_inside(const Model &model,
                      const Face &face,
                      const Support &support,
                      Vec3 point,
                      ClassificationTolerance tolerance)
{
  const ConeTrim &trim = *support.cone;
  const Vec3 apex = support.value.origin;
  if (trim.mapped) {
    const auto &mapped = *trim.mapped;
    const Vec3 q = support.local(point);
    const double distance = std::max(tolerance.distance,
        arithmetic_error(point, apex, length(point - apex))) + mapped.correspondence;
    const double v = 1 - q.z;
    const double axial_error = distance * length(support.row_z) + roundoff * (1 + std::abs(q.z));
    if (v + axial_error < mapped.domain.min[1] || v - axial_error > mapped.domain.max[1]) {
      return State::Outside;
    }
    const double radial = std::hypot(q.x, q.y);
    const double radial_error = distance * std::hypot(length(support.row_x), length(support.row_y));
    if (!(radial > radial_error)) {
      return State::Uncertain;
    }
    const double center = std::midpoint(mapped.domain.min[0], mapped.domain.max[0]);
    const double angle = std::atan2(q.y, q.x);
    const double u = angle + period * std::round((center - angle) / period);
    const double angle_error = std::asin(radial_error / radial) + roundoff * (1 + std::abs(u));
    for (double offset : {-period, period}) {
      const double other = u + offset;
      if (other + angle_error >= mapped.domain.min[0] &&
          other - angle_error <= mapped.domain.max[0])
      {
        return State::Uncertain;
      }
    }
    if (u + angle_error < mapped.domain.min[0] || u - angle_error > mapped.domain.max[0]) {
      return State::Outside;
    }
    const auto location = mapped.region.classify({u, v}, std::hypot(angle_error, axial_error));
    if (location.status == UVArrangementStatus::Success) {
      return location.inside ? State::Inside : State::Outside;
    }
    if (location.status == UVArrangementStatus::Uncertain || location.status == UVArrangementStatus::Limit) {
      return State::Uncertain;
    }
    throw std::runtime_error(location.message);
  }
  if (point == apex) {
    return trim.upper ? State::Outside : State::Boundary;
  }
  const auto rim_side = [&](const ConeRim &rim) {
    return dot(point - rim.origin, rim.toward_apex);
  };
  const auto rim_error = [&](const ConeRim &rim) {
    return std::max(tolerance.distance,
                    arithmetic_error(point, rim.origin, length(point - rim.origin)));
  };
  const double lower = rim_side(trim.base), lower_error = rim_error(trim.base);
  const double upper = trim.upper ? rim_side(*trim.upper) : 0;
  const double upper_error = trim.upper ? rim_error(*trim.upper) : 0;
  if (lower < -lower_error || (trim.upper && upper > upper_error)) {
    return State::Outside;
  }
  const Vec3 q = support.local(point);
  const double distance = std::max(tolerance.distance,
      arithmetic_error(point, apex, length(point - apex)));
  const double axial_error = distance * length(support.row_z);
  if (q.z < -axial_error) {
    return State::Outside;
  }
  const double radial = std::hypot(q.x, q.y);
  const double radial_error = distance * std::hypot(length(support.row_x), length(support.row_y));
  if (!(q.z > axial_error && radial > radial_error)) {
    return State::Uncertain;
  }

  const double span = std::abs(support.value.end - support.value.start);
  const double center = std::midpoint(support.value.start, support.value.end);
  const double angle = std::abs(std::remainder(std::atan2(q.y, q.x) - center, period));
  const double angle_error = std::asin(radial_error / radial) +
                             roundoff * (1 + std::abs(center));
  if (!trim.periodic && angle > span / 2 + angle_error) {
    return State::Outside;
  }
  if (lower > lower_error && (!trim.upper || upper < -upper_error) &&
      angle < span / 2 - angle_error)
  {
    return State::Inside;
  }

  // The radial/plane tests give a reliable open-region answer. Report an
  // actual boundary only for a known vertex or an original edge point.
  for (const Coedge &use : face.outer) {
    const Edge &e = *edge(model, use.edge);
    if (point == vertex(model, e.vertices[0])->position ||
        point == vertex(model, e.vertices[1])->position)
    {
      return State::Boundary;
    }
    const Curve &c = *curve(model, e.curve);
    if (c.kind == CurveKind::RationalQuadratic) {
      const double t = detail::rational_quadratic_parameter(c, point);
      if (t >= std::min(e.start, e.end) && t <= std::max(e.start, e.end) &&
          evaluate(c, t) == point)
      {
        return State::Boundary;
      }
    }
    else if (edge_contact(c, e, point, {0, 0}) == State::Boundary) {
      return State::Boundary;
    }
  }
  return State::Uncertain;
}

State trim_inside(const Model &model,
                  const Face &face,
                  const Support &support,
                  Vec3 point,
                  ClassificationTolerance tolerance,
                  int *r_outer_winding = nullptr)
{
  if (support.cone) {
    return cone_trim_inside(model, face, support, point, tolerance);
  }
  if (support.uv_trim) {
    double u, v, band;
    if (support.spline) {
      const double infinity = std::numeric_limits<double>::infinity();
      const double radius = std::nextafter(tolerance.distance + support.uv_correspondence,
                                           infinity);
      const auto box = support.spline->coordinates(point, 0);
      if (!box) return State::Uncertain;
      u = std::midpoint(box->min[0], box->max[0]);
      v = std::midpoint(box->min[1], box->max[1]);
      const double du = std::max(u - box->min[0], box->max[0] - u);
      const double dv = std::max(v - box->min[1], box->max[1] - v);
      // The inverse projection norm bounds a world-space ball in UV.
      const double projection_error = std::nextafter(std::hypot(du, dv), infinity);
      const double scaled_radius = std::nextafter(radius * support.uv_factor, infinity);
      band = std::nextafter(projection_error + scaled_radius, infinity);
      if (!std::isfinite(band)) return State::Uncertain;
    }
    else {
      const Vec3 local = support.planar_trim_projection ?
                             support.planar_trim_projection->project(point) : support.local(point);
      u = local.x;
      v = local.y;
      if (support.cylinder || support.sphere) {
        const double radial = std::hypot(local.x,local.y);
        if (support.sphere && radial <= roundoff*length(local)) return State::Uncertain;
        u = std::atan2(local.y,local.x);
        u += period*std::round((support.uv_angle_center-u)/period);
        v = support.sphere ? std::atan2(local.z,radial) : local.z;
      }
      const double distance = std::max(tolerance.distance,
          arithmetic_error(point,support.value.origin,length(point-support.value.origin)));
      band = (distance + support.uv_correspondence) * support.uv_factor;
    }
    band += roundoff*std::max(std::abs(u),std::abs(v));
    const auto location = support.uv_trim->classify({u,v},band);
    if (location.status == UVArrangementStatus::Success) {
      if (r_outer_winding) *r_outer_winding = location.outer_winding;
      return location.inside ? State::Inside : State::Outside;
    }
    if (location.status == UVArrangementStatus::Uncertain || location.status == UVArrangementStatus::Limit)
      return State::Uncertain;
    throw std::runtime_error(location.message);
  }
  const State contact = trim_contact(model, face, point, tolerance);
  if (contact != State::Outside)
    return contact;
  const Vec3 local = support.cylinder ? support.local(point) : Vec3{};
  // Planar faces use several in-plane directions. On a cylinder use both axial directions;
  // intersect the original native trims with the meridian plane and discard its other side.
  for (int attempt = 0; attempt < (support.cylinder ? 2 : 6); ++attempt) {
    Surface ray;
    ray.kind = SurfaceKind::Plane;
    ray.origin = point;
    Vec3 ray_direction;
    if (support.cylinder) {
      ray.origin = support.value.origin;
      ray.u = support.value.u * local.x + support.value.v * local.y;
      ray.v = support.value.w;
      ray_direction = support.value.w * (attempt == 0 ? 1 : -1);
    }
    else {
      const double rotation = .173 + attempt * .731;
      const Vec3 u = support.value.u / length(support.value.u);
      const Vec3 v = cross(support.normal, u);
      ray_direction = u * std::cos(rotation) + v * std::sin(rotation);
      ray.u = ray_direction;
      ray.v = support.normal;
    }
    const Vec3 ray_normal = cross(ray.u, ray.v);
    size_t crossings = 0;
    bool retry = false;
    auto count = [&](const std::vector<Coedge> &loop) {
      for (Coedge use : loop) {
        if (retry)
          return;
        const Edge &e = *edge(model, use.edge);
        const Curve &c = *curve(model, e.curve);
        std::string error;
        const auto hits = intersect_edge_plane(model, e, ray, {0, 0}, &error);
        if (!hits)
          throw std::runtime_error(error);
        if (hits->state == EdgePlaneState::Coincident || hits->state == EdgePlaneState::Uncertain)
        {
          if (support.cylinder && opposite_cylinder_line(support.value,c,e,point))
            continue;
          retry = true;
          return;
        }
        for (double parameter : hits->parameters) {
          const Vec3 p = evaluate(c, parameter);
          double ahead;
          if (support.cylinder) {
            const Vec3 q = support.local(p);
            if (q.x * local.x + q.y * local.y <= 0)
              continue;
            ahead = (q.z - local.z) * (attempt == 0 ? 1 : -1);
          }
          else
            ahead = dot(p - point, ray_direction);
          if (ahead <= 0)
            continue;
          if (endpoint(e, parameter)) {
            retry = true;
            return;
          }
          const Vec3 derivative = tangent(c, parameter);
          const double crossing = dot(derivative, ray_normal);
          if (hits->tangent)
            continue;
          if (std::abs(crossing) <= roundoff * length(derivative) * length(ray_normal)) {
            retry = true;
            return;
          }
          ++crossings;
        }
      }
    };
    count(face.outer);
    for (const auto &hole : face.holes)
      count(hole);
    if (!retry)
      return crossings % 2 ? State::Inside : State::Outside;
  }
  return State::Uncertain;
}

struct SupportContact {
  bool exact;
  bool near;
};

enum class SplineSide { Miss, Below, Above, Uncertain };

SplineSide spline_side(const Support &support, Vec3 point, double radius, bool *has_preimage = nullptr)
{
  const SplineProjection &projection = *support.spline;
  const auto projected = projection.coordinates(point, radius);
  if (!projected) return SplineSide::Uncertain;
  if (has_preimage) *has_preimage = true;
  const double infinity = std::numeric_limits<double>::infinity();
  SurfaceDomain box;
  for (int i = 0; i < 2; ++i) {
    const double low = projected->min[i], high = projected->max[i];
    if (high < projection.domain.min[i] || low > projection.domain.max[i])
      return SplineSide::Miss;
    if (has_preimage && projection.chart_error != SurfaceUV{} &&
        (low < projection.domain.min[i] || high > projection.domain.max[i]))
    {
      // The overlap still bounds any possible hit, but a boundary ray may
      // lack a preimage in the finite domain.
      *has_preimage = false;
    }
    box.min[i] = std::max(low, projection.domain.min[i]);
    box.max[i] = std::min(high, projection.domain.max[i]);
    if (box.min[i] == box.max[i]) {
      // The interval evaluator requires a nonempty chart. Include the adjacent
      // representable parameter on the active side of this endpoint.
      box.min[i] = std::max(projection.domain.min[i], std::nextafter(box.min[i], -infinity));
      box.max[i] = std::min(projection.domain.max[i], std::nextafter(box.max[i], infinity));
    }
  }
  const auto bounds = bound_surface(*support.value.spline, box);
  if (!bounds)
    return SplineSide::Uncertain;
  const int axis = projection.height;
  const double low = std::nextafter(point[axis] - radius, -infinity);
  const double high = std::nextafter(point[axis] + radius, infinity);
  if (high < bounds->min[axis])
    return SplineSide::Below;
  if (low > bounds->max[axis])
    return SplineSide::Above;
  return SplineSide::Uncertain;
}

SupportContact support_contact(const Support &support,
                               Vec3 point,
                               ClassificationTolerance tolerance)
{
  if (support.spline)
    return {false, spline_side(support, point, tolerance.distance) == SplineSide::Uncertain};

  if (support.cone) {
    const Vec3 q = support.local(point);
    const double residual = std::abs(q.x * q.x + q.y * q.y - q.z * q.z);
    const Vec3 gradient = support.row_x * q.x + support.row_y * q.y - support.row_z * q.z;
    const double distance = std::max(tolerance.distance,
        arithmetic_error(point, support.value.origin, length(point - support.value.origin)));
    const double curvature = dot(support.row_x, support.row_x) +
                             dot(support.row_y, support.row_y) +
                             dot(support.row_z, support.row_z);
    const double uncertainty = (2 * length(gradient) + curvature * distance) * distance +
                               roundoff * dot(q, q);
    if (!(residual <= uncertainty)) {
      return {false, false};
    }
    const auto sign = point_cone_support_sign(*support.cone->carrier, support.value.origin, point);
    return {sign == 0, true};
  }

  double residual, uncertainty;
  if (support.cylinder || support.sphere) {
    const Vec3 q = support.local(point);
    residual = std::abs(q.x * q.x + q.y * q.y + (support.sphere ? q.z*q.z : 0) - 1);
    const double gradient = 2 * length(support.row_x * q.x + support.row_y * q.y +
                                       (support.sphere ? support.row_z*q.z : Vec3{}));
    uncertainty = gradient *
                  std::max(tolerance.distance,
                           arithmetic_error(point,
                                            support.value.origin,
                                            length(support.value.u) + length(support.value.v) +
                                            (support.sphere ? length(support.value.w) : 0)));
    if (support.sphere) {
      const double radius = std::max({tolerance.distance,
          arithmetic_error(point,support.value.origin,length(point-support.value.origin)),
          arithmetic_error(point,support.value.origin,length(support.value.u)+
                           length(support.value.v)+length(support.value.w))});
      uncertainty = gradient*radius+
                    (dot(support.row_x,support.row_x)+dot(support.row_y,support.row_y)+
                     dot(support.row_z,support.row_z))*radius*radius;
    }
  }
  else {
    residual = std::abs(dot(point - support.value.origin, support.normal));
    uncertainty = std::max(
        tolerance.distance,
        arithmetic_error(point, support.value.origin, length(point - support.value.origin)));
  }
  return {residual == 0, residual <= uncertainty};
}

struct RayHits {
  std::vector<double> parameters;
  bool uncertain = false;
};

RayHits ray_hits(const Support &support,
                 Vec3 point,
                 Vec3 direction,
                 ClassificationTolerance tolerance)
{
  RayHits result;
  if (support.cone) {
    const Curve ray{0, CurveKind::Line, point, direction};
    const Edge forward{0, 0, {}, 0, std::numeric_limits<double>::max()};
    auto hits = intersect_line_cone(
        ray, forward, *support.cone->carrier, support.value.origin);
    if (!hits || hits->state == EdgePlaneState::Uncertain ||
        hits->state == EdgePlaneState::Coincident || hits->tangent)
    {
      // A repeated root can be the apex, where the trim and ray are both
      // singular. Another ray can establish parity without using that contact.
      return {{}, true};
    }
    std::erase(hits->parameters, 0.);
    return {std::move(hits->parameters), false};
  }
  if (!support.cylinder && !support.sphere) {
    const double denominator = dot(direction, support.normal);
    const double numerator = dot(support.value.origin - point, support.normal);
    if (denominator == 0 || std::abs(denominator) <= tolerance.angle * length(direction)) {
      // A tilted spline ray can be exactly parallel to an oblique plane even
      // if the normalized floating point normal suggests a tiny crossing.
      Surface direction_plane = support.value;
      direction_plane.origin = {};
      Curve ray;
      ray.u = direction;
      const auto transverse = detail::exact::line_plane_sign(direction_plane, ray, 1);
      ray.origin = point;
      const auto offset = detail::exact::line_plane_sign(support.value, ray, 0);
      result.uncertain = transverse != 0 || !offset || *offset == 0;
      return result;
    }
    const double t = numerator / denominator;
    if (!std::isfinite(t))
      result.uncertain = true;
    else if (t > 0)
      result.parameters.push_back(t);
    return result;
  }
  const Vec3 q = support.local(point), d = support.direction(direction);
  const long double a = (long double)d.x*d.x + (long double)d.y*d.y +
                        (support.sphere ? (long double)d.z*d.z : 0);
  const long double b = 2*((long double)q.x*d.x + (long double)q.y*d.y +
                           (support.sphere ? (long double)q.z*d.z : 0));
  const long double c = (long double)q.x*q.x + (long double)q.y*q.y +
                        (support.sphere ? (long double)q.z*q.z : 0) - 1;
  if (a == 0) {
    result.uncertain = c == 0;
    return result;
  }
  const long double discriminant = b * b - 4 * a * c;
  const long double uncertainty = roundoff * (b * b + std::abs(4 * a * c));
  if (discriminant == 0)
    return result;  // Exact tangency does not cross the support.
  if (std::abs(discriminant) <= uncertainty) {
    result.uncertain = true;
    return result;
  }
  if (discriminant < 0)
    return result;
  // The q-form avoids cancellation when one intersection is very close to the origin.
  const long double root = -.5L * (b + std::copysign(std::sqrt(discriminant), b));
  double first = double(root / a), last = double(c / root);
  if (first > last)
    std::swap(first, last);
  if (!std::isfinite(first) || !std::isfinite(last))
    result.uncertain = true;
  else {
    if (first > 0)
      result.parameters.push_back(first);
    if (last > 0)
      result.parameters.push_back(last);
  }
  return result;
}

std::optional<SurfaceBounds> planar_bounds(const Model &model, const Face &face)
{
  SurfaceBounds extent{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};
  // A linear coordinate reaches its extrema on the boundary of a bounded
  // plane region. The outer loop also encloses the holes.
  for (const Coedge &use : face.outer) {
    const Edge &e = *edge(model, use.edge);
    const auto bounds = bound_curve(*curve(model, e.curve), e.start, e.end);
    if (!bounds)
      return {};
    for (int axis = 0; axis < 3; ++axis) {
      extent.min[axis] = std::min(extent.min[axis], bounds->min[axis]);
      extent.max[axis] = std::max(extent.max[axis], bounds->max[axis]);
    }
  }
  return extent;
}

bool forward_ray_misses_box(Vec3 point, Vec3 direction, const SurfaceBounds &box, double padding)
{
  double enter = 0, exit = INFINITY;
  for (int axis = 0; axis < 3; ++axis) {
    const double low = std::nextafter(box.min[axis] - padding, -INFINITY);
    const double high = std::nextafter(box.max[axis] + padding, INFINITY);
    const double d = direction[axis], p = point[axis];
    if (d == 0) {
      if (p < low || p > high) {
        return true;
      }
      continue;
    }
    // Enclose the interval of forward parameters that can reach this slab.
    // A tilted ray can reach every slab separately while missing their box.
    const double start = std::nextafter(d > 0 ? low - p : p - high, -INFINITY);
    const double end = std::nextafter(d > 0 ? high - p : p - low, INFINITY);
    enter = std::max(enter, std::nextafter(start / std::abs(d), -INFINITY));
    exit = std::min(exit, std::nextafter(end / std::abs(d), INFINITY));
    if (enter > exit) {
      return true;
    }
  }
  return false;
}

double spline_query_padding(const Support &support, Vec3 point, ClassificationTolerance tolerance)
{
  const SurfaceBounds &bounds = *support.spline_bounds;
  const double scale = std::max({length(point), length(bounds.min), length(bounds.max)});
  return tolerance.distance + support.uv_correspondence + roundoff * scale;
}

/** A ray starting within the boundary uncertainty band does not establish
 * strict membership. Exclude the entire band before using crossing parity. */
bool spline_point_clear(const Support &support, Vec3 point, double padding, size_t &work)
{
  const auto disjoint = [&](const SurfaceBounds &bounds) {
    for (int axis = 0; axis < 3; ++axis) {
      if (std::nextafter(point[axis] + padding, INFINITY) < bounds.min[axis] ||
          std::nextafter(point[axis] - padding, -INFINITY) > bounds.max[axis])
      {
        return true;
      }
    }
    return false;
  };
  if (disjoint(*support.spline_bounds)) {
    return true;
  }
  struct Cell {
    SurfaceDomain domain;
    int depth;
  };
  const SurfaceDomain domain = *support.spline_chart;
  std::vector<Cell> pending{{domain, 0}};
  size_t available = std::min(work, size_t(4096));
  while (!pending.empty()) {
    if (!available || !work) {
      return false;
    }
    --available;
    --work;
    const Cell cell = pending.back();
    pending.pop_back();
    const auto bounds = bound_surface(*support.value.spline, cell.domain);
    if (bounds && disjoint(*bounds)) {
      continue;
    }
    if (cell.depth >= 3 && support.uv_trim && work) {
      const auto location = support.uv_trim->classify_enclosure(
          cell.domain.min, cell.domain.max, std::min(work, size_t(256)));
      work -= std::min(work, location.visited);
      if (location.status == UVArrangementStatus::Success && !location.inside) {
        continue;
      }
    }
    const double relative_u = (cell.domain.max[0] - cell.domain.min[0]) /
                              (domain.max[0] - domain.min[0]);
    const double relative_v = (cell.domain.max[1] - cell.domain.min[1]) /
                              (domain.max[1] - domain.min[1]);
    const int axis = relative_u >= relative_v ? 0 : 1;
    const double mid = std::midpoint(cell.domain.min[axis], cell.domain.max[axis]);
    if (cell.depth == 60 || !(cell.domain.min[axis] < mid && mid < cell.domain.max[axis])) {
      return false;
    }
    Cell left{cell.domain, cell.depth + 1}, right = left;
    left.domain.max[axis] = right.domain.min[axis] = mid;
    pending.push_back(right);
    pending.push_back(left);
  }
  return true;
}

std::optional<size_t> spline_ray_crossings(const Support &support,
                                           Vec3 point,
                                           Vec3 direction,
                                           double padding,
                                           size_t &work)
{
  const SurfaceBounds &box = *support.spline_bounds;
  if (forward_ray_misses_box(point, direction, box, padding)) {
    return 0;
  }
  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(direction[i]) > std::abs(direction[axis])) {
      axis = i;
    }
  }
  const double extent = direction[axis] > 0 ?
                            std::nextafter(box.max[axis] + padding, INFINITY) - point[axis] :
                            point[axis] - std::nextafter(box.min[axis] - padding, -INFINITY);
  const double end = std::nextafter(
      std::nextafter(extent, INFINITY) / std::abs(direction[axis]), INFINITY);
  Curve line;
  line.origin = point;
  line.u = direction;
  const size_t limit = std::min(work, size_t(8192));
  size_t boxes = limit;
  // The origin already cleared the finite face inside this padding. Start
  // within the clearance so a discarded part of the support at t = 0
  // cannot be mistaken for an intersection on the ray's endpoint.
  const double start = padding / (4 * std::abs(direction[axis]));
  if (!std::isfinite(start) || !std::isfinite(end)) {
    return {};
  }
  if (end <= start) {
    return 0;
  }
  const auto roots = detail::bound_trimmed_surface_ray_roots(
      line, {start, end}, {support.value, *support.spline_chart}, *support.uv_trim, boxes);
  work -= limit - boxes;
  if (!roots) {
    return {};
  }
  size_t crossings = 0;
  for (const auto &root : *roots) {
    const auto location = support.uv_trim->classify_enclosure(
        root.chart.min, root.chart.max, std::min<size_t>(work, 262144));
    work -= std::min(work, location.visited);
    if (location.status != UVArrangementStatus::Success) {
      return {};
    }
    crossings += location.inside;
  }
  return crossings;
}

/** A ray contained in a plane and starting outside its trim can enter only
 * through that trim's boundary. Prove every border interval clear. */
bool coplanar_ray_misses_trim(const Model &model,
                             const Face &face,
                             const Support &support,
                             Vec3 point,
                             Vec3 direction,
                             ClassificationTolerance tolerance)
{
  Curve ray;
  ray.origin = point;
  ray.u = direction;
  if (detail::exact::line_plane_sign(support.value, ray, 0) != 0 ||
      detail::exact::line_plane_sign(support.value, ray, 1) != 0 ||
      trim_inside(model, face, support, point, tolerance) != State::Outside)
  {
    return false;
  }
  const double padding = std::max(tolerance.distance, support.uv_correspondence);
  size_t work = 128;
  const auto edge_clear = [&](const auto &self, const Curve &curve, double a, double b) -> bool {
    if (work == 0) {
      return false;
    }
    --work;
    const auto box = bound_curve(curve, a, b);
    if (!box) {
      return false;
    }
    if (forward_ray_misses_box(point, direction, *box, padding)) {
      return true;
    }
    const double mid = std::midpoint(a, b);
    return mid > a && mid < b && self(self, curve, a, mid) && self(self, curve, mid, b);
  };
  const auto loop_clear = [&](const auto &loop) {
    for (const Coedge &use : loop) {
      const Edge &e = *edge(model, use.edge);
      if (!edge_clear(edge_clear, *curve(model, e.curve),
                      std::min(e.start, e.end), std::max(e.start, e.end)))
      {
        return false;
      }
    }
    return true;
  };
  return loop_clear(face.outer) &&
         std::all_of(face.holes.begin(), face.holes.end(), loop_clear);
}

}  // namespace

std::optional<int> detail::independent_spline_projection_height(const RationalBSplineSurface &a,
                                                                const RationalBSplineSurface &b,
                                                                size_t &remaining_work)
{
  const auto domain = spline_domain(a);
  const auto other_domain = spline_domain(b);
  if (!domain || !other_domain ||
      !std::equal(domain->begin(), domain->end(), other_domain->begin(),
                  [](SplineDomain x, SplineDomain y) { return x.min == y.min && x.max == y.max; }))
  {
    return {};
  }
  const size_t pole_count = a.poles.size() + b.poles.size();
  constexpr size_t work_per_pole = 24;
  if (pole_count >= remaining_work / work_per_pole) {
    remaining_work = 0;
    return {};
  }
  remaining_work -= pole_count * work_per_pole;

  const bool a_weighted = !uniform_spline_weights(a), b_weighted = !uniform_spline_weights(b);
  const auto a_fit = a_weighted ? weighted_spline_affine_fit(a, *domain, &remaining_work) :
                                 std::nullopt;
  if (a_weighted && !a_fit) return {};
  const auto b_fit = b_weighted ? weighted_spline_affine_fit(b, *domain, &remaining_work) :
                                 std::nullopt;
  if (b_weighted && !b_fit) return {};

  const auto matches = [&](const SplineProjection &first) {
    const auto second = project_spline_along_ray(
        b, *domain, first.height, first.ray, b_fit ? &*b_fit : nullptr);
    if (!second) return false;
    // The inverse charts must have equal affine coefficients after dividing
    // by their respective determinants. Cross multiplication stays exact.
    const auto same_coefficient = [&](const Expansion &x, const Expansion &y) {
      const size_t work = x.size() * second->determinant.size() + y.size() * first.determinant.size();
      if (work > remaining_work) {
        remaining_work = 0;
        return false;
      }
      remaining_work -= work;
      Expansion difference{0};
      return accumulate_projection_product(difference, x, second->determinant) &&
             accumulate_projection_product(difference, y, first.determinant, -1) &&
             difference.back() == 0;
    };
    for (int axis = 0; axis < 2; ++axis) {
      const auto &x = first.rows[axis], &y = second->rows[axis];
      if (!same_coefficient(x.offset, y.offset) ||
          !std::equal(x.direction.begin(), x.direction.end(), y.direction.begin(), same_coefficient))
        return false;
    }
    return true;
  };
  for (int height = 0; height < 3 && remaining_work; ++height) {
    Vec3 ray{};
    ray[height] = 1;
    const auto first = project_spline_along_ray(a, *domain, height, ray, a_fit ? &*a_fit : nullptr);
    if (first && matches(*first)) return height;
  }
  // Corresponding corners can supply a compact ray even when the exact
  // bend residual has a large common factor. Samples only propose directions.
  for (double v : {(*domain)[1].min, (*domain)[1].max}) {
    for (double u : {(*domain)[0].min, (*domain)[0].max}) {
      if (!remaining_work) return {};
      const auto first_corner = evaluate_spline(a, u, v), second_corner = evaluate_spline(b, u, v);
      if (!first_corner || !second_corner) continue;
      Vec3 ray = first_corner->position - second_corner->position;
      int height = 0;
      for (int axis = 1; axis < 3; ++axis) {
        if (std::abs(ray[axis]) > std::abs(ray[height])) height = axis;
      }
      if (ray[height] < 0) ray = ray * -1;
      const auto first = project_spline_along_ray(a, *domain, height, ray, a_fit ? &*a_fit : nullptr);
      if (first && matches(*first)) return height;
    }
  }
  const auto a_bend = a_fit ? a_fit->bend : spline_ray_residual(a);
  const auto b_bend = b_fit ? b_fit->bend : spline_ray_residual(b);
  for (const auto *bend : {&a_bend, &b_bend}) {
    if (!remaining_work || !*bend) continue;
    const auto first = spline_projection_along_residual(a, *domain, **bend, a_fit ? &*a_fit : nullptr);
    if (first && matches(*first)) return first->height;
  }
  return {};
}

std::optional<int> detail::common_spline_projection_height(const RationalBSplineSurface &a,
                                                           const RationalBSplineSurface &b,
                                                           size_t &remaining_work)
{
  const auto domain = spline_domain(a);
  if (!domain) {
    return {};
  }
  const auto mismatch = std::mismatch(a.poles.begin(), a.poles.end(), b.poles.begin());
  if (mismatch.first == a.poles.end()) {
    return {};
  }
  std::array<Expansion, 3> residual;
  for (int axis = 0; axis < 3; ++axis) {
    auto value = exact::product_sum({{(*mismatch.first)[axis]}, {-(*mismatch.second)[axis]}});
    if (!value) {
      return {};
    }
    residual[axis] = std::move(*value);
  }
  std::optional<WeightedSplineAffineFit> weighted;
  if (!uniform_spline_weights(a)) {
    weighted = weighted_spline_affine_fit(a, *domain, &remaining_work);
    if (!weighted) return {};
  }
  const auto projection = spline_projection_along_residual(
      a, *domain, residual, weighted ? &*weighted : nullptr);
  if (!projection) {
    return {};
  }
  const int height = projection->height;
  const Vec3 ray = projection->ray;
  // Both surfaces have the same rational basis. All pole differences must
  // lie along the ray for the two splines to share its injective projection.
  for (size_t i = 0; i < a.poles.size(); ++i) {
    const Vec3 p = a.poles[i], q = b.poles[i];
    for (int axis : projection->world_axes) {
      if (ray[axis] == 0) {
        if (p[axis] != q[axis]) {
          return {};
        }
      }
      else if (exact::product_sum_sign({{ray[height], p[axis]}, {-ray[height], q[axis]},
                                        {-ray[axis], p[height]}, {ray[axis], q[height]}}) != 0)
      {
        return {};
      }
    }
  }
  return height;
}

namespace {

std::optional<Curve> exact_chart_diagonal(const Expansion &offset,
                                         const std::array<Expansion, 2> &direction,
                                         const SurfaceDomain &chart)
{
  using namespace detail::exact;
  if (direction[0].back() == 0 || direction[1].back() == 0) {
    return {};
  }
  std::vector<Vec3> ends;
  for (int fixed = 0; fixed < 2; ++fixed) {
    const int varying = 1 - fixed;
    for (double coordinate : {chart.min[fixed], chart.max[fixed]}) {
      Expansion numerator{0};
      if (!accumulate_scaled(numerator, offset, -1) ||
          !accumulate_scaled(numerator, direction[fixed], -coordinate))
      {
        return {};
      }
      const auto root = projection_ratio_bounds(numerator, direction[varying]);
      if (!root) {
        return {};
      }
      if ((*root)[1] < chart.min[varying] || (*root)[0] > chart.max[varying]) {
        continue;
      }
      if ((*root)[0] != (*root)[1]) {
        return {};
      }
      Vec3 point;
      point[fixed] = coordinate;
      point[varying] = (*root)[0];
      if (std::find(ends.begin(), ends.end(), point) == ends.end()) {
        ends.push_back(point);
      }
    }
  }
  if (ends.size() != 2) {
    return {};
  }
  if (ends[0].x > ends[1].x) {
    std::swap(ends[0], ends[1]);
  }
  const auto cut = line(ends[0], ends[1]);
  if (!cut) {
    return {};
  }
  for (int axis = 0; axis < 2; ++axis) {
    if (product_sum_sign({{cut->origin[axis]}, {cut->u[axis]}, {-ends[1][axis]}}) != 0) {
      return {};
    }
  }
  return cut;
}

/** Differentiate the polynomial control net along one axis. The derivative
 * uses the original parameter, with the first and last knots removed. */
std::optional<SplineWorldCoordinate> affine_height_derivative(const RationalBSplineSurface &field,
                                                             int axis)
{
  using namespace detail::exact;
  auto derivative = field;
  auto &knots = axis == 0 ? derivative.u_knots : derivative.v_knots;
  auto &degree = axis == 0 ? derivative.u_degree : derivative.v_degree;
  auto &count = axis == 0 ? derivative.u_count : derivative.v_count;
  const size_t stride = axis == 0 ? 1 : field.u_count;
  const long double scale = degree;
  --count;
  derivative.poles.clear();
  derivative.poles.reserve(derivative.u_count * derivative.v_count);
  for (size_t v = 0; v < derivative.v_count; ++v) {
    for (size_t u = 0; u < derivative.u_count; ++u) {
      const size_t i = axis == 0 ? u : v;
      const double a = field.poles[v * field.u_count + u].z;
      const double b = field.poles[v * field.u_count + u + stride].z;
      auto numerator = product_sum({{b, scale}, {-a, scale}});
      const auto denominator = product_sum({{knots[i + degree + 1]}, {-knots[i + 1]}});
      if (!numerator || !denominator || denominator->back() <= 0) {
        return {};
      }
      const auto value = rounded_ratio(*numerator, *denominator);
      if (!value || !accumulate_scaled(*numerator, *denominator, -*value) ||
          numerator->back() != 0)
      {
        return {};
      }
      derivative.poles.push_back({0, 0, *value});
    }
  }
  derivative.weights.resize(derivative.poles.size());
  knots.erase(knots.begin());
  knots.pop_back();
  --degree;
  // If an original knot had full multiplicity, its derivative net can
  // have separate one-sided values. The affine proof covers both sides.
  return spline_world_coordinate(derivative, 2, std::nullopt, {});
}

/** Propose quadratic roots numerically. Two distinct exact substitutions
 * prove the complete zero set of this polynomial. */
std::optional<std::array<double, 2>> exact_quadratic_roots(const Expansion &a,
                                                          const Expansion &b,
                                                          const Expansion &c)
{
  using namespace detail::exact;
  const long double max_coefficient = std::max({std::abs(a.back()), std::abs(b.back()),
                                                std::abs(c.back())});
  const auto estimate = [&](const Expansion &terms) {
    return std::accumulate(terms.begin(), terms.end(), 0.L) / max_coefficient;
  };
  const long double qa = estimate(a), qb = estimate(b), qc = estimate(c);
  const long double discriminant = std::fma(qb, qb, -4 * qa * qc);
  if (!(discriminant > 0) || qa == 0) {
    return {};
  }
  const long double q = -.5L * (qb + std::copysign(std::sqrt(discriminant), qb));
  const auto is_root = [&](double t) {
    Expansion residual = c;
    Expansion value = b;
    return accumulate_scaled(value, a, t) && accumulate_scaled(residual, value, t) &&
           residual.back() == 0;
  };
  auto nearby_exact = [&](double guess) -> std::optional<double> {
    if (!std::isfinite(guess)) {
      return {};
    }
    if (is_root(guess)) {
      return guess;
    }
    std::array neighbors{guess, guess};
    for (int i = 0; i < 8; ++i) {
      for (int sign = 0; sign < 2; ++sign) {
        double &t = neighbors[sign];
        t = std::nextafter(t, sign ? INFINITY : -INFINITY);
        if (std::isfinite(t) && is_root(t)) {
          return t;
        }
      }
    }
    return {};
  };
  const auto first = nearby_exact(double(q / qa)), second = nearby_exact(double(qc / q));
  if (!first || !second || *first == *second) {
    return {};
  }
  return std::array{std::min(*first, *second), std::max(*first, *second)};
}

struct QuadraticHeightField {
  // Polynomial in (u - chart.min[0], v - chart.min[1]), up to a common scale.
  std::array<Expansion, 2> squared, linear;
  Expansion mixed{0}, constant{0};
};

/** Find the two simple roots of one transverse slice, then prove that the
 * tangent line at each root is an exact factor. Two distinct factors
 * exhaust the zero set since the polynomial is quadratic in primary. */
std::optional<std::array<Curve, 2>> quadratic_diagonals_at_slice(
    const QuadraticHeightField &field,
    const SurfaceDomain &chart,
    int primary,
    double slice)
{
  using namespace detail::exact;
  const int secondary = 1 - primary;
  const Expansion &a = field.squared[primary], &b = field.mixed, &c = field.squared[secondary];
  const auto shift = product_sum({{slice}, {-chart.min[secondary]}});
  Expansion linear = field.linear[primary], transverse = field.linear[secondary];
  Expansion constant = field.constant;
  if (!shift || !accumulate_projection_product(linear, b, *shift) ||
      !accumulate_projection_product(transverse, c, *shift) ||
      !accumulate_projection_product(constant, transverse, *shift) ||
      !accumulate_projection_product(transverse, c, *shift))
  {
    return {};
  }
  const auto roots = exact_quadratic_roots(a, linear, constant);
  if (!roots) {
    return {};
  }
  std::array<Curve, 2> cuts;
  for (int i = 0; i < 2; ++i) {
    const double root = (*roots)[i];
    std::array<Expansion, 2> direction;
    auto &s = direction[primary], &t = direction[secondary];
    s = linear;
    t = transverse;
    if (!accumulate_scaled(s, a, 2.L * root) || !accumulate_scaled(t, b, root) ||
        s.back() == 0 || t.back() == 0)
    {
      return {};
    }
    // The constant and linear terms already vanish at the root and along
    // its tangent. Substitute the tangent direction into the quadratic term.
    Expansion ss{0}, st{0}, tt{0}, residual{0};
    if (!accumulate_projection_product(ss, s, s) ||
        !accumulate_projection_product(st, s, t) ||
        !accumulate_projection_product(tt, t, t) ||
        !accumulate_projection_product(residual, a, tt) ||
        !accumulate_projection_product(residual, b, st, -1) ||
        !accumulate_projection_product(residual, c, ss) || residual.back() != 0)
    {
      return {};
    }
    Expansion offset{0};
    if (!accumulate_scaled(offset, s, -chart.min[primary]) ||
        !accumulate_scaled(offset, s, -root) || !accumulate_scaled(offset, t, -slice))
    {
      return {};
    }
    const auto cut = exact_chart_diagonal(offset, direction, chart);
    if (!cut) {
      return {};
    }
    cuts[i] = *cut;
  }
  return cuts;
}

}  // namespace

std::optional<Curve> detail::exact_affine_spline_diagonal(const RationalBSplineSurface &field,
                                                        const SurfaceDomain &chart,
                                                        size_t *weighted_work)
{
  if (weighted_work && !uniform_spline_weights(field)) {
    const auto domain = spline_domain(field);
    const auto fit = domain ? weighted_spline_affine_fit(field, *domain, weighted_work) :
                              std::nullopt;
    if (!fit || (fit->bend && (*fit->bend)[2].back() != 0)) {
      return {};
    }
    return exact_chart_diagonal(fit->coordinates[2].offset, fit->coordinates[2].direction, chart);
  }
  const auto affine = spline_world_coordinate(field, 2, std::nullopt, {});
  return affine ? exact_chart_diagonal(affine->offset, affine->direction, chart) : std::nullopt;
}

std::optional<std::array<Curve, 2>> detail::exact_quadratic_spline_diagonals(
    const RationalBSplineSurface &field, const SurfaceDomain &chart)
try {
  using namespace exact;
  if (field.u_degree != 2 || field.v_degree != 2) {
    return {};
  }
  const auto du = affine_height_derivative(field, 0);
  const auto dv = affine_height_derivative(field, 1);
  if (!du || !dv) {
    return {};
  }
  // The two affine derivatives prove a single quadratic on the continuous
  // chart. Verify their mixed terms agree before reconstructing its coefficients.
  Expansion mixed{0}, mixed_residual{0};
  if (!accumulate_projection_product(mixed, du->direction[1], dv->denominator)) {
    return {};
  }
  mixed_residual = mixed;
  if (!accumulate_projection_product(mixed_residual, dv->direction[0], du->denominator, -1) ||
      mixed_residual.back() != 0)
  {
    return {};
  }

  const auto active_span = [](const auto &knots, double t) {
    return size_t(std::upper_bound(knots.begin(), knots.end(), t) - knots.begin() - 1);
  };
  const auto [u0, v0] = chart.min;
  const std::array us{u0, u0}, vs{v0, v0};
  const size_t u_span = active_span(field.u_knots, u0), v_span = active_span(field.v_knots, v0);
  size_t work = 4096;
  auto visit = [&]() {
    if (work == 0) {
      throw std::runtime_error("Quadratic spline cut exceeded exact corner work");
    }
    --work;
  };
  const auto corner = exact_homogeneous_blossom(field.v_knots, v_span, vs, [&](size_t row) {
    return exact_homogeneous_blossom(field.u_knots, u_span, us, [&](size_t column) {
      return exact_spline_control(field.poles[row*field.u_count + column], 1, visit);
    }, visit);
  }, visit);
  QuadraticHeightField quadratic;
  const std::array gradient{&*du, &*dv};
  // Clear the common denominator 2 * du.denominator * dv.denominator * corner[3].
  Expansion twice_denominator{0}, twice_weight{0};
  if (!accumulate_scaled(twice_denominator, du->denominator, 2) ||
      !accumulate_scaled(twice_weight, corner[3], 2) ||
      !accumulate_projection_product(quadratic.mixed, mixed, twice_weight))
  {
    return {};
  }
  Expansion denominator_product{0};
  if (!accumulate_projection_product(denominator_product, twice_denominator, dv->denominator) ||
      !accumulate_projection_product(quadratic.constant, denominator_product, corner[2]))
  {
    return {};
  }
  for (int axis = 0; axis < 2; ++axis) {
    const auto &derivative = *gradient[axis];
    const auto &other_denominator = gradient[1 - axis]->denominator;
    Expansion scale{0}, twice_scale{0}, origin = derivative.offset;
    if (!accumulate_projection_product(scale, other_denominator, corner[3]) ||
        !accumulate_scaled(twice_scale, scale, 2) ||
        !accumulate_scaled(origin, derivative.direction[0], u0) ||
        !accumulate_scaled(origin, derivative.direction[1], v0) ||
        !accumulate_projection_product(quadratic.squared[axis], derivative.direction[axis], scale) ||
        !accumulate_projection_product(quadratic.linear[axis], origin, twice_scale))
    {
      return {};
    }
  }
  for (int primary = 0; primary < 2; ++primary) {
    if (quadratic.squared[primary].back() == 0) {
      continue;
    }
    const double low = chart.min[1 - primary], high = chart.max[1 - primary];
    for (double slice : {low, high, std::midpoint(low, high)}) {
      if (const auto cuts = quadratic_diagonals_at_slice(quadratic, chart, primary, slice)) {
        return cuts;
      }
    }
  }
  return {};
}
catch (const std::runtime_error &) {
  return {};
}

std::optional<PointClassification> classify_face_trim_point(const Model &model,
                                                            const Face &face,
                                                            Vec3 point,
                                                            ClassificationTolerance tolerance,
                                                            std::string *error)
{
  try {
    check_tolerance(tolerance, point);
    const Support support = support_for(model, face);
    if (support.ill_conditioned)
      return State::Uncertain;
    return trim_inside(model, face, support, point, tolerance);
  }
  catch (const std::exception &exception) {
    if (error)
      *error = exception.what();
    return std::nullopt;
  }
}

std::optional<std::vector<PointClassification>> classify_face_trim_points(
    const Model &model, Id face_id, std::span<const Vec3> points,
    ClassificationTolerance tolerance, std::string *error)
{
  try {
    if (points.size() > 131072)
      throw std::runtime_error("Native face trim query exceeds its point budget");
    check_tolerance(tolerance,{});
    for (Vec3 point : points) check_tolerance(tolerance,point);
    std::string message;
    if (!validate_source(model,&message)) throw std::runtime_error(message);
    const Face *f = face(model,face_id);
    if (!f) throw std::runtime_error("Native face trim query references a missing face");
    bool validated = true;
    const Support support = support_for(model,*f,&validated);
    std::vector<PointClassification> result;
    result.reserve(points.size());
    for (Vec3 point : points)
      result.push_back(support.ill_conditioned ? State::Uncertain :
          trim_inside(model,*f,support,point,tolerance));
    return result;
  }
  catch (const std::exception &exception) {
    if (error) *error = exception.what();
    return {};
  }
}

std::optional<PointClassification> classify_face_point(const Model &model,
                                                       const Face &face,
                                                       Vec3 point,
                                                       ClassificationTolerance tolerance,
                                                       std::string *error)
{
  try {
    check_tolerance(tolerance, point);
    const Support support = support_for(model, face);
    if (support.ill_conditioned)
      return State::Uncertain;
    const SupportContact contact = support_contact(support, point, tolerance);
    if (!contact.near)
      return State::Outside;
    const State trim = trim_inside(model, face, support, point, tolerance);
    if (trim == State::Outside)
      return trim;
    return contact.exact ? trim : State::Uncertain;
  }
  catch (const std::exception &exception) {
    if (error)
      *error = exception.what();
    return std::nullopt;
  }
}

/** Classify a complete linear sweep by its bounded planar cross-section.
 * A regular half-circle wall cannot have an invertible fixed-axis UV
 * projection including both ends. Its independently verified cap and
 * sweep interval still define every cross-section of the closed body. */
static std::optional<std::vector<State>> classify_capped_spline_sweep(
    const Model &model,
    const std::vector<const Face *> &faces,
    std::span<const Vec3> points,
    ClassificationTolerance tolerance)
{
  if (faces.size() < 4 || faces.size() > 66) {
    return {};
  }
  std::array<const Face *, 2> caps{};
  std::vector<const Face *> walls;
  std::optional<int> axis;
  for (const Face *face : faces) {
    const auto *support = surface(model, face->surface);
    if (!support) {
      return {};
    }
    if (support->kind == SurfaceKind::Plane && !caps[1]) {
      caps[bool(caps[0])] = face;
      continue;
    }
    const auto sweep = detail::uniform_axis_aligned_spline_sweep(*support);
    if (!sweep || (axis && sweep->world_axis != *axis)) {
      return {};
    }
    axis = sweep->world_axis;
    walls.push_back(face);
  }
  if (!axis || !caps[1]) {
    return {};
  }
  const int vertical = *axis;
  std::array<double, 2> height;
  std::array<std::set<Id>, 2> rims;
  size_t work = 8192;
  for (int i = 0; i < 2; ++i) {
    const Surface &plane = *surface(model, caps[i]->surface);
    if (plane.u[vertical] != 0 || plane.v[vertical] != 0) {
      return {};
    }
    height[i] = plane.origin[vertical];
    const auto add = [&](const std::vector<Coedge> &loop) {
      if (loop.size() > work) {
        return false;
      }
      work -= loop.size();
      return std::ranges::all_of(loop, [&](const Coedge &use) {
        return rims[i].insert(use.edge).second;
      });
    };
    if (!add(caps[i]->outer) || !std::ranges::all_of(caps[i]->holes, add)) {
      return {};
    }
  }
  if (height[0] == height[1]) {
    return {};
  }
  const auto [low, high] = std::minmax(height[0], height[1]);
  struct StationRim {
    const Surface *support;
    const Curve *map;
    bool upper;
  };
  std::map<Id, StationRim> interior_rims;
  const IdIndex<Edge> edges(model.edges);
  const IdIndex<Vertex> vertices(model.vertices);
  double map_error = 0;
  for (const Face *wall : walls) {
    const auto &support = *surface(model, wall->surface);
    const auto sweep = detail::uniform_axis_aligned_spline_sweep(support);
    const auto rectangle = detail::affine_trim_rectangle(model, *wall, work);
    if (!sweep || !rectangle || rectangle->domain.min[1] < 0 || rectangle->domain.max[1] > 1) {
      return {};
    }
    for (int station = 0; station < 2; ++station) {
      const double uv = station ? rectangle->domain.max[1] : rectangle->domain.min[1];
      const auto [sweep_low, sweep_high] = sweep->interval;
      const bool upper = bool(station) == (sweep_low < sweep_high);
      for (size_t i : rectangle->sides[1][station]) {
        const Coedge &rim = wall->outer[i];
        const Edge &edge = *edges.at(rim.edge);
        const double z = vertices.at(edge.vertices[0])->position[vertical];
        if (z < low || z > high || z != vertices.at(edge.vertices[1])->position[vertical] ||
            detail::exact::product_sum_sign(
                {{sweep_low}, {-sweep_low, uv}, {sweep_high, uv}, {-z}}) != 0)
        {
          return {};
        }
        map_error = std::max(map_error, rim.parameter_tolerance);
        if (z == height[0] || z == height[1]) {
          if (upper != (z == high) || !rims[z == height[1]].erase(rim.edge)) {
            return {};
          }
          continue;
        }
        const auto [other, first_use] = interior_rims.emplace(
            rim.edge, StationRim{&support, rim.parameter_curve.get(), upper});
        if (!first_use) {
          const StationRim &neighbor = other->second;
          if (upper == neighbor.upper ||
              !detail::same_spline_sweep_station(
                  support, *rim.parameter_curve, *neighbor.support, *neighbor.map))
          {
            return {};
          }
          interior_rims.erase(other);
        }
      }
    }
  }
  if (!rims[0].empty() || !rims[1].empty() || !interior_rims.empty() || !validate_source(model)) {
    return {};
  }
  bool source_validated = true;
  const auto cap = support_for(model, *caps[0], &source_validated);
  if (cap.ill_conditioned) {
    return {};
  }
  const ClassificationTolerance trim_tolerance{tolerance.distance + map_error, tolerance.angle};
  const double band = trim_tolerance.distance + roundoff * std::max(std::abs(low), std::abs(high));
  std::vector<State> states;
  states.reserve(points.size());
  for (Vec3 point : points) {
    const double z = point[vertical];
    if (z < low - band || z > high + band) {
      states.push_back(State::Outside);
      continue;
    }
    point[vertical] = height[0];
    State state = trim_inside(model, *caps[0], cap, point, trim_tolerance);
    if (state == State::Inside && (z <= low + band || z >= high - band)) {
      state = z == low || z == high ? State::Boundary : State::Uncertain;
    }
    else if (state == State::Boundary && z != height[0]) {
      state = State::Uncertain;
    }
    states.push_back(state);
  }
  return states;
}

std::optional<std::vector<PointClassification>> classify_body_points(
    const Model &model, const std::vector<Id> &face_ids, std::span<const Vec3> points,
    ClassificationTolerance tolerance, std::string *error)
{
  try {
    if (points.size() > 131072)
      throw std::runtime_error("Native body classification exceeds its point budget");
    check_tolerance(tolerance,{});
    for (Vec3 point : points) check_tolerance(tolerance,point);
    if (face_ids.empty())
      throw std::runtime_error("Native classification needs a nonempty body");
    std::vector<const Face *> faces;
    std::vector<Support> supports;
    std::map<Id, size_t> edge_uses;
    std::set<Id> unique;
    std::map<Id, SplineProjection> projections;
    bool interval_splines = false;
    const bool has_splines = std::any_of(model.surfaces.begin(), model.surfaces.end(),
                                       [](const Surface &s) { return s.kind == SurfaceKind::BSpline; });
    for (Id id : face_ids) {
      const Face *f = face(model, id);
      if (!f || !unique.insert(id).second)
        throw std::runtime_error("Native classification has a missing or repeated body face");
      faces.push_back(f);
      const Surface *s = has_splines ? surface(model, f->surface) : nullptr;
      if (s && s->kind == SurfaceKind::BSpline && !projections.contains(s->id)) {
        auto projection = s->spline ? spline_projection(*s->spline) : std::nullopt;
        if (!projection) {
          interval_splines = true;
        }
        else {
          projections.emplace(s->id, std::move(*projection));
        }
      }
      for (Coedge use : f->outer)
        ++edge_uses[use.edge];
      for (const auto &hole : f->holes)
        for (Coedge use : hole)
          ++edge_uses[use.edge];
    }
    for (const auto &[id, uses] : edge_uses) {
      (void)id;
      if (uses != 2)
        throw std::runtime_error("Native point classification requires a closed manifold body");
    }
    std::optional<SplineBodyRay> spline_ray;
    if (!projections.empty() && !interval_splines) {
      spline_ray = common_spline_ray(model, projections);
      // The face charts can each be regular even when they admit no common
      // fixed-axis graph. Use the full line/surface root proof in that case.
      interval_splines = !spline_ray;
    }
    if (interval_splines) {
      if (auto states = classify_capped_spline_sweep(model, faces, points, tolerance)) {
        return states;
      }
    }
    bool source_validated = false;
    supports.reserve(faces.size());
    for (const Face *f : faces) {
      const auto projection = projections.find(f->surface);
      supports.push_back(support_for(model, *f, &source_validated,
                                    projection == projections.end() ? nullptr : &projection->second,
                                    interval_splines));
    }
    constexpr Vec3 general_directions[] = {{1, .371, .613},
                                          {.293, 1, .719},
                                          {.827, .419, 1},
                                          {-1, .563, .239},
                                          {.677, -1, .433},
                                          {.193, .887, -1},
                                          {1, -.743, -.317},
                                          {-.461, 1, -.829},
                                          {-.617, -.271, 1}};
    std::span<const Vec3> directions = general_directions;
    std::array<Vec3, 2> axial_directions{};
    std::vector<std::optional<SurfaceBounds>> plane_bounds;
    if (spline_ray) {
      axial_directions[0] = spline_ray->direction;
      axial_directions[1] = spline_ray->direction * -1;
      directions = axial_directions;
    }
    if (spline_ray || interval_splines) {
      plane_bounds.resize(faces.size());
      for (size_t i = 0; i < faces.size(); ++i) {
        if (supports[i].value.kind == SurfaceKind::Plane)
          plane_bounds[i] = planar_bounds(model, *faces[i]);
      }
    }
    const bool ill_conditioned = std::any_of(supports.begin(), supports.end(), [](const Support &s) {
      return s.ill_conditioned;
    });
    std::optional<SurfaceBounds> body_bounds;
    double body_correspondence = 0;
    if (interval_splines) {
      // Enclose the entire closed shell before testing individual face rays.
      // A point outside this padded box is already outside the body.
      body_bounds = SurfaceBounds{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};
      for (size_t i = 0; i < supports.size(); ++i) {
        const Support &support = supports[i];
        const auto &bounds = support.spline_bounds ? support.spline_bounds : plane_bounds[i];
        if (!bounds) {
          body_bounds.reset();
          break;
        }
        body_correspondence = std::max(body_correspondence, support.uv_correspondence);
        for (int axis = 0; axis < 3; ++axis) {
          body_bounds->min[axis] = std::min(body_bounds->min[axis], bounds->min[axis]);
          body_bounds->max[axis] = std::max(body_bounds->max[axis], bounds->max[axis]);
        }
      }
    }
    Vec3 farthest{};
    if (body_bounds) {
      for (int axis = 0; axis < 3; ++axis) {
        farthest[axis] = std::max(std::abs(body_bounds->min[axis]), std::abs(body_bounds->max[axis]));
      }
    }
    const double body_scale = length(farthest);
    size_t interval_work = 1048576;
    const auto classify_rays = [&](Vec3 point,
                                   std::span<const Support> ray_supports,
                                   std::span<const Vec3> ray_directions) -> std::optional<State> {
      // A failed face invalidates all crossings for this ray.
      std::optional<State> agreement;
      for (Vec3 direction : ray_directions) {
        size_t crossings = 0;
        bool retry = false;
        for (size_t i = 0; i < faces.size() && !retry; ++i) {
          const Support &support = ray_supports[i];
          if (support.spline_chart) {
            const auto hits = spline_ray_crossings(
                support, point, direction, spline_query_padding(support, point, tolerance),
                interval_work);
            if (hits) {
              crossings += *hits;
            }
            else {
              retry = true;
            }
            continue;
          }
          if (support.spline) {
            bool has_preimage = false;
            const SplineSide side = spline_side(support, point, 0, &has_preimage);
            const bool forward = direction[support.spline->height] > 0 ?
                                     side == SplineSide::Below : side == SplineSide::Above;
            if (forward || side == SplineSide::Uncertain) {
              // A graph has at most one crossing. The projected enclosure
              // proves where the ray can meet the chart and its trim.
              const State trim = trim_inside(model, *faces[i], support, point, tolerance);
              if (trim == State::Outside)
                continue;
              if (forward && has_preimage && trim == State::Inside)
                ++crossings;
              else
                retry = true;
            }
            continue;
          }
          if (!plane_bounds.empty() && plane_bounds[i]) {
            // A ray can lie on the infinite supporting plane while staying
            // outside the bounded face for its whole forward interval.
            const SurfaceBounds &box = *plane_bounds[i];
            const double padding = std::max(tolerance.distance, support.uv_correspondence);
            if (forward_ray_misses_box(point, direction, box, padding)) {
              continue;
            }
          }
          if (support.cone && support.cone->bounds) {
            const SurfaceBounds &box = *support.cone->bounds;
            const double padding = std::max(
                tolerance.distance + (support.cone->mapped ?
                                          support.cone->mapped->correspondence : 0),
                arithmetic_error(point, box.min, length(box.max)));
            if (forward_ray_misses_box(point, direction, box, padding)) {
              continue;
            }
          }
          const RayHits hits = ray_hits(support, point, direction, tolerance);
          if (hits.uncertain) {
            if (!plane_bounds.empty() && plane_bounds[i] &&
                coplanar_ray_misses_trim(model, *faces[i], support, point, direction, tolerance))
            {
              continue;
            }
            retry = true;
            break;
          }
          for (double t : hits.parameters) {
            const State trim = trim_inside(
                model, *faces[i], support, point + direction * t, tolerance);
            if (trim == State::Inside)
              ++crossings;
            else if (trim != State::Outside) {
              retry = true;
              break;
            }
          }
        }
        if (retry)
          continue;
        const State state = crossings % 2 ? State::Inside : State::Outside;
        if (agreement)
          return *agreement == state ? state : State::Uncertain;
        agreement = state;
      }
      return agreement;
    };
    std::optional<std::vector<Support>> alternate_supports;
    auto classify = [&](Vec3 point) -> State {
      if (ill_conditioned) {
        return State::Uncertain;
      }
      if (body_bounds) {
        const double padding = tolerance.distance + body_correspondence +
                               roundoff * std::max(body_scale, length(point));
        for (int axis = 0; axis < 3; ++axis) {
          if (point[axis] < std::nextafter(body_bounds->min[axis] - padding, -INFINITY) ||
              point[axis] > std::nextafter(body_bounds->max[axis] + padding, INFINITY))
          {
            return State::Outside;
          }
        }
      }
      bool near_boundary = false;
      for (size_t i = 0; i < faces.size(); ++i) {
        if (supports[i].spline_chart) {
          const auto &support = supports[i];
          if (!spline_point_clear(support, point, spline_query_padding(support, point, tolerance),
                                  interval_work))
          {
            return State::Uncertain;
          }
          continue;
        }
        const SupportContact contact = support_contact(supports[i], point, tolerance);
        if (!contact.near)
          continue;
        const State trim = trim_inside(model, *faces[i], supports[i], point, tolerance);
        if (trim == State::Outside)
          continue;
        if (contact.exact && (trim == State::Inside || trim == State::Boundary))
          return State::Boundary;
        near_boundary = true;
      }
      if (near_boundary)
        return State::Uncertain;
      if (const auto state = classify_rays(point, supports, directions)) {
        return *state;
      }
      if (!spline_ray) {
        return State::Uncertain;
      }
      // Both axial rays can hit trim seams. Prepare the general spline ray
      // charts only when the faster projection cannot prove any crossing count.
      if (!alternate_supports) {
        auto &alternate = alternate_supports.emplace();
        try {
          alternate = supports;
          for (size_t i = 0; i < alternate.size(); ++i) {
            if (alternate[i].spline) {
              alternate[i] = support_for(model,
                                         *faces[i],
                                         &source_validated,
                                         &projections.at(faces[i]->surface),
                                         true);
            }
          }
        }
        catch (const std::runtime_error &) {
          alternate.clear();
        }
      }
      return alternate_supports->empty() ?
                 State::Uncertain :
                 classify_rays(point, *alternate_supports, general_directions)
                     .value_or(State::Uncertain);
    };
    std::vector<State> result;
    result.reserve(points.size());
    for (Vec3 point : points) result.push_back(classify(point));
    return result;
  }
  catch (const std::exception &exception) {
    if (error) *error = exception.what();
    return std::nullopt;
  }
}

std::optional<PointClassification> classify_body_point(const Model &model,
                                                       const std::vector<Id> &face_ids,
                                                       Vec3 point,
                                                       ClassificationTolerance tolerance,
                                                       std::string *error)
{
  const auto result = classify_body_points(model,face_ids,std::span(&point,1),tolerance,error);
  return result ? std::optional<State>(result->front()) : std::nullopt;
}

std::optional<PointClassification> classify_body_point(const Model &model,
                                                       Vec3 point,
                                                       ClassificationTolerance tolerance,
                                                       std::string *error)
{
  std::vector<Id> faces;
  faces.reserve(model.faces.size());
  for (const Face &face : model.faces)
    faces.push_back(face.id);
  return classify_body_point(model, faces, point, tolerance, error);
}

static bool quadric_contains_box(const Surface &quadric, const SurfaceBounds &box)
{
  // The interior of an affine sphere or cylinder is convex. All eight
  // corners strictly inside prove the entire box clears the support.
  for (int corner = 0; corner < 8; ++corner) {
    Vec3 point;
    for (int axis = 0; axis < 3; ++axis) {
      point[axis] = corner & (1 << axis) ? box.max[axis] : box.min[axis];
    }
    if (point_quadric_sign(point, quadric) != -1) {
      return false;
    }
  }
  return true;
}

static bool quadric_clears_box(const Surface &quadric, const SurfaceBounds &box)
{
  return quadric_contains_box(quadric, box) || box_outside_quadric(box, quadric).value_or(false);
}

static SurfaceBounds padded_box(SurfaceBounds box, double padding)
{
  for (int axis = 0; axis < 3; ++axis) {
    box.min[axis] = std::nextafter(box.min[axis] - padding, -INFINITY);
    box.max[axis] = std::nextafter(box.max[axis] + padding, INFINITY);
  }
  return box;
}

static int strict_plane_box_side(const Surface &plane, const SurfaceBounds &box, size_t &work)
{
  int side = 0;
  for (int corner = 0; corner < 8; ++corner) {
    if (!work) {
      return 0;
    }
    --work;
    Curve point;
    for (int axis = 0; axis < 3; ++axis) {
      point.origin[axis] = corner & (1 << axis) ? box.max[axis] : box.min[axis];
    }
    const int sign = detail::exact::line_plane_sign(plane, point, 0).value_or(0);
    if (!sign || (side && sign != side)) {
      return 0;
    }
    side = sign;
  }
  return side;
}

static std::optional<int> planar_boundary_orientation(const Model &source,
                                                        const Face &face,
                                                        detail::PlanarProjection projection)
{
  const Curve &first = *curve(source, edge(source, face.outer.front().edge)->curve);
  if (first.kind == CurveKind::Conic) {
    const int x = projection.x, y = projection.y;
    const int radial_sense = detail::exact::product_sum_sign(
        {{first.u[x], first.v[y]}, {-first.u[y], first.v[x]}}).value_or(0);
    int sense = 0;
    for (const Coedge &use : face.outer) {
      const Edge &e = *edge(source, use.edge);
      const Curve &c = *curve(source, e.curve);
      if (c.kind != CurveKind::Conic || c.origin != first.origin || c.u != first.u ||
          c.v != first.v || !radial_sense || e.start == e.end)
      {
        return {};
      }
      const int traversal = ((e.end < e.start) != use.reversed) ? -1 : 1;
      if (sense && sense != traversal * radial_sense) {
        return {};
      }
      sense = traversal * radial_sense;
    }
    return sense;
  }
  detail::exact::Expansion area;
  for (const Coedge &use : face.outer) {
    const Edge &e = *edge(source, use.edge);
    const Curve &c = *curve(source, e.curve);
    if (c.kind != CurveKind::Line) {
      return {};
    }
    const Vec3 a = projection.project(vertex(source, e.vertices[use.reversed ? 1 : 0])->position);
    const Vec3 b = projection.project(vertex(source, e.vertices[use.reversed ? 0 : 1])->position);
    const auto term = detail::exact::product_sum({{a.x, b.y}, {-a.y, b.x}});
    if (!term || !detail::exact::accumulate_scaled(area, *term, 1)) {
      return {};
    }
  }
  return area.empty() || area.back() == 0 ? std::nullopt :
                                         std::optional(area.back() > 0 ? 1 : -1);
}

/** A closed shell on one side of a supporting plane has no material on the other side.
 * Positive rational control hulls are exact one-sided tests even when a curved face
 * cannot be classified with a single regular projection. */
static std::optional<int> shell_supporting_plane_side(const Model &source,
                                                       const Surface &plane,
                                                       size_t &work)
{
  int side = 0;
  const auto keeps_side = [&](std::optional<int> sign) {
    if (!sign || (side && *sign && side != *sign)) {
      return false;
    }
    if (*sign) {
      side = *sign;
    }
    return true;
  };
  const auto point_sign = [&](Vec3 point, const Surface &support) -> std::optional<int> {
    if (!work) {
      return {};
    }
    --work;
    return detail::exact::line_plane_sign(support, {0, CurveKind::Line, point}, 0);
  };
  const auto point_keeps_side = [&](Vec3 point) { return keeps_side(point_sign(point, plane)); };
  Surface direction = plane;
  direction.origin = {};
  for (const Face &face : source.faces) {
    const Surface &support = *surface(source, face.surface);
    if (support.kind == SurfaceKind::BSpline) {
      if (!std::ranges::all_of(support.spline->poles, point_keeps_side)) {
        return {};
      }
      continue;
    }
    if (support.kind != SurfaceKind::Plane) {
      return {};
    }
    // The planar trim is inside the convex hull of its outer border.
    for (const Coedge &use : face.outer) {
      const Edge &trim = *edge(source, use.edge);
      const Curve &border = *curve(source, trim.curve);
      if (border.kind == CurveKind::Line) {
        if (work < 2) {
          return {};
        }
        work -= 2;
        if (!keeps_side(detail::exact::line_plane_sign(plane, border, trim.start)) ||
            !keeps_side(detail::exact::line_plane_sign(plane, border, trim.end)))
        {
          return {};
        }
      }
      else if (border.kind == CurveKind::BSpline) {
        if (!std::ranges::all_of(border.spline->poles, point_keeps_side)) {
          return {};
        }
      }
      else if (border.kind == CurveKind::RationalQuadratic) {
        if (!point_keeps_side(border.origin) || !point_keeps_side(border.u) ||
            !point_keeps_side(border.v))
        {
          return {};
        }
      }
      else if (point_sign(border.u, direction) == 0 &&
               point_sign(border.v, direction) == 0 &&
               (border.kind == CurveKind::Conic || point_sign(border.w, direction) == 0))
      {
        if (!point_keeps_side(border.origin)) {
          return {};
        }
      }
      else {
        const auto box = bound_curve(border, trim.start, trim.end);
        const int box_side = box ? strict_plane_box_side(plane, *box, work) : 0;
        if (!box_side || !keeps_side(box_side)) {
          return {};
        }
      }
    }
  }
  // Require actual boundary geometry strictly away from the plane.
  for (const Vertex &vertex : source.vertices) {
    const auto sign = point_sign(vertex.position, plane);
    if (!sign) {
      break;
    }
    if (side && *sign == side) {
      return side;
    }
  }
  return {};
}

/* Both shell orientation proofs need one segment which clears every face other than
 * the witness. Clearing the support is sufficient even without testing its trims. */
static bool shell_segment_clears_other_faces(const Model &source,
                                              Id witness,
                                              Vec3 center,
                                              double step,
                                              const std::array<Vec3, 2> &points,
                                              const std::map<Id, Support> &splines,
                                              const std::map<Id, Surface> &quadrics,
                                              ClassificationTolerance tolerance,
                                              size_t &work)
{
  for (const Face &other : source.faces) {
    if (!work) {
      return false;
    }
    --work;
    if (other.id == witness) {
      continue;
    }
    const Surface &support = *surface(source, other.surface);
    if (support.kind == SurfaceKind::Plane) {
      const auto before = detail::exact::line_plane_sign(support, {0, CurveKind::Line, points[0]}, 0);
      const auto after = detail::exact::line_plane_sign(support, {0, CurveKind::Line, points[1]}, 0);
      if (!before || *before == 0 || before != after) {
        return false;
      }
    }
    else if (support.kind == SurfaceKind::BSpline) {
      const Support &trim = splines.at(other.id);
      const double padding = 2 * step + spline_query_padding(trim, center, tolerance);
      if (!spline_point_clear(trim, center, std::nextafter(padding, INFINITY), work)) {
        return false;
      }
    }
    else {
      const double pad = tolerance.distance + arithmetic_error(center, support.origin, step);
      SurfaceBounds box;
      for (int axis = 0; axis < 3; ++axis) {
        box.min[axis] = std::min(points[0][axis], points[1][axis]);
        box.max[axis] = std::max(points[0][axis], points[1][axis]);
      }
      if (!quadric_clears_box(quadrics.at(other.id), padded_box(box, pad))) {
        return false;
      }
    }
  }
  return true;
}

std::optional<int> classify_planar_shell_orientation(const Model &model,
                                                      const std::vector<Id> &face_ids,
                                                      ClassificationTolerance tolerance)
try {
  check_tolerance(tolerance, {});
  if (face_ids.size() > 4096) {
    return {};
  }
  const auto shell = assemble_native_faces(model, face_ids);
  if (!shell || shell->shells.size() != 1) {
    return {};
  }
  const Model &source = shell->model;
  struct PlaneWitness {
    const Face *face;
    Vec3 center, unit;
    int sense;
    double nominal;
  };
  std::vector<PlaneWitness> witnesses;
  size_t hull_work = 32768;
  bool validated = true;
  for (const Face &f : source.faces) {
    const Surface &s = *surface(source, f.surface);
    if (s.kind != SurfaceKind::Plane || !f.holes.empty() || f.outer.empty() ||
        f.outer.size() > 64)
    {
      continue;
    }
    const auto projection = detail::planar_projection(s);
    if (!projection) {
      continue;
    }
    const auto bounds = planar_bounds(source, f);
    const Vec3 basis_normal = cross(s.u, s.v);
    const double norm = length(basis_normal);
    if (!bounds || !(norm > 0) || !std::isfinite(norm)) {
      continue;
    }
    const Vec3 unit = basis_normal / norm;
    Vec3 center;
    for (int axis = 0; axis < 3; ++axis) {
      center[axis] = std::midpoint(bounds->min[axis], bounds->max[axis]);
    }
    center = center - unit * dot(center - s.origin, unit);
    const auto loop_sense = planar_boundary_orientation(source, f, *projection);
    int mapped_winding = 0;
    try {
      const Support support = support_for(source, f, &validated);
      if (support.ill_conditioned ||
          trim_inside(source, f, support, center, tolerance, &mapped_winding) != State::Inside)
      {
        continue;
      }
    }
    catch (const std::runtime_error &) {
      continue;
    }
    const int sense = f.orientation * loop_sense.value_or(mapped_winding);
    if (!sense) {
      continue;
    }
    if (const auto side = shell_supporting_plane_side(source, s, hull_work)) {
      return *side == -sense ? 1 : -1;
    }
    witnesses.push_back({&f, center, unit, sense, length(bounds->max - bounds->min) / 1024});
    if (witnesses.size() == 16) {
      break;
    }
  }
  if (witnesses.empty()) {
    return {};
  }
  std::map<Id, Support> curved;
  std::map<Id, Surface> quadrics;
  for (const Face &f : source.faces) {
    const Surface &s = *surface(source, f.surface);
    if (s.kind == SurfaceKind::BSpline) {
      curved.emplace(f.id, support_for(source, f, &validated, nullptr, true));
    }
    else if (s.kind != SurfaceKind::Plane) {
      const auto quadric = as_affine_quadric(source, s);
      if (!quadric) {
        return {};
      }
      quadrics.emplace(f.id, *quadric);
    }
  }
  size_t work = 32768;
  for (const auto &[face, center, unit, sense, nominal] : witnesses) {
    const Surface &s = *surface(source, face->surface);
    const Vec3 normal = unit * sense;
    const double floor = 32 * (tolerance.distance + arithmetic_error(center, s.origin, nominal));
    for (double step = nominal; step >= floor && work; step /= 2) {
      if (!(step > 0) || !std::isfinite(step)) {
        break;
      }
      const std::array points{center - normal * step, center + normal * step};
      const auto plane_side = [&](const Surface &plane, int i) {
        return detail::exact::line_plane_sign(plane, {0, CurveKind::Line,points[i]}, 0);
      };
      if (plane_side(s, 0) != -sense || plane_side(s, 1) != sense) {
        continue;
      }
      if (!shell_segment_clears_other_faces(
              source, face->id, center, step, points, curved, quadrics, tolerance, work)) {
        continue;
      }
      const auto sides = classify_body_points(source, face_ids, points, tolerance);
      if (sides && (*sides)[0] == PointClassification::Inside &&
                   (*sides)[1] == PointClassification::Outside) {
        return 1;
      }
      if (sides && (*sides)[0] == PointClassification::Outside &&
                   (*sides)[1] == PointClassification::Inside) {
        return -1;
      }
    }
  }
  return {};
}
catch (const std::exception &) {
  return {};
}

std::optional<int> classify_shell_orientation(const Model &model,
                                              const std::vector<Id> &face_ids,
                                              ClassificationTolerance tolerance)
try {
  if (auto sign = classify_planar_shell_orientation(model, face_ids, tolerance)) {
    return sign;
  }
  check_tolerance(tolerance, {});
  if (face_ids.size() > 4096 || std::none_of(model.surfaces.begin(), model.surfaces.end(),
                                           [](const Surface &s) {
                                             return s.kind == SurfaceKind::BSpline;
                                           }))
  {
    return {};
  }
  const auto shell = assemble_native_faces(model, face_ids);
  if (!shell || shell->shells.size() != 1) {
    return {};
  }
  const Model &source = shell->model;
  std::map<Id, Support> splines;
  std::map<Id, Surface> quadrics;
  bool validated = true;
  for (const Face &f : source.faces) {
    const Surface &s = *surface(source, f.surface);
    if (s.kind == SurfaceKind::BSpline) {
      splines.emplace(f.id, support_for(source, f, &validated, nullptr, true));
    }
    else if (s.kind != SurfaceKind::Plane) {
      const auto quadric = as_affine_quadric(source, s);
      if (!quadric) {
        return {};
      }
      quadrics.emplace(f.id, *quadric);
    }
  }

  size_t work = 32768;
  int membership_trials = 4;
  size_t witness_faces = 0;
  /* The center can lie in a hole or on a knot. Nearby interior samples give
   * alternative starting points, and only the interval proof accepts them. */
  constexpr std::array fractions{.5, .25, .75};
  for (const auto &[id, trim] : splines) {
    if (++witness_faces > 16 || !work) {
      break;
    }
    const Face &f = *face(source, id);
    const auto &spline = *trim.value.spline;
    const auto &chart = *trim.spline_chart;
    const double nominal = length(trim.spline_bounds->max - trim.spline_bounds->min) / 1024;
    if (!(nominal > 0) || !std::isfinite(nominal)) {
      continue;
    }
    const auto locate = [&](std::array<double, 2> low, std::array<double, 2> high) {
      const auto location = trim.uv_trim->classify_enclosure(low, high, std::min(work, size_t(2048)));
      work -= std::min(work, location.visited);
      return location;
    };
    for (double u : fractions) {
      for (double v : fractions) {
        const std::array uv{std::lerp(chart.min[0], chart.max[0], u),
                            std::lerp(chart.min[1], chart.max[1], v)};
        const auto anchor = locate(uv, uv);
        if (anchor.status != UVArrangementStatus::Success || !anchor.inside) {
          continue;
        }
        const auto sample = evaluate_spline(spline, uv[0], uv[1]);
        if (!sample) {
          continue;
        }
        const Vec3 normal = cross(sample->u_derivative, sample->v_derivative);
        int axis = 0;
        for (int candidate = 1; candidate < 3; ++candidate) {
          if (std::abs(normal[candidate]) > std::abs(normal[axis])) {
            axis = candidate;
          }
        }
        if (!finite(normal) || normal[axis] == 0) {
          continue;
        }
        Vec3 direction{};
        direction[axis] = 1;
        const Vec3 center = sample->position;
        const Curve ray{0, CurveKind::Line, center, direction};
        const double floor = 32 * (spline_query_padding(trim, center, tolerance) +
                                   arithmetic_error(center, {}, nominal));
        double step = nominal;
        for (int attempt = 0; attempt < 8 && step >= floor && work; ++attempt, step /= 2) {
          const std::array points{center - direction * step, center + direction * step};
          if (!shell_segment_clears_other_faces(
                  source, id, center, step, points, splines, quadrics, tolerance, work)) {
            continue;
          }
          // Enclose the actual, rounded endpoints in the line's parameterization.
          const double low = points[0][axis] - center[axis];
          const double high = points[1][axis] - center[axis];
          const size_t limit = std::min(work, size_t(2048));
          size_t root_work = limit;
          const auto roots = detail::bound_trimmed_surface_ray_roots(
              ray,
              {std::nextafter(low, -INFINITY), std::nextafter(high, INFINITY)},
              {trim.value, chart},
              *trim.uv_trim,
              root_work);
          work -= limit - root_work;
          if (!roots || roots->size() != 1) {
            continue;
          }
          const auto &root = roots->front();
          if (root.parameter[0] <= std::nextafter(low, INFINITY) ||
              root.parameter[1] >= std::nextafter(high, -INFINITY))
          {
            continue;
          }
          const auto location = locate(root.chart.min, root.chart.max);
          if (location.status != UVArrangementStatus::Success || !location.inside ||
              !location.outer_winding)
          {
            continue;
          }
          const auto sign = detail::spline_patch_normal_sign(spline, root.chart, direction);
          if (!sign) {
            continue;
          }
          const auto sides = classify_body_points(source, face_ids, points, tolerance);
          const bool normal_towards_plus = f.orientation * location.outer_winding * *sign > 0;
          if (sides && (*sides)[0] == State::Inside && (*sides)[1] == State::Outside) {
            return normal_towards_plus ? 1 : -1;
          }
          if (sides && (*sides)[0] == State::Outside && (*sides)[1] == State::Inside) {
            return normal_towards_plus ? -1 : 1;
          }
          if (--membership_trials == 0) {
            return {};
          }
        }
      }
    }
  }
  return {};
}
catch (const std::exception &) {
  return {};
}

static std::vector<std::optional<SurfaceBounds>> bound_trimmed_spline_faces(
    const Model &model, std::span<const Id> faces)
{
  bool source_validated = false;
  const auto bound_face = [&](Id id) -> std::optional<SurfaceBounds> {
    const Face *f = face(model, id);
    const Surface *s = f ? surface(model, f->surface) : nullptr;
    if (!s || s->kind != SurfaceKind::BSpline) {
      return {};
    }
    try {
      const Support support = support_for(model, *f, &source_validated, nullptr, true);
      const SurfaceDomain chart = *support.spline_chart;
      const SurfaceBounds cover = *support.spline_bounds;
      struct Cell {
        SurfaceDomain domain;
        int depth;
      };
      std::vector<Cell> pending{{chart, 0}};
      size_t trim_work = 16384;
      SurfaceBounds result{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};
      while (!pending.empty()) {
        const Cell cell = pending.back();
        pending.pop_back();
        if (trim_work && cell.depth > 0) {
          const auto location = support.uv_trim->classify_enclosure(
              cell.domain.min, cell.domain.max, trim_work);
          trim_work -= std::min(trim_work, std::max(size_t(1), location.visited));
          if (location.status == UVArrangementStatus::Success && !location.inside) {
            continue;
          }
        }
        // Use 8 cells per chart axis. Retaining every unresolved leaf keeps this
        // enclosure conservative even when a trim crosses a cell or runs out of work.
        const int axis = cell.depth % 2;
        const double midpoint = std::midpoint(cell.domain.min[axis], cell.domain.max[axis]);
        if (cell.depth < 6 && cell.domain.min[axis] < midpoint && midpoint < cell.domain.max[axis]) {
          Cell low{cell.domain, cell.depth + 1}, high = low;
          low.domain.max[axis] = high.domain.min[axis] = midpoint;
          pending.push_back(high);
          pending.push_back(low);
          continue;
        }
        const SurfaceBounds bounds = bound_surface(*s->spline, cell.domain).value_or(cover);
        for (int i = 0; i < 3; ++i) {
          result.min[i] = std::min(result.min[i], std::max(bounds.min[i], cover.min[i]));
          result.max[i] = std::max(result.max[i], std::min(bounds.max[i], cover.max[i]));
        }
      }
      return finite(result.min) && finite(result.max) ? result : cover;
    }
    catch (const std::exception &) {
      return {};
    }
  };
  std::vector<std::optional<SurfaceBounds>> result;
  result.reserve(faces.size());
  for (const Id id : faces) {
    result.push_back(bound_face(id));
  }
  return result;
}

static void include_bounds(SurfaceBounds &result, const SurfaceBounds &bounds)
{
  for (int axis = 0; axis < 3; ++axis) {
    result.min[axis] = std::min(result.min[axis], bounds.min[axis]);
    result.max[axis] = std::max(result.max[axis], bounds.max[axis]);
  }
}

static std::optional<SurfaceBounds> bound_quadric_shell_face(Surface quadric,
                                                             const SurfaceBounds &boundary)
{
  SurfaceDomain chart{{-std::numbers::pi, -std::numbers::pi / 2},
                      {std::numbers::pi, std::numbers::pi / 2}};
  if (quadric.kind == SurfaceKind::Cylinder) {
    // The axial coordinate is affine in world space and reaches its extrema
    // on the trim border. Keep the entire radial period in this enclosure.
    const Surface radial_plane{0, SurfaceKind::Plane, quadric.origin, quadric.u, quadric.v};
    const Curve axial{0, CurveKind::Line, quadric.origin, quadric.w};
    const auto denominator = detail::exact::line_plane_value(radial_plane, axial, 1);
    if (!denominator || denominator->back() == 0) {
      return {};
    }
    chart.min[1] = INFINITY;
    chart.max[1] = -INFINITY;
    for (int corner = 0; corner < 8; ++corner) {
      Curve point;
      for (int axis = 0; axis < 3; ++axis) {
        point.origin[axis] = corner & (1 << axis) ? boundary.max[axis] : boundary.min[axis];
      }
      const auto numerator = detail::exact::line_plane_value(radial_plane, point, 0);
      const auto range = numerator ? projection_ratio_bounds(*numerator, *denominator) :
                                     std::nullopt;
      if (!range) {
        return {};
      }
      chart.min[1] = std::min(chart.min[1], (*range)[0]);
      chart.max[1] = std::max(chart.max[1], (*range)[1]);
    }
  }
  Model cover;
  cover.next_id = 2;
  quadric.id = 1;
  quadric.curve = 0;
  cover.surfaces.push_back(quadric);
  return bound_surface(cover, quadric.id, chart);
}

/** Positive rational weights keep each patch within its control hull. Use
 * the center displacement and chart chords to find possible separating
 * directions, then prove strict separation of the original controls. */
static bool spline_control_hulls_clear(const RationalBSplineSurface &first,
                                       const RationalBSplineSurface &second,
                                       Vec3 centers,
                                       double pad,
                                       size_t &work)
{
  const auto chord_normal = [](const RationalBSplineSurface &spline) {
    const Vec3 corner = spline.poles.front();
    const Vec3 u = spline.poles[spline.u_count - 1] - corner;
    const Vec3 v = spline.poles[(spline.v_count - 1) * spline.u_count] - corner;
    return cross(u, v);
  };
  const size_t count = first.poles.size() + second.poles.size();
  for (Vec3 axis : {centers, chord_normal(first), chord_normal(second)}) {
    if (count > work / 2) {
      return false;
    }
    if (!finite(axis) || axis == Vec3{}) {
      continue;
    }
    const auto project_bounds = [&](const RationalBSplineSurface &spline) {
      long double low = INFINITY, high = -INFINITY;
      for (Vec3 pole : spline.poles) {
        const long double projected = (long double)axis.x * pole.x +
                                      (long double)axis.y * pole.y +
                                      (long double)axis.z * pole.z;
        low = std::min(low, projected);
        high = std::max(high, projected);
      }
      return std::pair{low, high};
    };
    work -= count;
    const auto a = project_bounds(first), b = project_bounds(second);
    const bool forward = a.second < b.first;
    if (!forward && !(b.second < a.first)) {
      continue;
    }
    const long double center = forward ? std::midpoint(a.second, b.first) :
                                         std::midpoint(b.second, a.first);
    const long double max_axis = std::max({std::abs(axis.x), std::abs(axis.y), std::abs(axis.z)});
    // Allow for stored border correspondence on either side of the plane.
    const long double margin = 4 * max_axis * pad;
    const double lower = std::nextafter(double(center - margin), -INFINITY);
    const double upper = std::nextafter(double(center + margin), INFINITY);
    if (!std::isfinite(lower) || !std::isfinite(upper)) {
      continue;
    }
    const auto strict = [&](const RationalBSplineSurface &spline, bool positive) {
      const double offset = positive ? upper : lower;
      return std::ranges::all_of(spline.poles, [&](Vec3 pole) {
        --work;
        const auto sign = detail::exact::product_sum_sign(
            {{axis.x, pole.x}, {axis.y, pole.y}, {axis.z, pole.z}, {-offset}});
        return sign == (positive ? 1 : -1);
      });
    };
    if (strict(first, !forward) && strict(second, forward)) {
      return true;
    }
  }
  return false;
}

std::optional<std::vector<CavityShellOwner>> classify_cavity_shell_owners(
    const Model &model,
    std::span<const std::vector<Id>> shells,
    size_t fixed_roots,
    std::string *error)
try {
  if (shells.size() > 32 || fixed_roots > shells.size()) {
    throw std::runtime_error("Too many native shells to verify cavity ownership");
  }
  size_t face_count = 0;
  for (const auto &shell : shells) {
    if (shell.size() > 4096 - face_count) {
      throw std::runtime_error("Too many native faces to verify cavity ownership");
    }
    face_count += shell.size();
  }
  const IdIndex<Face> faces(model.faces);
  const IdIndex<Edge> edges(model.edges);
  const IdIndex<Curve> curves(model.curves);
  const IdIndex<Surface> surfaces(model.surfaces);
  const double inf = std::numeric_limits<double>::infinity();
  const SurfaceBounds empty{{inf, inf, inf}, {-inf, -inf, -inf}};
  struct Shell {
    std::vector<Id> faces;
    std::vector<SurfaceBounds> face_bounds;
    SurfaceBounds bounds;
    SurfaceBounds witness;
    SurfaceBounds witnessed_extremes;
    std::vector<std::pair<size_t, SurfaceBounds>> spline_borders;
    double tolerance = 1e-9;
    bool has_bounds = false;
    std::optional<int> orientation;
    bool checked_orientation = false;
  };
  const auto boxes_disjoint = [](const SurfaceBounds &a, const SurfaceBounds &b) {
    for (int axis = 0; axis < 3; ++axis) {
      if (a.max[axis] < b.min[axis] || b.max[axis] < a.min[axis]) {
        return true;
      }
    }
    return false;
  };
  const bool use_coarse_bounds = fixed_roots != 0;
  const auto proves_no_cavity_owners = [&]() {
    /* Positive-weight spline geometry stays in the hull of its authored poles.
     * Use those enclosures only to rule out possible ownership. */
    const auto include_poles = [&](SurfaceBounds &box, const auto &poles) {
      for (const Vec3 pole : poles) {
        include_bounds(box, {pole, pole});
      }
    };
    std::vector<SurfaceBounds> root_bounds;
    root_bounds.reserve(fixed_roots);
    for (const auto &root : shells.first(fixed_roots)) {
      if (root.empty()) {
        return false;
      }
      SurfaceBounds box = empty;
      for (Id id : root) {
        const Face &face = *faces.at(id);
        const Surface &support = *surfaces.at(face.surface);
        if (support.kind == SurfaceKind::BSpline && support.spline &&
            validate_spline(*support.spline))
        {
          include_poles(box, support.spline->poles);
        }
        else if (support.kind != SurfaceKind::Plane) {
          return false;
        }
        const auto include_border = [&](const auto &loop) {
          for (const Coedge &use : loop) {
            const Edge &edge = *edges.at(use.edge);
            const Curve &curve = *curves.at(edge.curve);
            if (!std::isfinite(use.parameter_tolerance) || use.parameter_tolerance < 0) {
              return false;
            }
            SurfaceBounds border = empty;
            if (curve.kind == CurveKind::BSpline) {
              const auto domain = curve.spline ? spline_domain(*curve.spline) : std::nullopt;
              const auto [low, high] = std::minmax(edge.start, edge.end);
              if (!domain || !(domain->min <= low && high <= domain->max) || low == high) {
                return false;
              }
              include_poles(border, curve.spline->poles);
            }
            else {
              const auto bounds = bound_curve(curve, edge.start, edge.end);
              if (!bounds) {
                return false;
              }
              border = *bounds;
            }
            include_bounds(box, padded_box(border, use.parameter_tolerance));
          }
          return true;
        };
        if (face.outer.empty() || !include_border(face.outer) ||
            !std::ranges::all_of(face.holes, include_border))
        {
          return false;
        }
      }
      box = padded_box(box, 0);
      if (!finite(box.min) || !finite(box.max)) {
        return false;
      }
      root_bounds.push_back(box);
    }

    // A cavity must lie wholly inside its owner. A boundary point proved outside
    // the owner's bounds rules out that owner even if the boxes overlap.
    for (const auto &candidate : shells.subspan(fixed_roots)) {
      std::array<bool, 32> excluded{};
      size_t possible_owners = root_bounds.size();
      size_t remaining_witnesses = 64;
      for (Id id : candidate) {
        for (const Coedge &use : faces.at(id)->outer) {
          if (remaining_witnesses == 0) {
            return false;
          }
          --remaining_witnesses;
          const Edge &edge = *edges.at(use.edge);
          const double parameter = use.reversed ? edge.end : edge.start;
          const auto point = bound_curve(*curves.at(edge.curve), parameter, parameter);
          if (!point) {
            return false;
          }
          for (size_t i = 0; i < root_bounds.size(); ++i) {
            if (!excluded[i] && boxes_disjoint(*point, root_bounds[i])) {
              excluded[i] = true;
              --possible_owners;
            }
          }
          if (possible_owners == 0) {
            break;
          }
        }
        if (possible_owners == 0) {
          break;
        }
      }
      if (possible_owners != 0) {
        return false;
      }
    }
    return true;
  };
  const auto independent_shells = [&]() {
    std::vector<CavityShellOwner> owners;
    owners.reserve(shells.size());
    for (size_t i = 0; i < shells.size(); ++i) {
      owners.push_back({i, std::nullopt});
    }
    return owners;
  };
  if (use_coarse_bounds && fixed_roots < shells.size() && proves_no_cavity_owners()) {
    return independent_shells();
  }
  std::vector<Shell> geometry;
  geometry.reserve(shells.size());
  for (const std::vector<Id> &component : shells) {
    Shell &shell = geometry.emplace_back();
    shell.bounds = shell.witnessed_extremes = empty;
    shell.faces = component;
    if (component.empty() || !std::ranges::all_of(component, [&](Id id) {
          const Surface &support = *surfaces.at(faces.at(id)->surface);
          return support.kind == SurfaceKind::Plane || support.kind == SurfaceKind::BSpline ||
                 as_affine_quadric(model, support).has_value();
        }))
    {
      continue;
    }
    const auto trimmed_bounds = use_coarse_bounds ?
                                    std::vector<std::optional<SurfaceBounds>>{} :
                                    bound_trimmed_spline_faces(model, component);
    for (size_t index = 0; index < component.size(); ++index) {
      const Id id = component[index];
      const Face &face = *faces.at(id);
      const Surface &support = *surfaces.at(face.surface);
      std::optional<SurfaceBounds> spline_bounds;
      SurfaceBounds bounds = empty;
      if (support.kind == SurfaceKind::BSpline) {
        auto box = use_coarse_bounds ? std::nullopt : trimmed_bounds[index];
        if (!box) {
          const auto domain = spline_domain(*support.spline);
          if (domain) {
            box = bound_surface(*support.spline,
                                       {{(*domain)[0].min, (*domain)[1].min},
                                        {(*domain)[0].max, (*domain)[1].max}});
          }
        }
        if (!box && use_coarse_bounds) {
          // A trim can have usable bounds even when the full support is too wide.
          box = bound_trimmed_spline_faces(model, std::span(&id, 1)).front();
        }
        if (!box) {
          throw std::runtime_error("Could not bound a native shell for cavity ownership");
        }
        spline_bounds = *box;
      }
      const auto add_loop = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          const Edge &edge = *edges.at(use.edge);
          auto box = bound_curve(*curves.at(edge.curve), edge.start, edge.end);
          if (!box) {
            throw std::runtime_error("Could not bound a native shell border for cavity ownership");
          }
          shell.tolerance = std::max(shell.tolerance, use.parameter_tolerance);
          for (int axis = 0; axis < 3; ++axis) {
            box->min[axis] = std::nextafter(box->min[axis] - use.parameter_tolerance, -inf);
            box->max[axis] = std::nextafter(box->max[axis] + use.parameter_tolerance, inf);
            if (use_coarse_bounds) {
              // An edge's upper bound caps the shell's minimum from above,
              // and its lower bound caps the shell's maximum from below.
              shell.witnessed_extremes.min[axis] = std::min(shell.witnessed_extremes.min[axis],
                                                            box->max[axis]);
              shell.witnessed_extremes.max[axis] = std::max(shell.witnessed_extremes.max[axis],
                                                            box->min[axis]);
            }
          }
          include_bounds(bounds, *box);
        }
      };
      add_loop(face.outer);
      for (const auto &hole : face.holes) {
        add_loop(hole);
      }
      if (spline_bounds) {
        if (use_coarse_bounds) {
          shell.spline_borders.emplace_back(index, bounds);
        }
        include_bounds(bounds, *spline_bounds);
      }
      if (const auto quadric = as_affine_quadric(model, support)) {
        const auto bound = bound_quadric_shell_face(*quadric, bounds);
        if (!bound) {
          break;
        }
        include_bounds(bounds, *bound);
      }
      shell.face_bounds.push_back(bounds);
      include_bounds(shell.bounds, bounds);
    }
    if (shell.face_bounds.size() != shell.faces.size() ||
        faces.at(shell.faces.front())->outer.empty())
    {
      continue;
    }
    const Edge &start = *edges.at(faces.at(shell.faces.front())->outer.front().edge);
    const auto witness = bound_curve(*curves.at(start.curve), start.start, start.start);
    if (!witness) {
      throw std::runtime_error("Could not enclose a point on a native shell");
    }
    shell.witness = *witness;
    include_bounds(shell.bounds, shell.witness);
    shell.has_bounds = true;
  }
  if (use_coarse_bounds) {
    const auto roots = std::span(geometry).first(fixed_roots);
    const auto could_be_enclosed = [&](const Shell &inner) {
      if (!inner.has_bounds) {
        return false;
      }
      return std::ranges::any_of(roots, [&](const Shell &outer) {
        if (!outer.has_bounds || boxes_disjoint(outer.bounds, inner.bounds)) {
          return false;
        }
        for (int axis = 0; axis < 3; ++axis) {
          if (inner.witnessed_extremes.min[axis] < outer.bounds.min[axis] ||
              outer.bounds.max[axis] < inner.witnessed_extremes.max[axis])
          {
            return false;
          }
        }
        return true;
      });
    };
    if (std::ranges::none_of(std::span(geometry).subspan(fixed_roots), could_be_enclosed)) {
      // An unselected shell can first acquire an owner only among the fixed
      // roots. With none able to do so, all components remain separate.
      return independent_shells();
    }
    for (Shell &shell : geometry) {
      if (!shell.has_bounds || shell.spline_borders.empty()) {
        continue;
      }
      const auto refined = bound_trimmed_spline_faces(model, shell.faces);
      for (auto &[index, border] : shell.spline_borders) {
        if (refined[index]) {
          include_bounds(border, *refined[index]);
          shell.face_bounds[index] = border;
        }
      }
      shell.bounds = shell.witness;
      for (const auto &box : shell.face_bounds) {
        include_bounds(shell.bounds, box);
      }
    }
  }

  const auto orientation = [&](Shell &shell) {
    if (!shell.checked_orientation) {
      shell.orientation = classify_shell_orientation(model, shell.faces);
      shell.checked_orientation = true;
    }
    return shell.orientation;
  };
  size_t plane_work = 262144;
  const auto clears_plane = [&](const Shell &inner,
                                const Surface &plane,
                                double pad,
                                std::span<const Id> considered_faces) {
    int side = 0;
    const auto box_in_halfspace = [&](const SurfaceBounds &bounds) {
      const int sign = strict_plane_box_side(plane, padded_box(bounds, pad), plane_work);
      if (sign == 0 || (side != 0 && sign != side)) {
        return false;
      }
      side = sign;
      return true;
    };
    if (!box_in_halfspace(inner.witness)) {
      return false;
    }
    // A planar face reaches projection extrema on its border. For a
    // positive-weight spline, its control hull encloses the whole support.
    const auto poles_in_halfspace = [&](const auto &poles) {
      return std::ranges::all_of(poles, [&](Vec3 p) { return box_in_halfspace({p, p}); });
    };
    const auto loop_in_halfspace = [&](const std::vector<Coedge> &loop) {
      return std::ranges::all_of(loop, [&](const Coedge &use) {
        const Edge &edge = *edges.at(use.edge);
        const Curve &curve = *curves.at(edge.curve);
        if (curve.kind == CurveKind::BSpline) {
          return poles_in_halfspace(curve.spline->poles);
        }
        const auto first = bound_curve(curve, edge.start, edge.start);
        const auto last = bound_curve(curve, edge.end, edge.end);
        return curve.kind == CurveKind::Line && first && last &&
               box_in_halfspace(*first) && box_in_halfspace(*last);
      });
    };
    return std::ranges::all_of(considered_faces, [&](Id id) {
      const Face &face = *faces.at(id);
      const Surface &support = *surfaces.at(face.surface);
      if (support.kind == SurfaceKind::BSpline) {
        return poles_in_halfspace(support.spline->poles);
      }
      return support.kind == SurfaceKind::Plane && loop_in_halfspace(face.outer) &&
             std::ranges::all_of(face.holes, loop_in_halfspace);
    });
  };
  size_t quadric_work = 32768;
  const auto inside_quadric = [&](const Shell &inner, const Surface &quadric, double pad) {
    if (!quadric_contains_box(quadric, padded_box(inner.witness, pad))) {
      return false;
    }
    std::set<Id> visited_edges;
    const auto poles_inside = [&](const auto &poles) {
      return std::ranges::all_of(poles, [&](Vec3 point) {
        if (!quadric_work) {
          return false;
        }
        --quadric_work;
        return quadric_contains_box(quadric, padded_box({point, point}, pad));
      });
    };
    const auto loop_inside = [&](const std::vector<Coedge> &loop) {
      return std::ranges::all_of(loop, [&](const Coedge &use) {
        if (!visited_edges.insert(use.edge).second) {
          return true;
        }
        if (!quadric_work) {
          return false;
        }
        --quadric_work;
        const Edge &trim = *edges.at(use.edge);
        const Curve &value = *curves.at(trim.curve);
        return value.kind == CurveKind::BSpline ? poles_inside(value.spline->poles) :
                                                curve_in_open_quadric(value, trim, quadric, pad);
      });
    };
    return std::ranges::all_of(inner.faces, [&](Id id) {
      const Face &face = *faces.at(id);
      const Surface &support = *surfaces.at(face.surface);
      if (support.kind == SurfaceKind::BSpline) {
        return poles_inside(support.spline->poles);
      }
      const auto carrier = as_affine_quadric(model, support);
      // Every point of a bounded plane or cylindrical patch lies in a
      // segment joining two border points. The target interior is convex.
      return (support.kind == SurfaceKind::Plane ||
              (carrier && carrier->kind == SurfaceKind::Cylinder)) &&
             loop_inside(face.outer) && std::ranges::all_of(face.holes, loop_inside);
    });
  };
  std::map<Id, std::optional<Support>> prepared;
  std::map<Id, std::optional<detail::NativeProjectedPlaneTrim>> projected_planes;
  bool source_validated = false;
  size_t face_clearance_boxes = 262144;
  size_t face_clearance_trims = 2097152;
  size_t hull_work = 131072;
  const auto spline_face = [&](Id id) -> const Support * {
    auto [at, fresh] = prepared.try_emplace(id);
    if (fresh) {
      try {
        at->second = support_for(model, *faces.at(id), &source_validated, nullptr, true);
      }
      catch (const std::runtime_error &) {
        // An unsupported chart cannot certify separation.
      }
    }
    return at->second ? &*at->second : nullptr;
  };
  const auto projected_plane = [&](Id id, const Surface &plane, size_t &work) {
    const auto [entry, fresh] = projected_planes.try_emplace(id);
    if (fresh) {
      entry->second = detail::prepare_projected_plane_trim(
          model, *faces.at(id), plane, 1e-9, work);
    }
    return entry->second ? &*entry->second : nullptr;
  };
  const auto outside_projected_trim = [](const detail::NativeProjectedPlaneTrim &plane,
                                         const SurfaceBounds &box,
                                         size_t &work) {
    if (!work) {
      return false;
    }
    const auto [x, y] = plane.axes;
    const auto location = plane.classifier.classify_enclosure(
        {box.min[x], box.min[y]}, {box.max[x], box.max[y]}, work);
    work -= std::min(work, std::max<size_t>(1, location.visited));
    return location.status == UVArrangementStatus::Success && !location.inside;
  };
  const auto planar_trims_clear = [&](const Surface &first_support,
                                      const detail::NativeProjectedPlaneTrim &first,
                                      const SurfaceBounds &first_box,
                                      const Surface &second_support,
                                      const detail::NativeProjectedPlaneTrim &second,
                                      const SurfaceBounds &second_box,
                                      size_t &boxes,
                                      size_t &trims) {
    SurfaceBounds overlap;
    for (int axis = 0; axis < 3; ++axis) {
      overlap.min[axis] = std::max(first_box.min[axis], second_box.min[axis]);
      overlap.max[axis] = std::min(first_box.max[axis], second_box.max[axis]);
      if (overlap.min[axis] > overlap.max[axis]) {
        return true;
      }
    }
    // A common point must lie on both supports and project into both finite
    // trims. Each trim can use its own world-coordinate projection.
    std::vector<SurfaceBounds> pending{overlap};
    while (!pending.empty() && boxes && trims) {
      --boxes;
      const SurfaceBounds cell = pending.back();
      pending.pop_back();
      if (strict_plane_box_side(first_support, cell, plane_work) ||
          strict_plane_box_side(second_support, cell, plane_work) ||
          outside_projected_trim(first, cell, trims) ||
          outside_projected_trim(second, cell, trims))
      {
        continue;
      }
      int axis = 0;
      for (int candidate = 1; candidate < 3; ++candidate) {
        if (cell.max[candidate] - cell.min[candidate] > cell.max[axis] - cell.min[axis]) {
          axis = candidate;
        }
      }
      const double mid = std::midpoint(cell.min[axis], cell.max[axis]);
      if (!(cell.min[axis] < mid && mid < cell.max[axis])) {
        return false;
      }
      SurfaceBounds low = cell, high = cell;
      low.max[axis] = high.min[axis] = mid;
      pending.push_back(high);
      pending.push_back(low);
    }
    return pending.empty();
  };
  const auto finite_faces_clear = [&](Id first,
                                      const SurfaceBounds &first_box,
                                      Id second,
                                      const SurfaceBounds &second_box,
                                      double pad) {
    const auto &first_support = *surfaces.at(faces.at(first)->surface);
    const auto &second_support = *surfaces.at(faces.at(second)->surface);
    const bool planes = first_support.kind == SurfaceKind::Plane &&
                        second_support.kind == SurfaceKind::Plane;
    if (planes && (strict_plane_box_side(first_support, second_box, plane_work) ||
                   strict_plane_box_side(second_support, first_box, plane_work)))
    {
      return true;
    }
    if (!face_clearance_boxes || face_clearance_trims < 8) {
      return false;
    }
    const size_t box_limit = std::min(face_clearance_boxes, size_t(16384));
    const size_t trim_limit = std::min(face_clearance_trims, size_t(131072));
    size_t boxes = box_limit, trims = trim_limit;
    bool clear = false;
    if (planes) {
      const auto *first_trim = projected_plane(first, first_support, trims);
      const auto *second_trim = projected_plane(second, second_support, trims);
      clear = first_trim && second_trim &&
              planar_trims_clear(first_support, *first_trim, first_box,
                                 second_support, *second_trim, second_box, boxes, trims);
    }
    else if (first_support.kind == SurfaceKind::BSpline &&
             second_support.kind == SurfaceKind::BSpline)
    {
      Vec3 centers;
      for (int axis = 0; axis < 3; ++axis) {
        centers[axis] = std::midpoint(second_box.min[axis], second_box.max[axis]) -
                        std::midpoint(first_box.min[axis], first_box.max[axis]);
      }
      if (spline_control_hulls_clear(
              *first_support.spline, *second_support.spline, centers, pad, hull_work))
      {
        return true;
      }
      const Support *first_trim = spline_face(first), *second_trim = spline_face(second);
      if (!first_trim || !first_trim->spline_chart || !first_trim->uv_trim ||
          !second_trim || !second_trim->spline_chart || !second_trim->uv_trim)
      {
        return false;
      }
      const auto proof = detail::certify_trimmed_surface_clearance(
          {{{first_support, *first_trim->spline_chart},
            {second_support, *second_trim->spline_chart}}},
          {&*first_trim->uv_trim, &*second_trim->uv_trim},
          {boxes, 1, 64},
          trims);
      clear = proof.status == SurfacePatchCoverageStatus::Complete;
      boxes -= proof.visited;
    }
    else {
      const bool first_is_spline = first_support.kind == SurfaceKind::BSpline &&
                                   second_support.kind == SurfaceKind::Plane;
      const bool second_is_spline = second_support.kind == SurfaceKind::BSpline &&
                                    first_support.kind == SurfaceKind::Plane;
      if (!first_is_spline && !second_is_spline) {
        return false;
      }
      const auto &plane = first_is_spline ? second_support : first_support;
      const auto &spline = first_is_spline ? first_support : second_support;
      const auto &plane_bounds = first_is_spline ? second_box : first_box;
      const auto projection = detail::planar_projection(plane);
      const Support *cached = spline_face(first_is_spline ? first : second);
      if (!projection || !cached || !cached->spline_chart || !cached->uv_trim) {
        return false;
      }
      const Id plane_id = first_is_spline ? second : first;
      const auto *region = projected_plane(plane_id, plane, trims);
      const auto [x, y] = region ? region->axes : std::array{projection->x, projection->y};
      const SurfaceDomain projected{{plane_bounds.min[x], plane_bounds.min[y]},
                                    {plane_bounds.max[x], plane_bounds.max[y]}};
      clear = detail::certify_spline_plane_clearance(
          *spline.spline, *cached->spline_chart, &*cached->uv_trim, plane,
          {{x, y}, projected, region ? &region->classifier : nullptr}, boxes, trims);
    }
    face_clearance_boxes -= box_limit - boxes;
    face_clearance_trims -= trim_limit - trims;
    return clear;
  };
  const auto shell_clears_face = [&](const Shell &inner, Id target, const SurfaceBounds &target_box,
                                     double pad) {
    const auto &support = *surfaces.at(faces.at(target)->surface);
    const auto witness = padded_box(inner.witness, pad);
    if (!boxes_disjoint(witness, target_box)) {
      if (support.kind == SurfaceKind::Plane) {
        if (!strict_plane_box_side(support, witness, plane_work)) {
          const auto *trim = projected_plane(target, support, face_clearance_trims);
          if (!trim) {
            return false;
          }
          if (!outside_projected_trim(*trim, witness, face_clearance_trims)) {
            return false;
          }
        }
      }
      else if (support.kind == SurfaceKind::BSpline) {
        const Support *cached = spline_face(target);
        Vec3 center;
        double halfwidth = 0;
        for (int axis = 0; axis < 3; ++axis) {
          center[axis] = std::midpoint(witness.min[axis], witness.max[axis]);
          halfwidth = std::max({halfwidth, center[axis] - witness.min[axis],
                                witness.max[axis] - center[axis]});
        }
        if (!cached || !cached->spline_chart || !cached->spline_bounds ||
            !spline_point_clear(*cached, center, std::nextafter(halfwidth, INFINITY),
                               face_clearance_boxes))
        {
          return false;
        }
      }
      else {
        const auto quadric = as_affine_quadric(model, support);
        if (!quadric || !quadric_clears_box(*quadric, witness)) {
          return false;
        }
      }
    }
    for (size_t f = 0; f < inner.faces.size(); ++f) {
      if (boxes_disjoint(inner.face_bounds[f], target_box) ||
          (support.kind == SurfaceKind::Plane &&
           clears_plane(inner, support, pad, std::span(&inner.faces[f], 1))))
      {
        continue;
      }
      if (!finite_faces_clear(inner.faces[f], inner.face_bounds[f], target, target_box, pad)) {
        return false;
      }
    }
    return true;
  };
  const auto boundaries_clear = [&](const Shell &inner, const Shell &outer, double pad) {
    const SurfaceBounds expanded = padded_box(inner.bounds, pad);
    for (size_t f = 0; f < outer.faces.size(); ++f) {
      if (boxes_disjoint(inner.bounds, outer.face_bounds[f])) {
        continue;
      }
      const Surface &support = *surfaces.at(faces.at(outer.faces[f])->surface);
      const auto quadric = as_affine_quadric(model, support);
      if ((support.kind != SurfaceKind::Plane ||
           !clears_plane(inner, support, pad, inner.faces)) &&
          (!quadric || (!quadric_clears_box(*quadric, expanded) &&
                        !inside_quadric(inner, *quadric, pad))) &&
          !shell_clears_face(inner, outer.faces[f], outer.face_bounds[f], pad))
      {
        return false;
      }
    }
    return true;
  };
  const auto witness_position = [](const Shell &shell) {
    return Vec3{std::midpoint(shell.witness.min.x, shell.witness.max.x),
                std::midpoint(shell.witness.min.y, shell.witness.max.y),
                std::midpoint(shell.witness.min.z, shell.witness.max.z)};
  };
  const auto cavities_separate = [&](const Shell &first, const Shell &second) {
    if (boxes_disjoint(first.bounds, second.bounds)) {
      return true;
    }
    // Disjoint shell boundaries can also be nested. Establish that each
    // connected boundary has a witness on the exterior of the other.
    const double pad = std::nextafter(first.tolerance + second.tolerance, inf);
    return boundaries_clear(first, second, pad) && boundaries_clear(second, first, pad) &&
           classify_body_point(model, second.faces, witness_position(first)) ==
               PointClassification::Outside &&
           classify_body_point(model, first.faces, witness_position(second)) ==
               PointClassification::Outside;
  };
  std::vector<CavityShellOwner> result;
  result.reserve(shells.size());
  for (size_t inner_index = 0; inner_index < geometry.size(); ++inner_index) {
    Shell &inner = geometry[inner_index];
    size_t owner = inner_index;
    bool unresolved_candidate = false;
    for (size_t outer_index = 0; outer_index < geometry.size(); ++outer_index) {
      if (!inner.has_bounds || inner_index < fixed_roots ||
          (fixed_roots && outer_index >= fixed_roots && owner == inner_index))
      {
        break;
      }
      Shell &outer = geometry[outer_index];
      bool enclosed = outer.has_bounds;
      for (int axis = 0; axis < 3; ++axis) {
        enclosed &= outer.bounds.min[axis] < inner.bounds.min[axis] &&
                    inner.bounds.max[axis] < outer.bounds.max[axis];
      }
      if (!enclosed) {
        continue;
      }
      const auto inner_sense = orientation(inner);
      const auto outer_sense = orientation(outer);
      if (!inner_sense || !outer_sense || inner_sense == outer_sense) {
        continue;
      }
      const double pad = std::nextafter(inner.tolerance + outer.tolerance, inf);
      if (!boundaries_clear(inner, outer, pad)) {
        unresolved_candidate |= outer_index < fixed_roots;
        continue;
      }
      // Each outer face clears the inner shell and the small enclosure around
      // its first boundary point. That enclosed point certifies the shell's side.
      const auto membership = classify_body_point(model, outer.faces, witness_position(inner));
      if (membership != PointClassification::Inside) {
        unresolved_candidate |= outer_index < fixed_roots &&
                                membership != PointClassification::Outside;
        continue;
      }
      if (owner != inner_index) {
        throw std::runtime_error("The selected native cavity has more than one possible owner");
      }
      owner = outer_index;
    }
    if (owner == inner_index && unresolved_candidate) {
      throw std::runtime_error("Could not verify whether an enclosed shell is a native cavity");
    }
    if (owner != inner_index) {
      for (size_t prior = 0; prior < result.size(); ++prior) {
        if (prior != owner && result[prior].index == owner &&
            !cavities_separate(geometry[prior], inner))
        {
          throw std::runtime_error("Could not establish that the selected native cavities are separate");
        }
      }
    }
    result.push_back({owner, std::nullopt});
  }
  for (size_t index = 0; index < result.size(); ++index) {
    CavityShellOwner &shell = result[index];
    if (result[shell.index].index != shell.index) {
      throw std::runtime_error("Could not establish ownership of nested native cavities");
    }
    shell.orientation = geometry[index].orientation;
  }
  return result;
}
catch (const std::exception &exception) {
  if (error) {
    *error = exception.what();
  }
  return {};
}

}  // namespace blender::solid
