/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_spline.hh"
#include "spline_sampling.hh"

#include "BLI_array.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace blender::solid {
namespace {

bool fail(std::string *error, const char *message)
{
  if (error) {
    *error = message;
  }
  return false;
}

bool finite(const Vec3 p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool validate_axis(const int degree,
                   const std::vector<double> &knots,
                   const size_t count,
                   std::string *error)
{
  if (degree < 1 || size_t(degree) >= count) {
    return fail(error, "Spline degree must be positive and smaller than its pole count");
  }
  const size_t order = size_t(degree) + 1;
  if (count > std::numeric_limits<size_t>::max() - order || knots.size() != count + order) {
    return fail(error, "Spline expanded knot count must equal pole count plus degree plus one");
  }
  for (size_t i = 0; i < knots.size(); ++i) {
    if (!std::isfinite(knots[i]) || (i && knots[i] < knots[i - 1])) {
      return fail(error, "Spline knots must be finite and nondecreasing");
    }
  }
  const double low = knots[size_t(degree)], high = knots[count];
  if (!(low < high)) {
    return fail(error, "Spline active knot domain must contain a nonempty span");
  }
  for (size_t first = 0; first < knots.size();) {
    size_t last = first + 1;
    while (last < knots.size() && knots[last] == knots[first]) {
      ++last;
    }
    const bool interior = knots[first] > low && knots[first] < high;
    if (last - first > (interior ? size_t(degree) : order)) {
      return fail(error, "Spline knot multiplicity exceeds its continuous spline degree limit");
    }
    first = last;
  }
  return true;
}

bool validate_poles(const std::vector<Vec3> &poles,
                    const std::vector<double> &weights,
                    std::string *error)
{
  if (poles.size() != weights.size()) {
    return fail(error, "Spline requires one positive weight for every pole");
  }
  for (size_t i = 0; i < poles.size(); ++i) {
    if (!finite(poles[i]) || !std::isfinite(weights[i]) || !(weights[i] > 0)) {
      return fail(error, "Spline poles must be finite and weights finite and positive");
    }
  }
  return true;
}

struct Basis {
  size_t first;
  Array<long double, 8> values, derivatives;

  Basis(const size_t start, const size_t size) : first(start), values(size), derivatives(size) {}
};

/* Keep the short recurrence bounds constant on linear, quadratic and cubic spans. */
template<size_t Degree = 0>
std::optional<Basis> span_basis(const std::vector<double> &knots,
                                const size_t span,
                                const size_t degree,
                                const double parameter)
{
  const size_t p = Degree ? Degree : degree;
  std::optional<Basis> result(std::in_place, span - p, p + 1);
  auto &values = result->values;
  auto &derivatives = result->derivatives;
  Array<long double, 8> left(p + 1), right(p + 1);
  values[0] = 1;
  const auto advance = [&](size_t j) {
    left[j] = static_cast<long double>(parameter) - knots[span + 1 - j];
    right[j] = static_cast<long double>(knots[span + j]) - parameter;
    long double saved = 0;
    for (size_t r = 0; r < j; ++r) {
      const long double denominator = right[r + 1] + left[j - r];
      const long double term = denominator == 0 ? 0 : values[r] / denominator;
      values[r] = saved + right[r + 1] * term;
      saved = left[j - r] * term;
    }
    values[j] = saved;
  };
  for (size_t j = 1; j < p; ++j) {
    advance(j);
  }
  // The derivative uses the degree-(p-1) values already computed by the recurrence.
  // Adjacent derivatives use the same quotient with opposite signs.
  long double previous = 0;
  for (size_t j = 0; j < p; ++j) {
    const size_t i = result->first + j + 1;
    const long double denominator = static_cast<long double>(knots[i + p]) - knots[i];
    const long double term = denominator != 0 ? p * values[j] / denominator : 0;
    derivatives[j] = previous - term;
    previous = term;
  }
  derivatives[p] = previous;
  advance(p);
  return result;
}

/* Independently implemented Cox-de Boor recurrence and the derivative identity
 * N'_(i,p) = p*N_(i,p-1)/(U_(i+p)-U_i)
 *            - p*N_(i+1,p-1)/(U_(i+p+1)-U_(i+1)).
 * No OCCT implementation or runtime is used. Extended intermediates and a local
 * common weight scale avoid unnecessary overflow/underflow in homogeneous sums. */
std::optional<Basis> basis(const std::vector<double> &knots,
                           const size_t count,
                           const int degree,
                           const double parameter,
                           std::string *error)
{
  const size_t p = size_t(degree);
  if (!std::isfinite(parameter) || parameter < knots[p] || parameter > knots[count]) {
    fail(error, "Spline parameter must be finite and inside the active knot domain");
    return {};
  }
  size_t span;
  if (parameter == knots[count]) {
    // The active endpoint may be repeated in a non-clamped knot vector too.
    span = size_t(std::lower_bound(knots.begin() + p, knots.begin() + count + 1, parameter) -
                  knots.begin()) - 1;
  }
  else {
    span = size_t(std::upper_bound(knots.begin() + p, knots.begin() + count + 1, parameter) -
                  knots.begin()) - 1;
  }
  switch (p) {
    case 1:
      return span_basis<1>(knots, span, p, parameter);
    case 2:
      return span_basis<2>(knots, span, p, parameter);
    case 3:
      return span_basis<3>(knots, span, p, parameter);
    default:
      return span_basis(knots, span, p, parameter);
  }
}

/* A curve has only one parameter. Keep the unused second derivative direction zero. */
template<bool IsSurface> struct Homogeneous {
  std::array<long double, 3> point{}, du{}, dv{};
  long double weight = 0, u_weight = 0, v_weight = 0;

  void add(const Vec3 pole,
           const long double w,
           const long double value,
           const long double u_value,
           const long double v_value = 0)
  {
    weight += w * value;
    u_weight += w * u_value;
    if constexpr (IsSurface) {
      v_weight += w * v_value;
    }
    for (int i = 0; i < 3; ++i) {
      point[i] += w * value * pole[i];
      du[i] += w * u_value * pole[i];
      if constexpr (IsSurface) {
        dv[i] += w * v_value * pole[i];
      }
    }
  }

  std::optional<SplineSurfaceSample> sample(std::string *error) const
  {
    if (!(weight > 0) || !std::isfinite(weight)) {
      fail(error, "Spline homogeneous denominator is not finite and positive");
      return {};
    }
    SplineSurfaceSample result{};
    for (int i = 0; i < 3; ++i) {
      const long double position = point[i] / weight;
      result.position[i] = double(position);
      result.u_derivative[i] = double((du[i] - position * u_weight) / weight);
      if constexpr (IsSurface) {
        result.v_derivative[i] = double((dv[i] - position * v_weight) / weight);
      }
    }
    if (!finite(result.position) || !finite(result.u_derivative) || !finite(result.v_derivative)) {
      fail(error, "Spline evaluation exceeds the finite result range");
      return {};
    }
    return result;
  }
};

}  // namespace

bool validate_spline(const RationalBSplineCurve &spline, std::string *error)
{
  return validate_axis(spline.degree, spline.knots, spline.poles.size(), error) &&
         validate_poles(spline.poles, spline.weights, error);
}

bool validate_spline(const RationalBSplineSurface &spline, std::string *error)
{
  if (spline.u_count == 0 || spline.v_count == 0 ||
      spline.u_count > std::numeric_limits<size_t>::max() / spline.v_count ||
      spline.poles.size() != spline.u_count * spline.v_count)
  {
    return fail(error, "Spline surface pole count must match its nonempty tensor dimensions");
  }
  return validate_axis(spline.u_degree, spline.u_knots, spline.u_count, error) &&
         validate_axis(spline.v_degree, spline.v_knots, spline.v_count, error) &&
         validate_poles(spline.poles, spline.weights, error);
}

std::optional<SplineDomain> spline_domain(const RationalBSplineCurve &spline, std::string *error)
{
  if (!validate_spline(spline, error)) {
    return {};
  }
  return SplineDomain{spline.knots[size_t(spline.degree)], spline.knots[spline.poles.size()]};
}

std::optional<std::array<SplineDomain, 2>> spline_domain(const RationalBSplineSurface &spline,
                                                       std::string *error)
{
  if (!validate_spline(spline, error)) {
    return {};
  }
  return std::array<SplineDomain, 2>{
      SplineDomain{spline.u_knots[size_t(spline.u_degree)], spline.u_knots[spline.u_count]},
      SplineDomain{spline.v_knots[size_t(spline.v_degree)], spline.v_knots[spline.v_count]}};
}

std::optional<Vec3> collapsed_spline_boundary(const RationalBSplineSurface &spline,
                                              int fixed_axis,
                                              bool upper)
{
  const std::array count{spline.u_count, spline.v_count};
  const std::array degree{spline.u_degree, spline.v_degree};
  const auto &knots = fixed_axis == 0 ? spline.u_knots : spline.v_knots;
  const auto first_knot = knots.begin() + (upper ? count[fixed_axis] : 0);
  if (!std::all_of(first_knot, first_knot + degree[fixed_axis] + 1, [&](double knot) {
        return knot == *first_knot;
      }))
  {
    return std::nullopt;
  }
  const size_t station = upper ? count[fixed_axis] - 1 : 0;
  const size_t start = fixed_axis == 0 ? station : station * count[0];
  const size_t stride = fixed_axis == 0 ? count[0] : 1;
  const Vec3 point = spline.poles[start];
  for (size_t i = 1; i < count[1 - fixed_axis]; ++i) {
    if (spline.poles[start + i * stride] != point) {
      return std::nullopt;
    }
  }
  return point;
}

bool collapsed_spline_chart_join(const RationalBSplineSurface &spline,
                                 Vec3 first,
                                 Vec3 last,
                                 Vec3 position)
{
  const std::array domain{SplineDomain{spline.u_knots[spline.u_degree],
                                      spline.u_knots[spline.u_count]},
                          SplineDomain{spline.v_knots[spline.v_degree],
                                      spline.v_knots[spline.v_count]}};
  for (int fixed = 0; fixed < 2; ++fixed) {
    const int varying = 1 - fixed;
    const double value = first[fixed];
    const bool upper = value == domain[fixed].max;
    if (last[fixed] == value && (upper || value == domain[fixed].min) &&
        domain[varying].min <= std::min(first[varying], last[varying]) &&
        std::max(first[varying], last[varying]) <= domain[varying].max &&
        collapsed_spline_boundary(spline, fixed, upper) == position)
    {
      return true;
    }
  }
  return false;
}

std::optional<SplineCurveSample> evaluate_spline(const RationalBSplineCurve &spline,
                                                const double parameter,
                                                std::string *error)
{
  return detail::CurveSampler(spline, error).sample(parameter, error);
}

std::optional<SplineCurveSample> detail::CurveSampler::sample(
    double parameter, std::string *error) const
{
  if (!data_) {
    return {};
  }
  const auto &spline = *data_;
  const auto b = basis(spline.knots, spline.poles.size(), spline.degree, parameter, error);
  if (!b) {
    return {};
  }
  double scale = 0;
  for (size_t j = 0; j < b->values.size(); ++j) {
    scale = std::max(scale, spline.weights[b->first + j]);
  }
  Homogeneous<false> sum;
  for (size_t j = 0; j < b->values.size(); ++j) {
    const size_t i = b->first + j;
    sum.add(spline.poles[i],
            static_cast<long double>(spline.weights[i]) / scale,
            b->values[j],
            b->derivatives[j]);
  }
  const auto result = sum.sample(error);
  if (!result) {
    return {};
  }
  return SplineCurveSample{result->position, result->u_derivative};
}

std::optional<SplineSurfaceSample> evaluate_spline(const RationalBSplineSurface &spline,
                                                  const double u,
                                                  const double v,
                                                  std::string *error)
{
  return detail::SurfaceSampler(spline, error).sample(u, v, error);
}

std::optional<SplineSurfaceSample> detail::SurfaceSampler::sample(
    double u, double v, std::string *error) const
{
  if (!data_) {
    return {};
  }
  const auto &spline = *data_;
  const auto bu = basis(spline.u_knots, spline.u_count, spline.u_degree, u, error);
  if (!bu) {
    return {};
  }
  const auto bv = basis(spline.v_knots, spline.v_count, spline.v_degree, v, error);
  if (!bv) {
    return {};
  }
  double scale = 0;
  for (size_t j = 0; j < bv->values.size(); ++j) {
    for (size_t i = 0; i < bu->values.size(); ++i) {
      const size_t k = (bv->first + j) * spline.u_count + bu->first + i;
      scale = std::max(scale, spline.weights[k]);
    }
  }
  Homogeneous<true> sum;
  for (size_t j = 0; j < bv->values.size(); ++j) {
    for (size_t i = 0; i < bu->values.size(); ++i) {
      const size_t k = (bv->first + j) * spline.u_count + bu->first + i;
      sum.add(spline.poles[k],
              static_cast<long double>(spline.weights[k]) / scale,
              bu->values[i] * bv->values[j],
              bu->derivatives[i] * bv->values[j],
              bu->values[i] * bv->derivatives[j]);
    }
  }
  return sum.sample(error);
}

std::optional<RationalBSplineCurve> spline_isocurve(const RationalBSplineSurface &spline,
                                                   int fixed_axis,
                                                   double parameter,
                                                   std::string *error)
{
  if ((fixed_axis != 0 && fixed_axis != 1) || spline.u_degree > 32 || spline.v_degree > 32 ||
      !validate_spline(spline, error))
  {
    fail(error, "Isocurve needs a valid spline surface and an axis of 0 or 1");
    return {};
  }
  const bool fixed_u = fixed_axis == 0;
  const auto &fixed_knots = fixed_u ? spline.u_knots : spline.v_knots;
  const size_t fixed_count = fixed_u ? spline.u_count : spline.v_count;
  const int fixed_degree = fixed_u ? spline.u_degree : spline.v_degree;
  const auto values = basis(fixed_knots, fixed_count, fixed_degree, parameter, error);
  if (!values) {
    return {};
  }
  RationalBSplineCurve result;
  result.degree = fixed_u ? spline.v_degree : spline.u_degree;
  const size_t count = fixed_u ? spline.v_count : spline.u_count;
  if (count > 131072) {
    fail(error, "Isocurve exceeds its control point budget");
    return {};
  }
  result.knots = fixed_u ? spline.v_knots : spline.u_knots;
  auto index = [&](size_t along, size_t fixed) {
    return fixed_u ? along * spline.u_count + fixed : fixed * spline.u_count + along;
  };
  result.poles.reserve(count);
  result.weights.reserve(count);
  // At a clamped boundary the isocurve is already a row of the control net.
  // Keep that row verbatim so weight normalization cannot move an exact trim.
  const bool clamped_start = parameter == fixed_knots[fixed_degree] &&
                             parameter == fixed_knots.front();
  const bool clamped_end = parameter == fixed_knots[fixed_count] && parameter == fixed_knots.back();
  if (clamped_start || clamped_end) {
    const size_t fixed = clamped_start ? 0 : fixed_count - 1;
    for (size_t i = 0; i < count; ++i) {
      result.poles.push_back(spline.poles[index(i, fixed)]);
      result.weights.push_back(spline.weights[index(i, fixed)]);
    }
    if (error) error->clear();
    return result;
  }
  double scale = 0;
  for (size_t i = 0; i < count; ++i) {
    for (size_t j = 0; j < values->values.size(); ++j) {
      scale = std::max(scale, spline.weights[index(i, values->first + j)]);
    }
  }
  // A common binary scale keeps the relative weights exact when the
  // contraction itself is exact.
  scale = std::scalbn(1., std::ilogb(scale));
  for (size_t i = 0; i < count; ++i) {
    std::array<long double, 3> numerator{};
    long double denominator = 0;
    for (size_t j = 0; j < values->values.size(); ++j) {
      const size_t source = index(i, values->first + j);
      const long double weight = values->values[j] *
                                 (static_cast<long double>(spline.weights[source]) / scale);
      denominator += weight;
      for (int axis = 0; axis < 3; ++axis) {
        numerator[axis] += weight * spline.poles[source][axis];
      }
    }
    const Vec3 pole{double(numerator[0] / denominator),
                    double(numerator[1] / denominator),
                    double(numerator[2] / denominator)};
    const double weight = double(denominator);
    if (!finite(pole) || !std::isfinite(weight) || weight <= 0) {
      fail(error, "Isocurve control data exceeds finite coordinate or weight precision");
      return {};
    }
    result.poles.push_back(pole);
    result.weights.push_back(weight);
  }
  if (!validate_spline(result, error)) {
    return {};
  }
  if (error) {
    error->clear();
  }
  return result;
}

}  // namespace blender::solid
