/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_geometry.hh"
#include <cmath>
#include <initializer_list>
#include <limits>
#include <optional>
#include <vector>
#include <utility>

namespace blender::solid::detail::exact {
// Bounded expansion predicates retain the exact remainders of original double
// coefficients. Reject arithmetic outside their representable product range;
// never replace an uncertain endpoint incidence with a distance test.
/** Fused product and sum. Close cancellation on extended-precision formats that support
 * it can recover the exact residual directly from the stored significands. */
long double fused_product_sum(long double a, long double b, long double c);

using Expansion = std::vector<long double>;
inline bool add_exact(Expansion &sum, long double value)
{
  Expansion next;
  for (long double term : sum) {
    const long double s = value+term, virtual_term = s-value;
    const long double remainder = (value-(s-virtual_term))+(term-virtual_term);
    if (!std::isfinite(s) || !std::isfinite(virtual_term) || !std::isfinite(remainder))
      return false;
    if (remainder != 0) next.push_back(remainder);
    value = s;
  }
  if (value != 0 || next.empty()) next.push_back(value);
  if (next.size() > 256) return false;
  sum = std::move(next);
  return true;
}
inline bool accumulate_scaled(Expansion &sum, const Expansion &value, long double factor)
{
  const long double floor = std::ldexp(std::numeric_limits<long double>::min(),
      2*std::numeric_limits<long double>::digits+4);
  for (long double term : value) {
    const long double product = term*factor;
    if (!std::isfinite(product) || (term != 0 && factor != 0 && std::abs(product) < floor))
      return false;
    if (!add_exact(sum,fused_product_sum(term, factor, -product)) || !add_exact(sum,product)) return false;
  }
  return true;
}
inline std::optional<Expansion> product_sum(
    std::initializer_list<std::initializer_list<long double>> terms)
{
  Expansion sum;
  for (const auto &factors : terms) {
    Expansion product{1};
    for (long double factor : factors) {
      Expansion next;
      if (!accumulate_scaled(next,product,factor)) return {};
      product = std::move(next);
    }
    for (long double term : product) if (!add_exact(sum,term)) return {};
  }
  return sum;
}
inline std::optional<int> product_sum_sign(
    std::initializer_list<std::initializer_list<long double>> terms)
{
  const auto sum = product_sum(terms);
  if (!sum) return {};
  return sum->back() > 0 ? 1 : sum->back() < 0 ? -1 : 0;
}

/** Round a proved rational parameter to a finite double. Exact halfway ties
 * choose the lower parameter, independent of the witness's scale or sign. */
inline std::optional<double> rounded_ratio(const Expansion &numerator, const Expansion &denominator)
{
  if (numerator.empty() || denominator.empty() || denominator.back() == 0)
    return {};
  auto estimate = [](const Expansion &value) {
    long double sum = 0;
    for (long double term : value) sum += term;
    return sum;
  };
  auto compare_midpoint = [&](double a, double b) -> std::optional<int> {
    Expansion difference;
    if (!accumulate_scaled(difference,numerator,2) ||
        !accumulate_scaled(difference,denominator,-a) ||
        !accumulate_scaled(difference,denominator,-b))
      return {};
    const int sign = difference.back() > 0 ? 1 : difference.back() < 0 ? -1 : 0;
    return denominator.back() > 0 ? sign : -sign;
  };
  double value = double(estimate(numerator)/estimate(denominator));
  const double infinity = std::numeric_limits<double>::infinity();
  for (int attempt = 0; attempt < 16 && std::isfinite(value); ++attempt) {
    const double lower = std::nextafter(value,-infinity), upper = std::nextafter(value,infinity);
    if (!std::isfinite(lower) || !std::isfinite(upper)) break;
    const auto left = compare_midpoint(lower,value);
    if (!left) return {};
    if (*left <= 0) {
      value = lower;
      continue;
    }
    const auto right = compare_midpoint(value,upper);
    if (!right) return {};
    if (*right <= 0) return value == 0 ? 0.0 : value;
    value = upper;
  }
  return {};
}
// Three times the restricted cubic Bernstein ordinates, in endpoint/control
// pairs. Exact original power coefficients and trims; no rounded b-a or /3.
inline std::optional<std::array<Expansion,4>> cubic_bernstein_ordinates(
    const std::array<Expansion,4> &polynomial,double a,double b)
{
  if (!std::isfinite(a) || !std::isfinite(b) || a == b) return {};
  auto scaled = [](const Expansion &value,double factor) -> std::optional<Expansion> {
    Expansion out{0};
    if (!accumulate_scaled(out,value,factor)) return {};
    return out;
  };
  auto at = [&](double t,bool derivative) -> std::optional<Expansion> {
    auto value = scaled(polynomial[3],derivative ? 3 : 1);
    if (!value) return {};
    for (int i = 2; i >= (derivative ? 1 : 0); --i) {
      value = scaled(*value,t);
      if (!value || !accumulate_scaled(*value,polynomial[i],derivative ? i : 1)) return {};
    }
    return value;
  };
  std::array<Expansion,4> result;
  for (int end = 0; end < 2; ++end) {
    const double from = end ? b : a, to = end ? a : b;
    const auto value = at(from,false), derivative = at(from,true);
    if (!value || !derivative) return {};
    const auto endpoint = scaled(*value,3);
    if (!endpoint) return {};
    result[2*end] = *endpoint; result[2*end+1] = *endpoint;
    if (!accumulate_scaled(result[2*end+1],*derivative,to) ||
        !accumulate_scaled(result[2*end+1],*derivative,-from)) return {};
  }
  return result;
}
// Exact value of (u x v) dot (line.origin + line.u*t - plane.origin),
// evaluated from original coefficients without rounding the endpoint first.
inline std::optional<Expansion> line_plane_value(const Surface &plane, const Curve &line, double t)
{
  Expansion sum;
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3, k = (i+2)%3;
    const auto term = product_sum({
        {plane.u[j],plane.v[k],line.origin[i]},
        {-plane.u[k],plane.v[j],line.origin[i]},
        {-plane.u[j],plane.v[k],plane.origin[i]},
        {plane.u[k],plane.v[j],plane.origin[i]},
        {plane.u[j],plane.v[k],line.u[i],t},
        {-plane.u[k],plane.v[j],line.u[i],t}});
    if (!term || !accumulate_scaled(sum,*term,1)) return {};
  }
  return sum;
}
inline std::optional<int> line_plane_sign(const Surface &plane, const Curve &line, double t)
{
  const auto sum = line_plane_value(plane,line,t);
  if (!sum) return {};
  return sum->back() > 0 ? 1 : sum->back() < 0 ? -1 : 0;
}

}  // namespace blender::solid::detail::exact
