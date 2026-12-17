/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "SOL_edge_partition.hh"
#include "SOL_surface_search.hh"
#include "SOL_uv_arrangement.hh"
#include "exact_predicates.hh"
#include "regular_surface_cuts.hh"
#include "spline_chart_boundary.hh"
#include "spline_plane_face.hh"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>

using namespace blender::solid;
namespace {
void require(bool value, const char *message)
{
  if (!value) { std::cerr << message << '\n'; std::exit(1); }
}
void verified(const Curve &c, const Curve &uv, const Surface &s, double a, double b,
              const Curve *profile = nullptr, const Curve *other = nullptr)
{
  const auto result = check_parameter_curve(c,uv,s,{0,0,{},a,b},1e-9,profile,other);
  if (result.status != ParameterCurveStatus::Verified) {
    std::cerr << "Correspondence failed for surface " << int(s.kind) << " status "
              << int(result.status) << " after " << result.visited << " intervals\n";
    std::exit(1);
  }
  require(result.max_bound <= 1e-9,"Published correspondence exceeds tolerance");
}

void check_simple_uv_curves()
{
  const auto turn = bspline_curve({3,
                                  {0,0,0,0,1,1,1,2,2,2,2},
                                  {{-1,0,0}, {-1,.5,0}, {-.5,1,0}, {0,1,0},
                                   {.5,1,0}, {1,.5,0}, {1,0,0}},
                                  {1,1,1,1,1,1,1}});
  const Edge trim{0,0,{},0,2};
  size_t work = 1024;
  require(turn && !detail::monotone_fitted_uv(*turn, trim) &&
              detail::simple_fitted_uv(*turn, trim, work),
          "A simple curved trim was rejected because neither axis is strictly monotone");
  work = 1;
  require(!detail::simple_fitted_uv(*turn, trim, work),
          "Piecewise UV proof exceeded its shared work limit");

  const auto short_weighted = bspline_curve({2,
                                             {0, 0, 0, 1, 1, 1},
                                             {{65536.375, 65536.25, 0},
                                              {65536.390625, 65536.21875, 0},
                                              {65536.40625, 65536.1875, 0}},
                                             {1, .998, 1}});
  const Edge short_trim{0, 0, {1, 2}, 0, 1};
  work = 1024;
  require(short_weighted && detail::simple_fitted_uv(*short_weighted, short_trim, work),
          "A short weighted cut lost its monotonic proof when its chart was translated");

  const auto crossed = bspline_curve({1,
                                     {0,0,1,2,3,3},
                                     {{-1,-1,0}, {1,1,0}, {-1,1,0}, {1,-1,0}},
                                     {1,1,1,1}});
  work = 1024;
  require(crossed && !detail::simple_fitted_uv(*crossed, {0,0,{},0,3}, work),
          "Piecewise UV proof accepted a self-intersection");

  const auto loop = bspline_curve({3,
                                   {0,0,0,0,1,1,1,2,2,2,3,3,3,4,4,4,4},
                                   {{1,0,0}, {1,.5,0}, {.5,1,0}, {0,1,0},
                                    {-.5,1,0}, {-1,.5,0}, {-1,0,0}, {-1,-.5,0},
                                    {-.5,-1,0}, {0,-1,0}, {.5,-1,0}, {1,-.5,0}, {1,0,0}},
                                   {1,1,1,1,1,1,1,1,1,1,1,1,1}});
  work = 4096;
  require(loop && detail::simple_fitted_uv(*loop, {0,0,{1,1},0,4}, work) &&
              !detail::simple_fitted_uv(*loop, {0,0,{1,2},0,4}, work),
          "Piecewise UV proof did not respect the shared seam of a closed contour");

  const Curve line{0, CurveKind::Line, {1, 0, 0}, {0, 1, 0}};
  const Edge line_trim{0, 0, {3, 4}, -1, 1};
  const double beside_line = std::nextafter(1., 0.);
  const auto arc = [&](double x) {
    return bspline_curve({2,
                          {0, 0, 0, 1, 1, 1},
                          {{beside_line, -1, 0}, {x, 0, 0}, {beside_line, 1, 0}},
                          {1, .999, 1}});
  };
  const auto clear = arc(-1), crossing = arc(2);
  work = 16;
  require(clear && detail::fitted_uv_interiors_separate(line, line_trim, *clear, short_trim, work),
          "An exact strict side was lost because rounded UV boxes overlap");
  work = 128;
  require(crossing &&
              !detail::fitted_uv_interiors_separate(line, line_trim, *crossing, short_trim, work),
          "The fitted cut side proof accepted a crossing");
  const auto sits_on_line = [&](double x) {
    return bspline_curve({2,
                          {0, 0, 0, 1, 1, 1},
                          {{1, -1, 0}, {x, -.5, 0}, {beside_line, 0, 0}},
                          {1, .999, 1}});
  };
  const auto shared_end = sits_on_line(beside_line);
  const Edge attached{0, 0, {3, 2}, 0, 1};
  work = 3;
  require(shared_end &&
              detail::affine_uv_border_separates(line, line_trim, *shared_end, attached, work),
          "A straight trim and a fitted arc could not prove their only shared endpoint");
  work = 3;
  require(!detail::affine_uv_border_separates(line, line_trim, *shared_end, short_trim, work),
          "An unknown spline endpoint was accepted as a native junction");
  const auto crosses_near_end = sits_on_line(2);
  work = 128;
  require(crosses_near_end &&
              !detail::affine_uv_border_separates(
                  line, line_trim, *crosses_near_end, attached, work),
          "A known endpoint hid a crossing elsewhere on the spline");

  const auto segment = [](double a, double b) {
    return *bspline_curve({1, {0, 0, 1, 1}, {{a, 0, 0}, {b, 0, 0}}, {1, 1}});
  };
  const Curve left = segment(0, 1);
  const Edge next_trim{0, 0, {2, 3}, 0, 1};
  const Curve right = segment(std::nextafter(1., 2.), 2);
  work = 256;
  require(detail::fitted_uv_interiors_separate(left, short_trim, right, next_trim, work),
          "Independently rounded chart endpoints hid a strict gap between their arcs");
  const auto same_x = bspline_curve({1, {0, 0, 1, 1}, {{1, 1e-15, 0}, {2, 1e-15, 0}}, {1, 1}});
  work = 256;
  require(same_x && detail::fitted_uv_interiors_separate(left, short_trim, *same_x, next_trim, work),
          "Equal projected endpoint coordinates hid separated arc interiors");
  const Curve overlap = segment(std::nextafter(1., 0.), 2);
  work = 256;
  require(!detail::fitted_uv_interiors_separate(left, short_trim, overlap, next_trim, work),
          "A shared vertex hid a real overlap between chart arcs");

  const Vec3 joint{.74999905369007358, .2810068056849262, 0};
  const auto wide = bspline_curve({2, {0, 0, 0, 1, 1, 1},
                                  {{.71875, .25, 0}, {.74975774465889611, .25, 0}, joint},
                                  {1, .7087159620910749, .99679932015158601}});
  const auto narrow = bspline_curve({2, {0, 0, 0, 1, 1, 1},
                                    {{.74975585937500011, .281005859375, 0},
                                     {.74987745837366226, .281005859375, 0}, joint},
                                    {1, .99839081909547267, .99679932015158601}});
  work = 64;
  require(wide && narrow &&
              detail::fitted_uv_interiors_separate(
                  *wide, {0, 0, {1, 2}, 0, 1}, *narrow, {0, 0, {3, 2}, 0, 1}, work),
          "A single shared endpoint hid two strictly separated rational arcs");

  // Two parameterizations of a parabola with a gap much smaller than the
  // individual span boxes. Check an almost parallel crossing as well.
  constexpr double gap = 0x1p-22;
  const auto parabola = bspline_curve({2,
                                      {0, 0, 0, 1, 1, 1},
                                      {{.125, .25, 0}, {.5, .25, 0}, {.875, .5, 0}},
                                      {1, 1, 1}});
  const auto offset = [&](double final_gap) {
    return bspline_curve({4,
                          {0, 0, 0, 0, 0, 1, 1, 1, 1, 1},
                          {{.125, .25 + gap, 0},
                           {.125, .25 + gap, 0},
                           {.25, .25 + gap, 0},
                           {.5, .25 + gap, 0},
                           {.875, .5 + final_gap, 0}},
                          {1, 1, 1, 1, 1}});
  };
  const auto clear_graph = offset(gap), crossing_graph = offset(-gap);
  const Edge graph_a{0, 0, {1, 2}, .01, 1}, graph_b{0, 0, {3, 4}, .1, 1};
  work = 65536;
  require(parabola && clear_graph && detail::fitted_uv_interiors_separate(
                                        *parabola, graph_a, *clear_graph, graph_b, work, true),
          "A common chart coordinate could not establish a narrow curved gap");
  work = 65536;
  require(crossing_graph && !detail::fitted_uv_interiors_separate(
                               *parabola, graph_a, *crossing_graph, graph_b, work, true),
          "The narrow curved gap proof accepted an actual crossing");

  Edge rounded_join = graph_b;
  rounded_join.vertices[0] = graph_a.vertices[0];
  work = 65536;
  require(detail::fitted_uv_interiors_separate(
              *parabola, graph_a, *clear_graph, rounded_join, work, true),
          "Unequal stored evaluations at a native vertex hid a strict curved gap");
  work = 65536;
  require(!detail::fitted_uv_interiors_separate(
              *parabola, graph_a, *crossing_graph, rounded_join, work, true),
          "A rounded native vertex hid a crossing between the fitted borders");
}

void check_regular_spline_projection()
{
  const SurfaceDomain domain{{0, 0}, {1, 1}};
  // A rounded corner's normal crosses the coordinate planes, while an
  // oblique view is regular over the full chart.
  const RationalBSplineSurface corner{
      2, 2, {0, 0, 0, 1, 1, 1}, {0, 0, 0, 1, 1, 1}, 3, 3,
      {{-4.057, -4.421, 5.413},
       {-3.103, -4.634, 4.634},
       {-4.057, -5.413, 4.421},
       {-4.124, -3.240, 5.008},
       {0, 0, 0},
       {-4.124, -5.008, 3.240},
       {-5.203, -3.848, 4.840},
       {-5.145, -3.614, 3.614},
       {-5.203, -4.840, 3.848}},
      {1.78125, 1, 1.78125, 1, .21875, 1, 1.78125, 1, 1.78125}};
  size_t work = 128;
  require(prove_regular_spline_projection(corner, domain, work),
          "The rational corner could not be certified in an oblique projection");

  // The same corner is a single knot span of a larger support. The adjacent
  // span collapses to a curve, but it is outside this face's UV trim.
  auto multispan = corner;
  multispan.u_count = 5;
  multispan.u_knots = {0, 0, 0, 1, 1, 2, 2, 2};
  multispan.poles.clear();
  multispan.weights.clear();
  for (size_t row = 0; row < corner.v_count; ++row) {
    for (size_t column = 0; column < multispan.u_count; ++column) {
      const size_t source = row * corner.u_count + std::min(column, corner.u_count - 1);
      multispan.poles.push_back(corner.poles[source]);
      multispan.weights.push_back(corner.weights[source]);
    }
  }
  work = 128;
  require(prove_regular_spline_projection(multispan, domain, work),
          "A chart on one rational knot span lost its regular projection");
  work = 128;
  require(!prove_regular_spline_projection(multispan, {{0, 0}, {1.25, 1}}, work),
          "The projection ignored a collapsed span inside the requested chart");

  auto transformed = corner;
  transformed.poles = {
      {.0848463, .3171772, 2.4146814},
      {-.0773173, .2969131, 2.5388095},
      {.0467629, .4417421, 2.5728501},
      {.1408873, .1722760, 2.4792713},
      {-.4002850, -.4378639, 3.2773916},
      {.0730514, .3941573, 2.7610091},
      {.2917646, .3017986, 2.5060001},
      {.2912561, .2695201, 2.7014709},
      {.2536813, .4263636, 2.6641688},
  };
  work = 2048;
  require(prove_regular_spline_projection(transformed, domain, work),
          "The nonuniformly transformed corner lost its regular spline projection");

  // The projection is injective across both spans of this thin chart.
  // Rescaling each axis to unit width gives it a large off-diagonal shear.
  const RationalBSplineSurface sheared_strip{
      1, 1, {0, 0, .5, 1, 1}, {0, 0, 1, 1}, 3, 2,
      {{0, 0, 0}, {.5, .5, 0}, {1, 0, 0}, {0, 1, 0}, {.5, 1.5, 0}, {1, 1, 0}},
      {1, 1, 1, 1, 1, 1}};
  work = 128;
  require(prove_regular_spline_projection(sheared_strip, {{0, 0}, {1, 1e-8}}, work),
          "A long thin sheared trim lost its injective spline projection");

  // This patch retraces its image after u = 2/3. Its chart center is regular,
  // so checking the center alone would miss the fold.
  const RationalBSplineSurface folded{
      2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
      {{0, 0, 0}, {2, 0, 0}, {1, 0, 0}, {0, 1, 0}, {2, 1, 0}, {1, 1, 0}},
      {1, 1, 1, 1, 1, 1}};
  work = 128;
  require(!prove_regular_spline_projection(folded, domain, work),
          "A rational chart that folds back over itself was certified");
}

void check_collapsed_spline_projection()
{
  const SurfaceDomain domain{{0, 0}, {1, 1}};
  const RationalBSplineSurface patch{
      1,
      2,
      {0, 0, 1, 1},
      {0, 0, 0, 1, 1, 1},
      2,
      3,
      {{0, 0, 0}, {1, -1, 0}, {0, 0, 0}, {1, 0, 1}, {0, 0, 0}, {1, 1, 0}},
      {1, 1, 1.5, 1.5, 1, 1}};
  size_t work = 1024;
  require(detail::prove_collapsed_spline_projection(patch, domain, work),
          "A rational chart lost its projection at a collapsed edge");
  work = 0;
  require(!detail::prove_collapsed_spline_projection(patch, domain, work),
          "The collapsed chart projection exceeded its work limit");
  work = 1024;
  require(!prove_regular_spline_projection(patch, domain, work),
          "A collapsed chart was certified as fully regular");
  work = 1024;
  require(prove_regular_spline_projection(patch, {{1e-8, 0}, {1, 1}}, work),
          "A trimmed chart lost its regular projection when its span collapsed outside the trim");

  const double weight = std::sqrt(.5);
  const RationalBSplineSurface sheared{2,
                                       2,
                                       {0, 0, 0, 1, 1, 1},
                                       {0, 0, 0, 1, 1, 1},
                                       3,
                                       3,
                                       {{1, -.25, -1},
                                        {0, -.25, -1},
                                        {0, 0, 0},
                                        {1, -.25, -1},
                                        {0, -1.25, -1.25},
                                        {0, -1, -.25},
                                        {1, -.25, -1},
                                        {1, -1.25, -1.25},
                                        {1, -1, -.25}},
                                       {1, weight, 1, weight, .5, weight, 1, weight, 1}};
  work = 8192;
  require(detail::prove_collapsed_spline_projection(sheared, domain, work),
          "Shearing a curved patch lost the projection at its collapsed edge");

  // The center is regular, but angular parameters near the far edge retrace
  // a portion of the chart at each fixed positive radial parameter.
  RationalBSplineSurface folded = patch;
  folded.poles[3] = {1, 2, 0};
  folded.poles[5] = {1, 0, 0};
  work = 1024;
  require(!detail::prove_collapsed_spline_projection(folded, domain, work),
          "The collapsed chart projection accepted an interior fold");
}

void check_rational_bezier_correspondence()
{
  const auto support = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 1}}, {1, 1, 1, 2}});
  const auto map = bspline_curve({1, {0, 0, 1, 1}, {{0, 0, 0}, {1, 1, 0}}, {2, 1}});
  RationalBSplineCurve data{
      2, {0, 0, 0, 1, 1, 1}, {{0, 0, 0}, {.5, .5, 0}, {1, 1, 1}}, {4, 2, 2}};
  const auto spatial = bspline_curve(data);
  require(support && map && spatial, "Could not create the rational correspondence fixture");
  const Edge edge{0, 0, {}, 1, 0};
  const double tolerance = 1e-12;
  const auto checked = check_parameter_curve(*spatial, *map, *support, edge, tolerance);
  require(checked.status == ParameterCurveStatus::Verified && checked.visited == 1 &&
              checked.max_bound <= tolerance,
          "A rational parameter curve and its exact lift failed the coefficient proof");

  if constexpr (std::numeric_limits<long double>::digits >
                std::numeric_limits<double>::digits)
  {
    constexpr double tight = 1e-15;
    const auto refined = check_parameter_curve(*spatial, *map, *support, edge, tight);
    require(refined.status == ParameterCurveStatus::Verified && refined.visited == 1 &&
                refined.max_bound <= tight,
            "The interval proof missed a rational lift at a tight tolerance");
  }

  data.poles[1].z = .125;
  const auto changed = bspline_curve(data);
  require(changed &&
              check_parameter_curve(*changed, *map, *support, edge, tolerance).status !=
                  ParameterCurveStatus::Verified,
          "The parameter curve proof missed a changed interior with matching endpoints");
}

void check_high_degree_bezier_correspondence()
{
  const auto support = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 1}}, {1, 1, 1, 1}});
  const auto map = bspline_curve({1, {0, 0, 1, 1}, {{0, 0, 0}, {1, 1, 0}}, {1, 1}});
  // The diagonal lift (t, t, t^2) remains identical after degree elevation.
  constexpr int degree = 10;
  RationalBSplineCurve elevated;
  elevated.degree = degree;
  elevated.knots.resize(degree + 1, 0);
  elevated.knots.resize(2 * (degree + 1), 1);
  for (int i = 0; i <= degree; ++i) {
    elevated.poles.push_back({double(i) / degree,
                              double(i) / degree,
                              double(i * (i - 1)) / (degree * (degree - 1))});
    elevated.weights.push_back(1);
  }
  const auto spatial = bspline_curve(elevated);
  require(support && map && spatial, "Could not create the degree-elevated correspondence fixture");
  const Edge edge{0, 0, {}, 0, 1};
  const auto proof =
      check_parameter_curve(*spatial, *map, *support, edge, 1e-12, nullptr, nullptr, 1);
  require(proof.status == ParameterCurveStatus::Verified && proof.visited == 1,
          "A degree-elevated trim within the residual degree budget required subdivision");
}

void check_piecewise_bezier_correspondence()
{
  const auto support = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}}, {1, 1, 1, 1}});
  RationalBSplineCurve chart{1, {0, 0, .5, 1, 1}, {{0, 0, 0}, {.5, .5, 0}, {1, 0, 0}},
                              {1, 1, 1}};
  const auto map = bspline_curve(chart);
  const auto spatial = bspline_curve(
      {2, {0, 0, 0, .5, .5, 1, 1, 1},
       {{0, 0, 0}, {.25, .25, 0}, {.5, .5, 0}, {.75, .25, 0}, {1, 0, 0}},
       {1, 1, 1, 1, 1}});
  require(support && map && spatial, "Could not create the piecewise Bézier fixture");
  const Edge edge{0, 0, {}, 1, 0};
  const auto verify = [&](const Curve &candidate, size_t work) {
    return check_parameter_curve(*spatial, candidate, *support, edge, 1e-12, nullptr, nullptr, work);
  };
  // One spatial parabola with a two-piece chart, as produced by rounded Booleans.
  const auto parabola = bspline_curve(
      {2, {0, 0, 0, 1, 1, 1}, {{0, 0, 0}, {.5, 0, 0}, {1, 1, 0}}, {1, 1, 1}});
  RationalBSplineCurve pieces{2, {0, 0, 0, .5, .5, 1, 1, 1},
                              {{0, 0, 0}, {.25, 0, 0}, {.5, .25, 0}, {.75, .5, 0}, {1, 1, 0}},
                              {1, 1, 1, 1, 1}};
  const auto split_map = bspline_curve(pieces);
  require(parabola && split_map, "Could not construct the split chart");
  const auto split_proof = check_parameter_curve(
      *parabola, *split_map, *support, edge, 1e-12, nullptr, nullptr, 2);
  require(split_proof.status == ParameterCurveStatus::Verified && split_proof.visited == 2,
          "A single carrier should need one proof per chart span");
  pieces.poles[3].y += .01;
  const auto wrong_map = bspline_curve(pieces);
  require(wrong_map && check_parameter_curve(*parabola, *wrong_map, *support, edge, 1e-12)
                           .status != ParameterCurveStatus::Verified,
          "The second chart span must agree with the carrier in its interior");
  const auto checked = verify(*map, 2);
  require(checked.status == ParameterCurveStatus::Verified && checked.visited == 2,
          "The correspondence proof did not certify both reversed Bézier spans");
  require(verify(*map, 1).status != ParameterCurveStatus::Verified,
          "The correspondence proof exceeded its span budget");
  const Edge within_span{0, 0, {}, .9375, .625};
  const auto subset = check_parameter_curve(
      *spatial, *map, *support, within_span, 1e-12, nullptr, nullptr, 1);
  require(subset.status == ParameterCurveStatus::Verified && subset.visited == 1,
          "A shortened Bézier trim lost its original span correspondence");
  const Edge across_spans{0, 0, {}, .875, .125};
  require(check_parameter_curve(*spatial, *map, *support, across_spans, 1e-12, nullptr, nullptr, 2)
                  .status == ParameterCurveStatus::Verified &&
              check_parameter_curve(*spatial, *map, *support, across_spans, 1e-12, nullptr, nullptr, 1)
                      .status != ParameterCurveStatus::Verified,
          "A shortened trim crossing a knot ignored one of its active spans");
  auto inactive_span_changed = chart;
  inactive_span_changed.poles.front().y = .125;
  const auto same_active_span = bspline_curve(inactive_span_changed);
  require(same_active_span &&
              check_parameter_curve(
                  *spatial, *same_active_span, *support, within_span, 1e-12, nullptr, nullptr, 1)
                      .status == ParameterCurveStatus::Verified,
          "The proof included a portion of the carrier outside the trim");
  chart.poles[1].y = .625;
  const auto changed = bspline_curve(chart);
  require(changed && verify(*changed, 2).status != ParameterCurveStatus::Verified,
          "The span proof accepted a mismatched trim with unchanged endpoints");
  require(check_parameter_curve(*spatial, *changed, *support, within_span, 1e-12, nullptr, nullptr, 1)
                  .status != ParameterCurveStatus::Verified,
          "A shortened trim accepted a mismatched original span");
}

void check_planar_line_map_for_linear_spline()
{
  Surface plane;
  plane.origin.z = 2;
  plane.u.x = plane.v.y = 1;
  const Edge trim{0, 0, {}, .25, .75};
  const Vec3 start{1. / 3, 1, 2}, end{2, 1, 2};
  RationalBSplineCurve data{1, {0, 0, 1, 1}, {start, end}, {1, 1}};
  const Curve map{0, CurveKind::Line, {start.x, start.y, 0}, {end.x - start.x, 0, 0}};
  verified(*bspline_curve(data), map, plane, trim.start, trim.end);

  data.weights[1] = .75;
  require(check_parameter_curve(*bspline_curve(data), map, plane, trim, 1e-9).status !=
              ParameterCurveStatus::Verified,
          "A straight spline with different native parameter speed matched a planar line map");
}

void check_clamped_planar_spline_map()
{
  const Surface plane{0, SurfaceKind::Plane, {0, 0, 2}, {1, 0, 0}, {0, 1, 0}};
  const auto spatial = bspline_curve(
      {2, {0, 0, 0, 1, 1, 1}, {{0, 0, 2}, {.5, .25, 2}, {1, 0, 2}}, {1, 1, 1}});
  RationalBSplineCurve trim{2, {.25, .25, .25, .75, .75, .75},
                            {{.25, .09375, 0}, {.5, .15625, 0}, {.75, .09375, 0}}, {1, 1, 1}};
  const Edge edge{0, 0, {}, .25, .75};
  const auto map = bspline_curve(trim);
  require(spatial && map, "Could not create the differently clamped planar trim");
  require(check_parameter_curve(*spatial, *map, plane, edge, 1e-9).status ==
              ParameterCurveStatus::Verified,
          "Clamping the planar map changed the proof of the original spline carrier");

  trim.poles[1].y += .01;
  const auto wrong = bspline_curve(trim);
  require(wrong && check_parameter_curve(*spatial, *wrong, plane, edge, 1e-9).status ==
                       ParameterCurveStatus::Mismatch,
          "Matching endpoints hid a disagreement inside the planar trim");
}

void check_translated_rational_arc_bounds()
{
  const double weight = std::sqrt(.5);
  const RationalBSplineSurface first_net{
      2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
      {{.85, .15, 2}, {1, .15, 2}, {1, .15, 1.85},
       {.85, 1.85, 2}, {1, 1.85, 2}, {1, 1.85, 1.85}},
      {1, weight, 1, 1, weight, 1}};
  auto second_net = first_net;
  second_net.poles = {{.923, .190, .65}, {.803, .100, .65}, {.713, .220, .65},
                      {.923, .190, 2.35}, {.803, .100, 2.35}, {.713, .220, 2.35}};
  const auto first = *bspline_surface(first_net);
  const auto second = *bspline_surface(second_net);
  const SurfacePatch a{first, {{0, .0056}, {.013, .0071}}};
  const SurfacePatch b{second, {{.326, .7935}, {.354, .7947}}};
  using Status = SurfacePatchStatus;
  require(bound_surface_intersection_patch({a, b}, 0).status == Status::RegularArc &&
              bound_surface_intersection_patch({b, a}, 2).status == Status::RegularArc,
          "The regular arc on two weighted, translated surfaces could not be bounded");

  for (Vec3 &pole : second_net.poles) {
    pole.z += .25;
  }
  const auto separated = *bspline_surface(second_net);
  require(bound_surface_intersection_patch({a, SurfacePatch{separated, b.domain}}, 0).status ==
              Status::Empty,
          "Disjoint translated chart boxes reported a rational arc");
}

void check_surface_intersection_patches()
{
  using Status = SurfacePatchStatus;
  Surface first, second;
  first.u = {1, 0, 0};
  first.v = {0, 1, 0};
  second.u = {0, 1, 0};
  second.v = {0, 0, 1};
  const SurfaceDomain domain{{-1, -1}, {1, 1}};
  auto result = bound_surface_intersection_patch({SurfacePatch{first, {{-1, -.5}, {1, .5}}},
                                                   SurfacePatch{second, domain}});
  require(result.status == Status::RegularArc && result.coordinate == 1 &&
              result.enclosure[0].min[0] <= 0 && result.enclosure[0].max[0] >= 0 &&
              result.enclosure[0].max[0] - result.enclosure[0].min[0] < 1e-12 &&
              result.enclosure[1].min[1] <= 0 && result.enclosure[1].max[1] >= 0 &&
              result.enclosure[1].max[1] - result.enclosure[1].min[1] < 1e-12,
          "A transverse planar section lost its full arc or a dependent-coordinate bound");
  result = bound_surface_intersection_patch({SurfacePatch{first, {{-1, .25}, {1, .25}}},
                                              SurfacePatch{second, domain}});
  require(result.status == Status::UniqueRoot && result.coordinate == 1 &&
              result.enclosure[1].min[0] <= .25 && result.enclosure[1].max[0] >= .25 &&
              result.enclosure[1].max[0] - result.enclosure[1].min[0] < 1e-12,
          "A section crossing an original chart boundary did not prove its single root");

  // Include both ends of the section and overlap the two certified arcs.
  using Coverage = SurfacePatchCoverageStatus;
  const std::array section_chart{SurfacePatch{first, {{-1, -.5}, {1, .5}}},
                                 SurfacePatch{second, domain}};
  const std::array arc_boxes{SurfaceCandidate{{{-.125, -.51}, {.125, .08}},
                                              {{-.75, -.125}, {.25, .125}}},
                             SurfaceCandidate{{{-.125, -.08}, {.125, .51}},
                                              {{-.25, -.125}, {.75, .125}}}};
  const auto cover = certify_surface_patch_coverage(section_chart, arc_boxes);
  require(cover.status == Coverage::Complete && cover.covered >= 2,
          "Two regular arc neighborhoods did not account for the whole section");
  SurfacePatchCoverageOptions shallow;
  shallow.max_depth = 6;
  require(certify_surface_patch_coverage(section_chart, std::span(arc_boxes).first(1), shallow).status ==
              Coverage::Unresolved,
          "A partial trace was treated as a complete intersection");
  shallow.max_boxes = 1;
  require(certify_surface_patch_coverage(section_chart, arc_boxes, shallow).status == Coverage::Limit,
          "Arc coverage escaped its shared proof budget");
  second = first;
  second.origin.z = .01;
  require(bound_surface_intersection_patch({SurfacePatch{first, domain},
                                             SurfacePatch{second, domain}}).status == Status::Empty,
          "Separated parallel planes did not resolve without an invertible Jacobian");
  const auto empty = certify_surface_patch_coverage(
      {SurfacePatch{first, domain}, SurfacePatch{second, domain}}, {});
  require(empty.status == Coverage::Complete && empty.excluded == 1 && empty.covered == 0,
          "Empty native charts needed a sampled trace to exclude every intersection");
  second.origin = {};
  require(bound_surface_intersection_patch({SurfacePatch{first, domain},
                                             SurfacePatch{second, domain}}).status == Status::Unresolved,
          "Coincident supports were mistaken for a regular arc or separation");

  first.kind = second.kind = SurfaceKind::Cylinder;
  first.w = {0, 0, 1};
  second.u = {0, 1, 0};
  second.v = {0, 0, 1};
  second.w = {1, 0, 0};
  second.origin = {0, .125, 0};
  require(bound_surface_intersection_patch(
              {SurfacePatch{first, {{.59, .8}, {.61, 1}}},
               SurfacePatch{second, {{1.04, .75}, {1.20, .9}}}}).status == Status::RegularArc,
          "The shared interval solver missed a transverse nonparallel Cylinder section");
  Surface plane;
  plane.origin.z = .75;
  plane.u = {1, 0, 0};
  plane.v = {0, 1, 0};
  const double y = .125 + std::sqrt(1 - .75 * .75);
  const double x = std::sqrt(1 - y * y);
  const double u = std::atan2(y, x), s = std::asin(.75);
  const std::array junction_patches{
      SurfacePatch{first, {{u - 1e-6, .75 - 1e-6}, {u + 1e-6, .75 + 1e-6}}},
      SurfacePatch{second, {{s - 1e-6, x - 1e-6}, {s + 1e-6, x + 1e-6}}}};
  const auto junction = bound_surface_junction(junction_patches, plane);
  require(junction && junction->radius < 1e-9 &&
              length(junction->position - Vec3{x, y, .75}) <= junction->radius,
          "A transverse plane crossing did not enclose the original support junction");
  const auto reversed = bound_surface_junction(
      {junction_patches[1], junction_patches[0]}, plane);
  require(reversed && length(reversed->position - junction->position) <=
                          reversed->radius + junction->radius,
          "The transverse junction proof changed with the support order");
  plane.origin.z += 1e-5;
  require(!bound_surface_junction(junction_patches, plane),
          "A nearby plane without a root in the seam charts was accepted");
  require(!bound_surface_junction({junction_patches[0], junction_patches[0]}, plane),
          "Coincident support charts were mistaken for a transverse junction");
  Surface cutter;
  cutter.kind = SurfaceKind::Cylinder;
  cutter.origin = {x - .5, y, .75};
  cutter.u = {.5, 0, 0};
  cutter.v = {0, 0, .5};
  cutter.w = {0, 1, 0};
  const auto curved_junction = bound_surface_junction(junction_patches, cutter);
  require(curved_junction && curved_junction->radius < 1e-9 &&
              length(curved_junction->position - Vec3{x, y, .75}) <= curved_junction->radius,
          "A cylinder constraint did not enclose the transverse junction on the two charts");
  cutter.origin.x += 1e-4;
  require(!bound_surface_junction(junction_patches, cutter),
          "A separated cylinder constraint was mistaken for a junction");

  // Both rational charts have the same X and Y maps. Their intersection
  // crosses the cutter at a shallow angle set by the small Z perturbation.
  RationalBSplineSurface rational_a{2, 2, {0, 0, 0, 1, 1, 1}, {0, 0, 0, 1, 1, 1}, 3, 3};
  for (int j = 0; j < 3; ++j) {
    for (int i = 0; i < 3; ++i) {
      const double u = .5 * i, v = .5 * j;
      const double z = 12 + (i == 2 ? .25 : 0.) + (j == 2 ? .125 : 0.) + .25 * u * v;
      rational_a.poles.push_back({8 + u, 4 + v, z});
      rational_a.weights.push_back(i == 1 && j == 1 ? .625 : i == 1 || j == 1 ? .75 : 1);
    }
  }
  auto rational_b = rational_a;
  for (int j = 0; j < 3; ++j) {
    for (int i = 0; i < 3; ++i) {
      rational_b.poles[j * 3 + i].z += (.5 * i - .5) * .25 + (.5 * j - .5) * 0x1p-27;
    }
  }
  const auto first_rational = bspline_surface(rational_a), second_rational = bspline_surface(rational_b);
  require(first_rational && second_rational, "Could not build the shallow rational junction fixture");
  const double local_center = .5 + 1e-12;
  const SurfaceDomain narrow{{local_center - 1e-11, local_center - 1e-11},
                             {local_center + 1e-11, local_center + 1e-11}};
  const std::array rational_charts{SurfacePatch{*first_rational, narrow},
                                   SurfacePatch{*second_rational, narrow}};
  const Surface side_plane{0, SurfaceKind::Plane, {8.5, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  const auto shallow_join = bound_surface_junction(rational_charts, side_plane);
  const auto expected_join = evaluate_spline(rational_a, .5, .5);
  require(shallow_join && expected_join && shallow_join->radius < 1e-9 &&
              length(shallow_join->position - expected_join->position) <= shallow_join->radius,
          "The shallow rational junction lost its certified common point");
  auto missed_plane = side_plane;
  missed_plane.origin.x += 1e-7;
  require(!bound_surface_junction(rational_charts, missed_plane),
          "A cutter outside the shallow junction charts was accepted");
  const std::array<SurfaceUV, 2> seeds{
      SurfaceUV{local_center, local_center}, SurfaceUV{local_center, local_center}};
  size_t junction_work = 4096;
  const auto located = detail::locate_spline_plane_junction(
      rational_charts, side_plane, seeds, 1e-9, junction_work);
  require(located && length(located->position - expected_join->position) <= located->radius,
          "Could not certify the shallow rational junction from its trim seeds");
  junction_work = 4096;
  require(!detail::locate_spline_plane_junction(
              rational_charts, missed_plane, seeds, 1e-9, junction_work),
          "The junction search went outside its original chart boxes");

  cutter.origin = {0, 0, .5};
  cutter.u = {0, .25, 0};
  cutter.v = {0, 0, .25};
  cutter.w = {1, 0, 0};
  const Curve axial_map{0, CurveKind::Line, {}, {0, 1, 0}};
  size_t rim_work = 32768;
  const auto rim_hits = bound_mapped_quadric_roots(
      axial_map, Edge{0, 0, {}, 0, 1}, first, cutter, rim_work);
  require(rim_hits && rim_hits->size() == 2,
          "A lifted cylindrical generator lost its transverse crossings");
  for (size_t i = 0; i < 2; ++i) {
    const double z = i == 0 ? .25 : .75;
    require((*rim_hits)[i].parameter[0] <= z && z <= (*rim_hits)[i].parameter[1] &&
                (*rim_hits)[i].chart.min[1] <= z && z <= (*rim_hits)[i].chart.max[1],
            "A lifted cylindrical rim bracket did not retain its original chart parameter");
  }

  second.origin = {};
  const double half_pi = std::numbers::pi / 2;
  require(bound_surface_intersection_patch(
              {SurfacePatch{first, {{half_pi - .02, -.05}, {half_pi + .02, .05}}},
               SurfacePatch{second, {{-.08, -.08}, {.08, .08}}}}).status == Status::Unresolved,
          "The interval solver treated a singular curved crossing as a regular arc");

  const RationalBSplineSurface roof{2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
                                   {{0, 0, 1}, {.25, 0, 2}, {1, 0, 1},
                                    {0, 1, 1}, {.25, 1, 2}, {1, 1, 1}},
                                   {1, 2, 3, 1, 2, 3}};
  auto other = roof;
  other.u_knots = {-4, -4, -4, 4, 4, 4};
  other.v_knots = {2, 2, 6, 6};
  for (Vec3 &p : other.poles) {
    std::swap(p.x, p.y);
    p.z += (p.x + p.y - 1) / 4;
  }
  first = *bspline_surface(roof);
  second = *bspline_surface(other);
  const SurfacePatch a{first, {{.4994, .4999}, {.5006, .5001}}};
  const SurfacePatch b{second, {{-.0048, 3.996}, {.0048, 4.004}}};
  require(bound_surface_intersection_patch({a, b}).status == Status::RegularArc &&
              bound_surface_intersection_patch({b, a}).status == Status::RegularArc,
          "Weighted NURBS charts failed in one or both operand orders");

  const auto weighted_edge = bspline_curve(
      {2, {0, 0, 0, 1, 1, 1}, {{.5, .5, 1}, {.5, .5, 1.5}, {.5, .5, 2}}, {1, 3, 1}});
  require(bool(weighted_edge), "Could not store a weighted native trim curve");
  const SurfacePatch roof_chart{first, {{.499, .499}, {.501, .501}}};
  const auto root = bound_curve_surface_root(*weighted_edge, {.499, .501}, roof_chart);
  require(root && root->parameter[0] <= .5 && root->parameter[1] >= .5 &&
              root->chart.min[0] <= .5 && root->chart.max[0] >= .5 &&
              root->chart.min[1] <= .5 && root->chart.max[1] >= .5,
          "Could not certify the original weighted trim's transverse root on a NURBS face");
  require(!bound_curve_surface_root(*weighted_edge, {.49, .491}, roof_chart),
          "A separated weighted trim was assigned the nearby NURBS root");

  const auto flat_spline = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}}, {1, 1, 1, 1}});
  const auto two_spans = bspline_curve(
      {1, {0, 0, .5, 1, 1}, {{.5, .5, 1}, {.5, .5, -1}, {.5, .5, 1}}, {1, 3, 1}});
  require(flat_spline && two_spans, "Could not create the complete trim root fixture");
  const SurfacePatch flat_chart{*flat_spline, {}};
  size_t work = 4096;
  const auto roots = bound_curve_surface_roots(*two_spans, {0, 1}, flat_chart, work);
  require(roots && roots->size() == 2,
          "Did not account for both transverse roots of a weighted spline trim");
  for (size_t i = 0; i < roots->size(); ++i) {
    const auto &hit = (*roots)[i];
    const double expected = i == 0 ? .125 : .875;
    require(hit.parameter[0] <= expected && expected <= hit.parameter[1] &&
                hit.chart.min[0] <= .5 && .5 <= hit.chart.max[0] &&
                hit.chart.min[1] <= .5 && .5 <= hit.chart.max[1],
            "A trim root escaped its original parameter or target chart");
  }
  const auto separated = bound_curve_surface_roots(*two_spans, {.25, .75}, flat_chart, work);
  require(separated && separated->empty(), "Reported a root on a separated subtrim");
  work = 1;
  require(!bound_curve_surface_roots(*two_spans, {0, 1}, flat_chart, work) && work == 0,
          "An incomplete trim scan reported a result after exhausting its work");

  RationalBSplineCurve many_spans;
  many_spans.degree = 1;
  many_spans.knots.push_back(0);
  for (int i = 0; i <= 129; ++i) {
    many_spans.knots.push_back(i);
    many_spans.poles.push_back({.5, .5, 127.25 - i});
    many_spans.weights.push_back(1);
  }
  many_spans.knots.push_back(129);
  const auto long_trim = bspline_curve(many_spans);
  require(bool(long_trim), "Could not create the long native trim fixture");
  work = 4096;
  const auto long_roots = bound_curve_surface_roots(*long_trim, {0, 129}, flat_chart, work);
  require(long_roots && long_roots->size() == 1 &&
              long_roots->front().parameter[0] <= 127.25 &&
              long_roots->front().parameter[1] >= 127.25,
          "Knot traversal missed a root near the end of a long native trim");

  Surface cone;
  cone.kind = SurfaceKind::Cone;
  cone.origin = {0, 0, 2};
  cone.curve = 1;
  const Curve carrier{1, CurveKind::Conic, {}, {2, 0, 0}, {0, 2, 0}};
  const SurfacePatch cone_chart{cone, {{-.1, .2}, {3.2, .8}}, &carrier};
  const Curve cross_cone{0, CurveKind::Line, {-1.3, .5, 1}, {2.6, 0, 0}};
  work = 4096;
  const auto conical_roots = bound_curve_surface_roots(cross_cone, {0, 1}, cone_chart, work);
  require(conical_roots && conical_roots->size() == 2,
          "Could not account for both crossings of a line with a regular cone chart");
  for (size_t i = 0; i < conical_roots->size(); ++i) {
    const double x = (i == 0 ? -1 : 1) * std::sqrt(.75);
    const double t = (x + 1.3) / 2.6;
    const double angle = std::atan2(.5, x);
    const auto &hit = (*conical_roots)[i];
    require(hit.parameter[0] <= t && t <= hit.parameter[1] &&
                hit.chart.min[0] <= angle && angle <= hit.chart.max[0] &&
                hit.chart.min[1] <= .5 && .5 <= hit.chart.max[1],
            "Cone root escaped its native line or chart enclosure");
  }
  Surface cylinder;
  cylinder.kind = SurfaceKind::Cylinder;
  cylinder.origin = {.25, 0, 0};
  cylinder.u = {.9, 0, 0};
  cylinder.v = {0, .9, 0};
  cylinder.w = {0, 0, 1};
  const SurfacePatch cylinder_chart{cylinder, {{0, .7}, {2.8, 1.4}}};
  const Curve uv_rim{0, CurveKind::Line, {0, .5, 0}, {1, 0, 0}};
  work = 4096;
  const auto mapped = bound_mapped_trim_surface_roots(
      uv_rim, {.08, 2.4}, cone_chart, cylinder_chart, work);
  const double crossing = std::acos((1 + .25 * .25 - .9 * .9) / .5);
  require(mapped && mapped->size() == 1 && mapped->front().parameter[0] <= crossing &&
              crossing <= mapped->front().parameter[1],
          "Original conical rim failed to produce its native cylinder crossing");
  const auto no_crossing = bound_mapped_trim_surface_roots(
      uv_rim, {1.6, 2.4}, cone_chart, cylinder_chart, work);
  require(no_crossing && no_crossing->empty(), "Reported a crossing beyond the actual conical rim");

  Surface trim_owner;
  trim_owner.kind = SurfaceKind::Cylinder;
  trim_owner.origin = {0, .5, 0};
  trim_owner.u = {.5, 0, 0};
  trim_owner.v = {0, .5, 0};
  trim_owner.w = {0, 0, 1};
  const Curve original_trim{0, CurveKind::Line, {.5, .5, -1}, {0, 0, 2}};
  const Curve rounded_map{0, CurveKind::Line, {0, -1 + 1e-12, 0}, {0, 2, 0}};
  const Curve reversed_map{0, CurveKind::Line, {0, 1, 0}, {0, -2, 0}};
  const SurfacePatch root_chart{*flat_spline, {{.499, .499}, {.501, .501}}};
  require(detail::prove_common_trim_surface_root(
              original_trim, rounded_map, trim_owner, {.499, .501}, root_chart),
          "Nearby native and lifted trim roots did not certify a common crossing");
  require(!detail::prove_common_trim_surface_root(
              original_trim, reversed_map, trim_owner, {.499, .501}, root_chart),
          "Trim roots with opposite crossing directions were treated as one junction");

  auto diagonal_support = *flat_spline->spline;
  diagonal_support.poles = {{-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {1, 0, 0}};
  const auto diagonal = bspline_surface(diagonal_support);
  require(bool(diagonal), "Could not create the rotated target chart");
  const Surface vertical{0, SurfaceKind::Plane, {0, 0, -1}, {0, 0, 2}, {1, 0, 0}};
  const Curve vertical_map{0, CurveKind::Line, {}, {1, 0, 0}};
  constexpr double rim_shift = 1e-8;
  const Curve shifted_trim{0, CurveKind::Line, {rim_shift, rim_shift, -1}, {0, 0, 2}};
  const SurfacePatch narrow_diagonal{*diagonal,
                                    {{.5 - rim_shift / 4, .5 - rim_shift / 16},
                                     {.5 + 5 * rim_shift / 4, .5 + rim_shift / 16}}};
  require(detail::prove_common_trim_surface_root(
              shifted_trim, vertical_map, vertical, {.499, .501}, narrow_diagonal),
          "A shared rim displacement incorrectly widened the perpendicular chart coordinate");
  SurfacePatch beside_diagonal = narrow_diagonal;
  beside_diagonal.domain.max[1] = .5 - rim_shift / 32;
  require(!detail::prove_common_trim_surface_root(
              shifted_trim, vertical_map, vertical, {.499, .501}, beside_diagonal),
          "A shared rim crossing was accepted outside its target chart");

  Surface first_cylinder{0, SurfaceKind::Cylinder, {}, {1, 0, 0}, {0, 1, 0}};
  first_cylinder.w = {0, 0, 1};
  Surface second_cylinder = first_cylinder;
  second_cylinder.origin.x = .75;
  constexpr double phase_error = 1e-9;
  const Curve rotated_rim{0, CurveKind::Conic, {0, 0, .5},
                          {std::cos(phase_error), std::sin(phase_error), 0},
                          {-std::sin(phase_error), std::cos(phase_error), 0}};
  const Curve authored_rim{0, CurveKind::Line, {0, .5, 0}, {1, 0, 0}};
  const double phase = std::acos(.375);
  const std::array interval{phase - 1e-6, phase + 1e-6};
  const SurfacePatch opposite{second_cylinder, {{1.8, .4}, {2.1, .6}}};
  require(detail::prove_common_trim_surface_root(
              rotated_rim, authored_rim, first_cylinder, interval, opposite),
          "A transverse quadric rim could not be matched across a shifted parameter");
  const SurfacePatch wrong_height{second_cylinder, {{1.8, .6}, {2.1, .8}}};
  require(!detail::prove_common_trim_surface_root(
              rotated_rim, authored_rim, first_cylinder, interval, wrong_height),
          "A quadric trim continuation escaped the requested chart");
  const Surface level{0, SurfaceKind::Plane, {0, 0, .5}, {1, 0, 0}, {0, 1, 0}};
  Curve raised_rim_map = authored_rim;
  raised_rim_map.origin.y += 1e-7;
  require(detail::prove_common_trim_surface_root(
              rotated_rim, raised_rim_map, first_cylinder, interval, opposite, nullptr, &level),
          "A common cap root did not survive projection back to the authored plane");
  Surface outside_level = level;
  outside_level.origin.z = .7;
  require(!detail::prove_common_trim_surface_root(
              rotated_rim, raised_rim_map, first_cylinder, interval, opposite, nullptr, &outside_level),
          "A planar rim root outside the finite chart was accepted");
  Surface parallel = level;
  parallel.v = {0, 0, 1};
  require(!detail::prove_common_trim_surface_root(
              rotated_rim, raised_rim_map, first_cylinder, interval, opposite, nullptr, &parallel),
          "A plane parallel to cylinder generators was treated as an isolated rim");

  auto lift = *flat_spline->spline;
  lift.u_degree = 2;
  lift.u_count = 3;
  lift.u_knots = {0, 0, 0, 1, 1, 1};
  lift.poles = {{0, 0, -.25}, {.5, 0, -.25}, {1, 0, .75},
                {0, 1, -.25}, {.5, 1, -.25}, {1, 1, .75}};
  lift.weights = {1, 1, 1, 1, 1, 1};
  const auto lifted_chart = bspline_surface(lift);
  const auto map = bspline_curve(
      {1, {0, 0, .25, 1, 1}, {{0, .25, 0}, {.25, .625, 0}, {1, .75, 0}}, {1, 1, 1}});
  require(lifted_chart && map, "Could not create the lifted UV boundary fixture");
  work = 4096;
  const auto mapped_roots = bound_mapped_spline_surface_roots(
      *map, {0, 1}, *lifted_chart, flat_chart, work);
  require(mapped_roots && mapped_roots->size() == 1 &&
              mapped_roots->front().parameter[0] <= .5 &&
              .5 <= mapped_roots->front().parameter[1] &&
              mapped_roots->front().chart.min[1] <= 2.0 / 3 &&
              2.0 / 3 <= mapped_roots->front().chart.max[1],
          "Could not isolate a root of the true surface lift along a saved UV trim");

  const Curve affine_trim{0, CurveKind::Line, {0, .5, 0}, {1, 0, 0}};
  work = 1;
  const auto clear_trim = bound_mapped_spline_surface_roots(
      affine_trim, {0, .25}, *lifted_chart, flat_chart, work);
  require(clear_trim && clear_trim->empty(),
          "Disjoint affine trim hulls should resolve without tracing roots");
  work = 4096;
  const auto crossing_trim = bound_mapped_spline_surface_roots(
      affine_trim, {0, 1}, *lifted_chart, flat_chart, work);
  require(crossing_trim && crossing_trim->size() == 1 &&
              crossing_trim->front().parameter[0] <= .5 &&
              .5 <= crossing_trim->front().parameter[1],
          "Checking the affine trim hulls discarded a real transverse root");

  auto weighted_rim = lift;
  weighted_rim.weights = {1, .5, 1, 1, 2, 1};
  weighted_rim.poles[2].z = .5;
  weighted_rim.poles[5].z = 1.25;
  const auto weighted_rim_surface = bspline_surface(weighted_rim);
  auto wider_flat = *flat_spline->spline;
  for (Vec3 &pole : wider_flat.poles) {
    pole.y = 3 * pole.y - 1;
  }
  const auto wider_flat_surface = bspline_surface(wider_flat);
  require(weighted_rim_surface && wider_flat_surface, "Could not prepare weighted clamped trims");
  for (const double boundary : {0.0, 1.0}) {
    const Curve edge_map{0, CurveKind::Line, {0, boundary, 0}, {1, 0, 0}};
    work = 4096;
    const auto root = bound_mapped_spline_surface_roots(
        edge_map, {0, 1}, *weighted_rim_surface, {*wider_flat_surface, {}}, work);
    require(root && root->size() == 1 && root->front().parameter[0] <= .5 &&
                .5 <= root->front().parameter[1],
            "A weighted clamped trim lost its transverse root");
  }

  const auto rim_owner = bspline_surface(
      {1, 1, {0, 0, 1, 2, 2}, {0, 0, 1, 1}, 3, 2,
       {{0, 0, -.5}, {1, 0, -.5}, {2, 0, -.5}, {0, 1, .5}, {1, 1, .5}, {2, 1, .5}},
       {1, 1, 1, 1, 1, 1}});
  const auto saved_rim = bspline_curve(
      {1, {.375, .375, .875, .875}, {{1, .375, 0}, {1, .875, 0}}, {1, 1}});
  auto target_data = *flat_spline->spline;
  for (Vec3 &pole : target_data.poles) {
    pole.x += .5;
  }
  const auto target_plane = bspline_surface(target_data);
  require(rim_owner && saved_rim && target_plane, "Could not construct the saved knot rim");
  work = 4096;
  const auto saved_rim_roots = bound_mapped_spline_surface_roots(
      *saved_rim, {.375, .875}, *rim_owner, {*target_plane, {}}, work);
  require(saved_rim_roots && saved_rim_roots->size() == 1 &&
              saved_rim_roots->front().parameter[0] <= .5 &&
              .5 <= saved_rim_roots->front().parameter[1],
          "A saved affine trim on an interior knot could not isolate its transverse root");

  const Curve outside_chart{0, CurveKind::Line, {-.125, .5, 0}, {1, 0, 0}};
  require(!bound_mapped_spline_surface_roots(outside_chart, {0, 1}, *lifted_chart, flat_chart, work),
          "Clamped a trim that actually leaves its owner chart");
  for (double &knot : lift.u_knots) {
    knot += 4;
  }
  const Surface shifted = *bspline_surface(lift);
  const Curve on_chart{0, CurveKind::Line, {4, .5, 0}, {1, 0, 0}};
  Surface flat_plane;
  flat_plane.u = {1, 0, 0};
  flat_plane.v = {0, 1, 0};
  work = 4096;
  const auto plane_roots = bound_mapped_spline_plane_roots(
      on_chart, Edge{}, shifted, flat_plane, work);
  require(plane_roots && plane_roots->size() == 1 &&
              plane_roots->front().parameter[0] <= .5 && .5 <= plane_roots->front().parameter[1],
          "An exact affine trim at the edge of a translated chart lost its plane crossing");
  Surface transverse;
  transverse.origin = {.25, 0, 0};
  transverse.u = {0, 1, 0};
  transverse.v = {0, 0, 1};
  const auto exact_hit = bound_mapped_spline_plane_roots(
      on_chart, Edge{}, shifted, transverse, work);
  require(exact_hit && exact_hit->size() == 1 &&
              0 < exact_hit->front().parameter[0] && exact_hit->front().parameter[0] <= .25 &&
              .25 <= exact_hit->front().parameter[1] && exact_hit->front().parameter[1] < .5,
          "An exact interior midpoint root lost its bracket against the original trim endpoint");

  // The lifted trim approaches z = 0 closely but stays above it. The composed height must
  // preserve the relationship between its rational parameter samples to prove this efficiently.
  const auto grazing_trim = bspline_curve(
      {2, {0, 0, 0, 1, 1, 1}, {{0, .25, 0}, {.5, .25, 0}, {1, .25, 0}}, {1, .75, 1}});
  auto grazing_patch = *lifted_chart->spline;
  const auto offset_patch = [&](const double offset) {
    for (size_t i = 0; i < grazing_patch.poles.size(); ++i) {
      grazing_patch.poles[i].z = (i % 3 == 1 ? -.25 : .25) + offset;
    }
    return bspline_surface(grazing_patch);
  };
  const auto nearby = offset_patch(0x1p-24), crossing_patch = offset_patch(-0x1p-10);
  require(grazing_trim && nearby && crossing_patch,
          "Could not create two trims near the cutting plane");
  work = 128;
  const auto clearance = bound_mapped_spline_plane_roots(
      *grazing_trim, Edge{}, *nearby, flat_plane, work);
  require(clearance && clearance->empty(), "Could not bound the curved trim above the plane");
  work = 192;
  const auto crossings = bound_mapped_spline_plane_roots(
      *grazing_trim, Edge{}, *crossing_patch, flat_plane, work);
  require(crossings && crossings->size() == 2 && crossings->front().parameter[1] < .5 &&
              .5 < crossings->back().parameter[0] &&
              crossings->front().chart.min[0] <= .46875 &&
              .46875 <= crossings->front().chart.max[0] &&
              crossings->back().chart.min[0] <= .53125 &&
              .53125 <= crossings->back().chart.max[0],
          "A trim on both sides of the plane lost one of its crossings");

  // The lifted height is u - v. The two-span trim stays a fixed small
  // distance from the plane, including at its internal knot.
  constexpr double gap = 0x1p-17;
  const auto diagonal_patch = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, 0, 0}, {1, 0, 1}, {0, 1, -1}, {1, 1, 0}}, {1, 1, 1, 1}});
  const auto parallel_trim = bspline_curve(
      {1, {0, 0, .5, 1, 1}, {{.125, .125 + gap, 0}, {.5, .5 + gap, 0}, {.875, .875 + gap, 0}},
       {1, 1, 1}});
  require(diagonal_patch && parallel_trim, "Could not construct the near-parallel spline trim");
  work = 128;
  const auto parallel_clearance = bound_mapped_spline_plane_roots(
      *parallel_trim, Edge{}, *diagonal_patch, flat_plane, work);
  require(parallel_clearance && parallel_clearance->empty(),
          "Could not bound a two-span trim running close to the plane");
  auto crossing_data = *parallel_trim->spline;
  crossing_data.poles.back().y = .875 - gap;
  const auto shallow_crossing = bspline_curve(crossing_data);
  require(bool(shallow_crossing), "Could not build the shallow piecewise trim crossing");
  work = 256;
  const auto shallow_roots = bound_mapped_spline_plane_roots(
      *shallow_crossing, Edge{}, *diagonal_patch, flat_plane, work);
  require(shallow_roots && shallow_roots->size() == 1 &&
              .5 < shallow_roots->front().parameter[0] &&
              shallow_roots->front().parameter[0] <= .75 &&
              .75 <= shallow_roots->front().parameter[1],
          "The piecewise trim proof lost the shallow crossing inside its second span");
  const auto spatial_rim = bspline_curve(
      {1, {0, 0, .5, 1, 1}, {{.125, .125, -gap}, {.5, .5, -gap}, {.875, .875, 3 * gap}},
       {1, 1, 1}});
  const auto reversed_rim = bspline_curve(
      {1, {0, 0, .5, 1, 1}, {{.125, .125, gap}, {.5, .5, gap}, {.875, .875, -3 * gap}},
       {1, 1, 1}});
  require(spatial_rim && reversed_rim, "Could not build the two spatial rims");
  work = 256;
  require(detail::prove_shared_spline_plane_crossing(
              *spatial_rim, *shallow_crossing, *diagonal_patch, flat_plane, {.5, 1}, work),
          "Shifted roots with the same crossing direction should stay matched inside the span");
  work = 256;
  require(!detail::prove_shared_spline_plane_crossing(
              *reversed_rim, *shallow_crossing, *diagonal_patch, flat_plane, {.5, 1}, work),
          "The shared spline crossing accepted reversed endpoint signs");
  const auto smooth_parallel_trim = bspline_curve(
      {2, {0, 0, 0, .5, 1, 1, 1},
       {{.125, .125 + gap, 0}, {.3125, .3125 + gap, 0},
        {.6875, .6875 + gap, 0}, {.875, .875 + gap, 0}}, {1, 1, 1, 1}});
  require(bool(smooth_parallel_trim), "Could not construct the smooth near-parallel spline trim");
  work = 16384;
  const auto smooth_clearance = bound_mapped_spline_plane_roots(
      *smooth_parallel_trim, Edge{}, *diagonal_patch, flat_plane, work);
  require(smooth_clearance && smooth_clearance->empty(),
          "An ordinary spline knot lost its near-parallel plane clearance");

  constexpr double near_end = 0x1p-47;
  const Curve near_vertex{0, CurveKind::Line, {0, near_end, 0}, {1, 0, 0}};
  const Edge reversed_trim{0, 0, {2, 1}, 1, 0};
  work = 4096;
  require(!bound_mapped_spline_plane_roots(
              near_vertex, reversed_trim, *diagonal_patch, flat_plane, work),
          "A strict trim query accepted an enclosure touching a trim endpoint");
  work = 4096;
  const auto vertex_roots = detail::bound_vertex_trim_plane_roots(
      near_vertex, reversed_trim, *diagonal_patch, flat_plane, {true, false}, work);
  require(vertex_roots && vertex_roots->size() == 1 &&
              vertex_roots->front().parameter[0] == 0 &&
              near_end <= vertex_roots->front().parameter[1],
          "A transverse crossing next to the known vertex lost its tight enclosure");
  work = 4096;
  require(!detail::bound_vertex_trim_plane_roots(
              near_vertex, reversed_trim, *diagonal_patch, flat_plane, {false, true}, work),
          "Permission to enclose the upper vertex also changed the lower trim endpoint");

  Surface quadric;
  quadric.origin = {.5, .5, 0};
  quadric.u = {.25, 0, 0};
  quadric.v = {.125, .25, 0};
  quadric.w = {.0625, 0, .5};
  const Curve through_quadric{0, CurveKind::Line, {0, .625, 0}, {1, 0, 0}};
  const double offset = .25 * std::sqrt(.75);
  for (const auto kind : {SurfaceKind::Cylinder, SurfaceKind::Sphere}) {
    quadric.kind = kind;
    work = 8192;
    const auto hits = bound_mapped_quadric_roots(
        through_quadric, Edge{}, *flat_spline, quadric, work);
    require(hits && hits->size() == 2, "Did not prove both crossings of an affine quadric trim");
    for (size_t i = 0; i < hits->size(); ++i) {
      const double expected = .5625 + (i ? offset : -offset);
      require((*hits)[i].parameter[0] <= expected && expected <= (*hits)[i].parameter[1] &&
                  (*hits)[i].chart.min[0] <= expected && expected <= (*hits)[i].chart.max[0] &&
                  (*hits)[i].chart.min[1] <= .625 && .625 <= (*hits)[i].chart.max[1],
              "A quadric crossing left its native trim or owning spline chart");
    }
    const Curve tangent_trim{0, CurveKind::Line, {0, .75, 0}, {1, 0, 0}};
    require(!bound_mapped_quadric_roots(tangent_trim, Edge{}, *flat_spline, quadric, work),
            "A tangent quadric contact was treated as a transverse crossing");
  }

  quadric.kind = SurfaceKind::Cylinder;
  const auto quartic = bspline_curve(
      {4, {0, 0, 0, 0, 0, 1, 1, 1, 1, 1},
       {{0, .625, 0}, {.25, .625, 0}, {.5, .625, 0}, {.75, .625, 0}, {1, .625, 0}},
       {1, 1, 1, 1, 1}});
  require(bool(quartic), "Could not create the quartic carrier fixture");
  work = 8192;
  const auto spatial = detail::bound_spatial_quadric_roots(*quartic, Edge{}, quadric, work);
  require(spatial && spatial->size() == 2,
          "The original quartic carrier lost a cylinder root");
  for (size_t i = 0; i < spatial->size(); ++i) {
    const double expected = .5625 + (i ? offset : -offset);
    const auto &root = (*spatial)[i];
    require(root.parameter[0] <= std::min(expected, root.representative) &&
                std::max(expected, root.representative) <= root.parameter[1] &&
                std::abs(root.representative - expected) < 8 * std::numeric_limits<double>::epsilon(),
            "Shared spatial root lost its original bracket or its refined parameter");
  }

  // Each rational Bézier span is symmetric about its middle control point.
  // Its positive weights and increasing X controls give one crossing per span.
  RationalBSplineCurve weighted;
  weighted.degree = 6;
  weighted.knots = {0, 0, 0, 0, 0, 0, 0, .5, .5, .5, .5, .5, .5, 1, 1, 1, 1, 1, 1, 1};
  for (int span = 0; span < 2; ++span) {
    const std::array positions{0., 0., .25, .25, .25, .5, .5};
    const std::array weights{1., 2., 4., 8., 4., 2., 1.};
    for (size_t i = span; i < positions.size(); ++i) {
      weighted.poles.push_back({positions[i] + .5 * span, .5, 0});
      weighted.weights.push_back(weights[i]);
    }
  }
  const auto rational_trim = bspline_curve(std::move(weighted));
  require(bool(rational_trim), "Could not create the rational multi-span trim fixture");
  work = 512;
  const auto rational_roots = detail::bound_spatial_quadric_roots(
      *rational_trim, Edge{}, quadric, work);
  require(rational_roots && rational_roots->size() == 2,
          "Rational trim exceeded the work needed to prove both cylinder crossings");
  for (size_t i = 0; i < rational_roots->size(); ++i) {
    const double expected = .25 + .5 * i;
    const auto &root = (*rational_roots)[i];
    require(root.parameter[0] <= expected && expected <= root.parameter[1],
            "Rational span restriction lost its exact midpoint crossing");
  }

  const Curve generator{0, CurveKind::Line, {0, -.5, 0}, {0, 1, 0}};
  work = 4096;
  const auto lifted_rim = detail::bound_quadric_trim_spline_roots(
      generator, {0, 1}, quadric, flat_chart, work);
  require(lifted_rim && lifted_rim->size() == 1 &&
              lifted_rim->front().parameter[0] <= .5 && .5 <= lifted_rim->front().parameter[1] &&
              lifted_rim->front().chart.min[0] <= .75 && .75 <= lifted_rim->front().chart.max[0],
          "The cylinder's lifted seam missed a transverse root on the spline chart");
  const auto separated_rim = detail::bound_quadric_trim_spline_roots(
      generator, {0, .25}, quadric, flat_chart, work);
  require(separated_rim && separated_rim->empty(),
          "The cylinder's lifted seam reported a root on a separated trim");

  const auto sheet = bspline_surface(
      {1, 1, {0, 0, .25, .5, .75, 1, 1}, {0, 0, 1, 1}, 5, 2,
       {{0, 0, .125}, {.25, 0, .125}, {.5, 0, .125}, {.75, 0, .25}, {1, 0, .25},
        {0, 1, .125}, {.25, 1, .125}, {.5, 1, .125}, {.75, 1, .25}, {1, 1, .25}},
       {1, 1, 2, 1, 1, 1, 1, 2, 1, 1}});
  require(bool(sheet), "Could not make a multi-span rational surface");
  const Curve through_knot{0, CurveKind::Line, {.5, .25, -.5}, {0, 0, 1}};
  work = 2048;
  const auto at_knot = bound_curve_surface_roots(through_knot, {0, 1},
                                                {*sheet, {{0, 0}, {1, 1}}}, work);
  require(at_knot && at_knot->size() == 1,
          "An isolated crossing exactly at a continuous surface knot was lost or counted twice");
  const auto &knot_root = at_knot->front();
  require(knot_root.parameter[0] <= .625 && .625 <= knot_root.parameter[1] &&
              knot_root.chart.min[0] <= .5 && .5 <= knot_root.chart.max[0] &&
              knot_root.chart.min[1] <= .25 && .25 <= knot_root.chart.max[1],
          "The crossing enclosure does not contain the exact point on the knot");

  const Surface clip{0, SurfaceKind::Plane, {0, .25, 0}, {1, 0, 0}, {0, 0, 1}};
  const std::array knot_patches{SurfacePatch{*sheet, {{.49, .2}, {.51, .3}}},
                                SurfacePatch{clip, {{.44, .09}, {.56, .17}}}};
  std::array<std::array<double, 2>, 4> slopes;
  const auto knot_arc = bound_surface_intersection_patch(knot_patches, 0, &slopes);
  require(knot_arc.status == SurfacePatchStatus::RegularArc && slopes[2][0] > 0 &&
              knot_arc.enclosure[0].min[1] <= .25 && .25 <= knot_arc.enclosure[0].max[1] &&
              knot_arc.enclosure[1].min[0] <= .5 && .5 <= knot_arc.enclosure[1].max[0] &&
              knot_arc.enclosure[1].min[1] <= .125 && .125 <= knot_arc.enclosure[1].max[1],
          "The regular section stopped at a continuous knot instead of keeping both sides");

  const auto rational_rim = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, 0, .125}, {1, 0, .125}, {0, 1, .125}, {1, 1, .125}}, {1, 2, 1, 2}});
  require(bool(rational_rim), "Could not make the weighted outer-rim fixture");
  const Curve at_outer_rim{0, CurveKind::Line, {0, .25, -.5}, {0, 0, 1}};
  SurfacePatch continued{*rational_rim, {{-.01, .2}, {.01, .3}}};
  continued.continue_boundary_spans = true;
  work = 512;
  const auto continued_roots = bound_curve_surface_roots(at_outer_rim, {0, 1}, continued, work);
  require(continued_roots && continued_roots->size() == 1 &&
              continued_roots->front().parameter[0] <= .625 &&
              .625 <= continued_roots->front().parameter[1] &&
              continued_roots->front().chart.min[0] <= 0 &&
              0 <= continued_roots->front().chart.max[0],
          "A positive rational continuation lost the exact outer-rim root");
  continued.domain.min[0] = -1.25;
  require(!bound_curve_surface_root(at_outer_rim, {0, 1}, continued),
          "A rational continuation was certified across zero homogeneous weight");

  const double angle = -.25, height = .75, period = 2 * std::numbers::pi;
  const Vec3 point = quadric.origin + quadric.u * std::cos(angle) +
                     quadric.v * std::sin(angle) + quadric.w * height;
  const Vec3 padding{1e-10, 1e-10, 1e-10};
  const SurfaceBounds box{point - padding, point + padding};
  for (double shift : {0., period}) {
    const auto bounds = detail::enclose_quadric_chart(
        quadric, box, {{shift - 1, 0}, {shift + 1, 1}});
    require(bounds && bounds->min[0] <= shift + angle && shift + angle <= bounds->max[0] &&
                bounds->min[1] <= height && height <= bounds->max[1] &&
                bounds->max[0] - bounds->min[0] < 1e-7,
            "A crossing was lost or assigned the wrong periodic cylinder coordinates");
  }
  quadric.kind = SurfaceKind::Sphere;
  const Vec3 sphere_point = quadric.origin +
                            (quadric.u * std::cos(angle) + quadric.v * std::sin(angle)) *
                                std::cos(height) +
                            quadric.w * std::sin(height);
  const auto sphere_bounds = detail::enclose_quadric_chart(
      quadric, {sphere_point - padding, sphere_point + padding}, {{period - 1, 0}, {period + 1, 1}});
  require(sphere_bounds && sphere_bounds->min[0] <= period + angle &&
              period + angle <= sphere_bounds->max[0] &&
              sphere_bounds->min[1] <= height && height <= sphere_bounds->max[1] &&
              sphere_bounds->max[1] - sphere_bounds->min[1] < 1e-7,
          "A curved rim lost its bounded spherical latitude or longitude");
}

void check_stretched_cylinder_section_anchor()
{
  Surface cylinder{0, SurfaceKind::Cylinder, {}, {1, 0, 0}, {0, 1, 0}};
  cylinder.w = {0, 0, 1};
  Surface plane{0, SurfaceKind::Plane, {1, 0, 0}, {0, 1, 0}, {-0x1p-24, 0, 1}};
  const Vec3 near{std::nextafter(1., 0.), 0, 0};
  require(detail::prove_cylinder_section_endpoint(plane, cylinder, near, 0, 1e-9),
          "The original supports could not verify the stretched section endpoint");
  require(!detail::prove_cylinder_section_endpoint(plane, cylinder, near, .01, 1e-9) &&
              !detail::prove_cylinder_section_endpoint(
                  plane, cylinder, {near.x, near.y, 0x1p-18}, 0, 1e-9),
          "A different phase or distant point was accepted as the section endpoint");
  plane.v.x = 0;
  require(!detail::prove_cylinder_section_endpoint(plane, cylinder, near, 0, 1e-9),
          "The endpoint proof accepted a generator with no unique plane intersection");
}

void check_rounded_planar_line_clearance()
{
  const auto support = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{-1, 0, 0}, {1, 0, 0}, {-1, 1, 0}, {1, 1, 0}}, {1, 1, 1, 1}});
  require(bool(support), "Could not create clearance proof spline");
  const SurfacePatch patch{*support, {{0, 0}, {1, 1}}};
  const Surface plane{0, SurfaceKind::Plane, {0, 0x1p-40, 0}, {1, 0, 0}, {0, 0, 1}};
  Curve line{0, CurveKind::Line, {2, -0x1p-40, -1}, {0, 0, 2}};
  size_t work = 2048;
  const auto clear = detail::bound_projected_planar_trim_roots(line, {0, 1}, plane, 1, patch, work);
  require(clear && clear->empty(),
          "A separated native line and planar lift were not proved clear");
  line.origin.x = 0;
  work = 2048;
  const auto original = bound_curve_surface_roots(line, {0, 1}, patch, work);
  require(original && original->empty(), "The original line should miss the finite spline patch");
  work = 2048;
  const auto lifted = detail::bound_projected_planar_trim_roots(line, {0, 1}, plane, 1, patch, work);
  require(!lifted, "The projected line reaches the finite spline patch");
}

void check_rounded_planar_spline_crossing()
{
  constexpr double height = 0x1p-42;
  const auto border = bspline_curve({2, {0, 0, 0, 1, 1, 1},
                                     {{-1, .25, height}, {0, .75, height}, {1, .25, height}},
                                     {1, .75, 1}});
  const auto support = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, 0, -.5}, {0, 1, -.5}, {0, 0, .5}, {0, 1, .5}}, {1, 1, 1, 1}});
  require(border && support, "Could not create the rounded planar spline crossing");
  const Surface plane{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
  SurfacePatch patch{*support, {{0, 0}, {1, 1}}};
  size_t work = 32768;
  const auto roots = detail::bound_projected_planar_trim_roots(*border, {0, 1}, plane, 2, patch, work);
  require(roots && roots->size() == 1 &&
              roots->front().parameter[0] <= .5 && .5 <= roots->front().parameter[1] &&
              roots->front().chart.min[1] <= .5 && .5 + height <= roots->front().chart.max[1],
          "The same transverse crossing was not enclosed at both spline trim positions");

  // Each finite patch contains only one end of the interpolation. In either
  // order the full family is neither clear nor proven to have a common root.
  for (const bool lower : {false, true}) {
    patch.domain = {{0, lower ? .5 + height / 2 : 0}, {1, lower ? 1 : .5 + height / 2}};
    work = 32768;
    require(!detail::bound_projected_planar_trim_roots(*border, {0, 1}, plane, 2, patch, work),
            "A spline crossing outside the finite patch was treated as a common root or absence");
  }
}

void check_finite_surface_trim_clearance()
{
  const Surface horizontal{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
  const Surface vertical{0, SurfaceKind::Plane, {.75, 0, -.5}, {0, 1, 0}, {0, 0, 1}};
  const SurfaceDomain domain{{0, 0}, {1, 1}};
  const std::array charts{SurfacePatch{horizontal, domain}, SurfacePatch{vertical, domain}};
  require(certify_surface_patch_coverage(charts, {}, {512, 1, 32}).status !=
              SurfacePatchCoverageStatus::Complete,
          "The supporting charts share a line");

  const auto owner = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, 0, -.5}, {.75, 0, 0}, {0, 1, -.5}, {.75, 1, 0}}, {1, 1, 1, 1}});
  require(owner.has_value(), "Could not prepare the endpoint crossing's spline chart");
  const Curve map{0, CurveKind::Line, {0, .5, 0}, {1, 0, 0}};
  size_t endpoint_work = 4096;
  require(!bound_mapped_spline_surface_roots(map, {0, 1}, *owner, charts[0], endpoint_work),
          "An unsupported endpoint root was classified without the finite face");

  const auto folded = bspline_surface(
      {1, 1, {0, 0, .5, 1, 1}, {0, 0, 1, 1}, 3, 2,
       {{0, 0, -.25}, {.5, 0, .25}, {1, 0, -.25},
        {0, 1, -.25}, {.5, 1, .25}, {1, 1, -.25}}, {1, 1, 1, 1, 1, 1}});
  require(folded.has_value(), "Could not prepare the double-section spline chart");
  const std::array two_sections{SurfacePatch{*folded, {{0, .125}, {1, .875}}},
                                SurfacePatch{horizontal, {{0, -.25}, {1, 1.25}}}};
  std::vector<SurfaceCandidate> one_arc;
  for (int i = 1; i <= 7; ++i) {
    const double center = double(i) / 8;
    one_arc.push_back({{{.125, center - .09375}, {.375, center + .09375}},
                       {{.125, center - .1875}, {.375, center + .1875}}});
  }
  require(certify_surface_patch_coverage(two_sections, one_arc, {1024, 4096, 32}).status !=
              SurfacePatchCoverageStatus::Complete,
          "One regular arc hid a second intersection of the complete charts");

  for (const double right : {.5, .75, .875}) {
    const std::array<UVVertex, 4> points{{{1, {.125, .125}}, {2, {right, .125}},
                                         {3, {right, .875}}, {4, {.125, .875}}}};
    std::array<UVArc, 4> arcs;
    std::array<std::vector<UVArcUse>, 1> loops;
    for (size_t i = 0; i < points.size(); ++i) {
      const auto &a = points[i], &b = points[(i + 1) % points.size()];
      const Vec3 first{a.position[0], a.position[1], 0};
      const Vec3 last{b.position[0], b.position[1], 0};
      arcs[i] = {a.id, Curve{0, CurveKind::Line, first, last - first}, 0, 1, a.id, b.id};
      loops[0].push_back({a.id, false});
    }
    const auto trim = prepare_uv_trim_classifier(points, arcs, loops);
    require(trim.has_value(), "Could not prepare the finite rectangular face");
    size_t work = 16384;
    const auto clearance = detail::certify_trimmed_surface_clearance(
        charts, {&*trim, nullptr}, {512, 1, 32}, work);
    require((clearance.status == SurfacePatchCoverageStatus::Complete) == (right < .75),
            "Finite clearance must retain interior and boundary contacts");
    endpoint_work = 4096;
    const auto roots = bound_mapped_spline_surface_roots(
        map, {0, 1}, *owner, charts[0], endpoint_work, &*trim);
    require(right < .75 ? roots && roots->empty() : !roots,
            "Only an endpoint strictly outside the finite face may be discarded");
    work = 16384;
    const auto covered = detail::certify_trimmed_surface_coverage(
        two_sections, one_arc, {&*trim, nullptr}, {1024, 4096, 32}, work);
    require(right < .75 ? covered.status == SurfacePatchCoverageStatus::Complete &&
                             covered.covered > 0 :
                         covered.status != SurfacePatchCoverageStatus::Complete,
            "Finite arc coverage lost a second section that reaches the retained face");
  }
}

void check_surface_fit_in_thin_chart()
{
  const Surface flat{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
  const Surface upright{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 0, 1}};
  const std::array charts{SurfacePatch{flat, {{0, -1}, {1, 1}}},
                          SurfacePatch{upright, {{-.5, -1e-13}, {1.5, 1e-13}}}};
  const Curve map{0, CurveKind::Cubic, {}, {1, 0, 0}};
  Curve spatial = map;
  spatial.origin.z = 5e-12;
  size_t work = 256;
  const auto fit = bound_surface_intersection_fit(charts, spatial, {map, map}, 0, 1e-9, work);
  require(fit && 5e-12 <= *fit && *fit < 1e-10,
          "An unrelated thin chart direction inflated a regular arc's spatial error");
  spatial.origin.z = 5e-8;
  require(!bound_surface_intersection_fit(charts, spatial, {map, map}, 0, 1e-9, work),
          "A tighter correction bound accepted a fit outside the requested tolerance");

  const Surface shallow{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 1e-6}};
  const std::array near_parallel{charts[0], SurfacePatch{shallow, {{-.5, -1}, {1.5, 1}}}};
  Curve offset_map = map;
  offset_map.origin.y = 7e-12;
  spatial.origin = {0, offset_map.origin.y, 5e-12};
  const auto shared_error = bound_surface_intersection_fit(
      near_parallel, spatial, {offset_map, offset_map}, 0, 1e-9, work);
  require(shared_error && std::hypot(spatial.origin.y, spatial.origin.z) <= *shared_error &&
              *shared_error < 1e-10,
          "A shared offset of both maps was counted as separation of their lifted curves");
}

void check_reparameterized_boundary_match()
{
  const auto original = bspline_curve(
      {1, {0, 0, 1, 1}, {{0, 0, 0}, {1, 2, 0}}, {1, 1}});
  RationalBSplineCurve data{2, {4, 4, 4, 6, 6, 6},
                            {{0, 0, 0}, {.25, .5, 0}, {1, 2, 0}}, {1, 2, 1}};
  const auto equivalent = bspline_curve(data);
  data.poles[1].y += .01;
  const auto bowed = bspline_curve(std::move(data));
  require(original && equivalent && bowed, "Could not prepare the curve comparison fixture");
  const Edge first, second{0, 0, {}, 6, 4};
  size_t work = 65536;
  require(detail::prove_curve_graphs_match(*original, first, *equivalent, second, 1e-9, work),
          "Different parameters on one native curve failed geometric correspondence");
  work = 65536;
  require(!detail::prove_curve_graphs_match(*original, first, *bowed, second, 1e-9, work),
          "Coincident endpoints hid incompatible curve interiors");
  work = 2;
  require(!detail::prove_curve_graphs_match(*original, first, *equivalent, second, 1e-9, work),
          "A curve comparison returned a result beyond its proof budget");

  // Both coordinate components reverse along this arc, while x + y increases
  // through the whole interval. Compare with the same arc on a different domain.
  RationalBSplineCurve arc{2, {0, 0, 0, 1, 1, 1},
                           {{0, 0, 0}, {1.5, -.5, 0}, {1, 1, 0}}, {1, 1, 1}};
  const auto original_arc = bspline_curve(arc);
  arc.knots = {4, 4, 4, 6, 6, 6};
  const auto equivalent_arc = bspline_curve(arc);
  arc.poles[1].y += .01;
  const auto bowed_arc = bspline_curve(std::move(arc));
  require(original_arc && equivalent_arc && bowed_arc, "Could not prepare the oblique curve fixture");
  work = 65536;
  require(detail::prove_curve_graphs_match(
              *original_arc, first, *equivalent_arc, second, 1e-9, work),
          "Curves with coordinate reversals lost a common oblique projection");
  work = 65536;
  require(!detail::prove_curve_graphs_match(
              *original_arc, first, *bowed_arc, second, 1e-9, work),
          "An oblique projection accepted a different boundary");
}
}
static void check_spline_boundary_continuation()
{
  using Status = SurfacePatchStatus;
  const RationalBSplineSurface flat{1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
                                   {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}},
                                   {1, 1, 1, 1}};
  auto upright = flat;
  upright.poles = {{.5, 0, 0}, {.5, 1, -1}, {.5, 0, 1}, {.5, 1, 0}};
  const auto first = bspline_surface(flat), second = bspline_surface(upright);
  require(first && second, "Cannot create polynomial boundary continuation fixtures");
  const SurfacePatch a{*first, {{.49, 0}, {.51, .001}}};
  SurfacePatch b{*second, {{-.001, -.001}, {.002, .002}}};
  require(bound_surface_intersection_patch({a, b}, 1).status == Status::Unresolved,
          "An ordinary spline proof evaluated outside its authored chart");
  b.continue_boundary_spans = true;
  std::array<std::array<double, 2>, 4> derivatives;
  const auto proof = bound_surface_intersection_patch({a, b}, 1, &derivatives);
  require(proof.status == Status::RegularArc &&
              derivatives[2][0] > 0 && derivatives[3][0] > 0 &&
              proof.enclosure[0].min[0] <= .5 && .5 <= proof.enclosure[0].max[0],
          "The continued polynomial span lost its unique inward intersection");
  upright.weights.back() = 2;
  const auto weighted = bspline_surface(upright);
  require(bool(weighted), "Cannot create the weighted boundary continuation fixture");
  const auto rational = bound_surface_intersection_patch(
      {a, SurfacePatch{*weighted, b.domain, nullptr, nullptr, true}}, 1, &derivatives);
  require(rational.status == Status::RegularArc && derivatives[2][0] > 0 && derivatives[3][0] > 0,
          "The continued rational span lost its unique inward intersection");
}

static void check_swept_quadratic_trim_exclusion()
{
  const RationalBSplineSurface sweep{
      2, 1, {2, 2, 2, 5, 5, 5}, {-1, -1, 3, 3}, 3, 2,
      {{0, 0, 0}, {1, 0, 0}, {1, 1, 0},
       {.5, .25, 2}, {1.5, .25, 2}, {1.5, .25 + 1 + 1.0 / 256, 2}},
      {1, 1, 1, 1, 1, 1}};
  const auto support = bspline_surface(sweep);
  require(bool(support), "Could not prepare the swept quadratic fixture");
  const SurfacePatch target{*support, {{2, -1}, {5, 3}}};
  const auto segment = [](Vec3 a, Vec3 b) {
    return bspline_curve({1, {0, 0, 1, 1}, {a, b}, {1, 1}});
  };
  const auto clear = segment({.5, .25, 0}, {1, .5, 2});
  const auto hit = evaluate_spline(sweep, 3.5, 1);
  require(clear && hit, "Could not prepare the swept trim fixtures");
  const auto excludes = detail::make_spline_sweep_trim_exclusion(*clear, target, nullptr,
                                                                nullptr, -1);
  require(excludes && excludes(0, 1), "Failed to exclude a trim inside the sweep's control hull");

  const Vec3 transverse{.0625, 0, 0};
  const auto crossing = segment(hit->position - transverse, hit->position + transverse);
  require(bool(crossing), "Could not create the original trim crossing");
  const auto intersects = detail::make_spline_sweep_trim_exclusion(*crossing, target, nullptr,
                                                                  nullptr, -1);
  require(intersects && !intersects(0, 1), "Sweep drift removed a true trim crossing");

  const Surface plane{0, SurfaceKind::Plane, hit->position, {1, 0, 0}, {0, 1, 0}};
  const Vec3 displacement{0, 0, .25};
  const auto displaced = segment(hit->position - transverse + displacement,
                                  hit->position + transverse + displacement);
  require(bool(displaced), "Could not create the projected trim crossing");
  const auto projected = detail::make_spline_sweep_trim_exclusion(*displaced, target, nullptr,
                                                                 &plane, 2);
  require(projected && !projected(0, 1), "The exclusion proof lost the crossing on the lifted trim");
}

static void check_oblique_plane_clearance()
{
  const RationalBSplineSurface patch{1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
                                     {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}},
                                     {1, 1, 1, 1}};
  const auto separates = [&](double offset) {
    const Surface plane{0, SurfaceKind::Plane, {offset, 0, 0}, {1, 1, 0}, {1, 0, 1}};
    size_t boxes = 1, predicates = 32;
    return detail::certify_spline_plane_clearance(
        patch, {{0, 0}, {1, 1}}, nullptr, plane, {{0, 1}, {}, nullptr}, boxes, predicates);
  };
  require(separates(2) && separates(-2), "Oblique plane did not clear both sides of the patch");
  require(!separates(1) && !separates(-1), "Oblique plane lost a corner contact");
}

static void check_reused_trim_interval()
{
  const auto support = bspline_surface({1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
                                       {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}},
                                       {1, 1, 1, 1}});
  require(bool(support), "Could not prepare the trim proof cache fixture");
  const Curve spatial{0, CurveKind::Line, {}, {1, 0, .125}};
  const Curve map{0, CurveKind::Line, {}, {1, 0, 0}};
  const detail::ScopedParameterCurveProofs proofs;
  const auto check = [&](double start, double end, double tolerance, size_t work = 8192) {
    return detail::check_cached_parameter_curve(
        spatial, map, *support, Edge{0, 0, {}, start, end}, tolerance, nullptr, nullptr, work);
  };
  require(check(0, .25, .04).status == ParameterCurveStatus::Verified,
          "Could not certify the source trim interval");
  const auto reused = check(.125, .0625, .05, 1);
  require(reused.status == ParameterCurveStatus::Verified && reused.visited == 0,
          "A split trim failed to reuse its completed proof");
  require(check(.125, .0625, .001).status != ParameterCurveStatus::Verified,
          "A trim proof was reused at an uncertified tolerance");
  require(check(0, 1, .04).status != ParameterCurveStatus::Verified,
          "A trim proof was reused beyond its certified interval");
}

int main()
{
  {
    const long double step = std::ldexp(1.0L, -33);
    const std::array cases{std::array{1 + step, 1 - step, -1.0L},
                           std::array{-1 - step, 1 - step, 1.0L},
                           std::array{3.0L, .25L, -.75L},
                           std::array{3.0L, .25L, .5L},
                           std::array{std::numeric_limits<long double>::min(), .5L, 0.0L}};
    for (const auto &[a, b, c] : cases) {
      const long double expected = std::fma(a, b, c);
      const long double actual = detail::exact::fused_product_sum(a, b, c);
      require(actual == expected && std::signbit(actual) == std::signbit(expected),
              "Exact product cancellation disagrees with fused arithmetic");
    }
  }
  check_reused_trim_interval();
  check_oblique_plane_clearance();
  check_swept_quadratic_trim_exclusion();
  check_spline_boundary_continuation();
  check_simple_uv_curves();
  check_regular_spline_projection();
  check_collapsed_spline_projection();
  check_rational_bezier_correspondence();
  check_high_degree_bezier_correspondence();
  check_piecewise_bezier_correspondence();
  check_planar_line_map_for_linear_spline();
  check_clamped_planar_spline_map();
  check_translated_rational_arc_bounds();
  check_stretched_cylinder_section_anchor();
  check_rounded_planar_line_clearance();
  check_rounded_planar_spline_crossing();
  check_finite_surface_trim_clearance();
  check_surface_fit_in_thin_chart();
  check_reparameterized_boundary_match();
  check_surface_intersection_patches();
  {
    const auto support = bspline_surface(
        {1, 1, {.5,.5,1.5,1.5}, {-1,-1,1,1}, 2, 2,
         {{.5,-1,0}, {1.5,-1,0}, {.5,1,0}, {1.5,1,0}}, {1,1,1,1}});
    require(bool(support), "Could not create the cubic rim map support");
    Curve rim{0, CurveKind::Cubic, {.5,.25,0}, {.25,.125,0}, {.125,-.125,0},
              {-.0625,.0625,0}};
    verified(rim, rim, *support, 0, 1);
    rim.origin.x = std::nextafter(rim.origin.x, -1.);
    require(check_parameter_curve(rim, rim, *support, Edge{}, 1e-9).status !=
                ParameterCurveStatus::Verified,
            "A cubic map starting outside the original knot domain was accepted");
  }
  const double pi = std::numbers::pi;
  Surface cylinder;
  cylinder.kind = SurfaceKind::Cylinder;
  cylinder.origin = {3,-2,5}; cylinder.u = {2,.1,0};
  cylinder.v = {.3,1.5,.2}; cylinder.w = {.1,.2,3};
  Curve ring{0,CurveKind::Conic,cylinder.origin+cylinder.w*.2,cylinder.u,cylinder.v};
  Curve uv{0,CurveKind::Line,{0,.2,0},{1,0,0}};
  verified(ring,uv,cylinder,0,2*pi);
  verified(ring,uv,cylinder,2*pi,-pi/3);
  Curve seam = uv;
  seam.origin.x = 2*pi;
  verified(ring,seam,cylinder,0,pi/2);
  Curve bad{0,CurveKind::Cubic,{0,.2,0},{1,.01,0},{0,-.01,0}};
  const Edge unit{0,0,{},0,1};
  require(evaluate(bad,0) == evaluate(uv,0) && evaluate(bad,1) == evaluate(uv,1),
          "Interior-error fixture does not preserve endpoints");
  require(check_parameter_curve(ring,bad,cylinder,unit,1e-9).status ==
              ParameterCurveStatus::Mismatch,"Wrong UV interior passed on matching endpoints");
  Curve hidden{0,CurveKind::Cubic,{0,.2,0},{1,.005,0},{0,-.015,0},{0,.01,0}};
  for (double t : {0.,.5,1.})
    require(length(evaluate(hidden,t)-evaluate(uv,t)) < 1e-16,
            "Hidden-error fixture does not match endpoint/midpoint samples");
  const auto hidden_error = check_parameter_curve(ring,hidden,cylinder,unit,1e-9);
  require(hidden_error.status == ParameterCurveStatus::Mismatch && hidden_error.visited > 1,
          "Unsampled UV deviation passed whole-interval correspondence");
  require(check_parameter_curve(ring,uv,cylinder,{0,0,{},0,2*pi},1e-9,nullptr,nullptr,1).status ==
              ParameterCurveStatus::Limit,"Correspondence work exhaustion returned success");
  Curve not_flat = uv; not_flat.origin.z = .1;
  require(check_parameter_curve(ring,not_flat,cylinder,unit,1e-9).status ==
              ParameterCurveStatus::InvalidInput,"Non-planar UV curve accepted");

  Surface sphere = cylinder;
  sphere.kind = SurfaceKind::Sphere;
  const double latitude = .4;
  Curve circle{0,CurveKind::Conic,sphere.origin+sphere.w*std::sin(latitude),
               sphere.u*std::cos(latitude),sphere.v*std::cos(latitude)};
  verified(circle,{0,CurveKind::Line,{0,latitude,0},{1,0,0}},sphere,-1,2);
  // Zero latitude and its higher derivatives exercise sparse jet arithmetic.
  // A real latitude excursion must still fail even with matching endpoint and
  // midpoint values; structural zero shortcuts cannot discard small terms.
  Surface unit_sphere; unit_sphere.kind = SurfaceKind::Sphere;
  unit_sphere.u = {1,0,0}; unit_sphere.v = {0,1,0}; unit_sphere.w = {0,0,1};
  Curve equator{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  verified(equator,{0,CurveKind::Line,{}, {1,0,0}},unit_sphere,0,1);
  Curve latitude_excursion{0,CurveKind::Cubic,{}, {1,5e-7,0},
      {0,-1.5e-6,0},{0,1e-6,0}};
  for (double t : {0.,.5,1.})
    require(std::abs(evaluate(latitude_excursion,t).y) < 1e-20,
            "Sparse jet regression does not match the three sampled latitudes");
  require(check_parameter_curve(equator,latitude_excursion,unit_sphere,unit,1e-9).status ==
              ParameterCurveStatus::Mismatch,"Sparse arithmetic erased a nonzero spherical interior excursion");
  Curve base{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  Surface extrusion;
  extrusion.kind = SurfaceKind::Extrusion; extrusion.u = {0,0,2};
  extrusion.start = 0; extrusion.end = pi/2;
  verified({0,CurveKind::Conic,{0,0,.6},{1,0,0},{0,1,0}},
           {0,CurveKind::Line,{0,.3,0},{2/pi,0,0}},extrusion,0,pi/2,&base);
  Surface cone;
  cone.kind = SurfaceKind::Cone; cone.origin = {0,0,2};
  const Vec3 foot = evaluate(base,.4);
  verified({0,CurveKind::Line,foot,cone.origin-foot},
           {0,CurveKind::Line,{.4,0,0},{0,1,0}},cone,0,1,&base);
  Curve first{0,CurveKind::Line,{}, {2,0,0}};
  Curve last{0,CurveKind::Line,{0,0,1},{2,0,0}};
  Surface ruled;
  ruled.kind = SurfaceKind::Ruled; ruled.reverse_first = true;
  verified({0,CurveKind::Line,{1.5,0,.25},{-1,0,0}},
           {0,CurveKind::Line,{0,.25,0},{1,0,0}},ruled,0,1,&first,&last);
  Surface blend;
  blend.kind = SurfaceKind::Blend; blend.u = {1,0,0}; blend.v = {0,1,0};
  blend.blend[0] = {0,0,.2}; blend.blend[1] = {0,0,.3}; blend.blend_cot = .5;
  const Vec3 shift{0,0,.29};
  verified({0,CurveKind::Conic,{},blend.u+shift,blend.v-shift*.5},
           {0,CurveKind::Line,{0,.3,0},{1,0,0}},blend,0,1);

  // Spatial and UV rational splines share the original parameterization across
  // an interior knot. Their image is an affine cylinder generator.
  RationalBSplineCurve uv_spline{2,{0,0,0,1,2,2,2},
      {{.3,0,0},{.3,1,0},{.3,3,0},{.3,4,0}},{1,.5,.3,1}};
  auto spatial_spline = uv_spline;
  for (Vec3 &p : spatial_spline.poles)
    p = cylinder.origin+cylinder.u*std::cos(.3)+cylinder.v*std::sin(.3)+cylinder.w*p.y;
  const Curve spatial = *bspline_curve(spatial_spline), parameter = *bspline_curve(uv_spline);
  verified(spatial,parameter,cylinder,0,2);
  uv_spline.poles[1].y += .01;
  require(check_parameter_curve(spatial,*bspline_curve(uv_spline),cylinder,{0,0,{},0,2},1e-9).status ==
              ParameterCurveStatus::Mismatch,"Wrong spline interior passed correspondence");
  require(check_parameter_curve(ring,uv,extrusion,unit,1e-9).status ==
              ParameterCurveStatus::Unresolved,"Missing support profile was silently accepted");

  const Surface spline_patch = *bspline_surface({1,1,{0,0,1,1},{0,0,1,1},2,2,
      {{0,0,0},{1,0,0},{0,1,0},{1,1,1}},{1,1,1,1}});
  const Curve chart_edge{0,CurveKind::Line,{1,.5,0},{-.875,0,0}};
  const Curve space_edge{0,CurveKind::Line,{1,.5,.5},{-.875,0,-.4375}};
  verified(space_edge,chart_edge,spline_patch,1,0);
  Curve outside = chart_edge;
  outside.origin.x = .125;
  outside.u.x = std::nextafter(.875,1.);
  require(evaluate(outside,1).x == 1,
          "Outside fixture must round back to the active knot in ordinary evaluation");
  const Curve matching_space{0,CurveKind::Line,{.125,.5,.0625},
                             {outside.u.x,0,outside.u.x*.5}};
  require(check_parameter_curve(matching_space,outside,spline_patch,unit,1e-9).status !=
              ParameterCurveStatus::Verified,
          "A UV trim outside the chart was accepted after rounding to the boundary");

  // The trim retains the original spatial curve and stores a UV map on a shorter span.
  const Curve uncut_parabola = *bspline_curve(
      {2, {0, 0, 0, 1, 1, 1}, {{0, 0, 0}, {.5, 0, 0}, {1, 1, 0}}, {1, 1, 1}});
  const Curve clipped_chart = *bspline_curve(
      {1, {.25, .25, .75, .75}, {{0, 0, 0}, {1, 0, 0}}, {1, 1}});
  RationalBSplineSurface clipped_support{
      2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
      {{.25, .0625, 0}, {.5, .1875, 0}, {.75, .5625, 0},
       {.25, .0625, 1}, {.5, .1875, 1}, {.75, .5625, 1}},
      {1, 1, 1, 1, 1, 1}};
  const Edge clipped_edge{0, 0, {}, .25, .75};
  const auto clipped = check_parameter_curve(
      uncut_parabola, clipped_chart, *bspline_surface(clipped_support), clipped_edge,
      1e-9, nullptr, nullptr, 1);
  require(clipped.status == ParameterCurveStatus::Verified && clipped.visited == 1,
          "A shorter clamped UV span did not prove the original spatial curve");
  clipped_support.poles[1].y += .01;
  const auto warped = check_parameter_curve(
      uncut_parabola, clipped_chart, *bspline_surface(clipped_support), clipped_edge, 1e-9);
  require(warped.status == ParameterCurveStatus::Mismatch,
          "A shorter clamped UV span accepted a mismatched interior");

  // The same bilinear surface has different internal knots in u and v.
  RationalBSplineSurface patches{1,1,{0,0,.375,1,1},{0,0,.625,1,1},3,3,{},
                                 std::vector<double>(9,1)};
  for (double v : {0.,.625,1.}) {
    for (double u : {0.,.375,1.}) {
      patches.poles.push_back({u,v,u*v});
    }
  }
  const Surface multi_span = *bspline_surface(patches);
  const Curve diagonal_uv{0,CurveKind::Line,{.09375,0,0},{.75,1,0}};
  const Curve diagonal{0,CurveKind::Cubic,{.09375,0,0},{.75,1,.09375},{0,0,.75}};
  const Edge trim{0,0,{},.125,.875};
  const auto across = check_parameter_curve(diagonal,diagonal_uv,multi_span,trim,
                                             1e-9,nullptr,nullptr,3);
  require(across.status == ParameterCurveStatus::Verified && across.visited == 3,
          "A straight UV trim did not verify in the three crossed knot spans");
  require(check_parameter_curve(diagonal,diagonal_uv,multi_span,trim,1e-9,nullptr,nullptr,2)
              .status == ParameterCurveStatus::Limit,
          "Crossed knot spans bypassed the correspondence budget");

  const Curve shared_knot_uv{0,CurveKind::Line,{1,0,0},{-1,1,0}};
  const Curve shared_knot{0,CurveKind::Cubic,{1,0,0},{-1,1,1},{0,0,-1}};
  const auto shared = check_parameter_curve(shared_knot,shared_knot_uv,multi_span,
                                            {0,0,{},.875,.125},1e-9,nullptr,nullptr,2);
  require(shared.status == ParameterCurveStatus::Verified && shared.visited == 2,
          "A descending trim crossing two knots at once spent an extra interval");

  // Both knots occur at 3/7, between two doubles. The UV enclosure of that
  // interval intersects four distinct surface cells.
  const Curve rounded_uv{0,CurveKind::Line,{0,.25,0},{.875,.875,0}};
  const Curve rounded_space{0,CurveKind::Cubic,{0,.25,0},{.875,.875,.21875},
                            {0,0,.765625}};
  const Edge rounded_trim{0,0,{},.75,.125};
  const auto rounded = check_parameter_curve(rounded_space,rounded_uv,multi_span,rounded_trim,
                                             1e-9,nullptr,nullptr,6);
  require(rounded.status == ParameterCurveStatus::Verified && rounded.visited == 6,
          "The interval around a rounded knot crossing was not fully verified");
  require(check_parameter_curve(rounded_space,rounded_uv,multi_span,rounded_trim,
                                1e-9,nullptr,nullptr,5).status == ParameterCurveStatus::Limit,
          "The cells around a rounded knot crossing bypassed the work budget");

  const double below_knot = 3./7;
  const double above_knot = std::nextafter(below_knot,1.);
  const Edge bracket{0,0,{},below_knot,above_knot};
  auto displaced = patches;
  displaced.poles[4].z += .125;
  require(check_parameter_curve(rounded_space,rounded_uv,*bspline_surface(displaced),
                                bracket,1e-9).status != ParameterCurveStatus::Verified,
          "The knot enclosure hid a mismatch inside the bracket");

  const Curve straight_uv{0,CurveKind::Line,{0,.25,0},{.875,0,0}};
  const Curve spatial_knot = *bspline_curve({1,{0,0,above_knot,1,1},
      {{0,.25,0},{.875*above_knot,.25,.21875*above_knot},{.875,.25,.21875}},{1,1,1}});
  verified(spatial_knot,straight_uv,multi_span,bracket.start,bracket.end);

  // A full cylindrical wall stores distinct UV occurrences at its periodic seam.
  Model model;
  cylinder.id = model.next_id++; model.surfaces.push_back(cylinder);
  Selection selection;
  std::string error;
  Curve bottom{0,CurveKind::Conic,cylinder.origin,cylinder.u,cylinder.v};
  require(append_curve(model,bottom,0,2*pi,0,0,true,&selection,&error),error.c_str());
  const Edge lower = model.edges.back();
  Curve top = bottom; top.origin = top.origin+cylinder.w;
  require(append_curve(model,top,0,2*pi,0,0,true,&selection,&error),error.c_str());
  const Edge upper = model.edges.back();
  const Vec3 a = vertex(model,lower.vertices[0])->position;
  const Vec3 b = vertex(model,upper.vertices[0])->position;
  require(append_curve(model,*line(a,b),0,1,lower.vertices[0],upper.vertices[0],false,
                       &selection,&error),error.c_str());
  const Edge generator = model.edges.back();
  auto pc = [](Vec3 p, Vec3 d) { return std::make_shared<const Curve>(
      Curve{0,CurveKind::Line,p,d}); };
  Face wall;
  wall.id = model.next_id++; wall.surface = cylinder.id;
  wall.outer = {{lower.id,false,pc({0,0,0},{1,0,0})},
                {generator.id,false,pc({2*pi,0,0},{0,1,0})},
                {upper.id,true,pc({0,1,0},{1,0,0})},
                {generator.id,true,pc({0,0,0},{0,1,0})}};
  model.faces.push_back(wall);
  require(validate_source(model,&error),error.c_str());
  require(!validate(model),"Legacy editing accepted general curved UV data");
  const auto original = encode(model,{});
  const auto partitioned = partition_edges(model,std::vector<EdgeSplitPoint>{{lower.id,pi}},&error);
  require(bool(partitioned),error.c_str());
  require(partitioned->model.faces[0].outer.size() == 5 &&
          partitioned->model.faces[0].outer[2].parameter_curve->origin.x == 2*pi &&
          partitioned->model.faces[0].outer[4].parameter_curve->origin.x == 0,
          "Curved trim split lost the distinct seam occurrences");
  const auto bytes = encode(partitioned->model,{});
  const auto restored = decode(bytes.data(),bytes.size(),&error);
  require(bool(restored) && encode(restored->model,{}) == bytes,
          "Curved UV data did not survive native storage");
  require(encode(model,{}) == original,"Curved correspondence mutated source geometry");
  Model invalid = model;
  auto wrong = std::make_shared<Curve>(*wall.outer[0].parameter_curve);
  wrong->origin.y = .1;
  invalid.faces[0].outer[0].parameter_curve = wrong;
  require(!validate_source(invalid),"Storage validator accepted a mismatched curved UV map");
  {
    const detail::ScopedParameterCurveProofs proofs;
    require(validate_source(model), "Could not prove the original curved source");
    {
      const detail::ScopedParameterCurveProofs nested;
      require(validate_source(model), "Nested validation could not reuse the curved source");
    }
    require(!validate_source(invalid), "A changed trim reused the old proof");
    Model moved = model;
    moved.surfaces.front().origin = moved.surfaces.front().origin + Vec3{.1, .2, .3};
    require(!validate_source(moved), "A changed support reused the old proof");

    const Curve map{0, CurveKind::Line, {}, {0, 1, 0}};
    const Curve almost_axial{
        0, CurveKind::Line, cylinder.origin + cylinder.u, cylinder.w + Vec3{0, 0, .015625}};
    const Edge short_trim{0, 0, {}, 0, .125};
    const Edge long_trim{0, 0, {}, 0, 1};
    const auto verify = [&](const Edge &trim, double tolerance) {
      return detail::verify_source_parameter_curve(
          almost_axial, map, cylinder, trim, tolerance, nullptr, nullptr);
    };
    require(verify(short_trim, .00390625) && !verify(long_trim, .00390625),
            "A longer interval reused the proof for a shorter trim");
    require(!verify(short_trim, .0009765625), "A tighter tolerance reused a looser proof");
  }
  std::cout << "Native curved parameter correspondence tests passed\n";
}
