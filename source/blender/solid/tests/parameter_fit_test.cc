/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_parameter_curves.hh"
#include "SOL_face_regions.hh"
#include "SOL_intersections.hh"
#include "id_index.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>

using namespace blender::solid;
namespace {
void require(bool value, const std::string &message)
{
  if (!value) { std::cerr << message << '\n'; std::exit(1); }
}
void verify_fit(const Curve &c, const Edge &e, const Surface &s, SurfaceDomain domain,
                ParameterCurveFitOptions options = {})
{
  const auto fit = fit_parameter_curve(c,e,s,domain,options);
  require(fit.status == ParameterCurveStatus::Verified && bool(fit.curve),fit.message);
  require(fit.max_bound <= options.tolerance && fit.visited <= options.max_visits &&
          fit.segments <= options.max_segments,"Fit exceeded its accuracy or work policy");
  const auto independent = check_parameter_curve(c,*fit.curve,s,e,options.tolerance);
  require(independent.status == ParameterCurveStatus::Verified,
          "Generated UV curve failed an independent complete-interval correspondence check");
}

void check_short_planar_conic_map()
{
  const Surface plane{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
  const Curve conic{0, CurveKind::Conic, {0, 0, .0001}, {1, 0, -.0001}, {0, 1, 0}};
  const SurfaceDomain chart{{-1.1, -.2}, {1.1, .2}};
  const ParameterCurveFitOptions options{1e-8};
  // On the short trim, z = .0001 * (1 - cos(t)) stays within tolerance.
  verify_fit(conic, {0, 0, {}, -.01, .01}, plane, chart, options);
  verify_fit(conic, {0, 0, {}, .01, -.01}, plane, chart, options);
  require(!fit_parameter_curve(conic, {0, 0, {}, -.1, .1}, plane, chart, options).curve,
          "The lifted planar map hid an out-of-tolerance section of the conic");
}

void check_cone_maps()
{
  constexpr double quarter = std::numbers::pi / 2;
  const Curve carrier{1, CurveKind::Conic, {}, {2, 0, 0}, {0, 2, 0}};
  Surface cone;
  cone.id = 2;
  cone.kind = SurfaceKind::Cone;
  cone.origin = {0, 0, 2};
  cone.curve = carrier.id;
  cone.end = quarter;
  // The plane z = .75 + x/4 cuts the cone at this rational arc. Its native
  // Bézier parameter is shared by both faces and is not the cone angle.
  const Surface plane{0, SurfaceKind::Plane, {0, 0, .75}, {1, 0, .25}, {0, 1, 0}};
  const Curve rim{0, CurveKind::RationalQuadratic,
                  {1, 0, 1}, {1, 1, 1}, {0, 1.25, .75},
                  {1.25, 1.25 * std::sqrt(.5), 1}};
  const SurfaceDomain chart{{-.05, -.05}, {quarter + .05, .7}};
  ParameterCurveFitOptions options;
  options.tolerance = 1e-7;
  const Edge trim{0, 0, {}, 1, 0};
  const auto maps = map_intersection_curve(
      rim, trim, {cone, plane}, {chart, SurfaceDomain{{-4, -4}, {4, 4}}},
      options, {&carrier, nullptr});
  require(maps.status == ParameterCurveStatus::Verified && maps.curves[0] && maps.curves[1],
          "Two-sided cone cut maps failed: " + maps.message);
  require(maps.curves[0]->kind == CurveKind::BSpline &&
              maps.curves[1]->kind == CurveKind::RationalQuadratic,
          "Cone/Plane maps altered the native curve parameter");
  const auto mapped = check_parameter_curve(rim, *maps.curves[0], cone, trim,
                                              options.tolerance, &carrier);
  require(mapped.status == ParameterCurveStatus::Verified,
          "Returned cone map failed full-interval correspondence");
  auto apex_chart = chart;
  apex_chart.max[1] = 1;
  require(!fit_parameter_curve(rim, trim, cone, apex_chart, options, &carrier).curve,
          "A chart containing the cone apex was treated as regular");
  auto off_cone = rim;
  off_cone.u.z += .005;
  require(!fit_parameter_curve(off_cone, trim, cone, chart, options, &carrier).curve,
          "A rational rim leaving the cone between its endpoints received a map");

  Model model;
  model.next_id = 3;
  model.curves = {carrier};
  model.surfaces = {cone};
  std::string error;
  std::vector<Coedge> border;
  Id first = 0, previous = 0;
  auto add = [&](const Curve &curve, double start, double end, bool closes) {
    Selection selected;
    require(append_curve(model, curve, start, end, previous, closes ? first : 0, false,
                         &selected, &error),
            error);
    const Edge &e = model.edges.back();
    first = first ? first : e.vertices[0];
    previous = e.vertices[1];
    border.push_back({e.id, false});
  };
  add(carrier, 0, quarter, false);
  // Keep the band based on the exact stored carrier, rather than its duplicate.
  model.edges.back().curve = carrier.id;
  model.curves.pop_back();
  add(*line({0, 2, 0}, rim.v), 0, 1, false);
  add(rim, 1, 0, false);
  add(*line(rim.origin, {2, 0, 0}), 0, 1, true);
  const auto initial = encode(model, {});
  require(!initial.empty(), "Cone chart fixture was not a valid native source");
  Model drafted = model;
  drafted.faces.push_back({drafted.next_id++, cone.id, border, {}, 1});
  const IdIndex<Edge> edges(drafted.edges);
  const IdIndex<Curve> curves(drafted.curves);
  const auto unchanged = encode(drafted, {});
  require(!unchanged.empty(), "Unmapped oblique cone band was invalid");
  size_t work = 1;
  require(!complete_conical_trim_maps(drafted.faces.back(), cone, edges, curves, work, &error) &&
              encode(drafted, {}) == unchanged,
          "Cone chart preparation published a partial fit after running out of work");
  work = 1048576;
  require(complete_conical_trim_maps(drafted.faces.back(), cone, edges, curves, work, &error) &&
              validate_source(drafted, &error),
          "Could not prepare the original oblique cone band: " + error);
  const auto &prepared = drafted.faces.back().outer;
  require(prepared[0].parameter_curve->kind == CurveKind::Line &&
              prepared[1].parameter_curve->kind == CurveKind::Line &&
              prepared[2].parameter_curve->kind == CurveKind::BSpline,
          "Cone chart preparation lost an analytic border or flattened the oblique rim");
  FaceRegionOptions build;
  build.tolerance = options.tolerance;
  build.generate_missing_parameter_curves = true;
  build.generate_witnesses = true;
  const auto region = build_chart_regions(model, cone.id, chart,
                                           std::array{border}, build, &error);
  require(region && region->faces.size() == 1 && region->witnesses.size() == 1,
          "Regular cone chart could not reconstruct its native band: " + error);
  const auto query = classify_face_trim_point(region->model, region->model.faces.back(),
                                              region->witnesses[0].position, {}, &error);
  require(query == PointClassification::Inside, "Cone chart witness left its material trim");
  const auto saved = encode(region->model, {});
  const auto reopened = decode(saved.data(), saved.size(), &error);
  require(reopened && encode(reopened->model, {}) == saved &&
              encode(model, {}) == initial,
          "Cone chart lost its native edges or maps after save/reopen: " + error);
}

void check_spline_bordered_cone_face()
{
  const Curve carrier{1, CurveKind::Conic, {}, {2, 0, 0}, {0, 2, 0}};
  Surface cone;
  cone.id = 2;
  cone.kind = SurfaceKind::Cone;
  cone.origin = {0, 0, 2};
  cone.curve = carrier.id;
  cone.end = 1.5;
  Model source;
  source.next_id = 3;
  source.curves = {carrier};
  source.surfaces = {cone};
  std::string error;
  const auto position = [&](double u, double v) { return evaluate_cone(cone, carrier, u, v); };
  const auto border = [&](double u0, double u1, double v0, double v1, bool spline) {
    std::vector<Coedge> result;
    Id first = 0, previous = 0;
    const auto add = [&](const Curve &c, double start, double end, bool closes) {
      Selection selected;
      require(append_curve(source, c, start, end, previous, closes ? first : 0, false,
                           &selected, &error), error);
      const Edge &edge = source.edges.back();
      first = first ? first : edge.vertices[0];
      previous = edge.vertices[1];
      result.push_back({edge.id, false});
    };
    if (spline) {
      const double middle = (u0 + u1) / 2;
      const double weight = std::cos((u1 - u0) / 2);
      const Vec3 center = cone.origin * v0;
      const Vec3 pole = center + (position(middle, v0) - center) / weight;
      auto rim = bspline_curve({2, {0, 0, 0, 1, 1, 1},
                                {position(u0, v0), pole, position(u1, v0)}, {1, weight, 1}});
      require(bool(rim), "Could not create weighted spline trim");
      add(*rim, 0, 1, false);
    }
    else {
      const Curve rim{0, CurveKind::Conic, cone.origin * v0, carrier.u * (1-v0),
                      carrier.v * (1-v0)};
      add(rim, u0, u1, false);
    }
    add(*line(position(u1, v0), position(u1, v1)), 0, 1, false);
    const Curve upper{0, CurveKind::Conic, cone.origin * v1, carrier.u * (1-v1),
                      carrier.v * (1-v1)};
    add(upper, u1, u0, false);
    add(*line(position(u0, v1), position(u0, v0)), 0, 1, true);
    return result;
  };
  const auto reverse = [](std::vector<Coedge> &ring) {
    std::reverse(ring.begin(), ring.end());
    for (Coedge &use : ring) {
      use.reversed = !use.reversed;
    }
  };
  const auto outer = border(.1, 1.4, .1, .75, true);
  auto hole = border(.55, .95, .35, .55, false);
  reverse(hole);
  FaceRegionOptions options;
  options.generate_missing_parameter_curves = true;
  options.tolerance = 1e-7;
  auto region = build_chart_regions(source, cone.id, {{0, 0}, {1.5, .8}},
                                    std::array{outer, hole}, options, &error);
  require(region && region->faces.size() == 1, "Spline-bordered cone could not rebuild: " + error);
  Model &model = region->model;
  Face &face = model.faces.back();
  require(face.holes.size() == 1, "Cone reconstruction filled an opening");
  const std::array probes{position(.3, .45), position(.75, .45), position(.75, .85),
                          position(2., .45), cone.origin};
  const auto states = classify_face_trim_points(model, face.id, probes, {}, &error);
  require(states && *states == std::vector{PointClassification::Inside,
                                           PointClassification::Outside,
                                           PointClassification::Outside,
                                           PointClassification::Outside,
                                           PointClassification::Outside},
          "Mapped cone classified material, opening, or apex incorrectly: " + error);
  const auto check_display = [&](double sign) {
    const auto mesh = tessellate(model, 64, &error);
    require(mesh && !mesh->polygons.empty(), "Mapped cone did not tessellate: " + error);
    for (size_t i = 0; i < mesh->polygons.size(); ++i) {
      const auto &tri = mesh->polygons[i];
      const Vec3 p = (mesh->positions[tri[0]] + mesh->positions[tri[1]] +
                      mesh->positions[tri[2]]) / 3;
      const Vec3 n = mesh->corner_normals[i][0];
      require(sign * dot(n, {p.x, p.y, 0}) > 0, "Mapped cone reversed its border winding");
      const double u = std::atan2(p.y,p.x), v = p.z / 2;
      require(!(u > .57 && u < .93 && v > .37 && v < .53),
              "Mapped cone display covered the opening");
    }
  };
  check_display(1);
  reverse(face.outer);
  reverse(face.holes.front());
  check_display(-1);
  const auto saved = encode(model, {});
  const auto reopened = decode(saved.data(), saved.size(), &error);
  require(reopened && encode(reopened->model, {}) == saved,
          "Spline-bordered cone lost shape on reopen: " + error);
  face.holes.front().front().parameter_curve.reset();
  require(!validate_source(model), "Accepted a spline-bordered cone with a missing hole map");
}
}
int main()
{
  check_short_planar_conic_map();
  check_cone_maps();
  check_spline_bordered_cone_face();
  constexpr double pi = std::numbers::pi;
  Surface cylinder;
  cylinder.kind = SurfaceKind::Cylinder; cylinder.origin = {3,-2,5};
  cylinder.u = {2,.1,0}; cylinder.v = {.3,1.5,.2}; cylinder.w = {.1,.2,3};
  const Curve ring{0,CurveKind::Conic,cylinder.origin+cylinder.w*.2,cylinder.u,cylinder.v};
  const Edge interval{0,0,{},-.7,1.1};
  const SurfaceDomain domain{{-.8,0},{1.2,.5}};
  verify_fit(ring,interval,cylinder,domain);
  Edge reversed = interval; std::swap(reversed.start,reversed.end);
  verify_fit(ring,reversed,cylinder,domain);
  verify_fit(ring,interval,cylinder,{{2*pi-.8,0},{2*pi+1.2,.5}});
  // This exact oblique section has an axial sine/cosine term in its UV map;
  // merely checking endpoint or midpoint projections cannot certify the map.
  const Curve oblique{0,CurveKind::Conic,cylinder.origin+cylinder.w*.3,
      cylinder.u+cylinder.w*.12,cylinder.v+cylinder.w*.08};
  ParameterCurveFitOptions relaxed; relaxed.tolerance = 1e-7;
  verify_fit(oblique,{0,0,{},-.5,.8},cylinder,{{-.6,0},{.9,.6}},relaxed);
  Model patch;
  Surface patch_support = cylinder; patch_support.id = patch.next_id++;
  patch.surfaces.push_back(patch_support);
  Curve upper = oblique; upper.origin = upper.origin+cylinder.w*.35;
  std::vector<Coedge> border;
  Id first_vertex = 0, previous_vertex = 0;
  auto add = [&](const Curve &c, double a, double b, bool last) {
    std::string error;
    require(append_curve(patch,c,a,b,previous_vertex,last ? first_vertex : 0,false,nullptr,&error),error);
    const Edge &e = patch.edges.back();
    if (!first_vertex) first_vertex = e.vertices[0];
    previous_vertex = e.vertices[1]; border.push_back({e.id,false});
  };
  add(oblique,-.5,.8,false);
  add(*line(evaluate(oblique,.8),evaluate(upper,.8)),0,1,false);
  add(upper,.8,-.5,false);
  add(*line(evaluate(upper,-.5),evaluate(oblique,-.5)),0,1,true);
  const auto patch_before = encode(patch,{});
  FaceRegionOptions automatic; automatic.tolerance = relaxed.tolerance;
  automatic.generate_missing_parameter_curves = true; automatic.generate_witnesses = true;
  std::string patch_error;
  const auto mapped_patch = build_chart_regions(patch,patch_support.id,{{-.6,0},{.9,1}},
      std::vector<std::vector<Coedge>>{border},automatic,&patch_error);
  require(bool(mapped_patch) && mapped_patch->faces.size() == 1 && mapped_patch->witnesses.size() == 1,
          "Automatic oblique cylinder face maps failed: "+patch_error);
  size_t spline_maps = 0;
  for (const Coedge &use : mapped_patch->model.faces.back().outer)
    spline_maps += use.parameter_curve && use.parameter_curve->kind == CurveKind::BSpline;
  require(spline_maps >= 2,"Nonlinear oblique UV borders were replaced by unverified straight maps");
  const auto queried_patch = classify_face_trim_point(mapped_patch->model,mapped_patch->model.faces.back(),
      mapped_patch->witnesses[0].position,{},&patch_error);
  require(bool(queried_patch) && *queried_patch == PointClassification::Inside,
          "Generated oblique native face could not be queried: "+patch_error);
  const auto patch_bytes = encode(mapped_patch->model,{});
  const auto reloaded_patch = decode(patch_bytes.data(),patch_bytes.size(),&patch_error);
  require(bool(reloaded_patch) && encode(reloaded_patch->model,{}) == patch_bytes,
          "Generated nonlinear UV maps failed persistence");
  require(encode(patch,{}) == patch_before && mapped_patch->model.curves.size() == patch.curves.size() &&
          mapped_patch->model.edges.size() == patch.edges.size(),
          "Auxiliary UV map generation changed native 3D input geometry");
  Surface sphere = cylinder; sphere.kind = SurfaceKind::Sphere;
  const double latitude = .3;
  const Curve latitude_curve{0,CurveKind::Conic,sphere.origin+sphere.w*std::sin(latitude),
      sphere.u*std::cos(latitude),sphere.v*std::cos(latitude)};
  verify_fit(latitude_curve,interval,sphere,{{-.8,-.4},{1.2,.7}});
  const double longitude = .4;
  const Curve meridian{0,CurveKind::Conic,sphere.origin,
      sphere.u*std::cos(longitude)+sphere.v*std::sin(longitude),sphere.w};
  verify_fit(meridian,{0,0,{},-.4,.5},sphere,{{0,-.6},{.8,.7}});
  // Piecewise native knots and a derivative jump retain their original domain.
  const auto spatial = bspline_curve({1,{0,0,.4,1,1},
      {cylinder.origin+cylinder.u*std::cos(.2)+cylinder.v*std::sin(.2)+cylinder.w*.1,
       cylinder.origin+cylinder.u*std::cos(.2)+cylinder.v*std::sin(.2)+cylinder.w*.5,
       cylinder.origin+cylinder.u*std::cos(.2)+cylinder.v*std::sin(.2)+cylinder.w*.7},
      {1,1,1}});
  require(bool(spatial),"Piecewise fitting fixture failed");
  verify_fit(*spatial,{0,0,{},0,1},cylinder,{{0,0},{.4,1}});
  Surface plane; plane.origin = {2,-1,3}; plane.u = {2,.2,0}; plane.v = {.3,1.5,0};
  const Curve planar{0,CurveKind::Conic,plane.origin,plane.u,plane.v};
  const auto exact = fit_parameter_curve(planar,{0,0,{},0,pi},plane,{{-2,-2},{2,2}});
  require(exact.status == ParameterCurveStatus::Verified && exact.curve &&
          exact.curve->kind == CurveKind::Conic,"Plane fitting replaced an exact native conic");
  Surface flat;
  flat.u = {1,0,0};
  flat.v = {0,1,0};
  const Curve rotated{0, CurveKind::Conic, {}, {.6,.8,0}, {-.8,.6,0}};
  const Edge arc{0,0,{},0,pi/2};
  const SurfaceDomain chart{{-1.001,-1.001},{1.001,1.001}};
  const auto refined = fit_parameter_curve(rotated, arc, flat, chart);
  require(refined.status == ParameterCurveStatus::Verified && refined.curve &&
              refined.curve->kind == CurveKind::Conic && refined.visited > 1,
          "A rotated conic in the planar chart was rejected on its coarse bound");
  ParameterCurveFitOptions tiny; tiny.max_visits = 1;
  const auto limited_chart = fit_parameter_curve(rotated, arc, flat, chart, tiny);
  require(limited_chart.status == ParameterCurveStatus::Limit && !limited_chart.curve &&
              limited_chart.visited == tiny.max_visits,
          "Chart refinement ignored its work limit");
  require(!fit_parameter_curve(rotated, arc, flat, {{-1,-1},{1,.9}}).curve,
          "Chart refinement accepted an arc that exits its chart");
  const auto exhausted = fit_parameter_curve(oblique,{0,0,{},-.5,.8},cylinder,{{-.6,0},{.9,.6}},tiny);
  require(exhausted.status == ParameterCurveStatus::Limit && !exhausted.curve,
          "Verification limit returned a partial or unverified UV curve");
  tiny = {}; tiny.max_segments = 1;
  const auto too_few = fit_parameter_curve(oblique,{0,0,{},-.5,.8},cylinder,{{-.6,0},{.9,.6}},tiny);
  require(too_few.status == ParameterCurveStatus::Limit && !too_few.curve,
          "Segment limit returned an inaccurate fit");
  Curve off_surface = ring; off_surface.u = off_surface.u*1.2;
  require(!fit_parameter_curve(off_surface,interval,cylinder,domain).curve,
          "Off-surface source edge received a successful map");
  require(!fit_parameter_curve(ring,interval,cylinder,{{-.1,0},{.1,.5}}).curve,
          "An edge outside its chart received a successful map");
  require(!fit_parameter_curve(ring,{0,0,{},0,2*pi},cylinder,{{0,0},{2*pi,.5}}).curve,
          "Full angular wrap was accepted without chart splitting");
  require(!fit_parameter_curve(meridian,{0,0,{},0,pi/2},sphere,{{0,0},{.8,pi/2}}).curve,
          "A chart containing a sphere pole was silently fitted");
  tiny = {}; tiny.tolerance = 0;
  require(fit_parameter_curve(ring,interval,cylinder,domain,tiny).status ==
          ParameterCurveStatus::InvalidInput,"Invalid fitting tolerance accepted");
  require(fit_parameter_curve(ring,{0,0,{},1,1},cylinder,domain).status ==
          ParameterCurveStatus::InvalidInput,"Zero parameter interval accepted");

  // A support intersector supplies the 3D curve; one transaction creates both
  // incident maps without changing that curve or its original trimmed interval.
  Surface unit_sphere; unit_sphere.kind = SurfaceKind::Sphere;
  unit_sphere.u = {1,0,0}; unit_sphere.v = {0,1,0}; unit_sphere.w = {0,0,1};
  Surface tilted_plane; tilted_plane.u = {1,0,.3}; tilted_plane.v = {0,1,.2};
  const auto section = intersect_surfaces(Model{},unit_sphere,tilted_plane);
  require(section && section->state == SurfaceIntersectionState::Curves &&
          section->curves.size() == 1,"Plane/sphere mapping fixture failed");
  const Curve &cut = section->curves[0];
  const Edge trim{0,0,{},-.4,.6};
  const std::array<Surface,2> supports{unit_sphere,tilted_plane};
  const std::array<SurfaceDomain,2> charts{{{{2,-1},{4.5,1}},{{-2,-2},{2,2}}}};
  const auto maps = map_intersection_curve(cut,trim,supports,charts,relaxed);
  require(maps.status == ParameterCurveStatus::Verified && maps.curves[0] && maps.curves[1],
          "Two-sided sphere cut mapping failed: "+maps.message);
  require(maps.curves[0]->kind == CurveKind::BSpline && maps.curves[1]->kind == CurveKind::Conic,
          "Nonlinear sphere map was flattened or native planar conic was fitted");
  require(maps.visited <= relaxed.max_visits && maps.segments <= relaxed.max_segments &&
          maps.max_bound <= relaxed.tolerance,"Two-sided maps exceeded their combined budget");
  for (int i = 0; i < 2; ++i)
    require(check_parameter_curve(cut,*maps.curves[i],supports[i],trim,relaxed.tolerance).status ==
                ParameterCurveStatus::Verified,
            "Incident map failed independent whole-edge verification");
  const auto swapped_maps = map_intersection_curve(cut,trim,
      {tilted_plane,unit_sphere},{charts[1],charts[0]},relaxed);
  require(swapped_maps.status == ParameterCurveStatus::Verified && swapped_maps.curves[0] &&
          swapped_maps.curves[1],"Operand reversal broke two-sided mapping");
  Edge reverse_trim = trim; std::swap(reverse_trim.start,reverse_trim.end);
  const auto reverse_maps = map_intersection_curve(cut,reverse_trim,supports,charts,relaxed);
  require(reverse_maps.status == ParameterCurveStatus::Verified,
          "Descending intersection interval lost its original parameter mapping");
  auto wrong_charts = charts; wrong_charts[1] = {{10,10},{11,11}};
  const auto later_failure = map_intersection_curve(cut,trim,supports,wrong_charts,relaxed);
  require(later_failure.status != ParameterCurveStatus::Verified && !later_failure.curves[0] &&
          !later_failure.curves[1] && later_failure.visited > 0,
          "Failed second incident map published the first map or lost diagnostic work");
  // Each plane fit takes one segment. The shared cap must cover both together.
  auto one_segment = relaxed; one_segment.max_segments = 1;
  const auto segment_cap = map_intersection_curve(planar,{0,0,{},0,pi},
      {plane,plane},{{{{-2,-2},{2,2}},{{-2,-2},{2,2}}}},one_segment);
  require(segment_cap.status == ParameterCurveStatus::Limit && !segment_cap.curves[0] &&
          !segment_cap.curves[1] && segment_cap.segments == 1,
          "Incident maps each received a fresh segment budget");
  auto visit_cap = relaxed; visit_cap.max_visits = 1;
  const auto limited_maps = map_intersection_curve(cut,trim,supports,charts,visit_cap);
  require(limited_maps.status == ParameterCurveStatus::Limit && !limited_maps.curves[0] &&
          !limited_maps.curves[1] && limited_maps.visited <= visit_cap.max_visits,
          "Two-sided mapping ignored its shared verification budget");

  // Both the UV curve and the spatial edge are quadratic, and the surface
  // has a real slope change at the knot the UV curve crosses.
  RationalBSplineSurface kink;
  kink.u_degree = kink.v_degree = 1;
  kink.u_count = 2;
  kink.v_count = 3;
  kink.u_knots = {0, 0, 1, 1};
  kink.v_knots = {0, 0, .375, 1, 1};
  kink.poles = {{0,0,0}, {1,0,0}, {0,.375,0}, {1,.375,0}, {0,1,.625}, {1,1,.625}};
  kink.weights.assign(6, 1);
  const auto kink_support = bspline_surface(kink);
  const auto nonlinear_uv = bspline_curve({2, {0,0,0,1,1,1},
                                           {{0,0,0}, {.5,.25,0}, {1,1,0}}, {1,1,1}});
  RationalBSplineCurve spatial_kink{2, {0,0,0,.5,.5,1,1,1},
      {{0,0,0}, {.25,.125,0}, {.5,.375,0}, {.75,.625,.25}, {1,1,.625}}, {1,1,1,1,1}};
  const auto kink_edge = bspline_curve(spatial_kink);
  require(kink_support && kink_edge && nonlinear_uv, "Could not build the knot crossing fixture");
  const Edge crossing_interval{0, 0, {}, 0, 1};
  require(check_parameter_curve(*kink_edge, *nonlinear_uv, *kink_support, crossing_interval,
                                1e-9).status == ParameterCurveStatus::Verified,
          "Nonlinear UV verification failed across a surface knot");
  spatial_kink.poles[3].z += .01;
  const auto wrong_edge = bspline_curve(spatial_kink);
  require(wrong_edge &&
              check_parameter_curve(*wrong_edge, *nonlinear_uv, *kink_support, crossing_interval,
                                    1e-9).status != ParameterCurveStatus::Verified,
          "Knot crossing verification accepted a spatial edge that leaves the surface");
  std::cout << "Native parameter curve fitting tests passed\n";
}
