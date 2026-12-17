/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersections.hh"
#include "affine_source_internal.hh"
#include "SOL_clip.hh"
#include "spline_plane_face.hh"
#include "spline_plane_internal.hh"
#include "SOL_intersection_graph.hh"
#include "SOL_spline.hh"
#include "SOL_surface_search.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_classify.hh"
#include "SOL_face_regions.hh"
#include "line_plane_root.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <string_view>

using namespace blender::solid;
namespace {
void require(bool value, const std::string &message)
{
  if (!value) { std::cerr << message << '\n'; std::exit(1); }
}
Curve bezier(const std::vector<double> &heights, std::vector<double> weights = {})
{
  RationalBSplineCurve s;
  s.degree = int(heights.size())-1;
  s.knots.assign(heights.size(),0);
  s.knots.insert(s.knots.end(),heights.size(),1);
  if (weights.empty()) weights.assign(heights.size(),1);
  s.weights = weights;
  for (size_t i = 0; i < heights.size(); ++i) {
    s.poles.push_back({double(i),double(i*i)*.1,heights[i]});
  }
  const auto c = bspline_curve(s);
  require(bool(c),"Spline/plane fixture could not create a native curve");
  return *c;
}
void complete(const SplinePlaneIntersection &hits, const std::vector<double> &parameters,
               const std::string &context)
{
  require(hits.status == SplinePlaneStatus::Complete,context+": "+hits.message);
  require(hits.intersection.parameters == parameters,context+": lost or changed native roots");
  require(hits.roots.size() == parameters.size(),context+": lost isolating intervals");
  for (size_t i = 0; i < parameters.size(); ++i) {
    require(hits.roots[i].parameter == parameters[i] && hits.roots[i].lower <= parameters[i] &&
            hits.roots[i].upper >= parameters[i],context+": root escaped its original parameter bracket");
  }
}
Id patch(Model &model, const Curve &top)
{
  std::string error;
  const size_t first_edge = model.edges.size();
  require(append_curve(model,top,0,1,0,0,false,nullptr,&error),error);
  const Edge first = model.edges.back();
  const Vec3 a = evaluate(top,0), b = evaluate(top,1);
  Id previous = first.vertices[1];
  for (Vec3 point : {Vec3{b.x,-2,0},Vec3{a.x,-2,0},a}) {
    const auto segment = line(vertex(model,previous)->position,point);
    require(bool(segment),"Face border fixture has an empty line");
    require(append_curve(model,*segment,0,1,previous,point == a ? first.vertices[0] : 0,
                         false,nullptr,&error),error);
    previous = model.edges.back().vertices[1];
  }
  Surface support; support.id = model.next_id++;
  support.u = {1,0,0}; support.v = {0,1,0}; model.surfaces.push_back(support);
  Face f; f.id = model.next_id++; f.surface = support.id;
  for (size_t i = first_edge; i < model.edges.size(); ++i) {
    const auto map = planar_parameter_curve(model,model.edges[i].id,support.id,1e-9,&error);
    require(bool(map),error);
    f.outer.push_back({model.edges[i].id,false,std::make_shared<const Curve>(*map)});
  }
  model.faces.push_back(f);
  return f.id;
}

void check_reuses_verified_plane_trim()
{
  Model source;
  const Id id = patch(source, bezier({0, 0, 0}));
  const Face &boundary = *face(source, id);
  const Surface &plane = *surface(source, boundary.surface);
  const detail::ScopedSplineFaceTrims trims(source);

  size_t low_budget = 1;
  require(!detail::prepare_projected_plane_trim(source, boundary, plane, 1e-9, low_budget),
          "An unprepared curved trim exceeded the test budget");
  size_t initial_budget = 65536;
  const auto original = detail::prepare_projected_plane_trim(
      source, boundary, plane, 1e-9, initial_budget);
  require(original && initial_budget < 65536, "The curved plane trim needs a completed proof");

  low_budget = 1;
  const auto repeated = detail::prepare_projected_plane_trim(
      source, boundary, plane, 1e-9, low_budget);
  require(repeated && low_budget == 1 && repeated->axes == original->axes,
          "Reusing a verified trim should preserve its axes without repeating the proof");
  const auto inside = repeated->classifier.classify({1, -1});
  const auto outside = repeated->classifier.classify({1, 1});
  require(inside.status == UVArrangementStatus::Success && inside.inside &&
              outside.status == UVArrangementStatus::Success && !outside.inside,
          "Reusing a verified trim should preserve its region");

  low_budget = 1;
  require(!detail::prepare_projected_plane_trim(source, boundary, plane, 1e-10, low_budget),
          "A tighter tolerance must verify the border again");
  const Model copy = source;
  low_budget = 1;
  require(!detail::prepare_projected_plane_trim(
              copy, *face(copy, id), *surface(copy, boundary.surface), 1e-9, low_budget),
          "Matching IDs in another model must verify the border again");

  auto shifted = plane;
  shifted.origin.z += 1;
  size_t shifted_budget = 65536;
  require(!detail::prepare_projected_plane_trim(source, boundary, shifted, 1e-9, shifted_budget),
          "A different support with the same ID must verify the border again");
}

void check_plane_reuses_saved_spline_split()
{
  const auto carrier = bspline_curve({2,
                                     {0, 0, 0, 1, 1, 1},
                                     {{0, 2.565769133448963, 0},
                                      {1, 2.565769133448963, 0},
                                      {2, 1.884004326882466, 0}},
                                     {1, .70710678118654757, 1}});
  require(bool(carrier), "Could not build the saved spline split fixture");
  Model source;
  const Id owner = patch(source, *carrier);
  const Edge rim = source.edges.front();
  Surface cutter;
  cutter.origin = {0, 2.39978879439867, 0};
  cutter.u = {1, 0, 0};
  cutter.v = {0, 0, 1};
  const auto roots = intersect_spline_plane(*carrier, rim, cutter, {1e-9, 65536, 4194304, true});
  require(roots.status == SplinePlaneStatus::Complete && roots.roots.size() == 1 &&
              roots.roots.front().lower != roots.roots.front().upper,
          "The split fixture needs one rounded root on the unsplit carrier");
  const double root = roots.roots.front().parameter;
  const auto check_split = [&](double parameter, bool same_root) {
    const Vec3 position = evaluate(*carrier, parameter);
    const std::array event{IntersectionEvent{1, position, {{rim.id, parameter}}}};
    std::string error;
    const auto saved = reconcile_intersection_events(source, event, 1e-9, &error);
    require(bool(saved), error);
    const Id corner = saved->vertices.front().vertex;
    const std::array face_ids{owner};
    const auto recut = intersect_face_boundaries_plane(saved->model, face_ids, cutter);
    require(recut.status == BoundaryPlaneStatus::Resolved, recut.message);
    int count = 0;
    for (const IntersectionEvent &hit : recut.events) {
      const auto &attachment = hit.attachments.front();
      if (edge(saved->model, attachment.edge)->curve != rim.curve) {
        continue;
      }
      ++count;
      if (same_root) {
        require(hit.vertex == corner && hit.position == position && attachment.parameter == root,
                "An adjacent trim reported a duplicate point instead of the saved split");
      }
      else {
        require(hit.vertex == 0, "A distinct nearby split was mistaken for the plane root");
      }
    }
    require(count == (same_root ? 2 : 1), "The recut changed the spline boundary event count");
  };
  check_split(root, true);
  check_split(root - 1e-12, false);
}

void check_surface_sections(const Surface &plane)
{
  const std::array<double,4> heights{-.28125,.40625,-.40625,.28125};
  RationalBSplineSurface patch;
  patch.u_degree = 3;
  patch.v_degree = 2;
  patch.u_knots = {0,0,0,0,1,1,1,1};
  patch.v_knots = {0,0,0,1,1,1};
  patch.u_count = heights.size();
  patch.v_count = 3;
  for (size_t j = 0; j < patch.v_count; ++j) {
    for (size_t i = 0; i < patch.u_count; ++i) {
      const double weight = std::ldexp(1.,int((i+j)%3));
      patch.weights.push_back(weight);
      patch.poles.push_back({double(i),double(j),std::ldexp(heights[i],int(j))/weight});
    }
  }
  SplinePlaneOptions exact;
  exact.distance_tolerance = 0;
  const auto support = bspline_surface(patch);
  require(bool(support),"Could not store a weighted spline patch");
  const SurfaceDomain chart{{0,.125},{1,.875}};
  const auto sections = intersect_spline_surface_plane(*support,chart,plane,exact);
  require(sections.status == SplinePlaneStatus::Complete &&
              sections.state == SplinePlaneSectionState::Isolines && sections.isolines.size() == 3,
          "Weighted tensor section missed complete crossings: "+sections.message);
  for (size_t i = 0; i < sections.isolines.size(); ++i) {
    const auto &section = sections.isolines[i];
    const double u = .25 * (i+1);
    require(section.fixed_axis == 0 && section.root.lower == u && section.root.upper == u &&
                !section.root.tangent && section.varying_interval == std::array{.125,.875},
            "Section did not preserve its exact native parameter and transverse trim");
    for (double v : {.125,.375,.625,.875}) {
      const auto positioned = evaluate_spline(patch,u,v);
      require(positioned && std::abs(positioned->position.z) < 1e-14,
              "Section left the plane inside its varying interval");
    }
  }
  const auto curves = build_spline_plane_section_curves(*support,chart,plane,exact);
  require(curves.discovery.status == SplinePlaneStatus::Complete && curves.curves.size() == 3 &&
              curves.control_points == 9 && curves.verification_visits > 0,
          "Could not construct verified rational section curves: "+curves.discovery.message);
  Model stored;
  stored.surfaces.push_back(*support);
  stored.surfaces[0].id = stored.next_id++;
  for (size_t i = 0; i < curves.curves.size(); ++i) {
    const auto &section = curves.curves[i];
    const double fixed = curves.discovery.isolines[i].root.parameter;
    require(section.spatial.kind == CurveKind::BSpline &&
                section.spatial.spline->degree == patch.v_degree &&
                section.spatial.spline->knots == patch.v_knots,
            "Extracted section lost the varying axis's rational basis");
    const auto &range = section.interval;
    const Edge edge{0,0,{},range[0],range[1]};
    for (int k = 0; k <= 12; ++k) {
      const double t = std::lerp(range[0],range[1],k/12.);
      const auto sample = evaluate_spline(patch,fixed,t);
      const Vec3 position = evaluate(section.spatial,t);
      const Vec3 uv = evaluate(section.parameter_curves[0],t);
      const Vec3 plane_uv = evaluate(section.parameter_curves[1],t);
      require(sample && length(position-sample->position) < 1e-13 &&
                  uv == Vec3{fixed,t,0} &&
                  length(position-(plane.origin+plane.u*plane_uv.x+plane.v*plane_uv.y)) < 1e-13,
              "Section interior or its paired UV maps disagree with the original surfaces");
    }
    require(check_parameter_curve(section.spatial,section.parameter_curves[0],*support,edge,1e-9).status ==
                ParameterCurveStatus::Verified &&
                check_parameter_curve(section.spatial,section.parameter_curves[1],plane,edge,1e-9).status ==
                ParameterCurveStatus::Verified,
            "An extracted section lost full-interval support correspondence");
    require(append_curve(stored,section.spatial,range[0],range[1],0,0,false,nullptr),
            "Extracted rational section could not be stored as a native edge");
  }
  const auto bytes = encode(stored,{});
  const auto loaded = decode(bytes.data(),bytes.size());
  require(loaded && encode(loaded->model,{}) == bytes,
          "Extracted rational section curves changed on native reload");
  const auto limited_curves = build_spline_plane_section_curves(*support,chart,plane,exact,1e-9,65536,4);
  require(limited_curves.discovery.status == SplinePlaneStatus::Limit && limited_curves.curves.empty(),
          "Later section curve failure published an incomplete set of curves");
  const auto limited_maps = build_spline_plane_section_curves(*support,chart,plane,exact,1e-9,1);
  require(limited_maps.discovery.status == SplinePlaneStatus::Limit && limited_maps.curves.empty(),
          "Section map verification ignored its shared budget");
  const auto clipped = intersect_spline_surface_plane(*support,{{.25,.25},{.6,.75}},plane,exact);
  require(clipped.status == SplinePlaneStatus::Complete && clipped.isolines.size() == 2 &&
              clipped.isolines[0].root.parameter == .25 &&
              clipped.isolines[1].root.parameter == .5,
          "Chart clipping lost its endpoint root or kept a root outside the chart");
  const auto separated = intersect_spline_surface_plane(*support,{{.27,0},{.47,1}},plane);
  require(separated.status == SplinePlaneStatus::Complete &&
              separated.state == SplinePlaneSectionState::Separated && separated.isolines.empty(),
          "Chart strictly between roots was not certified separated");

  // The rows agree on a crossing station but do not have proportional heights.
  const auto nonproportional = bspline_surface(
      {2, 1, {0, 0, 0, 1, 1, 2, 2, 2}, {0, 0, 1, 1}, 5, 2,
       {{0, 0, -2}, {.5, 0, -1}, {1, 0, 0}, {1.5, 0, 1}, {2, 0, 2},
        {0, 1, -3}, {.5, 1, -1}, {1, 1, 0}, {1.5, 1, 2}, {2, 1, 3}},
       {1, .75, 1, .75, 1, 1, .875, 1, .875, 1}});
  require(bool(nonproportional), "Could not store the common knot fixture");
  const auto knot_section = intersect_spline_surface_plane(
      *nonproportional, {{0, 0}, {2, 1}}, plane, exact);
  require(knot_section.status == SplinePlaneStatus::Complete && knot_section.isolines.size() == 1 &&
              knot_section.isolines.front().fixed_axis == 0 &&
              knot_section.isolines.front().root.lower == 1 &&
              knot_section.isolines.front().root.upper == 1 &&
              !knot_section.isolines.front().root.tangent,
          "Nonproportional height rows lost their exact common knot section: " + knot_section.message);

  const auto two_knot_sections = bspline_surface(
      {2, 1, {0, 0, 0, 1, 1, 2, 2, 3, 3, 3}, {0, 0, 1, 1}, 7, 2,
       {{0, 0, -2}, {.5, 0, -1}, {1, 0, 0}, {1.5, 0, 1},
        {2, 0, 0}, {2.5, 0, 1}, {3, 0, 2},
        {0, 1, -3}, {.5, 1, -1}, {1, 1, 0}, {1.5, 1, 2},
        {2, 1, 0}, {2.5, 1, 1}, {3, 1, 3}},
       {1, .75, 1, .75, 1, .75, 1, 1, .875, 1, .875, 1, .875, 1}});
  require(bool(two_knot_sections), "Could not store the two-knot fixture");
  const auto two_roots = intersect_spline_surface_plane(
      *two_knot_sections, {{0, 0}, {3, 1}}, plane, exact);
  require(two_roots.status == SplinePlaneStatus::Complete && two_roots.isolines.size() == 2 &&
              two_roots.isolines[0].fixed_axis == 0 && two_roots.isolines[0].root.lower == 1 &&
              !two_roots.isolines[0].root.tangent && two_roots.isolines[1].fixed_axis == 0 &&
              two_roots.isolines[1].root.lower == 2 && two_roots.isolines[1].root.tangent,
          "Exact knot sections lost a crossing or tangent contact: " + two_roots.message);
  const auto one_root = intersect_spline_surface_plane(
      *two_knot_sections, {{0, 0}, {1.75, 1}}, plane, exact);
  require(one_root.status == SplinePlaneStatus::Complete && one_root.isolines.size() == 1 &&
              one_root.isolines[0].root.parameter == 1,
          "A control row for an out-of-chart knot interfered with the valid section");

  auto zero_column = *nonproportional->spline;
  for (size_t i = 0; i < zero_column.u_count; ++i) {
    zero_column.poles[i].z = 0;
  }
  const auto support_with_boundary = bspline_surface(zero_column);
  require(bool(support_with_boundary), "Could not store the zero transverse boundary fixture");
  const auto away_from_boundary = intersect_spline_surface_plane(
      *support_with_boundary, {{0, .125}, {2, .875}}, plane, exact);
  require(away_from_boundary.status == SplinePlaneStatus::Complete &&
              away_from_boundary.isolines.size() == 1 &&
              away_from_boundary.isolines.front().fixed_axis == 0 &&
              away_from_boundary.isolines.front().root.parameter == 1,
          "A zero exterior control column hid the exact section inside the trimmed chart");
  const auto with_boundary = intersect_spline_surface_plane(
      *support_with_boundary, {{0, 0}, {2, .875}}, plane, exact);
  require(with_boundary.status == SplinePlaneStatus::Unresolved,
          "One exact knot section omitted a separate zero boundary in the requested chart");

  RationalBSplineSurface oblique = patch;
  auto pose = [](Vec3 p) -> Vec3 { return {p.x+2,p.y-1,p.z+.25*p.x-.5*p.y+3}; };
  for (auto &pole : oblique.poles) {
    pole = pose(pole);
  }
  Surface tilted_plane;
  tilted_plane.origin = pose({});
  tilted_plane.u = pose({1,0,0})-tilted_plane.origin;
  tilted_plane.v = pose({0,1,0})-tilted_plane.origin;
  const auto posed_support = bspline_surface(oblique);
  require(bool(posed_support),"Could not store the posed spline patch");
  const auto tilted = intersect_spline_surface_plane(*posed_support,chart,tilted_plane,exact);
  require(tilted.status == SplinePlaneStatus::Complete && tilted.isolines.size() == 3 &&
              tilted.isolines[0].root.lower == .25 && tilted.isolines[2].root.upper == .75,
          "Oblique plane did not preserve all spline section roots");

  RationalBSplineSurface swapped;
  swapped.u_degree = patch.v_degree;
  swapped.v_degree = patch.u_degree;
  swapped.u_knots = patch.v_knots;
  swapped.v_knots = patch.u_knots;
  swapped.u_count = patch.v_count;
  swapped.v_count = patch.u_count;
  for (size_t v = 0; v < swapped.v_count; ++v) {
    for (size_t u = 0; u < swapped.u_count; ++u) {
      const size_t index = u*patch.u_count+v;
      swapped.poles.push_back(patch.poles[index]);
      swapped.weights.push_back(patch.weights[index]);
    }
  }
  const auto transposed_support = bspline_surface(swapped);
  require(bool(transposed_support),"Could not store a transposed spline patch");
  const auto transposed = intersect_spline_surface_plane(*transposed_support,
                                                          {{.125,0},{.875,1}},plane,exact);
  require(transposed.status == SplinePlaneStatus::Complete && transposed.isolines.size() == 3 &&
              transposed.isolines[1].fixed_axis == 1 && transposed.isolines[1].root.parameter == .5,
          "Complete spline sections depended on which axis varied");
  const auto transposed_curves = build_spline_plane_section_curves(
      *transposed_support,{{.125,0},{.875,1}},plane,exact);
  require(transposed_curves.discovery.status == SplinePlaneStatus::Complete &&
              transposed_curves.curves.size() == 3 &&
              transposed_curves.discovery.isolines[0].fixed_axis == 1,
          "Could not construct section curves after swapping the surface axes");

  // A root bracket locates the true section, but its rounded representative
  // does not authorize publishing a curve at that parameter.
  const RationalBSplineSurface irrational{2,1,{0,0,0,1,1,1},{0,0,1,1},3,2,
      {{0,0,-.5},{.5,0,-.5},{1,0,.5},{0,1,-.5},{.5,1,-.5},{1,1,.5}},
      {1,1,1,1,1,1}};
  const auto approximate_support = bspline_surface(irrational);
  require(bool(approximate_support),"Could not create approximate-root section fixture");
  const auto approximate = build_spline_plane_section_curves(
      *approximate_support,{{0,0},{1,1}},plane);
  require(approximate.discovery.status == SplinePlaneStatus::Unresolved &&
              approximate.curves.empty(),
          "An approximate root representative became a native section curve");

  // One bit of change can move a zero set away from an isoline.
  patch.poles.back().z = std::nextafter(patch.poles.back().z,INFINITY);
  const auto changed = bspline_surface(patch);
  require(bool(changed),"Could not store the perturbed spline patch");
  const auto unproved = intersect_spline_surface_plane(*changed,chart,plane,exact);
  require(unproved.status == SplinePlaneStatus::Unresolved && unproved.isolines.empty(),
          "Approximately proportional heights were mistaken for a complete zero set");
  for (auto &pole : patch.poles) {
    pole.z = 0;
  }
  const auto flat = bspline_surface(patch);
  require(bool(flat),"Could not store the coincident spline patch");
  const auto coincident = intersect_spline_surface_plane(*flat,chart,plane,exact);
  require(coincident.status == SplinePlaneStatus::Complete &&
              coincident.state == SplinePlaneSectionState::Coincident && coincident.isolines.empty(),
          "A coincident patch was mistaken for an isolated section");

  exact.max_coefficient_updates = 12;
  const auto limited = intersect_spline_surface_plane(*support,chart,plane,exact);
  require(limited.status == SplinePlaneStatus::Limit && limited.isolines.empty(),
          "Spline section proof exhaustion left publishable roots");
}

void check_isolated_spline_plane_contacts(const Surface &plane)
{
  RationalBSplineSurface patch{2, 2, {0, 0, 0, 1, 1, 1}, {0, 0, 0, 1, 1, 1}, 3, 3,
                               {{0, 0, 0}, {.5, 0, 0}, {1, 0, 1},
                                {0, .5, 0}, {.5, .5, 0}, {1, .5, 1},
                                {0, 1, 1}, {.5, 1, 1}, {1, 1, 0}},
                               {1, 1, 1, 1, 1, 2, 2, 2, 3}};
  const SurfaceDomain chart{{0, 0}, {1, 1}};
  const auto section = [&](const RationalBSplineSurface &data) {
    const auto support = bspline_surface(data);
    require(bool(support), "Could not build the isolated contact fixture");
    return build_spline_plane_section_curves(*support, chart, plane);
  };
  for (const double side : {1.0, -1.0}) {
    auto posed = patch;
    for (Vec3 &pole : posed.poles) {
      pole.z *= side;
    }
    const auto contacts = section(posed);
    require(contacts.discovery.status == SplinePlaneStatus::Complete &&
                contacts.discovery.state == SplinePlaneSectionState::PointContacts &&
                contacts.discovery.point_contacts ==
                    std::vector<std::array<double, 2>>{{0, 0}, {1, 1}} &&
                contacts.curves.empty(),
            "A one-sided rational patch did not retain its two isolated chart contacts");
  }

  // A tiny crossing still has both exact signs and cannot be an isolated touch.
  patch.poles.front().z = -0x1p-52;
  const auto crossing = section(patch);
  require(crossing.discovery.state != SplinePlaneSectionState::PointContacts &&
              crossing.discovery.point_contacts.empty(),
          "A real crossing was dropped as a one-sided point contact");

  patch.poles.front().z = 0;
  patch.poles[2].z = 0;
  const auto edge_contact = section(patch);
  require(edge_contact.discovery.state != SplinePlaneSectionState::PointContacts &&
              edge_contact.discovery.point_contacts.empty(),
          "A coinciding chart edge was dropped as disconnected point contacts");

  // The u axis clamps at its active start even though an exterior knot
  // precedes it. The v axis has periodic-style exterior knot spans.
  RationalBSplineSurface multi{
      2, 2, {-1, 0, 0, 0, 1, 1, 2, 2, 2}, {-1, 0, 0, 1, 1, 2, 2, 3}, 6, 5};
  for (size_t v = 0; v < multi.v_count; ++v) {
    for (size_t u = 0; u < multi.u_count; ++u) {
      const bool contact = (u == 1 && v == 0) || (u == 3 && v == 2);
      multi.poles.push_back({double(u), double(v), contact ? 0.0 : 1.0});
      multi.weights.push_back(1.0 + (u + v) % 3);
    }
  }
  const auto multi_support = bspline_surface(multi);
  require(bool(multi_support), "Could not build the multispan contact fixture");
  const auto contacts = intersect_spline_surface_plane(*multi_support, {{0, 0}, {2, 2}}, plane);
  require(contacts.status == SplinePlaneStatus::Complete &&
              contacts.state == SplinePlaneSectionState::PointContacts &&
              contacts.point_contacts == std::vector<SurfaceUV>{{0, 0}, {1, 1}},
          "Isolated contacts were lost at an active endpoint or repeated interior knot");
  const auto clipped = intersect_spline_surface_plane(
      *multi_support, {{.125, .125}, {1.875, 1.875}}, plane);
  require(clipped.state == SplinePlaneSectionState::PointContacts &&
              clipped.point_contacts == std::vector<SurfaceUV>{{1, 1}},
          "A multispan contact outside the requested chart was retained");
}

void check_trimmed_surface_sections(const Surface &plane)
{
  // S(u,v) = (u+v²/4, v, (u-1/2)(1+v)). Its plane section is the
  // parabola (1/2+v²/4, v, 0) in the original v parameter.
  const RationalBSplineSurface data{1,2,{0,0,1,1},{0,0,0,1,1,1},2,3,
      {{0,0,-.5},{1,0,.5},{0,.5,-.75},{1,.5,.75},{.25,1,-1},{1.25,1,1}},
      {1,1,1,1,1,1}};
  auto support = bspline_surface(data);
  require(bool(support),"Invalid trimmed spline support");
  auto fixture = [&](bool hole, double plane_low, double plane_high, bool corner = false,
                     bool plane_corner = false, bool rounded_spline_border = false,
                     const Surface *spline_override = nullptr,
                     const Curve *plane_left_border = nullptr) {
    Model model;
    std::array<Id,2> faces;
    for (size_t side = 0; side < 2; ++side) {
      Surface s = side == 0 ? (spline_override ? *spline_override : *support) : plane;
      s.id = model.next_id++;
      model.surfaces.push_back(s);
      Face f;
      f.surface = s.id;
      auto loop = [&](const std::vector<Vec3> &corners) {
        std::vector<Id> vertices(corners.size());
        for (size_t i = 0; i < corners.size(); ++i) {
          const auto &uv = corners[i];
          const auto sample = side == 0 ? evaluate_spline(*s.spline,uv.x,uv.y) : std::nullopt;
          require(side != 0 || bool(sample),"Invalid spline trim vertex");
          vertices[i] = model.next_id++;
          model.vertices.push_back({vertices[i],sample ? sample->position : uv});
        }
        std::vector<Coedge> result;
        for (size_t i = 0; i < vertices.size(); ++i) {
          const size_t j = (i+1)%vertices.size();
          if (side == 1 && plane_left_border && j == 0) {
            std::string error;
            require(append_curve(model, *plane_left_border, plane_low, plane_high,
                                 vertices[j], vertices[i], false, nullptr, &error), error);
            result.push_back({model.edges.back().id, true});
            continue;
          }
          const int varying = corners[i].x == corners[j].x ? 1 : 0;
          const bool reversed = corners[i][varying] > corners[j][varying];
          const size_t first = reversed ? j : i, last = reversed ? i : j;
          Curve map;
          map.origin = corners[first];
          map.origin[varying] = 0;
          map.u[varying] = 1;
          Curve spatial = map;
          double start = corners[first][varying], end = corners[last][varying];
          if (side == 0) {
            if (rounded_spline_border && varying == 0) {
              // This surface is affine in u. Use the original straight border
              // with an interval of [0,1] for a UV width of 7/8.
              spatial = *line(vertex(model,vertices[first])->position,
                              vertex(model,vertices[last])->position);
              map.origin.x = start;
              map.u.x = end-start;
              start = 0;
              end = 1;
            }
            else {
              const auto iso = spline_isocurve(*s.spline,1-varying,map.origin[1-varying]);
              require(bool(iso),"Could not make native spline trim support");
              spatial = *bspline_curve(*iso);
            }
          }
          std::string error;
          require(append_curve(model,spatial,start,end,
                               vertices[first],vertices[last],false,nullptr,&error),error);
          result.push_back({model.edges.back().id,reversed,std::make_shared<const Curve>(map)});
        }
        return result;
      };
      if (side == 0) {
        const double right = rounded_spline_border ? .875 : 1;
        f.outer = corner ? loop({{0,0,0},{1,0,0},{1,1,0},{.5,1,0},{0,1,0}}) :
                           loop({{0,0,0},{right,0,0},{right,1,0},{0,1,0}});
        if (hole) {
          f.holes.push_back(loop({{.25,.375,0},{.25,.625,0},{.75,.625,0},{.75,.375,0}}));
        }
      }
      else {
        const double left = plane_corner ? .5 : .25;
        const Vec3 lower = plane_left_border ? evaluate(*plane_left_border, plane_low) :
                                              Vec3{left,plane_low,0};
        const Vec3 upper = plane_left_border ? evaluate(*plane_left_border, plane_high) :
                                              Vec3{left,plane_high,0};
        f.outer = loop({lower,{1,plane_low,0},{1,plane_high,0},upper});
      }
      faces[side] = f.id = model.next_id++;
      model.faces.push_back(std::move(f));
    }
    return std::pair{std::move(model),faces};
  };
  const SurfaceDomain chart{{0,0},{1,1}};
  // The profile is rational and the two ruling rows have different widths.
  // The plane section uses the same independent U, with a non-affine V.
  for (bool reversed : {false, true}) {
    RationalBSplineSurface variable{2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
                                    {{.5, 0, -.5}, {.5, .5, -1}, {.75, 1, -.5},
                                     {.5, 0, .5}, {.5, .5, .25}, {.75, 1, 1.5}},
                                    {1, .75, 1, 1, .75, 1}};
    if (reversed) {
      std::swap_ranges(variable.poles.begin(), variable.poles.begin() + 3,
                       variable.poles.begin() + 3);
    }
    const auto axial = bspline_surface(variable);
    require(bool(axial), "Invalid variable-width axial spline");
    auto [body, ids] = fixture(false, -.25, 1.25, false, false, false, &*axial);
    std::string error;
    const auto graph = build_spline_plane_face_graph(body, ids[0], ids[1], chart, {}, &error);
    require(graph && graph->cuts.size() == 1, "Variable-width axial section failed: " + error);
    const auto &cut = graph->cuts.front();
    const Edge &segment = *edge(graph->model, cut.edge);
    const Curve &carrier = *curve(graph->model, segment.curve);
    require(carrier.kind == CurveKind::BSpline && segment.start == 0 && segment.end == 1 &&
                evaluate(carrier, 0) == Vec3{.5, 0, 0} && evaluate(carrier, 1) == Vec3{.75, 1, 0},
            "Variable-width axial section lost its native endpoints");
    const auto occurrence = std::ranges::find(cut.uses, ids[0], &IntersectionFaceArc::face);
    require(occurrence != cut.uses.end() && bool(occurrence->use.parameter_curve),
            "Variable-width axial section lost its chart map");
    for (double u : {.125, .5, .875}) {
      const double w0 = (1 - u) * (1 - u), w1 = 1.5 * u * (1 - u), w2 = u * u;
      const double v = (.5 * w0 + w1 + .5 * w2) / (w0 + 1.25 * w1 + 2 * w2);
      const Vec3 uv{u, reversed ? 1 - v : v, 0};
      const auto point = evaluate_spline(variable, uv.x, uv.y);
      require(point && length(point->position - evaluate(carrier, u)) < 1e-13 &&
                  length(evaluate(*occurrence->use.parameter_curve, u) - uv) < 1e-13,
              "Variable-width axial section lost the exact projected profile or its chart");
    }
  }
  auto [model,faces] = fixture(true,.125,.875);
  const auto before = encode(model,{});
  require(!before.empty(),"Invalid original plane/spline face fixture");
  std::string error;
  const auto display = tessellate(model, 64, &error);
  require(bool(display), "Spline face with a hole could not be displayed: " + error);
  require(display->corner_parameters.size() == display->polygons.size(),
          "Spline display lost per-polygon chart data");
  double displayed_chart_area = 0;
  for (size_t i = 0; i < display->polygons.size(); ++i) {
    if (display->face_source[i] != faces[0]) {
      require(display->corner_parameters[i].empty(),
              "Planar display incorrectly inherited a spline chart");
      continue;
    }
    const auto &polygon = display->polygons[i];
    require(polygon.size() == 3, "Spline display face should be a triangle");
    const auto &parameters = display->corner_parameters[i];
    require(parameters.size() == polygon.size(), "Spline chart lost a display corner");
    auto uv = [&](size_t corner) {
      const Vec3 p = display->positions[polygon[corner]];
      const auto &parameter = parameters[corner];
      require(std::abs(parameter[0] - (p.x - p.y * p.y / 4)) < 1e-12 &&
                  std::abs(parameter[1] - p.y) < 1e-12,
              "Spline display corner does not lie at its recorded chart parameter");
      return Vec3{parameter[0], parameter[1], 0};
    };
    const Vec3 a = uv(0), b = uv(1), c = uv(2);
    const double area = cross(b - a, c - a).z / 2;
    require(area > 0, "Spline display produced a collapsed or reversed chart triangle");
    displayed_chart_area += area;
  }
  require(std::abs(displayed_chart_area - .875) < 1e-10,
          "Spline display filled the hole or dropped part of the face");
  const auto graph = build_spline_plane_face_graph(model,faces[0],faces[1],chart,{},&error);
  require(graph && graph->cuts.size() == 2 && graph->partitions.size() == 4,error);
  const std::array expected{std::array{.125,.375},std::array{.625,.875}};
  for (size_t i = 0; i < graph->cuts.size(); ++i) {
    const auto &cut = graph->cuts[i];
    const Edge &e = *edge(graph->model,cut.edge);
    const Curve &c = *curve(graph->model,e.curve);
    const double midpoint = (e.start+e.end)/2;
    require(std::array{e.start,e.end} == expected[i] && cut.uses.size() == 2 &&
                c.kind == CurveKind::BSpline &&
                length(evaluate(c,midpoint)-Vec3{.5+midpoint*midpoint/4,midpoint,0}) < 1e-14 &&
                cut.uses[0].use.edge == cut.uses[1].use.edge,
            "Clipped graph lost the native parabola, hole, or paired cut edge");
  }

  auto [corner_model,corner_faces] = fixture(false,.125,1,true);
  const auto corner_graph = build_spline_plane_face_graph(
      corner_model,corner_faces[0],corner_faces[1],chart,{},&error);
  require(corner_graph && corner_graph->cuts.size() == 1,
          "An exact section through a spline trim corner was not clipped: "+error);
  const auto corner_raw = detail::collect_spline_plane_face_cuts(
      corner_model,corner_faces[0],corner_faces[1],chart,{},65536,131072);
  const auto corner_event = std::find_if(corner_raw.events.begin(),corner_raw.events.end(),
      [](const IntersectionEvent &event) { return event.position == Vec3{.75,1,0}; });
  const auto expected_vertex = std::find_if(corner_model.vertices.begin(),corner_model.vertices.end(),
      [](const Vertex &v) { return v.position == Vec3{.75,1,0}; });
  require(expected_vertex != corner_model.vertices.end(),"Spline corner fixture lost its shared vertex");
  const Id expected_corner = expected_vertex->id;
  require(corner_event != corner_raw.events.end() && corner_event->attachments.size() == 3 &&
              std::all_of(corner_event->attachments.begin(),corner_event->attachments.end(),
                          [&](const EdgeIntersectionParameter &a) {
                            return a.edge == edge(corner_model,face(corner_model,corner_faces[0])->outer[2].edge)->id ||
                                   a.edge == edge(corner_model,face(corner_model,corner_faces[0])->outer[3].edge)->id ||
                                   a.edge == face(corner_model,corner_faces[1])->outer[2].edge;
                          }) &&
              vertex(corner_graph->model,expected_corner)->position == corner_event->position,
          "The spline corner did not stay one exact vertex shared by all three boundaries");

  auto [plane_corner_model,plane_corner_faces] = fixture(false,0,1,false,true);
  const auto plane_corner_graph = build_spline_plane_face_graph(
      plane_corner_model,plane_corner_faces[0],plane_corner_faces[1],chart,{},&error);
  require(plane_corner_graph && plane_corner_graph->cuts.size() == 1,
          "A section through a planar trim corner was not clipped: "+error);
  const auto plane_corner_raw = detail::collect_spline_plane_face_cuts(
      plane_corner_model,plane_corner_faces[0],plane_corner_faces[1],chart,{},65536,131072);
  const auto plane_corner_event = std::find_if(plane_corner_raw.events.begin(),
      plane_corner_raw.events.end(),[](const IntersectionEvent &event) {
        return event.position == Vec3{.5,0,0};
      });
  require(plane_corner_event != plane_corner_raw.events.end() &&
              plane_corner_event->attachments.size() == 3,
          "The planar corner did not keep its spline edge and both planar edges together");

  // Change the planar chart without changing the face in space. Its inverse
  // needs division by seven, including on the two borders that clip the cut.
  Model recharted = model;
  Face &flat = recharted.faces.back();
  Surface &frame = recharted.surfaces.back();
  require(flat.id == faces[1] && frame.id == flat.surface,"Unexpected planar face fixture");
  frame.origin = {.125,0,0};
  frame.u = {.875,0,0};
  frame.v = {.125,1,0};
  for (Coedge &use : flat.outer) {
    const Edge &e = *edge(recharted,use.edge);
    const auto uv = planar_parameter_curve(*curve(recharted,e.curve),e,frame,1e-9,&error);
    require(bool(uv),error);
    use.parameter_curve = std::make_shared<const Curve>(*uv);
  }
  const auto same_cut = build_spline_plane_face_graph(recharted,faces[0],faces[1],chart,{},&error);
  require(same_cut && same_cut->cuts.size() == graph->cuts.size() &&
              same_cut->partitions.size() == graph->partitions.size(),
          "Changing planar coordinates changed the spatial clipping: "+error);
  for (size_t i = 0; i < same_cut->cuts.size(); ++i) {
    const Edge &e = *edge(same_cut->model,same_cut->cuts[i].edge);
    const Edge &original = *edge(graph->model,graph->cuts[i].edge);
    const Curve &c = *curve(same_cut->model,e.curve);
    const Curve &original_curve = *curve(graph->model,original.curve);
    require(e.start == original.start && e.end == original.end &&
                e.vertices == original.vertices && c.spline && original_curve.spline &&
                c.spline->poles == original_curve.spline->poles,
            "Changing planar coordinates altered a native curve or its shared ends");
  }

  const auto stored = encode(graph->model,{});
  const auto reopened = decode(stored.data(),stored.size(),&error);
  require(reopened && encode(reopened->model,{}) == stored,error);
  require(!build_spline_plane_face_graph(model,faces[0],faces[1],{{0,0},{1,.875}}),
          "Clipping silently dropped spline face material outside the searched chart");
  BoundaryPlaneOptions limited;
  limited.max_events = 3;
  require(!build_spline_plane_face_graph(model,faces[0],faces[1],chart,limited) &&
              encode(model,{}) == before,
          "A late clipping failure published or modified source data");

  auto [both,both_faces] = fixture(false,0,1);
  const auto complete = build_spline_plane_face_graph(both,both_faces[0],both_faces[1],chart,{},&error);
  require(complete && complete->cuts.size() == 1 && complete->partitions.size() == 4,error);
  const std::array requests{IntersectionFaceRegionRequest{both_faces[0],chart},
                            IntersectionFaceRegionRequest{both_faces[1]}};
  const auto pieces = split_intersection_faces(*complete,requests,&error);
  require(pieces && pieces->faces.size() == 4,error);

  auto [rounded,rounded_faces] = fixture(false,0,1,false,false,true);
  const bool valid_rounded = validate_source(rounded,&error);
  require(valid_rounded,"Invalid rounded spline border fixture: "+error);
  const auto rounded_graph = build_spline_plane_face_graph(
      rounded,rounded_faces[0],rounded_faces[1],chart,{},&error);
  require(rounded_graph && rounded_graph->cuts.size() == 1 &&
              rounded_graph->partitions.size() == 4,
          "Rounded spline border parameters lost the shared cut: "+error);
  const auto rounded_cut = edge(rounded_graph->model,rounded_graph->cuts.front().edge);
  require(vertex(rounded_graph->model,rounded_cut->vertices[0])->position == Vec3{.5,0,0} &&
              vertex(rounded_graph->model,rounded_cut->vertices[1])->position == Vec3{.75,1,0},
          "Rounding moved an exact section endpoint");
  for (const Coedge &use : face(rounded,rounded_faces[0])->outer) {
    const Edge &original = *edge(rounded,use.edge);
    if (curve(rounded,original.curve)->kind != CurveKind::Line) continue;
    auto part = std::find_if(rounded_graph->partitions.begin(),rounded_graph->partitions.end(),
        [&](const EdgePartition &p) { return p.source == original.id; });
    require(part != rounded_graph->partitions.end() && part->edges.size() == 2 &&
                edge(rounded_graph->model,part->edges.front())->end == 4./7 &&
                edge(rounded_graph->model,part->edges.back())->start == 4./7,
            "The split did not retain the original straight edge's rounded parameter");
  }
  const std::array rounded_requests{IntersectionFaceRegionRequest{rounded_faces[0],chart},
                                    IntersectionFaceRegionRequest{rounded_faces[1]}};
  const auto rounded_pieces = split_intersection_faces(*rounded_graph,rounded_requests,&error);
  require(rounded_pieces && rounded_pieces->faces.size() == 4,
          "Rounded spline border parameters broke face rebuilding: "+error);
  const auto rounded_bytes = encode(rounded_pieces->model,{});
  const auto rounded_reloaded = decode(rounded_bytes.data(),rounded_bytes.size(),&error);
  require(rounded_reloaded && encode(rounded_reloaded->model,{}) == rounded_bytes,
          "The rebuilt faces lost their rounded border join on reload: "+error);

  // Change the speed along the spatial line while keeping the same carrier,
  // UV map, exact intersection point and rounded intersection parameter.
  Model mismatched = rounded;
  const Edge &first_border = *edge(rounded,face(rounded,rounded_faces[0])->outer.front().edge);
  auto shifted = std::find_if(mismatched.curves.begin(),mismatched.curves.end(),
      [&](const Curve &c) { return c.id == first_border.curve; });
  shifted->u.x = shifted->u.z = std::nextafter(.875,1.);
  require(validate_source(mismatched) &&
              detail::rounded_line_point_parameter(*shifted,first_border,{.5,0,0},1e-9) == 4./7,
          "The shifted fixture must remain valid and round to the same parameter");
  require(!build_spline_plane_face_graph(mismatched,rounded_faces[0],rounded_faces[1],
                                        chart,{},&error) &&
              error.find("proved rounded line attachment") != std::string::npos,
          "Different exact parameters were treated as equal after rounding: "+error);

  // Restrict the support itself so the same border now spans the whole
  // linear axis. A changed line must still be tied to its exact vertices.
  auto restricted_data = data;
  restricted_data.u_knots = {0, 0, .875, .875};
  for (size_t i = 0; i < restricted_data.poles.size(); i += 2) {
    const Vec3 base = restricted_data.poles[i];
    restricted_data.poles[i + 1] = base + (restricted_data.poles[i + 1] - base) * .875;
  }
  const auto restricted = bspline_surface(restricted_data);
  require(bool(restricted), "Invalid full-span spline rail fixture");
  auto [full_rail, full_faces] = fixture(false, 0, 1, false, false, true, &*restricted);
  const SurfaceDomain full_chart{{0, 0}, {.875, 1}};
  require(bool(build_spline_plane_face_graph(
              full_rail, full_faces[0], full_faces[1], full_chart, {}, &error)),
          "A complete authoritative rail must still split: " + error);
  const Id rail_curve = edge(full_rail, face(full_rail, full_faces[0])->outer.front().edge)->curve;
  auto moved_rail = std::find_if(full_rail.curves.begin(), full_rail.curves.end(),
                                 [&](const Curve &c) { return c.id == rail_curve; });
  moved_rail->u.x = moved_rail->u.z = std::nextafter(.875, 1.);
  require(validate_source(full_rail) &&
              !build_spline_plane_face_graph(
                  full_rail, full_faces[0], full_faces[1], full_chart, {}, &error) &&
              error.find("proved rounded line attachment") != std::string::npos,
          "Rounded reanchoring accepted a complete rail with altered vertex incidence: " + error);

  auto [away,away_faces] = fixture(false,1.125,1.5);
  const auto empty = build_spline_plane_face_graph(away,away_faces[0],away_faces[1],chart,{},&error);
  require(empty && empty->cuts.empty() && empty->vertices.empty() &&
              encode(empty->model,{}) == encode(away,{}),
          "Disjoint trims added events to an otherwise intersecting support pair");

  // A previously cut planar face can have a native spline for a border. The
  // two whole curve boxes overlap even though the actual trims stay apart.
  auto [curved_border, curved_faces] = fixture(false, .125, .875);
  Coedge &use = curved_border.faces[1].outer.back();
  const Edge trim = *edge(curved_border, use.edge);
  const auto replace_border = [&](double middle_x) {
    const auto spline = bspline_curve(
        {2, {.125, .125, .125, .875, .875, .875},
         {{.25, .125, 0}, {middle_x, .5, 0}, {.25, .875, 0}}, {1, 1, 1}});
    require(bool(spline), "Invalid existing planar spline border fixture");
    auto curve = std::find_if(curved_border.curves.begin(), curved_border.curves.end(),
                              [&](const Curve &curve) { return curve.id == trim.curve; });
    *curve = *spline;
    curve->id = trim.curve;
    use.parameter_curve.reset();
    require(validate_source(curved_border, &error), error);
  };
  replace_border(.8125);
  const auto joined = build_spline_plane_face_graph(curved_border, curved_faces[0],
                                                    curved_faces[1], chart, {}, &error);
  require(joined && joined->cuts.size() == 1 && joined->vertices.size() == 2 &&
              curve(joined->model, trim.curve)->spline == curve(curved_border, trim.curve)->spline,
          "A disjoint planar spline border blocked the new section: " + error);
  replace_border(.9375);
  const auto colliding_before = encode(curved_border, {});
  const auto colliding = build_spline_plane_face_graph(curved_border, curved_faces[0],
                                                       curved_faces[1], chart, {}, &error);
  require(!colliding && error.find("spline border") != std::string::npos &&
              encode(curved_border, {}) == colliding_before,
          "Unrepresentable crossings were ignored or changed the input: " + error);

  // The new section minus this border is (t - 1/4)(t - 3/4)/2 in x.
  // Their common y coordinate preserves the original parameter on both curves.
  const auto crossing_border = bspline_curve(
      {2, {0,0,0,1,1,1}, {{.40625,0,0},{.65625,.5,0},{.65625,1,0}}, {1,1,1}});
  require(bool(crossing_border), "Invalid matching spline border fixture");
  auto [crossing_model, crossing_faces] =
      fixture(false, 0, 1, false, false, false, nullptr, &*crossing_border);
  const auto crossing_before = encode(crossing_model, {});
  require(!crossing_before.empty(), "Invalid source for matched spline crossings");
  const Id crossing_edge = crossing_model.faces[1].outer.back().edge;
  const auto crossing = build_spline_plane_face_graph(
      crossing_model, crossing_faces[0], crossing_faces[1], chart, {}, &error);
  require(crossing && crossing->cuts.size() == 2, "Both spline crossings were not clipped: " + error);
  const auto partition = std::find_if(crossing->partitions.begin(), crossing->partitions.end(),
      [&](const EdgePartition &part) { return part.source == crossing_edge; });
  require(partition != crossing->partitions.end() && partition->edges.size() == 3,
          "The existing spline border was not split at both crossings");
  for (size_t i = 0; i < crossing->cuts.size(); ++i) {
    const Edge &cut = *edge(crossing->model, crossing->cuts[i].edge);
    const Edge &outer_piece = *edge(crossing->model, partition->edges[i * 2]);
    require(i == 0 ? cut.end == .25 && outer_piece.end == .25 &&
                         cut.vertices[1] == outer_piece.vertices[1] :
                     cut.start == .75 && outer_piece.start == .75 &&
                         cut.vertices[0] == outer_piece.vertices[0],
            "The old and new splines do not share the same crossing vertices");
  }
  require(encode(crossing_model, {}) == crossing_before,
          "Splitting two crossing spline curves changed the input model");

  // Tilt S(u,v) = (u,v,u*(1-u)). Its mixed differences vanish everywhere,
  // so the ray must be found from the change of slope along u alone.
  const auto bent_support = bspline_surface({2,1,{0,0,0,1,1,1},{0,0,1,1},3,2,
      {{0,0,0},{1,0,0},{1,0,-1},{0,1,0},{1,1,0},{1,1,-1}},
      {1,1,1,1,1,1}});
  require(bool(bent_support),"Invalid tilted single-direction spline");
  auto [bent,bent_faces] = fixture(false,0,1,false,false,false,&*bent_support);
  const Face &bent_face = *face(bent,bent_faces[0]);
  const Vec3 on_face{.75,.5,-.25};
  const Vec3 beyond{.8125,.5,-.1875};
  using State = PointClassification;
  require(classify_face_point(bent,bent_face,on_face,{},&error) == State::Uncertain &&
              classify_face_point(bent,bent_face,beyond,{},&error) == State::Outside &&
              classify_face_trim_point(bent,bent_face,beyond,{},&error) == State::Inside,
          "Tilted single-direction spline lost its exact ray projection: "+error);
}

void set_fractional_roof_chart(Model &model, Id roof_face)
{
  auto roof = std::find_if(model.faces.begin(), model.faces.end(), [&](const Face &f) {
    return f.id == roof_face;
  });
  auto surface = std::find_if(model.surfaces.begin(), model.surfaces.end(), [&](const Surface &s) {
    return s.id == roof->surface;
  });
  // Express the roof in r = 1/2 + 5*y. Grow its quadratic height term
  // by 25/16 so its control points still fit exactly in doubles.
  const auto &old = *surface->spline;
  auto data = std::make_shared<RationalBSplineSurface>(old);
  data->v_knots = {-5, -4, 0, 1, 5, 6, 10, 11};
  data->v_count = 5;
  data->weights.assign(data->v_count * data->u_count, 1);
  data->poles.clear();
  for (size_t j = 0; j < data->v_count; ++j) {
    const double a = data->v_knots[j + 1] - .5, b = data->v_knots[j + 2] - .5;
    const double y = (a + b) / 10;
    const double factor = (5 * (a + b) - 2 * a * b) / 16;
    for (size_t i = 0; i < data->u_count; ++i) {
      const Vec3 base = old.poles[i];
      const double rise = old.poles[2 * old.u_count + i].z - base.z;
      const double bump = old.poles[old.u_count + i].z - base.z - .5 * rise;
      data->poles.push_back({base.x, y, base.z + rise * y + bump * factor});
    }
  }
  surface->spline = std::move(data);
  for (Coedge &use : roof->outer) {
    Curve uv = *use.parameter_curve;
    uv.origin.y = .5 + 5 * uv.origin.y;
    uv.u.y *= 5;
    use.parameter_curve = std::make_shared<const Curve>(std::move(uv));
  }
}

void pose_spline_test_model(Model &model, const auto &transform, Id first_id = 0, Vec3 offset = {})
{
  // These test solids contain only lines, planes, and native splines.
  // Transform their world geometry and keep their original UV charts.
  for (Vertex &vertex : model.vertices) {
    if (vertex.id >= first_id) {
      vertex.position = transform(vertex.position) + offset;
    }
  }
  for (Curve &curve : model.curves) {
    if (curve.id < first_id) {
      continue;
    }
    if (curve.spline) {
      auto data = std::make_shared<RationalBSplineCurve>(*curve.spline);
      for (Vec3 &pole : data->poles) {
        pole = transform(pole) + offset;
      }
      curve.spline = std::move(data);
    }
    else {
      curve.origin = transform(curve.origin) + offset;
      curve.u = transform(curve.u);
    }
  }
  for (Surface &surface : model.surfaces) {
    if (surface.id < first_id) {
      continue;
    }
    if (surface.spline) {
      auto data = std::make_shared<RationalBSplineSurface>(*surface.spline);
      for (Vec3 &pole : data->poles) {
        pole = transform(pole) + offset;
      }
      surface.spline = std::move(data);
    }
    else {
      surface.origin = transform(surface.origin) + offset;
      surface.u = transform(surface.u);
      surface.v = transform(surface.v);
    }
  }
}

Vec3 remap_test_spline_uv(Vec3 uv)
{
  return {4 + 2 * uv.y, 2 - .5 * uv.x, 0};
}

void rechart_test_spline_face(Model &model, AnalyticFaceRegion &region)
{
  auto f = std::find_if(model.faces.begin(), model.faces.end(), [&](const Face &face) {
    return face.id == region.face;
  });
  auto support = std::find_if(model.surfaces.begin(), model.surfaces.end(), [&](const Surface &s) {
    return s.id == f->surface;
  });
  const auto &original = *support->spline;
  RationalBSplineSurface recharted{original.v_degree, original.u_degree, {}, {},
                                   original.v_count, original.u_count, {}, {}};
  for (double knot : original.v_knots) {
    recharted.u_knots.push_back(4 + 2 * knot);
  }
  for (auto knot = original.u_knots.rbegin(); knot != original.u_knots.rend(); ++knot) {
    recharted.v_knots.push_back(2 - .5 * *knot);
  }
  for (size_t u = original.u_count; u-- > 0;) {
    for (size_t v = 0; v < original.v_count; ++v) {
      recharted.poles.push_back(original.poles[v * original.u_count + u]);
      recharted.weights.push_back(original.weights[v * original.u_count + u]);
    }
  }
  support->spline = std::make_shared<const RationalBSplineSurface>(std::move(recharted));
  region.domain = SurfaceDomain{{4, 1.5}, {6, 2}};
  auto remap = [](auto &loop) {
    for (Coedge &use : loop) {
      Curve uv = *use.parameter_curve;
      uv.origin = remap_test_spline_uv(uv.origin);
      uv.u = {2 * uv.u.y, -.5 * uv.u.x, 0};
      use.parameter_curve = std::make_shared<const Curve>(std::move(uv));
    }
  };
  remap(f->outer);
  for (auto &hole : f->holes) {
    remap(hole);
  }
}

std::vector<AnalyticFaceRegion> append_test_spline_roof(
    Model &model, Vec3 low, Vec3 high, const RationalBSplineSurface &data)
{
  std::array<Vec3, 8> points;
  std::array<Id, 8> vertices;
  for (int i = 0; i < 8; ++i) {
    Vec3 point{i&1 ? high.x : low.x, i&2 ? high.y : low.y, low.z};
    if (i&4) {
      point = evaluate_spline(data, point.x, point.y)->position;
    }
    points[i] = point;
    vertices[i] = model.next_id++;
    model.vertices.push_back({vertices[i], point});
  }
  const std::array<std::array<int, 4>, 6> rings{
      {{0,2,3,1}, {4,5,7,6}, {0,1,5,4}, {2,6,7,3}, {0,4,6,2}, {1,3,7,5}}};
  std::map<std::pair<int, int>, Id> edges;
  std::vector<AnalyticFaceRegion> result;
  for (size_t side = 0; side < rings.size(); ++side) {
    const auto &ring = rings[side];
    Surface support;
    if (side == 1) {
      support = *bspline_surface(data);
    }
    else {
      support.origin = points[ring[0]];
      support.u = points[ring[1]] - support.origin;
      support.v = points[ring[3]] - support.origin;
    }
    support.id = model.next_id++;
    model.surfaces.push_back(support);
    Face region;
    region.id = model.next_id++;
    region.surface = support.id;
    for (int j = 0; j < 4; ++j) {
      const int start = ring[j], end = ring[(j+1)%4];
      const auto [a, b] = std::minmax(start, end);
      auto [where, inserted] = edges.try_emplace({a, b}, 0);
      const int fixed = (a^b) == 1 ? 1 : 0, varying = 1-fixed;
      if (inserted) {
        const bool top = a >= 4;
        const auto native = top ?
            bspline_curve(*spline_isocurve(data, fixed, points[a][fixed])) :
            line(points[a], points[b]);
        require(native && append_curve(model, *native, top ? points[a][varying] : 0,
                                       top ? points[b][varying] : 1, vertices[a], vertices[b],
                                       false, nullptr),
                "Could not build the trimmed spline body edge");
        where->second = model.edges.back().id;
      }
      Coedge use{where->second, start > end};
      if (side == 1) {
        Curve uv;
        uv.origin[fixed] = points[a][fixed];
        uv.u[varying] = 1;
        use.parameter_curve = std::make_shared<const Curve>(uv);
      }
      region.outer.push_back(std::move(use));
    }
    result.push_back({region.id, side == 1 ? std::optional(SurfaceDomain{}) : std::nullopt});
    model.faces.push_back(std::move(region));
  }
  return result;
}

std::vector<Id> append_weighted_recut_tool(Model &model, const std::array<Vec3, 4> &corners)
{
  std::vector<Id> cutter_faces;
  const Id first_cutter_id = model.next_id;
  Selection rim;
  Id start_vertex = 0, previous = 0;
  std::string error;
  for (size_t i = 0; i < corners.size(); ++i) {
    require(append_curve(model, *line(corners[i], corners[(i + 1) % corners.size()]),
                         0, 1, previous, i + 1 == corners.size() ? start_vertex : 0, false,
                         &rim, &error), error);
    const Edge &edge = model.edges.back();
    if (!start_vertex) start_vertex = edge.vertices[0];
    previous = edge.vertices[1];
  }
  const auto profile = prepare_profile(model, rim, &error);
  auto tool = profile ? extrude(*profile, 7, &error) : std::nullopt;
  require(bool(tool), "Failed to extrude the weighted recut tool: " + error);
  for (const Face &f : tool->model.faces) {
    if (f.id >= first_cutter_id) cutter_faces.push_back(f.id);
  }
  model = std::move(tool->model);
  return cutter_faces;
}

void check_closed_display(const Model &model, double *signed_volume = nullptr)
{
  std::string error;
  const auto display = tessellate(model, 64, &error);
  require(bool(display), "The reopened solid lost its display: " + error);
  std::map<std::pair<int, int>, size_t> edge_uses;
  for (const auto &polygon : display->polygons) {
    for (size_t corner = 0; corner < polygon.size(); ++corner) {
      const int a = polygon[corner], b = polygon[(corner + 1) % polygon.size()];
      ++edge_uses[std::minmax(a, b)];
    }
  }
  require(!edge_uses.empty() &&
              std::all_of(edge_uses.begin(), edge_uses.end(),
                          [](const auto &entry) { return entry.second == 2; }),
          "The display has an edge without exactly two incident faces");
  if (signed_volume) {
    *signed_volume = 0;
    for (const auto &polygon : display->polygons) {
      const Vec3 origin = display->positions[polygon.front()];
      for (size_t i = 1; i + 1 < polygon.size(); ++i) {
        *signed_volume += dot(origin, cross(display->positions[polygon[i]],
                                            display->positions[polygon[i + 1]])) / 6;
      }
    }
  }
}

void check_interior_closed_spline_cut(bool weighted)
{
  // The z=0 cut stays strictly inside the dome's rectangular UV trim.
  // The homogeneous height is .04 - (u-.5)^2 - (v-.5)^2.
  // All weights are positive, so no source edge meets the cut.
  RationalBSplineSurface dome{2, 2, {0,0,0,1,1,1}, {0,0,0,1,1,1}, 3, 3, {}, {}};
  const std::array square{.25, -.25, .25};
  for (int v = 0; v < 3; ++v) {
    for (int u = 0; u < 3; ++u) {
      const double weight = weighted ? 1 + .25 * ((u + 2 * v) % 3) : 1;
      dome.poles.push_back({u * .5, v * .5, (.04 - square[u] - square[v]) / weight});
      dome.weights.push_back(weight);
    }
  }
  Model source;
  const auto stock = append_test_spline_roof(source, {0,0,-1}, {1,1,0}, dome);
  const Surface spline = *bspline_surface(dome);
  Curve ray;
  ray.origin = {0, .5, 0};
  ray.u = {1, 0, 0};
  size_t work = 8192;
  const auto hits = bound_curve_surface_roots(ray, {0, 1}, {spline, {}}, work);
  require(hits && hits->size() == 2 && (*hits)[0].parameter[0] > .2 &&
              (*hits)[0].parameter[1] < .4 && (*hits)[1].parameter[0] > .6 &&
              (*hits)[1].parameter[1] < .8,
          "The finite ray did not account for both spline crossings");
  work = 1;
  require(!bound_curve_surface_roots(ray, {0, 1}, {spline, {}}, work),
          "An unfinished ray traversal returned partial membership evidence");
  std::vector<Id> stock_faces;
  for (const AnalyticFaceRegion &region : stock) {
    stock_faces.push_back(region.face);
  }
  const auto cutter_faces = append_weighted_recut_tool(
      source, {{{-.5,-.5,0}, {1.5,-.5,0}, {1.5,1.5,0}, {-.5,1.5,0}}});
  const auto original = encode(source, {});
  const std::array queries{Vec3{.5,.5,.02}, Vec3{.5,.5,-.05}, Vec3{1.25,1.25,.5},
                           Vec3{.9,.9,-.1}, Vec3{1.75,.5,.5}};
  using State = PointClassification;
  const auto in = State::Inside, out = State::Outside;
  for (const auto op : {BooleanOperation::Intersect, BooleanOperation::Subtract,
                        BooleanOperation::Union})
  {
    auto result = boolean_bodies_result(source, stock_faces, cutter_faces, op);
    require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == original,
            "An interior spline section failed: " + result.message);
    std::string error;
    const auto bytes = encode(*result.model, {});
    const auto loaded = decode(bytes.data(), bytes.size(), &error);
    require(loaded && encode(loaded->model, {}) == bytes,
            "The closed spline section did not survive native storage: " + error);
    const Model &model = loaded->model;
    check_closed_display(model);
    std::vector<Id> faces;
    for (const Face &f : model.faces) {
      faces.push_back(f.id);
    }
    const auto expected = op == BooleanOperation::Intersect ? std::vector{in,out,out,out,out} :
                          op == BooleanOperation::Subtract ? std::vector{out,in,out,out,out} :
                                                             std::vector{in,in,in,out,out};
    require(classify_body_points(model, faces, queries, {}, &error) == expected,
            "The closed section kept the wrong material: " + error);
    if (weighted && op == BooleanOperation::Intersect) {
      const Vec3 on_roof = evaluate_spline(dome, .5, .5)->position;
      require(classify_body_point(model, faces, on_roof, {}, &error) == State::Uncertain,
              "A ray starting on the weighted roof gave a strict membership result");
    }
    if (op == BooleanOperation::Intersect) {
      Model reopened = model;
      const auto tool = append_weighted_recut_tool(
          reopened, {{{.5,-1,-.25}, {2,-1,-.25}, {2,2,-.25}, {.5,2,-.25}}});
      const auto before = encode(reopened, {});
      const auto recut = boolean_bodies_result(reopened, faces, tool, BooleanOperation::Subtract);
      require(recut.succeeded() && encode(reopened, {}) == before,
              "The saved fitted rim could not be recut: " + recut.message);
      check_closed_display(*recut.model);
      require(classify_body_point(*recut.model, {.4,.5,.02}, {}, &error) == in &&
                  classify_body_point(*recut.model, {.6,.5,.02}, {}, &error) == out,
              "The saved-rim recut kept the wrong half: " + error);
    }
    require(std::count_if(model.edges.begin(), model.edges.end(), [&](const Edge &e) {
              return e.vertices[0] == e.vertices[1] &&
                     curve(model, e.curve)->kind == CurveKind::BSpline;
            }) == 1,
            "The two output faces did not share one closed native spline edge");
  }
}

void check_rounded_isoline_clipped_to_planar_rims()
{
  // The exact cutting plane is at u = 1/3, between adjacent doubles.
  // Both endpoints are on the finite plane rim rather than the spline rim.
  RationalBSplineSurface roof{
      1, 2, {0, 0, 1, 1}, {0, 0, 0, 1, 1, 1}, 2, 3,
      {{0, 0, .25}, {1, 0, .25}, {0, .5, .75}, {1, .5, .75}, {0, 1, .25}, {1, 1, .25}},
      {1, 1, 1, 1, 1, 1}};
  Model source;
  const auto stock = append_test_spline_roof(source, {0, 0, -1}, {1, 1, 0}, roof);
  pose_spline_test_model(source, [](Vec3 p) { return Vec3{3 * p.x, p.y, p.z}; });
  const auto tool = append_weighted_recut_tool(
      source, {{{1, .25, -.5}, {2, .25, -.5}, {2, .75, -.5}, {1, .75, -.5}}});
  Id planar = 0;
  for (Id id : tool) {
    const auto *f = face(source, id);
    if (std::all_of(f->outer.begin(), f->outer.end(), [&](const Coedge &use) {
          const Edge &e = *edge(source, use.edge);
          return vertex(source, e.vertices[0])->position.x == 1 &&
                 vertex(source, e.vertices[1])->position.x == 1;
        })) {
      planar = id;
      break;
    }
  }
  require(planar != 0, "Missing the finite plane fixture");
  const auto before = encode(source, {});
  std::string error;
  const auto graph = build_spline_plane_face_graph(
      source, stock[1].face, planar, *stock[1].domain, {}, &error);
  require(graph && graph->cuts.size() == 1 && encode(source, {}) == before,
          "A rounded curved section could not be clipped to both finite planar rims: " + error);
  const Edge &section = *edge(graph->model, graph->cuts.front().edge);
  require(section.start == .25 && section.end == .75 && section.vertices[0] != section.vertices[1],
          "Rounded curved section was not clipped to the finite plane");
  const auto &curve = *blender::solid::curve(graph->model, section.curve);
  require(curve.kind == CurveKind::BSpline && evaluate(curve, .5) == Vec3{1, .5, .5},
          "Rounded curved section lost its original projected shape");
}

void check_multiple_closed_spline_cuts()
{
  // Two lobes of one face meet the same plane in separate interior loops.
  RationalBSplineSurface roof{2, 2, {0,0,0,1,1,1}, {0,0,0,.5,.5,1,1,1}, 3, 5, {}, {}};
  const auto square = [](int index) { return index % 2 ? -.25 : .25; };
  for (int v = 0; v < 5; ++v) {
    for (int u = 0; u < 3; ++u) {
      roof.poles.push_back({u * .5, v * .25, .04 - square(u) - square(v)});
      roof.weights.push_back(1);
    }
  }
  Model source;
  const auto stock = append_test_spline_roof(source, {0,0,-1}, {1,1,0}, roof);
  std::vector<Id> stock_faces;
  for (const auto &region : stock) {
    stock_faces.push_back(region.face);
  }
  const auto tool = append_weighted_recut_tool(
      source, {{{-1,-1,0}, {2,-1,0}, {2,2,0}, {-1,2,0}}});
  const auto original = encode(source, {});
  const std::array queries{Vec3{.5,.25,.02}, Vec3{.5,.75,.02}, Vec3{.5,.5,.02},
                           Vec3{.5,.5,-.3}, Vec3{1.25,.5,.5}, Vec3{2.25,.5,.5}};
  using State = PointClassification;
  const auto in = State::Inside, out = State::Outside;
  for (const auto op : {BooleanOperation::Intersect, BooleanOperation::Subtract,
                        BooleanOperation::Union})
  {
    const auto result = boolean_bodies_result(source, stock_faces, tool, op);
    require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == original,
            "Disconnected spline sections did not solve atomically: " + result.message);
    std::string error;
    const auto bytes = encode(*result.model, {});
    const auto loaded = decode(bytes.data(), bytes.size(), &error);
    require(loaded && encode(loaded->model,{}) == bytes, error);
    const Model &model = loaded->model;
    double display_volume;
    check_closed_display(model, op == BooleanOperation::Intersect ? &display_volume : nullptr);
    std::vector<Id> faces;
    for (const Face &f : model.faces) {
      faces.push_back(f.id);
    }
    const auto expected = op == BooleanOperation::Intersect ? std::vector{in,in,out,out,out,out} :
                          op == BooleanOperation::Subtract ? std::vector{out,out,out,in,out,out} :
                                                             std::vector{in,in,in,in,in,out};
    require(classify_body_points(model, faces, queries, {}, &error) == expected,
            "Disconnected spline sections kept the wrong material: " + error);
    require(std::count_if(model.edges.begin(), model.edges.end(), [&](const Edge &e) {
              return e.vertices[0] == e.vertices[1] &&
                     curve(model, e.curve)->kind == CurveKind::BSpline;
            }) == 2,
            "Two disjoint openings did not retain both native spline edges");
    if (op == BooleanOperation::Intersect) {
      Model reopened = model;
      const auto cutter = append_weighted_recut_tool(
          reopened, {{{.5,-1,-.25}, {2,-1,-.25}, {2,2,-.25}, {.5,2,-.25}}});
      const auto before = encode(reopened, {});
      const auto recut = boolean_bodies_result(reopened, faces, cutter, BooleanOperation::Subtract);
      require(recut.succeeded() && encode(reopened, {}) == before,
              "The saved loops could not be recut across separate knot spans: " + recut.message);
      double recut_volume;
      check_closed_display(*recut.model, &recut_volume);
      // Integrating .04 - x*x - 4*y*y over each positive lobe gives
      // pi * .2^4 / 4. The vertical midplane leaves half of both lobes.
      constexpr double lobe_volume = std::numbers::pi * .0016 / 4;
      require(std::abs(display_volume - 2 * lobe_volume) < 3e-5 &&
                  std::abs(recut_volume - lobe_volume) < 3e-5,
              "The trimmed display under-resolved the two curved lobes");
      const std::array samples{Vec3{.4,.25,.02}, Vec3{.6,.25,.02},
                               Vec3{.4,.75,.02}, Vec3{.6,.75,.02}};
      std::vector<Id> retained;
      for (const Face &f : recut.model->faces) {
        retained.push_back(f.id);
      }
      require(classify_body_points(*recut.model, retained, samples, {}, &error) ==
                  std::vector{in,out,in,out},
              "The recut did not retain the intended parts of both loops: " + error);

      // Join the saved caps one at a time, as the editor does. The second
      // cut must distinguish its own rim from the opening left by the first.
      std::array<std::vector<Id>, 2> caps;
      for (const Face &face : model.faces) {
        require(face.outer.size() == 1 && face.holes.empty(),
                "Each saved spline cap must have one closed rim");
        const Edge &rim = *edge(model, face.outer.front().edge);
        const auto bounds = bound_curve(*curve(model, rim.curve), rim.start, rim.end);
        require(bounds && (bounds->max.y < .5 || bounds->min.y > .5),
                "The saved cap crossed into the other lobe");
        caps[bounds->min.y > .5].push_back(face.id);
      }
      require(caps[0].size() == 2 && caps[1].size() == 2,
              "The cut did not produce two closed caps");
      const auto joined = boolean_bodies_result(reopened, cutter, caps[0], BooleanOperation::Union);
      require(joined.succeeded(), "First cap Union failed: " + joined.message);

      Model chain = *joined.model;
      std::vector<Id> accumulated;
      for (const Face &face : chain.faces) {
        accumulated.push_back(face.id);
      }
      const Edge &rim = *edge(model, face(model, caps[1][0])->outer.front().edge);
      require(append_curve(chain, *curve(model, rim.curve), rim.start, rim.end, 0, 0, true,
                           nullptr, &error), error);
      const Id rim_id = chain.edges.back().id;
      std::vector<Id> remaining;
      for (Id id : caps[1]) {
        Face cap = *face(model, id);
        Surface support = *surface(model, cap.surface);
        support.id = chain.next_id++;
        chain.surfaces.push_back(support);
        cap.surface = support.id;
        cap.id = chain.next_id++;
        cap.outer.front().edge = rim_id;
        remaining.push_back(cap.id);
        chain.faces.push_back(std::move(cap));
      }
      const auto folded = boolean_bodies_result(
          chain, accumulated, remaining, BooleanOperation::Union);
      require(folded.succeeded(), "Second cap Union failed: " + folded.message);
      check_closed_display(*folded.model);
      std::vector<Id> all;
      for (const Face &face : folded.model->faces) {
        all.push_back(face.id);
      }
      require(classify_body_points(*folded.model, all, samples, {}, &error) ==
                  std::vector{in,in,in,in},
              "Chained cap Union lost material from one lobe: " + error);
    }
  }
}

enum class SplineCutLayout { Closed, OpenExact, OpenRounded };

Model check_spline_recut(const Model &saved,
                        const std::array<Vec3, 4> &outline,
                        const std::array<Vec3, 4> &queries,
                        bool swapped = false)
{
  Model source = saved;
  std::vector<Id> stock;
  for (const Face &face : saved.faces) {
    stock.push_back(face.id);
  }
  const auto tool = append_weighted_recut_tool(source, outline);
  const auto original = encode(source, {});
  const auto in = PointClassification::Inside, out = PointClassification::Outside;
  Model intersection;
  for (const auto op : {BooleanOperation::Intersect, BooleanOperation::Subtract,
                        BooleanOperation::Union})
  {
    const bool cutter_first = swapped && op != BooleanOperation::Subtract;
    const auto cut = boolean_bodies_result(
        source, cutter_first ? tool : stock, cutter_first ? stock : tool, op);
    require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == original,
            "Could not cut the saved rim shared by both spline surfaces: " + cut.message);
    std::string error;
    const auto bytes = encode(*cut.model, {});
    auto reopened = decode(bytes.data(), bytes.size(), &error);
    require(reopened && encode(reopened->model, {}) == bytes, error);
    check_closed_display(reopened->model);
    std::vector<Id> faces;
    for (const Face &face : reopened->model.faces) {
      faces.push_back(face.id);
    }
    const auto expected = op == BooleanOperation::Intersect ? std::vector{in,out,out,out} :
                          op == BooleanOperation::Subtract ? std::vector{out,in,out,out} :
                                                             std::vector{in,in,in,out};
    require(classify_body_points(reopened->model, faces, queries, {}, &error) == expected,
            "Cut through a saved spline seam kept the wrong material: " + error);
    if (op == BooleanOperation::Intersect) {
      intersection = std::move(reopened->model);
    }
  }
  return intersection;
}

void check_independent_chart_spline_boolean(SplineCutLayout layout)
{
  const bool open = layout != SplineCutLayout::Closed;
  const bool exact_endpoints = layout == SplineCutLayout::OpenExact;
  RationalBSplineSurface dome{2, 2, {0,0,0,1,1,1}, {0,0,0,1,1,1}, 3, 3, {}, {}};
  const auto square = [](int index) { return index == 1 ? -.25 : .25; };
  const double dome_height = exact_endpoints ? .0625 : .04;
  for (int v = 0; v < 3; ++v) {
    for (int u = 0; u < 3; ++u) {
      dome.poles.push_back({u * .5, v * .5, dome_height - square(u) - square(v)});
      dome.weights.push_back(1);
    }
  }
  const double start = open ? .5 : -1.;
  const double base = exact_endpoints ? .0224609375 : .0078125;
  const double slope = exact_endpoints ? .03125 : .001953125;
  RationalBSplineSurface undersurface{1, 1, {start,start,2,2}, {-1,-1,2,2}, 2, 2, {}, {}};
  for (double y : {-1., 2.}) {
    for (double x : {start, 2.}) {
      undersurface.poles.push_back({x, y, base + slope * x * y});
      undersurface.weights.push_back(1);
    }
  }
  Model source;
  std::array<std::vector<Id>, 2> operands;
  for (const auto &region : append_test_spline_roof(source, {0,0,-1}, {1,1,0}, dome)) {
    operands[0].push_back(region.face);
  }
  const size_t first_cutter_face = source.faces.size();
  for (const auto &region : append_test_spline_roof(
           source, {start,-1,1}, {2,2,0}, undersurface))
  {
    operands[1].push_back(region.face);
  }
  for (Face &face : std::span(source.faces).subspan(first_cutter_face)) {
    face.orientation = -1;
  }
  const auto original = encode(source, {});
  const AnalyticFacePair clipped_chart{{operands[0][1], operands[1][1]},
                                       {SurfaceDomain{{.25,0}, {1,1}},
                                        SurfaceDomain{{start,-1}, {2,2}}}};
  require(!build_analytic_graph_batch(source, std::span(&clipped_chart, 1)),
          "A spline cut accepted a chart that omitted part of the original trim");
  auto queries = open ?
      std::array{Vec3{.62,.5,.045}, Vec3{.4,.5,.045}, Vec3{.6,.5,.5}, Vec3{.6,.9,.03}} :
      std::array{Vec3{.5,.5,.02}, Vec3{.5,.5,-.5}, Vec3{.5,.5,.5}, Vec3{-.5,-.5,-.5}};
  if (layout == SplineCutLayout::OpenRounded) {
    queries = {Vec3{.6,.5,.02}, Vec3{.4,.5,.02}, Vec3{.6,.5,.5}, Vec3{.6,.9,.001}};
  }
  const auto in = PointClassification::Inside, out = PointClassification::Outside;
  for (const auto op : {BooleanOperation::Intersect, BooleanOperation::Subtract,
                        BooleanOperation::Union})
  {
    const auto result = boolean_bodies_result(source, operands[0], operands[1], op);
    require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == original,
            "Spline cut in separate charts failed: " + result.message);
    std::string error;
    const auto bytes = encode(*result.model, {});
    const auto reopened = decode(bytes.data(), bytes.size(), &error);
    require(reopened && encode(reopened->model, {}) == bytes, error);
    const Model &model = reopened->model;
    check_closed_display(model);
    std::vector<Id> faces;
    for (const Face &face : model.faces) {
      faces.push_back(face.id);
    }
    const auto expected = op == BooleanOperation::Intersect ? std::vector{in,out,out,out} :
                          op == BooleanOperation::Subtract ? std::vector{out,in,out,out} :
                                                             std::vector{in,in,in,out};
    require(classify_body_points(model, faces, queries, {}, &error) == expected,
            "Cut in separate charts kept the wrong material: " + error);
    std::map<Id, size_t> spline_uses;
    for (const Face &face : model.faces) {
      if (surface(model, face.surface)->kind != SurfaceKind::BSpline) {
        continue;
      }
      for (const auto &use : face.outer) {
        ++spline_uses[use.edge];
      }
      for (const auto &hole : face.holes) {
        for (const auto &use : hole) {
          ++spline_uses[use.edge];
        }
      }
    }
    const auto shared = std::find_if(spline_uses.begin(), spline_uses.end(), [](const auto &use) {
      return use.second == 2;
    });
    require(shared != spline_uses.end(), "No native edge was shared by the two spline charts");
    const Edge &rim = *edge(model, shared->first);
    require(curve(model, rim.curve)->kind == CurveKind::BSpline &&
                (rim.vertices[0] != rim.vertices[1]) == open,
            "The shared spline cut did not retain the expected endpoints");
    if (open) {
      std::array<double, 2> ordinates;
      for (int i = 0; i < 2; ++i) {
        const Vec3 p = vertex(model, rim.vertices[i])->position;
        require(p.x == .5 && p.z == base + slope * .5 * p.y,
                "An open spline cut missed its original rim");
        ordinates[i] = p.y;
      }
      std::sort(ordinates.begin(), ordinates.end());
      if (exact_endpoints) {
        require(ordinates == std::array{.3125, .671875},
                "An open spline cut did not retain both exact rim contacts");
      }
      else {
        const double center = (1 - slope * .5) / 2;
        const double half = std::sqrt(center * center + dome_height - .25 - base);
        require(std::abs(ordinates[0] - (center - half)) < 1e-13 &&
                    std::abs(ordinates[1] - (center + half)) < 1e-13,
                "The rounded endpoints left their original rim intersections");
      }
    }
    if (layout == SplineCutLayout::OpenRounded && op == BooleanOperation::Intersect) {
      const Model recut = check_spline_recut(
          model,
          {{{.625,-1,-.25}, {2,-1,-.25}, {2,2,-.25}, {.625,2,-.25}}},
          {{{.653,.5,.011}, {.6,.5,.011}, {1.2,.5,.25}, {-.1,.5,.25}}});
      // Cut across the previous planar cap. Its line and the spline sections
      // must join at the same existing graph vertex after rounding.
      const Model perpendicular = check_spline_recut(
          recut,
          {{{-1,.46875,-.25}, {2,.46875,-.25}, {2,2,-.25}, {-1,2,-.25}}},
          {{{.65,.5,.014}, {.643,.4375,.013}, {1.2,.65,.25}, {1.2,.4,.25}}},
          /*swapped=*/true);
      // Slice the roof through two saved spline rims. Both crossing parameters
      // are rounded, and the new section has to attach to the adjoining caps.
      constexpr double level = .01171875;
      const Model horizontal = check_spline_recut(
          perpendicular,
          {{{-1,-1,level}, {2,-1,level}, {2,2,level}, {-1,2,level}}},
          {{{.65,.5,.014}, {.65,.5,.010}, {1.2,.65,.25}, {2.1,.4,.25}}},
          /*swapped=*/true);
      // The cutter's original outline is exactly planar even though its
      // normalized support axes introduce a small incidence error.
      const auto tilted_corner = [](double x, double y) {
        return Vec3{x, y, .0146484375 + (x - .65625) / 16 + (y - .5) / 8};
      };
      check_spline_recut(horizontal,
                        {tilted_corner(-1,-1), tilted_corner(2,-1),
                         tilted_corner(2,2), tilted_corner(-1,2)},
                        {{{.65,.5,.016}, {.65,.5,.013}, {.4,.6,.25}, {2.5,.4,.25}}},
                        /*swapped=*/true);
    }
  }
}

std::vector<Id> append_cylinder_cutter(
    Model &source, const Curve &circle, double height)
{
  const Id first_tool = source.next_id;
  Selection rim;
  std::string error;
  require(append_curve(source, circle, 0, 2 * std::numbers::pi, 0, 0, true, &rim, &error), error);
  const auto profile = prepare_profile(source, rim, &error);
  require(bool(profile), error);
  auto cutter = extrude(*profile, height, &error);
  require(bool(cutter), error);
  source = std::move(cutter->model);
  std::vector<Id> tool;
  for (const Face &face : source.faces) {
    if (face.id >= first_tool) {
      tool.push_back(face.id);
    }
  }
  return tool;
}

std::vector<Id> append_cylinder_cutter(
    Model &source, Vec3 center, double radius, double height, double tilt = 0)
{
  return append_cylinder_cutter(source,
                                {0,
                                 CurveKind::Conic,
                                 center,
                                 {radius * std::cos(tilt), 0, -radius * std::sin(tilt)},
                                 {0, radius, 0}},
                                height);
}

void check_overlapping_cylinder_bore(
    Model source, double radius, bool subtract_only = false, double tilt = 0)
{
  std::vector<Id> stock;
  for (const Face &face : source.faces) {
    stock.push_back(face.id);
  }
  const auto tool = append_cylinder_cutter(
      source, {.65625 - 1.75 * std::tan(tilt), .546875, -1.75}, radius, 3.5, tilt);
  const std::array samples{Vec3{.715,.552,0}, Vec3{.78,.53,0}, Vec3{.618,.524,0},
                           Vec3{.54,.50,0}, Vec3{.72,.55,1.3}};
  const auto in = PointClassification::Inside, out = PointClassification::Outside;
  const auto before = encode(source, {});
  for (const auto &[operation, expected] :
       {std::pair{BooleanOperation::Intersect, std::vector{in,out,out,out,out}},
        std::pair{BooleanOperation::Subtract, std::vector{out,in,out,out,out}},
        std::pair{BooleanOperation::Union, std::vector{in,in,in,out,in}}})
  {
    if (subtract_only && operation != BooleanOperation::Subtract) {
      continue;
    }
    const auto cut = boolean_bodies_result(source, stock, tool, operation);
    require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == before,
            "Overlapping cylinder bore on the reopened spline solid failed: " + cut.message);
    std::string error;
    const auto blob = encode(*cut.model, {});
    const auto reopened = decode(blob.data(), blob.size(), &error);
    require(reopened && encode(reopened->model, {}) == blob, error);
    check_closed_display(reopened->model);
    std::vector<Id> faces;
    for (const Face &face : reopened->model.faces) {
      faces.push_back(face.id);
    }
    require(classify_body_points(reopened->model, faces, samples, {}, &error) == expected,
            "Overlapping cylinder bore kept the wrong material: " + error);
  }
}

void check_perpendicular_cylinder_bore(
    Model source, Vec3 center, const std::array<Vec3, 5> &samples, BooleanOperation operation)
{
  std::vector<Id> stock;
  for (const Face &face : source.faces) {
    stock.push_back(face.id);
  }
  const Curve rim{0, CurveKind::Conic, center, {0,.0625,0}, {0,0,.0625}};
  const auto tool = append_cylinder_cutter(source, rim, 3.5);
  const auto before = encode(source, {});
  // The side bore crosses both walls of the existing hole.
  const auto cut = boolean_bodies_result(source, stock, tool, operation);
  require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
              encode(source, {}) == before,
          "Perpendicular bore through the reopened spline solid failed: " + cut.message);
  std::string error;
  const auto blob = encode(*cut.model, {});
  const auto reopened = decode(blob.data(), blob.size(), &error);
  require(reopened && encode(reopened->model, {}) == blob, error);
  check_closed_display(reopened->model);
  std::vector<Id> faces;
  for (const Face &face : reopened->model.faces) faces.push_back(face.id);
  const auto in = PointClassification::Inside, out = PointClassification::Outside;
  const auto expected = operation == BooleanOperation::Subtract ? std::vector{out,out,out,in,out} :
                                                                  std::vector{in,in,out,out,out};
  require(classify_body_points(reopened->model, faces, samples, {}, &error) == expected,
          "Perpendicular bore kept the wrong material: " + error);
}

void check_cylinder_bore_across_saved_spline_seam(Model source)
{
  std::vector<Id> stock;
  for (const Face &face : source.faces) {
    stock.push_back(face.id);
  }
  const auto tool = append_cylinder_cutter(source, {.59375, .515625, -2}, .09375, 4);

  std::string error;
  const std::array queries{Vec3{.59375, .515625, 0}, Vec3{.75, .515625, 0},
                           Vec3{.59375, .515625, 1.5}, Vec3{1.125, .515625, 0}};
  const auto in = PointClassification::Inside, out = PointClassification::Outside;
  const auto before = encode(source, {});
  for (const auto &[operation, expected] :
       {std::pair{BooleanOperation::Intersect, std::vector{in, out, out, out}},
        std::pair{BooleanOperation::Subtract, std::vector{out, in, out, out}},
        std::pair{BooleanOperation::Union, std::vector{in, in, in, out}}})
  {
    const auto cut = boolean_bodies_result(source, stock, tool, operation);
    require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == before,
            "Cylindrical cut across the saved spline seam failed: " + cut.message);
    const auto blob = encode(*cut.model, {});
    const auto reopened = decode(blob.data(), blob.size(), &error);
    require(reopened && encode(reopened->model, {}) == blob, error);
    check_closed_display(reopened->model);
    std::vector<Id> faces;
    for (const Face &face : reopened->model.faces) {
      faces.push_back(face.id);
    }
    require(classify_body_points(reopened->model, faces, queries, {}, &error) == expected,
            "Cylindrical cut across the saved spline seam kept the wrong material: " + error);
    if (operation == BooleanOperation::Subtract) {
      // The next cutter crosses the bore's fitted rim and the remaining
      // shared spline edge, whose two fragments still share one carrier.
      constexpr double level = 1.0908203125;
      const Model recut = check_spline_recut(
          reopened->model,
          {{{-1,-1,level}, {2,-1,level}, {2,2,level}, {-1,2,level}}},
          {{{.58,.42,1.091}, {.58,.42,1.08}, {1.3,.5,1.2}, {2.2,.5,1.2}}});
      require(classify_body_point(recut, {.59375, .515625, 1.091}, {}, &error) == out,
              "The recut filled the reopened cylinder bore: " + error);
      check_overlapping_cylinder_bore(reopened->model, .078125);
      check_overlapping_cylinder_bore(reopened->model, .09375, /*subtract_only=*/true);
      check_overlapping_cylinder_bore(reopened->model, .078125, /*subtract_only=*/true, .0625);
      // The two seam generators pass through exact tangencies on the flat wall.
      check_perpendicular_cylinder_bore(
          reopened->model, {-1.75,.53125,.25},
          {{{.82,.535,.25}, {.5,.535,.25}, {.59,.535,.25}, {.82,.535,.35}, {-1.,.535,.25}}},
          BooleanOperation::Intersect);
      // The higher cut crosses the curved roof and shares fitted rim roots
      // with its neighbors. The roof map bends between the tool's seams.
      constexpr double side_y = .5380859375;
      check_perpendicular_cylinder_bore(
          reopened->model, {-1.75,side_y,1.055},
          {{{.82,side_y,1.025}, {.5,side_y,1.025}, {.59,side_y,1.025},
            {.82,side_y,.95}, {-1.,side_y,1.025}}},
          BooleanOperation::Subtract);
    }
  }
}

std::vector<Id> append_test_quadric_band(Model &source, Surface support, double low, double high)
{
  support.id = source.next_id++;
  source.surfaces.push_back(support);
  const bool spherical = support.kind == SurfaceKind::Sphere;
  const bool conical = support.kind == SurfaceKind::Cone;
  const Curve profile = conical ? *curve(source, support.curve) : Curve{};
  std::vector<Id> cutter;
  const double pi = std::numbers::pi;
  std::string error;
  const auto add_edge = [&](Curve curve, double start, double end,
                            Id first = 0, Id last = 0) {
    require(append_curve(source, curve, start, end, first, last, false, nullptr, &error),
            error);
    return source.edges.back().id;
  };
  const auto circle = [&](double height) {
    if (conical) {
      const double radial = 1 - height;
      return Curve{0, CurveKind::Conic, profile.origin * radial + support.origin * height,
                   profile.u * radial, profile.v * radial};
    }
    const double axial = spherical ? std::sin(height) : height;
    const double radial = spherical ? std::cos(height) : 1;
    return Curve{0, CurveKind::Conic, support.origin + support.w * axial,
                 support.u * radial, support.v * radial};
  };
  const Id b0 = add_edge(circle(low), 0, pi), t0 = add_edge(circle(high), 0, pi);
  const auto bottom = edge(source, b0)->vertices, top = edge(source, t0)->vertices;
  const Id b1 = add_edge(circle(low), pi, 2 * pi, bottom[1], bottom[0]);
  const Id t1 = add_edge(circle(high), pi, 2 * pi, top[1], top[0]);
  const auto side_edge = [&](Vec3 radial, Id first, Id last) {
    if (conical) {
      const Vec3 base = profile.origin + radial;
      return add_edge({0, CurveKind::Line, base, support.origin - base}, low, high, first, last);
    }
    const Curve meridian = spherical ?
                               Curve{0, CurveKind::Conic, support.origin, radial, support.w} :
                               Curve{0, CurveKind::Line, support.origin + radial, support.w};
    return add_edge(meridian, low, high, first, last);
  };
  const Vec3 radial = conical ? profile.u : support.u;
  const Vec3 opposite = spherical ? support.u * std::cos(pi) + support.v * std::sin(pi) :
                                    radial * -1;
  const Id meridian0 = side_edge(radial, bottom[0], top[0]);
  const Id meridian1 = side_edge(opposite, bottom[1], top[1]);
  const auto ring = [](Id id, bool reverse, double level) {
    const Curve map{0, CurveKind::Line, {0,level,0}, {1,0,0}};
    return Coedge{id, reverse, std::make_shared<const Curve>(map)};
  };
  const auto meridian = [](Id id, bool reverse, double angle) {
    const Curve map{0, CurveKind::Line, {angle,0,0}, {0,1,0}};
    return Coedge{id, reverse, std::make_shared<const Curve>(map)};
  };
  const auto add_face = [&](Id support_id, std::vector<Coedge> border) {
    Face face;
    face.id = source.next_id++;
    face.surface = support_id;
    face.outer = std::move(border);
    cutter.push_back(face.id);
    source.faces.push_back(std::move(face));
  };
  add_face(support.id, {ring(b0, false, low), meridian(meridian1, false, pi),
                         ring(t0, true, high), meridian(meridian0, true, 0)});
  add_face(support.id, {ring(b1, false, low), meridian(meridian0, false, 2 * pi),
                         ring(t1, true, high), meridian(meridian1, true, pi)});
  for (bool upper : {false, true}) {
    Surface plane;
    plane.id = source.next_id++;
    const Curve boundary = circle(upper ? high : low);
    plane.origin = boundary.origin;
    plane.u = boundary.u;
    plane.v = boundary.v;
    source.surfaces.push_back(plane);
    add_face(plane.id, upper ? std::vector<Coedge>{{t0, false}, {t1, false}} :
                              std::vector<Coedge>{{b1, true}, {b0, true}});
  }
  return cutter;
}

void check_spherical_cut_of_pretrimmed_splines(const Model &saved)
{
  Model source = saved;
  std::vector<Id> stock;
  for (const Face &f : saved.faces) {
    stock.push_back(f.id);
  }
  Surface sphere;
  sphere.kind = SurfaceKind::Sphere;
  sphere.origin = {.60, .48, 1.07};
  sphere.u = {.25, 0, 0};
  sphere.v = {0, .25, 0};
  sphere.w = {0, 0, .25};
  const auto cutter = append_test_quadric_band(source, sphere, -.4, .5);
  const auto before = encode(source, {});
  const std::array points{Vec3{.604, .501, 1.011}, Vec3{.40, .55, .75},
                          Vec3{.617, .497, 1.154}, Vec3{-1, -1, 0}};
  const auto in = PointClassification::Inside, out = PointClassification::Outside;
  for (const auto &[operation, expected] :
       {std::pair{BooleanOperation::Intersect, std::vector{in, out, out, out}},
        std::pair{BooleanOperation::Subtract, std::vector{out, in, out, out}},
        std::pair{BooleanOperation::Union, std::vector{in, in, in, out}}})
  {
    const auto cut = boolean_bodies_result(source, stock, cutter, operation);
    require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == before,
            "Spherical cutter failed on two previously trimmed NURBS faces: " + cut.message);
    std::string error;
    const auto bytes = encode(*cut.model, {});
    const auto reopened = decode(bytes.data(), bytes.size(), &error);
    require(reopened && encode(reopened->model, {}) == bytes, error);
    check_closed_display(reopened->model);
    std::vector<Id> faces;
    for (const Face &f : reopened->model.faces) {
      faces.push_back(f.id);
    }
    require(classify_body_points(reopened->model, faces, points, {}, &error) == expected,
            "Spherical cut of a saved NURBS solid kept the wrong material: " + error);
  }
}

void check_certified_spline_copy_translation()
{
  Model model;
  RationalBSplineSurface net{2, 2, {0, 0, 0, 1, 1, 1}, {0, 0, 0, 1, 1, 1}, 3, 3, {}, {}};
  for (int v = 0; v < 3; ++v) {
    for (int u = 0; u < 3; ++u) {
      net.poles.push_back({u * .5, v * .5, 1 + (u == 1 ? .125 : 0) + (v == 1 ? .0625 : 0)});
      net.weights.push_back(1);
    }
  }
  Selection selection;
  selection.mode = 4;
  for (const auto &region : append_test_spline_roof(model, {0, 0, -1}, {1, 1, 0}, net)) {
    selection.faces.push_back(region.face);
  }
  std::string error;
  const auto bytes = encode(model, selection);
  const auto source = ValidatedModel::decode(bytes.data(), bytes.size(), selection, &error);
  require(source && !source->spline_trim_bounds().empty(), error);
  const auto duplicated = duplicate_elements(source->model(), selection, &error, &*source);
  require(bool(duplicated), error);
  const auto checked = ValidatedModel::create_appended(
      std::make_shared<const Model>(duplicated->model), *source, &error);
  require(checked && checked->spline_trim_bounds().size() == 2 * source->spline_trim_bounds().size(),
          "The translated copy lost its source boundary certificates: " + error);

  for (const Vec3 offset : {Vec3{2.5, -.1, .07}, Vec3{1e12, -1e12, .25}}) {
    const auto moved = translate_validated_spline_components(*checked, duplicated->selection, offset, &error);
    Affine matrix;
    matrix.translation = offset;
    const auto ordinary = transform_selected(duplicated->model, duplicated->selection, matrix);
    require(bool(moved) == bool(ordinary), "Reused trim bounds disagreed with independent validation");
    if (moved) {
      const auto actual = encode(moved->model, moved->selection);
      require(!actual.empty() && actual == encode(ordinary->model, ordinary->selection),
              "Reused trim bounds changed the geometry, selection or tolerance of the copy");
    }
  }

  // Compare a chain of complete moves and rotations with independent validation.
  // Replaying the stored frame must still reproduce every coefficient exactly.
  auto current = source;
  Affine turn;
  turn.columns = {{{.8, .6, 0}, {-.6, .8, 0}, {0, 0, 1}}};
  Affine shift;
  shift.translation = {.1, -.25, .125};
  for (const Affine &motion : {turn, shift, turn, shift}) {
    const auto moved = transform_validated_spline_components(*current, selection, motion, &error);
    const auto ordinary = transform_selected(current->model(), selection, motion, &error);
    require(moved && ordinary, "Spline transform failed: " + error);
    const auto encoded = encode(moved->model, moved->selection);
    require(!encoded.empty() && encoded == encode(ordinary->model, ordinary->selection),
            "Transported spline proofs changed the stored shape");
    auto committed_selection = selection;
    const auto committed = current->transform_spline_components(committed_selection, motion, &error);
    require(committed && encode(committed->model(), committed_selection) == encoded,
            "Immutable affine commit changed the shape or selection");
    const auto &frame = committed->model().affine_source;
    require(frame && !frame->last_output.empty() &&
                frame->last_output == detail::affine_history_key(committed->model()) &&
                moved->model.affine_source &&
                frame->last_output == moved->model.affine_source->last_output,
            "Affine history key differed from a cold source check or the original editor path");
    /* Compare both verification policies independently. The editor carries conservative
     * error bounds through a transform. A cold validation recomputes them from scratch. */
    const auto prior_commit = [&]() -> std::optional<ValidatedModel> {
      detail::ScopedParameterCurveProofs proofs;
      auto prior = transform_validated_spline_components(*current, selection, motion, &error);
      if (!prior) {
        return {};
      }
      return ValidatedModel::create(std::make_shared<const Model>(std::move(prior->model)), &error);
    }();
    require(prior_commit && !prior_commit->spline_trim_bounds().empty() &&
                std::ranges::equal(prior_commit->spline_trim_bounds(),
                                   committed->spline_trim_bounds()),
            "Affine commit changed the editor's validated spline bounds");
    const auto checked_again = ValidatedModel::create(committed->shared_model(), &error);
    const auto cold = ValidatedModel::create(std::make_shared<const Model>(ordinary->model), &error);
    require(checked_again && cold && !cold->spline_trim_bounds().empty() &&
                std::ranges::equal(checked_again->spline_trim_bounds(), cold->spline_trim_bounds()),
            "Affine commit changed independent validation of the spline bounds");
    current = ValidatedModel::decode(encoded.data(), encoded.size(), selection, &error);
    require(current && recover_affine_source(current->model()).has_value(),
            "Could not replay transformed spline source: " + error);
  }
  const auto rotated = transform_validated_spline_components(
      *checked, duplicated->selection, turn, &error);
  const auto ordinary = transform_selected(checked->model(), duplicated->selection, turn, &error);
  require(rotated && ordinary && encode(rotated->model, rotated->selection) ==
                                     encode(ordinary->model, ordinary->selection),
          "Rotation of a copied spline component changed the source: " + error);

}

void check_boolean_of_two_pretrimmed_spline_solids()
{
  Model source;
  std::array<std::vector<Id>, 2> operands;
  for (int i = 0; i < 2; ++i) {
    Model body;
    body.next_id = source.next_id;
    RationalBSplineSurface net{2, 2, {0,0,0,1,1,1}, {0,0,0,1,1,1}, 3, 3, {}, {}};
    for (int v = 0; v < 3; ++v) {
      for (int u = 0; u < 3; ++u) {
        const double x = u * .5, y = v * .5;
        double z = 1 + (u == 1 ? .125 : 0) + (v == 1 ? .0625 : 0);
        if (i == 1) {
          z += (x - .5) / 4 + (v == 1 ? -.25 : .25) / 16 - .015625;
        }
        net.poles.push_back({x, y, z});
        net.weights.push_back(1);
      }
    }
    auto regions = append_test_spline_roof(body,
                                          i == 0 ? Vec3{0,0,-1} : Vec3{.125,0,-.75},
                                          i == 0 ? Vec3{1,1,0} : Vec3{.875,1,0},
                                          net);
    if (i == 1) {
      rechart_test_spline_face(body, regions[1]);
    }
    std::vector<Id> faces;
    for (const auto &region : regions) {
      faces.push_back(region.face);
    }
    const auto outline = i == 0 ? std::array{Vec3{-1,0,-2}, Vec3{2,.75,-2},
                                             Vec3{2,2,-2}, Vec3{-1,2,-2}} :
                                  std::array{Vec3{-1,-1,-2}, Vec3{2,-1,-2},
                                             Vec3{2,.3125,-2}, Vec3{-1,1.0625,-2}};
    const auto cutter = append_weighted_recut_tool(body, outline);
    const auto cropped = boolean_bodies_result(body, faces, cutter, BooleanOperation::Intersect);
    require(cropped.succeeded(), "Could not prepare the independently trimmed operand: " + cropped.message);
    const auto blob = encode(*cropped.model, {});
    std::string error;
    const auto reopened = decode(blob.data(), blob.size(), &error);
    require(bool(reopened), error);
    const Model &m = reopened->model;
    check_closed_display(m);
    for (const Face &f : m.faces) {
      operands[i].push_back(f.id);
    }
    source.vertices.insert(source.vertices.end(), m.vertices.begin(), m.vertices.end());
    source.curves.insert(source.curves.end(), m.curves.begin(), m.curves.end());
    source.edges.insert(source.edges.end(), m.edges.begin(), m.edges.end());
    source.surfaces.insert(source.surfaces.end(), m.surfaces.begin(), m.surfaces.end());
    source.faces.insert(source.faces.end(), m.faces.begin(), m.faces.end());
    source.next_id = m.next_id;
  }

  const auto original = encode(source, {});
  const std::array queries{Vec3{.4,.5,0}, Vec3{.4,.9,0}, Vec3{.4,.1,0},
                           Vec3{-.1,.5,0}, Vec3{.4,.5,1.08}, Vec3{.7,.5,1.095}};
  const auto in = PointClassification::Inside, out = PointClassification::Outside;
  for (const auto op : {BooleanOperation::Intersect, BooleanOperation::Subtract,
                        BooleanOperation::Union})
  {
    const bool cutter_first = op != BooleanOperation::Subtract;
    const auto cut = boolean_bodies_result(
        source, operands[cutter_first], operands[!cutter_first], op);
    require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == original,
            "Could not Boolean the two saved spline bodies: " + cut.message);
    std::string error;
    const auto blob = encode(*cut.model, {});
    const auto reopened = decode(blob.data(), blob.size(), &error);
    require(reopened && encode(reopened->model, {}) == blob, error);
    check_closed_display(reopened->model);
    std::vector<Id> faces;
    for (const Face &face : reopened->model.faces) {
      faces.push_back(face.id);
    }
    const auto expected = op == BooleanOperation::Intersect ? std::vector{in,out,out,out,out,out} :
                          op == BooleanOperation::Subtract ? std::vector{out,in,out,out,in,out} :
                                                             std::vector{in,in,in,out,in,in};
    require(classify_body_points(reopened->model, faces, queries, {}, &error) == expected,
            "Boolean of two saved spline bodies kept the wrong material: " + error);
    if (op == BooleanOperation::Intersect) {
      // The horizontal cutter crosses the saved fitted edge shared by the two
      // NURBS faces. Both sections must reuse the same root on that seam.
      constexpr double height = 1.0908203125;
      check_spline_recut(
          reopened->model,
          {{{-1,-1,height}, {2,-1,height}, {2,2,height}, {-1,2,height}}},
          {{{.56,.5,1.0915}, {.56,.5,1.08}, {1.3,.5,1.2}, {2.2,.5,1.2}}},
          /*swapped=*/true);
      check_spherical_cut_of_pretrimmed_splines(reopened->model);
      check_cylinder_bore_across_saved_spline_seam(reopened->model);
    }
  }
}

void check_mixed_spline_cylinder_contour()
{
  RationalBSplineSurface dome{2, 2, {0,0,0,1,1,1}, {0,0,0,1,1,1}, 3, 3, {}, {}};
  const auto square = [](int i) { return i == 1 ? -.25 : .25; };
  for (int v = 0; v < 3; ++v) {
    for (int u = 0; u < 3; ++u) {
      dome.poles.push_back({u * .5, v * .5, .04 - square(u) - square(v)});
      dome.weights.push_back(1);
    }
  }
  Model source;
  std::vector<Id> stock;
  for (const auto &region : append_test_spline_roof(source, {0,0,-1}, {1,1,0}, dome)) {
    stock.push_back(region.face);
  }
  Surface cylinder;
  cylinder.kind = SurfaceKind::Cylinder;
  cylinder.origin = {.5,.5,.515625};
  cylinder.u = {.5,0,0};
  cylinder.v = {0,0,-.5};
  cylinder.w = {0,1,0};
  const auto cutter = append_test_quadric_band(source, cylinder, -1.5, 1.5);

  // Both stock side planes meet the infinite cylinder along a generator,
  // above the actual side trims. The interior contour is the only cut.
  std::string error;
  const auto input = encode(source, {});
  const std::array samples{Vec3{.5,.5,.025}, Vec3{.5,.5,-.25},
                            Vec3{.5,.5,.5}, Vec3{1.15,.5,.25}};
  const auto in = PointClassification::Inside, out = PointClassification::Outside;
  for (const auto op : {BooleanOperation::Intersect, BooleanOperation::Subtract,
                        BooleanOperation::Union})
  {
    const auto cut = boolean_bodies_result(source, stock, cutter, op);
    require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(source, {}) == input,
            "Mixed spline and cylinder contour failed: " + cut.message);
    const auto bytes = encode(*cut.model, {});
    const auto reopened = decode(bytes.data(), bytes.size(), &error);
    require(reopened && encode(reopened->model, {}) == bytes, error);
    const auto &model = reopened->model;
    check_closed_display(model);
    std::vector<Id> faces;
    for (const Face &face : model.faces) {
      faces.push_back(face.id);
    }
    const auto expected = op == BooleanOperation::Intersect ? std::vector{in,out,out,out} :
                          op == BooleanOperation::Subtract ? std::vector{out,in,out,out} :
                                                             std::vector{in,in,in,out};
    require(classify_body_points(model, faces, samples, {}, &error) == expected,
            "Mixed spline and cylinder contour kept the wrong material: " + error);
    require(std::count_if(model.edges.begin(), model.edges.end(), [&](const Edge &edge) {
              return edge.vertices[0] == edge.vertices[1] &&
                     curve(model, edge.curve)->kind == CurveKind::BSpline;
            }) == 1,
            "The mixed pair lost its shared native spline contour");
  }
}

enum class ConeContour { Closed, ClampedRim, InteriorTrim };

void check_mixed_spline_cone_contour(ConeContour contour, bool weighted = false)
{
  Model source;
  const Id profile = source.next_id++;
  source.curves.push_back({profile, CurveKind::Conic, {}, {2,0,0}, {0,2,0}});
  Surface cone;
  cone.kind = SurfaceKind::Cone;
  cone.origin = {0,0,2};
  cone.curve = profile;
  cone.end = 2 * std::numbers::pi;
  const auto first = append_test_quadric_band(source, cone, 0, .5);

  // Move the loop across the roof's top border for the two open cuts. The
  // same border is either on a knot limit or within the underlying spline.
  const bool closed = contour == ConeContour::Closed;
  const bool interior_trim = contour == ConeContour::InteriorTrim;
  const double low_y = interior_trim ? .0625 : .125;
  const double high_y = interior_trim ? .6875 : .625;
  const double center_y = closed ? .375 : .5;
  const double a = (low_y - center_y) * 2, b = (high_y - center_y) * 2;
  const std::array squared_y{a * a, a * b, b * b};
  constexpr double x0 = 1.5, y0 = .375, floor = 1. / 64;
  const double radius = std::hypot(x0, y0);
  RationalBSplineSurface roof{2, 2, {1.25,1.25,1.25,1.75,1.75,1.75},
                             {low_y,low_y,low_y,high_y,high_y,high_y}, 3, 3, {}, {}};
  const std::array squared_x{.25,-.25,.25};
  for (int v = 0; v < 3; ++v) {
    for (int u = 0; u < 3; ++u) {
      const double x = 1.25 + .25 * u, y = std::lerp(low_y, high_y, .5 * v);
      const double z = 2 - radius - ((x - x0) * x0 + (y - y0) * y0) / radius + .018 -
                       .22 * (squared_x[u] + squared_y[v]);
      roof.poles.push_back({x,y,z});
      roof.weights.push_back(weighted ? 1 + .0625 * ((u + 2 * v) % 3) : 1);
    }
  }
  std::vector<Id> second;
  for (const auto &region : append_test_spline_roof(
           source, {1.25,.125,floor}, {1.75,.625,0}, roof)) {
    second.push_back(region.face);
  }
  const auto original = encode(source, {});
  const auto result = boolean_bodies_result(source, first, second, BooleanOperation::Intersect);
  require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
              encode(source, {}) == original,
          "Mixed spline and cone contour failed: " + result.message);
  std::string error;
  const auto bytes = encode(*result.model, {});
  const auto reopened = decode(bytes.data(), bytes.size(), &error);
  require(reopened && encode(reopened->model, {}) == bytes, error);
  const Model &model = reopened->model;
  check_closed_display(model);
  std::map<Id, std::set<SurfaceKind>> cut_owners;
  std::vector<Id> faces;
  for (const Face &face : model.faces) {
    faces.push_back(face.id);
    const auto collect = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        const Edge &border = *edge(model, use.edge);
        if ((border.vertices[0] == border.vertices[1]) == closed &&
            curve(model, border.curve)->kind == CurveKind::BSpline && use.parameter_curve)
        {
          cut_owners[border.id].insert(surface(model, face.surface)->kind);
        }
      }
    };
    collect(face.outer);
    for (const auto &hole : face.holes) {
      collect(hole);
    }
  }
  const auto mixed = std::find_if(cut_owners.begin(), cut_owners.end(), [](const auto &entry) {
    return entry.second == std::set{SurfaceKind::Cone, SurfaceKind::BSpline};
  });
  require(mixed != cut_owners.end(),
          "The cone and NURBS faces did not reuse one native cut edge and both maps");
  if (!closed) {
    const Edge &seam = *edge(model, mixed->first);
    const auto [low, high] = std::minmax(seam.vertices[0], seam.vertices[1]);
    const bool joined = std::any_of(cut_owners.begin(), cut_owners.end(), [&](const auto &entry) {
      const Edge &other = *edge(model, entry.first);
      const auto [other_low, other_high] = std::minmax(other.vertices[0], other.vertices[1]);
      return entry.second == std::set{SurfaceKind::Cone, SurfaceKind::Plane} &&
             other_low == low && other_high == high;
    });
    require(joined, "The open cut lost its two shared endpoints on the planar neighbor");
  }
  const double expected_z = 2 - std::hypot(x0, center_y);
  const std::array samples{Vec3{x0,center_y,expected_z-.02}, Vec3{x0,center_y,expected_z+.01},
                           Vec3{1.1,.25,.2}};
  using State = PointClassification;
  require(classify_body_points(model, faces, samples, {}, &error) ==
              std::vector{State::Inside, State::Outside, State::Outside},
          "Mixed spline and cone contour kept the wrong material: " + error);
  if (weighted && contour == ConeContour::ClampedRim) {
    // The next cut crosses the saved contour and reaches the original
    // clamped edge of the weighted roof at its other endpoint.
    for (bool angled : {false, true}) {
      Model saved = model;
      const double height = angled ? .34375 : .375;
      const double slope = angled ? .0625 : 0;
      const auto tool = append_weighted_recut_tool(
          saved, {{{-1,-1,height-slope}, {3,-1,height-slope},
                   {3,2,height+2*slope}, {-1,2,height+2*slope}}});
      const auto recut = boolean_bodies_result(saved, faces, tool, BooleanOperation::Intersect);
      require(recut.succeeded() && recut.diagnostics.path == BooleanPath::AnalyticRegions,
              "Could not cut the saved weighted cone and NURBS seam: " + recut.message);
      const auto recut_bytes = encode(*recut.model, {});
      const auto restored = decode(recut_bytes.data(), recut_bytes.size(), &error);
      require(restored && encode(restored->model, {}) == recut_bytes, error);
      check_closed_display(restored->model);
      std::vector<Id> result_faces;
      for (const Face &face : restored->model.faces) {
        result_faces.push_back(face.id);
      }
      const std::array queries{Vec3{1.4,.33,.4}, Vec3{1.4,.33,.3}, Vec3{1.8,.33,.4}};
      require(classify_body_points(restored->model, result_faces, queries, {}, &error) ==
                  std::vector{State::Inside, State::Outside, State::Outside},
              "The saved weighted recut kept the wrong side of the plane: " + error);
    }
  }
}

enum class OverlapCap { None, Cone, Sphere };

void map_test_conic_band(const Model &source,
                         Face &face,
                         double start,
                         double end,
                         double height)
{
  const std::array corners{Vec3{start, 0, 0}, Vec3{end, 0, 0},
                           Vec3{end, height, 0}, Vec3{start, height, 0}};
  for (size_t i = 0; i < corners.size(); ++i) {
    Coedge &use = face.outer[i];
    const Edge &border = *edge(source, use.edge);
    const double a = use.reversed ? border.end : border.start;
    const double b = use.reversed ? border.start : border.end;
    const Vec3 from = corners[i], to = corners[(i + 1) % corners.size()];
    const Vec3 slope = (to - from) / (b - a);
    use.parameter_curve = std::make_shared<const Curve>(
        Curve{0, CurveKind::Line, from - slope * a, slope});
  }
}

void check_full_periodic_conic_wall()
{
  Model source;
  std::string error;
  const double period = 2 * std::numbers::pi;
  const auto add_rim = [&](double height, double radius) {
    const Curve conic{0, CurveKind::Conic, {0, 0, height}, {radius, 0, 0}, {0, radius, 0}};
    require(append_curve(source, conic, 0, period, 0, 0, true, nullptr, &error), error);
    return source.edges.back();
  };
  const Edge base = add_rim(0, 2), top = add_rim(1, 1);
  require(append_curve(source, *line({2, 0, 0}, {1, 0, 1}), 0, 1,
                       base.vertices[0], top.vertices[0], false, nullptr, &error),
          error);
  const Id seam = source.edges.back().id;
  const Id wall_id = source.next_id++;
  Surface wall;
  wall.id = wall_id;
  wall.kind = SurfaceKind::Cone;
  wall.curve = base.curve;
  wall.origin = {0, 0, 2};
  wall.end = period;
  source.surfaces.push_back(wall);
  source.faces.push_back({source.next_id++, wall.id,
                         {{base.id, false}, {seam, false}, {top.id, true}, {seam, true}}});
  const auto add_cap = [&](const Edge &rim, bool reversed) {
    Surface plane;
    plane.id = source.next_id++;
    plane.origin = vertex(source, rim.vertices[0])->position;
    plane.u.x = plane.v.y = 1;
    source.surfaces.push_back(plane);
    source.faces.push_back({source.next_id++, plane.id, {{rim.id, reversed}}});
  };
  add_cap(base, true);
  add_cap(top, false);
  const std::array first{source.faces[0].id, source.faces[1].id, source.faces[2].id};
  Surface sphere;
  sphere.kind = SurfaceKind::Sphere;
  sphere.origin = {1.56, .39, .515};
  sphere.u = {0, .09375, 0};
  sphere.v = {-.09375, 0, 0};
  sphere.w = {0, 0, .09375};
  const auto second = append_test_quadric_band(source, sphere, -1.375, 1.375);

  struct WallCase {
    SurfaceKind kind;
    bool mapped;
    bool expanding = false, reversed = false;
  };
  const Model fixture = source;
  for (const auto [kind, mapped, expanding, reversed] : {
           WallCase{SurfaceKind::Cone, false},
           WallCase{SurfaceKind::Cone, true},
           WallCase{SurfaceKind::Ruled, false},
           WallCase{SurfaceKind::Ruled, true},
           WallCase{SurfaceKind::Ruled, true, true},
           WallCase{SurfaceKind::Ruled, true, false, true},
           WallCase{SurfaceKind::Ruled, true, true, true},
       })
  {
    source = fixture;
    // Older files authored the same full band as two conic profiles.
    Surface &support = source.surfaces.front();
    support.kind = kind;
    if (kind == SurfaceKind::Ruled) {
      support.origin = {};
      support.curve = expanding ? top.curve : base.curve;
      support.other_curve = expanding ? base.curve : top.curve;
      auto &loop = source.faces.front().outer;
      if (expanding) {
        std::rotate(loop.begin(), loop.begin() + 2, loop.end());
        std::swap(support.start, support.end);
      }
      if (reversed) {
        support.start = 1. - support.start;
        support.end = 1. - support.end;
        support.reverse_first = support.reverse_second = true;
      }
    }
    if (mapped) {
      map_test_conic_band(source,
                          source.faces.front(),
                          support.start,
                          support.end,
                          kind == SurfaceKind::Ruled ? 1. : .5);
    }
    require(validate_source(source, &error), error);
    const auto input = encode(source, {});
    const auto reopened = decode(input.data(), input.size(), &error);
    require(bool(reopened), error);
    const auto cut = boolean_bodies_result(
        reopened->model, first, second, BooleanOperation::Intersect);
    require(cut.succeeded() && encode(reopened->model, {}) == input,
            "Full periodic conic wall Boolean failed: " + cut.message);
    check_closed_display(*cut.model);
    std::vector<Id> ids;
    for (const Face &face : cut.model->faces) {
      ids.push_back(face.id);
    }
    const std::array samples{Vec3{1.497, .374, .454}, sphere.origin, Vec3{1.3, .25, .2}};
    using State = PointClassification;
    require(classify_body_points(*cut.model, ids, samples, {}, &error) ==
                std::vector{State::Inside, State::Outside, State::Outside},
            "Full periodic conic wall kept the wrong material: " + error);
  }
}

void check_tilted_cone_wall_contour(double cap_height, bool expect_empty = false)
{
  Model source;
  std::string error;
  const Curve profile{0, CurveKind::Conic, {}, {2, 0, 0}, {0, 2, 0}};
  require(append_curve(source, profile, 0, 2 * std::numbers::pi, 0, 0, true, nullptr, &error),
          error);
  const Edge rim = source.edges.back();
  require(append_curve(source, *line({2, 0, 0}, {0, 0, 2}), 0, 1,
                       rim.vertices[0], 0, false, nullptr, &error),
          error);
  const Id seam = source.edges.back().id;
  Surface wall;
  wall.id = source.next_id++;
  wall.kind = SurfaceKind::Cone;
  wall.curve = rim.curve;
  wall.origin = {0, 0, 2};
  wall.end = rim.end;
  Surface cap;
  cap.id = source.next_id++;
  cap.u.x = cap.v.y = 1;
  source.surfaces = {wall, cap};
  source.faces = {{source.next_id++, wall.id, {{rim.id, false}, {seam, false}, {seam, true}}},
                  {source.next_id++, cap.id, {{rim.id, true}}}};

  // A saved plane cut leaves one full wall with an inclined elliptical rim.
  const bool crosses_cap = cap_height < .5;
  Surface plane;
  plane.origin.z = cap_height;
  plane.u = {1, 0, crosses_cap ? .015625 : .0625};
  plane.v = {0, 1, crosses_cap ? .15625 : .1875};
  const auto band = boolean_split_body_by_plane(source, plane, 1e-12, &error);
  require(bool(band), "Could not build the tilted cone fixture: " + error);
  source = band->negative;
  std::vector<Id> first;
  for (const Face &face : source.faces) {
    first.push_back(face.id);
  }
  Surface sphere;
  sphere.kind = SurfaceKind::Sphere;
  sphere.origin = {1.56, .39, .515};
  sphere.u = {0, .09375, 0};
  sphere.v = {-.09375, 0, 0};
  sphere.w = {0, 0, .09375};
  const auto second = append_test_quadric_band(source, sphere, -1.375, 1.375);
  const auto original = encode(source, {});
  const auto saved = decode(original.data(), original.size(), &error);
  require(bool(saved), error);
  const auto cut = boolean_bodies_result(
      saved->model, first, second, BooleanOperation::Intersect);
  require(cut.succeeded() && encode(saved->model, {}) == original,
          "Cone contour under the tilted cap failed: " + cut.message);
  if (expect_empty) {
    require(cut.status == BooleanStatus::Empty,
            "A tilted cap just below the contour admitted a false intersection");
    return;
  }
  require(cut.status != BooleanStatus::Empty && cut.model,
          "A tilted cap with overlapping material returned an empty intersection");
  check_closed_display(*cut.model);
  std::vector<Id> faces;
  for (const Face &face : cut.model->faces) {
    faces.push_back(face.id);
  }
  // The final two points are inside both supports. The lower caps separate
  // them from the body at different heights.
  const std::array samples{Vec3{1.497, .374, .454}, sphere.origin, Vec3{1.3, .25, .2},
                           Vec3{1.482, .363, .472}, Vec3{1.49, .365, .462}};
  using State = PointClassification;
  const auto retained_by_cap = [&](Vec3 point) {
    const double height = cap_height + plane.u.z * point.x + plane.v.z * point.y;
    return point.z < height ? State::Inside : State::Outside;
  };
  require(classify_body_points(*cut.model, faces, samples, {}, &error) ==
              std::vector{State::Inside, State::Outside, State::Outside,
                          retained_by_cap(samples[3]), retained_by_cap(samples[4])},
          "Cone contour under the tilted cap kept the wrong material: " + error);
}

void check_cone_sphere_contour(bool cone_seam,
                               bool sphere_seam,
                               OverlapCap cap = OverlapCap::None,
                               bool legacy_ruled_cone = false,
                               bool mapped_ruled_cone = false)
{
  Model source;
  const Id profile = source.next_id++;
  const double x = cone_seam ? 2 / std::hypot(1., .25) : 2;
  const double y = cone_seam ? .25 * x : 0;
  source.curves.push_back({profile, CurveKind::Conic, {}, {x,y,0}, {-y,x,0}});
  Surface cone;
  cone.kind = SurfaceKind::Cone;
  cone.origin = {0,0,2};
  cone.curve = profile;
  cone.end = 2 * std::numbers::pi;
  const auto first = append_test_quadric_band(
      source, cone, cap == OverlapCap::Cone ? .2265625 : 0, .5);
  if (legacy_ruled_cone) {
    // Older models can store the same band as two conics with linear
    // interpolation between corresponding angles.
    for (Face &face : source.faces) {
      if (surface(source, face.surface)->kind != SurfaceKind::Cone) {
        continue;
      }
      const Edge &rim = *edge(source, face.outer.front().edge);
      Surface ruled;
      ruled.id = source.next_id++;
      ruled.kind = SurfaceKind::Ruled;
      ruled.curve = rim.curve;
      ruled.other_curve = edge(source, face.outer[2].edge)->curve;
      ruled.start = face.outer.front().reversed ? rim.end : rim.start;
      ruled.end = face.outer.front().reversed ? rim.start : rim.end;
      face.surface = ruled.id;
      for (Coedge &use : face.outer) {
        use.parameter_curve.reset();
      }
      if (mapped_ruled_cone) {
        map_test_conic_band(source, face, ruled.start, ruled.end, 1.);
      }
      source.surfaces.push_back(ruled);
    }
  }
  Surface sphere;
  sphere.kind = SurfaceKind::Sphere;
  sphere.origin = {1.56,.39,.515};
  sphere.u = sphere_seam ? Vec3{-.09375,0,0} : Vec3{0,.09375,0};
  sphere.v = sphere_seam ? Vec3{0,-.09375,0} : Vec3{-.09375,0,0};
  sphere.w = {0,0,.09375};
  const auto second = append_test_quadric_band(
      source, sphere, cap == OverlapCap::Sphere ? -.75 : -1.375, 1.375);
  const auto previous = encode(source, {});
  const auto cut = boolean_bodies_result(source, first, second, BooleanOperation::Intersect);
  require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
              encode(source, {}) == previous,
          "The cone and sphere did not produce a native contour: " + cut.message);
  std::string error;
  const auto bytes = encode(*cut.model, {});
  const auto reopened = decode(bytes.data(), bytes.size(), &error);
  require(reopened && encode(reopened->model, {}) == bytes, error);
  const Model &model = reopened->model;
  check_closed_display(model);
  require(model.faces.size() == size_t(2 + cone_seam + sphere_seam + (cap != OverlapCap::None)),
          "The overlap kept the wrong curved face regions");
  std::vector<Id> faces;
  std::set<SurfaceKind> supports;
  std::map<Id, std::set<SurfaceKind>> owners;
  for (const Face &face : model.faces) {
    faces.push_back(face.id);
    const SurfaceKind kind = surface(model, face.surface)->kind;
    supports.insert(kind);
    for (const Coedge &use : face.outer) {
      require(bool(use.parameter_curve), "The cone and sphere overlap lost a native chart map");
      owners[use.edge].insert(kind);
    }
  }
  auto expected_supports = std::set{SurfaceKind::Cone, SurfaceKind::Sphere};
  if (cap != OverlapCap::None) {
    expected_supports.insert(SurfaceKind::Plane);
  }
  require(supports == expected_supports,
          "The overlap lost a native curved surface");
  std::map<Id, size_t> vertex_uses;
  std::set<Id> cap_vertices;
  size_t sections = 0;
  for (const auto &[id, kinds] : owners) {
    if (kinds.size() == 2 && kinds.contains(SurfaceKind::Plane)) {
      const auto &section = *edge(model, id);
      cap_vertices.insert(section.vertices.begin(), section.vertices.end());
    }
    else if (kinds.size() == 2) {
      const Edge &section = *edge(model, id);
      require(curve(model, section.curve)->kind == CurveKind::BSpline,
              "The cone and sphere intersection lost its native B-spline edge");
      ++sections;
      ++vertex_uses[section.vertices[0]];
      ++vertex_uses[section.vertices[1]];
    }
  }
  const size_t expected_sections = cone_seam && sphere_seam ? 4 : (cone_seam || sphere_seam ? 2 : 1);
  if (cap == OverlapCap::None) {
    require(sections == expected_sections, "The overlap kept the wrong number of curved sections");
  }
  size_t shared_cap_ends = 0;
  for (const auto &[vertex, degree] : vertex_uses) {
    require(degree == 2 || (degree == 1 && cap_vertices.contains(vertex)),
            "The sections did not reuse the native vertex at their common border");
    shared_cap_ends += degree == 1;
  }
  require(sections > 0 && shared_cap_ends == (cap == OverlapCap::None ? 0 : 2),
          "The curved intersection did not meet both ends of the cap");
  const std::array samples{Vec3{1.497,.374,.454}, sphere.origin, Vec3{1.3,.25,.2}};
  using State = PointClassification;
  require(classify_body_points(model, faces, samples, {}, &error) ==
              std::vector{State::Inside, State::Outside, State::Outside},
          "The cone and sphere contour kept the wrong material: " + error);
}

void check_weighted_plane_diagonal_boolean()
{
  // The roof bends along u, but its signed height against y=x is affine.
  // The diagonal is straight in UV and remains a rational curve in space.
  const RationalBSplineSurface roof{
      2, 1, {0,0,0,1,1,1}, {0,0,1,1}, 3, 2,
      {{0,0,1}, {.25,0,2}, {1,0,1}, {0,1,1}, {.25,1,2}, {1,1,1}}, {1,2,3,1,2,3}};
  Model fixture;
  const auto stock = append_test_spline_roof(fixture, {0,0,-1}, {1,1,1}, roof);
  const auto tool_ids = append_weighted_recut_tool(
      fixture, {{{-.5,-.5,-2}, {1.5,1.5,-2}, {1.5,3.5,-2}, {-.5,1.5,-2}}});
  std::vector<Id> stock_ids;
  for (const AnalyticFaceRegion &region : stock) {
    stock_ids.push_back(region.face);
  }
  using Pose = Vec3 (*)(Vec3);
  const Pose identity = [](Vec3 p) { return p; };
  const Pose skew = [](Vec3 p) { return Vec3{p.x + 3*p.z, p.y + 5*p.z, 2*p.y + 17*p.z}; };
  using State = PointClassification;
  const auto in = State::Inside, out = State::Outside;
  std::string error;
  for (Pose pose : {identity, skew}) {
    Model source = fixture;
    pose_spline_test_model(source, pose);
    const auto saved = encode(source, {});
    const std::array queries{pose({.25,.75,1.25}), pose({.75,.25,.5}), pose({.5,1.25,.5})};
    for (bool swapped : {false, true}) {
      const auto &first = swapped ? tool_ids : stock_ids;
      const auto &second = swapped ? stock_ids : tool_ids;
      for (const auto operation : {BooleanOperation::Union, BooleanOperation::Intersect,
                                   BooleanOperation::Subtract})
      {
        const auto result = boolean_bodies_result(source, first, second, operation);
        require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                    encode(source, {}) == saved,
                "The plane cut of the weighted roof failed: " + result.message);
        const auto bytes = encode(*result.model, {});
        const auto opened = decode(bytes.data(), bytes.size(), &error);
        require(opened && encode(opened->model, {}) == bytes,
                "The weighted roof cut did not reopen: " + error);
        check_closed_display(opened->model);
        std::vector<Id> faces;
        for (const Face &f : opened->model.faces) {
          faces.push_back(f.id);
        }
        const auto expected = operation == BooleanOperation::Union ? std::vector{in,in,in} :
                              operation == BooleanOperation::Intersect ? std::vector{in,out,out} :
                              swapped ? std::vector{out,out,in} : std::vector{out,in,out};
        require(classify_body_points(opened->model, faces, queries, {}, &error) == expected,
                "The curved weighted cut kept the wrong material: " + error);
        const auto &model = opened->model;
        require(std::count_if(model.edges.begin(), model.edges.end(), [&](const Edge &edge) {
                  const Curve &cut = *curve(model, edge.curve);
                  if (!cut.spline || cut.spline->weights.front() == cut.spline->weights.back()) {
                    return false;
                  }
                  const Vec3 point = evaluate(cut, std::midpoint(edge.start, edge.end));
                  return length(point - pose({.5,.5,1.5})) < 1e-12;
                }) == 1,
                "The cut did not keep one shared curved edge");
      }
    }
  }
}

void check_reopened_weighted_spline_recut(Model model)
{
  // The new tool wall crosses the original roof seam at (1/2, 1/2, 2.8671875).
  const std::array<Vec3, 4> corners{{{-.25,.5,-2}, {1.25,.5,-2},
                                     {1.25,1.25,-2}, {-.25,1.25,-2}}};
  std::vector<Id> kept;
  for (const Face &f : model.faces) kept.push_back(f.id);
  const auto cutter_faces = append_weighted_recut_tool(model, corners);
  std::string error;
  using State = PointClassification;
  using Pose = Vec3 (*)(Vec3);
  const Pose identity = [](Vec3 p) { return p; };
  const Pose tilt = [](Vec3 p) { return Vec3{p.x + 3 * p.z, p.y + 5 * p.z, 7 * p.z}; };
  for (const Pose pose : {identity, tilt}) {
    Model source = model;
    pose_spline_test_model(source, pose);
    const auto original = encode(source, {});
    const auto recut = boolean_bodies_result(source, kept, cutter_faces, BooleanOperation::Intersect);
    require(recut.succeeded() && encode(source, {}) == original,
            "Recut of a reopened weighted roof failed: " + recut.message);
    const Vec3 point = pose({.5,.5,2.8671875});
    require(std::count_if(recut.model->vertices.begin(), recut.model->vertices.end(),
                          [&](const Vertex &v) { return v.position == point; }) == 1,
            "The recut lost the shared native junction");

    const auto stored = encode(*recut.model, {});
    const auto loaded = decode(stored.data(), stored.size(), &error);
    require(loaded && encode(loaded->model, {}) == stored, "Weighted recut did not reload: " + error);
    std::vector<Id> recut_faces;
    for (const Face &f : loaded->model.faces) recut_faces.push_back(f.id);
    const std::array queries{pose({.5,.375,0}), pose({.5,.625,0}), pose({.875,.875,0})};
    require(classify_body_points(loaded->model, recut_faces, queries, {}, &error) ==
                std::vector{State::Outside, State::Inside, State::Outside},
            "The recut kept the wrong material: " + error);

    check_closed_display(loaded->model);
  }
}

void check_weighted_common_chart_spline_boolean()
{
  // The denominator 1+2u and these weighted x controls give x=u exactly.
  // Both roofs are curved. Their height difference is u-1/2 everywhere.
  const auto net = [](const std::array<double, 3> &height, double weight_scale,
                      bool split_v = false) {
    RationalBSplineSurface data{2, 2, {0,0,0,1,1,1}, {0,0,0,1,1,1}, 3, 3, {}, {}};
    const std::vector rows = split_v ? std::vector{0.,.25,.75,1.} : std::vector{0.,.5,1.};
    if (split_v) {
      data.v_count = rows.size();
      data.v_knots = {0,0,0,.5,1,1,1};
    }
    const std::array x{0., .25, 1.};
    for (double y : rows) {
      for (size_t i = 0; i < x.size(); ++i) {
        data.poles.push_back({x[i], y, height[i] + std::min(y, 1 - y)});
        data.weights.push_back(weight_scale * double(i + 1));
      }
    }
    return data;
  };
  Model model;
  const auto first = append_test_spline_roof(
      model, {0,0,-1}, {.75,.75,0}, net({2, 2.484375, 3}, 1));
  const auto second = append_test_spline_roof(
      model, {.25,.25,-1.5}, {1,1,0}, net({2.5, 2.734375, 2.5}, 4));
  const Id a = first[1].face, b = second[1].face;
  const Surface &first_roof = *surface(model, face(model, a)->surface);
  const Surface &second_roof = *surface(model, face(model, b)->surface);
  Surface changed_roof = second_roof;
  auto changed_data = std::make_shared<RationalBSplineSurface>(*changed_roof.spline);
  changed_data->weights[4] = std::nextafter(changed_data->weights[4], 9.);
  changed_roof.spline = std::move(changed_data);
  const auto different = detail::build_common_chart_spline_sections(
      first_roof, changed_roof, {}, 1e-9, 65536);
  require(different.discovery.status == SplinePlaneStatus::Unresolved && different.curves.empty(),
          "A change to one rational weight passed common-chart identity");
  SplinePlaneOptions limited;
  limited.max_coefficient_updates = 500;
  const auto exhausted = detail::build_common_chart_spline_sections(
      first_roof, second_roof, limited, 1e-9, 65536);
  require(exhausted.discovery.status == SplinePlaneStatus::Limit && exhausted.curves.empty(),
          "The weighted affine proof ignored its shared budget");

  // Refine through the direction with varying weights. The x scale gives
  // dyadic Cartesian controls after blending unequal homogeneous weights.
  auto coarse = net({2.5, 2.734375, 2.5}, 1);
  for (double &knot : coarse.u_knots) knot *= 30;
  for (Vec3 &pole : coarse.poles) pole.x *= 30;
  RationalBSplineSurface fine{2, 2, {0,0,0,15,30,30,30}, coarse.v_knots, 4, 3, {}, {}};
  const std::array x{0., 5., 21., 30.}, z{2.5, 2.65625, 2.59375, 2.5};
  for (double y : {0., .5, 1.}) {
    for (size_t i = 0; i < x.size(); ++i) {
      fine.poles.push_back({x[i], y, z[i] + std::min(y, 1 - y) + (x[i] - 15) / 16});
    }
    fine.weights.insert(fine.weights.end(), {1, 1.5, 2.5, 3});
  }
  const auto aligned = detail::build_common_chart_spline_sections(
      *bspline_surface(coarse), *bspline_surface(fine), {}, 1e-9, 65536);
  require(aligned.discovery.status == SplinePlaneStatus::Complete && aligned.curves.size() == 1 &&
              evaluate(aligned.curves.front().spatial, .5) == Vec3{15,.5,2.8671875},
          "Knot insertion changed the rational chart when blending unequal weights: " +
              aligned.discovery.message);

  std::vector<Id> first_faces, second_faces;
  for (const auto &region : first) first_faces.push_back(region.face);
  for (const auto &region : second) second_faces.push_back(region.face);
  using State = PointClassification;
  const std::array queries{Vec3{.375,.5,2.8125}, Vec3{.625,.5,2.90625}, Vec3{.5,.5,0}};
  const auto check = [&](const Model &source, BooleanOperation operation, bool swapped,
                         std::vector<State> expected) {
    const auto original = encode(source, {});
    const auto result = boolean_bodies_result(source,
                                             swapped ? second_faces : first_faces,
                                             swapped ? first_faces : second_faces,
                                             operation);
    require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
            "Boolean between weighted spline roofs failed: " + result.message);
    std::string error;
    const auto bytes = encode(*result.model, {});
    auto reopened = decode(bytes.data(), bytes.size(), &error);
    require(reopened && encode(reopened->model, {}) == bytes,
            "Weighted Boolean result did not reopen unchanged: " + error);
    std::vector<Id> ids;
    for (const Face &face : reopened->model.faces) ids.push_back(face.id);
    require(classify_body_points(reopened->model, ids, queries, {}, &error) == expected,
            "Weighted Boolean kept the wrong material: " + error);
    require(encode(source, {}) == original, "Weighted Boolean changed its operands");
    return std::move(reopened->model);
  };
  const auto check_section = [&](const Model &source, const AnalyticFaceRegion &other,
                                 bool recharted) {
    std::string error;
    const std::array pairs{AnalyticFacePair{{a, b}, {*first[1].domain, *other.domain}}};
    const auto graph = build_analytic_graph_batch(source, pairs, {}, &error);
    require(graph && graph->cuts.size() == 1 && graph->vertices.size() == 2 &&
                graph->cuts.front().uses.size() == 2,
            "Weighted roofs did not share a single trimmed cut: " + error);
    const auto &cut = graph->cuts.front();
    const Edge &e = *edge(graph->model, cut.edge);
    const Curve &spatial = *curve(graph->model, e.curve);
    require(spatial.spline && e.start == .25 && e.end == .75 &&
                evaluate(spatial, .5) == Vec3{.5,.5,2.8671875} &&
                evaluate(spatial, .5) != (evaluate(spatial, e.start) + evaluate(spatial, e.end)) * .5,
            "The weighted cut lost its spatial curve or trim");
    for (const auto &use : cut.uses) {
      const Vec3 uv{.5,.5,0};
      const Vec3 expected = use.face == b && recharted ? remap_test_spline_uv(uv) : uv;
      require(use.use.parameter_curve && evaluate(*use.use.parameter_curve, .5) == expected,
              "The weighted cut lost an original chart map");
    }
  };
  check_section(model, second[1], false);
  for (bool swapped : {false, true}) {
    check(model, BooleanOperation::Union, swapped, {State::Inside, State::Inside, State::Inside});
    Model intersection = check(model, BooleanOperation::Intersect, swapped,
                               {State::Outside, State::Outside, State::Inside});
    if (!swapped) check_reopened_weighted_spline_recut(std::move(intersection));
    check(model, BooleanOperation::Subtract, swapped,
          {swapped ? State::Inside : State::Outside, swapped ? State::Outside : State::Inside,
           State::Outside});
  }
  Model recharted = model;
  auto other = second[1];
  rechart_test_spline_face(recharted, other);
  check_section(recharted, other, true);
  check(recharted, BooleanOperation::Intersect, false, {State::Outside, State::Outside, State::Inside});

  Model refined = model;
  auto roof = std::find_if(refined.surfaces.begin(), refined.surfaces.end(), [&](const Surface &s) {
    return s.id == second_roof.id;
  });
  roof->spline = std::make_shared<const RationalBSplineSurface>(net({2.5, 2.734375, 2.5}, 4, true));
  check_section(refined, second[1], false);
  check(refined, BooleanOperation::Intersect, true, {State::Outside, State::Outside, State::Inside});
}

void check_mixed_degree_weighted_boolean()
{
  const std::vector<double> knots_v{0,0,0,1,1,1};
  RationalBSplineSurface low{2, 2, {0,0,0,35,35,35}, knots_v, 3, 3, {}, {}};
  RationalBSplineSurface high{3, 2, {0,0,0,0,35,35,35,35}, knots_v, 4, 3, {}, {}};
  const std::array x{0., 7., 20., 35.}, z{2.5, 2.5 + 7./32, 2.5 + 5./32, 2.5};
  for (double y : {0., .5, 1.}) {
    const double rise = y == .5 ? .5 : 0;
    low.poles.insert(low.poles.end(), {{0,y,2.5+rise}, {8.75,y,2.5+35./128+rise}, {35,y,2.5+rise}});
    low.weights.insert(low.weights.end(), {1, 2, 3});
    for (size_t i = 0; i < x.size(); ++i) {
      high.poles.push_back({x[i], y, z[i] + (x[i] - 17.5) / 32 + rise});
    }
    // The degree-three weights are (1, 5/3, 7/3, 3) up to scale. Their
    // denominator cannot be stored as doubles without a common factor.
    high.weights.insert(high.weights.end(), {3, 5, 7, 9});
  }

  Model source;
  const auto first = append_test_spline_roof(source, {0,0,-1}, {26.25,.75,0}, low);
  const auto second = append_test_spline_roof(source, {8.75,.25,-1.5}, {35,1,0}, high);
  std::vector<Id> kept, tool;
  for (const auto &region : first) kept.push_back(region.face);
  for (const auto &region : second) tool.push_back(region.face);
  const SurfaceDomain chart{{0,0}, {35,1}};
  const std::array pairs{AnalyticFacePair{{first[1].face, second[1].face}, {chart, chart}}};
  std::string error;
  const auto graph = build_analytic_graph_batch(source, pairs, {}, &error);
  require(graph && graph->cuts.size() == 1 && graph->cuts.front().uses.size() == 2,
          "Different rational degrees did not produce one shared cut: " + error);
  const Edge &trim = *edge(graph->model, graph->cuts.front().edge);
  const Curve &cut = *curve(graph->model, trim.curve);
  require(trim.start == .25 && trim.end == .75 && evaluate(cut, .5) == Vec3{17.5,.5,2.88671875},
          "Rational degree elevation changed the cut or its trim");
  for (const auto &use : graph->cuts.front().uses) {
    require(use.use.parameter_curve && evaluate(*use.use.parameter_curve, .5) == Vec3{17.5,.5,0},
            "Rational degree elevation changed an original chart map");
  }

  using State = PointClassification;
  const auto original = encode(source, {});
  const std::array queries{Vec3{13.125,.5,2.8125}, Vec3{21.875,.5,2.9375}, Vec3{17.5,.5,0}};
  for (bool swapped : {false, true}) {
    for (auto operation : {BooleanOperation::Intersect, BooleanOperation::Union,
                           BooleanOperation::Subtract}) {
      const auto result = boolean_bodies_result(
          source, swapped ? tool : kept, swapped ? kept : tool, operation);
      require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                  encode(source, {}) == original,
              "Boolean between different rational degrees failed: " + result.message);
      const auto stored = encode(*result.model, {});
      const auto reopened = decode(stored.data(), stored.size(), &error);
      require(reopened && encode(reopened->model, {}) == stored,
              "Mixed-degree Boolean did not reopen unchanged: " + error);
      std::vector<Id> faces;
      for (const Face &face : reopened->model.faces) faces.push_back(face.id);
      std::vector<State> expected{State::Inside, State::Inside, State::Inside};
      if (operation == BooleanOperation::Intersect) {
        expected = {State::Outside, State::Outside, State::Inside};
        const auto keeps_basis = [&](const RationalBSplineSurface &basis) {
          return std::any_of(reopened->model.surfaces.begin(), reopened->model.surfaces.end(),
                             [&](const Surface &surface) {
            return surface.spline && surface.spline->u_degree == basis.u_degree &&
                   surface.spline->u_knots == basis.u_knots && surface.spline->weights == basis.weights;
          });
        };
        require(keeps_basis(low) && keeps_basis(high), "The result lost an authored rational basis");
      }
      else if (operation == BooleanOperation::Subtract) {
        expected = {swapped ? State::Outside : State::Inside,
                    swapped ? State::Inside : State::Outside, State::Outside};
      }
      require(classify_body_points(reopened->model, faces, queries, {}, &error) == expected,
              "Mixed-degree Boolean kept the wrong material: " + error);
    }
  }
}

void check_independent_weight_boolean()
{
  // Both projected charts have x=u, y=v. The weights express 1+2u/30
  // and 3-2u/30, respectively. The second surface has an extra knot on
  // each axis. Inserting its middle u knot in the first surface would
  // need a Cartesian height of 8.46875 / 3, which is not a double.
  RationalBSplineSurface a{2,2,{0,0,0,30,30,30},{0,0,0,1,1,1},3,3,{},{}};
  RationalBSplineSurface b{2,2,{0,0,0,15,30,30,30},{0,0,0,.5,1,1,1},4,4,{},{}};
  for (double y : {0., .5, 1.}) {
    const double rise = std::min(y, 1 - y);
    a.poles.insert(a.poles.end(), {{0,y,2.75+rise}, {7.5,y,2.859375+rise}, {30,y,2.25+rise}});
    a.weights.insert(a.weights.end(), {1, 2, 3});
  }
  for (double y : {0., .25, .75, 1.}) {
    const double rise = std::min(y, 1 - y);
    b.poles.insert(b.poles.end(), {{0,y,2.5+rise}, {9,y,2.59375+rise},
                                   {25,y,2.65625+rise}, {30,y,2.5+rise}});
    b.weights.insert(b.weights.end(), {3, 2.5, 1.5, 1});
  }

  const auto left = bspline_surface(a), right = bspline_surface(b);
  require(left && right, "Invalid independent weight fixture");
  SplinePlaneOptions limited;
  limited.max_coefficient_updates = 2000;
  const auto limit = detail::build_common_chart_spline_sections(*left, *right, limited, 1e-9, 65536);
  require(limit.discovery.status == SplinePlaneStatus::Limit && limit.curves.empty(),
          "Independent chart or height proof escaped its shared budget");

  auto perturbed = b;
  perturbed.weights[1] = std::nextafter(perturbed.weights[1], 3.);
  const auto different = detail::build_common_chart_spline_sections(
      *left, *bspline_surface(perturbed), {}, 1e-9, 65536);
  require(different.discovery.status == SplinePlaneStatus::Unresolved && different.curves.empty(),
          "The height proof accepted a different projected chart");

  Model source;
  const auto first = append_test_spline_roof(source, {0,0,-1}, {22.5,.75,0}, a);
  const auto second = append_test_spline_roof(source, {7.5,.25,-1.5}, {30,1,0}, b);
  const SurfaceDomain chart{{0,0}, {30,1}};
  const std::array pairs{AnalyticFacePair{{first[1].face, second[1].face}, {chart, chart}}};
  std::string error;
  const auto graph = build_analytic_graph_batch(source, pairs, {}, &error);
  require(graph && graph->cuts.size() == 1 && graph->cuts.front().uses.size() == 2,
          "Independent weight bases lost their shared cut: " + error);
  const Edge &trim = *edge(graph->model, graph->cuts.front().edge);
  require(trim.start == .25 && trim.end == .75 &&
              evaluate(*curve(graph->model, trim.curve), .5) == Vec3{15,.5,2.8671875},
          "Rational height difference changed the curve or its trim");

  std::vector<Id> kept, tool;
  for (const auto &region : first) kept.push_back(region.face);
  for (const auto &region : second) tool.push_back(region.face);
  using State = PointClassification;
  using Pose = Vec3 (*)(Vec3);
  const Pose identity = [](Vec3 p) { return p; };
  const Pose tilt = [](Vec3 p) { return Vec3{p.x + 3*p.z, p.y + 5*p.z, 7*p.z}; };
  for (const Pose pose : {identity, tilt}) {
    Model posed = source;
    pose_spline_test_model(posed, pose);
    const auto original = encode(posed, {});
    const auto result = boolean_bodies_result(posed, kept, tool, BooleanOperation::Intersect);
    require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(posed, {}) == original,
            "Independent weight Boolean failed on a closed solid: " + result.message);
    const auto stored = encode(*result.model, {});
    const auto reopened = decode(stored.data(), stored.size(), &error);
    require(reopened && encode(reopened->model, {}) == stored,
            "Independent weight Boolean did not reopen: " + error);
    std::vector<Id> faces;
    for (const Face &face : reopened->model.faces) faces.push_back(face.id);
    const std::array queries{pose({11.25,.5,2.890625}), pose({18.75,.5,2.828125}), pose({15,.5,0})};
    require(classify_body_points(reopened->model, faces, queries, {}, &error) ==
                std::vector{State::Outside, State::Outside, State::Inside},
            "Independent weight intersection kept the wrong material: " + error);
  }
}

void check_weighted_diagonal_boolean()
{
  enum class Basis { Independent, Proportional, MultipleSpans, RoundedWall };
  const std::array weighted_axis{0., .25, 1.}, linear_axis{0., .5, 1.};
  const std::array weighted_spans{0., .125, .5, .6875, 1.}, linear_spans{0., .25, .5, .75, 1.};
  const auto make_roof = [&](Basis basis, bool second) {
    const bool multiple = basis == Basis::MultipleSpans;
    const bool weight_v = second && basis != Basis::Proportional;
    const std::vector<double> knots = multiple ? std::vector<double>{0,0,0,.5,.5,1,1,1} :
                                                 std::vector<double>{0,0,0,1,1,1};
    const std::span<const double> weighted = multiple ? std::span<const double>(weighted_spans) :
                                                        std::span<const double>(weighted_axis);
    const std::span<const double> linear = multiple ? std::span<const double>(linear_spans) :
                                                      std::span<const double>(linear_axis);
    const double amplitude = multiple ? 45. / 64 :
                             basis == Basis::RoundedWall ? 105. / 128 : 1155. / 2048;
    RationalBSplineSurface data{2,2,knots,knots,weighted.size(),weighted.size(),{},{}};
    // The heights are rational in u and v, with the same value at u=v.
    // With proportional weights, the second height instead adds (u-v)/8.
    for (size_t j = 0; j < data.v_count; ++j) {
      for (size_t i = 0; i < data.u_count; ++i) {
        const double weight = 1 + (weight_v ? j : i);
        const double x = weight_v ? linear[i] : weighted[i];
        const double y = weight_v ? weighted[j] : linear[j];
        const double tilt = second && basis == Basis::Proportional ? (x - y) / 8 : 0;
        data.weights.push_back(weight);
        data.poles.push_back({x, y, 2.5 + amplitude / weight + tilt});
      }
    }
    return data;
  };
  std::string error;
  Model source;
  const auto face_ids = [](const auto &regions) {
    std::vector<Id> ids;
    for (const auto &region : regions) {
      ids.push_back(region.face);
    }
    return ids;
  };
  std::array<std::vector<Id>, 2> operands;
  for (Basis basis : {Basis::Independent, Basis::Proportional, Basis::MultipleSpans}) {
    Model model;
    const auto first = append_test_spline_roof(model, {0,0,-1}, {.75,.875,0},
                                              make_roof(basis, false));
    const auto second = append_test_spline_roof(model, {.25,.375,-1.5}, {.875,1,0},
                                               make_roof(basis, true));
    for (bool swapped : {false, true}) {
      const std::array<Id,2> roofs{swapped ? second[1].face : first[1].face,
                                  swapped ? first[1].face : second[1].face};
      const std::array pairs{AnalyticFacePair{roofs, {SurfaceDomain{}, SurfaceDomain{}}}};
      const auto graph = build_analytic_graph_batch(model, pairs, {}, &error);
      require(graph && graph->cuts.size() == 1 && graph->vertices.size() == 2 &&
                  graph->cuts.front().uses.size() == 2,
              "Weighted diagonal did not produce one shared trimmed curve: " + error);
      const Edge &trim = *edge(graph->model, graph->cuts.front().edge);
      const Curve &cut = *curve(graph->model, trim.curve);
      const double height = 2.5 + (basis == Basis::MultipleSpans ? 15. / 64 : 1155. / 4096);
      require(trim.start == .375 && trim.end == .75 && cut.spline &&
                  cut.spline->weights.front() != cut.spline->weights.back() &&
                  evaluate(cut, .5) == Vec3{.5,.5,height},
              "Weighted diagonal lost its native rational curve or trim range");
      if (basis == Basis::MultipleSpans) {
        require(std::count(cut.spline->knots.begin(), cut.spline->knots.end(), .5) == cut.spline->degree,
                "The weighted seam did not retain the crossed knot in the spatial curve");
      }
      for (const auto &use : graph->cuts.front().uses) {
        require(use.use.parameter_curve && evaluate(*use.use.parameter_curve, .5) == Vec3{.5,.5,0},
                "Weighted diagonal changed an original chart map");
      }
    }
    if (basis == Basis::Independent) {
      source = std::move(model);
      operands = {face_ids(first), face_ids(second)};
    }
  }
  using State = PointClassification;
  using Pose = Vec3 (*)(Vec3);
  const Pose identity = [](Vec3 p) { return p; };
  const Pose tilt = [](Vec3 p) { return Vec3{p.x + 3*p.z, p.y + 5*p.z, 7*p.z}; };
  const Pose skew = [](Vec3 p) { return Vec3{2*p.x + p.z, p.y - p.z, p.z}; };
  const auto check_intersection = [&](const Model &posed,
                                      const std::array<std::vector<Id>, 2> &ids,
                                      double high,
                                      double low,
                                      Pose pose) {
    const auto original = encode(posed, {});
    const auto result = boolean_bodies_result(posed, ids[0], ids[1], BooleanOperation::Intersect);
    require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(posed, {}) == original,
            "Weighted diagonal Boolean failed on a closed solid: " + result.message);
    const auto stored = encode(*result.model, {});
    auto reopened = decode(stored.data(), stored.size(), &error);
    require(reopened && encode(reopened->model, {}) == stored,
            "Weighted diagonal Boolean did not reopen unchanged: " + error);
    std::vector<Id> faces;
    for (const Face &face : reopened->model.faces) faces.push_back(face.id);
    const std::array queries{pose({.375,.625,high}), pose({.625,.5,low}), pose({.5,.625,0})};
    require(classify_body_points(reopened->model, faces, queries, {}, &error) ==
                std::vector{State::Outside, State::Outside, State::Inside},
            "Weighted diagonal intersection kept the wrong material: " + error);
    return std::move(reopened->model);
  };
  for (const Pose pose : {identity, tilt}) {
    Model posed = source;
    pose_spline_test_model(posed, pose);
    check_intersection(posed, operands, 2.796875, 2.765625, pose);
  }

  // At y=.875 the second roof meets the first wall at height 2.5 + 105/352.
  // The intersected wall edge needs its exact spline contact before rounding.
  Model rounded;
  const auto first = append_test_spline_roof(rounded, {0,0,-1}, {.75,.875,0},
                                            make_roof(Basis::RoundedWall, false));
  const auto second = append_test_spline_roof(rounded, {.25,.375,-1.5}, {.875,1,0},
                                             make_roof(Basis::RoundedWall, true));
  const std::array rounded_operands{face_ids(first), face_ids(second)};
  for (const Pose pose : {identity, tilt, skew}) {
    Model posed = rounded;
    pose_spline_test_model(posed, pose);
    Model reopened = check_intersection(posed, rounded_operands, 2.90625, 2.890625, pose);
    if (pose != tilt) {
      continue;
    }
    const std::array<Vec3, 4> corners{{{.5,-.25,-2}, {1.25,-.25,-2},
                                       {1.25,1.25,-2}, {.5,1.25,-2}}};
    std::vector<Id> kept;
    for (const Face &f : reopened.faces) kept.push_back(f.id);
    const Id first_cutter = reopened.next_id;
    const auto cutter = append_weighted_recut_tool(reopened, corners);
    pose_spline_test_model(reopened, pose, first_cutter);
    const auto before = encode(reopened, {});
    const auto recut = boolean_bodies_result(reopened, kept, cutter, BooleanOperation::Intersect);
    require(recut.succeeded() && encode(reopened, {}) == before,
            "Reopened rounded wall rim recut failed: " + recut.message);
    const Vec3 point = pose({.5,.875,2.5 + 105. / 352});
    require(std::count_if(recut.model->vertices.begin(), recut.model->vertices.end(),
                          [&](const Vertex &v) { return length(v.position - point) <= 1e-10; }) == 1,
            "Across-rim recut did not retain exactly one authored junction");
    std::vector<Id> recut_faces;
    for (const Face &f : recut.model->faces) recut_faces.push_back(f.id);
    const std::array queries{pose({.4375,.625,0}), pose({.625,.625,0}), pose({.875,.875,0})};
    require(classify_body_points(*recut.model, recut_faces, queries, {}, &error) ==
                std::vector{State::Outside, State::Inside, State::Outside},
            "Across-rim recut kept the wrong material: " + error);
    const auto saved = encode(*recut.model, {});
    for (const double y : {.625, .6875}) {
      auto loaded = decode(saved.data(), saved.size(), &error);
      require(loaded && encode(loaded->model, {}) == saved,
              "Could not reopen the across-rim solid: " + error);
      Model &source = loaded->model;
      const std::array<Vec3, 4> offset_tool{{{-.25,y,-2}, {1.25,y,-2},
                                             {1.25,1.25,-2}, {-.25,1.25,-2}}};
      const Id offset_id = source.next_id;
      const auto offset_cutter = append_weighted_recut_tool(source, offset_tool);
      pose_spline_test_model(source, pose, offset_id);
      const auto input = encode(source, {});
      const auto third = boolean_bodies_result(source, recut_faces, offset_cutter,
                                               BooleanOperation::Intersect);
      require(third.succeeded() && encode(source, {}) == input,
              "Offset cut of a reopened rim failed: " + third.message);

      const auto stored = encode(*third.model, {});
      const auto result = decode(stored.data(), stored.size(), &error);
      require(result && encode(result->model, {}) == stored,
              "Could not reopen the offset recut: " + error);
      std::vector<Id> faces;
      for (const Face &face : result->model.faces) {
        faces.push_back(face.id);
      }
      const std::array samples{pose({.625,y-.0625,0}), pose({.625,y+.0625,0}), pose({.875,.875,0})};
      require(classify_body_points(result->model, faces, samples, {}, &error) ==
                  std::vector{State::Outside, State::Inside, State::Outside},
              "Offset recut kept the wrong material: " + error);
      check_closed_display(result->model);

      // The new wall lands on the saved roof junction at x=y. Its chart
      // corner and the rounded spatial trim must still give one vertex.
      Model corner_input = result->model;
      const std::array<Vec3, 4> corner_tool{{{y,-.25,-2}, {1.25,-.25,-2},
                                             {1.25,1.25,-2}, {y,1.25,-2}}};
      const Id corner_id = corner_input.next_id;
      const auto corner_cutter = append_weighted_recut_tool(corner_input, corner_tool);
      pose_spline_test_model(corner_input, pose, corner_id);
      const auto corner_before = encode(corner_input, {});
      const auto fourth = boolean_bodies_result(
          corner_input, faces, corner_cutter, BooleanOperation::Intersect);
      require(fourth.succeeded() && encode(corner_input, {}) == corner_before,
              "Cut at an existing saved corner failed: " + fourth.message);
      const auto corner_bytes = encode(*fourth.model, {});
      const auto corner_result = decode(corner_bytes.data(), corner_bytes.size(), &error);
      require(corner_result && encode(corner_result->model, {}) == corner_bytes,
              "Could not reopen the saved corner recut: " + error);
      const Vec3 corner = pose({y,y,2.5 + (105. / 128) / (1 + 2*y)});
      require(std::count_if(corner_result->model.vertices.begin(), corner_result->model.vertices.end(),
                            [&](const Vertex &v) { return length(v.position - corner) <= 1e-10; }) == 1,
              "Saved corner recut did not keep a single junction");
      std::vector<Id> corner_faces;
      for (const Face &face : corner_result->model.faces) {
        corner_faces.push_back(face.id);
      }
      const std::array corner_samples{
          pose({y-.03125,y+.0625,0}), pose({y+.03125,y+.0625,0}), pose({.875,.875,0})};
      require(classify_body_points(corner_result->model, corner_faces, corner_samples, {}, &error) ==
                  std::vector{State::Outside, State::Inside, State::Outside},
              "Saved corner recut kept the wrong material: " + error);
      check_closed_display(corner_result->model);
    }
  }

  Model wider_trim;
  const auto wider_first = append_test_spline_roof(
      wider_trim, {0,0,-1}, {.75,.875,0}, make_roof(Basis::RoundedWall, false));
  const auto wider_second = append_test_spline_roof(
      wider_trim, {.25,.0625,-1.5}, {.875,1,0}, make_roof(Basis::RoundedWall, true));
  check_intersection(wider_trim, {face_ids(wider_first), face_ids(wider_second)},
                     2.90625, 2.890625, identity);
}

void check_common_chart_spline_boolean()
{
  enum class CutPair { None, Parallel, Angled, Meeting };
  const auto lines = [](CutPair pair) -> std::array<std::pair<double, double>, 2> {
    if (pair == CutPair::Parallel) {
      return {{{.5, .6875}, {.5, .8125}}};
    }
    if (pair == CutPair::Angled) {
      // The lines meet at u=.875, past the first face's trim at u=.75.
      return {{{.25, .625}, {.5, .84375}}};
    }
    return {{{-1, 0}, {1, 1}}};
  };
  const auto append = [&](Model &model, Vec3 low, Vec3 high, double slope,
                         std::initializer_list<double> u_interior = {},
                         std::initializer_list<double> v_interior = {},
                         int diagonal_degree = 0,
                         CutPair pair = CutPair::None,
                         bool quadratic_u = false) {
    // Express each analytic patch in the requested basis, including the
    // quadratic blossom and fully repeated knots at piecewise-linear creases.
    const auto knots = [](std::initializer_list<double> interior, int order) {
      std::vector<double> result(order, 0);
      result.insert(result.end(), interior);
      result.insert(result.end(), order, 1);
      return result;
    };
    const int p = diagonal_degree == 2 && !quadratic_u ? 1 : 2;
    const int q = diagonal_degree == 2 || diagonal_degree == 3 ? 1 : 2;
    RationalBSplineSurface data{p, q, knots(u_interior, p + 1), knots(v_interior, q + 1),
                                p + 1 + u_interior.size(), q + 1 + v_interior.size(), {}, {}};
    for (size_t v = 0; v < data.v_count; ++v) {
      const double va = data.v_knots[v + 1], vb = data.v_knots[v + data.v_degree];
      const double y = (va + vb) * .5;
      for (size_t u = 0; u < data.u_count; ++u) {
        const double ua = data.u_knots[u + 1], ub = data.u_knots[u + data.u_degree];
        const double x = (ua + ub) * .5;
        const double bend = (x - ua*ub) * (y - va*vb);
        double height = 1 + .25*x*y + bend + slope*(x - .5);
        if (diagonal_degree == 2) {
          // The common shape has real slope changes at u=.5 and v=.5625.
          // A redundant knot on the other support still describes this shape.
          height = 1 + .25*x*y + .125*std::max(0., x - .5)*(1 + y) +
                   .125*std::max(0., y - .5625)*(1 + x) + slope*(.5*x + y - .75);
        }
        else if (diagonal_degree == 3) {
          height = 1 + .375*(x + x - ua*ub)*y + slope*(.5*x + y - .75);
        }
        else if (diagonal_degree == 4) {
          double field = .5*x + y - .75;
          if (pair != CutPair::None) {
            const auto [a, b] = lines(pair);
            const auto [da, ia] = a;
            const auto [db, ib] = b;
            field = da*db*ua*ub + va*vb + (da+db)*x*y -
                    (da*ib + db*ia)*x - (ia+ib)*y + ia*ib;
          }
          height = 1 + .75*(x*y + bend) + slope*field;
        }
        data.poles.push_back({x, y, height});
        data.weights.push_back(1);
      }
    }
    return append_test_spline_roof(model, low, high, data);
  };

  const auto check_pose = [](const Model &model, const auto &first, const auto &second,
                             const auto &pose, int diagonal_degree = 0,
                             Vec3 (*second_map)(Vec3) = nullptr) {
    const auto original = encode(model, {});
    std::string error;
    const std::array pairs{AnalyticFacePair{{first[1].face, second[1].face},
                                           {*first[1].domain, *second[1].domain}}};
    const auto cut = build_analytic_graph_batch(model, pairs, {}, &error);
    require(cut && cut->cuts.size() == 1 && cut->cuts[0].uses.size() == 2,
            "Crossing spline faces did not produce one shared cut: " + error);
    const Edge &e = *edge(cut->model, cut->cuts[0].edge);
    const Curve &c = *curve(cut->model, e.curve);
    const double midpoint_height = diagonal_degree == 4 ? 1.234375 :
                                   diagonal_degree == 3 ? 1.140625 :
                                   diagonal_degree == 2 ? 1.0625 : 1.125;
    require(c.kind == CurveKind::BSpline && e.start == .25 && e.end == .75 &&
                evaluate(c, .5) == pose({.5, .5, midpoint_height}) &&
                evaluate(c, .5) != (evaluate(c, e.start) + evaluate(c, e.end)) * .5,
            "Shared spline section lost its original curvature or trim");
    if (diagonal_degree) {
      require(c.spline->degree == diagonal_degree &&
                  std::all_of(cut->cuts[0].uses.begin(), cut->cuts[0].uses.end(),
                              [&](const auto &use) {
        auto expected = [&](Vec3 uv) {
          return second_map && use.face == second[1].face ? second_map(uv) : uv;
        };
        return use.use.parameter_curve &&
               evaluate(*use.use.parameter_curve, .25) == expected({.25, .625, 0}) &&
               evaluate(*use.use.parameter_curve, .75) == expected({.75, .375, 0});
      }), "Diagonal section lost its shared oblique UV map");
    }
    if (diagonal_degree == 2) {
      require(c.spline->knots == std::vector{0., 0., 0., .375, .375, .5, .5, 1., 1., 1.},
              "Diagonal section did not retain both crossed knots inside one edge");
      const auto before = evaluate_spline(*c.spline, .46875), after = evaluate_spline(*c.spline, .5);
      require(before && after && after->derivative.z > before->derivative.z,
              "Diagonal spline lost a genuine slope change across the patch boundary");
    }
    if (diagonal_degree == 4) {
      const auto &poles = c.spline->poles;
      require(poles.size() == 5 &&
                  poles[0].z - 4*poles[1].z + 6*poles[2].z - 4*poles[3].z + poles[4].z != 0,
              "Biquadratic roof section lost its fourth degree term");
    }

    std::vector<Id> a, b;
    for (const auto &face : first) a.push_back(face.face);
    for (const auto &face : second) b.push_back(face.face);
    using State = PointClassification;
    const std::array query_pairs{
        std::array{Vec3{.375, .5, 1.09375}, Vec3{.625, .5, 1.15625}},
        std::array{Vec3{.5, .375, 1.03125}, Vec3{.5, .625, 1.10546875}},
        std::array{Vec3{.5, .375, 1.08984375}, Vec3{.5, .625, 1.19140625}},
        std::array{Vec3{.5, .375, 1.1689453125}, Vec3{.5, .625, 1.2939453125}}};
    const auto &pair = query_pairs[diagonal_degree ? diagonal_degree - 1 : 0];
    const std::array queries{pose(pair[0]), pose(pair[1]), pose({.5, .5, 0})};
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array expected{std::vector{State::Inside, State::Inside, State::Inside},
                              std::vector{State::Outside, State::Outside, State::Inside},
                              std::vector{State::Inside, State::Outside, State::Outside}};
    for (size_t i = 0; i < operations.size(); ++i) {
      const auto result = boolean_bodies_result(model, a, b, operations[i]);
      require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
              "Closed Boolean between crossing spline faces failed: " + result.message);
      const auto bytes = encode(*result.model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(bool(reopened), "Crossing spline Boolean could not reopen: " + error);
      if (diagonal_degree == 4) {
        require(std::any_of(reopened->model.edges.begin(), reopened->model.edges.end(),
                            [&](const Edge &edge) {
          const Curve &section = *curve(reopened->model, edge.curve);
          return section.spline && section.spline->degree == 4 &&
                 evaluate(section, .5) == pose({.5, .5, midpoint_height});
        }), "Fourth degree section was lost when reopening the Boolean result");
      }
      std::vector<Id> ids;
      for (const Face &face : reopened->model.faces) {
        ids.push_back(face.id);
      }
      require(classify_body_points(reopened->model, ids, queries, {}, &error) == expected[i],
              "Crossing spline Boolean kept the wrong side after reopening: " + error);
    }
    require(encode(model, {}) == original, "Crossing spline Boolean changed its original operands");
  };
  const auto identity = [](Vec3 p) { return p; };
  Model model;
  const auto first = append(model, {0,0,-1}, {.75,.75,0}, 0);
  const auto second = append(model, {.25,.25,-1.5}, {1,1,0}, .25);
  check_pose(model, first, second, identity);
  // The pair projects along (3,5,7), so dropping any single world axis
  // changes its chart. None of the three components divides the other two.
  const auto tilt = [](Vec3 p) { return Vec3{p.x + 3 * p.z, p.y + 5 * p.z, 7 * p.z}; };
  pose_spline_test_model(model, tilt);
  check_pose(model, first, second, tilt);

  Model diagonal;
  const auto diagonal_a = append(diagonal, {0,0,-1}, {.75,.75,0}, 0, {}, {}, 3);
  const auto diagonal_b = append(diagonal, {.25,.25,-1.5}, {1,1,0}, .25, {}, {}, 3);
  check_pose(diagonal, diagonal_a, diagonal_b, identity, 3);
  pose_spline_test_model(diagonal, tilt);
  check_pose(diagonal, diagonal_a, diagonal_b, tilt, 3);

  Model biquadratic;
  const auto quartic_a = append(biquadratic, {0,0,-1}, {.75,.75,0}, 0, {}, {}, 4);
  const auto quartic_b = append(biquadratic, {.25,.25,-1.5}, {1,1,0}, .25, {}, {}, 4);
  check_pose(biquadratic, quartic_a, quartic_b, identity, 4);
  pose_spline_test_model(biquadratic, tilt);
  check_pose(biquadratic, quartic_a, quartic_b, tilt, 4);

  Model parallel;
  const auto parallel_a = append(parallel, {0,0,-1}, {.75,.75,0}, 0, {}, {}, 4, CutPair::Parallel);
  const auto parallel_b = append(parallel, {.25,.25,-1.5}, {1,1,0}, .25, {}, {}, 4, CutPair::Parallel);
  const auto check_cut_pair = [&](const Model &model, const auto &first, const auto &second,
                                  const auto &pose, CutPair pair) {
    const auto original = encode(model, {});
    std::string error;
    const std::array pairs{
        AnalyticFacePair{{first[1].face, second[1].face}, {*first[1].domain, *second[1].domain}}};
    const auto graph = build_analytic_graph_batch(model, pairs, {}, &error);
    require(graph && graph->cuts.size() == 2,
            "The pair did not produce two independent spline cuts: " + error);
    const auto roof_height = [](double y) {
      return 1 + .75*(.5*y + .25*y*(1-y));
    };
    std::vector<std::pair<double, double>> maps;
    for (const auto &cut : graph->cuts) {
      const Edge &e = *edge(graph->model, cut.edge);
      const Curve &c = *curve(graph->model, e.curve);
      require(c.spline && c.spline->degree == 4 && e.start == .25 && e.end == .75 &&
                  cut.uses.size() == 2 && cut.uses[0].use.parameter_curve &&
                  cut.uses[1].use.parameter_curve,
              "A diagonal crossing lost its native curve or shared face maps");
      const Curve &map = *cut.uses[0].use.parameter_curve;
      const Vec3 uv = evaluate(map, .5);
      require(uv.x == .5 && uv == evaluate(*cut.uses[1].use.parameter_curve, .5) &&
                  evaluate(c, .5) == pose({.5, uv.y, roof_height(uv.y)}),
              "A diagonal crossing has different coordinates on the two faces");
      maps.emplace_back(-map.u.y, map.origin.y);
    }
    std::sort(maps.begin(), maps.end());
    const auto expected_maps = lines(pair);
    require(std::equal(maps.begin(), maps.end(), expected_maps.begin()),
            "The two diagonal crossings were merged or shifted");

    std::vector<Id> a, b;
    for (const auto &region : first) a.push_back(region.face);
    for (const auto &region : second) b.push_back(region.face);
    const auto [lower, upper] = expected_maps;
    const double low = lower.second - .5*lower.first, high = upper.second - .5*upper.first;
    const auto between = [&](double y) {
      return pose({.5, y, roof_height(y) + .125*(y - low)*(y - high)});
    };
    const std::array queries{between(low - .0625), between((low + high)*.5),
                             between(high + .0625), pose({.5,.5,0})};
    using State = PointClassification;
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array expected{
        std::vector{State::Inside, State::Inside, State::Inside, State::Inside},
        std::vector{State::Outside, State::Outside, State::Outside, State::Inside},
        std::vector{State::Outside, State::Inside, State::Outside, State::Outside}};
    for (size_t i = 0; i < operations.size(); ++i) {
      const auto result = boolean_bodies_result(model, a, b, operations[i]);
      require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
              "Closed Boolean with two diagonal spline cuts failed: " + result.message);
      const auto bytes = encode(*result.model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(bool(reopened), "Two diagonal cuts did not survive reopening: " + error);
      std::vector<Id> ids;
      for (const Face &f : reopened->model.faces) ids.push_back(f.id);
      require(classify_body_points(reopened->model, ids, queries, {}, &error) == expected[i],
              "A Boolean with two diagonals kept the wrong strip: " + error);
    }
    require(encode(model, {}) == original, "Boolean with two diagonals changed its operands");
  };
  check_cut_pair(parallel, parallel_a, parallel_b, identity, CutPair::Parallel);
  const Surface &parallel_roof = *surface(parallel, face(parallel, parallel_a[1].face)->surface);
  Surface tangent_roof = *surface(parallel, face(parallel, parallel_b[1].face)->surface);
  auto tangent_net = std::make_shared<RationalBSplineSurface>(*tangent_roof.spline);
  // Shift the second roof by 1/1024 so both zeros meet at the same line.
  for (Vec3 &pole : tangent_net->poles) {
    pole.z += 1. / 1024;
  }
  tangent_roof.spline = std::move(tangent_net);
  const auto tangent = detail::build_common_chart_spline_sections(
      parallel_roof, tangent_roof, {}, 1e-8, 65536);
  require(tangent.discovery.status == SplinePlaneStatus::Unresolved && tangent.curves.empty(),
          "Parallel spline discovery treated tangency as two crossings");

  pose_spline_test_model(parallel, tilt);
  check_cut_pair(parallel, parallel_a, parallel_b, tilt, CutPair::Parallel);

  Model angled;
  const auto angled_a = append(angled, {0,0,-1}, {.75,.75,0}, 0, {}, {}, 4, CutPair::Angled);
  const auto angled_b = append(angled, {.25,.25,-1.5}, {1,1,0}, .25, {}, {}, 4, CutPair::Angled);
  check_cut_pair(angled, angled_a, angled_b, identity, CutPair::Angled);
  pose_spline_test_model(angled, tilt);
  check_cut_pair(angled, angled_a, angled_b, tilt, CutPair::Angled);

  Model meeting;
  const auto meeting_a = append(meeting, {.25,0,-1}, {.75,1,0}, 0, {}, {}, 4, CutPair::Meeting);
  const auto meeting_b = append(meeting, {0,.25,-1.5}, {1,.75,0}, .25, {}, {}, 4, CutPair::Meeting);
  const auto check_meeting = [&](const auto &pose) {
    const auto original = encode(meeting, {});
    std::string error;
    auto graph = build_analytic_operand_graph(meeting, meeting_a, meeting_b, {}, &error);
    require(bool(graph), "Missing operand graph at an interior junction: " + error);
    const std::array roofs{meeting_a[1].face, meeting_b[1].face};
    std::vector<IntersectionCut *> branches;
    std::map<Id, IntersectionFaceRegionRequest> incident;
    for (auto &cut : graph->cuts) {
      bool between_roofs = cut.uses.size() == 2;
      for (const auto &arc : cut.uses) {
        const bool roof = arc.face == roofs[0] || arc.face == roofs[1];
        between_roofs &= roof;
        incident.try_emplace(arc.face, IntersectionFaceRegionRequest{
                                           arc.face, roof ? meeting_a[1].domain : std::nullopt, {}});
      }
      if (between_roofs) branches.push_back(&cut);
    }
    require(branches.size() == 2, "Interior junction needs two roof cuts");

    // Use t' = 1 + 2*t for one curve. The junction must share a vertex
    // even though its two original curve parameters are 2 and .5.
    IntersectionCut &first = *branches.front();
    Edge &e = *std::find_if(graph->model.edges.begin(), graph->model.edges.end(),
                           [&](const Edge &entry) { return entry.id == first.edge; });
    Curve &c = *std::find_if(graph->model.curves.begin(), graph->model.curves.end(),
                            [&](const Curve &entry) { return entry.id == e.curve; });
    auto data = std::make_shared<RationalBSplineCurve>(*c.spline);
    for (double &knot : data->knots) knot = 1 + 2*knot;
    c.spline = std::move(data);
    e.start = 1 + 2*e.start;
    e.end = 1 + 2*e.end;
    for (auto &arc : first.uses) {
      Curve uv = *arc.use.parameter_curve;
      uv.u = uv.u * .5;
      uv.origin = uv.origin - uv.u;
      arc.use.parameter_curve = std::make_shared<const Curve>(std::move(uv));
    }
    std::vector<IntersectionFaceRegionRequest> requests;
    for (const auto &[id, request] : incident) requests.push_back(request);
    const auto rebuilt = resolve_analytic_cut_faces(*graph, requests, {}, &error);
    require(bool(rebuilt), "Interior spline junction did not produce valid regions: " + error);
    const Vec3 point = pose({.5, .5, 1.234375});
    std::vector<Id> junctions;
    for (const auto &entry : rebuilt->junction_changes.vertices) {
      if (vertex(rebuilt->regions.model, entry.vertex)->position == point) {
        junctions.push_back(entry.vertex);
      }
    }
    require(junctions.size() == 1, "Both roof charts must report one exact junction");
    const Id junction = junctions.front();
    size_t pieces = 0;
    for (const auto &fragment : rebuilt->fragments) {
      if (fragment.source != branches[0]->intersection &&
          fragment.source != branches[1]->intersection)
      {
        continue;
      }
      const auto &cut = rebuilt->cuts.at(fragment.intersection - 1);
      const Edge &piece = *edge(rebuilt->regions.model, cut.edge);
      require(cut.uses.size() == 2 &&
                  ((piece.vertices[0] == junction) != (piece.vertices[1] == junction)),
              "Spline cut fragment does not share the common junction vertex");
      ++pieces;
    }
    require(pieces == 4, "The two roof curves did not each split in two");

    std::vector<Id> a, b;
    for (const auto &region : meeting_a) a.push_back(region.face);
    for (const auto &region : meeting_b) b.push_back(region.face);
    const auto midpoint_height = [&](double u, double v) {
      const double a = 1 + .75*(u*v + u*(1-u)*v*(1-v));
      return pose({u, v, a + .125*(v-u)*(u+v-1)});
    };
    const std::array queries{midpoint_height(.375, .5), midpoint_height(.625, .5),
                             midpoint_height(.5, .375), midpoint_height(.5, .625),
                             pose({.5, .5, 0})};
    using State = PointClassification;
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array expected{
        std::vector{State::Inside, State::Inside, State::Inside, State::Inside, State::Inside},
        std::vector{State::Outside, State::Outside, State::Outside, State::Outside, State::Inside},
        std::vector{State::Inside, State::Inside, State::Outside, State::Outside, State::Outside}};
    for (size_t i = 0; i < operations.size(); ++i) {
      const auto result = boolean_bodies_result(meeting, a, b, operations[i]);
      require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
              "Closed Boolean could not assemble an interior spline junction: " + result.message);
      const auto bytes = encode(*result.model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(bool(reopened), "Spline junction could not reopen: " + error);
      std::vector<Id> ids;
      for (const Face &f : reopened->model.faces) ids.push_back(f.id);
      require(classify_body_points(reopened->model, ids, queries, {}, &error) == expected[i],
              "Spline junction Boolean kept the wrong sectors: " + error);
      if (operations[i] == BooleanOperation::Subtract) {
        const auto closed = assemble_native_faces(reopened->model, ids, true, &error);
        require(closed && closed->shells.size() == 4,
                "Subtract did not preserve four separately closed shells: " + error);
        const auto &model = closed->model;
        std::vector<Id> contact_vertices;
        for (const Vertex &v : model.vertices) {
          if (v.position == point) contact_vertices.push_back(v.id);
        }
        require(contact_vertices.size() == 2,
                "Separate subtraction shells lost or welded their exact point contact");
        std::map<Id, size_t> shell_by_face;
        for (size_t shell = 0; shell < closed->shells.size(); ++shell) {
          for (Id face : closed->shells[shell]) shell_by_face.emplace(face, shell);
        }
        for (const Face &f : model.faces) {
          require(!f.group || shell_by_face.at(f.group) == shell_by_face.at(f.id),
                  "A logical face group joins two separate subtraction shells");
        }

        Selection moving;
        moving.mode = 4;
        for (const auto &shell : closed->shells) {
          Selection candidate;
          candidate.mode = 4;
          candidate.faces = shell;
          candidate = normalize_selection(model, std::move(candidate));
          if (std::find(candidate.vertices.begin(), candidate.vertices.end(),
                        contact_vertices.front()) != candidate.vertices.end())
          {
            moving = std::move(candidate);
            break;
          }
        }
        require(!moving.faces.empty(), "Could not select a whole shell at the spline junction");
        Affine translation;
        translation.translation = {0, 0, .25};
        Affine reflected;
        reflected.columns = {{{0, 2, 0}, {1, 0, 0}, {0, 0, 1}}};
        reflected.translation = {.375, .25, .125};
        for (const Affine &motion : {translation, reflected}) {
          const auto moved = transform_selected(model, moving, motion, &error);
          require(bool(moved), "Could not move a separate spline shell: " + error);
          require(moved->model.surfaces.size() > model.surfaces.size(),
                  "Moving the shell did not separate its shared support");
          for (const Vertex &v : model.vertices) {
            const bool selected = std::ranges::find(moving.vertices, v.id) != moving.vertices.end();
            const Vec3 expected = !selected ? v.position : motion.columns[0] * v.position.x +
                                                               motion.columns[1] * v.position.y +
                                                               motion.columns[2] * v.position.z +
                                                               motion.translation;
            require(vertex(moved->model, v.id)->position == expected,
                    "Moving one spline shell moved the wrong vertex");
          }
          for (const Face &f : model.faces) {
            const Face &after = *face(moved->model, f.id);
            const bool selected = std::ranges::find(moving.faces, f.id) != moving.faces.end();
            require(after.outer.front().parameter_curve == f.outer.front().parameter_curve,
                    "A component transform changed a spline trim chart");
            const bool mirrored = selected && motion.columns == reflected.columns;
            require(after.orientation == (mirrored ? -f.orientation : f.orientation),
                    "A mirrored component changed the wrong face orientation");
            if (!selected) {
              require(after.surface == f.surface &&
                          surface(moved->model, f.surface)->spline ==
                              surface(model, f.surface)->spline,
                      "Moving one spline shell changed another shell's support");
            }
          }
          const auto closed = assemble_native_faces(moved->model, ids, true, &error);
          require(closed && closed->shells.size() == 4,
                  "Moving a spline shell did not preserve the closed topology: " + error);
        }
        Selection partial;
        partial.vertices = {contact_vertices.front()};
        require(!transform_selected(model, partial, translation, &error) &&
                    error.find("complete connected pieces") != std::string::npos,
                "A partial spline vertex move was accepted without a deformation rule");
        require(!transform_selected(model, partial, reflected, &error),
                "A partial spline vertex rotation was accepted without a deformation rule");
      }
    }
    require(encode(meeting, {}) == original, "Spline junction Boolean changed its operands");
  };
  check_meeting(identity);
  pose_spline_test_model(meeting, tilt);
  check_meeting(tilt);

  Model refined_parallel;
  const auto refined_parallel_a =
      append(refined_parallel, {0,0,-1}, {.75,.75,0}, 0, {.5}, {.5625}, 4, CutPair::Parallel);
  const auto refined_parallel_b =
      append(refined_parallel, {.25,.25,-1.5}, {1,1,0}, .25, {.5}, {.625}, 4, CutPair::Parallel);
  const auto refined_sections = detail::build_common_chart_spline_sections(
      *surface(refined_parallel, face(refined_parallel, refined_parallel_a[1].face)->surface),
      *surface(refined_parallel, face(refined_parallel, refined_parallel_b[1].face)->surface),
      {}, 1e-8, 65536);
  require(refined_sections.discovery.status == SplinePlaneStatus::Complete &&
              refined_sections.curves.size() == 2 &&
              std::all_of(refined_sections.curves.begin(), refined_sections.curves.end(),
                          [](const auto &section) {
                return section.spatial.spline->poles.size() > 5;
              }),
          "Parallel crossings failed across differing internal knots: " +
              refined_sections.discovery.message);

  Model patched;
  const auto patched_a = append(patched, {0,0,-1}, {.75,.75,0}, 0, {.5}, {.5625}, 2);
  const auto patched_b = append(patched, {.25,.25,-1.5}, {1,1,0}, .25, {.5,.625}, {.5625}, 2);
  check_pose(patched, patched_a, patched_b, identity, 2);
  const Surface &patched_roof = *surface(patched, face(patched, patched_a[1].face)->surface);
  Surface inexact_crossing = patched_roof;
  auto shifted = std::make_shared<RationalBSplineSurface>(*patched_roof.spline);
  for (Vec3 &pole : shifted->poles) {
    pole.z += .25*(.375*pole.x + pole.y - .8125);
  }
  inexact_crossing.spline = std::move(shifted);
  // The true diagonal reaches v=.5625 at t=2/3. Rounding that knot
  // would mix two different surface patches in a single curve span.
  const auto rounded_knot = detail::build_common_chart_spline_sections(
      patched_roof, inexact_crossing, {}, 1e-8, 65536);
  require(rounded_knot.discovery.status == SplinePlaneStatus::Unresolved &&
              rounded_knot.curves.empty() &&
              rounded_knot.discovery.message.find("exact parameter at each crossed knot") !=
                  std::string::npos,
          "Diagonal section rounded a knot parameter: " + rounded_knot.discovery.message);
  pose_spline_test_model(patched, tilt);
  check_pose(patched, patched_a, patched_b, tilt, 2);

  Model mixed_degree;
  const auto mixed_a = append(mixed_degree, {0,0,-1}, {.75,.75,0}, 0, {.5}, {.5625}, 2);
  const auto mixed_b = append(mixed_degree, {.25,.25,-1.5}, {1,1,0}, .25, {.5,.5,.625},
                              {.5625}, 2, CutPair::None, true);
  check_pose(mixed_degree, mixed_a, mixed_b, identity, 2);
  pose_spline_test_model(mixed_degree, tilt);
  check_pose(mixed_degree, mixed_a, mixed_b, tilt, 2);

  const Surface &mixed_roof_a = *surface(mixed_degree, face(mixed_degree, mixed_a[1].face)->surface);
  const Surface &mixed_roof_b = *surface(mixed_degree, face(mixed_degree, mixed_b[1].face)->surface);
  const auto reversed = detail::build_common_chart_spline_sections(
      mixed_roof_b, mixed_roof_a, {}, 1e-8, 65536);
  require(reversed.discovery.status == SplinePlaneStatus::Complete && reversed.curves.size() == 1,
          "Degree alignment depended on operand order: " + reversed.discovery.message);

  SplinePlaneOptions low_elevation_budget;
  low_elevation_budget.max_coefficient_updates = 16;
  const auto budget = detail::build_common_chart_spline_sections(
      mixed_roof_a, mixed_roof_b, low_elevation_budget, 1e-8, 65536);
  require(budget.discovery.status == SplinePlaneStatus::Limit && budget.curves.empty() &&
              budget.discovery.message.find("degree alignment work") != std::string::npos,
          "Degree alignment published cuts after exhausting coefficient work");

  Surface inexact_elevation = mixed_roof_a;
  auto inexact_poles = std::make_shared<RationalBSplineSurface>(*mixed_roof_a.spline);
  inexact_poles->poles.front().x = std::nextafter(inexact_poles->poles.front().x, INFINITY);
  inexact_elevation.spline = std::move(inexact_poles);
  const auto rejected = detail::build_common_chart_spline_sections(
      inexact_elevation, mixed_roof_b, {}, 1e-8, 65536);
  require(rejected.discovery.status == SplinePlaneStatus::Unresolved && rejected.curves.empty() &&
              rejected.discovery.message.find("exactly representable degree elevation") !=
                  std::string::npos,
          "An inexact degree elevation was accepted: " + rejected.discovery.message);

  auto recharted = mixed_degree;
  auto recharted_b = mixed_b;
  rechart_test_spline_face(recharted, recharted_b[1]);
  require(validate_source(recharted), "Could not store the recharted spline operand");
  check_pose(recharted, mixed_a, recharted_b, tilt, 2, remap_test_spline_uv);
  auto recharted_isoline = model;
  auto isoline_second = second;
  rechart_test_spline_face(recharted_isoline, isoline_second[1]);
  check_pose(recharted_isoline, first, isoline_second, tilt);

  const Surface &recharted_roof = *surface(
      recharted, face(recharted, recharted_b[1].face)->surface);
  const auto inverse_chart = detail::build_common_chart_spline_sections(
      recharted_roof, mixed_roof_a, {}, 1e-8, 65536);
  require(inverse_chart.discovery.status == SplinePlaneStatus::Complete &&
              inverse_chart.curves.size() == 1,
          "Spline chart alignment depended on operand order: " + inverse_chart.discovery.message);
  const auto &inverse_cut = inverse_chart.curves[0];
  for (double t : {.25, .5, .75}) {
    const Vec3 uv = evaluate(inverse_cut.parameter_curves[1], t);
    require(evaluate(inverse_cut.parameter_curves[0], t) == remap_test_spline_uv(uv),
            "Reversed operands lost the map between the two original charts");
  }
  const auto chart_budget = detail::build_common_chart_spline_sections(
      mixed_roof_a, recharted_roof, low_elevation_budget, 1e-8, 65536);
  require(chart_budget.discovery.status == SplinePlaneStatus::Limit && chart_budget.curves.empty() &&
              chart_budget.discovery.message.find("chart alignment work") != std::string::npos,
          "Spline chart alignment published cuts after exhausting work");

  const auto smooth_surface = [](int u_degree, int v_degree, double slope, double weight) {
    const auto knots = [](int degree) {
      std::vector<double> values(degree + 1, 0);
      values.insert(values.end(), degree + 1, 1);
      return values;
    };
    RationalBSplineSurface data{u_degree, v_degree, knots(u_degree), knots(v_degree),
                                size_t(u_degree + 1), size_t(v_degree + 1), {}, {}};
    for (int v = 0; v <= v_degree; ++v) {
      for (int u = 0; u <= u_degree; ++u) {
        const double x = double(u) / u_degree, y = double(v) / v_degree;
        const double bend = (.75*u*(u_degree-u))/(u_degree*(u_degree-1)) +
                            (.75*v*(v_degree-v))/(v_degree*(v_degree-1));
        data.poles.push_back({x, y, 1 + bend + slope*(x - .5)});
        data.weights.push_back(weight);
      }
    }
    return *bspline_surface(std::move(data));
  };
  // Elevate a different axis on each operand. The uniform weights cancel
  // independently and the common basis retains the original curved section.
  const auto smooth_a = smooth_surface(2, 4, 0, 2);
  const auto smooth_b = smooth_surface(4, 2, .25, .5);
  const auto two_axes = detail::build_common_chart_spline_sections(
      smooth_a, smooth_b, {}, 1e-8, 65536);
  require(two_axes.discovery.status == SplinePlaneStatus::Complete && two_axes.curves.size() == 1 &&
              evaluate(two_axes.curves[0].spatial, .5) == Vec3{.5, .5, 1.375},
          "Degree alignment across both axes lost the curved section: " + two_axes.discovery.message);

  RationalBSplineSurface bilinear_a{1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2, {}, {}};
  auto bilinear_b = bilinear_a;
  for (double y : {0., 1.}) {
    for (double x : {0., 1.}) {
      const double height = 1 + .25*x*y;
      bilinear_a.poles.push_back({x, y, height});
      bilinear_b.poles.push_back({x, y, height + .125*(.5*x + y - .75)});
      bilinear_a.weights.push_back(1);
      bilinear_b.weights.push_back(1);
    }
  }
  const auto quadratic = detail::build_common_chart_spline_sections(
      *bspline_surface(bilinear_a), *bspline_surface(bilinear_b), {}, 1e-8, 65536);
  require(quadratic.discovery.state == SplinePlaneSectionState::Diagonal &&
              quadratic.curves.size() == 1 && quadratic.curves[0].spatial.spline->degree == 2 &&
              evaluate(quadratic.curves[0].spatial, .5) == Vec3{.5, .5, 1.0625},
          "Bilinear surfaces did not produce an exact quadratic diagonal");
  bilinear_b.poles.back().z += .015625;
  const auto nonlinear = detail::build_common_chart_spline_sections(
      *bspline_surface(bilinear_a), *bspline_surface(bilinear_b), {}, 1e-8, 65536);
  require(nonlinear.discovery.status == SplinePlaneStatus::Unresolved && nonlinear.curves.empty(),
          "A nonlinear height difference was treated as a straight UV cut");

  Model refined;
  const auto refined_a = append(refined, {0,0,-1}, {.75,.75,0}, 0, {.5}, {.625});
  const auto refined_b = append(refined, {.25,.25,-1.5}, {1,1,0}, .25, {.375,.5,.5});
  check_pose(refined, refined_a, refined_b, identity);
  pose_spline_test_model(refined, tilt);
  check_pose(refined, refined_a, refined_b, tilt);

  const Surface &refined_roof_a = *surface(refined, face(refined, refined_a[1].face)->surface);
  const Surface &refined_roof_b = *surface(refined, face(refined, refined_b[1].face)->surface);
  SplinePlaneOptions limited;
  limited.max_coefficient_updates = 16;
  const auto stopped = detail::build_common_chart_spline_sections(
      refined_roof_a, refined_roof_b, limited, 1e-8, 65536);
  require(stopped.discovery.status == SplinePlaneStatus::Limit && stopped.curves.empty(),
          "Spline knot alignment published cuts after exhausting coefficient work");

  // A one-ULP change to a pole makes a blended coordinate fall between
  // doubles. Decline the alignment instead of rounding the operand.
  Surface inexact_roof = refined_roof_b;
  auto inexact = std::make_shared<RationalBSplineSurface>(*inexact_roof.spline);
  inexact->poles.front().x = std::nextafter(inexact->poles.front().x, INFINITY);
  inexact_roof.spline = std::move(inexact);
  const auto unrepresentable = detail::build_common_chart_spline_sections(
      refined_roof_a, inexact_roof, {}, 1e-8, 65536);
  require(unrepresentable.discovery.status == SplinePlaneStatus::Unresolved &&
              unrepresentable.curves.empty() &&
              unrepresentable.discovery.message.find("exactly representable knot insertion") !=
                  std::string::npos,
          "Spline pair rounded a control point during knot alignment: " +
              unrepresentable.discovery.message);

  // The first pole still suggests the same ray after moving a later pole.
  // Section discovery must independently prove the whole projected net.
  const Surface &roof_a = *surface(model, face(model, first[1].face)->surface);
  Surface roof_b = *surface(model, face(model, second[1].face)->surface);
  auto changed = std::make_shared<RationalBSplineSurface>(*roof_b.spline);
  changed->poles[4].x += .03125;
  roof_b.spline = std::move(changed);
  const auto invalid = detail::build_common_chart_spline_sections(roof_a, roof_b, {}, 1e-8,
                                                                  65536);
  require(invalid.discovery.status == SplinePlaneStatus::Unresolved && invalid.curves.empty() &&
              invalid.discovery.message.find("shared affine chart") != std::string::npos,
          "Tilted spline pair accepted a pole outside the shared projection: " +
              invalid.discovery.message);
}

std::vector<AnalyticFaceRegion> append_two_facet_tool(Model &model,
                                                    const std::array<Vec3, 5> &profile)
{
  std::array<Id, 10> points;
  for (size_t i = 0; i < points.size(); ++i) {
    Vec3 p = profile[i % profile.size()];
    if (i >= profile.size()) p.x = 1.5;
    points[i] = model.next_id++;
    model.vertices.push_back({points[i], p});
  }
  std::vector<std::vector<size_t>> rings{{4,3,2,1,0}, {5,6,7,8,9}};
  for (size_t i = 0; i < profile.size(); ++i) {
    const size_t j = (i + 1) % profile.size();
    rings.push_back({i, j, j + profile.size(), i + profile.size()});
  }
  std::map<std::pair<size_t, size_t>, Id> edges;
  std::vector<AnalyticFaceRegion> faces;
  for (const auto &ring : rings) {
    const auto position = [&](size_t i) { return vertex(model, points[i])->position; };
    Surface support;
    support.id = model.next_id++;
    support.origin = position(ring[0]);
    support.u = position(ring[1]) - support.origin;
    support.v = position(ring.back()) - support.origin;
    model.surfaces.push_back(support);
    Face face;
    face.id = model.next_id++;
    face.surface = support.id;
    for (size_t i = 0; i < ring.size(); ++i) {
      const size_t a = ring[i], b = ring[(i + 1) % ring.size()];
      const auto [from, to] = std::minmax(a, b);
      auto [where, inserted] = edges.try_emplace({from, to}, 0);
      if (inserted) {
        require(append_curve(model, *line(position(from), position(to)), 0, 1,
                             points[from], points[to], false, nullptr),
                "Could not create a cutter edge");
        where->second = model.edges.back().id;
      }
      face.outer.push_back({where->second, a > b});
    }
    faces.push_back({face.id, std::nullopt});
    model.faces.push_back(std::move(face));
  }
  return faces;
}

void check_spline_body_graph()
{
  Model model;
  std::string error;
  auto append_body = [&](Model &model, Vec3 low, Vec3 high, bool spline_roof,
                         bool interior_knot = false, Vec3 offset = {}, double y_shear = 0,
                         double z_shear_y = 0) {
    std::array<Vec3,8> points;
    std::array<Id,8> vertices;
    for (int i = 0; i < 8; ++i) {
      points[i] = {i&1 ? high.x : low.x, i&2 ? high.y : low.y, i&4 ? high.z : low.z};
      points[i].y += y_shear * points[i].x;
      points[i].z += z_shear_y * points[i].y;
      if (spline_roof && i == 7) points[i].z += .25*high.x;
      vertices[i] = model.next_id++;
      model.vertices.push_back({vertices[i],points[i]+offset});
    }
    const std::array<std::array<int,4>,6> rings{
        {{0,2,3,1},{4,5,7,6},{0,1,5,4},{2,6,7,3},{0,4,6,2},{1,3,7,5}}};
    std::map<std::pair<int,int>,Id> edges;
    std::vector<AnalyticFaceRegion> faces;
    for (size_t side = 0; side < rings.size(); ++side) {
      const auto &ring = rings[side];
      const bool roof = side == 1 && spline_roof;
      Surface support;
      if (roof) {
        RationalBSplineSurface data{2,2,{0,0,0},{0,0,0,1,1,1},0,3,{},{}};
        std::vector<double> u_poles{0,.5*high.x,high.x};
        std::vector<double> bump{0,.25*high.x,0};
        if (interior_knot) {
          // Insert an exact knot into the same quadratic roof. Its parameter
          // on a native straight edge of width 7/8 is 3/7.
          constexpr double knot = .375;
          data.u_knots.push_back(knot);
          u_poles = {0,.5*knot,.5*(knot+high.x),high.x};
          bump = {0,.25*knot,.25*(high.x-knot),0};
        }
        data.u_knots.insert(data.u_knots.end(),3,high.x);
        data.u_count = u_poles.size();
        data.weights.assign(3*data.u_count,1);
        for (double y : {0.,.5,1.}) {
          for (size_t x = 0; x < data.u_count; ++x) {
            const double u = u_poles[x];
            data.poles.push_back(Vec3{u,y,high.z+.25*u*y+(y == .5 ? bump[x] : 0)}+offset);
          }
        }
        const auto spline = bspline_surface(data,&error);
        require(bool(spline),error);
        support = *spline;
      }
      else {
        support.origin = points[ring[0]]+offset;
        support.u = points[ring[1]]-points[ring[0]];
        support.v = points[ring[3]]-points[ring[0]];
      }
      support.id = model.next_id++;
      model.surfaces.push_back(support);
      Face f;
      f.surface = support.id;
      for (size_t j = 0; j < ring.size(); ++j) {
        const int a = ring[j], b = ring[(j+1)%ring.size()];
        const auto key = std::pair{std::min(a,b),std::max(a,b)};
        auto [it,inserted] = edges.emplace(key,0);
        if (inserted) {
          auto c = line(points[key.first]+offset,points[key.second]+offset,&error);
          require(c && append_curve(model,*c,0,1,vertices[key.first],vertices[key.second],
                                     false,nullptr,&error),error);
          it->second = model.edges.back().id;
        }
        Coedge use{it->second,a>b};
        if (roof) {
          Vec3 p = points[key.first], q = points[key.second];
          p.z = q.z = 0;
          const auto uv = line(p,q,&error);
          require(bool(uv),error);
          use.parameter_curve = std::make_shared<const Curve>(*uv);
        }
        f.outer.push_back(std::move(use));
      }
      f.id = model.next_id++;
      faces.push_back({f.id,roof ? std::optional(SurfaceDomain{{0,0},{high.x,1}}) : std::nullopt});
      model.faces.push_back(std::move(f));
    }
    return faces;
  };
  const auto spline_body = append_body(model,{0,0,-1},{1,1,1},true);
  const auto cutter = append_body(model,{.5,-.5,-2},{1.5,1.5,2},false);
  const auto before = encode(model,{});
  require(!before.empty(),"Invalid closed spline operand fixture");
  using State = PointClassification;
  std::vector<Id> original_faces;
  for (const auto &region : spline_body)
    original_faces.push_back(region.face);

  // Split the cutting solid's flat wall internally. Both sides use the same
  // curved edge, just as neighboring faces reuse a native cut from a prior edit.
  using Pose = Vec3 (*)(Vec3);
  const Pose identity = [](Vec3 p) { return p; };
  const Pose shear = [](Vec3 p) { return Vec3{p.x, p.y + p.z, p.y + 2 * p.z}; };
  const Pose tilt = [](Vec3 p) { return Vec3{p.x + 3 * p.z, p.y + 5 * p.z, 7 * p.z}; };

  Model oblique;
  const auto oblique_roof = append_body(oblique, {0,0,-1}, {1,1,1}, true, true);
  // The wall spans the roof along v = 5/8 - u/4, including the u=3/8 knot.
  const auto oblique_box = append_body(oblique, {-.5,.625,-2}, {1.5,2,2}, false, false, {}, -.25);
  auto check_oblique = [&](const Model &source, Pose pose) {
    const auto before = encode(source, {});
    const Face &roof = *face(source, oblique_roof[1].face);
    const Face &wall = *face(source, oblique_box[2].face);
    const auto &chart = *oblique_roof[1].domain;
    const auto graph = build_spline_plane_face_graph(source, roof.id, wall.id, chart, {}, &error);
    require(graph && graph->cuts.size() == 1, "Oblique spline wall cut: " + error);
    const Edge &cut = *edge(graph->model, graph->cuts.front().edge);
    const Curve &c = *curve(graph->model, cut.curve);
    require(c.spline && c.spline->degree == 4 && cut.start == 0 && cut.end == 1 &&
                c.spline->knots == std::vector{0.,0.,0.,0.,0.,.375,.375,.375,.375,1.,1.,1.,1.,1.} &&
                evaluate(c, .5) == pose({.5,.5,1.125}),
            "Flat cutter lost the exact curved edge or its crossed knot");

    const Surface &s = *surface(source, roof.surface);
    const Surface &p = *surface(source, wall.surface);
    SplinePlaneOptions low_work;
    low_work.max_coefficient_updates = 128;
    const auto budget = build_spline_plane_section_curves(s, chart, p, low_work);
    require(budget.discovery.status == SplinePlaneStatus::Limit && budget.curves.empty() &&
                budget.discovery.message.find("diagonal section work") != std::string::npos,
            "Flat cutter emitted an oblique curve after exhausting its work limit");
    const auto control_budget = build_spline_plane_section_curves(s, chart, p, {}, 1e-8, 65536, 8);
    require(control_budget.discovery.status == SplinePlaneStatus::Limit &&
                control_budget.curves.empty(),
            "Flat cutter emitted more controls than its limit");

    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array queries{pose({.5,.25,0}), pose({.5,.75,0}), pose({.5,1.25,0}),
                             pose({.5,2,0})};
    const std::array expected{
        std::vector{State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Inside, State::Outside, State::Outside},
        std::vector{State::Inside, State::Outside, State::Outside, State::Outside}};
    for (size_t i = 0; i < operations.size(); ++i) {
      const auto result = boolean_analytic_face_groups(
          source, oblique_roof, oblique_box, operations[i], {}, &error);
      require(result && result->shells.size() == 1, "Closed oblique spline Boolean: " + error);
      const auto bytes = encode(result->model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(reopened && classify_body_points(reopened->model, result->shells.front(), queries,
                                               {}, &error) == expected[i],
              "An oblique spline Boolean kept the wrong material after reopening: " + error);
    }
    require(encode(source, {}) == before, "The oblique cut changed its original operands");
  };
  check_oblique(oblique, identity);
  Surface nonlinear_plane;
  nonlinear_plane.origin.z = 1.125;
  nonlinear_plane.u.x = nonlinear_plane.v.y = 1;
  const auto nonlinear = build_spline_plane_section_curves(
      *surface(oblique, face(oblique, oblique_roof[1].face)->surface),
      *oblique_roof[1].domain, nonlinear_plane);
  require(nonlinear.discovery.status == SplinePlaneStatus::Unresolved && nonlinear.curves.empty(),
          "A nonlinear plane section was published as a straight chart cut");
  pose_spline_test_model(oblique, tilt);
  check_oblique(oblique, tilt);

  Model quadratic;
  RationalBSplineSurface quadratic_roof{2, 1, {0,0,0,1,1,1}, {0,0,1,1}, 3, 2, {}, {}};
  for (double v : {0., 1.}) {
    for (double u : {0., .5, 1.}) {
      quadratic_roof.poles.push_back({u, v, .75 + v - (u == .5 ? .25 : 0.)});
      quadratic_roof.weights.push_back(1);
    }
  }
  const auto quadratic_body = append_test_spline_roof(quadratic, {0,0,-1}, {1,1,0}, quadratic_roof);
  // Insert a knot into the same roof. The diagonal crosses it at t=1/2.
  // Both extracted spans have cubic Bernstein forms but are exactly quadratic.
  RationalBSplineSurface reduced_roof{2,1,{0,0,0,.125,1,1,1},{0,0,1,1},4,2,{},{}};
  for (double v : {0., 1.}) {
    reduced_roof.poles.insert(reduced_roof.poles.end(),
        {{0,v,.75+v}, {.0625,v,.71875+v}, {.5625,v,.53125+v}, {1,v,.75+v}});
  }
  reduced_roof.weights.assign(reduced_roof.poles.size(), 1);
  const auto reduced_support = bspline_surface(reduced_roof);
  require(bool(reduced_support), "Could not store the two-span reduction fixture");
  Surface diagonal_plane;
  diagonal_plane.origin.y = .25;
  diagonal_plane.u = {1,-1,0};
  diagonal_plane.v.z = 1;
  const auto reduced = build_spline_plane_section_curves(*reduced_support, {}, diagonal_plane);
  require(reduced.discovery.status == SplinePlaneStatus::Complete && reduced.curves.size() == 1 &&
              reduced.control_points == 5 && reduced.curves.front().spatial.spline->degree == 2 &&
              reduced.curves.front().spatial.spline->knots == std::vector{0.,0.,0.,.5,.5,1.,1.,1.},
          "The exact diagonal did not reduce both spans to quadratic: " + reduced.discovery.message);
  for (double t : {0., .25, .5, .75, 1.}) {
    const auto &section = reduced.curves.front();
    const Vec3 uv = evaluate(section.parameter_curves[0], t);
    const Vec3 expected{uv.x, uv.y, .75 + uv.y - .5 * uv.x * (1 - uv.x)};
    require(evaluate(section.spatial, t) == expected,
            "Removing the cubic term changed the curve or its original parameter");
  }
  SplinePlaneOptions reduction_budget;
  reduction_budget.max_coefficient_updates = reduced.discovery.coefficient_updates - 1;
  const auto stopped = build_spline_plane_section_curves(
      *reduced_support, {}, diagonal_plane, reduction_budget);
  require(stopped.discovery.status == SplinePlaneStatus::Limit && stopped.curves.empty(),
          "Degree reduction bypassed the shared work budget");

  Model faceted = quadratic, mixed = quadratic, interior = quadratic, touching = quadratic;
  Model touching_facets = quadratic;
  // Both profiles run counterclockwise in yz.
  const auto faceted_cutter = append_two_facet_tool(
      faceted, {{{-.5,-.5,-2.5}, {-.5,1.5,-2.5}, {-.5,1.5,1},
                {-.5,.34375,1}, {-.5,-.5,.578125}}});
  // The two top planes cut the roof along oppositely bending parabolas
  // which touch exactly at u=.5, v=.375.
  const auto touching_faceted_cutter = append_two_facet_tool(
      touching_facets, {{{-.5,-.625,-2.5}, {-.5,1.25,-2.5}, {-.5,1.25,2.75},
                         {-.5,.375,1}, {-.5,-.625,1}}});
  const auto mixed_cutter = append_body(mixed, {-.5,.34375,-2.5}, {1.5,1.5,1}, false);
  auto check_curved_junction_boolean = [&](const Model &model, const auto &cutter, Pose pose) {
    const auto before = encode(model, {});
    const std::array ops{BooleanOperation::Union, BooleanOperation::Intersect,
                         BooleanOperation::Subtract};
    const std::array queries{pose({.5,.75,1.125}), pose({.5,1.25,0}),
                             pose({.5,.75,.5}), pose({.5,2,0})};
    const std::array expected{
        std::vector{State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Outside},
        std::vector{State::Inside, State::Outside, State::Outside, State::Outside}};
    for (size_t i = 0; i < ops.size(); ++i) {
      const auto result = boolean_analytic_face_groups(
          model, quadratic_body, cutter, ops[i], {}, &error);
      require(result && result->shells.size() == 1, "Curved junction Boolean failed: " + error);
      const auto bytes = encode(result->model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(reopened && classify_body_points(reopened->model, result->shells.front(), queries,
                                               {}, &error) == expected[i],
              "Curved junction Boolean kept the wrong material on reopening: " + error);
      for (Vec3 at : {pose({.25,.34375,1}), pose({.75,.34375,1})}) {
        require(std::count_if(reopened->model.vertices.begin(), reopened->model.vertices.end(),
                              [&](const Vertex &v) { return v.position == at; }) == 1,
                "A curved cutter junction was lost or duplicated");
      }
    }
    require(encode(model, {}) == before, "Curved cutter junctions changed their operands");
  };
  check_curved_junction_boolean(faceted, faceted_cutter, identity);
  pose_spline_test_model(faceted, tilt);
  check_curved_junction_boolean(faceted, faceted_cutter, tilt);
  check_curved_junction_boolean(mixed, mixed_cutter, identity);
  pose_spline_test_model(mixed, tilt);
  check_curved_junction_boolean(mixed, mixed_cutter, tilt);

  const auto touching_cutter = append_body(touching, {-.5,-.625,1}, {1.5,.375,3}, false);
  auto check_touching_solids = [&](const Model &model, Pose pose) {
    const auto before = encode(model, {});
    const auto pinched = boolean_analytic_face_groups(
        model, quadratic_body, touching_cutter, BooleanOperation::Union, {}, &error);
    require(!pinched && error.find("disconnected face fans within one shell") != std::string::npos,
            "A self-pinching Union was published as an ordinary closed solid: " + error);
    const std::array operations{BooleanOperation::Intersect, BooleanOperation::Subtract};
    const std::array queries{pose({.25,.359375,1.0078125}), pose({.75,.359375,1.0078125}),
                             pose({.5,.5,.5}), pose({.5,.125,2})};
    const std::array expected{
        std::vector{State::Inside, State::Inside, State::Outside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Outside}};
    for (size_t i = 0; i < operations.size(); ++i) {
      const auto result = boolean_analytic_face_groups(
          model, quadratic_body, touching_cutter, operations[i], {}, &error);
      require(result && result->shells.size() == (i == 0 ? 2 : 1),
              "Tangent Boolean produced the wrong number of closed shells: " + error);
      const auto bytes = encode(result->model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      std::vector<Id> ids;
      require(bool(reopened), "Tangent Boolean did not reopen: " + error);
      for (const Face &face : reopened->model.faces) ids.push_back(face.id);
      require(classify_body_points(reopened->model, ids, queries, {}, &error) == expected[i],
              "Tangent Boolean kept the wrong material: " + error);
      if (i == 0) {
        const Vec3 contact = pose({.5,.375,1});
        require(std::count_if(reopened->model.vertices.begin(), reopened->model.vertices.end(),
                              [&](const Vertex &v) { return v.position == contact; }) == 2,
                "Two touching intersection pieces did not retain separate vertex identities");
      }
    }
    require(encode(model, {}) == before, "Tangent Boolean changed its input solids");
  };
  check_touching_solids(touching, identity);
  pose_spline_test_model(touching, tilt);
  check_touching_solids(touching, tilt);

  auto check_touching_curves = [&](const Model &model, Pose pose) {
    const auto before = encode(model, {});
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array queries{pose({.25,.375,1.015625}), pose({.75,.375,1.015625}),
                             pose({.5,.5,.5}), pose({.5,.875,1.75}), pose({.5,2,0})};
    const std::array expected{
        std::vector{State::Inside, State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Outside, State::Outside},
        std::vector{State::Inside, State::Inside, State::Outside, State::Outside, State::Outside}};
    for (size_t i = 0; i < operations.size(); ++i) {
      const size_t shells = operations[i] == BooleanOperation::Subtract ? 2 : 1;
      const auto result = boolean_analytic_face_groups(
          model, quadratic_body, touching_faceted_cutter, operations[i], {}, &error);
      require(result && result->shells.size() == shells,
              "Two quadratic tangents produced the wrong closed shells: " + error);
      const auto bytes = encode(result->model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(bool(reopened), "Tangent curve Boolean did not reopen: " + error);
      std::vector<Id> ids;
      for (const Face &face : reopened->model.faces) ids.push_back(face.id);
      require(classify_body_points(reopened->model, ids, queries, {}, &error) == expected[i],
              "Two quadratic tangents kept the wrong material: " + error);
      const Vec3 contact = pose({.5,.375,1});
      require(std::count_if(reopened->model.vertices.begin(), reopened->model.vertices.end(),
                            [&](const Vertex &v) { return v.position == contact; }) == shells,
              "Tangent curve Boolean lost the native vertex identities");
    }
    require(encode(model, {}) == before, "Tangent curve Boolean changed its input solids");
  };
  check_touching_curves(touching_facets, identity);
  pose_spline_test_model(touching_facets, tilt);
  check_touching_curves(touching_facets, tilt);

  // Two untrimmed paths across the same roof still need two interior
  // junctions. The wider cap faces used by the closed cutter meet at a seam.
  const auto first_plane = append_body(interior, {0,-.5,-2}, {1,1.5,1}, false);
  auto check_interior = [&](Model model, Id plane_id, bool straight_uv, bool tangent = false) {
    const std::array pairs{
        AnalyticFacePair{{quadratic_body[1].face, first_plane[1].face},
                         {*quadratic_body[1].domain, SurfaceDomain{}}},
        AnalyticFacePair{{quadratic_body[1].face, plane_id},
                         {*quadratic_body[1].domain, SurfaceDomain{}}}};
    const auto unpartitioned = build_analytic_graph_batch(model, pairs, {}, &error);
    require(unpartitioned && unpartitioned->cuts.size() == 2,
            "Interior curved junctions need two complete input paths: " + error);
    size_t straight_maps = 0;
    for (const IntersectionCut &cut : unpartitioned->cuts) {
      for (const IntersectionFaceArc &arc : cut.uses) {
        if (arc.face == quadratic_body[1].face && arc.use.parameter_curve->kind == CurveKind::Line) {
          ++straight_maps;
        }
      }
    }
    require(straight_maps == size_t(straight_uv), "Unexpected spline chart maps at the junction");
    const auto before_junctions = encode(unpartitioned->model, {});
    const std::array requests{
        IntersectionFaceRegionRequest{quadratic_body[1].face, quadratic_body[1].domain, {}},
        IntersectionFaceRegionRequest{first_plane[1].face, std::nullopt, {}},
        IntersectionFaceRegionRequest{plane_id, std::nullopt, {}}};
    const auto partitioned = resolve_analytic_cut_faces(*unpartitioned, requests, {}, &error);
    const size_t junction_count = tangent ? 1 : 2;
    require(partitioned && partitioned->cuts.size() == 2 * (junction_count + 1) &&
                partitioned->junction_changes.vertices.size() == junction_count &&
                partitioned->regions.offsets[1] == 3 + junction_count,
            "Curved junctions did not divide the roof into the expected regions: " + error);
    const std::vector<Vec3> contacts = tangent ? std::vector<Vec3>{{.5,.375,1}} :
                                                 std::vector<Vec3>{{.25,.34375,1},{.75,.34375,1}};
    for (Vec3 at : contacts) {
      const auto &junctions = partitioned->junction_changes.vertices;
      const auto found = std::find_if(junctions.begin(), junctions.end(), [&](const auto &entry) {
        return vertex(partitioned->regions.model, entry.vertex)->position == at;
      });
      require(found != junctions.end() &&
                  std::count_if(partitioned->cuts.begin(), partitioned->cuts.end(),
                                [&](const IntersectionCut &cut) {
                    const auto ends = edge(partitioned->regions.model, cut.edge)->vertices;
                    return ends[0] == found->vertex || ends[1] == found->vertex;
                  }) == 4,
              "Four fragments did not meet at the same native junction");
    }
    if (!tangent) {
      AnalyticCutFaceOptions one_event;
      one_event.crossings.max_events = 1;
      require(!resolve_analytic_cut_faces(*unpartitioned, requests, one_event, &error) &&
                  error.find("event budget") != std::string::npos,
              "A partial curved junction escaped its event budget");
    }
    AnalyticCutFaceOptions low_work;
    low_work.crossings.max_junction_visits = partitioned->junction_visits - 1;
    require(!resolve_analytic_cut_faces(*unpartitioned, requests, low_work, &error) &&
                encode(unpartitioned->model, {}) == before_junctions,
            "An over-budget junction published or changed the input");
  };
  Model parabola_pair = interior, mixed_pair = interior, tangent_pair = interior;
  const auto angled_plane = append_body(
      parabola_pair, {0,-.5,-2.5}, {1,1.5,.828125}, false, false, {}, 0, .5);
  check_interior(std::move(parabola_pair), angled_plane[1].face, false);
  const auto straight_plane = append_body(mixed_pair, {0,.34375,-2.5}, {1,1.5,2}, false);
  check_interior(std::move(mixed_pair), straight_plane[2].face, true);
  const auto touching_plane = append_body(tangent_pair, {0,.375,-2.5}, {1,1.5,2}, false);
  check_interior(std::move(tangent_pair), touching_plane[2].face, true, true);
  Model same_bend = interior;
  const auto opposite_tangent = append_body(
      interior, {0,-.5,-2.5}, {1,1.5,.25}, false, false, {}, 0, 2);
  check_interior(std::move(interior), opposite_tangent[1].face, false, true);
  const auto same_tangent = append_body(
      same_bend, {0,-.5,-2.5}, {1,1.5,.8125}, false, false, {}, 0, .5);
  check_interior(std::move(same_bend), same_tangent[1].face, false, true);

  const auto quadratic_cutter = append_body(quadratic, {-.5,-.5,-2}, {1.5,1.5,1}, false);

  enum class KnotCrossing { Exact, ExactPair, Rounded };
  for (const auto crossing : {KnotCrossing::Exact, KnotCrossing::ExactPair, KnotCrossing::Rounded}) {
    const bool two_knots = crossing == KnotCrossing::ExactPair;
    const bool rounded_knot = crossing == KnotCrossing::Rounded;
    Model stepped;
    RationalBSplineSurface roof{2, 1, {0,0,0,1,1,1},
        two_knots ? std::vector{0.,0.,.25,.5,1.,1.} : std::vector{0.,0.,.5,1.,1.},
        3, two_knots ? size_t(4) : size_t(3), {}, {}};
    const auto rows = two_knots ? std::vector{0.,.5,.75,1.} : std::vector{0.,.75,1.};
    for (double y : rows) {
      roof.poles.insert(roof.poles.end(), {{0,y,1}, {.5,y,1.25}, {1,y,1}});
    }
    roof.weights.assign(roof.poles.size(), 1);
    const auto rounded = append_test_spline_roof(stepped, {0,0,-1}, {1,1,0}, roof);
    const auto cutter = append_body(stepped, {-.25,.375,-2}, {1.25,1.5,2},
                                    false, false, {}, rounded_knot ? .5625 : .5);
    std::vector<Id> solid_faces, tool_faces;
    for (const auto &part : rounded) solid_faces.push_back(part.face);
    for (const auto &part : cutter) tool_faces.push_back(part.face);
    for (const Pose pose : {identity, tilt}) {
      Model source = stepped;
      pose_spline_test_model(source, pose);
      const auto saved = encode(source, {});
      require(!saved.empty(), "Invalid nonuniform spline knot fixture");
      if (rounded_knot) {
        const auto section = build_spline_plane_section_curves(
            *surface(source, face(source, rounded[1].face)->surface), *rounded[1].domain,
            *surface(source, face(source, cutter[2].face)->surface));
        require(section.discovery.status == SplinePlaneStatus::Complete && section.curves.size() == 1 &&
                    section.curves.front().spline_uv_error > 0 &&
                    section.curves.front().spline_uv_error < 1e-14,
                "The unrepresentable knot was accepted without a tight chart bound");
      }
      const auto graph = build_spline_plane_face_graph(source, rounded[1].face, cutter[2].face,
                                                       *rounded[1].domain, {}, &error);
      require(graph && graph->cuts.size() == 1 && graph->vertices.size() == 2,
              "Nonuniform knot crossing did not produce one shared cut: " + error);
      const auto &cut = graph->cuts.front();
      require(cut.uses.size() == 2, "Piecewise cut must be shared by both faces");
      const Edge &e = *edge(graph->model, cut.edge);
      const auto &curve_use = cut.uses.front().face == rounded[1].face ? cut.uses.front() :
                                                                         cut.uses.back();
      require(curve_use.face == rounded[1].face && curve_use.use.parameter_curve,
              "Piecewise cut lost its spline face map");
      const Curve &map = *curve_use.use.parameter_curve;
      const std::vector expected_knots = two_knots ? std::vector{0.,0.,.25,.75,1.,1.} :
          std::vector{0.,0.,rounded_knot ? 2. / 3. : .75,1.,1.};
      const Vec3 uv{.75, rounded_knot ? .59375 : .5, 0};
      const Vec3 position = pose({.75, rounded_knot ? .796875 : .75, 1.09375});
      require(map.spline && map.spline->degree == 1 &&
                  map.spline->knots == expected_knots && length(evaluate(map, .75) - uv) < 1e-14 &&
                  evaluate(*curve(graph->model, e.curve), .75) == position,
              "The knot crossing did not preserve its continuous spatial curve and UV map");
      const std::array queries{pose({.5,.5,0}), pose({.5,.6875,0}), pose({1.125,1.125,0})};
      const std::array ops{BooleanOperation::Intersect, BooleanOperation::Subtract,
                           BooleanOperation::Union};
      const std::array expected{std::vector{State::Outside,State::Inside,State::Outside},
                                std::vector{State::Inside,State::Outside,State::Outside},
                                std::vector{State::Inside,State::Inside,State::Inside}};
      for (size_t i = 0; i < ops.size(); ++i) {
        const auto solved = boolean_bodies_result(source, solid_faces, tool_faces, ops[i]);
        require(solved.succeeded(), "Solid operation with nonuniform spline knots: " + solved.message);
        check_closed_display(*solved.model);
        const auto bytes = encode(*solved.model, {});
        const auto reloaded = decode(bytes.data(), bytes.size(), &error);
        require(reloaded && encode(reloaded->model, {}) == bytes,
                "Piecewise spline cut did not reopen with the same source data: " + error);
        std::vector<Id> ids;
        for (const Face &f : reloaded->model.faces) ids.push_back(f.id);
        require(classify_body_points(reloaded->model, ids, queries, {}, &error) == expected[i],
                "Reopened piecewise spline cut kept the wrong material: " + error);
        if (rounded_knot && ops[i] == BooleanOperation::Intersect) {
          for (double slope : {.375, .4375, .28125}) {
            const bool fractional = slope == .28125;
            const double lower_y = fractional ? .5625 : .46875;
            Model chained = reloaded->model;
            const Id first_cutter_id = chained.next_id;
            const auto next = append_body(chained, {-.25,lower_y,-2.5}, {1.25,lower_y+2,2.5},
                                          false, false, {}, slope);
            pose_spline_test_model(chained, pose, first_cutter_id);
            std::vector<Id> next_faces;
            for (const auto &part : next) next_faces.push_back(part.face);
            const auto check_recut = [&](std::string_view label, Vec3 junction,
                                         const std::array<Vec3, 3> &points) {
              const auto before = encode(chained, {});
              const auto recut = boolean_bodies_result(
                  chained, ids, next_faces, BooleanOperation::Intersect);
              require(recut.succeeded() && encode(chained, {}) == before,
                      std::string(label) + ": " + recut.message);
              check_closed_display(*recut.model);
              require(std::count_if(recut.model->vertices.begin(), recut.model->vertices.end(),
                                    [&](const Vertex &v) { return v.position == junction; }) == 1,
                      std::string(label) + " lost the shared vertex on the previous cut edge");
              std::vector<Id> recut_faces;
              for (const Face &f : recut.model->faces) recut_faces.push_back(f.id);
              require(classify_body_points(*recut.model, recut_faces, points, {}, &error) ==
                          std::vector{State::Outside, State::Inside, State::Inside},
                      std::string(label) + " retained the wrong side of the joined trims: " + error);
            };
            // At u=2/3 the roof and both walls meet at (2/3, 3/4, 10/9).
            // Compute the tilted point before rounding its Cartesian coordinates.
            const Vec3 junction = fractional ?
                (pose == tilt ? Vec3{4, 227./36, 70./9} : Vec3{2./3, .75, 10./9}) :
                pose(slope == .375 ? Vec3{.5,.65625,1.125} : Vec3{.75,.796875,1.09375});
            std::array recut_queries{pose({.25,.53125,0}), pose({.5,.75,0}), pose({.875,.90625,0})};
            check_recut("Second cut across a reopened rounded trim", junction, recut_queries);
            if (fractional && pose == identity) {
              const auto shear = [](Vec3 p) { return Vec3{p.x + 8 * p.z, p.y - 4 * p.z, 2 * p.z}; };
              const Vec3 offset{256, 128, -64};
              pose_spline_test_model(chained, shear, 0, offset);
              for (Vec3 &point : recut_queries) point = shear(point) + offset;
              check_recut("Second cut after shearing and moving both bodies",
                          {2390./9, 4475./36, -556./9}, recut_queries);
            }
          }
        }
      }
      require(encode(source, {}) == saved, "Piecewise spline operations changed their inputs");
    }
  }
  {
    // The roof meets the cutter floor at v=5/24. The floor and wall cut
    // parameters are different, but both must split the same cutter rim.
    const RationalBSplineSurface patch{
        1, 1, {0,0,1,1}, {0,0,1,1}, 2, 2,
        {{0,0,.25}, {1,0,.25}, {0,1,3.25}, {1,1,3.25}}, {1,1,1,1}};
    // These weights still give an affine position in u, with a higher
    // degree representation of the same cut.
    const RationalBSplineSurface weighted{
        2, 1, {0,0,0,1,1,1}, {0,0,1,1}, 3, 2,
        {{0,0,.25}, {.25,0,.25}, {1,0,.25}, {0,1,3.25}, {.25,1,3.25}, {1,1,3.25}},
        {1,2,3,1,2,3}};
    const auto check_slanted_recuts = [&](const Model &reopened,
                                         Pose pose,
                                         const RationalBSplineSurface *weighted_roof) {
      struct Fixture {
        double x_min, x_max, lift;
        bool perforated;
        std::array<double, 2> rim_ends;
        double cutter_shear = 0;
      };
      const std::array fixtures{
          Fixture{-.25, 1.25, 0., false, {.125, .875}},
          Fixture{-.25, 1.25, 1. / 32, false, {.125, .875}},
          Fixture{.375, .625, 1. / 32, false, {.375, .625}},
          Fixture{-.25, .625, 1. / 32, true, {.125, .34375}},
          // The slanted rims make both chart coordinates of the new join
          // rational. Each incident face must use the same native vertex.
          Fixture{.25, .625, 1. / 32, false, {.25, .625}, .5}};
      const auto face_ids = [](const Model &body) {
        std::vector<Id> ids;
        for (const Face &face : body.faces) {
          ids.push_back(face.id);
        }
        return ids;
      };
      if (!weighted_roof) {
        // A sub-tolerance offset changes which surface the cutter reaches.
        // It also leaves a thin region whose original edge must remain.
        for (double offset : {-0x1p-44, 0x1p-44}) {
          Model source = reopened;
          std::vector<AnalyticFaceRegion> regions;
          for (const Face &face : source.faces) {
            const bool spline = blender::solid::surface(source, face.surface)->spline != nullptr;
            regions.push_back({face.id, spline ? std::optional(SurfaceDomain{}) : std::nullopt});
          }
          const Id start = source.next_id;
          const auto cutter = append_body(source, {-.25,-.25,.5625 + offset},
                                          {1.25,1.25,6 + offset}, false, false, {}, 0, 1.5);
          pose_spline_test_model(source, pose, start);
          const auto before = encode(source, {});
          const auto graph = build_analytic_operand_graph(source, regions, cutter, {}, &error);
          require(graph && graph->cuts.size() == 4 && encode(source, {}) == before,
                  "Close trims lost their complete shared cut graph: " + error);
          size_t spline_cuts = 0;
          for (const IntersectionCut &cut : graph->cuts) {
            require(cut.uses.size() == 2, "A close cut lost a face map");
            for (const IntersectionFaceArc &use : cut.uses) {
              const Face &face = *blender::solid::face(graph->model, use.face);
              spline_cuts += bool(blender::solid::surface(graph->model, face.surface)->spline);
            }
          }
          require(spline_cuts == (offset > 0 ? 1 : 0),
                  "A nearby cutter was mistaken for a coincident spline trim");
          const auto ids = face_ids(reopened);
          std::vector<Id> cutter_ids;
          for (const auto &region : cutter) {
            cutter_ids.push_back(region.face);
          }
          const std::array samples{pose({.5,.75,1.875}), pose({.5,.75,1.25}), pose({.5,.75,3})};
          const auto in = State::Inside, out = State::Outside;
          const auto check_recut = [&](Model stock) {
            const auto stock_faces = face_ids(stock);
            const Id first_added = stock.next_id;
            const auto tool = append_body(stock, {.375, -.25, -2}, {.625, 1.25, 6}, false);
            pose_spline_test_model(stock, pose, first_added);
            std::vector<Id> tool_faces;
            for (const auto &region : tool) {
              tool_faces.push_back(region.face);
            }
            const auto inputs = encode(stock, {});
            const std::array probes{pose({.5, .75, 1.875}),
                                    pose({.25, .75, 1.875}),
                                    pose({.5, .75, 3})};
            const auto check = [&](BooleanOperation op,
                                   const std::vector<Id> &a,
                                   const std::vector<Id> &b,
                                   const std::vector<State> &expected) {
              const auto result = boolean_bodies_result(stock, a, b, op);
              require(result.succeeded() && encode(stock, {}) == inputs,
                      "A recut of a saved narrow face failed: " + result.message);
              const auto bytes = encode(*result.model, {});
              const auto saved = decode(bytes.data(), bytes.size(), &error);
              require(saved && encode(saved->model, {}) == bytes,
                      "A recut of a saved narrow face did not reopen: " + error);
              check_closed_display(saved->model);
              require(classify_body_points(saved->model, face_ids(saved->model), probes, {}, &error) ==
                          expected,
                      "A recut of a saved narrow face kept the wrong material: " + error);
            };
            check(BooleanOperation::Union, stock_faces, tool_faces, {in, in, in});
            check(BooleanOperation::Union, tool_faces, stock_faces, {in, in, in});
            check(BooleanOperation::Intersect, stock_faces, tool_faces, {in, out, out});
            check(BooleanOperation::Intersect, tool_faces, stock_faces, {in, out, out});
            check(BooleanOperation::Subtract, stock_faces, tool_faces, {out, in, out});
            check(BooleanOperation::Subtract, tool_faces, stock_faces, {out, out, in});
          };
          for (bool reversed : {false, true}) {
            const auto &first = reversed ? cutter_ids : ids;
            const auto &second = reversed ? ids : cutter_ids;
            for (const auto operation : {BooleanOperation::Union, BooleanOperation::Intersect,
                                         BooleanOperation::Subtract})
            {
              const auto result = boolean_bodies_result(source, first, second, operation);
              require(result.succeeded() && encode(source, {}) == before,
                      "A narrow region failed the native Boolean: " + result.message);
              const auto bytes = encode(*result.model, {});
              const auto restored = decode(bytes.data(), bytes.size(), &error);
              require(restored && encode(restored->model, {}) == bytes,
                      "A narrow Boolean result failed to reopen: " + error);
              check_closed_display(restored->model);
              const auto expected = operation == BooleanOperation::Union ? std::vector{in,in,in} :
                                    operation == BooleanOperation::Intersect ? std::vector{in,out,out} :
                                    reversed ? std::vector{out,out,in} : std::vector{out,in,out};
              require(classify_body_points(restored->model, face_ids(restored->model),
                                           samples, {}, &error) == expected,
                      "A narrow Boolean region kept the wrong material: " + error);
              if (!reversed && operation == BooleanOperation::Intersect) {
                check_recut(restored->model);
              }
            }
          }
        }
      }
      for (const auto &fixture : fixtures) {
        if (weighted_roof && fixture.cutter_shear == 0) {
          continue;
        }
        Model source = reopened;
        auto original_faces = face_ids(source);
        if (fixture.perforated) {
          const Id start = source.next_id;
          const auto hole = append_body(source, {.34375,.21875,.5}, {.65625,.5,5}, false);
          pose_spline_test_model(source, pose, start);
          std::vector<Id> hole_faces;
          for (const auto &part : hole) {
            hole_faces.push_back(part.face);
          }
          const auto perforated = boolean_bodies_result(
              source, original_faces, hole_faces, BooleanOperation::Subtract);
          require(perforated.succeeded(), "Could not create the through-hole: " + perforated.message);
          const auto packed = encode(*perforated.model, {});
          auto opened = decode(packed.data(), packed.size(), &error);
          require(opened && encode(opened->model, {}) == packed,
                  "The perforated body did not reopen: " + error);
          source = std::move(opened->model);
          original_faces = face_ids(source);
        }

        const Id start = source.next_id;
        const auto cutter = append_body(
            source, {fixture.x_min,-.25,.5625 + fixture.lift}, {fixture.x_max,1.25,6},
            false, false, {}, 0, 1.5);
        pose_spline_test_model(source, [&](Vec3 point) {
          point.x += fixture.cutter_shear * point.y;
          return pose(point);
        }, start);
        std::vector<Id> cutter_faces;
        for (const auto &part : cutter) {
          cutter_faces.push_back(part.face);
        }
        const auto before = encode(source, {});
        const double sample_x = fixture.cutter_shear == 0 ? .5 : .625;
        const std::array samples{pose({sample_x,.625,1.875}), pose({sample_x,.625,1.25}),
                                 pose({sample_x,.625,2.25})};
        const auto inside = State::Inside, outside = State::Outside;
        for (const bool swap : {false, true}) {
          for (const auto operation : {BooleanOperation::Union, BooleanOperation::Intersect,
                                       BooleanOperation::Subtract})
          {
            const auto result = boolean_bodies_result(source, swap ? cutter_faces : original_faces,
                                                     swap ? original_faces : cutter_faces, operation);
            require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                        encode(source, {}) == before,
                    "A slanted cut at a saved spline rim failed: " + result.message);
            const auto packed = encode(*result.model, {});
            const auto opened = decode(packed.data(), packed.size(), &error);
            require(opened && encode(opened->model, {}) == packed,
                    "Could not reopen the slanted recut: " + error);
            check_closed_display(opened->model);
            const auto ids = face_ids(opened->model);
            const auto material = operation == BooleanOperation::Union ?
                std::vector{inside, inside, inside} :
                operation == BooleanOperation::Intersect ? std::vector{inside, outside, outside} :
                swap ? std::vector{outside, outside, inside} : std::vector{outside, inside, outside};
            require(classify_body_points(opened->model, ids, samples, {}, &error) == material,
                    "The slanted recut kept the wrong material: " + error);
            if (operation != BooleanOperation::Intersect) {
              continue;
            }
            if (weighted_roof) {
              require(std::any_of(opened->model.surfaces.begin(), opened->model.surfaces.end(),
                                  [&](const Surface &support) {
                                    return support.spline &&
                                           support.spline->u_degree == weighted_roof->u_degree &&
                                           support.spline->v_degree == weighted_roof->v_degree &&
                                           support.spline->u_knots == weighted_roof->u_knots &&
                                           support.spline->v_knots == weighted_roof->v_knots &&
                                           support.spline->weights == weighted_roof->weights &&
                                           std::equal(weighted_roof->poles.begin(),
                                                      weighted_roof->poles.end(),
                                                      support.spline->poles.begin(),
                                                      support.spline->poles.end(),
                                                      [&](Vec3 a, Vec3 b) { return pose(a) == b; });
                                  }),
                      "The weighted recut replaced the native NURBS surface");
            }
            const double y = (5. / 16 + fixture.lift) / 1.5;
            const auto count_vertex = [&](Vec3 local_point) {
              const Vec3 point = pose(local_point);
              return std::count_if(opened->model.vertices.begin(), opened->model.vertices.end(),
                                   [&](const Vertex &v) { return length(v.position - point) < 1e-12; });
            };
            for (const double x : fixture.rim_ends) {
              require(count_vertex({x + fixture.cutter_shear * y,y,.25 + 3 * y}) == 1,
                      "The slanted recut did not retain one vertex at each new section endpoint");
            }
            if (fixture.lift != 0) {
              require(count_vertex({.125,5. / 24,.875}) == 0 &&
                          count_vertex({.875,5. / 24,.875}) == 0,
                      "The raised cut retained the old rim endpoints");
            }
            if (fixture.perforated) {
              const std::array hole_samples{pose({.25,.375,1.25}), pose({.5,.375,1.25})};
              require(classify_body_points(opened->model, ids, hole_samples, {}, &error) ==
                          std::vector{inside, outside},
                      "A partial slanted cut filled the hole: " + error);
            }
          }
        }
      }
    };
    for (const auto *surface : {&patch, &weighted}) {
      Model input;
      const auto roof = append_test_spline_roof(input, {0,0,-1}, {1,1,0}, *surface);
      const auto tool = append_body(input, {.125,.125,.875}, {.875,.875,5}, false);
      std::vector<Id> first, second;
      for (const auto &part : roof) first.push_back(part.face);
      for (const auto &part : tool) second.push_back(part.face);
      const Pose identity = [](Vec3 p) { return p; };
      const Pose skew = [](Vec3 p) { return Vec3{p.x + 3*p.z, p.y + 5*p.z, 2*p.y + 17*p.z}; };
      const auto inside = State::Inside, outside = State::Outside;
      for (const Pose pose : {identity, skew}) {
        Model source = input;
        pose_spline_test_model(source, pose);
        const auto before = encode(source, {});
        const std::array samples{pose({.5,.5,1.25}), pose({.5,.0625,.25}), pose({.5,.5,3.5})};
        for (bool reversed : {false, true}) {
          const auto &a = reversed ? second : first;
          const auto &b = reversed ? first : second;
          for (const auto operation :
               {BooleanOperation::Union, BooleanOperation::Intersect, BooleanOperation::Subtract})
          {
            const auto result = boolean_bodies_result(source, a, b, operation);
            require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                        encode(source, {}) == before,
                    "Rounded floor and wall cuts did not share their rim split: " + result.message);
            check_closed_display(*result.model);
            const auto bytes = encode(*result.model, {});
            const auto reloaded = decode(bytes.data(), bytes.size(), &error);
            require(reloaded && encode(reloaded->model, {}) == bytes,
                    "Rounded cutter join did not reopen identically: " + error);
            std::vector<Id> faces;
            for (const Face &f : reloaded->model.faces) faces.push_back(f.id);
            const auto expected = operation == BooleanOperation::Union ?
                std::vector{inside, inside, inside} :
                operation == BooleanOperation::Intersect ? std::vector{inside, outside, outside} :
                reversed ? std::vector{outside, outside, inside} :
                           std::vector{outside, inside, outside};
            require(classify_body_points(reloaded->model, faces, samples, {}, &error) == expected,
                    "The joined Boolean kept the wrong material: " + error);
            const Vec3 corner = pose({.125, 5. / 24, .875});
            require(std::count_if(reloaded->model.vertices.begin(), reloaded->model.vertices.end(),
                                  [&](const Vertex &vertex) {
                                    return length(vertex.position - corner) < 1e-12;
                                  }) == 1,
                    "The floor and wall created separate vertices at a shared corner");
            if (!reversed && operation == BooleanOperation::Intersect) {
              check_slanted_recuts(reloaded->model, pose, surface == &weighted ? surface : nullptr);
            }
          }
        }
      }
    }
  }
  const auto check_trimmed_support_tangent = [&]() {
    RationalBSplineSurface data{2,1,{0,0,0,1,1,1},{0,0,1,1},3,2,{},{}};
    for (double v : {0., 1.}) {
      data.poles.insert(data.poles.end(), {{0,v,1}, {.5,v,0}, {1,v,1}});
    }
    data.weights.assign(data.poles.size(), 1);
    Model initial;
    const auto roof = append_test_spline_roof(initial, {0,0,-1}, {1,1,0}, data);
    const auto crop = append_body(initial, {-.25,-.25,-2}, {.375,1.25,2}, false);
    const auto cropped = boolean_analytic_face_groups(
        initial, roof, crop, BooleanOperation::Intersect, {}, &error);
    require(cropped && cropped->shells.size() == 1, "Could not crop the tangent off the roof: " + error);
    const auto stored = encode(cropped->model, {});
    const auto restored = decode(stored.data(), stored.size(), &error);
    require(bool(restored), "Cropped roof did not reopen: " + error);
    Model input = restored->model;
    const auto patch = std::find_if(input.faces.begin(), input.faces.end(), [&](const Face &face) {
      return surface(input, face.surface)->kind == SurfaceKind::BSpline;
    });
    require(patch != input.faces.end(), "The crop lost its spline roof");
    const Id patch_id = patch->id;
    const auto tool = append_body(input, {.125,-.5,-2.5}, {.875,1.5,.5}, false);
    std::vector<Id> tool_faces;
    for (const auto &region : tool) tool_faces.push_back(region.face);
    const Pose skew = [](Vec3 p) { return Vec3{p.x,p.y,p.z+p.x}; };
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array material{
        std::vector{State::Inside, State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Outside, State::Inside, State::Outside},
        std::vector{State::Inside, State::Inside, State::Outside, State::Outside, State::Outside}};
    for (Pose pose : {identity, skew}) {
      Model posed = input;
      pose_spline_test_model(posed, pose);
      const auto before = encode(posed, {});
      const auto section = build_spline_plane_section_curves(
          *surface(posed, face(posed, patch_id)->surface), *roof[1].domain,
          *surface(posed, face(posed, tool[1].face)->surface));
      require(section.discovery.status == SplinePlaneStatus::Complete &&
                  section.curves.size() == 1 && section.curves.front().tangent,
              "The cropped roof lost its underlying tangent curve");
      const auto graph = build_spline_plane_face_graph(
          posed, patch_id, tool[1].face, *roof[1].domain, {}, &error);
      require(graph && graph->cuts.empty() && graph->partitions.empty() &&
                  graph->model.vertices.size() == posed.vertices.size(),
              "A trimmed-away support tangency generated native cuts: " + error);
      const std::array queries{pose({.0625,.5,0}), pose({.25,.5,.5625}), pose({.625,.5,0}),
                               pose({.25,.5,0}), pose({1.25,.5,0})};
      for (size_t i = 0; i < operations.size(); ++i) {
        const auto result = boolean_bodies_result(
            posed, cropped->shells.front(), tool_faces, operations[i]);
        require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
                "A removed support tangency blocked the Boolean: " + result.message);
        const auto bytes = encode(*result.model, {});
        const auto reopened = decode(bytes.data(), bytes.size(), &error);
        require(bool(reopened), "The cropped tangent Boolean did not reopen: " + error);
        const Model &model = reopened->model;
        std::vector<Id> faces;
        for (const Face &face : model.faces) faces.push_back(face.id);
        const auto assembled = assemble_native_faces(model, faces, true, &error);
        require(assembled && assembled->shells.size() == 1 &&
                    classify_body_points(model, faces, queries, {}, &error) == material[i],
                "The cropped tangent Boolean kept the wrong material: " + error);
        check_closed_display(model);
      }
      require(encode(posed, {}) == before, "A trimmed support tangent changed its operands");
    }

    // The tangent line can cross both trims in disjoint intervals. A shared
    // endpoint or a shared interval still needs a real contact decision.
    for (double first_y : {.375, .5, .625}) {
      Model pair;
      const auto strip = append_test_spline_roof(pair, {0,0,-1}, {1,.5,0}, data);
      const auto plane = append_body(pair, {.125,first_y,-2.5}, {.875,1.5,.5}, false);
      const auto before = encode(pair, {});
      const auto graph = build_spline_plane_face_graph(
          pair, strip[1].face, plane[1].face, *strip[1].domain, {}, &error);
      if (first_y > .5) {
        require(graph && graph->cuts.empty() && graph->partitions.empty(),
                "Two disjoint intervals on one tangent support produced a cut: " + error);
      }
      else {
        require(!graph && error.find("Tangent spline sections need a contact decision") != std::string::npos,
                "A shared point or interval was discarded as a support-only contact: " + error);
      }
      require(encode(pair, {}) == before, "Support tangency discovery changed the face pair");
    }
  };
  check_trimmed_support_tangent();

  const auto check_external_tangents = [&](bool weighted) {
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array material{
        std::vector{State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Outside},
        std::vector{State::Inside, State::Outside, State::Outside}};
    for (int fixed : {0, 1}) {
      RationalBSplineSurface data;
      data.u_degree = fixed == 0 ? 2 : 1;
      data.v_degree = fixed == 1 ? 2 : 1;
      data.u_count = data.u_degree + 1;
      data.v_count = data.v_degree + 1;
      data.u_knots.assign(data.u_count, 0);
      data.u_knots.insert(data.u_knots.end(), data.u_count, 1);
      data.v_knots.assign(data.v_count, 0);
      data.v_knots.insert(data.v_knots.end(), data.v_count, 1);
      const std::array weighted_positions{0., .25, 1.};
      const std::array weighted_heights{.25, 1.375, .75};
      for (size_t j = 0; j < data.v_count; ++j) {
        for (size_t i = 0; i < data.u_count; ++i) {
          const size_t across = fixed == 0 ? i : j;
          Vec3 pole{double(i) / data.u_degree, double(j) / data.v_degree,
                    across == 1 ? 1.5 : .5};
          if (weighted) {
            pole[fixed] = weighted_positions[across];
            pole.z = weighted_heights[across];
          }
          data.poles.push_back(pole);
          data.weights.push_back(weighted ? double(across + 1) : 1);
        }
      }
      Model roof_model;
      const auto roof = append_test_spline_roof(roof_model, {0,0,-1}, {1,1,0}, data);
      std::vector<Id> roof_faces;
      for (const auto &region : roof) roof_faces.push_back(region.face);
      if (weighted && fixed == 0) {
        // After the tilt, the section at x = 1/8 cannot be represented exactly
        // on the wall's plane. Only discard it when the finite wall is clear.
        for (double bottom : {.875, .625}) {
          Model source = roof_model;
          const auto wall = append_body(source, {.125,-.25,bottom}, {.875,1.25,2}, false);
          pose_spline_test_model(source, tilt);
          const auto before = encode(source, {});
          const auto graph = build_spline_plane_face_graph(
              source, roof[1].face, wall[4].face, *roof[1].domain, {}, &error);
          if (bottom == .875) {
            require(graph && graph->cuts.empty() && graph->partitions.empty(),
                    "An unrepresentable section outside the wall blocked the pair: " + error);
          }
          else {
            require(graph && graph->cuts.size() == 1 && graph->cuts.front().uses.size() == 2,
                    "A rounded section reaching the wall did not produce a shared cut: " + error);
            const Edge &edge = *blender::solid::edge(graph->model, graph->cuts.front().edge);
            const Curve &curve = *blender::solid::curve(graph->model, edge.curve);
            require(edge.start == 0 && edge.end == 1 &&
                        length(evaluate(curve, .5) - tilt({.125,.5,53. / 80})) < 1e-9,
                    "The rounded wall cut lost its full trim or geometric position");
          }
          require(encode(source, {}) == before, "The plane trim clearance check changed its source");
        }
        const Pose skew = [](Vec3 p) { return Vec3{p.x + 3*p.z, p.y + 5*p.z, 2*p.y + 17*p.z}; };
        for (double bottom : {2.1875, 1.34375, 1.375, 1.40625}) {
          Model source = roof_model;
          const auto tool = append_body(source, {.125,.75,bottom}, {.875,2.75,4.1875},
                                        false, false, {}, 0, -.75);
          pose_spline_test_model(source, skew);
          const auto before = encode(source, {});
          const auto graph = build_spline_plane_face_graph(
              source, roof[1].face, tool[4].face, *roof[1].domain, {}, &error);
          if (bottom == 2.1875) {
            require(graph && graph->cuts.empty() && graph->partitions.empty(),
                    "A section outside a slanted face was not excluded: " + error);
            const auto sections = build_spline_plane_section_curves(
                *surface(source, face(source, roof[1].face)->surface), *roof[1].domain,
                *surface(source, face(source, tool[4].face)->surface));
            require(sections.curves.size() == 1, "The fixture needs one rounded support section");
            const auto &section = sections.curves.front();
            const auto box = bound_curve(section.spatial, section.interval[0], section.interval[1]);
            // The whole projected section box overlaps the wall's slanted
            // bottom edge. Only smaller enclosures can certify clearance.
            const double y = 2.41015625;
            const Vec3 border = skew({.125, y, bottom - .75*y});
            require(box && box->min.y < border.y && border.y < box->max.y &&
                        box->min.z < border.z && border.z < box->max.z,
                    "The fixture stopped exercising subdivision of the section enclosure");
            std::vector<Id> tool_faces;
            for (const auto &region : tool) tool_faces.push_back(region.face);
            for (const auto operation : operations) {
              const auto result = boolean_bodies_result(source, roof_faces, tool_faces, operation);
              const size_t faces = operation == BooleanOperation::Union ? 12 :
                                   operation == BooleanOperation::Subtract ? 6 : 0;
              require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                          result.model->faces.size() == faces,
                      "Slanted trim clearance returned the wrong Boolean result: " + result.message);
              if (faces) check_closed_display(*result.model);
            }
          }
          else {
            const auto expect_trim = [&](const IntersectionGraphResult &cut,
                                         double start,
                                         Vec3 point) {
              require(cut.cuts.size() == 1 && cut.cuts.front().uses.size() == 2,
                      "Expected one shared cut on the slanted wall");
              const Edge &edge = *blender::solid::edge(cut.model, cut.cuts.front().edge);
              require(edge.start == start && edge.end == 1 &&
                          length(vertex(cut.model, edge.vertices[0])->position - point) < 1e-12,
                      "The slanted wall cut kept the wrong part of the original section");
            };
            require(bool(graph), "The slanted rim lost its exact rational crossing: " + error);
            const double start = (320 * bottom - 212) / 240;
            expect_trim(*graph, start, skew({.125, start, 53. / 80}));
            const auto opposite = build_spline_plane_face_graph(
                source, roof[1].face, tool[5].face, *roof[1].domain, {}, &error);
            require(bool(opposite), "A contact outside the opposite rim blocked its cut: " + error);
            expect_trim(*opposite, .75, skew({.875, .75, 149. / 176}));

            std::vector<Id> tool_faces;
            for (const auto &region : tool) tool_faces.push_back(region.face);
            const std::array samples{skew({.1875,.9375,.71875}), skew({.0625,.5,0}),
                                     skew({.5,1.25,1})};
            for (const auto operation : operations) {
              if (bottom != 1.375 && operation != BooleanOperation::Intersect) {
                continue;
              }
              const auto result = boolean_bodies_result(source, roof_faces, tool_faces, operation);
              require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
                      "Could not construct the curved slanted Boolean: " + result.message);
              const auto bytes = encode(*result.model, {});
              const auto restored = decode(bytes.data(), bytes.size(), &error);
              require(restored && encode(restored->model, {}) == bytes,
                      "Curved slanted Boolean failed to reopen: " + error);
              std::vector<Id> output_faces;
              for (const Face &face : restored->model.faces) output_faces.push_back(face.id);
              const auto expected = operation == BooleanOperation::Union ?
                  std::vector{State::Inside, State::Inside, State::Inside} :
                  operation == BooleanOperation::Intersect ?
                      std::vector{State::Inside, State::Outside, State::Outside} :
                      std::vector{State::Outside, State::Inside, State::Outside};
              require(classify_body_points(restored->model, output_faces, samples, {}, &error) == expected,
                      "Curved slanted Boolean kept the wrong material: " + error);
              check_closed_display(restored->model);
              if (bottom == 1.375 && operation == BooleanOperation::Intersect) {
                // The sideways and horizontal planes hit the same algebraic
                // point of the saved trim. The first plane fixes a directly
                // represented parameter and still needs a rounded companion.
                const double transverse = (19. - std::sqrt(201.)) / 32.;
                const Vec3 algebraic = skew({transverse,.875,.71875});
                const std::array lower{Vec3{.15625,-.125,-1}, Vec3{-.25,.875,-1},
                                       Vec3{-.25,-.125,.71875}};
                const std::array junctions{Vec3{1051. / 448, 6061. / 1344, 18989. / 1344},
                                           algebraic, algebraic};
                const std::array removed{Vec3{.140625,.984375,.6875},
                                         Vec3{.1875,.84375,.765625},
                                         Vec3{.15625,.9375,.703125}};
                for (size_t axis = 0; axis < lower.size(); ++axis) {
                  Model input = restored->model;
                  const Id first_tool = input.next_id;
                  const auto next = append_body(input, lower[axis], {.75,1.5,3}, false);
                  pose_spline_test_model(input, skew, first_tool);
                  std::vector<Id> next_faces;
                  for (const auto &part : next) next_faces.push_back(part.face);
                  const auto saved = encode(input, {});
                  const auto recut = boolean_bodies_result(
                      input, output_faces, next_faces, BooleanOperation::Intersect);
                  require(recut.succeeded() && recut.diagnostics.path == BooleanPath::AnalyticRegions &&
                              encode(input, {}) == saved,
                          "Could not recut the reopened curved rim: " + recut.message);
                  const auto packed = encode(*recut.model, {});
                  const auto reopened = decode(packed.data(), packed.size(), &error);
                  require(reopened && encode(reopened->model, {}) == packed,
                          "Recut across the curved rim failed to reopen: " + error);
                  const Vec3 junction = junctions[axis];
                  require(std::count_if(reopened->model.vertices.begin(),
                                        reopened->model.vertices.end(),
                                        [&](const Vertex &v) {
                                          return length(v.position - junction) < 1e-12;
                                        }) == 1,
                          "The reopened recut lost the one shared rim junction");
                  std::vector<Id> recut_faces;
                  for (const Face &face : reopened->model.faces) recut_faces.push_back(face.id);
                  const std::array queries{skew({.1875,.9375,.734375}), skew(removed[axis])};
                  require(classify_body_points(reopened->model, recut_faces, queries, {}, &error) ==
                              std::vector{State::Inside, State::Outside},
                          "The recut kept the wrong side of the shared rim: " + error);
                  check_closed_display(reopened->model);
                }

                Model prior = restored->model;
                for (double x : {.140625, .15625, .171875, .1875}) {
                  Model input = prior;
                  std::vector<Id> prior_faces, next_faces;
                  for (const auto &part : prior.faces) prior_faces.push_back(part.id);
                  const Id first_tool = input.next_id;
                  const auto next = append_body(input, {x,-.125,-1}, {.75,1.5,3}, false);
                  pose_spline_test_model(input, skew, first_tool);
                  for (const auto &part : next) next_faces.push_back(part.face);
                  const auto before = encode(input, {});
                  const std::array queries{skew({.1953125,.9375,.734375}),
                                           skew({x-.00390625,.9375,.6875}),
                                           skew({.5,1.25,.5})};
                  const auto verify = [&](std::span<const Id> first,
                                          std::span<const Id> second,
                                          BooleanOperation operation,
                                          const std::vector<State> &expected) {
                    const auto recut = boolean_bodies_result(input, first, second, operation);
                    require(recut.succeeded() && recut.diagnostics.path == BooleanPath::AnalyticRegions &&
                                encode(input, {}) == before,
                            "The repeated-face recut failed at " + std::to_string(x) +
                                ": " + recut.message);
                    const auto bytes = encode(*recut.model, {});
                    auto reopened = decode(bytes.data(), bytes.size(), &error);
                    require(reopened && encode(reopened->model, {}) == bytes,
                            "Could not reopen the repeated-face recut: " + error);
                    std::vector<Id> recut_faces;
                    for (const auto &part : reopened->model.faces) recut_faces.push_back(part.id);
                    require(classify_body_points(reopened->model, recut_faces, queries, {}, &error) ==
                                expected,
                            "The repeated-face recut kept the wrong material: " + error);
                    check_closed_display(reopened->model);
                    return std::move(reopened->model);
                  };
                  prior = verify(prior_faces, next_faces, BooleanOperation::Intersect,
                                 {State::Inside, State::Outside, State::Outside});
                  if (x == .15625) {
                    verify(next_faces, prior_faces, BooleanOperation::Intersect,
                           {State::Inside, State::Outside, State::Outside});
                    verify(prior_faces, next_faces, BooleanOperation::Union,
                           {State::Inside, State::Inside, State::Inside});
                    verify(next_faces, prior_faces, BooleanOperation::Union,
                           {State::Inside, State::Inside, State::Inside});
                    verify(prior_faces, next_faces, BooleanOperation::Subtract,
                           {State::Outside, State::Inside, State::Outside});
                    verify(next_faces, prior_faces, BooleanOperation::Subtract,
                           {State::Outside, State::Outside, State::Inside});
                  }
                }
              }
            }

            if (bottom == 1.375) {
              auto discovered = detail::collect_spline_plane_face_cuts(
                  source, roof[1].face, tool[4].face, *roof[1].domain, {}, 65536, 131072);
              RoundedIsolineRoot *witness = nullptr;
              for (auto &event : discovered.events) {
                for (auto &attachment : event.attachments) {
                  if (attachment.rounded_line_spline && attachment.rounded_line_spline->isoline_root) {
                    require(!witness, "Expected one exact rational contact");
                    witness = &*attachment.rounded_line_spline->isoline_root;
                  }
                }
              }
              require(witness && witness->lower == 19. / 20 &&
                          witness->upper == std::nextafter(witness->lower, INFINITY),
                      "The slanted wall lost the original rational root bracket");
              witness->upper = std::nextafter(witness->upper, INFINITY);
              require(!reconcile_intersection_events(source, discovered.events, 1e-9, &error) &&
                          error.find("lacks an exact line contact") != std::string::npos,
                      "The graph accepted a changed original root bracket: " + error);
            }
          }
          require(encode(source, {}) == before, "The outline clearance check changed its source");
        }
      }
      for (bool short_contact : {false, true}) {
        Model source = roof_model;
        Vec3 low{.125,.125,1}, high{.875,.875,2};
        low[1 - fixed] = short_contact ? .25 : -.25;
        high[1 - fixed] = short_contact ? .75 : 1.25;
        const auto box = append_body(source, low, high, false);
        std::vector<Id> box_faces;
        for (const auto &region : box) box_faces.push_back(region.face);
        for (Pose pose : {identity, tilt}) {
          Model posed = source;
          pose_spline_test_model(posed, pose);
          const auto before = encode(posed, {});
          const auto graph = build_spline_plane_face_graph(
              posed, roof[1].face, box[0].face, *roof[1].domain, {}, &error);
          require(graph && graph->cuts.empty() && graph->partitions.empty() &&
                      graph->model.vertices.size() == posed.vertices.size(),
                  "External line contact made a crossing cut or welded vertices: " + error);
          const std::array queries{pose({.5,.5,0}), pose({.5,.5,1.5}), pose({.5,.5,2.5})};
          for (size_t i = 0; i < operations.size(); ++i) {
            const auto result = boolean_bodies_result(posed, roof_faces, box_faces, operations[i]);
            require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
                    "External spline/plane tangency Boolean failed: " + result.message);
            const auto bytes = encode(*result.model, {});
            const auto reopened = decode(bytes.data(), bytes.size(), &error);
            require(bool(reopened), "The tangent Boolean did not reopen: " + error);
            const Model &model = reopened->model;
            if (operations[i] == BooleanOperation::Intersect) {
              require(result.status == BooleanStatus::Empty && model.faces.empty() &&
                          model.edges.empty() && model.vertices.empty(),
                      "An external contact line became intersection material");
              continue;
            }
            std::vector<Id> faces;
            for (const Face &face : model.faces) faces.push_back(face.id);
            const auto assembled = assemble_native_faces(model, faces, true, &error);
            const size_t shells = operations[i] == BooleanOperation::Union ? 2 : 1;
            require(assembled && assembled->shells.size() == shells && faces.size() == 6 * shells &&
                        classify_body_points(model, faces, queries, {}, &error) == material[i],
                    "External line contact lost material or joined the solids: " + error);
            check_closed_display(model);
          }
          require(encode(posed, {}) == before, "External line contact changed its operands");
        }
      }
    }

  };
  check_external_tangents(false);
  check_external_tangents(true);

  const auto check_overlapping_tangents = [&](bool with_knot, bool weighted = false) {
    RationalBSplineSurface valley{2,1,{0,0,0,1,1,1},{0,0,1,1},3,2,{},{}};
    if (with_knot) {
      valley.v_knots.insert(valley.v_knots.begin() + 2, .5);
      ++valley.v_count;
    }
    for (size_t j = 0; j < valley.v_count; ++j) {
      const double v = valley.v_knots[j + 1];
      if (weighted) {
        valley.poles.insert(valley.poles.end(), {{0,v,1.25},{.25,v,.125},{1,v,.75}});
        valley.weights.insert(valley.weights.end(), {1,2,3});
      }
      else {
        const double lift = !with_knot || v == 0 ? .5 : v == .5 ? .75 : .625;
        valley.poles.insert(valley.poles.end(), {{0,v,.5+lift},{.5,v,.5-lift},{1,v,.5+lift}});
        valley.weights.insert(valley.weights.end(), {1,1,1});
      }
    }
    Model roof_model;
    const auto roof = append_test_spline_roof(roof_model, {0,0,-1}, {1,1,0}, valley);
    std::vector<Id> roof_faces;
    for (const auto &region : roof) roof_faces.push_back(region.face);
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array material{
        std::vector{State::Inside, State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Inside, State::Outside, State::Outside, State::Outside, State::Outside}};
    for (bool narrow : {false, true}) {
      Model source = roof_model;
      const auto box = append_body(source, {-.5,narrow ? .25 : -.25,.5},
                                  {1.5,narrow ? .75 : 1.25,2}, false);
      std::vector<Id> box_faces;
      for (const auto &region : box) box_faces.push_back(region.face);
      for (Pose pose : {identity, tilt}) {
        Model posed = source;
        pose_spline_test_model(posed, pose);
        const auto before = encode(posed, {});
        const auto graph = build_spline_plane_face_graph(
            posed, roof[1].face, box[0].face, *roof[1].domain, {}, &error);
        require(graph && graph->cuts.size() == 1, "The overlapping tangent lost its cut: " + error);
        const Edge &cut = *edge(graph->model, graph->cuts.front().edge);
        const auto &cut_curve = *curve(graph->model, cut.curve);
        require(cut_curve.spline && cut_curve.spline->knots == valley.v_knots,
                "The contact cut lost the source spline's knot vector");
        const Vec3 a = pose({.5,narrow ? .25 : 0,.5}), b = pose({.5,narrow ? .75 : 1,.5});
        require(vertex(graph->model, cut.vertices[0])->position == a &&
                    vertex(graph->model, cut.vertices[1])->position == b,
                "Clipping shifted the endpoints of the tangent cut");
        const std::array queries{pose({.5,.5,0}), pose({.5,.5,1.25}), pose({.125,.5,.625}),
                                 pose({.875,.5,.625}), pose({2,.5,0})};
        for (size_t i = 0; i < operations.size(); ++i) {
          const auto result = boolean_bodies_result(posed, roof_faces, box_faces, operations[i]);
          require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
                  "Overlapping tangent Boolean failed: " + result.message);
          const auto bytes = encode(*result.model, {});
          const auto reopened = decode(bytes.data(), bytes.size(), &error);
          require(bool(reopened), "Overlapping tangent result did not reopen: " + error);
          const Model &model = reopened->model;
          std::vector<Id> faces;
          for (const Face &face : model.faces) faces.push_back(face.id);
          const auto assembled = assemble_native_faces(model, faces, true, &error);
          const size_t shells = operations[i] == BooleanOperation::Intersect ? 2 : 1;
          require(assembled && assembled->shells.size() == shells &&
                      classify_body_points(model, faces, queries, {}, &error) == material[i],
                  "Overlapping tangency lost material or closed shells: " + error);
          if (shells == 2) {
            std::vector<const Edge *> contacts;
            for (const Edge &edge : model.edges) {
              if (vertex(model, edge.vertices[0])->position == a &&
                  vertex(model, edge.vertices[1])->position == b)
              {
                contacts.push_back(&edge);
              }
            }
            require(contacts.size() == 2 && contacts[0]->curve == contacts[1]->curve &&
                        contacts[0]->start == cut.start && contacts[0]->end == cut.end &&
                        contacts[1]->start == cut.start && contacts[1]->end == cut.end &&
                        contacts[0]->vertices[0] != contacts[1]->vertices[0] &&
                        contacts[0]->vertices[1] != contacts[1]->vertices[1],
                    "Touching shells did not keep independent edges on the exact same curve");
            const auto &native = *curve(model, contacts[0]->curve);
            require(native.spline && native.spline->knots == valley.v_knots &&
                        evaluate(native, std::midpoint(cut.start, cut.end)) == pose({.5,.5,.5}),
                    "The duplicated contact edge changed its native curve");
          }
          check_closed_display(model);
        }
        require(encode(posed, {}) == before, "Overlapping tangency changed its operands");
      }
    }
    if (with_knot) {
      // The first control row has opposite curvature, outside the cropped
      // chart. Only the rows supporting the active span determine its side.
      for (size_t i = 0; i < valley.u_count; ++i) valley.poles[i].z = 1 - valley.poles[i].z;
      Model cropped;
      const auto patch = append_test_spline_roof(cropped, {0,.625,-1}, {1,1,0}, valley);
      const auto plane = append_body(cropped, {-.5,.5,.5}, {1.5,1.25,2}, false);
      const SurfaceDomain chart{{0,.625},{1,1}};
      const auto graph = build_spline_plane_face_graph(
          cropped, patch[1].face, plane[0].face, chart, {}, &error);
      require(graph && graph->cuts.size() == 1,
              "An inactive control row changed the side of a trimmed tangent: " + error);
      const Edge &cut = *edge(graph->model, graph->cuts.front().edge);
      require(cut.start == .625 && cut.end == 1 &&
                  curve(graph->model, cut.curve)->spline->knots == valley.v_knots,
              "The trimmed tangent lost its native interval or knots");
    }
  };
  check_overlapping_tangents(false);
  check_overlapping_tangents(true);
  check_overlapping_tangents(false, true);

  const auto check_split_rim = [&](Model source, std::span<const Id> source_faces) {
    const auto cap = std::find_if(source.faces.begin(), source.faces.end(),
                                  [](const Face &face) { return face.holes.size() == 1; });
    require(cap != source.faces.end(), "The saved cap did not have a hole to split");
    const Id cap_surface = cap->surface;
    // Keep x+y >= 1/8. The plane passes through the hole's other end,
    // leaving two separate areas on the cap in the intersection.
    const auto cutter = append_body(source, {-1,.125,-4}, {1,4.125,4}, false, false, {}, -1);
    std::vector<Id> cutter_faces;
    for (const auto &region : cutter) cutter_faces.push_back(region.face);
    for (Pose pose : {+identity, +tilt}) {
      Model input = source;
      pose_spline_test_model(input, pose);
      const auto before = encode(input, {});
      for (const auto operation : {BooleanOperation::Union, BooleanOperation::Intersect,
                                   BooleanOperation::Subtract}) {
        const auto result = boolean_bodies_result(input, source_faces, cutter_faces, operation);
        require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
                "An angled cut through the hole's second rim point failed: " + result.message);
        const auto bytes = encode(*result.model, {});
        const auto reopened = decode(bytes.data(), bytes.size(), &error);
        require(bool(reopened), "The split cap did not reopen: " + error);
        const Model &model = reopened->model;
        const auto left = operation == BooleanOperation::Intersect ? State::Outside : State::Inside;
        const auto right = operation == BooleanOperation::Subtract ? State::Outside : State::Inside;
        require(classify_body_point(model, pose({0,0,0}), {}, &error) == left &&
                    classify_body_point(model, pose({.5,.75,0}), {}, &error) == right,
                "The split cap retained the wrong material: " + error);
        const auto cap_count = std::count_if(model.faces.begin(), model.faces.end(),
            [&](const Face &face) { return face.surface == cap_surface && face.holes.empty(); });
        require(cap_count == (operation == BooleanOperation::Intersect ? 2 : 1),
                "The split cap lost one of its simple face patches");
        const auto count_at = [&](Vec3 point) {
          return std::count_if(model.vertices.begin(), model.vertices.end(),
                              [&](const Vertex &vertex) { return vertex.position == pose(point); });
        };
        require(count_at({0,.125,.875}) == 1 &&
                    count_at({.5,.375,1}) == (operation == BooleanOperation::Intersect ? 1 : 0),
                "The split cap lost or duplicated a rim point");
        std::vector<Id> faces;
        for (const Face &face : model.faces) faces.push_back(face.id);
        const auto assembled = assemble_native_faces(model, faces, true, &error);
        require(assembled && assembled->shells.size() == 1,
                "The split cap did not form a single closed solid: " + error);
        check_closed_display(model);
      }
      require(encode(input, {}) == before, "The split cap operation changed its operands");
    }
  };
  const auto check_rim_cut = [&](Model source, std::span<const Id> source_faces) {
    const auto crop = append_body(source, {.75,-1.25,-3}, {2,2.25,2.5}, false);
    std::vector<Id> crop_faces;
    for (const auto &part : crop) crop_faces.push_back(part.face);
    for (Pose pose : {+identity, +tilt}) {
      Model input = source;
      pose_spline_test_model(input, pose);
      const auto before = encode(input, {});
      for (const auto operation : {BooleanOperation::Union, BooleanOperation::Intersect,
                                   BooleanOperation::Subtract}) {
        const auto result = boolean_bodies_result(input, source_faces, crop_faces, operation);
        require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
                "A cut bringing a hole to the face rim failed: " + result.message);
        const auto bytes = encode(*result.model, {});
        const auto reopened = decode(bytes.data(), bytes.size(), &error);
        require(bool(reopened), "The rim cut did not reopen: " + error);
        const Model &model = reopened->model;
        const auto left = operation == BooleanOperation::Intersect ? State::Outside : State::Inside;
        const auto right = operation == BooleanOperation::Subtract ? State::Outside : State::Inside;
        require(classify_body_point(model, pose({.5,.5,0}), {}, &error) == left &&
                    classify_body_point(model, pose({1.25,.5,0}), {}, &error) == right,
                "The saved rim cut retained the wrong material: " + error);
        std::vector<Id> faces;
        size_t contacts = 0;
        for (const Face &face : model.faces) {
          faces.push_back(face.id);
          if (face.holes.empty()) continue;
          std::set<Id> outer_vertices;
          for (const Coedge &use : face.outer) {
            outer_vertices.insert(edge(model, use.edge)->vertices[use.reversed ? 1 : 0]);
          }
          for (const auto &hole : face.holes) {
            for (const Coedge &use : hole) {
              const Id id = edge(model, use.edge)->vertices[use.reversed ? 1 : 0];
              if (!outer_vertices.contains(id)) continue;
              require(vertex(model, id)->position == pose({.5,.375,1}),
                      "The saved hole met the rim at the wrong point");
              ++contacts;
            }
          }
        }
        const auto assembled = assemble_native_faces(model, faces, true, &error);
        require(contacts == (operation == BooleanOperation::Intersect ? 0 : 1) &&
                    assembled && assembled->shells.size() == 1,
                "The rim cut did not preserve a closed solid with the expected contact: " + error);
        check_closed_display(model);
        if (operation == BooleanOperation::Subtract && pose == identity) {
          check_split_rim(model, faces);
        }
      }
      require(encode(input, {}) == before, "The rim cut changed its operands");
    }
  };

  const auto check_straight_tangent = [&](Model input, std::span<const Id> source_faces,
                                          Id roof, Id saved_trim, bool keeps_upper) {
    const auto tool = append_body(input, {-.75,.375,-2.5}, {1.75,1.75,2}, false);
    std::vector<Id> tool_faces;
    for (const auto &region : tool) tool_faces.push_back(region.face);
    const double lower_z = keeps_upper ? 1.00390625 : 0;
    const double upper_z = keeps_upper ? 1.125 : .5;
    const std::array queries{Vec3{.125,.3125,lower_z}, Vec3{.875,.3125,lower_z},
                             Vec3{.5,.75,upper_z}, Vec3{1.25,.75,.5}, Vec3{.5,2,0}};
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array material{
        std::vector{State::Inside, State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Outside, State::Outside},
        std::vector{State::Inside, State::Inside, State::Outside, State::Outside, State::Outside}};
    for (Pose pose : {+identity, +tilt}) {
      Model posed = input;
      pose_spline_test_model(posed, pose);
      const auto before = encode(posed, {});
      const auto graph = build_spline_plane_face_graph(
          posed, roof, tool[2].face, *quadratic_body[1].domain, {}, &error);
      require(graph && graph->cuts.size() == (keeps_upper ? 2 : 0),
              "A straight tangent clipped the wrong number of intervals: " + error);
      const auto split = std::find_if(graph->partitions.begin(), graph->partitions.end(),
                                      [&](const auto &part) { return part.source == saved_trim; });
      const Vec3 point = pose({.5,.375,1});
      if (keeps_upper) {
        require(split != graph->partitions.end() && split->edges.size() == 2,
                "The straight tangent did not split the saved trim once");
        const Edge &a = *edge(graph->model, split->edges[0]);
        const Edge &b = *edge(graph->model, split->edges[1]);
        require(a.start == 3 && a.end == 2 && b.start == 2 && b.end == 1 &&
                    a.vertices[1] == b.vertices[0] &&
                    vertex(graph->model, a.vertices[1])->position == point,
                "The straight tangent lost the old trim parameters or exact point");
      }
      else {
        require(graph->partitions.empty(), "A touch outside the face created a trim split");
      }
      auto posed_queries = queries;
      for (Vec3 &query : posed_queries) query = pose(query);
      for (size_t i = 0; i < operations.size(); ++i) {
        const auto result = boolean_bodies_result(posed, source_faces, tool_faces, operations[i]);
        require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
                "Straight tangent Boolean failed: " + result.message);
        const auto bytes = encode(*result.model, {});
        const auto reopened = decode(bytes.data(), bytes.size(), &error);
        require(bool(reopened), "Straight tangent Boolean did not reopen: " + error);
        const Model &model = reopened->model;
        std::vector<Id> faces;
        for (const Face &face : model.faces) faces.push_back(face.id);
        const auto assembled = assemble_native_faces(model, faces, true, &error);
        const size_t shells = keeps_upper && operations[i] == BooleanOperation::Subtract ? 2 : 1;
        require(assembled && assembled->shells.size() == shells &&
                    classify_body_points(model, faces, posed_queries, {}, &error) == material[i] &&
                    std::count_if(model.vertices.begin(), model.vertices.end(),
                                  [&](const Vertex &v) { return v.position == point; }) == shells,
                "The reopened straight tangent result lost material or topology: " + error);
        check_closed_display(model);
      }
      require(encode(posed, {}) == before, "The straight tangent changed its operands");
    }
  };

  const auto check_repeated_curved_cut = [&](Model first, std::span<const Id> first_faces,
                                             bool keeps_upper) {
    const auto roof = std::find_if(first.faces.begin(), first.faces.end(), [&](const Face &f) {
      return surface(first, f.surface)->kind == SurfaceKind::BSpline;
    });
    require(roof != first.faces.end(), "The first parabolic cut lost its spline roof");
    const Id roof_id = roof->id;
    const auto border = std::find_if(roof->outer.begin(), roof->outer.end(), [](const Coedge &use) {
      return use.parameter_curve && use.parameter_curve->kind == CurveKind::BSpline;
    });
    require(border != roof->outer.end(), "The first parabolic cut lost its stored curved trim");
    const Id border_edge = border->edge, border_curve = edge(first, border_edge)->curve;

    // Give the previous trim the parameter s = 3 - 2*t, including every
    // occurrence on the roof and its adjoining plane. Geometry stays fixed.
    const auto reverse_parameter = [](Curve curve) {
      auto spline = std::make_shared<RationalBSplineCurve>(*curve.spline);
      for (double &knot : spline->knots) knot = 3 - 2 * knot;
      std::reverse(spline->knots.begin(), spline->knots.end());
      std::reverse(spline->poles.begin(), spline->poles.end());
      std::reverse(spline->weights.begin(), spline->weights.end());
      curve.spline = std::move(spline);
      return curve;
    };
    for (Curve &curve : first.curves) {
      if (curve.id == border_curve) curve = reverse_parameter(curve);
    }
    for (Edge &edge : first.edges) {
      if (edge.id == border_edge) {
        edge.start = 3 - 2 * edge.start;
        edge.end = 3 - 2 * edge.end;
      }
    }
    for (Face &face : first.faces) {
      for (Coedge &use : face.outer) {
        if (use.edge == border_edge) {
          use.parameter_curve = std::make_shared<const Curve>(
              reverse_parameter(*use.parameter_curve));
        }
      }
    }
    require(validate_source(first, &error), "Reparameterized parabolic trim is invalid: " + error);
    check_straight_tangent(first, first_faces, roof_id, border_edge, keeps_upper);
    if (keeps_upper) return;
    auto append_second = [&](Model &m, double top) {
      return append_body(m, {-.75,-.75,-2.5}, {1.75,1.75,top}, false, false, {}, 0, .5);
    };
    Model repeated = first;
    const auto second = append_second(repeated, .828125);
    const auto before = encode(repeated, {});
    const auto graph = build_spline_plane_face_graph(
        repeated, roof_id, second[1].face, *quadratic_body[1].domain, {}, &error);
    require(graph && graph->cuts.size() == 2, "Two parabolic trim crossings failed: " + error);
    const auto partition = std::find_if(graph->partitions.begin(), graph->partitions.end(),
                                        [&](const auto &p) { return p.source == border_edge; });
    require(partition != graph->partitions.end() && partition->edges.size() == 3,
            "The saved trim was not split at both transverse crossings");
    const std::array old_parameters{3., 2.5, 1.5, 1.};
    for (size_t i = 0; i < partition->edges.size(); ++i) {
      const Edge &part = *edge(graph->model, partition->edges[i]);
      require(part.start == old_parameters[i] && part.end == old_parameters[i+1],
              "The second cut changed the saved trim's native parameters");
    }
    for (Vec3 point : {Vec3{.25,.34375,1}, Vec3{.75,.34375,1}}) {
      require(std::count_if(graph->model.vertices.begin(), graph->model.vertices.end(),
                            [&](const Vertex &v) { return v.position == point; }) == 1,
              "A curved crossing did not become one shared native vertex");
    }

    std::vector<Id> second_faces;
    for (const auto &part : second) second_faces.push_back(part.face);
    const std::array ops{BooleanOperation::Union, BooleanOperation::Intersect,
                         BooleanOperation::Subtract};
    const std::array queries{Vec3{.125,.3125,.9921875}, Vec3{.875,.3125,.9921875},
                             Vec3{.5,.75,.5}, Vec3{1.25,.5,0}, Vec3{2,.5,0}};
    const std::array expected{
        std::vector{State::Inside, State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Outside, State::Outside},
        std::vector{State::Inside, State::Inside, State::Outside, State::Outside, State::Outside}};
    for (size_t i = 0; i < ops.size(); ++i) {
      const auto result = boolean_bodies_result(repeated, first_faces, second_faces, ops[i]);
      require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
              "Boolean across two curved trim crossings: " + result.message);
      const auto bytes = encode(*result.model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(bool(reopened), "Second curved cut did not reopen: " + error);
      std::vector<Id> faces;
      for (const Face &face : reopened->model.faces) faces.push_back(face.id);
      const auto assembled = assemble_native_faces(reopened->model, faces, true, &error);
      const size_t expected_shells = ops[i] == BooleanOperation::Subtract ? 2 : 1;
      require(assembled && assembled->shells.size() == expected_shells &&
                  classify_body_points(reopened->model, faces, queries, {}, &error) == expected[i],
              "Second curved cut reopened with the wrong shells or material: " + error);
    }
    require(encode(repeated, {}) == before, "The second curved cut changed its input solids");

    // Both cutters touch the saved trim at u=1/2. The narrow cutter's regions
    // reach its outer border, while the wide cutter encloses both in its face.
    for (const auto &[low_x, high_x] : {std::array{.125, .875}, std::array{-.75, 1.75}}) {
      Model touching = first;
      const auto tool = append_body(touching, {low_x,-.75,-2.5}, {high_x,1.75,.8125},
                                    false, false, {}, 0, .5);
      std::vector<Id> tool_faces;
      for (const auto &part : tool) tool_faces.push_back(part.face);
      const std::array contact_queries{Vec3{.25,.34375,.9921875}, Vec3{.75,.34375,.9921875},
                                       Vec3{.5,.75,.5}, Vec3{.5,1.25,0}, Vec3{.0625,.5,0}};
      const bool inset = low_x < 0;
      const std::array contact_material{
          std::vector{State::Inside, State::Inside, State::Inside, State::Inside, State::Inside},
          std::vector{State::Outside, State::Outside, State::Inside, State::Outside,
                      inset ? State::Inside : State::Outside},
          std::vector{State::Inside, State::Inside, State::Outside, State::Outside,
                      inset ? State::Outside : State::Inside}};
      for (Pose pose : {+identity, +tilt}) {
        Model posed = touching;
        pose_spline_test_model(posed, pose);
        const auto posed_bytes = encode(posed, {});
        const auto tangent = build_spline_plane_face_graph(
            posed, roof_id, tool[1].face, *quadratic_body[1].domain, {}, &error);
        const Vec3 contact = pose({.5,.375,1});
        require(tangent && tangent->cuts.size() == 2 &&
                    std::count_if(tangent->model.vertices.begin(), tangent->model.vertices.end(),
                                  [&](const Vertex &vertex) { return vertex.position == contact; }) == 1,
                "The saved spline and the two new cut fragments need one exact contact: " + error);
        const auto split = std::find_if(tangent->partitions.begin(), tangent->partitions.end(),
                                        [&](const auto &part) { return part.source == border_edge; });
        require(split != tangent->partitions.end() && split->edges.size() == 2 &&
                    edge(tangent->model, split->edges[0])->start == 3 &&
                    edge(tangent->model, split->edges[0])->end == 2 &&
                    edge(tangent->model, split->edges[1])->start == 2 &&
                    edge(tangent->model, split->edges[1])->end == 1,
                "Tangency changed the saved curve's reversed native parameters");

        auto posed_queries = contact_queries;
        for (Vec3 &point : posed_queries) point = pose(point);
        for (size_t i = 0; i < ops.size(); ++i) {
          const auto result = boolean_bodies_result(posed, first_faces, tool_faces, ops[i]);
          require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions,
                  "Chained tangent Boolean failed: " + result.message);
          const auto bytes = encode(*result.model, {});
          const auto reopened = decode(bytes.data(), bytes.size(), &error);
          require(bool(reopened), "Chained tangent Boolean did not reopen: " + error);
          std::vector<Id> faces;
          for (const Face &face : reopened->model.faces) faces.push_back(face.id);
          const auto assembled = assemble_native_faces(reopened->model, faces, true, &error);
          const size_t shells = ops[i] == BooleanOperation::Subtract ? 2 : 1;
          require(assembled && assembled->shells.size() == shells &&
                      classify_body_points(reopened->model, faces, posed_queries, {}, &error) ==
                          contact_material[i],
                  "Chained tangent Boolean reopened with the wrong shells or material: " + error);
          require(std::count_if(reopened->model.vertices.begin(), reopened->model.vertices.end(),
                                [&](const Vertex &vertex) { return vertex.position == contact; }) ==
                      shells,
                  "Chained tangent Boolean changed the exact contact topology");
          if (inset && ops[i] == BooleanOperation::Union) {
            const auto face_with_holes = std::find_if(
                reopened->model.faces.begin(), reopened->model.faces.end(),
                [](const Face &face) { return face.holes.size() == 2; });
            require(face_with_holes != reopened->model.faces.end(),
                    "The wide cutter should keep both touching holes on one plane");
            std::array<std::set<Id>, 2> hole_vertices;
            for (size_t hole = 0; hole < hole_vertices.size(); ++hole) {
              for (const Coedge &use : face_with_holes->holes[hole]) {
                const Edge &border = *edge(reopened->model, use.edge);
                hole_vertices[hole].insert(border.vertices.begin(), border.vertices.end());
              }
            }
            std::vector<Id> shared;
            std::set_intersection(hole_vertices[0].begin(), hole_vertices[0].end(),
                                  hole_vertices[1].begin(), hole_vertices[1].end(),
                                  std::back_inserter(shared));
            require(shared.size() == 1 &&
                        vertex(reopened->model, shared.front())->position == contact,
                    "The two saved holes should share exactly the proved contact vertex");
            const std::array face_queries{pose({.25,.359375,.9921875}),
                                           pose({.75,.359375,.9921875}), pose({.5,1,1.3125})};
            require(classify_face_trim_points(reopened->model, face_with_holes->id,
                                              face_queries, {}, &error) ==
                        std::vector{State::Outside, State::Outside, State::Inside},
                    "The reopened plane lost the holes or their material sides: " + error);
            check_closed_display(reopened->model);
            if (pose == identity) check_rim_cut(reopened->model, faces);
          }
        }
        require(encode(posed, {}) == posed_bytes, "The tangent Boolean changed its input solids");
      }
    }

    // This places the cutter at two irrational trim parameters.
    Model unresolved = first;
    const auto cutter = append_second(unresolved, .83203125);
    const auto source = encode(unresolved, {});
    require(!build_spline_plane_face_graph(unresolved, roof_id, cutter[1].face,
                                           *quadratic_body[1].domain, {}, &error) &&
                error.find("spline border") != std::string::npos &&
                encode(unresolved, {}) == source,
            "An unresolved curved trim contact was published: " + error);
  };

  const auto check_quadratic = [&](const Model &model, Pose pose) {
    const auto before = encode(model, {});
    const Face &roof = *face(model, quadratic_body[1].face);
    const Face &plane = *face(model, quadratic_cutter[1].face);
    const auto &chart = *quadratic_body[1].domain;
    const auto cut = build_spline_plane_face_graph(model, roof.id, plane.id, chart, {}, &error);
    require(cut && cut->cuts.size() == 1 && cut->cuts.front().uses.size() == 2,
            "Parabolic cut did not produce one shared native edge: " + error);
    const Edge &e = *edge(cut->model, cut->cuts.front().edge);
    const Curve &spatial = *curve(cut->model, e.curve);
    const auto map = std::find_if(cut->cuts.front().uses.begin(), cut->cuts.front().uses.end(),
                                  [&](const auto &use) { return use.face == roof.id; });
    require(spatial.spline && spatial.spline->degree == 2 && e.start == 0 && e.end == 1 &&
                evaluate(spatial, .5) == pose({.5,.375,1}) &&
                map != cut->cuts.front().uses.end() && map->use.parameter_curve &&
                map->use.parameter_curve->kind == CurveKind::BSpline &&
                evaluate(*map->use.parameter_curve, 0) == Vec3{0,.25,0} &&
                evaluate(*map->use.parameter_curve, .5) == Vec3{.5,.375,0} &&
                evaluate(*map->use.parameter_curve, 1) == Vec3{1,.25,0},
            "The parabolic cut was flattened in its native parameter map");
    const Surface &s = *surface(model, roof.surface), &p = *surface(model, plane.surface);
    const auto section = build_spline_plane_section_curves(s, chart, p);
    require(section.discovery.status == SplinePlaneStatus::Complete &&
                section.discovery.state == SplinePlaneSectionState::Curved,
            "The parabolic cut did not use the exact curved section proof");
    const auto limited = build_spline_plane_section_curves(s, chart, p, {}, 1e-9, 65536, 5);
    require(limited.discovery.status == SplinePlaneStatus::Limit && limited.curves.empty(),
            "The parabolic cut exceeded its control count but still published");

    const std::array ops{BooleanOperation::Union, BooleanOperation::Intersect,
                         BooleanOperation::Subtract};
    const std::array queries{pose({.5,.75,1.125}), pose({.5,.125,.875}),
                             pose({.5,.75,.5}), pose({.5,2,0})};
    const std::array expected{
        std::vector{State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Outside},
        std::vector{State::Inside, State::Outside, State::Outside, State::Outside}};
    for (size_t i = 0; i < ops.size(); ++i) {
      const auto result = boolean_analytic_face_groups(
          model, quadratic_body, quadratic_cutter, ops[i], {}, &error);
      require(result && result->shells.size() == 1, "Closed parabolic Boolean failed: " + error);
      const auto bytes = encode(result->model, {});
      auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(reopened && classify_body_points(reopened->model, result->shells.front(), queries,
                                               {}, &error) == expected[i],
              "Parabolic Boolean kept the wrong material after reopening: " + error);
      if (ops[i] != BooleanOperation::Union && pose == identity) {
        check_repeated_curved_cut(reopened->model, result->shells.front(),
                                  ops[i] == BooleanOperation::Subtract);
      }
      if (ops[i] == BooleanOperation::Intersect && pose == identity) {
        const auto next_cutter = append_body(reopened->model, {.5,-.75,-2.5}, {1.5,1.75,2}, false);
        std::vector<Id> next_faces;
        for (const auto &part : next_cutter) next_faces.push_back(part.face);
        const auto chained = boolean_bodies_result(
            reopened->model, result->shells.front(), next_faces, BooleanOperation::Intersect);
        require(chained.succeeded() &&
                    classify_body_point(*chained.model,{.25,.5,0},{},&error) == State::Outside &&
                    classify_body_point(*chained.model,{.75,.5,0},{},&error) == State::Inside,
                "Second Boolean across a retained parabolic trim failed: " + chained.message +
                    " " + error);
      }
    }
    require(encode(model, {}) == before, "Parabolic Boolean changed its input solids");
  };
  check_quadratic(quadratic, identity);
  Surface varying_roof = *surface(quadratic, face(quadratic, quadratic_body[1].face)->surface);
  auto varying_height = std::make_shared<RationalBSplineSurface>(*varying_roof.spline);
  varying_height->poles.back().z += .0625;
  varying_roof.spline = std::move(varying_height);
  const auto non_graph_cut = build_spline_plane_section_curves(
      varying_roof, *quadratic_body[1].domain,
      *surface(quadratic, face(quadratic, quadratic_cutter[1].face)->surface));
  require(non_graph_cut.discovery.status == SplinePlaneStatus::Unresolved &&
              non_graph_cut.curves.empty(),
          "Plane discovery treated a varying transverse term as constant");
  pose_spline_test_model(quadratic, tilt);
  check_quadratic(quadratic, tilt);

  const auto check_weighted_oblique_cut = [&]() {
    RationalBSplineSurface data{2,1,{0,0,0,1,1,1},{0,0,1,1},3,2,{},{}};
    const std::vector<double> weights{1,2,3};
    for (double v : {0., 1.}) {
      data.poles.insert(data.poles.end(), {{0,v,.25},{.25,v,1.375},{1,v,.75}});
      data.weights.insert(data.weights.end(), weights.begin(), weights.end());
    }
    Model source;
    const auto roof = append_test_spline_roof(source, {0,0,-1}, {1,1,0}, data);
    const auto tool = append_body(source, {-.5,-.5,1.625}, {1.5,1.5,5.625},
                                  false, false, {}, 0, -2);
    const auto &chart = *roof[1].domain;
    const Surface &roof_support = *surface(source, face(source, roof[1].face)->surface);
    const Surface &plane_support = *surface(source, face(source, tool[0].face)->surface);
    Surface varying = roof_support;
    data.poles.back().x += .0625;
    varying.spline = std::make_shared<RationalBSplineSurface>(std::move(data));
    const auto unproved = build_spline_plane_section_curves(varying, chart, plane_support);
    require(unproved.discovery.status == SplinePlaneStatus::Unresolved && unproved.curves.empty(),
            "A varying translation was used to construct an invalid weighted section");
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array material{
        std::vector{State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Outside},
        std::vector{State::Inside, State::Outside, State::Outside, State::Outside}};
    for (Pose pose : {identity, tilt}) {
      Model posed = source;
      pose_spline_test_model(posed, pose);
      const auto before = encode(posed, {});
      const auto graph = build_spline_plane_face_graph(
          posed, roof[1].face, tool[0].face, chart, {}, &error);
      require(graph && graph->cuts.size() == 1 && graph->cuts.front().uses.size() == 2,
              "A slanted plane failed to cut a weighted roof: " + error);
      const Vec3 start = pose({0,.6875,.25}), middle = pose({.5,.3125,1}),
                 end = pose({1,.4375,.75});
      const auto is_section = [&](const Model &model, const Edge &edge) {
        const Curve &c = *curve(model, edge.curve);
        return edge.start == 0 && edge.end == 1 && c.spline && c.spline->degree == 2 &&
               c.spline->weights == weights && evaluate(c, 0) == start &&
               evaluate(c, .5) == middle && evaluate(c, 1) == end;
      };
      const auto &cut = graph->cuts.front();
      const auto uv = std::find_if(cut.uses.begin(), cut.uses.end(),
                                   [&](const auto &use) { return use.face == roof[1].face; });
      require(is_section(graph->model, *edge(graph->model, cut.edge)) &&
                  uv != cut.uses.end() && uv->use.parameter_curve &&
                  uv->use.parameter_curve->spline &&
                  uv->use.parameter_curve->spline->weights == weights &&
                  evaluate(*uv->use.parameter_curve, .5) == Vec3{.5,.3125,0},
              "The shared cut lost its weighted spatial curve or native chart map");
      const std::array queries{pose({.5,.125,0}), pose({.5,.75,1.5}),
                               pose({.5,.75,.5}), pose({2,.5,0})};
      for (size_t i = 0; i < operations.size(); ++i) {
        const auto result = boolean_analytic_face_groups(posed, roof, tool, operations[i], {}, &error);
        require(result && result->shells.size() == 1, "Weighted oblique Boolean failed: " + error);
        const auto bytes = encode(result->model, {});
        auto reopened = decode(bytes.data(), bytes.size(), &error);
        require(reopened && classify_body_points(reopened->model, result->shells.front(), queries,
                                                 {}, &error) == material[i] &&
                    std::any_of(reopened->model.edges.begin(), reopened->model.edges.end(),
                                [&](const Edge &e) { return is_section(reopened->model, e); }),
                "The reopened result lost the rational edge or kept the wrong material: " + error);
        check_closed_display(reopened->model);
        if (pose == identity && operations[i] == BooleanOperation::Intersect) {
          const auto next_tool = append_body(reopened->model, {.5,-.75,-2.5}, {1.5,1.75,2}, false);
          std::vector<Id> next_faces;
          for (const auto &part : next_tool) next_faces.push_back(part.face);
          const auto chained = boolean_bodies_result(
              reopened->model, result->shells.front(), next_faces, BooleanOperation::Intersect);
          require(chained.succeeded() &&
                      classify_body_point(*chained.model, {.25,.75,.25}, {}, &error) == State::Outside &&
                      classify_body_point(*chained.model, {.75,.75,.25}, {}, &error) == State::Inside,
                  "A second cut across the reopened weighted edge failed: " + chained.message);
          check_closed_display(*chained.model);
        }
      }
      require(encode(posed, {}) == before, "The weighted oblique Boolean changed its operands");
    }
  };
  check_weighted_oblique_cut();

  {
    // The roof is (u - 2)^2 plus a tiny positive Bernstein ordinate.
    // Its support almost touches the cutter's top plane beyond the cutter footprint.
    RationalBSplineSurface data{3,1,{0,0,0,0,3,3,3,3},{0,0,1,1},4,2,{},{}};
    for (double v : {0., 1.}) {
      data.poles.insert(data.poles.end(), {{0,v,4},{1,v,0x1p-100},{2,v,-1},{3,v,1}});
    }
    data.weights.assign(8, 1);
    Model source;
    auto roof = append_test_spline_roof(source, {0,0,-1}, {3,1,0}, data);
    roof[1].domain = SurfaceDomain{{0,0},{3,1}};
    const auto tool = append_body(source, {-.5,-.5,-2}, {1.5,1.5,0}, false);
    for (Pose pose : {identity, tilt}) {
      Model input = source;
      pose_spline_test_model(input, pose);
      const auto before = encode(input, {});
      const auto result = boolean_analytic_face_groups(
          input, roof, tool, BooleanOperation::Intersect, {}, &error);
      require(result && result->shells.size() == 1 && result->model.faces.size() == 6 &&
                  classify_body_point(result->model, pose({.75,.5,-.5}), {}, &error) == State::Inside &&
                  classify_body_point(result->model, pose({2.5,.5,-.5}), {}, &error) == State::Outside,
              "A nearly touching spline support blocked a closed intersection: " + error);
      check_closed_display(result->model);
      require(encode(input, {}) == before, "The near-contact Boolean changed its operands");
    }
    Model taller_wall = source;
    const auto taller = append_body(taller_wall, {-.5,-.5,-2}, {1.5,1.5,5}, false);
    pose_spline_test_model(taller_wall, tilt);
    const auto before = encode(taller_wall, {});
    const auto clipped = detail::collect_spline_plane_face_cuts(
        taller_wall, roof[1].face, taller[5].face, *roof[1].domain, {}, 65536, 16);
    require(clipped.cuts.size() == 1 && clipped.events.size() == 2,
            "The rounded crossing lost its shared wall edge");
    for (const auto &event : clipped.events) {
      require(event.attachments.size() == 1 && event.attachments[0].parameter == 1.5 &&
                  event.attachments[0].rounded_spline_root &&
                  event.attachments[0].rounded_spline_root->lower == 1.5 &&
                  event.attachments[0].rounded_spline_root->upper == std::nextafter(1.5, INFINITY),
              "The wall edge lost its original crossing bracket");
    }
    auto conflicting = clipped.events.front();
    ++conflicting.id;
    auto &witness = *conflicting.attachments.front().rounded_spline_root;
    witness.lower = std::nextafter(1.5, -INFINITY);
    witness.upper = 1.5;
    const std::array conflicting_events{clipped.events.front(), conflicting};
    require(!reconcile_intersection_events(taller_wall, conflicting_events, 1e-9, &error) &&
                error.find("conflicting point identities") != std::string::npos,
            "Two brackets rounding to one stored spline parameter were welded: " + error);

    const std::array queries{tilt({2.5,.5,0}), tilt({.5,.5,4}), tilt({.75,.5,0}), tilt({4,.5,0})};
    const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                                BooleanOperation::Subtract};
    const std::array material{
        std::vector{State::Inside, State::Inside, State::Inside, State::Outside},
        std::vector{State::Outside, State::Outside, State::Inside, State::Outside},
        std::vector{State::Inside, State::Outside, State::Outside, State::Outside}};
    for (size_t i = 0; i < operations.size(); ++i) {
      const auto result = boolean_analytic_face_groups(taller_wall, roof, taller, operations[i], {}, &error);
      require(result && result->shells.size() == 1, "The sheared wall Boolean failed: " + error);
      const auto bytes = encode(result->model, {});
      const auto reopened = decode(bytes.data(), bytes.size(), &error);
      require(reopened && classify_body_points(reopened->model, result->shells.front(), queries,
                                               {}, &error) == material[i],
              "The sheared wall Boolean lost material on reopening: " + error);
      check_closed_display(reopened->model);
    }
    require(encode(taller_wall, {}) == before, "The rounded wall Boolean changed its operands");

    Model clipped_wall = source;
    const auto narrow = append_body(clipped_wall, {-.5,-.5,-2}, {1.5,.75,5}, false);
    pose_spline_test_model(clipped_wall, tilt);
    const auto clipped_wall_before = encode(clipped_wall, {});
    const auto wall_cut = build_spline_plane_face_graph(
        clipped_wall, roof[1].face, narrow[5].face, *roof[1].domain, {}, &error);
    require(wall_cut && wall_cut->cuts.size() == 1, "Rounded wall cut failed to reach its rim: " + error);
    const Edge &wall_edge = *edge(wall_cut->model, wall_cut->cuts.front().edge);
    require(wall_edge.start == 0 && wall_edge.end == .75 &&
                encode(clipped_wall, {}) == clipped_wall_before,
            "Rounded wall cut did not retain the covered interval");

    Model lower_cap = source;
    const auto low = append_body(lower_cap, {-.5,-.5,-2}, {1.5,1.5,1}, false);
    pose_spline_test_model(lower_cap, tilt);
    const auto lower_before = encode(lower_cap, {});
    const auto wall_pair = intersect_planar_faces(lower_cap, roof[5].face, low[1].face);
    require(wall_pair.status == BoundaryPlaneStatus::Resolved && wall_pair.cuts.empty() &&
                wall_pair.events.empty() && wall_pair.junction_visits > 0,
            "An infinite section beyond the cap was treated as an active cut: " + wall_pair.message);
    BoundaryPlaneOptions no_clearance;
    no_clearance.max_junction_visits = 0;
    const auto limited_pair = intersect_planar_faces(
        lower_cap, roof[5].face, low[1].face, no_clearance);
    require(limited_pair.status == BoundaryPlaneStatus::Limit && limited_pair.events.empty(),
            "The remote border was ignored without the work to certify clearance");
    const auto lower_result = boolean_analytic_face_groups(
        lower_cap, roof, low, BooleanOperation::Intersect, {}, &error);
    require(lower_result && lower_result->shells.size() == 1 &&
                classify_body_point(lower_result->model, tilt({.75,.5,0}), {}, &error) ==
                    State::Inside &&
                classify_body_point(lower_result->model, tilt({.75,.5,1.25}), {}, &error) ==
                    State::Outside &&
                classify_body_point(lower_result->model, tilt({2.5,.5,0}), {}, &error) ==
                    State::Outside,
            "The sheared lower-cap Boolean lost its real cuts: " + error);
    check_closed_display(lower_result->model);
    require(encode(lower_cap, {}) == lower_before, "The lower-cap Boolean changed its operands");

    Model wider_cap = source;
    const auto wide = append_body(wider_cap, {-.5,-.5,-2}, {3.5,1.5,1}, false);
    pose_spline_test_model(wider_cap, tilt);
    const auto wide_before = encode(wider_cap, {});
    const auto contact = intersect_planar_faces(wider_cap, roof[5].face, wide[1].face);
    require(contact.status == BoundaryPlaneStatus::Resolved && contact.events.size() == 2 &&
                contact.cuts.size() == 1 && contact.cuts[0].source_edge &&
                contact.cuts[0].uses.size() == 2 && contact.cuts[0].uses[0].source_boundary &&
                !contact.cuts[0].uses[1].source_boundary,
            "The planar wall did not retain its whole border on the wider cap: " + contact.message);
    const auto roof_contact = detail::collect_spline_plane_face_cuts(
        wider_cap, roof[1].face, wide[1].face, *roof[1].domain, {}, 65536, 16);
    const auto shared = std::find_if(roof_contact.cuts.begin(), roof_contact.cuts.end(),
                                    [&](const auto &cut) {
      return cut.source_edge == contact.cuts[0].source_edge && cut.uses.size() == 2 &&
             cut.uses[0].source_boundary && !cut.uses[1].source_boundary;
    });
    require(roof_contact.cuts.size() == 2 && shared != roof_contact.cuts.end(),
            "The spline roof and planar wall did not reuse the same native border");
    for (const auto operation : {BooleanOperation::Union, BooleanOperation::Intersect,
                                 BooleanOperation::Subtract})
    {
      const auto result = boolean_analytic_face_groups(wider_cap, roof, wide, operation, {}, &error);
      require(result && result->shells.size() == 1,
              "Isolated border contact blocked a closed wider-cap Boolean: " + error);
      const auto check = [&](Vec3 point, bool inside) {
        require(classify_body_point(result->model, tilt(point), {}, &error) ==
                    (inside ? State::Inside : State::Outside),
                "The wider-cap Boolean classified the wrong material: " + error);
      };
      check({.5,.5,0}, operation != BooleanOperation::Subtract);
      check({.25,.5,2.25}, operation != BooleanOperation::Intersect);
      check({3.25,.5,0}, operation == BooleanOperation::Union);
      check_closed_display(result->model);
    }

    Model partial_cap = source;
    const auto partial = append_body(partial_cap, {-.5,-.5,-2}, {3.5,.5,1}, false);
    pose_spline_test_model(partial_cap, tilt);
    const auto partial_before = encode(partial_cap, {});
    const auto partial_contact = intersect_planar_faces(partial_cap, roof[5].face, partial[1].face);
    require(partial_contact.status == BoundaryPlaneStatus::Resolved &&
                partial_contact.events.size() == 2 && partial_contact.cuts.size() == 1 &&
                partial_contact.cuts[0].source_edge == contact.cuts[0].source_edge &&
                partial_contact.cuts[0].start == 0 && partial_contact.cuts[0].end == .5,
            "The planar pair did not retain just the covered half-edge: " + partial_contact.message);
    const auto split_event = std::find_if(partial_contact.events.begin(),
                                          partial_contact.events.end(),
                                          [&](const IntersectionEvent &event) {
      return event.id == partial_contact.cuts[0].last_event;
    });
    require(split_event != partial_contact.events.end() && !split_event->vertex &&
                split_event->position == tilt({3,.5,1}) && split_event->attachments.size() == 2,
            "The partial contact did not attach the new endpoint to both original edges");
    const auto rounded_cap = detail::collect_spline_plane_face_cuts(
        partial_cap, roof[1].face, partial[1].face, *roof[1].domain, {}, 65536, 16);
    const auto clipped_root = std::find_if(rounded_cap.cuts.begin(), rounded_cap.cuts.end(),
                                         [](const IntersectionCurve &cut) { return !cut.source_edge; });
    require(rounded_cap.cuts.size() == 2 && clipped_root != rounded_cap.cuts.end() &&
                clipped_root->start == 0 && clipped_root->end == .5,
            "The rounded roof crossing did not clip at the finite cap rim");
    const auto clipped_tip = std::find_if(rounded_cap.events.begin(), rounded_cap.events.end(),
                                        [&](const IntersectionEvent &event) {
      return event.id == clipped_root->last_event;
    });
    require(clipped_tip != rounded_cap.events.end() &&
                clipped_tip->position == tilt({1,.5,1}) && clipped_tip->attachments.size() == 1 &&
                !clipped_tip->attachments.front().rounded_spline_root,
            "The rounded roof crossing did not reach the original cap trim edge");
    require(encode(partial_cap, {}) == partial_before, "Partial discovery changed its operands");
    require(encode(wider_cap, {}) == wide_before, "Border discovery changed the wider-cap operands");

    // There is no room for the rounded section to move across this rim. Its
    // representative alone cannot prove the same crossing as the true root.
    Model flush_cap = source;
    const auto flush = append_body(flush_cap, {1,-.5,-2}, {3.5,.5,1}, false);
    const auto flush_before = encode(flush_cap, {});
    require(!build_spline_plane_face_graph(
                flush_cap, roof[1].face, flush[1].face, *roof[1].domain, {}, &error) &&
                encode(flush_cap, {}) == flush_before,
            "An ambiguous rounded crossing on the cap rim published a partial graph");
    pose_spline_test_model(flush_cap, tilt);
    const auto tilted_flush_before = encode(flush_cap, {});
    require(!build_spline_plane_face_graph(
                flush_cap, roof[1].face, flush[3].face, *roof[1].domain, {}, &error) &&
                error.find("could reach an original trim corner") != std::string::npos &&
                encode(flush_cap, {}) == tilted_flush_before,
            "The tilted-wall fit accepted an ambiguous meeting at the cap corner: " + error);

    Model flat_partial = source;
    const auto flat_tool = append_body(flat_partial, {-.5,-.5,-2}, {3.5,.5,1}, false);
    for (Pose pose : {identity, tilt}) {
      const Model &input = pose == tilt ? partial_cap : flat_partial;
      const auto &tool = pose == tilt ? partial : flat_tool;
      const auto before = encode(input, {});
      const auto side = detail::collect_spline_plane_face_cuts(
          input, roof[1].face, tool[3].face, *roof[1].domain, {}, 65536, 16);
      require(side.cuts.size() == 1 && side.cuts.front().start == 1 &&
                  side.cuts.front().end == 3 && side.events.size() == 2 &&
                  side.events.front().position == pose({1,.5,1}),
              "The side section lost its rounded crossing of the cap rim");
      const Surface &wall = *surface(input, face(input, tool[3].face)->surface);
      for (Vec3 pole : side.cuts.front().curve.spline->poles) {
        Curve point;
        point.origin = pole;
        require(detail::exact::line_plane_sign(wall, point, 0) == 0,
                "The side section moved a control off the original wall");
      }
      for (const auto operation : {BooleanOperation::Union, BooleanOperation::Intersect,
                                   BooleanOperation::Subtract})
      {
        const auto result = boolean_analytic_face_groups(input, roof, tool, operation, {}, &error);
        require(result && result->shells.size() == 1,
                "The rounded cap corner blocked a closed Boolean: " + error);
        const auto check = [&](Vec3 point, bool inside) {
          require(classify_body_point(result->model, pose(point), {}, &error) ==
                      (inside ? State::Inside : State::Outside),
                  "The rounded cap Boolean kept the wrong material: " + error);
        };
        check({2,.25,-.5}, operation != BooleanOperation::Subtract);
        check({2,.75,-.5}, operation != BooleanOperation::Intersect);
        check({3.25,.25,0}, operation == BooleanOperation::Union);
        check_closed_display(result->model);
        if (operation == BooleanOperation::Intersect) {
          const auto bytes = encode(result->model, {});
          auto reopened = decode(bytes.data(), bytes.size(), &error);
          require(bool(reopened), "Could not reopen the rounded cap result: " + error);
          if (pose == tilt) {
            Model short_input = reopened->model;
            const Id first_tool = short_input.next_id;
            const auto tool = append_body(
                short_input, {-.5,-.5,-2}, {3.5,.25,.5}, false, false, {}, .0625);
            pose_spline_test_model(short_input, tilt, first_tool);
            const auto &shell = result->shells.front();
            const auto exposed_roof = std::find_if(shell.begin(), shell.end(), [&](Id id) {
              return surface(short_input, face(short_input, id)->surface)->kind ==
                     SurfaceKind::BSpline;
            });
            require(exposed_roof != shell.end(), "The reopened corner lost its spline roof");
            const auto input_bytes = encode(short_input, {});
            const auto cap = detail::collect_spline_plane_face_cuts(
                short_input, *exposed_roof, tool[1].face, *roof[1].domain, {}, 65536, 16);
            require(cap.cuts.size() == 2 && cap.events.size() == 4,
                    "The short cutter cap did not retain its two finite roof cuts");
            const auto &plane = *surface(short_input, face(short_input, tool[1].face)->surface);
            auto projected = std::find_if(cap.events.begin(), cap.events.end(), [&](const auto &event) {
              return std::any_of(event.attachments.begin(), event.attachments.end(), [&](const auto &hit) {
                return hit.rounded_spline_root &&
                       event.position != evaluate(
                           *curve(short_input, edge(short_input, hit.edge)->curve), hit.parameter);
              });
            });
            require(projected != cap.events.end(), "Short cap did not exercise a projected root");
            for (const auto &event : cap.events) {
              Curve point;
              point.origin = event.position;
              require(detail::exact::line_plane_sign(plane, point, 0) == 0,
                      "A short cap cut vertex is off its original plane");
            }
            auto changed = *projected;
            changed.position.x = std::nextafter(changed.position.x, INFINITY);
            require(!reconcile_intersection_events(short_input, std::span(&changed, 1), 1e-9, &error),
                    "The rounded plane witness accepted a different nearby point");
            const auto graph = build_spline_plane_face_graph(
                short_input, *exposed_roof, tool[1].face, *roof[1].domain, {}, &error);
            require(graph && graph->cuts.size() == 2 && encode(short_input, {}) == input_bytes,
                    "The short cap graph did not preserve the source and both cuts: " + error);
            const auto side = detail::collect_spline_plane_face_cuts(
                short_input, *exposed_roof, tool[3].face, *roof[1].domain, {}, 65536, 16);
            require(side.cuts.size() == 1 && side.events.size() == 2,
                    "The tilted wall did not retain the cut between the two rim crossings");
            auto events = cap.events;
            for (auto event : side.events) {
              require(event.attachments.size() == 1 &&
                          std::any_of(cap.events.begin(), cap.events.end(), [&](const auto &top) {
                            return top.position == event.position && top.attachments.size() == 1 &&
                                   top.attachments.front().edge == event.attachments.front().edge &&
                                   top.attachments.front().parameter ==
                                       event.attachments.front().parameter;
                          }),
                      "The top and side did not use the same original rim point");
              event.id += cap.events.size();
              events.push_back(std::move(event));
            }
            const auto joined = reconcile_intersection_events(short_input, events, 1e-9, &error);
            std::set<Id> corners;
            if (joined) {
              for (const auto &entry : joined->vertices) {
                corners.insert(entry.vertex);
              }
            }
            require(joined && corners.size() == 4 && encode(short_input, {}) == input_bytes,
                    "The pair of rim joins did not reuse the same native vertices: " + error);
            std::vector<Id> short_faces;
            for (const auto &region : tool) {
              short_faces.push_back(region.face);
            }
            const auto recut = boolean_bodies_result(
                short_input, shell, short_faces, BooleanOperation::Intersect);
            require(recut.succeeded() && recut.diagnostics.path == BooleanPath::AnalyticRegions,
                    "The joined roof and rim did not assemble a closed solid: " + recut.message);
            const auto recut_bytes = encode(*recut.model, {});
            const auto saved_recut = decode(recut_bytes.data(), recut_bytes.size(), &error);
            require(saved_recut &&
                        classify_body_point(saved_recut->model, pose({2,.125,-.5}), {}, &error) ==
                            State::Inside &&
                        classify_body_point(saved_recut->model, pose({2,.45,-.5}), {}, &error) ==
                            State::Outside &&
                        classify_body_point(saved_recut->model, pose({.75,.125,.75}), {}, &error) ==
                            State::Outside &&
                        encode(short_input, {}) == input_bytes,
                    "The reopened short recut kept the wrong material or changed its inputs: " +
                        error);
            check_closed_display(saved_recut->model);

            Model third_input = saved_recut->model;
            std::vector<Id> recut_faces;
            for (const auto &part : third_input.faces) {
              recut_faces.push_back(part.id);
            }
            const Id first_crosswise_id = third_input.next_id;
            const auto crosswise = append_body(
                third_input, {-.25,-.5,-2}, {2.5,1.25,2}, false);
            pose_spline_test_model(third_input, tilt, first_crosswise_id);
            std::vector<Id> crosswise_faces;
            for (const auto &part : crosswise) {
              crosswise_faces.push_back(part.face);
            }
            const auto before_third = encode(third_input, {});
            const auto third = boolean_bodies_result(
                third_input, recut_faces, crosswise_faces, BooleanOperation::Intersect);
            require(third.succeeded() && third.diagnostics.path == BooleanPath::AnalyticRegions &&
                        classify_body_point(*third.model, pose({2.25,.125,-.5}), {}, &error) ==
                            State::Inside &&
                        classify_body_point(*third.model, pose({2.75,.125,-.5}), {}, &error) ==
                            State::Outside &&
                        encode(third_input, {}) == before_third,
                    "The third cut through the saved affine roof trim failed: " + third.message);
            check_closed_display(*third.model);

            const auto third_bytes = encode(*third.model, {});
            auto fourth_input = decode(third_bytes.data(), third_bytes.size(), &error);
            require(bool(fourth_input), "Could not reopen the third cut: " + error);
            std::vector<Id> third_faces;
            for (const auto &part : fourth_input->model.faces) {
              third_faces.push_back(part.id);
            }
            const Id first_fourth_id = fourth_input->model.next_id;
            const auto fourth_tool = append_body(
                fourth_input->model, {-.25,-.5,-2}, {3.5,.125,2}, false);
            pose_spline_test_model(fourth_input->model, tilt, first_fourth_id);
            std::vector<Id> fourth_faces;
            for (const auto &part : fourth_tool) {
              fourth_faces.push_back(part.face);
            }
            const auto before_fourth = encode(fourth_input->model, {});
            const auto fourth = boolean_bodies_result(
                fourth_input->model, third_faces, fourth_faces, BooleanOperation::Intersect);
            require(fourth.succeeded() &&
                        fourth.diagnostics.path == BooleanPath::AnalyticRegions &&
                        classify_body_point(*fourth.model, pose({2.25,.0625,-.5}), {}, &error) ==
                            State::Inside &&
                        classify_body_point(*fourth.model, pose({2.25,.25,-.5}), {}, &error) ==
                            State::Outside &&
                        encode(fourth_input->model, {}) == before_fourth,
                    "The fourth cut did not preserve the saved spline joins: " + fourth.message);
            check_closed_display(*fourth.model);

            const auto recut_saved = [&](const Model &source, Vec3 high, double angle) {
              const auto bytes = encode(source, {});
              auto opened = decode(bytes.data(), bytes.size(), &error);
              require(bool(opened), "Could not reopen a saved cut: " + error);
              std::vector<Id> body_faces;
              for (const auto &part : opened->model.faces) {
                body_faces.push_back(part.id);
              }
              const Id new_tool_id = opened->model.next_id;
              const auto tool = append_body(
                  opened->model, {-.25,-.5,-2}, high, false, false, {}, angle);
              pose_spline_test_model(opened->model, tilt, new_tool_id);
              std::vector<Id> tool_faces;
              for (const auto &part : tool) {
                tool_faces.push_back(part.face);
              }
              const auto before = encode(opened->model, {});
              const auto solved = boolean_bodies_result(
                  opened->model, body_faces, tool_faces, BooleanOperation::Intersect);
              require(solved.succeeded() && solved.diagnostics.path == BooleanPath::AnalyticRegions &&
                          encode(opened->model, {}) == before,
                      "A saved spline cut failed to assemble: " + solved.message);
              return *solved.model;
            };
            const auto fifth = recut_saved(*fourth.model, {2.25,1.25,2}, 0);
            const auto sixth = recut_saved(fifth, {3.5,.0625,2}, 1. / 64);
            require(classify_body_point(sixth, pose({2.125,.03125,-.5}), {}, &error) ==
                            State::Inside &&
                        classify_body_point(sixth, pose({2.125,.109375,-.5}), {}, &error) ==
                            State::Outside,
                    "The angled recut did not preserve the correct side of the boundary: " + error);
            check_closed_display(sixth);
            const auto check_crossing = [&](const Model &source) {
              const auto crossing = recut_saved(source, {3.5,.109375,2}, -1. / 64);
              require(classify_body_point(crossing, pose({1.75,.0625,-.5}), {}, &error) ==
                              State::Inside &&
                          classify_body_point(crossing, pose({1.75,.0859375,-.5}), {}, &error) ==
                              State::Outside &&
                          classify_body_point(crossing, pose({1.375,.0859375,-.5}), {}, &error) ==
                              State::Outside,
                      "The recut across a slanted trim kept the wrong material: " + error);
              check_closed_display(crossing);
              return crossing;
            };
            check_crossing(sixth);

            // First keep every knot clear of the trimmed face. Then move the
            // knots into the actual cut, which crosses from v=.074 to v=.086.
            for (const auto &knots : {std::vector{.5}, std::vector{.078125},
                                      std::vector{.078125, .08203125}}) {
              Model multi_span = sixth;
              const auto roof = std::find_if(multi_span.surfaces.begin(), multi_span.surfaces.end(),
                                             [](const Surface &s) { return bool(s.spline); });
              require(roof != multi_span.surfaces.end() && roof->spline->v_degree == 1 &&
                          roof->spline->v_count == 2,
                      "The saved roof lost its linear rulings");
              const auto &original = *roof->spline;
              auto net = std::make_shared<RationalBSplineSurface>(original);
              net->v_knots.insert(net->v_knots.begin() + 2, knots.begin(), knots.end());
              net->v_count += knots.size();
              std::vector<Vec3> middle;
              for (double knot : knots) {
                for (size_t u = 0; u < original.u_count; ++u) {
                  const Vec3 a = original.poles[u], b = original.poles[original.u_count + u];
                  middle.push_back({std::lerp(a.x,b.x,knot), std::lerp(a.y,b.y,knot),
                                    std::lerp(a.z,b.z,knot)});
                }
              }
              net->poles.insert(net->poles.begin() + original.u_count, middle.begin(), middle.end());
              net->weights.assign(net->poles.size(), original.weights.front());
              roof->spline = net;
              const auto crossing = check_crossing(multi_span);
              const auto bytes = encode(crossing, {});
              const auto opened = decode(bytes.data(), bytes.size(), &error);
              require(opened && std::any_of(opened->model.surfaces.begin(), opened->model.surfaces.end(),
                                            [&](const Surface &s) {
                return s.spline && s.spline->v_count == net->v_count &&
                       s.spline->v_knots == net->v_knots && s.spline->poles == net->poles &&
                       s.spline->weights == net->weights;
              }), "The recut lost the full multi-span surface after reopening: " + error);
              if (knots.front() < .1) {
                bool crosses_knots = false;
                for (const Face &f : opened->model.faces) {
                  if (surface(opened->model, f.surface)->kind != SurfaceKind::BSpline) continue;
                  for (const Coedge &use : f.outer) {
                    const Edge &e = *edge(opened->model, use.edge);
                    const Curve &map = *use.parameter_curve;
                    const double a = evaluate(map, e.start).y, b = evaluate(map, e.end).y;
                    const double lo = std::min(a, b), hi = std::max(a, b);
                    crosses_knots |= lo > .07 && lo < knots.front() &&
                                     hi > knots.back() && hi < .09;
                  }
                }
                require(crosses_knots, "The new roof cut did not span its internal knots");
              }
            }
          }
          {
            // The cutter crosses the curved roof along v = 1/4 + u/16.
            // At u = 1, its normalized section parameter would be 1/3.
            // Its top rim also crosses the support outside the saved face.
            Model diagonal_input = reopened->model;
            const Id first_tool_id = diagonal_input.next_id;
            const auto diagonal_tool = append_body(
                diagonal_input, {-.5,-.5,-2}, {3.5,.25,2}, false, false, {}, .0625);
            if (pose == tilt) {
              pose_spline_test_model(diagonal_input, tilt, first_tool_id);
            }
            std::vector<Id> diagonal_faces;
            for (const auto &region : diagonal_tool) {
              diagonal_faces.push_back(region.face);
            }
            const auto before_diagonal = encode(diagonal_input, {});
            const auto diagonal = boolean_bodies_result(diagonal_input,
                                                        result->shells.front(),
                                                        diagonal_faces,
                                                        BooleanOperation::Intersect);
            require(diagonal.succeeded() &&
                        diagonal.diagnostics.path == BooleanPath::AnalyticRegions,
                    "An angled cut through the reopened corner failed: " + diagonal.message);
            const auto result_bytes = encode(*diagonal.model, {});
            const auto saved = decode(result_bytes.data(), result_bytes.size(), &error);
            require(saved &&
                        classify_body_point(saved->model, pose({2,.3125,-.5}), {}, &error) ==
                            State::Inside &&
                        classify_body_point(saved->model, pose({2,.4375,-.5}), {}, &error) ==
                            State::Outside &&
                        encode(diagonal_input, {}) == before_diagonal,
                    "The reopened angled cut has the wrong boundary: " + error);
            check_closed_display(saved->model);
          }
          const Id first_new_id = reopened->model.next_id;
          const auto cutter = append_body(reopened->model, {-.5,-.5,-2}, {3.5,.25,2}, false);
          if (pose == tilt) {
            pose_spline_test_model(reopened->model, tilt, first_new_id);
          }
          std::vector<Id> cutter_faces;
          for (const auto &region : cutter) {
            cutter_faces.push_back(region.face);
          }
          const auto operands = encode(reopened->model, {});
          const auto chained = boolean_bodies_result(
              reopened->model, result->shells.front(), cutter_faces, BooleanOperation::Intersect);
          require(chained.succeeded() && chained.diagnostics.path == BooleanPath::AnalyticRegions &&
                      classify_body_point(*chained.model, pose({2,.125,-.5}), {}, &error) == State::Inside &&
                      classify_body_point(*chained.model, pose({2,.375,-.5}), {}, &error) == State::Outside &&
                      classify_body_point(*chained.model, pose({2,.125,.5}), {}, &error) == State::Outside &&
                      encode(reopened->model, {}) == operands,
                  "A second cut through the reopened rounded corner failed: " + chained.message);
          check_closed_display(*chained.model);
        }
      }
      require(encode(input, {}) == before, "The rounded cap Boolean changed its operands");
    }

    // Give the other crossing of the cap an exactly representable root too,
    // so the whole Boolean can verify the partial native-border split.
    data.poles[1].z = data.poles[5].z = 0;
    Model exact_cap;
    auto exact_roof = append_test_spline_roof(exact_cap, {0,0,-1}, {3,1,0}, data);
    exact_roof[1].domain = SurfaceDomain{{0,0},{3,1}};
    const auto exact_tool = append_body(exact_cap, {-.5,-.5,-2}, {3.5,.5,1}, false);
    pose_spline_test_model(exact_cap, tilt);
    const auto exact_before = encode(exact_cap, {});
    const auto exact_wall = intersect_planar_faces(exact_cap, exact_roof[5].face, exact_tool[1].face);
    require(exact_wall.status == BoundaryPlaneStatus::Resolved && exact_wall.cuts.size() == 1,
            "The exact partial cap lost its planar border: " + exact_wall.message);
    const auto exact_spline = detail::collect_spline_plane_face_cuts(
        exact_cap, exact_roof[1].face, exact_tool[1].face, *exact_roof[1].domain, {}, 65536, 16);
    require(exact_spline.cuts.size() == 2 &&
                std::any_of(exact_spline.cuts.begin(), exact_spline.cuts.end(), [&](const auto &cut) {
      return cut.source_edge == exact_wall.cuts[0].source_edge &&
             cut.start == exact_wall.cuts[0].start && cut.end == exact_wall.cuts[0].end;
    }), "The roof and wall cuts disagreed about the partial edge trim");
    for (const auto operation : {BooleanOperation::Union, BooleanOperation::Intersect,
                                 BooleanOperation::Subtract})
    {
      const auto result = boolean_analytic_face_groups(
          exact_cap, exact_roof, exact_tool, operation, {}, &error);
      require(result && result->shells.size() == 1,
              "Partial border contact blocked a closed Boolean: " + error);
      const auto check = [&](Vec3 point, bool inside) {
        require(classify_body_point(result->model, tilt(point), {}, &error) ==
                    (inside ? State::Inside : State::Outside),
                "The partial-cap Boolean classified the wrong material: " + error);
      };
      check({2,.25,-.5}, operation != BooleanOperation::Subtract);
      check({2,.75,-.5}, operation != BooleanOperation::Intersect);
      check({3.25,.25,0}, operation == BooleanOperation::Union);
      check_closed_display(result->model);
    }
    require(encode(exact_cap, {}) == exact_before, "The partial-cap Boolean changed its operands");
  }

  auto check_wall_cut = [&](const Curve &wall_border,
                            std::array<double, 2> trim = {.125, .875},
                            std::array<double, 2> crossings = {.25, .75},
                            Pose pose = nullptr,
                            std::array<double, 2> sides = {.125, .875},
                            bool fractional_roof = false) {
    Model split_wall = model;
    if (fractional_roof) {
      set_fractional_roof_chart(split_wall, spline_body[1].face);
    }
    const Id wall_id = cutter[4].face;
    const Face &wall = *face(split_wall, wall_id);
    Face insert;
    insert.id = split_wall.next_id++;
    insert.surface = wall.surface;
    const auto [start, end] = trim;
    const std::array<Vec3, 4> points{evaluate(wall_border, start), {.5,sides[0],1.75},
                                    {.5,sides[1],1.75}, evaluate(wall_border, end)};
    std::array<Id, 4> wall_vertices;
    for (size_t i = 0; i < points.size(); ++i) {
      wall_vertices[i] = split_wall.next_id++;
      split_wall.vertices.push_back({wall_vertices[i], points[i]});
    }
    for (size_t i = 0; i < 3; ++i) {
      require(append_curve(split_wall, *line(points[i], points[i + 1]), 0, 1,
                           wall_vertices[i], wall_vertices[i + 1], false, nullptr, &error), error);
      insert.outer.push_back({split_wall.edges.back().id, false});
    }
    require(append_curve(split_wall, wall_border, start, end, wall_vertices[0],
                         wall_vertices[3], false, nullptr, &error), error);
    insert.outer.push_back({split_wall.edges.back().id, true});
    auto wall_it = std::find_if(split_wall.faces.begin(), split_wall.faces.end(),
                                [&](const Face &f) { return f.id == wall_id; });
    auto &hole = wall_it->holes.emplace_back(insert.outer.rbegin(), insert.outer.rend());
    for (Coedge &use : hole) {
      use.reversed = !use.reversed;
    }
    split_wall.faces.push_back(insert);
    auto original_border = wall_border.spline;
    if (pose) {
      pose_spline_test_model(split_wall, pose);
      original_border = curve(split_wall, split_wall.edges.back().curve)->spline;
    }
    const Pose transform = pose ? pose : identity;
    std::vector<Id> split_wall_ids;
    for (const auto &region : cutter) {
      split_wall_ids.push_back(region.face);
    }
    split_wall_ids.push_back(insert.id);
    const auto seam_cut = boolean_bodies_result(
        split_wall, original_faces, split_wall_ids, BooleanOperation::Intersect);
    require(seam_cut.succeeded() && seam_cut.diagnostics.path == BooleanPath::AnalyticRegions &&
                classify_body_point(*seam_cut.model,transform({.75,.5,0}),{},&error) ==
                    State::Inside &&
                classify_body_point(*seam_cut.model,transform({.25,.5,0}),{},&error) ==
                    State::Outside,
            "Closed Boolean failed across the split wall's curved edge: " + seam_cut.message);
    for (double parameter : crossings) {
      require(std::any_of(seam_cut.model->edges.begin(), seam_cut.model->edges.end(),
                          [&](const Edge &e) {
                            return (e.start == parameter || e.end == parameter) &&
                                   curve(*seam_cut.model, e.curve)->spline == original_border;
                          }),
              "The Boolean did not preserve the original curve at an exact crossing");
    }
  };
  // Insert the two crossing parameters as knots only on the existing trim.
  // The roof's section still has one span on [0,1].
  const auto wall_border = bspline_curve(
      {2, {0,0,0,.25,.75,1,1,1},
       {{.5,0,.90625},{.5,.125,1.015625},{.5,.5,1.203125},{.5,.875,1.109375},{.5,1,1.03125}},
       {1,1,1,1,1}});
  require(bool(wall_border), "Invalid curved edge for split wall");
  // The cubic has the same affine coordinate y = t. Its domain is wide
  // enough for all four controls of that coordinate to be represented exactly.
  // Its true cubic term preserves both crossings at 1/4 and 3/4.
  const auto cubic_border = bspline_curve(
      {3, {-1,-1,-1,-1,2,2,2,2},
       {{.5,-1,-359./256},{.5,0,559./256},{.5,1,373./256},{.5,2,-53./256}},
       {1,1,1,1}});
  require(bool(cubic_border), "Invalid cubic edge for split wall");
  check_wall_cut(*wall_border);
  check_wall_cut(*cubic_border);
  check_wall_cut(*wall_border, {.125, .875}, {.25, .75}, shear);
  // A normalized planar section line rounds the direction (3,5,7). The
  // clipped line must reach the spline cut's shared vertex exactly.
  check_wall_cut(*wall_border, {.125, .875}, {.25, .75}, tilt);
  // The difference is (t - 1/4)(t - 3/4) / 6 up to sign. The crossings
  // are exact, but the restricted Bernstein coefficients contain thirds.
  const auto fractional_border = bspline_curve(
      {2, {0,0,0,3,3,3}, {{.5,0,.96875},{.5,1.5,1.78125},{.5,3,-1.15625}}, {1,1,1}});
  require(bool(fractional_border), "Invalid spline edge for fractional comparison");
  check_wall_cut(*fractional_border);
  // W = 1 + t/3. The coordinate y is still t, while z differs from the
  // quadratic cut by -(t - 1/4)(t - 3/4) / (2 * W).
  const auto rational_border = bspline_curve(
      {3, {0,0,0,0,9,9,9,9},
       {{.5,0,29./32},{.5,1.5,145./64},{.5,5,-93./32},{.5,9,-3187./128}},
       {1,2,3,4}});
  require(bool(rational_border), "Invalid weighted spline edge for split wall");
  check_wall_cut(*rational_border);
  check_wall_cut(*rational_border, {.125, .875}, {.25, .75}, shear);
  auto check_reparameterized_wall = [&](const Curve &curve, double offset, double scale) {
    RationalBSplineCurve data = *curve.spline;
    for (double &knot : data.knots) {
      knot = offset + scale * knot;
    }
    if (scale < 0) {
      std::reverse(data.knots.begin(), data.knots.end());
      std::reverse(data.poles.begin(), data.poles.end());
      std::reverse(data.weights.begin(), data.weights.end());
    }
    const auto reparameterized = bspline_curve(data);
    require(bool(reparameterized), "Invalid reparameterized spline edge");
    check_wall_cut(*reparameterized,
                   {offset + scale * .125, offset + scale * .875},
                   {offset + scale * .25, offset + scale * .75});
  };
  check_reparameterized_wall(*wall_border, 10, 3);
  check_reparameterized_wall(*cubic_border, 4, -2);
  // This wall uses s = 1/2 + 3*t. Its interior knots 1 and 3 map to
  // 1/6 and 5/6 in the cut's chart. The cut's knots map exactly into
  // the wall's chart, and both curves can store each crossing.
  const auto inverse_chart_border = bspline_curve(
      {2, {-3,-2,0,1,3,4,6,7},
       {{.5,-.5,7./128},{.5,0,111./128},{.5,.5,167./128},{.5,1,127./128},{.5,1.5,39./128}},
       {1,1,1,1,1}});
  require(bool(inverse_chart_border), "Invalid spline edge for inverse chart alignment");
  check_wall_cut(*inverse_chart_border, {.875, 3.125}, {1.25, 2.75});
  // The wall uses y = (5/3)*(s - 1/2) + 3/16. Either change of
  // parameter introduces fractions that are not doubles. The shared
  // parameter can clear both denominators while keeping the two roots.
  const auto common_chart_border = bspline_curve(
      {2, {-.75,-.5,0,.25,.75,1,1.5,1.75},
       {{.5,-17./16,-323./1024},{.5,-7./16,291./512},{.5,3./16,1187./1024},
        {.5,13./16,149./128},{.5,23./16,897./1024}},
       {1,1,1,1,1}});
  require(bool(common_chart_border), "Invalid spline edge for common chart alignment");
  check_wall_cut(*common_chart_border, {.40625, .96875}, {.5, .875}, nullptr, {.03125, .96875});
  const auto fractional_roof_border = bspline_curve(
      {2, {-3,-2,0,1,3,4,6,7},
       {{.5,-.5,559./1024},{.5,0,1007./1024},{.5,.5,1263./1024},
        {.5,1,1135./1024},{.5,1.5,815./1024}},
       {1,1,1,1,1}});
  require(bool(fractional_roof_border), "Invalid spline edge for fractional roof chart");
  check_wall_cut(*fractional_roof_border, {.875, 3.125}, {1.25, 2.75}, nullptr, {.125, .875}, true);
  // The ray is parallel to (3,5,7). No component can be scaled to one
  // while keeping both other components exactly representable.
  Model tilted;
  const auto tilted_body = append_body(tilted, {0,0,-1}, {1,1,1}, true);
  const auto nested_box = append_body(tilted, {.25,.25,-.5}, {.75,.75,.25}, false);
  pose_spline_test_model(tilted, tilt);
  std::vector<Id> tilted_faces, nested_faces;
  for (const auto &region : tilted_body) {
    tilted_faces.push_back(region.face);
  }
  for (const auto &region : nested_box) {
    nested_faces.push_back(region.face);
  }
  const std::array tilted_queries{tilt({.5,.5,1.0625}), tilt({.5,.5,1.1875})};
  const auto tilted_states = classify_body_points(tilted, tilted_faces, tilted_queries, {}, &error);
  require(tilted_states == std::vector{State::Inside, State::Outside},
          "A tilted spline body lost the exact classification direction: " + error);
  const auto cavity = boolean_bodies_result(tilted, tilted_faces, nested_faces,
                                            BooleanOperation::Subtract);
  require(cavity.succeeded() &&
              classify_body_point(*cavity.model, tilt({.5,.5,0}), {}, &error) == State::Outside &&
              classify_body_point(*cavity.model, tilted_queries[0], {}, &error) == State::Inside,
          "A tilted spline body lost its enclosed Boolean cavity: " + cavity.message);

  Model weighted = model;
  auto weighted_support = std::find_if(weighted.surfaces.begin(), weighted.surfaces.end(),
                                       [&](const Surface &s) {
    return s.id == face(weighted, spline_body[1].face)->surface;
  });
  auto weighted_net = std::make_shared<RationalBSplineSurface>(*weighted_support->spline);
  // W = (3+2*u)*(3+2*v). The Cartesian coordinates are x=u, y=v, and
  // z=1+u*v/4+4*u*(1-u)*v*(1-v)/W. The four existing straight edges still fit.
  constexpr std::array coordinates{0., .375, 1.};
  for (int v = 0; v < 3; ++v) {
    for (int u = 0; u < 3; ++u) {
      const double x = coordinates[u], y = coordinates[v];
      weighted_net->poles[v * 3 + u] = {x, y, 1 + .25 * x * y + (u == 1 && v == 1 ? .0625 : 0)};
      weighted_net->weights[v * 3 + u] = (3 + u) * (3 + v);
    }
  }
  weighted_support->spline = weighted_net;
  const Id weighted_id = weighted_support->id;
  const std::array weighted_queries{Vec3{.5, .5, 1.07}, Vec3{.5, .5, 1.085}};
  const std::vector weighted_expected{State::Inside, State::Outside};
  require(classify_body_points(weighted, original_faces, weighted_queries, {}, &error) ==
              weighted_expected,
          "Weighted spline classification lost the curved face: " + error);

  Model weighted_tilted = weighted;
  pose_spline_test_model(weighted_tilted, tilt);
  const std::array tilted_weighted_queries{tilt(weighted_queries[0]), tilt(weighted_queries[1])};
  require(classify_body_points(weighted_tilted, original_faces, tilted_weighted_queries, {}, &error) ==
              weighted_expected,
          "Weighted spline classification lost its tilted ray: " + error);

  Model weighted_perturbed = weighted;
  auto bent = std::make_shared<RationalBSplineSurface>(*weighted_net);
  bent->poles[4].x = std::nextafter(bent->poles[4].x, 1.);
  auto perturbed_support = std::find_if(weighted_perturbed.surfaces.begin(),
                                        weighted_perturbed.surfaces.end(),
                                        [&](const Surface &s) { return s.id == weighted_id; });
  perturbed_support->spline = bent;
  require(classify_body_points(weighted_perturbed, original_faces, weighted_queries, {}, &error) ==
              weighted_expected,
          "The certified nonlinear ray path lost a regular weighted spline: " + error);
  error.clear();

  std::vector<Id> cutter_faces;
  for (const auto &region : cutter) {
    cutter_faces.push_back(region.face);
  }
  const auto weighted_cut = boolean_bodies_result(
      weighted, original_faces, cutter_faces, BooleanOperation::Intersect);
  require(weighted_cut.succeeded() &&
              classify_body_point(*weighted_cut.model, {.75,.5,0}, {}, &error) == State::Inside &&
              classify_body_point(*weighted_cut.model, {.25,.5,0}, {}, &error) == State::Outside,
          "A box could not cut the weighted spline body: " + weighted_cut.message);

  // At u = v = .5 the exact roof height is 1.125. The points above and
  // below it force the axial ray to account for the curved support.
  const std::array<Vec3,9> queries{{{.5,.5,1.11}, {.5,.5,1.14}, {.5,.5,-2},
                                   {1.25,.5,1.125}, {.5,.5,1.125},
                                   {.5,.5,1.125+1e-10}, {.25,.5,0}, {.75,.5,0}, {1,.5,2}}};
  const std::vector<State> expected{State::Inside, State::Outside, State::Outside, State::Outside,
                                    State::Uncertain, State::Uncertain, State::Inside, State::Inside,
                                    State::Outside};
  const auto membership = classify_body_points(model,original_faces,queries,{},&error);
  require(membership && *membership == expected,"Closed spline body membership: "+error);
  const Face &roof = *face(model,spline_body[1].face);
  require(classify_face_trim_point(model,roof,queries[4],{},&error) == State::Inside &&
              classify_face_point(model,roof,queries[4],{},&error) == State::Uncertain &&
              classify_face_point(model,roof,queries[1],{},&error) == State::Outside,
          "Spline support contact was confused with trim membership: "+error);
  Model perturbed = model;
  auto roof_support = std::find_if(perturbed.surfaces.begin(),perturbed.surfaces.end(),
      [&](const Surface &s) { return s.id == roof.surface; });
  auto non_graph = std::make_shared<RationalBSplineSurface>(*roof_support->spline);
  for (size_t row = 0; row < non_graph->v_count; ++row) {
    // Keep the two axes independent, but break the affine coefficient identity.
    Vec3 &control = non_graph->poles[row * non_graph->u_count + 1];
    control.x = std::nextafter(control.x,1.);
  }
  roof_support->spline = non_graph;
  require(classify_body_points(perturbed,original_faces,queries,{},&error) == expected,
          "The bounded chart lost material or guessed a boundary contact: " + error);
  auto folded = std::make_shared<RationalBSplineSurface>(*non_graph);
  for (size_t row = 0; row < folded->v_count; ++row) {
    folded->poles[row * folded->u_count + 1].x = 4;
  }
  roof_support->spline = folded;
  size_t projection_work = 8192;
  require(!prove_regular_spline_projection(*folded, {{0, 0}, {1, 1}}, projection_work),
          "An overlapping spline projection was accepted as a graph");
  error.clear();
  const auto folded_membership = classify_body_points(perturbed, original_faces, queries, {}, &error);
  require(!folded_membership && !error.empty(),
          "A folded spline roof returned material membership: " + error);
  error.clear();

  const auto graph = build_analytic_operand_graph(model,spline_body,cutter,{},&error);
  require(graph && graph->cuts.size() == 4 && graph->partitions.size() == 4,error);
  std::map<Id,size_t> ends;
  Id spline_cut = 0;
  for (const auto &cut : graph->cuts) {
    const Edge &e = *edge(graph->model,cut.edge);
    ++ends[e.vertices[0]];
    ++ends[e.vertices[1]];
    const Curve &c = *curve(graph->model,e.curve);
    if (c.kind == CurveKind::BSpline) {
      const Vec3 chord_mid = (evaluate(c,e.start)+evaluate(c,e.end))*.5;
      require(!spline_cut && evaluate(c,(e.start+e.end)*.5).z == chord_mid.z+.0625,
              "Body graph replaced the curved cut with a straight chord");
      spline_cut = cut.intersection;
    }
  }
  require(spline_cut && ends.size() == 4 &&
              std::all_of(ends.begin(),ends.end(),[](const auto &v) { return v.second == 2; }),
          "Spline and planar cuts did not close with the same four native vertices");
  const auto pieces = prepare_analytic_operand_regions(*graph,spline_body,cutter,{},&error);
  require(pieces && pieces->operands[0].size() == 10 && pieces->operands[1].size() == 7 &&
              pieces->operand_shells[0].size() == 1 && pieces->operand_shells[1].size() == 1,error);
  auto overlapping = *graph;
  auto duplicate = *std::find_if(graph->cuts.begin(),graph->cuts.end(),
      [&](const IntersectionCut &cut) { return cut.intersection == spline_cut; });
  Edge copy = *edge(overlapping.model,duplicate.edge);
  copy.id = overlapping.model.next_id++;
  duplicate.intersection = graph->cuts.size()+1;
  duplicate.edge = copy.id;
  for (auto &arc : duplicate.uses)
    arc.use.edge = copy.id;
  overlapping.model.edges.push_back(copy);
  overlapping.cuts.push_back(std::move(duplicate));
  require(!prepare_analytic_operand_regions(overlapping,spline_body,cutter,{},&error) &&
              error.find("Spline cut contacts") != std::string::npos,
          "Automatic spline reconstruction accepted overlapping cuts: "+error);
  AnalyticOperandRegionOptions junction_limit;
  junction_limit.cuts.crossings.max_pairs = 1;
  require(!prepare_analytic_operand_regions(*graph,spline_body,cutter,junction_limit,&error) &&
              error.find("pair budget") != std::string::npos,
          "Automatic spline reconstruction published after exhausting its pair budget: "+error);
  error.clear();
  std::vector<Id> rebuilt_faces;
  for (const auto &piece : pieces->operands[0])
    rebuilt_faces.push_back(piece.region.face);
  const std::array<Vec3,5> rebuilt_queries{{{.25,.5,1.07}, {.25,.5,1.09}, {.75,.5,1.13},
                                           {.75,.5,1.15}, {.5,.5,0}}};
  // The last query is strictly inside. The vertical rays hit the retained
  // seams in both caps, so its membership is proved with an oblique ray.
  const std::vector<State> rebuilt_expected{State::Inside, State::Outside, State::Inside,
                                            State::Outside, State::Inside};
  const auto rebuilt = classify_body_points(
      pieces->partition.regions.model,rebuilt_faces,rebuilt_queries,{},&error);
  require(rebuilt && *rebuilt == rebuilt_expected,"Rebuilt spline body membership: "+error);

  // The cutter wall splits into a patch inside the spline body and a surrounding
  // region outside it. Test the same interior witnesses the Boolean stage uses.
  // Query the original operand to keep reconstruction seams out of the rays.
  const Model &rebuilt_model = pieces->partition.regions.model;
  std::vector<Vec3> witness_points;
  for (const auto &piece : pieces->operands[1]) {
    if (piece.source != cutter[4].face)
      continue;
    const Face &f = *face(rebuilt_model,piece.region.face);
    std::vector<std::vector<Coedge>> borders{f.outer};
    borders.insert(borders.end(),f.holes.begin(),f.holes.end());
    FaceRegionOptions policy;
    policy.orientation = f.orientation;
    policy.generate_witnesses = true;
    const FaceRegionRequest request{f.surface,borders,policy,piece.region.domain,true,f.id};
    const auto prepared = build_face_regions_batch(rebuilt_model,std::span(&request,1),&error);
    require(prepared && prepared->witnesses.size() == 1,"Cutter wall witness: "+error);
    witness_points.push_back(prepared->witnesses.front().position);
  }
  const auto states = classify_body_points(model,original_faces,witness_points,{},&error);
  require(states && states->size() == 2 &&
              std::count(states->begin(),states->end(),State::Inside) == 1 &&
              std::count(states->begin(),states->end(),State::Outside) == 1,
          "Cutter wall witnesses did not distinguish the material side: "+error);

  const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                              BooleanOperation::Subtract};
  const std::array<Vec3,4> material_queries{{{.25,.5,0}, {.75,.5,0}, {1.25,.5,0}, {2,.5,0}}};
  const std::array<std::vector<State>,3> expected_results{{
      {State::Inside,State::Inside,State::Inside,State::Outside},
      {State::Outside,State::Inside,State::Outside,State::Outside},
      {State::Inside,State::Outside,State::Outside,State::Outside}}};
  for (size_t i = 0; i < operations.size(); ++i) {
    const auto solved = boolean_analytic_face_groups(model,spline_body,cutter,operations[i],{},&error);
    require(solved && solved->shells.size() == 1,"Closed spline Boolean: "+error);
    const auto &output = solved->model;
    require(std::count_if(output.surfaces.begin(),output.surfaces.end(),[](const Surface &s) {
              return s.kind == SurfaceKind::BSpline;
            }) == 1 &&
                std::count_if(output.curves.begin(),output.curves.end(),[](const Curve &c) {
                  return c.kind == CurveKind::BSpline;
                }) == 1,
            "Spline Boolean lost the native roof or section curve");
    const auto material = classify_body_points(
        output,solved->shells.front(),material_queries,{},&error);
    require(material && *material == expected_results[i],"Spline Boolean material: "+error);
    const auto bytes = encode(output,{});
    const auto dispatched = boolean_bodies_result(model,original_faces,cutter_faces,operations[i]);
    require(dispatched.succeeded() && dispatched.diagnostics.path == BooleanPath::AnalyticRegions &&
                encode(*dispatched.model,{}) == bytes,
            "Native Boolean dispatch lost the analytic spline result: "+dispatched.message);
    const auto reopened = decode(bytes.data(),bytes.size(),&error);
    require(reopened && encode(reopened->model,{}) == bytes,
            "Spline Boolean result did not survive a native save/reload: "+error);
    const auto display = tessellate(reopened->model, 64, &error);
    require(bool(display), "Reopened spline Boolean could not be displayed: " + error);
    std::map<std::pair<int, int>, int> display_uses;
    for (const auto &polygon : display->polygons) {
      for (size_t j = 0; j < polygon.size(); ++j) {
        ++display_uses[std::minmax(polygon[j], polygon[(j + 1) % polygon.size()])];
      }
    }
    for (const auto &[vertices, uses] : display_uses) {
      require(vertices.first != vertices.second && uses == 2,
              "Spline Boolean display left a crack or duplicate edge");
    }
    const auto roof = std::find_if(output.faces.begin(), output.faces.end(), [&](const Face &f) {
      return surface(output, f.surface)->kind == SurfaceKind::BSpline;
    });
    require(std::count(display->face_source.begin(),
                       display->face_source.end(),
                       roof->group ? roof->group : roof->id) > 2,
            "Spline Boolean display flattened its curved face");
    if (operations[i] != BooleanOperation::Intersect)
      continue;
    Model with_second_roof = reopened->model;
    const auto lower_roof = append_body(with_second_roof,{0,0,-1},{1,1,1},
                                        true,false,{-.25,.25,-.1875});
    std::vector<Id> lower_roof_faces;
    for (const auto &region : lower_roof) {
      lower_roof_faces.push_back(region.face);
    }
    require(classify_body_point(with_second_roof, lower_roof_faces, {.75,0,-.875}, {}, &error) ==
                State::Outside,
            "A ray along a planar wall extension met its bounded face: " + error);
    const auto overlap = boolean_bodies_result(with_second_roof,solved->shells.front(),
                                                lower_roof_faces,BooleanOperation::Intersect);
    require(overlap.succeeded() && overlap.diagnostics.path == BooleanPath::AnalyticRegions &&
                classify_body_point(*overlap.model,{.625,.625,0},{},&error) == State::Inside &&
                classify_body_point(*overlap.model,{.875,.625,0},{},&error) == State::Outside,
            "A new roof cut against a previously trimmed wall failed: "+overlap.message+" "+error);
    // Their outer boxes overlap in height, so even the separated roof pair
    // needs subdivision before the planar cuts can be used.
    const std::array trimmed_operand{
        AnalyticFaceRegion{roof->id, SurfaceDomain{{0, 0}, {1, 1}}}};
    auto no_boxes = PlanarQuadricBatchOptions{};
    no_boxes.max_surface_box_visits = 1;
    const std::array opposing_roof{lower_roof[1]};
    require(!build_analytic_operand_graph(
                with_second_roof, trimmed_operand, opposing_roof, no_boxes, &error) &&
                error.find("exhausted its box budget") != std::string::npos,
            "Overlapping coarse spline bounds bypassed the shared box budget: " + error);

    Model crossing = reopened->model;
    const auto crossing_body = append_body(crossing, {0,0,-1}, {1,1,1}, true, false,
                                           {-.25,.25,0});
    const std::array crossing_roof{crossing_body[1]};
    const auto crossing_graph = build_analytic_operand_graph(
        crossing, trimmed_operand, crossing_roof, {}, &error);
    require(!crossing_graph && error.find("curved surface cuts") != std::string::npos,
            "An intersecting spline pair passed the separation check: " + error);
    error.clear();
    // A width of 7/8 needs rounded planar map coefficients. In the narrower
    // fixture the two sections also need a rounded vertical edge parameter.
    struct CutterBounds { double low_x, high_x, high_z; };
    for (const CutterBounds bounds : {CutterBounds{.25,1.25,2},{.375,1.25,2},{.375,.75,1.5}}) {
      Model next = reopened->model;
      const auto other = append_body(next,{bounds.low_x,.5,-2},{bounds.high_x,1.5,bounds.high_z},false);
      std::vector<Id> other_faces;
      for (const auto &region : other)
        other_faces.push_back(region.face);
      const auto chained = boolean_bodies_result(
          next,solved->shells.front(),other_faces,BooleanOperation::Intersect);
      require(chained.succeeded(),"A second spline cut failed: "+chained.message);
      require(classify_body_point(*chained.model,{.625,.75,0},{},&error) == State::Inside &&
                  classify_body_point(*chained.model,{.625,.25,0},{},&error) == State::Outside,
              "The second spline cut kept the wrong side: "+error);
      const Id cutter_plane = face(next,other[2].face)->surface;
      const Surface &original_plane = *surface(next,cutter_plane);
      const Surface *result_plane = surface(*chained.model,cutter_plane);
      require(result_plane && result_plane->origin == original_plane.origin &&
                  result_plane->u == original_plane.u && result_plane->v == original_plane.v,
              "Clipping changed the cutter's original planar coordinates");
      if (bounds.high_x == .75) {
        const auto vertex = std::find_if(chained.model->vertices.begin(),chained.model->vertices.end(),
            [](const Vertex &v) { return v.position == Vec3{.75,.5,1.140625}; });
        require(vertex != chained.model->vertices.end(),"Rounded cutter join lost its exact point");
        size_t sections = 0, original_line = 0;
        for (const Edge &e : chained.model->edges) {
          if (e.vertices[0] != vertex->id && e.vertices[1] != vertex->id) continue;
          const Curve &c = *curve(*chained.model,e.curve);
          sections += c.kind == CurveKind::BSpline;
          original_line += c.kind == CurveKind::Line &&
                           c.origin == Vec3{.75,.5,-2} && c.u == Vec3{0,0,3.5} &&
                           (e.start == 201./224 || e.end == 201./224);
        }
        require(sections == 2 && original_line == 1,
                "Two curved cuts and the original straight edge did not share the rounded join");
        require(classify_body_point(*chained.model,{.875,.75,0},{},&error) == State::Outside,
                "The rounded-border cut kept material outside the narrower cutter");
        const auto stored = encode(*chained.model,{});
        const auto loaded = decode(stored.data(),stored.size(),&error);
        require(loaded && encode(loaded->model,{}) == stored,
                "The rounded join changed on reload: "+error);
      }
    }
  }
  const auto no_cutter = boolean_bodies_result(model,original_faces,{},BooleanOperation::Union);
  require(no_cutter.succeeded() && no_cutter.model->faces.size() == original_faces.size() &&
              no_cutter.diagnostics.path == BooleanPath::EmptyOperand,
          "Empty operand discarded the native spline body: "+no_cutter.message);

  auto reversed = cutter;
  std::reverse(reversed.begin(),reversed.end());
  const auto swapped = build_analytic_operand_graph(model,reversed,spline_body,{},&error);
  require(swapped && encode(swapped->model,{}) == encode(graph->model,{}),
          "Shared spline body graph depended on face order or operand order: "+error);
  PlanarQuadricBatchOptions limited;
  limited.max_cuts = 3;
  require(!build_analytic_operand_graph(model,spline_body,cutter,limited) &&
              encode(model,{}) == before,
          "Body cut budget exhaustion published a partial graph or mutated the operands");

  Model span_model;
  const auto span_body = append_body(span_model,{0,0,-1},{.875,1,1},true,true);
  const auto span_cutter = append_body(span_model,{-.5,-.5,-2},{.5,1.5,2},false);
  const Id span_support = face(span_model,span_body[1].face)->surface;
  const auto span_before = encode(span_model,{});
  require(!span_before.empty(),"Closed operand with a rounded knot crossing could not be stored");
  const auto span_cut = boolean_analytic_face_groups(
      span_model,span_body,span_cutter,BooleanOperation::Intersect,{},&error);
  require(span_cut && span_cut->shells.size() == 1,
          "Rounded knot crossing failed a closed native Boolean: "+error);
  const auto span_bytes = encode(span_cut->model,{});
  auto span_reopened = decode(span_bytes.data(),span_bytes.size(),&error);
  require(span_reopened && encode(span_reopened->model,{}) == span_bytes &&
              encode(span_model,{}) == span_before,
          "Closed Boolean changed the source or lost its exact knot on reload: "+error);
  const std::vector<double> expected_knots{0,0,0,.375,.875,.875,.875};
  const Surface *kept_roof = surface(span_reopened->model,span_support);
  require(kept_roof && kept_roof->spline && kept_roof->spline->u_knots == expected_knots,
          "Closed Boolean replaced the two original roof spans");
  require(std::any_of(span_reopened->model.edges.begin(),span_reopened->model.edges.end(),
      [&](const Edge &e) {
        const Curve &c = *curve(span_reopened->model,e.curve);
        return c.kind == CurveKind::Line && c.origin == Vec3{0,0,1} &&
               c.u == Vec3{.875,0,0} && e.end == 4./7 &&
               vertex(span_reopened->model,e.vertices[1])->position == Vec3{.5,0,1};
      }),"Closed Boolean lost its rounded straight attachment");
  require(classify_body_point(span_reopened->model,{.40625,.75,0},{},&error) == State::Inside &&
              classify_body_point(span_reopened->model,{.625,.75,0},{},&error) == State::Outside,
          "Closed Boolean retained the wrong part of the roof: "+error);

  // Cross the retained interior knot in the other direction after reloading.
  const auto span_other = append_body(span_reopened->model,{-.5,.5,-2},{1.5,1.5,2},false);
  std::vector<Id> span_other_ids;
  for (const auto &region : span_other) {
    span_other_ids.push_back(region.face);
  }
  const auto span_chain = boolean_bodies_result(
      span_reopened->model,span_cut->shells.front(),span_other_ids,BooleanOperation::Intersect);
  require(span_chain.succeeded() && span_chain.diagnostics.path == BooleanPath::AnalyticRegions,
          "Reloaded two-span roof failed the second cut: "+span_chain.message);
  require(classify_body_point(*span_chain.model,{.40625,.75,0},{},&error) == State::Inside &&
              classify_body_point(*span_chain.model,{.40625,.25,0},{},&error) == State::Outside,
          "The second cut kept the wrong material around the interior knot: "+error);
  require(std::any_of(span_chain.model->curves.begin(),span_chain.model->curves.end(),
      [&](const Curve &c) {
        return c.kind == CurveKind::BSpline && c.spline->knots == expected_knots;
      }),"The second cut dropped its native internal knot");

  const auto use_flat_spline = [&](Model &object, Face &f) {
    auto found = std::find_if(object.surfaces.begin(), object.surfaces.end(),
        [&](const Surface &support) { return support.id == f.surface; });
    require(found != object.surfaces.end() && found->kind == SurfaceKind::Plane,
            "Flat spline fixture expected an original plane");
    Surface &frame = *found;
    const Vec3 p = frame.origin, u = frame.u, v = frame.v;
    for (Coedge &use : f.outer) {
      const Edge &e = *edge(object, use.edge);
      const auto map = planar_parameter_curve(*curve(object, e.curve), e, frame, 1e-9, &error);
      require(bool(map), error);
      use.parameter_curve = std::make_shared<const Curve>(*map);
    }
    auto support = bspline_surface({1,1,{0,0,1,1},{0,0,1,1},2,2,
                                   {p,p+u,p+v,p+u+v},{1,1,1,1}}, &error);
    require(bool(support), error);
    support->id = frame.id;
    frame = *support;
  };
  Model flat_body;
  append_body(flat_body, {0,0,0}, {1,1,1}, false);
  std::vector<Id> flat_ids;
  for (Face &f : flat_body.faces) {
    use_flat_spline(flat_body, f);
    flat_ids.push_back(f.id);
  }
  require(classify_body_point(flat_body, flat_ids, {.5,.5,.5}, {}, &error) == State::Inside &&
              classify_body_point(flat_body, flat_ids, {2,.25,.25}, {}, &error) == State::Outside,
          "Flat spline faces needed a shared non-axial ray: "+error);

  Model split_caps;
  append_body(split_caps, {0, 0, 0}, {1, 1, 1}, false);
  for (size_t index : {0, 1}) {
    Face triangle = split_caps.faces[index];
    const auto corner = [&](size_t i) {
      const Coedge &use = triangle.outer[i];
      return edge(split_caps, use.edge)->vertices[use.reversed ? 1 : 0];
    };
    const Id first = corner(0), third = corner(2);
    const auto diagonal = line(vertex(split_caps, first)->position,
                               vertex(split_caps, third)->position);
    require(diagonal && append_curve(split_caps, *diagonal, 0, 1, first, third, false, nullptr),
            "Could not split the cap along its diagonal");
    const Id seam = split_caps.edges.back().id;
    split_caps.faces[index].outer = {triangle.outer[0], triangle.outer[1], {seam, true}};
    triangle.id = split_caps.next_id++;
    auto support = *surface(split_caps, triangle.surface);
    support.id = split_caps.next_id++;
    split_caps.surfaces.push_back(support);
    triangle.surface = support.id;
    triangle.outer = {{seam, false}, triangle.outer[2], triangle.outer[3]};
    split_caps.faces.push_back(std::move(triangle));
  }
  use_flat_spline(split_caps, split_caps.faces[1]);
  require(validate_source_body(split_caps, split_caps.faces.front().id, &error), error);
  // Both axial rays from the interior sample hit a retained cap seam.
  require(classify_body_point(split_caps, {.5, .5, .5}, {}, &error) == State::Inside &&
              classify_body_point(split_caps, {.5, .5, 1}, {}, &error) == State::Boundary,
          "A point under two coincident trim seams needs an oblique ray: " + error);

  // Place the original closed operands in world space while keeping their
  // parameter charts and shell orientation.
  const auto check_placement = [&](auto direction, bool spline_floor = false) {
    const auto point = [&](Vec3 p) { return direction(p) + Vec3{8,-4,2}; };
    Model placed = model;
    if (spline_floor) {
      // The flat floor can use several rays while the roof has only one.
      use_flat_spline(placed, placed.faces.front());
    }
    for (Vertex &v : placed.vertices) {
      v.position = point(v.position);
    }
    for (Curve &c : placed.curves) {
      require(c.kind == CurveKind::Line,"Placed fixture expected original straight borders");
      c.origin = point(c.origin);
      c.u = direction(c.u);
    }
    for (Surface &s : placed.surfaces) {
      if (s.kind == SurfaceKind::BSpline) {
        auto data = std::make_shared<RationalBSplineSurface>(*s.spline);
        for (Vec3 &pole : data->poles) {
          pole = point(pole);
        }
        s.spline = data;
      }
      else {
        s.origin = point(s.origin);
        s.u = direction(s.u);
        s.v = direction(s.v);
      }
    }
    auto placed_queries = queries;
    std::transform(queries.begin(),queries.end(),placed_queries.begin(),point);
    const auto placed_membership = classify_body_points(placed,original_faces,placed_queries,{},&error);
    require(placed_membership && *placed_membership == expected,
            "Placed spline roof classification selected the wrong side: "+error);
    if (spline_floor) {
      auto reversed_faces = original_faces;
      std::reverse(reversed_faces.begin(),reversed_faces.end());
      const auto reversed = classify_body_points(placed,reversed_faces,placed_queries,{},&error);
      require(reversed && *reversed == expected,
              "Shared spline classification ray depended on face order: "+error);

      Model incompatible = placed;
      Surface &floor = incompatible.surfaces.front();
      RationalBSplineSurface bent{2,2,{0,0,0,1,1,1},{0,0,0,1,1,1},3,3,{},
                                   std::vector<double>(9,1)};
      for (double v : {0.,.5,1.}) {
        for (double u : {0.,.5,1.}) {
          const auto sample = evaluate_spline(*floor.spline,u,v);
          require(bool(sample),"Could not construct the incompatible floor");
          Vec3 p = sample->position;
          if (u == .5 && v == .5) p.z += .125;
          bent.poles.push_back(p);
        }
      }
      floor.spline = std::make_shared<const RationalBSplineSurface>(std::move(bent));
      const Vec3 center = point({.5, .5, -1}) + Vec3{0, 0, .03125};
      const std::array bent_queries{center - Vec3{0, 0, .015625},
                                    center + Vec3{0, 0, .015625},
                                    center};
      const std::vector bent_expected{State::Outside, State::Inside, State::Uncertain};
      require(validate_source(incompatible) &&
                  classify_body_points(incompatible, original_faces, bent_queries, {}, &error) ==
                      bent_expected &&
                  classify_body_points(incompatible, reversed_faces, bent_queries, {}, &error) ==
                      bent_expected,
              "The bounded ray lost strict membership with differently oriented curved faces: " +
                  error);
    }
    const Face &placed_roof = *face(placed,spline_body[1].face);
    const double uv_step = 1e-9 / length(direction({0,1,0}));
    require(classify_face_trim_point(placed,placed_roof,point({.5,1+.75*uv_step,1}),{},&error) ==
                State::Uncertain &&
                classify_face_trim_point(placed,placed_roof,point({.5,1+20*uv_step,1}),{},&error) ==
                    State::Outside,
            "Scaled spline trim used the wrong world-space distance tolerance: "+error);
    const auto placed_cut = boolean_bodies_result(
        placed,original_faces,cutter_faces,BooleanOperation::Intersect);
    require(placed_cut.succeeded() && placed_cut.diagnostics.path == BooleanPath::AnalyticRegions,
            "Placed spline Boolean failed: "+placed_cut.message);
    require(classify_body_point(*placed_cut.model,point({.75,.5,1}),{},&error) == State::Inside &&
                classify_body_point(*placed_cut.model,point({.25,.5,1}),{},&error) == State::Outside,
            "Placed spline Boolean retained the wrong material: "+error);
    if (spline_floor) {
      auto reversed_faces = original_faces;
      std::reverse(reversed_faces.begin(), reversed_faces.end());
      const auto reversed_cut = boolean_bodies_result(
          placed, reversed_faces, cutter_faces, BooleanOperation::Intersect);
      require(reversed_cut.succeeded() &&
                  encode(*reversed_cut.model,{}) == encode(*placed_cut.model,{}),
              "Mixed spline Boolean changed when the operand face order was reversed");
    }
  };
  check_placement([](Vec3 p) { return Vec3{2*p.x,-.5*p.y,-p.z}; });
  check_placement([](Vec3 p) { return Vec3{3*p.x+.5*p.y,-.5*p.y,-p.z}; });
  check_placement([](Vec3 p) { return Vec3{p.x-p.y,p.x+p.y,p.z}; });
  check_placement([](Vec3 p) { return Vec3{p.x+p.z,p.y,p.z-p.x}; });
  check_placement([](Vec3 p) { return Vec3{p.x+p.z,p.y,p.z-p.x}; },true);
}

void check_rounded_line_event_identity()
{
  Model model;
  std::string error;
  const auto c = line({-2,0,0},{1.5,0,0},&error);
  require(c && append_curve(model,*c,0,1,0,0,false,nullptr,&error),error);
  const auto before = encode(model,{});
  constexpr double t = 4./7;
  const Edge &e = model.edges.front();
  std::array<IntersectionEvent,2> events{{{1,{0,0,0},{{e.id,t,true}}},
                                         {2,{0,0,0},{{e.id,t,true}}}}};
  const auto shared = reconcile_intersection_events(model,events,1e-9,&error);
  require(shared && shared->vertices[0].vertex == shared->vertices[1].vertex &&
              shared->partitions.size() == 1,
          "Rounded trim witnesses for one exact point failed to join: "+error);
  require(!reconcile_intersection_events(model,events,1e-18,&error) &&
              error.find("lacks an exact line point") != std::string::npos,
          "An insufficient error budget accepted a rounded line parameter: "+error);
  events[1].position.y = 0x1p-60;
  require(!reconcile_intersection_events(model,events,1e-9,&error) &&
              error.find("lacks an exact line point") != std::string::npos,
          "A nearby off-line point was accepted as exact: "+error);
  events[1].position.y = 0;
  events[1].position.x = 0x1p-60;
  require(!reconcile_intersection_events(model,events,1e-9,&error) &&
              error.find("conflicting point identities") != std::string::npos &&
              encode(model,{}) == before,
          "Different exact line points merged through one rounded parameter: "+error);
  events[1].position = {};
  events[1].attachments.front().rounded_line_point = false;
  require(!reconcile_intersection_events(model,events,1e-9,&error) &&
              error.find("conflicting point identities") != std::string::npos,
          "An unproved event claimed a rounded attachment: "+error);
}
}
static void check_finite_shared_isoline_endpoint()
{
  for (const double corner : {1., .75}) {
    Model model;
    std::map<std::array<double, 3>, Id> vertex_ids;
    const auto vertex_id = [&](Vec3 point) {
      const auto [found, fresh] = vertex_ids.try_emplace(
          {point.x, point.y, point.z}, model.next_id);
      if (fresh) {
        model.vertices.push_back({model.next_id++, point});
      }
      return found->second;
    };
    std::string error;
    const auto add_face = [&](Surface support, const std::vector<Vec3> &outline) {
      support.id = model.next_id++;
      model.surfaces.push_back(support);
      Face face;
      face.id = model.next_id++;
      face.surface = support.id;
      for (size_t i = 0; i < outline.size(); ++i) {
        const Vec3 a = outline[i], b = outline[(i + 1) % outline.size()];
        const Id first = vertex_id(a), last = vertex_id(b);
        require(append_curve(model, *line(a, b), 0, 1, first, last, false, nullptr, &error),
                error);
        Coedge use{model.edges.back().id, false};
        if (support.kind == SurfaceKind::BSpline) {
          const auto map = line({a.x, a.y, 0}, {b.x, b.y, 0});
          use.parameter_curve = std::make_shared<const Curve>(*map);
        }
        face.outer.push_back(std::move(use));
      }
      model.faces.push_back(std::move(face));
      return model.faces.back().id;
    };
    const std::vector<Vec3> roof{{0, 0, 1}, {1, 0, 1}, {1, 1, 2}, {0, 1, 1}};
    const auto support = bspline_surface(
        {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
         {roof[0], roof[1], roof[3], roof[2]}, {1, 1, 1, 1}});
    require(bool(support), "Could not build the finite roof fixture");
    const Id sheet = add_face(*support, roof);
    const Surface wall{0, SurfaceKind::Plane, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}};
    const Id flat = add_face(wall,
                             {{-.25, 1, -.5}, {1.75, 1, -.5}, {1.75, 1, 2.75},
                              {corner, 1, 1 + corner}, {corner, 1, .5}, {-.25, 1, .5}});
    const auto graph = build_spline_plane_face_graph(
        model, sheet, flat, {{0, 0}, {1, 1}}, {}, &error);
    if (corner == 1) {
      require(graph && graph->cuts.empty(),
              "The finite roof shares only a native endpoint with the wall: " + error);
    }
    else {
      require(graph && graph->cuts.empty() && graph->vertices.size() == 2 &&
                  graph->partitions.size() == 2,
              "A shared boundary interval must split both original rims: " + error);
      for (const Vec3 point : {Vec3{corner, 1, 1 + corner}, Vec3{1, 1, 2}}) {
        require(std::ranges::any_of(graph->vertices, [&](const IntersectionVertex &contact) {
          return vertex(graph->model, contact.vertex)->position == point;
        }), "The shared boundary interval lost a native endpoint");
      }
    }
  }
}

static void check_stepped_planar_face_shares_rounded_ruling()
{
  // The exact U of the plane section is irrational. The shared rim stores
  // the rounded value and ends where the planar outline steps in or out.
  const double u = std::sqrt(.5);
  const SurfaceDomain chart{{0, 0}, {1, 1}};
  RationalBSplineSurface surface_data{
      2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
      {{0, 0, -1}, {.5, 0, -1}, {1, 0, 1}, {0, 1, -1}, {.5, 1, -1}, {1, 1, 1}},
      {1, 1, 1, 1, 1, 1}};
  const auto roof = bspline_surface(surface_data);
  require(bool(roof), "Could not build the ruled spline test surface");

  enum class TrimLayout { SharedStep, CrossingStep, Separated, Sloped, PlanarCap, HoledCap };
  for (const TrimLayout layout : {TrimLayout::SharedStep,
                                 TrimLayout::CrossingStep,
                                 TrimLayout::Separated,
                                 TrimLayout::Sloped,
                                 TrimLayout::PlanarCap,
                                 TrimLayout::HoledCap})
  {
    const double step = layout == TrimLayout::CrossingStep ? 1. : -.5;
    const bool separate = layout == TrimLayout::Separated || layout == TrimLayout::Sloped;
    const bool capped = layout == TrimLayout::PlanarCap || layout == TrimLayout::HoledCap;
    Model model;
    std::string error;
    std::map<std::array<double, 3>, Id> vertices;
    const auto vertex_at = [&](Vec3 point) {
      const auto [item, inserted] = vertices.try_emplace(
          std::array{point.x, point.y, point.z}, model.next_id);
      if (inserted) {
        model.vertices.push_back({model.next_id++, point});
      }
      return item->second;
    };
    const auto add_edge = [&](const Curve &curve, double first, double last, Vec3 a, Vec3 b) {
      require(append_curve(model, curve, first, last, vertex_at(a), vertex_at(b), false,
                           nullptr, &error), error);
      return model.edges.back().id;
    };
    const auto new_face = [&](Surface support) {
      support.id = model.next_id++;
      model.surfaces.push_back(std::move(support));
      Face face;
      face.id = model.next_id++;
      face.surface = model.surfaces.back().id;
      return face;
    };
    Face sheet = new_face(*roof);
    std::vector<Vec3> roof_points{{u, 0, 0}, {1, 0, 1}, {1, 1, 1},
                                  {u, 1, 0}, {u, .75, 0}, {u, .25, 0}};
    if (layout == TrimLayout::Separated) {
      for (Vec3 &point : roof_points) {
        point.y = .75 + .25 * point.y;
      }
    }
    else if (layout == TrimLayout::Sloped) {
      // The full face bounds overlap the wall. At the root U, the sloping
      // trim keeps every point of the roof above the wall's Y extent.
      roof_points = {{0, 0, -1}, {1, .875, 1}, {1, 1, 1}, {0, 1, -1}};
    }
    else if (capped) {
      roof_points = {{u, 0, 0}, {1, 0, 1}, {1, 1, 1}, {u, 1, 0}, {u, .25, 0}};
    }
    Id rim = 0;
    for (size_t i = 0; i < roof_points.size(); ++i) {
      const Vec3 a = roof_points[i], b = roof_points[(i + 1) % roof_points.size()];
      Coedge use;
      Curve map;
      if (a.x != b.x) {
        const double slope = (b.y - a.y) / (b.x - a.x);
        const double origin = a.y - slope * a.x;
        const auto curve = bspline_curve(
            {2,
             surface_data.u_knots,
             {{0, origin, -1}, {.5, origin + .5 * slope, -1}, {1, origin + slope, 1}},
             {1, 1, 1}});
        require(bool(curve), "Could not build the roof profile");
        if (a.x < b.x) {
          use.edge = add_edge(*curve, a.x, b.x, a, b);
        }
        else {
          use.edge = add_edge(*curve, b.x, a.x, b, a);
          use.reversed = true;
        }
        map.u = {1, slope, 0};
        map.origin.y = origin;
      }
      else {
        use.edge = add_edge(*line(a, b), 0, 1, a, b);
        map = *line({a.x, a.y, 0}, {b.x, b.y, 0});
      }
      if (i == (capped ? 3 : 4)) {
        rim = use.edge;
      }
      use.parameter_curve = std::make_shared<const Curve>(std::move(map));
      sheet.outer.push_back(std::move(use));
    }
    model.faces.push_back(sheet);

    Face flat = new_face(Surface{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}});
    std::vector<Vec3> flat_points{{-1, 0, 0}, {step, 0, 0}, {step, .25, 0}, {u, .25, 0},
                                  {u, .75, 0}, {-.5, .75, 0}, {-.5, 1, 0}, {-1, 1, 0}};
    if (separate) {
      // The untrimmed ruling still reaches this outline. The actual roof
      // starts above the extent of the flat face along the ruling axis.
      for (Vec3 &point : flat_points) {
        point.y *= .5;
      }
    }
    else if (capped) {
      flat_points = {{-.5, .25, 0}, {u, .25, 0}, {1.25, .25, 0},
                     {1.25, 1.25, 0}, {-.5, 1.25, 0}};
    }
    for (size_t i = 0; i < flat_points.size(); ++i) {
      const Vec3 a = flat_points[i], b = flat_points[(i + 1) % flat_points.size()];
      flat.outer.push_back((i == 3 && !separate && !capped) ?
                               Coedge{rim, true} :
                               Coedge{add_edge(*line(a, b), 0, 1, a, b), false});
    }
    if (layout == TrimLayout::HoledCap) {
      const std::array hole{Vec3{.625, .625, 0}, Vec3{.625, .875, 0},
                            Vec3{.875, .875, 0}, Vec3{.875, .625, 0}};
      flat.holes.emplace_back();
      for (size_t i = 0; i < hole.size(); ++i) {
        const Vec3 a = hole[i], b = hole[(i + 1) % hole.size()];
        flat.holes.back().push_back({add_edge(*line(a, b), 0, 1, a, b), false});
      }
    }
    model.faces.push_back(flat);

    const auto before = encode(model, {});
    const auto result = build_spline_plane_face_graph(model, sheet.id, flat.id, chart, {}, &error);
    if (layout == TrimLayout::PlanarCap) {
      require(result && result->cuts.size() == 1 && result->cuts.front().edge == rim &&
                  result->vertices.size() == 2,
              "The planar cap could not reuse the native ruling: " + error);
    }
    else if (layout == TrimLayout::HoledCap) {
      if (result) {
        const auto original = edge(model, rim)->vertices;
        require(std::ranges::none_of(result->cuts, [&](const auto &cut) {
                  const auto ends = edge(result->model, cut.edge)->vertices;
                  return std::minmax(ends[0], ends[1]) == std::minmax(original[0], original[1]);
                }),
                "The native ruling crossed a hole in the receiving face");
      }
    }
    else if (separate) {
      require(result && result->cuts.empty() && result->vertices.empty() &&
                  result->partitions.empty(),
              "The ruling does not reach the finite planar face: " + error);
    }
    else if (step < u) {
      require(result && result->cuts.empty() && result->vertices.empty() &&
                  result->partitions.empty(),
              "The saved rim covers the stepped planar face's entire section: " + error);
    }
    else {
      require(!result || !result->cuts.empty() || !result->partitions.empty(),
              "Reusing the saved rim lost a section through the planar step");
    }
    require(encode(model, {}) == before, "The shared ruling changed its input topology");
  }
}

static void check_saved_axial_rim_against_planar_face()
{
  // The upper ruling row reaches the cutting plane only for U >= .5.
  // The saved rim spans that part of the roof's trimmed chart.
  const auto sheet = bspline_surface(
      {2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
       {{0, 0, 0}, {.5, 0, 0}, {1, 0, 2}, {0, 1, 0}, {.5, 1.5, 0}, {1, 2, 2}},
       {1, 1, 1, 1, 1, 1}});
  const auto roof = bspline_curve(
      {2, {0, 0, 0, 1, 1, 1}, {{.5, 1.5, .5}, {.75, 1.75, 1}, {1, 2, 2}}, {1, 1, 1}});
  require(sheet && roof, "Could not construct the saved axial rim fixture");
  enum class WallLayout { Flat, Holed, Shared, Crossing };
  for (const WallLayout layout :
       {WallLayout::Flat, WallLayout::Holed, WallLayout::Shared, WallLayout::Crossing})
  {
    const bool shared = layout == WallLayout::Shared || layout == WallLayout::Crossing;
    Model model;
    std::string error;
    const auto vertex_at = [&](Vec3 point) {
      const auto found = std::ranges::find(model.vertices, point, &Vertex::position);
      if (found != model.vertices.end()) {
        return found->id;
      }
      model.vertices.push_back({model.next_id++, point});
      return model.vertices.back().id;
    };
    const auto add_edge = [&](const Curve &curve) {
      const Id start = vertex_at(evaluate(curve, 0));
      const Id end = vertex_at(evaluate(curve, 1));
      require(append_curve(model, curve, 0, 1, start, end, false, nullptr, &error), error);
      return model.edges.back().id;
    };
    const auto new_face = [&](Surface support) {
      support.id = model.next_id++;
      model.surfaces.push_back(std::move(support));
      Face face;
      face.id = model.next_id++;
      face.surface = model.surfaces.back().id;
      return face;
    };

    Face spline = new_face(*sheet);
    const Id roof_id = add_edge(*roof);
    const Id side_id = add_edge(*line({1, 2, 2}, {1, 1.5, 2}));
    spline.outer = {
        {roof_id, false, std::make_shared<const Curve>(*line({.5, 1, 0}, {1, 1, 0}))},
        {side_id, false, std::make_shared<const Curve>(*line({1, 1, 0}, {1, .75, 0}))},
    };
    const auto add_rim = [&](double a, double b) {
      const auto curve = bspline_curve(
          {2,
           {0, 0, 0, 1, 1, 1},
           {{a, 1.5, 2 * a * a}, {std::midpoint(a, b), 1.5, 2 * a * b}, {b, 1.5, 2 * b * b}},
           {1, 1, 1}});
      const double weight = 1 + std::midpoint(a, b);
      const auto map = bspline_curve(
          {2,
           {0, 0, 0, 1, 1, 1},
           {{a, 1.5 / (1 + a), 0},
            {std::midpoint(a * (1 + b), b * (1 + a)) / weight, 1.5 / weight, 0},
            {b, 1.5 / (1 + b), 0}},
           {1 + a, weight, 1 + b}});
      require(curve && map, "Could not construct a native axial rim");
      const Id id = add_edge(*curve);
      spline.outer.push_back({id, true, std::make_shared<const Curve>(*map)});
      return id;
    };
    if (shared) {
      add_rim(.875, 1);
    }
    const Id rim_id = shared ? add_rim(.625, .875) : add_rim(.5, 1);
    if (shared) {
      add_rim(.5, .625);
    }
    model.faces.push_back(spline);

    Face flat = new_face(
        Surface{0, SurfaceKind::Plane, {0, 1.5, 0}, {1, 0, 0}, {0, 0, 1}});
    const auto loop = [&](const std::array<Vec3, 4> &corners) {
      std::vector<Coedge> uses;
      for (size_t i = 0; i < corners.size(); ++i) {
        uses.push_back({add_edge(*line(corners[i], corners[(i + 1) % corners.size()])), false});
      }
      return uses;
    };
    if (shared) {
      const Vec3 left{-1, 1.5, 0};
      const Vec3 right{layout == WallLayout::Crossing ? .75 : -.125, 1.5, 0};
      const Vec3 low{.625, 1.5, 2 * .625 * .625}, high{.875, 1.5, 2 * .875 * .875};
      const Vec3 cap{-1, 1.5, high.z};
      flat.outer = {{add_edge(*line(left, right)), false},
                    {add_edge(*line(right, low)), false},
                    {rim_id, false},
                    {add_edge(*line(high, cap)), false},
                    {add_edge(*line(cap, left)), false}};
    }
    else {
      flat.outer = loop({Vec3{0, 1.5, 0}, Vec3{2, 1.5, 0}, Vec3{2, 1.5, 3}, Vec3{0, 1.5, 3}});
      if (layout == WallLayout::Holed) {
        flat.holes.push_back(loop({Vec3{.625, 1.5, .625}, Vec3{.625, 1.5, 1.75},
                                   Vec3{.875, 1.5, 1.75}, Vec3{.875, 1.5, .625}}));
      }
    }
    model.faces.push_back(flat);

    const auto before = encode(model, {});
    const auto result = build_spline_plane_face_graph(
        model, spline.id, flat.id, {{0, 0}, {1, 1}}, {}, &error);
    if (layout == WallLayout::Flat) {
      require(result && result->cuts.size() == 1 && result->cuts.front().edge == rim_id &&
                  result->vertices.size() == 2,
              "The bounded wall could not reuse the entire original axial rim: " + error);
    }
    else if (layout == WallLayout::Shared) {
      require(result && result->cuts.empty() && result->vertices.empty(),
              "Both continuations clear the shared axial rim: " + error);
    }
    else if (layout == WallLayout::Crossing) {
      require(!result || !result->cuts.empty() || !result->partitions.empty(),
              "A shared axial rim hid a continuation inside the planar face");
    }
    else if (result) {
      const auto original = edge(model, rim_id)->vertices;
      require(std::ranges::none_of(result->cuts, [&](const auto &cut) {
                const auto ends = edge(result->model, cut.edge)->vertices;
                return std::minmax(ends[0], ends[1]) == std::minmax(original[0], original[1]);
              }),
              "The saved axial rim cut across a hole in its receiving face");
    }
    require(encode(model, {}) == before, "The axial rim query changed the input geometry");
  }
}

static void check_clamped_isoline_uses_shared_native_rim()
{
  // The native line evaluates the saved split with a rounded world position.
  // Both chart borders must retain that same edge and its original parameter.
  constexpr double first = .36112296208739281, last = 2.565769133448963;
  constexpr double split = .9247133888392689;
  const auto sheet = bspline_surface(
      {2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
       {{0, first, .5}, {.5, first, .5}, {1, first, 2.5},
        {0, last, .5}, {.5, last, .5}, {1, last, 2.5}},
       {1, 1, 1, 1, 1, 1}});
  require(bool(sheet), "Could not construct the clamped ruling surface");
  enum class Continuation { None, EntersWall, OutsideWall };
  for (const auto continuation :
       {Continuation::None, Continuation::EntersWall, Continuation::OutsideWall})
  {
    Model model;
    std::string error;
    const auto vertex_at = [&](Vec3 point) {
      const auto found = std::ranges::find(model.vertices, point, &Vertex::position);
      if (found != model.vertices.end()) {
        return found->id;
      }
      model.vertices.push_back({model.next_id++, point});
      return model.vertices.back().id;
    };
    const auto add_edge = [&](const Curve &curve, double low = 0, double high = 1) {
      const Id start = vertex_at(evaluate(curve, low)), end = vertex_at(evaluate(curve, high));
      require(append_curve(model, curve, low, high, start, end, false, nullptr, &error), error);
      return model.edges.back().id;
    };
    const auto new_face = [&](Surface support) {
      support.id = model.next_id++;
      model.surfaces.push_back(std::move(support));
      Face face;
      face.id = model.next_id++;
      face.surface = model.surfaces.back().id;
      return face;
    };

    const Curve ruling{0, CurveKind::Line, {0, first, .5}, {0, last - first, 0}};
    const auto chart_ruling = std::make_shared<const Curve>(Curve{0, CurveKind::Line, {}, {0, 1, 0}});
    const Id shared = add_edge(ruling, split, 1);
    const Vec3 a = evaluate(ruling, split), b = evaluate(ruling, 1), c{.5, last, 1};
    const double lower = continuation == Continuation::None ? split : .8;
    const Vec3 d = evaluate(ruling, lower);
    const auto upper = bspline_curve(
        {2, {0, 0, 0, 1, 1, 1}, {b, {.25, last, .5}, c}, {1, 1, 1}});
    const auto lower_curve = bspline_curve(
        {2, {0, 0, 0, 1, 1, 1}, {c, {.25, std::midpoint(last, d.y), .5}, d}, {1, 1, 1}});
    require(upper && lower_curve, "Could not build the remaining spline borders");
    Face curved = new_face(*sheet);
    if (continuation != Continuation::None) {
      curved.outer.push_back({add_edge(ruling, lower, split), false, chart_ruling});
    }
    curved.outer.push_back({shared, false, chart_ruling});
    curved.outer.push_back({add_edge(*upper), false,
                            std::make_shared<const Curve>(*line({0, 1, 0}, {.5, 1, 0}))});
    curved.outer.push_back({add_edge(*lower_curve), false,
                            std::make_shared<const Curve>(*line({.5, 1, 0}, {0, lower, 0}))});
    model.faces.push_back(curved);

    Face flat = new_face(Surface{0, SurfaceKind::Plane, {}, {0, 1, 0}, {0, 0, 1}});
    if (continuation == Continuation::OutsideWall) {
      const Vec3 bottom{0, last, 0};
      const auto border = bspline_curve(
          {2, {0, 0, 0, 1, 1, 1}, {a, {0, a.y, .25}, bottom}, {1, 1, 1}});
      require(bool(border), "Could not build the finite wall's curved border");
      flat.outer = {{add_edge(*line(bottom, b)), false}, {shared, true},
                    {add_edge(*border), false}};
    }
    else {
      const std::array outline{Vec3{0, 0, 0}, Vec3{0, 3, 0}, Vec3{0, 3, .5},
                               b, a, Vec3{0, 0, .5}};
      for (size_t i = 0; i < outline.size(); ++i) {
        flat.outer.push_back(i == 3 ? Coedge{shared, true} :
            Coedge{add_edge(*line(outline[i], outline[(i + 1) % outline.size()])), false});
      }
    }
    model.faces.push_back(flat);
    const auto before = encode(model, {});
    const auto result = build_spline_plane_face_graph(
        model, curved.id, flat.id, {{0, 0}, {1, 1}}, {}, &error);
    if (continuation == Continuation::EntersWall) {
      require(!result || !result->cuts.empty() || !result->vertices.empty() ||
                  !result->partitions.empty(),
              "A shared clamped rim hid another coincident trim");
    }
    else {
      require(result && result->cuts.empty() && result->vertices.empty() &&
                  result->partitions.empty(),
              "The complete clamped section was already a shared native rim: " + error);
    }
    require(encode(model, {}) == before, "The clamped ruling changed the input geometry");
  }
}

static void check_saved_perpendicular_ruling_rim()
{
  for (const bool interrupted : {false, true}) {
    Model model;
    std::string error;
    const auto add_surface = [&](RationalBSplineSurface geometry) {
      auto support = bspline_surface(std::move(geometry));
      require(bool(support), "Invalid ruled support");
      support->id = model.next_id++;
      model.surfaces.push_back(*support);
      return support->id;
    };
    const Id drawing = add_surface(
        {2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1}, 3, 2,
         {{0, 0, 1}, {0, 0, 1.5}, {1, 0, 2},
          {0, 2, 1}, {0, 2.5, 1.5}, {1, 3, 2}}, {1, 1, 1, 1, 1, 1}});
    const Id receiving = add_surface(
        {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
         {{.25, .5, 0}, {.25, 2.5, 4}, {2.25, .5, 0}, {2.25, 2.5, 4}}, {1, 1, 1, 1}});
    const auto vertex_at = [&](Vec3 point) {
      const auto found = std::ranges::find(model.vertices, point, &Vertex::position);
      if (found != model.vertices.end()) {
        return found->id;
      }
      model.vertices.push_back({model.next_id++, point});
      return model.vertices.back().id;
    };
    const auto add_edge = [&](const Curve &curve, double low, double high) {
      const Id a = vertex_at(evaluate(curve, low)), b = vertex_at(evaluate(curve, high));
      require(append_curve(model, curve, low, high, a, b, false, nullptr, &error), error);
      return model.edges.back().id;
    };
    const auto map = [](Vec3 a, Vec3 b) { return std::make_shared<const Curve>(*line(a, b)); };
    const auto stroke = [&](Id support, Vec3 a, Vec3 b) {
      const auto &spline = *surface(model, support)->spline;
      const Vec3 first = evaluate_spline(spline, a.x, a.y)->position;
      const Vec3 last = evaluate_spline(spline, b.x, b.y)->position;
      return Coedge{add_edge(*line(first, last), 0, 1), false, map(a, b)};
    };
    const auto make_face = [&](Id support, std::vector<Coedge> outer,
                                std::vector<std::vector<Coedge>> holes = {}) {
      Face face;
      face.id = model.next_id++;
      face.surface = support;
      face.outer = std::move(outer);
      face.holes = std::move(holes);
      model.faces.push_back(std::move(face));
      return model.faces.back().id;
    };
    constexpr double start = .5, end = 1.;
    const auto section = bspline_curve(
        {2, {0, 0, 0, 1, 1, 1}, {{0, 1, 1}, {0, 1.25, 1.5}, {1, 1.5, 2}}, {1, 1, 1}});
    const auto top = bspline_curve(
        {2, {0, 0, 0, 1, 1, 1}, {{0, 2, 1}, {0, 2.5, 1.5}, {1, 3, 2}}, {1, 1, 1}});
    const auto receiving_uv = bspline_curve(
        {2, {start, start, start, end, end, end},
         {{.375, 0, 0}, {.4375, .125, 0}, {.5, .375, 0}}, {1, 1, 1}});
    require(section && top && receiving_uv, "Could not construct the saved rim fixture");
    const Id rim = add_edge(*section, start, end);
    const Id owner = make_face(
        drawing,
        {{rim, false, map({0, .5, 0}, {1, .5, 0})},
         stroke(drawing, {1, .5, 0}, {1, 1, 0}),
         {add_edge(*top, start, end), true, map({0, 1, 0}, {1, 1, 0})},
         stroke(drawing, {.5, 1, 0}, {.5, .5, 0})});
    make_face(receiving, {stroke(receiving, {.375, 0, 0}, {.5, 0, 0}),
                          stroke(receiving, {.5, 0, 0}, {.5, .375, 0}),
                          {rim, true, std::make_shared<const Curve>(*receiving_uv)}});
    std::vector<std::vector<Coedge>> holes;
    if (interrupted) {
      const Vec3 a{.40625, .03125, 0}, b{.40625, .3125, 0};
      const Vec3 c{.46875, .3125, 0}, d{.46875, .03125, 0};
      holes.push_back({stroke(receiving, a, b), stroke(receiving, b, c),
                       stroke(receiving, c, d), stroke(receiving, d, a)});
    }
    const Id target = make_face(
        receiving,
        {stroke(receiving, {0, 0, 0}, {.375, 0, 0}),
         stroke(receiving, {.375, 0, 0}, {1, 0, 0}),
         stroke(receiving, {1, 0, 0}, {1, 1, 0}),
         stroke(receiving, {1, 1, 0}, {0, 1, 0}),
         stroke(receiving, {0, 1, 0}, {0, 0, 0})},
        std::move(holes));
    require(validate_source(model, &error), error);
    const auto before = encode(model, {});
    size_t chart_work = 524288;
    const SurfaceDomain chart;
    std::optional<detail::SplinePlaneFaceCuts> result;
    try {
      result = detail::collect_spline_spline_face_cuts(
          model, {owner, target}, {chart, chart}, {}, 1048576, 4096, chart_work, 4096);
    }
    catch (const std::runtime_error &failure) {
      require(interrupted, failure.what());
    }
    if (interrupted) {
      require(!result || std::ranges::none_of(result->cuts, [&](const IntersectionCurve &cut) {
                return cut.source_edge == rim && cut.start == start && cut.end == end;
              }),
              "A hole in the receiving trim was crossed by a full saved ruling");
    }
    else {
      require(result && result->cuts.size() == 1 && result->cuts[0].source_edge == rim &&
                  result->events.size() == 2,
              "The complete intersection did not reuse the original perpendicular ruling");
      const auto graph = build_intersection_graph(model, result->events, result->cuts, 1e-9, &error);
      require(graph && graph->cuts.size() == 1 && graph->cuts[0].edge == rim,
              "The reused perpendicular ruling did not retain its edge identity: " + error);
    }
    require(encode(model, {}) == before, "Saved perpendicular ruling discovery changed the input");
  }
}

int main()
{
  check_saved_perpendicular_ruling_rim();
  check_reuses_verified_plane_trim();
  check_plane_reuses_saved_spline_split();
  check_finite_shared_isoline_endpoint();
  check_stepped_planar_face_shares_rounded_ruling();
  check_saved_axial_rim_against_planar_face();
  check_clamped_isoline_uses_shared_native_rim();
  Surface plane; plane.u = {1,0,0}; plane.v = {0,1,0};
  check_surface_sections(plane);
  check_isolated_spline_plane_contacts(plane);
  check_trimmed_surface_sections(plane);
  check_spline_body_graph();
  check_interior_closed_spline_cut(false);
  check_interior_closed_spline_cut(true);
  check_rounded_isoline_clipped_to_planar_rims();
  check_multiple_closed_spline_cuts();
  check_independent_chart_spline_boolean(SplineCutLayout::Closed);
  check_independent_chart_spline_boolean(SplineCutLayout::OpenExact);
  check_independent_chart_spline_boolean(SplineCutLayout::OpenRounded);
  check_certified_spline_copy_translation();
  check_boolean_of_two_pretrimmed_spline_solids();
  check_mixed_spline_cylinder_contour();
  check_mixed_spline_cone_contour(ConeContour::Closed);
  check_mixed_spline_cone_contour(ConeContour::Closed, true);
  check_mixed_spline_cone_contour(ConeContour::ClampedRim);
  check_mixed_spline_cone_contour(ConeContour::ClampedRim, true);
  check_mixed_spline_cone_contour(ConeContour::InteriorTrim);
  check_cone_sphere_contour(false, false);
  check_cone_sphere_contour(false, true);
  check_cone_sphere_contour(true, false);
  check_cone_sphere_contour(true, true);
  check_cone_sphere_contour(false, false, OverlapCap::Cone);
  check_cone_sphere_contour(false, false, OverlapCap::Sphere);
  check_cone_sphere_contour(true, true, OverlapCap::Cone);
  check_cone_sphere_contour(true, true, OverlapCap::Sphere);
  check_cone_sphere_contour(false, false, OverlapCap::None, /*legacy_ruled_cone=*/true);
  check_cone_sphere_contour(false,
                            false,
                            OverlapCap::None,
                            /*legacy_ruled_cone=*/true,
                            /*mapped_ruled_cone=*/true);
  check_full_periodic_conic_wall();
  check_tilted_cone_wall_contour(1.25);
  check_tilted_cone_wall_contour(.3984375);
  check_tilted_cone_wall_contour(.390625);
  check_tilted_cone_wall_contour(.375);
  check_tilted_cone_wall_contour(.3447265625, /*expect_empty=*/true);
  check_common_chart_spline_boolean();
  check_weighted_common_chart_spline_boolean();
  check_weighted_plane_diagonal_boolean();
  check_mixed_degree_weighted_boolean();
  check_independent_weight_boolean();
  check_weighted_diagonal_boolean();
  check_rounded_line_event_identity();
  const Edge interval{0,0,{},0,1};
  SplinePlaneOptions exact; exact.distance_tolerance = 0;
  // Three exact dyadic crossings. All roots must be found, including the one
  // which endpoint-only or one-Newton-seed methods can miss.
  const Curve three = bezier({-.28125,.40625,-.40625,.28125});
  const auto hits = intersect_spline_plane(three,interval,plane,exact);
  complete(hits,{.25,.5,.75},"Three native cubic spline crossings");
  require(!hits.intersection.tangent && hits.intersection.state == EdgePlaneState::Points,
          "Three transverse crossings were marked tangent");
  complete(intersect_spline_plane(three,{0,0,{},1,0},plane,exact),{.75,.5,.25},
           "Descending spline trim");
  complete(intersect_spline_plane(three,{0,0,{},.25,.75},plane,exact),{.25,.5,.75},
           "Original trim endpoint roots");
  complete(intersect_spline_plane(three,{0,0,{},.26,.49},plane),{},"Trimmed-away crossings");

  // Degree and weights do not select shape-specific intersection branches.
  for (int degree : {1,2,7,16,32}) {
    std::vector<double> heights, weights;
    for (int i = 0; i <= degree; ++i) {
      const double weight = std::ldexp(1.,i%4);
      weights.push_back(weight); heights.push_back((2.*i-degree)/weight);
    }
    const Curve weighted = bezier(heights,weights);
    const auto cut = intersect_spline_plane(weighted,interval,plane,exact);
    complete(cut,{.5},"Positive rational spline degree "+std::to_string(degree));
    require(std::abs(evaluate(weighted,cut.roots[0].parameter).z) < 1e-12,
            "Weighted spline root left its original 3D curve");
  }
  const Curve unclamped = *bspline_curve({2,{0,1,2,3,4,5},
      {{0,0,-1},{1,1,0},{2,0,1}},{1,1,1}});
  complete(intersect_spline_plane(unclamped,{0,0,{},2,3},plane,exact),{2.5},
           "Unclamped original knot domain");
  const Curve multi_span = *bspline_curve({3,{0,0,0,0,1,1,1,2,2,2,2},
      {{0,0,-.28125},{1,0,.40625},{2,0,-.40625},{3,0,.28125},
       {4,0,-.40625},{5,0,.40625},{6,0,-.28125}},{1,1,1,1,1,1,1}});
  complete(intersect_spline_plane(multi_span,{0,0,{},0,2},plane,exact),
      {.25,.5,.75,1.25,1.5,1.75},"Every original repeated-knot cubic span");
  const Curve unclamped_multi = *bspline_curve({2,{-2,-1,0,1,2,3,4},
      {{0,0,-3},{1,0,-1},{2,0,1},{3,0,3}},{1,1,1,1}});
  const auto multi_knot = intersect_spline_plane(unclamped_multi,{0,0,{},0,2},plane,exact);
  complete(multi_knot,{1},"Continuous unclamped multi-span knot crossing");
  require(!multi_knot.intersection.tangent,"Unclamped knot crossing was duplicated or marked tangent");
  const double next = std::nextafter(1.,2.), last = std::nextafter(next,2.);
  SplinePlaneOptions nearest;
  nearest.nearest_parameter = true;
  const Curve third_crossing = bezier({-1,2});
  const double third = 1. / 3;
  for (const Edge trim : {interval, Edge{0,0,{},1,0}}) {
    const auto rounded = intersect_spline_plane(third_crossing, trim, plane, nearest);
    complete(rounded, {third}, "Nearest stored simple crossing");
    require(rounded.roots.front().lower == third &&
                rounded.roots.front().upper == std::nextafter(third, INFINITY),
            "The nearest stored parameter lost its adjacent isolating bracket");
  }
  const Curve narrow_knots = *bspline_curve({1,{1,1,next,last,last},
      {{0,0,-1},{1,0,0},{2,0,1}},{1,1,1}});
  complete(intersect_spline_plane(narrow_knots,{0,0,{},1,last},plane,exact),{next},
           "Adjacent native double knot intervals");
  const Curve narrow_crossing = *bspline_curve({1,{1,1,next,last,last},
      {{0,0,-0x1p-40},{1,0,0x1p-40},{2,0,1}},{1,1,1}});
  for (const Edge trim : {Edge{0,0,{},1,last}, Edge{0,0,{},last,1}}) {
    const auto crossing = intersect_spline_plane(narrow_crossing,trim,plane);
    complete(crossing,{next},"One simple root between adjacent native parameters");
    require(crossing.roots[0].lower == 1 && crossing.roots[0].upper == next &&
                !crossing.intersection.tangent,
            "The adjacent bracket was published as an exact knot contact");
    const auto strict = intersect_spline_plane(narrow_crossing,trim,plane,exact);
    require(strict.status == SplinePlaneStatus::Unresolved && strict.roots.empty(),
            "The adjacent bracket bypassed the zero-tolerance policy");
  }
  const auto no_interior_parameter = intersect_spline_plane(
      narrow_crossing,{0,0,{},1,next},plane);
  require(no_interior_parameter.status == SplinePlaneStatus::Unresolved &&
              no_interior_parameter.roots.empty(),
          "An interior crossing was mistaken for an original trim endpoint");
  const auto clipped = intersect_spline_plane(unclamped,{0,0,{},2.2,2.8},plane);
  require(clipped.status == SplinePlaneStatus::Complete && clipped.roots.size() == 1 &&
          std::abs(clipped.roots[0].parameter-2.5) < 1e-10,
          "Nonbinary trimmed domain lost its spline crossing: "+clipped.message);

  const Curve knot_contact = *bspline_curve({1,{0,0,.5,1,1},
      {{0,0,1},{1,0,0},{2,0,1}},{1,1,1}});
  const auto touching = intersect_spline_plane(knot_contact,interval,plane,exact);
  complete(touching,{.5},"Contact at a native spline knot");
  require(touching.intersection.tangent && touching.roots[0].tangent,
          "A same-side knot contact was mislabeled as transverse");
  const Curve knot_crossing = *bspline_curve({1,{0,0,.5,1,1},
      {{0,0,-1},{1,0,0},{2,0,1}},{1,1,1}});
  const auto crossing = intersect_spline_plane(knot_crossing,interval,plane,exact);
  complete(crossing,{.5},"Shared knot crossing");
  require(!crossing.intersection.tangent,"A shared knot duplicated or misclassified a crossing");
  const auto endpoint_touch = intersect_spline_plane(bezier({0,0,1}),interval,plane,exact);
  complete(endpoint_touch,{0},"Repeated root at the trim endpoint");
  require(endpoint_touch.intersection.tangent,"Exact double endpoint root lost contact order");
  complete(intersect_spline_plane(bezier({0,1,0}),interval,plane,exact),{0,1},
           "Two exact endpoint roots without an interior crossing");
  const auto interior_touch = intersect_spline_plane(bezier({.25,-.25,.25}),interval,plane,exact);
  complete(interior_touch,{.5},"Exact interior double contact");
  require(interior_touch.intersection.tangent,"Interior double spline root was dropped");
  const Curve rational_touch = *bspline_curve({2,{-1,-1,-1,3,3,3},
      {{0,0,.75},{.25,0,-.375},{1,0,.25}},{1,2,3}});
  for (const Edge trim : {Edge{0,0,{},-1,3}, Edge{0,0,{},2,1}}) {
    const auto contact = intersect_spline_plane(rational_touch,trim,plane,exact);
    complete(contact,{1},"Exact rational quadratic contact on the original knot interval");
    require(contact.intersection.tangent && contact.roots[0].lower == contact.roots[0].upper,
            "A weighted double root lost its exact contact order");
  }
  complete(intersect_spline_plane(rational_touch,{0,0,{},1.5,3},plane,exact),{},
           "Trimmed-away rational contact");
  Surface near_contact_plane = plane;
  near_contact_plane.origin.z = .00390625;
  const auto near_contact = intersect_spline_plane(
      rational_touch,{0,0,{},-1,3},near_contact_plane);
  require(near_contact.status == SplinePlaneStatus::Complete &&
              near_contact.roots.size() == 2 && !near_contact.intersection.tangent &&
              near_contact.roots[0].upper < 1 && near_contact.roots[1].lower > 1,
          "Two nearby crossings were mistaken for a weighted double root: "+near_contact.message);
  const Curve flat = bezier({0,0,0,0});
  const auto coplanar = intersect_spline_plane(flat,interval,plane,exact);
  complete(coplanar,{},"Wholly coplanar spline");
  require(coplanar.intersection.state == EdgePlaneState::Coincident,
          "A wholly coplanar spline was reported as separated");
  const Curve partly_flat = *bspline_curve({1,{0,0,.5,1,1},
      {{0,0,0},{1,0,0},{2,0,1}},{1,1,1}});
  const auto overlap = intersect_spline_plane(partly_flat,interval,plane);
  require(overlap.status == SplinePlaneStatus::Unresolved && overlap.roots.empty() &&
          overlap.intersection.parameters.empty(),"Partial coplanarity published incomplete roots");
  complete(intersect_spline_plane(bezier({1,0,0,1}),interval,plane,exact),{},
           "Separated positive polynomial with zero control heights");

  const double separation = std::ldexp(1.,-20), height = .25-separation*separation;
  const Curve thin = bezier({height,height-.5,height});
  const auto thin_hits = intersect_spline_plane(thin,interval,plane);
  require(thin_hits.status == SplinePlaneStatus::Complete && thin_hits.roots.size() == 2 &&
          thin_hits.roots[0].parameter < .5 && thin_hits.roots[1].parameter > .5 &&
          thin_hits.roots[0].upper <= thin_hits.roots[1].lower &&
          !thin_hits.intersection.tangent,
          "Thin native spline crossings were merged or dropped: "+thin_hits.message);
  for (const auto &root : thin_hits.roots) {
    require(std::abs(evaluate(thin,root.parameter).z) <= 1e-9,
            "Constructed root violated its world-space plane tolerance");
  }
  const Curve irrational = bezier({-.5,-.5,.5});
  const auto irrational_hits = intersect_spline_plane(irrational,interval,plane);
  require(irrational_hits.status == SplinePlaneStatus::Complete && irrational_hits.roots.size() == 1 &&
          irrational_hits.roots[0].lower <= std::sqrt(.5) &&
          irrational_hits.roots[0].upper >= std::sqrt(.5) &&
          std::abs(evaluate(irrational,irrational_hits.roots[0].parameter).z) <= 1e-9,
          "Nonrepresentable simple root lost its isolating interval: "+irrational_hits.message);
  const auto unresolved_touch = intersect_spline_plane(bezier({1,-2,4}),interval,plane);
  require(unresolved_touch.status != SplinePlaneStatus::Complete && unresolved_touch.roots.empty() &&
          unresolved_touch.intersection.parameters.empty(),
          "An unresolved nondyadic tangency was silently discarded as separation");
  const double positive_gap = std::ldexp(1.,-30);
  complete(intersect_spline_plane(bezier({1+positive_gap,-2+positive_gap,4+positive_gap}),
      interval,plane),{},"Strictly separated near-contact spline");
  const Curve cancellation = bezier({1,-2,4});
  Surface close_plane = plane;
  close_plane.origin.z = -0x1p-100;
  complete(intersect_spline_plane(cancellation,interval,close_plane,exact),{},
           "Original spline controls prove separation after cancellation");
  close_plane.origin.z = 0x1p-100;
  const auto close_pair = intersect_spline_plane(cancellation,interval,close_plane);
  const long double left_root = (1.L - 0x1p-50L) / 3, right_root = (1.L + 0x1p-50L) / 3;
  require(close_pair.status == SplinePlaneStatus::Complete && close_pair.roots.size() == 2 &&
              close_pair.roots[0].lower == left_root && close_pair.roots[0].upper == left_root &&
              close_pair.roots[1].lower <= right_root && close_pair.roots[1].upper >= right_root &&
              close_pair.roots[0].upper <= close_pair.roots[1].lower &&
              !close_pair.intersection.tangent,
          "The exact and approximate crossings near a tangent were confused: " + close_pair.message);
  const Curve unrepresentable = bezier({-std::numeric_limits<double>::denorm_min(),1e308});
  const auto tiny_parameter = intersect_spline_plane(unrepresentable,interval,plane,exact);
  require(tiny_parameter.status == SplinePlaneStatus::Unresolved && tiny_parameter.roots.empty(),
          "An unrepresentable zero-tolerance root was snapped onto the trim endpoint");
  for (double scale : {1e-100,1.,1e100}) {
    Surface scaled = plane; scaled.u = scaled.u*scale; scaled.v = scaled.v*scale;
    const auto scaled_hits = intersect_spline_plane(three,interval,scaled);
    require(scaled_hits.status == SplinePlaneStatus::Complete && scaled_hits.roots.size() == 3,
            "Plane frame scaling changed complete native spline crossings: "+scaled_hits.message);
  }
  Surface oblique = plane;
  oblique.origin = {8,-4,2}; oblique.u = {1,1,0}; oblique.v = {0,1,1};
  RationalBSplineCurve transformed = *three.spline;
  const Vec3 normal = cross(oblique.u,oblique.v);
  for (Vec3 &p : transformed.poles) {
    p = oblique.origin+oblique.u*p.x+oblique.v*p.y+normal*p.z;
  }
  const auto affine_hits = intersect_spline_plane(*bspline_curve(transformed),interval,oblique);
  require(affine_hits.status == SplinePlaneStatus::Complete && affine_hits.roots.size() == 3,
          "Oblique translated native border lost complete crossings: "+affine_hits.message);
  for (const auto &root : affine_hits.roots) {
    require(std::abs(dot(evaluate(*bspline_curve(transformed),root.parameter)-oblique.origin,normal)) < 1e-8,
            "Oblique native root left its plane");
  }

  // Connect actual discovered roots through the public edge intersector and
  // into native graph subdivision, preserving the original curve payload.
  Model source;
  std::string error;
  require(append_curve(source,three,0,1,0,0,false,nullptr,&error),error);
  const auto before = encode(source,{});
  const Edge &original = source.edges[0];
  const auto public_hits = intersect_edge_plane(source,original,plane,{0,0},&error);
  require(public_hits && public_hits->parameters == std::vector<double>{.25,.5,.75},
          "Public border intersector did not accept native splines: "+error);
  std::vector<IntersectionEvent> events;
  for (size_t i = 0; i < public_hits->parameters.size(); ++i) {
    const double t = public_hits->parameters[i];
    events.push_back({Id(i+1),evaluate(three,t),{{original.id,t}}});
  }
  const auto graph = reconcile_intersection_events(source,events,1e-9,&error);
  require(bool(graph) && graph->partitions.size() == 1 &&
          graph->partitions[0].edges.size() == 4,"Spline roots failed shared graph partition: "+error);
  const std::vector<double> parameters{0,.25,.5,.75,1};
  for (size_t i = 0; i < 4; ++i) {
    const Edge &part = *edge(graph->model,graph->partitions[0].edges[i]);
    require(part.start == parameters[i] && part.end == parameters[i+1] &&
            part.curve == original.curve &&
            curve(graph->model,part.curve)->spline == source.curves[0].spline,
            "Discovered border split changed its native spline or knot parameters");
  }
  const auto bytes = encode(graph->model,{});
  const auto reload = decode(bytes.data(),bytes.size(),&error);
  require(bool(reload) && encode(reload->model,{}) == bytes && encode(source,{}) == before,
          "Discovered native spline cuts lost persistence or changed source input");

  // Real face borders, a hole and two neighboring occurrences share one search
  // and one native subdivision transaction. Curve parameters/maps survive both.
  RationalBSplineCurve top = *three.spline;
  for (Vec3 &p : top.poles) { p.y = p.z; p.z = 0; }
  Model faces;
  const Id first_face = patch(faces,*bspline_curve(top));
  const Id top_edge = faces.edges[0].id;
  const Id face_support = faces.faces[0].surface;
  std::vector<Coedge> hole;
  const std::vector<Vec3> corners{{1,-.3,0},{1.1,-.3,0},{1.1,.005,0},{1,.005,0}};
  Id hole_first = 0, hole_previous = 0;
  for (size_t i = 0; i < corners.size(); ++i) {
    require(append_curve(faces,*line(corners[i],corners[(i+1)%corners.size()]),0,1,hole_previous,
        i+1 == corners.size() ? hole_first : 0,false,nullptr,&error),error);
    const Edge &e = faces.edges.back();
    if (!hole_first) hole_first = e.vertices[0];
    hole_previous = e.vertices[1];
    const auto uv = planar_parameter_curve(faces,e.id,face_support,1e-9,&error);
    require(bool(uv),error);
    hole.push_back({e.id,false,std::make_shared<const Curve>(*uv)});
  }
  faces.faces[0].holes.push_back(hole);
  Face neighbor = faces.faces[0]; neighbor.id = faces.next_id++; neighbor.orientation = -1;
  std::reverse(neighbor.outer.begin(),neighbor.outer.end());
  for (Coedge &use : neighbor.outer) use.reversed = !use.reversed;
  for (auto &loop : neighbor.holes) {
    std::reverse(loop.begin(),loop.end());
    for (Coedge &use : loop) use.reversed = !use.reversed;
  }
  faces.faces.push_back(neighbor);
  require(validate_source(faces,&error),error);
  const auto faces_before = encode(faces,{});
  Surface cutting; cutting.u = {0,0,1}; cutting.v = {1,0,0};
  Model pair_source = faces;
  auto add_cutter = [&](double xmin, double xmax, bool with_hole) {
    Surface s; s.id = pair_source.next_id++; s.u = {1,0,0}; s.v = {0,0,1};
    pair_source.surfaces.push_back(s);
    auto rectangle = [&](double lo, double hi, double bottom, double top) {
      const std::vector<Vec3> points{{lo,0,bottom},{hi,0,bottom},{hi,0,top},{lo,0,top}};
      std::vector<Coedge> loop;
      Id start = 0, previous = 0;
      for (size_t i = 0; i < points.size(); ++i) {
        require(append_curve(pair_source,*line(points[i],points[(i+1)%points.size()]),0,1,
            previous,i+1 == points.size() ? start : 0,false,nullptr,&error),error);
        const Edge &e = pair_source.edges.back();
        if (!start) start = e.vertices[0];
        previous = e.vertices[1];
        const auto uv = planar_parameter_curve(pair_source,e.id,s.id,1e-9,&error);
        require(bool(uv),error);
        loop.push_back({e.id,false,std::make_shared<const Curve>(*uv)});
      }
      return loop;
    };
    Face f; f.surface = s.id; f.outer = rectangle(xmin,xmax,-1,1);
    if (with_hole) {
      auto hole = rectangle(1.2,1.3,-.2,.2);
      std::reverse(hole.begin(),hole.end());
      for (auto &use : hole) use.reversed = !use.reversed;
      f.holes.push_back(std::move(hole));
    }
    f.id = pair_source.next_id++; pair_source.faces.push_back(f);
    return f.id;
  };
  const Id cutter_face = add_cutter(.85,2.8,true);
  const auto pair_before = encode(pair_source,{});
  const auto paired = intersect_planar_faces(pair_source,first_face,cutter_face);
  require(paired.status == BoundaryPlaneStatus::Resolved && paired.cuts.size() == 4 &&
          paired.events.size() == 8,"Bounded planar face pair failed: "+paired.message);
  std::vector<std::pair<double,double>> paired_material;
  for (const auto &cut : paired.cuts) {
    const double a = evaluate(cut.curve,cut.start).x, b = evaluate(cut.curve,cut.end).x;
    paired_material.emplace_back(std::min(a,b),std::max(a,b));
    require(cut.uses.size() == 2 && cut.uses[0].face == first_face &&
            cut.uses[1].face == cutter_face,"Paired cut lost incident source faces");
    for (const auto &use : cut.uses)
      require(check_parameter_curve(cut.curve,*use.parameter_curve,
          *surface(pair_source,face(pair_source,use.face)->surface),{0,0,{},cut.start,cut.end},
          use.tolerance).status == ParameterCurveStatus::Verified,
          "Paired cut map failed independent complete correspondence");
  }
  std::sort(paired_material.begin(),paired_material.end());
  const std::vector<std::pair<double,double>> pair_expected{{.85,1},{1.1,1.2},{1.3,1.5},{2.25,2.8}};
  for (size_t i = 0; i < pair_expected.size(); ++i)
    require(std::abs(paired_material[i].first-pair_expected[i].first) < 1e-9 &&
            std::abs(paired_material[i].second-pair_expected[i].second) < 1e-9,
            "Bounded face pair retained a hole or a cut outside the opposing face");
  const auto paired_graph = build_intersection_graph(pair_source,paired.events,paired.cuts,1e-9,&error);
  require(bool(paired_graph) && paired_graph->cuts.size() == 4,
          "Discovered paired cuts failed shared graph publication: "+error);
  const auto swapped_pair = intersect_planar_faces(pair_source,cutter_face,first_face);
  require(swapped_pair.status == BoundaryPlaneStatus::Resolved,
          "Face operand reversal broke pair discovery: "+swapped_pair.message);
  const auto swapped_graph = build_intersection_graph(pair_source,swapped_pair.events,
      swapped_pair.cuts,1e-9,&error);
  require(bool(swapped_graph) && encode(swapped_graph->model,{}) == encode(paired_graph->model,{}),
          "Face operand order changed native cut graph identities");
  const auto paired_bytes = encode(paired_graph->model,{});
  const auto paired_reload = decode(paired_bytes.data(),paired_bytes.size(),&error);
  require(bool(paired_reload) && encode(paired_reload->model,{}) == paired_bytes &&
          encode(pair_source,{}) == pair_before,"Paired cuts lost native persistence or changed source");
  const auto pair_limit = intersect_planar_faces(pair_source,first_face,cutter_face,{},1);
  require(pair_limit.status == BoundaryPlaneStatus::Limit && pair_limit.events.empty() &&
          pair_limit.cuts.empty(),"Later pair cut limit published earlier cuts");
  BoundaryPlaneOptions exact_pair_budget;
  exact_pair_budget.max_spline_visits = paired.spline_visits;
  exact_pair_budget.max_spline_coefficient_updates = paired.spline_coefficient_updates;
  const auto budgeted_pair = intersect_planar_faces(pair_source,first_face,cutter_face,exact_pair_budget);
  require(budgeted_pair.status == BoundaryPlaneStatus::Resolved && budgeted_pair.cuts.size() == 4 &&
          budgeted_pair.spline_visits == paired.spline_visits,
          "An analytic second face incorrectly required another spline budget: "+budgeted_pair.message);
  require(intersect_planar_faces(pair_source,first_face,first_face).status ==
          BoundaryPlaneStatus::InvalidInput,"Repeated face identity accepted for a pair");
  const Id distant_face = add_cutter(4,5,false);
  const auto distant_pair = intersect_planar_faces(pair_source,first_face,distant_face);
  require(distant_pair.status == BoundaryPlaneStatus::Resolved && distant_pair.events.empty() &&
          distant_pair.cuts.empty(),"Nonoverlapping bounded face trims invented a paired cut");
  const std::array<std::array<Id, 2>, 2> pair_batch_input{{
      {{first_face, distant_face}}, {{cutter_face, first_face}}}};
  const auto pair_batch = intersect_planar_face_pairs(pair_source, pair_batch_input);
  require(pair_batch.status == BoundaryPlaneStatus::Resolved && pair_batch.cuts.size() == 4 &&
          pair_batch.events.size() == 8,
          "Multi-pair planar batch failed to collect independently resolved cuts: "+pair_batch.message);
  std::map<Id, bool> batch_event_ids;
  for (const auto &event : pair_batch.events)
    require(event.id && batch_event_ids.emplace(event.id, true).second,
            "Multi-pair batch reused an endpoint event ID");
  std::map<Id, bool> batch_cut_ids;
  for (const auto &cut : pair_batch.cuts)
    require(cut.id && batch_cut_ids.emplace(cut.id, true).second &&
            batch_event_ids.contains(cut.first_event) && batch_event_ids.contains(cut.last_event),
            "Multi-pair batch reused a cut ID or lost its endpoint references");
  const auto batch_graph = build_intersection_graph(pair_source,pair_batch.events,pair_batch.cuts,
      1e-9,&error);
  require(bool(batch_graph) && batch_graph->cuts.size() == 4,
          "Multi-pair batch could not enter shared native graph construction: "+error);
  const std::array<std::array<Id, 2>, 2> reordered_pair_batch{{
      {{first_face, cutter_face}}, {{distant_face, first_face}}}};
  const auto reordered_batch = intersect_planar_face_pairs(pair_source,reordered_pair_batch);
  const auto reordered_batch_graph = reordered_batch.status == BoundaryPlaneStatus::Resolved ?
      build_intersection_graph(pair_source,reordered_batch.events,reordered_batch.cuts,1e-9,&error) :
      std::nullopt;
  require(bool(reordered_batch_graph) && encode(reordered_batch_graph->model,{}) ==
          encode(batch_graph->model,{}),
          "Multi-pair batch input order changed native graph identities");
  const std::array<std::array<Id, 2>, 2> duplicate_pair_batch{{
      {{first_face, cutter_face}}, {{cutter_face, first_face}}}};
  require(intersect_planar_face_pairs(pair_source,duplicate_pair_batch).status ==
          BoundaryPlaneStatus::InvalidInput,"Multi-pair batch accepted a duplicate pair");
  const Id aligned_face = add_cutter(.75,2.8,false);
  const auto aligned_pair = intersect_planar_faces(pair_source,first_face,aligned_face);
  require(aligned_pair.status == BoundaryPlaneStatus::Unresolved && aligned_pair.events.empty() &&
          aligned_pair.cuts.empty(),"Coincident unidentified endpoints were silently welded by proximity");
  // Both pairs contribute disjoint cuts on the same source face. This exercises
  // actual cross-pair ID remapping rather than appending an empty second result.
  const Id left_cutter = add_cutter(.85,1.4,false);
  const Id right_cutter = add_cutter(2.3,2.8,false);
  const Id final_empty_cutter = add_cutter(4,5,false);
  const auto multi_before = encode(pair_source,{});
  const std::vector<std::array<Id,2>> contributing_pairs{
      {first_face,left_cutter},{first_face,right_cutter},{first_face,final_empty_cutter}};
  const auto combined = intersect_planar_face_pairs(pair_source,contributing_pairs,{},3);
  require(combined.status == BoundaryPlaneStatus::Resolved && combined.cuts.size() == 3 &&
          combined.events.size() == 6,
          "Exactly full contributing batch rejected a later empty pair: "+combined.message);
  const auto combined_graph = build_intersection_graph(pair_source,combined.events,combined.cuts,
      1e-9,&error);
  require(bool(combined_graph) && combined_graph->cuts.size() == 3,
          "Two contributing pairs failed native shared graph construction: "+error);
  std::vector<std::pair<double,double>> combined_ranges;
  for (const auto &cut : combined.cuts) {
    double a = evaluate(cut.curve,cut.start).x, b = evaluate(cut.curve,cut.end).x;
    if (a > b) std::swap(a,b);
    combined_ranges.emplace_back(a,b);
  }
  std::sort(combined_ranges.begin(),combined_ranges.end());
  const std::vector<std::pair<double,double>> combined_expected{{.85,1},{1.1,1.4},{2.3,2.8}};
  for (size_t i = 0; i < combined_expected.size(); ++i)
    require(std::abs(combined_ranges[i].first-combined_expected[i].first) < 1e-9 &&
            std::abs(combined_ranges[i].second-combined_expected[i].second) < 1e-9,
            "Combining pairs changed an expected material interval");
  auto reverse_contributing = contributing_pairs;
  std::reverse(reverse_contributing.begin(),reverse_contributing.end());
  for (auto &pair : reverse_contributing) std::swap(pair[0],pair[1]);
  const auto reverse_combined = intersect_planar_face_pairs(pair_source,reverse_contributing,{},3);
  require(reverse_combined.status == BoundaryPlaneStatus::Resolved,reverse_combined.message);
  const auto reverse_combined_graph = build_intersection_graph(pair_source,reverse_combined.events,
      reverse_combined.cuts,1e-9,&error);
  require(reverse_combined_graph && encode(reverse_combined_graph->model,{}) ==
          encode(combined_graph->model,{}),"Two contributing pairs depend on request order");
  const auto cut_overflow = intersect_planar_face_pairs(pair_source,contributing_pairs,{},2);
  require(cut_overflow.status == BoundaryPlaneStatus::Limit && cut_overflow.cuts.empty() &&
          cut_overflow.events.empty(),"Later batch cut overflow leaked the earlier pair result");
  const auto later_unresolved = intersect_planar_face_pairs(pair_source,
      std::vector<std::array<Id,2>>{{first_face,cutter_face},{first_face,aligned_face}});
  require(later_unresolved.status == BoundaryPlaneStatus::Unresolved &&
          later_unresolved.events.empty() && later_unresolved.cuts.empty(),
          "Later unresolved pair leaked earlier batch cuts");
  const auto left_only = intersect_planar_faces(pair_source,first_face,left_cutter);
  require(left_only.status == BoundaryPlaneStatus::Resolved && left_only.spline_visits > 0,
          "Contributing budget fixture failed: "+left_only.message);
  BoundaryPlaneOptions shared_pair_work;
  shared_pair_work.max_spline_visits = left_only.spline_visits;
  const auto work_overflow = intersect_planar_face_pairs(pair_source,contributing_pairs,shared_pair_work);
  require(work_overflow.status == BoundaryPlaneStatus::Limit && work_overflow.events.empty() &&
          work_overflow.cuts.empty() && work_overflow.spline_visits == left_only.spline_visits,
          "Later pair received a fresh spline budget or leaked partial cuts");
  const auto combined_bytes = encode(combined_graph->model,{});
  const auto combined_reload = decode(combined_bytes.data(),combined_bytes.size(),&error);
  require(combined_reload && encode(combined_reload->model,{}) == combined_bytes &&
          encode(pair_source,{}) == multi_before,
          "Contributing batch changed source geometry or failed save/reload");
  // Operand face groups enumerate every cross pair rather than trusting a
  // caller-supplied shortlist. One group includes a contributing and empty tail.
  const std::vector<Id> group_a{first_face};
  const std::vector<Id> group_b{right_cutter,final_empty_cutter,left_cutter};
  const auto grouped = intersect_planar_face_groups(pair_source,group_a,group_b,{},3,3);
  require(grouped.status == BoundaryPlaneStatus::Resolved && grouped.compared_pairs == 3 &&
          grouped.cuts.size() == 3 && grouped.events.size() == 6,
          "Face groups failed exhaustive collection at exact pair/cut caps: "+grouped.message);
  const auto grouped_graph = build_intersection_graph(pair_source,grouped.events,grouped.cuts,1e-9,&error);
  require(grouped_graph && encode(grouped_graph->model,{}) == combined_bytes,
          "Automatic face-pair selection differs from independent pair list: "+error);
  const auto reversed_groups = intersect_planar_face_groups(pair_source,
      std::vector<Id>{left_cutter,right_cutter,final_empty_cutter},group_a,{},3,3);
  const auto reversed_group_graph = build_intersection_graph(pair_source,
      reversed_groups.events,reversed_groups.cuts,1e-9,&error);
  require(reversed_groups.status == BoundaryPlaneStatus::Resolved && reversed_group_graph &&
          encode(reversed_group_graph->model,{}) == combined_bytes,
          "Operand reversal changed automatically selected face pairs");
  // Both sides have multiple face occurrences. These coincident occurrences
  // check enumeration only and do not imply coincident-face Boolean handling.
  const std::vector<Id> group_two_a{neighbor.id,first_face};
  const std::vector<Id> group_two_b{right_cutter,left_cutter};
  const std::vector<std::array<Id,2>> all_four_pairs{
      {first_face,left_cutter},{first_face,right_cutter},
      {neighbor.id,left_cutter},{neighbor.id,right_cutter}};
  const auto four_manual = intersect_planar_face_pairs(pair_source,all_four_pairs);
  const auto four_auto = intersect_planar_face_groups(pair_source,group_two_a,group_two_b,{},16384,4);
  require(four_manual.status == BoundaryPlaneStatus::Resolved &&
          four_auto.status == BoundaryPlaneStatus::Resolved && four_auto.compared_pairs == 4 &&
          four_auto.cuts.size() == 6 && four_auto.events.size() == 12,
          "Two-sided face groups omitted a cross pair: "+four_auto.message);
  const auto four_manual_graph = build_intersection_graph(pair_source,
      four_manual.events,four_manual.cuts,1e-9,&error);
  const auto four_auto_graph = build_intersection_graph(pair_source,
      four_auto.events,four_auto.cuts,1e-9,&error);
  require(four_manual_graph && four_auto_graph &&
          encode(four_manual_graph->model,{}) == encode(four_auto_graph->model,{}),
          "Two-sided exhaustive selection changed native cut graph: "+error);
  const auto group_pair_cap = intersect_planar_face_groups(pair_source,group_two_a,group_two_b,{},16384,3);
  require(group_pair_cap.status == BoundaryPlaneStatus::Limit && group_pair_cap.compared_pairs == 0 &&
          group_pair_cap.events.empty() && group_pair_cap.cuts.empty(),
          "Cartesian pair cap did not fail before discovery");
  const auto group_cut_cap = intersect_planar_face_groups(pair_source,group_a,group_b,{},2);
  require(group_cut_cap.status == BoundaryPlaneStatus::Limit && group_cut_cap.events.empty() &&
          group_cut_cap.cuts.empty(),"Group cut cap leaked a partial result");
  const auto group_work_cap = intersect_planar_face_groups(pair_source,group_a,group_b,shared_pair_work);
  require(group_work_cap.status == BoundaryPlaneStatus::Limit && group_work_cap.events.empty() &&
          group_work_cap.cuts.empty() && group_work_cap.spline_visits == left_only.spline_visits,
          "Face groups reset shared spline work");
  const auto group_ambiguous = intersect_planar_face_groups(pair_source,group_a,
      std::vector<Id>{cutter_face,aligned_face});
  require(group_ambiguous.status == BoundaryPlaneStatus::Unresolved &&
          group_ambiguous.compared_pairs == 2 && group_ambiguous.events.empty() && group_ambiguous.cuts.empty(),
          "Later unresolved group pair leaked earlier output");
  for (const auto &bad : std::vector<std::vector<Id>>{{},{0},{first_face},{left_cutter,left_cutter},
                                                    {std::numeric_limits<Id>::max()}}) {
    const auto invalid = intersect_planar_face_groups(pair_source,group_a,bad);
    require(invalid.status == BoundaryPlaneStatus::InvalidInput && invalid.compared_pairs == 0 &&
            invalid.events.empty() && invalid.cuts.empty(),"Invalid face group entered discovery");
  }
  const auto grouped_bytes = encode(grouped_graph->model,{});
  const auto grouped_reload = decode(grouped_bytes.data(),grouped_bytes.size(),&error);
  require(grouped_reload && encode(grouped_reload->model,{}) == grouped_bytes &&
          encode(pair_source,{}) == multi_before,"Grouped discovery lost persistence or changed source");
  std::vector<std::array<Id,2>> event_pairs;
  for (int i = 0; i < 6; ++i)
    event_pairs.push_back({first_face,add_cutter(2.3+.1*i,2.35+.1*i,false)});
  BoundaryPlaneOptions ten_events; ten_events.max_events = 10;
  const auto event_overflow = intersect_planar_face_pairs(pair_source,event_pairs,ten_events);
  require(event_overflow.status == BoundaryPlaneStatus::Limit && event_overflow.events.empty() &&
          event_overflow.cuts.empty(),"Aggregate batch event cap failed after contributing pairs");
  event_pairs.pop_back();
  event_pairs.push_back({first_face,add_cutter(4,5,false)});
  const auto exact_events = intersect_planar_face_pairs(pair_source,event_pairs,ten_events);
  require(exact_events.status == BoundaryPlaneStatus::Resolved && exact_events.events.size() == 10 &&
          exact_events.cuts.size() == 5,
          "Exactly full event output rejected a later empty pair: "+exact_events.message);
  const std::vector<Id> requested{first_face,neighbor.id};
  const auto borders = intersect_face_boundaries_plane(faces,requested,cutting);
  require(borders.status == BoundaryPlaneStatus::Resolved && borders.edges.size() == 8 &&
          borders.events.size() == 6 && borders.coincident_edges.empty(),
          "Complete shared face/hole border discovery failed: "+borders.message);
  const auto section = section_planar_face(faces,first_face,cutting);
  require(section.status == BoundaryPlaneStatus::Resolved && section.curve &&
          section.events.size() == 6 && section.segments.size() == 3,
          "Spline face section did not exclude its hole: "+section.message);
  std::vector<std::pair<double,double>> material;
  for (const auto &segment : section.segments) {
    const double a = evaluate(*section.curve,segment.start).x;
    const double b = evaluate(*section.curve,segment.end).x;
    material.emplace_back(std::min(a,b),std::max(a,b));
    require(segment.first_event && segment.last_event && segment.first_event != segment.last_event,
            "Native section segment lost endpoint provenance");
  }
  std::sort(material.begin(),material.end());
  const std::vector<std::pair<double,double>> expected{{.75,1},{1.1,1.5},{2.25,3}};
  for (size_t i = 0; i < material.size(); ++i)
    require(std::abs(material[i].first-expected[i].first) < 1e-9 &&
            std::abs(material[i].second-expected[i].second) < 1e-9,
            "Native section kept a source void or dropped a material interval");
  const auto section_graph = reconcile_intersection_events(faces,section.events,1e-9,&error);
  require(bool(section_graph),"Section endpoints could not enter native topology: "+error);
  Model section_model = section_graph->model;
  std::map<Id,Id> event_vertices;
  for (const auto &v : section_graph->vertices) event_vertices.emplace(v.event,v.vertex);
  std::vector<Coedge> section_cuts;
  for (const auto &segment : section.segments) {
    require(append_curve(section_model,*section.curve,segment.start,segment.end,
        event_vertices.at(segment.first_event),event_vertices.at(segment.last_event),
        false,nullptr,&error),error);
    const Edge &cut = section_model.edges.back();
    const auto uv = planar_parameter_curve(section_model,cut.id,face_support,1e-9,&error);
    require(bool(uv),error);
    section_cuts.push_back({cut.id,false,std::make_shared<const Curve>(*uv)});
  }
  FaceRegionOptions section_options; section_options.generate_witnesses = true;
  const auto section_faces = split_face_regions(section_model,first_face,section_cuts,
      std::nullopt,section_options,&error);
  require(bool(section_faces) && section_faces->faces.size() == 3 &&
          section_faces->witnesses.size() == 3,
          "Discovered spline/hole sections did not reconstruct three native pieces: "+error);
  for (const Coedge &cut : section_cuts) {
    std::vector<bool> directions;
    for (Id id : section_faces->faces)
      for (const Coedge &use : face(section_faces->model,id)->outer)
        if (use.edge == cut.edge) directions.push_back(use.reversed);
    require(directions.size() == 2 && directions[0] != directions[1],
            "Reconstructed face pieces did not share opposite native cut uses");
  }
  const auto section_bytes = encode(section_faces->model,{});
  const auto section_reload = decode(section_bytes.data(),section_bytes.size(),&error);
  require(bool(section_reload) && encode(section_reload->model,{}) == section_bytes &&
          encode(faces,{}) == faces_before,
          "Reconstructed spline/hole section pieces lost native storage or changed source");
  const auto locations = classify_face_trim_points(faces,first_face,
      std::vector<Vec3>{{.9,0,0},{1.05,0,0},{2,0,0},{2.5,0,0}},{},&error);
  require(locations && *locations == std::vector<PointClassification>{PointClassification::Inside,
      PointClassification::Outside,PointClassification::Outside,PointClassification::Inside},
      "Prepared face trim batch lost hole/material states: "+error);
  require(!classify_face_trim_points(faces,first_face,
      std::vector<Vec3>{{.9,0,0},{std::numeric_limits<double>::quiet_NaN(),0,0}}),
      "A later invalid trim query published an earlier partial batch");
  require(!classify_face_trim_points(faces,999999,std::vector<Vec3>{}),
      "An empty query silently accepted a missing source face");
  const auto limited_section = section_planar_face(faces,first_face,cutting,{},1);
  require(limited_section.status == BoundaryPlaneStatus::Limit && !limited_section.curve &&
          limited_section.events.empty() && limited_section.segments.empty(),
          "A section interval cap published partial segments");
  const auto pieces = reconcile_intersection_events(faces,borders.events,1e-9,&error);
  require(bool(pieces) && pieces->partitions.size() == 4,"Discovered face borders failed graph split: "+error);
  for (const Face &f : pieces->model.faces) {
    require(f.outer.size() == 8 && f.holes[0].size() == 6,
            "A neighboring face or hole lost discovered shared subdivisions");
    for (const Coedge &use : f.outer) {
      require(bool(use.parameter_curve),"Discovered spline border split lost its occurrence map");
    }
  }
  for (const auto &part : pieces->partitions) {
    if (part.source == top_edge) {
      require(part.edges.size() == 4,"Native face spline lost a discovered root");
      for (Id id : part.edges)
        require(curve(pieces->model,edge(pieces->model,id)->curve)->spline == faces.curves[0].spline,
                "Face border subdivision fitted or replaced native 3D spline geometry");
    }
  }
  const auto borders_swapped = intersect_face_boundaries_plane(faces,
      std::vector<Id>{neighbor.id,first_face},cutting);
  require(borders_swapped.status == BoundaryPlaneStatus::Resolved &&
          borders_swapped.spline_visits == borders.spline_visits &&
          borders_swapped.spline_coefficient_updates == borders.spline_coefficient_updates,
          "Shared edge search repeated spline work or depended on requested face order");
  const auto reordered = reconcile_intersection_events(faces,borders_swapped.events,1e-9,&error);
  require(bool(reordered) && encode(reordered->model,{}) == encode(pieces->model,{}),
          "Face query order changed event identities or shared topology");
  const auto piece_bytes = encode(pieces->model,{});
  const auto piece_reload = decode(piece_bytes.data(),piece_bytes.size(),&error);
  require(bool(piece_reload) && encode(piece_reload->model,{}) == piece_bytes &&
          encode(faces,{}) == faces_before,"Native face/hole border cuts lost source immutability or storage");
  Surface on_bottom = cutting; on_bottom.origin.y = -2;
  const auto coincident_border = intersect_face_boundaries_plane(faces,requested,on_bottom);
  require(coincident_border.status == BoundaryPlaneStatus::Resolved &&
          coincident_border.coincident_edges.size() == 1,
          "Coplanar border overlap was silently dropped: "+coincident_border.message);
  const auto border_overlap = section_planar_face(faces,first_face,on_bottom);
  require(border_overlap.status == BoundaryPlaneStatus::Unresolved && border_overlap.events.empty() &&
          border_overlap.segments.empty(),"Coincident section border published arbitrary material cuts");
  BoundaryPlaneOptions boundary_limit; boundary_limit.max_events = 1;
  const auto event_limit = intersect_face_boundaries_plane(faces,requested,cutting,boundary_limit);
  require(event_limit.status == BoundaryPlaneStatus::Limit && event_limit.events.empty() &&
          event_limit.edges.empty(),"Face event limit returned partial border hits");
  boundary_limit = {}; boundary_limit.max_edges = 1;
  require(intersect_face_boundaries_plane(faces,requested,cutting,boundary_limit).status ==
          BoundaryPlaneStatus::Limit,"Face boundary unique-edge cap was ignored");
  Model shared_budget_faces = faces;
  const Id later_face = patch(shared_budget_faces,*bspline_curve(top));
  boundary_limit = {}; boundary_limit.max_spline_visits = borders.spline_visits;
  const auto shared_budget = intersect_face_boundaries_plane(shared_budget_faces,
      std::vector<Id>{first_face,later_face},cutting,boundary_limit);
  require(shared_budget.status == BoundaryPlaneStatus::Limit && shared_budget.events.empty() &&
          shared_budget.edges.empty() && shared_budget.spline_visits == borders.spline_visits,
          "Every spline border received a fresh visit budget");
  RationalBSplineCurve flat_top = *partly_flat.spline;
  for (Vec3 &p : flat_top.poles) { p.y = p.z; p.z = 0; }
  Model ambiguous_faces = faces;
  const Id ambiguous_face = patch(ambiguous_faces,*bspline_curve(flat_top));
  const auto ambiguous = intersect_face_boundaries_plane(ambiguous_faces,
      std::vector<Id>{first_face,ambiguous_face},cutting);
  require(ambiguous.status == BoundaryPlaneStatus::Unresolved && ambiguous.events.empty() &&
          ambiguous.edges.empty() && ambiguous.coincident_edges.empty(),
          "A later ambiguous spline face published earlier complete border events");
  require(intersect_face_boundaries_plane(faces,std::vector<Id>{first_face,first_face},cutting).status ==
          BoundaryPlaneStatus::InvalidInput,"Repeated face identities were accepted");
  require(intersect_face_boundaries_plane(faces,std::vector<Id>{999999},cutting).status ==
          BoundaryPlaneStatus::InvalidInput,"A missing face identity was accepted");

  Model periodic;
  const Curve ring{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  const double period = 2*std::acos(-1.);
  require(append_curve(periodic,ring,0,period,0,0,false,nullptr,&error),error);
  periodic.edges[0].vertices[1] = periodic.edges[0].vertices[0];
  Surface ring_plane = plane; ring_plane.id = periodic.next_id++;
  periodic.surfaces.push_back(ring_plane);
  Face disk; disk.id = periodic.next_id++; disk.surface = ring_plane.id;
  disk.outer = {{periodic.edges[0].id,false}}; periodic.faces.push_back(disk);
  const auto seam_hits = intersect_face_boundaries_plane(periodic,std::vector<Id>{disk.id},cutting);
  require(seam_hits.status == BoundaryPlaneStatus::Resolved && seam_hits.events.size() == 3 &&
          seam_hits.events.front().attachments[0].parameter == 0 &&
          seam_hits.events.back().attachments[0].parameter == period &&
          seam_hits.events.front().vertex == seam_hits.events.back().vertex,
          "Boundary discovery merged periodic parameters or lost native seam identity");
  const auto seam_graph = reconcile_intersection_events(periodic,seam_hits.events,1e-9,&error);
  require(bool(seam_graph) && seam_graph->partitions.size() == 1 &&
          seam_graph->partitions[0].edges.size() == 2,
          "Discovered seam endpoints created duplicate split topology: "+error);
  const auto disk_section = section_planar_face(periodic,disk.id,cutting);
  require(disk_section.status == BoundaryPlaneStatus::Resolved && disk_section.events.size() == 2 &&
          disk_section.segments.size() == 1 && disk_section.events[0].attachments.size() == 2,
          "A circular section lost its shared seam attachments: "+disk_section.message);
  Surface tangent_plane = cutting; tangent_plane.origin.y = 1;
  const auto tangent_section = section_planar_face(periodic,disk.id,tangent_plane);
  require(tangent_section.status == BoundaryPlaneStatus::Unresolved && tangent_section.events.empty(),
          "A tangent face contact was published as an ordinary cut");
  Surface above = plane; above.origin.z = 2;
  const auto separated_section = section_planar_face(periodic,disk.id,above);
  require(separated_section.status == BoundaryPlaneStatus::Resolved && !separated_section.curve &&
          separated_section.segments.empty(),"Separated planar supports invented a cut");
  require(section_planar_face(periodic,disk.id,plane).status == BoundaryPlaneStatus::Unresolved,
          "Coplanar faces were published as an ordinary line section");

  SplinePlaneOptions limited;
  limited.max_visits = 1;
  const auto visit_limit = intersect_spline_plane(three,interval,plane,limited);
  require(visit_limit.status == SplinePlaneStatus::Limit && visit_limit.roots.empty() &&
          visit_limit.intersection.parameters.empty() && visit_limit.visited == 1,
          "Spline subdivision cap returned partial roots");
  limited = {}; limited.max_coefficient_updates = 1;
  const auto coefficient_limit = intersect_spline_plane(three,interval,plane,limited);
  require(coefficient_limit.status == SplinePlaneStatus::Limit && coefficient_limit.roots.empty() &&
          coefficient_limit.coefficient_updates == 1,"Spline coefficient cap was ignored");
  require(intersect_spline_plane(three,{0,0,{},-.1,1},plane).status == SplinePlaneStatus::InvalidInput,
          "Out-of-domain spline trim was accepted");
  require(intersect_spline_plane(three,{0,0,{},0,0},plane).status == SplinePlaneStatus::InvalidInput,
          "Empty spline trim was accepted");
  limited = {}; limited.distance_tolerance = -1;
  require(intersect_spline_plane(three,interval,plane,limited).status == SplinePlaneStatus::InvalidInput,
          "Negative spline root tolerance was accepted");
  auto invalid = std::make_shared<RationalBSplineCurve>(*three.spline);
  invalid->weights[1] = 0;
  Curve bad = three; bad.spline = invalid;
  require(intersect_spline_plane(bad,interval,plane).status == SplinePlaneStatus::InvalidInput,
          "Nonpositive spline weights were accepted");
  Surface singular = plane; singular.v = singular.u;
  require(intersect_spline_plane(three,interval,singular).status == SplinePlaneStatus::InvalidInput,
          "Singular cutting plane was accepted");
  std::cout << "Native spline/plane border intersection tests passed\n";
}
