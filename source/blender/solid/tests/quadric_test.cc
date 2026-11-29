/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_quadric.hh"
#include "SOL_edge_partition.hh"
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_face_regions.hh"
#include "SOL_spline.hh"
#include "exact_predicates.hh"
#include "shared_spline_regions.hh"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>
#include <map>
#include <set>
#include <algorithm>

using namespace blender::solid;
namespace {
void require(bool value, const std::string &message)
{
  if (!value) { std::cerr << message << '\n'; std::exit(1); }
}
Surface sphere()
{
  Surface s;
  s.kind = SurfaceKind::Sphere;
  s.u = {1,0,0}; s.v = {0,1,0}; s.w = {0,0,1};
  return s;
}

void check_rounded_planar_cut_endpoints()
{
  std::string error;
  const auto make_pair = [&](const std::array<Curve, 2> &curves,
                             const std::array<std::array<double, 2>, 2> &intervals,
                             bool shared) {
    IntersectionGraphResult graph;
    Model &model = graph.model;
    Surface plane;
    plane.id = model.next_id++;
    plane.u = {1, 0, 0};
    plane.v = {0, 1, 0};
    model.surfaces.push_back(plane);
    Face panel;
    panel.id = model.next_id++;
    panel.surface = plane.id;
    const std::array<Vec3, 4> points{{{-3, -3, 0}, {3, -3, 0}, {3, 3, 0}, {-3, 3, 0}}};
    Id first = 0, previous = 0;
    for (size_t i = 0; i < points.size(); ++i) {
      require(append_curve(model, *line(points[i], points[(i + 1) % points.size()]), 0, 1,
                           previous, i == 3 ? first : 0, false, nullptr, &error), error);
      const Edge &e = model.edges.back();
      if (i == 0) {
        first = e.vertices[0];
      }
      previous = e.vertices[1];
      panel.outer.push_back({e.id});
    }
    const Id first_panel = panel.id;
    model.faces.push_back(panel);
    panel.id = model.next_id++;
    model.faces.push_back(panel);

    Id anchor = 0;
    for (int i = 0; i < 2; ++i) {
      const Curve &c = curves[i];
      require(append_curve(model, c, intervals[i][0], intervals[i][1],
                           anchor, 0, false, nullptr, &error), error);
      const Edge &e = model.edges.back();
      if (i == 0 && shared) {
        anchor = e.vertices[0];
      }
      const auto uv = planar_parameter_curve(c, e, plane, 1e-9, &error);
      require(bool(uv), "Could not prepare a rounded planar map: " + error);
      const auto map = std::make_shared<const Curve>(*uv);
      graph.cuts.push_back({Id(graph.cuts.size() + 1),
                            e.id,
                            {{first_panel, {e.id, false, map}}, {panel.id, {e.id, false, map}}}});
    }
    require(validate_source(model, &error), "Invalid planar endpoint fixture: " + error);
    return graph;
  };

  constexpr double pi = std::numbers::pi;
  constexpr double rounding = std::numeric_limits<double>::epsilon();
  const Curve arc{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}};
  const auto line_and_conic = [&](bool shared, double direction, double lift) {
    const Curve straight{0, CurveKind::Line, {1, 0, 0}, {direction, 0, lift}};
    return make_pair({arc, straight}, {{{0, 1.5 * pi}, {0, 1}}}, shared);
  };
  const auto shared = line_and_conic(true, 1, rounding);
  const auto bytes = encode(shared.model, {});
  const auto resolved = discover_planar_line_conic_crossings(shared);
  require(resolved.status == PlanarCutCrossings::Status::Resolved && resolved.events.empty() &&
              resolved.compared_pairs == 1,
          "Projected support roots lost their existing shared planar endpoint: " + resolved.message);
  require(encode(shared.model, {}) == bytes, "Endpoint projection edited its source");

  for (const auto &graph : {line_and_conic(false, 1, rounding),
                           line_and_conic(true, -2.5, rounding),
                           line_and_conic(true, 1, 2e-10)})
  {
    const auto refused = discover_planar_line_conic_crossings(graph);
    require(refused.status == PlanarCutCrossings::Status::Unresolved && refused.events.empty(),
            "Endpoint projection accepted an independent, interior or displaced contact: " +
                refused.message);
  }

  const Curve offset_arc{0, CurveKind::Conic, {1, 0, rounding}, {1, 0, 0}, {0, 1, 0}};
  const std::array<std::array<double, 2>, 2> ends{{{pi / 3, 2}, {2 * pi / 3, 2.9}}};
  const auto conics = make_pair({arc, offset_arc}, ends, true);
  const auto conic_bytes = encode(conics.model, {});
  const auto conic_result = discover_planar_conic_crossings(conics);
  require(conic_result.status == PlanarCutCrossings::Status::Resolved &&
              conic_result.events.empty() && conic_result.compared_pairs == 1,
          "Projected conic roots did not preserve their existing shared vertex: " +
              conic_result.message);
  require(encode(conics.model, {}) == conic_bytes, "Conic projection edited its source");

  auto interiors = ends;
  interiors[0][0] -= .2;
  interiors[1][0] -= .2;
  for (const auto &intervals : {ends, interiors}) {
    const auto graph = make_pair({arc, offset_arc}, intervals, false);
    const auto refusal = discover_planar_conic_crossings(graph);
    require(refusal.status == PlanarCutCrossings::Status::Unresolved && refusal.events.empty(),
            "Projected conics identified an independent endpoint or interior contact: " +
                refusal.message);
  }
}
}
int main()
{
  check_rounded_planar_cut_endpoints();
  {
    std::string error;
    const RationalBSplineCurve single{2,{-3,-3,-3,1,1,1},{{0,0,0},{1,0,0},{0,4,0}},{2,3,2}};
    const RationalBSplineCurve multiple{2,{-3,-3,-3,1,1,6,6,6},
        {{0,0,0},{1,0,0},{0,4,0},{0,5,0},{0,6,0}},{2,3,2,2,2}};
    const std::array<Curve,3> borders{Curve{0,CurveKind::RationalQuadratic,{0,0,0},{1,0,0},{0,4,0},{2,3,2}},
        *bspline_curve(single,&error),*bspline_curve(multiple,&error)};
    for (const auto &border : borders) {
      Model model;
      Surface plane; plane.id = model.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0}; model.surfaces.push_back(plane);
      const double start = border.spline ? border.spline->knots.front() : 0;
      const double end = border.spline ? border.spline->knots.back() : 1;
      const double crossing = border.spline ? -1 : .5;
      const Vec3 top = evaluate(border,end);
      const std::array<Curve,4> curves{border,Curve{0,CurveKind::Line,top,{-2,0,0}},
          Curve{0,CurveKind::Line,{-2,top.y,0},{0,-top.y,0}},Curve{0,CurveKind::Line,{-2,0,0},{2,0,0}}};
      Face cap; cap.id = model.next_id++; cap.surface = plane.id; Id first = 0,previous = 0;
      for (size_t i = 0; i < curves.size(); ++i) {
        Selection added;
        require(append_curve(model,curves[i],i ? 0 : start,i ? 1 : end,previous,
                i == 3 ? first : 0,false,&added,&error),error);
        const Edge e = *edge(model,added.edges.front()); if (!i) first = e.vertices[0]; previous = e.vertices[1];
        const auto uv = planar_parameter_curve(curves[i],e,plane,1e-9,&error); require(bool(uv),error);
        cap.outer.push_back({e.id,false,std::make_shared<Curve>(*uv)});
      }
      model.faces.push_back(cap); const auto input = encode(model,{});
      const auto split = partition_edges(model,std::array<EdgeSplitPoint,1>{{{cap.outer[0].edge,crossing}}},&error);
      require(split && split->partitions.size() == 1 && split->partitions[0].edges.size() == 2,
              "Could not split native rational border at an interior span parameter: "+error);
      const auto &pieces = split->partitions[0].edges;
      const Id shared = edge(split->model,pieces[0])->vertices[1];
      require(shared && shared == edge(split->model,pieces[1])->vertices[0] &&
              split->model.curves.size() == model.curves.size(),"Native split replaced the border support or duplicated its corner");
      const auto point_sign = point_quadric_sign(vertex(split->model,shared)->position,sphere());
      require(point_sign && *point_sign != 0,"Split-border fixture did not retain rounded Cartesian coordinates");
      const auto bytes = encode(split->model,{});
      const auto found = intersect_face_boundaries_quadric(split->model,std::array<Id,1>{cap.id},sphere());
      require(found.status == BoundaryPlaneStatus::Resolved && found.events.size() == 3,
              "Already-split rational border lost its native endpoint crossings: "+found.message);
      size_t contacts = 0;
      for (const auto &event : found.events) if (event.vertex == shared) {
        ++contacts;
        require(event.attachments.size() == 1 && event.attachments[0].parameter == crossing &&
                std::find(pieces.begin(),pieces.end(),event.attachments[0].edge) != pieces.end(),
                "Split border changed its original endpoint parameter or attachment");
      }
      require(contacts == 2,"Both split border pieces did not retain the same existing vertex");
      const auto clipped = section_planar_face_sphere(split->model,cap.id,sphere());
      require(clipped.status == BoundaryPlaneStatus::Resolved && clipped.events.size() == 2 &&
              clipped.segments.size() == 1 && std::abs(clipped.segments[0].end-clipped.segments[0].start-
                  (std::numbers::pi-std::atan2(4.,3.))) < 1e-10,
              "Already-split rational border failed complete face material clipping: "+clipped.message);
      bool joined = false;
      for (const auto &event : clipped.events) if (event.vertex == shared)
        joined = event.attachments.size() == 2;
      require(joined,"Face clipping duplicated or dropped the proved split corner");
      BoundaryPlaneOptions budget; budget.max_conic_visits = found.conic_visits-1;
      const auto exhausted = intersect_face_boundaries_quadric(split->model,std::array<Id,1>{cap.id},sphere(),budget);
      require(exhausted.status == BoundaryPlaneStatus::Limit && exhausted.events.empty() && exhausted.edges.empty(),
              "Late subtrim endpoint work failure published earlier border contacts");
      const auto restored = decode(bytes.data(),bytes.size(),&error);
      require(restored && encode(restored->model,{}) == bytes && encode(split->model,{}) == bytes &&
              encode(model,{}) == input,"Split-border clipping changed its source or failed native persistence");
    }
  }
  {
    Model model; std::string error;
    Surface plane; plane.id = model.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0}; model.surfaces.push_back(plane);
    RationalBSplineCurve source{2,{0,0,0,1,2,2,2},{{0,0,0},{1,0,0},{0,2,0},{0,3,0}},{1,3,2,1}};
    const auto border = *bspline_curve(source,&error);
    const std::array<Curve,4> curves{border,Curve{0,CurveKind::Line,{0,3,0},{-2,0,0}},
        Curve{0,CurveKind::Line,{-2,3,0},{0,-3,0}},Curve{0,CurveKind::Line,{-2,0,0},{2,0,0}}};
    Face cap; cap.id = model.next_id++; cap.surface = plane.id; Id first = 0,previous = 0;
    for (size_t i = 0; i < curves.size(); ++i) {
      Selection added; const double end = !i ? 2 : 1;
      require(append_curve(model,curves[i],0,end,previous,i == 3 ? first : 0,false,&added,&error),error);
      const Edge e = *edge(model,added.edges.front()); if (!i) first = e.vertices[0]; previous = e.vertices[1];
      const auto uv = planar_parameter_curve(curves[i],e,plane,1e-9,&error); require(bool(uv),error);
      cap.outer.push_back({e.id,false,std::make_shared<Curve>(*uv)});
    }
    model.faces.push_back(cap); const auto input = encode(model,{});
    const auto roots = intersect_face_boundaries_quadric(model,std::array<Id,1>{cap.id},sphere());
    require(roots.status == BoundaryPlaneStatus::Resolved && roots.events.size() == 2,
            "Smooth rational knot failed native boundary discovery: "+roots.message);
    bool knot = false;
    for (const auto &event : roots.events) for (const auto &a : event.attachments)
      knot |= a.edge == cap.outer[0].edge && a.parameter == 1 && !event.vertex;
    require(knot,"Smooth knot root lost its original interior native parameter");
    const auto clipped = section_planar_face_sphere(model,cap.id,sphere());
    require(clipped.status == BoundaryPlaneStatus::Resolved && clipped.segments.size() == 1 &&
            std::abs(clipped.segments[0].end-clipped.segments[0].start-
                (std::numbers::pi-std::atan2(4.,3.))) < 1e-10,
            "Smooth knot crossing failed complete face material clipping: "+clipped.message);
    BoundaryPlaneOptions budget; budget.max_conic_visits = roots.conic_visits-1;
    const auto limited = intersect_face_boundaries_quadric(model,std::array<Id,1>{cap.id},sphere(),budget);
    require(limited.status == BoundaryPlaneStatus::Limit && limited.events.empty() && limited.edges.empty(),
            "Smooth knot proof escaped aggregate boundary work limits");
    const auto reload = decode(input.data(),input.size(),&error);
    require(reload && encode(reload->model,{}) == input && encode(model,{}) == input,
            "Smooth knot proof changed stored geometry or failed persistence");
  }
  {
    Model model; std::string error;
    Surface plane; plane.id = model.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0};
    model.surfaces.push_back(plane); Face cap; cap.id = model.next_id++; cap.surface = plane.id;
    const std::array<Curve,4> borders{{{0,CurveKind::RationalQuadratic,{-2,.5,0},{0,.5,0},{2,.5,0},{1,2,1}},
        {0,CurveKind::Line,{2,.5,0},{0,1.5,0}},
        {0,CurveKind::Line,{2,2,0},{-4,0,0}},
        {0,CurveKind::Line,{-2,2,0},{0,-1.5,0}}}};
    Id first = 0,previous = 0;
    for (size_t i = 0; i < 4; ++i) {
      Selection added;
      require(append_curve(model,borders[i],0,1,previous,i == 3 ? first : 0,false,&added,&error),error);
      const Edge e = *edge(model,added.edges.front()); if (!i) first = e.vertices[0];
      previous = e.vertices[1];
      const auto map = planar_parameter_curve(borders[i],e,plane,1e-9,&error);
      require(bool(map),error); cap.outer.push_back({e.id,false,std::make_shared<Curve>(*map)});
    }
    model.faces.push_back(cap); const auto input = encode(model,{});
    const auto boundary = intersect_face_boundaries_quadric(model,std::array<Id,1>{cap.id},sphere());
    require(boundary.status == BoundaryPlaneStatus::Resolved && boundary.events.size() == 2 && boundary.conic_visits,
            "Rational border failed shared quadric discovery: "+boundary.message);
    for (const auto &event : boundary.events)
      require(!event.vertex && std::abs(event.position.y-.5) < 1e-12 &&
              std::abs(std::abs(event.position.x)-std::sqrt(.75)) < 1e-11,
              "Rational border root lost its original geometric crossing");
    const auto section = section_planar_face_sphere(model,cap.id,sphere());
    require(section.status == BoundaryPlaneStatus::Resolved && section.events.size() == 2 && section.segments.size() == 1 &&
            std::abs(section.segments[0].end-section.segments[0].start-2*std::numbers::pi/3) < 1e-10,
            "Rational border failed finite cap arc clipping: "+section.message);
    BoundaryPlaneOptions budget; budget.max_conic_visits = 1;
    const auto limited = intersect_face_boundaries_quadric(model,std::array<Id,1>{cap.id},sphere(),budget);
    require(limited.status == BoundaryPlaneStatus::Limit && limited.events.empty() && limited.edges.empty(),
            "Rational border search escaped aggregate curved work limits");
    require(encode(model,{}) == input,"Rational border intersection changed stored geometry");
    auto nurbs = model;
    const Id border_curve = edge(nurbs,cap.outer[0].edge)->curve;
    RationalBSplineCurve payload{2,{2,2,2,7,7,7},{{-2,.5,0},{0,.5,0},{2,.5,0}},{1,2,1}};
    auto stored = *bspline_curve(payload,&error); stored.id = border_curve;
    for (auto &c : nurbs.curves) if (c.id == border_curve) c = stored;
    for (auto &e : nurbs.edges) if (e.id == cap.outer[0].edge) { e.start = 2; e.end = 7; }
    const auto native_map = planar_parameter_curve(stored,*edge(nurbs,cap.outer[0].edge),plane,1e-9,&error);
    require(bool(native_map),"Native NURBS border map failed: "+error);
    nurbs.faces[0].outer[0].parameter_curve = std::make_shared<Curve>(*native_map);
    const auto native_input = encode(nurbs,{});
    const auto native_border = intersect_face_boundaries_quadric(nurbs,std::array<Id,1>{cap.id},sphere());
    require(native_border.status == BoundaryPlaneStatus::Resolved && native_border.events.size() == 2,
            "Stored NURBS border failed quadric discovery: "+native_border.message);
    for (const auto &event : native_border.events)
      require(event.attachments.size() == 1 && event.attachments[0].parameter > 2 &&
              event.attachments[0].parameter < 7,"Stored NURBS boundary normalized original parameters");
    const auto native_section = section_planar_face_sphere(nurbs,cap.id,sphere());
    require(native_section.status == BoundaryPlaneStatus::Resolved && native_section.segments.size() == 1 &&
            std::abs(native_section.segments[0].end-native_section.segments[0].start-2*std::numbers::pi/3) < 1e-10,
            "Stored NURBS border failed finite section clipping: "+native_section.message);
    const auto reload = decode(native_input.data(),native_input.size(),&error);
    require(reload && encode(reload->model,{}) == native_input && encode(nurbs,{}) == native_input,
            "Stored NURBS border lost persistence or changed input");
    auto multi = nurbs;
    RationalBSplineCurve spans{2,{2,2,2,4,4,7,7,7},
        {{-2,.5,0},{-1,.5,0},{0,.5,0},{1,.5,0},{2,.5,0}},{1,2,1,2,1}};
    auto multispan = *bspline_curve(spans,&error); multispan.id = border_curve;
    for (auto &c : multi.curves) if (c.id == border_curve) c = multispan;
    const auto multi_map = planar_parameter_curve(multispan,*edge(multi,cap.outer[0].edge),plane,1e-9,&error);
    require(bool(multi_map),error); multi.faces[0].outer[0].parameter_curve = std::make_shared<Curve>(*multi_map);
    const auto multi_input = encode(multi,{});
    const auto found = intersect_face_boundaries_quadric(multi,std::array<Id,1>{cap.id},sphere());
    require(found.status == BoundaryPlaneStatus::Resolved && found.events.size() == 2 &&
            found.events[0].attachments[0].parameter < 4 && found.events[1].attachments[0].parameter > 4,
            "Multi-span NURBS border lost original-span crossings: "+found.message);
    const auto clipped = section_planar_face_sphere(multi,cap.id,sphere());
    require(clipped.status == BoundaryPlaneStatus::Resolved && clipped.segments.size() == 1 &&
            std::abs(clipped.segments[0].end-clipped.segments[0].start-2*std::numbers::pi/3) < 1e-10,
            "Multi-span border failed complete material clipping: "+clipped.message);
    auto reverse = multi;
    for (auto &e : reverse.edges) if (e.id == cap.outer[0].edge) {
      std::swap(e.start,e.end); std::swap(e.vertices[0],e.vertices[1]);
    }
    reverse.faces[0].outer[0].reversed = !reverse.faces[0].outer[0].reversed;
    const auto backward = section_planar_face_sphere(reverse,cap.id,sphere());
    require(backward.status == BoundaryPlaneStatus::Resolved && backward.segments.size() == 1,
            "Reversed multi-span border failed material clipping: "+backward.message);
    budget = {}; budget.max_conic_visits = found.conic_visits-1;
    const auto exhausted = intersect_face_boundaries_quadric(multi,std::array<Id,1>{cap.id},sphere(),budget);
    require(exhausted.status == BoundaryPlaneStatus::Limit && exhausted.events.empty() && exhausted.edges.empty(),
            "Multi-span border work quota reset at a knot");
    const auto saved = decode(multi_input.data(),multi_input.size(),&error);
    require(saved && encode(saved->model,{}) == multi_input && encode(multi,{}) == multi_input,
            "Multi-span NURBS border changed stored data or failed persistence");
    auto cubic = nurbs;
    RationalBSplineCurve cubic_payload{3,{2,2,2,2,7,7,7,7},
        {{-2,.5,0},{-2./3,.5,0},{2./3,.5,0},{2,.5,0}},{1,2,2,1}};
    auto cubic_curve = *bspline_curve(cubic_payload,&error); cubic_curve.id = border_curve;
    for (auto &c : cubic.curves) if (c.id == border_curve) c = cubic_curve;
    const auto cubic_map = planar_parameter_curve(cubic_curve,*edge(cubic,cap.outer[0].edge),plane,1e-9,&error);
    require(bool(cubic_map),error); cubic.faces[0].outer[0].parameter_curve = std::make_shared<Curve>(*cubic_map);
    const auto cubic_input = encode(cubic,{});
    const auto cubic_border = intersect_face_boundaries_quadric(cubic,std::array<Id,1>{cap.id},sphere());
    require(cubic_border.status == BoundaryPlaneStatus::Resolved && cubic_border.events.size() == 2,
            "Stored cubic NURBS border failed discovery: "+cubic_border.message);
    const auto cubic_section = section_planar_face_sphere(cubic,cap.id,sphere());
    require(cubic_section.status == BoundaryPlaneStatus::Resolved && cubic_section.segments.size() == 1 &&
            std::abs(cubic_section.segments[0].end-cubic_section.segments[0].start-2*std::numbers::pi/3) < 1e-10,
            "Stored cubic border failed finite face clipping: "+cubic_section.message);
    const auto cubic_reload = decode(cubic_input.data(),cubic_input.size(),&error);
    require(cubic_reload && encode(cubic_reload->model,{}) == cubic_input && encode(cubic,{}) == cubic_input,
            "Stored cubic border failed persistence or changed native data");
  }
  {
    Model model; std::string error; const double angle = std::atan2(4.,3.);
    Surface cylinder = sphere(); cylinder.id = model.next_id++; cylinder.kind = SurfaceKind::Cylinder;
    cylinder.u = {5,0,0}; cylinder.v = {0,5,0}; model.surfaces.push_back(cylinder);
    Face wall; wall.id = model.next_id++; wall.surface = cylinder.id;
    const std::array<Curve,4> curves{{{0,CurveKind::Conic,{0,0,-2},{5,0,0},{0,5,0}},
        {0,CurveKind::Line,{3,4,0},{0,0,1}},
        {0,CurveKind::Conic,{0,0,3},{5,0,0},{0,5,0}},
        {0,CurveKind::Line,{3,-4,0},{0,0,1}}}};
    const std::array<std::pair<double,double>,4> trims{{{-angle,angle},{-2,3},{angle,-angle},{3,-2}}};
    const std::array<Curve,4> maps{{{0,CurveKind::Line,{0,-2,0},{1,0,0}},
        {0,CurveKind::Line,{angle,0,0},{0,1,0}},
        {0,CurveKind::Line,{0,3,0},{1,0,0}},
        {0,CurveKind::Line,{-angle,0,0},{0,1,0}}}};
    Id first = 0,previous = 0;
    for (size_t i = 0; i < 4; ++i) {
      Selection added;
      require(append_curve(model,curves[i],trims[i].first,trims[i].second,previous,
          i == 3 ? first : 0,false,&added,&error),error);
      const Edge e = *edge(model,added.edges.front()); if (!i) first = e.vertices[0];
      previous = e.vertices[1]; wall.outer.push_back({e.id,false,std::make_shared<Curve>(maps[i])});
    }
    model.faces.push_back(wall);
    auto tangent_model = model;
    const auto split = partition_edges(model,std::vector<EdgeSplitPoint>{{wall.outer[1].edge,0},{wall.outer[3].edge,0}},&error);
    require(bool(split),"Corner fixture seam partition failed: "+error); model = split->model;
    Surface plane; plane.id = model.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0}; model.surfaces.push_back(plane);
    Face cap; cap.id = model.next_id++; cap.surface = plane.id;
    const std::array<Vec3,4> corners{Vec3{3,-4,0},Vec3{6,-4,0},Vec3{6,4,0},Vec3{3,4,0}};
    first = previous = 0;
    for (size_t i = 0; i < 4; ++i) {
      Selection added;
      require(append_curve(model,*line(corners[i],corners[(i+1)%4]),0,1,previous,
          i == 3 ? first : 0,false,&added,&error),error);
      const Edge e = *edge(model,added.edges.front()); if (!i) first = e.vertices[0];
      previous = e.vertices[1]; cap.outer.push_back({e.id});
    }
    model.faces.push_back(cap); const auto input = encode(model,{});
    const auto section = section_planar_cylinder_faces(model,cap.id,wall.id);
    require(section.status == BoundaryPlaneStatus::Resolved && section.events.size() == 2 && section.segments.size() == 1,
            "Independent exact corner vertices failed complete section clipping: "+section.message);
    for (const auto &event : section.events)
      require(event.attachments.size() == 4,"Corner identity lost original face-border attachments");
    const std::vector<AnalyticFacePair> pairs{{{cap.id,wall.id},
        {SurfaceDomain{{2.9,-4.1},{6.1,4.1}},SurfaceDomain{{-1.,-2.1},{1.,3.1}}}}};
    const auto graph = build_analytic_graph_batch(model,pairs,{},&error);
    require(graph && graph->cuts.size() == 1 && graph->aliases.size() == 2,
            "Exact corner identities failed native alias publication: "+error);
    const auto all = split_analytic_face_pairs(model,pairs,{},&error);
    require(all && all->partition.regions.faces.size() == 4 &&
            all->partition.regions.offsets == std::vector<size_t>{0,2,4},
            "Corner section failed complete two-face reconstruction: "+error);
    const auto bytes = encode(all->partition.regions.model,{});
    const auto restored = decode(bytes.data(),bytes.size(),&error);
    require(restored && encode(restored->model,{}) == bytes,"Corner face reconstruction failed persistence");
    auto reversed = pairs; std::swap(reversed[0].faces[0],reversed[0].faces[1]);
    std::swap(reversed[0].charts[0],reversed[0].charts[1]);
    const auto backward = split_analytic_face_pairs(model,reversed,{},&error);
    require(backward && encode(backward->partition.regions.model,{}) == bytes,
            "Corner face reconstruction depended on operand order: "+error);
    {
      auto curved = model; std::erase_if(curved.faces,[&](const Face &f) { return f.id == cap.id; });
      const Id lower = curved.next_id++, middle = curved.next_id++, upper = curved.next_id++;
      curved.vertices.push_back({lower,{3,-4,0}}); curved.vertices.push_back({middle,{7,0,0}});
      curved.vertices.push_back({upper,{3,4,0}});
      Face round_cap; round_cap.id = curved.next_id++; round_cap.surface = plane.id;
      const std::array<Curve,3> boundary{{{0,CurveKind::Conic,{3,0,0},{0,-4,0},{4,0,0}},
          {0,CurveKind::Conic,{3,0,0},{0,4,0},{4,0,0}},
          {0,CurveKind::Line,{3,4,0},{0,-8,0}}}};
      const double half_pi = std::numbers::pi/2;
      const std::array<std::pair<double,double>,3> trims{{{0,half_pi},{half_pi,0},{0,1}}};
      const std::array<std::pair<Id,Id>,3> vertices{{{lower,middle},{middle,upper},{upper,lower}}};
      for (size_t i = 0; i < 3; ++i) {
        Selection added;
        require(append_curve(curved,boundary[i],trims[i].first,trims[i].second,
            vertices[i].first,vertices[i].second,false,&added,&error),error);
        round_cap.outer.push_back({added.edges.front()});
      }
      curved.faces.push_back(round_cap); const auto source = encode(curved,{});
      const auto clipped = section_planar_cylinder_faces(curved,round_cap.id,wall.id);
      require(clipped.status == BoundaryPlaneStatus::Resolved && clipped.events.size() == 2 && clipped.segments.size() == 1,
              "Conic corner borders failed native section clipping: "+clipped.message);
      for (const auto &event : clipped.events)
        require(event.attachments.size() == 4,"Conic corner lost an original border attachment");
      auto round_pairs = pairs; round_pairs[0].faces[0] = round_cap.id;
      round_pairs[0].charts[0].max[0] = 7.1;
      const auto result = split_analytic_face_pairs(curved,round_pairs,{},&error);
      require(result && result->partition.regions.faces.size() == 4,
              "Conic corner borders failed complete cap/wall reconstruction: "+error);
      const auto encoded = encode(result->partition.regions.model,{});
      const auto decoded = decode(encoded.data(),encoded.size(),&error);
      require(decoded && encode(decoded->model,{}) == encoded,"Conic corner faces failed persistence");
      require(encode(curved,{}) == source,"Conic corner reconstruction changed source geometry");
    }
    for (int layout = 0; layout < 4; ++layout) {
      auto rational = model; std::erase_if(rational.faces,[&](const Face &f) { return f.id == cap.id; });
      Face round_cap; round_cap.id = rational.next_id++; round_cap.surface = plane.id;
      std::array<Curve,3> border{{
          {0,CurveKind::RationalQuadratic,{-1,-2,0},{3,-6,0},{7,0,0},{2,3,2}},
          {0,CurveKind::RationalQuadratic,{7,0,0},{3,6,0},{-1,2,0},{2,3,2}},
          {0,CurveKind::Line,{3,4,0},{0,-8,0}}}};
      std::array<std::pair<double,double>,3> ranges{{{.5,1},{0,.5},{0,1}}};
      if (layout) {
        for (int side = 0; side < 2; ++side) {
          RationalBSplineCurve payload{2,{-3,-3,-3,1,1,1},
              {border[side].origin,border[side].u,border[side].v},{2,3,2}};
          if (layout == 2) {
            payload.knots = {-3,-3,-3,-1,-1,1,1,1};
            payload.poles = side == 0 ? std::vector<Vec3>{{3,-4,0},{5,-4,0},{6,-3,0},{7,-2,0},{7,0,0}} :
                                      std::vector<Vec3>{{7,0,0},{7,2,0},{6,3,0},{5,4,0},{3,4,0}};
            payload.weights = {1,2,1,2,1};
          }
          if (layout == 3) {
            payload.degree = 3; payload.knots = {-3,-3,-3,-3,1,1,1,1};
            payload.poles = side == 0 ? std::vector<Vec3>{{3,-4,0},{5,-4,0},{7,-2,0},{7,0,0}} :
                                      std::vector<Vec3>{{7,0,0},{7,2,0},{5,4,0},{3,4,0}};
            payload.weights = {1,2,2,1};
          }
          border[side] = *bspline_curve(payload,&error);
          ranges[side] = layout == 1 ? (side ? std::pair{-3.,-1.} : std::pair{-1.,1.}) : std::pair{-3.,1.};
        }
      }
      Id start_vertex = 0,end_vertex = 0;
      for (size_t i = 0; i < border.size(); ++i) {
        Selection added;
        require(append_curve(rational,border[i],ranges[i].first,ranges[i].second,
            end_vertex,i == 2 ? start_vertex : 0,false,&added,&error),error);
        const Edge e = *edge(rational,added.edges.front());
        if (!i) start_vertex = e.vertices[0];
        end_vertex = e.vertices[1];
        const auto uv = planar_parameter_curve(border[i],e,plane,1e-9,&error); require(bool(uv),error);
        round_cap.outer.push_back({e.id,false,std::make_shared<Curve>(*uv)});
      }
      rational.faces.push_back(round_cap); const auto source = encode(rational,{});
      const auto clipped = section_planar_cylinder_faces(rational,round_cap.id,wall.id);
      require(clipped.status == BoundaryPlaneStatus::Resolved && clipped.events.size() == 2 && clipped.segments.size() == 1,
              "Rational/NURBS corner borders failed native section clipping (layout "+std::to_string(layout)+
                  "): "+clipped.message);
      for (const auto &event : clipped.events)
        require(event.attachments.size() == 4,"Rational corner lost a native border attachment");
      auto requests = pairs; requests[0].faces[0] = round_cap.id; requests[0].charts[0].max[0] = 7.1;
      const auto graph = build_analytic_graph_batch(rational,requests,{},&error);
      require(graph && graph->aliases.size() == 2 && graph->cuts.size() == 1,
              "Rational corner did not publish exactly two proved vertex aliases: "+error);
      const auto result = split_analytic_face_pairs(rational,requests,{},&error);
      require(result && result->partition.regions.faces.size() == 4 &&
              result->partition.regions.offsets == std::vector<size_t>{0,2,4},
              "Rational/NURBS corners failed complete two-face reconstruction: "+error);
      const auto encoded = encode(result->partition.regions.model,{});
      const auto decoded = decode(encoded.data(),encoded.size(),&error);
      require(decoded && encode(decoded->model,{}) == encoded,"Rational corner faces failed native persistence");
      if (layout == 0) {
        auto backwards = requests; std::swap(backwards[0].faces[0],backwards[0].faces[1]);
        std::swap(backwards[0].charts[0],backwards[0].charts[1]);
        const auto reordered = split_analytic_face_pairs(rational,backwards,{},&error);
        require(reordered && encode(reordered->partition.regions.model,{}) == encoded,
                "Rational corner reconstruction depended on operand order: "+error);
        auto perturbed = rational;
        const Id first_curve = edge(perturbed,round_cap.outer[0].edge)->curve;
        for (auto &c : perturbed.curves) if (c.id == first_curve) c.origin.x = std::nextafter(-1.,0.);
        require(evaluate(*curve(perturbed,first_curve),.5) == Vec3{3,-4,0},
                "Perturbed corner fixture did not hide its original-equation mismatch under Cartesian rounding");
        const auto unproved = section_planar_cylinder_faces(perturbed,round_cap.id,wall.id);
        require(unproved.status == BoundaryPlaneStatus::Unresolved && unproved.events.empty() && unproved.segments.empty(),
                "Rounded rational corner was joined without original-equation incidence: "+unproved.message);
      }
      BoundaryPlaneOptions exhausted; exhausted.max_junction_visits = 1;
      const auto limited = section_planar_cylinder_faces(rational,round_cap.id,wall.id,exhausted);
      require(limited.status == BoundaryPlaneStatus::Limit && limited.events.empty() && limited.segments.empty(),
              "Rational corner identity proof escaped its shared visit budget");
      require(encode(rational,{}) == source,"Rational corner proof modified its source");
    }
    BoundaryPlaneOptions disabled; disabled.max_junction_visits = 0;
    const auto no_proof = section_planar_cylinder_faces(model,cap.id,wall.id,disabled);
    require(no_proof.status == BoundaryPlaneStatus::Unresolved && no_proof.events.empty() && no_proof.segments.empty(),
            "Disabled corner identity proof still aliased vertices");
    disabled.max_junction_visits = 1;
    const auto limited = section_planar_cylinder_faces(model,cap.id,wall.id,disabled);
    require(limited.status == BoundaryPlaneStatus::Limit && limited.events.empty() && limited.segments.empty(),
            "Corner proof escaped aggregate work limit");
    auto near = model; const Id corner = edge(model,cap.outer[0].edge)->vertices[0];
    for (auto &v : near.vertices) if (v.id == corner) v.position.x = std::nextafter(3.,4.);
    const auto unproved = section_planar_cylinder_faces(near,cap.id,wall.id);
    require(unproved.status == BoundaryPlaneStatus::Unresolved && unproved.events.empty() && unproved.segments.empty(),
            "Nearly matching native corner vertex was aliased without exact incidence");
    require(encode(model,{}) == input,"Corner identity/reconstruction changed input geometry");
    {
      Surface support = plane;
      support.id = tangent_model.next_id++;
      tangent_model.surfaces.push_back(support);
      Face tangent;
      tangent.id = tangent_model.next_id++;
      tangent.surface = support.id;
      const std::array points{Vec3{11,-2,0}, Vec3{-5,10,0}, Vec3{-17,-6,0}, Vec3{-1,-18,0}};
      Id start = 0, previous = 0;
      for (size_t i = 0; i < points.size(); ++i) {
        Selection added;
        require(append_curve(tangent_model, *line(points[i], points[(i+1)%points.size()]), 0, 1,
                             previous, i+1 == points.size() ? start : 0, false, &added, &error),
                error);
        const Edge &border = *edge(tangent_model, added.edges.front());
        if (!start) start = border.vertices[0];
        previous = border.vertices[1];
        tangent.outer.push_back({border.id});
      }
      tangent_model.faces.push_back(tangent);
      const auto source = encode(tangent_model,{});
      const auto contact = section_planar_cylinder_faces(tangent_model, tangent.id, wall.id);
      require(contact.status == BoundaryPlaneStatus::Resolved && contact.segments.size() == 1,
              "Exact rim graze at a transverse seam lost the clipped arc: " + contact.message);
      const Id contact_id = contact.segments.front().last_event;
      const auto &event = contact.events.at(contact_id - 1);
      require(event.position == Vec3{3,4,0} && !event.vertex && event.attachments.size() == 2 &&
                  event.attachments[0].edge == tangent.outer.front().edge &&
                  event.attachments[0].parameter == .5 &&
                  event.attachments[1].edge == wall.outer[1].edge &&
                  event.attachments[1].parameter == 0,
              "Shared tangent point lost one of its exact original line incidences");
      BoundaryPlaneOptions capped;
      capped.max_junction_visits = contact.junction_visits - 1;
      const auto rejected = section_planar_cylinder_faces(tangent_model, tangent.id, wall.id, capped);
      require(rejected.status == BoundaryPlaneStatus::Limit && rejected.events.empty() &&
                  rejected.segments.empty() && encode(tangent_model,{}) == source,
              "Tangent contact proof escaped its original input or work limit");
    }
  }
  {
    Surface a = sphere(); a.kind = SurfaceKind::Cylinder;
    Surface b = a; std::string error;
    for (double offset : {0.,.5,2.,std::nextafter(2.,0.),std::nextafter(2.,3.),3.}) {
      b.origin = {offset,0,0};
      const auto result = intersect_parallel_cylinders(a,b,&error);
      require(bool(result),"Valid parallel Cylinder support pair was rejected: "+error);
      if (offset == 0 || offset > 2) {
        require(result->state == (offset == 0 ? SurfaceIntersectionState::Coincident : SurfaceIntersectionState::Separated) &&
                result->curves.empty(),"Parallel Cylinder coincidence/separation decision failed");
        continue;
      }
      require(result->state == SurfaceIntersectionState::Curves && result->tangent == (offset == 2) &&
              result->curves.size() == (offset == 2 ? 1 : 2),"Parallel Cylinder exact branch count failed");
      const auto reversed = intersect_parallel_cylinders(b,a,&error);
      require(reversed && reversed->curves.size() == result->curves.size(),"Cylinder support reversal changed branches");
      for (size_t i = 0; i < result->curves.size(); ++i) {
        const auto &line = result->curves[i];
        require(line.kind == CurveKind::Line && line.origin == reversed->curves[i].origin &&
                line.u == reversed->curves[i].u && curve_on_quadric(line,{0,0,{},-3,7},a,1e-12) &&
                curve_on_quadric(line,{0,0,{},-3,7},b,1e-12),"Parallel Cylinder Lines lost native support or deterministic allocation");
      }
    }
    a.u = {5,0,0}; a.v = {0,5,0}; b = a; b.origin = {6,0,0}; b.w = {0,0,-2};
    auto check_exact = [&](const Surface &first,const Surface &second) {
      const auto result = intersect_parallel_cylinders(first,second,&error);
      require(result && result->state == SurfaceIntersectionState::Curves && result->curves.size() == 2 && !result->tangent,
              "Representable parallel Cylinder intersections were lost: "+error);
      const auto radical = parallel_cylinder_radical_plane(first,second,&error);
      require(bool(radical),"Representable Cylinder radical Plane was rejected: "+error);
      for (const auto &line : result->curves) for (double t : {-3.,0.,7.}) {
        const auto p = evaluate(line,t);
        require(point_quadric_sign(p,first) == std::optional<int>(0) &&
                point_quadric_sign(p,second) == std::optional<int>(0),"Exact Cylinder generator retained a support residual");
        require(detail::exact::line_plane_sign(*radical,line,t) == std::optional<int>(0),
                "Verified radical Plane lost native generator incidence");
      }
    };
    check_exact(a,b);
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z+.25*p.x}; };
    for (auto *s : {&a,&b}) {
      s->origin = shear(s->origin)+Vec3{3,-2,4};
      s->u = shear(s->u); s->v = shear(s->v); s->w = shear(s->w);
    }
    check_exact(a,b);
    a = sphere(); a.kind = SurfaceKind::Cylinder; b = a; b.origin = {0,0,4}; b.w = {0,0,-2};
    const auto coincident = intersect_parallel_cylinders(a,b);
    require(coincident && coincident->state == SurfaceIntersectionState::Coincident && coincident->curves.empty(),
            "Axial origin/parameter changes lost Cylinder support coincidence");
    Surface midpoint_a = a, midpoint_b = a;
    midpoint_a.origin.x = 1; midpoint_b.origin.x = std::nextafter(1.,2.);
    require(!parallel_cylinder_radical_plane(midpoint_a,midpoint_b),
            "An unrepresentable radical midpoint was accepted from rounded construction");
    b = a; b.origin = {1,0,0}; b.w.x = 0x1p-100;
    const auto skew = intersect_parallel_cylinders(a,b);
    require(skew && skew->state == SurfaceIntersectionState::Uncertain && skew->curves.empty(),
            "A tiny nonparallel axis was treated as exactly parallel");
    b = a; b.origin = {1,0,0}; b.u.x = std::nextafter(1.,2.);
    const auto unequal = intersect_parallel_cylinders(a,b);
    require(unequal && unequal->state == SurfaceIntersectionState::Uncertain && unequal->curves.empty(),
            "Near-equal radial frames were treated as identical");
    b = a;
    b.u = a.u * .5;
    b.v = a.v * .5;
    b.w = a.w * -3;
    for (double offset : {0., .25, .5, 1., 1.5, 2.}) {
      b.origin = {offset, 0, .125};
      const auto result = intersect_parallel_cylinders(a, b, &error);
      const auto reversed = intersect_parallel_cylinders(b, a, &error);
      const size_t count = offset == 1 ? 2 : (offset == .5 || offset == 1.5 ? 1 : 0);
      const auto state = count ? SurfaceIntersectionState::Curves :
                                 SurfaceIntersectionState::Separated;
      require(result && reversed && result->state == state && reversed->state == state &&
                  result->curves.size() == count && reversed->curves.size() == count &&
                  result->tangent == (count == 1),
              "Parallel cylinders with different radii lost their exact branch count");
      for (size_t i = 0; i < count; ++i) {
        const Curve &generator = result->curves[i];
        require(generator.origin == reversed->curves[i].origin &&
                    generator.u == reversed->curves[i].u &&
                    curve_on_quadric(generator, {0,0,{},-3,7}, a, 1e-12) &&
                    curve_on_quadric(generator, {0,0,{},-3,7}, b, 1e-12),
                "Scaled parallel generators lost support incidence or operand symmetry");
      }
    }
    a.origin = {1e20,0,0}; b = a; b.origin.y = 1;
    const auto collapsed = intersect_parallel_cylinders(a,b);
    require(collapsed && collapsed->state == SurfaceIntersectionState::Uncertain && collapsed->curves.empty(),
            "Unrepresentable Cylinder branches published partial Lines");
    b.w = b.u;
    require(!intersect_parallel_cylinders(a,b),"Singular Cylinder frame accepted");
  }
  {
    struct Fixture { Model model; std::array<Id,2> faces; };
    auto make_pair = [&](double offset,bool hole,bool cover_first = false,bool equal_height = false,
                         double top_delta = 0.,double radius = 5.) {
      Fixture f;
      for (int side = 0; side < 2; ++side) {
        Surface s; s.id = f.model.next_id++; s.kind = SurfaceKind::Cylinder;
        s.origin = {side ? offset : 0.,0,0}; s.u = {radius,0,0}; s.v = {0,radius,0}; s.w = {0,0,1};
        f.model.surfaces.push_back(s);
        auto rectangle = [&](double a,double b,double low,double high) {
          Curve bottom{0,CurveKind::Conic,s.origin+s.w*low,s.u,s.v}, top = bottom;
          top.origin = s.origin+s.w*high;
          const std::array<Curve,4> curves{bottom,*line(evaluate(bottom,b),evaluate(top,b)),top,
              *line(evaluate(top,a),evaluate(bottom,a))};
          const std::array<std::pair<double,double>,4> trims{{{a,b},{0,1},{b,a},{0,1}}};
          const std::array<Curve,4> maps{{{0,CurveKind::Line,{0,low,0},{1,0,0}},
              {0,CurveKind::Line,{b,low,0},{0,high-low,0}},
              {0,CurveKind::Line,{0,high,0},{1,0,0}},
              {0,CurveKind::Line,{a,high,0},{0,low-high,0}}}};
          Id first = 0,previous = 0; std::vector<Coedge> loop; std::string error;
          for (size_t i = 0; i < 4; ++i) {
            Selection added;
            require(append_curve(f.model,curves[i],trims[i].first,trims[i].second,previous,
                i == 3 ? first : 0,false,&added,&error),error);
            const Edge e = *edge(f.model,added.edges.front());
            if (!i) first = e.vertices[0];
            previous = e.vertices[1];
            loop.push_back({e.id,false,std::make_shared<Curve>(maps[i])});
          }
          return loop;
        };
        Face face; face.id = f.model.next_id++; face.surface = s.id;
        face.outer = side ? rectangle(1.8,4.5,equal_height ? -2 : cover_first ? -3 : -1,
                                      equal_height ? 3+top_delta : 4) : rectangle(-1.3,1.3,-2,3);
        if (!side && hole) {
          auto inner = rectangle(-1.1,-.8,0,.5);
          std::reverse(inner.begin(),inner.end()); for (auto &use : inner) use.reversed = true;
          face.holes.push_back(std::move(inner));
        }
        f.faces[side] = face.id; f.model.faces.push_back(std::move(face));
      }
      return f;
    };
    const std::array<SurfaceDomain,2> charts{SurfaceDomain{{-1.4,-2.1},{1.4,3.1}},
        SurfaceDomain{{1.7,-1.1},{4.6,4.1}}};
    auto check = [&](const Fixture &f,size_t spans,double total) {
      const auto bytes = encode(f.model,{});
      const auto section = section_parallel_cylinder_faces(f.model,f.faces[0],f.faces[1],charts);
      require(section.status == BoundaryPlaneStatus::Resolved && section.sections.size() == 2,
              "Bounded Cylinder/Cylinder clipping failed: "+section.message);
      size_t count = 0; double length = 0;
      for (const auto &branch : section.sections) for (const auto &span : branch.segments) {
        ++count; length += span.end-span.start;
        require(span.first_event && span.last_event && span.first_event <= section.events.size() &&
                span.last_event <= section.events.size(),"Cylinder span lost original boundary events");
        require(!section.events[span.first_event-1].attachments.empty() &&
                !section.events[span.last_event-1].attachments.empty(),"Cylinder span lost native edge attachment");
      }
      require(count == spans && std::abs(length-total) < 1e-10,"Cylinder clipping lost finite material or hole spans");
      const auto reversed = section_parallel_cylinder_faces(f.model,f.faces[1],f.faces[0],{charts[1],charts[0]});
      require(reversed.status == BoundaryPlaneStatus::Resolved && reversed.sections.size() == 2,
              "Reversed Cylinder clipping failed: "+reversed.message);
      size_t reverse_count = 0; double reverse_length = 0;
      for (const auto &branch : reversed.sections) for (const auto &span : branch.segments)
        { ++reverse_count; reverse_length += span.end-span.start; }
      require(reverse_count == count && std::abs(reverse_length-length) < 1e-10,"Operand reversal changed Cylinder material");
      require(encode(f.model,{}) == bytes,"Cylinder clipping modified its source");
    };
    {
      auto cap_fixture = make_pair(1,false,false,true,0.,1.);
      Model &model = cap_fixture.model; std::string error;
      auto add_cap = [&](double height,bool hole) {
        Surface plane; plane.id = model.next_id++; plane.origin = {0,0,height};
        plane.u = {1,0,0}; plane.v = {0,1,0}; model.surfaces.push_back(plane);
        Face cap; cap.id = model.next_id++; cap.surface = plane.id;
        auto circle = [&](double radius) {
          Curve c{0,CurveKind::Conic,{1,0,height},{radius,0,0},{0,radius,0}};
          require(append_curve(model,c,.2,.2+2*std::numbers::pi,0,0,true,nullptr,&error),error);
          const Edge &e = model.edges.back();
          const auto uv = planar_parameter_curve(c,e,plane,1e-9,&error);
          require(bool(uv),error);
          return Coedge{e.id,false,std::make_shared<const Curve>(*uv)};
        };
        cap.outer = {circle(1)};
        if (hole) { auto use = circle(.25); use.reversed = true; cap.holes = {{use}}; }
        model.faces.push_back(cap); return cap.id;
      };
      const Id cap = add_cap(0,false), second_cap = add_cap(1,false), holed_cap = add_cap(.5,true);
      const auto input = encode(model,{});
      Surface cylinder = *surface(model,face(model,cap_fixture.faces[0])->surface);
      const auto border = intersect_face_boundaries_quadric(model,std::array<Id,1>{cap},cylinder);
      require(border.status == BoundaryPlaneStatus::Resolved && border.events.size() == 2 && border.conic_visits,
              "Circular cap border failed native Cylinder discovery: "+border.message);
      for (const auto &event : border.events)
        require(!event.vertex && event.attachments.size() == 1 && std::abs(event.position.x-.5) < 1e-12 &&
                std::abs(std::abs(event.position.y)-std::sqrt(.75)) < 1e-12,
                "Circular cap crossing lost its original parameter or analytic root");
      const auto section = section_planar_cylinder_faces(model,cap,cap_fixture.faces[0]);
      require(section.status == BoundaryPlaneStatus::Resolved && section.segments.size() == 1 &&
              section.events.size() == 4 && section.conic_visits == border.conic_visits &&
              std::abs(section.segments[0].end-section.segments[0].start-2*std::numbers::pi/3) < 1e-12,
              "Circular cap failed bounded Cylinder arc clipping (events "+std::to_string(section.events.size())+
              ", spans "+std::to_string(section.segments.size())+"): "+section.message);
      const auto holes = section_planar_cylinder_faces(model,holed_cap,cap_fixture.faces[0]);
      require(holes.status == BoundaryPlaneStatus::Resolved && holes.events.size() == 6 && holes.segments.size() == 2,
              "Conic hole borders were omitted from Cylinder clipping: "+holes.message);
      const std::array<SurfaceDomain,2> domains{SurfaceDomain{{-.1,-1.1},{2.1,1.1}},charts[0]};
      const std::vector<AnalyticFacePair> pairs{{{cap,cap_fixture.faces[0]},domains},
          {{second_cap,cap_fixture.faces[0]},domains}};
      PlanarQuadricBatchOptions exact_budget; exact_budget.discovery.max_conic_visits = 2*border.conic_visits;
      const auto graph = build_analytic_graph_batch(model,pairs,exact_budget,&error);
      require(graph && graph->cuts.size() == 2,"Conic cap cuts failed paired graph construction: "+error);
      std::vector<Coedge> cuts;
      for (const auto &cut : graph->cuts) for (const auto &arc : cut.uses) if (arc.face == cap) cuts.push_back(arc.use);
      const auto regions = split_face_regions(graph->model,cap,cuts,std::nullopt,{},&error);
      require(regions && regions->faces.size() == 2,"Curved cap border failed two-region reconstruction: "+error);
      const auto bytes = encode(regions->model,{});
      const auto restored = decode(bytes.data(),bytes.size(),&error);
      require(restored && encode(restored->model,{}) == bytes,"Curved cap cuts failed native persistence");
      auto reversed = pairs; std::reverse(reversed.begin(),reversed.end());
      for (auto &pair : reversed) { std::swap(pair.faces[0],pair.faces[1]); std::swap(pair.charts[0],pair.charts[1]); }
      const auto swapped = build_analytic_graph_batch(model,reversed,exact_budget,&error);
      require(swapped && encode(swapped->model,{}) == encode(graph->model,{}),
              "Curved cap graph allocation changed with pair/operand order: "+error);
      auto shared_limit = exact_budget; shared_limit.discovery.max_conic_visits = border.conic_visits;
      require(!build_analytic_graph_batch(model,pairs,shared_limit,&error),
              "Conic isolation budget reset between paired face queries");
      BoundaryPlaneOptions disabled; disabled.max_conic_visits = 0;
      const auto no_work = intersect_face_boundaries_quadric(model,std::array<Id,1>{cap},cylinder,disabled);
      require(no_work.status == BoundaryPlaneStatus::Limit && no_work.events.empty() && !no_work.conic_visits,
              "Disabled Conic isolation still queried a curved border");
      disabled.max_conic_visits = 1;
      const auto exhausted = intersect_face_boundaries_quadric(model,std::array<Id,1>{cap},cylinder,disabled);
      require(exhausted.status == BoundaryPlaneStatus::Limit && exhausted.events.empty() &&
              exhausted.edges.empty() && exhausted.conic_visits == 1,"Conic border work exhaustion leaked data");
      disabled = {}; disabled.max_events = 1;
      const auto capped = intersect_face_boundaries_quadric(model,std::array<Id,1>{cap},cylinder,disabled);
      require(capped.status == BoundaryPlaneStatus::Limit && capped.events.empty() && capped.edges.empty(),
              "Conic border event cap published its first root");
      require(encode(model,{}) == input,"Conic cap discovery or reconstruction changed the input");
    }
    const auto plain = make_pair(6,false), holed = make_pair(6,true);
    check(plain,2,8); check(holed,3,7.5);
    auto sheared = holed;
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z+.25*p.x}; };
    for (auto &v : sheared.model.vertices) v.position = shear(v.position)+Vec3{3,-2,4};
    for (auto &c : sheared.model.curves) {
      c.origin = shear(c.origin)+Vec3{3,-2,4}; c.u = shear(c.u); c.v = shear(c.v); c.w = shear(c.w);
    }
    for (auto &s : sheared.model.surfaces) {
      s.origin = shear(s.origin)+Vec3{3,-2,4}; s.u = shear(s.u); s.v = shear(s.v); s.w = shear(s.w);
    }
    check(sheared,3,7.5);
    auto check_graph = [&](const Fixture &f,std::array<SurfaceDomain,2> domains,size_t count,bool split_first) {
      std::string error; const auto input = encode(f.model,{});
      std::vector<AnalyticFacePair> pairs{{{f.faces[0],f.faces[1]},domains}};
      const auto graph = build_analytic_graph_batch(f.model,pairs,{},&error);
      require(graph && graph->cuts.size() == count,"Cylinder paired graph construction failed: "+error);
      for (const auto &cut : graph->cuts) {
        const Edge &e = *edge(graph->model,cut.edge); const Curve &c = *curve(graph->model,e.curve);
        require(c.kind == CurveKind::Line && cut.uses.size() == 2,"Cylinder graph lost native Line pairing");
        for (const auto &arc : cut.uses) {
          const Surface &s = *surface(graph->model,face(graph->model,arc.face)->surface);
          require(arc.use.parameter_curve && check_parameter_curve(c,*arc.use.parameter_curve,s,e,
              arc.use.parameter_tolerance).status == ParameterCurveStatus::Verified,"Cylinder graph retained an unverified map");
        }
      }
      const auto bytes = encode(graph->model,{});
      std::swap(pairs[0].faces[0],pairs[0].faces[1]); std::swap(pairs[0].charts[0],pairs[0].charts[1]);
      const auto reversed = build_analytic_graph_batch(f.model,pairs,{},&error);
      require(reversed && encode(reversed->model,{}) == bytes,"Cylinder graph allocation changed with operand order: "+error);
      const std::vector<AnalyticFaceRegion> first{{f.faces[0],domains[0]}}, second{{f.faces[1],domains[1]}};
      const auto automatic = build_analytic_operand_graph(f.model,first,second,{},&error);
      require(automatic && encode(automatic->model,{}) == bytes,"Automatic Cylinder pair discovery diverged from supplied graph: "+error);
      const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(reload && encode(reload->model,{}) == bytes,"Paired Cylinder graph failed persistence");
      const auto crossings = discover_quadric_cut_crossings(*graph);
      require(crossings.status == QuadricCutCrossings::Status::Resolved && crossings.events.empty(),
              "Cylinder-only Line incidences required an unrelated Plane: "+crossings.message);
      if (split_first) {
        std::vector<Coedge> uses;
        for (const auto &cut : graph->cuts) for (const auto &arc : cut.uses)
          if (arc.face == f.faces[0]) uses.push_back(arc.use);
        const auto regions = split_face_regions(graph->model,f.faces[0],uses,domains[0],{},&error);
        require(regions && regions->faces.size() == 3,"Paired Cylinder Lines failed native first-face reconstruction: "+error);
      }
      PlanarQuadricBatchOptions fitting; fitting.max_map_segments = 1;
      require(!build_analytic_graph_batch(f.model,pairs,fitting,&error),"Cylinder fitting cap leaked a partial graph");
      require(encode(f.model,{}) == input,"Paired Cylinder graph changed its source");
    };
    check_graph(plain,charts,2,false); check_graph(holed,charts,3,false);
    check_graph(sheared,charts,3,false);
    auto covered_charts = charts; covered_charts[1].min[1] = -3.1;
    check_graph(make_pair(6,false,true),covered_charts,2,true);
    check_graph(make_pair(6,true,true),covered_charts,3,true);
    {
      auto equal_charts = charts; equal_charts[1].min[1] = -2.1;
      const auto equal = make_pair(6,false,false,true);
      const auto hole = make_pair(6,true,false,true);
      check_graph(equal,equal_charts,2,true); check_graph(hole,equal_charts,3,true);
      const auto input = encode(equal.model,{}); std::string error;
      const auto sections = section_parallel_cylinder_faces(equal.model,equal.faces[0],equal.faces[1],equal_charts);
      require(sections.status == BoundaryPlaneStatus::Resolved && sections.events.size() == 4 &&
              sections.sections.size() == 2,"Equal-height Cylinder borders were not reconciled: "+sections.message);
      for (const auto &event : sections.events)
        require(event.attachments.size() == 2,"Reconciled Cylinder endpoint lost an original border attachment");
      const std::vector<AnalyticFacePair> pairs{{{equal.faces[0],equal.faces[1]},equal_charts}};
      const auto all = split_analytic_face_pairs(equal.model,pairs,{},&error);
      require(all && all->partition.regions.faces.size() == 6 && all->partition.cuts.size() == 2 &&
              all->partition.regions.offsets == std::vector<size_t>{0,3,6},
              "Equal-height Cylinder cuts failed complete incident-face reconstruction: "+error);
      const auto bytes = encode(all->partition.regions.model,{});
      const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(reload && encode(reload->model,{}) == bytes,"Equal-height Cylinder regions failed persistence");
      auto affine_equal = equal;
      for (auto &v : affine_equal.model.vertices) v.position = shear(v.position)+Vec3{3,-2,4};
      for (auto &c : affine_equal.model.curves) {
        c.origin = shear(c.origin)+Vec3{3,-2,4}; c.u = shear(c.u); c.v = shear(c.v); c.w = shear(c.w);
      }
      for (auto &s : affine_equal.model.surfaces) {
        s.origin = shear(s.origin)+Vec3{3,-2,4}; s.u = shear(s.u); s.v = shear(s.v); s.w = shear(s.w);
      }
      check_graph(affine_equal,equal_charts,2,true);
      const auto affine_all = split_analytic_face_pairs(affine_equal.model,
          std::vector<AnalyticFacePair>{{{affine_equal.faces[0],affine_equal.faces[1]},equal_charts}}, {},&error);
      require(affine_all && affine_all->partition.regions.faces.size() == 6,
              "Equal-height border identity failed complete reconstruction after shear: "+error);
      const std::vector<AnalyticFacePair> hole_pairs{{{hole.faces[0],hole.faces[1]},equal_charts}};
      require(!split_analytic_face_pairs(hole.model,hole_pairs,{},&error) &&
              error.starts_with("Analytic pair reconstruction: Analytic face reconstruction:"),
              "Incomplete opposite hole-wall cuts were published as complete regions: "+error);
      const auto nearby = make_pair(6,false,false,true,1e-10);
      const auto unproved = section_parallel_cylinder_faces(nearby.model,nearby.faces[0],nearby.faces[1],equal_charts);
      require(unproved.status == BoundaryPlaneStatus::Unresolved && unproved.events.empty() && unproved.sections.empty(),
              "Nearby but unequal Cylinder end heights were proximity-merged");
      BoundaryPlaneOptions no_proof; no_proof.max_junction_visits = 0;
      const auto disabled = section_parallel_cylinder_faces(equal.model,equal.faces[0],equal.faces[1],equal_charts,no_proof);
      require(disabled.status == BoundaryPlaneStatus::Unresolved && disabled.events.empty() && disabled.sections.empty(),
              "Disabled exact border proof still joined independent events");
      no_proof.max_junction_visits = 1;
      const auto starved = section_parallel_cylinder_faces(equal.model,equal.faces[0],equal.faces[1],equal_charts,no_proof);
      require(starved.status == BoundaryPlaneStatus::Limit && starved.events.empty() && starved.sections.empty(),
              "Exact border proof bypassed its visit limit");
      require(encode(equal.model,{}) == input,"Exact border identity modified original geometry");
      for (double offset : {1.,1.25,1.5}) {
        const auto unit = make_pair(offset,false,false,true,0.,1.);
        const auto original = encode(unit.model,{});
        const auto clipped = section_parallel_cylinder_faces(unit.model,unit.faces[0],unit.faces[1],equal_charts);
        require(clipped.status == BoundaryPlaneStatus::Resolved && clipped.events.size() == 4 &&
                clipped.sections.size() == 2,"Irrational Cylinder cap roots were not reconciled: "+clipped.message);
        bool rounded_root = false; size_t spans = 0; double length = 0;
        const Surface &support = *surface(unit.model,face(unit.model,unit.faces[0])->surface);
        for (const auto &event : clipped.events) {
          const auto sign = point_quadric_sign(event.position,support);
          require(sign && event.attachments.size() == 2,"Irrational cap root lost native border constraints");
          rounded_root |= *sign != 0;
        }
        for (const auto &branch : clipped.sections) for (const auto &span : branch.segments) {
          ++spans; length += span.end-span.start;
        }
        require(rounded_root && spans == 2 && std::abs(length-10) < 1e-12,
                "Irrational-root coverage did not exercise rounded coordinates or complete finite spans");
        check_graph(unit,equal_charts,2,true);
        const auto regions = split_analytic_face_pairs(unit.model,
            std::vector<AnalyticFacePair>{{{unit.faces[0],unit.faces[1]},equal_charts}}, {},&error);
        require(regions && regions->partition.regions.faces.size() == 6 &&
                regions->partition.regions.offsets == std::vector<size_t>{0,3,6},
                "Irrational cap roots failed complete incident-wall reconstruction: "+error);
        const auto region_bytes = encode(regions->partition.regions.model,{});
        const auto reloaded = decode(region_bytes.data(),region_bytes.size(),&error);
        require(reloaded && encode(reloaded->model,{}) == region_bytes,
                "Irrational-root wall regions failed persistence");
        require(encode(unit.model,{}) == original,"Constraint-based cap identity modified its source");
      }
      const auto near_unit = make_pair(1,false,false,true,1e-10,1.);
      const auto near_caps = section_parallel_cylinder_faces(near_unit.model,
          near_unit.faces[0],near_unit.faces[1],equal_charts);
      require(near_caps.status == BoundaryPlaneStatus::Unresolved && near_caps.events.empty() && near_caps.sections.empty(),
              "Irrational-root proof merged distinct nearby cap planes");
      auto altered = make_pair(1,false,false,true,0.,1.);
      const Id altered_curve = edge(altered.model,face(altered.model,altered.faces[0])->outer[2].edge)->curve;
      for (auto &c : altered.model.curves) if (c.id == altered_curve) c.u.x = std::nextafter(1.,2.);
      const auto altered_bytes = encode(altered.model,{});
      const auto near_axes = section_parallel_cylinder_faces(altered.model,
          altered.faces[0],altered.faces[1],equal_charts);
      require(near_axes.status == BoundaryPlaneStatus::Unresolved && near_axes.events.empty() && near_axes.sections.empty(),
              "Irrational-root proof accepted merely near-matching original radial axes");
      require(encode(altered.model,{}) == altered_bytes,"Rejected cap constraints modified their source");
      for (Vec3 offset : {Vec3{1.25,.5,0},Vec3{1.25,.625,0},Vec3{1.5,.25,0}}) {
        auto diagonal = make_pair(offset.x,false,false,true,0.,1.);
        const Id shifted_surface = face(diagonal.model,diagonal.faces[1])->surface;
        std::set<Id> moved_curves,moved_vertices;
        for (const auto &use : face(diagonal.model,diagonal.faces[1])->outer) {
          const Edge &e = *edge(diagonal.model,use.edge);
          moved_curves.insert(e.curve); moved_vertices.insert(e.vertices[0]); moved_vertices.insert(e.vertices[1]);
        }
        for (auto &s : diagonal.model.surfaces) if (s.id == shifted_surface) s.origin.y += offset.y;
        for (auto &c : diagonal.model.curves) if (moved_curves.contains(c.id)) c.origin.y += offset.y;
        for (auto &v : diagonal.model.vertices) if (moved_vertices.contains(v.id)) v.position.y += offset.y;
        const auto original = encode(diagonal.model,{});
        const Surface &a = *surface(diagonal.model,face(diagonal.model,diagonal.faces[0])->surface);
        const Surface &b = *surface(diagonal.model,shifted_surface);
        const auto auxiliary = parallel_cylinder_radical_plane(a,b);
        const auto clipped = section_parallel_cylinder_faces(diagonal.model,
            diagonal.faces[0],diagonal.faces[1],equal_charts);
        require(clipped.status == BoundaryPlaneStatus::Resolved && clipped.events.size() == 4 &&
                clipped.junction_visits > 0,"Diagonal native border roots lost branch identity: "+clipped.message);
        size_t spans = 0; double total = 0;
        for (const auto &branch : clipped.sections) for (const auto &span : branch.segments) {
          ++spans; total += span.end-span.start;
        }
        require(spans == 2 && std::abs(total-10) < 1e-12 && (auxiliary || clipped.conic_visits > 0),
                "Unrepresentable auxiliary Plane bypassed original-surface isolation or lost material");
        for (const auto &event : clipped.events)
          require(event.attachments.size() == 2,"Diagonal cap identity lost an original edge attachment");
        check_graph(diagonal,equal_charts,2,true);
        BoundaryPlaneOptions quota; quota.max_junction_visits = clipped.junction_visits-1;
        const auto exhausted = section_parallel_cylinder_faces(diagonal.model,
            diagonal.faces[0],diagonal.faces[1],equal_charts,quota);
        require(exhausted.status == BoundaryPlaneStatus::Limit && exhausted.events.empty() && exhausted.sections.empty(),
                "Diagonal branch identity work escaped its limit or published partial data");
        if (!auxiliary) {
          require(clipped.conic_visits > 1,"Original-surface query did not expose root-isolation work");
          quota = {}; quota.max_conic_visits = clipped.conic_visits-1;
          const auto limited = section_parallel_cylinder_faces(diagonal.model,
              diagonal.faces[0],diagonal.faces[1],equal_charts,quota);
          require(limited.status == BoundaryPlaneStatus::Limit && limited.events.empty() && limited.sections.empty(),
                  "Opposing-surface queries did not share Conic isolation work");
          Model batch = diagonal.model;
          Face clone = *face(batch,diagonal.faces[0]); clone.id = batch.next_id++;
          batch.faces.push_back(clone);
          PlanarQuadricBatchOptions policy; policy.discovery.max_conic_visits = clipped.conic_visits;
          const auto graph = build_analytic_graph_batch(batch,
              std::vector<AnalyticFacePair>{{{diagonal.faces[0],diagonal.faces[1]},equal_charts},
                                           {{clone.id,diagonal.faces[1]},equal_charts}},policy,&error);
          require(!graph && error.find("Conic work") != std::string::npos,
                  "Parallel-Cylinder pair isolation work was not charged across the batch: "+error);
        }
        require(encode(diagonal.model,{}) == original,"Diagonal border discovery changed source geometry");
      }
    }
    {
      const auto f = make_pair(6,false,true);
      auto source = f.model; std::string error;
      auto add_plane = [&](Vec3 origin,Vec3 v) {
        Surface s; s.id = source.next_id++; s.origin = origin; s.u = {1,0,0}; s.v = v;
        source.surfaces.push_back(s);
        Face face; face.id = source.next_id++; face.surface = s.id;
        const std::array<Vec3,4> points{origin-s.u*20-v*20,origin+s.u*20-v*20,
                                      origin+s.u*20+v*20,origin-s.u*20+v*20};
        Id first = 0,previous = 0;
        for (size_t i = 0; i < 4; ++i) {
          Selection added;
          require(append_curve(source,*line(points[i],points[(i+1)%4]),0,1,previous,
                  i == 3 ? first : 0,false,&added,&error),error);
          const Edge e = *edge(source,added.edges.front());
          if (!i) first = e.vertices[0];
          previous = e.vertices[1]; face.outer.push_back({e.id});
        }
        source.faces.push_back(face); return face.id;
      };
      const Id flat = add_plane({}, {0,1,0});
      const Id tilted = add_plane({0,4,0},{0,1,.125});
      Face clone = *face(source,flat); clone.id = source.next_id++; source.faces.push_back(clone);
      const SurfaceDomain plane_chart{{-21,-21},{21,21}};
      const std::vector<AnalyticFacePair> pairs{
          {{f.faces[0],f.faces[1]},covered_charts},
          {{flat,f.faces[0]},{plane_chart,covered_charts[0]}},
          {{tilted,f.faces[0]},{plane_chart,covered_charts[0]}},
          {{clone.id,f.faces[1]},{plane_chart,covered_charts[1]}}};
      const auto input = encode(source,{});
      const auto graph = build_analytic_graph_batch(source,pairs,{},&error);
      require(graph && graph->cuts.size() == 5,"Mixed paired-Cylinder/Conic graph failed: "+error);
      {
        auto tee = *graph; tee.cuts.clear(); Id generator = 0;
        for (const auto &cut : graph->cuts) {
          const Edge &e = *edge(graph->model,cut.edge); const Curve &c = *curve(graph->model,e.curve);
          const bool cap = std::any_of(cut.uses.begin(),cut.uses.end(),[&](const auto &arc) { return arc.face == flat; });
          if (cap || (c.kind == CurveKind::Line && c.origin.y > 0)) {
            tee.cuts.push_back(cut); if (c.kind == CurveKind::Line) generator = e.id;
          }
        }
        require(tee.cuts.size() == 2 && generator,"Endpoint fixture lost its paired cuts");
        const Id endpoint = tee.model.next_id++;
        for (auto &e : tee.model.edges) if (e.id == generator) {
          e.end = 0; e.vertices[1] = endpoint;
          tee.model.vertices.push_back({endpoint,evaluate(*curve(tee.model,e.curve),0)});
        }
        const auto original = encode(tee.model,{});
        const auto junction = discover_quadric_cut_crossings(tee);
        require(junction.status == QuadricCutCrossings::Status::Resolved && junction.events.size() == 1 &&
                junction.events[0].vertex == endpoint && junction.events[0].position == Vec3{3,4,0},
                "Generator endpoint failed exact interior-Conic junction proof: "+junction.message);
        const auto split = partition_intersection_graph(tee,junction.events,1e-9,&error);
        require(split && split->graph.cuts.size() == 3 && split->graph.model.vertices.size() == tee.model.vertices.size() &&
                split->graph.vertices.size() == 1 && split->graph.vertices[0].vertex == endpoint,
                "Endpoint junction duplicated its existing vertex or failed Conic subdivision: "+error);
        const auto stored = encode(split->graph.model,{});
        const auto restored = decode(stored.data(),stored.size(),&error);
        require(restored && encode(restored->model,{}) == stored,"Endpoint junction failed persistence");
        auto reverse = tee;
        for (auto &e : reverse.model.edges) if (e.id == generator) {
          std::swap(e.start,e.end); std::swap(e.vertices[0],e.vertices[1]);
        }
        std::reverse(reverse.cuts.begin(),reverse.cuts.end());
        const auto reversed = discover_quadric_cut_crossings(reverse);
        require(reversed.status == QuadricCutCrossings::Status::Resolved && reversed.events.size() == 1 &&
                reversed.events[0].vertex == endpoint,"Reversed generator endpoint lost its native junction: "+reversed.message);
        auto near = tee;
        for (auto &e : near.model.edges) if (e.id == generator) e.end = 1e-10;
        for (auto &v : near.model.vertices) if (v.id == endpoint) v.position.z = 1e-10;
        const auto interior = discover_quadric_cut_crossings(near);
        require(interior.status == QuadricCutCrossings::Status::Unresolved && interior.events.empty(),
                "Near-end interior root was snapped to an endpoint");
        auto off = tee;
        const Id spatial = edge(off.model,generator)->curve;
        for (auto &c : off.model.curves) if (c.id == spatial) c.origin.x = std::nextafter(3.,4.);
        for (auto &v : off.model.vertices) if (v.id == endpoint) v.position.x = std::nextafter(3.,4.);
        const auto unproved = discover_quadric_cut_crossings(off);
        require(unproved.status == QuadricCutCrossings::Status::Unresolved && unproved.events.empty(),
                "Near-Conic endpoint acquired exact junction identity");
        PlanarCutCrossingOptions budget; budget.max_junction_visits = 1;
        const auto limited = discover_quadric_cut_crossings(tee,budget);
        require(limited.status == QuadricCutCrossings::Status::Limit && limited.events.empty(),
                "Endpoint junction escaped its work budget");
        require(encode(tee.model,{}) == original,"Endpoint junction proof changed its source");
      }
      PlanarCutCrossingOptions policy; policy.max_events = 3;
      for (double offset : {1.,1.25,1.5}) for (double slope : {0.,.125}) {
        auto unit = make_pair(offset,false,true,false,0.,1.);
        Model &m = unit.model;
        Surface plane; plane.id = m.next_id++; plane.u = {1,0,0}; plane.v = {0,1,slope};
        m.surfaces.push_back(plane);
        Face cap; cap.id = m.next_id++; cap.surface = plane.id;
        const std::array<Vec3,4> corners{plane.u*-10-plane.v*10,plane.u*10-plane.v*10,
            plane.u*10+plane.v*10,plane.u*-10+plane.v*10};
        Id first = 0,previous = 0;
        for (size_t i = 0; i < 4; ++i) {
          Selection added;
          require(append_curve(m,*line(corners[i],corners[(i+1)%4]),0,1,previous,
              i == 3 ? first : 0,false,&added,&error),error);
          const Edge e = *edge(m,added.edges.front()); if (!i) first = e.vertices[0];
          previous = e.vertices[1]; cap.outer.push_back({e.id});
        }
        m.faces.push_back(cap);
        const auto collected = build_analytic_graph_batch(m,std::vector<AnalyticFacePair>{
            {{unit.faces[0],unit.faces[1]},covered_charts},
            {{cap.id,unit.faces[0]},{plane_chart,covered_charts[0]}}},{},&error);
        require(collected && collected->cuts.size() == 3,"Rounded endpoint fixture collection failed: "+error);
        auto tee = *collected; tee.cuts.clear(); Id generator = 0;
        for (const auto &cut : collected->cuts) {
          const Curve &c = *curve(collected->model,edge(collected->model,cut.edge)->curve);
          if (c.kind == CurveKind::Conic || c.origin.y > 0) {
            tee.cuts.push_back(cut); if (c.kind == CurveKind::Line) generator = cut.edge;
          }
        }
        const Id endpoint = tee.model.next_id++;
        for (auto &e : tee.model.edges) if (e.id == generator) {
          const Curve &c = *curve(tee.model,e.curve);
          e.end = slope*c.origin.y; e.vertices[1] = endpoint;
          tee.model.vertices.push_back({endpoint,evaluate(c,e.end)});
        }
        const Vec3 point = vertex(tee.model,endpoint)->position;
        const Surface &cylinder = *surface(tee.model,face(tee.model,unit.faces[0])->surface);
        require(point_quadric_sign(point,cylinder) != std::optional<int>(0),
                "Rounded endpoint fixture accidentally used a representable radial root");
        const auto input = encode(tee.model,{});
        const auto joined = discover_quadric_cut_crossings(tee);
        require(joined.status == QuadricCutCrossings::Status::Resolved && joined.events.size() == 1 &&
                joined.events[0].vertex == endpoint,"Rounded generator endpoint lacked a section identity: "+joined.message);
        const auto partitioned = partition_intersection_graph(tee,joined.events,1e-9,&error);
        require(partitioned && partitioned->graph.cuts.size() == 3 &&
                partitioned->graph.model.vertices.size() == tee.model.vertices.size(),
                "Rounded endpoint partition failed or duplicated its vertex: "+error);
        const auto bytes = encode(partitioned->graph.model,{});
        const auto reload = decode(bytes.data(),bytes.size(),&error);
        require(reload && encode(reload->model,{}) == bytes,"Rounded endpoint partition failed persistence");
        {
          auto scoped = tee;
          Face duplicate = *face(scoped.model,cap.id); duplicate.id = scoped.model.next_id++;
          scoped.model.faces.push_back(duplicate);
          Curve cross{0,CurveKind::Line,{point.x,0,0},{0,1,slope}};
          Selection added;
          require(append_curve(scoped.model,cross,0,2.5,0,0,false,&added,&error),error);
          const Edge e = *edge(scoped.model,added.edges.front());
          IntersectionCut planar_cut; planar_cut.intersection = 2000; planar_cut.edge = e.id;
          for (Id id : {cap.id,duplicate.id}) {
            const Surface &s = *surface(scoped.model,face(scoped.model,id)->surface);
            const auto uv = planar_parameter_curve(cross,e,s,1e-9,&error);
            require(bool(uv),"Rounded cross-scope Line map failed: "+error);
            planar_cut.uses.push_back({id,{e.id,false,std::make_shared<Curve>(*uv)}});
          }
          scoped.cuts.push_back(planar_cut);
          const auto original = encode(scoped.model,{});
          const auto planar = discover_planar_mixed_cut_crossings(scoped);
          const auto curved = discover_quadric_cut_crossings(scoped);
          require(planar.status == PlanarCutCrossings::Status::Resolved && planar.events.size() == 1 &&
                  curved.status == QuadricCutCrossings::Status::Resolved && curved.events.size() == 1,
                  "Rounded cross-scope discoveries failed: "+planar.message+curved.message);
          const auto joined = reconcile_exact_cut_events(scoped,planar.events[0],curved.events[0],1e-9,10000);
          require(joined.status == PlanarCutCrossings::Status::Resolved && joined.events.size() == 1 &&
                  joined.events[0].vertex == endpoint && joined.events[0].attachments.size() == 3,
                  "Rounded cross-scope endpoint lost native identity: "+joined.message);
          const auto result = partition_intersection_graph(scoped,joined.events,1e-9,&error);
          require(result && result->graph.cuts.size() == 5 &&
                  result->graph.model.vertices.size() == scoped.model.vertices.size(),
                  "Rounded cross-scope subdivision duplicated its endpoint: "+error);
          const auto encoded = encode(result->graph.model,{});
          const auto decoded = decode(encoded.data(),encoded.size(),&error);
          require(decoded && encode(decoded->model,{}) == encoded,"Rounded cross-scope subdivision failed persistence");
          const auto backward = reconcile_exact_cut_events(scoped,curved.events[0],planar.events[0],1e-9,10000);
          require(backward.status == PlanarCutCrossings::Status::Resolved && backward.events[0].vertex == endpoint,
                  "Rounded cross-scope join depended on event order: "+backward.message);
          const auto limited = reconcile_exact_cut_events(scoped,planar.events[0],curved.events[0],1e-9,
              joined.junction_visits-1);
          require(limited.status == PlanarCutCrossings::Status::Limit && limited.events.empty(),
                  "Rounded branch proof escaped aggregate work budget");
          auto altered = scoped;
          const Id spatial = edge(altered.model,generator)->curve;
          for (auto &c : altered.model.curves) if (c.id == spatial) c.origin.x = std::nextafter(c.origin.x,2.);
          for (auto &v : altered.model.vertices) if (v.id == endpoint) v.position.x = std::nextafter(v.position.x,2.);
          const auto unproved = reconcile_exact_cut_events(altered,planar.events[0],curved.events[0],1e-9,10000);
          require(unproved.status == PlanarCutCrossings::Status::Unresolved && unproved.events.empty(),
                  "Rounded cross-scope join accepted altered generator coefficients");
          require(encode(scoped.model,{}) == original,"Rounded cross-scope proof changed its source");
        }
        {
          auto multi = tee;
          const auto original_cut = *std::find_if(tee.cuts.begin(),tee.cuts.end(),
              [&](const auto &cut) { return cut.edge == generator; });
          const Edge original_edge = *edge(multi.model,generator);
          const Edge full_edge = *edge(collected->model,generator);
          const Curve spatial = *curve(multi.model,original_edge.curve);
          Selection added;
          require(append_curve(multi.model,spatial,original_edge.end,full_edge.end,endpoint,
              full_edge.vertices[1],false,&added,&error),error);
          auto continuation = original_cut; continuation.intersection = 1000;
          continuation.edge = added.edges.front();
          for (auto &arc : continuation.uses) arc.use.edge = continuation.edge;
          multi.cuts.push_back(continuation);
          const auto multi_input = encode(multi.model,{});
          PlanarCutCrossingOptions one_event; one_event.max_events = 1;
          const auto junction = discover_quadric_cut_crossings(multi,one_event);
          require(junction.status == QuadricCutCrossings::Status::Resolved && junction.events.size() == 1 &&
                  junction.events[0].vertex == endpoint && junction.events[0].attachments.size() == 3,
                  "Multiway rounded endpoint lost shared vertex or original attachments: "+junction.message);
          const auto partition = partition_intersection_graph(multi,junction.events,1e-9,&error);
          require(partition && partition->graph.cuts.size() == 4 &&
                  partition->graph.model.vertices.size() == multi.model.vertices.size(),
                  "Multiway endpoint partition duplicated its native vertex: "+error);
          size_t uses = 0;
          for (const auto &cut : partition->graph.cuts) {
            const Edge &e = *edge(partition->graph.model,cut.edge);
            uses += e.vertices[0] == endpoint; uses += e.vertices[1] == endpoint;
          }
          require(uses == 4,"Multiway endpoint did not join all four native fragments");
          std::vector<Coedge> wall_cuts;
          for (const auto &cut : partition->graph.cuts) for (const auto &arc : cut.uses)
            if (arc.face == unit.faces[0]) wall_cuts.push_back(arc.use);
          const auto wall_regions = split_face_regions(partition->graph.model,unit.faces[0],wall_cuts,
              covered_charts[0],{},&error);
          require(wall_regions && wall_regions->faces.size() == 4,
                  "Multiway endpoint cuts failed complete four-region wall reconstruction: "+error);
          const auto stored = encode(partition->graph.model,{});
          const auto restored = decode(stored.data(),stored.size(),&error);
          require(restored && encode(restored->model,{}) == stored,"Multiway endpoint partition failed persistence");
          auto order = multi; std::reverse(order.cuts.begin(),order.cuts.end());
          std::swap(order.cuts[0].intersection,order.cuts.back().intersection);
          const auto reordered = discover_quadric_cut_crossings(order,one_event);
          require(reordered.status == QuadricCutCrossings::Status::Resolved && reordered.events.size() == 1 &&
                  reordered.events[0].vertex == endpoint && reordered.events[0].attachments.size() == 3,
                  "Changed discovery order lost multiway endpoint identity: "+reordered.message);
          auto distinct = multi; const Id duplicate = distinct.model.next_id++;
          distinct.model.vertices.push_back({duplicate,point});
          for (auto &e : distinct.model.edges) if (e.id == continuation.edge) e.vertices[0] = duplicate;
          const auto unjoined = discover_quadric_cut_crossings(distinct);
          require(unjoined.status == QuadricCutCrossings::Status::Unresolved && unjoined.events.empty(),
                  "Coincident but distinct endpoint IDs were proximity-aliased");
          auto work = one_event; work.max_junction_visits = junction.junction_visits-1;
          const auto limited = discover_quadric_cut_crossings(multi,work);
          require(limited.status == QuadricCutCrossings::Status::Limit && limited.events.empty(),
                  "Late multiway endpoint limit leaked earlier junction data");
          require(encode(multi.model,{}) == multi_input,"Multiway endpoint discovery modified native geometry");
        }
        auto reversed = tee; std::reverse(reversed.cuts.begin(),reversed.cuts.end());
        for (auto &e : reversed.model.edges) if (e.id == generator) {
          std::swap(e.start,e.end); std::swap(e.vertices[0],e.vertices[1]);
        }
        const auto backward = discover_quadric_cut_crossings(reversed);
        require(backward.status == QuadricCutCrossings::Status::Resolved && backward.events.size() == 1 &&
                backward.events[0].vertex == endpoint,"Reversed rounded endpoint lost section identity: "+backward.message);
        auto off = tee;
        const Id spatial = edge(off.model,generator)->curve;
        for (auto &c : off.model.curves) if (c.id == spatial) c.origin.x = std::nextafter(c.origin.x,2.);
        for (auto &v : off.model.vertices) if (v.id == endpoint) v.position.x = std::nextafter(v.position.x,2.);
        const auto altered = discover_quadric_cut_crossings(off);
        require(altered.status == QuadricCutCrossings::Status::Unresolved && altered.events.empty(),
                "Merely nearby generator coefficients inherited an original branch identity");
        require(encode(tee.model,{}) == input,"Rounded endpoint discovery modified original geometry");
      }
      const auto crossings = discover_quadric_cut_crossings(*graph,policy);
      require(crossings.status == QuadricCutCrossings::Status::Resolved && crossings.events.size() == 3,
              "Cylinder-only Line/Conic crossings failed: "+crossings.message);
      size_t upper = 0,lower_flat = 0,lower_tilt = 0;
      for (const auto &event : crossings.events) {
        if (event.position == Vec3{3,4,0} && event.attachments.size() == 4) ++upper;
        if (event.position == Vec3{3,-4,0} && event.attachments.size() == 3) ++lower_flat;
        if (event.position == Vec3{3,-4,-1} && event.attachments.size() == 2) ++lower_tilt;
      }
      require(upper == 1 && lower_flat == 1 && lower_tilt == 1,
              "Cross-face Cylinder junctions lost exact positions or original attachments");
      const auto partition = partition_intersection_graph(*graph,crossings.events,1e-9,&error);
      require(partition && partition->graph.cuts.size() == 14 && partition->graph.vertices.size() == 3,
              "Mixed Cylinder junction partition lost shared vertices: "+error);
      std::vector<Coedge> cuts;
      for (const auto &cut : partition->graph.cuts) for (const auto &arc : cut.uses)
        if (arc.face == f.faces[0]) cuts.push_back(arc.use);
      const auto regions = split_face_regions(partition->graph.model,f.faces[0],cuts,covered_charts[0],{},&error);
      require(regions && regions->faces.size() == 9,"Mixed Cylinder cuts failed native region reconstruction: "+error);
      const auto bytes = encode(regions->model,{});
      const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(reload && encode(reload->model,{}) == bytes,"Mixed Cylinder region graph failed persistence");
      auto reordered = *graph; std::reverse(reordered.cuts.begin(),reordered.cuts.end());
      const auto again = discover_quadric_cut_crossings(reordered,policy);
      require(again.status == QuadricCutCrossings::Status::Resolved && again.events.size() == 3,
              "Cut order changed cross-face Cylinder junction proof");
      policy.max_events = 2;
      const auto limited = discover_quadric_cut_crossings(*graph,policy);
      require(limited.status == QuadricCutCrossings::Status::Limit && limited.events.empty(),
              "Late mixed Cylinder event limit leaked earlier junctions");
      const std::vector<IntersectionFaceRegionRequest> requests{
          {f.faces[0],covered_charts[0]},{f.faces[1],covered_charts[1]},{flat},{tilted},{clone.id}};
      require(!resolve_analytic_cut_faces(*graph,requests,{},&error) && error.starts_with("Analytic face reconstruction:"),
              "Mixed Cylinder resolution did not reach the remaining slit check: "+error);
      require(encode(source,{}) == input,"Mixed Cylinder crossing proof changed original geometry");
    }
    BoundaryPlaneOptions cap; cap.max_events = 1;
    const auto limited = section_parallel_cylinder_faces(holed.model,holed.faces[0],holed.faces[1],charts,cap);
    require(limited.status == BoundaryPlaneStatus::Limit && limited.events.empty() && limited.sections.empty(),
            "Cylinder border cap leaked partial results");
    const auto interval_limit = section_parallel_cylinder_faces(holed.model,holed.faces[0],holed.faces[1],charts,{},1);
    require(interval_limit.status == BoundaryPlaneStatus::Limit && interval_limit.events.empty() && interval_limit.sections.empty(),
            "Cylinder interval cap leaked partial results");
    auto missing = plain;
    missing.model.faces.front().outer.front().parameter_curve.reset();
    const auto no_map = section_parallel_cylinder_faces(missing.model,missing.faces[0],missing.faces[1],charts);
    require(no_map.status == BoundaryPlaneStatus::Unresolved && no_map.events.empty() && no_map.sections.empty(),
            "Cylinder clipping accepted a missing source map");
    for (double offset : {0.,10.,12.}) {
      const auto f = make_pair(offset,false);
      const auto result = section_parallel_cylinder_faces(f.model,f.faces[0],f.faces[1],charts);
      require(result.status == (offset == 12 ? BoundaryPlaneStatus::Resolved : BoundaryPlaneStatus::Unresolved) &&
              result.events.empty() && result.sections.empty(),"Separated/tangent/coincident Cylinder clipping state failed");
    }
  }
  {
    auto cylinder = sphere(); cylinder.kind = SurfaceKind::Cylinder;
    Surface plane; plane.u = {0,1,0}; plane.v = {0,0,1};
    for (double x : {0.,.5,1.,std::nextafter(1.,0.),std::nextafter(1.,2.)}) {
      plane.origin = {x,0,0};
      const auto section = intersect_plane_cylinder_generators(plane,cylinder);
      require(bool(section),"Valid exact generator section was rejected");
      if (x > 1) {
        require(section->state == SurfaceIntersectionState::Separated && section->curves.empty(),
                "Adjacent-double plane miss produced generator lines"); continue;
      }
      require(section->state == SurfaceIntersectionState::Curves && section->tangent == (x == 1) &&
              section->curves.size() == (x == 1 ? 1 : 2),"Exact generator branch/tangency decision failed");
      for (const auto &line : section->curves) {
        require(line.kind == CurveKind::Line && line.u == cylinder.w &&
                curve_on_quadric(line,Edge{0,0,{},-2,3},cylinder,1e-12),
                "Generator failed complete native cylinder support check");
        for (double t : {-2.,0.,3.}) {
          const auto value = detail::exact::line_plane_sign(plane,line,t);
          require(value && !*value,"Representable generator retained a plane residual");
        }
      }
    }
    plane.origin = {.5,0,0};
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    for (auto *s : {&plane,&cylinder}) { s->origin = shear(s->origin); s->u = shear(s->u); s->v = shear(s->v); s->w = shear(s->w); }
    const auto sheared = intersect_plane_cylinder_generators(plane,cylinder);
    require(sheared && sheared->state == SurfaceIntersectionState::Curves && sheared->curves.size() == 2 &&
            !sheared->tangent,"Common affine shear lost the two generator branches");
    for (const auto &line : sheared->curves)
      require(curve_on_quadric(line,Edge{0,0,{},-2,3},cylinder,1e-12),"Sheared generator left its full cylinder support");
    cylinder = sphere(); cylinder.kind = SurfaceKind::Cylinder;
    plane.origin = {}; plane.u = {0,1,0}; plane.v = {0x1p-100,0,1};
    const auto slope = intersect_plane_cylinder_generators(plane,cylinder);
    require(slope && slope->state == SurfaceIntersectionState::Uncertain && slope->curves.empty(),
            "Tiny nonzero axial slope was turned into generators");
    plane.origin = {}; plane.u = {1,0,0}; plane.v = {0,0,1};
    cylinder.origin = {1e20,0,0};
    const auto collapsed = intersect_plane_cylinder_generators(plane,cylinder);
    require(collapsed && collapsed->state == SurfaceIntersectionState::Uncertain && collapsed->curves.empty(),
            "Two unrepresentable generator branches leaked a partial line");
    cylinder.origin = {};
    plane.v = plane.u;
    require(!intersect_plane_cylinder_generators(plane,cylinder),"Degenerate generator plane accepted");
    plane.v = {0,0,1}; cylinder.w = cylinder.u;
    require(!intersect_plane_cylinder_generators(plane,cylinder),"Singular generator cylinder accepted");
  }
  {
    auto a = sphere(), b = sphere(); b.origin = {1.5,1.5,0};
    require(quadric_supports_separated_on_axis(a,b,{1,1,0}) == std::optional<bool>(true),
            "Diagonal sphere separation was lost despite overlapping axis boxes");
    require(quadric_supports_separated_on_axis(a,b,{1,0,0}) == std::optional<bool>(false),
            "Poor witness axis invented separation");
    require(quadric_supports_separated_on_axis(b,a,{-1,-1,0}) == std::optional<bool>(true),
            "Support/axis reversal changed strict separation");
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    auto c = a, d = b;
    for (auto *s : {&c,&d}) { s->origin = shear(s->origin); s->u = shear(s->u); s->v = shear(s->v); s->w = shear(s->w); }
    require(quadric_supports_separated_on_axis(c,d,{.5,.5,-.25}) == std::optional<bool>(true),
            "Affine shear with transformed witness lost separation");
    b.origin = {2,0,0};
    require(quadric_supports_separated_on_axis(a,b,{1,0,0}) == std::optional<bool>(false),
            "Exact support touching was reported separated");
    b.origin.x = std::nextafter(2.,3.);
    require(quadric_supports_separated_on_axis(a,b,{1,0,0}) == std::optional<bool>(true),
            "Adjacent-double support clearance was rounded away");
    b.origin.x = std::nextafter(2.,0.);
    require(quadric_supports_separated_on_axis(a,b,{1,0,0}) == std::optional<bool>(false),
            "Adjacent-double support overlap was hidden");
    a.u = a.u*2; a.v = a.v*2; a.w = a.w*2; b.origin.x = 3.5;
    require(quadric_supports_separated_on_axis(a,b,{1,0,0}) == std::optional<bool>(true),
            "Unequal-radius support separation was lost");
    a.kind = SurfaceKind::Cylinder;
    require(quadric_supports_separated_on_axis(a,b,{1,0,0}) == std::optional<bool>(true),
            "Sphere/cylinder radial separation was lost");
    require(quadric_supports_separated_on_axis(a,b,{1,0,0x1p-100}) == std::optional<bool>(false),
            "Tiny unbounded axial projection was ignored");
    b.kind = SurfaceKind::Cylinder;
    require(quadric_supports_separated_on_axis(a,b,{1,0,0}) == std::optional<bool>(true),
            "Cylinder/cylinder radial separation was lost");
    require(!quadric_supports_separated_on_axis(a,b,{}),"Zero separation axis accepted");
    b.w = b.u;
    require(!quadric_supports_separated_on_axis(a,b,{1,0,0}),"Singular second support accepted");
  }
  {
    Surface plane; plane.u = {1,0,0}; plane.v = {0,1,0};
    Surface s; s.kind = SurfaceKind::Sphere; s.origin = {0,0,14};
    s.u = {1,0,3}; s.v = {0,1,4}; s.w = {0,0,12};
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(1),
            "Three-axis affine sphere clearance was lost");
    s.origin.z = 13;
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(0),
            "3/4/12/13 sphere tangency received strict clearance");
    s.origin.z = std::nextafter(13.,14.);
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(1),
            "Adjacent-double affine sphere clearance was lost");
    s.origin.z = std::nextafter(13.,0.);
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(0),
            "Adjacent-double sphere crossing was hidden");
    s.origin.z = -14;
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(-1),
            "Negative affine sphere side was lost");
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    s.origin = shear(s.origin); s.u = shear(s.u); s.v = shear(s.v); s.w = shear(s.w);
    plane.origin = shear(plane.origin); plane.u = shear(plane.u); plane.v = shear(plane.v);
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(-1),
            "Shear changed three-axis sphere clearance");
    s.kind = SurfaceKind::Cylinder;
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(0),
            "Unbounded cylinder inherited bounded sphere axial clearance");
  }
  {
    Surface plane; plane.u = {1,0,0}; plane.v = {0,1,0};
    Surface s; s.kind = SurfaceKind::Cylinder; s.origin = {0,0,6};
    s.u = {1,0,3}; s.v = {0,1,4}; s.w = {1,1,0};
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(1),
            "Parallel-axis cylinder lost correlated strict separation");
    s.origin.z = 5;
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(0),
            "Tangent cylinder received strict support separation");
    s.origin.z = std::nextafter(5.,6.);
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(1),
            "Adjacent-double cylinder separation was lost");
    s.origin.z = std::nextafter(5.,0.);
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(0),
            "Adjacent-double cylinder crossing was hidden");
    s.origin.z = -6;
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(-1),
            "Negative cylinder side was lost");
    s.w.z = 0x1p-100;
    require(quadric_plane_support_strict_side(s,plane) == std::optional<int>(0),
            "Tiny nonzero axial slope was rounded to a parallel plane");
    s.w = s.u;
    require(!quadric_plane_support_strict_side(s,plane),"Singular cylinder side frame accepted");
    s.w = {1,1,0}; plane.v = plane.u;
    require(!quadric_plane_support_strict_side(s,plane),"Degenerate plane in cylinder proof accepted");
  }
  {
    Surface plane; plane.u = {1,0,0}; plane.v = {0,1,0};
    Curve c{0,CurveKind::Conic,{0,0,5},{1,0,3},{0,1,4}};
    require(conic_plane_support_side(c,plane) == std::optional<int>(1),
            "Correlated conic tangent was rejected by independent amplitude bounds");
    c.origin.z = std::nextafter(5.,0.);
    require(conic_plane_support_side(c,plane) == std::optional<int>(0),
            "Adjacent-double conic crossing was accepted as tangency");
    c.origin.z = std::nextafter(5.,6.);
    require(conic_plane_support_side(c,plane) == std::optional<int>(1),
            "Adjacent-double conic separation lost its side");
    c.origin.z = -5;
    require(conic_plane_support_side(c,plane) == std::optional<int>(-1),
            "Negative-side correlated tangency was rejected");
    c.origin.z = 0;
    require(conic_plane_support_side(c,plane) == std::optional<int>(0),
            "Center-crossing conic received a side");
    c.u.z = 0; c.v.z = 0;
    require(conic_plane_support_side(c,plane) == std::optional<int>(0),
            "Coplanar conic was given a strict boundary sign");
    c.origin.z = 1; c.u.z = 1; c.v.z = 0x1p-54;
    require(conic_plane_support_side(c,plane) == std::optional<int>(0),
            "Tiny secondary amplitude was rounded away to create contact");
    c.origin.z = 1.5; c.u.z = 1; c.v.z = 1;
    require(conic_plane_support_side(c,plane) == std::optional<int>(1),
            "Irrational-amplitude conic separation was lost");
    std::swap(plane.u,plane.v);
    require(conic_plane_support_side(c,plane) == std::optional<int>(-1),
            "Plane reversal did not reverse conic side");
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    c.origin = shear(c.origin); c.u = shear(c.u); c.v = shear(c.v);
    plane.origin = shear(plane.origin); plane.u = shear(plane.u); plane.v = shear(plane.v);
    require(conic_plane_support_side(c,plane) == std::optional<int>(-1),
            "Common affine shear changed conic plane side");
    auto invalid = c; invalid.v = invalid.u;
    require(!conic_plane_support_side(invalid,plane),"Degenerate conic accepted");
    invalid = c; invalid.origin.x = std::numeric_limits<double>::infinity();
    require(!conic_plane_support_side(invalid,plane),"Nonfinite conic accepted");
    plane.v = plane.u;
    require(!conic_plane_support_side(c,plane),"Degenerate plane accepted");
  }
  {
    const auto s = sphere(); Surface plane; plane.u = {1,0,0}; plane.v = {0,1,0};
    require(sphere_plane_extrema_outside_box({{.5,-.2,-.2},{1,.2,.2}},s,plane) == std::optional<bool>(true),
            "Spherical plane extrema were not excluded from a side patch");
    require(sphere_plane_extrema_outside_box({{-1,-1,-1},{1,1,1}},s,plane) == std::optional<bool>(false),
            "A box containing both spherical extrema was accepted");
    require(sphere_plane_extrema_outside_box({{0,0,1},{0,0,1}},s,plane) == std::optional<bool>(false),
            "Exact stationary point contact was excluded");
    const double adjacent = std::nextafter(1.,2.);
    require(sphere_plane_extrema_outside_box({{0,0,adjacent},{0,0,adjacent}},s,plane) == std::optional<bool>(true),
            "Adjacent-double stationary point separation was rounded to contact");
    Surface diagonal; diagonal.u = {1,-1,0}; diagonal.v = {0,0,1};
    require(sphere_plane_extrema_outside_box({{.7,.7,-.01},{.71,.71,.01}},s,diagonal) == std::optional<bool>(false),
            "Irrational diagonal stationary point was missed");
    require(sphere_plane_extrema_outside_box({{.8,.8,-.01},{1,1,.01}},s,diagonal) == std::optional<bool>(true),
            "Exact algebraic diagonal stationary point ordering failed");
    require(sphere_plane_extrema_outside_box({{-.71,-.71,-.01},{-.7,-.7,.01}},s,diagonal) == std::optional<bool>(false),
            "Negative irrational stationary point was missed");
    auto singular = s; singular.w = {};
    require(!sphere_plane_extrema_outside_box({{0,0,0},{1,1,1}},singular,plane),"Singular extrema frame accepted");
    plane.v = plane.u;
    require(!sphere_plane_extrema_outside_box({{0,0,0},{1,1,1}},s,plane),"Degenerate extrema plane accepted");
  }
  {
    const auto s = sphere(); Surface plane; plane.u = {1,0,0}; plane.v = {0,1,0};
    const SurfaceBounds north{{-.1,-.1,.5},{.1,.1,1.1}};
    require(sphere_plane_extrema_outside_box(north,s,plane) == std::optional<bool>(false),
            "North box unexpectedly excluded its stationary point");
    require(sphere_plane_extrema_on_side_or_outside_box(north,s,plane,1) == std::optional<bool>(true),
            "Safe positive extremum inside the material box blocked proof");
    require(sphere_plane_extrema_on_side_or_outside_box(north,s,plane,-1) == std::optional<bool>(false),
            "Wrong-side positive extremum inside box was accepted");
    const SurfaceBounds south{{-.1,-.1,-1.1},{.1,.1,-.5}};
    require(sphere_plane_extrema_on_side_or_outside_box(south,s,plane,-1) == std::optional<bool>(true),
            "Safe negative extremum inside box blocked proof");
    const SurfaceBounds whole{{-2,-2,-2},{2,2,2}};
    require(sphere_plane_extrema_on_side_or_outside_box(whole,s,plane,1) == std::optional<bool>(false),
            "Hidden wrong-side bulge was accepted");
    plane.origin.z = 1;
    require(sphere_plane_extrema_on_side_or_outside_box(whole,s,plane,-1) == std::optional<bool>(false),
            "Zero stationary contact was treated as strict separation");
    require(sphere_plane_extrema_on_side_or_outside_box(south,s,plane,-1) == std::optional<bool>(true),
            "Excluded zero stationary contact blocked a safe piece");
    plane.origin.z = std::nextafter(1.,2.);
    require(sphere_plane_extrema_on_side_or_outside_box(whole,s,plane,-1) == std::optional<bool>(true),
            "Adjacent-double plane outside sphere lost strict extremum sign");
    plane.origin.z = std::nextafter(1.,0.);
    require(sphere_plane_extrema_on_side_or_outside_box(whole,s,plane,-1) == std::optional<bool>(false),
            "Adjacent-double crossing was rounded to safety");
    plane.u = {1,-1,0}; plane.v = {0,0,1}; plane.origin = {1,1,0};
    require(sphere_plane_extrema_on_side_or_outside_box(whole,s,plane,1) == std::optional<bool>(true),
            "Irrational stationary values on positive side were mishandled");
    std::swap(plane.u,plane.v);
    require(sphere_plane_extrema_on_side_or_outside_box(whole,s,plane,-1) == std::optional<bool>(true),
            "Reversed plane orientation changed safe classification");
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    auto transformed = s;
    transformed.u = shear(s.u); transformed.v = shear(s.v); transformed.w = shear(s.w);
    plane.origin = shear(plane.origin); plane.u = shear(plane.u); plane.v = shear(plane.v);
    require(sphere_plane_extrema_on_side_or_outside_box(whole,transformed,plane,-1) == std::optional<bool>(true),
            "Common affine shear changed exact stationary signs");
    require(!sphere_plane_extrema_on_side_or_outside_box(whole,s,plane,0),
            "Invalid stationary proof side was accepted");
  }
  {
    for (auto kind : {SurfaceKind::Sphere,SurfaceKind::Cylinder}) {
      auto support = sphere(); support.kind = kind;
      Curve circle{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
      Edge trim{0,0,{},0,2*std::numbers::pi};
      require(curve_in_closed_quadric(circle,trim,support) == std::optional<bool>(true),
              "Exact conic support contact failed convex containment");
      auto oval = circle; oval.u = {.5,0,0};
      require(curve_in_closed_quadric(oval,trim,support) == std::optional<bool>(true),
              "Inscribed elliptic support failed convex containment");
      auto crossing = circle; crossing.u.x = std::nextafter(1.,2.);
      require(curve_in_closed_quadric(crossing,trim,support) == std::optional<bool>(false),
              "Adjacent-double conic overshoot was accepted as contact");
      Curve segment{0,CurveKind::Line,{1,0,0},{-1,1,0}};
      Edge interval{0,0,{},0,1};
      require(curve_in_closed_quadric(segment,interval,support) == std::optional<bool>(true),
              "Exact contact chord failed endpoint convexity");
      std::swap(interval.start,interval.end);
      require(curve_in_closed_quadric(segment,interval,support) == std::optional<bool>(true),
              "Reversed contact chord lost containment");
      // Rounded evaluation produces x=1; the ORIGINAL line at t=1 is outside.
      segment.origin = {1,0,0}; segment.u = {0x1p-54,0,0};
      require(evaluate(segment,1).x == 1 &&
              curve_in_closed_quadric(segment,interval,support) == std::optional<bool>(false),
              "Rounded endpoint evaluation invented quadric contact");
      const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
      circle.origin = shear(circle.origin); circle.u = shear(circle.u); circle.v = shear(circle.v);
      support.u = shear(support.u); support.v = shear(support.v); support.w = shear(support.w);
      require(curve_in_closed_quadric(circle,trim,support) == std::optional<bool>(true),
              "Affine conic containment changed under common shear");
      support.w = {};
      require(!curve_in_closed_quadric(circle,trim,support),"Singular closed quadric accepted");
    }
    auto s = sphere();
    Curve axial{0,CurveKind::Line,{0,0,-2},{0,0,4}}; Edge trim{0,0,{},0,1};
    require(curve_in_closed_quadric(axial,trim,s) == std::optional<bool>(false),
            "Sphere proof ignored axial extent");
    s.kind = SurfaceKind::Cylinder;
    require(curve_in_closed_quadric(axial,trim,s) == std::optional<bool>(true),
            "Cylinder proof incorrectly bounded its axis");
    const Curve wide{0, CurveKind::Conic, {.0625, 0, 0}, {.8125, 0, 0}, {0, .8125, 0}};
    require(curve_in_open_quadric(wide, trim, s, .015625),
            "A padded native rim strictly inside a cylinder should clear the support");
    require(!curve_in_open_quadric(wide, trim, s, .125),
            "A padding band reaching a cylinder must not certify strict clearance");
    auto tangent = wide;
    tangent.origin.x = .1875;
    require(!curve_in_open_quadric(tangent, trim, s, 0),
            "A tangent native rim must not certify strict clearance");
  }
  {
    for (auto kind : {SurfaceKind::Sphere,SurfaceKind::Cylinder}) {
      auto s = sphere(); s.kind = kind;
      require(box_outside_quadric({{.8,.8,-.1},{1,1,.1}},s) == std::optional<bool>(true),
              "Whole-box tangent lower bound missed diagonal separation");
      require(box_outside_quadric({{-2,-2,-.1},{2,2,.1}},s) == std::optional<bool>(false),
              "Outside corners falsely excluded a box crossing a quadric");
      require(box_outside_quadric({{1,0,0},{1,0,0}},s) == std::optional<bool>(false),
              "Exact quadric contact was called strict outside separation");
      const double near = std::nextafter(1.,2.);
      require(box_outside_quadric({{near,0,0},{near,0,0}},s) == std::optional<bool>(true),
              "Adjacent-double strict separation was rounded to contact");
      require(box_outside_quadric({{.75,.75,0},{2,2,0}},s) == std::optional<bool>(false),
              "Loose tangent lower bound invented an outside proof");
      require(!box_outside_quadric({{2,0,0},{1,1,1}},s),"Reversed quadric box was accepted");
      s.w = {}; require(!box_outside_quadric({{2,0,0},{3,1,1}},s),"Singular quadric box frame was accepted");
    }
  }

  {
    std::string error;
    for (double radius : {std::nextafter(1.,0.),1.,std::nextafter(1.,2.)}) {
      const auto sign = point_quadric_sign({radius,0,0},sphere(),&error);
      require(sign && *sign == (radius < 1 ? -1 : radius > 1 ? 1 : 0),
              "Exact point/quadric sign snapped adjacent-double contacts");
    }
    require(point_quadric_sign({.6,.8,0},sphere()) == std::optional<int>(1),
            "Rounded radius invented an exact point on the sphere");
    for (double scale : {1e-200,1.,1e200}) {
      Surface affine = sphere(); affine.u = Vec3{-2,.5,0}*scale;
      affine.v = Vec3{1,3,.25}*scale; affine.w = Vec3{.125,0,.75}*scale;
      for (SurfaceKind kind : {SurfaceKind::Sphere,SurfaceKind::Cylinder}) {
        affine.kind = kind;
        require(point_quadric_sign({},affine) == std::optional<int>(-1) &&
                point_quadric_sign(affine.u,affine) == std::optional<int>(0) &&
                point_quadric_sign(affine.u*2,affine) == std::optional<int>(1),
                "Affine exact point classification changed under scale or shear");
      }
    }
    Surface degenerate = sphere(); degenerate.w = degenerate.u;
    require(!point_quadric_sign({},degenerate),"Singular exact point frame was accepted");
    const Surface unit_sphere = sphere();
    Surface unit_cylinder = unit_sphere; unit_cylinder.kind = SurfaceKind::Cylinder;
    Curve crossing{0,CurveKind::Line,{-2,0,0},{1,0,0}};
    const auto hits = intersect_line_quadric(crossing,{0,0,{},0,4},unit_sphere,&error);
    require(hits && hits->state == EdgePlaneState::Points &&
            hits->parameters == std::vector<double>{1,3} && !hits->tangent,
            "Sphere crossing lost exact native edge parameters: "+error);
    const auto reversed = intersect_line_quadric(crossing,{0,0,{},4,0},unit_sphere,&error);
    require(reversed && reversed->parameters == std::vector<double>{3,1},
            "Quadric roots lost descending edge traversal");
    const auto endpoint = intersect_line_quadric(crossing,{0,0,{},1,2},unit_sphere,&error);
    require(endpoint && endpoint->parameters == std::vector<double>{1},
            "Quadric intersection lost an exact trim endpoint");
    const auto outside = intersect_line_quadric(crossing,{0,0,{},1.25,2.75},unit_sphere,&error);
    require(outside && outside->state == EdgePlaneState::Separated && outside->parameters.empty(),
            "Exterior quadric roots were rounded into a finite edge");
    for (const Surface &support : {unit_sphere,unit_cylinder}) {
      for (double y : {std::nextafter(1.,0.),1.,std::nextafter(1.,2.)}) {
        crossing.origin = {-2,y,0};
        const auto near = intersect_line_quadric(crossing,{0,0,{},0,4},support,&error);
        require(bool(near),error);
        require(near->state == (y > 1 ? EdgePlaneState::Separated : EdgePlaneState::Points) &&
                near->parameters.size() == (y > 1 ? 0 : y == 1 ? 1 : 2) &&
                near->tangent == (y == 1),
                "Adjacent-double quadric contacts were snapped together or dropped: "+error);
      }
    }
    const Curve axis{0,CurveKind::Line,{1,0,0},{0,0,2}};
    const auto generator = intersect_line_quadric(axis,{0,0,{},-3,5},unit_cylinder,&error);
    require(generator && generator->state == EdgePlaneState::Coincident,
            "Cylinder generator did not retain exact coincidence");
    Curve interior_axis = axis; interior_axis.origin.x = .5;
    const auto no_wall = intersect_line_quadric(interior_axis,{0,0,{},-3,5},unit_cylinder,&error);
    require(no_wall && no_wall->state == EdgePlaneState::Separated,
            "Line inside cylinder volume was mistaken for a wall intersection");
    for (double scale : {1e-200,1.,1e200}) {
      Surface affine = unit_sphere;
      affine.origin = {17,-4,9};
      affine.u = Vec3{-2,.5,0}*scale;
      affine.v = Vec3{1,3,.25}*scale;
      affine.w = Vec3{.125,0,.75}*scale;
      for (SurfaceKind kind : {SurfaceKind::Sphere,SurfaceKind::Cylinder}) {
        affine.kind = kind;
        Curve line{0,CurveKind::Line,affine.origin,affine.u};
        const auto affine_hits = intersect_line_quadric(line,{0,0,{},-2,2},affine,&error);
        require(affine_hits && affine_hits->parameters == std::vector<double>{-1,1},
                "Affine/sheared/scaled quadric changed native intersection parameters: "+error);
      }
    }
    // An irrational root near a trim boundary must retain correct interval ownership.
    const Curve diagonal{0,CurveKind::Line,{0,0,0},{1,1,0}};
    const double root = std::sqrt(.5);
    const auto below = intersect_line_quadric(diagonal,{0,0,{},0,std::nextafter(root,0.)},unit_sphere,&error);
    const auto above = intersect_line_quadric(diagonal,{0,0,{},0,std::nextafter(root,1.)},unit_sphere,&error);
    require(below && below->state == EdgePlaneState::Separated && above &&
            above->state == EdgePlaneState::Points && above->parameters.size() == 1,
            "Irrational quadric root crossed an adjacent-double trim bound: "+error);
    const auto rounded_endpoint = intersect_line_quadric(diagonal,{0,0,{},0,root},unit_sphere,&error);
    require(rounded_endpoint && rounded_endpoint->state == EdgePlaneState::Uncertain &&
            rounded_endpoint->parameters.empty(),
            "Rounded irrational interior root impersonated a native endpoint incidence");
    Curve tiny = diagonal; tiny.u = {1e-300,0,0};
    const auto tiny_hits = intersect_line_quadric(tiny,{0,0,{},-1e301,1e301},unit_sphere,&error);
    require(tiny_hits && tiny_hits->state == EdgePlaneState::Points && tiny_hits->parameters.size() == 2,
            "Small native line direction lost finite quadric roots: "+error);
    const Curve rational_tangent{0,CurveKind::Line,{1,1,0},{0,3,0}};
    const auto tangent_fraction = intersect_line_quadric(rational_tangent,{0,0,{},-1,0},unit_sphere,&error);
    require(tangent_fraction && tangent_fraction->state == EdgePlaneState::Points &&
            tangent_fraction->tangent && tangent_fraction->parameters == std::vector<double>{-1./3.},
            "Nonrepresentable tangent parameter lost exact contact classification: "+error);
    Model tangent_model;
    const Curve diagonal_border{0, CurveKind::Line, {-1, 1, 1}, {3, 0, 0}};
    Selection selected;
    require(append_curve(tangent_model, diagonal_border, 0, 1, 0, 0, false, &selected, &error),
            error);
    Surface slanted_cylinder = unit_cylinder;
    slanted_cylinder.id = tangent_model.next_id++;
    slanted_cylinder.w = {1, 0, 3};
    tangent_model.surfaces.push_back(slanted_cylinder);
    const auto &trim = tangent_model.edges.front();
    const Surface meridian{0, SurfaceKind::Plane, {}, {1, 0, 3}, {0, 1, 0}};
    const auto contact = detail::line_quadric_tangency(
        diagonal_border, trim, slanted_cylinder, &meridian);
    require(contact && contact->parameter == 4. / 9. && contact->position == Vec3{1. / 3., 1, 1} &&
                evaluate(diagonal_border, contact->parameter) != contact->position,
            "Native tangent position was rounded through the trim parameter");
    Surface shifted = meridian;
    shifted.origin.x = 0x1p-58;
    require(!detail::line_quadric_tangency(diagonal_border, trim, slanted_cylinder, &shifted),
            "Nearby meridian was mistaken for the original exact tangent root");
    EdgeIntersectionParameter hit{trim.id, contact->parameter};
    hit.tangent_quadric = slanted_cylinder.id;
    std::array events{IntersectionEvent{1, contact->position, {hit}},
                      IntersectionEvent{2, contact->position, {hit}}};
    const auto graph = reconcile_intersection_events(tangent_model, events, 1e-9, &error);
    require(graph && graph->vertices.size() == 2 &&
                graph->vertices[0].vertex == graph->vertices[1].vertex &&
                graph->partitions.size() == 1,
            "Two discoveries did not share their certified tangent vertex: " + error);
    events[1].position.x = std::nextafter(events[1].position.x, 1.);
    require(!reconcile_intersection_events(tangent_model, events, 1e-9, &error),
            "A nearby rounded point was accepted as the certified tangent");
    const Curve rounded_contact{0,CurveKind::Line,{.6,.8,0},{0,0,1}};
    const auto near_miss = intersect_line_quadric(rounded_contact,{0,0,{},-1,1},unit_sphere,&error);
    require(near_miss && near_miss->state == EdgePlaneState::Separated && !near_miss->tangent,
            "Rounded squared norm invented exact line/sphere tangency");
    Surface far = unit_sphere; far.origin = {1e20,0,0};
    const Curve distant_line{0,CurveKind::Line,{}, {1,0,0}};
    const auto collapsed = intersect_line_quadric(distant_line,{0,0,{},0,2e20},far,&error);
    require(collapsed && collapsed->state == EdgePlaneState::Uncertain &&
            collapsed->parameters.empty() && !collapsed->tangent,
            "Distinct quadric roots without distinct double parameters published partial cuts");
    Surface singular = unit_sphere; singular.w = singular.u;
    require(!intersect_line_quadric(diagonal,{0,0,{},0,1},singular,&error),
            "Singular quadric frame was accepted");
    require(!intersect_line_quadric(diagonal,{0,0,{},1,1},unit_sphere,&error),
            "Degenerate quadric trim was accepted");
  }
  {
    Model borders;
    Surface plane; plane.id = borders.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0};
    borders.surfaces.push_back(plane);
    std::map<std::array<double,3>,Id> vertex_ids;
    std::map<std::array<Id,2>,Id> edge_ids;
    auto loop = [&](std::vector<Vec3> points, bool reversed = false) {
      if (reversed) std::reverse(points.begin(),points.end());
      std::vector<Id> ids;
      for (Vec3 point : points) {
        const std::array<double,3> key{point.x,point.y,point.z};
        if (!vertex_ids.contains(key)) {
          const Id id = borders.next_id++; vertex_ids[key] = id; borders.vertices.push_back({id,point});
        }
        ids.push_back(vertex_ids.at(key));
      }
      std::vector<Coedge> uses;
      for (size_t i = 0; i < ids.size(); ++i) {
        const size_t next = (i+1)%ids.size();
        const std::array<Id,2> key{std::min(ids[i],ids[next]),std::max(ids[i],ids[next])};
        if (!edge_ids.contains(key)) {
          const Id curve_id = borders.next_id++, edge_id = borders.next_id++;
          Curve line = *blender::solid::line(points[i],points[next]); line.id = curve_id;
          borders.curves.push_back(line);
          borders.edges.push_back({edge_id,curve_id,{ids[i],ids[next]},0,1}); edge_ids[key] = edge_id;
        }
        const Id id = edge_ids.at(key);
        uses.push_back({id,edge(borders,id)->vertices[0] != ids[i]});
      }
      return uses;
    };
    auto add_face = [&](std::vector<Coedge> outer, std::vector<std::vector<Coedge>> holes = {}) {
      Face f; f.id = borders.next_id++; f.surface = plane.id;
      f.outer = std::move(outer); f.holes = std::move(holes); borders.faces.push_back(f); return f.id;
    };
    const Id upper = add_face(loop({{-2,0,0},{2,0,0},{2,2,0},{-2,2,0}}));
    const Id lower = add_face(loop({{-2,-2,0},{2,-2,0},{2,0,0},{-2,0,0}}));
    std::string error;
    const std::vector<Id> faces{upper,lower};
    const auto before = encode(borders,{});
    const auto found = intersect_face_boundaries_quadric(borders,faces,sphere());
    require(found.status == BoundaryPlaneStatus::Resolved && found.edges.size() == 7 &&
            found.events.size() == 2 && found.coincident_edges.empty(),
            "Shared quadric border was not visited exactly once: "+found.message);
    require(found.events[0].position == Vec3{-1,0,0} && found.events[1].position == Vec3{1,0,0} &&
            !found.events[0].vertex && !found.events[1].vertex &&
            found.events[0].attachments[0].edge == found.events[1].attachments[0].edge,
            "Quadric discovery lost original boundary parameters or invented endpoint incidence");
    const auto graph = build_intersection_graph(borders,found.events,{},1e-9,&error);
    require(graph && graph->partitions.size() == 1 && graph->partitions[0].edges.size() == 3 &&
            graph->model.faces[0].outer.size() == 6 && graph->model.faces[1].outer.size() == 6,
            "Curved boundary events did not propagate to both shared native face borders: "+error);
    const auto order = intersect_face_boundaries_quadric(borders,std::vector<Id>{lower,upper},sphere());
    require(order.status == BoundaryPlaneStatus::Resolved && order.events.size() == 2 &&
            order.events[0].position == found.events[0].position &&
            order.events[0].attachments[0].edge == found.events[0].attachments[0].edge,
            "Quadric boundary discovery depends on face order");
    Surface endpoint_sphere = sphere(); endpoint_sphere.u = {2,0,0}; endpoint_sphere.v = {0,.5,0};
    const auto ends = intersect_face_boundaries_quadric(borders,faces,endpoint_sphere);
    require(ends.status == BoundaryPlaneStatus::Resolved && ends.events.size() == 6,
            "Quadric endpoint/tangent border occurrences were dropped: "+ends.message);
    for (const auto &event : ends.events) require(event.vertex != 0,"Exact endpoint lost native vertex");
    const auto reconciled = build_intersection_graph(borders,ends.events,{},1e-9,&error);
    require(reconciled && reconciled->partitions.empty(),error);
    std::set<Id> canonical;
    for (const auto &v : reconciled->vertices) canonical.insert(v.vertex);
    require(canonical.size() == 2,"Shared quadric endpoint identity was duplicated");
    Surface cylinder = sphere(); cylinder.kind = SurfaceKind::Cylinder;
    cylinder.u = {2,0,0}; cylinder.v = {0,0,2}; cylinder.w = {0,1,0};
    const auto generators = intersect_face_boundaries_quadric(borders,faces,cylinder);
    require(generators.status == BoundaryPlaneStatus::Resolved && generators.coincident_edges.size() == 4,
            "Whole coincident cylinder generators were lost: "+generators.message);
    auto unsupported = borders;
    for (auto &c : unsupported.curves) if (c.id == unsupported.edges.back().curve) c.kind = CurveKind::Cubic;
    const auto late = intersect_face_boundaries_quadric(unsupported,faces,sphere());
    require(late.status == BoundaryPlaneStatus::Unresolved && late.edges.empty() && late.events.empty() &&
            late.coincident_edges.empty(),"Late unsupported border published earlier quadric roots");
    BoundaryPlaneOptions capped; capped.max_events = 1;
    const auto limited = intersect_face_boundaries_quadric(borders,faces,sphere(),capped);
    require(limited.status == BoundaryPlaneStatus::Limit && limited.events.empty() && limited.edges.empty(),
            "Quadric event cap published a partial discovery result");
    const auto duplicate = intersect_face_boundaries_quadric(borders,std::vector<Id>{upper,upper},sphere());
    require(duplicate.status == BoundaryPlaneStatus::InvalidInput && duplicate.events.empty(),
            "Duplicate quadric boundary faces were accepted");
    require(encode(borders,{}) == before,"Quadric boundary discovery mutated source geometry");
    const Id holed = add_face(loop({{-3,-3,0},{3,-3,0},{3,3,0},{-3,3,0}}),
        {loop({{-2,-.5,0},{2,-.5,0},{2,.5,0},{-2,.5,0}},true)});
    const auto hole_events = intersect_face_boundaries_quadric(borders,std::vector<Id>{holed},sphere());
    require(hole_events.status == BoundaryPlaneStatus::Resolved && hole_events.events.size() == 4 &&
            hole_events.edges.size() == 8,"Quadric discovery omitted hole borders: "+hole_events.message);
    for (const auto &event : hole_events.events)
      require(std::abs(std::abs(event.position.y)-.5) < 1e-15 &&
              std::abs(std::abs(event.position.x)-std::sqrt(.75)) < 1e-15,
              "Hole border root disagrees with analytic circle intersection");
    const double period = 2*std::numbers::pi;
    auto arc_length = [](const PlanarSphereSection &section) {
      double sum = 0;
      for (const auto &segment : section.segments) sum += segment.end-segment.start;
      return sum;
    };
    const auto half = section_planar_face_sphere(borders,upper,sphere());
    require(half.status == BoundaryPlaneStatus::Resolved && half.events.size() == 2 &&
            half.segments.size() == 1 && half.segments[0].end > period &&
            std::abs(arc_length(half)-period/2) < 1e-12,
            "Sphere section failed to retain the upper semicircle: "+half.message);
    for (const auto &segment : half.segments) {
      require(segment.first_event && segment.last_event &&
              evaluate(*half.curve,(segment.start+segment.end)/2).y > 0,
              "Sphere section selected the wrong side of the shared straight border");
    }
    const auto hole_section = section_planar_face_sphere(borders,holed,sphere());
    require(hole_section.status == BoundaryPlaneStatus::Resolved && hole_section.events.size() == 4 &&
            hole_section.segments.size() == 2 && std::abs(arc_length(hole_section)-2*period/3) < 1e-12,
            "Sphere section did not remove the two arcs inside a rectangular hole: "+hole_section.message);
    const Id surrounding = add_face(loop({{-3,-3,0},{3,-3,0},{3,3,0},{-3,3,0}}));
    const Id distant = add_face(loop({{4,4,0},{6,4,0},{6,6,0},{4,6,0}}));
    const Id inside_sphere = add_face(loop({{-.25,-.25,0},{.25,-.25,0},{.25,.25,0},{-.25,.25,0}}));
    const Id enclosing_hole = add_face(loop({{-4,-4,0},{4,-4,0},{4,4,0},{-4,4,0}}),
        {loop({{-2,-2,0},{2,-2,0},{2,2,0},{-2,2,0}},true)});
    const Id tangent_border = add_face(loop({{-2,-1,0},{2,-1,0},{2,1,0},{-2,1,0}}));
    const auto section_source = encode(borders,{});
    const auto closed = section_planar_face_sphere(borders,surrounding,sphere());
    require(closed.status == BoundaryPlaneStatus::Resolved && closed.events.empty() &&
            closed.segments.size() == 1 && closed.segments[0].start == 0 &&
            closed.segments[0].end == period && !closed.segments[0].first_event &&
            !closed.segments[0].last_event,
            "A closed interior circle was lost without border crossings: "+closed.message);
    for (Id outside_face : {distant,inside_sphere,enclosing_hole}) {
      const auto empty = section_planar_face_sphere(borders,outside_face,sphere());
      require(empty.status == BoundaryPlaneStatus::Resolved && empty.events.empty() &&
              empty.segments.empty(),"A circle outside face material was retained: "+empty.message);
    }
    const auto affine_loop = section_planar_face_sphere(borders,surrounding,endpoint_sphere);
    require(affine_loop.status == BoundaryPlaneStatus::Resolved && affine_loop.segments.size() == 1 &&
            affine_loop.events.empty(),"Interior affine ellipse was lost: "+affine_loop.message);
    Surface separated_sphere = sphere(); separated_sphere.origin.z = 3;
    const auto separated_section = section_planar_face_sphere(borders,surrounding,separated_sphere);
    require(separated_section.status == BoundaryPlaneStatus::Resolved && !separated_section.curve &&
            separated_section.segments.empty(),"Separated plane/sphere was not resolved");
    separated_sphere.origin.z = 1;
    const auto point_contact = section_planar_face_sphere(borders,surrounding,separated_sphere);
    require(point_contact.status == BoundaryPlaneStatus::Unresolved && !point_contact.curve &&
            point_contact.events.empty(),"Isolated tangent contact published conic topology");
    const auto border_contact = section_planar_face_sphere(borders,tangent_border,sphere());
    require(border_contact.status == BoundaryPlaneStatus::Unresolved && border_contact.events.empty() &&
            border_contact.segments.empty(),"Tangent border published partial sphere arcs");
    const auto capped_section = section_planar_face_sphere(borders,holed,sphere(),{},1);
    require(capped_section.status == BoundaryPlaneStatus::Limit && !capped_section.curve &&
            capped_section.events.empty() && capped_section.segments.empty(),
            "Sphere section interval cap published partial arcs");
    const auto invalid_section = section_planar_face_sphere(borders,surrounding,sphere(),{},0);
    require(invalid_section.status == BoundaryPlaneStatus::InvalidInput,
            "Sphere section accepted an empty interval budget");
    require(encode(borders,{}) == section_source,"Sphere section modified its source");
    // Apply a reflection, shear, nonuniform scaling and tilt to both operands.
    // The same local semicircle must survive without mesh conversion.
    auto transformed = borders;
    auto affine_point = [](Vec3 p) { return Vec3{-2*p.x+p.y,.5*p.y,p.z+.25*p.x}; };
    for (auto &vertex : transformed.vertices) vertex.position = affine_point(vertex.position);
    for (auto &curve : transformed.curves) {
      curve.origin = affine_point(curve.origin); curve.u = affine_point(curve.u);
    }
    for (auto &surface : transformed.surfaces) {
      surface.origin = affine_point(surface.origin);
      surface.u = affine_point(surface.u); surface.v = affine_point(surface.v);
      surface.w = affine_point(surface.w);
    }
    Surface transformed_sphere = sphere();
    transformed_sphere.u = affine_point(transformed_sphere.u);
    transformed_sphere.v = affine_point(transformed_sphere.v);
    transformed_sphere.w = affine_point(transformed_sphere.w);
    const auto tilted = section_planar_face_sphere(transformed,upper,transformed_sphere);
    require(tilted.status == BoundaryPlaneStatus::Resolved && tilted.events.size() == 2 &&
            tilted.segments.size() == 1 && std::abs(arc_length(tilted)-period/2) < 1e-12,
            "Affine tilted section changed its local semicircle: "+tilted.message);
    Surface patch_support = sphere(); patch_support.id = borders.next_id++;
    borders.surfaces.push_back(patch_support);
    auto spherical_rectangle = [&](double a, double b, double low, double high) {
      std::vector<Curve> spatial{
          {0,CurveKind::Conic,{0,0,std::sin(low)},{std::cos(low),0,0},{0,std::cos(low),0}},
          {0,CurveKind::Conic,{}, {std::cos(b),std::sin(b),0},{0,0,1}},
          {0,CurveKind::Conic,{0,0,std::sin(high)},{std::cos(high),0,0},{0,std::cos(high),0}},
          {0,CurveKind::Conic,{}, {std::cos(a),std::sin(a),0},{0,0,1}}};
      std::vector<std::pair<double,double>> trims{{a,b},{low,high},{b,a},{high,low}};
      std::vector<Curve> uv{
          {0,CurveKind::Line,{0,low,0},{1,0,0}},
          {0,CurveKind::Line,{b,0,0},{0,1,0}},
          {0,CurveKind::Line,{0,high,0},{1,0,0}},
          {0,CurveKind::Line,{a,0,0},{0,1,0}}};
      std::vector<Coedge> uses;
      Id first = 0, previous = 0;
      for (size_t i = 0; i < spatial.size(); ++i) {
        require(append_curve(borders,spatial[i],trims[i].first,trims[i].second,previous,
            i == 3 ? first : 0,false,nullptr,&error),error);
        const Edge &e = borders.edges.back();
        if (!first) first = e.vertices[0];
        previous = e.vertices[1];
        uses.push_back({e.id,false,std::make_shared<const Curve>(uv[i])});
      }
      return uses;
    };
    Face patch; patch.id = borders.next_id++; patch.surface = patch_support.id;
    patch.outer = spherical_rectangle(-.8,.8,-.4,.4);
    auto patch_hole = spherical_rectangle(-.2,.2,-.1,.1);
    std::reverse(patch_hole.begin(),patch_hole.end());
    for (auto &use : patch_hole) use.reversed = true;
    patch.holes = {patch_hole}; borders.faces.push_back(patch);
    const auto pair_source = encode(borders,{});
    const auto pair = section_planar_sphere_faces(borders,surrounding,patch.id);
    require(pair.status == BoundaryPlaneStatus::Resolved && pair.events.size() == 4 &&
            pair.segments.size() == 2 && std::abs(arc_length(pair)-1.2) < 1e-12,
            "Bounded sphere patch/hole did not clip the full planar circle: "+pair.message);
    for (const auto &segment : pair.segments) {
      const Vec3 midpoint = evaluate(*pair.curve,(segment.start+segment.end)/2);
      const double longitude = std::atan2(midpoint.y,midpoint.x);
      require(std::abs(longitude) > .2 && std::abs(longitude) < .8 &&
              segment.first_event && segment.last_event,
              "Bounded sphere section retained material outside the curved face");
    }
    std::vector<IntersectionCurve> pair_cuts;
    for (const auto &segment : pair.segments) {
      const auto maps = map_intersection_curve(*pair.curve,
          {0,0,{},segment.start,segment.end},{plane,patch_support},
          {SurfaceDomain{{-3,-3},{3,3}},SurfaceDomain{{-.9,-.5},{.9,.5}}});
      require(maps.status == ParameterCurveStatus::Verified && maps.curves[0] && maps.curves[1],
              "Discovered bounded curved cut could not acquire paired maps: "+maps.message);
      pair_cuts.push_back({Id(pair_cuts.size()+1),*pair.curve,segment.start,segment.end,
          segment.first_event,segment.last_event,
          {{surrounding,false,std::make_shared<const Curve>(*maps.curves[0])},
           {patch.id,true,std::make_shared<const Curve>(*maps.curves[1])}}});
    }
    const auto pair_graph = build_intersection_graph(borders,pair.events,pair_cuts,1e-9,&error);
    require(pair_graph && pair_graph->cuts.size() == 2 && pair_graph->partitions.size() == 4,
            "Bounded discovered curved cuts could not enter the shared graph: "+error);
    for (const auto &cut : pair_graph->cuts) {
      const Edge &e = *edge(pair_graph->model,cut.edge);
      require(curve(pair_graph->model,e.curve)->kind == CurveKind::Conic &&
              e.vertices[0] != e.vertices[1] && cut.uses.size() == 2 &&
              cut.uses[0].use.edge == cut.uses[1].use.edge &&
              !cut.uses[0].use.reversed && cut.uses[1].use.reversed,
              "Bounded curved cut lost its native conic or shared face incidences");
    }
    const auto pair_bytes = encode(pair_graph->model,{});
    const auto pair_reload = decode(pair_bytes.data(),pair_bytes.size(),&error);
    require(pair_reload && encode(pair_reload->model,{}) == pair_bytes,
            "Bounded curved wire graph failed persistence: "+error);
    PlanarSphereGraphOptions graph_options;
    graph_options.charts = {SurfaceDomain{{-3,-3},{3,3}},SurfaceDomain{{-.9,-.5},{.9,.5}}};
    const auto automatic_graph = build_planar_sphere_graph(borders,surrounding,patch.id,graph_options,&error);
    require(automatic_graph && automatic_graph->cuts.size() == 2 &&
            automatic_graph->partitions.size() == 4,
            "Atomic bounded curved graph failed: "+error);
    auto starved = graph_options; starved.max_map_segments = 3;
    require(!build_planar_sphere_graph(borders,surrounding,patch.id,starved,&error),
            "Later curved map failure published earlier cuts");
    const auto no_cuts = build_planar_sphere_graph(borders,distant,patch.id,graph_options,&error);
    require(no_cuts && no_cuts->cuts.empty() && no_cuts->vertices.empty() &&
            encode(no_cuts->model,{}) == pair_source,
            "Empty curved graph allocated discarded contacts or changed source: "+error);
    const std::vector<IntersectionFaceRegionRequest> slit_requests{
        {surrounding},{patch.id,graph_options.charts[1]}};
    require(!split_intersection_faces(*automatic_graph,slit_requests,&error),
            "Incomplete multi-face cuts were mistaken for closed face partitions");

    // A small closed section fits entirely inside both regular source charts.
    // This can split both faces without requiring any other operand faces.
    Surface upright; upright.id = borders.next_id++; upright.origin = {.9,0,0};
    upright.u = {0,1,0}; upright.v = {0,0,1}; borders.surfaces.push_back(upright);
    Face upright_face; upright_face.id = borders.next_id++; upright_face.surface = upright.id;
    upright_face.orientation = -1;
    upright_face.outer = loop({{.9,-1,-1},{.9,1,-1},{.9,1,1},{.9,-1,1}});
    borders.faces.push_back(upright_face);
    Face wide_patch; wide_patch.id = borders.next_id++; wide_patch.surface = patch_support.id;
    wide_patch.outer = spherical_rectangle(-.8,.8,-.6,.6); borders.faces.push_back(wide_patch);
    auto loop_options = graph_options;
    loop_options.discovery.tolerance.distance = 1e-9;
    loop_options.charts = {SurfaceDomain{{-1,-1},{1,1}},SurfaceDomain{{-.9,-.7},{.9,.7}}};
    const auto loop_source = encode(borders,{});
    std::cerr << "Checking closed paired graph\n";
    const auto closed_pair = build_planar_sphere_graph(borders,upright_face.id,wide_patch.id,loop_options,&error);
    require(closed_pair && closed_pair->cuts.size() == 1 && closed_pair->vertices.size() == 1 &&
            closed_pair->partitions.empty(),"Closed curved graph failed automatic seam construction: "+error);
    const Id closed_edge_id = closed_pair->cuts[0].edge;
    const Edge &closed_edge = *edge(closed_pair->model,closed_edge_id);
    require(closed_edge.vertices[0] == closed_edge.vertices[1] &&
            curve(closed_pair->model,closed_edge.curve)->kind == CurveKind::Conic,
            "Closed curved graph invented an open or polygonal seam");
    const std::vector<IntersectionFaceRegionRequest> loop_requests{
        {upright_face.id},{wide_patch.id,loop_options.charts[1]}};
    std::cerr << "Checking closed face regions\n";
    const auto loop_regions = split_intersection_faces(*closed_pair,loop_requests,&error);
    require(loop_regions && loop_regions->faces.size() == 4 &&
            loop_regions->offsets == std::vector<size_t>{0,2,4},
            "Discovered closed curved cut did not split both source faces: "+error);
    std::array<std::vector<bool>,2> directions;
    for (size_t operand = 0; operand < 2; ++operand) {
      size_t holes = 0;
      for (size_t i = loop_regions->offsets[operand]; i < loop_regions->offsets[operand+1]; ++i) {
        const Face &piece = *face(loop_regions->model,loop_regions->faces[i]);
        require(piece.orientation == (operand == 0 ? -1 : 1),"Curved split lost source face orientation");
        holes += piece.holes.size();
        auto track = [&](const auto &uses) {
          for (const Coedge &use : uses) if (use.edge == closed_edge_id) {
            require(bool(use.parameter_curve),"Curved region lost its paired parameter curve");
            directions[operand].push_back(use.reversed);
          }
        };
        track(piece.outer); for (const auto &hole : piece.holes) track(hole);
      }
      require(holes == 1 && directions[operand].size() == 2 &&
              directions[operand][0] != directions[operand][1],
              "Closed curved split lost shared opposite border uses or surrounding hole");
    }
    const auto region_bytes = encode(loop_regions->model,{});
    const auto region_reload = decode(region_bytes.data(),region_bytes.size(),&error);
    require(region_reload && encode(region_reload->model,{}) == region_bytes &&
            encode(borders,{}) == loop_source,"Curved regions failed persistence or modified source: "+error);
    const auto atomic_closed = resolve_analytic_cut_faces(*closed_pair,loop_requests,{},&error);
    require(atomic_closed && atomic_closed->regions.faces.size() == 4 &&
            atomic_closed->cuts.size() == 1 && atomic_closed->source_faces ==
                std::vector<Id>{upright_face.id,wide_patch.id} &&
            face(atomic_closed->regions.model,atomic_closed->regions.faces[0])->orientation == -1,
            "Atomic Plane/Sphere face pipeline lost geometry or orientation: "+error);
    {
      const std::vector<AnalyticFacePair> requests{{{wide_patch.id,upright_face.id},
          {loop_options.charts[1],loop_options.charts[0]}}};
      const auto complete = split_analytic_face_pairs(borders,requests,{},&error);
      require(complete && encode(complete->partition.regions.model,{}) ==
                  encode(atomic_closed->regions.model,{}) && complete->partition.regions.faces.size() == 4,
              "Collected curved face reconstruction changed native output: "+error);
      AnalyticPairRegionOptions cap; cap.max_faces = 3;
      require(!split_analytic_face_pairs(borders,requests,cap,&error),"Aggregate analytic face cap was ignored");
      auto conflict = requests;
      conflict.push_back({{distant,wide_patch.id},loop_options.charts});
      conflict.back().charts[1].max[0] += .1;
      require(!split_analytic_face_pairs(borders,conflict,{},&error) &&
              error.find("Conflicting regular charts") != std::string::npos,
              "One curved source face accepted conflicting reconstruction charts");
      const std::vector<AnalyticFacePair> empty_requests{{{distant,wide_patch.id},loop_options.charts}};
      const auto empty = split_analytic_face_pairs(borders,empty_requests,{},&error);
      require(empty && empty->partition.source_faces.empty() && empty->partition.regions.faces.empty() &&
              empty->partition.regions.offsets == std::vector<size_t>{0} &&
              encode(empty->partition.regions.model,{}) == loop_source,
              "Empty analytic reconstruction changed the source: "+error);
      cap = {}; cap.regions.tolerance *= 2;
      require(!split_analytic_face_pairs(borders,empty_requests,cap,&error),
              "Empty discovery bypassed mismatched stage tolerances");
      cap = {}; cap.cuts.crossings.max_pairs = 0;
      require(!split_analytic_face_pairs(borders,empty_requests,cap,&error),
              "Empty discovery bypassed invalid crossing policy");
      const std::vector<AnalyticFacePair> slit{{{surrounding,patch.id},graph_options.charts}};
      require(!split_analytic_face_pairs(borders,slit,{},&error),
              "Incomplete face cuts were published through the collected pipeline");

      Model mixed_source = borders;
      const Id left = mixed_source.next_id++, right = mixed_source.next_id++;
      mixed_source.vertices.push_back({left,{8,0,0}});
      mixed_source.vertices.push_back({right,{12,0,0}});
      auto add_plane = [&](Vec3 v) {
        Surface s; s.id = mixed_source.next_id++; s.origin = {10,0,0};
        s.u = {1,0,0}; s.v = v; mixed_source.surfaces.push_back(s);
        Face f; f.id = mixed_source.next_id++; f.surface = s.id;
        const std::array<Vec3,6> points{s.origin-s.u*2-v*2,s.origin+s.u*2-v*2,
            s.origin+s.u*2,s.origin+s.u*2+v*2,s.origin-s.u*2+v*2,s.origin-s.u*2};
        Id first = 0,previous = 0;
        for (size_t i = 0; i < points.size(); ++i) {
          const size_t next = (i+1)%points.size();
          const Id end = next == 2 ? right : next == 5 ? left : next == 0 ? first : 0;
          Selection added;
          require(append_curve(mixed_source,*line(points[i],points[next]),0,1,previous,end,
                  false,&added,&error),error);
          const Edge e = *edge(mixed_source,added.edges.front());
          if (!i) first = e.vertices[0];
          previous = e.vertices[1];
          f.outer.push_back({e.id});
        }
        mixed_source.faces.push_back(f); return f.id;
      };
      const Id a = add_plane({0,1,0}), b = add_plane({0,0,1});
      const auto input = encode(mixed_source,{});
      auto combined = requests; combined.push_back({{b,a},{}});
      const auto all = split_analytic_face_pairs(mixed_source,combined,{},&error);
      require(all && all->partition.source_faces.size() == 4 && all->partition.regions.faces.size() == 8 &&
              all->partition.cuts.size() == 2,"Mixed flat/curved face reconstruction failed: "+error);
      for (size_t i = 0; i < 4; ++i)
        require(all->partition.regions.offsets[i+1]-all->partition.regions.offsets[i] == 2,
                "Collected reconstruction omitted an incident face piece");
      const auto bytes = encode(all->partition.regions.model,{});
      const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(reload && encode(reload->model,{}) == bytes,"Collected face reconstruction failed persistence");
      std::reverse(combined.begin(),combined.end());
      for (auto &pair : combined) { std::swap(pair.faces[0],pair.faces[1]); std::swap(pair.charts[0],pair.charts[1]); }
      const auto reversed = split_analytic_face_pairs(mixed_source,combined,{},&error);
      require(reversed && encode(reversed->partition.regions.model,{}) == bytes,
              "Collected face allocation changed with pair order: "+error);
      cap = {}; cap.max_faces = 7;
      require(!split_analytic_face_pairs(mixed_source,combined,cap,&error),
              "Mixed reconstruction published earlier faces after output cap failure");
      require(encode(mixed_source,{}) == input && encode(borders,{}) == loop_source,
              "Collected reconstruction changed its source");
    }
    const std::vector<AnalyticFaceRegion> plane_operand{{upright_face.id}};
    const std::vector<AnalyticFaceRegion> sphere_operand{{wide_patch.id,loop_options.charts[1]}};
    const auto automatic_operand = build_analytic_operand_graph(borders,plane_operand,sphere_operand,{},&error);
    require(automatic_operand && encode(automatic_operand->model,{}) == encode(closed_pair->model,{}),
            "Automatic operand pair discovery changed native curved collection: "+error);
    const std::vector<AnalyticFaceRegion> extra_planes{{upright_face.id},{distant}};
    const auto all_operand_pairs = build_analytic_operand_graph(borders,extra_planes,sphere_operand,{},&error);
    require(all_operand_pairs && encode(all_operand_pairs->model,{}) == encode(closed_pair->model,{}),
            "Automatic discovery omitted a pair or allocated discarded contacts: "+error);
    const auto swapped_operands = build_analytic_operand_graph(borders,sphere_operand,extra_planes,{},&error);
    require(swapped_operands && encode(swapped_operands->model,{}) == encode(all_operand_pairs->model,{}),
            "Operand order changed complete pair collection");
    PlanarQuadricBatchOptions operand_pair_cap; operand_pair_cap.max_pairs = 1;
    require(!build_analytic_operand_graph(borders,extra_planes,sphere_operand,operand_pair_cap,&error),
            "Operand cross-product bypassed the pair cap");
    const auto duplicate_operand = std::vector<AnalyticFaceRegion>{{upright_face.id},{upright_face.id}};
    require(!build_analytic_operand_graph(borders,duplicate_operand,sphere_operand,{},&error),
            "Repeated operand faces were collected twice");
    require(!build_analytic_operand_graph(borders,sphere_operand,sphere_operand,{},&error),
            "Shared operand ownership was accepted");
    const std::vector<AnalyticFaceRegion> other_curved{{patch.id,graph_options.charts[1]}};
    error.clear();
    require(!build_analytic_operand_graph(borders,sphere_operand,other_curved,{},&error) &&
                error.starts_with("Complete analytic pair collection: ") &&
                encode(borders, {}) == loop_source,
            "Coincident spherical patches were silently omitted or changed their source: " + error);
    const std::vector<AnalyticFaceRegion> missing_domain{{wide_patch.id}};
    require(!build_analytic_operand_graph(borders,plane_operand,missing_domain,{},&error),
            "Automatic discovery accepted a missing curved chart");
    AnalyticOperandRegionOptions open_options; open_options.require_closed_operands = false;
    const auto owned = prepare_analytic_operand_regions(*closed_pair,plane_operand,sphere_operand,open_options,&error);
    require(owned && owned->operands[0].size() == 2 && owned->operands[1].size() == 2,
            "Curved operand replacement coverage failed: "+error);
    for (const auto &piece : owned->operands[1])
      require(piece.source == wide_patch.id && piece.region.face != wide_patch.id && piece.region.domain &&
              piece.region.domain->min == loop_options.charts[1].min &&
              piece.region.domain->max == loop_options.charts[1].max,
              "Curved operand piece lost its original regular chart");
    require(!prepare_analytic_operand_regions(*closed_pair,plane_operand,sphere_operand,{},&error),
            "Open curved patches were accepted as closed Boolean operands");
    auto same_operand_cut = *closed_pair;
    same_operand_cut.cuts.front().uses[1].face = upright_face.id;
    require(!prepare_analytic_operand_regions(same_operand_cut,plane_operand,sphere_operand,open_options,&error),
            "Analytic ownership accepted a cut within one operand");
    auto missing_owned_chart = sphere_operand; missing_owned_chart.front().domain.reset();
    require(!prepare_analytic_operand_regions(*closed_pair,plane_operand,missing_owned_chart,open_options,&error),
            "Analytic ownership accepted missing curved chart");
    auto missing_chart_requests = loop_requests; missing_chart_requests[1].domain.reset();
    require(!resolve_analytic_cut_faces(*closed_pair,missing_chart_requests,{},&error),
            "Atomic curved pipeline accepted a missing regular chart");
    // Mix a closed native elliptic cut and a straight cut on the same Plane.
    // Start from one existing graph, append to that Model, and retain its native
    // cut IDs: independently allocated Model copies must never be merged.
    auto line_conic_graph = [&](double height) {
      Model input = closed_pair->model;
      Surface cutter; cutter.id = input.next_id++; cutter.origin = {.9,0,height};
      cutter.u = {1,0,0}; cutter.v = {0,1,0}; input.surfaces.push_back(cutter);
      Face f; f.id = input.next_id++; f.surface = cutter.id;
      const std::vector<Vec3> corners{{-2,-2,height},{2,-2,height},{2,2,height},{-2,2,height}};
      Id first = 0, previous = 0;
      for (size_t i = 0; i < corners.size(); ++i) {
        require(append_curve(input,*line(corners[i],corners[(i+1)%4]),0,1,previous,
            i+1 == corners.size() ? first : 0,false,nullptr,&error),error);
        const Edge &e = input.edges.back();
        if (!first) first = e.vertices[0];
        previous = e.vertices[1]; f.outer.push_back({e.id,false});
      }
      input.faces.push_back(f);
      auto straight = intersect_planar_faces(input,upright_face.id,f.id);
      require(straight.status == BoundaryPlaneStatus::Resolved && straight.cuts.size() == 1,
              "Planar Line/Conic straight cut fixture failed: "+straight.message);
      straight.cuts[0].id = 1000;
      auto graph = build_intersection_graph(input,straight.events,straight.cuts,1e-9,&error);
      require(bool(graph),"Planar Line/Conic combined graph failed: "+error);
      graph->cuts.insert(graph->cuts.end(),closed_pair->cuts.begin(),closed_pair->cuts.end());
      return *graph;
    };
    const auto mixed_flat = line_conic_graph(.1);
    const auto mixed_flat_source = encode(mixed_flat.model,{});
    const auto flat_crossings = discover_planar_line_conic_crossings(mixed_flat);
    require(flat_crossings.status == PlanarCutCrossings::Status::Resolved &&
            flat_crossings.events.size() == 2 && flat_crossings.compared_pairs == 1,
            "Planar Line/Conic crossing discovery failed: "+flat_crossings.message);
    for (const auto &event : flat_crossings.events)
      require(std::abs(event.position.x-.9) < 1e-12 &&
              std::abs(event.position.z-.1) < 1e-12 &&
              std::abs(std::abs(event.position.y)-std::sqrt(.18)) < 1e-12 &&
              event.attachments.size() == 2,
              "Planar Line/Conic event lost analytic position or native attachments");
    const auto flat_partition = partition_intersection_graph(mixed_flat,flat_crossings.events,1e-9,&error);
    require(flat_partition && flat_partition->graph.cuts.size() == 6,
            "Planar Line/Conic cuts failed native partition: "+error);
    std::vector<Coedge> flat_uses;
    for (const auto &cut : flat_partition->graph.cuts)
      for (const auto &arc : cut.uses) if (arc.face == upright_face.id) flat_uses.push_back(arc.use);
    const auto flat_regions = split_face_regions(flat_partition->graph.model,upright_face.id,
        flat_uses,std::nullopt,{},&error);
    require(flat_regions && flat_regions->faces.size() == 4,
            "Crossed closed ellipse/Line did not produce four planar regions: "+error);
    for (const auto &cut : flat_uses) {
      std::vector<bool> directions;
      for (Id id : flat_regions->faces) {
        const Face &f = *face(flat_regions->model,id);
        for (const auto &use : f.outer) if (use.edge == cut.edge) directions.push_back(use.reversed);
        for (const auto &hole : f.holes)
          for (const auto &use : hole) if (use.edge == cut.edge) directions.push_back(use.reversed);
      }
      require(directions.size() == 2 && directions[0] != directions[1],
              "Planar Line/Conic fragment lost opposite shared region uses");
    }
    const auto flat_bytes = encode(flat_regions->model,{});
    const auto flat_reload = decode(flat_bytes.data(),flat_bytes.size(),&error);
    require(flat_reload && encode(flat_reload->model,{}) == flat_bytes,
            "Planar Line/Conic region maps failed persistence: "+error);
    PlanarCutCrossingOptions flat_cap; flat_cap.max_events = 1;
    const auto flat_limited = discover_planar_line_conic_crossings(mixed_flat,flat_cap);
    require(flat_limited.status == PlanarCutCrossings::Status::Limit && flat_limited.events.empty(),
            "Planar Line/Conic event limit leaked its first root");
    const auto flat_empty = discover_planar_line_conic_crossings(line_conic_graph(.8));
    require(flat_empty.status == PlanarCutCrossings::Status::Resolved && flat_empty.events.empty(),
            "Disjoint planar Line/Conic supports invented crossings: "+flat_empty.message);
    const Curve &closed_curve = *curve(closed_pair->model,closed_edge.curve);
    const double tangent_height = std::hypot(closed_curve.u.z,closed_curve.v.z);
    const auto flat_tangent = discover_planar_line_conic_crossings(line_conic_graph(tangent_height));
    require(flat_tangent.status == PlanarCutCrossings::Status::Unresolved && flat_tangent.events.empty(),
            "Planar Line/Conic tangency was promoted to a transverse cut");
    auto reversed_flat = mixed_flat; std::reverse(reversed_flat.cuts.begin(),reversed_flat.cuts.end());
    const auto reversed_flat_crossings = discover_planar_line_conic_crossings(reversed_flat);
    require(reversed_flat_crossings.status == PlanarCutCrossings::Status::Resolved &&
            reversed_flat_crossings.events.size() == flat_crossings.events.size(),
            "Planar Line/Conic request order changed crossing discovery");
    for (size_t i = 0; i < flat_crossings.events.size(); ++i)
      require(reversed_flat_crossings.events[i].position == flat_crossings.events[i].position &&
              reversed_flat_crossings.events[i].attachments[0].parameter == flat_crossings.events[i].attachments[0].parameter &&
              reversed_flat_crossings.events[i].attachments[1].parameter == flat_crossings.events[i].attachments[1].parameter,
              "Planar Line/Conic native parameters depend on graph record order");
    auto affine_flat = mixed_flat;
    auto affine_direction = [](Vec3 p) { return Vec3{-2*p.x,2*p.y+.5*p.z,.5*p.z}; };
    for (auto &v : affine_flat.model.vertices) v.position = affine_direction(v.position);
    for (auto &c : affine_flat.model.curves) {
      c.origin = affine_direction(c.origin); c.u = affine_direction(c.u);
      c.v = affine_direction(c.v); c.w = affine_direction(c.w);
    }
    for (auto &s : affine_flat.model.surfaces) {
      s.origin = affine_direction(s.origin); s.u = affine_direction(s.u);
      s.v = affine_direction(s.v); s.w = affine_direction(s.w);
    }
    // These existing maps were fitted before transforming the geometry. The
    // transform's Frobenius norm is below three, so three times their original
    // world error remains a valid bound; the discovery tolerance is unchanged.
    for (auto &cut : affine_flat.cuts)
      for (auto &arc : cut.uses) arc.use.parameter_tolerance *= 3;
    const auto affine_flat_crossings = discover_planar_line_conic_crossings(affine_flat);
    require(affine_flat_crossings.status == PlanarCutCrossings::Status::Resolved &&
            affine_flat_crossings.events.size() == 2,
            "Sheared/reflected planar ellipse failed crossing discovery: "+affine_flat_crossings.message);
    for (size_t i = 0; i < flat_crossings.events.size(); ++i)
      require(length(affine_flat_crossings.events[i].position-
              affine_direction(flat_crossings.events[i].position)) < 1e-9,
              "Affine ellipse roots changed native branch ordering");
    auto trimmed_flat = mixed_flat;
    auto &trimmed_edge = *std::find_if(trimmed_flat.model.edges.begin(),trimmed_flat.model.edges.end(),
        [&](const Edge &e) { return e.id == closed_edge_id; });
    trimmed_edge.start = .2; trimmed_edge.end = .4;
    for (int i = 0; i < 2; ++i) {
      const Id id = trimmed_flat.model.next_id++;
      trimmed_flat.model.vertices.push_back({id,evaluate(closed_curve,i ? .4 : .2)});
      trimmed_edge.vertices[i] = id;
    }
    const auto trimmed_flat_crossings = discover_planar_line_conic_crossings(trimmed_flat);
    require(trimmed_flat_crossings.status == PlanarCutCrossings::Status::Resolved &&
            trimmed_flat_crossings.events.empty(),
            "Unbounded elliptic roots leaked into an excluded native Conic trim: "+trimmed_flat_crossings.message);
    require(encode(mixed_flat.model,{}) == mixed_flat_source,
            "Planar Line/Conic discovery or reconstruction mutated source");

    // Two neighbouring planar faces contribute separate arcs across one curved
    // face. Their shared border attachment must become ONE junction vertex.
    const std::array<SurfaceDomain,2> batch_charts{
        SurfaceDomain{{-3,-3},{3,3}},SurfaceDomain{{-.9,-.7},{.9,.7}}};
    std::vector<PlanarSphereFacePair> pairs{{upper,wide_patch.id,batch_charts},
                                          {lower,wide_patch.id,batch_charts}};
    const auto batch_source = encode(borders,{});
    const auto batch = build_planar_sphere_graph_batch(borders,pairs,{},&error);
    require(batch && batch->cuts.size() == 2 && batch->partitions.size() == 3,
            "Multi-face curved graph did not reconcile shared border cuts: "+error);
    const Edge &first_arc = *edge(batch->model,batch->cuts[0].edge);
    const Edge &last_arc = *edge(batch->model,batch->cuts[1].edge);
    std::set<Id> common;
    for (Id a : first_arc.vertices) for (Id b : last_arc.vertices) if (a == b) common.insert(a);
    require(common.size() == 1 && vertex(batch->model,*common.begin())->position == Vec3{1,0,0},
            "Curved pair endpoints did not join through their original shared edge parameter");
    std::vector<Coedge> curved_cuts;
    for (const auto &cut : batch->cuts)
      for (const auto &use : cut.uses) if (use.face == wide_patch.id) curved_cuts.push_back(use.use);
    const auto stitched_regions = split_face_regions(batch->model,wide_patch.id,curved_cuts,
                                                     batch_charts[1],{},&error);
    require(stitched_regions && stitched_regions->faces.size() == 2,
            "Curved arcs from different planar faces did not form a complete face cut: "+error);
    for (const auto &cut : batch->cuts) {
      std::vector<bool> uses;
      for (Id id : stitched_regions->faces) {
        const Face &f = *face(stitched_regions->model,id);
        require(f.holes.empty(),"A cross-face open chain created a false hole");
        for (const auto &use : f.outer) if (use.edge == cut.edge) uses.push_back(use.reversed);
      }
      require(uses.size() == 2 && uses[0] != uses[1],
              "Multi-face curved partition lost shared opposite cut uses");
    }
    std::reverse(pairs.begin(),pairs.end());
    const auto reordered = build_planar_sphere_graph_batch(borders,pairs,{},&error);
    require(reordered && encode(reordered->model,{}) == encode(batch->model,{}),
            "Curved batch allocation depends on pair request order: "+error);
    PlanarSphereBatchOptions batch_cap; batch_cap.max_cuts = 1;
    require(!build_planar_sphere_graph_batch(borders,pairs,batch_cap,&error),
            "Curved batch cut cap published a partial graph");
    batch_cap = {}; batch_cap.discovery.max_events = 7;
    require(!build_planar_sphere_graph_batch(borders,pairs,batch_cap,&error),
            "Curved pairs each received a fresh event budget");
    batch_cap = {}; batch_cap.max_map_segments = 3;
    require(!build_planar_sphere_graph_batch(borders,pairs,batch_cap,&error),
            "Curved pairs each received a fresh mapping budget");
    auto bad_pair = pairs;
    for (auto &pair : bad_pair) if (pair.plane_face == lower) pair.charts[1] = {{2,-.7},{3,.7}};
    require(!build_planar_sphere_graph_batch(borders,bad_pair,{},&error),
            "Invalid later pair chart published earlier curved edges");
    require(!build_planar_sphere_graph_batch(borders,std::vector{pairs[0],pairs[0]}, {},&error),
            "Duplicate curved pair requests were accepted");
    const auto empty_batch = build_planar_sphere_graph_batch(borders,
        std::vector<PlanarSphereFacePair>{{distant,wide_patch.id,batch_charts},
                                        {inside_sphere,wide_patch.id,batch_charts}}, {},&error);
    require(empty_batch && empty_batch->cuts.empty() && empty_batch->vertices.empty() &&
            encode(empty_batch->model,{}) == batch_source,
            "Empty curved batch allocated vertices or changed source: "+error);
    const auto stitched_bytes = encode(stitched_regions->model,{});
    const auto stitched_reload = decode(stitched_bytes.data(),stitched_bytes.size(),&error);
    require(stitched_reload && encode(stitched_reload->model,{}) == stitched_bytes &&
            encode(borders,{}) == batch_source,
            "Multi-face curved partition failed persistence or mutated source");
    const auto joined_crossings = discover_spherical_cut_crossings(*batch);
    require(joined_crossings.status == SphericalCutCrossings::Status::Resolved &&
            joined_crossings.events.empty(),
            "Already shared adjacent conic endpoints were rediscovered as crossings: "+joined_crossings.message);
    auto add_cross_plane = [&](Vec3 u, Vec3 v, Vec3 origin = Vec3{}) {
      Surface support; support.id = borders.next_id++; support.u = u; support.v = v; support.origin = origin;
      borders.surfaces.push_back(support);
      Face f; f.id = borders.next_id++; f.surface = support.id;
      f.outer = loop({origin+u*(-2)+v*(-2),origin+u*2+v*(-2),origin+u*2+v*2,origin+u*(-2)+v*2});
      borders.faces.push_back(f); return f.id;
    };
    const Id meridian_plane = add_cross_plane({1,0,0},{0,0,1});
    const std::vector<PlanarSphereFacePair> crossing_pairs{
        {surrounding,wide_patch.id,batch_charts},{meridian_plane,wide_patch.id,batch_charts}};
    const auto crossing_source = encode(borders,{});
    const auto crossing_graph = build_planar_sphere_graph_batch(borders,crossing_pairs,{},&error);
    require(crossing_graph && crossing_graph->cuts.size() == 2,
            "Transverse spherical cut fixture failed: "+error);
    const auto crossings = discover_spherical_cut_crossings(*crossing_graph);
    require(crossings.status == SphericalCutCrossings::Status::Resolved && crossings.events.size() == 1 &&
            crossings.events[0].attachments.size() == 2 &&
            length(crossings.events[0].position-Vec3{1,0,0}) < 1e-12,
            "Transverse conics did not produce one shared spherical junction: "+crossings.message);
    const auto partitioned_crossing = partition_intersection_graph(*crossing_graph,crossings.events,1e-9,&error);
    require(partitioned_crossing && partitioned_crossing->graph.cuts.size() == 4 &&
            partitioned_crossing->graph.partitions.size() == 2,
            "Spherical crossing did not split both native cut edges: "+error);
    std::vector<Coedge> crossing_uses;
    for (const auto &cut : partitioned_crossing->graph.cuts)
      for (const auto &use : cut.uses) if (use.face == wide_patch.id) crossing_uses.push_back(use.use);
    const auto crossing_regions = split_face_regions(partitioned_crossing->graph.model,wide_patch.id,
        crossing_uses,batch_charts[1],{},&error);
    require(crossing_regions && crossing_regions->faces.size() == 4,
            "Crossing conics did not reconstruct four spherical regions: "+error);
    std::set<Id> junction_vertices;
    for (const auto &v : partitioned_crossing->graph.vertices) junction_vertices.insert(v.vertex);
    require(junction_vertices.size() == 1,"Spherical crossing created separate coincident junctions");
    for (const auto &cut : partitioned_crossing->graph.cuts) {
      std::vector<bool> directions;
      for (Id id : crossing_regions->faces)
        for (const auto &use : face(crossing_regions->model,id)->outer)
          if (use.edge == cut.edge) directions.push_back(use.reversed);
      require(directions.size() == 2 && directions[0] != directions[1],
              "Spherical crossing lost opposite shared fragment uses");
    }
    auto reverse_crossing = *crossing_graph;
    std::reverse(reverse_crossing.cuts.begin(),reverse_crossing.cuts.end());
    const auto reordered_crossings = discover_spherical_cut_crossings(reverse_crossing);
    require(reordered_crossings.status == SphericalCutCrossings::Status::Resolved &&
            reordered_crossings.events.size() == 1 &&
            reordered_crossings.events[0].position == crossings.events[0].position,
            "Spherical crossing depends on graph record order");
    PlanarCutCrossingOptions crossing_limit; crossing_limit.max_junction_visits = 1;
    const auto exhausted_crossings = discover_spherical_cut_crossings(*crossing_graph,crossing_limit);
    require(exhausted_crossings.status == SphericalCutCrossings::Status::Limit &&
            exhausted_crossings.events.empty(),"Curved crossing visit limit published partial events");
    const auto crossing_bytes = encode(crossing_regions->model,{});
    const auto crossing_reload = decode(crossing_bytes.data(),crossing_bytes.size(),&error);
    require(crossing_reload && encode(crossing_reload->model,{}) == crossing_bytes &&
            encode(borders,{}) == crossing_source,"Spherical junction persistence or immutability failed");
    const Id diagonal_plane = add_cross_plane({1,0,0},{0,1,-1});
    auto triple_pairs = crossing_pairs;
    triple_pairs.push_back({diagonal_plane,wide_patch.id,batch_charts});
    const auto triple_graph = build_planar_sphere_graph_batch(borders,triple_pairs,{},&error);
    require(bool(triple_graph),"Three-way curved junction fixture failed: "+error);
    const auto triple_crossings = discover_spherical_cut_crossings(*triple_graph);
    require(triple_crossings.status == SphericalCutCrossings::Status::Resolved &&
            triple_crossings.events.size() == 1 && triple_crossings.events[0].attachments.size() == 3 &&
            triple_crossings.events[0].position == Vec3{1,0,0},
            "Exactly witnessed three-way curved junction was not shared: "+triple_crossings.message);
    const auto triple_partition = partition_intersection_graph(*triple_graph,triple_crossings.events,1e-9,&error);
    require(triple_partition && triple_partition->graph.cuts.size() == 6 &&
            triple_partition->graph.partitions.size() == 3,
            "Three-way common support point did not split all native curves: "+error);
    std::vector<Coedge> triple_uses;
    for (const auto &cut : triple_partition->graph.cuts)
      for (const auto &use : cut.uses) if (use.face == wide_patch.id) triple_uses.push_back(use.use);
    const auto triple_regions = split_face_regions(triple_partition->graph.model,wide_patch.id,
        triple_uses,batch_charts[1],{},&error);
    require(triple_regions && triple_regions->faces.size() == 6,
            "Three-way curved junction did not reconstruct six native face regions: "+error);
    for (const auto &cut : triple_partition->graph.cuts) {
      std::vector<bool> uses;
      for (Id id : triple_regions->faces)
        for (const auto &use : face(triple_regions->model,id)->outer)
          if (use.edge == cut.edge) uses.push_back(use.reversed);
      require(uses.size() == 2 && uses[0] != uses[1],
              "Three-way native junction lost shared opposite fragment uses");
    }
    auto triple_reordered = *triple_graph;
    std::reverse(triple_reordered.cuts.begin(),triple_reordered.cuts.end());
    PlanarCutCrossingOptions one_multiway_event; one_multiway_event.max_events = 1;
    const auto triple_again = discover_spherical_cut_crossings(triple_reordered,one_multiway_event);
    require(triple_again.status == SphericalCutCrossings::Status::Resolved && triple_again.events.size() == 1 &&
            triple_again.events[0].position == Vec3{1,0,0} && triple_again.events[0].attachments.size() == 3,
            "Common support witness depends on cut record order");
    const auto triple_bytes = encode(triple_regions->model,{});
    const auto triple_reload = decode(triple_bytes.data(),triple_bytes.size(),&error);
    require(triple_reload && encode(triple_reload->model,{}) == triple_bytes,
            "Three-way curved reconstruction failed persistence");
    const Id offset_plane = add_cross_plane({1,0,0},{0,1,-1},{0,0,1e-10});
    auto nearby_pairs = crossing_pairs;
    nearby_pairs.push_back({offset_plane,wide_patch.id,batch_charts});
    const auto nearby_graph = build_planar_sphere_graph_batch(borders,nearby_pairs,{},&error);
    require(bool(nearby_graph),"Nearby distinct junction fixture failed: "+error);
    const auto nearby_crossings = discover_spherical_cut_crossings(*nearby_graph);
    require(nearby_crossings.status == SphericalCutCrossings::Status::Unresolved && nearby_crossings.events.empty(),
            "Nearby distinct curved junctions were welded without a common support witness");
    Surface short_support; short_support.id = borders.next_id++;
    short_support.u = {1,0,0}; short_support.v = {0,0,1}; borders.surfaces.push_back(short_support);
    Face short_face; short_face.id = borders.next_id++; short_face.surface = short_support.id;
    short_face.outer = loop({{-2,0,.1},{2,0,.1},{2,0,.5},{-2,0,.5}});
    borders.faces.push_back(short_face);
    const auto separated_graph = build_planar_sphere_graph_batch(borders,
        std::vector<PlanarSphereFacePair>{{surrounding,wide_patch.id,batch_charts},
                                        {short_face.id,wide_patch.id,batch_charts}}, {},&error);
    require(separated_graph && separated_graph->cuts.size() == 2,
            "Trimmed separated conic fixture failed: "+error);
    const auto separated_crossings = discover_spherical_cut_crossings(*separated_graph);
    require(separated_crossings.status == SphericalCutCrossings::Status::Resolved &&
            separated_crossings.events.empty(),
            "Unbounded conic support roots leaked into disjoint finite cuts: "+separated_crossings.message);
    const Id irrational_meridian = add_cross_plane({1,1,0},{0,0,1});
    const Id irrational_diagonal = add_cross_plane({1,1,0},{1,0,1});
    const auto irrational_graph = build_planar_sphere_graph_batch(borders,
        std::vector<PlanarSphereFacePair>{{surrounding,wide_patch.id,batch_charts},
          {irrational_meridian,wide_patch.id,batch_charts},
          {irrational_diagonal,wide_patch.id,batch_charts}}, {},&error);
    require(bool(irrational_graph),"Nonrepresentable common point fixture failed: "+error);
    const auto irrational_crossings = discover_spherical_cut_crossings(*irrational_graph);
    require(irrational_crossings.status == SphericalCutCrossings::Status::Unresolved &&
            irrational_crossings.events.empty(),
            "Rounded nonrepresentable multiway point impersonated an exact support witness");
    const auto extended_source = encode(borders,{});
    const auto quarter = section_planar_sphere_faces(borders,upper,patch.id);
    require(quarter.status == BoundaryPlaneStatus::Resolved && quarter.segments.size() == 1 &&
            std::abs(arc_length(quarter)-.6) < 1e-12,
            "Joint planar/sphere trimming did not intersect both material regions: "+quarter.message);
    BoundaryPlaneOptions pair_cap; pair_cap.max_events = 5;
    const auto pair_limited = section_planar_sphere_faces(borders,holed,patch.id,pair_cap);
    require(pair_limited.status == BoundaryPlaneStatus::Limit && pair_limited.events.empty() &&
            pair_limited.segments.empty(),"Face pair event cap ignored the combined border work");
    auto missing_maps = borders;
    for (auto &f : missing_maps.faces) if (f.id == patch.id) f.outer[0].parameter_curve.reset();
    const auto unresolved_pair = section_planar_sphere_faces(missing_maps,surrounding,patch.id);
    require(unresolved_pair.status == BoundaryPlaneStatus::Unresolved && !unresolved_pair.curve &&
            unresolved_pair.events.empty(),"Missing sphere chart maps published partial cuts");
    const auto invalid_pair = section_planar_sphere_faces(borders,surrounding,surrounding);
    require(invalid_pair.status == BoundaryPlaneStatus::InvalidInput,"Repeated face pair was accepted");
    require(encode(borders,{}) == extended_source,"Bounded sphere face clipping changed source geometry");
    const auto bytes = encode(graph->model,{});
    const auto reload = decode(bytes.data(),bytes.size(),&error);
    require(reload && encode(reload->model,{}) == bytes,"Curved boundary partition failed persistence: "+error);
  }
  {
    Model cylinder_model;
    std::string error;
    Surface support = sphere(); support.kind = SurfaceKind::Cylinder;
    support.id = cylinder_model.next_id++; cylinder_model.surfaces.push_back(support);
    auto append_loop = [&](Model &model, const std::vector<Curve> &curves,
                           const std::vector<std::pair<double,double>> &trims,
                           const std::vector<Curve> &uv) {
      std::vector<Coedge> uses; Id first = 0, previous = 0;
      for (size_t i = 0; i < curves.size(); ++i) {
        require(append_curve(model,curves[i],trims[i].first,trims[i].second,
            previous,i+1 == curves.size() ? first : 0,false,nullptr,&error),error);
        const Edge &e = model.edges.back();
        if (!first) first = e.vertices[0];
        previous = e.vertices[1];
        uses.push_back({e.id,false,uv.empty() ? nullptr : std::make_shared<const Curve>(uv[i])});
      }
      return uses;
    };
    auto rectangle = [&](Model &model, double a,double b,double low,double high) {
      Curve bottom{0,CurveKind::Conic,{0,0,low},{1,0,0},{0,1,0}};
      Curve top = bottom; top.origin.z = high;
      return append_loop(model,{bottom,*line(evaluate(bottom,b),evaluate(top,b)),top,
                          *line(evaluate(top,a),evaluate(bottom,a))},
          {{a,b},{0,1},{b,a},{0,1}},
          {{0,CurveKind::Line,{0,low,0},{1,0,0}},
           {0,CurveKind::Line,{b,low,0},{0,high-low,0}},
           {0,CurveKind::Line,{0,high,0},{1,0,0}},
           {0,CurveKind::Line,{a,high,0},{0,low-high,0}}});
    };
    Face wall; wall.id = cylinder_model.next_id++; wall.surface = support.id;
    wall.outer = rectangle(cylinder_model,-.8,.8,-2,3); cylinder_model.faces.push_back(wall);
    {
      Face opposite = wall;
      opposite.orientation = -wall.orientation;
      size_t work = 1024;
      require(detail::shared_mapped_region(wall, support, opposite, support, work) == false,
              "Opposite copies of the same native cylinder trim did not share a region");
      Surface different = support;
      different.origin.x = std::nextafter(different.origin.x, 1.);
      require(!detail::shared_mapped_region(wall, support, opposite, different, work),
              "Nearby cylinder charts supplied an exact shared-region identity");
      Curve map = *opposite.outer.front().parameter_curve;
      map.origin.y = std::nextafter(map.origin.y, 0.);
      opposite.outer.front().parameter_curve = std::make_shared<const Curve>(map);
      require(!detail::shared_mapped_region(wall, support, opposite, support, work),
              "Different cylinder trim maps were treated as a shared region");
    }
    Face holed = wall; holed.id = cylinder_model.next_id++;
    auto hole = rectangle(cylinder_model,-.2,.2,-.1,.1); std::reverse(hole.begin(),hole.end());
    for (auto &use : hole) use.reversed = true;
    holed.holes = {hole}; cylinder_model.faces.push_back(holed);
    auto plane_face = [&](Model &model, Vec3 origin, Vec3 u, Vec3 v, double upper = 3) {
      Surface plane; plane.id = model.next_id++; plane.origin = origin;
      plane.u = u; plane.v = v; model.surfaces.push_back(plane);
      const std::vector<Vec3> points{
          origin-u*3-v*3, origin+u*3-v*3, origin+u*3+v*upper, origin-u*3+v*upper};
      std::vector<Curve> curves;
      for (size_t i = 0; i < points.size(); ++i) curves.push_back(*line(points[i],points[(i+1)%4]));
      Face f; f.id = model.next_id++; f.surface = plane.id;
      f.outer = append_loop(model,curves,{{0,1},{0,1},{0,1},{0,1}},{});
      model.faces.push_back(f); return f.id;
    };
    const Id flat = plane_face(cylinder_model, {}, {1,0,0},{0,1,0});
    const Id tilted = plane_face(cylinder_model, {}, {1,0,0},{0,1,.25});
    const Id steeper = plane_face(cylinder_model, {}, {1,0,0},{0,1,.5});
    const Id axial = plane_face(cylinder_model, {}, {1,0,0},{0,0,1});
    const Id distant = plane_face(cylinder_model, {3,0,0}, {0,1,0},{0,0,1});
    const Id wide_axial = plane_face(cylinder_model, {}, {1,0,0},{0,0,2});
    const Id broader_axial = plane_face(cylinder_model, {}, {2,0,0},{0,0,2});
    const Id tangent_generator = plane_face(cylinder_model, {1,0,0}, {0,1,0},{0,0,2});
    const std::array<Vec3,4> hole_points{Vec3{.5,0,.4},Vec3{1.5,0,.4},Vec3{1.5,0,.6},Vec3{.5,0,.6}};
    std::vector<Curve> hole_curves;
    for (size_t i = 0; i < hole_points.size(); ++i)
      hole_curves.push_back(*line(hole_points[i],hole_points[(i+1)%hole_points.size()]));
    auto flat_hole = append_loop(cylinder_model,hole_curves,{{0,1},{0,1},{0,1},{0,1}},{});
    std::reverse(flat_hole.begin(),flat_hole.end()); for (auto &use : flat_hole) use.reversed = true;
    Face holed_axial = *face(cylinder_model,wide_axial); holed_axial.id = cylinder_model.next_id++;
    holed_axial.holes = {flat_hole}; cylinder_model.faces.push_back(holed_axial);
    PlanarQuadricGraphOptions options;
    options.charts = {SurfaceDomain{{-3,-3},{3,3}},SurfaceDomain{{-.9,-2.1},{.9,3.1}}};
    Face broad_wall = wall; broad_wall.id = cylinder_model.next_id++;
    broad_wall.outer = rectangle(cylinder_model,-.1,3.3,-2,3); cylinder_model.faces.push_back(broad_wall);
    const auto input = encode(cylinder_model,{});
    const auto section = section_planar_cylinder_faces(cylinder_model,flat,holed.id);
    double extent = 0; for (const auto &span : section.segments) extent += span.end-span.start;
    require(section.status == BoundaryPlaneStatus::Resolved && section.segments.size() == 2 &&
            std::abs(extent-1.2) < 1e-12,
            "Cylinder material/hole clipping lost its analytic angular extent: "+section.message);
    {
      Model tangent_cut = cylinder_model;
      const Id tangent_cap = plane_face(tangent_cut, {}, {1, 0, 0}, {0, 1, 0}, 1);
      const auto tangent = section_planar_cylinder_faces(tangent_cut, tangent_cap, broad_wall.id);
      require(tangent.status == BoundaryPlaneStatus::Resolved && tangent.segments.size() == 2,
              "A tangent trim should divide a section that continues on both sides: " +
                  tangent.message);
      const auto contact = std::ranges::find_if(tangent.events, [](const IntersectionEvent &event) {
        return event.position == Vec3{0, 1, 0};
      });
      const auto has_start = [&](const PlanarSectionSegment &span) {
        return span.first_event == contact->id;
      };
      const auto has_end = [&](const PlanarSectionSegment &span) {
        return span.last_event == contact->id;
      };
      require(contact != tangent.events.end() && contact->attachments.size() == 1 &&
                  std::ranges::count_if(tangent.segments, has_start) == 1 &&
                  std::ranges::count_if(tangent.segments, has_end) == 1,
              "The two retained intervals lost their common native tangent vertex");
    }
    const auto oblique = build_planar_cylinder_graph(cylinder_model,tilted,wall.id,options,&error);
    require(oblique && oblique->cuts.size() == 1,"Oblique cylinder graph failed: "+error);
    const Edge &oblique_edge = *edge(oblique->model,oblique->cuts[0].edge);
    const Curve &oblique_curve = *curve(oblique->model,oblique_edge.curve);
    require(oblique_curve.kind == CurveKind::Conic &&
            std::abs(evaluate(oblique_curve,0).z) < 1e-12 &&
            std::abs(evaluate(oblique_curve,.5).z-.25*std::sin(.5)) < 1e-12,
            "Oblique cylinder section was flattened or polygonized");
    std::vector<PlanarCylinderFacePair> pairs{{flat,wall.id,options.charts},{tilted,wall.id,options.charts}};
    const auto graph = build_planar_cylinder_graph_batch(cylinder_model,pairs,{},&error);
    require(graph && graph->cuts.size() == 2,"Cylinder multi-pair collection failed: "+error);
    const auto crossings = discover_cylindrical_cut_crossings(*graph);
    require(crossings.status == SphericalCutCrossings::Status::Resolved && crossings.events.size() == 1 &&
            length(crossings.events[0].position-Vec3{1,0,0}) < 1e-12,
            "Cylinder conics failed transverse crossing discovery: "+crossings.message);
    auto check_regions = [&](const IntersectionGraphResult &g,const SphericalCutCrossings &events,size_t count) {
      const auto split = partition_intersection_graph(g,events.events,1e-9,&error);
      require(split && split->graph.cuts.size() == count,"Cylinder conic partition failed: "+error);
      std::vector<Coedge> cuts;
      for (const auto &cut : split->graph.cuts)
        for (const auto &use : cut.uses) if (use.face == wall.id) cuts.push_back(use.use);
      const auto regions = split_face_regions(split->graph.model,wall.id,cuts,options.charts[1],{},&error);
      require(regions && regions->faces.size() == count,"Cylinder face region reconstruction failed: "+error);
      for (const auto &cut : split->graph.cuts) {
        std::vector<bool> uses;
        for (Id id : regions->faces)
          for (const auto &use : face(regions->model,id)->outer)
            if (use.edge == cut.edge) uses.push_back(use.reversed);
        require(uses.size() == 2 && uses[0] != uses[1],"Cylinder fragments lost opposite shared uses");
      }
      const auto bytes = encode(regions->model,{});
      const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(reload && encode(reload->model,{}) == bytes,"Cylinder cut maps/regions failed persistence");
    };
    check_regions(*graph,crossings,4);
    pairs.push_back({steeper,wall.id,options.charts});
    const auto triple = build_planar_cylinder_graph_batch(cylinder_model,pairs,{},&error);
    require(bool(triple),"Three-way cylinder graph failed: "+error);
    const auto junction = discover_cylindrical_cut_crossings(*triple);
    require(junction.status == SphericalCutCrossings::Status::Resolved && junction.events.size() == 1 &&
            junction.events[0].attachments.size() == 3 && junction.events[0].position == Vec3{1,0,0},
            "Cylinder common support witness failed: "+junction.message);
    check_regions(*triple,junction,6);
    auto check_generators = [&](const Model &model,Id flat_face,Id wall_face,size_t count,double total) {
      const auto clipped = section_planar_cylinder_generators(model,flat_face,wall_face,options.charts[1]);
      require(clipped.status == BoundaryPlaneStatus::Resolved && clipped.sections.size() == 2,
              "Bounded generator clipping failed: "+clipped.message);
      size_t spans = 0; double length = 0;
      for (const auto &branch : clipped.sections) for (const auto &segment : branch.segments) {
        ++spans; length += segment.end-segment.start;
        require(segment.first_event && segment.last_event && segment.first_event <= clipped.events.size() &&
                segment.last_event <= clipped.events.size(),"Generator interval lost source events");
        const auto &a = clipped.events[segment.first_event-1], &b = clipped.events[segment.last_event-1];
        require(!a.attachments.empty() && !b.attachments.empty(),"Generator endpoint lost original edge parameters");
      }
      require(spans == count && std::abs(length-total) < 1e-10,"Generator clip ignored bounded material/holes");
    };
    check_generators(cylinder_model,wide_axial,wall.id,1,5);
    check_generators(cylinder_model,holed_axial.id,holed.id,3,4.6);
    auto check_line_graph = [&](const Model &model,Id flat_face,Id wall_face,size_t count) {
      const auto g = build_planar_cylinder_graph(model,flat_face,wall_face,options,&error);
      require(g && g->cuts.size() == count,"Generator map/graph construction failed: "+error);
      for (const auto &cut : g->cuts) {
        const auto &e = *edge(g->model,cut.edge); const auto &c = *curve(g->model,e.curve);
        require(c.kind == CurveKind::Line && cut.uses.size() == 2,"Generator graph changed spatial kind/incidence count");
        for (const auto &use : cut.uses) {
          const auto &f = *face(g->model,use.face); const auto &s = *surface(g->model,f.surface);
          require(use.use.parameter_curve && check_parameter_curve(c,*use.use.parameter_curve,s,e,
              use.use.parameter_tolerance).status == ParameterCurveStatus::Verified,
              "Generator graph retained an unchecked paired map");
        }
      }
      const auto bytes = encode(g->model,{}); const auto loaded = decode(bytes.data(),bytes.size(),&error);
      require(loaded && encode(loaded->model,{}) == bytes,"Generator graph failed save/reload");
      return *g;
    };
    const auto line_graph = check_line_graph(cylinder_model,wide_axial,wall.id,1);
    auto broad_options = options; broad_options.charts[1] = {{-.2,-2.1},{3.4,3.1}};
    const auto broad_graph = build_planar_cylinder_graph(cylinder_model,wide_axial,broad_wall.id,broad_options,&error);
    require(broad_graph && broad_graph->cuts.size() == 2,"Both generator branches were not retained: "+error);
    const auto parallel_lines = discover_cylindrical_cut_crossings(*broad_graph);
    require(parallel_lines.status == QuadricCutCrossings::Status::Resolved && parallel_lines.events.empty(),
            "Distinct parallel generator supports produced a junction: "+parallel_lines.message);
    const auto holed_line_graph = check_line_graph(cylinder_model,holed_axial.id,holed.id,3);
    const auto separated_lines = discover_cylindrical_cut_crossings(holed_line_graph);
    require(separated_lines.status == QuadricCutCrossings::Status::Resolved && separated_lines.events.empty(),
            "Separated collinear generator trims produced crossings: "+separated_lines.message);
    auto check_reparameterized_lines = [&](IntersectionGraphResult g) {
      for (size_t i = 0; i < g.cuts.size(); ++i) {
        auto &cut = g.cuts[i];
        auto &e = *std::find_if(g.model.edges.begin(),g.model.edges.end(),
            [&](const Edge &value) { return value.id == cut.edge; });
        auto &c = *std::find_if(g.model.curves.begin(),g.model.curves.end(),
            [&](const Curve &value) { return value.id == e.curve; });
        const double shift = 8*double(i+1), scale = i%2 ? -2 : 4;
        c.origin = c.origin+c.u*shift; c.u = c.u*scale;
        e.start = (e.start-shift)/scale; e.end = (e.end-shift)/scale;
        std::array<Surface,2> supports;
        std::array<SurfaceDomain,2> charts;
        for (size_t j = 0; j < 2; ++j) {
          supports[j] = *surface(g.model,face(g.model,cut.uses[j].face)->surface);
          charts[j] = options.charts[supports[j].kind == SurfaceKind::Plane ? 0 : 1];
        }
        const auto maps = map_intersection_curve(c,e,supports,charts);
        require(maps.status == ParameterCurveStatus::Verified,
                "Reparameterized generator maps failed: "+maps.message);
        for (size_t j = 0; j < 2; ++j)
          cut.uses[j].use.parameter_curve = std::make_shared<Curve>(*maps.curves[j]);
      }
      const auto bytes = encode(g.model,{});
      const auto separated = discover_cylindrical_cut_crossings(g);
      require(separated.status == QuadricCutCrossings::Status::Resolved && separated.events.empty(),
              "Different native origins/scales obscured separated Line trims: "+separated.message);
      std::reverse(g.cuts.begin(),g.cuts.end());
      require(discover_quadric_cut_crossings(g).status == QuadricCutCrossings::Status::Resolved,
              "Reversing reparameterized cuts changed strict separation");
      PlanarCutCrossingOptions near; near.distance_tolerance = 1;
      const auto unproved = discover_cylindrical_cut_crossings(g,near);
      require(unproved.status == QuadricCutCrossings::Status::Unresolved && unproved.events.empty(),
              "Insufficient generator clearance was accepted");
      PlanarCutCrossingOptions cap; cap.max_junction_visits = 60;
      const auto limited = discover_cylindrical_cut_crossings(g,cap);
      require(limited.status == QuadricCutCrossings::Status::Limit && limited.events.empty(),
              "Finite Line separation bypassed the shared work budget");
      require(encode(g.model,{}) == bytes,"Finite Line separation mutated its input");
    };
    check_reparameterized_lines(holed_line_graph);
    auto check_joined_lines = [&](const Model &source) {
      auto make_joined = [&](bool overlap) {
        auto g = check_line_graph(source,wide_axial,wall.id,1);
        const auto prototype = g.cuts.front();
        const Edge original = *edge(g.model,prototype.edge);
        const auto native = *curve(g.model,original.curve);
        g.cuts.clear();
        Id junction = 0;
        for (int i = 0; i < 2; ++i) {
          Curve c = native;
          c.origin = native.origin+native.u*(i ? 4 : 0);
          c.u = native.u*(i ? -2 : 2);
          const double start = i ? 2 : -1, end = i ? (overlap ? 2.5 : .5) : 0;
          Selection added;
          require(append_curve(g.model,c,start,end,i ? junction : original.vertices[0],
                  i && !overlap ? original.vertices[1] : 0,false,&added,&error),
                  "Could not append connected generator fixture: "+error);
          const Edge e = *edge(g.model,added.edges.front());
          if (!i) junction = e.vertices[1];
          IntersectionCut cut = prototype; cut.intersection = Id(i+1); cut.edge = e.id;
          std::array<Surface,2> supports;
          std::array<SurfaceDomain,2> charts;
          for (size_t j = 0; j < 2; ++j) {
            supports[j] = *surface(g.model,face(g.model,cut.uses[j].face)->surface);
            charts[j] = options.charts[supports[j].kind == SurfaceKind::Plane ? 0 : 1];
          }
          const auto maps = map_intersection_curve(c,e,supports,charts);
          require(maps.status == ParameterCurveStatus::Verified,
                  "Connected generator maps failed: "+maps.message);
          for (size_t j = 0; j < 2; ++j) {
            cut.uses[j].use.edge = e.id;
            cut.uses[j].use.parameter_curve = std::make_shared<Curve>(*maps.curves[j]);
          }
          g.cuts.push_back(std::move(cut));
        }
        return g;
      };
      const auto g = make_joined(false);
      const auto bytes = encode(g.model,{});
      const auto joined = discover_cylindrical_cut_crossings(g);
      require(joined.status == QuadricCutCrossings::Status::Resolved && joined.events.empty(),
              "Existing shared endpoint with independent Line parameters was rejected: "+joined.message);
      auto reversed = g; std::reverse(reversed.cuts.begin(),reversed.cuts.end());
      require(discover_quadric_cut_crossings(reversed).status == QuadricCutCrossings::Status::Resolved,
              "Shared generator endpoint depended on cut order");
      std::vector<Coedge> uses;
      for (const auto &cut : g.cuts) for (const auto &use : cut.uses)
        if (use.face == wall.id) uses.push_back(use.use);
      const auto regions = split_face_regions(g.model,wall.id,uses,options.charts[1],{},&error);
      require(regions && regions->faces.size() == 2,
              "Connected native generator pieces failed wall reconstruction: "+error);
      auto reject_contact = [&](const IntersectionGraphResult &unproved) {
        const auto result = discover_cylindrical_cut_crossings(unproved);
        require(result.status == QuadricCutCrossings::Status::Unresolved && result.events.empty() &&
                result.message == "Generator overlap or endpoint ownership remains unresolved",
                "Unproved shared endpoint acquired ownership: "+result.message);
      };
      auto unjoined = g;
      auto &second = *std::find_if(unjoined.model.edges.begin(),unjoined.model.edges.end(),
          [&](const Edge &e) { return e.id == unjoined.cuts[1].edge; });
      const Vec3 point = vertex(unjoined.model,second.vertices[0])->position;
      second.vertices[0] = unjoined.model.next_id++;
      unjoined.model.vertices.push_back({second.vertices[0],point});
      reject_contact(unjoined);
      auto rounded = g;
      const Id shared = edge(rounded.model,rounded.cuts[1].edge)->vertices[0];
      for (auto &v : rounded.model.vertices) if (v.id == shared) v.position.z += 1e-15;
      reject_contact(rounded);
      reject_contact(make_joined(true));
      require(encode(g.model,{}) == bytes,"Shared generator checks modified input topology");
    };
    check_joined_lines(cylinder_model);
    auto check_conic_zero_join = [&](const Model &source) {
      const auto base = build_planar_cylinder_graph(source,flat,wall.id,options,&error);
      require(base && base->cuts.size() == 1,"Zero-angle Conic fixture failed: "+error);
      const auto prototype = base->cuts.front();
      const Edge original = *edge(base->model,prototype.edge);
      const Surface radial = *surface(source,face(source,wall.id)->surface);
      Curve c{0,CurveKind::Conic,radial.origin,radial.u,radial.v};
      auto boundary_vertex = [&](double t) {
        for (Id id : original.vertices)
          if (length(vertex(base->model,id)->position-evaluate(c,t)) < 1e-12) return id;
        require(false,"Conic fixture lost its original border endpoint"); return Id(0);
      };
      auto make = [&](double first_end,double second_start,bool share,double second_shift = 0.,
                      bool reverse_second = false) {
        auto g = *base; g.cuts.clear(); Id junction = 0;
        for (int i = 0; i < 2; ++i) {
          double start = i ? second_start+second_shift : -.8;
          double end = i ? .8+second_shift : first_end;
          Curve spatial = c;
          if (i && reverse_second) { spatial.v = spatial.v*-1; start = -start; end = -end; }
          Selection added;
          require(append_curve(g.model,spatial,start,end,
                  i ? (share ? junction : 0) : boundary_vertex(-.8),
                  i ? boundary_vertex(.8) : 0,false,&added,&error),error);
          const Edge e = *edge(g.model,added.edges.front());
          if (!i) junction = e.vertices[1];
          auto cut = prototype; cut.intersection = Id(i+1); cut.edge = e.id;
          std::array<Surface,2> supports;
          std::array<SurfaceDomain,2> charts;
          for (size_t j = 0; j < 2; ++j) {
            supports[j] = *surface(g.model,face(g.model,cut.uses[j].face)->surface);
            charts[j] = options.charts[supports[j].kind == SurfaceKind::Plane ? 0 : 1];
          }
          const auto maps = map_intersection_curve(spatial,e,supports,charts);
          require(maps.status == ParameterCurveStatus::Verified,"Zero-angle Conic maps failed: "+maps.message);
          for (size_t j = 0; j < 2; ++j) {
            cut.uses[j].use.edge = e.id;
            cut.uses[j].use.parameter_curve = std::make_shared<Curve>(*maps.curves[j]);
          }
          g.cuts.push_back(std::move(cut));
        }
        return g;
      };
      const auto joined = make(0,0,true);
      const auto bytes = encode(joined.model,{});
      auto check_clear = [&](const IntersectionGraphResult &g) {
        const auto input = encode(g.model,{});
        const auto result = discover_quadric_cut_crossings(g);
        require(result.status == QuadricCutCrossings::Status::Resolved && result.events.empty(),
                "Conic trim window crossing zero failed: "+result.message);
        require(encode(g.model,{}) == input,"Common Conic frame comparison rewrote native geometry");
      };
      check_clear(joined);
      auto reversed = joined; std::reverse(reversed.cuts.begin(),reversed.cuts.end());
      for (auto &e : reversed.model.edges) if (e.id == reversed.cuts[0].edge) {
        std::swap(e.start,e.end); std::swap(e.vertices[0],e.vertices[1]);
        for (auto &arc : reversed.cuts[0].uses) arc.use.reversed = !arc.use.reversed;
      }
      check_clear(reversed);
      check_clear(make(-.2,.2,false));
      const auto reverse_frame = make(0,0,true,0,true);
      check_clear(reverse_frame);
      auto reverse_frame_order = reverse_frame;
      std::reverse(reverse_frame_order.cuts.begin(),reverse_frame_order.cuts.end());
      // Intersection IDs determine pair order; swap them to exercise either
      // native Conic as the common comparison frame.
      std::swap(reverse_frame_order.cuts[0].intersection,reverse_frame_order.cuts[1].intersection);
      check_clear(reverse_frame_order);
      check_clear(make(-.2,.2,false,0,true));
      auto almost_reversed = reverse_frame;
      const Id almost_curve = edge(almost_reversed.model,almost_reversed.cuts[1].edge)->curve;
      for (auto &native : almost_reversed.model.curves) if (native.id == almost_curve) {
        for (int axis = 0; axis < 3; ++axis) if (native.v[axis] != 0) {
          native.v[axis] = std::nextafter(native.v[axis],0.); break;
        }
      }
      const auto near_frame = discover_cylindrical_cut_crossings(almost_reversed);
      require(near_frame.status == QuadricCutCrossings::Status::Unresolved && near_frame.events.empty(),
              "Near-equal Conic frames were treated as the same native curve");
      for (const auto &unproved : {make(0,0,false),make(-1e-10,1e-10,false),make(.2,-.2,false),
                                   make(0,-.2,false,2*std::numbers::pi),
                                   make(0,-.2,false,-2*std::numbers::pi),
                                   make(0,0,false,0,true),make(-1e-10,1e-10,false,0,true),
                                   make(.2,-.2,false,0,true),
                                   make(0,-.2,false,2*std::numbers::pi,true)}) {
        const auto result = discover_cylindrical_cut_crossings(unproved);
        require(result.status == QuadricCutCrossings::Status::Unresolved && result.events.empty(),
                "Ambiguous Conic trims acquired endpoint identity");
      }
      std::vector<Coedge> cuts;
      for (const auto &cut : joined.cuts) for (const auto &arc : cut.uses)
        if (arc.face == wall.id) cuts.push_back(arc.use);
      const auto regions = split_face_regions(joined.model,wall.id,cuts,options.charts[1],{},&error);
      require(regions && regions->faces.size() == 2,"Zero-angle Conic wall reconstruction failed: "+error);
      cuts.clear();
      for (const auto &cut : reverse_frame.cuts) for (const auto &arc : cut.uses)
        if (arc.face == wall.id) cuts.push_back(arc.use);
      const auto reversed_regions = split_face_regions(
          reverse_frame.model,wall.id,cuts,options.charts[1],{},&error);
      require(reversed_regions && reversed_regions->faces.size() == 2,
              "Reversed Conic frame failed wall reconstruction: "+error);
      require(encode(joined.model,{}) == bytes,"Conic endpoint discovery mutated input");
    };
    check_conic_zero_join(cylinder_model);
    std::vector<Coedge> generator_uses;
    for (const auto &cut : line_graph.cuts) for (const auto &use : cut.uses)
      if (use.face == wall.id) generator_uses.push_back(use.use);
    const auto line_regions = split_face_regions(line_graph.model,wall.id,generator_uses,options.charts[1],{},&error);
    require(line_regions && line_regions->faces.size() == 2,"Generator graph failed cylinder face splitting: "+error);
    std::vector<bool> opposite_uses;
    for (Id id : line_regions->faces) for (const auto &use : face(line_regions->model,id)->outer)
      if (use.edge == line_graph.cuts.front().edge) opposite_uses.push_back(use.reversed);
    require(opposite_uses.size() == 2 && opposite_uses[0] != opposite_uses[1],
            "Generator split lost opposite shared edge directions");
    std::vector<PlanarCylinderFacePair> mixed_lines{{flat,wall.id,options.charts},{wide_axial,wall.id,options.charts}};
    const auto mixed_line_graph = build_planar_cylinder_graph_batch(cylinder_model,mixed_lines,{},&error);
    require(mixed_line_graph && mixed_line_graph->cuts.size() == 2,"Mixed Conic/Line cylinder batch failed: "+error);
    const auto line_crossings = discover_cylindrical_cut_crossings(*mixed_line_graph);
    require(line_crossings.status == QuadricCutCrossings::Status::Resolved && line_crossings.events.size() == 1 &&
            line_crossings.events.front().position == Vec3{1,0,0},"Generator/Conic crossing discovery failed: "+line_crossings.message);
    check_regions(*mixed_line_graph,line_crossings,4);
    {
      const std::vector<AnalyticFacePair> pairs{
          {{flat,wall.id},options.charts},{{broader_axial,wall.id},options.charts},
          {{flat,broader_axial},{}}};
      auto g = build_analytic_graph_batch(cylinder_model,pairs,{},&error);
      require(g && g->cuts.size() == 3,"Cross-scope junction collection failed: "+error);
      // Use a native Conic chart centered at the represented common point.
      // General periodic parameter changes are outside the exact join contract.
      for (auto &cut : g->cuts) {
        auto &e = *std::find_if(g->model.edges.begin(),g->model.edges.end(),
            [&](const Edge &e) { return e.id == cut.edge; });
        auto &c = *std::find_if(g->model.curves.begin(),g->model.curves.end(),
            [&](const Curve &c) { return c.id == e.curve; });
        if (c.kind != CurveKind::Conic) continue;
        c.origin = {}; c.u = {1,0,0}; c.v = {0,1,0}; e.start = -.8; e.end = .8;
        if (length(vertex(g->model,e.vertices[0])->position-evaluate(c,e.start)) > 1e-12)
          std::swap(e.vertices[0],e.vertices[1]);
        std::array<Surface,2> supports;
        std::array<SurfaceDomain,2> charts;
        for (size_t i = 0; i < 2; ++i) {
          supports[i] = *surface(g->model,face(g->model,cut.uses[i].face)->surface);
          charts[i] = options.charts[supports[i].kind == SurfaceKind::Plane ? 0 : 1];
        }
        const auto maps = map_intersection_curve(c,e,supports,charts);
        require(maps.status == ParameterCurveStatus::Verified,"Exact junction map fixture failed: "+maps.message);
        for (size_t i = 0; i < 2; ++i) cut.uses[i].use.parameter_curve = std::make_shared<Curve>(*maps.curves[i]);
      }
      const auto bytes = encode(g->model,{});
      const auto planar = discover_planar_mixed_cut_crossings(*g);
      require(planar.status == PlanarCutCrossings::Status::Resolved && planar.events.size() == 1 &&
              planar.events.front().attachments.size() == 3,
              "Mixed planar stages failed exact common native identity: "+planar.message);
      PlanarCutCrossingOptions one_event; one_event.max_events = 1;
      const auto one = discover_planar_mixed_cut_crossings(*g,one_event);
      require(one.status == PlanarCutCrossings::Status::Resolved && one.events.size() == 1,
              "Repeated discovery exhausted a single proved-junction quota: "+one.message);
      const auto curved = discover_quadric_cut_crossings(*g);
      require(curved.status == QuadricCutCrossings::Status::Resolved && curved.events.size() == 1,
              "Curved junction fixture failed: "+curved.message);
      const auto joined = reconcile_exact_cut_events(*g,planar.events[0],curved.events[0],1e-9,1000);
      require(joined.status == PlanarCutCrossings::Status::Resolved && joined.events.size() == 1 &&
              joined.events[0].attachments.size() == 3 && joined.events[0].position == Vec3{1,0,0},
              "Exact cross-scope native event join failed: "+joined.message);
      const auto partition = partition_intersection_graph(*g,joined.events,1e-9,&error);
      require(partition && partition->graph.cuts.size() == 6 && partition->graph.vertices.size() == 1,
              "Cross-scope identity created separate native junctions: "+error);
      std::vector<Coedge> wall_cuts;
      for (const auto &cut : partition->graph.cuts) for (const auto &arc : cut.uses)
        if (arc.face == wall.id) wall_cuts.push_back(arc.use);
      const auto pieces = split_face_regions(partition->graph.model,wall.id,wall_cuts,options.charts[1],{},&error);
      require(pieces && pieces->faces.size() == 4,"Cross-scope junction failed Cylinder reconstruction: "+error);
      auto mismatch = curved.events[0];
      mismatch.attachments[0].parameter = std::nextafter(mismatch.attachments[0].parameter,1.);
      const auto unproved = reconcile_exact_cut_events(*g,planar.events[0],mismatch,1e-9,1000);
      require(unproved.status == PlanarCutCrossings::Status::Unresolved && unproved.events.empty(),
              "Nearby differing native parameters were merged");
      const auto limited = reconcile_exact_cut_events(*g,planar.events[0],curved.events[0],1e-9,1);
      require(limited.status == PlanarCutCrossings::Status::Limit && limited.events.empty(),
              "Exact event identity bypassed the shared work cap");
      std::vector<IntersectionFaceRegionRequest> requests{{flat},{broader_axial},{wall.id,options.charts[1]}};
      require(!resolve_analytic_cut_faces(*g,requests,{},&error) &&
              error.starts_with("Analytic face reconstruction:"),
              "Cross-scope proof did not reach complete-face reconstruction: "+error);
      AnalyticCutFaceOptions one_scope; one_scope.crossings.max_events = 1;
      require(!resolve_analytic_cut_faces(*g,requests,one_scope,&error) &&
              error.starts_with("Analytic face reconstruction:"),
              "One cross-scope junction was counted more than once: "+error);
      auto repeated = *g;
      Face other = *face(repeated.model,flat); other.id = repeated.model.next_id++;
      repeated.model.faces.push_back(other);
      const Curve diagonal{0,CurveKind::Line,{1,0,0},{1,-1,0}};
      Selection added;
      require(append_curve(repeated.model,diagonal,-.5,.5,0,0,false,&added,&error),error);
      const Edge diagonal_edge = *edge(repeated.model,added.edges.front());
      IntersectionCut extra; extra.intersection = 100; extra.edge = diagonal_edge.id;
      for (Id id : {flat,other.id}) {
        const Surface &plane = *surface(repeated.model,face(repeated.model,id)->surface);
        const auto uv = planar_parameter_curve(diagonal,diagonal_edge,plane,1e-9,&error);
        require(bool(uv),"Repeated Line/Conic junction map failed: "+error);
        extra.uses.push_back({id,{diagonal_edge.id,false,std::make_shared<Curve>(*uv)}});
      }
      repeated.cuts.push_back(std::move(extra));
      const auto multi = discover_planar_line_conic_crossings(repeated,one_event);
      require(multi.status == PlanarCutCrossings::Status::Resolved && multi.events.size() == 1 &&
              multi.events[0].attachments.size() == 3,
              "Repeated Line/Conic discovery failed exact shared-curve identity: "+multi.message);
      const auto all_planar = discover_planar_mixed_cut_crossings(repeated,one_event);
      require(all_planar.status == PlanarCutCrossings::Status::Resolved && all_planar.events.size() == 1 &&
              all_planar.events[0].attachments.size() == 4,
              "Mixed stages lost a native multiway attachment: "+all_planar.message);
      auto angled = *g;
      const auto rotate_scale = [](Vec3 p) { return Vec3{3*p.x-4*p.y,4*p.x+3*p.y,p.z}; };
      for (auto &v : angled.model.vertices) v.position = rotate_scale(v.position);
      for (auto &c : angled.model.curves) {
        c.origin = rotate_scale(c.origin); c.u = rotate_scale(c.u);
        c.v = rotate_scale(c.v); c.w = rotate_scale(c.w);
      }
      for (auto &s : angled.model.surfaces) {
        s.origin = rotate_scale(s.origin); s.u = rotate_scale(s.u);
        s.v = rotate_scale(s.v); s.w = rotate_scale(s.w);
      }
      const double phase = std::atan2(4.,3.);
      Id angled_conic = 0;
      for (auto &cut : angled.cuts) {
        auto &e = *std::find_if(angled.model.edges.begin(),angled.model.edges.end(),
            [&](const Edge &e) { return e.id == cut.edge; });
        auto &c = *std::find_if(angled.model.curves.begin(),angled.model.curves.end(),
            [&](const Curve &c) { return c.id == e.curve; });
        if (c.kind != CurveKind::Conic) continue;
        angled_conic = c.id; c.u = {5,0,0}; c.v = {0,5,0};
        e.start += phase; e.end += phase;
        std::array<Surface,2> supports;
        std::array<SurfaceDomain,2> charts;
        for (size_t i = 0; i < 2; ++i) {
          supports[i] = *surface(angled.model,face(angled.model,cut.uses[i].face)->surface);
          charts[i] = options.charts[supports[i].kind == SurfaceKind::Plane ? 0 : 1];
        }
        const auto maps = map_intersection_curve(c,e,supports,charts);
        require(maps.status == ParameterCurveStatus::Verified,"Angled Conic maps failed: "+maps.message);
        for (size_t i = 0; i < 2; ++i) cut.uses[i].use.parameter_curve = std::make_shared<Curve>(*maps.curves[i]);
      }
      const auto angled_bytes = encode(angled.model,{});
      const auto angled_planar = discover_planar_mixed_cut_crossings(angled,one_event);
      const auto angled_curved = discover_quadric_cut_crossings(angled);
      require(angled_planar.status == PlanarCutCrossings::Status::Resolved && angled_planar.events.size() == 1 &&
              angled_curved.status == QuadricCutCrossings::Status::Resolved && angled_curved.events.size() == 1,
              "Nonzero-angle cross-scope discovery failed: "+angled_planar.message+angled_curved.message);
      const auto angled_join = reconcile_exact_cut_events(angled,angled_planar.events[0],
          angled_curved.events[0],1e-9,1000);
      require(angled_join.status == PlanarCutCrossings::Status::Resolved && angled_join.events.size() == 1 &&
              angled_join.events[0].position == Vec3{3,4,0} && angled_join.events[0].attachments.size() == 3,
              "Exact Line witness failed at a nonzero Conic angle: "+angled_join.message);
      {
        auto endpoint_graph = angled;
        Id generator = 0; double parameter = 0;
        for (const auto &a : angled_curved.events[0].attachments)
          if (curve(angled.model,edge(angled.model,a.edge)->curve)->kind == CurveKind::Line)
            { generator = a.edge; parameter = a.parameter; }
        require(generator != 0,"Cross-scope endpoint fixture lost its generator");
        const Id endpoint = endpoint_graph.model.next_id++;
        endpoint_graph.model.vertices.push_back({endpoint,{3,4,0}});
        for (auto &e : endpoint_graph.model.edges) if (e.id == generator) {
          e.end = parameter; e.vertices[1] = endpoint;
        }
        const auto input = encode(endpoint_graph.model,{});
        const auto flat_events = discover_planar_mixed_cut_crossings(endpoint_graph,one_event);
        const auto curved_events = discover_quadric_cut_crossings(endpoint_graph,one_event);
        require(flat_events.status == PlanarCutCrossings::Status::Resolved && flat_events.events.size() == 1 &&
                curved_events.status == QuadricCutCrossings::Status::Resolved && curved_events.events.size() == 1,
                "Cross-scope endpoint discovery failed: "+flat_events.message+curved_events.message);
        const auto merged = reconcile_exact_cut_events(endpoint_graph,flat_events.events[0],
            curved_events.events[0],1e-9,1000);
        require(merged.status == PlanarCutCrossings::Status::Resolved && merged.events.size() == 1 &&
                merged.events[0].vertex == endpoint && merged.events[0].attachments.size() == 3,
                "Cross-scope join discarded native endpoint ownership: "+merged.message);
        const auto fragments = partition_intersection_graph(endpoint_graph,merged.events,1e-9,&error);
        require(fragments && fragments->graph.cuts.size() == 5 &&
                fragments->graph.model.vertices.size() == endpoint_graph.model.vertices.size(),
                "Cross-scope endpoint partition duplicated its native vertex: "+error);
        const auto bytes = encode(fragments->graph.model,{});
        const auto reload = decode(bytes.data(),bytes.size(),&error);
        require(reload && encode(reload->model,{}) == bytes,"Cross-scope endpoint partition failed persistence");
        auto implicit = curved_events.events[0]; implicit.vertex = 0;
        const auto inferred = reconcile_exact_cut_events(endpoint_graph,implicit,flat_events.events[0],1e-9,1000);
        require(inferred.status == PlanarCutCrossings::Status::Resolved && inferred.events[0].vertex == endpoint,
                "Endpoint attachment did not retain its implicit native vertex: "+inferred.message);
        auto false_vertex = curved_events.events[0];
        false_vertex.vertex = endpoint_graph.model.vertices.front().id;
        const auto invalid = reconcile_exact_cut_events(endpoint_graph,false_vertex,flat_events.events[0],1e-9,1000);
        require(invalid.status == PlanarCutCrossings::Status::Unresolved && invalid.events.empty(),
                "Unbacked vertex identity entered a cross-scope join");
        const auto starved = reconcile_exact_cut_events(endpoint_graph,flat_events.events[0],
            curved_events.events[0],1e-9,1);
        require(starved.status == PlanarCutCrossings::Status::Limit && starved.events.empty(),
                "Endpoint cross-scope join escaped its work limit");
        std::vector<IntersectionFaceRegionRequest> requests{{flat},{broader_axial},{wall.id,options.charts[1]}};
        AnalyticCutFaceOptions cap; cap.crossings.max_events = 1;
        require(!resolve_analytic_cut_faces(endpoint_graph,requests,cap,&error) &&
                error.starts_with("Analytic face reconstruction:"),
                "Endpoint cross-scope pipeline failed before complete-face reconstruction: "+error);
        require(encode(endpoint_graph.model,{}) == input,"Cross-scope endpoint proof changed original geometry");
      }
      auto independent = angled_planar.events[0];
      std::erase_if(independent.attachments,[&](const EdgeIntersectionParameter &a) {
        return std::any_of(angled_curved.events[0].attachments.begin(),angled_curved.events[0].attachments.end(),
            [&](const EdgeIntersectionParameter &b) {
              return a.edge == b.edge && curve(angled.model,edge(angled.model,a.edge)->curve)->kind == CurveKind::Line;
            });
      });
      require(independent.attachments.size() == 2,"Independent-Line event fixture lost its native pair");
      const auto independently_joined = reconcile_exact_cut_events(angled,independent,
          angled_curved.events[0],1e-9,1000);
      require(independently_joined.status == PlanarCutCrossings::Status::Resolved &&
              independently_joined.events[0].attachments.size() == 3 &&
              independently_joined.events[0].position == Vec3{3,4,0},
              "Two independent exact Lines failed shared-Conic identity: "+independently_joined.message);
      const auto other_order = reconcile_exact_cut_events(angled,angled_curved.events[0],independent,1e-9,1000);
      require(other_order.status == PlanarCutCrossings::Status::Resolved &&
              other_order.events[0].position == Vec3{3,4,0},"Independent-Line join depended on event order");
      auto near_line = angled_curved.events[0];
      for (auto &a : near_line.attachments)
        if (curve(angled.model,edge(angled.model,a.edge)->curve)->kind == CurveKind::Line) a.parameter += 1e-10;
      const auto near_join = reconcile_exact_cut_events(angled,independent,near_line,1e-9,1000);
      require(near_join.status == PlanarCutCrossings::Status::Unresolved && near_join.events.empty(),
              "Nearby independent Line points were merged through a shared Conic");
      const auto angled_partition = partition_intersection_graph(angled,angled_join.events,1e-9,&error);
      require(angled_partition && angled_partition->graph.cuts.size() == 6 &&
              angled_partition->graph.vertices.size() == 1,"Angled junction partition failed: "+error);
      wall_cuts.clear();
      for (const auto &cut : angled_partition->graph.cuts) for (const auto &arc : cut.uses)
        if (arc.face == wall.id) wall_cuts.push_back(arc.use);
      const auto angled_regions = split_face_regions(angled_partition->graph.model,wall.id,
          wall_cuts,options.charts[1],{},&error);
      require(angled_regions && angled_regions->faces.size() == 4,"Angled native wall reconstruction failed: "+error);
      auto almost = angled;
      for (auto &c : almost.model.curves) if (c.id == angled_conic) c.u.x = std::nextafter(c.u.x,6.);
      const auto false_incidence = reconcile_exact_cut_events(almost,angled_planar.events[0],
          angled_curved.events[0],1e-9,1000);
      require(false_incidence.status == PlanarCutCrossings::Status::Unresolved && false_incidence.events.empty(),
              "Near-ellipse support incidence was accepted as exact");
      auto wrong_angle = angled_curved.events[0];
      for (auto &a : wrong_angle.attachments)
        if (curve(angled.model,edge(angled.model,a.edge)->curve)->kind == CurveKind::Conic) a.parameter += .01;
      const auto wrong = reconcile_exact_cut_events(angled,wrong_angle,wrong_angle,1e-9,1000);
      require(wrong.status == PlanarCutCrossings::Status::Unresolved && wrong.events.empty(),
              "Incorrect Conic angle passed the numerical correspondence check");
      const auto small_budget = reconcile_exact_cut_events(angled,angled_planar.events[0],
          angled_curved.events[0],1e-9,20);
      require(small_budget.status == PlanarCutCrossings::Status::Limit && small_budget.events.empty(),
              "Implicit ellipse proof bypassed the shared visit cap");
      require(encode(angled.model,{}) == angled_bytes,"Angled identity proof rewrote native data");
      auto angled_repeated = angled;
      Face duplicate = *face(angled_repeated.model,flat); duplicate.id = angled_repeated.model.next_id++;
      angled_repeated.model.faces.push_back(duplicate);
      Curve angled_diagonal = diagonal;
      angled_diagonal.origin = rotate_scale(diagonal.origin); angled_diagonal.u = rotate_scale(diagonal.u);
      Selection diagonal_added;
      require(append_curve(angled_repeated.model,angled_diagonal,-.5,.5,0,0,false,&diagonal_added,&error),error);
      const Edge diagonal_native = *edge(angled_repeated.model,diagonal_added.edges.front());
      IntersectionCut fourth; fourth.intersection = 100; fourth.edge = diagonal_native.id;
      for (Id id : {flat,duplicate.id}) {
        const Surface &s = *surface(angled_repeated.model,face(angled_repeated.model,id)->surface);
        const auto uv = planar_parameter_curve(angled_diagonal,diagonal_native,s,1e-9,&error);
        require(bool(uv),"Angled diagonal map failed: "+error);
        fourth.uses.push_back({id,{diagonal_native.id,false,std::make_shared<Curve>(*uv)}});
      }
      angled_repeated.cuts.push_back(std::move(fourth));
      const auto repeated_bytes = encode(angled_repeated.model,{});
      const auto repeated_angled = discover_planar_line_conic_crossings(angled_repeated,one_event);
      require(repeated_angled.status == PlanarCutCrossings::Status::Resolved && repeated_angled.events.size() == 1 &&
              repeated_angled.events[0].attachments.size() == 3,
              "Nonzero-angle repeated Line/Conic discovery lost shared identity: "+repeated_angled.message);
      const auto mixed_angled = discover_planar_mixed_cut_crossings(angled_repeated,one_event);
      require(mixed_angled.status == PlanarCutCrossings::Status::Resolved && mixed_angled.events.size() == 1 &&
              mixed_angled.events[0].attachments.size() == 4,
              "Nonzero-angle mixed stages lost native attachments: "+mixed_angled.message);
      const auto repeated_partition = partition_intersection_graph(angled_repeated,mixed_angled.events,1e-9,&error);
      require(repeated_partition && repeated_partition->graph.cuts.size() == 8 &&
              repeated_partition->graph.vertices.size() == 1,"Independent-Line junction partition failed: "+error);
      const auto repeated_reload_bytes = encode(repeated_partition->graph.model,{});
      const auto repeated_reload = decode(repeated_reload_bytes.data(),repeated_reload_bytes.size(),&error);
      require(repeated_reload && encode(repeated_reload->model,{}) == repeated_reload_bytes &&
              encode(angled_repeated.model,{}) == repeated_bytes,"Independent-Line junction lost persistence or modified input");
      require(encode(g->model,{}) == bytes,"Exact event reconciliation changed native input");
    }
    const auto generic_crossings = discover_quadric_cut_crossings(*mixed_line_graph);
    require(generic_crossings.status == QuadricCutCrossings::Status::Resolved && generic_crossings.events.size() == 1,
            "Generic quadric discovery omitted generator crossings");
    const auto triple_line_graph = build_planar_cylinder_graph_batch(cylinder_model,
        std::vector<PlanarCylinderFacePair>{{flat,wall.id,options.charts},{tilted,wall.id,options.charts},
          {wide_axial,wall.id,options.charts}}, {},&error);
    require(bool(triple_line_graph),"Generator/Conic multiway graph failed: "+error);
    const auto triple_line_crossings = discover_cylindrical_cut_crossings(*triple_line_graph);
    require(triple_line_crossings.status == QuadricCutCrossings::Status::Resolved &&
            triple_line_crossings.events.size() == 1 && triple_line_crossings.events.front().attachments.size() == 3,
            "Multiway generator junction lost common identity: "+triple_line_crossings.message);
    check_regions(*triple_line_graph,triple_line_crossings,6);
    PlanarCutCrossingOptions crossing_limit; crossing_limit.max_pairs = 1;
    const auto late_limit = discover_cylindrical_cut_crossings(*triple_line_graph,crossing_limit);
    require(late_limit.status == QuadricCutCrossings::Status::Limit && late_limit.events.empty(),
            "Later generator pair limit leaked a junction");
    std::reverse(mixed_lines.begin(),mixed_lines.end());
    const auto reversed_line_graph = build_planar_cylinder_graph_batch(cylinder_model,mixed_lines,{},&error);
    require(reversed_line_graph && encode(reversed_line_graph->model,{}) == encode(mixed_line_graph->model,{}),
            "Mixed generator batch allocation depends on input order");
    const auto generic_line_graph = build_planar_quadric_graph_batch(cylinder_model,
        std::vector<PlanarQuadricFacePair>{{wide_axial,wall.id,options.charts},{flat,wall.id,options.charts}}, {},&error);
    require(generic_line_graph && encode(generic_line_graph->model,{}) == encode(mixed_line_graph->model,{}),
            "Generic quadric batch did not share generator mapping");
    {
      auto source = cylinder_model;
      auto add_plane = [&](Vec3 u,Vec3 v,double extent) {
        const Vec3 origin{10,0,0};
        Surface s; s.id = source.next_id++; s.origin = origin; s.u = u; s.v = v;
        source.surfaces.push_back(s);
        Face f; f.id = source.next_id++; f.surface = s.id;
        const std::array<Vec3,4> points{origin-u*extent-v*2,origin+u*extent-v*2,
                                      origin+u*extent+v*2,origin-u*extent+v*2};
        Id first = 0,previous = 0;
        for (size_t i = 0; i < 4; ++i) {
          Selection added;
          require(append_curve(source,*line(points[i],points[(i+1)%4]),0,1,previous,
                  i == 3 ? first : 0,false,&added,&error),error);
          const Edge e = *edge(source,added.edges.front());
          if (!i) first = e.vertices[0];
          previous = e.vertices[1]; f.outer.push_back({e.id});
        }
        source.faces.push_back(f); return f.id;
      };
      const Id first_plane = add_plane({1,0,0},{0,1,0},2);
      const Id second_plane = add_plane({1,0,0},{0,0,1},3);
      const auto input = encode(source,{});
      std::vector<AnalyticFacePair> requests{
          {{flat,wall.id},options.charts},
          {{wall.id,wide_axial},{options.charts[1],options.charts[0]}},
          {{second_plane,first_plane},{}}};
      const auto all = build_analytic_graph_batch(source,requests,{},&error);
      require(all && all->cuts.size() == 3,"Mixed planar/curved collection failed: "+error);
      for (const auto &cut : all->cuts) {
        const Edge &e = *edge(all->model,cut.edge);
        for (const auto &arc : cut.uses) {
          const Surface &s = *surface(all->model,face(all->model,arc.face)->surface);
          require(arc.use.parameter_curve && check_parameter_curve(*curve(all->model,e.curve),
                  *arc.use.parameter_curve,s,e,arc.use.parameter_tolerance).status == ParameterCurveStatus::Verified,
                  "Unified graph retained an unchecked map");
        }
      }
      const auto bytes = encode(all->model,{});
      std::reverse(requests.begin(),requests.end());
      for (auto &pair : requests) { std::swap(pair.faces[0],pair.faces[1]); std::swap(pair.charts[0],pair.charts[1]); }
      const auto reversed = build_analytic_graph_batch(source,requests,{},&error);
      require(reversed && encode(reversed->model,{}) == bytes,
              "Unified graph allocation depends on pair/operand order: "+error);
      const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(reload && encode(reload->model,{}) == bytes,"Unified graph lost native persistence");
      auto duplicate = requests; duplicate.push_back(requests.back());
      std::swap(duplicate.back().faces[0],duplicate.back().faces[1]);
      std::swap(duplicate.back().charts[0],duplicate.back().charts[1]);
      require(!build_analytic_graph_batch(source,duplicate,{},&error),"Reversed duplicate pair was collected twice");
      PlanarQuadricBatchOptions cap; cap.max_cuts = 2;
      require(!build_analytic_graph_batch(source,requests,cap,&error),"Unified cut cap leaked partial results");
      auto unsupported = requests; unsupported.push_back({{wall.id,holed.id},options.charts});
      require(!build_analytic_graph_batch(source,unsupported,{},&error),"Unsupported curved pair was silently skipped");
      auto invalid = requests; invalid.push_back({{0,flat},{}});
      require(!build_analytic_graph_batch(source,invalid,{},&error),"Missing analytic face was accepted");
      std::vector<Coedge> cuts;
      for (const auto &cut : all->cuts) for (const auto &arc : cut.uses)
        if (arc.face == first_plane) cuts.push_back(arc.use);
      const auto pieces = split_face_regions(all->model,first_plane,cuts,{}, {},&error);
      require(pieces && pieces->faces.size() == 2,"Unified graph planar cut failed reconstruction: "+error);
      require(encode(source,{}) == input,"Unified pair collection modified its source");
      const std::vector<AnalyticFacePair> empty_requests{
          {{flat,second_plane},{}},{{distant,wall.id},options.charts}};
      const auto empty = build_analytic_graph_batch(source,empty_requests,{},&error);
      require(empty && empty->cuts.empty() && empty->vertices.empty() && encode(empty->model,{}) == input,
              "Empty mixed discovery changed the source: "+error);
    }
    auto line_limit = options; line_limit.max_map_segments = 1;
    require(!build_planar_cylinder_graph(cylinder_model,wide_axial,wall.id,line_limit,&error),
            "Generator mapping cap leaked a partial graph");
    Model tangent_model = cylinder_model;
    Face seam_wall = wall;
    seam_wall.id = tangent_model.next_id++;
    seam_wall.outer = rectangle(tangent_model, 0, .8, -2, 3);
    tangent_model.faces.push_back(seam_wall);
    auto seam_charts = options.charts;
    seam_charts[1].min[0] = 0;
    {
      const Id rim = seam_wall.outer.back().edge;
      const auto before = encode(tangent_model, {});
      const auto retained = section_planar_cylinder_generators(
          tangent_model, holed_axial.id, seam_wall.id, seam_charts[1]);
      require(retained.status == BoundaryPlaneStatus::Resolved,
              "Axial section could not clip the original cylinder seam: " + retained.message);
      size_t spans = 0;
      double length = 0;
      for (const auto &branch : retained.sections) {
        for (const auto &span : branch.segments) {
          require(span.source_edge == rim && span.start > span.end,
                  "Seam clipping lost the original reversed carrier parameters");
          length += 5 * (span.start - span.end);
          ++spans;
        }
      }
      require(spans == 2 && std::abs(length - 4.8) < 1e-10,
              "Axial section ignored the planar hole on the saved wall seam");
      auto seam_options = options;
      seam_options.charts = seam_charts;
      const auto graph = build_planar_cylinder_graph(
          tangent_model, holed_axial.id, seam_wall.id, seam_options, &error);
      require(graph && graph->cuts.size() == 2 && encode(tangent_model, {}) == before,
              "Saved seam clipping did not publish the existing cuts: " + error);
      for (const auto &cut : graph->cuts) {
        require(std::ranges::any_of(cut.uses, [&](const auto &use) {
                  return use.face == seam_wall.id && use.source_boundary;
                }),
                "Saved seam graph replaced its original wall coedge");
      }
    }
    require(!build_planar_cylinder_graph_batch(tangent_model,
        std::vector<PlanarCylinderFacePair>{{wide_axial,wall.id,options.charts},
          {tangent_generator,seam_wall.id,seam_charts}}, {},&error),
            "An unresolved tangent on a chart seam leaked an earlier graph");
    const auto shared_root = section_planar_cylinder_generators(
        cylinder_model, axial, wall.id, options.charts[1]);
    const auto shared_endpoint = std::ranges::find(
        shared_root.events, Vec3{1, 0, 3}, &IntersectionEvent::position);
    require(shared_root.status == BoundaryPlaneStatus::Resolved &&
                shared_endpoint != shared_root.events.end() && !shared_endpoint->vertex &&
                shared_endpoint->attachments.size() == 2 &&
                std::ranges::any_of(shared_endpoint->attachments, [&](const auto &attachment) {
                  return attachment.edge == face(cylinder_model, axial)->outer[2].edge;
                }) &&
                std::ranges::any_of(shared_endpoint->attachments, [&](const auto &attachment) {
                  return attachment.edge == wall.outer[2].edge;
                }),
            "Exact coincidence of two interior roots did not retain both original borders");
    Model near_model = cylinder_model;
    const Id near_axial = plane_face(near_model, {}, {1, 0, 0}, {0, 0, 1}, std::nextafter(3., 4.));
    const auto ambiguity = section_planar_cylinder_generators(
        near_model, near_axial, wall.id, options.charts[1]);
    require(ambiguity.status == BoundaryPlaneStatus::Unresolved && ambiguity.events.empty() && ambiguity.sections.empty(),
            "Distinct generator roots one representable step apart were welded");
    BoundaryPlaneOptions generator_limit; generator_limit.max_events = 5;
    const auto generator_limited = section_planar_cylinder_generators(cylinder_model,wide_axial,wall.id,options.charts[1],generator_limit);
    require(generator_limited.status == BoundaryPlaneStatus::Limit && generator_limited.events.empty() &&
            generator_limited.sections.empty(),"Combined generator border budget leaked partial results");
    const auto interval_limited = section_planar_cylinder_generators(cylinder_model,wide_axial,wall.id,options.charts[1],{},1);
    require(interval_limited.status == BoundaryPlaneStatus::Limit && interval_limited.events.empty() &&
            interval_limited.sections.empty(),"Shared generator interval budget leaked partial results");
    const auto tangent_lines = section_planar_cylinder_generators(cylinder_model,tangent_generator,wall.id,options.charts[1]);
    require(tangent_lines.status == BoundaryPlaneStatus::Resolved &&
                tangent_lines.sections.size() == 1 &&
                tangent_lines.sections.front().segments.size() == 1,
            "A proved tangent generator did not retain its bounded wall interval: " +
                tangent_lines.message);
    const auto &tangent_section = tangent_lines.sections.front();
    const auto &tangent_span = tangent_section.segments.front();
    require(evaluate(tangent_section.curve, tangent_span.start) == Vec3{1, 0, -2} &&
                evaluate(tangent_section.curve, tangent_span.end) == Vec3{1, 0, 3},
            "The tangent generator retained the wrong endpoints");
    check_line_graph(cylinder_model, tangent_generator, wall.id, 1);
    check_line_graph(cylinder_model, tangent_generator, holed.id, 2);

    Face tangent_disk = *face(tangent_model, tangent_generator);
    tangent_disk.id = tangent_model.next_id++;
    const Curve rim{0, CurveKind::Conic, {1, 0, .5}, {0, 2.5, 0}, {0, 0, 2.5}};
    tangent_disk.outer = append_loop(
        tangent_model, {rim, rim}, {{0, std::numbers::pi}, {std::numbers::pi, 2 * std::numbers::pi}}, {});
    tangent_model.faces.push_back(tangent_disk);
    const auto tangent_input = encode(tangent_model, {});
    const auto paired_tangent = section_planar_cylinder_generators(
        tangent_model, tangent_disk.id, wall.id, options.charts[1]);
    require(paired_tangent.status == BoundaryPlaneStatus::Resolved &&
                paired_tangent.events.size() == 2 &&
                paired_tangent.events[0].attachments.size() == 2 &&
                paired_tangent.events[1].attachments.size() == 2,
            "A tangent interval lost one of its independently proved conic border attachments: " +
                paired_tangent.message);
    check_line_graph(tangent_model, tangent_disk.id, wall.id, 1);
    require(encode(tangent_model, {}) == tangent_input, "Tangent clipping changed source geometry");
    const auto no_generators = section_planar_cylinder_generators(cylinder_model,distant,wall.id,options.charts[1]);
    require(no_generators.status == BoundaryPlaneStatus::Resolved && no_generators.events.empty() && no_generators.sections.empty(),
            "Separated axial supports failed bounded validation: "+no_generators.message);
    auto missing_generator_maps = cylinder_model;
    for (auto &f : missing_generator_maps.faces) if (f.id == wall.id) f.outer.front().parameter_curve.reset();
    const auto missing_generator = section_planar_cylinder_generators(missing_generator_maps,wide_axial,wall.id,options.charts[1]);
    require(missing_generator.status == BoundaryPlaneStatus::Unresolved && missing_generator.events.empty() && missing_generator.sections.empty(),
            "Missing generator chart maps produced partial cuts");
    auto generator_shear = cylinder_model;
    const auto shear_generator = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    for (auto &v : generator_shear.vertices) v.position = shear_generator(v.position);
    for (auto &c : generator_shear.curves) { c.origin = shear_generator(c.origin); c.u = shear_generator(c.u); c.v = shear_generator(c.v); c.w = shear_generator(c.w); }
    for (auto &s : generator_shear.surfaces) { s.origin = shear_generator(s.origin); s.u = shear_generator(s.u); s.v = shear_generator(s.v); s.w = shear_generator(s.w); }
    check_generators(generator_shear,wide_axial,wall.id,1,5);
    check_generators(generator_shear,holed_axial.id,holed.id,3,4.6);
    check_line_graph(generator_shear,wide_axial,wall.id,1);
    check_line_graph(generator_shear,holed_axial.id,holed.id,3);
    check_reparameterized_lines(check_line_graph(generator_shear,holed_axial.id,holed.id,3));
    check_joined_lines(generator_shear);
    check_conic_zero_join(generator_shear);
    const auto sheared_mixed = build_planar_cylinder_graph_batch(generator_shear,mixed_lines,{},&error);
    require(bool(sheared_mixed),"Sheared mixed generator graph failed: "+error);
    const auto sheared_crossings = discover_cylindrical_cut_crossings(*sheared_mixed);
    require(sheared_crossings.status == QuadricCutCrossings::Status::Resolved && sheared_crossings.events.size() == 1,
            "Shear changed generator/Conic junction: "+sheared_crossings.message);
    check_regions(*sheared_mixed,sheared_crossings,4);

    require(encode(cylinder_model,{}) == input,"Generator clipping modified native source geometry");
    const auto unsupported = section_planar_cylinder_faces(cylinder_model,axial,wall.id);
    require(unsupported.status == BoundaryPlaneStatus::Unresolved && unsupported.events.empty(),
            "Axial cylinder generator sections were silently dropped");
    const auto empty = build_planar_cylinder_graph(cylinder_model,distant,wall.id,options,&error);
    require(empty && empty->cuts.empty() && encode(empty->model,{}) == input,
            "Separated cylinder supports changed source geometry: "+error);
    auto limited = options; limited.max_map_segments = 1;
    require(!build_planar_cylinder_graph(cylinder_model,tilted,wall.id,limited,&error),
            "Cylinder fitting limit returned a partial graph");
    auto wrap = options; wrap.charts[1] = {{0,-2.1},{2*std::numbers::pi,3.1}};
    require(!build_planar_cylinder_graph(cylinder_model,tilted,wall.id,wrap,&error),
            "Cylinder full wrap was accepted without stitching");
    require(!build_planar_sphere_graph(cylinder_model,flat,wall.id,options,&error),
            "Sphere entry point silently accepted a cylinder face");
    std::reverse(pairs.begin(),pairs.end());
    const auto reversed = build_planar_cylinder_graph_batch(cylinder_model,pairs,{},&error);
    require(reversed && encode(reversed->model,{}) == encode(triple->model,{}) &&
            encode(cylinder_model,{}) == input,"Cylinder batch lost determinism or mutated source");
    auto affine = cylinder_model;
    auto direction = [](Vec3 p) { return Vec3{-2*p.x+.25*p.y,1.5*p.y,p.z+.125*p.x}; };
    auto position = [&](Vec3 p) { return direction(p)+Vec3{3,-2,4}; };
    for (auto &v : affine.vertices) v.position = position(v.position);
    for (auto &c : affine.curves) {
      c.origin = position(c.origin); c.u = direction(c.u); c.v = direction(c.v); c.w = direction(c.w);
    }
    for (auto &s : affine.surfaces) {
      s.origin = position(s.origin); s.u = direction(s.u); s.v = direction(s.v); s.w = direction(s.w);
    }
    const auto affine_section = section_planar_cylinder_faces(affine,flat,holed.id);
    double affine_extent = 0;
    for (const auto &span : affine_section.segments) affine_extent += span.end-span.start;
    require(affine_section.status == BoundaryPlaneStatus::Resolved &&
            affine_section.segments.size() == 2 && std::abs(affine_extent-1.2) < 1e-12,
            "Affine/reflected cylinder hole clipping changed parameter extent: "+affine_section.message);
    const auto affine_graph = build_planar_cylinder_graph(affine,tilted,wall.id,options,&error);
    require(affine_graph && affine_graph->cuts.size() == 1 &&
            curve(affine_graph->model,edge(affine_graph->model,affine_graph->cuts[0].edge)->curve)->kind == CurveKind::Conic,
            "Affine oblique cylinder lost native conic/map construction: "+error);


    // One transaction must handle different curved kinds without separately
    // allocating models whose native IDs could collide during a later merge.
    Surface round = sphere(); round.id = cylinder_model.next_id++;
    round.origin = {10,0,0}; cylinder_model.surfaces.push_back(round);
    constexpr double a = -.8, b = .8, low = -.4, high = .4;
    std::vector<Curve> spatial{
        {0,CurveKind::Conic,{10,0,std::sin(low)},{std::cos(low),0,0},{0,std::cos(low),0}},
        {0,CurveKind::Conic,{10,0,0},{std::cos(b),std::sin(b),0},{0,0,1}},
        {0,CurveKind::Conic,{10,0,std::sin(high)},{std::cos(high),0,0},{0,std::cos(high),0}},
        {0,CurveKind::Conic,{10,0,0},{std::cos(a),std::sin(a),0},{0,0,1}}};
    Face round_patch; round_patch.id = cylinder_model.next_id++; round_patch.surface = round.id;
    round_patch.outer = append_loop(cylinder_model,spatial,{{a,b},{low,high},{b,a},{high,low}},
        {{0,CurveKind::Line,{0,low,0},{1,0,0}},
         {0,CurveKind::Line,{b,0,0},{0,1,0}},
         {0,CurveKind::Line,{0,high,0},{1,0,0}},
         {0,CurveKind::Line,{a,0,0},{0,1,0}}});
    cylinder_model.faces.push_back(round_patch);
    const Id round_plane = plane_face(cylinder_model, {10,0,0},{1,0,0},{0,1,0});
    const std::array<SurfaceDomain,2> round_charts{
        SurfaceDomain{{-3,-3},{3,3}},SurfaceDomain{{-.9,-.5},{.9,.5}}};
    std::vector<PlanarQuadricFacePair> mixed_pairs{
        {flat,wall.id,options.charts},{round_plane,round_patch.id,round_charts}};
    const auto mixed_input = encode(cylinder_model,{});
    const auto mixed = build_planar_quadric_graph_batch(cylinder_model,mixed_pairs,{},&error);
    require(mixed && mixed->cuts.size() == 2 && mixed->partitions.size() == 4,
            "Mixed curved batch lost a surface or boundary partition: "+error);
    for (Id source_face : {wall.id,round_patch.id}) {
      std::vector<Coedge> uses;
      for (const auto &cut : mixed->cuts)
        for (const auto &use : cut.uses) if (use.face == source_face) uses.push_back(use.use);
      require(uses.size() == 1,"Mixed batch lost paired curved-face incidence");
      const auto pieces = split_face_regions(mixed->model,source_face,uses,
          source_face == wall.id ? options.charts[1] : round_charts[1],{},&error);
      require(pieces && pieces->faces.size() == 2,
              "Mixed curved graph could not reconstruct each source surface: "+error);
    }
    const auto mixed_bytes = encode(mixed->model,{});
    std::vector<AnalyticFacePair> unified_curves;
    for (const auto &pair : mixed_pairs)
      unified_curves.push_back({{pair.quadric_face,pair.plane_face},{pair.charts[1],pair.charts[0]}});
    const auto unified_mixed = build_analytic_graph_batch(cylinder_model,unified_curves,{},&error);
    require(unified_mixed && encode(unified_mixed->model,{}) == mixed_bytes,
            "Unified collection changed existing Sphere/Cylinder allocation: "+error);
    const auto mixed_reload = decode(mixed_bytes.data(),mixed_bytes.size(),&error);
    require(mixed_reload && encode(mixed_reload->model,{}) == mixed_bytes,
            "Mixed surface maps failed persistence: "+error);
    std::reverse(mixed_pairs.begin(),mixed_pairs.end());
    const auto mixed_reversed = build_planar_quadric_graph_batch(cylinder_model,mixed_pairs,{},&error);
    require(mixed_reversed && encode(mixed_reversed->model,{}) == mixed_bytes,
            "Mixed batch allocation depends on surface request order");
    PlanarQuadricBatchOptions mixed_limit; mixed_limit.max_cuts = 1;
    require(!build_planar_quadric_graph_batch(cylinder_model,mixed_pairs,mixed_limit,&error),
            "Mixed batch published a partial result after aggregate cut exhaustion");
    mixed_limit = {}; mixed_limit.discovery.max_events = 3;
    require(!build_planar_quadric_graph_batch(cylinder_model,mixed_pairs,mixed_limit,&error),
            "Mixed surface event budget was reset per kind");
    auto bad_mixed = mixed_pairs; bad_mixed[0].charts[1] = options.charts[1];
    require(!build_planar_quadric_graph_batch(cylinder_model,bad_mixed,{},&error),
            "Sphere chart accepted unrestricted cylinder axial bounds");
    bad_mixed = mixed_pairs; bad_mixed[0].quadric_face = round_plane;
    require(!build_planar_quadric_graph_batch(cylinder_model,bad_mixed,{},&error),
            "Mixed batch silently skipped an unsupported curved support");
    bad_mixed = mixed_pairs; bad_mixed.push_back(mixed_pairs[0]);
    require(!build_planar_quadric_graph_batch(cylinder_model,bad_mixed,{},&error),
            "Mixed batch accepted a repeated pair");
    const auto typed_round = build_planar_sphere_graph_batch(cylinder_model,
        std::vector<PlanarSphereFacePair>{{round_plane,round_patch.id,round_charts}},{},&error);
    const auto generic_round = build_planar_quadric_graph_batch(cylinder_model,
        std::vector<PlanarQuadricFacePair>{{round_plane,round_patch.id,round_charts}},{},&error);
    require(typed_round && generic_round &&
            encode(typed_round->model,{}) == encode(generic_round->model,{}) &&
            encode(cylinder_model,{}) == mixed_input,
            "Mixed collector changed typed allocation or mutated source");


    const Id round_tilted = plane_face(cylinder_model, {10,0,0},{1,0,0},{0,1,.25});
    mixed_pairs.push_back({tilted,wall.id,options.charts});
    mixed_pairs.push_back({round_tilted,round_patch.id,round_charts});
    const auto crossing_input = encode(cylinder_model,{});
    const auto mixed_crossing_graph = build_planar_quadric_graph_batch(
        cylinder_model,mixed_pairs,{},&error);
    require(mixed_crossing_graph && mixed_crossing_graph->cuts.size() == 4,
            "Mixed crossing fixture failed: "+error);
    const auto all_crossings = discover_quadric_cut_crossings(*mixed_crossing_graph);
    require(all_crossings.status == QuadricCutCrossings::Status::Resolved &&
            all_crossings.events.size() == 2 && all_crossings.compared_pairs == 2 &&
            length(all_crossings.events[0].position-Vec3{1,0,0}) < 1e-9 &&
            length(all_crossings.events[1].position-Vec3{11,0,0}) < 1e-9,
            "One crossing request did not cover both curved kinds: "+all_crossings.message);
    require(discover_cylindrical_cut_crossings(*mixed_crossing_graph).events.size() == 1 &&
            discover_spherical_cut_crossings(*mixed_crossing_graph).events.size() == 1,
            "Typed crossing entry points changed their surface scope");
    const auto mixed_partition = partition_intersection_graph(
        *mixed_crossing_graph,all_crossings.events,1e-9,&error);
    require(mixed_partition && mixed_partition->graph.cuts.size() == 8 &&
            mixed_partition->graph.vertices.size() == 2,
            "Mixed crossings lost junctions or native edge fragments: "+error);
    for (Id source_face : {wall.id,round_patch.id}) {
      std::vector<Coedge> uses;
      for (const auto &cut : mixed_partition->graph.cuts)
        for (const auto &use : cut.uses) if (use.face == source_face) uses.push_back(use.use);
      const auto pieces = split_face_regions(mixed_partition->graph.model,source_face,uses,
          source_face == wall.id ? options.charts[1] : round_charts[1],{},&error);
      require(pieces && pieces->faces.size() == 4,
              "Mixed crossings failed four-region reconstruction on each curved kind: "+error);
      for (const auto &cut : uses) {
        std::vector<bool> directions;
        for (Id id : pieces->faces)
          for (const auto &use : face(pieces->model,id)->outer)
            if (use.edge == cut.edge) directions.push_back(use.reversed);
        require(directions.size() == 2 && directions[0] != directions[1],
                "Mixed cut fragment lost opposite neighbour traversal");
      }
      const auto bytes = encode(pieces->model,{});
      const auto reloaded = decode(bytes.data(),bytes.size(),&error);
      require(reloaded && encode(reloaded->model,{}) == bytes,
              "Mixed crossing face pieces failed persistence");
    }
    const std::vector<IntersectionFaceRegionRequest> incomplete_curved_requests{
        {flat},{tilted},{round_plane},{round_tilted},
        {wall.id,options.charts[1]},{round_patch.id,round_charts[1]}};
    require(!resolve_analytic_cut_faces(*mixed_crossing_graph,incomplete_curved_requests,{},&error) &&
            error.starts_with("Analytic face reconstruction:"),
            "Atomic curved pipeline did not reject planar slits at final reconstruction: "+error);
    auto reordered_graph = *mixed_crossing_graph;
    std::reverse(reordered_graph.cuts.begin(),reordered_graph.cuts.end());
    const auto reordered_crossings = discover_quadric_cut_crossings(reordered_graph);
    require(reordered_crossings.status == QuadricCutCrossings::Status::Resolved &&
            reordered_crossings.events.size() == all_crossings.events.size(),
            "Reordered mixed cuts changed crossing discovery");
    for (size_t i = 0; i < all_crossings.events.size(); ++i) {
      const auto &expected = all_crossings.events[i], &actual = reordered_crossings.events[i];
      require(actual.id == expected.id && actual.position == expected.position &&
              actual.attachments.size() == expected.attachments.size(),
              "Mixed crossing event identities depend on record order");
      for (size_t j = 0; j < expected.attachments.size(); ++j)
        require(actual.attachments[j].edge == expected.attachments[j].edge &&
                actual.attachments[j].parameter == expected.attachments[j].parameter,
                "Mixed crossing native attachments depend on record order");
    }
    PlanarCutCrossingOptions crossing_cap; crossing_cap.max_events = 1;
    auto capped_crossings = discover_quadric_cut_crossings(*mixed_crossing_graph,crossing_cap);
    require(capped_crossings.status == QuadricCutCrossings::Status::Limit &&
            capped_crossings.events.empty() && capped_crossings.compared_pairs == 2,
            "Mixed crossing event budget reset per kind or returned partial events");
    crossing_cap = {}; crossing_cap.max_pairs = 1;
    capped_crossings = discover_quadric_cut_crossings(*mixed_crossing_graph,crossing_cap);
    require(capped_crossings.status == QuadricCutCrossings::Status::Limit &&
            capped_crossings.events.empty(),"Mixed crossing pair cap returned earlier events");
    const auto partition_bytes = encode(mixed_partition->graph.model,{});
    require(encode(cylinder_model,{}) == crossing_input && !partition_bytes.empty(),
            "Mixed crossing discovery/partition mutated its source");

    // A later unresolved sphere junction must also discard the earlier cylinder
    // event, instead of leaking a partially resolved mixed graph to its caller.
    const Id near_round_plane = plane_face(cylinder_model, {10,0,1e-10},{1,0,0},{0,1,-.5});
    mixed_pairs.push_back({near_round_plane,round_patch.id,round_charts});
    const auto near_graph = build_planar_quadric_graph_batch(cylinder_model,mixed_pairs,{},&error);
    require(bool(near_graph),"Mixed late-contact fixture failed: "+error);
    const auto near_crossings = discover_quadric_cut_crossings(*near_graph);
    require(near_crossings.status == QuadricCutCrossings::Status::Unresolved &&
            near_crossings.events.empty() && near_crossings.compared_pairs >= 3,
            "Later unresolved curved contact leaked earlier mixed-surface events");

  }
  const double pi = std::numbers::pi;
  const Edge whole{0,0,{},0,2*pi};
  Surface s = sphere();
  Curve equator{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  require(curve_on_quadric(equator,whole,s),"Sphere equator rejected");
  Curve latitude{0,CurveKind::Conic,{0,0,.6},{.8,0,0},{0,.8,0}};
  require(curve_on_quadric(latitude,whole,s),"Small spherical circle rejected");
  // The old five-point check accepted this ellipse: all four cardinal points lie
  // on the unit sphere, but the squared radius at pi/4 is 1.6.
  Curve sheared = equator;
  sheared.v = {.6,.8,0};
  for (double t : {0.,pi/2,pi,3*pi/2,2*pi})
    require(std::abs(length(evaluate(sheared,t))-1) < 1e-14,
            "Aliasing regression does not match the old sample pattern");
  require(std::abs(dot(evaluate(sheared,pi/4),evaluate(sheared,pi/4))-1.6) < 1e-14,
          "Aliasing regression has wrong independently known radius");
  require(!curve_on_quadric(sheared,whole,s),"Off-surface conic passed between sample points");
  const Curve quarter{0,CurveKind::RationalQuadratic,{1,0,0},{1,1,0},{0,1,0},
                      {1,std::sqrt(.5),1}};
  const Edge unit{0,0,{},0,1};
  require(curve_on_quadric(quarter,unit,s),"Exact rational spherical arc rejected");
  Curve scaled_weights = quarter;
  scaled_weights.w = scaled_weights.w*1e250;
  require(curve_on_quadric(scaled_weights,unit,s),"Common rational weight scaling changed membership");
  Curve off = quarter;
  off.u.x += .01;
  require(!curve_on_quadric(off,unit,s),"Off-surface rational arc accepted");
  require(!curve_on_quadric(quarter,{0,0,{},-1,1},s),
          "Rational denominator outside certified domain was accepted");
  Surface cylinder = s;
  cylinder.kind = SurfaceKind::Cylinder;
  Curve generator{0,CurveKind::Cubic,{1,0,0},{0,0,2},{0,0,-3},{0,0,4}};
  require(curve_on_quadric(generator,{0,0,{},-7,11},cylinder),
          "Polynomial axial cylinder trim rejected");
  generator.v.x = .001;
  require(!curve_on_quadric(generator,{0,0,{},-7,11},cylinder),
          "Polynomial off-cylinder trim accepted");
  require(!curve_on_quadric(*line({1,0,0},{1,1,0}),unit,s),
          "Sphere tangent line mistaken for a support curve");
  // A cylinder's axis direction is unconstrained by its radial equation.
  Curve oblique = equator;
  oblique.origin.z = 123; oblique.u.z = 5; oblique.v.z = -7;
  require(curve_on_quadric(oblique,whole,cylinder),"Oblique cylindrical section rejected");
  // Affine frames include shear, reflection, translation and nonuniform scale.
  Surface affine = s;
  affine.origin = {17,-4,9}; affine.u = {-2,.3,0};
  affine.v = {1,3,.2}; affine.w = {.1,0,.7};
  auto direction = [&](Vec3 p) { return affine.u*p.x+affine.v*p.y+affine.w*p.z; };
  Curve affine_latitude = latitude;
  affine_latitude.origin = affine.origin+direction(latitude.origin);
  affine_latitude.u = direction(latitude.u); affine_latitude.v = direction(latitude.v);
  require(curve_on_quadric(affine_latitude,whole,affine),"Affine sphere membership changed");
  affine_latitude.v = affine_latitude.v*1.01;
  require(!curve_on_quadric(affine_latitude,whole,affine),"Affine off-surface trim accepted");
  require(!curve_on_quadric(equator,whole,s,0) &&
          !curve_on_quadric(equator,whole,s,std::numeric_limits<double>::quiet_NaN()),
          "Invalid residual policy accepted");
  Surface singular = s;
  singular.w = singular.u;
  require(!curve_on_quadric(equator,whole,singular),"Singular support frame accepted");
  RationalBSplineCurve nurbs_circle{
      2,{0,0,0,1,1,2,2,3,3,4,4,4},
      {{1,0,0},{1,1,0},{0,1,0},{-1,1,0},{-1,0,0},
       {-1,-1,0},{0,-1,0},{1,-1,0},{1,0,0}},
      {1,std::sqrt(.5),1,std::sqrt(.5),1,std::sqrt(.5),1,std::sqrt(.5),1}};
  const Curve stored_circle = *bspline_curve(nurbs_circle);
  require(curve_on_quadric(stored_circle,{0,0,{},0,4},s),
          "Multi-span rational NURBS circle rejected on sphere");
  nurbs_circle.poles[3].x -= .01;
  require(!curve_on_quadric(*bspline_curve(nurbs_circle),{0,0,{},0,4},s),
          "Off-surface NURBS span passed support validation");
  // Simple interior knots require Bezier extraction; unequal positive weights
  // still describe a curve on this cylinder generator.
  RationalBSplineCurve axial{2,{0,0,0,1,2,2,2},
      {{1,0,0},{1,0,1},{1,0,3},{1,0,4}},{1,.5,.3,1}};
  require(curve_on_quadric(*bspline_curve(axial),{0,0,{},0,2},cylinder),
          "NURBS knot insertion changed quadric membership");
  axial.poles[2].x += .01;
  require(!curve_on_quadric(*bspline_curve(axial),{0,0,{},0,2},cylinder),
          "Off-cylinder interior spline span accepted after extraction");
  RationalBSplineCurve unclamped{2,{-2,-1,0,1,2,3,4},
      {{1,0,0},{1,0,1},{1,0,3},{1,0,4}},{1,1,1,1}};
  require(!curve_on_quadric(*bspline_curve(unclamped),{0,0,{},0,2},cylinder),
          "Unclamped spline extraction was silently assumed");

  // General source faces can carry a complete outer circle and a latitude hole.
  Model model;
  Selection selection;
  std::string error;
  require(append_curve(model,equator,0,2*pi,0,0,true,&selection,&error),error);
  const Id outer = model.edges.back().id;
  require(append_curve(model,latitude,0,2*pi,0,0,true,&selection,&error),error);
  const Id inner = model.edges.back().id;
  s.id = model.next_id++;
  model.surfaces.push_back(s);
  Face face;
  face.id = model.next_id++; face.surface = s.id;
  face.outer = {{outer,false}}; face.holes = {{{inner,true}}};
  model.faces.push_back(face);
  require(validate_source(model,&error),error);
  require(!validate(model),"Legacy display gate accepted arbitrary sphere trim layout");
  const auto bytes = encode(model,{});
  const auto split = partition_edges(model,std::vector<EdgeSplitPoint>{
      {outer,.2},{outer,1.2},{outer,2.2},{outer,3.2},{outer,4.2},{inner,1},{inner,4}},&error);
  require(bool(split),error);
  require(split->model.faces[0].outer.size() == 6 && split->model.faces[0].holes[0].size() == 3,
          "General spherical trim subdivision retained a fixed edge-count restriction");
  const Id split_edge = split->partitions[0].edges[0];
  const auto again = partition_edges(split->model,
      std::vector<EdgeSplitPoint>{{split_edge,.1}},&error);
  require(bool(again),"Repeated spherical boundary partition failed: "+error);
  const auto stored = encode(again->model,{});
  const auto restored = decode(stored.data(),stored.size(),&error);
  require(bool(restored) && encode(restored->model,{}) == stored,
          "General spherical trim topology did not survive storage");
  require(encode(model,{}) == bytes,"Sphere subdivision mutated the source");
  Model bad = model;
  bad.curves[0].v = sheared.v;
  // Endpoints still agree, and source topology is unchanged.
  require(!validate_source(bad),"Source validator still accepts the aliased off-surface ellipse");
  Model spline_face;
  require(append_curve(spline_face,stored_circle,0,4,0,0,true,&selection,&error),error);
  Surface spline_support = s;
  spline_support.id = spline_face.next_id++;
  spline_face.surfaces.push_back(spline_support);
  Face spline_boundary;
  spline_boundary.id = spline_face.next_id++; spline_boundary.surface = spline_support.id;
  spline_boundary.outer = {{spline_face.edges[0].id,false}};
  spline_face.faces.push_back(spline_boundary);
  require(validate_source(spline_face,&error),error);
  require(!validate(spline_face),"Legacy editing accepted stored curved spline trims");
  const auto spline_split = partition_edges(spline_face,std::vector<EdgeSplitPoint>{
      {spline_face.edges[0].id,.3},{spline_face.edges[0].id,1.7}},&error);
  require(bool(spline_split),"Spherical NURBS trim partition failed: "+error);
  const auto spline_bytes = encode(spline_split->model,{});
  const auto spline_restored = decode(spline_bytes.data(),spline_bytes.size(),&error);
  require(bool(spline_restored) && encode(spline_restored->model,{}) == spline_bytes,
          "Spherical NURBS trim did not survive native storage");
  std::cout << "Native quadric boundary validation tests passed\n";
}
