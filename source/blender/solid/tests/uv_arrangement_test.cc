/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_uv_arrangement.hh"
#include "SOL_spline.hh"
#include "SOL_parametric.hh"
#include "planar_projection.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <numbers>

using namespace blender::solid;
namespace {
void require(bool value, const char *message)
{
  if (!value) { std::cerr << message << '\n'; std::exit(1); }
}
UVArc line_arc(Id id, const UVVertex &a, const UVVertex &b)
{
  Curve c;
  c.origin = {a.position[0], a.position[1], 0};
  c.u = {b.position[0] - a.position[0], b.position[1] - a.position[1], 0};
  return {id, c, 0, 1, a.id, b.id};
}
void all_occurrences(const UVArrangement &r, const std::vector<UVArc> &arcs)
{
  require(r.status == UVArrangementStatus::Success, "UV boundary traversal failed");
  std::map<std::pair<Id, bool>, int> counts;
  for (const auto &loop : r.cycles) {
    require(!loop.empty(), "UV arrangement emitted an empty cycle");
    for (const auto &use : loop) ++counts[{use.arc, use.reversed}];
  }
  require(counts.size() == 2 * arcs.size(), "UV arrangement invented or dropped arc occurrences");
  for (const auto &arc : arcs)
    require(counts[{arc.id, false}] == 1 && counts[{arc.id, true}] == 1,
            "UV arrangement did not preserve both sides of an arc exactly once");
}
void check_tangent_fans()
{
  for (bool affine : {false,true}) {
    const double pi = std::numbers::pi;
    auto point = [&](Vec3 p) { return affine ? Vec3{3+2*p.x+.25*p.y,-2+.5*p.x-1.5*p.y,0} : p; };
    auto direction = [&](Vec3 p) { return affine ? Vec3{2*p.x+.25*p.y,.5*p.x-1.5*p.y,0} : p; };
    const Vec3 common = point({1,0,0}),left = point({-1,0,0}),right = point({3,0,0});
    const std::vector<UVVertex> points{{1,{common.x,common.y}},{2,{left.x,left.y}},{3,{right.x,right.y}}};
    const Curve a{0,CurveKind::Conic,point({}),direction({1,0,0}),direction({0,1,0})};
    const Curve b{0,CurveKind::Conic,point({2,0,0}),direction({1,0,0}),direction({0,1,0})};
    const std::vector<UVArc> original{{10,a,0,pi,1,2},{11,a,pi,2*pi,2,1},
                                      {12,b,0,pi,3,1},{13,b,pi,2*pi,1,3}};
    for (bool descending : {false,true}) {
      auto arcs = original;
      if (descending) for (auto &arc : arcs) {
        std::swap(arc.start,arc.end); std::swap(arc.first,arc.last);
      }
      const auto graph = build_uv_cycles(points,arcs);
      all_occurrences(graph,arcs);
      std::vector<size_t> counts;
      for (const auto &cycle : graph.cycles) counts.push_back(cycle.size());
      std::sort(counts.begin(),counts.end());
      require(counts == std::vector<size_t>{2,2,4},
              "A proved tangent fan crossed between two separate ellipse interiors");
      std::reverse(arcs.begin(),arcs.end());
      const auto reordered = build_uv_cycles(points,arcs);
      all_occurrences(reordered,arcs);
      std::vector<size_t> reordered_counts;
      for (const auto &cycle : reordered.cycles) reordered_counts.push_back(cycle.size());
      std::sort(reordered_counts.begin(),reordered_counts.end());
      require(reordered_counts == counts,"Tangent fan depends on native arc input order");
    }
    // Exact native phase/point proofs are required. Positional tolerance alone
    // must not authorize ordering two nearby outgoing tangents.
    auto nearby = original; nearby[0].start = std::nextafter(0.,1.);
    const auto unproved = build_uv_cycles(points,nearby);
    require(unproved.status == UVArrangementStatus::Uncertain && unproved.cycles.empty(),
            "A nearby non-cardinal phase acquired an invented tangent identity");
    auto displaced = original;
    displaced[2].curve.origin.x = std::nextafter(displaced[2].curve.origin.x,INFINITY);
    displaced[3].curve.origin.x = displaced[2].curve.origin.x;
    const auto separate = build_uv_cycles(points,displaced);
    require(separate.status == UVArrangementStatus::Uncertain && separate.cycles.empty(),
            "Nearby independent ellipse points were ordered as one exact tangent fan");
    // A straight tangent has zero curvature. Its two slits belong to the
    // exterior, including the outgoing fan across the angular +/-pi seam.
    std::vector<UVVertex> tangent_points;
    for (Vec3 p : {Vec3{0,1,0},Vec3{0,-1,0},Vec3{-2,1,0},Vec3{2,1,0}}) {
      const Vec3 v = point(p); tangent_points.push_back({Id(tangent_points.size()+1),{v.x,v.y}});
    }
    std::vector<UVArc> tangent_arcs{{20,a,pi/2,3*pi/2,1,2},{21,a,-pi/2,pi/2,2,1},
        line_arc(22,tangent_points[0],tangent_points[2]),line_arc(23,tangent_points[0],tangent_points[3])};
    const auto tangent_graph = build_uv_cycles(tangent_points,tangent_arcs);
    all_occurrences(tangent_graph,tangent_arcs);
    std::vector<size_t> sizes;
    for (const auto &cycle : tangent_graph.cycles) sizes.push_back(cycle.size());
    std::sort(sizes.begin(),sizes.end());
    require(sizes == std::vector<size_t>{2,6},
            "Straight tangent slits crossed into the ellipse interior");

    auto rounded = tangent_arcs;
    rounded[3].curve.origin = point({-2, 1, 0});
    rounded[3].curve.u = direction({4, 0, 0});
    rounded[3].start = std::nextafter(.5, 1.);
    const auto rounded_graph = build_uv_cycles(tangent_points, rounded);
    all_occurrences(rounded_graph, rounded);
    sizes.clear();
    for (const auto &cycle : rounded_graph.cycles) sizes.push_back(cycle.size());
    std::sort(sizes.begin(), sizes.end());
    require(sizes == std::vector<size_t>{2, 6},
            "Adjacent line parameter changed the order of an exact conic tangency");
    rounded[3].curve.origin.y = std::nextafter(rounded[3].curve.origin.y, INFINITY);
    const auto off_tangent = build_uv_cycles(tangent_points, rounded);
    require(off_tangent.status == UVArrangementStatus::Uncertain && off_tangent.cycles.empty(),
            "A nearby parallel line was mistaken for an exact tangent");
  }
}

void check_clamped_spline_tangent()
{
  const std::vector<UVVertex> points{{1, {0, 0}}, {2, {3, 0}}, {3, {3, 1}},
                                     {4, {3, 3}}, {5, {0, 3}}};
  std::vector<UVArc> arcs;
  for (size_t i = 0; i < points.size(); ++i) {
    arcs.push_back(line_arc(10 + i, points[i], points[(i + 1) % points.size()]));
  }
  // A multi-span rational spline follows the bottom edge to third order,
  // then bends into the rectangle and divides its interior in two.
  RationalBSplineCurve spline{3,
                              {0, 0, 0, 0, .5, 1, 1, 1, 1},
                              {{0, 0, 0}, {.75, 0, 0}, {1.5, 0, 0}, {2.25, .5, 0}, {3, 1, 0}},
                              {1, 2, 1, 2, 1}};
  for (const bool reverse : {false, true}) {
    if (reverse) {
      std::reverse(spline.poles.begin(), spline.poles.end());
      std::reverse(spline.weights.begin(), spline.weights.end());
    }
    const auto curve = bspline_curve(spline);
    require(bool(curve), "Clamped spline tangent fixture failed");
    auto edges = arcs;
    edges.push_back({15, *curve, 0, 1, reverse ? Id(3) : Id(1), reverse ? Id(1) : Id(3)});
    if (reverse) {
      std::reverse(edges.begin(), edges.end());
    }
    const auto graph = build_uv_cycles(points, edges);
    all_occurrences(graph, edges);
    const auto lower = std::find_if(graph.cycles.begin(), graph.cycles.end(), [](const auto &cycle) {
      return cycle.size() == 3;
    });
    require(graph.cycles.size() == 3 && lower != graph.cycles.end() &&
                std::all_of(lower->begin(), lower->end(), [reverse](const UVArcUse &use) {
                  return (use.arc == 10 && !use.reversed) ||
                         (use.arc == 11 && !use.reversed) ||
                         (use.arc == 15 && use.reversed != reverse);
                }),
            "Clamped spline tangent took the wrong side of the straight border");
  }
  RationalBSplineCurve joined{2,
                              {0, 0, 0, .5, .5, 1, 1, 1},
                              {{-1, 1, 0}, {-.5, 0, 0}, {0, 0, 0}, {1.5, 0, 0}, {3, 1, 0}},
                              {1, .75, 1, .75, 1}};
  for (bool reverse : {false, true}) {
    if (reverse) {
      std::reverse(joined.poles.begin(), joined.poles.end());
    }
    const auto curve = bspline_curve(joined);
    require(bool(curve), "Internal-knot tangent fixture failed");
    auto edges = arcs;
    edges.push_back({15, *curve, reverse ? 0. : .5, reverse ? .5 : 1.,
                     reverse ? Id(3) : Id(1), reverse ? Id(1) : Id(3)});
    const auto graph = build_uv_cycles(points, edges);
    all_occurrences(graph, edges);
    require(graph.cycles.size() == 3 && std::ranges::any_of(graph.cycles, [reverse](const auto &cycle) {
      return cycle.size() == 3 && std::ranges::all_of(cycle, [reverse](const UVArcUse &use) {
        return (use.arc == 10 && !use.reversed) || (use.arc == 11 && !use.reversed) ||
               (use.arc == 15 && use.reversed != reverse);
      });
    }), "An internal-knot spline tangent took the wrong side of the straight border");
  }
  spline.poles.back().x = 1e-12;
  spline.poles[spline.poles.size() - 2].x += 1e-12;
  arcs.push_back({15, *bspline_curve(spline), 0, 1, 3, 1});
  const auto displaced = build_uv_cycles(points, arcs);
  require(displaced.status == UVArrangementStatus::Uncertain && displaced.cycles.empty(),
          "A nearby spline endpoint was treated as exactly on the straight border");
}

void check_mapped_touching_hole()
{
  const std::vector<UVVertex> vertices{{1, {0, 0}}, {2, {2, 0}}, {3, {4, 0}},
                                       {4, {4, 4}}, {5, {0, 4}}, {6, {1, 1}}, {7, {3, 1}}};
  Face face;
  std::vector<Edge> edges;
  const auto make_ring = [&](const std::vector<size_t> &indices) {
    std::vector<Coedge> ring;
    for (size_t i = 0; i < indices.size(); ++i) {
      const Id id = 20 + edges.size();
      const UVArc arc = line_arc(id, vertices[indices[i]], vertices[indices[(i + 1) % indices.size()]]);
      edges.push_back({id, 0, {arc.first, arc.last}, arc.start, arc.end});
      ring.push_back({id, false, std::make_shared<Curve>(arc.curve)});
    }
    return ring;
  };
  face.outer = make_ring({0, 1, 2, 3, 4});
  face.holes.push_back(make_ring({1, 5, 6}));
  const IdIndex<Edge> index(edges);
  const auto contacts = detail::touching_trim_vertices(face, index);
  const auto walks = detail::mapped_material_border_walks(face, index, contacts);
  require(contacts == std::set<Id>{2} && walks && walks->size() == 1 &&
              walks->front().size() == edges.size(),
          "A touching chart hole did not share its outer material walk");

  auto near = std::make_shared<Curve>(*face.holes.front().front().parameter_curve);
  near->origin.x = std::nextafter(near->origin.x, INFINITY);
  face.holes.front().front().parameter_curve = std::move(near);
  require(!detail::mapped_material_border_walks(face, index, contacts),
          "A rounded chart contact silently joined two trim loops");
}
}  // namespace
int main()
{
  check_tangent_fans();
  check_clamped_spline_tangent();
  check_mapped_touching_hole();
  const std::vector<UVVertex> vertices{{1,{0,0}}, {2,{1,0}}, {3,{2,0}},
                                        {4,{2,2}}, {5,{1,2}}, {6,{0,2}}};
  std::vector<UVArc> arcs;
  for (size_t i = 0; i < vertices.size(); ++i)
    arcs.push_back(line_arc(100 + i, vertices[i], vertices[(i + 1) % vertices.size()]));
  arcs.push_back(line_arc(106, vertices[1], vertices[4]));
  const auto split = build_uv_cycles(vertices, arcs);
  all_occurrences(split, arcs);
  require(split.cycles.size() == 3, "A divider did not create two bounded regions and an exterior");
  std::vector<double> areas;
  for (const auto &loop : split.cycles) {
    double area = 0;
    for (const auto &use : loop) {
      const auto &arc = arcs[size_t(use.arc - 100)];
      const Vec3 a = evaluate(arc.curve, use.reversed ? arc.end : arc.start);
      const Vec3 b = evaluate(arc.curve, use.reversed ? arc.start : arc.end);
      area += cross(a, b).z * .5;
    }
    areas.push_back(area);
  }
  std::sort(areas.begin(), areas.end());
  require(areas == std::vector<double>({-4,2,2}), "Boundary cycles have wrong region orientation");

  // Shared four-way crossings must produce four regions, independent of input arc order.
  std::vector<UVVertex> grid;
  for (int y = 0; y < 3; ++y)
    for (int x = 0; x < 3; ++x)
      grid.push_back({Id(grid.size() + 1), {double(x), double(y)}});
  const std::vector<size_t> perimeter{0,1,2,5,8,7,6,3};
  std::vector<UVArc> cross_arcs;
  for (size_t i = 0; i < perimeter.size(); ++i)
    cross_arcs.push_back(line_arc(200 + cross_arcs.size(), grid[perimeter[i]],
                                  grid[perimeter[(i + 1) % perimeter.size()]]));
  for (size_t index : {size_t(1),size_t(5),size_t(7),size_t(3)})
    cross_arcs.push_back(line_arc(200 + cross_arcs.size(), grid[index], grid[4]));
  std::reverse(cross_arcs.begin(), cross_arcs.end());
  const auto crossed = build_uv_cycles(grid, cross_arcs);
  all_occurrences(crossed, cross_arcs);
  require(crossed.cycles.size() == 5, "Four-way crossing lost or joined adjacent regions");

  const auto partition = partition_uv_regions(vertices,arcs);
  require(partition.status == UVArrangementStatus::Success && partition.regions.size() == 2,
          "Shared divider did not produce two native graph regions");
  for (const auto &region : partition.regions)
    require(region.holes.empty(),"Shared divider created a spurious hole");
  auto descending = cross_arcs;
  for (auto &arc : descending) {
    std::swap(arc.start,arc.end);
    std::swap(arc.first,arc.last);
  }
  const auto descending_partition = partition_uv_regions(grid,descending);
  require(descending_partition.status == UVArrangementStatus::Success &&
          descending_partition.regions.size() == 4,
          "Descending native trims changed graph region topology");
  const auto grid_partition = partition_uv_regions(grid,cross_arcs);
  require(grid_partition.status == UVArrangementStatus::Success && grid_partition.regions.size() == 4,
          "Four-way graph partition lost an adjacent region");

  RationalBSplineCurve bow{2,{0,0,0,1,1,1},{{1,0,0},{1.4,1,0},{1,2,0}},{1,1,1}};
  const auto spline = bspline_curve(bow);
  require(bool(spline), "Spline cut fixture failed");
  arcs.back().curve = *spline;
  const auto curved_split = build_uv_cycles(vertices, arcs);
  all_occurrences(curved_split, arcs);
  require(curved_split.cycles.size() == 3, "Generic spline divider was not traversed");
  const auto curved_partition = partition_uv_regions(vertices,arcs);
  require(curved_partition.status == UVArrangementStatus::Success && curved_partition.regions.size() == 2,
          "Spline cut could not partition neighboring regions");
  require(arcs.back().curve.spline->poles == bow.poles, "Traversal changed source cut geometry");
  auto singular_arcs = arcs;
  bow.poles[1] = bow.poles[0];
  singular_arcs.back().curve = *bspline_curve(bow);
  const auto singular = build_uv_cycles(vertices, singular_arcs);
  require(singular.status == UVArrangementStatus::Uncertain && singular.cycles.empty(),
          "Singular cut endpoint was silently ordered by a sampled chord");

  // A complete native circle produces two occurrences with a genuine closed trim.
  Curve circle{0,CurveKind::Conic,{}, {1,0,0}, {0,1,0}};
  std::vector<UVVertex> circular_vertices{{1,{1,0}}};
  std::vector<UVArc> circular{{20,circle,0,2 * std::numbers::pi,1,1}};
  const auto rings = build_uv_cycles(circular_vertices, circular);
  all_occurrences(rings, circular);
  require(rings.cycles.size() == 2 && rings.cycles[0].size() == 1 && rings.cycles[1].size() == 1,
          "Closed periodic curve was opened or lost");

  // Slits remain paired occurrences of the same region, not discarded topology.
  auto slit_vertices = vertices;
  slit_vertices.push_back({7,{1,1}});
  arcs.back() = line_arc(106, vertices[1], slit_vertices.back());
  const auto slit = build_uv_cycles(slit_vertices, arcs);
  all_occurrences(slit, arcs);
  require(slit.cycles.size() == 2, "Dangling slit incorrectly divided a bounded region");

  auto invalid = arcs;
  invalid.back().id = invalid.front().id;
  require(build_uv_cycles(slit_vertices, invalid).status == UVArrangementStatus::InvalidInput,
          "Repeated arc identity accepted");
  invalid = arcs;
  invalid.back().first = 999;
  require(build_uv_cycles(slit_vertices, invalid).status == UVArrangementStatus::InvalidInput,
          "Missing UV vertex accepted");
  invalid = arcs;
  invalid.back().curve.origin.x += .1;
  require(build_uv_cycles(slit_vertices, invalid).status == UVArrangementStatus::InvalidInput,
          "Invalid UV endpoint correspondence accepted");
  invalid = arcs;
  invalid.push_back(invalid.back());
  invalid.back().id = 107;
  const auto ambiguous = build_uv_cycles(slit_vertices, invalid);
  require(ambiguous.status == UVArrangementStatus::Uncertain && ambiguous.cycles.empty(),
          "Coincident outgoing directions were ordered arbitrarily");
  require(build_uv_cycles(slit_vertices, arcs, 1e-9, 1e-12, 1).status == UVArrangementStatus::Limit,
          "UV graph budget was not enforced");
  require(build_uv_cycles({}, {}).status == UVArrangementStatus::Success,
          "Empty arrangement should be empty success");

  // Material nesting: outer, hole, island inside that hole, and the island's hole.
  // Include a separate NURBS island, and a NURBS hole in the large outer border.
  std::vector<UVVertex> nested_vertices;
  std::vector<UVArc> nested_arcs;
  std::vector<std::vector<UVArcUse>> nested_loops;
  auto ring = [&](Vec3 center, double radius, bool reverse, bool nurbs) {
    const Id id = Id(nested_arcs.size()+1);
    Curve support{0,CurveKind::Conic,center,{radius,0,0},{0,radius,0}};
    double end = 2*std::numbers::pi;
    if (nurbs) {
      RationalBSplineCurve full{2,{0,0,0,1,1,2,2,3,3,4,4,4},
          {{1,0,0},{1,1,0},{0,1,0},{-1,1,0},{-1,0,0},
           {-1,-1,0},{0,-1,0},{1,-1,0},{1,0,0}},
          {1,std::sqrt(.5),1,std::sqrt(.5),1,std::sqrt(.5),1,std::sqrt(.5),1}};
      for (Vec3 &pole : full.poles) pole = center+pole*radius;
      support = *bspline_curve(full);
      end = 4;
    }
    nested_vertices.push_back({id,{center.x+radius,center.y}});
    nested_arcs.push_back({id,support,0,end,id,id});
    nested_loops.push_back({{id,reverse}});
  };
  ring({},5,false,false);
  ring({},4,true,true);
  ring({},3,false,false);
  ring({},2,true,false);
  ring({20,0,0},1,false,true);
  const auto nested = group_uv_regions(nested_vertices,nested_arcs,nested_loops);
  require(nested.status == UVArrangementStatus::Success,nested.message.c_str());
  require(nested.regions.size() == 3 && nested.regions[0].outer == 0 &&
          nested.regions[0].holes == std::vector<size_t>{1} &&
          nested.regions[1].outer == 2 && nested.regions[1].holes == std::vector<size_t>{3} &&
          nested.regions[2].outer == 4 && nested.regions[2].holes.empty(),
          "Nested holes were attached to multiple outers or the wrong island");
  // Raw arrangement regions include every disk and annulus, before deciding
  // which of those regions belong to the source solid or the Boolean result.
  const auto raw_nested = partition_uv_regions(nested_vertices,nested_arcs);
  require(raw_nested.status == UVArrangementStatus::Success && raw_nested.regions.size() == 5,
          raw_nested.message.c_str());
  size_t raw_holes = 0;
  for (const auto &region : raw_nested.regions) {
    raw_holes += region.holes.size();
    for (size_t hole : region.holes) {
      const Id outer_arc = raw_nested.cycles[region.outer].front().arc;
      require(raw_nested.cycles[hole].front().arc == outer_arc+1,
              "Disconnected inner border attached to the wrong graph region");
    }
  }
  require(raw_holes == 3,"Nested graph partition lost or duplicated annular holes");
  const auto ring_witnesses = find_uv_region_witnesses(
      nested_vertices,nested_arcs,raw_nested.cycles,raw_nested.regions);
  require(ring_witnesses.status == UVArrangementStatus::Success && ring_witnesses.points.size() == 5,
          ring_witnesses.message.c_str());
  for (size_t i = 0; i < raw_nested.regions.size(); ++i) {
    const Id arc = raw_nested.cycles[raw_nested.regions[i].outer][0].arc;
    const auto uv = ring_witnesses.points[i];
    const double radius = std::hypot(uv[0]-(arc == 5 ? 20 : 0),uv[1]);
    const double outer = arc == 5 ? 1 : 6-double(arc);
    require(radius < outer && (raw_nested.regions[i].holes.empty() || radius > outer-1),
            "Ring witness was placed inside a hole or outside its outer border");
  }
  std::vector<UVVertex> trim_vertices(nested_vertices.begin(),nested_vertices.begin()+2);
  std::vector<UVArc> trim_arcs(nested_arcs.begin(),nested_arcs.begin()+2);
  const std::vector<std::vector<UVArcUse>> trim_loops{{{1,false}},{{2,true}}};
  const auto prepared = prepare_uv_trim_classifier(trim_vertices,trim_arcs,trim_loops);
  require(bool(prepared),"NURBS hole trimming region could not be prepared");
  const auto in_ring = prepared->classify({4.5,0});
  const auto in_hole = prepared->classify({0,0});
  const auto beyond_ring = prepared->classify({6,0});
  require(in_ring.status == UVArrangementStatus::Success && in_ring.inside &&
          in_hole.status == UVArrangementStatus::Success && !in_hole.inside &&
          beyond_ring.status == UVArrangementStatus::Success && !beyond_ring.inside,
          "Prepared native trim query filled a NURBS hole or lost material");
  require(prepared->classify({4,0}).status == UVArrangementStatus::Uncertain,
          "Prepared NURBS trim contact was falsely resolved");
  require(prepared->classify({4.5,0},1e-9,1).status == UVArrangementStatus::Limit,
          "Prepared native trim query ignored its work limit");
  const auto hole_box = prepared->classify_rectangle({-.2,-.2},{.2,.2});
  const auto material_box = prepared->classify_rectangle({4.4,-.1},{4.6,.1});
  const auto exterior_box = prepared->classify_rectangle({6,-.1},{6.2,.1});
  require(hole_box.status == UVArrangementStatus::Success && !hole_box.inside &&
          material_box.status == UVArrangementStatus::Success && material_box.inside &&
          exterior_box.status == UVArrangementStatus::Success && !exterior_box.inside,
          "Whole-rectangle trim exclusion failed on native NURBS ring borders");
  require(prepared->classify_rectangle({-.2,-.2},{4.2,.2}).status == UVArrangementStatus::Uncertain,
          "A rectangle crossing a NURBS border was classified from its center");
  require(prepared->classify_rectangle({3.9,-.1},{4,.1}).status == UVArrangementStatus::Uncertain,
          "A rectangle touching a NURBS border was falsely excluded");
  require(prepared->classify_rectangle({-.2,-.2},{.2,.2},1e-9,1).status == UVArrangementStatus::Limit,
          "Rectangle boundary exclusion ignored its shared winding/work cap");
  require(prepared->classify_rectangle({0,0},{0,1}).status == UVArrangementStatus::InvalidInput,
          "Degenerate UV rectangle was accepted");
  {
    const std::vector<UVVertex> vertices{{1,{0,0}}, {2,{1,0}}, {3,{1,1}}, {4,{0,1}}};
    std::vector<UVArc> arcs;
    for (size_t i = 0; i < vertices.size(); ++i) {
      arcs.push_back(line_arc(i + 1, vertices[i], vertices[(i + 1) % vertices.size()]));
    }
    // Store the bottom arc with rounded trim endpoints. An exact query must
    // account for the short connections to the shared vertices.
    constexpr double gap = 0x1p-36;
    arcs.front().start = gap;
    arcs.front().end = 1 - gap;
    const std::vector<std::vector<UVArcUse>> loops{{{1,false}, {2,false}, {3,false}, {4,false}}};
    const auto trim = prepare_uv_trim_classifier(vertices, arcs, loops);
    require(bool(trim), "Could not prepare a trim with rounded endpoints");
    constexpr double step = 0x1p-44;
    const auto inside = trim->classify_enclosure({.5,step}, {.5,2*step}, 4096);
    const auto outside = trim->classify_enclosure({.5,-2*step}, {.5,-step}, 4096);
    require(inside.status == UVArrangementStatus::Success && inside.inside &&
                outside.status == UVArrangementStatus::Success && !outside.inside,
            "A narrow enclosure on either side of a trim lost strict membership");
    require(trim->classify_enclosure({.5,-step}, {.5,step}, 4096).status ==
                UVArrangementStatus::Uncertain &&
                trim->classify_enclosure({gap/2,0}, {gap/2,0}, 4096).status ==
                    UVArrangementStatus::Uncertain,
            "A point enclosure was classified through a native edge or rounded endpoint");
    require(trim->classify_enclosure({.5,step}, {.5,2*step}, 1).status ==
                UVArrangementStatus::Limit,
            "Enclosed point classification ignored its work limit");
    const auto thin_inside = trim->classify_enclosure({.25, step}, {.75, 2*step}, 4096);
    const auto thin_outside = trim->classify_enclosure({-2*step, .25}, {-step, .75}, 4096);
    require(thin_inside.status == UVArrangementStatus::Success && thin_inside.inside &&
                thin_outside.status == UVArrangementStatus::Success && !thin_outside.inside,
            "Rectangular arithmetic bounds lost clearance along their narrow axis");
    require(trim->classify_enclosure({.25, -step}, {.75, step}, 4096).status ==
                UVArrangementStatus::Uncertain,
            "A thin enclosure crossing a trim was classified by its center");
  }
  trim_arcs[0].curve.origin.x += 100;
  require(prepared->classify({4.5,0}).inside,"Prepared native trim query borrowed mutable input data");
  UVTrimClassifier invalid_context;
  require(invalid_context.classify({0,0}).status == UVArrangementStatus::InvalidInput,
          "An unprepared trim context returned a geometry answer");
  require(prepared->classify({0,0},-1).status == UVArrangementStatus::InvalidInput,
          "Invalid prepared trim tolerance accepted");
  const auto first_witness = find_uv_region_witnesses(nested_vertices,nested_arcs,raw_nested.cycles,
      std::span(raw_nested.regions.data(),1));
  require(first_witness.status == UVArrangementStatus::Success,"First witness budget fixture failed");
  const auto late_limit = find_uv_region_witnesses(nested_vertices,nested_arcs,raw_nested.cycles,
      raw_nested.regions,1e-9,first_witness.visited);
  require(late_limit.status == UVArrangementStatus::Limit && late_limit.points.empty(),
          "Later witness failure returned earlier partial points");
  auto bad_regions = raw_nested.regions;
  bad_regions[0].outer = raw_nested.cycles.size();
  require(find_uv_region_witnesses(nested_vertices,nested_arcs,raw_nested.cycles,bad_regions).status ==
              UVArrangementStatus::InvalidInput,"An absent witness loop was accepted");
  auto repeated_loops = raw_nested.cycles;
  repeated_loops.push_back(raw_nested.cycles[raw_nested.regions[0].outer]);
  const std::vector<UVRegion> repeated_regions{{raw_nested.regions[0].outer,{}},
                                               {repeated_loops.size()-1,{}}};
  require(find_uv_region_witnesses(nested_vertices,nested_arcs,repeated_loops,repeated_regions).status ==
              UVArrangementStatus::InvalidInput,"Repeated arc sides were assigned to two witness regions");
  require(find_uv_region_witnesses({}, {}, {}, {}).status == UVArrangementStatus::Success,
          "Empty witness request failed");
  // A nearly closed annular gap has no point clear by the requested tolerance.
  Curve narrow_outer{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  Curve narrow_inner = narrow_outer;
  narrow_inner.u = narrow_inner.u*(1-1e-10); narrow_inner.v = narrow_inner.v*(1-1e-10);
  const std::vector<UVVertex> narrow_vertices{{1,{1,0}},{2,{1-1e-10,0}}};
  const std::vector<UVArc> narrow_arcs{
      {1,narrow_outer,0,2*std::numbers::pi,1,1},
      {2,narrow_inner,0,2*std::numbers::pi,2,2}};
  const std::vector<std::vector<UVArcUse>> narrow_loops{{{1,false}},{{2,true}}};
  const std::vector<UVRegion> narrow_regions{{0,{1}}};
  const auto narrow = find_uv_region_witnesses(narrow_vertices,narrow_arcs,narrow_loops,narrow_regions);
  require(narrow.status != UVArrangementStatus::Success && narrow.points.empty(),
          "A tolerance-sized gap yielded a falsely resolved witness");
  auto reordered_arcs = nested_arcs;
  std::reverse(reordered_arcs.begin(),reordered_arcs.end());
  const auto reordered_partition = partition_uv_regions(nested_vertices,reordered_arcs);
  require(reordered_partition.status == UVArrangementStatus::Success &&
          reordered_partition.regions.size() == 5,"Graph ordering changed bounded region count");
  for (const double side : {-1., 1.}) {
    constexpr double gap = 0x1p-34;
    const std::vector<UVVertex> near_vertices{
        {1, {0, 0}}, {2, {4, 0}}, {3, {4, 4}}, {4, {0, 4}},
        {5, {side * gap, side * gap}}, {6, {side * 2, side}}, {7, {side, side * 2}}};
    std::vector<UVArc> near_arcs;
    for (size_t i = 0; i < 4; ++i) {
      near_arcs.push_back(line_arc(i + 1, near_vertices[i], near_vertices[(i + 1) % 4]));
    }
    for (size_t i = 0; i < 3; ++i) {
      near_arcs.push_back(line_arc(i + 5, near_vertices[i + 4], near_vertices[(i + 1) % 3 + 4]));
    }
    const auto nearby = partition_uv_regions(near_vertices, near_arcs, 1e-8);
    require(nearby.status == UVArrangementStatus::Success && nearby.regions.size() == 2,
            nearby.message.c_str());
    size_t holes = 0;
    for (const auto &region : nearby.regions) {
      holes += region.holes.size();
    }
    require(holes == size_t(side > 0), "A near-boundary ring was assigned to the wrong region");
  }
  {
    const std::vector<UVVertex> corner{
        {1, {0, 0}}, {2, {0x1p-34, 0}}, {3, {1, 0}}, {4, {0, 1}}};
    const Curve arc{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}};
    const std::vector<UVArc> boundary{
        line_arc(1, corner[0], corner[1]),
        line_arc(2, corner[1], corner[2]),
        {3, arc, 0, std::numbers::pi / 2, 3, 4},
        line_arc(4, corner[3], corner[0])};
    const auto partition = partition_uv_regions(corner, boundary, 1e-8);
    require(partition.status == UVArrangementStatus::Success && partition.regions.size() == 1,
            "The curved loop lost its orientation at a rounded short edge");
  }
  // An internal ring in a graph already divided by a cut belongs to just one side.
  auto mixed_vertices = vertices;
  auto mixed_arcs = arcs;
  mixed_vertices.push_back({50,{.7,1}});
  Curve inner_circle{0,CurveKind::Conic,{.5,1,0},{.2,0,0},{0,.2,0}};
  mixed_arcs.push_back({50,inner_circle,0,2*std::numbers::pi,50,50});
  // Restore the divider (arcs was changed to a slit earlier).
  mixed_arcs[6] = line_arc(106,vertices[1],vertices[4]);
  const auto mixed = partition_uv_regions(mixed_vertices,mixed_arcs);
  require(mixed.status == UVArrangementStatus::Success && mixed.regions.size() == 3,
          mixed.message.c_str());
  size_t mixed_holes = 0;
  for (const auto &region : mixed.regions) mixed_holes += region.holes.size();
  require(mixed_holes == 1,"Internal ring duplicated its hole across adjacent regions");
  const std::vector<std::vector<UVArcUse>> mixed_trims{
      {{100,false},{101,false},{102,false},{103,false},{104,false},{105,false}},{{50,false}}};
  const auto material = partition_trimmed_uv_regions(mixed_vertices,mixed_arcs,mixed_trims);
  require(material.status == UVArrangementStatus::Success && material.regions.size() == 2,
          material.message.c_str());
  size_t material_holes = 0;
  for (const auto &region : material.regions) material_holes += region.holes.size();
  require(material_holes == 1,"Source hole was filled during region filtering");
  auto reversed_trims = mixed_trims;
  for (auto &loop : reversed_trims) {
    std::reverse(loop.begin(),loop.end());
    for (auto &use : loop) use.reversed = !use.reversed;
  }
  const auto reversed_material = partition_trimmed_uv_regions(mixed_vertices,mixed_arcs,reversed_trims);
  require(reversed_material.status == UVArrangementStatus::Success &&
          reversed_material.regions.size() == 2,"Trim traversal direction changed source material");
  const auto annulus = partition_trimmed_uv_regions(nested_vertices,nested_arcs,
      std::vector<std::vector<UVArcUse>>{{{1,false}},{{2,true}}});
  require(annulus.status == UVArrangementStatus::Success && annulus.regions.size() == 1 &&
          annulus.cycles[annulus.regions[0].outer][0].arc == 1 &&
          annulus.regions[0].holes.size() == 1,
          "Regions in a source void or outside its outer boundary survived filtering");
  const auto nested_cuts = partition_trimmed_uv_regions(nested_vertices,nested_arcs,
      std::vector<std::vector<UVArcUse>>{{{1,true}},{{4,false}}});
  require(nested_cuts.status == UVArrangementStatus::Success && nested_cuts.regions.size() == 3,
          "Closed cuts inside material were mistaken for source holes");
  const auto outside_hole = partition_trimmed_uv_regions(nested_vertices,nested_arcs,
      std::vector<std::vector<UVArcUse>>{{{1,false}},{{5,false}}});
  require(outside_hole.status == UVArrangementStatus::Uncertain && outside_hole.regions.empty() &&
          outside_hole.cycles.empty(),"An outside hole introduced an extra material island");
  const auto nested_holes = partition_trimmed_uv_regions(nested_vertices,nested_arcs,
      std::vector<std::vector<UVArcUse>>{{{1,false}},{{2,false}},{{4,false}}});
  require(nested_holes.status == UVArrangementStatus::Uncertain && nested_holes.regions.empty(),
          "Nested source holes silently created an unintended material island");
  const auto trim_only_limited = partition_trimmed_uv_regions(
      mixed_vertices,mixed_arcs,mixed_trims,1e-9,mixed.visited);
  require(trim_only_limited.status == UVArrangementStatus::Limit && trim_only_limited.regions.empty() &&
          trim_only_limited.cycles.empty(),"Trim filtering reset the shared winding budget");
  auto missing_trim = mixed_trims; missing_trim[0][0].arc = 999;
  require(partition_trimmed_uv_regions(mixed_vertices,mixed_arcs,missing_trim).status ==
              UVArrangementStatus::InvalidInput,"A missing source trim arc was accepted");
  require(partition_trimmed_uv_regions(mixed_vertices,mixed_arcs,{}).status ==
              UVArrangementStatus::InvalidInput,"An absent source border was accepted");
  const auto trim_limited = partition_trimmed_uv_regions(mixed_vertices,mixed_arcs,mixed_trims,1e-9,1);
  require(trim_limited.status == UVArrangementStatus::Limit && trim_limited.regions.empty() &&
          trim_limited.cycles.empty(),"Trim work limit returned partial material");

  // A grid crosses both the source's outer border and a square hole. All source
  // borders are already split into graph arcs; four void cells must stay empty.
  std::vector<UVVertex> frame_vertices;
  for (int y = 0; y < 5; ++y)
    for (int x = 0; x < 5; ++x)
      frame_vertices.push_back({Id(1+x+5*y),{double(x),double(y)}});
  std::vector<UVArc> frame_arcs;
  std::map<std::pair<size_t,size_t>,Id> frame_edges;
  auto frame_edge = [&](size_t a, size_t b) {
    const Id id = Id(frame_arcs.size()+1);
    frame_arcs.push_back(line_arc(id,frame_vertices[a],frame_vertices[b]));
    frame_edges.emplace(std::pair{a,b},id);
  };
  for (size_t y = 0; y < 5; ++y)
    for (size_t x = 0; x < 4; ++x) frame_edge(x+5*y,x+1+5*y);
  for (size_t y = 0; y < 4; ++y)
    for (size_t x = 0; x < 5; ++x) frame_edge(x+5*y,x+5*(y+1));
  auto frame_loop = [&](std::vector<size_t> path) {
    std::vector<UVArcUse> loop;
    for (size_t i = 0; i < path.size(); ++i) {
      const size_t a = path[i], b = path[(i+1)%path.size()];
      const bool reversed = a > b;
      loop.push_back({frame_edges.at({std::min(a,b),std::max(a,b)}),reversed});
    }
    return loop;
  };
  const std::vector<std::vector<UVArcUse>> frame_trims{
      frame_loop({0,1,2,3,4,9,14,19,24,23,22,21,20,15,10,5}),
      frame_loop({6,7,8,13,18,17,16,11})};
  const auto frame = partition_trimmed_uv_regions(frame_vertices,frame_arcs,frame_trims);
  require(frame.status == UVArrangementStatus::Success && frame.regions.size() == 12,
          frame.message.c_str());
  for (const auto &region : frame.regions) {
    require(region.holes.empty(),"Grid cell acquired a false hole");
    Vec3 center;
    for (const auto &use : frame.cycles[region.outer]) {
      const auto &arc = frame_arcs[size_t(use.arc-1)];
      center = center+evaluate(arc.curve,.5)/4;
    }
    require(!(center.x > 1 && center.x < 3 && center.y > 1 && center.y < 3),
            "A cut crossing a source hole filled a void cell");
  }
  const auto raw_limited = partition_uv_regions(nested_vertices,nested_arcs,1e-9,1);
  require(raw_limited.status == UVArrangementStatus::Limit && raw_limited.regions.empty() &&
          raw_limited.cycles.empty(),"Work exhaustion published a partial partition");
  const auto raw_slit = partition_uv_regions(slit_vertices,arcs);
  require(raw_slit.status == UVArrangementStatus::Uncertain && raw_slit.regions.empty() &&
          raw_slit.cycles.empty(),"A slit was silently published as a simple face");
  require(partition_uv_regions({},{}).status == UVArrangementStatus::Success,
          "Empty graph partition failed");
  require(partition_uv_regions({}, {}, 0).status == UVArrangementStatus::InvalidInput,
          "Invalid partition tolerance accepted");
  auto shuffled_loops = nested_loops;
  std::reverse(shuffled_loops.begin(),shuffled_loops.end());
  const auto shuffled = group_uv_regions(nested_vertices,nested_arcs,shuffled_loops);
  require(shuffled.status == UVArrangementStatus::Success && shuffled.regions.size() == 3,
          "Material loop input order changed region ownership");
  for (const auto &region : shuffled.regions)
    for (size_t hole : region.holes)
      require(shuffled_loops[region.outer][0].arc+1 == shuffled_loops[hole][0].arc,
              "Shuffled nested hole moved to the wrong outer");
  auto incorrect_nesting = nested_loops;
  incorrect_nesting[1][0].reversed = false;
  const auto inconsistent = group_uv_regions(nested_vertices,nested_arcs,incorrect_nesting);
  require(inconsistent.status == UVArrangementStatus::Uncertain && inconsistent.regions.empty(),
          "Inconsistent material orientation published overlapping faces");
  const auto limited = group_uv_regions(nested_vertices,nested_arcs,nested_loops,1e-9,1);
  require(limited.status == UVArrangementStatus::Limit && limited.regions.empty(),
          "UV region work exhaustion published partial faces");
  auto missing_loop = nested_loops;
  missing_loop.pop_back();
  require(group_uv_regions(nested_vertices,nested_arcs,missing_loop).status ==
              UVArrangementStatus::InvalidInput,"Omitted material boundary accepted");
  const auto slit_regions = group_uv_regions(slit_vertices,arcs,slit.cycles);
  require(slit_regions.status != UVArrangementStatus::Success && slit_regions.regions.empty(),
          "Unresolved slit passed simple material-boundary grouping");
  require(group_uv_regions({}, {}, {}).status == UVArrangementStatus::Success,
          "Empty material boundaries should produce empty success");
  // Every native UV curve kind can bound a region. Only its upper edge changes.
  const std::vector<UVVertex> rectangle{{1,{0,0}},{2,{2,0}},{3,{2,2}},{4,{0,2}}};
  std::vector<UVArc> border;
  for (size_t i = 0; i < rectangle.size(); ++i)
    border.push_back(line_arc(Id(i+1),rectangle[i],rectangle[(i+1)%rectangle.size()]));
  const RationalBSplineCurve top_spline{2,{0,0,0,1,1,1},
      {{2,2,0},{1,3,0},{0,2,0}},{1,.7,1}};
  const std::vector<Curve> tops{
      border[2].curve,
      {0,CurveKind::Conic,{1,2,0},{1,0,0},{0,1,0}},
      {0,CurveKind::Cubic,{2,2,0},{-2,1,0},{0,-1,0}},
      {0,CurveKind::RationalQuadratic,{2,2,0},{1,3,0},{0,2,0},{1,.7,1}},
      *bspline_curve(top_spline)};
  for (const Curve &top : tops) {
    border[2].curve = top;
    border[2].end = top.kind == CurveKind::Conic ? std::numbers::pi : 1;
    const std::vector<std::vector<UVArcUse>> loop{{{1,false},{2,false},{3,false},{4,false}}};
    const auto region = group_uv_regions(rectangle,border,loop);
    require(region.status == UVArrangementStatus::Success && region.regions.size() == 1 &&
            region.regions[0].holes.empty(),"Native curved border could not form one region");
    const auto witness = find_uv_region_witnesses(rectangle,border,loop,region.regions);
    require(witness.status == UVArrangementStatus::Success && witness.points.size() == 1 &&
            witness.points[0][0] > 0 && witness.points[0][0] < 2 && witness.points[0][1] > 0,
            "Native curve border could not supply a verified interior witness");
    const auto enclosure = bound_curve(top,.2,.3);
    require(bool(enclosure),"Native curve subinterval bounds failed");
    for (int i = 0; i <= 100; ++i) {
      const Vec3 p = evaluate(top,.2+.1*i/100);
      require(p.x >= enclosure->min.x && p.x <= enclosure->max.x &&
              p.y >= enclosure->min.y && p.y <= enclosure->max.y,
              "Native curve enclosure excluded part of its interval");
    }
    const auto tight = bound_curve(top,.25,.250001);
    require(bool(tight) && tight->max.x-tight->min.x < .001 &&
            tight->max.y-tight->min.y < .001,
            "Rational/spline bounds did not tighten within a span");
  }
  // Positive weighted spline bounds retain a constant angular coordinate even
  // across the full span; rational interval dependence must not invent a wrap.
  const auto constant_angle = bspline_curve({2,{0,0,0,1,1,1},
      {{6.9,0,0},{6.9,.5,0},{6.9,1,0}},{1,.7,1}});
  require(bool(constant_angle),"Constant-angle spline fixture failed");
  const auto angle_bound = bound_curve(*constant_angle,0,1);
  require(bool(angle_bound) && angle_bound->min.x <= 6.9 && angle_bound->max.x >= 6.9 &&
          angle_bound->max.x-angle_bound->min.x < 1e-10,
          "Weighted spline interval discarded its active-pole hull bound");
  // Interior knot transitions and unclamped ends use their actual active spans.
  const std::vector<RationalBSplineCurve> span_fixtures{
      {2,{0,0,0,1,2,2,2},{{0,0,0},{1,2,0},{2,-1,0},{3,0,0}},{1,.3,2,1}},
      {2,{-2,-1,0,1,2,3,4},{{0,0,0},{1,2,0},{2,-1,0},{3,0,0}},{1,.3,2,1}},
      {2,{0,0,0,1,1,2,2,2},{{0,0,0},{1,2,0},{2,0,0},{3,-2,0},{4,0,0}},
       {1,.3,2,.4,1}}};
  for (const auto &fixture : span_fixtures) {
    const Curve support = *bspline_curve(fixture);
    for (const auto interval : {std::pair{0.,2.},std::pair{.999,1.001},
                                std::pair{1.,1.},std::pair{2.,2.},std::pair{1.9,.1}}) {
      const auto enclosure = bound_curve(support,interval.first,interval.second);
      require(bool(enclosure),"Knot-spanning spline interval was not enclosed");
      for (int i = 0; i <= 100; ++i) {
        const double parameter = (i == 100) ? interval.second :
            interval.first+(interval.second-interval.first)*i/100;
        const Vec3 point = evaluate(support,parameter);
        require(point.x >= enclosure->min.x && point.x <= enclosure->max.x &&
                point.y >= enclosure->min.y && point.y <= enclosure->max.y,
                "Knot-spanning rational interval excluded a curve point");
      }
    }
    require(!bound_curve(support,-.1,1),"Spline interval escaped its active domain");
  }
  std::cout << "Native UV boundary cycle tests passed\n";
}
