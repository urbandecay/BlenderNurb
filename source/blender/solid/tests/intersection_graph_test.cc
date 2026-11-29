/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_face_regions.hh"
#include "SOL_boolean.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_intersections.hh"
#include "SOL_spline.hh"
#include "regular_surface_cuts.hh"
#include "spline_sweep.hh"

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <map>

using namespace blender::solid;
namespace {
void require(bool condition, const std::string &message)
{
  if (!condition) { std::cerr << message << '\n'; std::exit(1); }
}
Id add(Model &model, Curve c, double a = 0, double b = 1, Id first = 0, Id last = 0)
{
  Selection selection;
  std::string error;
  require(append_curve(model,c,a,b,first,last,false,&selection,&error),error);
  return model.edges.back().id;
}
Id event_vertex(const IntersectionGraphResult &graph, Id event)
{
  for (const auto &v : graph.vertices) if (v.event == event) return v.vertex;
  require(false,"Missing intersection event provenance"); return 0;
}

void check_rounded_straight_trim_crossings()
{
  Model model;
  const auto polygon = [&](const std::array<Vec3, 4> &points, Surface support) {
    support.id = model.next_id++;
    model.surfaces.push_back(support);
    Face face;
    face.id = model.next_id++;
    face.surface = support.id;
    std::array<Id, 4> vertices;
    for (size_t i = 0; i < vertices.size(); ++i) {
      vertices[i] = model.next_id++;
      model.vertices.push_back({vertices[i], points[i]});
    }
    for (size_t i = 0; i < vertices.size(); ++i) {
      const size_t next = (i + 1) % vertices.size();
      face.outer.push_back(
          {add(model, *line(points[i], points[next]), 0, 1, vertices[i], vertices[next]), false});
    }
    model.faces.push_back(face);
    return face.id;
  };
  const Id floor = polygon({Vec3{0, 0, 0}, {2, 0, 0}, {2, 2, 0}, {0, 2, 0}},
                           {0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}});
  const Id wall = polygon({Vec3{0, 0, -1}, {2, 0, -1}, {2, 0, 2}, {1, 0, 2}},
                          {0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 0, 1}});
  const auto before = encode(model, {});
  const auto pair = intersect_planar_faces(model, floor, wall);
  require(pair.status == BoundaryPlaneStatus::Resolved && pair.cuts.size() == 1, pair.message);
  const auto endpoint = std::ranges::find_if(pair.events, [](const auto &event) {
    return event.position == Vec3{1. / 3, 0, 0};
  });
  require(endpoint != pair.events.end() && endpoint->attachments.size() == 2 &&
              endpoint->attachments[0].crossing_line == endpoint->attachments[1].edge &&
              endpoint->attachments[1].crossing_line == endpoint->attachments[0].edge,
          "A rounded straight crossing lost its original trim pair");
  std::string error;
  const auto graph = build_intersection_graph(model, pair.events, pair.cuts, 1e-9, &error);
  require(graph && graph->partitions.size() == 3 && graph->cuts.size() == 1, error);
  auto forged = *endpoint;
  forged.attachments.front().crossing_line = 0;
  require(!reconcile_intersection_events(model, std::span(&forged, 1), 1e-9, &error) &&
              encode(model, {}) == before,
          "A crossing with one missing witness was accepted");

  const Id rim = face(model, floor)->outer.front().edge;
  const Id first = add(model, {0, CurveKind::Line, {1, -1, 0}, {0x1p-58, 3, 0}});
  const Id same = add(model, {0, CurveKind::Line, {1, 0, -1}, {0x1p-58, 0, 3}});
  const Id distinct = add(model, {0, CurveKind::Line, {1, 0, -1}, {0x1p-57, 0, 3}});
  const auto event = [&](Id id, Id other) {
    EdgeIntersectionParameter a{rim, .5, true}, b{other, 1. / 3, true};
    a.crossing_line = other;
    b.crossing_line = rim;
    return IntersectionEvent{id, {1, 0, 0}, {a, b}};
  };
  std::array coincident{event(1, first), event(2, same)};
  const auto joined = reconcile_intersection_events(model, coincident, 1e-9, &error);
  require(joined && event_vertex(*joined, 1) == event_vertex(*joined, 2),
          "Independent line pairs lost their exact common split point: " + error);
  coincident[1] = event(2, distinct);
  require(!reconcile_intersection_events(model, coincident, 1e-9, &error) &&
              error.find("conflicting point identities") != std::string::npos,
          "Distinct straight crossings merged through a shared rounded value: " + error);

  const Id skew = add(model, {0, CurveKind::Line, {1, -1, 0x1p-60}, {0x1p-58, 3, 0}});
  const auto near_miss = event(1, skew);
  require(!reconcile_intersection_events(model, std::span(&near_miss, 1), 1e-9, &error) &&
              error.find("lacks an exact intersection") != std::string::npos,
          "A projected crossing between skew edges was accepted: " + error);

  const Id upright = polygon({Vec3{0, 0, 0}, {2, 0, 0}, {2, 0, 1}, {0, 0, 1}},
                             {0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 0, 1}});
  const Id slanted = polygon({Vec3{0, -1, 0}, {1, 2, 0}, {1, 2, 1}, {0, -1, 1}},
                             {0, SurfaceKind::Plane, {0, -1, 0}, {1, 3, 0}, {0, 0, 1}});
  const auto walls = intersect_planar_faces(model, upright, slanted);
  require(walls.status == BoundaryPlaneStatus::Resolved && walls.events.size() == 2 &&
              walls.cuts.size() == 1,
          "Two independently reported line roots failed to join: " + walls.message);
  for (const auto &hit : walls.events) {
    require(hit.attachments.size() == 2 && hit.attachments.front().crossing_line &&
                hit.position.x == 1. / 3 && hit.position.y == 0,
            "The two section reports lost their paired crossing");
  }
  const auto wall_graph = build_intersection_graph(model, walls.events, walls.cuts, 1e-9, &error);
  require(wall_graph && wall_graph->cuts.size() == 1 && wall_graph->partitions.size() == 4, error);
}

void check_rounded_spline_line_contacts()
{
  Model model;
  const Id border = add(model, *line({0,0,0}, {3,5,7}));
  const auto before = encode(model, {});
  const auto attachment = [&](double t, Vec3 a, Vec3 b, double wa, double wb) {
    auto curve = std::make_shared<const RationalBSplineCurve>(
        RationalBSplineCurve{1, {0,0,1,1}, {a,b}, {wa,wb}});
    EdgeIntersectionParameter hit{border, t, true};
    hit.rounded_line_spline = RoundedLineSplinePoint{std::move(curve), .5};
    return hit;
  };
  const Vec3 off_grid{1, 5./3, 7./3};
  std::array<IntersectionEvent, 2> events{{
      {1, off_grid, {attachment(1./3, {}, {3,5,7}, 2, 1)}},
      {2, off_grid, {attachment(1./3, {}, {3,5,7}, 4, 2)}},
  }};
  std::string error;
  const auto joined = reconcile_intersection_events(model, events, 1e-9, &error);
  require(joined && event_vertex(*joined,1) == event_vertex(*joined,2),
          "The same exact rounded contact failed to join: " + error);
  events[1].attachments.front().rounded_line_spline.reset();
  require(!reconcile_intersection_events(model, events, 1e-9, &error),
          "An unproved rounded position was accepted on a slanted line");

  // Distinct positive displacements of this midpoint both round back to it.
  const Vec3 midpoint{1.5, 2.5, 3.5};
  events = {{{1, midpoint, {attachment(.5, midpoint, {3,5,7}, 1, 0x1p-58)}},
             {2, midpoint, {attachment(.5, midpoint, {3,5,7}, 1, 0x1p-57)}}}};
  require(!reconcile_intersection_events(model, events, 1e-9, &error) &&
              error.find("conflicting point identities") != std::string::npos &&
              encode(model, {}) == before,
          "Distinct spline contacts merged through identical rounded values: " + error);
}

void check_spline_intersection_with_two_rims_at_each_end()
{
  // The cut follows x=.25+y/2, z=x*y. Each end meets one chart border
  // on each surface, where the two original spatial rims are transverse.
  const auto lift = [](int side, Vec3 uv) {
    return side == 0 ? Vec3{uv.x, uv.y, uv.x * uv.y} :
                       Vec3{.75 - uv.x / 2, 1 - uv.x, 2 * uv.y - .5};
  };
  const std::array corners{Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}};
  Model model;
  std::array<Id, 2> ids;
  for (int side = 0; side < 2; ++side) {
    RationalBSplineSurface patch{1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
                                 {}, {1, 1, 1, 1}};
    for (int corner : {0, 1, 3, 2}) {
      patch.poles.push_back(lift(side, corners[corner]));
    }
    auto surface = *bspline_surface(patch);
    surface.id = model.next_id++;
    model.surfaces.push_back(surface);
    Face face;
    ids[side] = face.id = model.next_id++;
    face.surface = surface.id;
    std::array<Id, 4> vertices;
    for (size_t i = 0; i < corners.size(); ++i) {
      vertices[i] = model.next_id++;
      model.vertices.push_back({vertices[i], lift(side, corners[i])});
    }
    for (size_t i = 0; i < corners.size(); ++i) {
      const size_t next = (i + 1) % corners.size();
      const auto spatial = *line(lift(side, corners[i]), lift(side, corners[next]));
      const auto uv = std::make_shared<const Curve>(*line(corners[i], corners[next]));
      face.outer.push_back({add(model, spatial, 0, 1, vertices[i], vertices[next]), false, uv});
    }
    model.faces.push_back(std::move(face));
  }
  PlanarQuadricGraphOptions options;
  const std::array charts{SurfaceDomain{{0, 0}, {1, 1}}, SurfaceDomain{{0, 0}, {1, 1}}};
  size_t boxes = 65536, verification = 1048576;
  const auto cut = detail::collect_surface_contours(model, ids, options, boxes, verification, &charts);
  require(cut && cut->events.size() == 2 && cut->cuts.size() == 1,
          "An open spline section failed at its simultaneous chart bounds");
  for (const auto &event : cut->events) {
    require(event.attachments.size() == 2 &&
                event.attachments[0].crossing_line == event.attachments[1].edge &&
                event.attachments[1].crossing_line == event.attachments[0].edge &&
                (event.position == Vec3{.25, 0, 0} || event.position == Vec3{.75, 1, .75}),
            "The paired chart border lost its exact original crossing");
  }
  std::string error;
  const auto graph = build_intersection_graph(
      model, cut->events, cut->cuts, options.discovery.tolerance.distance, &error);
  require(graph && graph->cuts.size() == 1 && graph->partitions.size() == 4, error);
}

void check_oblique_patch_border_contact()
{
  using detail::spline_plane_meets_only_at_boundary_points;
  const auto spline = bspline_surface(
      {1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
       {{0, -.25, 0}, {1, .25, 0}, {0, .75, 0}, {1, 1.25, 1}},
       {1, 1, 1, 1}});
  require(bool(spline), "Cannot create an oblique patch border");
  const Surface plane{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 0, 1}};
  const auto check = [&](double height) {
    Model model;
    Face wall;
    const std::array corners{
        Vec3{-1, 0, -1}, Vec3{2, 0, -1}, Vec3{2, 0, height}, Vec3{-1, 0, height}};
    std::array<Id, 4> vertices;
    for (size_t i = 0; i < corners.size(); ++i) {
      vertices[i] = model.next_id++;
      model.vertices.push_back({vertices[i], corners[i]});
    }
    for (size_t i = 0; i < corners.size(); ++i) {
      const size_t next = (i + 1) % corners.size();
      wall.outer.push_back(
          {add(model, *line(corners[i], corners[next]), 0, 1, vertices[i], vertices[next]), false});
    }
    size_t work = 4096;
    return spline_plane_meets_only_at_boundary_points(
        model, {}, *spline, wall, plane, 1e-9, work);
  };
  require(check(0), "An oblique patch border was mistaken for an interior spline cut");
  require(!check(.125), "A patch entering the planar face was mistaken for a border contact");
}

void check_shared_spline_cut()
{
  // The supports intersect along (t, 1/2, t/2). The first chart uses
  // (u,v) = (t,1/2) and the second uses (u,v) = (1/2,t).
  auto lift = [](size_t side, Vec3 uv) -> Vec3 {
    if (side == 0) {
      return {uv.x,uv.y,uv.x*uv.y};
    }
    const double y = 1-uv.x;
    return {uv.y,y,uv.y*y+y-.5};
  };
  const std::array corners{Vec3{0,0,0},Vec3{1,0,0},Vec3{1,1,0},Vec3{0,1,0}};
  Model source;
  std::array<Id,2> faces;
  std::array<std::array<Id,4>,2> borders;
  std::string error;
  for (size_t side = 0; side < faces.size(); ++side) {
    RationalBSplineSurface patch;
    patch.u_count = patch.v_count = 2;
    patch.u_knots = patch.v_knots = {0,0,1,1};
    patch.weights.assign(4,1);
    for (size_t i : {0,1,3,2}) {
      patch.poles.push_back(lift(side,corners[i]));
    }
    auto support = bspline_surface(patch,&error);
    require(bool(support),error);
    support->id = source.next_id++;
    source.surfaces.push_back(*support);
    Face f;
    f.surface = support->id;
    f.orientation = side == 0 ? 1 : -1;
    std::array<Id,4> vertices;
    for (size_t i = 0; i < vertices.size(); ++i) {
      vertices[i] = source.next_id++;
      source.vertices.push_back({vertices[i],lift(side,corners[i])});
    }
    for (size_t i = 0; i < vertices.size(); ++i) {
      // Keep the parameter increasing along its chart axis, even if
      // traversal around the face goes the other way.
      const size_t next = (i+1)%vertices.size();
      const bool reversed = i >= 2;
      const size_t a = reversed ? next : i, b = reversed ? i : next;
      const auto uv = line(corners[a],corners[b],&error);
      const auto spatial = line(lift(side,corners[a]),lift(side,corners[b]),&error);
      require(uv && spatial,error);
      const Id id = add(source,*spatial,0,1,vertices[a],vertices[b]);
      borders[side][i] = id;
      f.outer.push_back({id,reversed,std::make_shared<const Curve>(*uv)});
    }
    faces[side] = f.id = source.next_id++;
    source.faces.push_back(std::move(f));
  }
  const auto before = encode(source,{});
  require(!before.empty(),"Invalid spline intersection source");
  const std::vector<IntersectionEvent> events{
      {1,{0,.5,0},{{borders[0][3],.5},{borders[1][0],.5}}},
      {2,{1,.5,.5},{{borders[0][1],.5},{borders[1][2],.5}}}};
  IntersectionCurve cut;
  cut.id = 42;
  cut.curve = *line(events[0].position,events[1].position);
  cut.first_event = 1;
  cut.last_event = 2;
  const std::array maps{
      std::make_shared<const Curve>(*line({0,.5,0},{1,.5,0})),
      std::make_shared<const Curve>(*line({.5,0,0},{.5,1,0}))};
  cut.uses = {{faces[0],false,maps[0]},{faces[1],true,maps[1]}};
  const auto graph = build_intersection_graph(source,events,std::span(&cut,1),1e-9,&error);
  require(graph && graph->cuts.size() == 1 && graph->partitions.size() == 4,error);
  const auto graph_bytes = encode(graph->model,{});
  const Id shared = graph->cuts[0].edge;
  require(edge(graph->model,shared)->vertices ==
              std::array{event_vertex(*graph,1),event_vertex(*graph,2)},
          "Shared spline cut lost its reconciled endpoints");

  // Two incident cuts use different curve parameters at one exact rim split, which rounds to
  // 1/3 in the rim's parameter. Only the first cut owns the spline that proved the split.
  Model with_rim = source;
  const Id rim = add(with_rim, *line({.5, 0, .25}, {.5, 1.5, .25}));
  IntersectionCurve first_cut = cut;
  first_cut.curve = *bspline_curve({1, {0, 0, 1, 1}, {events[0].position, events[1].position}, {1, 1}});
  first_cut.end = .5;
  first_cut.last_event = 3;
  const Vec3 contact{.5, .5, .25};
  EdgeIntersectionParameter rim_split{rim, 1. / 3, true};
  rim_split.rounded_line_spline = RoundedLineSplinePoint{first_cut.curve.spline, .5};
  const std::array shared_events{events[0], events[1],
                                 IntersectionEvent{3, contact, {rim_split}},
                                 IntersectionEvent{4, contact, {rim_split}}};
  IntersectionCurve second_cut = cut;
  second_cut.id++;
  second_cut.curve = *line(contact, events[1].position);
  second_cut.first_event = 4;
  second_cut.uses = {
      {faces[0], false, std::make_shared<const Curve>(*line({.5, .5, 0}, {1, .5, 0}))},
      {faces[1], true, std::make_shared<const Curve>(*line({.5, .5, 0}, {.5, 1, 0}))}};
  const std::array incident_cuts{first_cut, second_cut};
  const auto joined = build_intersection_graph(with_rim, shared_events, incident_cuts, 1e-9, &error);
  require(joined && joined->cuts.size() == 2 && event_vertex(*joined, 3) == event_vertex(*joined, 4),
          "Incident cuts failed to retain their shared rounded rim split: " + error);
  require(!build_intersection_graph(with_rim, shared_events, std::span(&second_cut, 1), 1e-9, &error) &&
              error.find("does not belong to the cut endpoint") != std::string::npos,
          "A rounded rim split was accepted without its proving section: " + error);

  const SurfaceDomain chart{{0,0},{1,1}};
  const std::array first{AnalyticFaceRegion{faces[0],chart}};
  const std::array second{AnalyticFaceRegion{faces[1],chart}};
  AnalyticOperandRegionOptions options;
  options.require_closed_operands = false;
  options.regions.generate_witnesses = true;
  require(!prepare_analytic_operand_regions(*graph,first,second,options,&error),
          "Spline graph entered automatic quadric crossing discovery");
  options.cuts.junctions_already_resolved = true;
  const auto result = prepare_analytic_operand_regions(*graph,first,second,options,&error);
  require(bool(result),error);
  auto closed_only = options;
  closed_only.require_closed_operands = true;
  require(!prepare_analytic_operand_regions(*graph,first,second,closed_only,&error),
          "Resolved graph mode mistaken an open spline patch for a closed operand");
  const auto &pieces = result->partition.regions;
  require(pieces.faces.size() == 4 && pieces.witnesses.size() == 4 &&
              pieces.model.edges.size() == graph->model.edges.size() &&
              result->partition.cuts.size() == 1 && result->partition.cuts[0].edge == shared &&
              result->partition.fragments.size() == 1 &&
              result->partition.fragments[0].source == graph->cuts[0].intersection &&
              result->boundary_changes.partitions.size() == 4,
          "Spline cut rebuild lost shared topology or its provenance");
  for (size_t side = 0; side < faces.size(); ++side) {
    require(result->operands[side].size() == 2,"Spline operand did not split into two regions");
    std::vector<Id> selected;
    int uses = 0, sense = 0;
    for (const auto &piece : result->operands[side]) {
      const Face &f = *face(pieces.model,piece.region.face);
      require(piece.source == faces[side] && piece.region.domain && piece.region.domain->max == chart.max &&
                  f.orientation == source.faces[side].orientation,
              "Rebuilt spline operand lost ancestry, domain or orientation");
      selected.push_back(f.id);
      for (const auto &use : f.outer) {
        if (use.edge == shared) {
          ++uses;
          sense += use.reversed ? -1 : 1;
          require(use.parameter_curve == maps[side],"Spline cut lost its chart-specific map");
        }
      }
    }
    require(uses == 2 && sense == 0,"Each spline operand needs two opposing uses of the same edge");
    const auto patch = assemble_native_faces(pieces.model,selected,false,&error);
    require(patch && patch->shells.size() == 1,error);
    for (const auto &witness : pieces.witnesses) {
      if (std::find(selected.begin(),selected.end(),witness.face) == selected.end()) {
        continue;
      }
      const auto [u,v] = witness.uv;
      require(u > 0 && u < 1 && v > 0 && v < 1 &&
                  length(witness.position-lift(side,{u,v,0})) < 1e-14,
              "Spline cut region witness is outside its chart or incorrectly evaluated");
    }
  }
  const auto bytes = encode(pieces.model,{});
  const auto loaded = decode(bytes.data(),bytes.size(),&error);
  require(loaded && encode(loaded->model,{}) == bytes,error);
  auto forged = *graph;
  forged.cuts[0].uses[0].use.parameter_curve = maps[1];
  require(!prepare_analytic_operand_regions(forged,first,second,options,&error),
          "Resolved graph mode accepted a cut map from the wrong chart");
  require(encode(source,{}) == before && encode(graph->model,{}) == graph_bytes,
          "Spline reconstruction changed its input source or graph");
}
void check_rounding_junction(const Model &crossed, const std::vector<Id> &source_faces, const std::vector<Curve> &supports,
                                  const std::array<std::array<double,2>,3> &domains,
                                  const std::array<double,3> &expected, Vec3 exact_position) {
  std::string error;
  PlanarCutCrossingOptions one_event; one_event.max_events = 1;
  std::vector<IntersectionEvent> endpoint_events;
  std::vector<IntersectionCurve> cut_curves;
  for (size_t i = 0; i < supports.size(); ++i) {
    const Id first = Id(endpoint_events.size()+1), last = first+1;
    endpoint_events.push_back({first,evaluate(supports[i],domains[i][0]),{}});
    endpoint_events.push_back({last,evaluate(supports[i],domains[i][1]),{}});
    const auto uv = std::make_shared<const Curve>(supports[i]);
    cut_curves.push_back({Id(i+1),supports[i],domains[i][0],domains[i][1],first,last,
        {{source_faces[0],false,uv},{source_faces[1],true,uv}}});
  }
  const auto input = build_intersection_graph(crossed,endpoint_events,cut_curves,1e-9,&error);
  require(bool(input),"Midpoint rounding fixture failed: "+error);
  const auto before = encode(input->model,{});
  const auto found = discover_planar_cut_crossings(*input,one_event);
  require(found.status == PlanarCutCrossings::Status::Resolved && found.events.size() == 1 &&
          found.events[0].attachments.size() == 3,
          "Midpoint root reports did not reconcile into one junction: "+found.message);
  for (size_t i = 0; i < expected.size(); ++i) {
    const double parameter = found.events[0].attachments[i].parameter;
    require(parameter == expected[i] && (parameter != 0 || !std::signbit(parameter)),
            "Exact midpoint did not choose the canonical nearest parameter");
  }
  require(length(found.events[0].position-exact_position) <= 2*std::numeric_limits<double>::epsilon(),
          "Canonical parameter construction exceeded its known coordinate error");
  const auto partition = partition_intersection_graph(*input,found.events,1e-9,&error);
  require(partition && partition->graph.cuts.size() == 6 &&
          partition->graph.model.vertices.size() == input->model.vertices.size()+1,
          "Canonical midpoint parameters failed native cut subdivision: "+error);
  auto reordered = *input;
  std::reverse(reordered.cuts.begin(),reordered.cuts.end());
  const auto repeated = discover_planar_cut_crossings(reordered,one_event);
  require(repeated.status == PlanarCutCrossings::Status::Resolved,repeated.message);
  const auto repeated_partition = partition_intersection_graph(reordered,repeated.events,1e-9,&error);
  require(repeated_partition && encode(repeated_partition->graph.model,{}) ==
          encode(partition->graph.model,{}),"Canonical midpoint depends on cut-record order");
  const auto bytes = encode(partition->graph.model,{});
  const auto reload = decode(bytes.data(),bytes.size(),&error);
  require(reload && encode(reload->model,{}) == bytes && encode(input->model,{}) == before,
          "Canonical midpoint lost native persistence or changed input");
  PlanarCutCrossingOptions exacting;
  exacting.distance_tolerance = std::numeric_limits<double>::epsilon()/4;
  const auto limited = discover_planar_cut_crossings(*input,exacting);
  require(limited.status == PlanarCutCrossings::Status::Unresolved && limited.events.empty(),
          "Canonical representative bypassed a stricter construction tolerance");
}

void check_planar_contact_at_original_spline_vertex()
{
  Model model;
  std::string error;
  const auto add_face = [&](std::span<const Vec3> corners, Vec3 u, Vec3 v, bool curved) {
    Surface plane;
    plane.id = model.next_id++;
    plane.u = u;
    plane.v = v;
    model.surfaces.push_back(plane);
    Face f;
    f.surface = plane.id;
    Id first = 0, previous = 0;
    for (size_t i = 0; i < corners.size(); ++i) {
      const size_t next = (i + 1) % corners.size();
      const Vec3 a = corners[i], b = corners[next];
      auto carrier = line(a, b);
      if (curved && (i == 0 || next == 0)) {
        const Vec3 middle{(a.x + b.x) / 2, 0, 0};
        carrier = bspline_curve({2, {0, 0, 0, 1, 1, 1}, {a, middle, b}, {1, .75, 1}});
      }
      require(carrier && append_curve(model, *carrier, 0, 1, previous, next ? 0 : first,
                                      false, nullptr, &error), error);
      const Edge &trim = model.edges.back();
      if (!first) {
        first = trim.vertices[0];
      }
      previous = trim.vertices[1];
      f.outer.push_back({trim.id, false});
    }
    f.id = model.next_id++;
    model.faces.push_back(std::move(f));
    return model.faces.back().id;
  };
  const std::array rim{Vec3{}, Vec3{1, .25, 0}, Vec3{1, 2, 0}, Vec3{-1, 2, 0},
                       Vec3{-1, .25, 0}};
  const std::array wall{Vec3{0, 0, -.125}, Vec3{0, 1.25, -.125}, Vec3{0, 1.25, 1.5},
                        Vec3{0, 0, 1.5}};
  const Id first = add_face(rim, {1, 0, 0}, {0, 1, 0}, true);
  const Id second = add_face(wall, {0, 1, 0}, {0, 0, 1}, false);
  require(validate_source(model, &error), error);
  const auto before = encode(model, {});
  for (const auto &[a, b] : {std::pair{first, second}, std::pair{second, first}}) {
    const auto result = intersect_planar_faces(model, a, b);
    require(result.status == BoundaryPlaneStatus::Resolved && result.cuts.size() == 1,
            "Original spline vertex and straight trim must name one contact: " + result.message);
    const auto contact = std::ranges::find(result.events, Vec3{}, &IntersectionEvent::position);
    require(contact != result.events.end() && contact->attachments.size() == 3 &&
                std::ranges::count_if(contact->attachments, [](const auto &hit) {
                  return hit.rounded_line_point;
                }) == 1,
            "Reconciled contact lost its incident native trims");
    require(bool(build_intersection_graph(model, result.events, result.cuts, 1e-9, &error)), error);
  }
  require(encode(model, {}) == before, "Exact contact modified the source geometry");
}
}
int main()
{
  check_planar_contact_at_original_spline_vertex();
  check_rounded_straight_trim_crossings();
  check_rounded_spline_line_contacts();
  check_spline_intersection_with_two_rims_at_each_end();
  check_oblique_patch_border_contact();
  check_shared_spline_cut();
  Model crossing;
  const Id horizontal = add(crossing,*line({-1,0,0},{1,0,0}));
  const Id vertical = add(crossing,*line({0,-1,0},{0,1,0}));
  const std::vector<IntersectionEvent> events{
      {20,{},{{horizontal,.5},{vertical,.5}}},
      {10,{},{{horizontal,.5}}},
      {30,{},{{vertical,.5}}}};
  const auto original = encode(crossing,{});
  std::string error;
  const auto graph = reconcile_intersection_events(crossing,events,1e-9,&error);
  require(bool(graph),error);
  const Id shared = event_vertex(*graph,10);
  require(event_vertex(*graph,20) == shared && event_vertex(*graph,30) == shared &&
          graph->model.vertices.size() == crossing.vertices.size()+1 &&
          graph->partitions.size() == 2,"Shared edge events produced duplicate cut vertices");
  for (const auto &v : graph->vertices)
    require(v.canonical_event == 10,"Event reconciliation did not retain canonical provenance");
  for (const auto &part : graph->partitions) {
    require(part.edges.size() == 2,"Crossing did not divide each source interval once");
    const Edge &a = *edge(graph->model,part.edges[0]), &b = *edge(graph->model,part.edges[1]);
    require(a.vertices[1] == shared && b.vertices[0] == shared && a.end == .5 && b.start == .5,
            "Intersection graph is not shared by all incident edge pieces");
  }
  auto reordered = events;
  std::reverse(reordered.begin(),reordered.end());
  const auto repeated = reconcile_intersection_events(crossing,reordered,1e-9,&error);
  require(bool(repeated) && encode(repeated->model,{}) == encode(graph->model,{}),
          "Event input order changed native topology allocation");
  require(encode(crossing,{}) == original,"Intersection graph changed its immutable source");
  const auto bytes = encode(graph->model,{});
  const auto restored = decode(bytes.data(),bytes.size(),&error);
  require(bool(restored) && encode(restored->model,{}) == bytes,
          "Shared intersection topology failed native storage");

  // Distinct endpoint identities are reconciled only by an explicit event.
  Model endpoints;
  const Id left = add(endpoints,*line({-1,0,0},{0,0,0}));
  const Id up = add(endpoints,*line({0,0,0},{0,1,0}));
  const Id a = edge(endpoints,left)->vertices[1], b = edge(endpoints,up)->vertices[0];
  require(a != b,"Endpoint identity regression fixture is already welded");
  const auto joined = reconcile_intersection_events(endpoints,std::vector<IntersectionEvent>{
      {2,{},{{left,1},{up,0}}},{1,{}, {},b}},1e-9,&error);
  require(bool(joined),error);
  require(joined->aliases.size() == 1 && joined->aliases[0].source == std::max(a,b) &&
          joined->aliases[0].vertex == std::min(a,b) &&
          edge(joined->model,left)->vertices[1] == edge(joined->model,up)->vertices[0] &&
          event_vertex(*joined,1) == event_vertex(*joined,2),
          "Explicit endpoint reconciliation lost aliases or incident topology");

  // Nearby points remain separate, including points with exactly equal coordinates.
  const auto separate = reconcile_intersection_events(Model{},std::vector<IntersectionEvent>{
      {1,{},{}},{2,{1e-10,0,0},{}},{3,{}, {}}},1e-9,&error);
  require(bool(separate) && separate->model.vertices.size() == 3 &&
          event_vertex(*separate,1) != event_vertex(*separate,2) &&
          event_vertex(*separate,1) != event_vertex(*separate,3),
          "Positional proximity silently welded distinct graph events");

  // Every native curve kind retains its source parameterization through a graph cut.
  const RationalBSplineCurve spline{2,{0,0,0,1,1,1},
      {{0,0,0},{1,1,0},{2,0,0}},{1,.7,1}};
  const std::vector<Curve> supports{
      {0,CurveKind::Line,{}, {2,0,0}},
      {0,CurveKind::Conic,{}, {1,0,0},{0,1,0}},
      {0,CurveKind::Cubic,{}, {2,1,0},{0,1,0},{0,-2,0}},
      {0,CurveKind::RationalQuadratic,{}, {1,1,0},{2,0,0},{1,.7,1}},
      *bspline_curve(spline)};
  for (const Curve &support : supports) {
    Model model;
    const Id id = add(model,support,1,0);
    const auto split = reconcile_intersection_events(model,std::vector<IntersectionEvent>{
        {1,evaluate(support,.25),{{id,.25}}},{2,evaluate(support,.75),{{id,.75}}}},1e-9,&error);
    require(bool(split),error);
    const auto &ids = split->partitions[0].edges;
    require(ids.size() == 3 && edge(split->model,ids[0])->start == 1 &&
            edge(split->model,ids[0])->end == .75 && edge(split->model,ids[2])->end == 0 &&
            edge(split->model,ids[0])->curve == model.edges[0].curve,
            "Graph reconstruction changed a native curve or descending trim");
  }
  // Two seam endpoint parameters remain distinct attachments to the same native vertex.
  Model periodic;
  Curve circle{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  const Id ring = add(periodic,circle,0,2*std::numbers::pi);
  const auto seam = reconcile_intersection_events(periodic,std::vector<IntersectionEvent>{
      {1,{1,0,0},{{ring,0},{ring,2*std::numbers::pi}}}},1e-9,&error);
  require(bool(seam),error);
  require(edge(seam->model,ring)->vertices[0] == edge(seam->model,ring)->vertices[1] &&
          edge(seam->model,ring)->start == 0 &&
          edge(seam->model,ring)->end == 2*std::numbers::pi,
          "Periodic seam reconciliation discarded a parameter occurrence");

  // A full periodic source border has two native parameters at ONE vertex.
  {
    Model closed = seam->model;
    Surface plane; plane.id = closed.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0};
    closed.surfaces.push_back(plane);
    Face a; a.id = closed.next_id++; a.surface = plane.id; a.outer = {{ring,false}};
    Face b = a; b.id = closed.next_id++; b.outer[0].reversed = true; b.orientation = -1;
    closed.faces = {a,b};
    const Curve c = *curve(closed,edge(closed,ring)->curve);
    const auto uv = std::make_shared<const Curve>(c);
    const IntersectionCurve reused{1,c,0,2*std::numbers::pi,1,1,
        {{a.id,false,uv,1e-9,true},{b.id,true,uv,1e-9,true}},ring};
    const auto result = build_intersection_graph(closed,
        std::vector<IntersectionEvent>{{1,{1,0,0},{}}},std::vector{reused},1e-9,&error);
    require(result && result->cuts.size() == 1 && encode(result->model,{}) == encode(closed,{}),
            "Reusing a closed periodic source edge lost its endpoint parameter occurrences: "+error);
  }
  // A duplicate report at the exact published-fragment quota adds ancestry,
  // not another edge or an exhausted-identity failure.
  {
    Model closed = seam->model;
    Surface plane; plane.id = closed.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0};
    closed.surfaces.push_back(plane);
    Face a; a.id = closed.next_id++; a.surface = plane.id; a.outer = {{ring,false}};
    Face b = a; b.id = closed.next_id++; b.outer[0].reversed = true; b.orientation = -1;
    closed.faces = {a,b}; const Curve c = *curve(closed,edge(closed,ring)->curve);
    const auto uv = std::make_shared<const Curve>(c);
    IntersectionCurve cut{1,c,0,2*std::numbers::pi,1,1,
        {{a.id,false,uv,1e-9,true},{b.id,true,uv,1e-9,true}},ring};
    auto duplicate = cut; duplicate.id = 2;
    const auto result = build_intersection_graph(closed,
        std::vector<IntersectionEvent>{{1,{1,0,0},{}},{2,evaluate(c,std::numbers::pi),{{ring,std::numbers::pi}}}},
        std::vector{cut,duplicate},1e-9,&error,2);
    require(result && result->cuts.size() == 2 && result->cut_sources.size() == 4,
            "Duplicate reports failed at an exactly full native fragment quota: "+error);
  }
  // A boundary split must reach both neighboring face occurrences and retain UV data.
  Model patch;
  const std::vector<Vec3> corners{{0,0,0},{2,0,0},{2,2,0},{0,2,0}};
  Id first = 0, previous = 0;
  std::vector<Coedge> outer;
  for (size_t i = 0; i < 4; ++i) {
    const Id id = add(patch,*line(corners[i],corners[(i+1)%4]),0,1,previous,i == 3 ? first : 0);
    const Edge &e = *edge(patch,id);
    if (!first) first = e.vertices[0];
    previous = e.vertices[1]; outer.push_back({id,false});
  }
  Surface plane;
  plane.id = patch.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0};
  patch.surfaces.push_back(plane);
  for (Coedge &use : outer) {
    const auto uv = planar_parameter_curve(patch,use.edge,plane.id);
    require(bool(uv),"Face graph fixture UV projection failed");
    use.parameter_curve = std::make_shared<const Curve>(*uv);
  }
  Face face;
  face.id = patch.next_id++; face.surface = plane.id; face.outer = outer;
  patch.faces.push_back(face);
  face.id = patch.next_id++; face.orientation = -1;
  std::reverse(face.outer.begin(),face.outer.end());
  for (Coedge &use : face.outer) use.reversed = true;
  patch.faces.push_back(face);
  const auto boundary = reconcile_intersection_events(patch,std::vector<IntersectionEvent>{
      {1,{1,0,0},{{outer[0].edge,.5}}}},1e-9,&error);
  require(bool(boundary),error);
  require(boundary->model.faces[0].outer.size() == 5 &&
          boundary->model.faces[1].outer.size() == 5 &&
          boundary->model.faces[0].outer[0].parameter_curve == outer[0].parameter_curve,
          "Intersection graph lost an adjacent face use or its UV geometry");
  const auto unchanged = reconcile_intersection_events(patch,{});
  require(bool(unchanged) && encode(unchanged->model,{}) == encode(patch,{}),
          "Empty graph transaction changed source geometry");
  // Reused source trims retain original support geometry and update every
  // neighboring border, even when additional events split the requested trim.
  {
    const Edge &native = *edge(patch,outer[0].edge);
    const Curve spatial = *curve(patch,native.curve);
    const auto uv = outer[0].parameter_curve;
    const auto before = encode(patch,{});
    std::vector<IntersectionEvent> endpoints{{1,evaluate(spatial,.25),{}},
        {2,evaluate(spatial,.75),{}},{3,evaluate(spatial,.5),{{native.id,.5}}}};
    IntersectionCurve reused{77,spatial,.25,.75,1,2,
        {{patch.faces[0].id,false,uv,1e-9,true},{patch.faces[1].id,true,uv,1e-9,true}},native.id};
    const auto shared = build_intersection_graph(patch,endpoints,std::vector{reused},1e-9,&error);
    require(shared && shared->cuts.size() == 2 && shared->partitions.size() == 1 &&
            shared->model.curves.size() == patch.curves.size() && shared->model.edges.size() == patch.edges.size()+3,
            "Reused interface did not retain its native support and explicit trim fragments: "+error);
    require(shared->cuts[0].intersection == 77 && shared->cuts[1].intersection == 78,
            "One-to-many reused interfaces lost deterministic intersection keys");
    for (const auto &cut : shared->cuts) for (const auto &arc : cut.uses)
      require(arc.source_boundary && arc.use.parameter_curve == uv,
              "Reused trim lost a boundary role or native parameter map");
    auto reverse = reused; std::swap(reverse.start,reverse.end);
    std::swap(reverse.first_event,reverse.last_event);
    for (auto &use : reverse.uses) use.reversed = !use.reversed;
    const auto backwards = build_intersection_graph(patch,endpoints,std::vector{reverse},1e-9,&error);
    require(backwards && encode(backwards->model,{}) == encode(shared->model,{}),
            "Descending reused trim changed native topology allocation: "+error);
    const Edge &part = *edge(shared->model,shared->cuts.front().edge);
    const double t = (part.start+part.end)/2;
    const auto divided = partition_intersection_graph(*shared,
        std::vector<IntersectionEvent>{{1,evaluate(spatial,t),{{part.id,t}}}},1e-9,&error);
    require(divided && divided->graph.cuts.size() == 3 &&
            divided->graph.model.faces[0].outer.size() == 8 && divided->graph.model.faces[1].outer.size() == 8,
            "Later reused-edge subdivision failed to propagate to both source faces: "+error);
    for (const auto &cut : divided->graph.cuts) for (const auto &arc : cut.uses)
      require(arc.source_boundary,"Later graph partition lost source boundary incidence");
    std::vector<IntersectionFaceRegionRequest> requests;
    for (const auto &f : patch.faces) requests.push_back({f.id,std::nullopt,{}});
    const auto rebuilt = split_intersection_faces(divided->graph,requests,&error);
    require(rebuilt && rebuilt->faces.size() == 2,
            "Boundary-only interfaces duplicated existing border arcs during reconstruction: "+error);
    auto forged = *shared; forged.cuts[0].uses[0].source_boundary = false;
    require(!partition_intersection_graph(forged,{},1e-9,&error) && !split_intersection_faces(forged,requests,&error),
            "Forged interior role accepted an existing boundary occurrence");
    auto bad = reused; bad.curve.u.x = std::nextafter(bad.curve.u.x,INFINITY);
    require(!build_intersection_graph(patch,endpoints,std::vector{bad},1e-9,&error),
            "Reused interface accepted altered native support coefficients");
    bad = reused; bad.uses[0].reversed = true;
    require(!build_intersection_graph(patch,endpoints,std::vector{bad},1e-9,&error),
            "Reused interface ignored original border traversal");
    bad = reused; bad.source_edge = patch.next_id;
    require(!build_intersection_graph(patch,endpoints,std::vector{bad},1e-9,&error),
            "Reused interface accepted a missing native edge");
    bad = reused; bad.end = 1.25;
    require(!build_intersection_graph(patch,endpoints,std::vector{bad},1e-9,&error),
            "Reused interface escaped its original finite trim");
    require(!build_intersection_graph(patch,endpoints,std::vector{reused},1e-9,&error,2),
            "Reused interface bypassed the event quota");
    // Several face pairs can report overlapping trims of ONE source edge.
    // One global partition must publish each native fragment only once.
    Model many = patch;
    Face third = many.faces.front(); third.id = many.next_id++; many.faces.push_back(third);
    auto second = reused; second.id = 88; second.start = .5; second.end = 1;
    second.first_event = 3; second.last_event = 4;
    second.uses[1] = {third.id,false,uv,1e-10,true};
    second.uses[0].tolerance = 1e-10;
    auto overlapping_events = endpoints;
    overlapping_events.push_back({4,evaluate(spatial,1),{}});
    const auto combined = build_intersection_graph(many,overlapping_events,std::vector{reused,second},1e-9,&error);
    require(combined && combined->cuts.size() == 3 && combined->cut_sources.size() == 4 &&
            combined->model.curves.size() == many.curves.size(),
            "Overlapping original-edge reports did not merge after one native partition: "+error);
    size_t middle = 0;
    std::map<Id,size_t> ancestry;
    for (const auto &source : combined->cut_sources) ++ancestry[source.source];
    require(ancestry[77] == 2 && ancestry[88] == 2,"Merged native interfaces lost raw cut ancestry");
    for (const auto &cut : combined->cuts) {
      const Edge &e = *edge(combined->model,cut.edge);
      if (e.start == .5 && e.end == .75) {
        ++middle; require(cut.uses.size() == 3,"Merged interval duplicated or omitted a face incidence");
        require(cut.uses[0].use.parameter_tolerance == 1e-10,
                "Merged native face maps did not retain their stricter tolerance");
      }
    }
    require(middle == 1,"Repeated source trims produced duplicate overlapping native cuts");
    const auto permuted = build_intersection_graph(many,overlapping_events,std::vector{second,reused},1e-9,&error);
    require(permuted && encode(permuted->model,{}) == encode(combined->model,{}),
            "Merged native source-edge allocation depends on input report order");
    std::swap(second.start,second.end); std::swap(second.first_event,second.last_event);
    for (auto &use : second.uses) use.reversed = !use.reversed;
    const auto reversed = build_intersection_graph(many,overlapping_events,std::vector{reused,second},1e-9,&error);
    require(reversed && reversed->cuts.size() == 3 && encode(reversed->model,{}) == encode(combined->model,{}),
            "Opposite traversal prevented native interface reconciliation: "+error);
    auto conflict = reused; conflict.id = 99; conflict.uses[0].source_boundary = false;
    require(!build_intersection_graph(many,overlapping_events,std::vector{reused,conflict},1e-9,&error),
            "Merged native source edge accepted contradictory face ownership");
    const auto bytes = encode(divided->graph.model,{});
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    require(loaded && encode(loaded->model,{}) == bytes && encode(patch,{}) == before,
            "Reused interfaces lost native persistence or changed the source");
  }
  // A cut between two perpendicular faces is one edge with two independent
  // parameter-map occurrences, and its endpoints split both source boundaries.
  Model pair;
  std::vector<std::vector<Id>> source_edges;
  std::vector<Id> source_faces;
  for (bool vertical_plane : {false,true}) {
    Surface s;
    s.id = pair.next_id++; s.u = {1,0,0};
    s.v = vertical_plane ? Vec3{0,0,1} : Vec3{0,1,0};
    pair.surfaces.push_back(s);
    const std::vector<Vec3> uv_corners{{-1,-1,0},{1,-1,0},{1,1,0},{-1,1,0}};
    Id first = 0, previous = 0;
    Face f; f.surface = s.id; f.orientation = vertical_plane ? -1 : 1;
    source_edges.emplace_back();
    for (size_t i = 0; i < 4; ++i) {
      const Vec3 a = s.u*uv_corners[i].x+s.v*uv_corners[i].y;
      const Vec3 b = s.u*uv_corners[(i+1)%4].x+s.v*uv_corners[(i+1)%4].y;
      const Id id = add(pair,*line(a,b),0,1,previous,i == 3 ? first : 0);
      const Edge &e = *edge(pair,id);
      if (!first) first = e.vertices[0];
      previous = e.vertices[1];
      source_edges.back().push_back(id); f.outer.push_back({id,false});
    }
    f.id = pair.next_id++; source_faces.push_back(f.id); pair.faces.push_back(f);
  }
  const std::vector<IntersectionEvent> ends{
      {100,{-1,0,0},{{source_edges[0][3],.5},{source_edges[1][3],.5}}},
      {200,{1,0,0},{{source_edges[0][1],.5},{source_edges[1][1],.5}}}};
  const Curve linear = *line({-1,0,0},{1,0,0});
  const RationalBSplineCurve axis_spline{2,{0,0,0,1,1,1},
      {{-1,0,0},{0,0,0},{1,0,0}},{1,.7,1}};
  const std::vector<Curve> cut_supports{
      linear,
      {0,CurveKind::Cubic,{-1,0,0},{1,0,0},{2,0,0},{-1,0,0}},
      {0,CurveKind::RationalQuadratic,{-1,0,0},{0,0,0},{1,0,0},{1,.7,1}},
      *bspline_curve(axis_spline)};
  const auto pair_original = encode(pair,{});
  for (const Curve &support : cut_supports) {
    const auto parameter = std::make_shared<const Curve>(support);
    const IntersectionCurve cut{1,support,0,1,100,200,
        {{source_faces[0],false,parameter},{source_faces[1],true,parameter}}};
    const auto graph = build_intersection_graph(pair,ends,std::vector{cut},1e-9,&error);
    require(bool(graph),error);
    require(graph->cuts.size() == 1 && graph->cuts[0].uses.size() == 2 &&
            graph->model.faces.size() == 2 && graph->model.faces[0].outer.size() == 6 &&
            graph->model.faces[1].outer.size() == 6,
            "Shared cut graph changed face count or failed boundary partitioning");
    const auto &published = graph->cuts[0];
    require(published.uses[0].use.edge == published.edge &&
            published.uses[1].use.edge == published.edge &&
            !published.uses[0].use.reversed && published.uses[1].use.reversed &&
            published.uses[0].use.parameter_curve == parameter &&
            curve(graph->model,edge(graph->model,published.edge)->curve)->kind == support.kind,
            "Cut incidences duplicated geometry or lost native parameter maps");
    const Edge &e = *edge(graph->model,published.edge);
    require(e.vertices[0] == event_vertex(*graph,100) && e.vertices[1] == event_vertex(*graph,200),
            "Cut edge does not use the graph's common endpoint vertices");
    // Ordinary wire graphs retain distinct occurrence records for seams;
    // face reconstruction still requires those seam charts to be resolved.
    auto seam_cut = cut;
    const auto separate_map = std::make_shared<const Curve>(*parameter);
    seam_cut.uses.push_back({source_faces[0],true,separate_map});
    const auto occurrences = build_intersection_graph(pair,ends,std::vector{seam_cut},1e-9,&error);
    require(occurrences && occurrences->cuts[0].uses.size() == 3 &&
            occurrences->cuts[0].uses.back().use.parameter_curve == separate_map,
            "Ordinary interior graph lost separate seam occurrences: "+error);
    const auto seam_partition = partition_intersection_graph(*occurrences,{},1e-9,&error);
    require(seam_partition && seam_partition->graph.cuts[0].uses.size() == 3,
            "Ordinary seam occurrences were lost during graph partition: "+error);
    require(!split_intersection_faces(*occurrences,
        std::vector<IntersectionFaceRegionRequest>{{source_faces[0]},{source_faces[1]}},&error),
            "Unresolved repeated seam occurrences entered ordinary face reconstruction");
    // Exercise the bridge from reconciled intersection events to actual native
    // face pieces on both incident planes, retaining one common 3D cut edge.
    std::vector<std::vector<std::vector<Coedge>>> buckets;
    for (size_t i = 0; i < 2; ++i) {
      buckets.push_back({graph->model.faces[i].outer});
      buckets.back()[0].push_back(published.uses[i].use);
    }
    std::vector<FaceRegionRequest> requests;
    for (size_t i = 0; i < 2; ++i) {
      FaceRegionOptions options;
      options.orientation = graph->model.faces[i].orientation;
      requests.push_back({graph->model.faces[i].surface,buckets[i],options,std::nullopt,true,source_faces[i]});
    }
    const auto manual_pieces = build_face_regions_batch(graph->model,requests,&error);
    require(bool(manual_pieces),error);
    std::vector<IntersectionFaceRegionRequest> split_requests{
        {source_faces[0]}, {source_faces[1]}};
    for (auto &request : split_requests) request.options.generate_witnesses = true;
    const auto graph_before_split = encode(graph->model,{});
    const auto pieces = split_intersection_faces(*graph,split_requests,&error);
    require(bool(pieces),error);
    require(encode(pieces->model,{}) == encode(manual_pieces->model,{}) &&
            pieces->witnesses.size() == 4 && encode(graph->model,{}) == graph_before_split,
            "Automatic shared-graph reconstruction changed geometry or lost witnesses");
    require(pieces->faces.size() == 4 && pieces->model.faces.size() == 6 &&
            pieces->offsets == std::vector<size_t>{0,2,4} &&
            pieces->model.edges.size() == graph->model.edges.size(),
            "Intersection graph did not reconstruct two pieces on each incident face");
    for (size_t request = 0; request < 2; ++request) {
      std::vector<bool> cut_sides;
      for (size_t i = pieces->offsets[request]; i < pieces->offsets[request+1]; ++i) {
        const auto f = std::find_if(pieces->model.faces.begin(),pieces->model.faces.end(),
                                   [&](const Face &f) { return f.id == pieces->faces[i]; });
        require(f != pieces->model.faces.end(),"Reconstructed face ID does not exist");
        require(f->orientation == graph->model.faces[request].orientation,
                "Reconstructed face lost original support orientation");
        for (const Coedge &use : f->outer)
          if (use.edge == published.edge) {
            cut_sides.push_back(use.reversed);
            require(use.parameter_curve == parameter,
                    "Face pieces lost the intersection graph UV occurrence");
          }
      }
      require(cut_sides.size() == 2 && cut_sides[0] != cut_sides[1],
              "Reconstructed incident face pieces duplicated or misdirected the cut");
    }
    const auto pieces_bytes = encode(pieces->model,{});
    const auto loaded_pieces = decode(pieces_bytes.data(),pieces_bytes.size(),&error);
    require(bool(loaded_pieces) && encode(loaded_pieces->model,{}) == pieces_bytes,
            "Intersection-to-face pipeline lost native geometry on reload");
    auto invalid_requests = split_requests;
    invalid_requests[1].options.max_visits = 0;
    require(!split_intersection_faces(*graph,invalid_requests) &&
            encode(graph->model,{}) == graph_before_split,
            "Later face reconstruction failure changed the source graph");
    invalid_requests = split_requests;
    invalid_requests[1].face = invalid_requests[0].face;
    require(!split_intersection_faces(*graph,invalid_requests),
            "Shared face reconstruction accepted duplicate requests");
    require(!split_intersection_faces(*graph,std::span(split_requests).first(1)),
            "Shared face reconstruction silently omitted a cut incidence");
    auto invalid_graph = *graph;
    invalid_graph.cuts[0].uses[1].use.edge = source_edges[1][0];
    require(!split_intersection_faces(invalid_graph,split_requests),
            "Shared face reconstruction accepted inconsistent cut-edge metadata");
    const auto cut_partition = partition_intersection_graph(*graph,
        std::vector<IntersectionEvent>{{500,evaluate(support,.5),{{published.edge,.5}}}},
        1e-9,&error);
    require(cut_partition && cut_partition->graph.cuts.size() == 2 &&
            cut_partition->fragments.size() == 2,
            "Native cut subdivision lost incident face records: "+error);
    for (const auto &fragment : cut_partition->graph.cuts) {
      const Edge &part = *edge(cut_partition->graph.model,fragment.edge);
      require(part.curve == e.curve && fragment.uses.size() == 2,
              "Cut fragmentation replaced native spatial support or lost incidences");
      for (size_t i = 0; i < fragment.uses.size(); ++i)
        require(fragment.uses[i].use.edge == fragment.edge &&
                fragment.uses[i].use.parameter_curve == published.uses[i].use.parameter_curve &&
                fragment.uses[i].use.reversed == published.uses[i].use.reversed,
                "Cut fragmentation lost original occurrence maps or traversal");
    }
    const auto fragment_faces = split_intersection_faces(cut_partition->graph,split_requests,&error);
    require(fragment_faces && fragment_faces->faces.size() == 4,
            "Fragmented native cuts failed face reconstruction: "+error);
    require(!partition_intersection_graph(*graph,
        std::vector<IntersectionEvent>{{500,evaluate(support,.5),{{published.edge,.5}}}},
        1e-9,nullptr,131072,1) && encode(graph->model,{}) == graph_before_split,
        "Fragment limit failure published a partial graph or changed source");
    const auto wire_bytes = encode(graph->model,{});
    const auto wire_restored = decode(wire_bytes.data(),wire_bytes.size(),&error);
    require(bool(wire_restored) && encode(wire_restored->model,{}) == wire_bytes,
            "Native graph wire geometry failed source storage");
    auto wrong = cut;
    wrong.uses[1].parameter_curve = std::make_shared<const Curve>(
        Curve{0,CurveKind::Line,{-1,.1,0},{2,0,0}});
    require(!build_intersection_graph(pair,ends,std::vector{cut,wrong}),
            "Invalid later cut incidence returned an earlier partial graph");
    wrong.id = 2;
    require(!build_intersection_graph(pair,ends,std::vector{cut,wrong}),
            "Wrong parameter map passed incident-face verification");
    wrong = cut; wrong.uses.resize(1);
    require(!build_intersection_graph(pair,ends,std::vector{wrong}),
            "One-sided curve was published as a resolved face-pair cut");
  }
  require(encode(pair,{}) == pair_original,"Cut graph construction mutated its source faces");
  // Two face occurrences share perpendicular planar cuts. A resolved interior
  // crossing must become one native vertex and four cut records before splitting.
  Model crossed = pair;
  crossed.faces[1].surface = crossed.faces[0].surface;
  crossed.faces[1].outer = crossed.faces[0].outer;
  const Curve cross_curve = *line({0,-1,0},{0,1,0});
  const auto horizontal_uv = std::make_shared<const Curve>(linear);
  const auto vertical_uv = std::make_shared<const Curve>(cross_curve);
  const std::vector<IntersectionEvent> cross_ends{
      {1,{-1,0,0},{{source_edges[0][3],.5}}},
      {2,{1,0,0},{{source_edges[0][1],.5}}},
      {3,{0,-1,0},{{source_edges[0][0],.5}}},
      {4,{0,1,0},{{source_edges[0][2],.5}}}};
  const std::vector<IntersectionCurve> cross_cuts{
      {10,linear,0,1,1,2,{{source_faces[0],false,horizontal_uv},{source_faces[1],true,horizontal_uv}}},
      {20,cross_curve,0,1,3,4,{{source_faces[0],false,vertical_uv},{source_faces[1],true,vertical_uv}}}};
  const auto unpartitioned = build_intersection_graph(crossed,cross_ends,cross_cuts,1e-9,&error);
  require(bool(unpartitioned),error);
  const auto cross_partition = partition_intersection_graph(*unpartitioned,
      std::vector<IntersectionEvent>{{1,{},{{unpartitioned->cuts[0].edge,.5},
                                          {unpartitioned->cuts[1].edge,.5}}}},1e-9,&error);
  require(cross_partition && cross_partition->graph.cuts.size() == 4 && cross_partition->graph.vertices.size() == 1,
          "Resolved crossing did not form four cuts at one shared vertex: "+error);
  const auto crossing_source_bytes = encode(unpartitioned->model,{});
  auto reordered_cut_graph = *unpartitioned;
  std::reverse(reordered_cut_graph.cuts.begin(),reordered_cut_graph.cuts.end());
  const auto reordered_crossing = partition_intersection_graph(reordered_cut_graph,
      std::vector<IntersectionEvent>{{1,{},{{unpartitioned->cuts[1].edge,.5},
                                          {unpartitioned->cuts[0].edge,.5}}}},1e-9,&error);
  require(reordered_crossing && encode(reordered_crossing->graph.model,{}) ==
          encode(cross_partition->graph.model,{}) && encode(unpartitioned->model,{}) == crossing_source_bytes,
          "Cut or attachment input order changed crossing topology or mutated source");
  const Id junction = cross_partition->graph.vertices[0].vertex;
  for (const auto &cut : cross_partition->graph.cuts) {
    const Edge &part = *edge(cross_partition->graph.model,cut.edge);
    require((part.vertices[0] == junction) != (part.vertices[1] == junction),
            "Crossing fragment does not terminate at the common junction");
  }
  const std::vector<IntersectionFaceRegionRequest> crossed_requests{
      {source_faces[0]}, {source_faces[1]}};
  const auto quadrants = split_intersection_faces(cross_partition->graph,crossed_requests,&error);
  require(quadrants && quadrants->faces.size() == 8 &&
          quadrants->offsets == std::vector<size_t>{0,4,8},
          "Resolved crossing did not reconstruct four quadrants per occurrence: "+error);
  const auto quadrant_bytes = encode(quadrants->model,{});
  const auto quadrant_reload = decode(quadrant_bytes.data(),quadrant_bytes.size(),&error);
  require(quadrant_reload && encode(quadrant_reload->model,{}) == quadrant_bytes,
          "Shared cut junction lost native persistence");
  const auto discovered_crossing = discover_planar_cut_crossings(*unpartitioned);
  require(discovered_crossing.status == PlanarCutCrossings::Status::Resolved &&
          discovered_crossing.events.size() == 1 && discovered_crossing.compared_pairs == 1 &&
          discovered_crossing.events[0].attachments.size() == 2 &&
          discovered_crossing.events[0].attachments[0].parameter == .5 &&
          discovered_crossing.events[0].attachments[1].parameter == .5,
          "Automatic planar cut discovery missed the transverse crossing: "+discovered_crossing.message);
  const auto automatic_crossing = partition_intersection_graph(*unpartitioned,
      discovered_crossing.events,1e-9,&error);
  require(automatic_crossing && encode(automatic_crossing->graph.model,{}) ==
          encode(cross_partition->graph.model,{}),
          "Automatically discovered junction differs from the known crossing: "+error);
  const auto automatic_quadrants = split_intersection_faces(automatic_crossing->graph,
      crossed_requests,&error);
  require(automatic_quadrants && encode(automatic_quadrants->model,{}) == quadrant_bytes,
          "Automatic crossing did not reconstruct the independently expected quadrants: "+error);
  const auto reverse_discovery = discover_planar_cut_crossings(reordered_cut_graph);
  require(reverse_discovery.status == PlanarCutCrossings::Status::Resolved,
          "Reordered cut discovery failed: "+reverse_discovery.message);
  const auto reverse_automatic = partition_intersection_graph(reordered_cut_graph,
      reverse_discovery.events,1e-9,&error);
  require(reverse_automatic && encode(reverse_automatic->graph.model,{}) ==
          encode(automatic_crossing->graph.model,{}),"Cut discovery depends on cut-record order");
  auto affine_vector = [](Vec3 p) { return Vec3{2*p.x+p.y,3*p.y,p.x+2*p.z}; };
  auto affine_point = [&](Vec3 p) { return affine_vector(p)+Vec3{10,-4,7}; };
  auto oblique_copy = [&](const IntersectionGraphResult &input) {
    auto copy = input;
    for (auto &v : copy.model.vertices) v.position = affine_point(v.position);
    for (auto &c : copy.model.curves) {
      c.origin = affine_point(c.origin); c.u = affine_vector(c.u);
      c.v = affine_vector(c.v); c.w = affine_vector(c.w);
    }
    for (auto &s : copy.model.surfaces) {
      s.origin = affine_point(s.origin); s.u = affine_vector(s.u);
      s.v = affine_vector(s.v); s.w = affine_vector(s.w);
    }
    return copy;
  };
  const auto oblique_graph = oblique_copy(*unpartitioned);
  const auto oblique_discovery = discover_planar_cut_crossings(oblique_graph);
  require(oblique_discovery.status == PlanarCutCrossings::Status::Resolved &&
          oblique_discovery.events.size() == 1 &&
          length(oblique_discovery.events[0].position-affine_point({})) < 1e-12,
          "Automatic crossing failed on translated, sheared 3D plane: "+oblique_discovery.message);
  const auto oblique_partition = partition_intersection_graph(oblique_graph,
      oblique_discovery.events,1e-9,&error);
  require(bool(oblique_partition),"Oblique discovered roots failed native graph checks: "+error);
  // Rediscovery after subdivision must preserve the already resolved graph.
  // Each X has two collinear adjacent pairs and four transverse endpoint pairs.
  for (const auto &resolved : {automatic_crossing->graph,oblique_partition->graph}) {
    const auto before = encode(resolved.model,{});
    const auto again = discover_planar_cut_crossings(resolved);
    require(again.status == PlanarCutCrossings::Status::Resolved && again.events.empty() &&
            again.compared_pairs == 6,
            "Resolved X fragments failed rediscovery: "+again.message);
    const auto unchanged = partition_intersection_graph(resolved,again.events,1e-9,&error);
    require(unchanged && encode(unchanged->graph.model,{}) == before,
            "Rediscovery changed established junction topology: "+error);
    const auto regions = split_intersection_faces(unchanged->graph,crossed_requests,&error);
    require(regions && regions->faces.size() == 8,
            "Rediscovered X lost its four regions per occurrence: "+error);
    const auto bytes = encode(unchanged->graph.model,{});
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    require(loaded && encode(loaded->model,{}) == bytes && encode(resolved.model,{}) == before,
            "Rediscovered graph lost persistence or changed input");
  }
  // Discovery-only fixtures need not yet have complete boundary-to-boundary cuts.
  auto lines_graph = [&](const std::vector<std::array<Vec3,2>> &segments, bool join = false,
                         bool descending = false) {
    std::vector<IntersectionEvent> endpoint_events;
    std::vector<IntersectionCurve> line_cuts;
    for (const auto &segment : segments) {
      const auto c = line(segment[0],segment[1]); require(bool(c),"Empty line fixture");
      std::array<Id,2> keys;
      for (int end = 0; end < 2; ++end) {
        keys[end] = 0;
        if (join)
          for (const auto &event : endpoint_events)
            if (event.position == segment[end]) keys[end] = event.id;
        if (!keys[end]) {
          keys[end] = Id(endpoint_events.size()+1);
          endpoint_events.push_back({keys[end],segment[end],{}});
        }
      }
      const auto uv = std::make_shared<const Curve>(*c);
      line_cuts.push_back({Id(line_cuts.size()+1),*c,descending ? 1. : 0.,descending ? 0. : 1.,
          keys[descending ? 1 : 0],keys[descending ? 0 : 1],
          {{source_faces[0],false,uv},{source_faces[1],true,uv}}});
    }
    const auto result = build_intersection_graph(crossed,endpoint_events,line_cuts,1e-9,&error);
    require(bool(result),"Planar discovery fixture failed: "+error);
    return *result;
  };
  const std::array<Vec3,2> across{{{-1,0,0},{1,0,0}}};
  const std::array<Vec3,2> vertical_segment{{{0,-1,0},{0,1,0}}};
  const auto descending_graph = lines_graph({across,vertical_segment},false,true);
  const auto descending_discovery = discover_planar_cut_crossings(descending_graph);
  require(descending_discovery.status == PlanarCutCrossings::Status::Resolved &&
          descending_discovery.events.size() == 1,
          "Descending original trim parameters broke cut discovery: "+descending_discovery.message);
  const auto two_crossings = lines_graph({across,{{{-.25,-1,0},{-.25,1,0}}},
                                                {{{.25,-1,0},{.25,1,0}}}});
  const auto two_found = discover_planar_cut_crossings(two_crossings);
  require(two_found.status == PlanarCutCrossings::Status::Resolved && two_found.events.size() == 2,
          "Two separate transverse crossings were not both discovered: "+two_found.message);
  PlanarCutCrossingOptions one_event; one_event.max_events = 1;
  const auto discovery_limit = discover_planar_cut_crossings(two_crossings,one_event);
  require(discovery_limit.status == PlanarCutCrossings::Status::Limit && discovery_limit.events.empty(),
          "Later discovery event cap returned an earlier partial crossing");
  PlanarCutCrossingOptions one_pair; one_pair.max_pairs = 1;
  require(discover_planar_cut_crossings(two_crossings,one_pair).status == PlanarCutCrossings::Status::Limit,
          "Planar crossing pair cap was ignored");
  const auto separated_lines = discover_planar_cut_crossings(lines_graph({
      {{{-1,.2,0},{1,.2,0}}},{{{-1,.4,0},{1,.4,0}}}}));
  require(separated_lines.status == PlanarCutCrossings::Status::Resolved && separated_lines.events.empty(),
          "Separated parallel line bounds invented a crossing");
  // Parallel diagonal supports have overlapping world boxes but are separated
  // by exactly 5*unit. Direction scale/sign and trim order must not change that.
  const double support_unit = std::ldexp(1.,-32);
  PlanarCutCrossingOptions support_policy;
  for (bool descending : {false,true}) {
    std::vector<std::array<Vec3,2>> segments{
        {{{-3,-4,0},{3,4,0}}},
        {{{6-4*support_unit,8+3*support_unit,0},
          {-6-4*support_unit,-8+3*support_unit,0}}}};
    for (int order = 0; order < 2; ++order) {
      auto parallel = lines_graph(segments,false,descending);
      const auto before = encode(parallel.model,{});
      for (double threshold : {5*support_unit,std::nextafter(5*support_unit,1.)}) {
        support_policy.distance_tolerance = threshold;
        const auto close = discover_planar_cut_crossings(parallel,support_policy);
        require(close.status == PlanarCutCrossings::Status::Unresolved && close.events.empty(),
                "Parallel support distance accepted equality or a gap below tolerance");
      }
      support_policy.distance_tolerance = std::nextafter(5*support_unit,0.);
      const auto separate = discover_planar_cut_crossings(parallel,support_policy);
      require(separate.status == PlanarCutCrossings::Status::Resolved && separate.events.empty() &&
              separate.compared_pairs == 1,
              "Parallel supports with overlapping boxes did not resolve: "+separate.message);
      const auto bytes = encode(parallel.model,{});
      const auto loaded = decode(bytes.data(),bytes.size(),&error);
      require(loaded && encode(loaded->model,{}) == bytes && bytes == before,
              "Parallel support exclusion lost native source/storage");
      parallel.model = loaded->model;
      require(discover_planar_cut_crossings(parallel,support_policy).status ==
              PlanarCutCrossings::Status::Resolved,"Parallel exclusion changed after reload");
      const auto oblique = discover_planar_cut_crossings(oblique_copy(parallel),support_policy);
      require(oblique.status == PlanarCutCrossings::Status::Resolved && oblique.events.empty(),
              "Parallel support exclusion failed in affine 3D frame: "+oblique.message);
      std::reverse(segments.begin(),segments.end());
    }
  }
  const auto parallel_crossings = lines_graph({{{{-1,-1,0},{1,1,0}}},
      {{{-1,-.875,0},{1,1.125,0}}},{{{-2,0,0},{2,0,0}}}});
  const auto two_parallel_roots = discover_planar_cut_crossings(parallel_crossings);
  require(two_parallel_roots.status == PlanarCutCrossings::Status::Resolved &&
          two_parallel_roots.events.size() == 2 && two_parallel_roots.compared_pairs == 3,
          "Parallel exclusion suppressed independent transverse roots: "+two_parallel_roots.message);
  const auto parallel_partition = partition_intersection_graph(parallel_crossings,
      two_parallel_roots.events,1e-9,&error);
  require(parallel_partition && parallel_partition->graph.cuts.size() == 7,
          "Parallel exclusion lost the expected seven mixed cut fragments: "+error);
  auto limited_parallel = one_event;
  const auto late_parallel_limit = discover_planar_cut_crossings(parallel_crossings,limited_parallel);
  require(late_parallel_limit.status == PlanarCutCrossings::Status::Limit &&
          late_parallel_limit.events.empty(),"Late parallel/crossing batch cap exposed partial events");
  // Nearby parallel supports can still have well-separated finite trims.
  // For offset (4,3)*unit along direction (3,4), the perpendicular distance
  // is only 1.4*unit, while the nearest endpoints are exactly 5*unit apart.
  // Offset (-4,3)*unit instead makes the projection ranges touch exactly.
  for (double offset_x : {4.,-4.}) {
    for (bool descending : {false,true}) {
      std::vector<std::array<Vec3,2>> segments{
          {{{-3,-4,0},{0,0,0}}},
          {{{6+offset_x*support_unit,8+3*support_unit,0},
            {offset_x*support_unit,3*support_unit,0}}}};
      for (int order = 0; order < 2; ++order) {
        auto finite = lines_graph(segments,false,descending);
        const auto before = encode(finite.model,{});
        for (double threshold : {5*support_unit,std::nextafter(5*support_unit,1.)}) {
          support_policy.distance_tolerance = threshold;
          const auto close = discover_planar_cut_crossings(finite,support_policy);
          require(close.status == PlanarCutCrossings::Status::Unresolved && close.events.empty(),
                  "Finite parallel distance accepted equality or a smaller gap");
        }
        support_policy.distance_tolerance = std::nextafter(5*support_unit,0.);
        const auto separate = discover_planar_cut_crossings(finite,support_policy);
        require(separate.status == PlanarCutCrossings::Status::Resolved && separate.events.empty() &&
                separate.compared_pairs == 1,
                "Finite parallel trims did not resolve above tolerance: "+separate.message);
        require(encode(finite.model,{}) == before,"Finite parallel separation changed source");
        const auto loaded = decode(before.data(),before.size(),&error);
        require(loaded && encode(loaded->model,{}) == before,"Finite parallel trims lost persistence");
        finite.model = loaded->model;
        require(discover_planar_cut_crossings(finite,support_policy).status ==
                PlanarCutCrossings::Status::Resolved,"Finite parallel exclusion changed on reload");
        const auto oblique = discover_planar_cut_crossings(oblique_copy(finite),support_policy);
        require(oblique.status == PlanarCutCrossings::Status::Resolved && oblique.events.empty(),
                "Finite parallel trims failed in affine 3D frame: "+oblique.message);
        std::reverse(segments.begin(),segments.end());
      }
    }
  }
  // A diagonal gap can exceed world tolerance while each coordinate gap is
  // below it. Coarse coordinate bounds cannot prove this separation.
  const double separation_unit = std::ldexp(1.,-32);
  PlanarCutCrossingOptions separation_policy;
  separation_policy.distance_tolerance = 5*separation_unit;
  const std::vector<std::array<Vec3,2>> diagonal_gap{
      {{{-3,-4,0},{0,0,0}}},
      {{{3*separation_unit,4*separation_unit,0},{3,4,0}}}};
  for (bool descending : {false,true}) {
    auto gap_graph = lines_graph(diagonal_gap,false,descending);
    const auto before = encode(gap_graph.model,{});
    for (int order = 0; order < 2; ++order) {
      // Exact distance is 5*unit: equality and smaller gaps remain unresolved.
      for (double threshold : {5*separation_unit,std::nextafter(5*separation_unit,1.)}) {
        separation_policy.distance_tolerance = threshold;
        const auto too_close = discover_planar_cut_crossings(gap_graph,separation_policy);
        require(too_close.status == PlanarCutCrossings::Status::Unresolved && too_close.events.empty(),
                "Collinear separation accepted a gap at/below world tolerance");
      }
      separation_policy.distance_tolerance = std::nextafter(5*separation_unit,0.);
      const auto separate = discover_planar_cut_crossings(gap_graph,separation_policy);
      require(separate.status == PlanarCutCrossings::Status::Resolved && separate.events.empty() &&
              separate.compared_pairs == 1,
              "Exact diagonal gap above tolerance did not resolve: "+separate.message);
      require(encode(gap_graph.model,{}) == before,"Gap discovery changed source geometry");
      std::reverse(gap_graph.cuts.begin(),gap_graph.cuts.end());
    }
    const auto bytes = encode(gap_graph.model,{});
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    require(loaded && encode(loaded->model,{}) == bytes,"Separated cuts lost persistence");
    gap_graph.model = loaded->model;
    require(discover_planar_cut_crossings(gap_graph,separation_policy).status ==
            PlanarCutCrossings::Status::Resolved,"Reloaded collinear gap changed its result");
    const auto oblique_gap = discover_planar_cut_crossings(oblique_copy(gap_graph),separation_policy);
    require(oblique_gap.status == PlanarCutCrossings::Status::Resolved && oblique_gap.events.empty(),
            "Affine 3D collinear gap did not resolve: "+oblique_gap.message);
  }
  const auto disjoint_then_crossed = lines_graph({{{{-3,-4,0},{0,0,0}}},
      {{{3*separation_unit,4*separation_unit,0},{3,4,0}}},
      {{{-2.5,-2,0},{-.5,-2,0}}}});
  const auto gap_and_crossing = discover_planar_cut_crossings(disjoint_then_crossed,separation_policy);
  require(gap_and_crossing.status == PlanarCutCrossings::Status::Resolved &&
          gap_and_crossing.events.size() == 1,
          "Proved gap interfered with another transverse crossing: "+gap_and_crossing.message);
  const auto partition_gap = partition_intersection_graph(disjoint_then_crossed,
      gap_and_crossing.events,1e-9,&error);
  require(partition_gap && partition_gap->graph.cuts.size() == 5,
          "Proved gap lost cut fragments in mixed discovery: "+error);
  // The bounds overlap in every used axis, and the directions are nearly
  // parallel. The signed distances must exclude the entire second segment.
  const double small_tilt = std::ldexp(1., -42);
  for (bool descending : {false, true}) {
    const auto separated = lines_graph({{{{-3,-4,0},{3,4,0}}},
        {{{-2,-5,0},{4,3+small_tilt,0}}}}, false, descending);
    for (const auto &graph : {separated, oblique_copy(separated)}) {
      const auto result = discover_planar_cut_crossings(graph);
      require(result.status == PlanarCutCrossings::Status::Resolved && result.events.empty() &&
                  result.compared_pairs == 1,
              "Nearly parallel finite cuts lost their separation: " + result.message);
    }
    const auto crossing = lines_graph({{{{-3,-4,0},{3,4,0}}},
        {{{-3,-4-small_tilt,0},{3,4+small_tilt,0}}}}, false, descending);
    const auto unresolved = discover_planar_cut_crossings(crossing);
    require(unresolved.status == PlanarCutCrossings::Status::Unresolved &&
                unresolved.events.empty(),
            "Nearly parallel crossing was incorrectly excluded");
  }
  // Different support origins/scales, reversed directions and descending trims
  // still describe adjacent segments at an already shared vertex.
  for (bool descending : {false,true}) {
    auto adjacent = lines_graph({{{{-2,0,0},{0,0,0}}},{{{3,0,0},{0,0,0}}}},true,descending);
    const auto before = encode(adjacent.model,{});
    for (int order = 0; order < 2; ++order) {
      const auto contact = discover_planar_cut_crossings(adjacent);
      require(contact.status == PlanarCutCrossings::Status::Resolved && contact.events.empty(),
              "Collinear shared endpoint failed original trim orientation: "+contact.message);
      require(encode(adjacent.model,{}) == before,"Adjacent discovery changed native geometry");
      std::reverse(adjacent.cuts.begin(),adjacent.cuts.end());
    }
  }
  for (const auto &unsafe : std::vector<IntersectionGraphResult>{
      lines_graph({{{{0,0,0},{2,0,0}}},{{{0,0,0},{1,0,0}}}},true),
      lines_graph({{{{-1,0,0},{0,0,0}}},{{{1e-20,0,0},{1,0,0}}}}),
      lines_graph({{{{-1,0,0},{0,0,0}}},{{{0,0,0},{1,1e-14,0}}}},true)}) {
    const auto contact = discover_planar_cut_crossings(unsafe);
    require(contact.status == PlanarCutCrossings::Status::Unresolved && contact.events.empty(),
            "Overlap or near-parallel bend passed as adjacent trims");
  }
  // Exact collinear contact can explicitly alias distinct native endpoints.
  for (bool descending : {false,true}) {
    auto distinct = lines_graph({{{{-2,0,0},{0,0,0}}},{{{3,0,0},{0,0,0}}}},false,descending);
    const auto before = encode(distinct.model,{});
    const auto found = discover_planar_cut_crossings(distinct);
    require(found.status == PlanarCutCrossings::Status::Resolved && found.events.size() == 1 &&
            found.events[0].attachments.size() == 2 && found.events[0].vertex != 0,
            "Distinct collinear endpoint identities failed contact discovery: "+found.message);
    const auto joined = partition_intersection_graph(distinct,found.events,1e-9,&error);
    require(joined && joined->graph.aliases.size() == 1 && joined->graph.cuts.size() == 2 &&
            joined->graph.model.vertices.size()+1 == distinct.model.vertices.size(),
            "Collinear contact did not alias existing vertices without subdividing cuts: "+error);
    const auto again = discover_planar_cut_crossings(joined->graph);
    require(again.status == PlanarCutCrossings::Status::Resolved && again.events.empty(),
            "Collinear contact rediscovery changed its resolved identity: "+again.message);
    std::reverse(distinct.cuts.begin(),distinct.cuts.end());
    const auto reordered = discover_planar_cut_crossings(distinct);
    const auto joined_reordered = partition_intersection_graph(distinct,reordered.events,1e-9,&error);
    require(reordered.status == PlanarCutCrossings::Status::Resolved && joined_reordered &&
            encode(joined_reordered->graph.model,{}) == encode(joined->graph.model,{}) &&
            encode(distinct.model,{}) == before,"Collinear contact depends on cut record order");
    const auto bytes = encode(joined->graph.model,{});
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    require(loaded && encode(loaded->model,{}) == bytes,"Collinear endpoint alias lost persistence");
    const auto oblique_contact = discover_planar_cut_crossings(oblique_copy(distinct));
    require(oblique_contact.status == PlanarCutCrossings::Status::Resolved &&
            oblique_contact.events.size() == 1,"Affine collinear endpoint contact failed");
  }
  auto split_x_ends = cross_ends;
  split_x_ends.push_back({5,{}, {}}); split_x_ends.push_back({6,{}, {}});
  auto split_x_cuts = cross_cuts;
  split_x_cuts[0].end = .5; split_x_cuts[0].last_event = 5;
  auto right_x_cut = cross_cuts[0];
  right_x_cut.id = 30; right_x_cut.start = .5; right_x_cut.first_event = 6;
  split_x_cuts.push_back(right_x_cut);
  const auto split_x = build_intersection_graph(crossed,split_x_ends,split_x_cuts,1e-9,&error);
  require(bool(split_x),"Split X endpoint fixture failed: "+error);
  const auto split_x_found = discover_planar_cut_crossings(*split_x,one_event);
  require(split_x_found.status == PlanarCutCrossings::Status::Resolved &&
          split_x_found.events.size() == 1 && split_x_found.events[0].attachments.size() == 3,
          "Collinear and transverse contacts did not form one shared event: "+split_x_found.message);
  const auto split_x_partition = partition_intersection_graph(*split_x,split_x_found.events,1e-9,&error);
  require(split_x_partition && split_x_partition->graph.aliases.size() == 1 &&
          split_x_partition->graph.cuts.size() == 4,
          "Mixed contact did not preserve four X fragments and one alias: "+error);
  const auto split_x_faces = split_intersection_faces(split_x_partition->graph,crossed_requests,&error);
  require(split_x_faces && split_x_faces->faces.size() == 8,
          "Mixed collinear contact failed four quadrants per face occurrence: "+error);
  auto split_x_limit = one_event; split_x_limit.max_junction_visits = 1;
  const auto contact_limit = discover_planar_cut_crossings(*split_x,split_x_limit);
  require(contact_limit.status == PlanarCutCrossings::Status::Limit && contact_limit.events.empty(),
          "Collinear contact bypassed atomic reconciliation work budget");
  auto offset_adjacent = lines_graph({{{{-1,0,0},{0,0,0}}},{{{0,0,0},{1,0,0}}}},true);
  const Id offset_curve = edge(offset_adjacent.model,offset_adjacent.cuts[1].edge)->curve;
  for (auto &c : offset_adjacent.model.curves)
    if (c.id == offset_curve) c.origin.x = 1e-20;
  for (auto &use : offset_adjacent.cuts[1].uses) {
    auto map = std::make_shared<Curve>(*use.use.parameter_curve);
    map->origin.x = 1e-20; use.use.parameter_curve = map;
  }
  const auto false_contact = discover_planar_cut_crossings(offset_adjacent);
  require(false_contact.status == PlanarCutCrossings::Status::Unresolved && false_contact.events.empty(),
          "Shared vertex and sub-tolerance offset replaced exact endpoint equality: "+false_contact.message);
  const auto outside_trim = discover_planar_cut_crossings(lines_graph({
      {{{0,0,0},{.5,.5,0}}},{{{0,.45,0},{.4,.55,0}}}}));
  require(outside_trim.status == PlanarCutCrossings::Status::Resolved && outside_trim.events.empty(),
          "Infinite support crossing outside finite trims became an event");
  const auto endpoint_graph = lines_graph({{{{0,0,0},{1,0,0}}},{{{0,0,0},{0,1,0}}}},true);
  const auto existing_endpoint = discover_planar_cut_crossings(endpoint_graph);
  require(existing_endpoint.status == PlanarCutCrossings::Status::Resolved && existing_endpoint.events.empty(),
          "Existing shared transverse endpoint invented another event: "+existing_endpoint.message);
  auto tee_ends = cross_ends;
  tee_ends[2] = {3,{}, {}};
  auto tee_cuts = cross_cuts;
  tee_cuts[1].start = .5;  // Native endpoint is at parameter .5, not zero.
  const auto tee_graph = build_intersection_graph(crossed,tee_ends,tee_cuts,1e-9,&error);
  require(bool(tee_graph),"T junction fixture failed: "+error);
  const auto tee_before = encode(tee_graph->model,{});
  const Id tee_vertex = edge(tee_graph->model,tee_graph->cuts[1].edge)->vertices[0];
  const auto tee_found = discover_planar_cut_crossings(*tee_graph);
  require(tee_found.status == PlanarCutCrossings::Status::Resolved && tee_found.events.size() == 1 &&
          tee_found.events[0].vertex == tee_vertex &&
          tee_found.events[0].attachments[0].parameter == .5 &&
          tee_found.events[0].attachments[1].parameter == .5,
          "Exact endpoint incidence did not discover a native T junction: "+tee_found.message);
  const auto tee_partition = partition_intersection_graph(*tee_graph,tee_found.events,1e-9,&error);
  require(tee_partition && tee_partition->graph.cuts.size() == 3 &&
          tee_partition->graph.model.vertices.size() == tee_graph->model.vertices.size(),
          "T junction did not reuse its endpoint while splitting the other cut: "+error);
  for (const auto &cut : tee_partition->graph.cuts) {
    const Edge &e = *edge(tee_partition->graph.model,cut.edge);
    require((e.vertices[0] == tee_vertex) != (e.vertices[1] == tee_vertex),
            "T fragment lost its shared endpoint");
  }
  const auto tee_faces = split_intersection_faces(tee_partition->graph,crossed_requests,&error);
  require(tee_faces && tee_faces->faces.size() == 6 &&
          tee_faces->offsets == std::vector<size_t>{0,3,6},
          "Discovered T junction did not reconstruct three regions per occurrence: "+error);
  const auto tee_bytes = encode(tee_faces->model,{});
  const auto tee_reload = decode(tee_bytes.data(),tee_bytes.size(),&error);
  require(tee_reload && encode(tee_reload->model,{}) == tee_bytes &&
          encode(tee_graph->model,{}) == tee_before,"T junction lost native storage or changed source");
  auto reordered_tee = *tee_graph;
  std::reverse(reordered_tee.cuts.begin(),reordered_tee.cuts.end());
  const auto reordered_tee_found = discover_planar_cut_crossings(reordered_tee);
  require(reordered_tee_found.status == PlanarCutCrossings::Status::Resolved,
          "Reordered T discovery failed: "+reordered_tee_found.message);
  const auto reordered_tee_partition = partition_intersection_graph(reordered_tee,
      reordered_tee_found.events,1e-9,&error);
  require(reordered_tee_partition && encode(reordered_tee_partition->graph.model,{}) ==
          encode(tee_partition->graph.model,{}),"T junction topology depends on cut-record order");
  const auto oblique_tee = discover_planar_cut_crossings(oblique_copy(*tee_graph));
  require(oblique_tee.status == PlanarCutCrossings::Status::Resolved && oblique_tee.events.size() == 1 &&
          oblique_tee.events[0].vertex == tee_vertex,
          "Exact T junction failed after affine transformation: "+oblique_tee.message);
  std::swap(tee_cuts[1].start,tee_cuts[1].end);
  std::swap(tee_cuts[1].first_event,tee_cuts[1].last_event);
  const auto reversed_tee = build_intersection_graph(crossed,tee_ends,tee_cuts,1e-9,&error);
  require(bool(reversed_tee),error);
  const auto reversed_tee_found = discover_planar_cut_crossings(*reversed_tee);
  require(reversed_tee_found.status == PlanarCutCrossings::Status::Resolved &&
          reversed_tee_found.events.size() == 1 &&
          reversed_tee_found.events[0].attachments[1].parameter == .5,
          "Descending T trim lost the original native endpoint parameter: "+reversed_tee_found.message);
  const auto distinct_endpoints = lines_graph({{{{0,0,0},{1,0,0}}},{{{0,0,0},{0,1,0}}}});
  const auto endpoint_found = discover_planar_cut_crossings(distinct_endpoints);
  require(endpoint_found.status == PlanarCutCrossings::Status::Resolved && endpoint_found.events.size() == 1 &&
          endpoint_found.events[0].vertex != 0,
          "Exact transverse endpoint equality failed explicit junction discovery: "+endpoint_found.message);
  const auto endpoints_joined = partition_intersection_graph(distinct_endpoints,endpoint_found.events,1e-9,&error);
  require(endpoints_joined && endpoints_joined->graph.aliases.size() == 1 &&
          endpoints_joined->graph.model.vertices.size()+1 == distinct_endpoints.model.vertices.size(),
          "Discovered exact endpoint contact did not reconcile native identities: "+error);
  // Double evaluation rounds 1-10*.1 to zero, but the exact dyadic coefficient
  // expression is nonzero. Rounded position equality must not establish incidence.
  const Curve rounded_endpoint{0,CurveKind::Line,{0,1,0},{0,-10,0}};
  require(evaluate(rounded_endpoint,.1).y == 0,"Rounded-incidence fixture lost its cancellation");
  auto rounded_ends = tee_ends;
  rounded_ends[3] = {4,{0,-1,0},{{source_edges[0][0],.5}}};
  auto rounded_cuts = cross_cuts;
  rounded_cuts[1].curve = rounded_endpoint;
  rounded_cuts[1].start = .1; rounded_cuts[1].end = .2;
  for (auto &use : rounded_cuts[1].uses)
    use.parameter_curve = std::make_shared<const Curve>(rounded_endpoint);
  const auto rounded_graph = build_intersection_graph(crossed,rounded_ends,rounded_cuts,1e-9,&error);
  require(bool(rounded_graph),"Rounded-incidence fixture failed: "+error);
  const auto rounded_found = discover_planar_cut_crossings(*rounded_graph);
  require(rounded_found.status == PlanarCutCrossings::Status::Unresolved && rounded_found.events.empty(),
          "Rounded endpoint equality silently welded a non-incident native endpoint");
  const Curve diagonal = *line({-1,-1,0},{1,1,0});
  const auto diagonal_uv = std::make_shared<const Curve>(diagonal);
  auto multi_ends = cross_ends;
  multi_ends.push_back({5,{-1,-1,0},{{source_edges[0][0],0}}});
  multi_ends.push_back({6,{1,1,0},{{source_edges[0][2],0}}});
  auto multi_cuts = cross_cuts;
  multi_cuts.push_back({30,diagonal,0,1,5,6,
      {{source_faces[0],false,diagonal_uv},{source_faces[1],true,diagonal_uv}}});
  const auto multi_graph = build_intersection_graph(crossed,multi_ends,multi_cuts,1e-9,&error);
  require(bool(multi_graph),"Multiway junction fixture failed: "+error);
  const auto multi_before = encode(multi_graph->model,{});
  const auto multi_found = discover_planar_cut_crossings(*multi_graph,one_event);
  require(multi_found.status == PlanarCutCrossings::Status::Resolved && multi_found.events.size() == 1 &&
          multi_found.events[0].attachments.size() == 3 && multi_found.compared_pairs == 3,
          "Three crossings did not establish one multiway junction: "+multi_found.message);
  const auto multi_partition = partition_intersection_graph(*multi_graph,multi_found.events,1e-9,&error);
  require(multi_partition && multi_partition->graph.cuts.size() == 6 &&
          multi_partition->graph.model.vertices.size() == multi_graph->model.vertices.size()+1,
          "Multiway junction did not produce six fragments at one new vertex: "+error);
  const auto known_multi = partition_intersection_graph(*multi_graph,
      std::vector<IntersectionEvent>{{1,{},{{multi_graph->cuts[0].edge,.5},
                                          {multi_graph->cuts[1].edge,.5},
                                          {multi_graph->cuts[2].edge,.5}}}},1e-9,&error);
  require(known_multi && encode(known_multi->graph.model,{}) == encode(multi_partition->graph.model,{}),
          "Discovered multiway topology differs from independently supplied roots");
  const auto multi_faces = split_intersection_faces(multi_partition->graph,crossed_requests,&error);
  require(multi_faces && multi_faces->faces.size() == 12 &&
          multi_faces->offsets == std::vector<size_t>{0,6,12},
          "Multiway junction did not reconstruct six regions per occurrence: "+error);
  const auto multi_bytes = encode(multi_faces->model,{});
  const auto multi_reload = decode(multi_bytes.data(),multi_bytes.size(),&error);
  require(multi_reload && encode(multi_reload->model,{}) == multi_bytes &&
          encode(multi_graph->model,{}) == multi_before,
          "Multiway topology lost native persistence or changed source");
  auto reversed_multi = *multi_graph;
  std::reverse(reversed_multi.cuts.begin(),reversed_multi.cuts.end());
  const auto reversed_multi_found = discover_planar_cut_crossings(reversed_multi,one_event);
  require(reversed_multi_found.status == PlanarCutCrossings::Status::Resolved,reversed_multi_found.message);
  const auto reversed_multi_partition = partition_intersection_graph(reversed_multi,
      reversed_multi_found.events,1e-9,&error);
  require(reversed_multi_partition && encode(reversed_multi_partition->graph.model,{}) ==
          encode(multi_partition->graph.model,{}),"Multiway junction depends on cut-record order");
  const auto oblique_multi = discover_planar_cut_crossings(oblique_copy(*multi_graph),one_event);
  require(oblique_multi.status == PlanarCutCrossings::Status::Resolved && oblique_multi.events.size() == 1 &&
          oblique_multi.events[0].attachments.size() == 3,
          "Multiway junction failed on an affine 3D plane: "+oblique_multi.message);
  PlanarCutCrossingOptions small_junction_budget; small_junction_budget.max_junction_visits = 4;
  const auto limited_multi = discover_planar_cut_crossings(*multi_graph,small_junction_budget);
  require(limited_multi.status == PlanarCutCrossings::Status::Limit && limited_multi.events.empty() &&
          limited_multi.junction_visits == small_junction_budget.max_junction_visits,
          "Later junction reconciliation limit leaked a partial event");
  auto mixed_ends = tee_ends;
  mixed_ends.push_back({5,{1,1,0},{{source_edges[0][2],0}}});
  auto mixed_cuts = cross_cuts;
  mixed_cuts[1].start = .5;
  const Curve diagonal_branch = *line({},{1,1,0});
  const auto diagonal_branch_uv = std::make_shared<const Curve>(diagonal_branch);
  mixed_cuts.push_back({30,diagonal_branch,0,1,3,5,
      {{source_faces[0],false,diagonal_branch_uv},{source_faces[1],true,diagonal_branch_uv}}});
  const auto mixed_graph = build_intersection_graph(crossed,mixed_ends,mixed_cuts,1e-9,&error);
  require(bool(mixed_graph),error);
  const auto mixed_found = discover_planar_cut_crossings(*mixed_graph,one_event);
  require(mixed_found.status == PlanarCutCrossings::Status::Resolved && mixed_found.events.size() == 1 &&
          mixed_found.events[0].attachments.size() == 3 && mixed_found.events[0].vertex,
          "Endpoint branches did not join the same native multiway vertex: "+mixed_found.message);
  const auto mixed_partition = partition_intersection_graph(*mixed_graph,mixed_found.events,1e-9,&error);
  require(mixed_partition && mixed_partition->graph.model.vertices.size() == mixed_graph->model.vertices.size(),
          "Mixed multiway junction duplicated its stored endpoint: "+error);
  const auto mixed_faces = split_intersection_faces(mixed_partition->graph,crossed_requests,&error);
  require(mixed_faces && mixed_faces->faces.size() == 8,
          "Mixed multiway junction did not reconstruct four regions per occurrence: "+error);
  // Sparse face incidences discover two separate event components before a
  // third pair proves that they refer to the same junction. A final one-event
  // output cap must permit this intermediate state and the transitive merge.
  auto sparse_graph = lines_graph({across,vertical_segment,
      {{{-1,-1,0},{1,1,0}}},{{{-1,1,0},{1,-1,0}}}});
  std::array<Id,5> sparse_faces;
  const Face sparse_template = sparse_graph.model.faces[0];
  for (Id &id : sparse_faces) {
    Face f = sparse_template; id = f.id = sparse_graph.model.next_id++;
    sparse_graph.model.faces.push_back(f);
  }
  const std::array<std::array<int,2>,4> sparse_incidence{{{{0,3}},{{1,4}},{{1,2}},{{0,2}}}};
  for (size_t i = 0; i < sparse_graph.cuts.size(); ++i)
    for (int j = 0; j < 2; ++j)
      sparse_graph.cuts[i].uses[j].face = sparse_faces[sparse_incidence[i][j]];
  const auto sparse_found = discover_planar_cut_crossings(sparse_graph,one_event);
  require(sparse_found.status == PlanarCutCrossings::Status::Resolved && sparse_found.events.size() == 1 &&
          sparse_found.events[0].attachments.size() == 4 && sparse_found.compared_pairs == 3,
          "Transitive junction merge failed at exact final output cap: "+sparse_found.message);
  const auto sparse_partition = partition_intersection_graph(sparse_graph,sparse_found.events,1e-9,&error);
  require(sparse_partition && sparse_partition->graph.cuts.size() == 8,
          "Transitive junction did not partition all four native cuts: "+error);
  const auto five_graph = lines_graph({across,vertical_segment,
      {{{-1,-1,0},{1,1,0}}},{{{-1,1,0},{1,-1,0}}},{{{-1,-.5,0},{1,.5,0}}}});
  const auto attachment_limited = discover_planar_cut_crossings(five_graph,one_event);
  require(attachment_limited.status == PlanarCutCrossings::Status::Limit && attachment_limited.events.empty(),
          "Final junction attachment budget did not fail atomically");
  PlanarCutCrossingOptions two_event_capacity; two_event_capacity.max_events = 2;
  const auto five_found = discover_planar_cut_crossings(five_graph,two_event_capacity);
  require(five_found.status == PlanarCutCrossings::Status::Resolved && five_found.events.size() == 1 &&
          five_found.events[0].attachments.size() == 5,
          "General junction reconciliation lost incident cuts: "+five_found.message);
  // All three exact line roots are 1/3, which has no exact double representation.
  // Native geometry remains unmodified; root identity uses rational witnesses.
  auto fraction_cuts = multi_cuts;
  for (auto &cut : fraction_cuts) {
    cut.curve.u = cut.curve.u*1.5;
    cut.end = 2./3;
    for (auto &use : cut.uses) use.parameter_curve = std::make_shared<const Curve>(cut.curve);
  }
  const auto fraction_graph = build_intersection_graph(crossed,multi_ends,fraction_cuts,1e-9,&error);
  require(bool(fraction_graph),"Fractional junction fixture failed: "+error);
  const auto fraction_before = encode(fraction_graph->model,{});
  const auto fraction_found = discover_planar_cut_crossings(*fraction_graph,one_event);
  require(fraction_found.status == PlanarCutCrossings::Status::Resolved && fraction_found.events.size() == 1 &&
          fraction_found.events[0].attachments.size() == 3,
          "One-third root witnesses did not establish one junction: "+fraction_found.message);
  for (const auto &attachment : fraction_found.events[0].attachments)
    require(attachment.parameter == 1./3,"Fractional witness changed native root representatives");
  const auto fraction_partition = partition_intersection_graph(*fraction_graph,fraction_found.events,1e-9,&error);
  require(fraction_partition && fraction_partition->graph.cuts.size() == 6,
          "Fractional roots failed native subdivision: "+error);
  const auto fraction_faces = split_intersection_faces(fraction_partition->graph,crossed_requests,&error);
  require(fraction_faces && fraction_faces->faces.size() == 12 &&
          fraction_faces->offsets == std::vector<size_t>{0,6,12},
          "Fractional junction did not reconstruct six regions per occurrence: "+error);
  const auto fraction_bytes = encode(fraction_faces->model,{});
  const auto fraction_reload = decode(fraction_bytes.data(),fraction_bytes.size(),&error);
  require(fraction_reload && encode(fraction_reload->model,{}) == fraction_bytes &&
          encode(fraction_graph->model,{}) == fraction_before,
          "Fractional junction lost persistence or changed source geometry");
  const auto oblique_fraction = discover_planar_cut_crossings(oblique_copy(*fraction_graph),one_event);
  require(oblique_fraction.status == PlanarCutCrossings::Status::Resolved &&
          oblique_fraction.events.size() == 1 && oblique_fraction.events[0].attachments.size() == 3,
          "Fractional junction failed on an affine 3D plane: "+oblique_fraction.message);
  auto reversed_fraction_graph = *fraction_graph;
  std::reverse(reversed_fraction_graph.cuts.begin(),reversed_fraction_graph.cuts.end());
  const auto reversed_fraction = discover_planar_cut_crossings(reversed_fraction_graph,one_event);
  require(reversed_fraction.status == PlanarCutCrossings::Status::Resolved,reversed_fraction.message);
  const auto reversed_fraction_partition = partition_intersection_graph(reversed_fraction_graph,
      reversed_fraction.events,1e-9,&error);
  require(reversed_fraction_partition && encode(reversed_fraction_partition->graph.model,{}) ==
          encode(fraction_partition->graph.model,{}),"Fractional junction depends on cut-record order");
  // A tiny, representable origin offset changes the true line roots even though
  // the shared-edge double representatives still round to the same 1/3 value.
  auto nearby_fraction_cuts = fraction_cuts;
  const Curve tiny_offset{0,CurveKind::Line,{0,1e-20,0},{3,3,0}};
  nearby_fraction_cuts[2].curve = tiny_offset;
  nearby_fraction_cuts[2].start = -1./3;
  nearby_fraction_cuts[2].end = 1./3;
  for (auto &use : nearby_fraction_cuts[2].uses)
    use.parameter_curve = std::make_shared<const Curve>(tiny_offset);
  const auto nearby_fraction_graph = build_intersection_graph(crossed,multi_ends,
      nearby_fraction_cuts,1e-9,&error);
  require(bool(nearby_fraction_graph),"Nearby fractional root fixture failed: "+error);
  const auto nearby_fraction = discover_planar_cut_crossings(*nearby_fraction_graph);
  require(nearby_fraction.status == PlanarCutCrossings::Status::Unresolved && nearby_fraction.events.empty(),
          "Distinct exact roots were merged through their equal rounded parameters");
  auto projected_fraction_graph = *fraction_graph;
  const Id projected_curve = edge(projected_fraction_graph.model,projected_fraction_graph.cuts[2].edge)->curve;
  for (auto &c : projected_fraction_graph.model.curves)
    if (c.id == projected_curve) c.origin.z = 1e-20;
  const auto projected_fraction = discover_planar_cut_crossings(projected_fraction_graph);
  require(projected_fraction.status == PlanarCutCrossings::Status::Unresolved &&
          projected_fraction.events.empty(),"Rational root proof ignored a nonzero third coordinate");
  auto mixed_fraction_cuts = multi_cuts;
  const std::array<double,3> fraction_factors{1.5,2.5,3.5};
  for (size_t i = 0; i < mixed_fraction_cuts.size(); ++i) {
    auto &cut = mixed_fraction_cuts[i];
    cut.curve.u = cut.curve.u*fraction_factors[i];
    cut.end = 1/fraction_factors[i];
    for (auto &use : cut.uses) use.parameter_curve = std::make_shared<const Curve>(cut.curve);
  }
  const auto mixed_fraction_graph = build_intersection_graph(crossed,multi_ends,mixed_fraction_cuts,1e-9,&error);
  require(bool(mixed_fraction_graph),error);
  const auto mixed_fraction_found = discover_planar_cut_crossings(*mixed_fraction_graph,one_event);
  require(mixed_fraction_found.status == PlanarCutCrossings::Status::Resolved &&
          mixed_fraction_found.events.size() == 1 && mixed_fraction_found.events[0].attachments.size() == 3,
          "Different root denominators did not establish one junction: "+mixed_fraction_found.message);
  const std::array<double,3> expected_fractions{1./3,1./5,1./7};
  for (size_t i = 0; i < expected_fractions.size(); ++i)
    require(mixed_fraction_found.events[0].attachments[i].parameter == expected_fractions[i],
            "Different rational witnesses lost their native parameter representatives");
  const auto mixed_fraction_partition = partition_intersection_graph(*mixed_fraction_graph,
      mixed_fraction_found.events,1e-9,&error);
  require(bool(mixed_fraction_partition),error);
  const auto mixed_fraction_faces = split_intersection_faces(mixed_fraction_partition->graph,crossed_requests,&error);
  require(mixed_fraction_faces && mixed_fraction_faces->faces.size() == 12,
          "Different rational witnesses failed native face reconstruction: "+error);
  // Exact roots halfway between adjacent doubles require a deterministic stored
  // parameter. Different projected pair calculations must certify the same cell.
  const double half_ulp = std::ldexp(1.,-53);
  const std::array<std::array<double,2>,3> positive_domains{{{{0,2}},{{0,2}},{{0,2}}}};
  std::vector<Curve> midpoint_curves(3);
  midpoint_curves[0].origin = {-1,0,0}; midpoint_curves[0].u = {1,0,0};
  midpoint_curves[1].origin = {half_ulp,-1,0}; midpoint_curves[1].u = {0,1,0};
  midpoint_curves[2].origin = {-1+half_ulp,-1,0}; midpoint_curves[2].u = {1,1,0};
  check_rounding_junction(crossed,source_faces,midpoint_curves,
      positive_domains,{1,1,1},{half_ulp,0,0});
  // This tie lies between an odd lower significand and an even upper one;
  // the smaller-value rule deliberately chooses the lower neighbor.
  midpoint_curves[1].origin.x = 3*half_ulp;
  midpoint_curves[2].origin.x = -1+3*half_ulp;
  check_rounding_junction(crossed,source_faces,midpoint_curves,
      positive_domains,{std::nextafter(1.,2.),1,1},{3*half_ulp,0,0});
  const std::array<std::array<double,2>,3> negative_domains{{{{-2,0}},{{0,2}},{{-1,1}}}};
  midpoint_curves[0].origin.x = 1;
  midpoint_curves[1].origin.x = -half_ulp;
  midpoint_curves[2].origin = {-half_ulp,0,0};
  check_rounding_junction(crossed,source_faces,midpoint_curves,
      negative_domains,{std::nextafter(-1.,-2.),1,0},{-half_ulp,0,0});
  for (const auto &ambiguous : std::vector<IntersectionGraphResult>{
      lines_graph({across,across}),
      lines_graph({across,{{{-1,-1e-14,0},{1,1e-14,0}}}}),
      lines_graph({across,{{{0,1e-10,0},{0,1,0}}}}),
      lines_graph({across,{{{0,-1e-10,0},{0,1,0}}}}),
      lines_graph({{{{0,0,0},{1,0,0}}},{{{1e-10,0,0},{1e-10,1,0}}}}),
      lines_graph({across,vertical_segment,{{{1e-10,-1,0},{1e-10,1,0}}}})}) {
    const auto ambiguous_found = discover_planar_cut_crossings(ambiguous);
    require(ambiguous_found.status == PlanarCutCrossings::Status::Unresolved && ambiguous_found.events.empty(),
            "Ambiguous overlap, endpoint or multiple-root contact returned topology");
  }
  auto skew_graph = lines_graph({across,vertical_segment});
  const Id skew_edge_id = skew_graph.cuts[1].edge;
  const Edge skew_edge = *edge(skew_graph.model,skew_edge_id);
  for (auto &c : skew_graph.model.curves)
    if (c.id == skew_edge.curve) { c.origin.z = -1e-10; c.u.z = 6e-10; }
  for (auto &v : skew_graph.model.vertices)
    if (v.id == skew_edge.vertices[0]) v.position.z = -1e-10;
    else if (v.id == skew_edge.vertices[1]) v.position.z = 5e-10;
  PlanarCutCrossingOptions strict_crossing; strict_crossing.distance_tolerance = 1e-12;
  const auto skew_found = discover_planar_cut_crossings(skew_graph,strict_crossing);
  require(skew_found.status == PlanarCutCrossings::Status::Unresolved && skew_found.events.empty(),
          "Projection-only crossing ignored stricter world-space disagreement: "+skew_found.message);
  auto malformed_graph = *unpartitioned;
  malformed_graph.cuts[0].uses[0].use.parameter_curve.reset();
  require(discover_planar_cut_crossings(malformed_graph).status ==
          PlanarCutCrossings::Status::InvalidInput,"Discovery accepted missing incidence maps");
  auto nonlinear_graph = *unpartitioned;
  for (auto &c : nonlinear_graph.model.curves)
    if (c.id == edge(nonlinear_graph.model,nonlinear_graph.cuts[0].edge)->curve)
      c.kind = CurveKind::Cubic;
  require(discover_planar_cut_crossings(nonlinear_graph).status ==
          PlanarCutCrossings::Status::Unresolved,"Unsupported cut kind was silently skipped");
  PlanarCutCrossingOptions invalid_crossing;
  invalid_crossing.distance_tolerance = std::numeric_limits<double>::quiet_NaN();
  require(discover_planar_cut_crossings(*unpartitioned,invalid_crossing).status ==
          PlanarCutCrossings::Status::InvalidInput,"Discovery accepted an invalid tolerance");
  require(encode(unpartitioned->model,{}) == crossing_source_bytes,
          "Automatic crossing discovery changed source topology");
  // A closed interior branch shares one seam vertex and one native conic edge.
  Model loop_source;
  Surface large_plane;
  large_plane.id = loop_source.next_id++; large_plane.u = {1,0,0}; large_plane.v = {0,1,0};
  loop_source.surfaces.push_back(large_plane);
  Face planar;
  planar.surface = large_plane.id;
  const std::vector<Vec3> large_corners{{-2,-2,0},{2,-2,0},{2,2,0},{-2,2,0}};
  Id large_first = 0, large_previous = 0;
  for (size_t i = 0; i < 4; ++i) {
    const Id id = add(loop_source,*line(large_corners[i],large_corners[(i+1)%4]),
                      0,1,large_previous,i == 3 ? large_first : 0);
    const Edge &e = *edge(loop_source,id);
    if (!large_first) large_first = e.vertices[0];
    large_previous = e.vertices[1]; planar.outer.push_back({id,false});
  }
  planar.id = loop_source.next_id++; loop_source.faces.push_back(planar);
  Surface sphere;
  sphere.id = loop_source.next_id++; sphere.kind = SurfaceKind::Sphere;
  sphere.u = {1,0,0}; sphere.v = {0,1,0}; sphere.w = {0,0,1};
  loop_source.surfaces.push_back(sphere);
  const double latitude = -.4;
  const Id rim_edge = add(loop_source,{0,CurveKind::Conic,{0,0,std::sin(latitude)},
      {std::cos(latitude),0,0},{0,std::cos(latitude),0}},0,2*std::numbers::pi);
  // Reconcile the existing coincident endpoint identities of this closed support
  // directly in the fixture, independently of the new interior branch vertex.
  Edge *rim = nullptr;
  for (Edge &e : loop_source.edges) if (e.id == rim_edge) rim = &e;
  rim->vertices[1] = rim->vertices[0];
  Face spherical;
  spherical.id = loop_source.next_id++; spherical.surface = sphere.id;
  spherical.outer = {{rim_edge,false}}; loop_source.faces.push_back(spherical);
  const auto sphere_uv = std::make_shared<const Curve>(Curve{0,CurveKind::Line,{}, {1,0,0}});
  const auto plane_uv = std::make_shared<const Curve>(circle);
  const IntersectionCurve closed{3,circle,0,2*std::numbers::pi,1,1,
      {{spherical.id,false,sphere_uv},{planar.id,true,plane_uv}}};
  const auto closed_graph = build_intersection_graph(loop_source,
      std::vector<IntersectionEvent>{{1,{1,0,0},{}}},std::vector{closed},1e-9,&error);
  require(bool(closed_graph),error);
  const Edge &closed_edge = *edge(closed_graph->model,closed_graph->cuts[0].edge);
  require(closed_edge.vertices[0] == closed_edge.vertices[1] &&
          closed_edge.start == 0 && closed_edge.end == 2*std::numbers::pi,
          "Interior closed intersection was opened or polygonized");

  // Connect complete analytic support discovery to automatically verified maps
  // and shared native graph edges. The caller supplies the two regular chart
  // intervals and the known interior trim membership, not a partial search trace.
  const auto analytic_section = intersect_surfaces(loop_source,sphere,large_plane);
  require(analytic_section && analytic_section->state == SurfaceIntersectionState::Curves &&
          analytic_section->curves.size() == 1,"Analytic sphere graph section failed");
  const Curve &analytic = analytic_section->curves[0];
  const double pi = std::numbers::pi;
  std::vector<IntersectionCurve> mapped_cuts;
  for (int half = 0; half < 2; ++half) {
    const double start = half*pi, end = (half+1)*pi;
    const SurfaceDomain sphere_chart{{start+pi/2-.1,-.2},{end+pi/2+.1,.2}};
    const auto maps = map_intersection_curve(analytic,{0,0,{},start,end},
        {sphere,large_plane},{sphere_chart,{{-2,-2},{2,2}}});
    require(maps.status == ParameterCurveStatus::Verified && maps.curves[0] && maps.curves[1],
            "Analytic cut maps could not enter shared graph: "+maps.message);
    mapped_cuts.push_back({Id(half+1),analytic,start,end,Id(half+1),Id(half == 0 ? 2 : 1),
        {{spherical.id,false,std::make_shared<const Curve>(*maps.curves[0])},
         {planar.id,true,std::make_shared<const Curve>(*maps.curves[1])}}});
  }
  const auto loop_before = encode(loop_source,{});
  const auto mapped_graph = build_intersection_graph(loop_source,
      std::vector<IntersectionEvent>{{1,evaluate(analytic,0),{}},{2,evaluate(analytic,pi),{}}},
      mapped_cuts,1e-9,&error);
  require(bool(mapped_graph) && mapped_graph->cuts.size() == 2,
          "Generated intersection maps failed graph publication: "+error);
  const Edge &first_half = *edge(mapped_graph->model,mapped_graph->cuts[0].edge);
  const Edge &second_half = *edge(mapped_graph->model,mapped_graph->cuts[1].edge);
  require(first_half.vertices[1] == second_half.vertices[0] &&
          second_half.vertices[1] == first_half.vertices[0] && first_half.end == pi &&
          second_half.start == pi &&
          curve(mapped_graph->model,first_half.curve)->kind == CurveKind::Conic &&
          mapped_graph->cuts[0].uses.size() == 2 && mapped_graph->cuts[1].uses.size() == 2,
          "Analytic mapped cut lost shared endpoints, native conic or paired incidences");
  const auto mapped_bytes = encode(mapped_graph->model,{});
  const auto mapped_reload = decode(mapped_bytes.data(),mapped_bytes.size(),&error);
  require(bool(mapped_reload) && encode(mapped_reload->model,{}) == mapped_bytes &&
          encode(loop_source,{}) == loop_before,
          "Mapped cut graph changed source geometry or lost maps on save/reload");
  require(!reconcile_intersection_events(crossing,std::vector<IntersectionEvent>{
      {1,{.1,0,0},{{horizontal,.5}}}}),"Conflicting event position accepted");
  require(!reconcile_intersection_events(crossing,std::vector<IntersectionEvent>{
      {1,{},{{99999,.5}}}}),"Missing source edge accepted");
  require(!reconcile_intersection_events(crossing,std::vector<IntersectionEvent>{
      {1,{},{{horizontal,2}}}}),"Out-of-domain graph attachment accepted");
  require(!reconcile_intersection_events(crossing,std::vector<IntersectionEvent>{
      {1,{},{}},{1,{}, {}}}),"Repeated event identity accepted");
  require(!reconcile_intersection_events(crossing,events,1e-9,nullptr,1),"Event budget ignored");
  Model overflow;
  overflow.next_id = std::numeric_limits<Id>::max();
  require(!reconcile_intersection_events(overflow,std::vector<IntersectionEvent>{{1,{}, {}}}),
          "Graph identity counter overflow accepted");
  require(encode(crossing,{}) == original,"Failed graph transaction changed source data");
  {
  // End-to-end operand collection -> shared graph -> cut crossing -> regions.
  // Open planar patches with shared boundary endpoint IDs isolate this pipeline;
  // they are not a closed-body Boolean fixture.
  Model pipeline;
  auto patch = [&](Vec3 u, Vec3 v, Vec3 origin = Vec3{}) {
    Surface support; support.id = pipeline.next_id++; support.u = u; support.v = v;
    support.origin = origin; pipeline.surfaces.push_back(support);
    const std::array<Vec3,8> uv{{{-1,-1,0},{0,-1,0},{1,-1,0},{1,0,0},
                                {1,1,0},{0,1,0},{-1,1,0},{-1,0,0}}};
    Face f; f.surface = support.id;
    for (size_t i = 0; i < uv.size(); ++i) {
      const Vec3 a = origin+u*uv[i].x+v*uv[i].y;
      const Vec3 b = origin+u*uv[(i+1)%uv.size()].x+v*uv[(i+1)%uv.size()].y;
      Id first = 0, last = 0;
      for (const auto &vertex : pipeline.vertices) {
        if (vertex.position == a) first = vertex.id;
        if (vertex.position == b) last = vertex.id;
      }
      const Id e = add(pipeline,*line(a,b),0,1,first,last);
      const auto map = planar_parameter_curve(pipeline,e,support.id,1e-9,&error);
      require(bool(map),"Pipeline fixture map failed: "+error);
      f.outer.push_back({e,false,std::make_shared<const Curve>(*map)});
    }
    f.id = pipeline.next_id++; pipeline.faces.push_back(f); return f.id;
  };
  const Id xy = patch({1,0,0},{0,1,0});
  const Id xz = patch({1,0,0},{0,0,1});
  const Id yz = patch({0,1,0},{0,0,1});
  const Id remote = patch({1,0,0},{0,1,0},{0,0,4});
  const auto pipeline_before = encode(pipeline,{});
  const std::vector<Id> operand_a{xy}, operand_b{xz,yz};
  PlanarFaceGroupRegionOptions pipeline_options;
  pipeline_options.regions.generate_witnesses = true;
  pipeline_options.max_faces = 8; // Exact combined candidate count.
  const auto complete = split_planar_face_groups(pipeline,operand_a,operand_b,pipeline_options,&error);
  require(complete && complete->source_faces == std::vector<Id>{xy,xz,yz} &&
          complete->regions.offsets == std::vector<size_t>{0,4,6,8} &&
          complete->regions.faces.size() == 8 && complete->regions.witnesses.size() == 8 &&
          complete->cuts.size() == 4 && complete->fragments.size() == 4 &&
          complete->junction_changes.vertices.size() == 1,
          "Whole planar face-group path did not reconstruct expected pieces: "+error);
  require(complete->boundary_changes.vertices.size() == 4 &&
          complete->junction_changes.partitions.size() == 2,
          "Face-group pipeline lost separate boundary/junction provenance");
  require(complete->operands[0].size() == 4 && complete->operands[1].size() == 4,
          "Complete operand lists omitted reconstructed faces");
  for (size_t i = 0; i < complete->regions.faces.size(); ++i) {
    const auto &piece = complete->operands[i < 4 ? 0 : 1][i < 4 ? i : i-4];
    const Id parent = i < 4 ? xy : i < 6 ? xz : yz;
    require(piece.face == complete->regions.faces[i] && piece.source == parent &&
            piece.face != parent && blender::solid::face(complete->regions.model,piece.face),
            "Candidate face list retained an old face or lost its source owner");
  }
  const auto result_bytes = encode(complete->regions.model,{});
  const auto restored = decode(result_bytes.data(),result_bytes.size(),&error);
  require(restored && encode(restored->model,{}) == result_bytes && encode(pipeline,{}) == pipeline_before,
          "Whole planar pipeline changed input or lost native persistence");
  const auto swapped = split_planar_face_groups(pipeline,std::vector<Id>{yz,xz},operand_a,
                                                pipeline_options,&error);
  require(swapped && swapped->source_faces == complete->source_faces &&
          encode(swapped->regions.model,{}) == result_bytes,
          "Whole planar pipeline depends on operand/face order: "+error);
  for (size_t operand = 0; operand < 2; ++operand) {
    const auto &forward = complete->operands[operand];
    const auto &reverse = swapped->operands[1-operand];
    require(forward.size() == reverse.size(),"Operand reversal changed candidate count");
    for (size_t i = 0; i < forward.size(); ++i)
      require(forward[i].face == reverse[i].face && forward[i].source == reverse[i].source,
              "Operand reversal lost face ownership");
  }
  auto with_untouched_options = pipeline_options; with_untouched_options.max_faces = 9;
  const auto with_untouched = split_planar_face_groups(pipeline,std::vector<Id>{remote,xy},
      operand_b,with_untouched_options,&error);
  require(with_untouched && with_untouched->operands[0].size() == 5 &&
          with_untouched->operands[1].size() == 4 &&
          with_untouched->operands[0].back().face == remote &&
          with_untouched->operands[0].back().source == remote &&
          encode(with_untouched->regions.model,{}) == result_bytes,
          "Untouched operand face was omitted or duplicated during reconstruction: "+error);
  with_untouched_options.max_faces = 8;
  require(!split_planar_face_groups(pipeline,std::vector<Id>{remote,xy},operand_b,
                                    with_untouched_options,&error),
          "Candidate face budget failed to count untouched geometry");
  auto seven_faces = pipeline_options; seven_faces.max_faces = 7;
  require(!split_planar_face_groups(pipeline,operand_a,operand_b,seven_faces,&error),
          "Candidate face cap published a partially collected operand");
  const auto collected_pipeline = intersect_planar_face_groups(pipeline,operand_a,operand_b);
  const auto manual_graph = build_intersection_graph(pipeline,collected_pipeline.events,
                                                     collected_pipeline.cuts,1e-9,&error);
  require(bool(manual_graph),error);
  const auto manual_roots = discover_planar_cut_crossings(*manual_graph);
  const auto manual_partition = partition_intersection_graph(*manual_graph,manual_roots.events,1e-9,&error);
  require(bool(manual_partition),error);
  std::vector<IntersectionFaceRegionRequest> manual_requests;
  for (Id id : {xy,xz,yz}) {
    IntersectionFaceRegionRequest request; request.face = id;
    request.options.generate_witnesses = true; manual_requests.push_back(request);
  }
  const auto manual_regions = split_intersection_faces(manual_partition->graph,manual_requests,&error);
  require(manual_regions && encode(manual_regions->model,{}) == result_bytes,
          "Whole planar path differs from independently connected stages: "+error);
  const auto empty_pipeline = split_planar_face_groups(pipeline,operand_a,std::vector<Id>{remote},{},&error);
  require(empty_pipeline && empty_pipeline->source_faces.empty() && empty_pipeline->cuts.empty() &&
          empty_pipeline->regions.offsets == std::vector<size_t>{0} &&
          encode(empty_pipeline->regions.model,{}) == pipeline_before,
          "Empty face-group pipeline changed the native source: "+error);
  require(empty_pipeline->operands[0].size() == 1 && empty_pipeline->operands[1].size() == 1 &&
          empty_pipeline->operands[0][0].face == xy && empty_pipeline->operands[0][0].source == xy &&
          empty_pipeline->operands[1][0].face == remote && empty_pipeline->operands[1][0].source == remote,
          "Empty intersection erased operand ownership");
  auto empty_options = pipeline_options; empty_options.max_faces = 1;
  require(!split_planar_face_groups(pipeline,operand_a,std::vector<Id>{remote},empty_options,&error),
          "Empty intersections bypassed the complete operand face budget");
  for (size_t invalid_cap : {size_t(0),size_t(131073)}) {
    empty_options.max_faces = invalid_cap;
    require(!split_planar_face_groups(pipeline,operand_a,std::vector<Id>{remote},empty_options,&error),
            "Invalid complete operand face cap was accepted");
  }
  for (int stage = 0; stage < 4; ++stage) {
    auto limited = pipeline_options;
    if (stage == 0) limited.max_pairs = 1;
    if (stage == 1) limited.crossings.max_junction_visits = 1;
    if (stage == 2) limited.max_cuts = 2; // two collected cuts become four fragments.
    if (stage == 3) limited.regions.max_visits = 1;
    require(!split_planar_face_groups(pipeline,operand_a,operand_b,limited,&error) &&
            encode(pipeline,{}) == pipeline_before,
            "Later planar pipeline failure returned geometry or changed source");
  }
  auto mixed_tolerance = pipeline_options; mixed_tolerance.regions.tolerance = 1e-8;
  require(!split_planar_face_groups(pipeline,operand_a,operand_b,mixed_tolerance,&error),
          "Planar pipeline accepted inconsistent stage tolerances");
  }
  {
    Model bodies;
    auto tetra = [&](Vec3 origin, double size = 4, Model *destination = nullptr) {
      Model &target = destination ? *destination : bodies;
      const std::array<Vec3,4> points{origin,origin+Vec3{size,0,0},origin+Vec3{0,size,0},origin+Vec3{0,0,size}};
      std::array<Id,4> vertices;
      for (int i = 0; i < 4; ++i) {
        vertices[i] = target.next_id++; target.vertices.push_back({vertices[i],points[i]});
      }
      const std::array<std::array<int,3>,4> triangles{{{{0,2,1}},{{0,1,3}},{{0,3,2}},{{1,2,3}}}};
      std::map<std::array<int,2>,Id> edges;
      std::vector<Id> faces;
      for (const auto &triangle : triangles) {
        Surface support; support.id = target.next_id++; support.origin = points[triangle[0]];
        support.u = points[triangle[1]]-support.origin; support.v = points[triangle[2]]-support.origin;
        target.surfaces.push_back(support);
        Face f; f.surface = support.id;
        for (int i = 0; i < 3; ++i) {
          const int a = triangle[i], b = triangle[(i+1)%3];
          const std::array<int,2> key{std::min(a,b),std::max(a,b)};
          if (!edges.contains(key))
            edges[key] = add(target,*line(points[a],points[b]),0,1,vertices[a],vertices[b]);
          const Id id = edges.at(key);
          const auto map = planar_parameter_curve(target,id,support.id,1e-9,&error);
          require(bool(map),"Closed tetrahedron fixture map failed: "+error);
          f.outer.push_back({id,edge(target,id)->vertices[0] != vertices[a],
                             std::make_shared<const Curve>(*map)});
        }
        f.id = target.next_id++; target.faces.push_back(f); faces.push_back(f.id);
      }
      return faces;
    };
    const auto a = tetra({});
    const auto b = tetra({.5,.75,1});
    const auto distant = tetra({8,9,10});
    const auto inner = tetra({.5,.5,.5},.5);
    auto triangle = [&](double left, double right) {
      const std::array<Vec3,3> points{{{left,.5,.5},{right,.5,.5},{left,1,.5}}};
      std::array<Id,3> vertices;
      for (int i = 0; i < 3; ++i) {
        vertices[i] = bodies.next_id++; bodies.vertices.push_back({vertices[i],points[i]});
      }
      Surface support; support.id = bodies.next_id++; support.origin = {0,0,.5};
      support.u = {1,0,0}; support.v = {0,1,0}; bodies.surfaces.push_back(support);
      Face f; f.surface = support.id;
      for (int i = 0; i < 3; ++i) {
        const int next = (i+1)%3;
        const Id e = add(bodies,*line(points[i],points[next]),0,1,vertices[i],vertices[next]);
        const auto map = planar_parameter_curve(bodies,e,support.id,1e-9,&error);
        require(bool(map),error);
        f.outer.push_back({e,false,std::make_shared<const Curve>(*map)});
      }
      f.id = bodies.next_id++; bodies.faces.push_back(f); return f.id;
    };
    const Id touching_triangle = triangle(0,.5);
    const Id tiny_crossing_triangle = triangle(-1e-12,.5);
    auto hole_face = [&](double notch, bool two_holes = false,
                         double notch_left = 1.5, double notch_right = 2.5) {
      Surface support; support.id = bodies.next_id++;
      support.u = {1,0,0}; support.v = {0,1,-1}; bodies.surfaces.push_back(support);
      auto loop = [&](std::vector<Vec3> points, bool reverse) {
        if (reverse) std::reverse(points.begin(),points.end());
        std::vector<Id> vertices;
        for (Vec3 point : points) {
          const Id id = bodies.next_id++; vertices.push_back(id); bodies.vertices.push_back({id,point});
        }
        std::vector<Coedge> uses;
        for (size_t i = 0; i < points.size(); ++i) {
          const size_t next = (i+1)%points.size();
          const Id e = add(bodies,*line(points[i],points[next]),0,1,vertices[i],vertices[next]);
          const auto map = planar_parameter_curve(bodies,e,support.id,1e-9,&error);
          require(bool(map),error); uses.push_back({e,false,std::make_shared<const Curve>(*map)});
        }
        return uses;
      };
      Face f; f.surface = support.id;
      f.outer = loop({{-2,-3,3},{12,-3,3},{12,3,-3},{-2,3,-3}},false);
      f.holes.push_back(loop({{-.5,-1,1},{4.5,-1,1},{4.5,1,-1},{notch_right,1,-1},
                              {notch_right,notch,-notch},{notch_left,notch,-notch},{notch_left,1,-1},{-.5,1,-1}},true));
      if (two_holes)
        f.holes.push_back(loop({{5.5,-1,1},{10.5,-1,1},{10.5,1,-1},{5.5,1,-1}},true));
      f.id = bodies.next_id++; bodies.faces.push_back(f); return f.id;
    };
    const Id concave_void = hole_face(.5);
    const Id notched_material = hole_face(-.5);
    const Id vertex_contact_void = hole_face(0);
    const Id exterior_segment = hole_face(-.5,false,0,4);
    const Id two_voids = hole_face(.5,true);
    const auto second_contact_body = tetra({6,0,0});
    const auto before = encode(bodies,{});
    PlanarFaceGroupRegionOptions closed_options; closed_options.require_closed_operands = true;
    const auto closed = split_planar_face_groups(bodies,a,b,closed_options,&error);
    require(bool(closed),"Closed intersecting tetrahedra failed planar partition: "+error);
    require(closed->cuts.size() == 3 && closed->regions.faces.size() == 8 &&
            closed->operands[0].size() == 5 && closed->operands[1].size() == 7 &&
            closed->operand_shells[0].size() == 1 && closed->operand_shells[1].size() == 1,
            "Closed tetrahedra did not retain expected pieces and shell components");
    const std::array<std::vector<Id>,2> original_faces{a,b};
    for (size_t operand = 0; operand < 2; ++operand) {
      std::vector<Id> candidates;
      for (const auto &piece : closed->operands[operand]) candidates.push_back(piece.face);
      require(closed->operand_shells[operand][0] == candidates,
              "Closed-shell report lost candidate identities/order");
      const auto old_volume = measure_native_shell_volumes(bodies,original_faces[operand],0,&error);
      const auto new_volume = measure_native_shell_volumes(closed->regions.model,candidates,0,&error);
      require(old_volume && new_volume && old_volume->size() == 1 && new_volume->size() == 1 &&
              (*new_volume)[0].sign == ShellVolumeSign::Positive &&
              std::abs((*old_volume)[0].signed_volume-64./6.) < 1e-10 &&
              std::abs((*new_volume)[0].signed_volume-64./6.) < 1e-10,
              "Planar partition changed an operand's diagnostic volume: "+error);
    }
    // A cut boundary may lie on an opposite support while the entire open
    // material region stays strictly on one side. Prove this from native lines,
    // rather than treating a witness alone as whole-face classification.
    PlanarRegionClassificationOptions halfspaces;
    halfspaces.allow_boundary_contact = true;
    std::array<std::vector<Id>,2> cut_faces;
    for (size_t operand = 0; operand < 2; ++operand)
      for (const auto &piece : closed->operands[operand]) cut_faces[operand].push_back(piece.face);
    const auto cut_first = classify_separated_planar_regions(closed->regions.model,cut_faces[0],
        cut_faces[1],BooleanOperand::First,halfspaces,&error);
    const auto cut_second = classify_separated_planar_regions(closed->regions.model,cut_faces[1],
        cut_faces[0],BooleanOperand::Second,halfspaces,&error);
    require(cut_first && cut_second,"Cut-region halfspace classification failed: "+error);
    size_t first_inside = 0, first_outside = 0, first_unresolved = 0;
    size_t second_inside = 0, second_outside = 0;
    for (const auto &state : *cut_first) {
      first_inside += state.membership == FaceRegionMembership::Inside;
      first_outside += state.membership == FaceRegionMembership::Outside;
      first_unresolved += state.membership == FaceRegionMembership::Unresolved;
    }
    for (const auto &state : *cut_second) {
      second_inside += state.membership == FaceRegionMembership::Inside;
      second_outside += state.membership == FaceRegionMembership::Outside;
    }
    // Exact native plane lines and representable border roots preserve incidence.
    // The wrapping face needs bounded contacts proved inside its convex hole.
    require(first_inside == 1 && first_outside == 4 && first_unresolved == 0 &&
            second_inside == 3 && second_outside == 4,
            "Exact halfspace counts: first " + std::to_string(first_inside) + "/" +
            std::to_string(first_outside) + "/" + std::to_string(first_unresolved) +
            "; second " + std::to_string(second_inside) + "/" + std::to_string(second_outside));
    std::vector<ClassifiedFaceRegion> crossing_membership = *cut_first;
    crossing_membership.insert(crossing_membership.end(),cut_second->begin(),cut_second->end());
    // Independent analytic oracle: overlap is a tetrahedron of side 4-.5-.75-1.
    const double overlap_volume = 1.75*1.75*1.75/6.;
    for (BooleanOperation operation : {BooleanOperation::Union,BooleanOperation::Intersect,
                                       BooleanOperation::Subtract}) {
      const auto selected = select_boolean_face_regions(closed->regions.model,crossing_membership,
                                                         operation,&error);
      require(bool(selected),"Intersecting planar selection failed: "+error);
      const auto assembled = assemble_native_faces(selected->model,selected->kept,true,&error);
      require(assembled && assembled->shells.size() == 1,
              "Intersecting planar Boolean did not form one closed manifold shell: "+error);
      const auto volumes = measure_native_shell_volumes(assembled->model,selected->kept,0,&error);
      require(volumes && volumes->size() == 1,error);
      const double expected = operation == BooleanOperation::Union ? 128./6.-overlap_volume :
          operation == BooleanOperation::Intersect ? overlap_volume : 64./6.-overlap_volume;
      require(std::abs(volumes->front().signed_volume-expected) < 1e-10,
              "Intersecting planar Boolean disagrees with analytic overlap volume");
    }
    for (BooleanOperation operation : {BooleanOperation::Union,BooleanOperation::Intersect,
                                       BooleanOperation::Subtract}) {
      const auto complete = boolean_planar_face_groups(bodies,a,b,operation,{},&error);
      require(complete && complete->shells.size() == 1,
              "Atomic planar Boolean failed crossing operands: "+error);
      std::vector<Id> result_faces;
      for (const auto &f : complete->model.faces) result_faces.push_back(f.id);
      const auto volumes = measure_native_shell_volumes(complete->model,result_faces,0,&error);
      const double expected = operation == BooleanOperation::Union ? 128./6.-overlap_volume :
          operation == BooleanOperation::Intersect ? overlap_volume : 64./6.-overlap_volume;
      require(volumes && volumes->size() == 1 &&
              std::abs(volumes->front().signed_volume-expected) < 1e-10,
              "Atomic planar Boolean has incorrect analytic volume: "+error);
      if (operation == BooleanOperation::Union) {
        Model chain_source = complete->model;
        const auto third = tetra({1.25,1.5,1.75},4,&chain_source);
        const auto chain_before = encode(chain_source,{});
        for (BooleanOperation next : {BooleanOperation::Union,BooleanOperation::Intersect,
                                       BooleanOperation::Subtract}) {
          const auto chain = boolean_planar_face_groups(chain_source,result_faces,third,next,{},&error);
          require(chain && chain->shells.size() == 1,
                  "Boolean of an already Booleaned native solid failed: "+error);
          std::vector<Id> chain_faces;
          for (const auto &f : chain->model.faces) chain_faces.push_back(f.id);
          const auto chain_volumes = measure_native_shell_volumes(chain->model,chain_faces,0,&error);
          const double expected_chain = next == BooleanOperation::Union ? 192./6.-2*overlap_volume :
              next == BooleanOperation::Intersect ? overlap_volume : 128./6.-2*overlap_volume;
          require(chain_volumes && chain_volumes->size() == 1 &&
                  std::abs(chain_volumes->front().signed_volume-expected_chain) < 1e-10 &&
                  encode(chain_source,{}) == chain_before,
                  "Chained planar Boolean changed its source or has incorrect volume: "+error);
          const auto bytes = encode(chain->model,{});
          const auto restored = decode(bytes.data(),bytes.size(),&error);
          require(restored && encode(restored->model,{}) == bytes,
                  "Chained planar result lost persistence: "+error);
        }
      }
    }
    const auto empty_boolean = boolean_planar_face_groups(bodies,a,distant,
        BooleanOperation::Intersect,{},&error);
    require(empty_boolean && empty_boolean->model.faces.empty() && empty_boolean->shells.empty(),
            "Empty planar intersection was treated as a failed operation: "+error);
    for (BooleanOperation operation : {BooleanOperation::Union,BooleanOperation::Intersect,
                                       BooleanOperation::Subtract}) {
      const auto nested_result = boolean_planar_face_groups(bodies,a,inner,operation,{},&error);
      require(bool(nested_result),"Atomic contained-solid Boolean failed: "+error);
      std::vector<Id> nested_faces;
      for (const auto &f : nested_result->model.faces) nested_faces.push_back(f.id);
      const auto volumes = measure_native_shell_volumes(nested_result->model,nested_faces,0,&error);
      require(bool(volumes),error);
      double volume = 0; for (const auto &shell : *volumes) volume += shell.signed_volume;
      const double expected = operation == BooleanOperation::Union ? 64./6. :
          operation == BooleanOperation::Intersect ? 1./48. : 64./6.-1./48.;
      require(std::abs(volume-expected) < 1e-10 &&
              nested_result->shells.size() == (operation == BooleanOperation::Subtract ? 2 : 1),
              "Atomic contained-solid Boolean lost volume or cavity topology");
    }
    const auto disconnected = boolean_planar_face_groups(bodies,a,distant,BooleanOperation::Union,{},&error);
    require(disconnected && disconnected->shells.size() == 2,
            "Disjoint planar union lost a connected component: "+error);
    auto missing_face = a; missing_face.pop_back();
    require(!boolean_planar_face_groups(bodies,missing_face,b,BooleanOperation::Union,{},&error),
            "Atomic Boolean omitted mandatory closed-input checks");
    auto inconsistent = PlanarBooleanOptions{}; inconsistent.classification.tolerance.distance = 1e-8;
    require(!boolean_planar_face_groups(bodies,a,b,BooleanOperation::Union,inconsistent,&error),
            "Atomic planar Boolean accepted conflicting tolerances");
    auto capped = PlanarBooleanOptions{}; capped.classification.max_halfspace_visits = 1;
    require(!boolean_planar_face_groups(bodies,a,b,BooleanOperation::Union,capped,&error) &&
            encode(bodies,{}) == before,"Failed planar Boolean published or mutated partial work");
    Model editor_source = bodies;
    for (auto &f : editor_source.faces) {
      for (auto &use : f.outer) use.parameter_curve.reset();
      for (auto &hole : f.holes) for (auto &use : hole) use.parameter_curve.reset();
    }
    const auto editor_before = encode(editor_source,{});
    for (BooleanOperation operation : {BooleanOperation::Union,BooleanOperation::Intersect,
                                       BooleanOperation::Subtract}) {
      const auto result = boolean_bodies_result(editor_source,a,b,operation);
      require(result.succeeded() && result.model &&
              result.diagnostics.path == BooleanPath::PlanarRegions,
              "Editor contract did not use proved planar regions: "+result.message);
      require(validate(*result.model,&error),"Planar editor adapter returned uneditable geometry: "+error);
      for (const auto &f : result.model->faces) {
        for (const auto &use : f.outer) require(!use.parameter_curve,"Derived map leaked into editor adapter");
        for (const auto &hole : f.holes) for (const auto &use : hole)
          require(!use.parameter_curve,"Derived hole map leaked into editor adapter");
      }
      std::vector<Id> ids; for (const auto &f : result.model->faces) ids.push_back(f.id);
      const auto volumes = measure_native_shell_volumes(*result.model,ids,0,&error);
      const double expected = operation == BooleanOperation::Union ? 128./6.-overlap_volume :
          operation == BooleanOperation::Intersect ? overlap_volume : 64./6.-overlap_volume;
      require(volumes && volumes->size() == 1 &&
              std::abs(volumes->front().signed_volume-expected) < 1e-10 &&
              encode(editor_source,{}) == editor_before,
              "Planar editor contract changed source or has incorrect volume");
    }
    // Filling the hole puts actual material across the opposite boundary. The
    // same witness and outer boundary must not acquire a false exclusion proof.
    auto filled = closed->regions.model;
    Id wrapping = 0;
    for (auto &f : filled.faces) {
      if (std::find(cut_faces[0].begin(),cut_faces[0].end(),f.id) != cut_faces[0].end() &&
          !f.holes.empty()) { wrapping = f.id; f.holes.clear(); break; }
    }
    require(wrapping != 0,"Missing wrapping-hole regression fixture");
    const auto filled_state = classify_separated_planar_regions(filled,std::vector<Id>{wrapping},
        cut_faces[1],BooleanOperand::First,halfspaces,&error);
    require(filled_state && filled_state->front().membership == FaceRegionMembership::Unresolved,
            "Hole-contact exclusion incorrectly classified a filled crossing face: "+error);
    const auto concave_state = classify_separated_planar_regions(bodies,std::vector<Id>{concave_void},
        a,BooleanOperand::First,halfspaces,&error);
    require(concave_state && concave_state->front().membership == FaceRegionMembership::Outside,
            "Contact edge inside a nonconvex void remained unresolved: "+error);
    const auto notch_state = classify_separated_planar_regions(bodies,std::vector<Id>{notched_material},
        a,BooleanOperand::First,halfspaces,&error);
    require(notch_state && notch_state->front().membership == FaceRegionMembership::Unresolved,
            "Endpoints inside a hole concealed a contact edge crossing its notch: "+error);
    const auto exterior_state = classify_separated_planar_regions(bodies,std::vector<Id>{exterior_segment},
        a,BooleanOperand::First,halfspaces,&error);
    require(exterior_state && exterior_state->front().membership == FaceRegionMembership::Unresolved,
            "Two boundary endpoints concealed an exterior open contact segment: "+error);
    const auto vertex_state = classify_separated_planar_regions(bodies,std::vector<Id>{vertex_contact_void},
        a,BooleanOperand::First,halfspaces,&error);
    require(vertex_state && vertex_state->front().membership == FaceRegionMembership::Unresolved,
            "Unresolved contact through a hole vertex acquired a segment certificate: "+error);
    auto separate_contacts = a;
    separate_contacts.insert(separate_contacts.end(),second_contact_body.begin(),second_contact_body.end());
    const auto separate_state = classify_separated_planar_regions(bodies,std::vector<Id>{two_voids},
        separate_contacts,BooleanOperand::First,halfspaces,&error);
    require(separate_state && separate_state->front().membership == FaceRegionMembership::Outside,
            "Independent contacts inside separate candidate holes failed: "+error);
    const auto exact_touch = classify_separated_planar_regions(bodies,
        std::vector<Id>{touching_triangle},a,BooleanOperand::First,halfspaces,&error);
    require(exact_touch && exact_touch->front().membership == FaceRegionMembership::Inside,
            "Exactly represented boundary contact did not prove open-face Inside: "+error);
    const auto no_contact_opt_in = classify_separated_planar_regions(bodies,
        std::vector<Id>{touching_triangle},a,BooleanOperand::First,{},&error);
    require(no_contact_opt_in && no_contact_opt_in->front().membership == FaceRegionMembership::Unresolved,
            "Default exclusion policy unexpectedly accepted boundary contact");
    const auto tiny_crossing = classify_separated_planar_regions(bodies,
        std::vector<Id>{tiny_crossing_triangle},a,BooleanOperand::First,halfspaces,&error);
    require(tiny_crossing && tiny_crossing->front().membership == FaceRegionMembership::Unresolved,
            "A tiny real crossing was snapped into a boundary halfspace proof");
    const auto coincident = classify_separated_planar_regions(bodies,a,a,
        BooleanOperand::First,halfspaces,&error);
    require(bool(coincident),error);
    for (const auto &state : *coincident)
      require(state.membership == FaceRegionMembership::Unresolved,
              "Boundary halfspaces invented membership for a coincident whole face");
    auto predicate_cap = halfspaces; predicate_cap.max_halfspace_visits = 1;
    require(!classify_separated_planar_regions(closed->regions.model,cut_faces[1],cut_faces[0],
        BooleanOperand::Second,predicate_cap,&error),
        "Halfspace work exhaustion published partial membership");
    auto reverse_candidates = cut_faces[1];
    std::reverse(reverse_candidates.begin(),reverse_candidates.end());
    const auto cut_reversed = classify_separated_planar_regions(closed->regions.model,reverse_candidates,
        cut_faces[0],BooleanOperand::Second,halfspaces,&error);
    require(cut_reversed && cut_reversed->size() == cut_second->size(),error);
    for (size_t i = 0; i < cut_reversed->size(); ++i)
      require((*cut_reversed)[i].face == (*cut_second)[cut_second->size()-1-i].face &&
              (*cut_reversed)[i].membership == (*cut_second)[cut_second->size()-1-i].membership,
              "Cut-region membership depends on candidate order");
    const auto reverse = split_planar_face_groups(bodies,b,a,closed_options,&error);
    require(reverse && encode(reverse->regions.model,{}) == encode(closed->regions.model,{}) &&
            reverse->operand_shells[0] == closed->operand_shells[1] &&
            reverse->operand_shells[1] == closed->operand_shells[0],
            "Closed planar operands changed under reversal: "+error);
    const auto empty = split_planar_face_groups(bodies,a,distant,closed_options,&error);
    require(empty && empty->regions.faces.empty() && empty->operand_shells[0].size() == 1 &&
            empty->operand_shells[1].size() == 1 && encode(empty->regions.model,{}) == before,
            "Disjoint closed operands lost topology or geometry: "+error);
    const auto inside = classify_separated_planar_regions(bodies,inner,a,BooleanOperand::Second,{},&error);
    const auto outside = classify_separated_planar_regions(bodies,a,inner,BooleanOperand::First,{},&error);
    const auto disjoint_states = classify_separated_planar_regions(bodies,a,distant,BooleanOperand::First,{},&error);
    require(inside && outside && disjoint_states,"Whole-face boundary exclusion failed: "+error);
    for (const auto &state : *inside)
      require(state.membership == FaceRegionMembership::Inside && state.operand == BooleanOperand::Second,
              "Strictly contained face did not receive proved whole-face Inside");
    for (const auto &states : {*outside,*disjoint_states}) for (const auto &state : states)
      require(state.membership == FaceRegionMembership::Outside,"Disjoint boundary face was not Outside");
    const auto crossing_states = classify_separated_planar_regions(bodies,a,b,BooleanOperand::First,{},&error);
    require(crossing_states && crossing_states->back().membership == FaceRegionMembership::Unresolved,
            "Crossing face was classified from an isolated interior point");
    require(!select_boolean_face_regions(bodies,*crossing_states,BooleanOperation::Union,&error),
            "Unresolved whole-face classification reached Boolean selection");
    std::vector<Id> reversed_inner(inner.rbegin(),inner.rend());
    const auto reordered_states = classify_separated_planar_regions(bodies,reversed_inner,a,
        BooleanOperand::Second,{},&error);
    require(reordered_states && reordered_states->front().face == inner.back() &&
            reordered_states->front().membership == FaceRegionMembership::Inside,
            "Whole-face classification lost candidate ordering");
    std::vector<ClassifiedFaceRegion> nested = *outside;
    nested.insert(nested.end(),inside->begin(),inside->end());
    for (BooleanOperation operation : {BooleanOperation::Union,BooleanOperation::Intersect,
                                       BooleanOperation::Subtract}) {
      const auto selected = select_boolean_face_regions(bodies,nested,operation,&error);
      require(bool(selected),"Certified nested selection failed: "+error);
      const auto assembled = assemble_native_faces(selected->model,selected->kept,true,&error);
      require(assembled && assembled->shells.size() == (operation == BooleanOperation::Subtract ? 2 : 1),
              "Certified nested faces did not form expected closed shells: "+error);
      const auto volumes = measure_native_shell_volumes(assembled->model,selected->kept,0,&error);
      require(bool(volumes),error);
      double sum = 0; for (const auto &volume : *volumes) sum += volume.signed_volume;
      const double expected = operation == BooleanOperation::Union ? 64./6. :
          operation == BooleanOperation::Intersect ? 1./48. : 64./6.-1./48.;
      require(std::abs(sum-expected) < 1e-10,"Certified nested Boolean volume is incorrect");
    }
    PlanarRegionClassificationOptions small_pairs; small_pairs.max_pairs = 15;
    require(!classify_separated_planar_regions(bodies,inner,a,BooleanOperand::First,small_pairs,&error),
            "Whole-face classifier bypassed pair work cap");
    small_pairs = {}; small_pairs.max_region_visits = 1;
    require(!classify_separated_planar_regions(bodies,inner,a,BooleanOperand::First,small_pairs,&error),
            "Whole-face classifier bypassed region preparation cap");
    require(!classify_separated_planar_regions(bodies,std::vector<Id>{inner[0],inner[0]},a,
        BooleanOperand::First,{},&error),"Whole-face classifier accepted duplicate candidates");
    auto open_a = a; open_a.pop_back();
    require(!split_planar_face_groups(bodies,open_a,b,closed_options,&error),
            "Closed planar path accepted an operand with a missing face");
    auto flipped = bodies;
    for (auto &f : flipped.faces) if (f.id == a[0]) f.orientation = -f.orientation;
    require(!split_planar_face_groups(flipped,a,b,closed_options,&error),
            "Closed planar path accepted inconsistent face orientation");
    const auto bytes = encode(closed->regions.model,{});
    const auto reload = decode(bytes.data(),bytes.size(),&error);
    require(reload && encode(reload->model,{}) == bytes && encode(bodies,{}) == before,
            "Closed operand partition lost native storage or changed input");
  }
  std::cout << "Native intersection graph reconciliation tests passed\n";
}
