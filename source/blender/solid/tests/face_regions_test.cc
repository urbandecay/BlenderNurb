/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_face_regions.hh"
#include "SOL_boolean.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "SOL_edge_partition.hh"
#include "planar_projection.hh"
#include "spline_plane_face.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <map>
#include <numbers>

using namespace blender::solid;
namespace {
void require(bool value, const std::string &message)
{
  if (!value) { std::cerr << message << '\n'; std::exit(1); }
}
Surface plane()
{
  Surface s;
  s.origin = {7,-3,2}; s.u = {2,.2,.5}; s.v = {.4,1.5,-.25};
  return s;
}
Curve spatial(Curve c, const Surface &s)
{
  auto vector = [&](Vec3 p) { return s.u*p.x+s.v*p.y; };
  auto point = [&](Vec3 p) { return s.origin+vector(p); };
  if (c.kind == CurveKind::BSpline) {
    auto copy = std::make_shared<RationalBSplineCurve>(*c.spline);
    for (Vec3 &p : copy->poles) p = point(p);
    c.spline = std::move(copy);
  }
  else if (c.kind == CurveKind::RationalQuadratic) {
    c.origin = point(c.origin); c.u = point(c.u); c.v = point(c.v);
  }
  else {
    c.origin = point(c.origin); c.u = vector(c.u);
    if (c.kind != CurveKind::Line) c.v = vector(c.v);
    if (c.kind == CurveKind::Cubic) c.w = vector(c.w);
  }
  return c;
}

void check_exact_planar_curve_projection()
{
  const Surface support{1, SurfaceKind::Plane, {7, -3, 2}, {2, 0, 1}, {0, 1, 0}};
  const auto projection = detail::planar_projection(support);
  require(bool(projection), "Could not derive the cap's exact projected axes");
  Curve cubic;
  cubic.kind = CurveKind::Cubic;
  cubic.origin = {0, .25, 0};
  cubic.u = {2, 1, 0};
  cubic.v = {0, -.5, 0};
  cubic.w = {-.5, .75, 0};
  Curve rational;
  rational.kind = CurveKind::RationalQuadratic;
  rational.origin = {0, 0, 0};
  rational.u = {.5, .5, 0};
  rational.v = {1, 0, 0};
  rational.w = {1, .5, 1};
  for (const Curve &local : {cubic, rational}) {
    Curve original = spatial(local, support);
    Curve chart;
    size_t visits = 0;
    require(detail::project_planar_arc(original, support, *projection, chart, visits, 4),
            "An exactly incident polynomial cap border could not be projected");
    require(chart.kind == original.kind, "Projection changed the original carrier kind");
    for (double t : {0., .25, .5, 1.}) {
      require(length(evaluate(chart, t) - projection->project(evaluate(original, t))) < 1e-14,
              "The projected curve changed its shape or native parameter");
    }
    Vec3 &off_plane = original.kind == CurveKind::Cubic ? original.w : original.u;
    off_plane.z = std::nextafter(off_plane.z, INFINITY);
    visits = 0;
    require(!detail::project_planar_arc(original, support, *projection, chart, visits, 4),
            "Projection accepted an off-plane carrier coefficient");
  }
}

void check_straight_spline_border_reuse()
{
  Model model;
  const RationalBSplineSurface data{2, 1, {0, 0, 0, 1, 1, 1}, {0, 0, 2, 2}, 3, 2,
      {{0, 0, 0}, {.5, 0, 0}, {1, 1, 0}, {0, 0, 2}, {.5, 0, 2}, {1, 1, 2}},
      {1, 1, 1, 1, 1, 1}};
  auto support = *bspline_surface(data);
  support.id = model.next_id++;
  model.surfaces.push_back(support);
  Face wall{model.next_id++, support.id};
  const std::array chart{Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 2, 0}, Vec3{0, 2, 0}};
  std::array<Vec3, 4> world;
  std::array<Id, 4> vertices;
  const auto append_vertices = [&](const auto &points) {
    for (size_t i = 0; i < points.size(); ++i) {
      vertices[i] = model.next_id++;
      model.vertices.push_back({vertices[i], points[i]});
    }
  };
  for (size_t i = 0; i < chart.size(); ++i) {
    world[i] = evaluate_spline(data, chart[i].x, chart[i].y)->position;
  }
  append_vertices(world);
  std::string error;
  for (size_t i = 0; i < chart.size(); ++i) {
    const size_t j = (i + 1) % chart.size();
    const bool straight = chart[i].x == chart[j].x;
    const size_t a = !straight && chart[i].x > chart[j].x ? j : i;
    const size_t b = a == i ? j : i;
    const auto carrier = straight ? *line(world[a], world[b]) :
                                    *bspline_curve(*spline_isocurve(data, 1, chart[a].y));
    require(append_curve(model, carrier, 0, 1, vertices[a], vertices[b], false, nullptr, &error),
            error);
    const auto map = line(chart[a], chart[b]);
    wall.outer.push_back({model.edges.back().id, a != i, std::make_shared<const Curve>(*map)});
  }
  const Id original_curve = edge(model, wall.outer.back().edge)->curve;
  model.faces.push_back(wall);

  const Surface plane{model.next_id++, SurfaceKind::Plane, {0, -1, .5}, {0, 1, 0}, {0, 0, 1}};
  model.surfaces.push_back(plane);
  Face cap{model.next_id++, plane.id};
  const std::array corners{Vec3{0, -1, .5}, Vec3{0, 1, .5}, Vec3{0, 1, 1.5}, Vec3{0, -1, 1.5}};
  append_vertices(corners);
  for (size_t i = 0; i < corners.size(); ++i) {
    const size_t j = (i + 1) % corners.size();
    require(append_curve(model, *line(corners[i], corners[j]), 0, 1, vertices[i], vertices[j],
                         false, nullptr, &error), error);
    cap.outer.push_back({model.edges.back().id});
  }
  model.faces.push_back(cap);

  // The spline runs from v=0 to v=2. The original straight edge uses [0,1].
  const auto graph = build_spline_plane_face_graph(model, wall.id, cap.id, {{0, 0}, {1, 2}}, {}, &error);
  require(graph && graph->cuts.size() == 1, "The clamped straight section could not reuse its edge: " + error);
  const auto &cut = graph->cuts.front();
  const Edge &piece = *edge(graph->model, cut.edge);
  require(piece.curve == original_curve && piece.start == .25 && piece.end == .75 &&
              cut.uses.size() == 2 && cut.uses.front().source_boundary,
          "Clipping the spline section lost the original straight edge or its parameter scale");
}

void check_retained_material_walk()
{
  Model model;
  Surface support{model.next_id++, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
  model.surfaces.push_back(support);
  const std::array points{Vec3{0,0,0}, Vec3{2,0,0}, Vec3{4,0,0}, Vec3{4,4,0},
                          Vec3{0,4,0}, Vec3{1,1,0}, Vec3{3,1,0}};
  for (Vec3 point : points) model.vertices.push_back({model.next_id++, point});
  std::vector<Coedge> graph;
  std::string error;
  const auto add = [&](size_t from, size_t to) {
    const auto carrier = line(points[from], points[to]);
    require(carrier && append_curve(model, *carrier, 0, 1, model.vertices[from].id,
                                    model.vertices[to].id, false, nullptr, &error), error);
    graph.push_back({model.edges.back().id});
  };
  for (size_t i = 0; i < 5; ++i) add(i, (i + 1) % 5);
  add(1, 5);
  add(5, 6);
  add(6, 1);
  const auto regions = build_face_partition(model, support.id, graph, {}, {}, &error);
  require(regions && regions->faces.size() == 2 && regions->material_walks.size() == 1,
          "Partition did not retain the proved walk at the touching hole: " + error);
  const auto &[owner, walks] = *regions->material_walks.begin();
  require(face(regions->model, owner)->holes.size() == 1 && walks.size() == 1 &&
              walks.front().size() == graph.size(),
          "Retained walk omitted the boundary at the touching corner");
  for (const auto &use : graph) {
    require(std::ranges::count_if(walks.front(), [&](const UVArcUse &arc) {
              return arc.arc == use.edge;
            }) == 1,
            "Retained chart walk lost an original native edge identity");
  }
}

void check_spline_face_partition()
{
  // This patch has the independent equation (u,v,u*v).
  const RationalBSplineSurface data{1,1,{0,0,1,1},{0,0,1,1},2,2,
      {{0,0,0},{1,0,0},{0,1,0},{1,1,1}}, {1,1,1,1}};
  auto support = bspline_surface(data);
  require(bool(support), "Could not create a spline face support");
  Model graph;
  support->id = graph.next_id++;
  graph.surfaces.push_back(*support);
  auto lift = [](Vec3 uv) { return Vec3{uv.x,uv.y,uv.x*uv.y}; };
  const std::array points{Vec3{0,0,0},Vec3{.25,0,0},Vec3{1,0,0},
                          Vec3{1,1,0},Vec3{.25,1,0},Vec3{0,1,0},
                          Vec3{.5,.25,0},Vec3{.5,.75,0},Vec3{.75,.75,0},Vec3{.75,.25,0}};
  std::vector<Id> vertices;
  for (Vec3 uv : points) {
    vertices.push_back(graph.next_id++);
    graph.vertices.push_back({vertices.back(),lift(uv)});
  }
  std::string error;
  auto add = [&](size_t from, size_t to) {
    // Parameterize a full isocurve with its native coordinate. Trim it
    // to the requested interval and apply loop direction as a coedge.
    Vec3 a = points[from], b = points[to];
    const int axis = a.x == b.x ? 1 : 0;
    const bool reversed = a[axis] > b[axis];
    if (reversed) {
      std::swap(a,b);
      std::swap(from,to);
    }
    Vec3 origin = a, direction;
    origin[axis] = 0;
    direction[axis] = 1;
    Curve uv;
    uv.origin = origin;
    uv.u = direction;
    const auto spatial_curve = line(lift(origin),lift(origin+direction),&error);
    require(spatial_curve && append_curve(graph,*spatial_curve,a[axis],b[axis],
                                          vertices[from],vertices[to],false,nullptr,&error),error);
    return Coedge{graph.edges.back().id,reversed,std::make_shared<const Curve>(uv)};
  };
  std::vector<std::vector<Coedge>> boundaries(2);
  for (size_t i = 0; i < 6; ++i) {
    boundaries[0].push_back(add(i,(i+1)%6));
  }
  for (size_t i = 6; i < 10; ++i) {
    boundaries[1].push_back(add(i,6+(i-5)%4));
  }
  const Coedge cut = add(1,4);
  const auto before = encode(graph,{});
  const SurfaceDomain domain{{0,0},{1,1}};
  FaceRegionOptions options;
  options.generate_witnesses = true;
  const auto built = build_chart_regions(graph,support->id,domain,boundaries,options,&error);
  require(built && built->faces.size() == 1 &&
              face(built->model,built->faces[0])->holes.size() == 1,error);
  const auto split = split_face_regions(built->model,built->faces[0],
                                       std::span(&cut,1),domain,options,&error);
  require(split && split->faces.size() == 2 && split->witnesses.size() == 2,error);
  require(split->model.edges.size() == graph.edges.size(), "Spline split duplicated a native edge");
  int cut_uses = 0, cut_sense = 0, holes = 0;
  for (Id id : split->faces) {
    const Face &f = *face(split->model,id);
    holes += f.holes.size();
    for (const Coedge &use : f.outer) {
      if (use.edge == cut.edge) {
        ++cut_uses;
        cut_sense += use.reversed ? -1 : 1;
      }
    }
  }
  require(holes == 1 && cut_uses == 2 && cut_sense == 0,
          "Spline split lost its hole or shared cut traversal");
  bool left = false, right = false;
  for (const auto &witness : split->witnesses) {
    const auto [u,v] = witness.uv;
    require(u > 0 && u < 1 && v > 0 && v < 1 &&
                !(u >= .5 && u <= .75 && v >= .25 && v <= .75) &&
                length(witness.position-lift({u,v,0})) < 1e-14,
            "Spline region witness is outside material or evaluates incorrectly");
    left |= u < .25;
    right |= u > .25;
  }
  require(left && right, "Spline split failed to locate an interior on both sides");
  const auto stored = encode(split->model,{});
  const auto reloaded = decode(stored.data(),stored.size());
  require(reloaded && encode(reloaded->model,{}) == stored,"Spline splits changed on reload");
  require(!build_chart_regions(graph,support->id,{{0,0},{.875,1}},boundaries,options),
          "Spline reconstruction accepted a trim outside the supplied chart");
  const auto missing = Coedge{cut.edge,false};
  require(!split_face_regions(built->model,built->faces[0],std::span(&missing,1),domain,options),
          "Spline partition accepted a cut without UV coordinates");
  options.max_visits = 1;
  require(!build_chart_regions(graph,support->id,domain,boundaries,options),
          "Spline reconstruction ignored its trim verification budget");
  require(encode(graph,{}) == before,"Spline reconstruction modified its source graph");
}
}
int main()
{
  check_exact_planar_curve_projection();
  check_straight_spline_border_reuse();
  check_retained_material_walk();
  check_spline_face_partition();
  const Surface support = plane();
  const RationalBSplineCurve spline{2,{0,0,0,1,1,1},
      {{2,2,0},{1,3,0},{0,2,0}},{1,.7,1}};
  const std::vector<Curve> tops{
      {0,CurveKind::Line,{2,2,0},{-2,0,0}},
      {0,CurveKind::Conic,{1,2,0},{1,0,0},{0,1,0}},
      {0,CurveKind::Cubic,{2,2,0},{-2,1,0},{0,-1,0}},
      {0,CurveKind::RationalQuadratic,{2,2,0},{1,3,0},{0,2,0},{1,.7,1}},
      *bspline_curve(spline)};
  // A pre-partitioned native graph creates neighboring faces with one shared
  // spline cut edge. No duplicate cut geometry may be introduced by construction.
  {
    Model graph;
    Surface s = support; s.id = graph.next_id++; graph.surfaces.push_back(s);
    const std::vector<Vec3> chart_points{{0,0,0},{1,0,0},{2,0,0},
                                         {2,2,0},{1,2,0},{0,2,0}};
    std::vector<Id> vertices;
    for (Vec3 uv : chart_points) {
      vertices.push_back(graph.next_id++);
      graph.vertices.push_back({vertices.back(),s.origin+s.u*uv.x+s.v*uv.y});
    }
    std::vector<Coedge> uses;
    std::string error;
    auto add = [&](const Curve &uv, size_t first, size_t last) {
      require(append_curve(graph,spatial(uv,s),0,1,vertices[first],vertices[last],false,
                           nullptr,&error),error);
      uses.push_back({graph.edges.back().id,false});
    };
    for (size_t i = 0; i < chart_points.size(); ++i) {
      const size_t j = (i+1)%chart_points.size();
      add({0,CurveKind::Line,chart_points[i],chart_points[j]-chart_points[i]},i,j);
    }
    const auto divider = bspline_curve({2,{0,0,0,1,1,1},
                                         {{1,0,0},{1.4,1,0},{1,2,0}},{1,.8,1}});
    require(bool(divider),"Spline divider fixture failed");
    add(*divider,1,4);
    const Id shared = uses.back().edge;
    const auto before = encode(graph,{});
    std::reverse(uses.begin(),uses.end());
    for (auto &use : uses) use.reversed = true; // Input buckets are not material loops.
    FaceRegionOptions with_witness; with_witness.generate_witnesses = true;
    const auto split = build_face_partition(graph,s.id,uses,std::nullopt,with_witness,&error);
    require(bool(split),error);
    require(split->faces.size() == 2 && split->model.edges.size() == graph.edges.size(),
            "Native graph construction lost a face or duplicated cut geometry");
    const auto assembled_patch = assemble_native_faces(split->model,split->faces,false,&error);
    require(bool(assembled_patch) && assembled_patch->shells.size() == 1,error);
    require(!assemble_native_faces(split->model,split->faces,true),
            "A shared spline-cut patch was falsely accepted as a closed solid");
    require(split->witnesses.size() == 2,"Neighboring faces lost their requested witnesses");
    for (const auto &witness : split->witnesses) {
      require(witness.uv[0] > 0 && witness.uv[0] < 2 && witness.uv[1] > 0 && witness.uv[1] < 2 &&
              length(witness.position-(s.origin+s.u*witness.uv[0]+s.v*witness.uv[1])) < 1e-12,
              "Plane witness has invalid chart/world coordinates");
      require(std::find(split->faces.begin(),split->faces.end(),witness.face) != split->faces.end(),
              "Witness references an unrelated native face");
    }
    // Classify the actual generated witnesses against a closed opposite body.
    // Its chart-space side is x=1; the spline fixture is not asserted to be its
    // complete intersection, so these remain POINT states rather than face selection.
    Model wire;
    Selection selected;
    const Vec3 normal = cross(s.u,s.v)/length(cross(s.u,s.v));
    const std::vector<Vec3> chart_box{{-1,-1,0},{1,-1,0},{1,3,0},{-1,3,0}};
    Id first = 0, previous = 0;
    for (size_t i = 0; i < chart_box.size(); ++i) {
      auto world = [&](Vec3 uv) { return s.origin+s.u*uv.x+s.v*uv.y-normal*2; };
      const Vec3 a = world(chart_box[i]), b = world(chart_box[(i+1)%chart_box.size()]);
      require(append_curve(wire,*line(a,b),0,1,previous,i == 3 ? first : 0,false,&selected,&error),error);
      const Edge &e = wire.edges.back();
      if (!first) first = e.vertices[0];
      previous = e.vertices[1];
    }
    const auto profile = prepare_profile(wire,selected,&error);
    require(bool(profile),error);
    const auto opposite = extrude(*profile,4,&error);
    require(bool(opposite),error);
    std::vector<Id> opposite_faces;
    for (const Face &f : opposite->model.faces) opposite_faces.push_back(f.id);
    auto shuffled_points = *split;
    std::reverse(shuffled_points.witnesses.begin(),shuffled_points.witnesses.end());
    const auto states = classify_face_witnesses(shuffled_points,opposite->model,opposite_faces,{},&error);
    require(bool(states) && states->size() == 2,error);
    size_t inside_count = 0, outside_count = 0;
    for (size_t i = 0; i < states->size(); ++i) {
      const auto expected = split->witnesses[i].uv[0] < 1 ? PointClassification::Inside :
                                                            PointClassification::Outside;
      require((*states)[i].face == split->faces[i] && (*states)[i].state == expected,
              "Face witness query lost identity/order or opposite-body point membership");
      inside_count += expected == PointClassification::Inside;
      outside_count += expected == PointClassification::Outside;
    }
    require(inside_count == 1 && outside_count == 1,"Witness fixture did not exercise both point sides");
    auto stale = *split; stale.witnesses.back().position.x += .1;
    require(!classify_face_witnesses(stale,opposite->model,opposite_faces),
            "Stale cached witness position was accepted");
    stale = *split; stale.witnesses.pop_back();
    require(!classify_face_witnesses(stale,opposite->model,opposite_faces),
            "A missing face witness yielded partial classifications");
    stale = *split; stale.witnesses.back().face = stale.witnesses.front().face;
    require(!classify_face_witnesses(stale,opposite->model,opposite_faces),
            "Repeated witness identity yielded partial classifications");
    std::vector<bool> directions;
    for (const auto &face : split->model.faces) {
      require(face.holes.empty(),"Divider created a spurious native hole");
      for (const auto &use : face.outer)
        if (use.edge == shared) {
          directions.push_back(use.reversed);
          require(use.parameter_curve && use.parameter_curve->kind == CurveKind::BSpline,
                  "Shared cut lost its NURBS UV curve");
        }
    }
    require(directions.size() == 2 && directions[0] != directions[1],
            "Adjacent native faces do not use opposite sides of the same cut");
    const auto bytes = encode(split->model,{});
    const auto restored = decode(bytes.data(),bytes.size(),&error);
    require(bool(restored) && encode(restored->model,{}) == bytes,
            "Adjacent split faces lost shared native geometry during storage");
    require(encode(graph,{}) == before,"Graph face construction mutated its input");
    uses.push_back(uses.front());
    require(!build_face_partition(graph,s.id,uses),"Repeated native graph edge was accepted");
    uses.pop_back();
    FaceRegionOptions tiny; tiny.max_visits = 1;
    require(!build_face_partition(graph,s.id,uses,std::nullopt,tiny),
            "Native graph face construction ignored its work budget");
    for (bool clockwise : {false,true}) for (int orientation : {-1,1}) {
      Model source = graph; Face original; original.id = source.next_id++; original.surface = s.id;
      original.orientation = orientation;
      for (size_t i = 0; i < chart_points.size(); ++i) original.outer.push_back({source.edges[i].id,false});
      if (clockwise) {
        std::reverse(original.outer.begin(),original.outer.end());
        for (auto &use : original.outer) use.reversed = !use.reversed;
      }
      source.faces.push_back(original); const auto input = encode(source,{});
      const auto pieces = split_face_regions(source,original.id,std::array<Coedge,1>{{{shared}}},
          std::nullopt,with_witness,&error);
      require(pieces && pieces->faces.size() == 2 && pieces->witnesses.size() == 2,
              "Source traversal was lost while splitting a native spline-cut face: "+error);
      std::map<Id,bool> source_senses;
      for (const auto &use : original.outer) source_senses.emplace(use.edge,use.reversed);
      size_t retained = 0; std::vector<bool> divider_senses;
      for (Id id : pieces->faces) {
        const Face &piece = *face(pieces->model,id);
        require(piece.orientation == orientation,"Source traversal correction changed the native face orientation flag");
        for (const auto &use : piece.outer) {
          if (source_senses.contains(use.edge)) {
            ++retained;
            require(use.reversed == source_senses.at(use.edge),"Reconstruction reversed an original native border occurrence");
          }
          if (use.edge == shared) divider_senses.push_back(use.reversed);
        }
      }
      require(retained == original.outer.size() && divider_senses.size() == 2 && divider_senses[0] != divider_senses[1],
              "Source traversal correction lost a border or opposite internal-cut uses");
      require(encode(source,{}) == input,"Source traversal correction mutated its input");
    }
  }
  for (const Curve &top : tops) {
    Model source;
    Surface s = support;
    s.id = source.next_id++; source.surfaces.push_back(s);
    std::string error;
    Selection selection;
    std::vector<Coedge> loop;
    Id first = 0, previous = 0;
    const std::vector<Curve> chart{
        {0,CurveKind::Line,{}, {2,0,0}},
        {0,CurveKind::Line,{2,0,0},{0,2,0}},
        top,{0,CurveKind::Line,{0,2,0},{0,-2,0}}};
    for (size_t i = 0; i < chart.size(); ++i) {
      const double end = chart[i].kind == CurveKind::Conic ? std::numbers::pi : 1;
      require(append_curve(source,spatial(chart[i],s),0,end,previous,
                           i+1 == chart.size() ? first : 0,false,&selection,&error),error);
      const Edge &edge = source.edges.back();
      if (!first) first = edge.vertices[0];
      previous = edge.vertices[1];
      loop.push_back({edge.id,false});
    }
    const auto original = encode(source,{});
    const auto one_partition = build_face_partition(source,s.id,loop,std::nullopt,{},&error);
    require(bool(one_partition) && one_partition->faces.size() == 1,
            "Single native boundary failed graph face construction: "+error);
    for (int orientation : {1,-1}) {
      FaceRegionOptions options; options.orientation = orientation;
      const auto faces = build_planar_regions(source,s.id,std::vector<std::vector<Coedge>>{loop},options,&error);
      require(bool(faces),"Curve kind "+std::to_string(int(top.kind))+": "+error);
      require(faces->faces.size() == 1 && faces->model.faces.size() == 1,
              "Native region builder did not create one face");
      const Face &f = faces->model.faces[0];
      require(f.surface == s.id && f.orientation == orientation && f.group == 0 &&
              f.holes.empty() && f.outer.size() == loop.size(),
              "Native region construction changed face metadata or boundaries");
      require(faces->model.edges.size() == source.edges.size() &&
              faces->model.curves.size() == source.curves.size() &&
              faces->model.vertices.size() == source.vertices.size(),
              "Face reconstruction replaced native geometry");
      for (size_t i = 0; i < loop.size(); ++i) {
        const Coedge &use = f.outer[i];
        const Edge &e = source.edges[i];
        const Curve &c = *curve(source,e.curve);
        require(use.edge == loop[i].edge && !use.reversed && bool(use.parameter_curve) &&
                use.parameter_curve->kind == c.kind,
                "Native curve identity or kind was lost in face reconstruction");
        for (int j = 0; j <= 10; ++j) {
          const double t = e.start+(e.end-e.start)*j/10;
          const Vec3 uv = evaluate(*use.parameter_curve,t);
          require(length(s.origin+s.u*uv.x+s.v*uv.y-evaluate(c,t)) < 1e-9,
                  "Stored UV curve does not match the source edge on its interval");
        }
      }
      // Synthetic whole-region labels exercise orientation/payload mechanics,
      // without claiming an opposite-body intersection proof for this fixture.
      const std::vector<ClassifiedFaceRegion> cutter_region{
          {f.id,BooleanOperand::Second,FaceRegionMembership::Inside}};
      const auto selected = select_boolean_face_regions(faces->model,cutter_region,
                                                         BooleanOperation::Subtract,&error);
      require(bool(selected) && selected->model.faces.size() == 1 &&
              selected->model.faces[0].orientation == -orientation,error);
      for (size_t i = 0; i < f.outer.size(); ++i)
        require(selected->model.faces[0].outer[i].parameter_curve == f.outer[i].parameter_curve &&
                selected->model.faces[0].outer[i].edge == f.outer[i].edge &&
                selected->model.faces[0].outer[i].reversed == f.outer[i].reversed,
                "Selection changed a native curve/UV occurrence while reversing the face");
      const auto native_patch = assemble_native_faces(faces->model,faces->faces,false,&error);
      require(bool(native_patch),error);
      for (size_t i = 0; i < f.outer.size(); ++i)
        require(native_patch->model.faces[0].outer[i].parameter_curve == f.outer[i].parameter_curve,
                "Native assembly lost a supported curve kind's UV incidence");
      // These points are constructed in the known support chart; query trim
      // membership directly without claiming exact floating-point plane residuals.
      const auto point_inside = classify_face_trim_point(faces->model,f,s.origin+s.u+s.v,{},&error);
      const auto point_outside = classify_face_trim_point(faces->model,f,s.origin+s.u+s.v*4,{},&error);
      require(bool(point_inside) && *point_inside == PointClassification::Inside &&
              bool(point_outside) && *point_outside == PointClassification::Outside,
              "Native planar trim point classification failed for curve kind "+
              std::to_string(int(top.kind))+": "+error);
      if (top.kind != CurveKind::Line && top.kind != CurveKind::Conic) {
        const auto contact = classify_face_point(faces->model,f,s.origin,{},&error);
        require(bool(contact) && *contact == PointClassification::Uncertain,
                "General trim proximity invented a resolved boundary/inside answer");
      }
      const auto bytes = encode(faces->model,{});
      const auto restored = decode(bytes.data(),bytes.size(),&error);
      require(bool(restored) && encode(restored->model,{}) == bytes,
              "Constructed face source/UV data failed persistence");
      require(encode(source,{}) == original,"Face reconstruction mutated its input");
    }
    FaceRegionOptions legacy; legacy.store_parameter_curves = false;
    const auto faces = build_planar_regions(source,s.id,std::vector<std::vector<Coedge>>{loop},legacy,&error);
    require(bool(faces),error);
    for (const Coedge &use : faces->model.faces[0].outer)
      require(!use.parameter_curve,"Legacy adapter unexpectedly stored new UV data");
    require(top.kind == CurveKind::BSpline || validate(faces->model,&error),error);
    const auto uv = planar_parameter_curve(source,loop[0].edge,s.id,1e-10,&error);
    require(bool(uv),error);
    loop[0].parameter_curve = std::make_shared<const Curve>(*uv);
    loop[0].parameter_tolerance = 1e-10;
    const auto retained = build_planar_regions(source,s.id,std::vector<std::vector<Coedge>>{loop},legacy,&error);
    require(bool(retained) && retained->model.faces.back().outer[0].parameter_curve ==
                loop[0].parameter_curve &&
                retained->model.faces.back().outer[0].parameter_tolerance == 1e-10,
            "Existing per-occurrence UV geometry was not preserved");
    if (top.kind == CurveKind::Line) {
      auto tolerant_loop = loop;
      for (size_t i = 0; i < tolerant_loop.size(); ++i) {
        const auto projected = planar_parameter_curve(source,tolerant_loop[i].edge,s.id);
        require(bool(projected),"Tolerance fixture projection failed");
        auto shifted = std::make_shared<Curve>(*projected);
        shifted->origin.y += (i%2 ? 1 : -1)*4e-9/length(s.v);
        tolerant_loop[i].parameter_curve = shifted;
        tolerant_loop[i].parameter_tolerance = 5e-9;
      }
      const auto toleranced = build_planar_regions(source,s.id,
          std::vector<std::vector<Coedge>>{tolerant_loop},{},&error);
      require(bool(toleranced),"Opposite valid correspondence errors broke a shared join: "+error);
    }
    auto wrong = std::make_shared<Curve>(*loop[0].parameter_curve);
    wrong->origin.x += .1;
    loop[0].parameter_curve = wrong;
    require(!build_planar_regions(source,s.id,std::vector<std::vector<Coedge>>{loop}),
            "Mismatched existing face parameter curve was published");
  }
  // Independent nested loops create an annulus and an island with its own hole.
  Model source;
  Surface s = support;
  s.id = source.next_id++; source.surfaces.push_back(s);
  std::vector<std::vector<Coedge>> loops;
  Selection selection;
  std::string error;
  for (int i = 0; i < 4; ++i) {
    const double radius = 5-i;
    Curve c{0,CurveKind::Conic,{}, {radius,0,0},{0,radius,0}};
    require(append_curve(source,spatial(c,s),0,2*std::numbers::pi,0,0,true,&selection,&error),error);
    loops.push_back({{source.edges.back().id,bool(i%2)}});
  }
  const auto nested = build_planar_regions(source,s.id,loops,{},&error);
  require(bool(nested),error);
  require(nested->faces.size() == 2 && nested->model.faces[0].outer[0].edge == loops[0][0].edge &&
          nested->model.faces[0].holes.size() == 1 &&
          nested->model.faces[0].holes[0][0].edge == loops[1][0].edge &&
          nested->model.faces[1].outer[0].edge == loops[2][0].edge &&
          nested->model.faces[1].holes[0][0].edge == loops[3][0].edge,
          "Nested native faces have wrong hole ownership");
  const auto hole_only_cuts = std::vector<Coedge>{loops[2][0],loops[3][0]};
  const auto kept_annulus = split_face_regions(nested->model,nested->faces[0],hole_only_cuts,
                                               std::nullopt,{},&error);
  require(bool(kept_annulus) && kept_annulus->faces.size() == 1 &&
          kept_annulus->model.faces.back().holes.size() == 1 &&
          kept_annulus->model.faces.back().holes[0][0].edge == loops[1][0].edge,
          "Cuts entirely inside a source hole created new material: "+error);
  require(!split_face_regions(nested->model,Id(999999),{}),
          "Native face split accepted a missing original face");
  auto missing_graph = loops[0];
  const std::vector<std::vector<Coedge>> missing_buckets{missing_graph};
  const FaceRegionRequest missing_trim{nested->model.faces[0].surface,missing_buckets,{},
                                       std::nullopt,true,nested->faces[0]};
  require(!build_face_regions_batch(nested->model,std::span(&missing_trim,1)),
          "Source-filtered graph silently omitted a source hole border");
  Surface second_chart = s;
  second_chart.id = source.next_id++;
  second_chart.origin = s.origin+s.u*2;
  second_chart.u = s.u*1.5;
  second_chart.v = s.v*.75+s.u*.1;
  source.surfaces.push_back(second_chart);
  const std::vector<std::vector<Coedge>> large{loops[0],loops[1]}, island{loops[2],loops[3]};
  FaceRegionOptions reversed; reversed.orientation = -1;
  const std::vector<PlanarFaceRequest> requests{
      {s.id,large,{}},{s.id,{},{}},{second_chart.id,island,reversed}};
  const auto batch = build_planar_regions_batch(source,requests,&error);
  require(bool(batch),error);
  require(batch->faces.size() == 2 && batch->offsets == std::vector<size_t>({0,1,1,2}) &&
          batch->model.faces[0].surface == s.id && batch->model.faces[0].orientation == 1 &&
          batch->model.faces[1].surface == second_chart.id &&
          batch->model.faces[1].orientation == -1,
          "Batch face construction lost request ownership, chart or orientation");
  const auto batch_source = encode(source,{});
  auto late_failure = requests;
  late_failure.push_back({99999,island,{}});
  require(!build_planar_regions_batch(source,late_failure) && encode(source,{}) == batch_source,
          "Failed later request published or mutated earlier face geometry");
  const auto no_requests = build_planar_regions_batch(source,{});
  require(bool(no_requests) && no_requests->faces.empty() &&
          no_requests->offsets == std::vector<size_t>{0} &&
          encode(no_requests->model,{}) == batch_source,
          "Empty reconstruction batch changed source geometry");
  const auto empty = build_planar_regions(nested->model,s.id,{}, {},&error);
  require(bool(empty) && empty->faces.empty() &&
          encode(empty->model,{}) == encode(nested->model,{}),
          "Empty face transaction changed existing source geometry");
  FaceRegionOptions limited; limited.max_visits = 1;
  require(!build_planar_regions(source,s.id,loops,limited),"Face transaction ignored its work budget");
  require(!build_planar_regions(source,99999,loops),"Missing support accepted");
  Model overflow = source;
  overflow.next_id = std::numeric_limits<Id>::max();
  require(!build_planar_regions(overflow,s.id,loops),"Face identity overflow accepted");
  auto missing = loops; missing[0][0].edge = 99999;
  require(!build_planar_regions(source,s.id,missing),"Missing boundary edge accepted");
  auto inverted = loops; inverted[1][0].reversed = false;
  require(!build_planar_regions(source,s.id,inverted),"Invalid nesting created overlapping faces");
  // The same face builder handles bounded curved charts with explicitly checked
  // per-occurrence UV curves. The inner rectangle is a real hole in that chart.
  for (SurfaceKind kind : {SurfaceKind::Cylinder,SurfaceKind::Sphere}) {
    Model curved;
    Surface support;
    support.kind = kind; support.origin = {3,-2,5};
    support.u = {2,.1,0}; support.v = {.3,1.5,.2}; support.w = {.1,.2,3};
    support.id = curved.next_id++; curved.surfaces.push_back(support);
    auto rectangle = [&](double a, double b, double low, double high) {
      auto latitude = [&](double v) {
        return kind == SurfaceKind::Cylinder ?
            Curve{0,CurveKind::Conic,support.origin+support.w*v,support.u,support.v} :
            Curve{0,CurveKind::Conic,support.origin+support.w*std::sin(v),
                  support.u*std::cos(v),support.v*std::cos(v)};
      };
      const Curve bottom = latitude(low), top = latitude(high);
      auto meridian = [&](double u) {
        return Curve{0,CurveKind::Conic,support.origin,
                     support.u*std::cos(u)+support.v*std::sin(u),support.w};
      };
      std::vector<Curve> spatial{bottom,{},top,{}};
      std::vector<std::pair<double,double>> trims{{a,b},{0,1},{b,a},{0,1}};
      std::vector<Curve> parameters{
          {0,CurveKind::Line,{0,low,0},{1,0,0}},
          {0,CurveKind::Line,{b,low,0},{0,high-low,0}},
          {0,CurveKind::Line,{0,high,0},{1,0,0}},
          {0,CurveKind::Line,{a,high,0},{0,low-high,0}}};
      if (kind == SurfaceKind::Cylinder) {
        spatial[1] = *line(evaluate(bottom,b),evaluate(top,b));
        spatial[3] = *line(evaluate(top,a),evaluate(bottom,a));
      }
      else {
        spatial[1] = meridian(b); spatial[3] = meridian(a);
        trims[1] = {low,high}; trims[3] = {high,low};
        parameters[1] = {0,CurveKind::Line,{b,0,0},{0,1,0}};
        parameters[3] = {0,CurveKind::Line,{a,0,0},{0,1,0}};
      }
      std::vector<Coedge> result;
      Id first = 0, previous = 0;
      for (size_t i = 0; i < spatial.size(); ++i) {
        require(append_curve(curved,spatial[i],trims[i].first,trims[i].second,previous,
                             i == 3 ? first : 0,false,&selection,&error),error);
        const Edge &e = curved.edges.back();
        if (!first) first = e.vertices[0];
        previous = e.vertices[1];
        result.push_back({e.id,false,std::make_shared<const Curve>(parameters[i])});
      }
      return result;
    };
    const auto outer = rectangle(-.5,.6,kind == SurfaceKind::Cylinder ? .2 : -.3,
                                 kind == SurfaceKind::Cylinder ? .8 : .4);
    auto hole = rectangle(-.2,.2,kind == SurfaceKind::Cylinder ? .3 : -.1,
                          kind == SurfaceKind::Cylinder ? .5 : .2);
    std::reverse(hole.begin(),hole.end());
    for (Coedge &use : hole) use.reversed = true;
    const std::vector<std::vector<Coedge>> boundaries{outer,hole};
    const SurfaceDomain domain{{-.6,-.5},{.7,1}};
    const auto material_cut = rectangle(-.4,-.3,kind == SurfaceKind::Cylinder ? .3 : -.1,
                                        kind == SurfaceKind::Cylinder ? .5 : .2);
    const auto void_cut = rectangle(-.1,.1,kind == SurfaceKind::Cylinder ? .35 : 0,
                                    kind == SurfaceKind::Cylinder ? .45 : .1);
    std::vector<Coedge> raw_graph = outer;
    raw_graph.insert(raw_graph.end(),hole.begin(),hole.end());
    const auto raw_faces = build_face_partition(curved,support.id,raw_graph,domain,{},&error);
    require(bool(raw_faces),error);
    require(raw_faces->faces.size() == 2,"Closed curved cut did not create inner and outer faces");
    size_t hole_count = 0;
    std::map<Id,std::vector<bool>> cut_directions;
    for (const auto &face : raw_faces->model.faces) {
      hole_count += face.holes.size();
      auto track = [&](const auto &loop) {
        for (const Coedge &use : loop)
          for (const Coedge &cut : hole)
            if (use.edge == cut.edge) {
              cut_directions[use.edge].push_back(use.reversed);
              require(use.parameter_curve == cut.parameter_curve,
                      "Curved partition replaced supplied UV curve data");
            }
      };
      track(face.outer);
      for (const auto &inner : face.holes) track(inner);
    }
    require(hole_count == 1 && cut_directions.size() == 4,
            "Closed curved cut lost its surrounding hole");
    for (const auto &[id,directions] : cut_directions)
      require(directions.size() == 2 && directions[0] != directions[1],
              "Curved neighboring faces failed to share opposite cut occurrences");
    const auto partition_bytes = encode(raw_faces->model,{});
    const auto loaded_partition = decode(partition_bytes.data(),partition_bytes.size(),&error);
    require(bool(loaded_partition) && encode(loaded_partition->model,{}) == partition_bytes,
            "Curved graph face partition failed persistence");
    const auto input_bytes = encode(curved,{});
    const auto rebuilt = build_chart_regions(curved,support.id,domain,boundaries,{},&error);
    require(bool(rebuilt),error);
    auto no_maps = boundaries;
    for (auto &loop : no_maps) for (Coedge &use : loop) use.parameter_curve.reset();
    FaceRegionOptions generate; generate.generate_missing_parameter_curves = true;
    generate.generate_witnesses = true;
    const auto generated = build_chart_regions(curved,support.id,domain,no_maps,generate,&error);
    require(bool(generated) && generated->faces.size() == 1,error);
    require(generated->model.edges.size() == curved.edges.size() &&
            generated->model.curves.size() == curved.curves.size() &&
            generated->model.vertices.size() == curved.vertices.size(),
            "Automatic UV generation changed native spatial geometry");
    require(generated->witnesses.size() == 1,"Generated maps did not share the native witness pipeline");
    const auto generated_inside = classify_face_trim_point(generated->model,generated->model.faces.back(),
                                                           generated->witnesses[0].position,{},&error);
    require(bool(generated_inside) && *generated_inside == PointClassification::Inside,
            "Automatically mapped curved face could not be queried: "+error);
    const Face &generated_face = generated->model.faces.back();
    auto check_generated = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        const Edge &e = *edge(curved,use.edge);
        require(use.parameter_curve && use.parameter_tolerance == generate.tolerance &&
                check_parameter_curve(*curve(curved,e.curve),*use.parameter_curve,support,e,
                                       use.parameter_tolerance).status == ParameterCurveStatus::Verified,
                "Generated native face contains an unverified parameter curve");
      }
    };
    check_generated(generated_face.outer);
    for (const auto &loop : generated_face.holes) check_generated(loop);
    require(generated_face.holes.size() == 1,"Automatic maps lost a curved face hole");
    const auto generated_bytes = encode(generated->model,{});
    const auto generated_reload = decode(generated_bytes.data(),generated_bytes.size(),&error);
    require(bool(generated_reload) && encode(generated_reload->model,{}) == generated_bytes,
            "Automatically generated native UV data failed save/reload");
    require(encode(curved,{}) == input_bytes,"Automatic UV generation mutated its source model");
    FaceRegionOptions fit_limited = generate; fit_limited.max_visits = 1;
    require(!build_chart_regions(curved,support.id,domain,no_maps,fit_limited),
            "Automatic face maps ignored the shared verification budget");
    require(rebuilt->faces.size() == 1 && rebuilt->model.faces.back().outer.size() == 4 &&
            rebuilt->model.faces.back().holes.size() == 1 &&
            rebuilt->model.faces.back().holes[0].size() == 4,
            "Curved chart did not reconstruct its native outer and hole");
    auto reversed_source = rebuilt->model;
    reversed_source.faces.back().orientation = -1;
    std::vector<Coedge> cuts = material_cut;
    cuts.insert(cuts.end(),void_cut.begin(),void_cut.end());
    const auto before_split = encode(reversed_source,{});
    FaceRegionOptions with_witness; with_witness.generate_witnesses = true;
    const auto source_pieces = split_face_regions(reversed_source,rebuilt->faces[0],cuts,domain,with_witness,&error);
    require(bool(source_pieces) && source_pieces->faces.size() == 2,
            "Curved source trim filtering lost valid cuts or filled source voids: "+error);
    require(source_pieces->witnesses.size() == source_pieces->faces.size(),
            "Curved source pieces lack requested witnesses");
    const auto evaluator = parametric_surface(reversed_source,support.id,domain,&error);
    require(bool(evaluator),error);
    for (const auto &witness : source_pieces->witnesses) {
      const auto evaluated = evaluator->evaluate(witness.uv);
      require(bool(evaluated) && length(evaluated->position-witness.position) < 1e-12,
              "Native curved witness disagrees with parametric support evaluation");
      const double low = kind == SurfaceKind::Cylinder ? .3 : -.1;
      const double high = kind == SurfaceKind::Cylinder ? .5 : .2;
      require(!(witness.uv[0] > -.2 && witness.uv[0] < .2 &&
                witness.uv[1] > low && witness.uv[1] < high),
              "Curved source witness landed in the original hole");
    }
    size_t remaining_holes = 0;
    for (Id id : source_pieces->faces) {
      const Face *piece = face(source_pieces->model,id);
      require(piece && piece->orientation == -1,"Face split lost original orientation");
      remaining_holes += piece->holes.size();
      auto no_void_cut = [&](const auto &loop) {
        for (const Coedge &use : loop)
          for (const Coedge &cut : void_cut)
            require(use.edge != cut.edge,"A cut inside a source void survived as material");
      };
      no_void_cut(piece->outer);
      for (const auto &loop : piece->holes) no_void_cut(loop);
    }
    require(remaining_holes == 2,"Curved source pieces lost original hole or material cut border");
    std::vector<ClassifiedFaceRegion> curved_labels;
    for (Id id : source_pieces->faces)
      curved_labels.push_back({id,BooleanOperand::Second,FaceRegionMembership::Inside});
    const auto curved_selection = select_boolean_face_regions(source_pieces->model,curved_labels,
                                                                BooleanOperation::Subtract,&error);
    require(bool(curved_selection) && curved_selection->reversed.size() == source_pieces->faces.size(),
            "Curved native faces could not pass synthetic selection/orientation checks: "+error);
    for (const Face &selected : curved_selection->model.faces) {
      const Face *original = face(source_pieces->model,selected.id);
      require(original && selected.orientation == -original->orientation &&
              selected.holes.size() == original->holes.size(),
              "Curved selection lost native hole topology or orientation");
      for (size_t i = 0; i < selected.holes.size(); ++i)
        for (size_t j = 0; j < selected.holes[i].size(); ++j)
          require(selected.holes[i][j].parameter_curve == original->holes[i][j].parameter_curve,
                  "Curved selection lost hole UV payloads");
    }
    const auto curved_assembly = assemble_native_faces(source_pieces->model,source_pieces->faces,false,&error);
    require(bool(curved_assembly) && curved_assembly->shells.size() == 1,error);
    require(!assemble_native_faces(source_pieces->model,source_pieces->faces,true),
            "A bounded curved patch was falsely accepted as a closed shell");
    const auto assembled_bytes = encode(curved_assembly->model,{});
    const auto loaded_assembly = decode(assembled_bytes.data(),assembled_bytes.size(),&error);
    require(bool(loaded_assembly) && encode(loaded_assembly->model,{}) == assembled_bytes,
            "Assembled curved native patch failed save/reload");
    const auto piece_bytes = encode(source_pieces->model,{});
    const auto piece_reload = decode(piece_bytes.data(),piece_bytes.size(),&error);
    require(bool(piece_reload) && encode(piece_reload->model,{}) == piece_bytes,
            "Source-filtered curved face pieces failed save/reload");
    require(encode(reversed_source,{}) == before_split,"Source-filtered face split mutated its input");
    if (kind == SurfaceKind::Sphere) {
      auto world = [&](double u, double v) {
        return support.origin+(support.u*std::cos(u)+support.v*std::sin(u))*std::cos(v)+
               support.w*std::sin(v);
      };
      auto check_sphere = [&](const Model &model) {
        const Face &f = *face(model,rebuilt->faces[0]);
        for (const auto &query : std::vector<std::pair<SurfaceUV,PointClassification>>{
                 {{{0,.3}},PointClassification::Inside},
                 {{{0,0}},PointClassification::Outside},
                 {{{0,.7}},PointClassification::Outside},
                 {{{1,.3}},PointClassification::Outside},
                 {{{.6,0}},PointClassification::Uncertain}}) {
          const auto state = classify_face_trim_point(model,f,world(query.first[0],query.first[1]),{},&error);
          require(bool(state) && *state == query.second,"Sphere trim query failed: "+error);
        }
      };
      check_sphere(rebuilt->model);
      const auto broad_contact = classify_face_point(rebuilt->model,rebuilt->model.faces.back(),
                                                      support.origin,{10,0},&error);
      require(bool(broad_contact) && *broad_contact == PointClassification::Uncertain,
              "Sphere contact band omitted its quadratic term at the center");
      // Fixture only: cubic Hermite spans approximate a known meridian. The
      // native source correspondence checker must verify the full tolerance;
      // the point classifier itself performs no fitting or curve replacement.
      Model spline_sphere = rebuilt->model;
      const Edge &meridian = *edge(spline_sphere,outer[1].edge);
      const Curve original = *curve(spline_sphere,meridian.curve);
      RationalBSplineCurve data;
      data.degree = 3;
      data.knots.assign(4,meridian.start);
      data.poles.push_back(evaluate(original,meridian.start));
      for (int i = 0; i < 64; ++i) {
        const double a = meridian.start+(meridian.end-meridian.start)*i/64;
        const double b = i == 63 ? meridian.end :
            meridian.start+(meridian.end-meridian.start)*(i+1)/64;
        data.poles.push_back(evaluate(original,a)+tangent(original,a)*((b-a)/3));
        data.poles.push_back(evaluate(original,b)-tangent(original,b)*((b-a)/3));
        data.poles.push_back(evaluate(original,b));
        data.knots.insert(data.knots.end(),i == 63 ? 4 : 3,b);
      }
      data.weights.assign(data.poles.size(),1);
      const auto meridian_curve = bspline_curve(data);
      require(bool(meridian_curve),"Sphere spline fixture construction failed");
      for (Curve &c : spline_sphere.curves)
        if (c.id == meridian.curve) { const Id id = c.id; c = *meridian_curve; c.id = id; }
      const auto bounded_check = check_parameter_curve(*meridian_curve,*outer[1].parameter_curve,
          support,meridian,1e-9,nullptr,nullptr,512);
      require(bounded_check.status == ParameterCurveStatus::Verified,
              "Polynomial spline correspondence exhausted a bounded work allowance");
      require(validate_source(spline_sphere,&error),"Sphere spline correspondence: "+error);
      const auto spline_inside = classify_face_trim_point(spline_sphere,spline_sphere.faces.back(),world(0,.3),{},&error);
      const auto spline_hole = classify_face_trim_point(spline_sphere,spline_sphere.faces.back(),world(0,0),{},&error);
      require(bool(spline_inside) && *spline_inside == PointClassification::Inside &&
              bool(spline_hole) && *spline_hole == PointClassification::Outside,
              "Sphere spline border classification failed: "+error);
      Model shifted = rebuilt->model;
      for (Face &f : shifted.faces) {
        auto offset = [&](Coedge &use) {
          auto uv = std::make_shared<Curve>(*use.parameter_curve);
          uv->origin.x += 2*std::numbers::pi; use.parameter_curve = uv;
        };
        for (Coedge &use : f.outer) offset(use);
        for (auto &loop : f.holes) for (Coedge &use : loop) offset(use);
      }
      require(validate_source(shifted,&error),error);
      check_sphere(shifted);
      auto missing = rebuilt->model; missing.faces.back().outer[0].parameter_curve.reset();
      require(!classify_face_trim_point(missing,missing.faces.back(),world(0,.3)),
              "Sphere trimming guessed a missing parameter curve");
      auto outside_latitude = rebuilt->model;
      for (Face &f : outside_latitude.faces) {
        auto flip = [&](Coedge &use) {
          auto uv = std::make_shared<Curve>(*use.parameter_curve);
          uv->origin.x += std::numbers::pi;
          uv->origin.y = std::numbers::pi-uv->origin.y;
          uv->u.y = -uv->u.y;
          use.parameter_curve = uv;
        };
        for (Coedge &use : f.outer) flip(use);
        for (auto &loop : f.holes) for (Coedge &use : loop) flip(use);
      }
      require(validate_source(outside_latitude,&error),error);
      require(!classify_face_trim_point(outside_latitude,outside_latitude.faces.back(),world(0,.3)),
              "A sphere chart beyond the pole limits was accepted");
    }
    if (kind == SurfaceKind::Cylinder) {
      Model general = rebuilt->model;
      const Edge &e = *edge(general,outer[1].edge);
      const Curve spatial = *curve(general,e.curve);
      const Curve parameter = *outer[1].parameter_curve;
      const auto spline = bspline_curve({2,{0,0,0,1,1,1},
          {evaluate(spatial,0),evaluate(spatial,.5),evaluate(spatial,1)},{1,.7,1}});
      const auto uv_spline = bspline_curve({2,{0,0,0,1,1,1},
          {evaluate(parameter,0),evaluate(parameter,.5),evaluate(parameter,1)},{1,.7,1}});
      require(bool(spline) && bool(uv_spline),"Cylindrical spline-border fixture failed");
      for (Curve &c : general.curves)
        if (c.id == e.curve) { const Id id = c.id; c = *spline; c.id = id; }
      auto parameter_pointer = std::make_shared<const Curve>(*uv_spline);
      for (Face &f : general.faces)
        for (Coedge &use : f.outer)
          if (use.edge == e.id) use.parameter_curve = parameter_pointer;
      require(validate_source(general,&error),error);
      auto world = [&](double u, double v) {
        return support.origin+support.u*std::cos(u)+support.v*std::sin(u)+support.w*v;
      };
      auto check_chart = [&](const Model &model) {
        const Face &f = *face(model,rebuilt->faces[0]);
        for (const auto &query : std::vector<std::pair<SurfaceUV,PointClassification>>{
                 {{{0,.65}},PointClassification::Inside},
                 {{{0,.4}},PointClassification::Outside},
                 {{{0,1}},PointClassification::Outside},
                 {{{2,.6}},PointClassification::Outside},
                 {{{.6,.6}},PointClassification::Uncertain}}) {
          const auto state = classify_face_trim_point(model,f,world(query.first[0],query.first[1]),{},&error);
          require(bool(state) && *state == query.second,"Cylinder spline-border query failed: "+error);
        }
      };
      check_chart(general);
      Model shifted = general;
      auto offset_parameter = [&](Coedge &use) {
        auto uv = std::make_shared<Curve>(*use.parameter_curve);
        if (uv->kind == CurveKind::BSpline) {
          auto data = std::make_shared<RationalBSplineCurve>(*uv->spline);
          for (Vec3 &pole : data->poles) pole.x += 2*std::numbers::pi;
          uv->spline = data;
        }
        else uv->origin.x += 2*std::numbers::pi;
        use.parameter_curve = uv;
      };
      for (Face &f : shifted.faces) {
        for (Coedge &use : f.outer) offset_parameter(use);
        for (auto &loop : f.holes) for (Coedge &use : loop) offset_parameter(use);
      }
      require(validate_source(shifted,&error),error);
      check_chart(shifted);
      Model wrapped = general;
      for (Coedge &use : wrapped.faces.back().outer)
        if (use.edge == e.id) offset_parameter(use);
      require(validate_source(wrapped,&error),error);
      require(!classify_face_trim_point(wrapped,wrapped.faces.back(),world(0,.65)),
              "A discontinuous/full-wrap cylindrical chart was silently stitched");
      Model missing_uv = general;
      missing_uv.faces.back().outer[0].parameter_curve.reset();
      require(!classify_face_trim_point(missing_uv,missing_uv.faces.back(),world(0,.65)),
              "General cylinder border classification guessed a missing UV curve");
      const auto bytes = encode(general,{});
      const auto restored = decode(bytes.data(),bytes.size(),&error);
      require(bool(restored),error); check_chart(restored->model);
    }
    require(!validate(rebuilt->model),"Legacy display accepted unintegrated curved UV faces");
    const Edge &cut = *edge(rebuilt->model,outer[0].edge);
    const auto split = partition_edges(rebuilt->model,std::vector<EdgeSplitPoint>{
        {cut.id,(cut.start+cut.end)/2}},&error);
    require(bool(split),error);
    require(split->model.faces.back().outer.size() == 5,
            "Rebuilt curved face could not undergo another native boundary split");
    const auto bytes = encode(split->model,{});
    const auto restored = decode(bytes.data(),bytes.size(),&error);
    require(bool(restored) && encode(restored->model,{}) == bytes,
            "Reconstructed curved face failed native storage");
    require(encode(curved,{}) == input_bytes,"Curved face builder mutated its source");
    auto missing_uv = boundaries; missing_uv[0][0].parameter_curve.reset();
    require(!build_chart_regions(curved,support.id,domain,missing_uv),
            "Curved face construction guessed missing UV data");
    SurfaceDomain wraps = domain; wraps.max[0] = wraps.min[0]+2*std::numbers::pi;
    require(!build_chart_regions(curved,support.id,wraps,boundaries),
            "Full periodic wrap published without seam stitching");
    require(!build_chart_regions(curved,support.id,{{-.1,-.5},{.7,1}},boundaries),
            "Curved boundary escaped its declared chart");
    if (kind == SurfaceKind::Sphere)
      require(!build_chart_regions(curved,support.id,
          {{-.6,-std::numbers::pi/2},{.7,1}},boundaries),
          "Sphere pole accepted as a regular face chart");
  }
  std::cout << "Native face region construction tests passed\n";
}
