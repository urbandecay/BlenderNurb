/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_coplanar.hh"
#include "SOL_spline.hh"
#include "affine_rim_recovery.hh"
#include "analytic_operand_internal.hh"
#include "boundary_interface.hh"
#include "shared_planar_regions.hh"
#include "boolean_selection_internal.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <numbers>
#include <set>

using namespace blender::solid;
namespace {
void require(bool ok,const std::string &message)
{ if (!ok) { std::cerr << message << '\n'; std::exit(1); } }
Id disk(Model &m,Vec3 center,double radius,std::string &error,double hole = 0,bool clockwise = false)
{
  Surface s; s.id = m.next_id++; s.origin = center; s.u = {1,0,0}; s.v = {0,1,0}; m.surfaces.push_back(s);
  Face f; f.id = m.next_id++; f.surface = s.id;
  auto loop = [&](double r,bool reverse) {
    const Curve c{0,CurveKind::Conic,center,{r,0,0},{0,r,0}};
    Selection added;
    require(append_curve(m,c,0,std::numbers::pi,0,0,false,&added,&error),error);
    const Edge a = *edge(m,added.edges.front());
    require(append_curve(m,c,std::numbers::pi,2*std::numbers::pi,a.vertices[1],a.vertices[0],false,&added,&error),error);
    std::vector<Coedge> result{{a.id,false},{added.edges.back(),false}};
    if (reverse) { std::reverse(result.begin(),result.end()); for (auto &use : result) use.reversed = !use.reversed; }
    return result;
  };
  f.outer = loop(radius,clockwise); if (hole) f.holes = {loop(hole,!clockwise)};
  m.faces.push_back(f); return f.id;
}
Id polygon(Model &m,const std::vector<Vec3> &points,std::string &error)
{
  Surface s; s.id = m.next_id++; s.u = {1,0,0}; s.v = {0,1,0}; m.surfaces.push_back(s);
  Face f; f.id = m.next_id++; f.surface = s.id; Id first = 0,previous = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    Selection added;
    require(append_curve(m,*line(points[i],points[(i+1)%points.size()]),0,1,previous,
        i+1 == points.size() ? first : 0,false,&added,&error),error);
    const Edge &e = *edge(m,added.edges.front()); if (!i) first = e.vertices[0]; previous = e.vertices[1];
    f.outer.push_back({e.id,false});
  }
  m.faces.push_back(f); return f.id;
}
double area(const Model &m)
{
  Vec3 integral;
  for (const Face &f : m.faces) {
    auto loop = [&](const auto &uses) {
      for (const Coedge &use : uses) {
        const Edge &e = *edge(m,use.edge); const Curve &c = *curve(m,e.curve);
        const double a = use.reversed ? e.end : e.start,b = use.reversed ? e.start : e.end;
        if (c.kind == CurveKind::Line) integral = integral+cross(c.origin,c.u)*(b-a);
        else {
          require(c.kind == CurveKind::Conic,"Planar Boolean replaced native analytic borders");
          integral = integral+cross(c.origin,c.u)*(std::cos(b)-std::cos(a))+
              cross(c.origin,c.v)*(std::sin(b)-std::sin(a))+cross(c.u,c.v)*(b-a);
        }
      }
    };
    loop(f.outer); for (const auto &hole : f.holes) loop(hole);
  }
  return length(integral)/2;
}
void check_interfaces(const Model &source,Id a,Id b,size_t expected_faces,std::string &error)
{
  const auto before = encode(source,{});
  const auto raw = intersect_coplanar_face_interfaces(source,a,b,{},&error);
  require(bool(raw),"Original-border interface discovery failed: "+error);
  const auto graph = build_intersection_graph(source,raw->events,raw->cuts,1e-9,&error);
  require(graph && graph->model.curves.size() == source.curves.size(),
          "Coplanar interface allocation duplicated original supports: "+error);
  const auto backwards = intersect_coplanar_face_interfaces(source,b,a,{},&error);
  const auto reverse_graph = backwards ? build_intersection_graph(source,backwards->events,backwards->cuts,1e-9,&error) : std::nullopt;
  require(reverse_graph && encode(reverse_graph->model,{}) == encode(graph->model,{}),
          "Coplanar raw discovery allocation depends on operand order: "+error);
  for (const auto &cut : raw->cuts) {
    const Edge &original = *edge(source,cut.source_edge);
    require(cut.curve.id == original.curve && cut.uses.size() == 2,
            "Open coplanar interfaces lost original edge identity or incident faces");
    size_t boundary = 0;
    for (const auto &use : cut.uses) boundary += use.source_boundary;
    require(boundary >= 1,"Raw coplanar interface was published as a fresh interior curve");
  }
  if (!raw->cuts.empty()) {
    std::vector<IntersectionFaceRegionRequest> requests{{a},{b}};
    const auto rebuilt = resolve_analytic_cut_faces(*graph,requests,{},&error);
    require(rebuilt && rebuilt->regions.faces.size() == expected_faces,
            "Automatically discovered coplanar interfaces failed full region reconstruction: "+error);
    for (size_t i = 0; i < 2; ++i) {
      Model original = source; const Id id = i ? b : a;
      std::erase_if(original.faces,[&](const Face &f) { return f.id != id; });
      Model pieces = rebuilt->regions.model;
      std::set<Id> kept;
      for (size_t j = rebuilt->regions.offsets[i]; j < rebuilt->regions.offsets[i+1]; ++j)
        kept.insert(rebuilt->regions.faces[j]);
      std::erase_if(pieces.faces,[&](const Face &f) { return !kept.contains(f.id); });
      require(std::abs(area(pieces)-area(original)) < 1e-9,
              "Coplanar reused interfaces failed original material area conservation");
    }
  }
  else require(encode(graph->model,{}) == before,"Disjoint coplanar discovery changed native geometry");
  const auto bytes = encode(graph->model,{}); const auto loaded = decode(bytes.data(),bytes.size(),&error);
  require(loaded && encode(loaded->model,{}) == bytes && encode(source,{}) == before,
          "Coplanar discovery lost persistence or mutated original data");
}

void check_spline_conic_crossing(std::string &error, bool translated_chart)
{
  Model model;
  const Id clipped = polygon(model, {{.5, -1.25, 0}, {2, -1.25, 0},
                                     {2, 1.25, 0}, {.5, 1.25, 0}}, error);
  const Id round = disk(model, {}, 1, error);
  const Edge &trim = *edge(model, face(model, clipped)->outer.back().edge);
  if (translated_chart) {
    model.surfaces.front().origin.x = 2.25;
  }
  auto spline = bspline_curve({2, {0, 0, 0, 1, 1, 1},
                              {{.5, 1.25, 0}, {translated_chart ? .27 : .25, 0, 0},
                               {.5, -1.25, 0}}, {1, .875, 1}});
  require(bool(spline), "Could not create the original planar spline trim");
  spline->id = trim.curve;
  for (Curve &curve : model.curves) {
    if (curve.id == trim.curve) {
      curve = *spline;
      break;
    }
  }

  const auto before = encode(model, {});
  const auto interface = intersect_coplanar_face_interfaces(model, clipped, round, {}, &error);
  require(interface && !interface->cuts.empty(), "Planar spline/conic interface failed: " + error);
  size_t crossings = 0;
  for (const IntersectionEvent &event : interface->events) {
    if (event.attachments.size() != 2) {
      continue;
    }
    const auto &point = event.position;
    require(point.z == 0 && std::abs(point.x * point.x + point.y * point.y - 1) < 1e-10 &&
                std::count_if(event.attachments.begin(), event.attachments.end(),
                              [&](const auto &hit) { return hit.edge == trim.id; }) == 1,
            "Spline/conic contact lost its original curve attachment or circle incidence");
    ++crossings;
  }
  require(crossings == 2, "Planar spline/conic root inventory is incomplete");
  const auto graph = build_intersection_graph(model, interface->events, interface->cuts, 1e-9, &error);
  require(bool(graph), "Coplanar spline/conic graph failed: " + error);
  const auto rebuilt = detail::resolve_cut_faces(
      *graph, std::vector<IntersectionFaceRegionRequest>{{clipped}, {round}}, {}, true, &error);
  require(rebuilt && rebuilt->regions.faces.size() == 4, "Spline/conic region reconstruction: " + error);
  auto repeated = interface->cuts;
  const auto original = std::find_if(repeated.begin(), repeated.end(), [&](const auto &cut) {
    return cut.source_edge == trim.id;
  });
  require(original != repeated.end(), "The curved original trim was not reused");
  auto duplicate = *original;
  duplicate.id = repeated.back().id + 1;
  for (auto &use : duplicate.uses) {
    if (!use.source_boundary) {
      Curve map = *use.parameter_curve;
      map.spline = std::make_shared<const RationalBSplineCurve>(*map.spline);
      use.parameter_curve = std::make_shared<const Curve>(std::move(map));
    }
  }
  repeated.push_back(std::move(duplicate));
  const auto merged = build_intersection_graph(model, interface->events, repeated, 1e-9, &error);
  require(merged && merged->cuts.size() == graph->cuts.size() &&
              encode(merged->model, {}) == encode(graph->model, {}),
          "Identical spline maps did not reconcile as one native interface: " + error);
  for (auto &use : repeated.back().uses) {
    if (!use.source_boundary) {
      Curve map = *use.parameter_curve;
      auto data = std::make_shared<RationalBSplineCurve>(*map.spline);
      data->poles[1].x += 2e-11;
      map.spline = std::move(data);
      use.parameter_curve = std::make_shared<const Curve>(std::move(map));
    }
  }
  require(!build_intersection_graph(model, interface->events, repeated, 1e-9, &error) &&
              error.find("conflicting face incidence or chart") != std::string::npos,
          "A different spline chart merged into the original interface: " + error);
  const auto reverse = intersect_coplanar_face_interfaces(model, round, clipped, {}, &error);
  const auto reverse_graph = reverse ?
      build_intersection_graph(model, reverse->events, reverse->cuts, 1e-9, &error) : std::nullopt;
  require(reverse_graph && encode(reverse_graph->model, {}) == encode(graph->model, {}) &&
              encode(model, {}) == before,
          "Planar spline/conic discovery depends on operand order or changed the original model");
}

void check_external_endpoint_contact(std::string &error)
{
  for (bool affine : {false,true}) {
    Model m; const Id a = disk(m,{},1,error),b = disk(m,{2,0,0},1,error);
    if (affine) {
      auto point = [](Vec3 p) { return Vec3{3+2*p.x+.25*p.y,-2+.5*p.x-1.5*p.y,0}; };
      auto direction = [](Vec3 p) { return Vec3{2*p.x+.25*p.y,.5*p.x-1.5*p.y,0}; };
      for (auto &v : m.vertices) v.position = point(v.position);
      for (auto &c : m.curves) { c.origin = point(c.origin); c.u = direction(c.u); c.v = direction(c.v); }
      for (auto &s : m.surfaces) { s.origin = point(s.origin); s.u = direction(s.u); s.v = direction(s.v); }
    }
    const auto before = encode(m,{});
    const auto raw = intersect_coplanar_face_interfaces(m,a,b,{},&error);
    require(raw && raw->cuts.empty() && raw->events.size() == 4,
            "Exact external Conic endpoint discovery failed: "+error);
    for (const auto &event : raw->events)
      require(event.vertex && event.attachments.size() == 2,
              "External endpoint contact lost its original vertex/trim attachments");
    const auto graph = build_intersection_graph(m,raw->events,raw->cuts,1e-9,&error);
    require(graph && graph->aliases.size() == 1 && graph->model.edges.size() == m.edges.size() &&
            graph->model.curves.size() == m.curves.size() && graph->model.vertices.size()+1 == m.vertices.size(),
            "External endpoint proof created fitted supports or spurious boundary fragments: "+error);
    const auto reverse = intersect_coplanar_face_interfaces(m,b,a,{},&error);
    const auto reversed_graph = reverse ? build_intersection_graph(m,reverse->events,reverse->cuts,1e-9,&error) : std::nullopt;
    require(reversed_graph && encode(reversed_graph->model,{}) == encode(graph->model,{}),
            "External endpoint discovery depends on source operand order: "+error);
    CoplanarInterfaceOptions limited; limited.crossings.max_junction_visits = raw->junction_visits-1;
    require(!intersect_coplanar_face_interfaces(m,a,b,limited,&error),
            "External endpoint certificate escaped its shared work budget");
    const auto bytes = encode(graph->model,{}); const auto reload = decode(bytes.data(),bytes.size(),&error);
    require(reload && encode(reload->model,{}) == bytes && encode(m,{}) == before,
            "External endpoint proof lost native persistence or changed original geometry");
    // Proving contact does not make a pinched planar material region regular.
    require(!overlay_coplanar_faces(m,a,b,{},&error),
            "External tangency bypassed the nonsimple planar-region restriction");
  }
  for (double center : {std::nextafter(2.,0.),std::nextafter(2.,INFINITY)}) {
    Model m; const Id a = disk(m,{},1,error),b = disk(m,{center,0,0},1,error);
    const auto before = encode(m,{});
    require(!intersect_coplanar_face_interfaces(m,a,b,{},&error) && encode(m,{}) == before,
            "A one-ULP gap/overlap was promoted to an exact endpoint contact");
  }
  Model phase; const Id a = disk(phase,{},1,error),b = disk(phase,{2,0,0},1,error);
  const Id changed = face(phase,b)->outer.front().edge;
  for (auto &e : phase.edges) if (e.id == changed) e.end = std::nextafter(e.end,0.);
  require(!intersect_coplanar_face_interfaces(phase,a,b,{},&error),
          "A nearby non-cardinal native trim acquired a quarter-turn endpoint identity");

  // Two independent scopes can each have a valid pair contact without proving
  // identity between the nearby junctions. Retain the global proximity guard.
  Model nearby;
  std::array<Id,4> scopes{};
  for (auto &id : scopes) id = polygon(nearby,{{-4,-4,0},{4,-4,0},{4,4,0},{-4,4,0}},error);
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  for (size_t i = 0; i < 4; ++i) {
    const Curve c{0,CurveKind::Conic,{i%2 ? 2. : 0.,i/2 ? 1e-10 : 0.,0},{1,0,0},{0,1,0}};
    const double start = i%2 ? std::numbers::pi : 0.,end = i%2 ? 2*std::numbers::pi : std::numbers::pi;
    const Id first = Id(events.size()+1); events.push_back({first,evaluate(c,start),{}});
    const Id last = Id(events.size()+1); events.push_back({last,evaluate(c,end),{}});
    const auto uv = std::make_shared<const Curve>(c);
    cuts.push_back({Id(cuts.size()+1),c,start,end,first,last,
                   {{scopes[2*(i/2)],false,uv},{scopes[2*(i/2)+1],false,uv}}});
  }
  const auto query = build_intersection_graph(nearby,events,cuts,1e-9,&error);
  require(bool(query),"Nearby independent tangent junction fixture failed: "+error);
  const auto before = encode(query->model,{});
  const auto unproved = discover_planar_conic_crossings(*query);
  require(unproved.status == PlanarCutCrossings::Status::Unresolved && unproved.events.empty(),
          "A proved pair contact hid another nearby junction lacking common native identity");
  require(encode(query->model,{}) == before,"Late endpoint ambiguity changed source data");
}

void check_shared_endpoint_search(bool mixed,std::string &error)
{
  Model m;
  const Id a = polygon(m,{{-4,-4,0},{4,-4,0},{4,4,0},{-4,4,0}},error);
  Face other = *face(m,a); other.id = m.next_id++; m.faces.push_back(other);
  const double pi = std::numbers::pi,x = mixed ? .4 : .5,y = std::sqrt(1-x*x);
  Curve first = mixed ? Curve{0,CurveKind::Line,{x,-2,0},{0,1,0}} :
                        Curve{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  Curve second{0,CurveKind::Conic,mixed ? Vec3{} : Vec3{1,0,0},{1,0,0},{0,1,0}};
  const std::vector<IntersectionEvent> events{{1,{x,y,0},{}},
      {2,mixed ? Vec3{x,-2,0} : Vec3{1,0,0},{}},{3,mixed ? Vec3{1,0,0} : Vec3{2,0,0},{}}};
  auto uses = [&](Curve c) {
    const auto uv = std::make_shared<const Curve>(c);
    return std::vector<IntersectionCurveUse>{{a,false,uv},{other.id,false,uv}};
  };
  const std::vector<IntersectionCurve> cuts{
      {1,first,mixed ? 0 : pi/3,mixed ? 2+y : 2*pi,mixed ? Id(2) : Id(1),mixed ? Id(1) : Id(2),uses(first)},
      {2,second,mixed ? std::acos(x) : 2*pi/3,2*pi,1,3,uses(second)}};
  const auto graph = build_intersection_graph(m,events,cuts,1e-9,&error);
  require(bool(graph),"Shared endpoint fixture failed: "+error);
  const auto before = encode(graph->model,{});
  auto discover = [&](const IntersectionGraphResult &input,PlanarCutCrossingOptions policy = {}) {
    return mixed ? discover_planar_line_conic_crossings(input,policy) : discover_planar_conic_crossings(input,policy);
  };
  const auto found = discover(*graph);
  require(found.status == PlanarCutCrossings::Status::Resolved && found.events.size() == 1 &&
          length(found.events[0].position-Vec3{x,-y,0}) < 1e-12,
          "A known endpoint hid the other transverse interior crossing: "+found.message);
  const auto divided = partition_intersection_graph(*graph,found.events,1e-9,&error);
  require(divided && divided->graph.cuts.size() == 4 &&
          divided->graph.model.vertices.size() == graph->model.vertices.size()+1,
          "Shared endpoint/interior crossing subdivision lost native topology: "+error);
  auto reordered = *graph; std::reverse(reordered.cuts.begin(),reordered.cuts.end());
  const auto repeated = discover(reordered);
  const auto repeated_graph = repeated.status == PlanarCutCrossings::Status::Resolved ?
      partition_intersection_graph(reordered,repeated.events,1e-9,&error) : std::nullopt;
  require(repeated_graph && encode(repeated_graph->graph.model,{}) == encode(divided->graph.model,{}),
          "Shared endpoint root discovery depends on input cut order");
  if (!mixed) {
    // Each full ellipse has roots at the other arc's endpoint, but neither
    // finite arc reaches a common root. This must be exclusion, not a weld.
    auto finite = *graph;
    const Id aid = finite.cuts[0].edge,bid = finite.cuts[1].edge;
    const Edge original_a = *edge(finite.model,aid);
    const Curve &bc = *curve(finite.model,edge(finite.model,bid)->curve);
    const Id left = finite.model.next_id++,lower = finite.model.next_id++;
    const double end = 4*pi/3;
    finite.model.vertices.push_back({left,evaluate(bc,pi)});
    finite.model.vertices.push_back({lower,evaluate(bc,end)});
    for (auto &e : finite.model.edges) {
      if (e.id == aid) { e.start = 0; e.end = std::nextafter(pi/3,-INFINITY); e.vertices = {original_a.vertices[1],original_a.vertices[0]}; }
      if (e.id == bid) { e.start = pi; e.end = end; e.vertices = {left,lower}; }
    }
    require(validate_source(finite.model,&error),"Finite exclusion conic fixture is invalid: "+error);
    const auto separated = discover(finite);
    require(separated.status == PlanarCutCrossings::Status::Resolved && separated.events.empty(),
            "An endpoint root outside the opposing finite trim was treated as an unresolved contact: "+separated.message);
    PlanarCutCrossingOptions quota; quota.max_junction_visits = separated.junction_visits-1;
    const auto limited = discover(finite,quota);
    require(limited.status != PlanarCutCrossings::Status::Resolved && limited.events.empty(),
            "Complete-support conic exclusion bypassed aggregate root search work");
  }
  auto unknown = *graph;
  const Id second_edge = unknown.cuts[1].edge;
  const Id known = edge(unknown.model,second_edge)->vertices[0],clone = unknown.model.next_id++;
  unknown.model.vertices.push_back({clone,vertex(unknown.model,known)->position});
  for (auto &e : unknown.model.edges) if (e.id == second_edge) e.vertices[0] = clone;
  require(validate_source(unknown.model,&error),"Distinct identity negative fixture is invalid: "+error);
  const auto unproved = discover(unknown);
  require(unproved.status != PlanarCutCrossings::Status::Resolved && unproved.events.empty(),
          "Coincident endpoint coordinates silently replaced a missing native identity");
  PlanarCutCrossingOptions limited; limited.max_junction_visits = found.junction_visits-1;
  const auto failed = discover(*graph,limited);
  require(failed.status != PlanarCutCrossings::Status::Resolved && failed.events.empty(),
          "Shared endpoint filtering bypassed work limits or published partial roots");
  require(encode(graph->model,{}) == before,"Shared endpoint discovery mutated source geometry");
}

void check_shared_planar_matching(std::string &error)
{
  Model m; const Id a = disk(m,{},2,error,.4),extra = disk(m,{1,0,0},.2,error);
  auto hole = face(m,extra)->outer; std::reverse(hole.begin(),hole.end());
  for (auto &use : hole) use.reversed = !use.reversed;
  for (auto &f : m.faces) if (f.id == a) f.holes.push_back(hole);
  Face b = *face(m,a); b.id = m.next_id++;
  std::rotate(b.outer.begin(),b.outer.begin()+1,b.outer.end());
  std::swap(b.holes[0],b.holes[1]);
  for (auto &loop : b.holes) std::rotate(loop.begin(),loop.begin()+1,loop.end());
  Surface plane; plane.id = m.next_id++; plane.origin = {3,-2,0}; plane.u = {0,2,0}; plane.v = {-.5,0,0};
  m.surfaces.push_back(plane); b.surface = plane.id; m.faces.push_back(b);
  const std::array<std::vector<Id>,2> groups{std::vector<Id>{a},std::vector<Id>{b.id}};
  auto match = [&](const Model &input,size_t visits = 1048576) {
    return blender::solid::detail::match_shared_planar_regions(input,groups,1e-9,visits);
  };
  const auto before = encode(m,{});
  const auto found = match(m);
  require(found.pairs.size() == 1 && found.pairs[0].same_sense,
          "Complete native outer/hole cycles did not match across Plane frames and loop starts");
  for (bool reverse : {false,true}) for (int orientation : {-1,1}) {
    auto directed = m;
    for (auto &f : directed.faces) if (f.id == b.id) {
      f.orientation = orientation;
      if (reverse) {
        auto flip = [](auto &loop) { std::reverse(loop.begin(),loop.end()); for (auto &use : loop) use.reversed = !use.reversed; };
        flip(f.outer); for (auto &loop : f.holes) flip(loop);
      }
    }
    const auto result = match(directed);
    require(result.pairs.size() == 1 && result.pairs[0].same_sense == (orientation*(reverse ? -1 : 1) == 1),
            "Shared planar matching confused loop traversal with physical face sense");
  }
  auto filled = m;
  for (auto &f : filled.faces) if (f.id == b.id) f.holes.clear();
  require(match(filled).pairs.empty(),"Matching outer borders hid different hole material");
  auto copied = m;
  for (auto &f : copied.faces) if (f.id == b.id) for (auto &use : f.holes[0]) {
    Edge clone = *edge(m,use.edge); clone.id = copied.next_id++; use.edge = clone.id; copied.edges.push_back(clone);
  }
  require(match(copied).pairs.empty(),"Coincident independent native edges were welded into a shared region");
  auto near = m;
  for (auto &s : near.surfaces) if (s.id == b.surface) s.origin.z += 1e-12;
  require(match(near).pairs.empty(),"Nearby native Planes were snapped into shared ownership");
  auto shifted_map = m;
  for (auto &f : shifted_map.faces) if (f.id == b.id) {
    auto &use = f.outer.front(); const auto projected = planar_parameter_curve(shifted_map,use.edge,f.surface);
    require(bool(projected),"Shared map negative fixture projection failed");
    Curve changed = *projected; changed.origin.x += 1e-12;
    use.parameter_curve = std::make_shared<const Curve>(changed);
  }
  require(match(shifted_map).pairs.empty(),"Different stored Plane chart was promoted to shared-region identity");
  {
    Model spline; const Id a = polygon(spline,{{-1,-1,0},{1,-1,0},{1,1,0},{-1,1,0}},error);
    Face b = *face(spline,a); b.id = spline.next_id++; spline.faces.push_back(b);
    const Edge &e = *edge(spline,b.outer[0].edge);
    const RationalBSplineCurve payload{
        2,
        {0, 0, 0, 1, 1, 1},
        {vertex(spline, e.vertices[0])->position, {0, -1, 0},
         vertex(spline, e.vertices[1])->position},
        {1, 1, 1}};
    Curve native = *bspline_curve(payload); native.id = e.curve;
    for (auto &c : spline.curves) if (c.id == e.curve) c = native;
    for (auto &f : spline.faces) for (auto &use : f.outer) {
      const auto uv = planar_parameter_curve(spline,use.edge,f.surface);
      require(bool(uv),"Native B-spline shared border projection failed");
      use.parameter_curve = std::make_shared<const Curve>(*uv);
    }
    const std::array<std::vector<Id>,2> groups{std::vector<Id>{a},std::vector<Id>{b.id}};
    const auto same = blender::solid::detail::match_shared_planar_regions(spline,groups,1e-9,1048576);
    require(same.pairs.size() == 1 && same.pairs[0].same_sense,
            "Shared planar matching lost native spline border/projection identity");
    auto independently_projected = spline;
    auto &use = independently_projected.faces.back().outer.front();
    Curve rounded_map = *use.parameter_curve;
    auto rounded_poles = std::make_shared<RationalBSplineCurve>(*rounded_map.spline);
    const double original_y = rounded_poles->poles[1].y;
    rounded_poles->poles[1].y = std::nextafter(original_y, INFINITY);
    rounded_map.spline = std::make_shared<const RationalBSplineCurve>(*rounded_poles);
    use.parameter_curve = std::make_shared<const Curve>(rounded_map);
    const auto rounded_match = [&]() {
      return blender::solid::detail::match_shared_planar_regions(
          independently_projected, groups, 1e-9, 1048576);
    };
    require(rounded_match().pairs.size() == 1,
            "Independent roundoff on an exact native spline broke shared planar ownership");
    rounded_poles->poles[1].y = original_y + 1e-12;
    rounded_map.spline = std::move(rounded_poles);
    use.parameter_curve = std::make_shared<const Curve>(rounded_map);
    require(rounded_match().pairs.empty(),
            "A spline map shifted beyond projection roundoff acquired shared planar ownership");

    for (auto &f : spline.faces) if (f.id == b.id) {
      Curve map = *f.outer[0].parameter_curve;
      auto payload = std::make_shared<RationalBSplineCurve>(*map.spline);
      payload->weights[0] += 1e-12; map.spline = std::move(payload);
      f.outer[0].parameter_curve = std::make_shared<const Curve>(map);
    }
    require(blender::solid::detail::match_shared_planar_regions(spline,groups,1e-9,1048576).pairs.empty(),
            "Different stored spline chart weights became shared-region identity");
    Curve saved_map = *spline.faces.front().outer.front().parameter_curve;
    auto rounded = std::make_shared<RationalBSplineCurve>(*saved_map.spline);
    rounded->poles[1].y += 1e-12;
    for (Face &f : spline.faces) {
      saved_map.spline = std::make_shared<const RationalBSplineCurve>(*rounded);
      f.outer.front().parameter_curve = std::make_shared<const Curve>(saved_map);
    }
    require(blender::solid::detail::match_shared_planar_regions(spline, groups, 1e-9, 1048576)
                    .pairs.size() == 1,
            "Identical independently verified stored spline maps lost shared planar identity");
    Curve extended = *bspline_curve(
        {2, {-1, -1, -1, 1, 1, 1}, {{-3, -1, 0}, {-1, -1, 0}, {1, -1, 0}}, {1, 1, 1}});
    extended.id = e.curve;
    for (Curve &curve : spline.curves) {
      if (curve.id == e.curve) {
        curve = extended;
      }
    }
    require(blender::solid::detail::match_shared_planar_regions(spline, groups, 1e-9, 1048576)
                    .pairs.size() == 1,
            "A shared saved trim used a valid clamped map with a wider original edge domain");
    rounded->poles[1].y += 1e-4;
    saved_map.spline = rounded;
    spline.faces.back().outer.front().parameter_curve = std::make_shared<const Curve>(saved_map);
    require(blender::solid::detail::match_shared_planar_regions(spline, groups, 1e-9, 1048576)
                    .pairs.empty(),
            "An unverified stored map was accepted as part of a shared plane");
  }
  {
    Model source;
    const Id first = polygon(source, {{-1,-1,0},{1,-1,0},{1,1,0},{-1,1,0}}, error);
    const Id rim = face(source, first)->outer.front().edge;
    const Id carrier = edge(source, rim)->curve;
    for (Curve &c : source.curves) {
      if (c.id == carrier) c.origin.z = 0x1p-53;
    }
    Surface shifted{source.next_id++, SurfaceKind::Plane, {1.25,0,0},
                    {0,-1,0}, {1,0,0}};
    source.surfaces.push_back(shifted);
    Face second = *face(source, first);
    second.id = source.next_id++;
    second.surface = shifted.id;
    source.faces.push_back(second);
    for (Face &f : source.faces) {
      const auto map = planar_parameter_curve(source, rim, f.surface, 1e-9, &error);
      require(bool(map), "Could not project the rounded native line: " + error);
      f.outer.front().parameter_curve = std::make_shared<const Curve>(*map);
    }
    require(validate_source(source, &error), "The rounded shared rim fixture is invalid: " + error);
    const std::array<std::vector<Id>,2> candidate{std::vector<Id>{first}, std::vector<Id>{second.id}};
    const auto shared = [&] {
      return blender::solid::detail::match_shared_planar_regions(source, candidate, 1e-9, 1048576);
    };
    require(shared().pairs.size() == 1,
            "Exactly matching rounded line lifts in translated Plane charts did not share material");
    auto &use = source.faces.back().outer.front();
    Curve altered = *use.parameter_curve;
    altered.origin.x += 1e-12;
    use.parameter_curve = std::make_shared<const Curve>(altered);
    require(shared().pairs.empty(), "A different rounded line lift became shared material");
  }
  bool exhausted = false;
  try { (void)match(m,found.visits-1); } catch (const std::runtime_error &) { exhausted = true; }
  require(exhausted && encode(m,{}) == before,"Shared native cycle matching ignored its quota or changed the source");
}

}
static void check_recover_affine_rim_from_both_faces()
{
  Model source;
  std::string error;
  const Vec3 start{-.5, 0, 0}, end{.5, 0, 0};
  for (const Vec3 point : {start, end, Vec3{0, 1, 0}, Vec3{0, 0, 1}}) {
    source.vertices.push_back({source.next_id++, point});
  }
  const std::array<Id, 4> vertices{source.vertices[0].id, source.vertices[1].id,
                                  source.vertices[2].id, source.vertices[3].id};
  const auto span = bspline_curve({1,
                                   {.25, .25, .75, .75},
                                   {{std::nextafter(-.5, 0.), 0, 0}, end},
                                   {1, 1}});
  require(span && append_curve(source, *span, .25, .75, vertices[0], vertices[1],
                               false, nullptr, &error),
          "Cannot create a saved two-pole border: " + error);
  const Id rim = source.edges.back().id;
  std::array<AnalyticFaceRegion, 2> regions;
  for (int side = 0; side < 2; ++side) {
    const Vec3 rise = side == 0 ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
    const Surface plane{source.next_id++, SurfaceKind::Plane, {-1, 0, 0}, {2, 0, 0}, rise};
    source.surfaces.push_back(plane);
    Face face;
    face.id = source.next_id++;
    face.surface = plane.id;
    face.outer.push_back(
        {rim, false, std::make_shared<const Curve>(Curve{0, CurveKind::Line, {}, {1, 0, 0}})});
    require(append_curve(source, *line(end, rise), 0, 1, vertices[1], vertices[2 + side],
                         false, nullptr, &error),
            error);
    face.outer.push_back({source.edges.back().id, false});
    require(append_curve(source, *line(rise, start), 0, 1, vertices[2 + side], vertices[0],
                         false, nullptr, &error),
            error);
    face.outer.push_back({source.edges.back().id, false});
    regions[side].face = face.id;
    source.faces.push_back(std::move(face));
  }
  const std::array operands{std::span<const AnalyticFaceRegion>(&regions[0], 1),
                            std::span<const AnalyticFaceRegion>(&regions[1], 1)};
  const auto before = encode(source, {});
  require(!before.empty(), "Invalid saved rim fixture");
  const auto recovered = detail::recover_affine_source_rims(source, operands, 1e-9, 4096);
  require(bool(recovered), "The two charts failed to prove the original line");
  const Edge &trim = *edge(*recovered, rim);
  const Curve &carrier = *curve(*recovered, trim.curve);
  require(carrier.kind == CurveKind::Line && carrier.origin == Vec3{-1, 0, 0} &&
              carrier.u == Vec3{2, 0, 0} && trim.start == .25 && trim.end == .75 &&
              trim.vertices == std::array{vertices[0], vertices[1]} &&
              encode(source, {}) == before,
          "Rim recovery changed a trim or failed to recover the exact line coefficients");
  Curve displaced_map = *source.faces.back().outer.front().parameter_curve;
  displaced_map.origin.x += 1e-13;
  source.faces.back().outer.front().parameter_curve =
      std::make_shared<const Curve>(displaced_map);
  require(!detail::recover_affine_source_rims(source, operands, 1e-9, 4096),
          "Two distinct face maps were mistaken for one exact affine line");
}

static void check_saved_affine_endpoint_contact()
{
  Model source;
  std::string error;
  const Vec3 corner{.5, 0, 0};
  const Vec3 rounded{std::nextafter(.5, 1.), 0, 0};
  const Id a = polygon(source, {{-1, -1, 0}, {.5, -1, 0}, corner, {-1, 0, 0}}, error);
  const Id b = polygon(source, {corner, {1, 0, 0}, {1, 1, 0}, {.5, 1, 0}}, error);
  for (const Edge &trim : source.edges) {
    const Vec3 first = vertex(source, trim.vertices[0])->position;
    const Vec3 last = vertex(source, trim.vertices[1])->position;
    if (first != corner && last != corner) {
      continue;
    }
    auto carrier = bspline_curve({1,
                                  {0, 0, 1, 1},
                                  {first == corner ? rounded : first, last == corner ? rounded : last},
                                  {1, 1}});
    require(bool(carrier), "Cannot create the saved two-pole carrier");
    carrier->id = trim.curve;
    *std::ranges::find(source.curves, trim.curve, &Curve::id) = *carrier;
  }
  const auto before = encode(source, {});
  require(!before.empty(), "Invalid saved affine contact fixture");
  const auto contacts = intersect_coplanar_face_interfaces(source, a, b, {}, &error);
  require(contacts && contacts->cuts.empty() && encode(source, {}) == before,
          "A proved affine endpoint contact changed its saved vertex or required a cut: " + error);
}

void check_saved_spline_trim_contacts()
{
  auto shape = bspline_curve({2, {0, 0, 0, 1, 1, 1},
                             {{-2, -3, 0}, {0, .5, 0}, {2, 1, 0}}, {1, 2, 1}});
  require(bool(shape), "Invalid spline contact fixture");
  Curve copy = *shape;
  copy.spline = std::make_shared<const RationalBSplineCurve>(*shape->spline);
  Model model;
  model.vertices = {{1, {-2, -3, 0}}, {2, {}}, {3, {2, 1, 0}}, {4, {2, 0, 0}}};
  const Edge first{5, 0, {1, 2}, 0, .5};
  const Edge continuation{6, 0, {3, 2}, 1, .5};
  const Edge straight{7, 0, {2, 4}};
  const Curve joining = *line({}, {2, 0, 0});
  const Curve clear = *line({-.5, 0, 0}, {-.5, 1, 0});
  const Curve crossing = *line({-.5, -3, 0}, {-.5, 1, 0});
  const Edge independent{8};
  const Surface plane{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
  std::optional<IntersectionEvent> point;
  const auto check = [&](const Edge &other, const Curve &carrier) {
    size_t work = 10000;
    point.reset();
    return detail::prove_planar_spline_trim_contact(
        model, plane, {&first, &other}, {&*shape, &carrier}, {&*shape, &carrier}, 1e-9, 1e-9,
        work, point);
  };
  require(check(continuation, copy) && point && point->position == Vec3{} &&
              point->attachments[0].parameter == .5 && point->attachments[1].parameter == .5,
          "Adjacent ranges on a saved spline did not recover their common trim endpoint");
  require(check(straight, joining) && point && point->position == Vec3{},
          "A saved spline/line contact did not preserve the shared endpoint");
  require(check(independent, clear) && !point,
          "Overlapping spline/line bounds prevented proof of finite trim separation");
  require(!check(independent, crossing) && !point,
          "A real interior spline/line crossing was treated as separation");
}

int main()
{
  check_recover_affine_rim_from_both_faces();
  check_saved_affine_endpoint_contact();
  check_saved_spline_trim_contacts();
  std::string error;
  check_spline_conic_crossing(error, false);
  check_spline_conic_crossing(error, true);
  const double pi = std::numbers::pi;
  check_shared_planar_matching(error);
  check_external_endpoint_contact(error);
  check_shared_endpoint_search(false,error);
  check_shared_endpoint_search(true,error);
  Model source; const Id a = disk(source,{},1,error),b = disk(source,{1,0,0},1,error);
  // A different origin, rotation and scale describe exactly the same Plane.
  for (auto &s : source.surfaces) if (s.id == face(source,b)->surface) {
    s.origin = {5,-3,0}; s.u = {0,2,0}; s.v = {-.5,0,0};
  }
  const auto input = encode(source,{});
  const auto overlay = overlay_coplanar_faces(source,a,b,{},&error);
  require(overlay && overlay->cells.size() == 3 && overlay->vertices.size() == 2 && overlay->partitions.size() == 4,
          "Offset circular faces did not produce a complete native coplanar overlay: "+error);
  std::map<unsigned,size_t> masks;
  for (const auto &cell : overlay->cells) ++masks[cell.membership];
  require(masks[1] == 1 && masks[2] == 1 && masks[3] == 1 && overlay->normal_sense == std::array{1,1},
          "Coplanar cells lost source membership or source normal senses");
  require(overlay->model.curves.size() == source.curves.size(),"Coplanar overlay duplicated native supporting curves");
  {
    auto grouped = overlay->model;
    Id ordinary = 0,shared = 0;
    for (const auto &cell : overlay->cells) {
      if (cell.membership == 1) ordinary = cell.face;
      if (cell.membership == 3) shared = cell.face;
    }
    for (auto &f : grouped.faces) if (f.id == a || f.id == ordinary || f.id == shared) f.group = a;
    require(validate_source(grouped,&error),"Shared selection logical-group fixture is invalid: "+error);
    const auto before = encode(grouped,{});
    const auto selection = blender::solid::detail::select_resolved_boolean_faces(grouped,
        std::vector<ClassifiedFaceRegion>{{ordinary,BooleanOperand::First,FaceRegionMembership::Outside}},
        BooleanOperation::Union,std::vector<blender::solid::detail::SharedFaceDecision>{{shared,true}},&error);
    require(selection && selection->model.faces.size() == 2,
            "Combined ordinary/shared face selection failed: "+error);
    for (const auto &f : selection->model.faces)
      require(f.group == std::min(ordinary,shared),"Shared ownership split the original logical face group");
    require(!select_boolean_face_regions(grouped,
        std::vector<ClassifiedFaceRegion>{{ordinary,BooleanOperand::First,FaceRegionMembership::Boundary}},
        BooleanOperation::Union,&error),"Public ordinary selection accepted unresolved coincidence");
    require(encode(grouped,{}) == before,"Combined shared face selection changed its immutable source");
  }
  check_interfaces(source,a,b,4,error);
  const auto raw = intersect_coplanar_face_interfaces(source,a,b,{},&error);
  require(raw && raw->cuts.size() == 4,"Native disk lens did not discover four reused cap arcs");
  for (const auto &cut : raw->cuts) {
    const auto p = evaluate(cut.curve,(cut.start+cut.end)/2);
    const bool on_a = std::abs(p.x*p.x+p.y*p.y-1) < 1e-12;
    const bool on_b = std::abs((p.x-1)*(p.x-1)+p.y*p.y-1) < 1e-12;
    require(on_a != on_b && (on_a ? (p.x-1)*(p.x-1)+p.y*p.y : p.x*p.x+p.y*p.y) < 1,
            "A reused native arc disagreed with independent circular overlap membership");
  }
  const auto backwards = overlay_coplanar_faces(source,b,a,{},&error);
  require(backwards && encode(backwards->model,{}) == encode(overlay->model,{}),
          "Coplanar overlay allocation depended on operand order: "+error);
  for (size_t i = 0; i < overlay->cells.size(); ++i) {
    const unsigned mask = overlay->cells[i].membership;
    require(backwards->cells[i].membership == ((mask & 1) << 1 | (mask & 2) >> 1),
            "Reversed coplanar operands did not reverse cell ownership");
  }
  std::vector<Vec3> points;
  for (double x : {-1.4,-.6,.2,.7,1.3,1.7,2.4}) for (double y : {-.75,-.2,.35,.82}) points.push_back({x,y,0});
  const double lens = 2*pi/3-std::sqrt(3.)/2;
  for (bool swap : {false,true}) for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
    const auto result = boolean_coplanar_faces(source,swap ? b : a,swap ? a : b,operation,{},&error);
    const double expected = operation == BooleanOperation::Union ? 2*pi-lens : operation == BooleanOperation::Intersect ? lens : pi-lens;
    require(result && result->shells.size() == 1 && std::abs(area(result->model)-expected) < 1e-10,
            "Native coplanar face Boolean disagreed with the independent lens area: "+error);
    std::vector<bool> inside(points.size());
    for (const Face &f : result->model.faces) {
      const auto states = classify_face_trim_points(result->model,f.id,points,{},&error);
      require(states && states->size() == points.size(),"Coplanar result trim queries failed: "+error);
      for (size_t i = 0; i < points.size(); ++i) {
        require((*states)[i] != PointClassification::Uncertain,"Coplanar result had uncertain test-point membership");
        inside[i] = inside[i] || (*states)[i] == PointClassification::Inside || (*states)[i] == PointClassification::Boundary;
      }
    }
    for (size_t i = 0; i < points.size(); ++i) {
      const auto p = points[i]; const bool aa = p.x*p.x+p.y*p.y < 1,bb = (p.x-1)*(p.x-1)+p.y*p.y < 1;
      const bool expected_inside = operation == BooleanOperation::Union ? aa || bb :
          operation == BooleanOperation::Intersect ? aa && bb : swap ? bb && !aa : aa && !bb;
      require(inside[i] == expected_inside,"Coplanar Boolean disagreed with independent planar set membership");
    }
    const auto bytes = encode(result->model,{}); const auto loaded = decode(bytes.data(),bytes.size(),&error);
    require(loaded && encode(loaded->model,{}) == bytes,"Native coplanar result failed persistence");
  }
  for (bool clockwise : {false,true}) for (int orientation : {-1,1}) {
    auto directed = source;
    for (auto &f : directed.faces) if (f.id == a) {
      f.orientation = orientation;
      if (clockwise) { std::reverse(f.outer.begin(),f.outer.end()); for (auto &use : f.outer) use.reversed = !use.reversed; }
    }
    check_interfaces(directed,a,b,4,error);
    const auto directed_overlay = overlay_coplanar_faces(directed,a,b,{},&error);
    require(directed_overlay && directed_overlay->normal_sense[0] == orientation*(clockwise ? -1 : 1),
            "Coplanar overlay lost source traversal/face orientation: "+error);
    const auto result = boolean_coplanar_faces(directed,a,b,BooleanOperation::Union,{},&error);
    require(result && std::abs(area(result->model)-(2*pi-lens)) < 1e-10,
            "Coplanar patch assembly lost inherited source direction: "+error);
    for (const auto &f : result->model.faces) require(f.orientation == orientation,"Coplanar patch changed the first source orientation flag");
  }
  for (int sa : {-1,1}) for (int sb : {-1,1}) {
    auto directed = source;
    for (auto &f : directed.faces) f.orientation = f.id == a ? sa : sb;
    for (bool swap : {false,true}) {
      const auto cells = overlay_coplanar_faces(directed,swap ? b : a,swap ? a : b,{},&error);
      require(bool(cells),"Shared ownership overlay fixture failed: "+error);
      const auto bytes = encode(cells->model,{});
      for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
        const auto decisions = resolve_coplanar_shared_ownership(*cells,operation,&error);
        const Id expected = operation == BooleanOperation::Subtract ? (sa != sb ? (swap ? b : a) : 0) :
                            sa == sb ? std::min(a,b) : 0;
        require(decisions && decisions->size() == 1 && decisions->front().owner == expected,
                "Shared region ownership changed with operand order or source-facing direction: "+error);
        for (const auto &cell : cells->cells) if (cell.face == decisions->front().face)
          require(cell.membership == 3,"Local shared-face ownership classified an exclusive region");
      }
      require(encode(cells->model,{}) == bytes,"Shared-face ownership mutated native overlay geometry");
    }
  }
  auto invalid_sense = *overlay; invalid_sense.normal_sense[0] = 0;
  require(!resolve_coplanar_shared_ownership(invalid_sense,BooleanOperation::Union,&error),
          "Unknown source orientation acquired shared-face ownership");
  auto affine = source;
  auto map = [](Vec3 p) { return Vec3{2*p.x+.5*p.y,p.y,p.z+.25*p.x}; };
  for (auto &v : affine.vertices) v.position = map(v.position);
  for (auto &c : affine.curves) { c.origin = map(c.origin); c.u = map(c.u); c.v = map(c.v); }
  for (auto &s : affine.surfaces) { s.origin = map(s.origin); s.u = map(s.u); s.v = map(s.v); }
  check_interfaces(affine,a,b,4,error);
  const auto transformed = boolean_coplanar_faces(affine,a,b,BooleanOperation::Intersect,{},&error);
  require(transformed && std::abs(area(transformed->model)-lens*length(cross(map({1,0,0}),map({0,1,0})))) < 1e-9,
          "Affine tilted/skewed coplanar overlay changed the analytic lens: "+error);
  {
    Model holes; const Id annulus = disk(holes,{},2,error,.5),inner = disk(holes,{},.25,error);
    check_interfaces(holes,annulus,inner,0,error);
    const auto result = overlay_coplanar_faces(holes,annulus,inner,{},&error);
    require(result && result->cells.size() == 2 && std::none_of(result->cells.begin(),result->cells.end(),
            [](const auto &cell) { return cell.membership == 3; }),"A source hole acquired false coplanar overlap: "+error);
    const auto united = boolean_coplanar_faces(holes,annulus,inner,BooleanOperation::Union,{},&error);
    const auto common = boolean_coplanar_faces(holes,annulus,inner,BooleanOperation::Intersect,{},&error);
    require(united && united->shells.size() == 2 && std::abs(area(united->model)-3.8125*pi) < 1e-10 &&
            common && common->model.faces.empty() && common->shells.empty(),"Coplanar holes lost disconnected/empty set semantics: "+error);
  }
  {
    auto shared = source; Face copy = *face(shared,a); copy.id = shared.next_id++; copy.orientation = -1; shared.faces.push_back(copy);
    check_interfaces(shared,a,copy.id,2,error);
    const auto result = overlay_coplanar_faces(shared,a,copy.id,{},&error);
    require(result && result->cells.size() == 1 && result->cells[0].membership == 3 &&
            result->normal_sense == std::array{1,-1},"Already shared native edges lost coincident-region orientation: "+error);
  }
  {
    Model straight;
    const std::vector<Vec3> square{{-1,-1,0},{1,-1,0},{1,1,0},{-1,1,0}};
    const std::vector<Vec3> skew{{.25,-1.5,0},{1.75,-.5,0},{.75,1.25,0},{-.75,.25,0}};
    const Id aa = polygon(straight,square,error),bb = polygon(straight,skew,error);
    const auto result = overlay_coplanar_faces(straight,aa,bb,{},&error);
    require(bool(result),"Straight native borders failed coplanar overlay: "+error);
    size_t count = 0; for (const auto &cell : result->cells) count += (cell.membership & 1 ? 1 : 0)+(cell.membership & 2 ? 1 : 0);
    check_interfaces(straight,aa,bb,count,error);
    std::array<double,4> areas{};
    auto inside = [](Vec3 p,const auto &polygon) {
      for (size_t i = 0; i < polygon.size(); ++i)
        if (cross(polygon[(i+1)%polygon.size()]-polygon[i],p-polygon[i]).z <= 0) return false;
      return true;
    };
    for (const auto &cell : result->cells) {
      const unsigned expected = unsigned(inside(cell.witness,square)) | (unsigned(inside(cell.witness,skew)) << 1);
      require(cell.membership == expected,"Polygon overlay ownership disagreed with independent convex halfspaces");
      Model patch = result->model; std::erase_if(patch.faces,[&](const Face &f) { return f.id != cell.face; });
      areas[cell.membership] += area(patch);
    }
    require(areas[3] > 0 && std::abs(areas[1]+areas[3]-4) < 1e-10 &&
            std::abs(areas[2]+areas[3]-3.625) < 1e-10,
            "Polygon overlay lost material from either original planar face");
  }
  {
    Model mixed;
    const Id rectangle = polygon(mixed,{{-.4,-1.4,0},{1.3,-1.4,0},{1.3,1.2,0},{-.4,1.2,0}},error);
    const Id round = disk(mixed,{},1,error);
    const auto cells = overlay_coplanar_faces(mixed,rectangle,round,{},&error);
    require(bool(cells),"Mixed discovery overlay fixture failed: "+error);
    size_t count = 0; for (const auto &cell : cells->cells) count += (cell.membership & 1 ? 1 : 0)+(cell.membership & 2 ? 1 : 0);
    check_interfaces(mixed,rectangle,round,count,error);
    const auto result = boolean_coplanar_faces(mixed,rectangle,round,BooleanOperation::Intersect,{},&error);
    const double expected = pi-std::acos(.4)+.4*std::sqrt(.84);
    require(result && result->shells.size() == 1 && std::abs(area(result->model)-expected) < 1e-10,
            "Mixed Line/Conic overlay changed the independent circular-segment area: "+error);
  }
  for (int limit = 0; limit < 6; ++limit) {
    CoplanarOverlayOptions options;
    if (limit == 0) options.crossings.max_pairs = 1;
    if (limit == 1) options.crossings.max_events = 1;
    if (limit == 2) options.crossings.max_junction_visits = overlay->junction_visits-1;
    if (limit == 3) options.max_cells = 2;
    if (limit == 4) options.max_region_visits = 1;
    if (limit == 5) options.max_trim_visits = 1;
    require(!overlay_coplanar_faces(source,a,b,options,&error),"Coplanar overlay ignored a resource limit");
  }
  for (int limit = 0; limit < 6; ++limit) {
    CoplanarInterfaceOptions options;
    if (limit == 0) options.crossings.max_pairs = 1;
    if (limit == 1) options.crossings.max_events = 1;
    if (limit == 2) options.crossings.max_junction_visits = raw->junction_visits-1;
    if (limit == 3) options.max_cuts = 3;
    if (limit == 4) options.max_edges = 1;
    if (limit == 5) options.max_trim_visits = 1;
    require(!intersect_coplanar_face_interfaces(source,a,b,options,&error),
            "Raw coplanar interface discovery ignored a resource limit");
  }
  {
    Model batch;
    const Id a0 = disk(batch,{},1,error),b0 = disk(batch,{1,0,0},1,error);
    const Id a1 = disk(batch,{10,0,0},1,error),b1 = disk(batch,{11,0,0},1,error);
    const auto before = encode(batch,{});
    std::vector<AnalyticFacePair> pairs{{{a0,b0},{}},{{a1,b1},{}}};
    const auto graph = build_analytic_graph_batch(batch,pairs,{},&error);
    require(graph && graph->cuts.size() == 8 && graph->partitions.size() == 8 &&
            graph->model.curves.size() == batch.curves.size() && graph->model.vertices.size() == batch.vertices.size()+4,
            "Coplanar face pairs did not share one original-ID graph transaction: "+error);
    for (auto &pair : pairs) std::swap(pair.faces[0],pair.faces[1]);
    std::reverse(pairs.begin(),pairs.end());
    const auto reordered = build_analytic_graph_batch(batch,pairs,{},&error);
    require(reordered && encode(reordered->model,{}) == encode(graph->model,{}),
            "Coplanar batch allocation depends on pair or operand order: "+error);
    const auto first = intersect_coplanar_face_interfaces(batch,a0,b0,{},&error);
    const auto second = intersect_coplanar_face_interfaces(batch,a1,b1,{},&error);
    require(first && second,"Coplanar aggregate-limit fixtures failed: "+error);
    for (int limit = 0; limit < 4; ++limit) {
      PlanarQuadricBatchOptions options;
      if (limit == 0) options.max_cuts = 7;
      if (limit == 1) options.discovery.max_events = first->events.size()+second->events.size()-1;
      if (limit == 2) options.max_map_visits = first->trim_visits+second->trim_visits-1;
      if (limit == 3) options.discovery.max_junction_visits = first->junction_visits+second->junction_visits+7;
      require(!build_analytic_graph_batch(batch,pairs,options,&error),
              "Coplanar batch did not enforce aggregate raw event/cut/trim/junction work");
    }
    pairs.push_back(pairs.front());
    require(!build_analytic_graph_batch(batch,pairs,{},&error),"Coplanar batch accepted a reversed duplicate pair");
    require(encode(batch,{}) == before,"Late coplanar batch failure changed source topology");
  }
  auto near = source;
  for (auto &s : near.surfaces) if (s.id == face(near,b)->surface) s.origin.z = 1e-12;
  require(!overlay_coplanar_faces(near,a,b,{},&error),"Nearby parallel faces were snapped into exact coplanarity");
  require(!intersect_coplanar_face_interfaces(near,a,b,{},&error),"Nearby faces acquired raw coplanar interfaces");
  for (double shift : {0.,2.}) {
    Model contact; const Id aa = disk(contact,{},1,error),bb = disk(contact,{shift,0,0},1,error);
    require(!overlay_coplanar_faces(contact,aa,bb,{},&error),"Unresolved coincident/tangent independent borders acquired overlay ownership");
    const auto raw = intersect_coplanar_face_interfaces(contact,aa,bb,{},&error);
    require(shift == 2 ? raw && raw->cuts.empty() && raw->events.size() == 4 : !raw,
            "Coincidence/contact discovery violated its exact endpoint certificate contract");
  }
  require(encode(source,{}) == input,"Coplanar overlay or failure paths mutated source geometry");
  std::cout << "Native coplanar face overlay tests passed\n";
}
