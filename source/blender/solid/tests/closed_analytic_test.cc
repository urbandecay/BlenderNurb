/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_face_regions.hh"
#include "boundary_root_identity.hh"
#include "reused_boundary_roots.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_coplanar.hh"
#include "SOL_edge_partition.hh"
#include "shared_curve_trims.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>
#include <numeric>
#include <map>
#include <set>

using namespace blender::solid;
namespace {
void require(bool ok,const std::string &message)
{
  if (!ok) { std::cerr << message << '\n'; std::exit(1); }
}
std::vector<AnalyticFaceRegion> append_box(Model &m,std::string &error,double top = .5)
{
  require(m.faces.empty() && m.edges.empty(),"Box fixture must start with an empty native model");
  const std::array<Vec3,4> points{{{-3,-3,top-1},{3,-3,top-1},{3,3,top-1},{-3,3,top-1}}};
  Selection added; Id first = 0,previous = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    require(append_curve(m,*line(points[i],points[(i+1)%4]),0,1,previous,i == 3 ? first : 0,false,&added,&error),error);
    const Edge &e = m.edges.back(); if (!first) first = e.vertices[0]; previous = e.vertices[1];
  }
  const auto profile = prepare_profile(m,added,&error); require(bool(profile),"Box profile failed: "+error);
  const auto body = extrude(*profile,1,&error); require(bool(body),"Box extrusion failed: "+error);
  m = body->model;
  std::vector<AnalyticFaceRegion> result;
  for (const auto &f : m.faces) result.push_back({f.id,std::nullopt});
  return result;
}
std::vector<AnalyticFaceRegion> append_cylinder(Model &m,Vec3 center,std::string &error,
    double radius = 1,double low = -.4,double high = .5)
{
  const double pi = std::numbers::pi;
  Surface s; s.id = m.next_id++; s.kind = SurfaceKind::Cylinder;
  s.origin = center; s.u = {radius,0,0}; s.v = {0,radius,0}; s.w = {0,0,1}; m.surfaces.push_back(s);
  auto add = [&](Curve c,double a,double b,Id first = 0,Id last = 0) {
    Selection added;
    require(append_curve(m,c,a,b,first,last,false,&added,&error),error); return added.edges.front();
  };
  auto circle = [&](double height) { return Curve{0,CurveKind::Conic,center+s.w*height,s.u,s.v}; };
  const Id b0 = add(circle(low),0,pi); const auto bottom = edge(m,b0)->vertices;
  const Id b1 = add(circle(low),pi,2*pi,bottom[1],bottom[0]);
  const Id t0 = add(circle(high),0,pi); const auto top = edge(m,t0)->vertices;
  const Id t1 = add(circle(high),pi,2*pi,top[1],top[0]);
  const Id mer0 = add({0,CurveKind::Line,center+s.u,s.w},low,high,bottom[0],top[0]);
  const Id merpi = add({0,CurveKind::Line,center-s.u,s.w},low,high,bottom[1],top[1]);
  auto use = [](Id id,bool reversed,Curve uv) {
    return Coedge{id,reversed,std::make_shared<const Curve>(uv)};
  };
  auto horizontal = [](double v) { return Curve{0,CurveKind::Line,{0,v,0},{1,0,0}}; };
  auto vertical = [](double u) { return Curve{0,CurveKind::Line,{u,0,0},{0,1,0}}; };
  std::vector<AnalyticFaceRegion> regions;
  for (int half = 0; half < 2; ++half) {
    Face f; f.id = m.next_id++; f.surface = s.id;
    f.outer = half == 0 ? std::vector<Coedge>{use(b0,false,horizontal(low)),use(merpi,false,vertical(pi)),
        use(t0,true,horizontal(high)),use(mer0,true,vertical(0))} :
        std::vector<Coedge>{use(b1,false,horizontal(low)),use(mer0,false,vertical(2*pi)),
        use(t1,true,horizontal(high)),use(merpi,true,vertical(pi))};
    m.faces.push_back(f);
    regions.push_back({f.id,SurfaceDomain{{half*pi-.1,low-.1},{(half+1)*pi+.1,high+.1}}});
  }
  for (bool upper : {false,true}) {
    Surface plane; plane.id = m.next_id++; plane.origin = center+s.w*(upper ? high : low);
    plane.u = s.u; plane.v = s.v; m.surfaces.push_back(plane);
    Face f; f.id = m.next_id++; f.surface = plane.id;
    f.outer = upper ? std::vector<Coedge>{{t0,false},{t1,false}} : std::vector<Coedge>{{b1,true},{b0,true}};
    m.faces.push_back(f); regions.push_back({f.id,std::nullopt});
  }
  return regions;
}
std::vector<AnalyticFaceRegion> retained_regions(const Model &m)
{
  std::vector<AnalyticFaceRegion> result;
  for (const Face &f : m.faces) {
    if (surface(m,f.surface)->kind == SurfaceKind::Plane) { result.push_back({f.id,std::nullopt}); continue; }
    SurfaceDomain chart{{INFINITY,INFINITY},{-INFINITY,-INFINITY}};
    auto include = [&](const auto &loop) {
      for (const auto &use : loop) {
        require(bool(use.parameter_curve),"Repeated Boolean lost its native curved parameter map");
        const Edge &e = *edge(m,use.edge); const auto b = bound_curve(*use.parameter_curve,e.start,e.end);
        require(bool(b),"Repeated Boolean has an unbounded native map");
        for (int i = 0; i < 2; ++i) { chart.min[i] = std::min(chart.min[i],b->min[i]-.01); chart.max[i] = std::max(chart.max[i],b->max[i]+.01); }
      }
    };
    include(f.outer); for (const auto &hole : f.holes) include(hole);
    result.push_back({f.id,chart});
  }
  return result;
}
void check_reused_root_identity()
{
  Model source; std::string error;
  const auto a = append_cylinder(source,{},error),b = append_cylinder(source,{1,0,0},error);
  const auto input = encode(source,{});
  const auto raw = intersect_coplanar_face_interfaces(source,a[2].face,b[2].face,{},&error);
  const auto section = section_parallel_cylinder_faces(source,a[0].face,b[0].face,
      {*a[0].domain,*b[0].domain});
  require(raw && section.status == BoundaryPlaneStatus::Resolved,"Reused root fixture discovery failed: "+error+section.message);
  const CylinderGeneratorSection *upper = nullptr;
  for (const auto &branch : section.sections) if (branch.curve.origin.y > 0 && !branch.segments.empty()) upper = &branch;
  require(upper,"Reused root fixture lost its original transverse generator");
  auto events = raw->events; auto cuts = raw->cuts;
  const auto span = upper->segments.front();
  const Surface &sa = *surface(source,face(source,a[0].face)->surface),&sb = *surface(source,face(source,b[0].face)->surface);
  const Id pa = face(source,a[2].face)->surface,pb = face(source,b[2].face)->surface;
  std::vector<std::array<Id,2>> contexts(events.size(),{pa,pb});
  auto append_event = [&](Id id) {
    for (const auto &event : section.events) if (event.id == id) {
      auto copy = event; copy.id = Id(events.size()+1); events.push_back(copy); contexts.push_back({sa.id,sb.id}); return copy.id;
    }
    require(false,"Reused root generator endpoint event is missing"); return Id(0);
  };
  const Id first = append_event(span.first_event),last = append_event(span.last_event);
  const auto maps = map_intersection_curve(upper->curve,{0,0,{},span.start,span.end},{sa,sb},{*a[0].domain,*b[0].domain},{});
  require(maps.status == ParameterCurveStatus::Verified,"Reused root generator maps failed: "+maps.message);
  cuts.push_back({99,upper->curve,span.start,span.end,first,last,
      {{a[0].face,false,std::make_shared<const Curve>(*maps.curves[0])},
       {b[0].face,false,std::make_shared<const Curve>(*maps.curves[1])}}});
  Id root = 0;
  for (const auto &event : raw->events) if (!event.vertex && event.position.y > .5) root = event.id;
  require(root && events[first-1].attachments.size() == 2,"Reused root fixture lacks multi-attachment identities");
  auto same = [&](const auto &e,const auto &c) {
    if (e.size() != events.size() || c.size() != cuts.size()) return false;
    for (size_t i = 0; i < e.size(); ++i) {
      if (e[i].id != events[i].id || e[i].position != events[i].position || e[i].vertex != events[i].vertex ||
          e[i].attachments.size() != events[i].attachments.size()) return false;
      for (size_t j = 0; j < e[i].attachments.size(); ++j)
        if (e[i].attachments[j].edge != events[i].attachments[j].edge ||
            e[i].attachments[j].parameter != events[i].attachments[j].parameter) return false;
    }
    for (size_t i = 0; i < c.size(); ++i) if (c[i].id != cuts[i].id || c[i].start != cuts[i].start || c[i].end != cuts[i].end ||
        c[i].first_event != cuts[i].first_event || c[i].last_event != cuts[i].last_event) return false;
    return true;
  };
  auto reconciled = events; auto instructions = cuts;
  const size_t work = detail::reconcile_reused_boundary_roots(source,reconciled,instructions,contexts,{});
  const auto &anchor = events[first-1];
  require(work && reconciled[root-1].id == root && reconciled[root-1].position == anchor.position,
          "Reused border roots did not retain the original generator point and raw event identity");
  bool changed = false;
  for (const auto &a : anchor.attachments) {
    for (const auto &v : reconciled[root-1].attachments) if (v.edge == a.edge) {
      require(v.parameter == a.parameter,"Reused border kept two estimates for one proved native root");
      for (const auto &original : events[root-1].attachments) if (original.edge == a.edge) changed |= original.parameter != a.parameter;
    }
    for (size_t i = 0; i < instructions.size(); ++i) if (instructions[i].source_edge == a.edge) {
      if (instructions[i].first_event == root) require(instructions[i].start == a.parameter,"Reused cut start did not follow its reconciled event");
      if (instructions[i].last_event == root) require(instructions[i].end == a.parameter,"Reused cut end did not follow its reconciled event");
    }
  }
  require(changed,"Reused root fixture no longer exercises distinct floating estimates");
  const auto graph = build_intersection_graph(source,reconciled,instructions,1e-9,&error);
  require(graph && graph->cuts.size() == 5 && graph->model.curves.size() == source.curves.size()+1,
          "Reconciled reused endpoints created extra cut fragments or supporting curves: "+error);
  auto reordered = cuts; std::reverse(reordered.begin(),reordered.end()); auto reordered_events = events;
  (void)detail::reconcile_reused_boundary_roots(source,reordered_events,reordered,contexts,{});
  const auto repeated = build_intersection_graph(source,reordered_events,reordered,1e-9,&error);
  require(repeated && encode(repeated->model,{}) == encode(graph->model,{}),"Reused root reconciliation depends on raw cut order");
  auto unchanged = [&](const Model &model,const auto &ctx,const auto &input_cuts) {
    auto e = events; auto c = input_cuts;
    (void)detail::reconcile_reused_boundary_roots(model,e,c,ctx,{});
    require(same(e,c),"Unsupported reused-root constraints changed transient estimates");
  };
  auto changed_source = source;
  const Id edge_id = anchor.attachments.front().edge,curve_id = edge(source,edge_id)->curve;
  for (auto &c : changed_source.curves) if (c.id == curve_id) c.u.x = std::nextafter(c.u.x,INFINITY);
  unchanged(changed_source,contexts,cuts);
  auto bad_context = contexts; bad_context[root-1] = {pa,face(source,a.back().face)->surface};
  unchanged(source,bad_context,cuts);
  auto bad_branch = cuts; bad_branch.back().curve.origin.x = std::nextafter(bad_branch.back().curve.origin.x,INFINITY);
  auto e = events; auto c = bad_branch;
  (void)detail::reconcile_reused_boundary_roots(source,e,c,contexts,{});
  require(same(e,c),"Nearby different generator coefficients were accepted as branch identity");
  BoundaryPlaneOptions disabled; disabled.max_junction_visits = 0;
  e = events; c = cuts; require(!detail::reconcile_reused_boundary_roots(source,e,c,contexts,disabled) && same(e,c),
                              "Disabled reused-root proof changed estimates");
  BoundaryPlaneOptions limited; limited.max_junction_visits = work-1;
  bool exhausted = false; e = events; c = cuts;
  try { (void)detail::reconcile_reused_boundary_roots(source,e,c,contexts,limited); }
  catch (const std::runtime_error &) { exhausted = true; }
  require(exhausted && same(e,c) && encode(source,{}) == input,"Reused root work exhaustion leaked partial changes");
}


void check_shared_carrier_scopes()
{
  Model source; std::string error;
  const auto regions = append_cylinder(source,{},error);
  const Id rim = face(source,regions[0].face)->outer.front().edge;
  const std::array<EdgeSplitPoint,1> split{{{rim,1}}};
  const auto partition = partition_edges(source,split,&error);
  require(partition && partition->partitions.size() == 1,"Shared carrier fixture: "+error);
  IntersectionGraphResult graph; graph.model = partition->model;
  const Face &cap = *face(graph.model,regions[2].face),&wall = *face(graph.model,regions[0].face);
  for (Id id : partition->partitions.front().edges) {
    const auto map = planar_parameter_curve(graph.model,id,cap.surface);
    require(bool(map),"Shared carrier cap map is missing");
    const Coedge *wall_use = nullptr;
    for (const auto &use : wall.outer) if (use.edge == id) wall_use = &use;
    require(wall_use,"Shared carrier wall occurrence is missing");
    graph.cuts.push_back({Id(graph.cuts.size()+1),id,
        {{cap.id,{id,true,std::make_shared<const Curve>(*map)},true},
         {wall.id,*wall_use,true}}});
  }
  const std::array<IntersectionFaceRegionRequest,2> requests{{
      {cap.id,std::nullopt},{wall.id,regions[0].domain}}};
  const auto before = encode(graph.model,{});
  AnalyticCutFaceOptions options; options.crossings.max_pairs = 1;
  const auto result = resolve_analytic_cut_faces(graph,requests,options,&error);
  require(result && result->regions.faces.size() == 2 && result->compared_pairs == 1 &&
          result->cuts.size() == 2 && result->junction_changes.aliases.empty() &&
          result->junction_changes.partitions.empty() &&
          result->regions.model.vertices.size() == graph.model.vertices.size() &&
          result->regions.model.edges.size() == graph.model.edges.size() &&
          result->regions.model.curves.size() == graph.model.curves.size(),
          "Shared Plane/Cylinder carrier did not reconstruct without new cuts: "+error);
  auto reversed = graph; std::reverse(reversed.cuts.begin(),reversed.cuts.end());
  const auto reordered = resolve_analytic_cut_faces(reversed,requests,options,&error);
  require(reordered && encode(reordered->regions.model,{}) == encode(result->regions.model,{}),
          "Shared carrier reconstruction depends on cut order: "+error);
  options.crossings.max_junction_visits = result->junction_visits-1;
  require(!resolve_analytic_cut_faces(graph,requests,options,&error) && encode(graph.model,{}) == before,
          "Shared carrier exhausted work changed source or published partial faces");
  // Equal geometry is not provenance: a copied carrier still needs a root proof.
  auto copied = graph;
  Curve duplicate = *curve(copied.model,edge(copied.model,copied.cuts.back().edge)->curve);
  duplicate.id = copied.model.next_id++; copied.model.curves.push_back(duplicate);
  for (auto &e : copied.model.edges) if (e.id == copied.cuts.back().edge) e.curve = duplicate.id;
  require(validate_source(copied.model,&error),"Copied carrier fixture is invalid: "+error);
  options = {}; options.crossings.max_pairs = 1;
  require(!resolve_analytic_cut_faces(copied,requests,options,&error) &&
          error.find("cross-scope") != std::string::npos,
          "Independent equal-looking carriers were treated as a shared native curve");
  // A single identity also cannot certify overlapping or periodic trims.
  const Edge a = *edge(graph.model,graph.cuts.front().edge),b = *edge(graph.model,graph.cuts.back().edge);
  auto visit = []() {};
  const Edge &copied_trim = *edge(copied.model, copied.cuts.back().edge);
  const std::array<EdgeSplitPoint, 1> gap_split{{{copied_trim.id, std::midpoint(copied_trim.start, copied_trim.end)}}};
  auto separated = partition_edges(copied.model, gap_split, &error);
  require(bool(separated), "Strict gap fixture failed: " + error);
  const Edge &separate = *edge(separated->model, separated->partitions.front().edges.back());
  require(detail::shared_curve_trims_separated(separated->model, a, separate, 1e-9, visit),
          "Strictly disjoint, coefficient-identical Conic sections lost their separation proof");
  auto &different = *std::find_if(separated->model.curves.begin(), separated->model.curves.end(),
                                 [&](const Curve &c) { return c.id == separate.curve; });
  different.origin.x = std::nextafter(different.origin.x, INFINITY);
  require(!detail::shared_curve_trims_separated(separated->model, a, separate, 1e-9, visit),
          "Separation accepted a different Conic carrier through parameter order alone");
  Edge overlap = b; overlap.start = .5;
  require(!detail::shared_curve_trims_separated(graph.model,a,overlap,1e-9,visit),
          "Overlapping same-carrier interiors were declared root-free");
  Edge seam = b; seam.end = 2*std::numbers::pi;
  require(!detail::shared_curve_trims_separated(graph.model,a,seam,1e-9,visit),
          "A periodic endpoint was accepted without a seam identity proof");
  Edge gap = b; gap.start = std::nextafter(b.start,INFINITY);
  require(!detail::shared_curve_trims_separated(graph.model,a,gap,1e-9,visit),
          "Nearby unequal parameters were merged into a shared endpoint");
  require(encode(graph.model,{}) == before,"Shared carrier checks changed their original source");
}

}
int main()
{
  check_reused_root_identity();
  check_shared_carrier_scopes();
  {
    Model model;
    std::string error;
    std::array<std::vector<Id>, 2> faces;
    for (const auto &region : append_cylinder(model, {}, error, 1, 0, 2)) {
      faces[0].push_back(region.face);
    }
    for (const auto &region : append_cylinder(model, {1, 0, 0}, error, .5, .25, 1.5)) {
      faces[1].push_back(region.face);
    }
    const std::array samples{Vec3{.875,.125,1}, Vec3{.25,.125,1},
                             Vec3{1.25,.125,1}, Vec3{0,2,1}};
    const auto in = PointClassification::Inside, out = PointClassification::Outside;
    const auto original = encode(model, {});
    for (const auto &[mode, expected] :
         {std::pair{BooleanOperation::Intersect, std::vector{in,out,out,out}},
          std::pair{BooleanOperation::Subtract, std::vector{out,in,out,out}},
          std::pair{BooleanOperation::Union, std::vector{in,in,in,out}}})
    {
      const auto cut = boolean_bodies_result(model, faces[0], faces[1], mode);
      require(cut.succeeded() && cut.diagnostics.path == BooleanPath::AnalyticRegions &&
                  encode(model, {}) == original,
              "Closed parallel cylinders with unequal radii failed: " + cut.message);
      std::vector<Id> result_faces;
      for (const Face &face : cut.model->faces) {
        result_faces.push_back(face.id);
      }
      require(classify_body_points(*cut.model, result_faces, samples, {}, &error) == expected,
              "Unequal cylinder Boolean kept the wrong material: " + error);
    }
  }
  // A smaller closed body shares part of the larger body's top plane.
  // Each inner cap edge already bounds both its cap and cylindrical wall;
  // on the larger cap it is an interior divider (three faces, one native edge).
  {
    Model m; std::string error;
    const auto outer = append_cylinder(m,{},error,3),inner = append_cylinder(m,{},error,1,-.2);
    const auto before = encode(m,{});
    const Face &top = *face(m,inner.back().face);
    std::vector<IntersectionEvent> endpoints;
    std::vector<IntersectionCurve> cuts;
    for (size_t half = 0; half < 2; ++half) {
      const Edge &e = *edge(m,top.outer[half].edge);
      const Curve &c = *curve(m,e.curve);
      const Face &wall = *face(m,inner[half].face);
      const Coedge *wall_use = nullptr;
      for (const auto &use : wall.outer) if (use.edge == e.id) wall_use = &use;
      require(wall_use,"Reused boundary fixture lost its original adjacent wall");
      const auto a_uv = planar_parameter_curve(m,e.id,face(m,outer.back().face)->surface);
      const auto b_uv = planar_parameter_curve(m,e.id,top.surface);
      require(a_uv && b_uv,"Reused cap interface lacks native Plane maps");
      const Id start = Id(endpoints.size()+1),end = start+1;
      endpoints.push_back({start,vertex(m,e.vertices[0])->position,{},e.vertices[0]});
      endpoints.push_back({end,vertex(m,e.vertices[1])->position,{},e.vertices[1]});
      cuts.push_back({Id(half+1),c,e.start,e.end,start,end,
          {{outer.back().face,false,std::make_shared<const Curve>(*a_uv)},
           {top.id,false,std::make_shared<const Curve>(*b_uv),1e-9,true},
           {wall.id,wall_use->reversed,wall_use->parameter_curve,1e-9,true}},e.id});
    }
    const auto graph = build_intersection_graph(m,endpoints,cuts,1e-9,&error);
    require(graph && graph->cuts.size() == 2 && graph->partitions.empty() &&
            graph->model.curves.size() == m.curves.size() && graph->model.edges.size() == m.edges.size() &&
            graph->model.vertices.size() == m.vertices.size(),
            "Shared cap interfaces duplicated original native geometry: "+error);
    const auto rebuilt = prepare_analytic_operand_regions(*graph,outer,inner,{},&error);
    require(rebuilt && rebuilt->operands[0].size() == 5 && rebuilt->operands[1].size() == 4 &&
            rebuilt->operand_shells[0].size() == 1 && rebuilt->operand_shells[1].size() == 1,
            "Reused three-face cap interfaces did not rebuild both complete closed solids: "+error);
    const auto swapped = prepare_analytic_operand_regions(*graph,inner,outer,{},&error);
    require(swapped && swapped->operands[0].size() == 4 && swapped->operands[1].size() == 5,
            "Reused source boundary reconstruction depends on operand order: "+error);
    const auto raw = intersect_coplanar_face_interfaces(m,outer.back().face,inner.back().face,{},&error);
    require(raw && raw->cuts.size() == 2,"Flush-cap pair failed automatic reused-edge discovery: "+error);
    for (const auto &cut : raw->cuts) {
      size_t boundary = 0; for (const auto &use : cut.uses) boundary += use.source_boundary;
      require(cut.source_edge && cut.uses.size() == 3 && boundary == 2,
              "Automatic cap discovery omitted its source wall neighbor");
    }
    const std::vector<AnalyticFacePair> cap_pair{{{outer.back().face,inner.back().face},{}}};
    const auto automatic = build_analytic_graph_batch(m,cap_pair,{},&error);
    require(automatic && encode(automatic->model,{}) == encode(graph->model,{}),
            "Automatic flush-cap pair collection duplicated existing native geometry: "+error);
    const auto complete = prepare_analytic_operand_regions(*automatic,outer,inner,{},&error);
    require(complete && complete->operands[0].size() == 5 && complete->operands[1].size() == 4 &&
            complete->operand_shells[0].size() == 1 && complete->operand_shells[1].size() == 1,
            "Automatically discovered cap interfaces did not preserve both closed solid operands: "+error);
    auto missing_map = m;
    for (auto &f : missing_map.faces) if (f.id == inner[0].face)
      for (auto &use : f.outer) if (use.edge == raw->cuts[0].source_edge) use.parameter_curve.reset();
    require(!intersect_coplanar_face_interfaces(missing_map,outer.back().face,inner.back().face,{},&error),
            "Automatic cap discovery invented a missing original curved boundary chart");
    auto lost = *graph; lost.cuts[0].uses.pop_back();
    require(!prepare_analytic_operand_regions(lost,outer,inner,{},&error),
            "Reused boundary accepted an incomplete adjacent-face interface");
    auto bad_role = *graph; bad_role.cuts[0].uses[0].source_boundary = true;
    require(!prepare_analytic_operand_regions(bad_role,outer,inner,{},&error),
            "Reused boundary accepted an unbalanced operand interface");
    auto wrong_chart = cuts;
    Curve wrapped = *wrong_chart[0].uses.back().parameter_curve;
    wrapped.origin.x += 2*std::numbers::pi;
    wrong_chart[0].uses.back().parameter_curve = std::make_shared<const Curve>(wrapped);
    require(!build_intersection_graph(m,endpoints,wrong_chart,1e-9,&error),
            "Geometrically periodic map replaced the source boundary's original chart");
    const auto bytes = encode(rebuilt->partition.regions.model,{});
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    require(loaded && encode(loaded->model,{}) == bytes && encode(m,{}) == before,
            "Reused closed-solid interfaces lost persistence or mutated their source");
  }
  // Whole-operand discovery sees the same top edge from the cap/cap and
  // cap/wall pairs. It must combine those reports, preserving closed operands.
  {
    Model m; std::string error;
    const auto box = append_box(m,error),round = append_cylinder(m,{},error,1,-.2);
    const auto before = encode(m,{});
    const auto graph = build_analytic_operand_graph(m,box,round,{},&error);
    require(graph && graph->cuts.size() == 2 && graph->cut_sources.size() == 4 &&
            graph->model.curves.size() == m.curves.size() && graph->model.edges.size() == m.edges.size(),
            "Whole-solid flush cap discovery did not reconcile native cap/wall interfaces: "+error);
    const auto rebuilt = prepare_analytic_operand_regions(*graph,box,round,{},&error);
    require(rebuilt && rebuilt->operands[0].size() == 7 && rebuilt->operands[1].size() == 4 &&
            rebuilt->operand_shells[0].size() == 1 && rebuilt->operand_shells[1].size() == 1,
            "Complete flush-top box/round discovery did not preserve both closed operands: "+error);
    const auto backwards = build_analytic_operand_graph(m,round,box,{},&error);
    require(backwards && encode(backwards->model,{}) == encode(graph->model,{}),
            "Whole-solid native level interface discovery depends on operand order: "+error);
    Id top = 0;
    for (const auto &cut : graph->cuts) for (const auto &arc : cut.uses)
      if (!arc.source_boundary) top = arc.face;
    require(top,"Whole-solid level fixture lost its opposing planar cap");
    PlanarQuadricGraphOptions query;
    query.charts = {SurfaceDomain{{-10,-10},{10,10}},*round.front().domain};
    for (int limit = 0; limit < 5; ++limit) {
      auto policy = query;
      if (limit == 0) policy.max_intervals = 1;
      if (limit == 1) policy.max_map_visits = 1;
      if (limit == 2) policy.discovery.max_junction_visits = 1;
      if (limit == 3) policy.discovery.max_events = 1;
      if (limit == 4) policy.discovery.max_edges = 1;
      require(!build_planar_cylinder_graph(m,top,round.front().face,policy,&error),
              "Native coordinate-level border discovery bypassed a resource limit");
    }
    auto shifted = m;
    const Id source_curve = edge(m,graph->cuts.front().edge)->curve;
    for (auto &c : shifted.curves) if (c.id == source_curve) c.origin.z = std::nextafter(c.origin.z,INFINITY);
    require(!build_planar_cylinder_graph(shifted,top,round.front().face,query,&error),
            "Coordinate-level border accepted altered original support coefficients");
    auto missing_neighbor = m;
    std::erase_if(missing_neighbor.faces,[&](const Face &f) { return f.id == round.back().face; });
    require(!build_planar_cylinder_graph(missing_neighbor,top,round.front().face,query,&error),
            "Coordinate-level query invented a missing planar boundary neighbor");
    const auto raw = intersect_coplanar_face_interfaces(m,top,round.back().face,{},&error);
    require(raw && !raw->cuts.empty(),"Merged incidence chart fixture failed: "+error);
    auto reports = raw->cuts; auto conflict = reports.front(); conflict.id = 999;
    for (auto &use : conflict.uses) if (!use.source_boundary) {
      Curve changed = *use.parameter_curve; changed.origin.x += 1e-12;
      use.parameter_curve = std::make_shared<const Curve>(changed);
      const auto &plane = *surface(m,face(m,use.face)->surface);
      require(check_parameter_curve(conflict.curve,changed,plane,*edge(m,conflict.source_edge),1e-9).status ==
              ParameterCurveStatus::Verified,"Conflicting but geometrically close chart fixture exceeded tolerance");
    }
    reports.push_back(std::move(conflict));
    require(!build_intersection_graph(m,raw->events,reports,1e-9,&error) &&
            error.find("conflicting face incidence or chart") != std::string::npos,
            "Merged source-edge reports silently replaced different interior parameter charts");
    std::vector<Vec3> points;
    for (double x : {-3.5,-2.,.25,.8,1.4,2.5,3.5}) for (double y : {-.55,.13,1.7})
      for (double z : {-.8,-.3,0.,.3,.8}) points.push_back({x,y,z});
    std::map<BooleanOperation,decltype(encode(m,{}))> stable;
    for (bool swap : {false,true}) for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
      const auto result = boolean_analytic_face_groups(m,swap ? round : box,swap ? box : round,operation,{},&error);
      const bool empty = swap && operation == BooleanOperation::Subtract;
      const size_t count = empty ? 0 : operation == BooleanOperation::Union ? 7 : operation == BooleanOperation::Intersect ? 4 : 9;
      require(result && result->model.faces.size() == count && result->shells.size() == (empty ? 0 : 1),
              "Shared flush-top ownership did not produce the expected closed Boolean result: "+error);
      if (!empty) {
        std::vector<Id> faces; for (const auto &f : result->model.faces) faces.push_back(f.id);
        const auto states = classify_body_points(result->model,faces,points,{},&error);
        require(states && states->size() == points.size(),"Shared-cap result point queries failed: "+error);
        for (size_t i = 0; i < points.size(); ++i) {
          const auto p = points[i];
          const bool a = std::abs(p.x) < 3 && std::abs(p.y) < 3 && p.z > -.5 && p.z < .5;
          const bool b = p.x*p.x+p.y*p.y < 1 && p.z > -.2 && p.z < .5;
          const bool inside = operation == BooleanOperation::Union ? a || b : operation == BooleanOperation::Intersect ? a && b : a && !b;
          require((*states)[i] == (inside ? PointClassification::Inside : PointClassification::Outside),
                  "Shared-cap Boolean disagreed with independent analytic material membership");
        }
      }
      const auto bytes = encode(result->model,{}); const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(reload && encode(reload->model,{}) == bytes,"Shared-face Boolean failed native persistence");
      if (operation != BooleanOperation::Subtract) {
        if (!swap) stable.emplace(operation,bytes);
        else require(stable.at(operation) == bytes,"Shared-face source ownership depends on operand order");
      }
    }
    auto directed = m;
    for (auto &f : directed.faces) if (f.id == top) {
      f.orientation = -f.orientation;
      std::reverse(f.outer.begin(),f.outer.end()); for (auto &use : f.outer) use.reversed = !use.reversed;
      for (auto &hole : f.holes) { std::reverse(hole.begin(),hole.end()); for (auto &use : hole) use.reversed = !use.reversed; }
    }
    const auto retained = boolean_analytic_face_groups(directed,box,round,BooleanOperation::Intersect,{},&error);
    require(retained && retained->model.faces.size() == 4 && retained->shells.size() == 1,
            "Shared ownership confused an equivalent source loop/flag reversal: "+error);
    AnalyticFaceGroupBooleanOptions limited;
    limited.boolean.max_shared_region_visits = 1;
    require(!boolean_analytic_face_groups(m,box,round,BooleanOperation::Union,limited,&error),
            "Shared-face ownership bypassed its proof work limit");
    require(!boolean_analytic_cut_graph(*graph,box,round,BooleanOperation::Union,{},&error),
            "A supplied graph claimed complete shared-region discovery");
    const auto bytes = encode(rebuilt->partition.regions.model,{});
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    require(loaded && encode(loaded->model,{}) == bytes && encode(m,{}) == before,
            "Whole-solid level interface discovery lost persistence or mutated its source");
  }
  // Two solids touch across oppositely facing planar caps. Regularized
  // intersection is empty; Union removes the internal duplicate interface.
  {
    Model m; std::string error; const auto box = append_box(m,error),round = append_cylinder(m,{},error,1,.5,1.2);
    const auto before = encode(m,{});
    std::vector<Vec3> points;
    for (double x : {-2.,.2,.8,1.4,3.4}) for (double y : {-.55,.13,1.7})
      for (double z : {-.3,.1,.7,1.,1.5}) points.push_back({x,y,z});
    std::set<Id> union_faces;
    for (bool swap : {false,true}) for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
      const auto result = boolean_analytic_face_groups(m,swap ? round : box,swap ? box : round,operation,{},&error);
      const size_t count = operation == BooleanOperation::Union ? 9 : operation == BooleanOperation::Intersect ? 0 : swap ? 4 : 7;
      require(result && result->model.faces.size() == count && result->shells.size() == (count ? 1 : 0),
              "Opposite-facing native shared caps produced an incorrect regularized solid: "+error);
      if (count) {
        std::vector<Id> faces; for (const auto &f : result->model.faces) faces.push_back(f.id);
        if (operation == BooleanOperation::Union) {
          const std::set<Id> ids(faces.begin(),faces.end());
          if (!swap) union_faces = ids;
          else require(ids == union_faces,"Opposite-facing shared cap ownership depends on operand order");
        }
        const auto states = classify_body_points(result->model,faces,points,{},&error);
        require(states && states->size() == points.size(),"Opposite-facing Boolean result point queries failed: "+error);
        for (size_t i = 0; i < points.size(); ++i) {
          const auto p = points[i];
          const bool a = std::abs(p.x) < 3 && std::abs(p.y) < 3 && p.z > -.5 && p.z < .5;
          const bool b = p.x*p.x+p.y*p.y < 1 && p.z > .5 && p.z < 1.2;
          const bool inside = operation == BooleanOperation::Union ? a || b : swap ? b && !a : a && !b;
          require((*states)[i] == (inside ? PointClassification::Inside : PointClassification::Outside),
                  "Opposite-facing Boolean disagreed with independent analytic set membership");
        }
      }
      const auto bytes = encode(result->model,{}); const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(reload && encode(reload->model,{}) == bytes,"Opposite-facing shared Boolean lost native persistence");
    }
    require(encode(m,{}) == before,"Shared-area ownership modified its original closed operands");
  }
  // Failed applicability proofs still consume aggregate work, even when the
  // later regular section is empty. Far bounded planes miss the unit Cylinder.
  {
    Model m; std::string error; const auto round = append_cylinder(m,{},error);
    std::vector<AnalyticFacePair> pairs;
    for (double z : {0.,.1}) {
      const std::array<Vec3,4> points{{{9,-1,z},{11,-1,z},{11,1,z},{9,1,z}}};
      Face f; Id first = 0,previous = 0;
      for (size_t i = 0; i < points.size(); ++i) {
        Selection selection;
        require(append_curve(m,*line(points[i],points[(i+1)%4]),0,1,previous,i == 3 ? first : 0,false,&selection,&error),error);
        const Edge &e = m.edges.back(); if (!first) first = e.vertices[0]; previous = e.vertices[1];
        f.outer.push_back({e.id,false});
      }
      Surface plane; plane.id = m.next_id++; plane.origin = {0,0,z}; plane.u = {1,0,0}; plane.v = {0,1,0};
      m.surfaces.push_back(plane); f.surface = plane.id; f.id = m.next_id++; m.faces.push_back(f);
      pairs.push_back({{f.id,round.front().face},{SurfaceDomain{{-20,-20},{20,20}},*round.front().domain}});
    }
    const auto before = encode(m,{});
    PlanarQuadricBatchOptions exact; exact.max_map_visits = 8;
    const auto empty = build_analytic_graph_batch(m,pairs,exact,&error);
    require(empty && empty->cuts.empty() && encode(empty->model,{}) == before,
            "Empty regular sections failed at the exact aggregate border-proof quota: "+error);
    exact.max_map_visits = 7;
    require(!build_analytic_graph_batch(m,pairs,exact,&error),
            "Unsuccessful optional border proofs bypassed the batch work budget");
    require(encode(m,{}) == before,"Limited optional proof changed native source data");
  }
  // The same coordinate-level proof covers a Sphere's equator with a regular
  // latitude chart. Discovery returns its EXISTING native equatorial half edge.
  {
    Model m; std::string error; const auto box = append_box(m,error,0);
    Id flat = 0;
    for (const auto &r : box) {
      const Face &f = *face(m,r.face); bool upper = true;
      for (const auto &use : f.outer) for (Id v : edge(m,use.edge)->vertices)
        upper &= vertex(m,v)->position.z == 0;
      if (upper) flat = f.id;
    }
    require(flat,"Equator fixture lost its opposing native Plane");
    const double pi = std::numbers::pi,high = .5;
    Surface sphere; sphere.id = m.next_id++; sphere.kind = SurfaceKind::Sphere;
    sphere.u = {1,0,0}; sphere.v = {0,1,0}; sphere.w = {0,0,1}; m.surfaces.push_back(sphere);
    auto add = [&](Curve c,double a,double b,Id first = 0,Id last = 0) {
      Selection selection; require(append_curve(m,c,a,b,first,last,false,&selection,&error),error);
      return selection.edges.front();
    };
    const Curve equator{0,CurveKind::Conic,{},sphere.u,sphere.v};
    const Id bottom = add(equator,0,pi); const auto bv = edge(m,bottom)->vertices;
    const Id back = add(equator,pi,2*pi,bv[1],bv[0]);
    const Id top = add({0,CurveKind::Conic,sphere.w*std::sin(high),sphere.u*std::cos(high),sphere.v*std::cos(high)},0,pi);
    const auto tv = edge(m,top)->vertices;
    const Id left = add({0,CurveKind::Conic,{},sphere.u,sphere.w},0,high,bv[0],tv[0]);
    const Id right = add({0,CurveKind::Conic,{},sphere.u*(-1),sphere.w},0,high,bv[1],tv[1]);
    auto use = [](Id edge,bool reversed,Vec3 origin,Vec3 direction) {
      return Coedge{edge,reversed,std::make_shared<const Curve>(Curve{0,CurveKind::Line,origin,direction})};
    };
    Face curved; curved.id = m.next_id++; curved.surface = sphere.id;
    curved.outer = {use(bottom,false,{0,0,0},{1,0,0}),use(right,false,{pi,0,0},{0,1,0}),
        use(top,true,{0,high,0},{1,0,0}),use(left,true,{0,0,0},{0,1,0})};
    m.faces.push_back(curved);
    Surface plane; plane.id = m.next_id++; plane.u = sphere.u; plane.v = sphere.v; m.surfaces.push_back(plane);
    Face cap; cap.id = m.next_id++; cap.surface = plane.id; cap.outer = {{back,true},{bottom,true}}; m.faces.push_back(cap);
    PlanarSphereGraphOptions options; options.charts = {SurfaceDomain{{-4,-4},{4,4}},SurfaceDomain{{-.1,-.1},{pi+.1,.6}}};
    const auto before = encode(m,{});
    const auto graph = build_planar_sphere_graph(m,flat,curved.id,options,&error);
    require(graph && graph->cuts.size() == 1 && graph->cuts[0].edge == bottom && graph->cuts[0].uses.size() == 3 &&
            encode(graph->model,{}) == before,
            "Sphere equator query did not reuse its original mapped border: "+error);
    auto near = m;
    for (auto &s : near.surfaces) if (s.id == face(m,flat)->surface) s.origin.z += 1e-12;
    require(!build_planar_sphere_graph(near,flat,curved.id,options,&error),
            "Nearby Plane was snapped onto the Sphere equator boundary");
    require(encode(m,{}) == before,"Sphere level-border discovery changed native input");
  }
  Model source; std::string error;
  const auto first = append_cylinder(source,{},error),second = append_cylinder(source,{1,0,.25},error);
  require(validate_source(source,&error),"Closed Cylinder source failed: "+error);
  for (const auto *regions : {&first,&second}) {
    std::vector<Id> ids; for (const auto &region : *regions) ids.push_back(region.face);
    const auto closed = assemble_native_faces(source,ids,true,&error);
    require(closed && closed->shells.size() == 1,"Cylinder discovery fixture is not a closed source solid: "+error);
  }
  const auto input = encode(source,{});
  const auto graph = build_analytic_operand_graph(source,first,second,{},&error);
  require(graph && graph->cuts.size() == 6,"Complete overlapping Cylinder discovery lost cuts: "+error);
  size_t generators = 0,arcs = 0;
  for (const auto &cut : graph->cuts) {
    const Curve &c = *curve(graph->model,edge(graph->model,cut.edge)->curve);
    generators += c.kind == CurveKind::Line; arcs += c.kind == CurveKind::Conic;
    require(cut.uses.size() == 2,"Closed-solid cut lost paired native face incidences");
  }
  require(generators == 2 && arcs == 4,"Closed Cylinder discovery replaced native cut families");
  {
    const Surface &a = *surface(source,face(source,first[0].face)->surface);
    const Surface &b = *surface(source,face(source,second[0].face)->surface);
    const Face &cap = *face(source,first.back().face);
    const Surface &plane = *surface(source,cap.surface);
    const Edge &border_edge = *edge(source,cap.outer.front().edge);
    const Curve &border = *curve(source,border_edge.curve);
    const IntersectionCut *generator = nullptr,*section = nullptr;
    for (const auto &cut : graph->cuts) {
      const Edge &e = *edge(graph->model,cut.edge); const Curve &c = *curve(graph->model,e.curve);
      if (c.kind == CurveKind::Line && c.origin.y > 0) generator = &cut;
      if (c.kind == CurveKind::Conic && evaluate(c,e.start).y > .5 &&
          std::any_of(cut.uses.begin(),cut.uses.end(),[&](const auto &arc) { return arc.face == cap.id; })) section = &cut;
    }
    require(generator && section,"Root identity regression lost original cut witnesses");
    const Edge &line_edge = *edge(graph->model,generator->edge),&arc_edge = *edge(graph->model,section->edge);
    const Curve &line = *curve(graph->model,line_edge.curve),&arc = *curve(graph->model,arc_edge.curve);
    const Vec3 point = evaluate(line,line_edge.end);
    const double angle = std::atan2(point.y,point.x),other_angle = std::nextafter(angle,INFINITY);
    std::vector<IntersectionEvent> events{{1,evaluate(line,line_edge.start),{}},
        {2,evaluate(border,angle),{{border_edge.id,angle}}},
        {3,evaluate(border,other_angle),{{border_edge.id,other_angle}}},{4,evaluate(arc,arc_edge.end),{}}};
    auto uses = [](const IntersectionCut &cut) {
      std::vector<IntersectionCurveUse> result;
      for (const auto &arc : cut.uses)
        result.push_back({arc.face,arc.use.reversed,arc.use.parameter_curve,arc.use.parameter_tolerance});
      return result;
    };
    const std::vector<IntersectionCurve> cuts{{1,line,line_edge.start,line_edge.end,1,2,uses(*generator)},
        {2,arc,arc_edge.start,arc_edge.end,3,4,uses(*section)}};
    const std::vector<std::array<Id,2>> contexts{{a.id,b.id},{a.id,b.id},{plane.id,b.id},{plane.id,b.id}};
    auto reconciled = events;
    detail::reconcile_generator_boundary_roots(source,reconciled,cuts,contexts,{});
    require(reconciled[1].attachments[0].parameter == angle && reconciled[2].attachments[0].parameter == angle &&
            reconciled[1].position == point && reconciled[2].position == point && reconciled[2].id == 3,
            "Proved one-ULP boundary estimates did not retain one original parameter and their event IDs");
    auto unchanged = [&](const auto &candidate) {
      return candidate[1].attachments[0].parameter == angle && candidate[2].attachments[0].parameter == other_angle &&
          candidate[1].position == events[1].position && candidate[2].position == events[2].position;
    };
    auto altered_source = source;
    for (auto &c : altered_source.curves) if (c.id == border.id) c.u.x = std::nextafter(c.u.x,INFINITY);
    auto unproved = events;
    detail::reconcile_generator_boundary_roots(altered_source,unproved,cuts,contexts,{});
    require(unchanged(unproved),"Nearby source ellipse with different original coefficients was merged");
    auto altered_cuts = cuts; altered_cuts[0].curve.origin.x = std::nextafter(line.origin.x,INFINITY);
    unproved = events;
    detail::reconcile_generator_boundary_roots(source,unproved,altered_cuts,contexts,{});
    require(unchanged(unproved),"Nearby generator with different original branch coefficients was merged");
    auto wrong_context = contexts; wrong_context[2] = {plane.id,a.id}; unproved = events;
    detail::reconcile_generator_boundary_roots(source,unproved,cuts,wrong_context,{});
    require(unchanged(unproved),"Boundary parameter identity ignored its original opposing-surface provenance");
    auto third = events; third.push_back({5,events[2].position,events[2].attachments});
    auto third_contexts = contexts;
    third_contexts.push_back({face(source,second.back().face)->surface,a.id});
    detail::reconcile_generator_boundary_roots(source,third,cuts,third_contexts,{});
    require(unchanged(third),"An unrelated nearby support root was included in a shared boundary identity");
    BoundaryPlaneOptions disabled; disabled.max_junction_visits = 0; unproved = events;
    detail::reconcile_generator_boundary_roots(source,unproved,cuts,contexts,disabled);
    require(unchanged(unproved),"Disabled boundary root proof rewrote parameter estimates");
    disabled.max_junction_visits = 1; bool limited = false;
    try { detail::reconcile_generator_boundary_roots(source,unproved,cuts,contexts,disabled); }
    catch (const std::runtime_error &) { limited = true; }
    require(limited,"Boundary root identity proof escaped its aggregate work limit");
  }
  const auto bytes = encode(graph->model,{});
  const auto planar = discover_planar_mixed_cut_crossings(*graph);
  require(planar.status == PlanarCutCrossings::Status::Resolved && planar.events.empty() && planar.compared_pairs == 2,
          "Closed-solid adjacent cap arcs failed complete planar crossing discovery: "+planar.message);
  const auto curved = discover_quadric_cut_crossings(*graph);
  require(curved.status == QuadricCutCrossings::Status::Resolved && curved.events.empty(),
          "Separately discovered native boundary roots did not share their curved cut endpoints: "+curved.message);
  const auto reconstructed = prepare_analytic_operand_regions(*graph,first,second,{},&error);
  require(reconstructed && reconstructed->operands[0].size() == 7 && reconstructed->operands[1].size() == 7 &&
          reconstructed->operand_shells[0].size() == 1 && reconstructed->operand_shells[1].size() == 1,
          "Complete overlapping curved operands did not reconstruct as closed native shells: "+error);
  for (const auto &operand : reconstructed->operands) for (const auto &piece : operand)
    require(face(reconstructed->partition.regions.model,piece.region.face)->orientation == face(source,piece.source)->orientation,
            "Curved reconstruction changed a source face orientation flag");
  const auto reconstructed_bytes = encode(reconstructed->partition.regions.model,{});
  const auto reconstructed_reload = decode(reconstructed_bytes.data(),reconstructed_bytes.size(),&error);
  require(reconstructed_reload && encode(reconstructed_reload->model,{}) == reconstructed_bytes,
          "Complete closed curved operand reconstruction failed native persistence");
  std::vector<Vec3> queries;
  for (double x : {-.6,.2,.7,1.3,1.7,2.3}) for (double y : {-.5,.15,.75})
    for (double z : {-.3,0.,.65,1.1}) queries.push_back({x,y,z});
  for (bool swapped : {false,true})
  for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
    const auto result = boolean_analytic_face_groups(source,swapped ? second : first,swapped ? first : second,operation,{},&error);
    const size_t expected_faces = operation == BooleanOperation::Union ? 8 : operation == BooleanOperation::Intersect ? 6 : 7;
    require(result && result->shells.size() == 1 && result->model.faces.size() == expected_faces,
            "Complete-discovery curved Boolean did not select one closed native result: "+error);
    std::vector<Id> ids; for (const auto &f : result->model.faces) ids.push_back(f.id);
    const auto states = classify_body_points(result->model,ids,queries,{},&error);
    require(states && states->size() == queries.size(),"Curved Boolean result point queries failed: "+error);
    for (size_t i = 0; i < queries.size(); ++i) {
      const auto p = queries[i];
      const bool a = p.x*p.x+p.y*p.y < 1 && p.z > -.4 && p.z < .5;
      const bool b = (p.x-1)*(p.x-1)+p.y*p.y < 1 && p.z > -.15 && p.z < .75;
      const bool inside = operation == BooleanOperation::Union ? a || b :
                          operation == BooleanOperation::Intersect ? a && b : swapped ? b && !a : a && !b;
      require((*states)[i] == (inside ? PointClassification::Inside : PointClassification::Outside),
              "Native curved Boolean disagreed with independent analytic set membership");
    }
    const auto bytes = encode(result->model,{}); const auto reload = decode(bytes.data(),bytes.size(),&error);
    require(reload && encode(reload->model,{}) == bytes,"Closed curved Boolean failed native persistence");
    require(std::all_of(result->model.curves.begin(),result->model.curves.end(),[](const Curve &c) {
      return c.kind == CurveKind::Line || c.kind == CurveKind::Conic;
    }),"Closed curved Boolean replaced native analytic curves");
  }
  AnalyticFaceGroupBooleanOptions policy;
  policy.boolean.classification.max_bound_depth = 0;
  policy.boolean.classification.use_plane_bounds = false; policy.boolean.classification.use_quadric_bounds = false;
  const auto covered = boolean_analytic_face_groups(source,first,second,BooleanOperation::Union,policy,&error);
  require(covered && covered->shells.size() == 1 && covered->model.faces.size() == 8,
          "Complete pair discovery was lost when optional clearance bounds were disabled: "+error);
  policy = {}; policy.collection.max_pairs = 1;
  require(!boolean_analytic_face_groups(source,first,second,BooleanOperation::Union,policy,&error),
          "Automatic Boolean bypassed incomplete pair discovery");
  policy = {}; policy.collection.discovery.max_conic_visits = 0;
  require(!boolean_analytic_face_groups(source,first,second,BooleanOperation::Union,policy,&error),
          "Automatic Boolean skipped unsupported curved border discovery");
  policy = {}; policy.boolean.classification.max_pairs = 1;
  require(!boolean_analytic_face_groups(source,first,second,BooleanOperation::Union,policy,&error),
          "Complete-discovery classification ignored its operand pair quota");
  policy = {}; policy.boolean.classification.max_region_visits = 1;
  require(!boolean_analytic_face_groups(source,first,second,BooleanOperation::Union,policy,&error),
          "Automatic Boolean published a result after region witness work exhaustion");
  policy = {}; policy.boolean.classification.max_bound_depth = 33;
  require(!boolean_analytic_face_groups(source,first,second,BooleanOperation::Union,policy,&error),
          "Complete-discovery path accepted invalid classification policy");
  auto omitted = first; omitted.pop_back();
  require(!boolean_analytic_face_groups(source,omitted,second,BooleanOperation::Union,{},&error),
          "Complete-discovery path accepted an open input operand");
  auto incomplete = *graph; incomplete.cuts.clear();
  require(!boolean_analytic_cut_graph(incomplete,first,second,BooleanOperation::Union,{},&error),
          "A supplied incomplete graph obtained complete-discovery classification");
  auto altered = *graph; altered.cuts.front().uses.front().use.parameter_curve.reset();
  require(!boolean_analytic_cut_graph(altered,first,second,BooleanOperation::Union,{},&error),
          "A supplied altered graph bypassed paired incidence checks");
  Model coincident;
  const auto level_first = append_cylinder(coincident,{},error),level_second = append_cylinder(coincident,{1,0,0},error);
  const auto level_input = encode(coincident,{});
  std::vector<Vec3> level_points;
  for (double x : {-.8,.2,.7,1.3,1.8,2.5}) for (double y : {-.55,.17,.76})
    for (double z : {-.6,-.1,.3,.7}) level_points.push_back({x,y,z});
  std::optional<NativeFaceAssembly> level_union;
  for (bool swap : {false,true}) for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
    const auto result = boolean_analytic_face_groups(coincident,swap ? level_second : level_first,swap ? level_first : level_second,operation,{},&error);
    const size_t count = operation == BooleanOperation::Union ? 10 : 6;
    require(result && result->shells.size() == 1 && result->model.faces.size() == count,
            "Equal-height curved Boolean did not produce the expected closed native boundary: "+error);
    std::vector<Id> ids; for (const auto &f : result->model.faces) ids.push_back(f.id);
    const auto states = classify_body_points(result->model,ids,level_points,{},&error);
    require(states && states->size() == level_points.size(),"Equal-height result point queries failed: "+error);
    for (size_t i = 0; i < level_points.size(); ++i) {
      const auto p = level_points[i];
      const bool a = p.x*p.x+p.y*p.y < 1 && p.z > -.4 && p.z < .5;
      const bool b = (p.x-1)*(p.x-1)+p.y*p.y < 1 && p.z > -.4 && p.z < .5;
      const bool inside = operation == BooleanOperation::Union ? a || b : operation == BooleanOperation::Intersect ? a && b : swap ? b && !a : a && !b;
      require((*states)[i] == (inside ? PointClassification::Inside : PointClassification::Outside),
              "Equal-height native Boolean disagreed with independent analytic set membership");
    }
    const auto bytes = encode(result->model,{}); const auto reload = decode(bytes.data(),bytes.size(),&error);
    require(reload && encode(reload->model,{}) == bytes && encode(coincident,{}) == level_input,
            "Equal-height Boolean changed source data or lost native persistence");
    if (!swap && operation == BooleanOperation::Union) level_union = result;
  }
  require(bool(level_union),"Repeated native Boolean lost its first closed result");
  for (bool evenly_spaced : {false,true}) {
    Model accumulated = level_union->model;
    std::vector<double> prior_centers{0,1};
    const std::array<double,4> centers = evenly_spaced ? std::array<double,4>{2,3,4,5} :
                                                      std::array<double,4>{2.25,3.5,4.75,6};
    for (double center : centers) {
      Model repeated = accumulated;
      const auto prior = retained_regions(repeated);
      const auto next = append_cylinder(repeated,{center,0,0},error);
      const auto before = encode(repeated,{});
      std::vector<Vec3> points;
      for (double x : {-.7,.3,1.3,center-.35,center+.35,center+1.1}) for (double y : {-.51,.12,.73})
        for (double z : {-.6,-.1,.3,.7}) points.push_back({x,y,z});
      for (double x : {center-1-1e-4,center-1+1e-4}) for (double y : {-2e-4,2e-4})
        for (double z : {-.1,.3}) points.push_back({x,y,z});
      std::optional<NativeFaceAssembly> next_union;
      for (bool swap : {false,true}) for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
        const auto result = boolean_analytic_face_groups(repeated,swap ? next : prior,swap ? prior : next,operation,{},&error);
        const size_t count = operation == BooleanOperation::Union ? accumulated.faces.size()+(evenly_spaced ? 8 : 6) :
                            operation == BooleanOperation::Intersect ? 6 : swap ? 6 : accumulated.faces.size()+(evenly_spaced ? 4 : 2);
        require(result && result->shells.size() == 1 && result->model.faces.size() == count,
                "A previously Booleaned native solid failed repeated supported operations: "+error);
        std::vector<Id> ids; for (const auto &f : result->model.faces) ids.push_back(f.id);
        const auto states = classify_body_points(result->model,ids,points,{},&error);
        require(states && states->size() == points.size(),"Repeated native Boolean output point queries failed: "+error);
        for (size_t i = 0; i < points.size(); ++i) {
          const auto p = points[i]; const bool height = p.z > -.4 && p.z < .5;
          const bool a = height && std::any_of(prior_centers.begin(),prior_centers.end(),[&](double x) {
            return (p.x-x)*(p.x-x)+p.y*p.y < 1;
          });
          const bool b = height && (p.x-center)*(p.x-center)+p.y*p.y < 1;
          const bool inside = operation == BooleanOperation::Union ? a || b : operation == BooleanOperation::Intersect ? a && b : swap ? b && !a : a && !b;
          require((*states)[i] == (inside ? PointClassification::Inside : PointClassification::Outside),
                  "Repeated native Boolean disagreed with the independent accumulated-solid set expression");
        }
        const auto bytes = encode(result->model,{}); const auto reload = decode(bytes.data(),bytes.size(),&error);
        require(reload && encode(reload->model,{}) == bytes && encode(repeated,{}) == before,
                "Repeated native Boolean lost persistence or changed its operands");
        if (!swap && operation == BooleanOperation::Union) next_union = result;
      }
      require(bool(next_union),"Repeated native Boolean lost its next closed union");
      // Feed saved/reloaded native geometry into the following operation too.
      const auto bytes = encode(next_union->model,{}); const auto reload = decode(bytes.data(),bytes.size(),&error);
      require(bool(reload),"Accumulated Boolean could not be reloaded: "+error);
      accumulated = reload->model; prior_centers.push_back(center);
    }
  }
  PlanarQuadricBatchOptions no_identity; no_identity.discovery.max_junction_visits = 1;
  require(!build_analytic_operand_graph(source,first,second,no_identity,&error),
          "Collection published a graph after exhausting boundary identity work");
  PlanarCutCrossingOptions budget; budget.max_pairs = 1;
  const auto limited = discover_planar_mixed_cut_crossings(*graph,budget);
  require(limited.status == PlanarCutCrossings::Status::Limit && limited.events.empty(),
          "Second closed-solid cap pair escaped the shared pair budget");
  budget = {}; budget.max_junction_visits = planar.junction_visits-1;
  const auto exhausted = discover_planar_mixed_cut_crossings(*graph,budget);
  require(exhausted.status == PlanarCutCrossings::Status::Limit && exhausted.events.empty(),
          "Closed-solid elliptic trim proof escaped shared work limits");
  const auto reversed = build_analytic_operand_graph(source,second,first,{},&error);
  require(reversed && encode(reversed->model,{}) == bytes,"Closed Cylinder discovery depended on operand order: "+error);
  const auto reload = decode(bytes.data(),bytes.size(),&error);
  require(reload && encode(reload->model,{}) == bytes && encode(graph->model,{}) == bytes &&
          encode(source,{}) == input,"Closed-solid arc discovery changed source geometry or failed native persistence");
  std::cout << "Native closed analytic Boolean tests passed\n";
}
