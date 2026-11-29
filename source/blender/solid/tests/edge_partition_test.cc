/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_edge_partition.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>

using namespace blender::solid;
namespace {
void require(bool condition, const std::string &message)
{
  if (!condition) { std::cerr << message << '\n'; std::exit(1); }
}
Model patch(Curve c, double start, double end)
{
  Model m;
  Selection selection;
  std::string error;
  require(append_curve(m, c, start, end, 0, 0, false, &selection, &error), error);
  const Edge first = m.edges.front();
  const Vec3 a = evaluate(c, start), b = evaluate(c, end);
  Id previous = first.vertices[1];
  for (const Vec3 p : {b + Vec3{0,-3,0}, a + Vec3{0,-3,0}, a}) {
    const Vec3 from = vertex(m, previous)->position;
    require(append_curve(m, *line(from, p), 0, 1, previous,
                         p == a ? first.vertices[0] : 0, false, &selection, &error), error);
    previous = m.edges.back().vertices[1];
  }
  Surface plane;
  plane.id = m.next_id++;
  plane.u = {1,0,0}; plane.v = {0,1,0};
  m.surfaces.push_back(plane);
  Face face;
  face.id = m.next_id++; face.surface = plane.id;
  for (const Edge &e : m.edges) {
    const auto uv = planar_parameter_curve(m, e.id, plane.id, 1e-9, &error);
    require(bool(uv), error);
    face.outer.push_back({e.id, false, std::make_shared<const Curve>(*uv)});
  }
  m.faces.push_back(face);
  face.id = m.next_id++;
  // A neighboring face can use its own scaled/sheared parameter chart.
  plane.id = m.next_id++;
  plane.origin = {3,-2,0}; plane.u = {2,0,0}; plane.v = {.5,3,0};
  m.surfaces.push_back(plane);
  face.surface = plane.id;
  for (Coedge &use : face.outer) {
    const auto uv = planar_parameter_curve(m, use.edge, plane.id, 2e-9, &error);
    require(bool(uv), error);
    use.parameter_curve = std::make_shared<const Curve>(*uv);
    use.parameter_tolerance = 2e-9;
  }
  std::reverse(face.outer.begin(), face.outer.end());
  for (Coedge &use : face.outer) use.reversed = true;
  face.orientation = -1;
  m.faces.push_back(face);
  require(validate_source(m, &error), error);
  return m;
}
}
int main()
{
  const RationalBSplineCurve spline{2,{0,0,0,1,1,1},{{0,0,0},{1,1,0},{2,0,0}},{1,.7,1}};
  const std::vector<Curve> supports{
      {0,CurveKind::Line,{}, {2,0,0}},
      {0,CurveKind::Conic,{}, {1,0,0},{0,1,0}},
      {0,CurveKind::Cubic,{}, {2,1,0},{0,1,0},{0,-2,0}},
      {0,CurveKind::RationalQuadratic,{}, {1,1,0},{2,0,0},{1,.7,1}},
      *bspline_curve(spline)};
  for (const Curve &support : supports) {
    for (bool descending : {false,true}) {
      const double high = support.kind == CurveKind::Conic ? std::numbers::pi : 1;
      const Model source = patch(support, descending ? high : 0, descending ? 0 : high);
      const auto bytes = encode(source, {});
      const Edge &old = source.edges.front();
      const double p = old.start + (old.end - old.start) * .25;
      const double q = old.start + (old.end - old.start) * .75;
      const std::vector<EdgeSplitPoint> cuts{{old.id,q},{old.id,p},{old.id,p}};
      std::string error;
      const auto split = partition_edges(source, cuts, &error);
      require(bool(split), error);
      require(split->partitions.size() == 1 && split->partitions[0].edges.size() == 3,
              "Unsorted duplicate cuts did not produce exactly three segments");
      require(split->model.vertices.size() == source.vertices.size() + 2,
              "Duplicate cuts allocated duplicate topology");
      const auto &ids = split->partitions[0].edges;
      const std::vector<double> parameters{old.start,p,q,old.end};
      for (size_t i = 0; i < ids.size(); ++i) {
        const Edge &e = *edge(split->model, ids[i]);
        require(e.start == parameters[i] && e.end == parameters[i+1] && e.curve == old.curve,
                "Split changed the source curve or original trim parameters");
        require(split->model.faces[0].outer[i].edge == e.id &&
                !split->model.faces[0].outer[i].reversed,
                "Forward occurrence did not follow source segment order");
        const auto &reverse = split->model.faces[1].outer[source.edges.size() - 1 + i];
        require(reverse.edge == ids[ids.size()-1-i] && reverse.reversed,
                "Neighboring reversed occurrence has inconsistent topology");
        require(split->model.faces[0].outer[i].parameter_curve ==
                    source.faces[0].outer[0].parameter_curve &&
                reverse.parameter_curve == source.faces[1].outer.back().parameter_curve &&
                reverse.parameter_tolerance == 2e-9,
                "Subdivision lost per-occurrence UV geometry");
      }
      require(!edge(split->model, old.id), "Retired unsplit edge is still present");
      require(encode(source, {}) == bytes, "Edge transaction mutated its source");
      auto reordered = cuts;
      std::reverse(reordered.begin(), reordered.end());
      const auto reordered_split = partition_edges(source, reordered, &error);
      require(bool(reordered_split) && encode(reordered_split->model, {}) == encode(split->model, {}),
              "Event input order changed the topology transaction");
      const auto stored = encode(split->model, {});
      const auto decoded = decode(stored.data(), stored.size(), &error);
      require(bool(decoded) && encode(decoded->model, decoded->selection) == stored,
              "Partitioned native geometry did not survive storage");
      const auto repeated = partition_edges(split->model,
          std::vector<EdgeSplitPoint>{{ids[1], (p+q)/2}}, &error);
      require(bool(repeated), "Repeated general subdivision failed: " + error);
      require(!partition_edges(source, std::vector<EdgeSplitPoint>{{old.id,old.start}}),
              "Endpoint event silently created a zero-length segment");
      require(!partition_edges(source, std::vector<EdgeSplitPoint>{{old.id,high+1}}),
              "Out-of-domain event accepted");
      require(!partition_edges(source, std::vector<EdgeSplitPoint>{{old.id,p,999999}}),
              "Missing shared intersection vertex accepted");
      require(!partition_edges(source, std::vector<EdgeSplitPoint>{{old.id,p,old.vertices[0]}}),
              "Incorrect existing vertex position accepted");
      require(!partition_edges(source, std::vector<EdgeSplitPoint>{{old.id,p},{old.id,q}},
                               nullptr, 1), "Event work limit ignored");
    }
  }
  // A hole and its neighboring disk must share exactly the same new cut vertices.
  Model annulus = patch(supports.front(), 0, 1);
  annulus.faces.resize(1);
  Curve inner{0,CurveKind::Conic,{1,-1.5,0},{.25,0,0},{0,.25,0}};
  Selection inner_selection;
  std::string hole_error;
  require(append_curve(annulus,inner,0,2*std::numbers::pi,0,0,true,
                       &inner_selection,&hole_error),hole_error);
  const Edge hole_edge = annulus.edges.back();
  const auto hole_uv = planar_parameter_curve(annulus,hole_edge.id,annulus.surfaces[0].id);
  require(bool(hole_uv), "Hole parameter projection failed");
  const auto hole_geometry = std::make_shared<const Curve>(*hole_uv);
  annulus.faces[0].holes = {{{hole_edge.id,true,hole_geometry}}};
  Face disk;
  disk.id = annulus.next_id++; disk.surface = annulus.surfaces[0].id;
  disk.outer = {{hole_edge.id,false,hole_geometry}};
  annulus.faces.push_back(disk);
  const auto hole_split = partition_edges(annulus,std::vector<EdgeSplitPoint>{
      {hole_edge.id,1},{hole_edge.id,3}},&hole_error);
  require(bool(hole_split),hole_error);
  const auto &hole_parts = hole_split->partitions[0].edges;
  require(hole_split->model.faces[0].holes[0].size() == 3 &&
          hole_split->model.faces[1].outer.size() == 3, "Hole occurrence was not partitioned");
  for (size_t i = 0; i < 3; ++i)
    require(hole_split->model.faces[0].holes[0][i].edge == hole_parts[2-i] &&
            hole_split->model.faces[1].outer[i].edge == hole_parts[i] &&
            hole_split->model.faces[0].holes[0][i].parameter_curve == hole_geometry,
            "Hole and neighboring disk lost shared topology or parameter data");
  const auto unchanged = partition_edges(annulus,{});
  require(bool(unchanged) && encode(unchanged->model,{}) == encode(annulus,{}),
          "Empty event transaction changed source geometry");
  // Paired uses on the same face must survive as a slit, without opening the boundary.
  Model slit = patch(supports.front(),0,1);
  slit.faces.resize(1);
  const Id corner = slit.edges[0].vertices[0];
  Selection slit_selection;
  require(append_curve(slit,*line({0,0,0},{.5,-1,0}),0,1,corner,0,false,
                       &slit_selection,&hole_error),hole_error);
  const Id slit_edge = slit.edges.back().id;
  const auto slit_uv = planar_parameter_curve(slit,slit_edge,slit.faces[0].surface);
  require(bool(slit_uv),"Slit parameter projection failed");
  const auto slit_geometry = std::make_shared<const Curve>(*slit_uv);
  slit.faces[0].outer.push_back({slit_edge,false,slit_geometry});
  slit.faces[0].outer.push_back({slit_edge,true,slit_geometry});
  const auto slit_split = partition_edges(slit,
      std::vector<EdgeSplitPoint>{{slit_edge,.25},{slit_edge,.75}},&hole_error);
  require(bool(slit_split),hole_error);
  const auto &slit_parts = slit_split->partitions[0].edges;
  const auto &slit_loop = slit_split->model.faces[0].outer;
  require(slit_loop.size() == 10,"Paired slit subdivision lost boundary occurrences");
  for (size_t i = 0; i < 3; ++i)
    require(slit_loop[4+i].edge == slit_parts[i] && !slit_loop[4+i].reversed &&
            slit_loop[7+i].edge == slit_parts[2-i] && slit_loop[7+i].reversed,
            "Paired slit traversal did not retrace the shared segments");
  // Both ends of a closed curve share a vertex; splitting must retain that seam.
  Model ring;
  Selection selection;
  Curve circle{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  std::string error;
  require(append_curve(ring,circle,0,2*std::numbers::pi,0,0,true,&selection,&error),error);
  const Edge original = ring.edges.front();
  // An existing vertex is explicitly shared by two separately resolved edge events.
  const Id shared = ring.next_id++;
  ring.vertices.push_back({shared,{-1,0,0}});
  const Edge second{ring.next_id++,original.curve,original.vertices,original.start,original.end};
  ring.edges.push_back(second);
  const auto split = partition_edges(ring, std::vector<EdgeSplitPoint>{
      {original.id,std::numbers::pi,shared},{second.id,std::numbers::pi},
      {second.id,std::numbers::pi,shared}}, &error);
  require(bool(split), error);
  require(split->model.vertices.size() == ring.vertices.size(),
          "Explicit shared intersection was duplicated");
  for (const auto &part : split->partitions) {
    const Edge &a = *edge(split->model,part.edges[0]), &b = *edge(split->model,part.edges[1]);
    require(a.vertices[1] == shared && b.vertices[0] == shared &&
            a.vertices[0] == original.vertices[0] && b.vertices[1] == original.vertices[0],
            "Closed source seam or shared intersection identity was lost");
  }
  require(!partition_edges(ring,std::vector<EdgeSplitPoint>{
      {original.id,1,shared},{original.id,1,original.vertices[0]}}),
      "Conflicting identities on one event were silently merged");
  require(!partition_edges(ring,std::vector<EdgeSplitPoint>{
      {original.id,std::numeric_limits<double>::quiet_NaN()}}), "NaN event accepted");
  Model exhausted = ring;
  exhausted.next_id = std::numeric_limits<Id>::max();
  require(!partition_edges(exhausted,std::vector<EdgeSplitPoint>{{original.id,1}}),
          "Identity counter overflow accepted");
  std::cout << "Native shared edge partition tests passed\n";
}
