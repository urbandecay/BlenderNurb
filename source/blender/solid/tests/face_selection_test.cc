/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_classify.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "SOL_face_regions.hh"
#include "SOL_quadric.hh"
#include "boolean_selection_internal.hh"
#include <numbers>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <set>
using namespace blender::solid;
namespace {
void check(bool value, const std::string &message)
{
  if (!value) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}
Model box(Vec3 offset, double size = 1)
{
  Model m;
  Selection s;
  Id first = 0, previous = 0;
  Vec3 p[] = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
  for (auto &v : p) v = v*size+offset;
  std::string error;
  for (int i = 0; i < 4; ++i) {
    auto c = line(p[i], p[(i + 1) % 4], &error);
    check(bool(c), error);
    check(append_curve(m, *c, 0, 1, previous, i == 3 ? first : 0, false, &s, &error), error);
    if (!first)
      first = m.edges.back().vertices[0];
    previous = m.edges.back().vertices[1];
  }
  auto profile = prepare_profile(m, s, &error);
  check(bool(profile), error);
  auto body = extrude(*profile, 2*size, &error);
  check(bool(body), error);
  return body->model;
}
std::vector<Id> append(Model &to, Model other)
{
  const Id offset = to.next_id;
  for (auto &v : other.vertices)
    v.id += offset;
  for (auto &c : other.curves)
    c.id += offset;
  for (auto &e : other.edges) {
    e.id += offset;
    e.curve += offset;
    for (auto &v : e.vertices)
      v += offset;
  }
  for (auto &s : other.surfaces) {
    s.id += offset;
    if (s.curve)
      s.curve += offset;
    if (s.other_curve)
      s.other_curve += offset;
  }
  std::vector<Id> ids;
  for (auto &f : other.faces) {
    f.id += offset;
    f.surface += offset;
    if (f.group)
      f.group += offset;
    for (auto &e : f.outer)
      e.edge += offset;
    for (auto &h : f.holes)
      for (auto &e : h)
        e.edge += offset;
    ids.push_back(f.id);
  }
  to.vertices.insert(to.vertices.end(), other.vertices.begin(), other.vertices.end());
  to.curves.insert(to.curves.end(), other.curves.begin(), other.curves.end());
  to.edges.insert(to.edges.end(), other.edges.begin(), other.edges.end());
  to.surfaces.insert(to.surfaces.end(), other.surfaces.begin(), other.surfaces.end());
  to.faces.insert(to.faces.end(), other.faces.begin(), other.faces.end());
  to.next_id = other.next_id + offset;
  return ids;
}
double volume(const Model &m)
{
  double result = 0;
  for (const auto &f : m.faces) {
    auto loop = [&](const auto &ring) {
      const Vec3 reference =
          vertex(m, edge(m, ring[0].edge)->vertices[ring[0].reversed ? 1 : 0])->position;
      for (size_t i = 1; i + 1 < ring.size(); ++i) {
        const Edge *e = edge(m, ring[i].edge), *next = edge(m, ring[i + 1].edge);
        result += f.orientation*dot(reference,
                      cross(vertex(m, e->vertices[ring[i].reversed ? 1 : 0])->position,
                            vertex(m, next->vertices[ring[i + 1].reversed ? 1 : 0])->position)) /
                  6;
      }
    };
    loop(f.outer);
    for (const auto &hole : f.holes)
      loop(hole);
  }
  return result;
}
Model spherical_band(bool unit = false,
                     bool cylindrical = false,
                     Vec3 offset = {},
                     double scale = 1)
{
  Model m;
  Surface s; s.id = m.next_id++; s.kind = cylindrical ? SurfaceKind::Cylinder : SurfaceKind::Sphere;
  s.origin = {2,-1,3}; s.u = {2,.1,0}; s.v = {.3,1.5,.2}; s.w = {.1,.2,3};
  if (unit) { s.origin = {}; s.u = {1,0,0}; s.v = {0,1,0}; s.w = {0,0,1}; }
  s.origin = s.origin * scale + offset;
  s.u = s.u * scale;
  s.v = s.v * scale;
  s.w = s.w * scale;
  m.surfaces.push_back(s);
  const double low = -.4, high = .5, pi = std::numbers::pi;
  std::string error;
  auto add = [&](Curve c, double a, double b, Id first = 0, Id last = 0) {
    check(append_curve(m,c,a,b,first,last,false,nullptr,&error),error);
    return m.edges.back().id;
  };
  auto latitude = [&](double v) {
    return Curve{0,CurveKind::Conic,s.origin+s.w*(cylindrical ? v : std::sin(v)),
                 s.u*(cylindrical ? 1 : std::cos(v)),s.v*(cylindrical ? 1 : std::cos(v))};
  };
  const Id b0 = add(latitude(low),0,pi);
  const auto bottom = edge(m,b0)->vertices;
  const Id b1 = add(latitude(low),pi,2*pi,bottom[1],bottom[0]);
  const Id t0 = add(latitude(high),0,pi);
  const auto top = edge(m,t0)->vertices;
  const Id t1 = add(latitude(high),pi,2*pi,top[1],top[0]);
  const Id mer0 = add(cylindrical ? Curve{0,CurveKind::Line,s.origin+s.u,s.w} :
                                   Curve{0,CurveKind::Conic,s.origin,s.u,s.w},low,high,bottom[0],top[0]);
  const Vec3 radial = s.u*std::cos(pi)+s.v*std::sin(pi);
  const Id merpi = add(cylindrical ? Curve{0,CurveKind::Line,s.origin+radial,s.w} :
                                    Curve{0,CurveKind::Conic,s.origin,radial,s.w},
                       low,high,bottom[1],top[1]);
  auto use = [&](Id id, bool reverse, Curve uv) {
    return Coedge{id,reverse,std::make_shared<const Curve>(uv)};
  };
  auto parallel = [&](double v) { return Curve{0,CurveKind::Line,{0,v,0},{1,0,0}}; };
  auto meridian = [&](double u) { return Curve{0,CurveKind::Line,{u,0,0},{0,1,0}}; };
  Face first; first.id = m.next_id++; first.surface = s.id;
  first.outer = {use(b0,false,parallel(low)),use(merpi,false,meridian(pi)),
                 use(t0,true,parallel(high)),use(mer0,true,meridian(0))};
  Face second; second.id = m.next_id++; second.surface = s.id;
  second.outer = {use(b1,false,parallel(low)),use(mer0,false,meridian(2*pi)),
                  use(t1,true,parallel(high)),use(merpi,true,meridian(pi))};
  m.faces.push_back(first); m.faces.push_back(second);
  for (bool upper : {false,true}) {
    const double v = upper ? high : low;
    Surface plane; plane.id = m.next_id++; plane.origin = s.origin+s.w*(cylindrical ? v : std::sin(v));
    plane.u = s.u*(cylindrical ? 1 : std::cos(v)); plane.v = s.v*(cylindrical ? 1 : std::cos(v));
    m.surfaces.push_back(plane);
    Face cap; cap.id = m.next_id++; cap.surface = plane.id;
    cap.outer = upper ? std::vector<Coedge>{{t0,false},{t1,false}} :
                        std::vector<Coedge>{{b1,true},{b0,true}};
    m.faces.push_back(cap);
  }
  check(validate_source(m,&error),"Spherical band source: "+error);
  return m;
}

void check_closed_quadric_display(const Model &body)
{
  std::string error;
  const auto display = tessellate(body, 64, &error);
  check(bool(display), "Mapped quadric display failed: " + error);
  std::map<std::pair<int, int>, int> incidence;
  for (const auto &polygon : display->polygons) {
    for (size_t i = 0; i < polygon.size(); ++i) {
      ++incidence[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])];
    }
  }
  check(!incidence.empty() &&
            std::all_of(incidence.begin(), incidence.end(), [](const auto &entry) {
              return entry.second == 2;
            }),
        "Mapped quadric result has an open display boundary");
}

void check_spherical_overlap(Model other, const std::array<Vec3, 4> &points)
{
  Model source = spherical_band(true);
  std::vector<Id> stock;
  for (const Face &f : source.faces) {
    stock.push_back(f.id);
  }
  const auto cutter = append(source, std::move(other));
  const auto before = encode(source, {});
  const auto inside = PointClassification::Inside, outside = PointClassification::Outside;
  for (const auto &[operation, expected] :
       {std::pair{BooleanOperation::Intersect, std::vector{inside, outside, outside, outside}},
        std::pair{BooleanOperation::Subtract, std::vector{outside, inside, outside, outside}},
        std::pair{BooleanOperation::Union, std::vector{inside, inside, inside, outside}}})
  {
    const auto result = boolean_bodies_result(source, stock, cutter, operation);
    check(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
              encode(source, {}) == before,
          "Transverse spherical overlap failed or changed its source: " + result.message);
    std::string error;
    const auto bytes = encode(*result.model, {});
    const auto reopened = decode(bytes.data(), bytes.size(), &error);
    check(reopened && encode(reopened->model, {}) == bytes,
          "Transverse spherical overlap lost its native trims: " + error);
    const Model &body = reopened->model;
    std::vector<Id> result_faces;
    for (const Face &f : body.faces) {
      result_faces.push_back(f.id);
    }
    check(classify_body_points(body, result_faces, points, {}, &error) == expected,
          "Transverse spherical overlap kept the wrong material: " + error);
    check_closed_quadric_display(body);
  }
}

Id analytic_patch(Model &m,SurfaceKind kind,Vec3 origin,double extent,std::string &error,
                  double angle = 0,double radius = 1,
                  std::optional<std::pair<double,double>> heights = std::nullopt)
{
  Surface s; s.id = m.next_id++; s.kind = kind; s.origin = origin;
  s.u = {radius*std::cos(angle),radius*std::sin(angle),0};
  s.v = {-radius*std::sin(angle),radius*std::cos(angle),0}; s.w = {0,0,1}; m.surfaces.push_back(s);
  const double a = -extent, b = extent, low = heights ? heights->first : -extent,
               high = heights ? heights->second : extent;
  auto latitude = [&](double v) {
    return kind == SurfaceKind::Sphere ?
        Curve{0,CurveKind::Conic,origin+s.w*std::sin(v),s.u*std::cos(v),s.v*std::cos(v)} :
        Curve{0,CurveKind::Conic,origin+s.w*v,s.u,s.v};
  };
  const Curve bottom = latitude(low), top = latitude(high);
  std::vector<Curve> spatial{bottom,
      kind == SurfaceKind::Sphere ? Curve{0,CurveKind::Conic,origin,s.u*std::cos(b)+s.v*std::sin(b),s.w} :
          *line(evaluate(bottom,b),evaluate(top,b)),
      top,
      kind == SurfaceKind::Sphere ? Curve{0,CurveKind::Conic,origin,s.u*std::cos(a)+s.v*std::sin(a),s.w} :
          *line(evaluate(top,a),evaluate(bottom,a))};
  const bool round = kind == SurfaceKind::Sphere;
  const std::vector<std::pair<double,double>> trims{{a,b},round ? std::pair{low,high} : std::pair{0.,1.},
      {b,a},round ? std::pair{high,low} : std::pair{0.,1.}};
  const std::vector<Curve> uv{
      {0,CurveKind::Line,{0,low,0},{1,0,0}},
      round ? Curve{0,CurveKind::Line,{b,0,0},{0,1,0}} : Curve{0,CurveKind::Line,{b,low,0},{0,high-low,0}},
      {0,CurveKind::Line,{0,high,0},{1,0,0}},
      round ? Curve{0,CurveKind::Line,{a,0,0},{0,1,0}} : Curve{0,CurveKind::Line,{a,high,0},{0,low-high,0}}};
  Face f; f.id = m.next_id++; f.surface = s.id;
  Id first = 0, previous = 0;
  for (size_t i = 0; i < spatial.size(); ++i) {
    check(append_curve(m,spatial[i],trims[i].first,trims[i].second,previous,
        i == 3 ? first : 0,false,nullptr,&error),error);
    const Edge &e = m.edges.back(); if (!first) first = e.vertices[0]; previous = e.vertices[1];
    f.outer.push_back({e.id,false,std::make_shared<const Curve>(uv[i])});
  }
  m.faces.push_back(f); return f.id;
}
// A planar patch with curved native borders. Spatial and UV curves share
// their original parameterization and affine support, including the cap edge.
Id spline_cap_patch(Model &m,CurveKind kind,bool crossing,std::string &error,int cubic_trim = 0)
{
  Surface s; s.id = m.next_id++; s.u = {1,0,0}; s.v = {0,0,1}; m.surfaces.push_back(s);
  const double top = crossing ? 3.5 : 4;
  const std::array<std::array<Vec3,3>,4> points{{
      {{{-.5,3,0},{0,2.75,0},{.5,3,0}}},
      {{{.5,3,0},{.75,3.5,0},{.5,top,0}}},
      {{{.5,top,0},{0,crossing ? 5. : 4.,0},{-.5,top,0}}},
      {{{-.5,top,0},{-.75,3.5,0},{-.5,3,0}}}}};
  Face f; f.id = m.next_id++; f.surface = s.id;
  Id first = 0, previous = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    auto make = [&](bool world) {
      if (kind == CurveKind::Cubic) {
        const auto &p = points[i];
        Curve c; c.kind = CurveKind::Cubic; c.origin = p[0];
        c.u = (p[1]-p[0])*2; c.v = p[0]-p[1]*2+p[2];
        if (i != 2 || crossing) { c.v.y -= .125; c.w.y = .125; }
        if (cubic_trim) {
          const auto q = c;
          if (cubic_trim == 1) {
            c.origin = q.origin-q.u+q.v-q.w;
            c.u = q.u*.5-q.v+q.w*1.5;
            c.v = q.v*.25-q.w*.75; c.w = q.w*.125;
          }
          else {
            c.origin = q.origin+q.u*2+q.v*4+q.w*8;
            c.u = q.u*(-.5)-q.v*2-q.w*6;
            c.v = q.v*.25+q.w*1.5; c.w = q.w*(-.125);
          }
        }
        if (world) {
          auto vector = [&](Vec3 v) { return s.u*v.x+s.v*v.y; };
          c.origin = s.origin+vector(c.origin); c.u = vector(c.u); c.v = vector(c.v); c.w = vector(c.w);
        }
        return c;
      }
      auto poles = points[i];
      if (world) for (auto &p : poles) p = s.origin+s.u*p.x+s.v*p.y;
      if (kind == CurveKind::BSpline) {
        RationalBSplineCurve spline; spline.degree = 2;
        spline.knots = {0,0,0,1,1,1}; spline.poles.assign(poles.begin(),poles.end());
        spline.weights = {1,2,1};
        return *bspline_curve(spline,&error);
      }
      Curve c; c.kind = CurveKind::RationalQuadratic;
      c.origin = poles[0]; c.u = poles[1]; c.v = poles[2]; c.w = {1,2,1}; return c;
    };
    const auto uv = make(false), spatial = make(true);
    const double start = cubic_trim == 1 ? 2 : cubic_trim == 2 ? 4 : 0;
    const double end = cubic_trim == 1 ? 4 : cubic_trim == 2 ? 2 : 1;
    check(append_curve(m,spatial,start,end,previous,i == 3 ? first : 0,false,nullptr,&error),error);
    const auto &e = m.edges.back(); if (!first) first = e.vertices[0]; previous = e.vertices[1];
    f.outer.push_back({e.id,false,std::make_shared<const Curve>(uv)});
  }
  m.faces.push_back(f); return f.id;
}
Id conic_cap_patch(Model &m,Vec3 center,Vec3 u,Vec3 v,bool descending,std::string &error)
{
  Surface s; s.id = m.next_id++; s.u = {1,0,0}; s.v = {0,0,1}; m.surfaces.push_back(s);
  const Curve uv{0,CurveKind::Conic,center,u,v};
  auto vector = [&](Vec3 p) { return s.u*p.x+s.v*p.y; };
  const Curve spatial{0,CurveKind::Conic,s.origin+vector(center),vector(u),vector(v)};
  const double turn = 2*std::numbers::pi;
  check(append_curve(m,spatial,descending ? turn : 0,descending ? 0 : turn,
                     0,0,true,nullptr,&error),error);
  Face f; f.id = m.next_id++; f.surface = s.id;
  // Keep the material loop counterclockwise with either native edge interval.
  f.outer.push_back({m.edges.back().id,descending,std::make_shared<const Curve>(uv)});
  m.faces.push_back(f); return f.id;
}
}  // namespace
int main()
{
  using Membership = FaceRegionMembership;
  using Operand = BooleanOperand;
  {
    for (const bool missing_maps : {false, true}) {
      // The box's bottom crosses both spherical charts at the equator.
      Model source = spherical_band(true);
      std::vector<Id> band_faces;
      for (const Face &f : source.faces) {
        band_faces.push_back(f.id);
      }
      const auto box_faces = append(source, box({}, 2));
      if (missing_maps) {
        for (Face &f : source.faces) {
          if (surface(source, f.surface)->kind != SurfaceKind::Sphere) {
            continue;
          }
          for (Coedge &use : f.outer) {
            use.parameter_curve.reset();
          }
        }
      }
      const auto before = encode(source, {});
      for (const auto operation :
           {BooleanOperation::Union, BooleanOperation::Intersect, BooleanOperation::Subtract})
      {
        const auto result = boolean_bodies_result(source, band_faces, box_faces, operation);
        check(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                  encode(source, {}) == before,
              std::string(missing_maps ? "Reconstructed" : "Stored") +
                  " spherical Boolean failed or changed its source: " + result.message);
        std::string error;
        const auto bytes = encode(*result.model, {});
        const auto reopened = decode(bytes.data(), bytes.size(), &error);
        check(reopened && encode(reopened->model, {}) == bytes,
              "Mapped spherical Boolean could not be reopened: " + error);
        const Model &body = reopened->model;
        check(std::any_of(body.faces.begin(), body.faces.end(), [&](const Face &f) {
          return surface(body, f.surface)->kind == SurfaceKind::Sphere &&
                 std::all_of(f.outer.begin(), f.outer.end(), [](const Coedge &use) {
                   return bool(use.parameter_curve);
                 });
        }), "Mapped spherical result lost its native support or trim maps");
        check_closed_quadric_display(body);
      }
    }
  }
  const std::array open_overlap_points{
      Vec3{.625, .1875, 0}, Vec3{-.4375, 0, 0}, Vec3{1.125, .1875, 0}, Vec3{-2, 0, 0}};
  check_spherical_overlap(spherical_band(true, true, {.625, .1875, 0}, .625),
                          open_overlap_points);
  check_spherical_overlap(spherical_band(true, false, {.625, .1875, .09375}, .75),
                          open_overlap_points);
  // This lens closes its shared cut on the interiors of the spherical faces.
  check_spherical_overlap(spherical_band(true, false, {0, 1.9375, 0}),
                          {{{0, .96875, 0}, {0, 0, 0}, {0, 1.9375, 0}, {-2, 0, 0}}});
  {
    Model m; std::string error;
    const auto box_faces = append(m,box({},2));
    std::vector<AnalyticFaceRegion> opposite;
    for (Id id : box_faces) opposite.push_back({id});
    const Id round = analytic_patch(m,SurfaceKind::Sphere,{0,0,2},.4,error);
    const Id wall = analytic_patch(m,SurfaceKind::Cylinder,{0,0,2},.4,error);
    const Id remote = analytic_patch(m,SurfaceKind::Sphere,{6,0,2},.4,error);
    const SurfaceDomain chart{{-.5,-.5},{.5,.5}};
    const std::vector<AnalyticFaceRegion> candidates{{round,chart},{wall,chart},{remote,chart}};
    const auto bytes = encode(m,{});
    const auto states = classify_separated_analytic_regions(m,candidates,opposite,Operand::Second,{},&error);
    check(states && states->size() == 3 && (*states)[0].membership == Membership::Inside &&
          (*states)[1].membership == Membership::Inside && (*states)[2].membership == Membership::Outside &&
          (*states)[0].operand == Operand::Second,
          "Whole curved-region classification failed inside/outside proof: "+error);
    const auto intersection = select_boolean_face_regions(m,*states,BooleanOperation::Intersect,&error);
    const auto joined = select_boolean_face_regions(m,*states,BooleanOperation::Union,&error);
    const auto subtraction = select_boolean_face_regions(m,*states,BooleanOperation::Subtract,&error);
    check(intersection && intersection->kept.size() == 2 && joined && joined->kept == std::vector<Id>{remote} &&
          subtraction && subtraction->reversed.size() == 2,
          "Whole curved-region states failed native Boolean face selection: "+error);
    auto missing_chart = candidates; missing_chart[1].domain.reset();
    check(!classify_separated_analytic_regions(m,missing_chart,opposite,Operand::First,{},&error),
          "Curved classification accepted a missing chart");
    auto bad_map = m;
    auto bad_face = std::find_if(bad_map.faces.begin(),bad_map.faces.end(),[&](const Face &f) { return f.id == wall; });
    bad_face->outer[0].parameter_curve.reset();
    check(!classify_separated_analytic_regions(bad_map,candidates,opposite,Operand::First,{},&error),
          "Later missing curved map returned partial region states");
    AnalyticRegionClassificationOptions cap; cap.max_pairs = 1;
    check(!classify_separated_analytic_regions(m,candidates,opposite,Operand::First,cap,&error),
          "Curved region comparison budget was ignored");
    auto open = opposite; open.pop_back();
    check(!classify_separated_analytic_regions(m,candidates,open,Operand::First,{},&error),
          "Curved region classification accepted an open opposing body");
    check(encode(m,{}) == bytes,"Curved whole-region classification mutated its source");
    // All spatial borders have x <= cos(1.4), while the interior reaches x=1.
    // A spatial border hull would wrongly place the whole patch inside x=.5.
    Model thin = box({},2);
    for (auto &v : thin.vertices) v.position.x *= .25;
    for (auto &c : thin.curves) { c.origin.x *= .25; c.u.x *= .25; c.v.x *= .25; c.w.x *= .25; }
    for (auto &s : thin.surfaces) { s.origin.x *= .25; s.u.x *= .25; s.v.x *= .25; s.w.x *= .25; }
    std::vector<AnalyticFaceRegion> thin_body;
    for (const auto &f : thin.faces) thin_body.push_back({f.id});
    const Id bulge = analytic_patch(thin,SurfaceKind::Sphere,{0,0,2},1.4,error);
    const auto ambiguous = classify_separated_analytic_regions(thin,
        std::vector<AnalyticFaceRegion>{{bulge,SurfaceDomain{{-1.45,-1.45},{1.45,1.45}}}},
        thin_body,Operand::First,{},&error);
    check(ambiguous && ambiguous->size() == 1 && (*ambiguous)[0].membership == Membership::Unresolved,
          "Curved interior bulge was classified from its border or a single witness: "+error);
    AnalyticRegionClassificationOptions contact_bulge; contact_bulge.allow_boundary_contact = true;
    const auto still_crossing = classify_separated_analytic_regions(thin,
        std::vector<AnalyticFaceRegion>{{bulge,SurfaceDomain{{-1.45,-1.45},{1.45,1.45}}}},
        thin_body,Operand::First,contact_bulge,&error);
    check(still_crossing && still_crossing->front().membership == Membership::Unresolved,
          "One-sided spherical borders hid an interior extremum and plane crossing: "+error);
    auto band = spherical_band();
    std::vector<AnalyticFaceRegion> band_body;
    const double pi = std::numbers::pi;
    for (size_t i = 0; i < band.faces.size(); ++i)
      band_body.push_back({band.faces[i].id,i < 2 ?
          std::optional<SurfaceDomain>(SurfaceDomain{{i == 0 ? -.1 : pi-.1,-.5},
                                                     {i == 0 ? pi+.1 : 2*pi+.1,.6}}) : std::nullopt});
    const Id distant_wall = analytic_patch(band,SurfaceKind::Cylinder,{20,0,3},.3,error);
    const auto against_curved = classify_separated_analytic_regions(band,
        std::vector<AnalyticFaceRegion>{{distant_wall,chart}},band_body,Operand::First,{},&error);
    check(against_curved && against_curved->size() == 1 &&
          (*against_curved)[0].membership == Membership::Outside,
          "Whole-region classification against a closed curved body failed: "+error);

  }
  {
    // This circular wall runs around a box corner. Its whole-chart AABB
    // overlaps two box walls, but every point has x+y > 1.2.
    Model corner = box({},.6); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : corner.faces) opposite.push_back({f.id});
    const Id wall = analytic_patch(corner,SurfaceKind::Cylinder,{0,0,.6},.4,error,
                                   std::numbers::pi/4);
    const SurfaceDomain chart{{-.5,-.5},{.5,.5}};
    const std::vector<AnalyticFaceRegion> candidate{{wall,chart}};
    const auto bytes = encode(corner,{});
    AnalyticRegionClassificationOptions refinement; refinement.use_quadric_bounds = false;
    auto coarse = refinement; coarse.max_bound_depth = 0;
    const auto loose = classify_separated_analytic_regions(corner,candidate,opposite,Operand::First,coarse,&error);
    check(loose && loose->front().membership == Membership::Unresolved,
          "Corner regression did not exercise overlapping whole-chart bounds: "+error);
    const auto refined = classify_separated_analytic_regions(corner,candidate,opposite,Operand::First,refinement,&error);
    check(refined && refined->front().membership == Membership::Outside,
          "Conservative subdivision could not exclude a clear circular wall around a box corner: "+error);
    check(encode(corner,{}) == bytes,"Adaptive classification mutated native source records");
    auto convex = coarse; convex.use_quadric_bounds = true;
    const auto direct = classify_separated_analytic_regions(corner,candidate,opposite,Operand::First,convex,&error);
    check(direct && direct->front().membership == Membership::Outside,
          "Convex interior exclusion failed the box-around-cylinder reverse proof: "+error);
    const Model original = corner;
    // Exhaustion anywhere in the request must not leak the earlier distant state.
    const Id far = analytic_patch(corner,SurfaceKind::Sphere,{10,0,.6},.3,error);
    auto limited = refinement; limited.max_bound_visits = 7;
    const auto exhausted = classify_separated_analytic_regions(corner,
        std::vector<AnalyticFaceRegion>{{far,chart},{wall,chart}},opposite,Operand::First,limited,&error);
    check(!exhausted && error.find("bound refinement budget") != std::string::npos,
          "Bound budget exhaustion returned partial classification states: "+error);
    limited.max_bound_visits = 0;
    check(!classify_separated_analytic_regions(corner,candidate,opposite,Operand::First,limited,&error),
          "Zero refinement work budget was accepted");
    limited = {}; limited.max_bound_depth = 33;
    check(!classify_separated_analytic_regions(corner,candidate,opposite,Operand::First,limited,&error),
          "Unbounded refinement recursion policy was accepted");
    check(classify_separated_analytic_regions(original,candidate,opposite,Operand::Second,refinement,&error).has_value() &&
          encode(original,{}) == bytes,"Adaptive classification mutated native source records");
  }
  {
    // Exercise refinement on the OPPOSITE curved face while the candidate
    // stays planar. The little box sits outside the unit spherical band at
    // x,y >= .85, but inside the band's spatial AABB.
    auto band = spherical_band(true); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    const double pi = std::numbers::pi;
    for (size_t i = 0; i < band.faces.size(); ++i)
      opposite.push_back({band.faces[i].id,i < 2 ?
          std::optional<SurfaceDomain>(SurfaceDomain{{i == 0 ? -.1 : pi-.1,-.5},
                                                     {i == 0 ? pi+.1 : 2*pi+.1,.6}}) : std::nullopt});
    const auto little_box = append(band,box({.9,.9,-.05},.05));
    const std::vector<AnalyticFaceRegion> candidate{{little_box.front()}};
    const auto bytes = encode(band,{});
    AnalyticRegionClassificationOptions refinement; refinement.use_quadric_bounds = false;
    auto coarse = refinement; coarse.max_bound_depth = 0;
    const auto loose = classify_separated_analytic_regions(band,candidate,opposite,Operand::First,coarse,&error);
    check(loose && loose->front().membership == Membership::Unresolved,
          "Opposite curved refinement fixture had no coarse overlap: "+error);
    const auto refined = classify_separated_analytic_regions(band,candidate,opposite,Operand::First,refinement,&error);
    check(refined && refined->front().membership == Membership::Outside,
          "Planar candidate could not refine opposite spherical support: "+error);
    check(encode(band,{}) == bytes,"Opposite curved refinement modified native geometry");
  }
  {
    // Large caller charts include surface outside the actual face. Complete
    // UV border bounds enclose the material without that irrelevant region.
    Model m = box({},.6); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : m.faces) opposite.push_back({f.id});
    const Id sphere_patch = analytic_patch(m,SurfaceKind::Sphere,{0,0,.6},.1,error);
    const Id cylinder_patch = analytic_patch(m,SurfaceKind::Cylinder,{0,0,.6},.1,error);
    const SurfaceDomain wide{{-1,-1},{1,1}}, close{{-.15,-.15},{.15,.15}};
    AnalyticRegionClassificationOptions coarse; coarse.max_bound_depth = 0;
    const auto bytes = encode(m,{});
    for (Id id : {sphere_patch,cylinder_patch}) {
      const auto original_box = bound_surface(m,face(m,id)->surface,wide);
      check(original_box && original_box->min.x < .6 && original_box->max.x > .6,
            "Loose-chart regression must overlap the box wall");
      const auto wide_state = classify_separated_analytic_regions(m,
          std::vector<AnalyticFaceRegion>{{id,wide}},opposite,Operand::First,coarse,&error);
      const auto close_state = classify_separated_analytic_regions(m,
          std::vector<AnalyticFaceRegion>{{id,close}},opposite,Operand::First,coarse,&error);
      check(wide_state && close_state && wide_state->front().membership == Membership::Outside &&
            close_state->front().membership == Membership::Outside,
            "Whole UV-border cover depended on unused caller chart area: "+error);
    }
    // Actual UV borders must still fit the original supplied chart.
    const SurfaceDomain clipped{{-.05,-.05},{.05,.05}};
    check(!classify_separated_analytic_regions(m,
        std::vector<AnalyticFaceRegion>{{sphere_patch,clipped}},opposite,Operand::First,coarse,&error),
        "Tightened cover bypassed the supplied chart containment contract");
    check(encode(m,{}) == bytes,"UV cover tightening changed the original charts or geometry");
  }
  {
    Model m = box({},2); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : m.faces) opposite.push_back({f.id});
    std::vector<AnalyticFaceRegion> candidates;
    const SurfaceDomain chart{{-1,-1},{1,1}};
    for (auto kind : {SurfaceKind::Sphere,SurfaceKind::Cylinder}) {
      const Id id = analytic_patch(m,kind,{0,0,3.6},.1,error);
      const auto broad = bound_surface(m,face(m,id)->surface,chart);
      check(broad && broad->max.z > 4,"Inside fixture must cross the box cap in its unused chart area");
      candidates.push_back({id,chart});
    }
    const Id crossing = analytic_patch(m,SurfaceKind::Cylinder,{0,0,4},.1,error);
    candidates.push_back({crossing,chart});
    AnalyticRegionClassificationOptions coarse; coarse.max_bound_depth = 0;
    const auto states = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,coarse,&error);
    check(states && states->size() == 3 && (*states)[0].membership == Membership::Inside &&
          (*states)[1].membership == Membership::Inside && (*states)[2].membership == Membership::Unresolved,
          "Tightened UV covers lost inside patches or hid a real cap crossing: "+error);
  }
  {
    // The small box intersects the cylindrical support only inside a UV hole.
    Model m = box({1,0,.56},.04); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : m.faces) opposite.push_back({f.id});
    const Id wall = analytic_patch(m,SurfaceKind::Cylinder,{0,0,.6},.7,error);
    analytic_patch(m,SurfaceKind::Cylinder,{0,0,.6},.15,error);
    auto hole = m.faces.back().outer; m.faces.pop_back();
    std::reverse(hole.begin(),hole.end());
    for (auto &use : hole) use.reversed = !use.reversed;
    auto parent = std::find_if(m.faces.begin(),m.faces.end(),[&](const Face &f) { return f.id == wall; });
    parent->holes.push_back(hole);
    const std::vector<AnalyticFaceRegion> candidate{{wall,SurfaceDomain{{-.8,-.8},{.8,.8}}}};
    const auto bytes = encode(m,{});
    AnalyticRegionClassificationOptions coarse; coarse.max_bound_depth = 0;
    const auto unresolved = classify_separated_analytic_regions(m,candidate,opposite,Operand::First,coarse,&error);
    check(unresolved && unresolved->front().membership == Membership::Unresolved,
          "Hole exclusion fixture did not retain overlapping root support boxes: "+error);
    const auto refined = classify_separated_analytic_regions(m,candidate,opposite,Operand::First,{},&error);
    check(refined && refined->front().membership == Membership::Outside,
          "Empty UV tiles inside a real hole blocked curved-face exclusion: "+error);
    check(encode(m,{}) == bytes,"Empty-tile exclusion mutated native trims");
    AnalyticRegionClassificationOptions limited; limited.max_trim_visits = 1;
    check(!classify_separated_analytic_regions(m,candidate,opposite,Operand::First,limited,&error) &&
          error.find("trim exclusion budget") != std::string::npos,
          "Trim exclusion work cap was ignored or published partial states: "+error);
    parent->holes.clear();
    const auto filled = classify_separated_analytic_regions(m,candidate,opposite,Operand::First,{},&error);
    check(filled && filled->front().membership == Membership::Unresolved,
          "Rectangle exclusion discarded material where the hole had been filled: "+error);
  }
  {
    Model m = box({},2); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : m.faces) opposite.push_back({f.id});
    const SurfaceDomain chart{{-.4,-.4},{.4,.4}};
    const Id inside = analytic_patch(m,SurfaceKind::Cylinder,{0,0,3.75},.25,error);
    const Id outside = analytic_patch(m,SurfaceKind::Cylinder,{0,0,-.25},.25,error);
    const Id crossing = analytic_patch(m,SurfaceKind::Cylinder,{0,0,4},.25,error);
    const std::vector<AnalyticFaceRegion> candidates{{inside,chart},{outside,chart},{crossing,chart}};
    AnalyticRegionClassificationOptions policy; policy.max_bound_depth = 0;
    const auto bytes = encode(m,{});
    const auto conservative = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error);
    check(conservative && (*conservative)[0].membership == Membership::Unresolved &&
          (*conservative)[1].membership == Membership::Unresolved,
          "Boundary-contact fixture did not touch the box caps: "+error);
    policy.allow_boundary_contact = true;
    const auto states = classify_separated_analytic_regions(m,candidates,opposite,Operand::Second,policy,&error);
    check(states && states->size() == 3 && (*states)[0].membership == Membership::Inside &&
          (*states)[1].membership == Membership::Outside && (*states)[2].membership == Membership::Unresolved &&
          (*states)[0].operand == Operand::Second,
          "Affine chart halfspace proof lost cap contact or accepted a crossing: "+error);
    auto limited = policy; limited.max_halfspace_visits = 1;
    check(!classify_separated_analytic_regions(m,candidates,opposite,Operand::First,limited,&error) &&
          error.find("halfspace predicate budget") != std::string::npos,
          "Halfspace exhaustion published partial memberships: "+error);
    check(encode(m,{}) == bytes,"Plane contact proof mutated native geometry");
    auto nurbs = m;
    for (auto &f : nurbs.faces) {
      if (f.id != inside && f.id != outside && f.id != crossing) continue;
      for (auto &use : f.outer) {
        const auto &e = *edge(nurbs,use.edge);
        const double low = std::min(e.start,e.end), high = std::max(e.start,e.end);
        RationalBSplineCurve map; map.degree = 2;
        map.knots = {low,low,low,high,high,high}; map.weights = {1,1,1};
        map.poles = {evaluate(*use.parameter_curve,low),evaluate(*use.parameter_curve,(low+high)/2),
                     evaluate(*use.parameter_curve,high)};
        use.parameter_curve = std::make_shared<const Curve>(*bspline_curve(map,&error));
      }
    }
    const auto mapped = classify_separated_analytic_regions(nurbs,candidates,opposite,Operand::First,policy,&error);
    check(mapped && (*mapped)[0].membership == Membership::Inside &&
          (*mapped)[1].membership == Membership::Outside && (*mapped)[2].membership == Membership::Unresolved,
          "Cylinder contact rejected equivalent native NURBS parameter maps: "+error);
    auto tilted = m;
    std::set<Id> patch_vertices,patch_curves,patch_surfaces;
    for (const auto &request : candidates) {
      const auto &f = *face(m,request.face); patch_surfaces.insert(f.surface);
      for (const auto &use : f.outer) {
        const auto &e = *edge(m,use.edge); patch_curves.insert(e.curve);
        patch_vertices.insert(e.vertices[0]); patch_vertices.insert(e.vertices[1]);
      }
    }
    auto tilt = [](Vec3 p) { return Vec3{p.x,p.y,p.z+std::ldexp(p.x,-40)}; };
    for (auto &v : tilted.vertices) if (patch_vertices.contains(v.id)) v.position = tilt(v.position);
    for (auto &c : tilted.curves) if (patch_curves.contains(c.id)) {
      c.origin = tilt(c.origin); c.u = tilt(c.u); c.v = tilt(c.v); c.w = tilt(c.w);
    }
    for (auto &s : tilted.surfaces) if (patch_surfaces.contains(s.id)) {
      s.origin = tilt(s.origin); s.u = tilt(s.u); s.v = tilt(s.v); s.w = tilt(s.w);
    }
    const auto near = classify_separated_analytic_regions(tilted,candidates,opposite,Operand::First,policy,&error);
    check(near && (*near)[0].membership == Membership::Unresolved,
          "Near-parallel radial directions were treated as exact plane contact: "+error);
    // Broad boxes overlap a tilted wall. Cap contact alone cannot resolve
    // the face, but strict padded-box/plane separation can clear the wall.
    auto slanted = m;
    auto slant = [](Vec3 p) { return Vec3{p.x+.25*p.z,p.y+.5*p.x,p.z}; };
    for (auto &v : slanted.vertices) v.position = slant(v.position);
    for (auto &c : slanted.curves) { c.origin = slant(c.origin); c.u = slant(c.u); c.v = slant(c.v); c.w = slant(c.w); }
    for (auto &s : slanted.surfaces) { s.origin = slant(s.origin); s.u = slant(s.u); s.v = slant(s.v); s.w = slant(s.w); }
    auto boxes_only = policy; boxes_only.use_plane_bounds = false;
    const auto still_loose = classify_separated_analytic_regions(slanted,candidates,opposite,Operand::First,boxes_only,&error);
    check(still_loose && (*still_loose)[0].membership == Membership::Unresolved,
          "Disabled plane exclusion unexpectedly resolved broad wall boxes: "+error);
    const auto slanted_states = classify_separated_analytic_regions(slanted,candidates,opposite,Operand::First,policy,&error);
    check(slanted_states && (*slanted_states)[0].membership == Membership::Inside &&
          (*slanted_states)[1].membership == Membership::Outside &&
          (*slanted_states)[2].membership == Membership::Unresolved,
          "Exact plane separation failed beside tilted walls or hid a crossing: "+error);
    // The proof must use original affine coefficients rather than axis labels.
    auto shear = [](Vec3 p) { return Vec3{p.x+.25*p.y,p.z,-p.y-.5*p.x}; };
    for (auto &v : m.vertices) v.position = shear(v.position);
    for (auto &c : m.curves) { c.origin = shear(c.origin); c.u = shear(c.u); c.v = shear(c.v); c.w = shear(c.w); }
    for (auto &s : m.surfaces) { s.origin = shear(s.origin); s.u = shear(s.u); s.v = shear(s.v); s.w = shear(s.w); }
    const auto affine = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error);
    check(affine && (*affine)[0].membership == Membership::Inside &&
          (*affine)[1].membership == Membership::Outside && (*affine)[2].membership == Membership::Unresolved,
          "Plane contact proof depended on world axes: "+error);
  }
  {
    Model m = box({},2); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : m.faces) opposite.push_back({f.id});
    const Id patch = analytic_patch(m,SurfaceKind::Sphere,{.5,0,3.5},.1,error);
    auto slant = [](Vec3 p) { return Vec3{p.x+.25*p.z,p.y+.5*p.x,p.z}; };
    for (auto &v : m.vertices) v.position = slant(v.position);
    for (auto &c : m.curves) { c.origin = slant(c.origin); c.u = slant(c.u); c.v = slant(c.v); c.w = slant(c.w); }
    for (auto &s : m.surfaces) { s.origin = slant(s.origin); s.u = slant(s.u); s.v = slant(s.v); s.w = slant(s.w); }
    const std::vector<AnalyticFaceRegion> candidate{{patch,SurfaceDomain{{-.2,-.2},{.2,.2}}}};
    AnalyticRegionClassificationOptions policy; policy.max_bound_depth = 0;
    policy.use_plane_bounds = false;
    const auto loose = classify_separated_analytic_regions(m,candidate,opposite,Operand::First,policy,&error);
    check(loose && loose->front().membership == Membership::Unresolved,
          "Slanted sphere fixture did not exercise broad planar wall boxes: "+error);
    const auto bytes = encode(m,{});
    policy.use_plane_bounds = true;
    const auto clear = classify_separated_analytic_regions(m,candidate,opposite,Operand::First,policy,&error);
    check(clear && clear->front().membership == Membership::Inside,
          "Strict plane exclusion could not resolve a spherical patch inside a slanted box: "+error);
    check(!policy.allow_boundary_contact,"Strict separation test accidentally enabled contacts");
    auto limited = policy; limited.max_halfspace_visits = 1;
    check(!classify_separated_analytic_regions(m,candidate,opposite,Operand::First,limited,&error) &&
          error.find("halfspace predicate budget") != std::string::npos,
          "Strict plane predicate quota returned partial states: "+error);
    check(encode(m,{}) == bytes,"Padded-box/plane exclusion modified source geometry");
  }
  {
    auto band = spherical_band(true); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    const double pi = std::numbers::pi;
    for (size_t i = 0; i < band.faces.size(); ++i)
      opposite.push_back({band.faces[i].id,i < 2 ?
          std::optional<SurfaceDomain>(SurfaceDomain{{i == 0 ? -.1 : pi-.1,-.5},
                                                     {i == 0 ? pi+.1 : 2*pi+.1,.6}}) : std::nullopt});
    auto little = box({},.4);
    auto linear = [](Vec3 p) { return Vec3{.5*p.x+p.z,-.5*p.x+p.z,-.2*p.y}; };
    const Vec3 shift{1.1,1.1,0};
    for (auto &v : little.vertices) v.position = linear(v.position)+shift;
    for (auto &c : little.curves) { c.origin = linear(c.origin)+shift; c.u = linear(c.u); c.v = linear(c.v); c.w = linear(c.w); }
    for (auto &s : little.surfaces) { s.origin = linear(s.origin)+shift; s.u = linear(s.u); s.v = linear(s.v); s.w = linear(s.w); }
    // First face lies in x+y=2.2, with x,y in [.9,1.3]. Its box overlaps
    // the spherical face's box, while the whole spherical box clears the plane.
    const auto flat_faces = append(band,little);
    const std::vector<AnalyticFaceRegion> candidate{{flat_faces.front()}};
    AnalyticRegionClassificationOptions policy; policy.max_bound_depth = 0;
    policy.use_plane_bounds = false; policy.use_quadric_bounds = false;
    const auto loose = classify_separated_analytic_regions(band,candidate,opposite,Operand::First,policy,&error);
    check(loose && loose->front().membership == Membership::Unresolved,
          "Reverse plane-bound fixture had no coarse box overlap: "+error);
    const auto bytes = encode(band,{});
    auto curved = policy; curved.use_quadric_bounds = true;
    const auto outside = classify_separated_analytic_regions(band,candidate,opposite,Operand::First,curved,&error);
    check(outside && outside->front().membership == Membership::Outside,
          "Convex lower plane failed diagonal box exclusion: "+error);
    policy.use_plane_bounds = true;
    const auto clear = classify_separated_analytic_regions(band,candidate,opposite,Operand::First,policy,&error);
    check(clear && clear->front().membership == Membership::Outside,
          "Planar candidate could not exclude the opposite spherical bounds: "+error);
    check(encode(band,{}) == bytes,"Reverse plane exclusion modified the curved body");
  }
  {
    Model m = box({},2); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : m.faces) opposite.push_back({f.id});
    std::vector<AnalyticFaceRegion> candidates;
    for (auto kind : {CurveKind::BSpline,CurveKind::RationalQuadratic}) {
      candidates.push_back({spline_cap_patch(m,kind,false,error)});
      candidates.push_back({spline_cap_patch(m,kind,true,error)});
    }
    for (int trim = 0; trim < 3; ++trim) {
      candidates.push_back({spline_cap_patch(m,CurveKind::Cubic,false,error,trim)});
      candidates.push_back({spline_cap_patch(m,CurveKind::Cubic,true,error,trim)});
    }
    const auto bytes = encode(m,{});
    AnalyticRegionClassificationOptions policy; policy.max_bound_depth = 0;
    const auto disabled = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error);
    check(disabled && disabled->size() == 10 && (*disabled)[0].membership == Membership::Unresolved &&
          (*disabled)[2].membership == Membership::Unresolved,
          "Curved border contact fixture did not reach the box cap: "+error);
    for (size_t i = 0; i < disabled->size(); i += 2)
      check((*disabled)[i].membership == Membership::Unresolved,
            "Cubic contact was accepted while the contact policy was disabled");
    policy.allow_boundary_contact = true;
    const auto states = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error);
    check(states && (*states)[0].membership == Membership::Inside &&
          (*states)[1].membership == Membership::Unresolved &&
          (*states)[2].membership == Membership::Inside && (*states)[3].membership == Membership::Unresolved,
          "Control-hull contact lost curved borders or judged a crossing from endpoints: "+error);
    check(states && states->size() == candidates.size(),"Missing curved-border classification states");
    for (size_t i = 0; i < states->size(); ++i)
      check((*states)[i].membership == (i%2 ? Membership::Unresolved : Membership::Inside),
            "Cubic trim interval changed contact or hid an interior crossing: "+error);
    auto cap = policy; cap.max_halfspace_visits = 1;
    check(!classify_separated_analytic_regions(m,candidates,opposite,Operand::First,cap,&error),
          "Curved border halfspace budget returned partial states");
    check(encode(m,{}) == bytes,"Control-hull contact changed source geometry or poles");
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    check(bool(loaded),"Curved contact fixture failed storage round trip: "+error);
    const auto persisted = classify_separated_analytic_regions(loaded->model,candidates,opposite,Operand::First,policy,&error);
    check(persisted && (*persisted)[0].membership == Membership::Inside &&
          (*persisted)[1].membership == Membership::Unresolved &&
          (*persisted)[2].membership == Membership::Inside && (*persisted)[3].membership == Membership::Unresolved,
          "Stored curved borders lost their control-hull contact behavior: "+error);
    for (size_t i = 0; i < persisted->size(); ++i)
      check((*persisted)[i].membership == (i%2 ? Membership::Unresolved : Membership::Inside),
            "Stored native cubic trims lost their contact behavior: "+error);
  }
  {
    Model m = box({},2); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : m.faces) opposite.push_back({f.id});
    const Id round = conic_cap_patch(m,{0,3.5,0},{.5,0,0},{0,.5,0},false,error);
    const Id ellipse = conic_cap_patch(m,{0,3.5,0},{.75,0,0},{0,.5,0},true,error);
    const Id sheared = conic_cap_patch(m,{0,3.5,0},{.75,.25,0},{-.25,.25,0},false,error);
    const Id outside = conic_cap_patch(m,{0,-.5,0},{.75,0,0},{0,.5,0},false,error);
    const Id crossing = conic_cap_patch(m,{0,3.75,0},{.75,0,0},{0,.5,0},false,error);
    const Id near = conic_cap_patch(m,{0,3.5+std::ldexp(1.,-40),0},{.75,0,0},{0,.5,0},false,error);
    // Actual maximum height is 3.5 + .3125*sqrt(2) < 4, but the
    // complete support rectangle reaches 4.125. Do not invent a proof.
    const Id loose = conic_cap_patch(m,{0,3.5,0},{.5,.3125,0},{-.5,.3125,0},false,error);
    const std::vector<AnalyticFaceRegion> candidates{{round},{ellipse},{outside},{crossing},{near},{loose},{sheared}};
    const std::vector<Membership> expected{Membership::Inside,Membership::Inside,Membership::Outside,
        Membership::Unresolved,Membership::Unresolved,Membership::Unresolved,Membership::Inside};
    AnalyticRegionClassificationOptions policy; policy.max_bound_depth = 0;
    const auto bytes = encode(m,{});
    const auto disabled = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error);
    check(disabled && (*disabled)[0].membership == Membership::Unresolved &&
          (*disabled)[1].membership == Membership::Unresolved && (*disabled)[2].membership == Membership::Unresolved,
          "Conic contact resolved with its policy disabled: "+error);
    policy.allow_boundary_contact = true;
    auto check_states = [&](const Model &model) {
      const auto states = classify_separated_analytic_regions(model,candidates,opposite,Operand::Second,policy,&error);
      check(states && states->size() == expected.size(),"Conic contact classification failed: "+error);
      for (size_t i = 0; i < expected.size(); ++i)
        check((*states)[i].membership == expected[i] && (*states)[i].operand == Operand::Second,
              "Whole conic support proof hid a crossing, tiny overshoot or loose bound: "+error);
    };
    check_states(m);
    check(encode(m,{}) == bytes,"Conic contact altered analytic curves or source faces");
    auto limited = policy; limited.max_halfspace_visits = 1;
    check(!classify_separated_analytic_regions(m,candidates,opposite,Operand::First,limited,&error),
          "Conic halfspace work quota published partial states");
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    check(bool(loaded),"Conic contact fixture failed storage round trip: "+error);
    check_states(loaded->model);
  }
  {
    auto m = spherical_band(true); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    const double pi = std::numbers::pi;
    for (size_t i = 0; i < m.faces.size(); ++i)
      opposite.push_back({m.faces[i].id,i < 2 ?
          std::optional<SurfaceDomain>(SurfaceDomain{{i == 0 ? -.1 : pi-.1,-.5},
                                                     {i == 0 ? pi+.1 : 2*pi+.1,.6}}) : std::nullopt});
    const Id sphere_patch = analytic_patch(m,SurfaceKind::Sphere,{},.1,error,0,.2);
    const Id cylinder_patch = analytic_patch(m,SurfaceKind::Cylinder,{},.1,error,0,.2);
    const Id diagonal = analytic_patch(m,SurfaceKind::Sphere,{.8,.8,0},.1,error,0,.1);
    // The band lies inside the large cylindrical support. Its broad boxes
    // overlap this exterior patch near the diagonal, exercising reverse proof.
    const Id exterior = analytic_patch(m,SurfaceKind::Cylinder,{},.7,error,pi/4,2);
    const auto flat = append(m,box({},2));
    const std::vector<AnalyticFaceRegion> candidates{
        {sphere_patch,SurfaceDomain{{-.2,-.2},{.2,.2}}},
        {cylinder_patch,SurfaceDomain{{-.2,-.2},{.2,.2}}},
        {exterior,SurfaceDomain{{-.8,-.8},{.8,.8}}},
        {diagonal,SurfaceDomain{{-.2,-.2},{.2,.2}}},{flat.front()}};
    const std::vector<Membership> expected{Membership::Inside,Membership::Inside,
        Membership::Outside,Membership::Outside,Membership::Unresolved};
    // All corners of the flat face's box are outside the unit sphere, but
    // the face passes through its equator. Positive signs cannot exclude it.
    const auto &support = *surface(m,face(m,opposite.front().face)->surface);
    for (double x : {-2.,2.}) for (double y : {-2.,2.}) {
      const auto sign = point_quadric_sign({x,y,0},support);
      check(sign && *sign == 1,"Outside-corner crossing fixture was not outside at every corner");
    }
    const auto bytes = encode(m,{});
    AnalyticRegionClassificationOptions policy; policy.max_bound_depth = 0;
    policy.use_quadric_bounds = false;
    const auto loose = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error);
    check(loose && loose->size() == expected.size(),"Quadric fixture preparation failed: "+error);
    for (const auto &state : *loose)
      check(state.membership == Membership::Unresolved,"Disabled quadric proof bypassed overlapping bounds");
    policy.use_quadric_bounds = true;
    auto check_states = [&](const Model &model) {
      const auto states = classify_separated_analytic_regions(model,candidates,opposite,Operand::Second,policy,&error);
      check(states && states->size() == expected.size(),"Convex quadric exclusion failed: "+error);
      for (size_t i = 0; i < expected.size(); ++i)
        check((*states)[i].membership == expected[i] && (*states)[i].operand == Operand::Second,
              "Convex quadric exclusion lost membership or accepted outside corners: "+error);
    };
    check_states(m);
    auto cap = policy; cap.max_quadric_visits = 1;
    check(!classify_separated_analytic_regions(m,candidates,opposite,Operand::First,cap,&error) &&
          error.find("quadric predicate budget") != std::string::npos,
          "Quadric predicate exhaustion published partial states: "+error);
    check(encode(m,{}) == bytes,"Quadric exclusion modified native source records");
    auto shear = [](Vec3 p) { return Vec3{p.x+.25*p.y,p.y+.125*p.z,p.z}; };
    for (auto &v : m.vertices) v.position = shear(v.position);
    for (auto &c : m.curves) { c.origin = shear(c.origin); c.u = shear(c.u); c.v = shear(c.v); c.w = shear(c.w); }
    for (auto &s : m.surfaces) { s.origin = shear(s.origin); s.u = shear(s.u); s.v = shear(s.v); s.w = shear(s.w); }
    check_states(m);
  }
  {
    // A fully discovered planar graph exercises closed operand reconstruction,
    // including untouched faces and edges partitioned on adjacent faces.
    Model m; std::string error;
    const auto a = append(m,box({}));
    const auto b = append(m,box({.5,.25,.5}));
    const auto contacts = intersect_planar_face_groups(m,a,b);
    check(contacts.status == BoundaryPlaneStatus::Resolved,"Operand fixture discovery: "+contacts.message);
    const auto graph = build_intersection_graph(m,contacts.events,contacts.cuts,1e-9,&error);
    check(bool(graph),error);
    const auto bytes = encode(graph->model,{});
    std::vector<AnalyticFaceRegion> first,second;
    for (Id id : a) first.push_back({id});
    for (Id id : b) second.push_back({id});
    const auto discovered = build_analytic_operand_graph(m,first,second,{},&error);
    check(discovered && encode(discovered->model,{}) == encode(graph->model,{}),
          "Automatic complete planar pair graph changed native allocation: "+error);
    const auto automatic_solid = boolean_analytic_face_groups(m,first,second,BooleanOperation::Union,{},&error);
    const double expected_union = 16-1.5*1.75*1.5;
    check(automatic_solid && automatic_solid->shells.size() == 1 &&
          std::abs(volume(automatic_solid->model)-expected_union) < 1e-10,
          "Automatic analytic group Boolean failed closed union assembly: "+error);
    AnalyticFaceGroupBooleanOptions mismatch_policy;
    mismatch_policy.collection.discovery.tolerance.distance = 2e-9;
    check(!boolean_analytic_face_groups(m,first,second,BooleanOperation::Union,mismatch_policy,&error),
          "Analytic group Boolean accepted mismatched collection tolerance");
    const auto result = prepare_analytic_operand_regions(*graph,first,second,{},&error);
    check(bool(result),"Closed analytic operand reconstruction: "+error);
    for (size_t i = 0; i < 2; ++i) {
      check(result->operand_shells[i].size() == 1,"Operand reconstruction changed shell count");
      std::set<Id> sources; bool untouched = false, replaced = false;
      for (const auto &piece : result->operands[i]) {
        sources.insert(piece.source);
        untouched |= piece.region.face == piece.source;
        replaced |= piece.region.face != piece.source;
        check(face(result->partition.regions.model,piece.region.face)->surface ==
              face(graph->model,piece.source)->surface,"Operand piece lost native support identity");
      }
      check(sources.size() == 6 && untouched && replaced,
            "Complete operand lost untouched faces or replacement coverage");
    }
    // Both L-shaped pieces straddle the other support plane. Complete finite
    // contact intervals now prove their open material separation.
    for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
      const auto solid = boolean_analytic_cut_graph(*graph,first,second,operation,{},&error);
      const double overlap = 1.5*1.75*1.5;
      const double expected = operation == BooleanOperation::Union ? 16-overlap :
                              operation == BooleanOperation::Intersect ? overlap : 8-overlap;
      check(solid && solid->shells.size() == 1 && std::abs(volume(solid->model)-expected) < 1e-10,
            "Finite planar contact intervals failed L-shaped Boolean assembly: "+error);
    }
    for (bool shear : {false,true}) {
      auto transformed = *graph;
      auto map = [&](Vec3 p) { return shear ? Vec3{2*p.x+p.y,p.y+.5*p.z,p.z} : Vec3{p.z,p.x,p.y}; };
      for (auto &v : transformed.model.vertices) v.position = map(v.position);
      for (auto &c : transformed.model.curves) {
        c.origin = map(c.origin); c.u = map(c.u); c.v = map(c.v); c.w = map(c.w);
      }
      for (auto &s : transformed.model.surfaces) {
        s.origin = map(s.origin); s.u = map(s.u); s.v = map(s.v); s.w = map(s.w);
      }
      const auto solid = boolean_analytic_cut_graph(transformed,first,second,BooleanOperation::Union,{},&error);
      check(solid && std::abs(volume(solid->model)-(shear ? 2 : 1)*(16-1.5*1.75*1.5)) < 1e-10,
            "Finite contact proof changed under affine shear or axis permutation: "+error);
    }
    auto incomplete = *graph; incomplete.cuts.clear();
    check(!boolean_analytic_cut_graph(incomplete,first,second,BooleanOperation::Union,{},&error),
          "Missing cut graph was promoted from point witnesses into a Boolean");
    AnalyticGraphBooleanOptions policy; policy.classification.max_halfspace_visits = 1;
    check(!boolean_analytic_cut_graph(*graph,first,second,BooleanOperation::Union,policy,&error),
          "Cut-graph Boolean published partial classification after predicate exhaustion");
    policy = {}; policy.classification.tolerance.distance = 1e-8;
    check(!boolean_analytic_cut_graph(*graph,first,second,BooleanOperation::Union,policy,&error),
          "Cut-graph Boolean accepted inconsistent distance policies");
    auto open_first = first; open_first.pop_back();
    policy = {}; policy.partition.require_closed_operands = false;
    check(!boolean_analytic_cut_graph(*graph,open_first,second,BooleanOperation::Union,policy,&error),
          "Boolean coordinator allowed disabling closed operand checks");
    auto reversed = first; std::reverse(reversed.begin(),reversed.end());
    const auto reordered = prepare_analytic_operand_regions(*graph,reversed,second,{},&error);
    check(reordered && encode(reordered->partition.regions.model,{}) ==
          encode(result->partition.regions.model,{}),"Operand order changed native reconstruction");
    auto omitted = first; omitted.pop_back();
    check(!prepare_analytic_operand_regions(*graph,omitted,second,{},&error),"Open operand accepted");
    AnalyticOperandRegionOptions cap; cap.max_faces = 12;
    check(!prepare_analytic_operand_regions(*graph,first,second,cap,&error),
          "Late generated face overflow published partial operands");
    check(!prepare_analytic_operand_regions(*graph,first,first,{},&error),"Shared ownership accepted");
    const auto stored = encode(result->partition.regions.model,{});
    const auto loaded = decode(stored.data(),stored.size(),&error);
    check(loaded && encode(loaded->model,{}) == stored && encode(graph->model,{}) == bytes,
          "Operand reconstruction changed source or failed persistence");
  }
  {
    // The first operand has a box plus a separate curved shell. The graph cuts
    // the boxes, while complete ownership/classification preserves the sphere.
    Model m; std::string error;
    const auto a = append(m,box({})); const auto b = append(m,box({1.25,0,.5},.5));
    auto round = spherical_band(true);
    const Vec3 offset{-5,0,0};
    for (auto &v : round.vertices) v.position = v.position+offset;
    for (auto &c : round.curves) c.origin = c.origin+offset;
    for (auto &s : round.surfaces) s.origin = s.origin+offset;
    const auto curved = append(m,round);
    const auto contacts = intersect_planar_face_groups(m,a,b);
    check(contacts.status == BoundaryPlaneStatus::Resolved,contacts.message);
    const auto graph = build_intersection_graph(m,contacts.events,contacts.cuts,1e-9,&error);
    check(bool(graph),error);
    const auto bytes = encode(graph->model,{});
    std::vector<AnalyticFaceRegion> first,second;
    for (Id id : a) first.push_back({id});
    for (Id id : b) second.push_back({id});
    const double pi = std::numbers::pi;
    for (size_t i = 0; i < curved.size(); ++i)
      first.push_back({curved[i],i < 2 ? std::optional<SurfaceDomain>(SurfaceDomain{
          {i == 0 ? -.1 : pi-.1,-.5},{i == 0 ? pi+.1 : 2*pi+.1,.6}}) : std::nullopt});
    for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
      const auto result = boolean_analytic_cut_graph(*graph,first,second,operation,{},&error);
      const bool intersection = operation == BooleanOperation::Intersect;
      check(result && result->shells.size() == (intersection ? 1 : 2),
            "Mixed native cut-graph Boolean lost curved or cut shell: "+error);
      const std::array<Vec3,4> points{{{-.75,0,1},{.875,0,1},{1.25,0,1},{-5,0,0}}};
      for (size_t i = 0; i < points.size(); ++i) {
        const bool expected = operation == BooleanOperation::Union ||
            (intersection ? i == 1 : i == 0 || i == 3);
        const auto state = classify_body_point(result->model,points[i],{},&error);
        check(state && *state == (expected ? PointClassification::Inside : PointClassification::Outside),
              "Mixed cut-graph Boolean retained incorrect material: "+error);
      }
      std::vector<Id> planar_faces;
      for (const auto &f : result->model.faces)
        if (surface(result->model,f.surface)->kind == SurfaceKind::Plane &&
            std::find(curved.begin(),curved.end(),f.id) == curved.end()) planar_faces.push_back(f.id);
      const auto planar_shell = assemble_native_faces(result->model,planar_faces,true,&error);
      const double expected_volume = operation == BooleanOperation::Union ? 8.75 : intersection ? .25 : 7.75;
      check(planar_shell && std::abs(volume(planar_shell->model)-expected_volume) < 1e-10,
            "Analytic cut-graph Boolean has wrong cut-shell volume: "+error);
      for (Id id : curved) {
        const auto *f = face(result->model,id);
        check(bool(f) == !intersection,"Cut-graph Boolean lost curved face ownership");
        if (f) {
          const auto *original = face(graph->model,id);
          check(f->surface == original->surface && f->outer.size() == original->outer.size(),
                "Mixed Boolean replaced curved native topology");
          for (size_t j = 0; j < f->outer.size(); ++j)
            check(f->outer[j].edge == original->outer[j].edge &&
                  f->outer[j].parameter_curve == original->outer[j].parameter_curve,
                  "Mixed Boolean replaced curved native edges/maps");
        }
      }
      std::set<Id> referenced_edges,referenced_surfaces;
      for (const auto &f : result->model.faces) {
        referenced_surfaces.insert(f.surface);
        for (const auto &use : f.outer) referenced_edges.insert(use.edge);
        for (const auto &hole : f.holes) for (const auto &use : hole) referenced_edges.insert(use.edge);
      }
      check(referenced_edges.size() == result->model.edges.size() &&
            referenced_surfaces.size() == result->model.surfaces.size(),
            "Cut-graph Boolean retained discarded original geometry");
      const auto stored = encode(result->model,{}); const auto loaded = decode(stored.data(),stored.size(),&error);
      check(loaded && encode(loaded->model,{}) == stored,"Mixed cut-graph Boolean failed storage");
    }
    // Geometrically identical but separately owned edges need an identity proof.
    // Duplicating only the second operand's edge preserves its closure, so that
    // topology check alone must not authorize shared-border membership.
    const auto prepared = prepare_analytic_operand_regions(*graph,first,second,{},&error);
    check(bool(prepared),error);
    Model unjoined = prepared->partition.regions.model;
    const Id original_edge = prepared->partition.cuts.front().edge;
    Edge duplicate = *edge(unjoined,original_edge); duplicate.id = unjoined.next_id++;
    unjoined.edges.push_back(duplicate);
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &piece : prepared->operands[1]) {
      opposite.push_back(piece.region);
      for (auto &f : unjoined.faces) if (f.id == piece.region.face) {
        auto remap = [&](auto &loop) {
          for (auto &use : loop) if (use.edge == original_edge) use.edge = duplicate.id;
        };
        remap(f.outer); for (auto &hole : f.holes) remap(hole);
      }
    }
    Id hole_face = 0;
    for (const auto &piece : prepared->operands[0])
      if (!face(unjoined,piece.region.face)->holes.empty()) hole_face = piece.region.face;
    check(hole_face != 0,"Cut fixture did not retain a face with a hole");
    AnalyticRegionClassificationOptions contact_policy; contact_policy.allow_boundary_contact = true;
    const auto unproved = classify_separated_analytic_regions(unjoined,
        std::vector<AnalyticFaceRegion>{{hole_face}},opposite,Operand::First,contact_policy,&error);
    check(unproved && unproved->front().membership == Membership::Unresolved,
          "Coincident but unjoined edge identities authorized boundary contact: "+error);
    check(encode(graph->model,{}) == bytes,"Mixed cut-graph Boolean mutated its source");
  }
  {
    // A whole planar open interior can be excluded from a curved boundary,
    // even when every point of its elliptical rim touches that support.
    for (bool cylindrical : {false,true}) for (bool conic : {false,true}) {
      Model m = spherical_band(true,cylindrical); std::string error;
      std::vector<AnalyticFaceRegion> opposite;
      const double pi = std::numbers::pi;
      for (size_t i = 0; i < 4; ++i)
        opposite.push_back({m.faces[i].id,i < 2 ? std::optional<SurfaceDomain>(SurfaceDomain{
            {i == 0 ? -.1 : pi-.1,-.5},{i == 0 ? pi+.1 : 2*pi+.1,.6}}) : std::nullopt});
      auto add_patch = [&](double scale) {
        Surface plane; plane.id = m.next_id++; plane.u = {1,0,0}; plane.v = {0,1,0};
        m.surfaces.push_back(plane);
        Face f; f.id = m.next_id++; f.surface = plane.id;
        if (conic) {
          Curve c{0,CurveKind::Conic,{}, {scale,0,0},{0,scale,0}};
          check(append_curve(m,c,0,2*pi,0,0,true,nullptr,&error),error);
          f.outer.push_back({m.edges.back().id});
        }
        else {
          const std::array<Vec3,4> p{{{scale,0,0},{0,scale,0},{-scale,0,0},{0,-scale,0}}};
          Id first = 0, previous = 0;
          for (size_t i = 0; i < 4; ++i) {
            const auto c = line(p[i],p[(i+1)%4],&error); check(bool(c),error);
            check(append_curve(m,*c,0,1,previous,i == 3 ? first : 0,false,nullptr,&error),error);
            const auto &e = m.edges.back(); if (!first) first = e.vertices[0]; previous = e.vertices[1];
            f.outer.push_back({e.id});
          }
        }
        m.faces.push_back(f); return f.id;
      };
      const Id inside = add_patch(1), crossing = add_patch(1+0x1p-40);
      const auto bytes = encode(m,{});
      AnalyticRegionClassificationOptions policy; policy.allow_boundary_contact = true;
      const auto resolved = classify_separated_analytic_regions(m,std::vector<AnalyticFaceRegion>{{inside}},
          opposite,Operand::First,policy,&error);
      check(resolved && resolved->front().membership == Membership::Inside,
            "Convex curved boundary contact did not resolve planar material: "+error);
      auto strict = policy; strict.allow_boundary_contact = false;
      const auto contact = classify_separated_analytic_regions(m,std::vector<AnalyticFaceRegion>{{inside}},
          opposite,Operand::First,strict,&error);
      check(contact && contact->front().membership == Membership::Unresolved,
            "Strict classification accepted curved boundary contact");
      const auto crossed = classify_separated_analytic_regions(m,std::vector<AnalyticFaceRegion>{{crossing}},
          opposite,Operand::First,policy,&error);
      check(crossed && crossed->front().membership == Membership::Unresolved,
            "Convex border proof accepted a tiny real crossing: "+error);
      policy.max_quadric_visits = 1;
      check(!classify_separated_analytic_regions(m,std::vector<AnalyticFaceRegion>{{inside}},
          opposite,Operand::First,policy,&error),"Convex contact proof ignored shared quadric budget");
      const auto loaded = decode(bytes.data(),bytes.size(),&error);
      check(loaded && encode(loaded->model,{}) == bytes && encode(m,{}) == bytes,
            "Convex contact classification mutated native source or failed persistence");
    }
  }
  {
    Model m = spherical_band(true); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (size_t i = 0; i < m.faces.size(); ++i)
      opposite.push_back({m.faces[i].id,i < 2 ? std::optional<SurfaceDomain>(SurfaceDomain{
          {i == 0 ? -.1 : std::numbers::pi-.1,-.5},
          {i == 0 ? std::numbers::pi+.1 : 2*std::numbers::pi+.1,.6}}) : std::nullopt});
    const Id patch = analytic_patch(m,SurfaceKind::Sphere,{1.5,1.5,0},.4,error,
        -3*std::numbers::pi/4,1,std::pair{-.1,.1});
    const std::vector<AnalyticFaceRegion> candidates{{patch,SurfaceDomain{{-.5,-.2},{.5,.2}}}};
    const auto bytes = encode(m,{});
    AnalyticRegionClassificationOptions policy; policy.max_bound_depth = 0; policy.use_plane_bounds = false;
    const auto states = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error);
    check(states && states->front().membership == Membership::Outside,
          "Whole curved/curved support clearance failed: "+error);
    policy.use_quadric_bounds = false;
    const auto coarse = classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error);
    check(coarse && coarse->front().membership == Membership::Unresolved,
          "Curved/curved fixture did not need a quadric proof: "+error);
    policy.use_quadric_bounds = true; policy.max_quadric_visits = 1;
    check(!classify_separated_analytic_regions(m,candidates,opposite,Operand::First,policy,&error),
          "Curved support proof ignored shared quadric quota");
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    check(loaded && encode(loaded->model,{}) == bytes && encode(m,{}) == bytes,
          "Curved support classification changed storage/source");
  }
  for (auto kind : {SurfaceKind::Cylinder,SurfaceKind::Sphere}) {
    Model m = box({3.5,0,0},2); std::string error;
    const auto rotate = [](Vec3 p) { return Vec3{(p.x-p.y)*.5,(p.x+p.y)*.5,p.z}; };
    for (auto &v : m.vertices) v.position = rotate(v.position);
    for (auto &c : m.curves) { c.origin = rotate(c.origin); c.u = rotate(c.u); c.v = rotate(c.v); c.w = rotate(c.w); }
    for (auto &s : m.surfaces) { s.origin = rotate(s.origin); s.u = rotate(s.u); s.v = rotate(s.v); s.w = rotate(s.w); }
    std::vector<AnalyticFaceRegion> opposite; for (const auto &f : m.faces) opposite.push_back({f.id});
    const Id wall = analytic_patch(m,kind,{0,0,2},.4,error,std::numbers::pi/4);
    const std::vector<AnalyticFaceRegion> candidates{{wall,SurfaceDomain{{-.5,-.5},{.5,.5}}}};
    const auto bytes = encode(m,{});
    auto verify = [&](const Model &source) {
      AnalyticRegionClassificationOptions policy;
      policy.max_bound_depth = 0; policy.use_quadric_bounds = false;
      const auto result = classify_separated_analytic_regions(source,candidates,opposite,Operand::First,policy,&error);
      check(result && result->front().membership == Membership::Outside,
            "Strict quadric support proof failed whole face: "+error);
      policy.use_plane_bounds = false;
      const auto coarse = classify_separated_analytic_regions(source,candidates,opposite,Operand::First,policy,&error);
      check(coarse && coarse->front().membership == Membership::Unresolved,
            "Quadric support fixture did not require the new plane bound: "+error);
      policy.use_plane_bounds = true; policy.max_halfspace_visits = 1;
      check(!classify_separated_analytic_regions(source,candidates,opposite,Operand::First,policy,&error),
            "Strict quadric support proof ignored shared quota");
    };
    verify(m);
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    check(loaded && encode(loaded->model,{}) == bytes && encode(m,{}) == bytes,"Quadric support classification mutated storage");
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    for (auto &v : m.vertices) v.position = shear(v.position);
    for (auto &c : m.curves) { c.origin = shear(c.origin); c.u = shear(c.u); c.v = shear(c.v); c.w = shear(c.w); }
    for (auto &s : m.surfaces) { s.origin = shear(s.origin); s.u = shear(s.u); s.v = shear(s.v); s.w = shear(s.w); }
    verify(m);
  }
  {
    Model m = box({0,0,-4},2); std::string error;
    std::vector<AnalyticFaceRegion> opposite;
    for (const auto &f : m.faces) opposite.push_back({f.id});
    Surface s; s.id = m.next_id++; s.kind = SurfaceKind::Cylinder;
    s.u = {1,0,-.5}; s.v = {0,1,0}; s.w = {0,0,1}; m.surfaces.push_back(s);
    const double pi = std::numbers::pi;
    const SurfaceDomain chart{{-.1,-1.1},{pi+.1,1.1}};
    auto patch = [&](int mode) {
      const Curve bottom{0,CurveKind::Conic,{0,0,-1},s.u,s.v};
      const Curve top{0,CurveKind::Conic,{0,0,1},s.u,s.v};
      const Curve cut{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
      const Curve right{0,CurveKind::Line,{-1,std::sin(pi),.5},{0,0,1}};
      const Curve left{0,CurveKind::Line,{1,0,-.5},{0,0,1}};
      const std::array<Curve,4> curves{mode == 1 ? cut : bottom,right,mode == 0 ? cut : top,left};
      const std::array<std::pair<double,double>,4> trims{{{0,pi},
          {mode == 1 ? -.5 : -1,mode == 0 ? -.5 : 1},{pi,0},
          {mode == 0 ? .5 : 1,mode == 1 ? .5 : -1}}};
      std::vector<std::vector<Coedge>> loops(1); Id first = 0,previous = 0;
      for (size_t i = 0; i < curves.size(); ++i) {
        Curve spatial = curves[i]; std::shared_ptr<const Curve> map;
        if (i == 1 || i == 3) {
          // Nonlinear monotone native generator parameterization with exact
          // original endpoints: v(t)=t+k*t*(t-a)*(t-b), including reverse trims.
          const double a = trims[i].first, b = trims[i].second, k = .125;
          spatial.kind = CurveKind::Cubic;
          spatial.u = s.w*(1+k*a*b); spatial.v = s.w*(-k*(a+b)); spatial.w = s.w*k;
          map = std::make_shared<const Curve>(Curve{0,CurveKind::Cubic,
              {i == 1 ? pi : 0,0,0},{0,1+k*a*b,0},{0,-k*(a+b),0},{0,k,0}});
        }
        check(append_curve(m,spatial,trims[i].first,trims[i].second,previous,
                           i == 3 ? first : 0,false,nullptr,&error),error);
        const auto &e = m.edges.back(); if (!first) first = e.vertices[0]; previous = e.vertices[1];
        loops[0].push_back({e.id,false,map});
      }
      FaceRegionOptions options; options.generate_missing_parameter_curves = true;
      const auto result = build_chart_regions(m,s.id,chart,loops,options,&error);
      check(result && result->faces.size() == 1,"Oblique cylinder cut-piece preparation: "+error);
      m = result->model; return result->faces.front();
    };
    const Id lower = patch(0), upper = patch(1), crossing = patch(2);
    const std::vector<AnalyticFaceRegion> candidates{{lower,chart},{upper,chart},{crossing,chart}};
    auto verify = [&](const Model &source) {
      AnalyticRegionClassificationOptions policy; policy.allow_boundary_contact = true;
      const auto states = classify_separated_analytic_regions(source,candidates,opposite,Operand::First,policy,&error);
      check(states && states->size() == 3 && (*states)[0].membership == Membership::Inside &&
            (*states)[1].membership == Membership::Outside && (*states)[2].membership == Membership::Unresolved,
            "Oblique cylinder plane proof lost inside/outside/contact distinction: "+error);
      policy.allow_boundary_contact = false;
      const auto strict = classify_separated_analytic_regions(source,
          std::span<const AnalyticFaceRegion>(candidates.data(),2),opposite,Operand::First,policy,&error);
      check(strict && (*strict)[0].membership == Membership::Unresolved &&
            (*strict)[1].membership == Membership::Unresolved,"Strict mode accepted oblique curved contact");
      policy.allow_boundary_contact = true; policy.max_halfspace_visits = 1;
      check(!classify_separated_analytic_regions(source,candidates,opposite,Operand::First,policy,&error),
            "Oblique cylinder proof ignored halfspace quota");
    };
    std::cerr << "Checking oblique cylinder original frame\n";
    check(validate_source(m,&error),"Original oblique cylinder fixture: "+error);
    const auto bytes = encode(m,{}); verify(m);
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    check(loaded && encode(loaded->model,{}) == bytes && encode(m,{}) == bytes,
          "Oblique cylinder classification mutated source or failed storage");
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    for (auto &v : m.vertices) v.position = shear(v.position);
    for (auto &c : m.curves) { c.origin = shear(c.origin); c.u = shear(c.u); c.v = shear(c.v); c.w = shear(c.w); }
    for (auto &s : m.surfaces) { s.origin = shear(s.origin); s.u = shear(s.u); s.v = shear(s.v); s.w = shear(s.w); }
    // Fitted map tolerances are world distances. This transform's norm is < 4;
    // carry that allowance with each map instead of claiming the old error bound.
    for (auto &f : m.faces) {
      auto scale = [](auto &loop) { for (auto &use : loop) use.parameter_tolerance *= 4; };
      scale(f.outer); for (auto &hole : f.holes) scale(hole);
    }
    std::cerr << "Checking oblique cylinder sheared frame\n";
    check(validate_source(m,&error),"Sheared oblique cylinder fixture: "+error);
    verify(m);
  }
  {
    Model m = box({0,0,-4},2); std::string error;
    std::vector<AnalyticFaceRegion> opposite; for (const auto &f : m.faces) opposite.push_back({f.id});
    const Id lower = analytic_patch(m,SurfaceKind::Sphere,{},.4,error,0,1,std::pair{-.4,0.});
    const Id upper = analytic_patch(m,SurfaceKind::Sphere,{},.4,error,0,1,std::pair{0.,.4});
    const Id crossing = analytic_patch(m,SurfaceKind::Sphere,{},.4,error);
    const SurfaceDomain chart{{-.5,-.5},{.5,.5}};
    const std::vector<AnalyticFaceRegion> candidates{{lower,chart},{upper,chart},{crossing,chart}};
    auto verify = [&](const Model &source) {
      AnalyticRegionClassificationOptions policy; policy.allow_boundary_contact = true;
      const auto states = classify_separated_analytic_regions(source,candidates,opposite,Operand::First,policy,&error);
      check(states && (*states)[0].membership == Membership::Inside && (*states)[1].membership == Membership::Outside &&
            (*states)[2].membership == Membership::Unresolved,"Sphere plane contact/extrema proof failed: "+error);
      policy.allow_boundary_contact = false;
      const auto strict = classify_separated_analytic_regions(source,
          std::span<const AnalyticFaceRegion>(candidates.data(),2),opposite,Operand::First,policy,&error);
      check(strict && (*strict)[0].membership == Membership::Unresolved && (*strict)[1].membership == Membership::Unresolved,
            "Strict mode accepted spherical plane contact");
      policy.allow_boundary_contact = true; policy.max_halfspace_visits = 1;
      check(!classify_separated_analytic_regions(source,candidates,opposite,Operand::First,policy,&error),
            "Sphere extrema proof ignored shared predicate quota");
    };
    const auto bytes = encode(m,{}); verify(m);
    const auto loaded = decode(bytes.data(),bytes.size(),&error);
    check(loaded && encode(loaded->model,{}) == bytes && encode(m,{}) == bytes,"Sphere contact changed storage/source");
    const auto shear = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z}; };
    for (auto &v : m.vertices) v.position = shear(v.position);
    for (auto &c : m.curves) { c.origin = shear(c.origin); c.u = shear(c.u); c.v = shear(c.v); c.w = shear(c.w); }
    for (auto &s : m.surfaces) { s.origin = shear(s.origin); s.u = shear(s.u); s.v = shear(s.v); s.w = shear(s.w); }
    verify(m);
  }
  {
    auto add_band = [&](Model &m,Vec3 offset,double scale) {
      auto band = spherical_band(true);
      for (auto &v : band.vertices) v.position = v.position*scale+offset;
      for (auto &c : band.curves) { c.origin = c.origin*scale+offset; c.u = c.u*scale; c.v = c.v*scale; c.w = c.w*scale; }
      for (auto &s : band.surfaces) { s.origin = s.origin*scale+offset; s.u = s.u*scale; s.v = s.v*scale; s.w = s.w*scale; }
      const auto ids = append(m,band); std::vector<AnalyticFaceRegion> requests;
      const double pi = std::numbers::pi;
      for (size_t i = 0; i < ids.size(); ++i)
        requests.push_back({ids[i],i < 2 ? std::optional<SurfaceDomain>(SurfaceDomain{
            {i == 0 ? -.1 : pi-.1,-.5},{i == 0 ? pi+.1 : 2*pi+.1,.6}}) : std::nullopt});
      return requests;
    };
    for (bool nested : {false,true}) {
      Model m; std::string error;
      const auto first = add_band(m,nested ? Vec3{} : Vec3{-3,0,0},1);
      const auto second = add_band(m,nested ? Vec3{} : Vec3{3,0,0},nested ? .25 : 1);
      const auto bytes = encode(m,{});
      if (!nested) {
        const auto automatic = build_analytic_operand_graph(m,first,second,{},&error);
        check(automatic && automatic->cuts.empty() && automatic->vertices.empty() &&
              encode(automatic->model,{}) == bytes,
              "Checked curved operand separation failed automatic pair exclusion: "+error);
        const auto reversed = build_analytic_operand_graph(m,second,first,{},&error);
        check(reversed && encode(reversed->model,{}) == bytes,"Curved separation changed with operand order");
        auto missing_maps = m;
        for (auto &f : missing_maps.faces) if (f.id == first[0].face) f.outer.front().parameter_curve.reset();
        check(!build_analytic_operand_graph(missing_maps,first,second,{},&error),
              "Separated bounds bypassed missing curved map verification");
        PlanarQuadricBatchOptions no_work; no_work.max_map_visits = 0;
        check(!build_analytic_operand_graph(m,first,second,no_work,&error),
              "All-separated pairs bypassed an invalid work policy");
        Model diagonal_model;
        const auto diagonal_a = add_band(diagonal_model,{},1);
        const auto diagonal_b = add_band(diagonal_model,{1.5,1.5,0},1);
        const std::vector<AnalyticFaceRegion> upper{diagonal_a[0]}, lower{diagonal_b[1]};
        const auto diagonal_bytes = encode(diagonal_model,{});
        const auto diagonal_clear = build_analytic_operand_graph(diagonal_model,upper,lower,{},&error);
        check(diagonal_clear && diagonal_clear->cuts.empty() && encode(diagonal_clear->model,{}) == diagonal_bytes,
              "Exact diagonal support gap failed after overlapping face boxes: "+error);
        Model touching_model;
        const auto touching_a = add_band(touching_model,{},1);
        const auto touching_b = add_band(touching_model,{2,0,0},1);
        const std::vector<AnalyticFaceRegion> touching_first{touching_a[0]}, touching_second{touching_b[1]};
        error.clear();
        const auto touching = build_analytic_operand_graph(
            touching_model, touching_first, touching_second, {}, &error);
        check(!touching && !error.empty(),
              "Tangent curved support contact was discarded as separation: "+error);
      }
      IntersectionGraphResult uncut; uncut.model = m;
      const auto complete = prepare_analytic_operand_regions(uncut,first,second,{},&error);
      check(complete && complete->partition.regions.offsets == std::vector<size_t>{0} &&
            complete->operand_shells[0].size() == 1 && complete->operand_shells[1].size() == 1,
            "Uncut curved operand ownership failed: "+error);
      for (size_t i = 0; i < 2; ++i) {
        const auto &expected = i == 0 ? first : second;
        check(complete->operands[i].size() == expected.size(),"Uncut operand lost a face");
        for (size_t j = 0; j < expected.size(); ++j) {
          const auto &piece = complete->operands[i][j];
          check(piece.region.face == expected[j].face && piece.source == expected[j].face &&
                bool(piece.region.domain) == bool(expected[j].domain),"Uncut operand lost identity/chart");
        }
      }
      for (auto operation : {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
        const auto result = boolean_separated_analytic_face_groups(m,first,second,operation,{},&error);
        check(bool(result),"Closed separated curved Boolean failed: "+error);
        if (!nested && operation == BooleanOperation::Union) {
          const auto automatic = boolean_analytic_face_groups(m,first,second,operation,{},&error);
          check(automatic && encode(automatic->model,{}) == encode(result->model,{}),
                "Automatic curved operand separation changed closed union assembly: "+error);
        }
        const auto graph_result = boolean_analytic_cut_graph(uncut,first,second,operation,{},&error);
        check(graph_result && encode(graph_result->model,{}) == encode(result->model,{}),
              "Uncut graph Boolean diverged from separated native Boolean: "+error);
        const bool intersection = operation == BooleanOperation::Intersect;
        const size_t faces = nested ? (operation == BooleanOperation::Subtract ? 8 : 4) :
                                     (intersection ? 0 : operation == BooleanOperation::Union ? 8 : 4);
        const size_t shells = !faces ? 0 : faces/4;
        check(result->model.faces.size() == faces && result->shells.size() == shells,
              "Separated curved Boolean lost empty, nested, cavity or disconnected shell behavior");
        for (const auto &c : result->model.curves)
          check(c.kind == CurveKind::Conic,"Separated curved Boolean replaced an analytic source curve");
        for (const auto &f : result->model.faces) {
          const auto *original = face(m,f.id);
          check(original && f.surface == original->surface && f.outer.size() == original->outer.size(),
                "Separated curved Boolean replaced native face/support identities");
          for (size_t i = 0; i < f.outer.size(); ++i)
            check(f.outer[i].edge == original->outer[i].edge &&
                  f.outer[i].parameter_curve == original->outer[i].parameter_curve,
                  "Separated curved Boolean rebuilt a native edge or parameter map");
        }
        const auto stored = encode(result->model,{});
        const auto loaded = decode(stored.data(),stored.size(),&error);
        check(loaded && encode(loaded->model,{}) == stored,"Separated curved Boolean failed storage round trip");
        if (faces) {
          const auto center = classify_body_point(result->model,nested ? Vec3{} : Vec3{-3,0,0},{},&error);
          const auto other = classify_body_point(result->model,nested ? Vec3{.5,0,0} : Vec3{3,0,0},{},&error);
          const auto center_expected = nested && operation == BooleanOperation::Subtract ?
              PointClassification::Outside : PointClassification::Inside;
          const auto other_expected = nested ? (intersection ? PointClassification::Outside : PointClassification::Inside) :
              (operation == BooleanOperation::Union ? PointClassification::Inside : PointClassification::Outside);
          check(center && other && *center == center_expected && *other == other_expected,
                "Assembled curved Boolean has incorrect solid/cavity membership: "+error);
        }
      }
      auto open = first; open.pop_back();
      check(!boolean_separated_analytic_face_groups(m,open,second,BooleanOperation::Union,{},&error),
            "Separated curved Boolean accepted an open operand");
      auto missing = first; missing.front().domain.reset();
      check(!boolean_separated_analytic_face_groups(m,missing,second,BooleanOperation::Union,{},&error),
            "Separated curved Boolean accepted a missing chart");
      check(!boolean_separated_analytic_face_groups(m,first,first,BooleanOperation::Union,{},&error),
            "Separated curved Boolean accepted shared face ownership");
      SeparatedAnalyticBooleanOptions policy; policy.classification.allow_boundary_contact = true;
      check(!boolean_separated_analytic_face_groups(m,first,second,BooleanOperation::Union,policy,&error),
            "No-cut Boolean allowed unsupported contact ownership");
      policy = {}; policy.classification.max_quadric_visits = 1;
      if (nested) check(!boolean_separated_analytic_face_groups(m,first,second,BooleanOperation::Union,policy,&error),
                        "Separated curved Boolean published partial work after predicate exhaustion");
      check(encode(m,{}) == bytes,"Separated curved Boolean modified its input model");
    }
    Model crossing; std::string error;
    const auto first = add_band(crossing,{},1), second = add_band(crossing,{.5,0,0},1);
    const auto bytes = encode(crossing,{});
    check(!boolean_separated_analytic_face_groups(crossing,first,second,BooleanOperation::Union,{},&error),
          "Separated curved Boolean guessed through intersecting operands");
    check(encode(crossing,{}) == bytes,"Unresolved curved Boolean published partial source changes");
    Model touching;
    const auto touching_first = add_band(touching,{},1), touching_second = add_band(touching,{2,0,0},1);
    check(!boolean_separated_analytic_face_groups(touching,touching_first,touching_second,BooleanOperation::Union,{},&error),
          "Strict separated Boolean guessed ownership at a tangent curved contact");
  }
  Model source;
  const auto outer = append(source,box({},2));
  const auto inner = append(source,box({0,0,1},1));
  std::string error;
  for (Face &f : source.faces) {
    for (Coedge &use : f.outer) {
      const auto uv = planar_parameter_curve(source,use.edge,f.surface,1e-9,&error);
      check(bool(uv),error);
      use.parameter_curve = std::make_shared<const Curve>(*uv);
    }
  }
  const auto original = encode(source,{});
  // Whole-region membership follows directly from the strict, independently
  // known containment of these boxes. No witness-point inference is made.
  std::vector<ClassifiedFaceRegion> regions;
  for (Id id : outer) regions.push_back({id,Operand::First,Membership::Outside});
  for (Id id : inner) regions.push_back({id,Operand::Second,Membership::Inside});
  for (BooleanOperation operation : {BooleanOperation::Union,BooleanOperation::Intersect,
                                      BooleanOperation::Subtract}) {
    const auto result = select_boolean_face_regions(source,regions,operation,&error);
    check(bool(result),error);
    const bool subtract = operation == BooleanOperation::Subtract;
    const double expected = operation == BooleanOperation::Union ? 64 : subtract ? 56 : 8;
    check(std::abs(volume(result->model)-expected) < 1e-10,
          "Contained-body selection has wrong signed volume or cavity orientation");
    check(result->kept.size() == (subtract ? 12 : 6) &&
          result->reversed.size() == (subtract ? 6 : 0),"Selection lost operand faces");
    std::map<Id,std::pair<int,int>> uses;
    for (const Face &f : result->model.faces) {
      const Face *before = face(source,f.id);
      check(before && before->surface == f.surface && before->group == f.group &&
            before->outer.size() == f.outer.size(),"Selection changed native face metadata");
      for (size_t i = 0; i < f.outer.size(); ++i) {
        const Coedge &use = f.outer[i];
        check(use.edge == before->outer[i].edge && use.reversed == before->outer[i].reversed &&
              use.parameter_curve == before->outer[i].parameter_curve,
              "Selection replaced native edge/UV incidences");
        ++uses[use.edge].first;
        uses[use.edge].second += f.orientation*(use.reversed ? -1 : 1);
      }
    }
    for (const auto &[id,count] : uses)
      check(count.first == 2 && count.second == 0,"Selected closed fixture has invalid shell edge incidence");
    check(result->model.edges.size() == source.edges.size() &&
          result->model.curves.size() == source.curves.size(),"Selection replaced source geometry");
    const auto center = classify_body_point(result->model,{0,0,2},{},&error);
    const auto wall = classify_body_point(result->model,{1.5,0,2},{},&error);
    check(bool(center) && bool(wall),error);
    check(*center == (subtract ? PointClassification::Outside : PointClassification::Inside) &&
          *wall == (operation == BooleanOperation::Intersect ? PointClassification::Outside :
                                                              PointClassification::Inside),
          "Selected contained/cavity fixture has wrong material membership");
    const auto assembled = assemble_native_faces(result->model,result->kept,true,&error);
    check(bool(assembled),error);
    check(assembled->shells.size() == (subtract ? 2 : 1) &&
          std::abs(volume(assembled->model)-expected) < 1e-10,
          "Native shared-ID assembly lost a shell, cavity orientation or volume");
    check(assembled->model.edges.size() == uses.size(),"Unused edges survived native assembly");
    for (const Face &f : assembled->model.faces) {
      const Face *before = face(result->model,f.id);
      for (size_t i = 0; i < f.outer.size(); ++i)
        check(f.outer[i].parameter_curve == before->outer[i].parameter_curve,
              "Native assembly dropped a face's UV payload");
    }
    const auto measured = measure_native_shell_volumes(assembled->model,result->kept,0,&error);
    check(bool(measured) && measured->size() == (subtract ? 2 : 1),error);
    double measured_total = 0;
    size_t negative_shells = 0;
    for (const auto &shell : *measured) {
      measured_total += shell.signed_volume;
      check(shell.numerical_allowance >= 0 && shell.sign != ShellVolumeSign::Unresolved,
            "Ordinary closed box volume could not resolve its orientation");
      negative_shells += shell.sign == ShellVolumeSign::Negative;
    }
    check(std::abs(measured_total-expected) < 1e-10 && negative_shells == (subtract ? 1 : 0),
          "Native shell measurement lost signed cavity volume");
    const auto coarse = measure_native_shell_volumes(assembled->model,result->kept,1000,&error);
    check(bool(coarse),error);
    for (const auto &shell : *coarse)
      check(shell.sign == ShellVolumeSign::Unresolved,"Explicit volume tolerance was ignored");
    const auto assembled_bytes = encode(assembled->model,{});
    const auto assembled_reload = decode(assembled_bytes.data(),assembled_bytes.size(),&error);
    check(bool(assembled_reload) && encode(assembled_reload->model,{}) == assembled_bytes,
          "Native assembly failed persistent storage");
    const auto bytes = encode(result->model,{});
    const auto reload = decode(bytes.data(),bytes.size(),&error);
    check(bool(reload) && encode(reload->model,{}) == bytes,"Selected native source failed reload");
  }
  // Disjoint operands keep both shells for union, only first for subtraction,
  // and intentionally produce no faces for intersection.
  // Exercise this rule on independently disjoint fixture geometry as well.
  Model disjoint;
  const auto left = append(disjoint,box({-4,0,0}));
  const auto right = append(disjoint,box({4,0,0}));
  std::vector<ClassifiedFaceRegion> disjoint_labels;
  for (Id id : left) disjoint_labels.push_back({id,Operand::First,Membership::Outside});
  for (Id id : right) disjoint_labels.push_back({id,Operand::Second,Membership::Outside});
  for (BooleanOperation operation : {BooleanOperation::Union,BooleanOperation::Subtract,
                                      BooleanOperation::Intersect}) {
    const auto result = select_boolean_face_regions(disjoint,disjoint_labels,operation,&error);
    check(bool(result),error);
    const double expected = operation == BooleanOperation::Union ? 16 :
                            operation == BooleanOperation::Subtract ? 8 : 0;
    check(std::abs(volume(result->model)-expected) < 1e-10,"Disjoint selection rule failed");
    check(operation != BooleanOperation::Intersect || result->model.faces.empty(),
          "Empty intersection was not represented intentionally");
  }
  std::vector<Id> disjoint_faces = left;
  disjoint_faces.insert(disjoint_faces.end(),right.begin(),right.end());
  const auto disconnected = assemble_native_faces(disjoint,disjoint_faces,true,&error);
  check(bool(disconnected) && disconnected->shells.size() == 2,error);
  const auto empty_assembly = assemble_native_faces(source,{},true,&error);
  check(bool(empty_assembly) && empty_assembly->model.faces.empty() &&
        empty_assembly->model.edges.empty() && empty_assembly->model.curves.empty() &&
        empty_assembly->model.vertices.empty() && empty_assembly->model.surfaces.empty(),
        "Empty native assembly retained unused geometry");
  const std::vector<Id> one_face{outer[0]};
  check(!assemble_native_faces(source,one_face,true),"Closed mode accepted a single open face");
  check(bool(assemble_native_faces(source,one_face,false)),"Open mode rejected a manifold patch");
  auto inconsistent = source;
  inconsistent.faces[0].orientation *= -1;
  check(!assemble_native_faces(inconsistent,outer,true),"Same-direction edge pairs passed native assembly");
  auto triple = source;
  Face duplicate = *face(triple,outer[0]); duplicate.id = triple.next_id++;
  triple.faces.push_back(duplicate);
  auto triple_ids = outer; triple_ids.push_back(duplicate.id);
  check(!assemble_native_faces(triple,triple_ids,true),"Three face uses of an edge were accepted");
  Model touching;
  auto touching_faces = append(touching,box({}));
  const auto other_touching = append(touching,box({2,2,2}));
  touching_faces.insert(touching_faces.end(),other_touching.begin(),other_touching.end());
  // Equal coordinates alone do not authorize a topology weld.
  const auto separate_ids = assemble_native_faces(touching,touching_faces,true,&error);
  check(bool(separate_ids) && separate_ids->shells.size() == 2,error);
  std::vector<Id> contact;
  for (const Vertex &v : touching.vertices)
    if (v.position == Vec3{1,1,2}) contact.push_back(v.id);
  check(contact.size() == 2,"Vertex-contact fixture failed");
  for (Edge &e : touching.edges)
    for (Id &id : e.vertices) if (id == contact[1]) id = contact[0];
  std::erase_if(touching.vertices,[&](const Vertex &v) { return v.id == contact[1]; });
  check(validate_source(touching,&error),error);
  check(!assemble_native_faces(touching,touching_faces,true),
        "Disconnected corner fans at a shared native vertex passed closed assembly");
  const auto separated_contact = detail::assemble_complete_boolean_faces(
      touching, touching_faces, &error);
  check(separated_contact && separated_contact->shells.size() == 2 &&
            std::count_if(separated_contact->model.vertices.begin(),
                          separated_contact->model.vertices.end(),
                          [](const Vertex &v) { return v.position == Vec3{1, 1, 2}; }) == 2,
        "Exact point contact between independently closed shells was not separated: " + error);
  auto near_contact = touching;
  for (Vertex &v : near_contact.vertices) {
    if (v.id == contact[0]) v.position.z = std::nextafter(v.position.z, INFINITY);
  }
  check(validate_source(near_contact, &error), "Inexact contact fixture is invalid: " + error);
  const auto unresolved_contact = detail::assemble_complete_boolean_faces(
      near_contact, touching_faces, &error);
  check(!unresolved_contact && error.find("exact original edge endpoints") != std::string::npos,
        "Rounded shell contact was accepted as exact: " + error);
  // A closed conic cylinder exercises seam occurrences and closed edge endpoints.
  Model round_wire;
  Selection round_selection;
  const auto round_curve = circle({}, {1,0,0},{0,0,1});
  check(bool(round_curve),"Closed conic fixture failed");
  check(append_curve(round_wire,*round_curve,0,2*std::numbers::pi,0,0,true,
                     &round_selection,&error),error);
  const auto round_profile = prepare_profile(round_wire,round_selection,&error);
  check(bool(round_profile),error);
  const auto round_body = extrude(*round_profile,2,&error);
  check(bool(round_body),error);
  std::vector<Id> round_faces;
  for (const Face &f : round_body->model.faces) round_faces.push_back(f.id);
  const auto round_assembly = assemble_native_faces(round_body->model,round_faces,true,&error);
  check(bool(round_assembly) && round_assembly->shells.size() == 1,"Conic seam assembly: "+error);
  check(!measure_native_shell_volumes(round_body->model,round_faces,0,&error),
        "Curved shell surfaces silently used an unsupported volume formula");
  // A closed cylinder with already partitioned periodic charts and an actual
  // weighted spline meridian exercises the general curved trim/body query path.
  const auto charted = boolean_partition_periodic_faces(round_body->model,&error);
  check(bool(charted),error);
  Model spline_cylinder = *charted;
  Id meridian = 0;
  for (Face &f : spline_cylinder.faces) {
    const Surface &s = *surface(spline_cylinder,f.surface);
    if (s.kind != SurfaceKind::Cylinder) continue;
    const double determinant = dot(s.u,cross(s.v,s.w));
    const Vec3 row_x = cross(s.v,s.w)/determinant;
    const Vec3 row_y = cross(s.w,s.u)/determinant;
    const Vec3 row_z = cross(s.u,s.v)/determinant;
    double angle_low = 1e100, angle_high = -1e100;
    for (const Coedge &use : f.outer) {
      const Edge &e = *edge(spline_cylinder,use.edge);
      if (curve(spline_cylinder,e.curve)->kind == CurveKind::Conic) {
        angle_low = std::min({angle_low,e.start,e.end});
        angle_high = std::max({angle_high,e.start,e.end});
      }
    }
    const double angle_center = (angle_low+angle_high)/2;
    for (Coedge &use : f.outer) {
      const Edge &e = *edge(spline_cylinder,use.edge);
      const Curve &c = *curve(spline_cylinder,e.curve);
      Curve uv;
      if (c.kind == CurveKind::Conic)
        uv = {0,CurveKind::Line,{0,dot(c.origin-s.origin,row_z),0},{1,0,0}};
      else {
        double angle = std::atan2(dot(c.origin-s.origin,row_y),dot(c.origin-s.origin,row_x));
        angle += 2*std::numbers::pi*std::round((angle_center-angle)/(2*std::numbers::pi));
        uv = {0,CurveKind::Line,{angle,dot(c.origin-s.origin,row_z),0},
                               {0,dot(c.u,row_z),0}};
        if (!meridian) meridian = e.id;
      }
      use.parameter_curve = std::make_shared<const Curve>(uv);
    }
  }
  check(meridian != 0,"No cylindrical chart meridian found");
  const Edge &meridian_edge = *edge(spline_cylinder,meridian);
  const Curve meridian_curve = *curve(spline_cylinder,meridian_edge.curve);
  const auto meridian_spline = bspline_curve({2,{0,0,0,1,1,1},
      {evaluate(meridian_curve,0),evaluate(meridian_curve,.5),evaluate(meridian_curve,1)},{1,.7,1}});
  check(bool(meridian_spline),"Closed cylinder spline fixture failed");
  for (Curve &c : spline_cylinder.curves)
    if (c.id == meridian_edge.curve) { const Id id = c.id; c = *meridian_spline; c.id = id; }
  for (Face &f : spline_cylinder.faces)
    for (Coedge &use : f.outer)
      if (use.edge == meridian) {
        const Curve uv = *use.parameter_curve;
        const auto parameter = bspline_curve({2,{0,0,0,1,1,1},
            {evaluate(uv,0),evaluate(uv,.5),evaluate(uv,1)},{1,.7,1}});
        check(bool(parameter),"Closed cylinder parameter fixture failed");
        use.parameter_curve = std::make_shared<const Curve>(*parameter);
      }
  check(validate_source(spline_cylinder,&error),"Closed cylinder source: "+error);
  std::vector<Id> spline_cylinder_faces;
  for (const Face &f : spline_cylinder.faces) spline_cylinder_faces.push_back(f.id);
  const std::vector<Vec3> cylinder_queries{{.3,.2,.7},{.3,-.7,.7},{1.3,.2,.7},{.3,.2,3}};
  const auto cylinder_states = classify_body_points(spline_cylinder,spline_cylinder_faces,
                                                    cylinder_queries,{},&error);
  check(bool(cylinder_states) && *cylinder_states == std::vector<PointClassification>{
      PointClassification::Inside,PointClassification::Inside,PointClassification::Outside,
      PointClassification::Outside},
      "Closed spline-bordered cylinder point classification failed: "+error);
  // A native spline trim can also close a body. Its support stays a spline and
  // its per-face UV occurrences survive assembly; no legacy display gate is used.
  Model spline_body = source;
  const Id spline_edge_id = face(source,outer[0])->outer[0].edge;
  const Edge &spline_edge = *edge(source,spline_edge_id);
  check(spline_edge.start == 0 && spline_edge.end == 1,"Spline edge fixture domain changed");
  const Curve &line_support = *curve(source,spline_edge.curve);
  const auto spline_support = bspline_curve({1,{0,0,.4,1,1},
      {evaluate(line_support,0),evaluate(line_support,.5),evaluate(line_support,1)},{.2,5,.5}});
  check(bool(spline_support),"Native spline body fixture failed");
  for (Curve &c : spline_body.curves)
    if (c.id == spline_edge.curve) { const Id id = c.id; c = *spline_support; c.id = id; }
  for (Face &f : spline_body.faces)
    for (Coedge &use : f.outer)
      if (use.edge == spline_edge_id) {
        const auto uv = planar_parameter_curve(*curve(spline_body,spline_edge.curve),spline_edge,
                                                  *surface(spline_body,f.surface),1e-9,&error);
        check(bool(uv),error); use.parameter_curve = std::make_shared<const Curve>(*uv);
      }
  check(validate_source(spline_body,&error),"Spline source: "+error);
  const auto spline_assembly = assemble_native_faces(spline_body,outer,true,&error);
  check(bool(spline_assembly) && spline_assembly->shells.size() == 1,error);
  check(curve(spline_assembly->model,spline_edge.curve)->spline == spline_support->spline,
        "Closed assembly replaced its immutable spline payload");
  const std::vector<Vec3> general_queries{{0,0,2},{3,0,2},{0,0,5}};
  const auto spline_states = classify_body_points(spline_body,outer,general_queries,{},&error);
  check(bool(spline_states) && *spline_states == std::vector<PointClassification>{
      PointClassification::Inside,PointClassification::Outside,PointClassification::Outside},
      "Spline-bordered closed body classification failed: "+error);
  Model projected_spline_body = spline_body;
  for (Face &f : projected_spline_body.faces)
    for (Coedge &use : f.outer) use.parameter_curve.reset();
  const auto projected_states = classify_body_points(projected_spline_body,outer,general_queries,{},&error);
  check(bool(projected_states) && *projected_states == *spline_states,
        "Unparameterized planar spline borders could not derive native UV curves: "+error);
  auto bad_spline_body = spline_body;
  for (Face &f : bad_spline_body.faces)
    for (Coedge &use : f.outer)
      if (use.edge == spline_edge_id) {
        auto uv = std::make_shared<Curve>(*use.parameter_curve);
        auto data = std::make_shared<RationalBSplineCurve>(*uv->spline);
        data->poles[0].x += .1; uv->spline = data; use.parameter_curve = uv;
      }
  check(!classify_body_points(bad_spline_body,outer,general_queries),
        "Mismatched native spline UV data returned partial body point states");
  const auto spline_contact = classify_body_point(spline_body,outer,evaluate(line_support,.5),{},&error);
  check(bool(spline_contact) && *spline_contact == PointClassification::Uncertain,
        "General spline border contact was silently resolved: "+error);
  const auto spline_volume = measure_native_shell_volumes(spline_body,outer,0,&error);
  check(bool(spline_volume) && spline_volume->size() == 1 &&
        std::abs((*spline_volume)[0].signed_volume-64) < 1e-10,error);
  Model cubic_body = spline_body;
  const Vec3 start = evaluate(line_support,0), delta = evaluate(line_support,1)-start;
  for (Curve &c : cubic_body.curves)
    if (c.id == spline_edge.curve) c = {c.id,CurveKind::Cubic,start,delta*.5,{},delta*.5};
  for (Face &f : cubic_body.faces)
    for (Coedge &use : f.outer)
      if (use.edge == spline_edge_id) {
        const auto uv = planar_parameter_curve(*curve(cubic_body,spline_edge.curve),spline_edge,
                                                *surface(cubic_body,f.surface),1e-9,&error);
        check(bool(uv),error); use.parameter_curve = std::make_shared<const Curve>(*uv);
      }
  for (Edge &e : cubic_body.edges)
    if (e.id == spline_edge_id) { std::swap(e.start,e.end); std::swap(e.vertices[0],e.vertices[1]); }
  for (Face &f : cubic_body.faces)
    for (Coedge &use : f.outer) if (use.edge == spline_edge_id) use.reversed = !use.reversed;
  const auto cubic_states = classify_body_points(cubic_body,outer,general_queries,{},&error);
  check(bool(cubic_states) && *cubic_states == *spline_states,
        "Descending cubic native borders changed body membership: "+error);
  const auto cubic_volume = measure_native_shell_volumes(cubic_body,outer,0,&error);
  check(bool(cubic_volume) && std::abs((*cubic_volume)[0].signed_volume-64) < 1e-10,
        "Descending cubic trim changed shell volume: "+error);
  Model translated = source;
  const Vec3 shift{1e8,-2e8,3e8};
  for (Vertex &v : translated.vertices) v.position = v.position+shift;
  for (Curve &c : translated.curves) c.origin = c.origin+shift;
  for (Surface &s : translated.surfaces) s.origin = s.origin+shift;
  const auto translated_volume = measure_native_shell_volumes(translated,outer,0,&error);
  check(bool(translated_volume) && std::abs((*translated_volume)[0].signed_volume-64) < 1e-10,
        "Large world origin changed local-reference volume: "+error);
  Model inverted = source;
  for (Face &f : inverted.faces) f.orientation = -f.orientation;
  const auto inverted_volume = measure_native_shell_volumes(inverted,outer,0,&error);
  check(bool(inverted_volume) && (*inverted_volume)[0].sign == ShellVolumeSign::Negative &&
        std::abs((*inverted_volume)[0].signed_volume+64) < 1e-10,error);
  const auto no_volume = measure_native_shell_volumes(source,{},0,&error);
  check(bool(no_volume) && no_volume->empty(),"Empty shell measurement failed");
  check(!measure_native_shell_volumes(source,one_face,0),"Open face received a closed shell volume");
  check(!measure_native_shell_volumes(source,outer,-1),"Negative volume tolerance accepted");
  Model curved_cap = source;
  const Face &cap = *face(source,outer[0]);
  const Surface &cap_surface = *surface(source,cap.surface);
  Vec3 center;
  for (const Coedge &use : cap.outer)
    center = center+vertex(source,edge(source,use.edge)->vertices[use.reversed ? 1 : 0])->position/
                     double(cap.outer.size());
  const Vec3 cap_normal = cross(cap_surface.u,cap_surface.v)/length(cross(cap_surface.u,cap_surface.v));
  const auto cap_circle = circle(center,center+cap_surface.u*(.2/length(cap_surface.u)),cap_normal);
  check(bool(cap_circle),"Planar conic volume fixture failed");
  check(append_curve(curved_cap,*cap_circle,0,2*std::numbers::pi,0,0,true,nullptr,&error),error);
  const std::vector<Coedge> cap_cuts{{curved_cap.edges.back().id,false}};
  const auto cap_pieces = split_face_regions(curved_cap,cap.id,cap_cuts,std::nullopt,{},&error);
  check(bool(cap_pieces) && cap_pieces->faces.size() == 2,error);
  auto cap_faces = outer;
  std::erase(cap_faces,cap.id);
  cap_faces.insert(cap_faces.end(),cap_pieces->faces.begin(),cap_pieces->faces.end());
  const auto conic_volume = measure_native_shell_volumes(cap_pieces->model,cap_faces,0,&error);
  check(bool(conic_volume) && std::abs((*conic_volume)[0].signed_volume-64) < 1e-10,
        "Native conic border integral changed planar shell volume: "+error);
  Model flat_shell = source;
  Face opposing = cap; opposing.id = flat_shell.next_id++; opposing.orientation *= -1; opposing.group = 0;
  flat_shell.faces.push_back(opposing);
  const std::vector<Id> flat_faces{cap.id,opposing.id};
  const auto flat_volume = measure_native_shell_volumes(flat_shell,flat_faces,0,&error);
  check(bool(flat_volume) && (*flat_volume)[0].sign == ShellVolumeSign::Unresolved &&
        std::abs((*flat_volume)[0].signed_volume) <= (*flat_volume)[0].numerical_allowance,
        "Topologically closed zero-thickness shell received a resolved volume sign");
  Model tiny;
  const auto tiny_faces = append(tiny,box({},1e-6));
  const auto tiny_volume = measure_native_shell_volumes(tiny,tiny_faces,0,&error);
  check(bool(tiny_volume) && std::abs((*tiny_volume)[0].signed_volume-8e-18) < 1e-30 &&
        (*tiny_volume)[0].sign == ShellVolumeSign::Positive,
        "Small supported shell volume was lost to a unit-sized arithmetic floor: "+error);
  const Model band = spherical_band();
  std::vector<Id> band_faces;
  for (const Face &f : band.faces) band_faces.push_back(f.id);
  const auto band_assembly = assemble_native_faces(band,band_faces,true,&error);
  check(bool(band_assembly) && band_assembly->shells.size() == 1,error);
  const Surface &band_support = band.surfaces[0];
  auto band_world = [&](Vec3 q) {
    return band_support.origin+band_support.u*q.x+band_support.v*q.y+band_support.w*q.z;
  };
  std::vector<Vec3> band_queries;
  for (Vec3 q : std::vector<Vec3>{{0,0,0},{.2,.1,.1},{.2,-.7,0},{1.3,.2,0},{0,0,.8},{0,0,-.8}})
    band_queries.push_back(band_world(q));
  const std::vector<PointClassification> expected_band{
      PointClassification::Inside,PointClassification::Inside,PointClassification::Inside,
      PointClassification::Outside,PointClassification::Outside,PointClassification::Outside};
  const auto band_states = classify_body_points(band,band_faces,band_queries,{},&error);
  check(bool(band_states) && *band_states == expected_band,
        "Affine spherical-band body classification failed: "+error);
  const Vec3 skin = band_world({std::cos(.7),std::sin(.7),0});
  const auto skin_state = classify_body_point(band,band_faces,skin,{},&error);
  check(bool(skin_state) && (*skin_state == PointClassification::Boundary ||
                             *skin_state == PointClassification::Uncertain),
        "Spherical support contact was falsely classified as definite material/void: "+error);
  const auto band_bytes = encode(band,{});
  const auto loaded_band = decode(band_bytes.data(),band_bytes.size(),&error);
  check(bool(loaded_band),error);
  const auto loaded_states = classify_body_points(loaded_band->model,band_faces,band_queries,{},&error);
  check(bool(loaded_states) && *loaded_states == expected_band,"Spherical point states changed after reload");
  check(encode(band,{}) == band_bytes,"Spherical point classification mutated its input");
  auto repeated = outer; repeated.push_back(outer[0]);
  check(!assemble_native_faces(source,repeated,true),"Repeated native assembly face accepted");
  check(!assemble_native_faces(source,std::vector<Id>{999999},false),"Missing native assembly face accepted");
  std::vector<Id> oversized_faces(131073);
  check(!assemble_native_faces(source,oversized_faces,false),"Native assembly face budget ignored");
  auto grouped = source;
  for (Face &f : grouped.faces)
    if (std::find(outer.begin(),outer.end(),f.id) != outer.end()) f.group = outer[0];
  const auto regrouped = assemble_native_faces(grouped,std::vector<Id>{outer[1]},false,&error);
  check(bool(regrouped) && regrouped->model.faces[0].group == outer[1],
        "Assembly did not rebase a discarded logical patch anchor: "+error);
  const std::vector<ClassifiedFaceRegion> one_grouped{
      {outer[1],Operand::First,Membership::Outside}};
  const auto selected_group = select_boolean_face_regions(grouped,one_grouped,BooleanOperation::Union,&error);
  check(bool(selected_group) && selected_group->model.faces[0].group == outer[1],
        "Selection did not rebase a discarded logical patch anchor: "+error);
  for (Membership unresolved : {Membership::Boundary,Membership::Unresolved}) {
    auto wrong = regions; wrong.back().membership = unresolved;
    check(!select_boolean_face_regions(source,wrong,BooleanOperation::Union),
          "Later unresolved/coincident region returned partial selected faces");
  }
  auto wrong = regions; wrong.back().face = wrong.front().face;
  check(!select_boolean_face_regions(source,wrong,BooleanOperation::Union),"Repeated candidate accepted");
  wrong = regions; wrong.back().face = 999999;
  check(!select_boolean_face_regions(source,wrong,BooleanOperation::Union),"Missing candidate accepted");
  wrong = regions; wrong.back().operand = Operand(99);
  check(!select_boolean_face_regions(source,wrong,BooleanOperation::Union),"Invalid operand accepted");
  check(!select_boolean_face_regions(source,regions,BooleanOperation(99)),"Invalid operation accepted");
  const auto empty = select_boolean_face_regions(source,{},BooleanOperation::Union);
  check(bool(empty) && empty->model.faces.empty(),"Empty candidate selection failed");
  std::vector<ClassifiedFaceRegion> oversized(131073);
  check(!select_boolean_face_regions(source,oversized,BooleanOperation::Union),"Selection budget ignored");
  check(encode(source,{}) == original,"Selection mutated immutable source");
  std::cout << "Native Boolean face selection tests passed\n";
}
