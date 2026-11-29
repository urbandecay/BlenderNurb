/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_classify.hh"
#include "SOL_clip.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "SOL_spline.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>

using namespace blender::solid;
using State = PointClassification;

static void require(bool condition, const std::string &message)
{
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}

static Profile rectangular_profile(double size)
{
  Model model;
  Selection selection;
  Id first = 0, previous = 0;
  const Vec3 points[] = {{-size, -size, 0}, {size, -size, 0}, {size, size, 0}, {-size, size, 0}};
  std::string error;
  for (int i = 0; i < 4; ++i) {
    require(append_curve(model,
                         *line(points[i], points[(i + 1) % 4]),
                         0,
                         1,
                         previous,
                         i == 3 ? first : 0,
                         false,
                         &selection,
                         &error),
            error);
    const Edge &e = model.edges.back();
    if (!first)
      first = e.vertices[0];
    previous = e.vertices[1];
  }
  auto profile = prepare_profile(model, selection, &error);
  require(bool(profile), error);
  return *profile;
}

static Model box(double size = 1)
{
  std::string error;
  const auto body = extrude(rectangular_profile(size), 2 * size, &error);
  require(bool(body), error);
  return body->model;
}

static Model bulged_shell(bool transpose_charts = false)
{
  Model model = box();
  model.surfaces.clear();
  const std::vector<double> knots{0, 0, 0, 1, 1, 1};
  for (Face &face : model.faces) {
    const auto corner = [&](int i) {
      const Coedge &use = face.outer[i];
      return vertex(model, edge(model, use.edge)->vertices[use.reversed ? 1 : 0])->position;
    };
    const Vec3 origin = corner(0);
    Vec3 u = corner(1) - origin, v = corner(3) - origin;
    const Vec3 raw_normal = cross(u, v);
    const Vec3 normal = raw_normal * face.orientation / length(raw_normal);
    if (transpose_charts) {
      std::swap(u, v);
    }
    RationalBSplineSurface spline{2, 2, knots, knots, 3, 3, {}, std::vector<double>(9, 1)};
    for (int j = 0; j < 3; ++j) {
      for (int i = 0; i < 3; ++i) {
        spline.poles.push_back(origin + u * (i * .5) + v * (j * .5));
      }
    }
    // Bow the interior while keeping each border exactly on the old edge.
    spline.poles[4] = spline.poles[4] + normal;
    Surface support = *bspline_surface(spline);
    support.id = model.next_id++;
    model.surfaces.push_back(support);
    face.surface = support.id;

    const Surface chart{0, SurfaceKind::Plane, origin, u, v};
    for (Coedge &use : face.outer) {
      const Edge &trim = *edge(model, use.edge);
      const auto map = planar_parameter_curve(*curve(model, trim.curve), trim, chart);
      require(bool(map), "Failed to map a straight edge to the bulged shell chart");
      use.parameter_curve = std::make_shared<const Curve>(*map);
    }
  }
  return model;
}

static Model cylinder()
{
  Model model;
  Selection selection;
  std::string error;
  require(append_curve(model,
                       *circle({}, {1, 0, 0}, {0, 0, 1}),
                       0,
                       2 * std::numbers::pi,
                       0,
                       0,
                       true,
                       &selection,
                       &error),
          error);
  const auto profile = prepare_profile(model, selection, &error);
  require(bool(profile), error);
  const auto body = extrude(*profile, 2, &error);
  require(bool(body), error);
  return body->model;
}

static void expect(const Model &model,
                   Vec3 point,
                   State state,
                   ClassificationTolerance tolerance = {})
{
  std::string error;
  const auto actual = classify_body_point(model, point, tolerance, &error);
  require(bool(actual), error);
  if (*actual != state) {
    std::cerr << "Point " << point.x << ',' << point.y << ',' << point.z << " expected "
              << int(state) << " got " << int(*actual) << '\n';
    std::exit(1);
  }
}

static void check_all_curved_shell_orientation()
{
  Model model = bulged_shell();
  std::vector<Id> faces;
  for (const Face &face : model.faces) {
    faces.push_back(face.id);
  }
  const auto bytes = encode(model, {});
  expect(model, {0, 0, 1}, State::Inside);
  expect(model, {0, 0, 2.125}, State::Inside);
  expect(model, {0, 0, 2.375}, State::Outside);
  require(!classify_planar_shell_orientation(model, faces),
          "All-curved shell unexpectedly had a planar witness");
  require(classify_shell_orientation(model, faces) == 1,
          "Failed to orient an outward all-curved spline shell");
  require(encode(model, {}) == bytes, "Shell orientation proof changed the source");
  for (Face &face : model.faces) {
    face.orientation *= -1;
  }
  require(classify_shell_orientation(model, faces) == -1,
          "Failed to recognize an inward all-curved spline shell");
  faces.pop_back();
  require(!classify_shell_orientation(model, faces), "Open spline shell gained an orientation");
  model = bulged_shell(true);
  faces.push_back(model.faces.back().id);
  require(classify_shell_orientation(model, faces) == 1,
          "Reversing the spline chart axes changed the shell's material orientation");
}

static void check_cone_classification()
{
  constexpr double tau = 2 * std::numbers::pi;
  Model model;
  std::string error;
  Selection boundary;
  const Vec3 apex{0, 0, 2};
  const Curve carrier{0, CurveKind::Conic, {}, {2, 0, 0}, {0, 2, 0}};
  require(append_curve(model, carrier, 0, tau, 0, 0, true, &boundary, &error), error);
  const Edge rim = *edge(model, boundary.edges.front());
  require(append_curve(model, *line({2, 0, 0}, apex), 0, 1, rim.vertices[0], 0, false,
                       &boundary, &error),
          error);
  const Id rail = boundary.edges.back();
  const Surface cap{model.next_id++, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
  Surface side;
  side.id = model.next_id++;
  side.kind = SurfaceKind::Cone;
  side.curve = rim.curve;
  side.origin = apex;
  side.end = tau;
  model.surfaces = {cap, side};
  model.faces = {{model.next_id++, cap.id, {{rim.id, true}}},
                 {model.next_id++, side.id, {{rim.id, false}, {rail, false}, {rail, true}}}};
  require(validate_source_body(model, model.faces.front().id, &error), error);

  const Vec3 on_cone{.75, 1, .75};
  const Vec3 just_outside{std::nextafter(.75, 1.), 1, .75};
  require(point_cone_support_sign(carrier, apex, on_cone) == 0 &&
              point_cone_support_sign(carrier, apex, just_outside) == 1,
          "Cone contact lost the sign of a nearby represented point");
  const auto edge_hits = [&](Vec3 origin, Vec3 direction, double start, double end) {
    const Curve seam{0, CurveKind::Line, origin, direction};
    const auto hits = intersect_line_cone(seam, {0, 0, {}, start, end}, carrier, apex, &error);
    require(bool(hits), "Native cone/line intersection failed: " + error);
    return *hits;
  };
  const auto crossing = edge_hits({-3, 0, .75}, {1, 0, 0}, 5, 0);
  require(crossing.state == EdgePlaneState::Points &&
              crossing.parameters == std::vector<double>{4.25, 1.75},
          "Cone line roots changed native traversal or parameters");
  const auto axial = edge_hits({.5, 0, 0}, {0, 0, 1}, 0, 4);
  require(axial.parameters == std::vector<double>{1.5, 2.5},
          "Cone line equation lost one side of its supporting double cone");
  const auto linear = edge_hits({}, {1, 0, -1}, 0, -1);
  require(linear.parameters == std::vector<double>{-1.} && !linear.tangent,
          "A line parallel to a generator lost its exact trim-end crossing");
  const auto touching = edge_hits({1, 0, 1}, {0, 1, 0}, -1, 1);
  require(touching.tangent && touching.parameters == std::vector<double>{0},
          "A tangent cone ray was treated as a transverse cut");
  const auto misses = edge_hits({std::nextafter(1., 2.), 0, 1}, {0, 1, 0}, -1, 1);
  require(misses.state == EdgePlaneState::Separated,
          "A line just outside the cone was treated as an exact tangent");
  require(edge_hits({1, 0, 1}, {1, 0, -1}, 0, 2).state == EdgePlaneState::Coincident,
          "A cone generator was treated as an isolated root");
  expect(model, on_cone, State::Boundary, {0, 0});
  expect(model, just_outside, State::Uncertain, {0, 0});
  expect(model, apex, State::Boundary, {0, 0});
  expect(model, {.75, 1, 3.25}, State::Outside, {0, 0});
  const std::vector<Vec3> points{{.125, .25, .5}, {.125, .25, 1.5}, {1.25, 0, .5},
                                 {1.25, 0, 1.5}, {-.75, .25, .25}, {0, 0, -.5}};
  const std::vector<State> expected{State::Inside, State::Inside, State::Inside,
                                    State::Outside, State::Inside, State::Outside};
  const Affine reflected{{Vec3{-2, .25, 0}, Vec3{.5, 1, .25}, Vec3{0, .5, 1}},
                         {8, -3, 5}};
  const std::array frames{Affine{}, reflected};
  for (const Affine &frame : frames) {
    const auto mapped = apply_affine_source(model, std::span(&frame, 1), &error);
    require(bool(mapped), error);
    const auto world = [&](Vec3 p) {
      return frame.translation + frame.columns[0] * p.x + frame.columns[1] * p.y +
             frame.columns[2] * p.z;
    };
    std::vector<Vec3> queries;
    for (Vec3 p : points) {
      queries.push_back(world(p));
    }
    const std::vector<Id> ids{model.faces[0].id, model.faces[1].id};
    require(classify_body_points(*mapped, ids, queries, {0, 0}, &error) == expected,
            "The conical body disagreed with its affine reference: " + error);

    const double handedness = std::copysign(
        1., dot(cross(frame.columns[0], frame.columns[1]), frame.columns[2]));
    const Surface cut{0, SurfaceKind::Plane, world({0, 0, 1}),
                       frame.columns[0] + frame.columns[2] * 1.125,
                       frame.columns[1] * handedness};
    const auto split = boolean_split_body_by_plane(*mapped, cut, 1e-12, &error);
    require(bool(split), error);
    require(std::any_of(split->negative.curves.begin(), split->negative.curves.end(),
                        [](const Curve &c) { return c.kind == CurveKind::RationalQuadratic; }),
            "Native cone classification fixture did not create a rational rim");
    for (size_t i = 0; i < points.size(); ++i) {
      const bool is_inside = expected[i] == State::Inside;
      const bool is_above = points[i].z > 1 + 1.125 * points[i].x;
      expect(split->positive, queries[i], is_inside && is_above ? State::Inside : State::Outside);
      expect(split->negative, queries[i], is_inside && !is_above ? State::Inside : State::Outside);
    }
  }
}

static void check_opposite_generators()
{
  // This region's far generator is in the query meridian but on its opposite
  // half. It must not obstruct either axial ray. Repeat in an affine, reflected
  // frame so this exercises support coordinates rather than world-axis rules.
  for (bool affine : {false,true}) {
    Model m; std::string error;
    Surface s; s.id = m.next_id++; s.kind = SurfaceKind::Cylinder;
    s.origin = affine ? Vec3{-3,2,4} : Vec3{2.25,0,0};
    s.u = affine ? Vec3{-2,0,.5} : Vec3{1,0,0};
    s.v = affine ? Vec3{.25,1.5,.5} : Vec3{0,1,0};
    s.w = affine ? Vec3{.125,-.25,1} : Vec3{0,0,1};
    m.surfaces.push_back(s);
    auto world = [&](double x,double y,double z) { return s.origin+s.u*x+s.v*y+s.w*z; };
    const double y = std::sqrt(1-.625*.625), angle = std::acos(-.625);
    Face f; f.id = m.next_id++; f.surface = s.id;
    Id first = 0,previous = 0;
    auto add = [&](Curve c,double a,double b,bool last) {
      Selection selected;
      require(append_curve(m,c,a,b,previous,last ? first : 0,false,&selected,&error),error);
      const Edge &e = m.edges.back();
      if (!first) first = e.vertices[0];
      previous = e.vertices[1]; f.outer.push_back({e.id,false});
    };
    add({0,CurveKind::Conic,world(0,0,-.4),s.u,s.v},0,angle,false);
    add({0,CurveKind::Line,world(-.625,y,0),s.w},-.4,.5,false);
    add({0,CurveKind::Conic,world(0,0,.5),s.u,s.v},angle,0,false);
    add({0,CurveKind::Line,world(1,0,0),s.w},.5,-.4,true);
    m.faces.push_back(f);
    const auto before = encode(m,{});
    const std::vector<Vec3> points{world(.625,-y,.05),world(.625,y,.05),
        world(.625,-y,.8),world(.625,y,.8)};
    const std::vector<State> expected{State::Outside,State::Inside,State::Outside,State::Outside};
    const auto states = classify_face_trim_points(m,f.id,points,{},&error);
    require(states && *states == expected,
            "An opposite-side native generator obstructed axial trim classification: "+error);
    for (size_t i = 0; i < points.size(); ++i)
      require(classify_face_trim_point(m,f,points[i],{},&error) == expected[i],
              "Single and batch generator trim classification disagree: "+error);
    const Edge &generator = *edge(m,f.outer[1].edge);
    const Curve &c = *curve(m,generator.curve);
    require(classify_face_trim_point(m,f,evaluate(c,.05),{},&error) == State::Boundary,
            "The radial exclusion proof discarded an actual native generator contact");
    const double nearby = angle-1e-11;
    require(classify_face_trim_point(m,f,world(std::cos(nearby),std::sin(nearby),.05),
                                    {1e-8,1e-12},&error) == State::Uncertain,
            "The radial exclusion proof hid an unresolved near-side generator contact");
    const auto bytes = encode(m,{}); const auto reload = decode(bytes.data(),bytes.size(),&error);
    require(reload && encode(reload->model,{}) == bytes && bytes == before,
            "Opposite-generator classification changed native geometry or its persistence");
    require(classify_face_trim_points(reload->model,f.id,points,{},&error) == states,
            "Opposite-generator classification changed after native reload");
  }
}

int main()
{
  check_cone_classification();
  check_opposite_generators();
  check_all_curved_shell_orientation();
  const Model cube = box();
  expect(cube, {0, 0, 1}, State::Inside);
  expect(cube, {1.5, .1, 1}, State::Outside);
  expect(cube, {0, 0, -1}, State::Outside);
  expect(cube, {0, 0, 3}, State::Outside);
  expect(cube, {1, 0, 1}, State::Boundary);
  expect(cube, {1, 1, 1}, State::Boundary);
  expect(cube, {1, 1, 2}, State::Boundary);
  expect(cube, {1 + 1e-11, 0, 1}, State::Uncertain);
  expect(cube, {1 - 1e-11, 0, 1}, State::Uncertain);
  expect(cube, {1 + 1e-11, 0, 1}, State::Outside, {0, 0});
  expect(cube, {1 - 1e-11, 0, 1}, State::Inside, {0, 0});
  // The first test ray passes exactly through the top right cube vertex. The entire ray
  // must be discarded before a fresh direction supplies parity.
  expect(cube, {0, 1 - .371, 2 - .613}, State::Inside);

  std::vector<Id> cube_faces;
  for (const Face &f : cube.faces) cube_faces.push_back(f.id);
  const std::vector<Vec3> batch_points{{0,0,1},{1.5,.1,1},{1,0,1},{1+1e-11,0,1}};
  const auto batch = classify_body_points(cube,cube_faces,batch_points);
  require(bool(batch) && *batch == std::vector<State>{State::Inside,State::Outside,
                                                      State::Boundary,State::Uncertain},
          "Batch classification lost point order or collapsed ambiguous states");
  const auto empty_batch = classify_body_points(cube,cube_faces,{});
  require(bool(empty_batch) && empty_batch->empty(),"Empty queries failed on a valid body");
  auto invalid_points = batch_points;
  invalid_points.push_back({std::numeric_limits<double>::quiet_NaN(),0,0});
  require(!classify_body_points(cube,cube_faces,invalid_points),
          "Invalid later query returned partial point states");
  require(!classify_body_points(cube,{},{}),"Empty batch accepted an absent opposite body");
  auto repeated_faces = cube_faces; repeated_faces.push_back(cube_faces[0]);
  require(!classify_body_points(cube,repeated_faces,batch_points),"Batch accepted repeated body faces");
  std::vector<Vec3> too_many(131073);
  require(!classify_body_points(cube,cube_faces,too_many),"Batch point budget was ignored");
  const Model round = cylinder();
  expect(round, {0, 0, 1}, State::Inside);
  expect(round, {.9, .1, 1}, State::Inside);
  expect(round, {2, .1, 1}, State::Outside);
  expect(round, {0, 0, -1}, State::Outside);
  expect(round, {0, 0, 3}, State::Outside);
  expect(round, {1, 0, 1}, State::Boundary);
  expect(round, {1, 0, 0}, State::Boundary);
  expect(round, {0, 0, 0}, State::Boundary);
  expect(round, {1 + 1e-11, 0, 1}, State::Uncertain);
  expect(round, {1 - 1e-11, 0, 1}, State::Inside, {0, 0});
  expect(round, {1 + 1e-11, 0, 1}, State::Outside, {0, 0});
  // The first body ray touches the cylinder tangentially. A tangent contributes no
  // crossing; a numerically unresolved discriminant must instead retry the entire ray.
  const Vec3 first_ray{1, .371, .613};
  const double radial_length = std::sqrt(1 + .371 * .371);
  const Vec3 tangent_point{.371 / radial_length, -1 / radial_length, 1};
  expect(round, tangent_point - first_ray * .1, State::Outside);

  // Re-express the same wall using the affine Cylinder support family.
  Model explicit_cylinder = round;
  for (Surface &s : explicit_cylinder.surfaces) {
    if (s.kind != SurfaceKind::Extrusion)
      continue;
    const Curve &c = *curve(explicit_cylinder, s.curve);
    s.kind = SurfaceKind::Cylinder;
    s.origin = c.origin;
    s.w = s.u;
    s.u = c.u;
    s.v = c.v;
  }
  expect(explicit_cylinder, {.3, .2, .7}, State::Inside);
  expect(explicit_cylinder, {1.3, .2, .7}, State::Outside);

  // Analytic affine geometry includes tilted axes, ellipses, and oblique cap planes.
  Selection all;
  for (const Vertex &v : round.vertices)
    all.vertices.push_back(v.id);
  Affine matrix;
  matrix.columns = {{{2, .2, .1}, {.7, 1.3, .3}, {.2, .4, 3}}};
  matrix.translation = {3, -2, 5};
  std::string error;
  const auto changed = transform_selected(round, all, matrix, &error);
  require(bool(changed), error);
  auto transformed = [&](Vec3 p) {
    return matrix.translation + matrix.columns[0] * p.x + matrix.columns[1] * p.y +
           matrix.columns[2] * p.z;
  };
  expect(changed->model, transformed({.2, .3, .7}), State::Inside);
  expect(changed->model, transformed({1.2, .3, .7}), State::Outside);

  // A native annular cap and its extrusion preserve holes in face and body classification.
  Profile annulus = rectangular_profile(2);
  const Vec3 inner[] = {{-1, -1, 0}, {-1, 1, 0}, {1, 1, 0}, {1, -1, 0}};
  Id first = 0, previous = 0;
  std::vector<Coedge> hole;
  for (int i = 0; i < 4; ++i) {
    Selection selection;
    require(append_curve(annulus.model,
                         *line(inner[i], inner[(i + 1) % 4]),
                         0,
                         1,
                         previous,
                         i == 3 ? first : 0,
                         false,
                         &selection,
                         &error),
            error);
    const Edge &e = annulus.model.edges.back();
    if (!first)
      first = e.vertices[0];
    previous = e.vertices[1];
    hole.push_back({e.id, false});
  }
  annulus.model.faces.front().holes.push_back(hole);
  const Face &cap = annulus.model.faces.front();
  require(classify_face_point(annulus.model, cap, {1.5, 0, 0}) == State::Inside,
          "Planar trim lost material outside its hole");
  require(classify_face_point(annulus.model, cap, {0, 0, 0}) == State::Outside,
          "Planar trim filled its native hole");
  require(classify_face_point(annulus.model, cap, {1, 0, 0}) == State::Boundary,
          "Planar inner rim was not classified as boundary");
  const auto tube = extrude(annulus, 2, &error);
  require(bool(tube), error);
  expect(tube->model, {0, 0, 1}, State::Outside);
  expect(tube->model, {1.5, 0, 1}, State::Inside);
  expect(tube->model, {1, 0, 1}, State::Boundary);

  // A cylindrical face may have arbitrary native bounded loops, including holes. Axial
  // parity is evaluated against conics and generator lines without unwrapping a sampled mesh.
  Model patch;
  auto ring = [&](double low, double high, double bottom, double top) {
    std::vector<Coedge> uses;
    Id ring_first = 0, ring_previous = 0;
    auto add = [&](Curve c, double a, double b, bool last) {
      Selection selection;
      require(append_curve(
                  patch, c, a, b, ring_previous, last ? ring_first : 0, false, &selection, &error),
              error);
      const Edge &e = patch.edges.back();
      if (!ring_first)
        ring_first = e.vertices[0];
      ring_previous = e.vertices[1];
      uses.push_back({e.id, false});
    };
    add({0, CurveKind::Conic, {0, 0, bottom}, {1, 0, 0}, {0, 1, 0}}, low, high, false);
    add(*line({std::cos(high), std::sin(high), bottom}, {std::cos(high), std::sin(high), top}),
        0,
        1,
        false);
    add({0, CurveKind::Conic, {0, 0, top}, {1, 0, 0}, {0, 1, 0}}, high, low, false);
    add(*line({std::cos(low), std::sin(low), top}, {std::cos(low), std::sin(low), bottom}),
        0,
        1,
        true);
    return uses;
  };
  Face curved_face;
  curved_face.outer = ring(-.7, .7, 0, 1);
  curved_face.holes.push_back(ring(-.3, .3, .3, .7));
  Surface curved_support;
  curved_support.id = patch.next_id++;
  curved_support.kind = SurfaceKind::Cylinder;
  curved_support.u = {1, 0, 0};
  curved_support.v = {0, 1, 0};
  curved_support.w = {0, 0, 1};
  patch.surfaces.push_back(curved_support);
  curved_face.surface = curved_support.id;
  curved_face.id = patch.next_id++;
  patch.faces.push_back(curved_face);
  require(classify_face_point(patch, curved_face, {1, 0, .2}) == State::Inside,
          "Cylinder trim lost material outside its hole");
  require(classify_face_point(patch, curved_face, {1, 0, .5}) == State::Outside,
          "Cylinder trim filled its native hole");
  require(classify_face_point(patch, curved_face, {1, 0, .3}) == State::Boundary,
          "Cylinder inner conic rim was not classified as boundary");

  // A feature much smaller than the default distance remains classifiable with an explicitly
  // tighter policy. The default reports uncertainty instead of inventing a contact.
  const Model tiny = box(1e-12);
  expect(tiny, {0, 0, 1e-12}, State::Inside, {0, 0});
  expect(tiny, {2e-12, 0, 1e-12}, State::Outside, {0, 0});
  expect(tiny, {0, 0, 1e-12}, State::Uncertain);

  Model unsupported = cube;
  unsupported.surfaces.front().kind = SurfaceKind::Sphere;
  require(!classify_body_point(unsupported, {100, 100, 100}, {}, &error) && !error.empty(),
          "Unsupported surfaces were silently skipped");
  std::vector<Id> unsupported_faces;
  for (const Face &f : unsupported.faces) unsupported_faces.push_back(f.id);
  require(!classify_body_points(unsupported,unsupported_faces,{}),
          "Empty query batch bypassed unsupported-body validation");
  Model open = cube;
  open.faces.pop_back();
  require(!classify_body_point(open, {0, 0, 1}, {}, &error), "Open body was accepted");
  require(!classify_body_point(cube, {0, 0, 1}, {-1, 0}, &error),
          "Negative classification tolerance was accepted");
  require(!classify_body_point(cube, {0, 0, 1}, {0, 1}, &error),
          "Invalid angle classification tolerance was accepted");
  require(!classify_body_point(cube, {std::numeric_limits<double>::quiet_NaN(), 0, 1}, {}, &error),
          "Nonfinite point was accepted");
  std::cout << "Native analytic classification tests passed\n";
}
