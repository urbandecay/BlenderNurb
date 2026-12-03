/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_classify.hh"
#include "SOL_sheet_split.hh"
#include "SOL_spline.hh"
#include "analytic_operand_internal.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <limits>
#include <numbers>
#include <set>

using namespace blender::solid;

static void require(const bool condition, const std::string &message)
{
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}

static Model extruded_rectangle(std::span<const Vec3, 4> points)
{
  Model model;
  Selection selected;
  Id first = 0, previous = 0;
  std::string error;
  for (int i = 0; i < 4; ++i) {
    const auto edge_curve = line(points[i], points[(i + 1) % 4], &error);
    require(bool(edge_curve), error);
    require(append_curve(
                model, *edge_curve, 0, 1, previous, i == 3 ? first : 0, false, &selected, &error),
            error);
    if (!first)
      first = model.edges.back().vertices[0];
    previous = model.edges.back().vertices[1];
  }
  const auto profile = prepare_profile(model, selected, &error);
  require(bool(profile), error);
  const auto body = extrude(*profile, 2, &error);
  require(bool(body), error);
  return body->model;
}

static Model box(const Vec3 offset = {})
{
  Vec3 points[] = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
  for (Vec3 &point : points) {
    point = point + offset;
  }
  return extruded_rectangle(points);
}

static Model cylinder(const Vec3 center = {},
                      const Vec3 radial = {1, 0, 0},
                      const Vec3 transverse = {0, 1, 0},
                      double height = 2)
{
  Model model;
  Selection selected;
  std::string error;
  Curve circle_curve{0, CurveKind::Conic, center, radial, transverse};
  require(
      append_curve(model, circle_curve, 0, 2 * std::numbers::pi, 0, 0, true, &selected, &error),
      error);
  const auto profile = prepare_profile(model, selected, &error);
  require(bool(profile), error);
  const auto body = extrude(*profile, height, &error);
  require(bool(body), error);
  return body->model;
}

/* The older editor Boolean stores a two-arc profile, including an angular
 * interval crossing 2*pi. Recreate that native representation without invoking
 * the new solver to construct its own acceptance fixture. */
static Model legacy_arc_union()
{
  Model source; std::string error;
  Curve a{0,CurveKind::Conic,{0,0,0},{1,0,0},{0,1,0}},b = a;
  b.origin = {.5,.30000001192092896,0};
  require(append_curve(source,a,1.8153715201770764,5.5486528226052334,0,0,false,nullptr,&error),error);
  const auto endpoints = source.edges.front().vertices;
  require(append_curve(source,b,4.9569641737668695,8.6902454761950274,
      endpoints[1],endpoints[0],false,nullptr,&error),error);
  Selection selected; for (const auto &e : source.edges) selected.edges.push_back(e.id);
  const auto profile = prepare_profile(source,selected,&error);
  require(bool(profile),"Legacy wrapped arc profile failed: "+error);
  const auto result = extrude(*profile,2,&error);
  require(result && result->model.faces.size() == 4,"Legacy two-arc extrusion failed: "+error);
  return result->model;
}

/* Append a complete native body and return its remapped face IDs. */
static std::vector<Id> append(Model &to, Model from)
{
  const Id offset = to.next_id;
  for (Vertex &v : from.vertices)
    v.id += offset;
  for (Curve &c : from.curves)
    c.id += offset;
  for (Edge &e : from.edges) {
    e.id += offset;
    e.curve += offset;
    for (Id &v : e.vertices)
      v += offset;
  }
  for (Surface &s : from.surfaces) {
    s.id += offset;
    if (s.curve)
      s.curve += offset;
    if (s.other_curve)
      s.other_curve += offset;
  }
  std::vector<Id> faces;
  for (Face &f : from.faces) {
    f.id += offset;
    f.surface += offset;
    if (f.group)
      f.group += offset;
    for (Coedge &e : f.outer)
      e.edge += offset;
    for (auto &hole : f.holes)
      for (Coedge &e : hole)
        e.edge += offset;
    faces.push_back(f.id);
  }
  to.vertices.insert(to.vertices.end(), from.vertices.begin(), from.vertices.end());
  to.curves.insert(to.curves.end(), from.curves.begin(), from.curves.end());
  to.edges.insert(to.edges.end(), from.edges.begin(), from.edges.end());
  to.surfaces.insert(to.surfaces.end(), from.surfaces.begin(), from.surfaces.end());
  to.faces.insert(to.faces.end(), from.faces.begin(), from.faces.end());
  to.next_id = from.next_id + offset;
  return faces;
}

static double volume(const Model &model)
{
  double result = 0;
  for (const Face &f : model.faces) {
    auto add_loop = [&](const auto &ring) {
      const Vec3 reference =
          vertex(model, edge(model, ring[0].edge)->vertices[ring[0].reversed ? 1 : 0])->position;
      for (size_t i = 1; i + 1 < ring.size(); ++i) {
        const Edge *e = edge(model, ring[i].edge), *next = edge(model, ring[i + 1].edge);
        result += dot(reference,
                      cross(
                          vertex(model, e->vertices[ring[i].reversed ? 1 : 0])->position,
                          vertex(model, next->vertices[ring[i + 1].reversed ? 1 : 0])->position)) /
                  6;
      }
    };
    add_loop(f.outer);
    for (const auto &hole : f.holes)
      add_loop(hole);
  }
  return result;
}

static BooleanResult run(const Model &source,
                         const std::vector<Id> &a,
                         const std::vector<Id> &b,
                         const BooleanOperation operation)
{
  return boolean_bodies_result(source, a, b, operation);
}

static void audit_result(const BooleanResult &result, const std::string &case_name)
{
  require(result.diagnostics.timings.size() <= 6, case_name + " reported too many stage timings");
  std::set<int> stages;
  for (const BooleanTiming &timing : result.diagnostics.timings) {
    require(stages.insert(int(timing.stage)).second, case_name + " repeated a timing stage");
    require(std::isfinite(timing.milliseconds) && timing.milliseconds >= 0,
            case_name + " reported an invalid stage time");
  }
  if (result.status == BooleanStatus::Success) {
    require(result.succeeded() && result.model && !result.model->faces.empty(),
            case_name + " has inconsistent Success status/model");
  }
  else if (result.status == BooleanStatus::Empty) {
    require(result.succeeded() && result.model && result.model->faces.empty(),
            case_name + " has inconsistent Empty status/model");
  }
  else {
    require(!result.succeeded() && !result.model,
            case_name + " unsuccessful status unexpectedly contains a model");
  }
}

static void require_success(const BooleanResult &result, const std::string &case_name)
{
  audit_result(result, case_name);
  require(result.status == BooleanStatus::Success && result.succeeded() && result.model,
          case_name + " did not return a successful model: " + result.message);
  std::string error;
  require(validate(*result.model, &error), case_name + " result is invalid: " + error);
  for (const Face &face : result.model->faces)
    require(validate_body(*result.model, face.id, &error),
            case_name + " has invalid body: " + error);
}

static void expect_point(const Model &model, const Vec3 point, const bool inside)
{
  std::string error;
  const auto actual = classify_body_point(model, point, {}, &error);
  require(bool(actual), "Could not classify result point: " + error);
  require(*actual == (inside ? PointClassification::Inside : PointClassification::Outside),
          "Boolean result has incorrect material membership");
}

static const char *status_name(const BooleanStatus status)
{
  switch (status) {
    case BooleanStatus::Success:
      return "success";
    case BooleanStatus::Empty:
      return "empty";
    case BooleanStatus::Unsupported:
      return "unsupported";
    case BooleanStatus::InvalidInput:
      return "invalid input";
    case BooleanStatus::NumericalUncertainty:
      return "numerical uncertainty";
    case BooleanStatus::Failed:
      return "failed";
  }
  return "unknown";
}

/* A deterministic acceptance fixture whose current status is part of the contract. */
static BooleanResult record_fixture(const std::string &name,
                                    const Model &source,
                                    const std::vector<Id> &a,
                                    const std::vector<Id> &b,
                                    const BooleanStatus expected_status)
{
  const auto source_bytes = encode(source, {});
  const BooleanResult result = run(source, a, b, BooleanOperation::Union);
  require(encode(source, {}) == source_bytes, name + " mutated source operands");
  std::cout << "fixture " << name << ": " << status_name(result.status) << '\n';
  audit_result(result, name);
  require(result.status == expected_status,
          name + " expected " + status_name(expected_status) + " but got " +
              status_name(result.status) + ": " + result.message);
  if (result.status == BooleanStatus::Success)
    require_success(result, name);
  return result;
}

static std::vector<Id> face_ids(const Model &model)
{
  std::vector<Id> ids;
  for (const Face &face : model.faces)
    ids.push_back(face.id);
  return ids;
}

static void check_external_cylinder_tangent()
{
  std::string error;
  const Model unit = box();
  Selection all;
  all.mode = 4;
  all.faces = face_ids(unit);
  Affine pose;
  pose.columns = {{{.75, 0, 0}, {0, 2, 0}, {0, 0, .75}}};
  pose.translation = {1.75, 0, .25};
  auto block = transform_selected(unit, all, pose, &error);
  require(bool(block), error);
  Model &slab = block->model;
  slab.affine_source.reset();
  // Keep one distant face as an exact planar spline so this operation uses
  // the mixed analytic path instead of the older planar slab shortcut.
  Id spline_face = 0;
  for (Face &f : slab.faces) {
    if (f.outer.size() != 4) continue;
    std::array<Vec3, 4> corners;
    for (int i = 0; i < 4; ++i) {
      const Coedge &use = f.outer[i];
      corners[i] = vertex(slab, edge(slab, use.edge)->vertices[use.reversed ? 1 : 0])->position;
    }
    if (!std::all_of(corners.begin(), corners.end(), [](Vec3 p) { return p.y == -2; })) continue;
    auto support = std::find_if(slab.surfaces.begin(), slab.surfaces.end(), [&](const Surface &s) {
      return s.id == f.surface;
    });
    const Vec3 normal = cross(corners[1] - corners[0], corners[3] - corners[0]);
    if (dot(normal, cross(support->u, support->v)) < 0) f.orientation *= -1;
    RationalBSplineSurface spline{1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
                                  {corners[0], corners[1], corners[3], corners[2]},
                                  {1, 1, 1, 1}};
    *support = Surface{.id = f.surface, .kind = SurfaceKind::BSpline,
                       .spline = std::make_shared<const RationalBSplineSurface>(std::move(spline))};
    const std::array<Vec3, 4> uv{Vec3{}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}};
    for (int i = 0; i < 4; ++i) {
      Coedge &use = f.outer[i];
      const Edge &e = *edge(slab, use.edge);
      require(e.start == 0 && e.end == 1, "Spline test trim does not use a unit interval");
      const Vec3 a = uv[i], b = uv[(i + 1) % 4];
      use.parameter_curve = std::make_shared<const Curve>(*line(
          use.reversed ? b : a, use.reversed ? a : b));
      use.parameter_tolerance = 1e-9;
    }
    spline_face = f.id;
    break;
  }
  require(spline_face && validate_source_body(slab, spline_face, &error), error);

  Model source;
  const auto round = append(source, cylinder()), flat = append(source, slab);
  const auto immutable = encode(source, {});
  for (bool swapped : {false, true}) {
    for (BooleanOperation op : {BooleanOperation::Intersect, BooleanOperation::Union,
                                BooleanOperation::Subtract})
    {
      const auto result = run(source, swapped ? flat : round, swapped ? round : flat, op);
      const bool common = op == BooleanOperation::Intersect;
      const bool both = op == BooleanOperation::Union;
      require(result.succeeded() && result.diagnostics.path == BooleanPath::AnalyticRegions &&
                  (result.status == BooleanStatus::Empty) == common,
              "Outer tangent line acquired a cut or the wrong material: " + result.message);
      audit_result(result, "Mixed external tangent");
      const auto ids = face_ids(*result.model);
      if (!common) {
        const auto closed = assemble_native_faces(*result.model, ids, true, &error);
        require(closed && closed->shells.size() == (both ? 2 : 1),
                "Outer tangent line joined or opened separate shells: " + error);
      }
      using State = PointClassification;
      const std::array probes{Vec3{0, 0, 1}, Vec3{2, 0, 1}, Vec3{3, 0, 1}};
      if (!common) {
        require(classify_body_points(*result.model, ids, probes, {}, &error) ==
                    std::vector{both || !swapped ? State::Inside : State::Outside,
                                both || swapped ? State::Inside : State::Outside, State::Outside},
                "Outer tangent line changed the material away from contact: " + error);
      }
      require(encode(source, {}) == immutable, "Outer tangent Boolean changed its operands");
    }
  }
}

static Model swept_polynomial_profile(CurveKind kind,
                                      bool reverse,
                                      double width = 3,
                                      int tangent_side = 0,
                                      bool unit_normal = true)
{
  Model sketch;
  Selection selected;
  std::string error;
  Curve profile;
  profile.kind = kind;
  const double radius = width / 2;
  profile.origin = {-radius, -1, 0};
  if (kind == CurveKind::Cubic) {
    profile.u = {width, -radius, 0};
    profile.v = {0, radius / 2, 0};
    profile.w = {0, radius / 2, 0};
  }
  else {
    profile.u = {tangent_side * radius, -1.5, 0};
    profile.v = {radius, -1, 0};
    profile.w = {1, .5, 1};
  }
  // The backwards case uses a restricted interval and the same world-space sweep.
  require(append_curve(sketch, profile, reverse ? .75 : 0, reverse ? .25 : 1,
                       0, 0, false, &selected, &error), error);
  const auto ends = sketch.edges.back().vertices;
  const Vec3 first = vertex(sketch, ends[0])->position;
  const Vec3 last = vertex(sketch, ends[1])->position;
  Id previous = ends[1];
  for (Vec3 point : {Vec3{last.x, 1, 0}, Vec3{first.x, 1, 0}, first}) {
    const auto segment = line(vertex(sketch, previous)->position, point, &error);
    require(segment && append_curve(sketch, *segment, 0, 1, previous,
                                   point == first ? ends[0] : 0, false, &selected, &error), error);
    previous = sketch.edges.back().vertices[1];
  }
  auto prepared = prepare_profile(sketch, selected, &error);
  require(bool(prepared), error);
  if (tangent_side && unit_normal) {
    prepared->normal = {0, 0, std::copysign(1., prepared->normal.z)};
  }
  const auto swept = extrude(*prepared, reverse ? -2 : 2, &error);
  require(bool(swept), error);
  return swept->model;
}

static void check_swept_bodies_with_a_shared_planar_interface(bool crossing_rims,
                                                             bool unit_normal = true)
{
  using State = PointClassification;
  Model source = swept_polynomial_profile(CurveKind::RationalQuadratic, false, 3, 1, unit_normal);
  const auto first = face_ids(source);
  const Model other = swept_polynomial_profile(
      CurveKind::RationalQuadratic, false, 3, -1, unit_normal);
  Selection selection;
  selection.mode = 4;
  selection.faces = face_ids(other);
  Affine position;
  position.translation = {3, .25, .25};
  if (crossing_rims) {
    position.columns = {Vec3{1, 0, 0}, Vec3{0, 0, 1}, Vec3{0, -1, 0}};
    position.translation.z = 1.75;
  }
  std::string error;
  auto placed = transform_selected(other, selection, position, &error);
  require(bool(placed), error);
  const auto second = append(source, std::move(placed->model));
  const auto original = encode(source, {});
  const std::array probes{Vec3{0, 0, 1},
                          crossing_rims ? Vec3{3, -.75, 1.75} : Vec3{3, .5, 1},
                          crossing_rims ? Vec3{1.5, -.375, 1.25} : Vec3{1.5, .25, 1}};
  for (bool swapped : {false, true}) {
    const auto &a = swapped ? second : first;
    const auto &b = swapped ? first : second;
    std::vector<uint8_t> remainder;
    for (auto operation : {BooleanOperation::Union, BooleanOperation::Subtract}) {
      const auto result = run(source, a, b, operation);
      audit_result(result, "Swept bodies with a shared planar interface");
      require(result.status == BooleanStatus::Success,
              "Shared planar interface Boolean failed: " + result.message);
      const auto ids = face_ids(*result.model);
      const bool valid = validate_source_body(*result.model, ids.front(), &error);
      require(valid, "Invalid shared planar interface body: " + error);
      const auto closed = assemble_native_faces(*result.model, ids, true, &error);
      require(closed && closed->shells.size() == 1, "Shared planar interface left an open shell");
      const auto membership = classify_body_points(*result.model, ids, probes, {}, &error);
      const auto expected = operation == BooleanOperation::Union ?
                                std::vector{State::Inside, State::Inside, State::Inside} :
                                std::vector{swapped ? State::Outside : State::Inside,
                                            swapped ? State::Inside : State::Outside,
                                            State::Boundary};
      require(membership == expected, "Shared planar interface retained incorrect material");
      if (!crossing_rims && unit_normal && operation == BooleanOperation::Subtract) {
        remainder = encode(*result.model, {});
      }
    }
    const auto overlap = run(source, a, b, BooleanOperation::Intersect);
    audit_result(overlap, "Face-only intersection between swept bodies");
    require(overlap.status == BooleanStatus::Empty,
            "Face-only intersection must have zero material: " + overlap.message);
    if (!remainder.empty()) {
      const auto pieces = split_closed_bodies_results(source, a, b);
      audit_result(pieces[0], "Split difference with an opposite shared face");
      audit_result(pieces[1], "Split intersection with an opposite shared face");
      require(pieces[0].succeeded() && encode(*pieces[0].model, {}) == remainder &&
                  pieces[1].status == BooleanStatus::Empty,
              "Split reused the Difference ownership decision for a coincident Intersection");
    }
  }
  require(encode(source, {}) == original, "Shared planar interface changed its source bodies");
}

static void check_swept_bodies_near_a_shared_planar_interface()
{
  using State = PointClassification;
  const Model sweep = swept_polynomial_profile(CurveKind::RationalQuadratic, false, 3, 1, false);
  Selection selection;
  selection.mode = 4;
  selection.faces = face_ids(sweep);
  for (const double shift : {1. / 64, -1. / 64}) {
    Model source = sweep;
    Affine placement;
    placement.translation = {3 + shift, .25, .25};
    std::string error;
    auto placed = transform_selected(sweep, selection, placement, &error);
    require(bool(placed), error);
    const auto second = append(source, std::move(placed->model));
    const auto original = encode(source, {});
    const auto result = run(source, selection.faces, second, BooleanOperation::Intersect);
    audit_result(result, "Swept bodies near a shared planar interface");
    require(encode(source, {}) == original, "Nearby swept bodies changed their source");
    if (shift > 0) {
      require(result.status == BooleanStatus::Empty, "The gap retained material: " + result.message);
      continue;
    }
    require(result.status == BooleanStatus::Success, "The overlap did not close: " + result.message);
    const auto ids = face_ids(*result.model);
    const auto closed = assemble_native_faces(*result.model, ids, true, &error);
    require(closed && closed->shells.size() == 1, "The overlap produced an open shell: " + error);
    const std::array probes{Vec3{1.4921875, 0, 1}, Vec3{1.46875, 0, 1},
                            Vec3{1.4921875, 0, 2.125}};
    const auto membership = classify_body_points(*result.model, ids, probes, {}, &error);
    require(membership == std::vector{State::Inside, State::Outside, State::Outside},
            "The narrow overlap retained the wrong material: " + error);
  }
}

static void check_swept_bodies_touching_at_a_slanted_edge()
{
  Model source = swept_polynomial_profile(CurveKind::RationalQuadratic, false, 3, 1);
  const auto first = face_ids(source);
  const Model other = swept_polynomial_profile(CurveKind::RationalQuadratic, false, 3, -1);
  Selection select_other;
  select_other.mode = 4;
  select_other.faces = face_ids(other);
  Affine placement;
  placement.translation = {3, 2, .25};
  std::string error;
  auto placed = transform_selected(other, select_other, placement, &error);
  require(bool(placed), error);
  const auto second = append(source, std::move(placed->model));

  Selection all_faces;
  all_faces.mode = 4;
  all_faces.faces = face_ids(source);
  Affine oblique;
  oblique.columns = {{{1, 0, 0}, {0, 1, .5}, {0, .5, 1}}};
  auto slanted = transform_selected(source, all_faces, oblique, &error);
  require(bool(slanted), error);
  source = std::move(slanted->model);
  // Exercise the actual slanted edges without replaying the axis-aligned frame.
  source.affine_source.reset();
  const auto original = encode(source, {});
  for (bool swapped : {false, true}) {
    const auto &a = swapped ? second : first;
    const auto &b = swapped ? first : second;
    for (auto operation : {BooleanOperation::Union, BooleanOperation::Subtract,
                           BooleanOperation::Intersect})
    {
      const auto result = run(source, a, b, operation);
      audit_result(result, "Swept bodies touching at a slanted edge");
      if (operation == BooleanOperation::Intersect) {
        require(result.status == BooleanStatus::Empty,
                "An edge-only intersection invents volume: " + result.message);
        continue;
      }
      require(result.status == BooleanStatus::Success,
              "Slanted edge contact Boolean failed: " + result.message);
      const auto shells =
          assemble_native_faces(*result.model, face_ids(*result.model), true, &error);
      require(shells && shells->shells.size() == (operation == BooleanOperation::Union ? 2 : 1),
              "An edge-only contact should preserve each retained shell");
    }
  }
  require(original == encode(source, {}), "Slanted edge contact changed its input bodies");
}

static void check_polynomial_extrusion_booleans()
{
  using State = PointClassification;
  const std::array points{Vec3{.4, 0, 1}, Vec3{-.4, 0, 1}, Vec3{.4, 0, 2.25}, Vec3{0, 0, 3}};
  for (CurveKind kind : {CurveKind::Cubic, CurveKind::RationalQuadratic}) {
    for (bool reverse : {false, true}) {
      Model source = swept_polynomial_profile(kind, reverse);
      const auto swept = face_ids(source);
      const auto cutter = append(source, box({1, -.5, .5}));
      const auto immutable = encode(source, {});
      for (bool swapped : {false, true}) {
        for (BooleanOperation op : {BooleanOperation::Intersect, BooleanOperation::Subtract,
                                    BooleanOperation::Union})
        {
          const auto result = run(source, swapped ? cutter : swept, swapped ? swept : cutter, op);
          audit_result(result, "Extruded polynomial profile");
          require(result.status == BooleanStatus::Success &&
                      result.diagnostics.path == BooleanPath::AnalyticRegions,
                  "Extruded polynomial wall did not reach a complete Boolean: " + result.message);
          std::string error;
          const auto bytes = encode(*result.model, {});
          const auto decoded = decode(bytes.data(), bytes.size(), &error);
          require(decoded && encode(decoded->model, {}) == bytes,
                  "Extruded polynomial Boolean lost its native save data: " + error);
          const Model &model = decoded->model;
          const auto ids = face_ids(model);
          require(validate_source_body(model, ids.front(), &error),
                  "Extruded polynomial Boolean opened its boundary: " + error);
          require(std::any_of(model.faces.begin(), model.faces.end(), [&](const Face &face) {
            const Surface &s = *surface(model, face.surface);
            return s.kind == SurfaceKind::BSpline &&
                   s.spline->u_degree == (kind == CurveKind::Cubic ? 3 : 2) &&
                   s.spline->v_degree == 1;
          }), "Extruded polynomial Boolean lost the swept analytic wall");
          const auto membership = classify_body_points(model, ids, points, {}, &error);
          const bool overlap = op != BooleanOperation::Subtract;
          const bool sweep_only = op == BooleanOperation::Union ||
                                  (op == BooleanOperation::Subtract && !swapped);
          const bool cutter_only = op == BooleanOperation::Union ||
                                   (op == BooleanOperation::Subtract && swapped);
          require(membership == std::vector{overlap ? State::Inside : State::Outside,
                                            sweep_only ? State::Inside : State::Outside,
                                            cutter_only ? State::Inside : State::Outside,
                                            State::Outside},
                  "Extruded polynomial Boolean kept incorrect material: " + error);
        }
      }
      require(encode(source, {}) == immutable, "Extruded polynomial Boolean mutated its source");
    }
  }
}

static void check_coincident_swept_walls()
{
  using State = PointClassification;
  std::string error;
  const auto display_volume = [&](const Model &model) {
    const auto display = tessellate(model, 128, &error);
    require(bool(display), "Shared-wall result could not be displayed: " + error);
    double volume = 0;
    std::map<std::pair<int, int>, int> edge_uses;
    for (const auto &polygon : display->polygons) {
      const Vec3 base = display->positions[polygon[0]];
      for (size_t i = 1; i + 1 < polygon.size(); ++i) {
        volume += dot(base, cross(display->positions[polygon[i]],
                                  display->positions[polygon[i + 1]])) / 6;
      }
      for (size_t i = 0; i < polygon.size(); ++i) {
        ++edge_uses[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])];
      }
    }
    require(std::ranges::all_of(edge_uses, [](const auto &edge) { return edge.second == 2; }),
            "Shared-wall preview has an open edge");
    return std::abs(volume);
  };
  const std::array bodies{cylinder({}, {2, 0, 0}),
                          swept_polynomial_profile(CurveKind::RationalQuadratic, false)};
  for (const Model &body : bodies) {
    Model source;
    const auto first = append(source, body);
    Affine translate;
    translate.translation = {0, 0, .5};
    const auto moved = apply_affine_source(body, std::span(&translate, 1), &error);
    require(bool(moved), error);
    const auto second = append(source, *moved);
    const auto original = encode(source, {});
    const std::array operations{
        BooleanOperation::Union, BooleanOperation::Intersect, BooleanOperation::Subtract};
    const std::array axial_bounds{std::pair{0., 2.5}, std::pair{.5, 2.}, std::pair{0., .5}};
    const double section_area = display_volume(body) / 2;
    std::array<std::vector<uint8_t>, 2> split_reference;
    for (size_t i = 0; i < operations.size(); ++i) {
      const auto result = run(source, first, second, operations[i]);
      require_success(result, "Same profile with partially overlapping sweep intervals");
      const auto stored = encode(*result.model, {});
      const auto reopened = decode(stored.data(), stored.size(), &error);
      require(reopened && encode(reopened->model, {}) == stored, error);
      const auto [start, end] = axial_bounds[i];
      const auto limits = std::minmax_element(
          reopened->model.vertices.begin(), reopened->model.vertices.end(),
          [](const Vertex &left, const Vertex &right) { return left.position.z < right.position.z; });
      require(std::abs(limits.first->position.z - start) < 1e-12 &&
                  std::abs(limits.second->position.z - end) < 1e-12 &&
                  std::abs(display_volume(reopened->model) - section_area * (end - start)) < 1e-5,
              "Coincident walls left the wrong axial material");
      if (operations[i] != BooleanOperation::Union) {
        split_reference[operations[i] == BooleanOperation::Intersect] = stored;
      }
    }
    const auto pieces = split_closed_bodies_results(source, first, second);
    for (size_t i = 0; i < pieces.size(); ++i) {
      require_success(pieces[i], "Split with a same-sense coincident wall");
      require(encode(*pieces[i].model, {}) == split_reference[i],
              "Split reused the material owner from the other piece");
    }
    require(encode(source, {}) == original, "Coincident-wall Boolean changed its operands");
  }

  Model source;
  const auto full = append(source, cylinder());
  const auto middle = append(source, cylinder({0, 0, .5}, {1, 0, 0}, {0, 1, 0}, 1));
  const auto sliced = run(source, full, middle, BooleanOperation::Subtract);
  require_success(sliced, "Shorter sweep removed from the middle");
  const auto ids = face_ids(*sliced.model);
  const auto assembled = assemble_native_faces(*sliced.model, ids, true, &error);
  require(assembled && assembled->shells.size() == 2,
          "Contained sweep did not leave both closed ends: " + error);
  const std::array points{Vec3{0, 0, .25}, Vec3{0, 0, 1}, Vec3{0, 0, 1.75}};
  require(classify_body_points(*sliced.model, ids, points, {}, &error) ==
              std::vector{State::Inside, State::Outside, State::Inside},
          "Contained sweep removed the wrong material: " + error);
}

static void check_coincident_sweeps_with_different_seams()
{
  for (double offset : {0., .5, 2.}) {
    Model source;
    const auto first = append(source, cylinder({}, {10, 0, 0}, {0, 5, 0}));
    // These integer coefficients describe the same ellipse under a different
    // parameter origin. The seam moves without rounding either locus.
    const auto second = append(source, cylinder({0, 0, offset}, {6, 4, 0}, {-8, 3, 0}));
    for (BooleanOperation operation :
         {BooleanOperation::Union, BooleanOperation::Subtract, BooleanOperation::Intersect})
    {
      const auto result = run(source, first, second, operation);
      const bool empty = (operation == BooleanOperation::Subtract && offset == 0) ||
                         (operation == BooleanOperation::Intersect && offset == 2);
      if (empty) {
        audit_result(result, "Same profile with different seam coordinates");
        require(result.status == BooleanStatus::Empty, "Zero-volume sweep result was retained");
        continue;
      }
      require_success(result, "Same profile with different seam coordinates");
      const double inside = operation == BooleanOperation::Subtract ? offset / 2 :
                            operation == BooleanOperation::Intersect ? (offset + 2) / 2 :
                                                                         1 + offset;
      expect_point(*result.model, {9, 0, inside}, true);
      expect_point(*result.model, {0, 6, inside}, false);
      expect_point(*result.model, {0, 0, -.25}, false);
      expect_point(*result.model, {0, 0, 2.25 + offset}, false);
    }
  }
}

static void check_legacy_rectangle_tangent_boolean()
{
  const Vec3 corners[] = {{-1.7, -1, .25}, {.3, -1, .25}, {.3, 1, .25}, {-1.7, 1, .25}};
  const Model stock = extruded_rectangle(corners);
  require(std::ranges::any_of(stock.vertices, [](const Vertex &point) {
    return point.position.x == std::nextafter(.3, 1.);
  }), "The legacy box fixture must retain its endpoint roundoff before the Boolean");

  // The saved Blender transform, including the rounding in its affine frame.
  const Affine rotate{
      {{{0x1.e733e9ed55148p-1, 0, -0x1.3ad129f3effe5p-2},
        {0, 1, 0},
        {0x1.3ad129f3effe5p-2, 0, 0x1.e733e9ed55148p-1}}},
      {-0x1.3ad129f3effe5p-2, 0, 0x1.8cc1612aaeb8p-5}};
  std::string error;
  const auto tilted = apply_affine_source(cylinder(), std::span(&rotate, 1), &error);
  require(bool(tilted), error);
  Model source;
  const auto tool = append(source, *tilted);
  const auto legacy = append(source, stock);
  const auto snapshot = encode(source, {});
  const auto reopened = decode(snapshot.data(), snapshot.size(), &error);
  require(bool(reopened), error);
  const auto united = boolean_editor_analytic_bodies(
      reopened->model, tool, legacy, BooleanOperation::Union, &error);
  require(united && united->shells.size() == 1, "Legacy tilted tangent union: " + error);
  require(validate_source_body(united->model, united->shells.front().front(), &error), error);
  expect_point(united->model, {-1.5, 0, 1}, true);
  expect_point(united->model, {.5, 0, 1}, true);
  expect_point(united->model, {.5, .95, 1}, false);
  require(encode(reopened->model, {}) == snapshot, "Legacy recovery mutated the saved inputs");
}

static void check_union_along_tangent_rim()
{
  std::string error;
  const auto scaled_box = [&](Vec3 center, Vec3 scale) {
    Affine transform;
    transform.columns = {{{scale.x, 0, 0}, {0, scale.y, 0}, {0, 0, scale.z}}};
    transform.translation = center;
    auto body = apply_affine_source(box(), std::span(&transform, 1), &error);
    require(bool(body), error);
    return std::move(*body);
  };
  Model source;
  const auto support = append(source, scaled_box({1.25, .5, -.5}, {.5, .25, 1}));
  const auto swept = append(source, cylinder({2.5, .5, -.25}, {.375, 0, 0}, {0, .375, 0}));
  const auto separate = run(source, support, swept, BooleanOperation::Union);
  require_success(separate, "Separate box and cylinder");

  source = *separate.model;
  const auto existing = face_ids(source);
  const auto bridge = append(source, scaled_box({2, .5, -.375}, {.5, .375, .8125}));
  const auto original = encode(source, {});
  const auto result = run(source, existing, bridge, BooleanOperation::Union);
  require_success(result, "Box joining a cylinder along its tangent rim");
  const auto ids = face_ids(*result.model);
  const auto assembled = assemble_native_faces(*result.model, ids, true, &error);
  require(assembled && assembled->shells.size() == 1,
          "Tangent rim union must make one closed shell: " + error);
  expect_point(*result.model, {1, .5, 0}, true);
  expect_point(*result.model, {2.25, .1875, 0}, true);
  expect_point(*result.model, {2.75, .5, 0}, true);
  expect_point(*result.model, {2.75, .875, 0}, false);
  require(encode(source, {}) == original, "Tangent rim union modified its source");
}

static void check_rotated_spline_wall_booleans(double offset)
{
  using State = PointClassification;
  Model source = swept_polynomial_profile(CurveKind::RationalQuadratic, false);
  const auto first = face_ids(source);
  const Model cubic = swept_polynomial_profile(CurveKind::Cubic, false);
  Selection selected;
  selected.mode = 4;
  selected.faces = face_ids(cubic);
  Affine pose;
  pose.columns = {{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}}};
  pose.translation = {offset, .25, .25};
  std::string error;
  const auto turned = transform_selected(cubic, selected, pose, &error);
  require(bool(turned), error);
  const auto second = append(source, turned->model);
  const auto original = encode(source, {});
  const std::array points{Vec3{0, 0, 1}, Vec3{-1, 0, 1}, Vec3{0, 1.5, 1}, Vec3{0, 2, 1}};
  const std::array operations{BooleanOperation::Union, BooleanOperation::Intersect,
                              BooleanOperation::Subtract, BooleanOperation::Subtract};
  const std::array expected{
      std::vector{State::Inside, State::Inside, State::Inside, State::Outside},
      std::vector{State::Inside, State::Outside, State::Outside, State::Outside},
      std::vector{State::Outside, State::Inside, State::Outside, State::Outside},
      std::vector{State::Outside, State::Outside, State::Inside, State::Outside}};
  for (size_t i = 0; i < operations.size(); ++i) {
    const bool reverse = i == operations.size() - 1;
    const auto result = run(source, reverse ? second : first, reverse ? first : second, operations[i]);
    audit_result(result, "Rotated rational and cubic walls");
    require(result.status == BooleanStatus::Success &&
                result.diagnostics.path == BooleanPath::AnalyticRegions,
            "Two rotated swept walls could not be joined: " + result.message);
    const auto stored = encode(*result.model, {});
    const auto reopened = decode(stored.data(), stored.size(), &error);
    require(reopened && encode(reopened->model, {}) == stored,
            "Rotated spline result changed on native reload: " + error);
    const auto ids = face_ids(reopened->model);
    require(bool(assemble_native_faces(reopened->model, ids, true, &error)),
            "Rotated spline result was not closed: " + error);
    require(classify_body_points(reopened->model, ids, points, {}, &error) == expected[i],
            "Rotated spline result kept the wrong material: " + error);
  }
  require(encode(source, {}) == original, "The solver changed the uncut swept operands");
}

static void check_rounded_sweep_isoline()
{
  // Converting this power-basis cubic to Bézier controls rounds the 1/3
  // coordinates. The weighted rim has a nonrepresentable plane-root parameter.
  const std::array samples{Vec3{0, -.5, 1}, Vec3{-.75, -.5, 1}, Vec3{0, -.5, 2.25}};
  using State = PointClassification;
  for (CurveKind kind : {CurveKind::Cubic, CurveKind::RationalQuadratic}) {
    Model source = swept_polynomial_profile(kind, false, 2);
    const auto swept = face_ids(source);
    const auto cutter = append(source, box({.5, -.5, .5}));
    const auto result = run(source, swept, cutter, BooleanOperation::Intersect);
    require(result.status == BooleanStatus::Success,
            "Rounded extrusion chart lost the original rim contact: " + result.message);
    std::string error;
    const Model &model = *result.model;
    const auto faces = face_ids(model);
    require(validate_source_body(model, faces.front(), &error),
            "Rounded extrusion chart opened the result: " + error);
    require(classify_body_points(model, faces, samples, {}, &error) ==
                std::vector{State::Inside, State::Outside, State::Outside},
            "Rounded extrusion chart kept incorrect material: " + error);
  }
}

static void check_filleted_box_booleans()
{
  using State = PointClassification;
  const std::array samples{Vec3{.25, -.5, .5},
                           Vec3{-.6, -.5, .5},
                           Vec3{0, -1.5, .5},
                           Vec3{0, -.99, .01},
                           Vec3{3, 0, 3}};
  for (bool all_edges : {false, true}) {
    Model source = box();
    Selection selected;
    selected.mode = 2;
    for (const Edge &e : source.edges) {
      const Vec3 a = vertex(source, e.vertices[0])->position;
      const Vec3 b = vertex(source, e.vertices[1])->position;
      if (all_edges || (a.y == -1 && b.y == -1 && a.z == 0 && b.z == 0)) {
        selected.edges.push_back(e.id);
      }
    }
    std::string error;
    const auto filleted = fillet(source, selected, .25, 2, &error);
    require(bool(filleted), "Could not create fillet fixture: " + error);
    source = filleted->model;
    const auto stock = face_ids(source);
    const auto cutter = append(source, box({.5, -1, -.75}));
    const auto original = encode(source, {});
    for (bool swapped : {false, true}) {
      for (BooleanOperation op : {BooleanOperation::Intersect,
                                  BooleanOperation::Union,
                                  BooleanOperation::Subtract})
      {
        const auto result = run(source, swapped ? cutter : stock, swapped ? stock : cutter, op);
        require(result.status == BooleanStatus::Success,
                "Filleted box Boolean failed: " + result.message);
        const auto bytes = encode(*result.model, {});
        const auto reopened = decode(bytes.data(), bytes.size(), &error);
        require(bool(reopened), "Could not reopen filleted Boolean result: " + error);
        const Model &model = reopened->model;
        const auto ids = face_ids(model);
        require(validate_source_body(model, ids.front(), &error),
                "Filleted Boolean opened the boundary: " + error);
        const bool both = op != BooleanOperation::Subtract;
        const bool stock_only = op == BooleanOperation::Union ||
                                (op == BooleanOperation::Subtract && !swapped);
        const bool tool_only = op == BooleanOperation::Union ||
                               (op == BooleanOperation::Subtract && swapped);
        require(classify_body_points(model, ids, samples, {}, &error) ==
                    std::vector{both ? State::Inside : State::Outside,
                                stock_only ? State::Inside : State::Outside,
                                tool_only ? State::Inside : State::Outside,
                                tool_only ? State::Inside : State::Outside,
                                State::Outside},
                "Filleted Boolean kept incorrect material: " + error);
      }
    }
    require(encode(source, {}) == original, "Filleted Boolean changed its input");
  }
}

static void check_aligned_rounded_solids()
{
  Model source = box();
  Selection edges;
  edges.mode = 2;
  for (const Edge &edge : source.edges) {
    edges.edges.push_back(edge.id);
  }
  std::string error;
  const auto rounded = fillet(source, edges, .25, 3, &error);
  require(bool(rounded), "Could not build the aligned rounded solid: " + error);
  source = rounded->model;
  const auto first = face_ids(source);
  Affine shift;
  shift.translation = {0, .625, 0};
  const auto copy = apply_affine_source(source, std::span(&shift, 1), &error);
  require(bool(copy), "Could not translate the rounded solid: " + error);
  const auto second = append(source, *copy);
  const auto original = encode(source, {});
  // Integrate the inner box, six slabs, twelve quarter-cylinder strips,
  // and eight ball octants. The overlap changes only the inner Y length.
  const auto rounded_volume = [](const double y) {
    constexpr double x = 1.5, z = 1.5, r = .25;
    return x * y * z + 2 * r * (x * y + y * z + z * x) + std::numbers::pi * r * r * (x + y + z) +
           4 * std::numbers::pi * r * r * r / 3;
  };
  const double overlap = rounded_volume(1.5 - .625);
  const double remainder = rounded_volume(1.5) - overlap;
  const auto check = [&](const BooleanResult &result, double expected, double low, double high) {
    require(result.succeeded() && !result.model->faces.empty(),
            "Aligned rounded-solid Boolean failed: " + result.message);
    require(result.face_sources.size() == result.model->faces.size(),
            "Aligned rounded-solid Boolean lost source face assignments");
    const auto payload = encode(*result.model, {});
    const auto reopened = decode(payload.data(), payload.size(), &error);
    require(bool(reopened), "Could not reopen the aligned rounded-solid result: " + error);
    const Model &model = reopened->model;
    require(validate_source_body(model, model.faces.front().id, &error),
            "Aligned rounded-solid Boolean opened the shell: " + error);
    require(std::ranges::any_of(model.surfaces,
                                [](const Surface &s) { return s.kind == SurfaceKind::Sphere; }) &&
                std::ranges::any_of(model.surfaces,
                                    [](const Surface &s) { return s.kind == SurfaceKind::Ruled; }),
            "Aligned rounded-solid Boolean lost the analytic fillet supports");
    const auto mesh = tessellate(model, 128, &error, false);
    require(bool(mesh) && !mesh->positions.empty(),
            "Aligned rounded-solid display failed: " + error);
    double measured = 0;
    for (const auto &polygon : mesh->polygons) {
      const Vec3 a = mesh->positions[polygon.front()];
      for (size_t j = 1; j + 1 < polygon.size(); ++j) {
        measured += dot(a, cross(mesh->positions[polygon[j]], mesh->positions[polygon[j + 1]])) /
                    6;
      }
    }
    const auto limits = std::ranges::minmax_element(mesh->positions, {}, &Vec3::y);
    require(std::abs(measured - expected) < .005 && std::abs(limits.min->y - low) < 1e-9 &&
                std::abs(limits.max->y - high) < 1e-9,
            "Aligned rounded-solid Boolean kept incorrect material");
  };
  check(
      run(source, first, second, BooleanOperation::Union), rounded_volume(1.5 + .625), -1, 1.625);
  check(run(source, first, second, BooleanOperation::Subtract), remainder, -1, -.125);
  check(run(source, second, first, BooleanOperation::Subtract), remainder, .75, 1.625);
  check(run(source, first, second, BooleanOperation::Intersect), overlap, -.375, 1);
  const auto split = split_closed_bodies_results(source, first, second);
  check(split[0], remainder, -1, -.125);
  check(split[1], overlap, -.375, 1);
  const auto section = section_surface_components(source, first, second, &error);
  require(section && section->faces.empty() && !section->edges.empty(),
          "Aligned rounded-solid Section did not return wire curves: " + error);
  std::map<Id, int> incidence;
  std::array<int, 2> station_edges{};
  for (const Edge &edge : section->edges) {
    ++incidence[edge.vertices[0]];
    ++incidence[edge.vertices[1]];
    const double a = vertex(*section, edge.vertices[0])->position.y;
    const double b = vertex(*section, edge.vertices[1])->position.y;
    require(std::abs(a - b) < 1e-12 && (std::abs(a + .125) < 1e-12 || std::abs(a - .75) < 1e-12),
            "Aligned rounded-solid Section left an overlap boundary");
    ++station_edges[a > 0];
  }
  require(station_edges[0] > 0 && station_edges[1] > 0 &&
              std::ranges::all_of(incidence, [](const auto &item) { return item.second == 2; }),
          "Aligned rounded-solid Section left open wire ends");
  require(encode(source, {}) == original, "Aligned rounded-solid Boolean changed its source");
}

static void check_ruled_wall_with_distinct_weights()
{
  auto source = swept_polynomial_profile(CurveKind::RationalQuadratic, false);
  for (const Face &face : source.faces) {
    auto support = std::find_if(source.surfaces.begin(), source.surfaces.end(),
                                [&](const Surface &s) { return s.id == face.surface; });
    if (support->kind == SurfaceKind::Extrusion) {
      const Id upper = edge(source, face.outer[2].edge)->curve;
      auto profile = std::find_if(source.curves.begin(), source.curves.end(),
                                  [&](const Curve &c) { return c.id == upper; });
      profile->w.y = .75;
      support->kind = SurfaceKind::Ruled;
      support->other_curve = upper;
    }
  }
  std::string error;
  require(validate_source_body(source, source.faces.front().id, &error),
          "Distinct-weight ruled fixture is invalid: " + error);
  const auto stock = face_ids(source);
  const auto cutter = append(source, box({1, -.5, .5}));
  const auto original = encode(source, {});
  using State = PointClassification;
  const std::array samples{Vec3{.4, 0, 1}, Vec3{-.4, 0, 1}, Vec3{.4, 0, 2.25}};
  for (BooleanOperation op : {BooleanOperation::Intersect,
                              BooleanOperation::Subtract,
                              BooleanOperation::Union})
  {
    const auto result = run(source, stock, cutter, op);
    require(result.status == BooleanStatus::Success,
            "Distinct-weight ruled wall Boolean failed: " + result.message);
    const auto bytes = encode(*result.model, {});
    const auto reopened = decode(bytes.data(), bytes.size(), &error);
    require(bool(reopened), "Could not reopen distinct-weight ruled wall: " + error);
    const Model &model = reopened->model;
    const auto ids = face_ids(model);
    require(validate_source_body(model, ids.front(), &error),
            "Distinct-weight ruled wall opened the result: " + error);
    require(classify_body_points(model, ids, samples, {}, &error) ==
                std::vector{op == BooleanOperation::Subtract ? State::Outside : State::Inside,
                            op == BooleanOperation::Intersect ? State::Outside : State::Inside,
                            op == BooleanOperation::Union ? State::Inside : State::Outside},
            "Distinct-weight ruled wall kept incorrect material: " + error);
    if (op == BooleanOperation::Intersect) {
      // This slice crosses a saved fitted rim and a straight generator.
      // Their native parameters round independently of the chart section.
      Model saved_cut = model;
      Affine wider;
      wider.columns = {{{3, 0, 0}, {0, 3, 0}, {0, 0, 1}}};
      auto slice = apply_affine_source(box({0, 0, .75}), std::span(&wider, 1), &error);
      require(bool(slice), "Could not build the weighted wall recut tool: " + error);
      const auto slice_ids = append(saved_cut, std::move(*slice));
      const auto saved = encode(saved_cut, {});
      const auto recut = run(saved_cut, ids, slice_ids, BooleanOperation::Intersect);
      audit_result(recut, "Plane across the saved weighted wall");
      require(recut.status == BooleanStatus::Success,
              "Could not slice the saved weighted wall: " + recut.message);
      const auto result_ids = face_ids(*recut.model);
      const std::array recut_samples{Vec3{.4, -.5, 1}, Vec3{.4, -.5, .625}, Vec3{2, 0, 1}};
      const bool closed = validate_source_body(*recut.model, result_ids.front(), &error);
      require(closed, "Saved weighted wall slice did not close: " + error);
      const auto membership = classify_body_points(*recut.model, result_ids, recut_samples, {}, &error);
      require(membership == std::vector{State::Inside, State::Outside, State::Outside},
              "Saved weighted wall slice kept the wrong material: " + error);
      require(encode(saved_cut, {}) == saved, "Saved weighted wall slice changed its input");
    }
  }
  require(encode(source, {}) == original, "Distinct-weight ruled wall Boolean changed its input");
}

static void check_plane_crossing_fitted_seams()
{
  std::string error;
  Model source;
  const auto first = append(source, cylinder());
  const auto second = append(source, cylinder({.5, 0, 0}));
  const auto joined = run(source, first, second, BooleanOperation::Union);
  require_success(joined, "Stock with two curved walls");
  auto stock = boolean_partition_periodic_faces(*joined.model, &error);
  require(bool(stock), "Could not prepare mapped stock: " + error);

  size_t visits = 0;
  std::map<Id, std::vector<Id>> supports;
  for (Face &f : stock->faces) {
    if (surface(*stock, f.surface)->kind != SurfaceKind::Cylinder) {
      continue;
    }
    detail::prepare_cylinder_trim_chart(*stock, f, visits);
    for (const Coedge &use : f.outer) {
      supports[use.edge].push_back(f.surface);
    }
  }
  size_t fitted = 0;
  for (const Edge &e : stock->edges) {
    const auto &incident = supports[e.id];
    if (incident.size() != 2 || incident[0] == incident[1]) {
      continue;
    }
    auto spatial = std::find_if(stock->curves.begin(), stock->curves.end(), [&](const Curve &c) {
      return c.id == e.curve;
    });
    require(spatial != stock->curves.end() && spatial->kind == CurveKind::Line,
            "Missing original generator between terminal curved walls");
    const auto [lo, hi] = std::minmax(e.start, e.end);
    const Vec3 a = evaluate(*spatial, lo), b = evaluate(*spatial, hi);
    // Simulate the bounded error of a saved seam fit. The original vertices
    // and the two independently checked surface maps stay in place.
    const Vec3 offset{3e-10, 1e-10, 0};
    auto spline = bspline_curve({3,
                                 {lo, lo, lo, lo, hi, hi, hi, hi},
                                 {a, a + (b - a) / 3 + offset, b + (a - b) / 3 + offset, b},
                                 {1, 1, 1, 1}},
                                &error);
    require(bool(spline), "Could not construct fitted seam: " + error);
    spline->id = spatial->id;
    *spatial = std::move(*spline);
    ++fitted;
  }
  require(fitted == 2 && validate_source(*stock, &error), "Invalid fitted stock: " + error);
  const auto stored = encode(*stock, {});
  auto reopened = decode(stored.data(), stored.size(), &error);
  require(reopened && encode(reopened->model, {}) == stored,
          "Could not reopen fitted stock: " + error);
  const auto stock_faces = face_ids(reopened->model);

  const Model box_source = box();
  Selection selected;
  selected.mode = 4;
  selected.faces = face_ids(box_source);
  Affine stretch;
  stretch.columns = {{{2, 0, 0}, {0, 2, 0}, {0, 0, 1}}};
  stretch.translation = {0, 0, -1};
  const auto tool = transform_selected(box_source, selected, stretch, &error);
  require(bool(tool), "Could not build crossing cutter: " + error);
  const auto cutter_faces = append(reopened->model, tool->model);
  const auto original = encode(reopened->model, {});
  const auto result = run(reopened->model, stock_faces, cutter_faces, BooleanOperation::Intersect);
  audit_result(result, "Plane cut crossing two fitted seams");
  require(result.status == BooleanStatus::Success, "Plane cut failed: " + result.message);
  require(validate_source(*result.model, &error), "Invalid fitted recut: " + error);
  for (const Face &f : result.model->faces) {
    require(validate_source_body(*result.model, f.id, &error), "Open fitted recut: " + error);
  }
  expect_point(*result.model, {-.5, 0, .5}, true);
  expect_point(*result.model, {1.25, 0, .5}, true);
  expect_point(*result.model, {-.5, 0, 1.5}, false);
  expect_point(*result.model, {-1.25, 0, .5}, false);
  require(encode(reopened->model, {}) == original, "Fitted recut edited the input curves");
}

static Vec3 tilt(Vec3 p)
{
  // Coefficients captured from the actual editor rotation. Preserve their
  // stored rounding so this fixture exercises its boundary-map identity path.
  constexpr double cosine = .60000000953674282,sine = .79999999284744272;
  return {p.x,cosine*p.y-sine*p.z,sine*p.y+cosine*p.z};
}

static void check_transverse_curved_boolean(double cosine,
                                            double sine,
                                            bool rotate_rims = false,
                                            double upright_phase = 0)
{
  std::string error;
  const auto operand = [&](double x, double angle) {
    Model body = cylinder({x, 0, 0});
    if (angle == 0) {
      return body;
    }
    // Keep the same solid while moving its periodic seam.
    Selection faces;
    faces.mode = 4;
    faces.faces = face_ids(body);
    Affine phase;
    const double c = rotate_rims ? 0 : std::cos(angle);
    const double s = rotate_rims ? 1 : std::sin(angle);
    phase.columns = {{{c, s, 0}, {-s, c, 0}, {0, 0, 1}}};
    phase.translation = {x - c * x, -s * x, 0};
    auto rotated = transform_selected(body, faces, phase, &error);
    require(bool(rotated), "Could not move the periodic trim seam: " + error);
    return std::move(rotated->model);
  };
  const Model raw = operand(2.5, rotate_rims ? std::numbers::pi / 2 : 0);
  Selection selected;
  selected.mode = 4;
  selected.faces = face_ids(raw);
  Affine rotation;
  rotation.columns = {{{1, 0, 0}, {0, cosine, sine}, {0, -sine, cosine}}};
  rotation.translation = {0, sine, 1 - cosine};
  const auto tilted = transform_selected(raw, selected, rotation, &error);
  require(bool(tilted), "Could not tilt the curved operand: " + error);
  const Model upright = operand(1.25, rotate_rims ? std::numbers::pi / 2 : upright_phase);
  Model source;
  // Put the periodic-crossing case in the order used by the editor when
  // the upright cylinder is active. Its chosen cutter can change face IDs.
  auto first = append(source, upright_phase ? upright : tilted->model);
  auto second = append(source, upright_phase ? tilted->model : upright);
  if (upright_phase) {
    std::swap(first, second);
  }
  const auto original = encode(source, {});
  for (const auto op :
       {BooleanOperation::Union, BooleanOperation::Intersect, BooleanOperation::Subtract})
  {
    const auto result = run(source, first, second, op);
    audit_result(result, "Transverse curved Boolean");
    require(result.status == BooleanStatus::Success,
            "Transverse curved Boolean failed: " + result.message);
    require(validate_source(*result.model, &error), "Invalid transverse curved result: " + error);
    require(std::any_of(result.model->curves.begin(),
                        result.model->curves.end(),
                        [](const Curve &c) { return c.kind == CurveKind::BSpline; }),
            "Transverse curved cut lost its native fitted seam");
    for (const Face &f : result.model->faces) {
      require(validate_source_body(*result.model, f.id, &error),
              "Open transverse curved result: " + error);
    }
    expect_point(*result.model, {1.9, 0, 1}, op != BooleanOperation::Subtract);
    expect_point(*result.model, {2.5, 0, 1}, op != BooleanOperation::Intersect);
    expect_point(*result.model, {1.25, 0, 1}, op == BooleanOperation::Union);
    expect_point(*result.model, {4.125, 0, 1}, false);
    const auto bytes = encode(*result.model, {});
    const auto reopened = decode(bytes.data(), bytes.size(), &error);
    require(reopened && encode(reopened->model, {}) == bytes,
            "Transverse seam failed storage: " + error);
    require(encode(source, {}) == original, "Transverse curved Boolean edited its operands");
  }
}

static void tilt_model(Model &model)
{
  for (auto &v : model.vertices) v.position = tilt(v.position);
  for (auto &c : model.curves) { c.origin = tilt(c.origin); c.u = tilt(c.u); c.v = tilt(c.v); }
  for (auto &s : model.surfaces) { s.origin = tilt(s.origin); s.u = tilt(s.u); s.v = tilt(s.v); s.w = tilt(s.w); }
}
static Model check_diagonal_editable_pair(Vec3 origin,Vec3 offset,bool rotated = false)
{
  Model source;
  const auto a = append(source,cylinder(origin)),b = append(source,cylinder(origin+offset));
  if (rotated) tilt_model(source);
  const auto before = encode(source,{});
  std::optional<Model> united;
  for (bool swap : {false,true}) for (auto op :
       {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
    const auto result = run(source,swap ? b : a,swap ? a : b,op);
    require_success(result,"Diagonal editable native Boolean");
    require(result.diagnostics.path == BooleanPath::AnalyticRegions,
            "Diagonal pair bypassed the native analytic region solver");
    for (double x : {-.7,.2,.7,1.3,1.8,2.6}) for (double y : {-.51,.13,.73}) {
      const bool first = x*x+y*y < 1,second = (x-offset.x)*(x-offset.x)+(y-offset.y)*(y-offset.y) < 1;
      const bool inside = op == BooleanOperation::Union ? first || second :
                          op == BooleanOperation::Intersect ? first && second : swap ? second && !first : first && !second;
      const Vec3 point = origin+Vec3{x,y,1};
      expect_point(*result.model,rotated ? tilt(point) : point,inside);
    }
    std::string error;
    const auto display = tessellate(*result.model,64,&error);
    require(bool(display),"Diagonal native result failed display: "+error);
    std::map<std::pair<int,int>,int> edges;
    for (const auto &polygon : display->polygons) for (size_t i = 0; i < polygon.size(); ++i)
      ++edges[std::minmax(polygon[i],polygon[(i+1)%polygon.size()])];
    for (const auto &[id,count] : edges) require(count == 2,"Diagonal native display lost a closed edge");
    const auto bytes = encode(*result.model,{}); const auto restored = decode(bytes.data(),bytes.size(),&error);
    require(restored && encode(restored->model,{}) == bytes && encode(source,{}) == before,
            "Diagonal native Boolean lost persistence or changed its input");
    if (!swap && op == BooleanOperation::Union) united = *result.model;
  }
  require(bool(united),"Diagonal native pair lost its verified union");
  return std::move(*united);
}

int main()
{
  /* Plane/linear operands give exact overlap volumes and unambiguous membership probes. */
  Model planar_source;
  const std::vector<Id> left = append(planar_source, box());
  const std::vector<Id> right = append(planar_source, box({.5, 0, 0}));
  const auto planar_bytes = encode(planar_source, {});
  for (const BooleanOperation operation :
       {BooleanOperation::Union, BooleanOperation::Subtract, BooleanOperation::Intersect})
  {
    const BooleanResult result = run(planar_source, left, right, operation);
    require_success(result, "Overlapping planar boxes");
    const double expected_volume = operation == BooleanOperation::Union    ? 10 :
                                   operation == BooleanOperation::Subtract ? 2 :
                                                                             6;
    require(std::abs(volume(*result.model) - expected_volume) < 1e-9,
            "Planar set operation returned the wrong volume");
    expect_point(*result.model, {-.75, 0, 1}, operation != BooleanOperation::Intersect);
    expect_point(*result.model, {.75, 0, 1}, operation != BooleanOperation::Subtract);
    expect_point(*result.model, {1.25, 0, 1}, operation == BooleanOperation::Union);

    const auto result_bytes = encode(*result.model, {});
    std::string error;
    const auto restored = decode(result_bytes.data(), result_bytes.size(), &error);
    require(bool(restored), "Boolean result failed native encode/decode: " + error);
    require(encode(restored->model, restored->selection) == result_bytes,
            "Boolean result changed during native encode/decode");
  }
  require(encode(planar_source, {}) == planar_bytes, "Planar operations changed source bytes");
  const auto source_roundtrip = decode(planar_bytes.data(), planar_bytes.size());
  require(bool(source_roundtrip) &&
              encode(source_roundtrip->model, source_roundtrip->selection) == planar_bytes,
          "Native Boolean operands failed encode/decode round trip");

  /* Empty intersection is a valid operation outcome, distinct from solver failure. */
  Model disjoint;
  const auto da = append(disjoint, box()), db = append(disjoint, box({4, 0, 0}));
  const auto disjoint_bytes = encode(disjoint, {});
  const BooleanResult empty = run(disjoint, da, db, BooleanOperation::Intersect);
  require(empty.status == BooleanStatus::Empty && empty.succeeded() && empty.model &&
              empty.model->faces.empty(),
          "Disjoint intersection was not reported as intentional Empty");
  audit_result(empty, "Disjoint intersection");
  require(encode(disjoint, {}) == disjoint_bytes, "Empty intersection mutated source bytes");

  /* The empty operand obeys all set identities in either operand position. */
  Model one_body_source;
  const auto one_body = append(one_body_source, box());
  const std::vector<Id> no_faces;
  auto check_identity = [&](const std::vector<Id> &a,
                            const std::vector<Id> &b,
                            const BooleanOperation operation,
                            const bool expect_body,
                            const std::string &label) {
    const BooleanResult result = run(one_body_source, a, b, operation);
    audit_result(result, label);
    require(result.status == (expect_body ? BooleanStatus::Success : BooleanStatus::Empty),
            label + " returned the wrong empty-operand identity status");
    if (expect_body) {
      require_success(result, label);
      require(std::abs(volume(*result.model) - 8) < 1e-9,
              label + " changed the nonempty operand volume");
      expect_point(*result.model, {0, 0, 1}, true);
      expect_point(*result.model, {1.5, 0, 1}, false);
    }
  };
  check_identity(no_faces, one_body, BooleanOperation::Union, true, "Empty union body");
  check_identity(one_body, no_faces, BooleanOperation::Union, true, "Body union empty");
  check_identity(no_faces, one_body, BooleanOperation::Subtract, false, "Empty subtract body");
  check_identity(one_body, no_faces, BooleanOperation::Subtract, true, "Body subtract empty");
  check_identity(no_faces, one_body, BooleanOperation::Intersect, false, "Empty intersect body");
  check_identity(one_body, no_faces, BooleanOperation::Intersect, false, "Body intersect empty");

  /* The same complete body on both sides follows the ordinary set identities. */
  for (const auto &[operation, should_be_body] : {std::pair{BooleanOperation::Union, true},
                                                  std::pair{BooleanOperation::Intersect, true},
                                                  std::pair{BooleanOperation::Subtract, false}})
  {
    const BooleanResult same = run(one_body_source, one_body, one_body, operation);
    audit_result(same, "Self Boolean");
    require(same.status == (should_be_body ? BooleanStatus::Success : BooleanStatus::Empty),
            "Self Boolean violated its set-operation identity");
    if (should_be_body) {
      require_success(same, "Self Boolean");
      require(std::abs(volume(*same.model) - 8) < 1e-9, "Self Boolean changed body volume");
      expect_point(*same.model, {0, 0, 1}, true);
      expect_point(*same.model, {1.5, 0, 1}, false);
    }
  }

  /* Invalid identifiers, duplicate/overlapping face membership, and partial shells fail clearly.
   */
  auto require_invalid = [&](const BooleanResult &result, const std::string &label) {
    audit_result(result, label);
    require(result.status == BooleanStatus::InvalidInput,
            label + " was not rejected as InvalidInput: " + result.message);
  };
  require_invalid(run(planar_source, {999999}, right, BooleanOperation::Union), "Missing face ID");
  auto duplicate = left;
  duplicate.push_back(duplicate.front());
  require_invalid(run(planar_source, duplicate, right, BooleanOperation::Union),
                  "Duplicate face ID");
  require_invalid(run(planar_source, left, {left.front()}, BooleanOperation::Union),
                  "Overlapping operand face sets");
  auto incomplete = left;
  incomplete.pop_back();
  require_invalid(run(planar_source, incomplete, right, BooleanOperation::Union),
                  "Incomplete body face set");
  require_invalid(run(planar_source, left, right, static_cast<BooleanOperation>(255)),
                  "Invalid operation enum");

  const Model zero_source;
  require_invalid(run(zero_source, {1}, {2}, BooleanOperation::Union), "Zero source");
  Model invalid_source = box();
  invalid_source.faces.pop_back();
  require_invalid(run(invalid_source,
                      face_ids(invalid_source),
                      face_ids(invalid_source),
                      BooleanOperation::Union),
                  "Open invalid source");
  Model flipped_source = box();
  flipped_source.faces.front().outer.front().reversed =
      !flipped_source.faces.front().outer.front().reversed;
  const auto flipped_ids = face_ids(flipped_source);
  require_invalid(run(flipped_source, flipped_ids, flipped_ids, BooleanOperation::Union),
                  "Orientation-flipped source face");
  require(encode(planar_source, {}) == planar_bytes,
          "Rejected invalid-input cases mutated source bytes");

  /* The editable adapter prepares native charts/maps without storing auxiliary
   * maps in the editor result. Every supported operation uses the general path. */
  Model curved_source;
  const auto curved_a = append(curved_source, cylinder());
  const auto curved_b = append(curved_source, cylinder({.5, 0, 0}));
  const auto curved_bytes = encode(curved_source, {});
  std::string ancestry_error;
  const auto prepared = boolean_partition_periodic_face_charts(curved_source,&ancestry_error);
  require(prepared && prepared->parents.size() == prepared->model.faces.size(),
          "Periodic preparation lost explicit source-face ancestry: "+ancestry_error);
  std::map<Id,size_t> children;
  for (const auto &parent : prepared->parents) {
    require(face(prepared->model,parent.face) && face(curved_source,parent.source),
            "Periodic ancestry refers to a nonexistent face");
    ++children[parent.source];
  }
  for (const Face &f : curved_source.faces)
    require(children[f.id] == (surface(curved_source,f.surface)->kind == SurfaceKind::Extrusion ? 2 : 1),
            "Periodic chart split lost operand ownership or an unchanged source face");
  {
    const Model tilted = cylinder({.5, .25, -1.75}, {std::cos(.0625), 0, -std::sin(.0625)});
    auto split = boolean_partition_periodic_face_charts(tilted, &ancestry_error);
    require(bool(split), "Could not prepare the tilted native sweep: " + ancestry_error);
    size_t charts = 0;
    size_t visits = 0;
    for (Face &face : split->model.faces) {
      if (surface(split->model, face.surface)->kind != SurfaceKind::Cylinder) {
        continue;
      }
      ++charts;
      detail::prepare_cylinder_trim_chart(split->model, face, visits);
      std::map<Id, Vec3> endpoints;
      for (const Coedge &use : face.outer) {
        require(bool(use.parameter_curve), "The tilted cylinder chart lost a swept border map");
        const Edge &rim = *edge(split->model, use.edge);
        for (int i = 0; i < 2; ++i) {
          const Vec3 uv = evaluate(*use.parameter_curve, i == 0 ? rim.start : rim.end);
          const auto [point, inserted] = endpoints.emplace(rim.vertices[i], uv);
          require((uv.y == 0 || uv.y == 1) && (inserted || point->second == uv),
                  "The tilted sweep's rim maps disagree at a shared vertex");
        }
      }
    }
    require(charts == 2, "The tilted sweep did not produce both half charts");
  }
  Model exhausted = cylinder(); exhausted.next_id = std::numeric_limits<Id>::max()-7;
  const auto exhausted_bytes = encode(exhausted,{});
  require(!boolean_partition_periodic_face_charts(exhausted,&ancestry_error) &&
          ancestry_error.find("exhaust") != std::string::npos && encode(exhausted,{}) == exhausted_bytes,
          "Late periodic identity exhaustion published a partial chart or changed source data");
  for (bool swap : {false,true}) for (BooleanOperation op :
       {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
    const auto curved = run(curved_source,swap ? curved_b : curved_a,swap ? curved_a : curved_b,op);
    require_success(curved,"Editable overlapping cylinders");
    require(curved.diagnostics.path == BooleanPath::AnalyticRegions,
            "Editable curved Boolean bypassed the general analytic solver");
    for (const Face &f : curved.model->faces) {
      auto check_maps = [](const auto &loop) { for (const auto &use : loop)
        require(!use.parameter_curve,"Transient geometric maps leaked into the legacy editing model"); };
      check_maps(f.outer); for (const auto &hole : f.holes) check_maps(hole);
    }
    for (double x : {-.7,.2,.7,1.3,1.8}) for (double y : {-.51,.13,.73}) {
      const bool a = x*x+y*y < 1,b = (x-.5)*(x-.5)+y*y < 1;
      const bool inside = op == BooleanOperation::Union ? a || b :
                          op == BooleanOperation::Intersect ? a && b : swap ? b && !a : a && !b;
      expect_point(*curved.model,{x,y,1},inside);
    }
    std::string error;
    const auto display = tessellate(*curved.model,64,&error);
    require(bool(display),"Editable analytic result lost display support: "+error);
    std::map<std::pair<int,int>,int> counts;
    for (const auto &polygon : display->polygons) for (size_t i = 0; i < polygon.size(); ++i)
      ++counts[std::minmax(polygon[i],polygon[(i+1)%polygon.size()])];
    for (const auto &[id,count] : counts) require(count == 2,"Editable analytic display has an open/nonmanifold edge");
  }
  require(encode(curved_source, {}) == curved_bytes,
          "Editable curved-cylinder Boolean changed source bytes");

  {
    Model source;
    const auto first = append(source, cylinder());
    const auto second = append(source, cylinder());
    const auto original = encode(source, {});
    for (const BooleanOperation operation :
         {BooleanOperation::Union, BooleanOperation::Subtract, BooleanOperation::Intersect})
    {
      const auto result = run(source, first, second, operation);
      audit_result(result, "Identical closed operands");
      if (operation == BooleanOperation::Subtract) {
        require(result.status == BooleanStatus::Empty,
                "Subtracting the exact duplicate did not empty the body");
      }
      else {
        require_success(result, "Identical closed operands");
        require(result.model->faces.size() == first.size(),
                "Exact duplicates did not leave one original boundary");
        expect_point(*result.model, {0, 0, 1}, true);
        expect_point(*result.model, {2, 0, 1}, false);
      }
    }
    require(encode(source, {}) == original, "Exact duplicate Boolean changed its inputs");
  }

  {
    Model source;
    const auto first = append(source, cylinder());
    const auto second = append(source, cylinder({0, 0, 2}));
    for (const BooleanOperation operation :
         {BooleanOperation::Union, BooleanOperation::Subtract, BooleanOperation::Intersect})
    {
      const auto result = run(source, first, second, operation);
      if (operation == BooleanOperation::Intersect) {
        audit_result(result, "Extrusions sharing a complete cap");
        require(result.status == BooleanStatus::Empty, "A shared cap has no solid volume");
      }
      else {
        require_success(result, "Extrusions sharing a complete cap");
        expect_point(*result.model, {0, 0, 1}, true);
        expect_point(*result.model, {0, 0, 3}, operation == BooleanOperation::Union);
        expect_point(*result.model, {2, 0, 2}, false);
      }
    }
  }

  for (const double height : {0., .2}) {
    Model source;
    const double c = std::cos(.4), s = std::sin(.4);
    const auto first = append(source, cylinder({}, {2, 0, 0}));
    const auto second = append(source, cylinder({.5, 0, height}, {2 * c, 2 * s, 0}, {-s, c, 0}));
    for (const BooleanOperation operation :
         {BooleanOperation::Union, BooleanOperation::Subtract, BooleanOperation::Intersect})
    {
      const auto result = run(source, first, second, operation);
      require_success(result, "Rotated elliptical extrusions");
      require(result.diagnostics.path == BooleanPath::AnalyticRegions,
              "Rotated elliptical extrusions skipped the native face solver");
      for (const Vec3 point : {Vec3{0, 0, .1}, Vec3{0, 0, 1}, Vec3{.5, 0, 2.1},
                               Vec3{1.5, .85, 1}, Vec3{-1.4, -.6, 1}, Vec3{2.8, 0, 1}})
      {
        const auto [x, y, z] = std::array{point.x, point.y, point.z};
        const double u = c * (x - .5) + s * y, v = c * y - s * (x - .5);
        const bool a = 0 < z && z < 2 && x * x / 4 + y * y < 1;
        const bool b = height < z && z < height + 2 && u * u / 4 + v * v < 1;
        const bool expected = operation == BooleanOperation::Union ? a || b :
                              operation == BooleanOperation::Intersect ? a && b : a && !b;
        expect_point(*result.model, point, expected);
      }
    }
  }

  check_diagonal_editable_pair({.5,.3,0},{.5,.3,0});
  for (Vec3 offset : {Vec3{1.25,.5,0},Vec3{.5,.3,0}}) {
    Model diagonal = check_diagonal_editable_pair({},offset);
    const auto diagonal_prior = face_ids(diagonal),diagonal_next = append(diagonal,cylinder(offset*2));
    const auto diagonal_before = encode(diagonal,{});
    for (bool swap : {false,true}) for (auto op :
         {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
      const auto result = run(diagonal,swap ? diagonal_next : diagonal_prior,swap ? diagonal_prior : diagonal_next,op);
      require_success(result,"Repeated diagonal editable Boolean");
      for (double x : {-.7,.3,1.3,2.1,2.9,3.6}) for (double y : {-.5,.15,.75,1.4}) {
        const bool a = x*x+y*y < 1 || (x-offset.x)*(x-offset.x)+(y-offset.y)*(y-offset.y) < 1;
        const bool b = (x-2*offset.x)*(x-2*offset.x)+(y-2*offset.y)*(y-2*offset.y) < 1;
        expect_point(*result.model,{x,y,1},op == BooleanOperation::Union ? a || b :
                     op == BooleanOperation::Intersect ? a && b : swap ? b && !a : a && !b);
      }
      std::string error;
      const auto display = tessellate(*result.model,64,&error);
      require(bool(display),"Repeated diagonal Boolean failed display: "+error);
      std::map<std::pair<int,int>,int> counts;
      for (const auto &polygon : display->polygons) for (size_t i = 0; i < polygon.size(); ++i)
        ++counts[std::minmax(polygon[i],polygon[(i+1)%polygon.size()])];
      for (const auto &[id,count] : counts) require(count == 2,"Repeated diagonal Boolean display is open");
      const auto bytes = encode(*result.model,{});
      const auto restored = decode(bytes.data(),bytes.size(),&error);
      require(restored && encode(restored->model,{}) == bytes && encode(diagonal,{}) == diagonal_before,
              "Repeated diagonal Boolean lost persistence or changed its operands");
    }
  }

  Model rotated = check_diagonal_editable_pair({}, {1.25,0,0},true);
  const auto rotated_prior = face_ids(rotated);
  Model rotated_next = cylinder({2.5,0,0}); tilt_model(rotated_next);
  const auto rotated_fresh = append(rotated,rotated_next);
  const auto rotated_before = encode(rotated,{});
  for (bool swap : {false,true}) for (auto op :
       {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
    const auto result = run(rotated,swap ? rotated_fresh : rotated_prior,
                            swap ? rotated_prior : rotated_fresh,op);
    require_success(result,"Repeated rotated editable Boolean");
    for (double x : {-.7,.3,1.3,2.1,2.9,3.6}) for (double y : {-.51,.13,.73}) {
      const bool first = x*x+y*y < 1 || (x-1.25)*(x-1.25)+y*y < 1;
      const bool second = (x-2.5)*(x-2.5)+y*y < 1;
      const bool inside = op == BooleanOperation::Union ? first || second :
                          op == BooleanOperation::Intersect ? first && second : swap ? second && !first : first && !second;
      expect_point(*result.model,tilt({x,y,1}),inside);
    }
    std::string error;
    const auto display = tessellate(*result.model,64,&error);
    require(bool(display),"Repeated rotated display failed: "+error);
    std::map<std::pair<int,int>,int> counts;
    for (const auto &polygon : display->polygons) for (size_t i = 0; i < polygon.size(); ++i)
      ++counts[std::minmax(polygon[i],polygon[(i+1)%polygon.size()])];
    for (const auto &[id,count] : counts) require(count == 2,"Repeated rotated display is open");
    const auto bytes = encode(*result.model,{});
    const auto restored = decode(bytes.data(),bytes.size(),&error);
    require(restored && encode(restored->model,{}) == bytes && encode(rotated,{}) == rotated_before,
            "Rotated repeat lost persistence or changed its original operands");
  }
  // Invalidate both original branches so an alternate unmodified generator
  // cannot supply the rounded-rim proof. Legacy source tolerance still passes.
  Model changed_branch = rotated; std::set<Id> generator_curves;
  for (const Edge &e : rotated.edges) {
    if (curve(rotated,e.curve)->kind != CurveKind::Line) continue;
    std::set<Id> supports;
    for (const Face &f : rotated.faces) {
      const Surface &s = *surface(rotated,f.surface);
      if (s.kind != SurfaceKind::Cylinder) continue;
      for (const auto &use : f.outer) if (use.edge == e.id) supports.insert(s.id);
    }
    if (supports.size() == 2) generator_curves.insert(e.curve);
  }
  require(generator_curves.size() == 2,"Rotated source lost its original two-support generators");
  for (auto &c : changed_branch.curves) if (generator_curves.contains(c.id))
    c.origin.x = std::nextafter(c.origin.x,INFINITY);
  std::string changed_error;
  require(validate(changed_branch,&changed_error),"Altered branch fixture is invalid: "+changed_error);
  const auto changed_before = encode(changed_branch,{});
  const auto unproved = run(changed_branch,rotated_prior,rotated_fresh,BooleanOperation::Union);
  require(!unproved.succeeded() && !unproved.model && encode(changed_branch,{}) == changed_before,
          "Merely near-matching generator coefficients supplied a native boundary identity");

  // Unused discovery candidates must not split wrapped source arcs into
  // slivers or block reconciliation of a root used by actual finite cuts.
  Model legacy = legacy_arc_union();
  const auto legacy_faces = face_ids(legacy),fresh_faces = append(legacy,cylinder({1,.60000002384185791,0}));
  const auto legacy_before = encode(legacy,{});
  for (bool swap : {false,true}) for (auto op :
       {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
    const auto result = run(legacy,swap ? fresh_faces : legacy_faces,swap ? legacy_faces : fresh_faces,op);
    require_success(result,"Legacy wrapped result plus fresh body");
    for (double x : {-.71,.23,.77,1.17,1.91}) for (double y : {-.53,.19,.79,1.61}) {
      const bool a = x*x+y*y < 1 || (x-.5)*(x-.5)+(y-.30000001192092896)*(y-.30000001192092896) < 1;
      const bool b = (x-1)*(x-1)+(y-.60000002384185791)*(y-.60000002384185791) < 1;
      expect_point(*result.model,{x,y,1},op == BooleanOperation::Union ? a || b :
                   op == BooleanOperation::Intersect ? a && b : swap ? b && !a : a && !b);
    }
    for (const auto &e : result.model->edges)
      require(std::abs(e.end-e.start) > 1e-12,"Unused discovery point left a native sliver edge");
    require(encode(legacy,{}) == legacy_before,"Unused-event filtering changed native operands");
  }

  /* All three original cylinders are present, including the unused third body
   * in the first request. Ancestry must not consume its faces or lose a split wall. */
  Model chain_source;
  const auto chain_a = append(chain_source, cylinder());
  const auto chain_b = append(chain_source, cylinder({1.25, 0, 0}));
  const auto chain_c = append(chain_source, cylinder({2.5, 0, 0}));
  require(chain_a.size() == 3 && chain_b.size() == 3 && chain_c.size() == 3,
          "Three-cylinder fixture did not include all three complete bodies");
  const BooleanResult chain_first = record_fixture(
      "three-cylinder first fold", chain_source, chain_a, chain_b, BooleanStatus::Success);
  Model accumulated = *chain_first.model;
  auto prior = face_ids(accumulated);
  auto next = append(accumulated,cylinder({2.5,0,0}));
  const auto chained = run(accumulated,prior,next,BooleanOperation::Union);
  require_success(chained,"Repeated editable curved Boolean");
  expect_point(*chained.model,{2.8,.2,1},true);
  expect_point(*chained.model,{4,.2,1},false);

  {
    std::string error;
    auto prepared = boolean_partition_periodic_faces(cylinder(), &error);
    require(bool(prepared), "Could not prepare a mapped cylinder: " + error);
    size_t visits = 0;
    for (Face &f : prepared->faces) {
      if (surface(*prepared, f.surface)->kind == SurfaceKind::Cylinder) {
        detail::prepare_cylinder_trim_chart(*prepared, f, visits);
      }
    }
    // Keep one original generator as a stored spline with matching maps on
    // both walls. A subsequent cut through the other side must retain it.
    const auto seam = std::find_if(prepared->edges.begin(), prepared->edges.end(), [&](const Edge &e) {
      const Curve &c = *curve(*prepared, e.curve);
      return c.kind == CurveKind::Line && evaluate(c, e.start).x == -1;
    });
    require(seam != prepared->edges.end(), "Missing original cylinder generator");
    auto carrier = std::find_if(prepared->curves.begin(), prepared->curves.end(), [&](const Curve &c) {
      return c.id == seam->curve;
    });
    const auto [lo, hi] = std::minmax(seam->start, seam->end);
    auto spline = bspline_curve({1, {lo, lo, hi, hi},
                                 {evaluate(*carrier, lo), evaluate(*carrier, hi)}, {1, 1}}, &error);
    require(bool(spline), error);
    spline->id = carrier->id;
    *carrier = *spline;
    const auto stored = encode(*prepared, {});
    const auto reopened = decode(stored.data(), stored.size(), &error);
    require(reopened && encode(reopened->model, {}) == stored, "Mapped cylinder did not reopen: " + error);

    Model source = reopened->model;
    const auto stock = face_ids(source);
    const Model raw_tool = box({-.375, 0, 0});
    Selection selected;
    selected.mode = 4;
    selected.faces = face_ids(raw_tool);
    Affine stretch;
    stretch.columns = {{{1, 0, 0}, {0, 2, 0}, {0, 0, 2}}};
    stretch.translation = {0, 0, -1};
    const auto tool = transform_selected(raw_tool, selected, stretch, &error);
    require(bool(tool), error);
    const auto cutter = append(source, tool->model);
    const auto original = encode(source, {});
    for (const auto op : {BooleanOperation::Union, BooleanOperation::Subtract,
                          BooleanOperation::Intersect})
    {
      const auto result = run(source, stock, cutter, op);
      audit_result(result, "Boolean on a reopened cylinder with stored mapped trims");
      require(result.status == BooleanStatus::Success, "Mapped cylinder recut failed: " + result.message);
      require(validate_source(*result.model, &error), "Mapped cylinder recut is invalid: " + error);
      for (const Face &f : result.model->faces) {
        require(validate_source_body(*result.model, f.id, &error), "Mapped cylinder recut is open: " + error);
      }
      expect_point(*result.model, {-.5, 0, 1}, op != BooleanOperation::Subtract);
      expect_point(*result.model, {.875, 0, 1}, op != BooleanOperation::Intersect);
      expect_point(*result.model, {-.875, 1.5, 1}, op == BooleanOperation::Union);
      expect_point(*result.model, {2, 0, 1}, false);
      if (op == BooleanOperation::Intersect) {
        const auto fitted = std::find_if(result.model->edges.begin(), result.model->edges.end(), [&](const Edge &e) {
          return curve(*result.model, e.curve)->kind == CurveKind::BSpline;
        });
        require(fitted != result.model->edges.end(), "Recut discarded the retained spline edge");
        size_t mappings = 0;
        for (const Face &f : result.model->faces) {
          for (const Coedge &use : f.outer) {
            mappings += use.edge == fitted->id && bool(use.parameter_curve);
          }
        }
        require(mappings == 2, "Recut lost the retained edge's two native maps");
      }
    }
    require(encode(source, {}) == original, "Recut changed the reopened input geometry");
  }

  check_plane_crossing_fitted_seams();
  check_external_cylinder_tangent();
  check_polynomial_extrusion_booleans();
  check_coincident_swept_walls();
  check_legacy_rectangle_tangent_boolean();
  check_union_along_tangent_rim();
  check_coincident_sweeps_with_different_seams();
  check_swept_bodies_with_a_shared_planar_interface(false);
  check_swept_bodies_with_a_shared_planar_interface(true);
  check_swept_bodies_with_a_shared_planar_interface(false, false);
  check_swept_bodies_near_a_shared_planar_interface();
  check_swept_bodies_touching_at_a_slanted_edge();
  check_rotated_spline_wall_booleans(.25);
  check_rotated_spline_wall_booleans(.5);
  check_rounded_sweep_isoline();
  check_filleted_box_booleans();
  check_aligned_rounded_solids();
  check_ruled_wall_with_distinct_weights();

  check_transverse_curved_boolean(.9210609948463373, .38941834031369832);
  check_transverse_curved_boolean(std::cos(.15), std::sin(.15));
  check_transverse_curved_boolean(std::cos(.65), std::sin(.65));
  check_transverse_curved_boolean(std::cos(.4), std::sin(.4), true);
  // This seam meets the new intersection in the interior of its Line trim.
  check_transverse_curved_boolean(std::cos(.4), std::sin(.4), false, .9);

  Model tilted = cylinder({.5,0,0});
  auto rotate = [](Vec3 p) { return Vec3{p.x,-p.z,p.y}; };
  for (auto &v : tilted.vertices) v.position = rotate(v.position);
  for (auto &c : tilted.curves) { c.origin = rotate(c.origin); c.u = rotate(c.u); c.v = rotate(c.v); }
  for (auto &s : tilted.surfaces) { s.origin = rotate(s.origin); s.u = rotate(s.u); s.v = rotate(s.v); s.w = rotate(s.w); }
  Model crossing; const auto vertical = append(crossing,cylinder()),horizontal = append(crossing,tilted);
  const auto crossing_bytes = encode(crossing,{});
  for (const BooleanOperation operation :
       {BooleanOperation::Union, BooleanOperation::Intersect, BooleanOperation::Subtract})
  {
    const auto result = run(crossing, vertical, horizontal, operation);
    audit_result(result, "Perpendicular cylinders meeting their original rim and seam");
    require(result.status == BooleanStatus::Success && result.model &&
                result.diagnostics.path == BooleanPath::AnalyticRegions,
            "Perpendicular rim contact lost its native surface regions: " + result.message);
    std::string error;
    const auto closed = assemble_native_faces(*result.model, face_ids(*result.model), true, &error);
    require(closed && closed->shells.size() == 1,
            "Perpendicular rim contact did not create one closed shell: " + error);
    expect_point(*result.model, {.25, -.25, .5}, operation != BooleanOperation::Subtract);
    expect_point(*result.model, {.25, .5, 1.5}, operation != BooleanOperation::Intersect);
    expect_point(*result.model, {.25, -1.5, -.5}, operation == BooleanOperation::Union);
    expect_point(*result.model, {.25, 1.5, 1.5}, false);
  }
  require(encode(crossing,{}) == crossing_bytes, "Perpendicular Boolean changed its source data");

  /* First create a supported curved result by clipping a cylinder with a convex planar box.
   * Then use that Booleaned curved body as an operand with a fresh overlapping cylinder. */
  Model clipped_source;
  const auto clipped_cylinder = append(clipped_source, cylinder());
  const auto clipping_box = append(clipped_source, box({-.5, -.5, 0}));
  const auto clipped_bytes = encode(clipped_source, {});
  const BooleanResult clipped = run(
      clipped_source, clipped_cylinder, clipping_box, BooleanOperation::Intersect);
  audit_result(clipped, "Cylinder clipped by convex planar box");
  require(clipped.status == BooleanStatus::Success,
          "Cylinder/box intersection did not produce the supported Booleaned curved fixture: " +
              clipped.message);
  require_success(clipped, "Cylinder clipped by convex planar box");
  require(volume(*clipped.model) > 0, "Cylinder/box intersection lost all material");
  expect_point(*clipped.model, {0, 0, 1}, true);
  expect_point(*clipped.model, {.75, 0, 1}, false);
  require(encode(clipped_source, {}) == clipped_bytes,
          "Cylinder/box intersection mutated its native source");

  Model replay_source = *clipped.model;
  const auto booleaned_faces = face_ids(replay_source);
  const auto fresh_cylinder = append(replay_source, cylinder({.25, 0, 0}));
  const auto replay_bytes = encode(replay_source, {});
  const auto joined = record_fixture("booleaned curved body plus fresh cylinder",
                                     replay_source,
                                     booleaned_faces,
                                     fresh_cylinder,
                                     BooleanStatus::Success);
  // Volume from integrating the clipped and shifted circles at each X.
  std::string preview_error;
  const auto preview = tessellate(*joined.model, 128, &preview_error, false);
  require(bool(preview), preview_error);
  double joined_volume = 0;
  for (const auto &polygon : preview->polygons) {
    const Vec3 a = preview->positions[polygon.front()];
    for (size_t i = 1; i + 1 < polygon.size(); ++i) {
      const Vec3 b = preview->positions[polygon[i]];
      const Vec3 c = preview->positions[polygon[i + 1]];
      joined_volume += dot(a, cross(b, c)) / 6;
    }
  }
  require(std::abs(joined_volume - 7.031880) < .02,
          "The chained cylinder union changed the expected material volume");
  expect_point(*joined.model, {-.875, 0, 1}, true);
  expect_point(*joined.model, {1.125, 0, 1}, true);
  expect_point(*joined.model, {0, .99, 1}, false);
  require(encode(replay_source, {}) == replay_bytes,
          "The chained cylinder union modified its native input");

  /* The compatibility entry point must not leave stale error text after success. */
  std::string compatibility_error = "stale failure";
  const auto compatibility = boolean_bodies(
      planar_source, left, right, BooleanOperation::Union, &compatibility_error);
  require(bool(compatibility) && compatibility_error.empty(),
          "Compatibility Boolean did not clear error text after success");
  require(std::abs(volume(*compatibility) - 10) < 1e-9,
          "Compatibility Boolean returned a wrong planar union");

  std::cout << "Native Boolean contract checks passed\n";
}
