/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_classify.hh"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
using namespace blender::solid;
void check(bool value, const std::string &message)
{
  if (!value) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}
Selection append_rectangle_sketch(Model &model, double radius, Vec3 offset, double angle = 0)
{
  Selection selection;
  Id first = 0, previous = 0;
  Vec3 p[] = {{-radius, -radius, 0}, {radius, -radius, 0}, {radius, radius, 0},
              {-radius, radius, 0}};
  for (auto &v : p) {
    v = {std::cos(angle) * v.x - std::sin(angle) * v.y,
         std::sin(angle) * v.x + std::cos(angle) * v.y,
         0};
    v = v + offset;
  }
  std::string error;
  for (int i = 0; i < 4; ++i) {
    auto c = line(p[i], p[(i + 1) % 4], &error);
    check(bool(c), error);
    check(append_curve(model, *c, 0, 1, previous, i == 3 ? first : 0, false, &selection, &error),
          error);
    if (!first)
      first = model.edges.back().vertices[0];
    previous = model.edges.back().vertices[1];
  }
  return selection;
}
Model box(Vec3 offset, double angle = 0)
{
  Model sketch;
  const auto selection = append_rectangle_sketch(sketch, 1, offset, angle);
  std::string error;
  auto profile = prepare_profile(sketch, selection, &error);
  check(bool(profile), error);
  auto body = extrude(*profile, 2, &error);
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
        result += f.orientation * dot(reference,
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
int main()
{
  {
    Model source;
    std::vector<std::vector<Id>> shells;
    shells.push_back(append(source, box({})));
    shells.push_back(append(source, box({4, 0, 0})));
    shells.push_back(append(source, box({.75, 0, -.5})));
    shells.push_back(append(source, box({-4, 0, 0})));
    const auto separate = classify_cavity_shell_owners(source, shells, 2);
    check(separate && separate->size() == shells.size() &&
              (*separate)[0].index == 0 && (*separate)[1].index == 1 &&
              (*separate)[2].index == 2 && (*separate)[3].index == 3,
          "Crossing and separate shells must stay independent of the selected operands");

    Model profile;
    std::string error;
    const auto selected = append_rectangle_sketch(profile, .4, {0, 0, .75});
    const auto input = prepare_profile(profile, selected, &error);
    check(bool(input), error);
    auto cavity = extrude(*input, .5, &error);
    check(bool(cavity), error);
    for (Face &face : cavity->model.faces) {
      face.orientation = -face.orientation;
    }
    shells.push_back(append(source, std::move(cavity->model)));
    const auto enclosed = classify_cavity_shell_owners(source, shells, 2, &error);
    check(enclosed && enclosed->size() == shells.size() && (*enclosed)[4].index == 0 &&
              (*enclosed)[4].orientation == -1 && (*enclosed)[0].orientation == 1,
          "A wholly enclosed inward shell must belong to its selected outer shell: " + error);
  }
  {
    Model profile_model;
    Selection selected;
    std::string error;
    Curve round{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}};
    check(append_curve(profile_model, round, 0, 2 * std::acos(-1.), 0, 0, true, &selected, &error),
          error);
    auto profile = prepare_profile(profile_model, selected, &error);
    check(bool(profile), error);
    auto cylinder = extrude(*profile, 2, &error);
    check(bool(cylinder), error);
    Model cutter = box({});
    Selection all;
    for (const Vertex &v : cutter.vertices)
      all.vertices.push_back(v.id);
    const double angle = .37, c = std::cos(angle), s = std::sin(angle);
    Affine matrix;
    matrix.columns = {Vec3{20 * c, 0, -20 * s}, Vec3{0, 20, 0}, Vec3{20 * s, 0, 20 * c}};
    matrix.translation = {-20 * c - 20 * s, 0, 1 + 20 * s - 20 * c};
    auto tilted = transform_selected(cutter, all, matrix, &error);
    check(bool(tilted), error);
    Model source;
    auto target = append(source, cylinder->model), tool = append(source, tilted->model);
    for (int mode = 0; mode < 4; ++mode) {
      const BooleanOperation operation = mode == 0 ? BooleanOperation::Intersect :
                                         mode == 2 ? BooleanOperation::Union :
                                                     BooleanOperation::Subtract;
      const bool reverse = mode == 3;
      auto result = reverse ? boolean_bodies(source, tool, target, operation, &error) :
                              boolean_bodies(source, target, tool, operation, &error);
      check(bool(result), "Curved native Boolean against an oblique planar cutter: " + error);
      for (const Face &f : result->faces)
        check(validate_body(*result, f.id, &error), error);
      check(std::any_of(result->surfaces.begin(),
                        result->surfaces.end(),
                        [](const Surface &s) { return s.kind == SurfaceKind::Cylinder; }),
            "Oblique cutter Boolean lost analytic cylinders");
      for (double x : {-.7, -.1, .2, .7})
        for (double y : {-.4, .4})
          for (double z : {.4, 1.6}) {
            const bool in_cutter = x * c - (z - 1) * s < 0;
            const bool expected = reverse                                  ? false :
                                  operation == BooleanOperation::Union     ? true :
                                  operation == BooleanOperation::Intersect ? in_cutter :
                                                                             !in_cutter;
            const auto actual = classify_body_point(*result, {x, y, z}, {0, 0}, &error);
            check(bool(actual), error);
            check(*actual ==
                      (expected ? PointClassification::Inside : PointClassification::Outside),
                  "Curved native Boolean changed material membership");
          }
      check(bool(tessellate(*result, 64, &error)), error);
    }
    matrix.columns = {Vec3{.4 * c, 0, -.4 * s}, Vec3{0, .6, 0}, Vec3{1.2 * s, 0, 1.2 * c}};
    matrix.translation = {.1 - 1.2 * s, .05, 1 - 1.2 * c};
    tilted = transform_selected(cutter, all, matrix, &error);
    check(bool(tilted), error);
    source = {};
    target = append(source, cylinder->model);
    tool = append(source, tilted->model);
    for (int mode = 0; mode < 4; ++mode) {
      const BooleanOperation operation = mode == 0 ? BooleanOperation::Intersect :
                                         mode == 2 ? BooleanOperation::Union :
                                                     BooleanOperation::Subtract;
      const bool reverse = mode == 3;
      auto result = reverse ? boolean_bodies(source, tool, target, operation, &error) :
                              boolean_bodies(source, target, tool, operation, &error);
      check(bool(result), "Multi-plane curved native Boolean: " + error);
      for (const Face &f : result->faces)
        check(validate_body(*result, f.id, &error), error);
      for (double x : {-.75, -.25, .25, .75})
        for (double y : {-.75, -.25, .25, .75})
          for (double z : {.25, .75, 1.25, 1.75}) {
            const Vec3 q = {x - .1, y - .05, z - 1};
            const bool in_cutter = std::abs((q.x * c - q.z * s) / .4) < 1 &&
                                   std::abs(q.y / .6) < 1 &&
                                   std::abs((q.x * s + q.z * c) / 1.2) < 1;
            const bool in_target = x * x + y * y < 1;
            const bool expected = reverse ?
                                      in_cutter && !in_target :
                                  operation == BooleanOperation::Union ?
                                      in_target || in_cutter :
                                      in_target &&
                                          (operation == BooleanOperation::Intersect ? in_cutter :
                                                                                      !in_cutter);
            const auto actual = classify_body_point(*result, {x, y, z}, {0, 0}, &error);
            check(bool(actual), error);
            check(*actual ==
                      (expected ? PointClassification::Inside : PointClassification::Outside),
                  "Multi-plane curved Boolean changed material membership");
          }
      check(bool(tessellate(*result, 64, &error)), error);
    }
  }
  {
    const Model original = box({});
    std::vector<Model> pieces;
    for (const Face &f : original.faces) {
      Model piece = original;
      piece.faces = {f};
      // Identical straight boundaries can carry different line parameters.
      for (Edge &e : piece.edges) {
        Curve &c = *std::find_if(piece.curves.begin(), piece.curves.end(), [&](const Curve &c) {
          return c.id == e.curve;
        });
        c.origin = c.origin + c.u * 2;
        e.start -= 2;
        e.end -= 2;
      }
      pieces.push_back(std::move(piece));
    }
    std::string error;
    auto closed = boolean_sew_faces(pieces, 0, true, &error);
    check(bool(closed), error);
    check(closed->vertices.size() == 8 && closed->edges.size() == 12 && closed->faces.size() == 6,
          "Native face assembly retained duplicate or unreferenced topology");
    check(std::abs(volume(*closed) - 8) < 1e-12, "Native face assembly changed volume");
    for (Model &piece : pieces) {
      Selection unused;
      const auto short_line = line({3, 0, 0}, {3 + 1e-9, 0, 0});
      check(short_line && append_curve(piece, *short_line, 0, 1, 0, 0, false, &unused, &error),
            error);
    }
    closed = boolean_sew_faces(pieces, 1e-8, true, &error);
    check(closed && closed->vertices.size() == 8 && closed->edges.size() == 12,
          "Unreferenced source geometry interfered with face assembly: " + error);
    pieces.pop_back();
    check(!boolean_sew_faces(pieces, 0, true, &error),
          "Open Boolean shell was accepted as closed");
    check(bool(boolean_sew_faces(pieces, 0, false, &error)), "Open face assembly was rejected");
    pieces.push_back(pieces.front());
    check(!boolean_sew_faces(pieces, 0, true, &error), "Duplicate Boolean face was accepted");
    check(!boolean_sew_faces(pieces, -1, false, &error), "Negative assembly tolerance accepted");
  }
  for (Vec3 shift : {Vec3{.8, .4, .3},
                     Vec3{.8, .4, 0},
                     Vec3{.8, 0, 0},
                     Vec3{0, 0, 0},
                     Vec3{3, 0, 0},
                     Vec3{2, 0, 0}})
  {
    Model source;
    auto a = append(source, box({})), b = append(source, box(shift));
    double overlap = std::max(0., 2 - std::abs(shift.x)) * std::max(0., 2 - std::abs(shift.y)) *
                     std::max(0., 2 - std::abs(shift.z));
    for (auto operation :
         {BooleanOperation::Union, BooleanOperation::Subtract, BooleanOperation::Intersect})
    {
      std::string error;
      auto result = boolean_bodies(source, a, b, operation, &error);
      std::cerr << "case " << shift.x << ',' << shift.y << ',' << shift.z << " op "
                << int(operation) << '\n';
      check(bool(result), error);
      double expected = operation == BooleanOperation::Union    ? 16 - overlap :
                        operation == BooleanOperation::Subtract ? 8 - overlap :
                                                                  overlap;
      check(std::abs(volume(*result) - expected) < 1e-9, "Incorrect Boolean volume");
      check(validate(*result, &error), error);
      if (shift == Vec3{.8, 0, 0})
        check(result->faces.size() == 6 && result->edges.size() == 12 &&
                  result->vertices.size() == 8,
              "Coplanar Boolean retained redundant geometry");
    }
  }
  // A through-hole creates inner loops; use that result in another Boolean.
  {
    Model source;
    auto a = append(source, box({}));
    Model cutter = box({});
    Selection all;
    for (const auto &v : cutter.vertices)
      all.vertices.push_back(v.id);
    Affine matrix;
    matrix.columns[0] = {.4, 0, 0};
    matrix.columns[1] = {0, .4, 0};
    matrix.columns[2] = {0, 0, 2};
    matrix.translation = {0, 0, -1};
    std::string error;
    auto changed = transform_selected(cutter, all, matrix, &error);
    check(bool(changed), error);
    auto b = append(source, changed->model);
    auto hole = boolean_bodies(source, a, b, BooleanOperation::Subtract, &error);
    check(bool(hole), error);
    check(std::abs(volume(*hole) - 6.72) < 1e-9, "Through-hole volume failed");
    check(std::any_of(hole->faces.begin(),
                      hole->faces.end(),
                      [](const Face &f) { return !f.holes.empty(); }),
          "Through-hole did not preserve native inner loops");
    auto display = tessellate(*hole, 64, &error);
    check(bool(display), error);
    std::map<std::pair<int, int>, int> edge_uses;
    for (const auto &polygon : display->polygons)
      for (size_t i = 0; i < polygon.size(); ++i)
        ++edge_uses[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])];
    for (const auto &[key, count] : edge_uses)
      check(count == 2, "Hole display is not closed manifold");

    Model sketch;
    const auto outline = append_rectangle_sketch(sketch, 1, {});
    auto ring = prepare_profile(sketch, outline, &error);
    check(bool(ring), error);
    const auto inner = append_rectangle_sketch(ring->model, .4, {});
    std::vector<Coedge> inner_loop;
    for (auto edge = inner.edges.rbegin(); edge != inner.edges.rend(); ++edge) {
      inner_loop.push_back({*edge, true});
    }
    ring->model.faces.back().holes.push_back(std::move(inner_loop));
    auto drawn = extrude(*ring, 2, &error);
    check(bool(drawn), error);
    std::vector<double> rim_volumes;
    for (const Model *body : {&drawn->model, &*hole}) {
      check(body->vertices.size() == 16 && body->edges.size() == 24 && body->faces.size() == 10,
            "Drawn and Boolean holes must expose the same native topology");
      Selection top;
      for (const Face &f : body->faces) {
        if (f.holes.empty()) {
          continue;
        }
        const Edge &boundary = *edge(*body, f.outer.front().edge);
        if (vertex(*body, boundary.vertices[0])->position.z == 2) {
          top.faces.push_back(f.id);
        }
      }
      const auto cap = prepare_profile(*body, top, &error);
      check(bool(cap), error);
      const auto extended = extrude(*cap, .5, &error);
      check(bool(extended), error);
      check(validate_body(extended->model, extended->selection.active, &error), error);
      check(extended->model.faces.size() == 18 && std::abs(volume(extended->model) - 8.4) < 1e-9,
            "Drawn and Boolean hole caps must extrude by the same amount");

      const Face &source_cap = *face(*body, top.faces.front());
      size_t comparison = 0;
      for (bool full_rim : {false, true}) {
        Selection bevel_edges;
        bevel_edges.mode = 2;
        for (const Coedge &use : source_cap.holes.front()) {
          const auto &ends = edge(*body, use.edge)->vertices;
          if (full_rim || std::ranges::all_of(ends, [&](Id id) {
                return std::abs(vertex(*body, id)->position.y + .4) < 1e-9;
              }))
          {
            bevel_edges.edges.push_back(use.edge);
          }
        }
        check(bevel_edges.edges.size() == (full_rim ? 4 : 1), "Missing bevel rim selection");
        for (double width : {.1, 2.}) {
          const auto beveled = fillet(*body, bevel_edges, width, 3, &error);
          check(bool(beveled), error);
          check(validate_body(beveled->model, beveled->selection.active, &error), error);
          const Face &updated_cap = *face(beveled->model, source_cap.id);
          check(updated_cap.holes.size() == 1 &&
                    std::ranges::equal(source_cap.outer,
                                       updated_cap.outer,
                                       {},
                                       &Coedge::edge,
                                       &Coedge::edge),
                "Rim bevel must leave the outside of the cap intact");
          const auto samples = tessellate(beveled->model, 32, &error);
          check(bool(samples), error);
          double displayed_volume = 0;
          for (const auto &polygon : samples->polygons) {
            for (size_t i = 1; i + 1 < polygon.size(); ++i) {
              displayed_volume += dot(samples->positions[polygon[0]],
                                      cross(samples->positions[polygon[i]],
                                            samples->positions[polygon[i + 1]])) /
                                  6;
            }
          }
          check(displayed_volume > 0 && displayed_volume < 6.72,
                "Rim bevel should remove material while preserving a closed solid");
          if (body == &drawn->model) {
            rim_volumes.push_back(displayed_volume);
          }
          else {
            check(std::abs(displayed_volume - rim_volumes[comparison]) < 1e-6,
                  "Drawn and Boolean holes must produce the same rim bevel");
          }
          ++comparison;
        }
      }
    }

    Model repeated;
    auto h = append(repeated, *hole), c = append(repeated, box({.8, .4, .3}));
    auto united = boolean_bodies(repeated, h, c, BooleanOperation::Union, &error);
    check(bool(united), error);
    auto common = boolean_bodies(repeated, h, c, BooleanOperation::Intersect, &error);
    check(bool(common), error);
    check(std::abs(volume(*united) + volume(*common) - 14.72) < 1e-9,
          "Repeated Boolean with inner loops failed");
  }
  // Oblique faces exercise native intersections and classification away from a shared axis.
  Model source;
  auto a = append(source, box({})), b = append(source, box({.4, .2, .3}, .37));
  double volumes[3];
  for (int i = 0; i < 3; ++i) {
    std::string error;
    auto result = boolean_bodies(source, a, b, BooleanOperation(i), &error);
    check(bool(result), error);
    volumes[i] = volume(*result);
    check(volumes[i] >= 0, "Inverted output orientation");
  }
  check(std::abs(volumes[0] + volumes[2] - 16) < 1e-9 &&
            std::abs(volumes[1] + volumes[2] - 8) < 1e-9,
        "Oblique Boolean set identities failed");
  std::cout << "Native Boolean checks passed\n";
}
