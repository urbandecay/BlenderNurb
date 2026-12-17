/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_geometry.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "extrusion.hh"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <numbers>
#include <set>

using namespace blender::solid;
static void check(bool condition, const std::string &error)
{
  if (!condition) {
    std::cerr << error << '\n';
    std::exit(1);
  }
}

static void check_shared_profile_joins(const Model &model)
{
  std::map<Id, std::vector<std::pair<Id, size_t>>> uses;
  int strips = 0;
  for (const Face &f : model.faces) {
    const Surface &surface_ref = *surface(model, f.surface);
    check(surface_ref.kind != SurfaceKind::Blend,
          "Reference fillet must not add setback corner wedges");
    if (surface_ref.kind == SurfaceKind::Ruled) {
      ++strips;
      check(curve(model, surface_ref.curve)->kind == CurveKind::RationalQuadratic &&
                curve(model, surface_ref.other_curve)->kind == CurveKind::RationalQuadratic,
            "Ruled fillet needs shared rational conic profiles");
    }
    for (size_t i = 0; i < f.outer.size(); ++i)
      uses[f.outer[i].edge].push_back({f.id, i});
  }
  check(strips > 0, "Fillet must contain ruled conic strips");
  auto normal = [&](const Face &f, size_t index, double fraction) {
    const Surface &s = *surface(model, f.surface);
    if (s.kind == SurfaceKind::Plane) {
      Vec3 n = cross(s.u, s.v) * f.orientation;
      return n / length(n);
    }
    const double t = f.outer[index].reversed ? 1 - fraction : fraction;
    const double u = s.start + (s.end - s.start) * (index == 0 ? t :
                                                    index == 2 ? 1 - t :
                                                    index == 1 ? 1 :
                                                                 0);
    const double v = index == 0 ? 0 : index == 2 ? 1 : index == 1 ? t : 1 - t;
    Vec3 n = ruled_normal(s, *curve(model, s.curve), *curve(model, s.other_curve), u, v) *
             f.orientation;
    return n / length(n);
  };
  for (const auto &[id, adjacent] : uses) {
    check(adjacent.size() == 2, "Reference bevel must have a shared closed boundary");
    const Face &a = *face(model, adjacent[0].first), &b = *face(model, adjacent[1].first);
    const auto ka = surface(model, a.surface)->kind, kb = surface(model, b.surface)->kind;
    if ((ka != SurfaceKind::Ruled && ka != SurfaceKind::Plane) ||
        (kb != SurfaceKind::Ruled && kb != SurfaceKind::Plane))
      continue;
    if (curve(model, edge(model, id)->curve)->kind != CurveKind::Line)
      continue;
    if (ka != SurfaceKind::Ruled && kb != SurfaceKind::Ruled)
      continue;
    for (double t : {.125, .25, .5, .75, .875})
      check(dot(normal(a, adjacent[0].second, t), normal(b, adjacent[1].second, t)) > 1 - 1e-9,
            "Fillet rails must remain tangent to their original planes and neighboring "
            "subdivisions");
  }
}
static Model polyhedron(const std::vector<Vec3> &points,
                        const std::vector<std::vector<int>> &faces)
{
  Model m;
  std::vector<Id> vertices;
  for (Vec3 p : points) {
    vertices.push_back(m.next_id);
    m.vertices.push_back({m.next_id++, p});
  }
  std::map<std::pair<int, int>, Id> edges;
  for (const auto &indices : faces) {
    Face f;
    for (size_t i = 0; i < indices.size(); ++i) {
      const int a = indices[i], b = indices[(i + 1) % indices.size()];
      auto key = std::minmax(a, b);
      if (!edges.contains(key)) {
        Selection added;
        check(append_curve(
                  m, *line(points[a], points[b]), 0, 1, vertices[a], vertices[b], false, &added),
              "Build edge");
        edges[key] = added.edges.front();
      }
      const Id id = edges.at(key);
      f.outer.push_back({id, edge(m, id)->vertices[0] != vertices[a]});
    }
    std::string error;
    const Vec3 origin = points[indices[0]], u = points[indices[1]] - origin;
    Vec3 n = cross(u, points[indices[2]] - origin);
    n = n / length(n);
    const Id support = m.next_id++;
    m.surfaces.push_back({support, SurfaceKind::Plane, origin, u, cross(n, u), 0});
    f.id = m.next_id++;
    f.surface = support;
    Vec3 center;
    for (int i : indices)
      center = center + points[i];
    center = center / double(indices.size());
    // Fixtures are convex and centered at the origin.
    if (dot(n, center) < 0)
      f.orientation = -f.orientation;
    m.faces.push_back(std::move(f));
  }
  std::string error;
  check(validate_body(m, m.faces.front().id, &error), error);
  return m;
}
static double volume(const Model &m)
{
  std::string error;
  auto display = tessellate(m, 64, &error);
  check(bool(display), error);
  double result = 0;
  for (const auto &p : display->polygons)
    for (size_t i = 1; i + 1 < p.size(); ++i)
      result += dot(display->positions[p[0]],
                    cross(display->positions[p[i]], display->positions[p[i + 1]])) /
                6;
  return result;
}
int main()
{
  {
    std::string error;
    for (const bool elliptical : {false, true}) {
      Model sketch;
      const double x = elliptical ? 1.6 : 1;
      const Vec3 a{-x, -1, 0}, b{x, -1, 0}, c{x, 0, 0}, d{-x, 0, 0};
      const auto add = [&](const Curve &carrier, double end, Id from, Id to) {
        check(append_curve(sketch, carrier, 0, end, from, to, false, nullptr, &error), error);
      };
      add(*line(a, b), 1, 0, 0);
      const auto first = sketch.edges.back().vertices;
      add(*line(b, c), 1, first[1], 0);
      if (elliptical) {
        const Vec3 weights{1, std::sqrt(.5), 1}, top{0, 1, 0};
        add({0, CurveKind::RationalQuadratic, c, {x, 1, 0}, top, weights},
            1, sketch.edges.back().vertices[1], 0);
        add({0, CurveKind::RationalQuadratic, top, {-x, 1, 0}, d, weights},
            1, sketch.edges.back().vertices[1], 0);
      }
      else {
        const auto arc = circle({}, c, {0, 0, 1}, &error);
        check(bool(arc), error);
        add(*arc, std::numbers::pi, sketch.edges.back().vertices[1], 0);
      }
      add(*line(d, a), 1, sketch.edges.back().vertices[1], first[0]);
      Selection boundary;
      boundary.mode = 2;
      for (const Edge &edge : sketch.edges) {
        boundary.edges.push_back(edge.id);
      }
      const auto profile = prepare_profile(sketch, boundary, &error);
      check(bool(profile), error);
      for (const double depth : {2., -2.}) {
        const auto prism = extrude(*profile, depth, &error);
        check(bool(prism), error);
        for (const Id cap : {profile->face, prism->selection.active}) {
          Selection selection;
          selection.mode = 4;
          selection.faces = {cap};
          selection.active = cap;
          const auto flat = chamfer(prism->model, selection, .125, false, &error);
          const auto rounded = fillet(prism->model, selection, .125, 3, &error);
          check(bool(flat) && bool(rounded), "Mixed profile end bevel: " + error);
          check(flat->selection.faces.size() == sketch.edges.size() &&
                    rounded->selection.faces.size() == 3 * sketch.edges.size(),
                "An extruded mixed profile bevel must cover the whole end rim");
          if (elliptical) {
            const auto first_step = fillet(prism->model, selection, .125, 1, &error);
            check(bool(first_step), "First rounded cap segment: " + error);
            for (const auto *result : {&*first_step, &*rounded}) {
              for (const Id id : result->selection.faces) {
                const Face &band = *face(result->model, id);
                const auto &patch = *surface(result->model, band.surface);
                check(patch.kind == SurfaceKind::BSpline && patch.spline->v_degree == 2,
                      "A rounded cap needs a quadratic fillet across each band");
                const Edge &boundary = *edge(result->model, band.outer[1].edge);
                const Curve &profile = *curve(result->model, boundary.curve);
                const Vec3 chord = (evaluate(profile, 0) + evaluate(profile, 1)) * .5;
                check(profile.kind == CurveKind::RationalQuadratic &&
                          length(evaluate(profile, .5) - chord) > 1e-5,
                      "The fillet profile must curve between its segment borders");
              }
            }
            const Model &fillet_model = first_step->model;
            const Face &band = *face(fillet_model, first_step->selection.faces.front());
            const Coedge &use = band.outer[1];
            const Edge &rail = *edge(fillet_model, use.edge);
            Surface changed = *surface(fillet_model, band.surface);
            auto deformed = std::make_shared<RationalBSplineSurface>(*changed.spline);
            deformed->poles[2 * deformed->u_count - 1].z += .025;
            changed.spline = std::move(deformed);
            check(check_parameter_curve(*curve(fillet_model, rail.curve),
                                        *use.parameter_curve,
                                        changed,
                                        rail,
                                        use.parameter_tolerance)
                          .status != ParameterCurveStatus::Verified,
                  "A fillet boundary with matching endpoints and a displaced middle must fail");
          }
          check(bool(tessellate(flat->model, 64, &error)) &&
                    bool(tessellate(rounded->model, 64, &error)),
                "Mixed profile bevel display: " + error);
        }
      }
    }
  }
  std::string error;
  const Model cube = polyhedron(
      {{-1, -1, -1},
       {1, -1, -1},
       {1, 1, -1},
       {-1, 1, -1},
       {-1, -1, 1},
       {1, -1, 1},
       {1, 1, 1},
       {-1, 1, 1}},
      {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}});
  check(std::abs(volume(cube) - 8) < 1e-12, "Fixture volume");
  {
    /* A re-entrant corner adds material. The end profiles lie in the two
     * horizontal planes and the side faces stay tangent to the new strip. */
    const auto inside = polyhedron(
        {{-1, -1, -1}, {1, -1, -1}, {1, .25, -1}, {.25, .25, -1}, {.25, 1, -1}, {-1, 1, -1},
         {-1, -1, 1}, {1, -1, 1}, {1, .25, 1}, {.25, .25, 1}, {.25, 1, 1}, {-1, 1, 1}},
        {{0, 5, 4, 3, 2, 1}, {6, 7, 8, 9, 10, 11}, {0, 1, 7, 6}, {1, 2, 8, 7},
         {2, 3, 9, 8}, {3, 4, 10, 9}, {4, 5, 11, 10}, {5, 0, 6, 11}});
    Selection corner;
    corner.mode = 2;
    corner.active = inside.faces[4].outer[1].edge;
    corner.edges = {corner.active};
    for (int divisions : {0, 1, 4}) {
      const auto trimmed = divisions ? fillet(inside, corner, .125, divisions, &error) :
                                       chamfer(inside, corner, .125, false, &error);
      check(bool(trimmed), "Inside bevel: " + error);
      check(validate_source_body(trimmed->model, trimmed->selection.active, &error), error);
      const double added = volume(trimmed->model) - volume(inside);
      check(added > 0 && added < .02, "Inside bevel must add the corner volume");
      if (divisions) {
        check_shared_profile_joins(trimmed->model);
      }
      else {
        check(std::abs(added - .125 * .125) < 1e-9, "Inside chamfer width changed");
      }
    }
  }
  {
    Selection roof;
    roof.mode = 4;
    roof.faces = {cube.faces[1].id};
    const auto tower = extrude_elements(cube, roof, {0, 0, 2}, &error);
    check(bool(tower), error);
    Selection lower_side;
    lower_side.mode = 4;
    lower_side.faces = {cube.faces[3].id};
    const auto step = extrude_elements(tower->model, lower_side, {2, 0, 0}, &error);
    check(bool(step), error);
    const Face &lower_cap = *face(step->model, step->selection.active);
    /* Stop on an intermediate extrusion seam, including a section bounded
     * by seams at both ends. The neighboring wall must remain intact. */
    const auto taller = extrude_elements(tower->model, tower->selection, {0, 0, 2}, &error);
    check(bool(taller), error);
    for (const Model *body : {&tower->model, &taller->model}) {
      const auto rail = std::ranges::find_if(body->edges, [&](const Edge &edge) {
        const Vec3 a = vertex(*body, edge.vertices[0])->position;
        const Vec3 b = vertex(*body, edge.vertices[1])->position;
        return std::min(a.z, b.z) == 1 && std::max(a.z, b.z) == 3;
      });
      check(rail != body->edges.end(), "Missing extrusion seam fixture");
      Selection segment;
      segment.mode = 2;
      segment.edges = {rail->id};
      segment.active = rail->id;
      for (int divisions : {0, 1, 4}) {
        const auto trimmed = divisions ?
                                 fillet(*body, segment, .125, divisions, &error) :
                                 chamfer(*body, segment, .125, false, &error);
        check(bool(trimmed), "Bevel stopping at an extrusion seam: " + error);
        check(validate_source_body(trimmed->model, trimmed->selection.active, &error), error);
        const double removed = volume(*body) - volume(trimmed->model);
        check(removed > 0 && removed < .02, "Only the selected section must be trimmed");
        if (!divisions) {
          check(std::abs(removed - .125 * .125) < 1e-9, "Seam chamfer width or length changed");
        }
      }
    }
    /* The clearance proof may use the whole rim. The bevel must use the
     * selected subset, even when another arm has already been rounded. */
    const Face &roof_cap = *face(step->model, tower->selection.active);
    Selection first;
    first.mode = 2;
    first.active = roof_cap.outer[0].edge;
    first.edges = {first.active};
    const auto rounded = fillet(step->model, first, .125, 3, &error);
    check(bool(rounded), "First arm fillet: " + error);
    /* Ctrl-B starts with a flat chamfer. A previous fillet elsewhere on the
     * same body must not make the new cap depend on the last segment count. */
    const auto extension = extrude_elements(rounded->model, step->selection, {1, 0, 0}, &error);
    check(bool(extension), "Extend the planar arm past an existing fillet: " + error);
    const Face &end_face = *face(extension->model, extension->selection.active);
    Selection perimeter;
    perimeter.mode = 2;
    for (const Coedge &use : end_face.outer) {
      perimeter.edges.push_back(use.edge);
    }
    perimeter.active = perimeter.edges.front();
    for (int divisions : {0, 1, 3}) {
      const auto bevel = [&](const Selection &selection) {
        return divisions ? fillet(extension->model, selection, .125, divisions, &error) :
                           chamfer(extension->model, selection, .125, false, &error);
      };
      const auto by_face = bevel(extension->selection);
      check(bool(by_face), "Bevel a freshly extruded face on a rounded solid: " + error);
      const auto by_edges = bevel(perimeter);
      check(bool(by_edges), "Bevel the same perimeter in edge mode: " + error);
      check(validate_source_body(by_face->model, by_face->selection.active, &error), error);
      check(by_face->selection.faces.size() == size_t(4 * std::max(1, divisions)),
            "The extruded cap must trim all four sides");
      check(std::abs(volume(by_face->model) - volume(by_edges->model)) < 1e-10 &&
                volume(by_face->model) < volume(extension->model),
            "Face and perimeter bevels must remove the same volume");
      for (const Id id : rounded->selection.faces) {
        const Face *kept = face(by_face->model, id);
        const Id support = face(rounded->model, id)->surface;
        check(kept && kept->surface == support &&
                  *surface(by_face->model, support) == *surface(rounded->model, support),
              "The previous rounded strip must keep its exact support");
      }
    }
    for (int count : {1, 2, 3, 4}) {
      Selection rim;
      rim.mode = 2;
      rim.active = lower_cap.outer[0].edge;
      for (int i = 0; i < count; ++i) {
        rim.edges.push_back(lower_cap.outer[i].edge);
      }
      for (int divisions : {0, 3}) {
        const auto again = divisions ? fillet(rounded->model, rim, .125, divisions, &error) :
                                       chamfer(rounded->model, rim, .125, false, &error);
        check(bool(again), "Bevel the other arm after a fillet: " + error);
        check(validate_source_body(again->model, again->selection.active, &error), error);
        check(again->selection.faces.size() == size_t(count * std::max(1, divisions)),
              "Only the selected rim sections must be beveled");
        for (Id id : rounded->selection.faces) {
          const Face *preserved = face(again->model, id);
          check(preserved && preserved->surface == face(rounded->model, id)->surface,
                "The existing fillet must remain intact");
        }
      }
    }
    /* Each rim is locally clear even though the other arm protrudes beyond it. */
    for (const Selection &cap : {tower->selection, step->selection}) {
      const Face &end = *face(step->model, cap.active);
      for (const Coedge &use : end.outer) {
        Selection rim;
        rim.mode = 2;
        rim.edges = {use.edge};
        rim.active = use.edge;
        for (int segments : {0, 1, 5}) {
          const auto result = segments == 0 ?
                                  chamfer(step->model, rim, .125, false, &error) :
                                  fillet(step->model, rim, .125, segments, &error);
          check(bool(result), "Stepped arm edge: " + error);
          check(validate_source_body(result->model, result->selection.active, &error), error);
          check(result->selection.faces.size() == size_t(std::max(1, segments)),
                "Bevel must only trim the selected edge");
          check(volume(result->model) < volume(step->model), "Outside edge must remove volume");
          if (!segments) {
            check(std::abs(volume(step->model) - volume(result->model) - .125 * .125) < 1e-9,
                  "The chamfer must have exactly the requested width");
          }
        }
      }
    }
    for (const int segments : {0, 1, 5}) {
      const auto bevel = segments == 0 ?
                             chamfer(step->model, tower->selection, .125, false, &error) :
                             fillet(step->model, tower->selection, .125, segments, &error);
      check(bool(bevel), "Raised cap on a stepped solid: " + error);
      check(validate_source_body(bevel->model, bevel->selection.active, &error), error);
      check(bevel->selection.faces.size() == size_t(4 * std::max(segments, 1)),
            "The raised cap bevel must cover its four rim edges");
      const Face *preserved = face(bevel->model, lower_cap.id);
      check(preserved && preserved->surface == lower_cap.surface &&
                std::ranges::equal(preserved->outer, lower_cap.outer, [](const Coedge &a,
                                                                        const Coedge &b) {
                  return a.edge == b.edge && a.reversed == b.reversed;
                }),
            "The raised cap bevel must preserve the lower step");
      check(volume(bevel->model) > 0 && volume(bevel->model) < volume(step->model),
            "The raised cap bevel must trim a closed volume");
      if (segments > 0) {
        check_shared_profile_joins(bevel->model);
      }
    }
  }
  {
    Model inward = cube;
    Selection cap;
    cap.mode = 4;
    cap.faces = {cube.faces[1].id};
    for (Face &f : inward.faces) {
      f.orientation *= -1;
    }
    for (const int segments : {0, 1, 3}) {
      const auto bevel = [&](const Model &source) {
        return segments == 0 ? chamfer(source, cap, .125, false, &error) :
                               fillet(source, cap, .125, segments, &error);
      };
      const auto normal = bevel(cube), reversed = bevel(inward);
      check(normal && reversed && validate_source_body(reversed->model, reversed->selection.active),
            "Bevel the selected rim of a convex inward shell: " + error);
      check(std::abs(volume(normal->model) + volume(reversed->model)) < 1e-12,
            "Bevel must keep the inward shell's winding and trim the same volume");
    }

    const auto spline = bspline_curve(
        {2, {0, 0, 0, 1, 1, 1}, {{4, 0, 0}, {5, 1, 0}, {6, 0, 0}}, {1, .75, 1}}, &error);
    check(bool(spline), error);
    check(append_curve(inward, *spline, 0, 1, 0, 0, false, nullptr, &error), error);
    const Edge wire = inward.edges.back();
    const Id support = curve(inward, wire.curve)->id;
    const auto result = chamfer(inward, cap, .125, false, &error);
    check(result && validate_source_body(result->model, result->selection.active),
          "An unrelated spline must not block beveling an inward shell: " + error);
    Affine move;
    move.translation = {.1, -.2, .25};
    const auto moved = transform_selected(inward, cap, move, &error);
    check(moved && validate_source_body(moved->model, cap.faces.front()),
          "An unrelated spline must not block moving a box face: " + error);
    const Selection selected = normalize_selection(inward, cap);
    for (const Id id : selected.vertices) {
      check(vertex(moved->model, id)->position == vertex(inward, id)->position + move.translation,
            "The box face did not follow the requested movement");
    }
    check(*curve(moved->model, support) == *curve(inward, support) &&
              edge(moved->model, wire.id)->vertices == wire.vertices &&
              vertex(moved->model, wire.vertices[0])->position ==
                  vertex(inward, wire.vertices[0])->position &&
              vertex(moved->model, wire.vertices[1])->position ==
                  vertex(inward, wire.vertices[1])->position,
          "Moving a box face changed the unrelated spline");
  }
  {
    // Curved Boolean results retain native spatial curves and a map for each
    // incident face. Copying a shell must preserve those maps and shared edges.
    Model mapped = cube;
    const Edge &rim = mapped.edges.front();
    const auto [lower, upper] = std::minmax(rim.start, rim.end);
    Curve &border = *std::find_if(mapped.curves.begin(), mapped.curves.end(), [&](const Curve &c) {
      return c.id == rim.curve;
    });
    auto spline = bspline_curve({1, {lower, lower, upper, upper},
                                 {evaluate(border, lower), evaluate(border, upper)}, {1, 1}}, &error);
    check(bool(spline), error);
    spline->id = border.id;
    border = *spline;
    Selection all;
    all.mode = 4;
    for (Face &f : mapped.faces) {
      all.faces.push_back(f.id);
      for (Coedge &use : f.outer) {
        if (use.edge != rim.id) {
          continue;
        }
        const auto uv = planar_parameter_curve(border, rim, *surface(mapped, f.surface), 1e-9, &error);
        check(bool(uv), error);
        use.parameter_curve = std::make_shared<const Curve>(*uv);
      }
    }
    const auto original = encode(mapped, all);
    const auto duplicate = duplicate_elements(mapped, all, &error);
    check(duplicate && duplicate->selection.faces.size() == all.faces.size() &&
              validate_source_body(duplicate->model, duplicate->selection.faces.front(), &error),
          "Could not copy the mapped native shell: " + error);
    Affine offset;
    offset.translation = {4, .5, .25};
    const auto translated = transform_selected(duplicate->model, duplicate->selection, offset, &error);
    check(bool(translated), "Could not move the copied native shell: " + error);
    check(validate_source_body(translated->model, translated->selection.faces.front(), &error),
          "The moved copy is not closed: " + error);
    std::set<Id> mapped_copy_edges;
    size_t uses = 0;
    for (Id id : translated->selection.faces) {
      for (const Coedge &use : face(translated->model, id)->outer) {
        if (use.parameter_curve) {
          mapped_copy_edges.insert(use.edge);
          ++uses;
        }
      }
    }
    check(uses == 2 && mapped_copy_edges.size() == 1 && !mapped_copy_edges.contains(rim.id) &&
              encode(mapped, all) == original,
          "Copying a mapped shell lost paired maps, reused a source ID or changed its input");
    const auto packed = encode(translated->model, translated->selection);
    const auto reopened = decode(packed.data(), packed.size(), &error);
    check(reopened && encode(reopened->model, reopened->selection) == packed,
          "The copied native shell lost its geometry or selection after saving: " + error);
  }
  {
    Selection selected_face;
    selected_face.mode = 4;
    selected_face.faces = {cube.faces[1].id};
    const auto raised = extrude_elements(cube, selected_face, {0, 0, .4}, &error);
    check(bool(raised), "Planar face extrusion: " + error);
    check(raised->selection.mode == 4 && raised->selection.faces.size() == 1,
          "Face extrusion must keep the translated cap selected in face mode");
    check(validate_body(raised->model, raised->selection.active, &error), error);
    check(raised->model.faces.size() == cube.faces.size() + 4,
          "Extruding a body face must add a cap and four side walls");
  }
  {
    Selection selected_faces;
    selected_faces.mode = 4;
    selected_faces.faces = {cube.faces[0].id, cube.faces[1].id};
    const std::vector<Vec3> offsets{{0, 0, -.4}, {0, 0, .4}};
    const auto extruded = extrude_faces_individually(cube, selected_faces, offsets, &error);
    check(bool(extruded), "Individual planar face extrusion: " + error);
    check(extruded->selection.mode == 4 && extruded->selection.faces.size() == 2,
          "Individual face extrusion must keep both caps selected in face mode");
    check(extruded->model.faces.size() == cube.faces.size() + 8,
          "Extruding two cube faces individually must add four walls per face");
    check(validate_body(extruded->model, extruded->selection.active, &error), error);
    check(std::abs(volume(extruded->model) - 11.2) < 1e-10,
          "Individual cap extrusions must extend both ends by their own offsets");
  }
  {
    Model current = cube;
    Selection cap;
    cap.mode = 4;
    cap.faces = {cube.faces[1].id};
    cap.active = cap.faces.front();
    for (int i = 0; i < 3; ++i) {
      const auto pushed = extrude_manifold(current, cap, {0, 0, .4}, &error);
      check(bool(pushed), "Manifold push-pull: " + error);
      current = pushed->model;
      cap = pushed->selection;
      check(cap.mode == 4 && cap.faces.size() == 1,
            "Manifold push-pull must keep its moved cap selected");
      check(current.faces.size() == cube.faces.size(),
            "Manifold push-pull must dissolve the coplanar side seams after each step");
      check(validate_body(current, cap.active, &error), error);
    }
    check(std::abs(volume(current) - 12.8) < 1e-10,
          "Repeated manifold push-pull must extend one continuous solid prism");
    check(current.vertices.size() == cube.vertices.size() &&
              current.edges.size() == cube.edges.size(),
          "Repeated manifold pushes must preserve the prism boundary without section seams");

    Selection top_face;
    top_face.mode = 4;
    top_face.faces = {cube.faces[1].id};
    top_face.active = top_face.faces.front();
    const auto pocket = extrude_manifold(cube, top_face, {0, 0, -.4}, &error);
    check(bool(pocket), "Inward manifold push-pull: " + error);
    check(std::abs(volume(pocket->model) - 6.4) < 1e-10,
          "Inward manifold push-pull must create a pocket in the solid");
    check(validate_body(pocket->model, pocket->selection.active, &error), error);
  }
  {
    Selection corner_vertex;
    corner_vertex.mode = 1;
    corner_vertex.vertices = {cube.vertices.front().id};
    const auto rounded = fillet(cube, corner_vertex, .2, 3, &error, true);
    check(bool(rounded), error);
    const Face *corner_patch = nullptr;
    for (const Face &f : rounded->model.faces)
      if (surface(rounded->model, f.surface)->kind == SurfaceKind::Sphere && f.outer.size() == 4) {
        corner_patch = &f;
        break;
      }
    check(corner_patch != nullptr, "Find a curved quad on the rounded solid corner");
    Selection selected_patch;
    selected_patch.mode = 4;
    selected_patch.faces = {corner_patch->id};
    const Surface &original_sphere = *surface(rounded->model, corner_patch->surface);
    for (double amount : {.04, -.04}) {
      const auto offset_patch = extrude_region_normals(
          rounded->model, selected_patch, amount, false, &error);
      check(bool(offset_patch), "Curved normal extrusion: " + error);
      const Face &cap = *face(offset_patch->model, offset_patch->selection.active);
      const Surface &offset_sphere = *surface(offset_patch->model, cap.surface);
      check(offset_sphere.kind == SurfaceKind::Sphere &&
                length(offset_sphere.origin - original_sphere.origin) < 1e-10,
            "Normal extrusion must preserve the sphere center rather than translate its face");
      const double sign = corner_patch->orientation *
          (dot(original_sphere.u, cross(original_sphere.v, original_sphere.w)) < 0 ? -1 : 1);
      check(std::abs(length(offset_sphere.u) - length(original_sphere.u) - sign * amount) < 1e-10,
            "Every point of a spherical cap must move by the requested normal distance");
      check(validate_body(offset_patch->model, cap.id, &error), error);
      check(bool(tessellate(offset_patch->model, 32, &error)), error);
      const auto individual = extrude_individual_normals(
          rounded->model, selected_patch, amount, &error);
      check(bool(individual), "Individual curved normal extrusion: " + error);
    }
    std::vector<Id> corner_patches;
    for (const Face &f : rounded->model.faces)
      if (f.surface == corner_patch->surface && f.outer.size() == 4)
        corner_patches.push_back(f.id);
    check(corner_patches.size() >= 3, "Find neighboring curved corner faces");
    Selection selected_corner_patches;
    selected_corner_patches.mode = 4;
    selected_corner_patches.faces.assign(corner_patches.begin(), corner_patches.begin() + 3);
    selected_corner_patches.active = selected_corner_patches.faces.back();
    const auto individual_corner = extrude_individual_normals(
        rounded->model, selected_corner_patches, .03, &error);
    check(bool(individual_corner), "Individual extrusion of adjacent corner faces: " + error);
    check(individual_corner->selection.mode == 4 &&
              individual_corner->selection.faces.size() == 3,
          "Individual corner extrusion must select each new cap in face mode");
    check(validate_body(individual_corner->model,
                        individual_corner->selection.active,
                        &error),
          "Adjacent individual corner extrusion must remain closed: " + error);
    std::vector<Vec3> individual_offsets;
    for (Id id : selected_corner_patches.faces) {
      const Face &f = *face(rounded->model, id);
      std::vector<Vec3> points;
      for (const Coedge &use : f.outer) {
        const Edge &e = *edge(rounded->model, use.edge);
        points.push_back(vertex(rounded->model, e.vertices[use.reversed ? 1 : 0])->position);
      }
      Vec3 normal{};
      for (size_t i = 1; i + 1 < points.size(); ++i)
        normal = normal + cross(points[i] - points[0], points[i + 1] - points[0]);
      normal = normal * double(f.orientation);
      normal = normal * (.03 / length(normal));
      individual_offsets.push_back(normal);
    }
    const auto discrete_corner = extrude_faces_individually(
        rounded->model, selected_corner_patches, individual_offsets, &error);
    check(bool(discrete_corner), "Discrete extrusion of adjacent corner faces: " + error);
    check(discrete_corner->selection.mode == 4 && discrete_corner->selection.faces.size() == 3,
          "Discrete corner extrusion must select each new cap in face mode");
    check(validate_body(discrete_corner->model, discrete_corner->selection.active, &error),
          "Discrete individual corner extrusion must remain closed: " + error);
    Model scaled = rounded->model;
    auto scale_point = [](Vec3 p) { return Vec3{2 * p.x, p.y, p.z}; };
    for (Vertex &v : scaled.vertices)
      v.position = scale_point(v.position);
    for (Curve &c : scaled.curves) {
      c.origin = scale_point(c.origin);
      c.u = scale_point(c.u);
      c.v = scale_point(c.v);
      c.w = scale_point(c.w);
    }
    for (Surface &s : scaled.surfaces) {
      s.origin = scale_point(s.origin);
      s.u = scale_point(s.u);
      s.v = scale_point(s.v);
      s.w = scale_point(s.w);
      for (Vec3 &p : s.blend)
        p = scale_point(p);
    }
    check(validate(scaled, &error), "Non-uniformly scaled rounded solid: " + error);
    const auto scaled_extrusion = extrude_region_normals(
        scaled, selected_patch, .03, false, &error);
    check(bool(scaled_extrusion), "Elliptical corner normal extrusion: " + error);
    const Face &scaled_source = *face(scaled, corner_patch->id);
    const Surface &ellipsoid = *surface(scaled, scaled_source.surface);
    Vec3 center;
    for (const Coedge &use : scaled_source.outer) {
      const Edge &e = *edge(scaled, use.edge);
      center = center + vertex(scaled, e.vertices[0])->position;
    }
    center = center / double(scaled_source.outer.size());
    const double det = dot(ellipsoid.u, cross(ellipsoid.v, ellipsoid.w));
    const Vec3 delta = center - ellipsoid.origin;
    const Vec3 q{dot(delta, cross(ellipsoid.v, ellipsoid.w)) / det,
                 dot(delta, cross(ellipsoid.w, ellipsoid.u)) / det,
                 dot(delta, cross(ellipsoid.u, ellipsoid.v)) / det};
    Vec3 expected_normal = cross(ellipsoid.v, ellipsoid.w) * q.x +
                           cross(ellipsoid.w, ellipsoid.u) * q.y +
                           cross(ellipsoid.u, ellipsoid.v) * q.z;
    expected_normal = expected_normal * (scaled_source.orientation * (det < 0 ? -1.0 : 1.0));
    expected_normal = expected_normal * (.03 / length(expected_normal));
    const Face &scaled_cap = *face(scaled_extrusion->model, scaled_extrusion->selection.active);
    const Surface &scaled_cap_surface = *surface(scaled_extrusion->model, scaled_cap.surface);
    check(length((scaled_cap_surface.origin - ellipsoid.origin) - expected_normal) < 1e-10,
          "An elliptical corner face must extrude along its representative analytic normal");
    check(validate_body(scaled_extrusion->model, scaled_cap.id, &error), error);
    check(bool(tessellate(scaled_extrusion->model, 32, &error)), error);
    const auto raised = extrude_elements(rounded->model, selected_patch, {.13, .07, -.2}, &error);
    check(bool(raised), "Curved face extrusion: " + error);
    const auto extended = extrude_manifold(
        raised->model, raised->selection, {.065, .035, -.1}, &error);
    check(bool(extended), "Extend an existing curved extrusion: " + error);
    check(extended->model.faces.size() == raised->model.faces.size() &&
              extended->model.vertices.size() == raised->model.vertices.size(),
          "Extending a curved extrusion must move its cap without adding a section");
    const auto retracted = extrude_manifold(
        extended->model, extended->selection, {-.13, -.07, .2}, &error);
    check(bool(retracted), "Retract an existing curved extrusion: " + error);
    check(retracted->model.faces.size() == raised->model.faces.size() &&
              retracted->model.vertices.size() == raised->model.vertices.size(),
          "Retracting a curved extrusion must shorten its existing walls");
    const auto recessed = extrude_manifold(
        retracted->model, retracted->selection, {-.13, -.07, .2}, &error);
    check(bool(recessed), "Push a curved cap past its original attachment: " + error);
    check(recessed->model.faces.size() == raised->model.faces.size(),
          "Pushing past the attachment must reuse the walls for the recessed pocket");
    check(raised->selection.mode == 4 && raised->selection.faces.size() == 1,
          "Curved face extrusion must stay in face mode and select its cap");
    check(face(raised->model, corner_patch->id) == nullptr,
          "Curved face extrusion must move the source face and replace it with the cap");
    check(validate_body(raised->model, raised->selection.active, &error), error);
    const auto display = tessellate(raised->model, 32, &error);
    check(bool(display), error);
    std::map<std::pair<int, int>, int> edge_uses;
    for (const auto &polygon : display->polygons)
      for (size_t i = 0; i < polygon.size(); ++i)
        edge_uses[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])]++;
    for (const auto &[edge_pair, uses] : edge_uses)
      check(uses == 2, "Curved face extrusion must not leave a hole in the displayed solid");

    const Selection cap_selection = normalize_selection(raised->model, raised->selection);
    check(bool(extrusion_cap_wall_surfaces(raised->model, cap_selection)),
          "Recognize the curved cap's extrusion walls");
    const auto cap_samples = tessellate(raised->model, 64, &error);
    check(bool(cap_samples), error);
    for (Vec3 delta : {Vec3{.03, -.02, .05}, Vec3{-.01, .04, -.03}, Vec3{}}) {
      Affine translation;
      translation.translation = delta;
      auto moved = transform_selected(raised->model, cap_selection, translation, &error);
      check(bool(moved), "Translate a curved extrusion cap: " + error);
      check(validate_body(moved->model, moved->selection.active, &error), error);
      check(moved->selection.mode == 4 && moved->selection.faces == cap_selection.faces,
            "Moving a curved cap must preserve face mode and selected source faces");
      auto cached = translated_cap_samples(raised->model, cap_selection, moved->model,
                                          *cap_samples, delta, &error);
      auto fresh = tessellate(moved->model, 64, &error);
      check(bool(cached) && bool(fresh), error);
      check(cached->polygons == fresh->polygons && cached->positions.size() == fresh->positions.size(),
            "Moving a curved cap must preserve display topology");
      for (size_t i = 0; i < fresh->positions.size(); ++i)
        check(length(cached->positions[i] - fresh->positions[i]) < 1e-10,
              "Cached curved cap translation disagrees with exact tessellation");
      for (size_t i = 0; i < fresh->corner_normals.size(); ++i)
        for (size_t j = 0; j < fresh->corner_normals[i].size(); ++j)
          check(length(cached->corner_normals[i][j] - fresh->corner_normals[i][j]) < 1e-10,
                "Curved cap translation must retain exact wall shading");
    }

    auto prepared = PreparedFaceRegionExtrusion::create(
        std::make_shared<const Model>(rounded->model), selected_patch, &error);
    check(bool(prepared), "Prepare a curved face-region extrusion: " + error);
    for (const Vec3 offset : {Vec3{.13, .07, -.2}, Vec3{.26, .14, -.4}, Vec3{.1, .2, -.15}}) {
      auto regular = extrude_elements(rounded->model, selected_patch, offset, &error);
      auto preview = prepared->preview(offset, true, &error);
      check(bool(regular) && bool(preview), "Prepared curved extrusion preview: " + error);
      check(encode(regular->model, regular->selection) ==
                encode(*preview->model, preview->selection),
            "Prepared curved extrusion changed exact geometry or selection");
      check(preview->validation && preview->validation->matches(preview->model),
            "Curved extrusion validation must belong to its exact preview model");
      auto reference = tessellate(regular->model, 64, &error, true);
      check(bool(reference), error);
      check(preview->samples->positions.size() == reference->positions.size() &&
                preview->samples->polygons == reference->polygons &&
                preview->samples->vertex_source == reference->vertex_source &&
                preview->samples->face_source == reference->face_source,
            "Prepared curved extrusion changed display geometry or selectable identities");
      for (size_t i = 0; i < reference->positions.size(); ++i)
        check(length(preview->samples->positions[i] - reference->positions[i]) < 1e-10,
              "Prepared curved extrusion sample coordinates must match exact evaluation");
      for (size_t i = 0; i < reference->corner_normals.size(); ++i)
        for (size_t j = 0; j < reference->corner_normals[i].size(); ++j)
          check(length(preview->samples->corner_normals[i][j] -
                       reference->corner_normals[i][j]) < 1e-12,
                "Prepared curved extrusion changed shading normals");
    }
    const Vec3 native_offset{.2, .1, -.1};
    auto native_regular = extrude_elements(rounded->model, selected_patch, native_offset, &error);
    auto native_preview = prepared->preview(native_offset, false, &error);
    auto native_reference = native_regular ?
                                tessellate(native_regular->model, 64, &error, false) :
                                std::nullopt;
    check(bool(native_regular) && bool(native_preview) && bool(native_reference), error);
    check(native_preview->samples->positions == native_reference->positions &&
              native_preview->samples->polygons == native_reference->polygons,
          "Native-normal mode changed prepared curved extrusion geometry");
    for (const auto &normals : native_preview->samples->corner_normals)
      check(normals.empty(), "Native-normal previews must not retain analytic corner normals");
    check(!prepared->preview({0, 0, 0}, true, &error),
          "Prepared curved extrusion accepted a zero offset");
  }
  for (int subdivisions : {1, 2, 3}) {
    Selection selected;
    selected.mode = 1;
    selected.vertices = {cube.vertices.front().id};
    const auto rounded = fillet(cube, selected, .2, subdivisions, &error, true);
    check(bool(rounded), error);
    check(rounded->selection.mode == 1, "Vertex fillet must preserve vertex selection mode");
    check(validate_body(rounded->model, cube.faces.front().id, &error), error);
    int spherical_faces = 0;
    for (const Face &f : rounded->model.faces)
      spherical_faces += surface(rounded->model, f.surface)->kind == SurfaceKind::Sphere;
    const int expected_corner_faces = subdivisions == 1 ?
                                          1 :
                                          3 * (subdivisions / 2) *
                                                  (subdivisions - subdivisions / 2) +
                                              subdivisions % 2;
    check(spherical_faces == expected_corner_faces,
          "Vertex fillet must create three structured quad grids");
    const auto display = tessellate(rounded->model, 32, &error);
    check(bool(display), error);
    std::map<std::pair<int, int>, int> display_edges;
    for (const auto &polygon : display->polygons)
      for (size_t i = 0; i < polygon.size(); ++i)
        display_edges[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])]++;
    for (const auto &[edge_pair, uses] : display_edges)
      check(uses == 2, "Vertex fillet display must remain watertight");
    if (subdivisions == 2)
      check(volume(rounded->model) > 0 && volume(rounded->model) < volume(cube),
            "Vertex fillet must remove the sharp corner without inverting the solid");
  }
  {
    Selection top_face;
    top_face.mode = 4;
    top_face.faces = {cube.faces[1].id};
    auto top_rounded = fillet(cube, top_face, .12, 2, &error);
    check(bool(top_rounded), error);
    std::set<Id> existing_curved_surfaces;
    for (const Surface &s : top_rounded->model.surfaces)
      if (s.kind != SurfaceKind::Plane)
        existing_curved_surfaces.insert(s.id);

    Selection bottom_edge;
    bottom_edge.mode = 2;
    for (const Edge &e : top_rounded->model.edges) {
      const Vec3 a = vertex(top_rounded->model, e.vertices[0])->position;
      const Vec3 b = vertex(top_rounded->model, e.vertices[1])->position;
      if (a.z == -1 && b.z == -1 && a.y == -1 && b.y == -1) {
        bottom_edge.edges = {e.id};
        break;
      }
    }
    check(bottom_edge.edges.size() == 1, "Find bottom edge beside the existing top fillet");
    auto bottom_rounded = fillet(top_rounded->model, bottom_edge, .1, 1, &error);
    check(bool(bottom_rounded), error);
    check(validate_body(bottom_rounded->model, bottom_rounded->selection.active, &error), error);
    for (Id id : existing_curved_surfaces)
      check(surface(bottom_rounded->model, id),
            "A new edge fillet must preserve earlier curved fillet surfaces");
    const auto display = tessellate(bottom_rounded->model, 32, &error);
    check(bool(display), error);
    std::map<std::pair<int, int>, int> display_edges;
    for (const auto &polygon : display->polygons)
      for (size_t i = 0; i < polygon.size(); ++i)
        display_edges[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])]++;
    for (const auto &[edge_pair, uses] : display_edges)
      check(uses == 2, "Repeated solid fillets must keep the displayed body watertight");
  }
  {
    Selection all_vertices;
    all_vertices.mode = 1;
    for (const Vertex &v : cube.vertices)
      all_vertices.vertices.push_back(v.id);
    auto vertex_chamfer = chamfer(cube, all_vertices, .1, true, &error);
    check(bool(vertex_chamfer), error);

    Selection all_edges;
    all_edges.mode = 2;
    for (const Edge &e : vertex_chamfer->model.edges)
      all_edges.edges.push_back(e.id);
    auto edge_chamfer = chamfer(vertex_chamfer->model, all_edges, .1, false, &error);
    check(bool(edge_chamfer), error);

    auto face_area = [](const Model &model, const Face &f) {
      Vec3 sum;
      for (size_t i = 0; i < f.outer.size(); ++i) {
        auto loop_start = [&](const Coedge &use) {
          const Edge &e = *edge(model, use.edge);
          return e.vertices[use.reversed ? 1 : 0];
        };
        const Vec3 a = vertex(model, loop_start(f.outer[i]))->position;
        const Vec3 b = vertex(model, loop_start(f.outer[(i + 1) % f.outer.size()]))->position;
        sum = sum + cross(a, b);
      }
      return length(sum) * .5;
    };
    const Face *largest_face = &edge_chamfer->model.faces.front();
    for (const Face &f : edge_chamfer->model.faces)
      if (surface(edge_chamfer->model, f.surface)->kind == SurfaceKind::Plane &&
          face_area(edge_chamfer->model, f) > face_area(edge_chamfer->model, *largest_face))
        largest_face = &f;
    Selection selected_face;
    selected_face.mode = 4;
    selected_face.faces = {largest_face->id};
    auto face_fillet = fillet(edge_chamfer->model, selected_face, .05, 2, &error);
    check(bool(face_fillet), error);

    Selection all_after_face_fillet;
    all_after_face_fillet.mode = 1;
    for (const Vertex &v : face_fillet->model.vertices)
      all_after_face_fillet.vertices.push_back(v.id);
    std::string warning;
    auto vertex_fillet = fillet(
        face_fillet->model, all_after_face_fillet, .05, 2, &error, true, &warning);
    check(bool(vertex_fillet), error);
    check(validate_body(vertex_fillet->model, face_fillet->model.faces.front().id, &error), error);
    check(!warning.empty(), "Mixed vertex selections must explain which corners were skipped");
  }
  {
    Selection selected;
    selected.mode = 2;
    selected.edges = {cube.edges.front().id};
    const auto rounded = fillet(cube, selected, .2, 1, &error);
    check(bool(rounded), error);
    Selection cap;
    cap.mode = 4;
    for (const Face &f : rounded->model.faces) {
      if (surface(rounded->model, f.surface)->kind != SurfaceKind::Plane)
        continue;
      for (const Coedge &use : f.outer)
        if (curve(rounded->model, edge(rounded->model, use.edge)->curve)->kind ==
            CurveKind::RationalQuadratic)
          cap.faces = {f.id};
    }
    check(!cap.faces.empty(), "Single-edge fillet must leave an exact rounded planar end face");
    const auto copy = duplicate_elements(rounded->model, cap, &error);
    check(bool(copy), error);
    const auto profile = prepare_profile(copy->model, copy->selection, &error);
    check(bool(profile), error);
    const auto extended = extrude(*profile, .3, &error);
    check(bool(extended), error);
    check(validate_body(extended->model, extended->selection.active, &error), error);
    check(bool(tessellate(extended->model, 32, &error)), error);
  }
  {
    const Model angled = polyhedron(
        {{-1, -1, -1},
         {1, -1, -1},
         {1, 1, -1},
         {-1, 1, -1},
         {-.6, -1, 1},
         {1.4, -1, 1},
         {1.4, 1, 1},
         {-.6, 1, 1}},
        {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}});
    Selection cap;
    cap.mode = 4;
    cap.faces = {angled.faces[1].id};
    auto rounded = fillet(angled, cap, .35, 1, &error);
    check(bool(rounded), error);
    check_shared_profile_joins(rounded->model);
    const auto display = tessellate(rounded->model, 64, &error);
    check(bool(display), error);
    std::set<Id> logical_faces(display->face_source.begin(), display->face_source.end());
    check(logical_faces.size() == 10,
          "One segment must match six planes and four shared-profile strips");
    const auto bytes = encode(rounded->model, rounded->selection);
    const auto restored = decode(bytes.data(), bytes.size(), &error);
    check(bool(restored), error);
    check_shared_profile_joins(restored->model);
    Selection all;
    all.mode = 4;
    for (const Face &f : restored->model.faces)
      all.faces.push_back(f.id);
    Affine reflection;
    reflection.columns = {{{-1.1, 0, 0}, {.15, 1.2, 0}, {0, 0, .9}}};
    const auto transformed = transform_selected(restored->model, all, reflection, &error);
    check(bool(transformed), error);
    check_shared_profile_joins(transformed->model);
    const auto copied = duplicate_elements(transformed->model, all, &error);
    check(bool(copied), error);
    check(validate_body(copied->model, copied->selection.faces.front(), &error), error);
    Affine move;
    move.translation = {4, 0, 0};
    const auto moved = transform_selected(copied->model, copied->selection, move, &error);
    check(bool(moved), error);
    check_shared_profile_joins(moved->model);
  }
  {
    const Model skew = polyhedron(
        {{-1.4, -1, -1},
         {.6, -1, -1},
         {1.4, 1, -1},
         {-.6, 1, -1},
         {-1.4, -1, 1},
         {.6, -1, 1},
         {1.4, 1, 1},
         {-.6, 1, 1}},
        {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}});
    Selection selected;
    selected.mode = 4;
    selected.faces = {skew.faces[1].id};
    for (int divisions : {1, 3}) {
      auto rounded = fillet(skew, selected, .12, divisions, &error);
      check(bool(rounded), error);
      check_shared_profile_joins(rounded->model);
      check(validate_body(rounded->model, rounded->selection.active, &error), error);
      check(bool(tessellate(rounded->model, 32, &error)), error);
      const auto bytes = encode(rounded->model, rounded->selection);
      check(bool(decode(bytes.data(), bytes.size(), &error)), error);
    }
  }
  for (const Face &f : cube.faces) {
    Selection selected;
    selected.mode = 4;
    selected.faces = {f.id};
    for (int divisions : {1, 3}) {
      auto rounded = fillet(cube, selected, .12, divisions, &error);
      check(bool(rounded), error);
      check_shared_profile_joins(rounded->model);
      check(validate_body(rounded->model, rounded->selection.active, &error), error);
      const auto display = tessellate(rounded->model, 32, &error);
      check(bool(display), error);
      std::map<std::pair<int, int>, int> incidence;
      for (const auto &polygon : display->polygons)
        for (size_t i = 0; i < polygon.size(); ++i)
          incidence[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])]++;
      for (const auto &[pair, count] : incidence)
        check(count == 2, "Face perimeter fillet display must be watertight");
    }
  }
  for (const Model &oblique :
       {polyhedron(
            {{-1.4, -1, -1},
             {.6, -1, -1},
             {.6, 1, -1},
             {-1.4, 1, -1},
             {-.6, -1, 1},
             {1.4, -1, 1},
             {1.4, 1, 1},
             {-.6, 1, 1}},
            {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}}),
        polyhedron(
            {{-1, -1, -1},
             {1, -1, -1},
             {1, 1, -1},
             {-1, 1, -1},
             {-.65, -.8, 1},
             {.65, -.8, 1},
             {.65, .8, 1},
             {-.65, .8, 1}},
            {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}})})
  {
    for (const Edge &e : oblique.edges) {
      Selection selected;
      selected.mode = 2;
      selected.edges = {e.id};
      for (int divisions : {1, 3}) {
        auto rounded = fillet(oblique, selected, .12, divisions, &error);
        check(bool(rounded), error);
        check(validate_body(rounded->model, rounded->selection.active, &error), error);
        const auto display = tessellate(rounded->model, 32, &error);
        check(bool(display), error);
        std::map<std::pair<int, int>, int> incidence;
        for (const auto &polygon : display->polygons)
          for (size_t i = 0; i < polygon.size(); ++i)
            incidence[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])]++;
        for (const auto &[pair, count] : incidence)
          check(count == 2, "Oblique fillet display must be watertight");
        const auto bytes = encode(rounded->model, rounded->selection);
        check(bool(decode(bytes.data(), bytes.size(), &error)), error);
      }
    }
  }
  for (const Model &angled :
       {polyhedron(
            {{-1.4, -1, -1},
             {.6, -1, -1},
             {.6, 1, -1},
             {-1.4, 1, -1},
             {-.6, -1, 1},
             {1.4, -1, 1},
             {1.4, 1, 1},
             {-.6, 1, 1}},
            {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}}),
        polyhedron(
            {{-1, -1, -1},
             {1, -1, -1},
             {1, 1, -1},
             {-1, 1, -1},
             {-.65, -.8, 1},
             {.65, -.8, 1},
             {.65, .8, 1},
             {-.65, .8, 1}},
            {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}})})
  {
    for (const Face &f : angled.faces) {
      Selection selected;
      selected.mode = 4;
      selected.faces = {f.id};
      for (int divisions : {1, 3}) {
        auto rounded = fillet(angled, selected, .12, divisions, &error);
        check(bool(rounded), error);
        check_shared_profile_joins(rounded->model);
        check(validate_body(rounded->model, rounded->selection.active, &error), error);
        const auto display = tessellate(rounded->model, 32, &error);
        check(bool(display), error);
        std::map<std::pair<int, int>, int> incidence;
        for (const auto &polygon : display->polygons)
          for (size_t i = 0; i < polygon.size(); ++i)
            incidence[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])]++;
        for (const auto &[pair, count] : incidence)
          check(count == 2, "Mixed-angle face fillet must have a watertight display");
      }
    }
  }
  for (const Edge &e : cube.edges) {
    Selection selected;
    selected.mode = 2;
    selected.edges = {e.id};
    for (int subdivisions : {1, 3}) {
      auto rounded = fillet(cube, selected, .2, subdivisions, &error);
      check(bool(rounded), error);
      check(validate_body(rounded->model, rounded->selection.active, &error), error);
      check(bool(tessellate(rounded->model, 32, &error)), error);
    }
  }
  {
    Selection selected;
    selected.mode = 2;
    for (const Edge &e : cube.edges)
      if (std::abs(vertex(cube, e.vertices[1])->position.z -
                   vertex(cube, e.vertices[0])->position.z) > 1)
        selected.edges.push_back(e.id);
    auto rounded = fillet(cube, selected, .2, 2, &error);
    check(bool(rounded), error);
    check(validate_body(rounded->model, rounded->selection.active, &error), error);
    check(bool(tessellate(rounded->model, 32, &error)), error);
  }
  for (int subdivisions : {1, 2, 3, 32}) {
    Selection selected;
    selected.mode = 2;
    for (const Edge &e : cube.edges)
      selected.edges.push_back(e.id);
    auto rounded = fillet(cube, selected, .2, subdivisions, &error);
    check(bool(rounded), error);
    check(validate_body(rounded->model, rounded->selection.active, &error), error);
    int cylinders = 0, spheres = 0;
    for (const Surface &s : rounded->model.surfaces) {
      cylinders += s.kind == SurfaceKind::Ruled;
      spheres += s.kind == SurfaceKind::Sphere;
    }
    check(cylinders == 12 * subdivisions, "Fillet must split exact cylinder strips");
    check(spheres == 8, "Quad fillets must share one exact sphere support per corner");
    for (const Face &f : rounded->model.faces) {
      const Surface &support = *surface(rounded->model, f.surface);
      if (support.kind != SurfaceKind::Sphere || f.outer.size() != 4)
        continue;
      auto local = [&](Vec3 p) {
        p = p - support.origin;
        const double det = dot(support.u, cross(support.v, support.w));
        return Vec3{dot(p, cross(support.v, support.w)) / det,
                    dot(p, cross(support.w, support.u)) / det,
                    dot(p, cross(support.u, support.v)) / det};
      };
      std::vector<Vec3> points;
      for (const Coedge &use : f.outer) {
        const Edge &e = *edge(rounded->model, use.edge);
        points.push_back(local(vertex(rounded->model, e.vertices[use.reversed ? 1 : 0])->position));
      }
      for (int i = 0; i < 4; ++i) {
        const Vec3 q = points[i];
        Vec3 a = points[(i + 3) % 4], b = points[(i + 1) % 4];
        a = a - q * dot(a, q);
        b = b - q * dot(b, q);
        check(length(cross(a, b)) > 1e-4 * length(a) * length(b),
              "A corner quad must have four genuine corners, without a straight middle vertex");
      }
    }
    Model detached = rounded->model;
    for (auto it = detached.surfaces.rbegin(); it != detached.surfaces.rend(); ++it)
      if (it->kind == SurfaceKind::Sphere) {
        it->origin.x += .01;
        break;
      }
    check(!validate(detached, &error),
          "Cached shared-edge samples must still be checked against each corner support");
    const auto display = tessellate(rounded->model, 32, &error);
    check(bool(display), error);
    const auto native_display = tessellate(rounded->model, 32, &error, false);
    check(bool(native_display), error);
    check(native_display->positions == display->positions &&
              native_display->polygons == display->polygons &&
              native_display->vertex_source == display->vertex_source &&
              native_display->edge_source == display->edge_source &&
              native_display->face_source == display->face_source,
          "Normal method must preserve fillet geometry and selection identities");
    check(!native_display->has_analytic_normals,
          "Native shading must not request analytic normals");
    for (const auto &normals : native_display->corner_normals)
      check(normals.empty(), "Native shading must not generate analytic corner normals");
    std::map<std::pair<int, int>, int> incidence;
    for (const auto &polygon : display->polygons)
      for (size_t i = 0; i < polygon.size(); ++i)
        incidence[std::minmax(polygon[i], polygon[(i + 1) % polygon.size()])]++;
    for (const auto &[edge, count] : incidence)
      check(count == 2, "Fillet display must have a watertight shared boundary");
    if (subdivisions == 1 || subdivisions == 32) {
      Selection cap_selection;
      cap_selection.mode = 4;
      for (const Face &f : rounded->model.faces)
        if (surface(rounded->model, f.surface)->kind == SurfaceKind::Plane) {
          cap_selection.faces = {f.id};
          break;
        }
      auto cap_profile = prepare_profile(rounded->model, cap_selection, &error);
      check(bool(cap_profile), error);
      auto prepared = PreparedExtrusion::create(*cap_profile, &error);
      check(bool(prepared), error);
      for (double distance : {.1, .7}) {
        auto regular = extrude(*cap_profile, distance, &error);
        auto cached = prepared->evaluate(distance, &error);
        check(bool(regular) && bool(cached), error);
        check(encode(regular->model, regular->selection) ==
                  encode(cached->model, cached->selection),
              "Prepared extrusion changed exact geometry or selection");
        for (bool analytic : {true, true, false, false}) {
          auto preview = prepared->preview(distance, analytic, &error);
          auto reference = tessellate(regular->model, 64, &error, analytic);
          check(bool(preview) && bool(reference), error);
          check(preview->validation && preview->validation->matches(preview->model),
                "Extrusion preview validation must belong to its exact immutable model");
          check(validate_body(*preview->model, preview->selection.active, &error), error);
          check(preview->samples->positions == reference->positions &&
                    preview->samples->polygons == reference->polygons &&
                    preview->samples->vertex_source == reference->vertex_source &&
                    preview->samples->face_source == reference->face_source,
                "Extrusion sample cache changed geometry or selectable identities");
          for (size_t i = 0; i < reference->corner_normals.size(); ++i)
            for (size_t j = 0; j < reference->corner_normals[i].size(); ++j)
              check(length(preview->samples->corner_normals[i][j] -
                           reference->corner_normals[i][j]) < 1e-12,
                    "Extrusion sample cache changed shading normals");
        }
      }
      check(!prepared->evaluate(0, &error), "Prepared extrusion accepted zero distance");
      check(!prepared->evaluate(-1, &error), "Prepared extrusion accepted an unsupported inward cut");
    }
    const auto bytes = encode(rounded->model, rounded->selection);
    check(bool(decode(bytes.data(), bytes.size(), &error)), error);
  }
  Selection loose_face_selection;
  loose_face_selection.mode = 4;
  loose_face_selection.faces = {cube.faces.front().id};
  auto with_loose_face = duplicate_elements(cube, loose_face_selection, &error);
  check(bool(with_loose_face), error);
  Selection body_edge_selection;
  body_edge_selection.mode = 2;
  body_edge_selection.edges = {cube.edges.front().id};
  auto body_bevel = chamfer(with_loose_face->model, body_edge_selection, .125, false, &error);
  check(bool(body_bevel), error);
  check(validate_body(body_bevel->model, body_bevel->selection.active, &error), error);
  check(body_bevel->model.faces.size() == 8, "Bevel must leave the unrelated loose face alone");
  check(!chamfer(with_loose_face->model, with_loose_face->selection, .125, false, &error),
        "Bevel of an open face must refuse to claim it is a closed body");
  check(error.find("1 attached face") != std::string::npos,
        "Open-edge error must name the problem");
  {
    Model mixed = cube;
    const auto spline = bspline_curve(
        {2, {0, 0, 0, 1, 1, 1}, {{4, 0, 0}, {5, 1, 0}, {6, 0, 0}}, {1, .75, 1}}, &error);
    check(bool(spline), error);
    check(append_curve(mixed, *spline, 0, 1, 0, 0, false, nullptr, &error), error);
    const Edge wire = mixed.edges.back();
    const auto plain = chamfer(cube, loose_face_selection, .125, false, &error);
    const auto beveled = chamfer(mixed, loose_face_selection, .125, false, &error);
    check(bool(plain) && bool(beveled), error);
    check(beveled->selection.faces.size() == 4 &&
              validate_source_body(beveled->model, beveled->selection.active, &error),
          "A disconnected spline must not prevent beveling the four sides of a planar face");
    check(beveled->model.faces.size() == plain->model.faces.size() &&
              std::abs(volume(beveled->model) - volume(plain->model)) < 1e-12,
          "The spline changed the beveled cube");
    const Edge *kept = edge(beveled->model, wire.id);
    check(kept && kept->curve == wire.curve && kept->vertices == wire.vertices &&
              kept->start == wire.start && kept->end == wire.end &&
              curve(beveled->model, kept->curve)->spline == spline->spline,
          "Bevel changed the unrelated spline");
  }
  for (unsigned mask = 1; mask < (1u << cube.edges.size()); ++mask) {
    Selection s;
    s.mode = 2;
    for (size_t i = 0; i < cube.edges.size(); ++i)
      if (mask & (1u << i))
        s.edges.push_back(cube.edges[i].id);
    auto r = chamfer(cube, s, .125, false, &error);
    if (!r)
      std::cerr << "Bevel mask " << mask << ": ";
    check(bool(r), error);
    check(validate_body(r->model, r->model.faces.front().id, &error), error);
    check(volume(r->model) > 0 && volume(r->model) < 8, "Bevel changed body volume incorrectly");
    if (mask == 4095) {
      auto bytes = encode(r->model, r->selection);
      check(bool(decode(bytes.data(), bytes.size(), &error)), error);
      auto patched = chamfer(cube, s, .125, false, &error, BevelCornerStyle::Patch);
      check(bool(patched), error);
      check(validate_body(patched->model, patched->selection.active, &error), error);
      check(patched->model.faces.size() == r->model.faces.size() + 8,
            "Patch join adds a planar cap at each cube corner");
      int mesh_style_corners = 0;
      for (const Face &face : patched->model.faces) {
        if (face.outer.size() != 3)
          continue;
        bool mesh_style = true;
        for (const Coedge &use : face.outer) {
          const Edge &edge_use = *edge(patched->model, use.edge);
          const Vec3 p = vertex(patched->model, edge_use.vertices[use.reversed ? 1 : 0])->position;
          const std::array<double, 3> coordinates = {std::abs(p.x), std::abs(p.y), std::abs(p.z)};
          int original_planes = 0;
          for (double coordinate : coordinates)
            original_planes += std::abs(coordinate - 1) < 1e-9;
          mesh_style &= original_planes == 1;
        }
        mesh_style_corners += mesh_style;
      }
      check(mesh_style_corners == 8,
            "Patch corners must meet the original faces like the mesh bevel");
      check(volume(patched->model) > 0 && volume(patched->model) < volume(r->model),
            "Corner patches must trim the sharp bevel join");
    }
  }
  for (const Model &m :
       {cube,
        polyhedron({{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}},
                   {{0, 2, 4},
                    {2, 1, 4},
                    {1, 3, 4},
                    {3, 0, 4},
                    {2, 0, 5},
                    {1, 2, 5},
                    {3, 1, 5},
                    {0, 3, 5}})})
  {
    Selection s;
    s.mode = 1;
    for (const auto &v : m.vertices)
      s.vertices.push_back(v.id);
    auto r = chamfer(m, s, .1, true, &error);
    check(bool(r), error);
    check(validate_body(r->model, r->model.faces.front().id, &error), error);
    check(volume(r->model) > 0 && volume(r->model) < volume(m), "Vertex bevel volume");
  }
  Selection s;
  s.vertices = {cube.edges[0].vertices[0], cube.edges[0].vertices[1]};
  auto merged = merge_vertices(cube, s, MergeMode::Center, {}, 0, &error);
  check(bool(merged), error);
  check(merged->model.vertices.size() == 7, "Edge merge vertex count");
  check(validate_body(merged->model, merged->model.faces.front().id, &error), error);
  s.vertices.clear();
  for (const Vertex &v : cube.vertices)
    s.vertices.push_back(v.id);
  merged = merge_vertices(cube, s, MergeMode::Center, {}, 0, &error);
  check(bool(merged), error);
  check(merged->model.vertices.size() == 1 && merged->model.edges.empty() &&
            merged->model.faces.empty(),
        "Collapse all vertices");
  s = {};
  s.mode = 4;
  s.faces = {cube.faces[1].id};
  Affine shift;
  shift.translation = {.25, .5, 1};
  auto moved = transform_selected(cube, s, shift, &error);
  check(bool(moved), error);
  check(validate_body(moved->model, cube.faces[1].id, &error), error);
  check(std::abs(volume(moved->model) - 12) < 1e-10, "Moved cap volume");
  s = {};
  s.vertices = {cube.vertices[0].id};
  auto warped = transform_selected(cube, s, shift, &error);
  check(bool(warped), error);
  check(validate_body(warped->model, cube.faces[0].id, &error), error);
  check(warped->model.faces.size() > 6, "Warped quad must split into exact planes");
  Model wire;
  check(append_curve(wire, *line({0, 0, 0}, {1, 0, 0}), 0, 1, 0, 0, false, &s, &error), error);
  s = {};
  s.vertices = {wire.vertices[1].id};
  auto tip = extrude_elements(wire, s, {0, 2, 0}, &error);
  check(bool(tip), error);
  check(tip->model.vertices.size() == 3 && tip->model.edges.size() == 2, "Vertex extrusion");
  s = {};
  s.mode = 2;
  s.edges = {wire.edges[0].id};
  auto sheet = extrude_elements(wire, s, {0, 2, 0}, &error);
  check(bool(sheet), error);
  check(sheet->model.faces.size() == 1 && sheet->model.edges.size() == 4, "Edge extrusion");
  auto next = extrude_elements(sheet->model, sheet->selection, {0, 1, 1}, &error);
  check(bool(next), error);
  check(next->model.faces.size() == 2, "Repeated edge extrusion");
  check(!extrude_elements(wire, s, {1, 0, 0}, &error), "Reject collapsed sheet");
  {
    Model spline_wire;
    const RationalBSplineCurve spline{
        2, {0, 0, 0, 1, 1, 1}, {{0, 0, 0}, {.5, 1, 0}, {1, 0, 0}}, {1, 1, 1}};
    const auto profile = bspline_curve(spline, &error);
    check(bool(profile), "Build curved extrusion profile: " + error);
    Selection spline_selection;
    check(append_curve(spline_wire, *profile, 0, 1, 0, 0, false, &spline_selection, &error),
          "Append curved extrusion profile: " + error);
    spline_selection.mode = 2;
    check(validate_source(spline_wire, &error), "Validate curved extrusion input: " + error);
    auto duplicate = duplicate_elements(spline_wire, spline_selection, &error);
    check(bool(duplicate), "Duplicate a B-spline edge: " + error);
    const auto duplicate_model = std::make_shared<const Model>(duplicate->model);
    const auto duplicate_validation = ValidatedModel::create(duplicate_model, &error);
    const auto duplicate_samples = tessellate(*duplicate_model, 64, &error);
    check(bool(duplicate_validation) && bool(duplicate_samples), error);

    const Vec3 first_offset{0, 0, 1};
    auto first = extrude_elements(
        *duplicate_model, duplicate->selection, first_offset, &error, &*duplicate_validation);
    check(bool(first), "Extrude a B-spline edge: " + error);
    check(validate_source(first->model, &error), "Validate first B-spline wall: " + error);
    check(bool(tessellate(first->model, 32, &error)), "Display first B-spline wall: " + error);
    const auto appended = std::make_shared<const Model>(first->model);
    check(bool(ValidatedModel::create_appended(appended, *duplicate_validation, &error)), error);
    const auto reused = tessellate_appended(*duplicate_model, *appended, *duplicate_samples);
    check(reused && reused->polygons.size() > duplicate_samples->polygons.size(),
          "Appending a spline wall must reuse the original loose edge samples");
    const auto full_samples = tessellate(*appended, 64, &error);
    check(full_samples && reused->positions == full_samples->positions &&
              reused->vertex_source == full_samples->vertex_source &&
              reused->edges == full_samples->edges && reused->edge_source == full_samples->edge_source &&
              reused->polygons == full_samples->polygons,
          "Cached spline extrusion must match a full rebuild's saved display order");
    Model changed = *appended;
    changed.vertices.front().position.x += 1;
    check(!duplicate_validation->validate_append(changed),
          "Append validation accepted a change to previously checked geometry");
    const Edge &first_cap = *edge(first->model, first->selection.edges.front());
    const Curve &first_cap_curve = *curve(first->model, first_cap.curve);
    for (double t : {0.0, .25, .5, .75, 1.0})
      check(length(evaluate(first_cap_curve, t) - (evaluate(*profile, t) + first_offset)) < 1e-12,
            "Extruded spline cap control points must move with the cap");

    const Vec3 second_offset{0, 1, 0};
    auto second = extrude_elements(first->model, first->selection, second_offset, &error);
    check(bool(second), "Extrude the new B-spline edge again: " + error);
    check(validate_source(second->model, &error), "Validate chained B-spline walls: " + error);
    check(bool(tessellate(second->model, 32, &error)), "Display chained B-spline walls: " + error);
  }
  Selection tip_selection;
  tip_selection.vertices = {tip->model.vertices[1].id};
  auto wire_bevel = chamfer(tip->model, tip_selection, .1, true, &error);
  check(bool(wire_bevel), error);
  check(wire_bevel->model.vertices.size() == 4 && wire_bevel->model.edges.size() == 3,
        "Wire vertex bevel");
  auto wire_vertex_fillet = fillet(tip->model, tip_selection, .1, 1, &error, true);
  check(bool(wire_vertex_fillet), error);
  check(wire_vertex_fillet->selection.mode == 1 && wire_vertex_fillet->model.edges.size() == 3 &&
            std::any_of(wire_vertex_fillet->model.curves.begin(),
                        wire_vertex_fillet->model.curves.end(),
                        [](const Curve &c) { return c.kind == CurveKind::Conic; }),
        "A selected wire vertex must make a curved fillet and stay in vertex mode");
  Selection wire_edge_selection;
  wire_edge_selection.mode = 2;
  for (const Edge &e : tip->model.edges)
    if (e.vertices[0] == tip->model.vertices[1].id ||
        e.vertices[1] == tip->model.vertices[1].id)
    {
      wire_edge_selection.edges = {e.id};
      break;
    }
  auto selected_wire_edge_bevel = chamfer(tip->model, wire_edge_selection, .1, true, &error);
  check(bool(selected_wire_edge_bevel), error);
  check(selected_wire_edge_bevel->selection.mode == 2 &&
            !selected_wire_edge_bevel->selection.edges.empty() &&
            selected_wire_edge_bevel->model.faces.empty(),
        "Ctrl+Shift+B on a wire edge must keep edge mode and bevel its corners");
  auto selected_wire_edge_fillet = fillet(tip->model, wire_edge_selection, .1, 3, &error, true);
  check(bool(selected_wire_edge_fillet), error);
  check(selected_wire_edge_fillet->selection.mode == 2 &&
            selected_wire_edge_fillet->selection.edges.size() == 3 &&
            selected_wire_edge_fillet->model.faces.empty(),
        "Segmented Ctrl+Shift+B on a wire edge must keep edge mode and select its fillet");
  double wire_fillet_angle = 0;
  for (Id id : selected_wire_edge_fillet->selection.edges) {
    const Edge &e = *edge(selected_wire_edge_fillet->model, id);
    const Curve &arc = *curve(selected_wire_edge_fillet->model, e.curve);
    check(arc.kind == CurveKind::Conic,
          "A segmented wire fillet must use exact circular arcs, not straight chamfer edges");
    check(std::abs(length(arc.u) - .1) < 1e-10,
          "Wire fillet radius must match the requested width at a right-angle corner");
    wire_fillet_angle += std::abs(e.end - e.start);
  }
  check(std::abs(wire_fillet_angle - std::acos(-1.0) * .5) < 1e-10,
        "Wire fillet subdivisions must share one exact quarter-circle");
  Model separate;
  Selection endpoints;
  check(append_curve(separate, *line({0, 0, 0}, {1, 0, 0}), 0, 1, 0, 0, false, nullptr, &error),
        error);
  check(append_curve(separate, *line({1, 0, 0}, {2, 0, 0}), 0, 1, 0, 0, false, nullptr, &error),
        error);
  endpoints.vertices = {separate.vertices[1].id, separate.vertices[2].id};
  auto welded = merge_vertices(separate, endpoints, MergeMode::Distance, {}, 1e-6, &error);
  check(bool(welded), error);
  check(welded->model.vertices.size() == 3 && welded->model.edges.size() == 2,
        "Weld coincident endpoints");
  endpoints.vertices = {separate.vertices.front().id, separate.vertices.back().id};
  endpoints.active = endpoints.vertices.back();
  auto last = merge_vertices(separate, endpoints, MergeMode::Last, {}, 0, &error);
  check(bool(last), error);
  check(vertex(last->model, endpoints.active)->position == Vec3{2, 0, 0},
        "Merge at active vertex");
  auto cursor = merge_vertices(separate, endpoints, MergeMode::Cursor, {1, 2, 3}, 0, &error);
  check(bool(cursor), error);
  check(vertex(cursor->model, cursor->selection.vertices.front())->position == Vec3{1, 2, 3},
        "Merge at cursor");
  s = {};
  s.mode = 4;
  s.faces = {cube.faces[0].id};
  auto removed = delete_elements(cube, s, DeleteMode::OnlyFaces, &error);
  check(bool(removed), error);
  check(removed->model.faces.size() == 5 && removed->model.edges.size() == 12,
        "Only faces deletion");
  std::cout << "Source editing checks passed (4,095 bevel edge combinations, valence-4 corners, "
               "merge, transforms, extrusion, deletion)\n";
}
