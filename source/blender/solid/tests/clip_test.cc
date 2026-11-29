/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_cells.hh"
#include "SOL_classify.hh"
#include "SOL_clip.hh"
#include "SOL_spline.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>

using namespace blender::solid;

static void require(bool condition, const std::string &message)
{
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}

static Profile rectangle(double size)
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
  const auto profile = prepare_profile(model, selection, &error);
  require(bool(profile), error);
  return *profile;
}

static Model cylinder(double distance)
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
  const auto body = extrude(*profile, distance, &error);
  require(bool(body), error);
  return body->model;
}

static Vec3 area_integral(const Model &model, const std::vector<Coedge> &loop)
{
  Vec3 integral{};
  for (Coedge use : loop) {
    const Edge &e = *edge(model, use.edge);
    const Curve &c = *curve(model, e.curve);
    const double a = use.reversed ? e.end : e.start, b = use.reversed ? e.start : e.end;
    if (c.kind == CurveKind::Line)
      integral = integral + cross(c.origin, c.u) * (b - a);
    else
      integral = integral + cross(c.origin, c.u) * (std::cos(b) - std::cos(a)) +
                 cross(c.origin, c.v) * (std::sin(b) - std::sin(a)) + cross(c.u, c.v) * (b - a);
  }
  return integral;
}

// Exact divergence/Green integrals for the supported native surface and trim families.
// This validation does not use the display mesh, including for oblique cylindrical sections.
static double volume(const Model &model)
{
  double result = 0;
  for (const Face &face : model.faces) {
    Surface support = *surface(model, face.surface);
    if (support.kind == SurfaceKind::Extrusion) {
      const Curve &c = *curve(model, support.curve);
      support.origin = c.origin;
      support.w = support.u;
      support.u = c.u;
      support.v = c.v;
      support.kind = SurfaceKind::Cylinder;
    }
    auto add = [&](const std::vector<Coedge> &loop) {
      if (support.kind == SurfaceKind::Plane) {
        result += dot(support.origin, area_integral(model, loop)) * face.orientation / 6;
        return;
      }
      require(support.kind == SurfaceKind::Cylinder, "Unexpected volume surface");
      const double determinant = dot(support.u, cross(support.v, support.w));
      auto direction = [&](Vec3 p) {
        return Vec3{dot(p, cross(support.v, support.w)) / determinant,
                    dot(p, cross(support.w, support.u)) / determinant,
                    dot(p, cross(support.u, support.v)) / determinant};
      };
      const double gx = dot(support.origin, cross(support.v, support.w));
      const double gy = -dot(support.origin, cross(support.u, support.w));
      for (Coedge use : loop) {
        const Edge &e = *edge(model, use.edge);
        const Curve &c = *curve(model, e.curve);
        if (c.kind == CurveKind::Line)
          continue;  // Cylinder generators have d(theta)=0.
        require(c.kind == CurveKind::Conic, "Unexpected volume trim");
        const Vec3 p = direction(c.origin - support.origin);
        const Vec3 u = direction(c.u), v = direction(c.v);
        const double rate = u.x * v.y - u.y * v.x > 0 ? 1 : -1;
        const double a = use.reversed ? e.end : e.start, b = use.reversed ? e.start : e.end;
        const double g0 = determinant + gx * p.x + gy * p.y;
        const double gc = gx * u.x + gy * u.y, gs = gx * v.x + gy * v.y;
        const double delta = b - a, sin_delta = std::sin(b) - std::sin(a);
        const double cos_delta = std::cos(a) - std::cos(b);
        const double cos_square = delta / 2 + (std::sin(2 * b) - std::sin(2 * a)) / 4;
        const double sin_square = delta / 2 - (std::sin(2 * b) - std::sin(2 * a)) / 4;
        const double sin_cos = (std::sin(b) * std::sin(b) - std::sin(a) * std::sin(a)) / 2;
        const double integral = p.z * g0 * delta + (p.z * gc + u.z * g0) * sin_delta +
                                (p.z * gs + v.z * g0) * cos_delta + u.z * gc * cos_square +
                                v.z * gs * sin_square + (u.z * gs + v.z * gc) * sin_cos;
        result -= rate * integral * face.orientation / 3;
      }
    };
    add(face.outer);
    for (const auto &hole : face.holes)
      add(hole);
  }
  return result;
}

static Surface plane(Vec3 origin, Vec3 u, Vec3 v)
{
  Surface result;
  result.kind = SurfaceKind::Plane;
  result.origin = origin;
  result.u = u;
  result.v = v;
  return result;
}

static BooleanBodyPlaneSplit split(const Model &source,
                                   const Surface &cut,
                                   double negative_volume,
                                   double positive_volume,
                                   double tolerance = 0)
{
  std::string error;
  const auto before = encode(source, {});
  const auto result = boolean_split_body_by_plane(source, cut, tolerance, &error);
  require(bool(result), "Body plane split failed: " + error);
  require(before == encode(source, {}), "Body plane split mutated its source");
  const double neg = volume(result->negative), pos = volume(result->positive);
  require(std::abs(neg - negative_volume) < 1e-9 && std::abs(pos - positive_volume) < 1e-9,
          "Body plane split changed analytic volume: " + std::to_string(neg) + ", " +
              std::to_string(pos));
  for (const Model *side : {&result->negative, &result->positive})
    for (const Face &f : side->faces)
      require(validate_body(*side, f.id, &error), error);
  return *result;
}

static void conic_loft_splits()
{
  constexpr double pi = std::numbers::pi;
  Model cone;
  std::string error;
  Selection rim;
  require(append_curve(cone, *circle({}, {2, 0, 0}, {0, 0, 1}), 0, 2 * pi, 0, 0, true,
                       &rim, &error),
          error);
  const Edge base = *edge(cone, rim.edges.front());
  Selection generator;
  require(append_curve(cone, *line({2, 0, 0}, {0, 0, 2}), 0, 1, base.vertices[0], 0, false,
                       &generator, &error),
          error);
  const Id seam = generator.edges.front();
  auto cap = plane({}, {1, 0, 0}, {0, 1, 0});
  cap.id = cone.next_id++;
  Surface wall;
  wall.id = cone.next_id++;
  wall.kind = SurfaceKind::Cone;
  wall.origin = {0, 0, 2};
  wall.curve = base.curve;
  wall.end = 2 * pi;
  cone.surfaces = {cap, wall};
  cone.faces.push_back({cone.next_id++, cap.id, {{base.id, true}}});
  cone.faces.push_back({cone.next_id++, wall.id, {{base.id, false}, {seam, false}, {seam, true}}});
  const auto original = encode(cone, {});
  require(!original.empty() && validate_body(cone, cone.faces.front().id, &error), error);

  const auto cut = [&](const Model &source, double z, double sx = 0, double sy = 0) {
    const auto result = boolean_split_body_by_plane(
        source, plane({0, 0, z}, {1, 0, sx}, {0, 1, sy}), 1e-12, &error);
    require(bool(result), "Native conic loft split failed: " + error);
    return *result;
  };
  const auto measured_volume = [&](const Model &source) {
    require(!source.faces.empty() && validate_source_body(source, source.faces.front().id, &error),
            "Conic loft cut did not close its native boundary");
    auto samples = tessellate(source, 256, &error);
    require(bool(samples), "Conic loft could not be displayed: " + error);
    double result = 0;
    for (const auto &polygon : samples->polygons) {
      const Vec3 a = samples->positions[polygon.front()];
      for (size_t i = 1; i + 1 < polygon.size(); ++i) {
        result += dot(a, cross(samples->positions[polygon[i]],
                              samples->positions[polygon[i + 1]])) /
                  6;
      }
    }
    return result;
  };
  const auto halves = cut(cone, 1);
  require(std::abs(measured_volume(halves.negative) - 7 * pi / 3) < .002 &&
              std::abs(measured_volume(halves.positive) - pi / 3) < .002,
          "Conic section did not preserve the expected cone and frustum volumes");
  const auto saved = encode(halves.negative, {});
  const auto reopened = decode(saved.data(), saved.size(), &error);
  require(bool(reopened), "Cut conic loft did not reopen: " + error);
  const auto recut = cut(reopened->model, .5);
  require(std::abs(measured_volume(recut.negative) - 37 * pi / 24) < .002 &&
              std::abs(measured_volume(recut.positive) - 19 * pi / 24) < .002,
          "Recutting a saved frustum did not preserve the expected volumes");
  const std::array layers{recut.negative, recut.positive, halves.positive};
  const auto layered = boolean_assemble_cells(layers, 1e-12, &error);
  require(layered && layered->faces.size() == 4, "Could not assemble joined cone bands: " + error);
  // The side of the next section intersects the lower two rims and must
  // carry their matched angular subdivisions up to the unchanged cone tip.
  const auto layered_cut = cut(*layered, .25, .25);
  constexpr double layered_lower = 2.53924362069;
  require(std::abs(measured_volume(layered_cut.negative) - layered_lower) < .003 &&
              std::abs(measured_volume(layered_cut.positive) - (8 * pi / 3 - layered_lower)) <
                  .003,
          "Cuts through joined cone bands did not preserve both closed volumes");
  const auto cone_volume_above = [&](double z, double slope) {
    return pi * std::pow(2 - z, 3) / (3 * std::pow(1 - slope * slope, 1.5));
  };
  Model legacy = reopened->model;
  for (const Face &f : legacy.faces) {
    for (Surface &s : legacy.surfaces) {
      if (s.id == f.surface && s.kind == SurfaceKind::Cone && f.outer.size() == 4) {
        s.kind = SurfaceKind::Ruled;
        s.other_curve = edge(legacy, f.outer[2].edge)->curve;
      }
    }
  }
  const auto legacy_saved = encode(legacy, {});
  const auto legacy_reopened = decode(legacy_saved.data(), legacy_saved.size(), &error);
  require(bool(legacy_reopened), "Earlier ruled cone result could not reopen: " + error);
  const auto legacy_recut = cut(legacy_reopened->model, .5, -.0625);
  const double recut_above = cone_volume_above(.5, -.0625);
  require(std::abs(measured_volume(legacy_recut.negative) - (8 * pi / 3 - recut_above)) < .002 &&
              std::abs(measured_volume(legacy_recut.positive) - (recut_above - pi / 3)) < .002,
          "An angled cut did not preserve the volume of an earlier ruled cone");

  const auto angled = cut(cone, 1, .125);
  const double above_angle = cone_volume_above(1, .125);
  require(std::abs(measured_volume(angled.negative) - (8 * pi / 3 - above_angle)) < .002 &&
              std::abs(measured_volume(angled.positive) - above_angle) < .002,
          "Elliptic section did not preserve both cone volumes");
  const auto angled_saved = encode(angled.negative, {});
  const auto angled_reopened = decode(angled_saved.data(), angled_saved.size(), &error);
  require(bool(angled_reopened), "Angled conical band did not reopen: " + error);
  Model invalid = angled_reopened->model;
  const auto wall_face = std::find_if(invalid.faces.begin(), invalid.faces.end(), [&](const Face &f) {
    return surface(invalid, f.surface)->kind == SurfaceKind::Cone;
  });
  require(wall_face != invalid.faces.end() && wall_face->outer.size() == 4,
          "Angled conical band did not retain its native support");
  const Id upper_curve = edge(invalid, wall_face->outer[2].edge)->curve;
  for (Curve &c : invalid.curves) {
    if (c.id == upper_curve) {
      // Change the intervening arc while retaining its seam and cap plane.
      c.v = c.v * 1.001;
    }
  }
  require(!validate_source(invalid), "A rim leaving its cone was accepted");
  const auto angled_recut = cut(angled_reopened->model, .5, -.0625);
  require(std::abs(measured_volume(angled_recut.negative) - (8 * pi / 3 - recut_above)) < .002 &&
              std::abs(measured_volume(angled_recut.positive) - (recut_above - above_angle)) < .002,
          "An independently angled recut changed the saved conical band");

  // Integrate r * (2 - r - max(0, 1 + slope * r * cos(theta))) over the
  // positive part of the cone. Both signs cut through the base rim; the
  // reflected case puts both collapsed generators on one face.
  constexpr double rim_crossing_volume = 2.0170148306716;
  for (double slope : {-.625, .625}) {
    const auto rim_crossing = cut(cone, 1, slope);
    require(std::abs(measured_volume(rim_crossing.positive) - rim_crossing_volume) < .003 &&
                std::abs(measured_volume(rim_crossing.negative) -
                         (8 * pi / 3 - rim_crossing_volume)) < .003,
            "The elliptic section crossing the original rim lost volume");
    const auto band_saved = encode(rim_crossing.negative, {});
    const auto band = decode(band_saved.data(), band_saved.size(), &error);
    require(bool(band), "A conical band with collapsed generators did not reopen: " + error);
    // Reference volumes integrate r times the retained height. The height is
    // the positive minimum of 2-r and the two cutting planes in polar form.
    for (const auto &[z, sx, sy, lower] : {std::array{.25, 0., .0625, 2.52823291588},
                                           std::array{.75, -.5625, .0625, 4.05609449404},
                                           std::array{.75, .5625, .125, 5.23897039359}}) {
      const auto band_recut = cut(band->model, z, std::copysign(1., slope) * sx, sy);
      require(std::abs(measured_volume(band_recut.negative) - lower) < .003 &&
                  std::abs(measured_volume(band_recut.positive) -
                           (8 * pi / 3 - rim_crossing_volume - lower)) < .003,
              "Recut conical band lost volume after matching its rim subdivisions");
    }
  }
  // These slopes give a parabola and a hyperbola. Reference volumes
  // integrate the retained height with the polar Jacobian r.
  for (const auto &[slope, above, upper_recut_volume, lower_recut_volume, upper_steep_volume,
                    lower_steep_volume] : {std::array{1., 2.79252680319, 1.39677168366,
                                                     4.14241257732, 1.53195830915, 3.81703305307},
                                            std::array{1.125, 2.94758847147, 1.54185867335,
                                                       3.99732558763, 1.64368988756, 3.70530147466},
                                            std::array{-1.125, 2.94758847147, 1.54185867335,
                                                       3.99732558763, 1.79796281921, 3.55102854301}})
  {
    const auto steep = cut(cone, 1, slope);
    require(std::any_of(steep.positive.curves.begin(), steep.positive.curves.end(),
                        [](const Curve &c) { return c.kind == CurveKind::RationalQuadratic; }),
            "The steep cone cut lost its native rational curve");
    const auto stored = encode(steep.positive, {});
    const auto restored = decode(stored.data(), stored.size(), &error);
    require(bool(restored), "Rational cone section did not reopen: " + error);
    require(std::abs(measured_volume(restored->model) - above) < .003 &&
                std::abs(measured_volume(steep.negative) - (8 * pi / 3 - above)) < .003,
            "A steep conic section did not preserve both cone volumes");
    for (const auto &[z, sx, sy, upper, lower] : {std::array{.65, 0., .25, upper_recut_volume,
                                                           lower_recut_volume},
                                                 std::array{.95, .08, 1.05, upper_steep_volume,
                                                            lower_steep_volume}})
    {
      const auto upper_recut = cut(restored->model, z, sx, sy);
      const auto lower_recut = cut(steep.negative, z, sx, sy);
      require(std::abs(measured_volume(upper_recut.negative) - upper) < .003 &&
                  std::abs(measured_volume(upper_recut.positive) - (above - upper)) < .003 &&
                  std::abs(measured_volume(lower_recut.negative) - lower) < .003 &&
                  std::abs(measured_volume(lower_recut.positive) -
                           (8 * pi / 3 - above - lower)) < .003,
              "A second cut through a rational cone rim did not preserve the closed volumes");
    }
  }
  const auto hyperbolic_tip = cut(cone, 1, 1.125);
  const auto ellipse_on_tip = cut(hyperbolic_tip.positive, 1.25);
  const auto stored_tip = encode(ellipse_on_tip.positive, {});
  const auto restored_tip = decode(stored_tip.data(), stored_tip.size(), &error);
  require(bool(restored_tip), "A cone rewound to an elliptic trim did not reopen: " + error);
  const auto third_cut = cut(restored_tip->model, 1.6);
  constexpr double new_tip_volume = .4 * .4 * .4 * pi / 3;
  require(std::abs(measured_volume(third_cut.positive) - new_tip_volume) < .0001 &&
              std::abs(measured_volume(third_cut.negative) +
                           measured_volume(third_cut.positive) -
                       measured_volume(restored_tip->model)) < .002,
          "A third cut after changing from a rational rim to an ellipse lost volume");

  const auto through_apex = cut(cone, 2, 2);
  const double apex_slice_volume = 4. / 3 * (2 * pi / 3 - std::sqrt(3.) / 2);
  require(std::abs(measured_volume(through_apex.positive) - apex_slice_volume) < .003 &&
              std::abs(measured_volume(through_apex.negative) -
                       (8 * pi / 3 - apex_slice_volume)) < .003,
          "The cut along full generators through the apex lost volume");
  const auto stored_band = encode(hyperbolic_tip.negative, {});
  const auto restored_band = decode(stored_band.data(), stored_band.size(), &error);
  require(bool(restored_band), "A band with a hyperbolic rim did not reopen: " + error);
  // Both rims intersect the same straight generator on each side of the cut.
  // The reference integrates the overlap of both clipping half-spaces.
  constexpr double band_volume = 8 * pi / 3 - 2.947588471468;
  for (const auto &[z, sx, sy, above] : {std::array{2., .7, 1.7, .676470998227},
                                        std::array{2., 16., 0., 1.161234935831},
                                        std::array{1.999999, .7, 1.7, .676471826879},
                                        std::array{2.000001, .7, 1.7, .676470169574}}) {
    const auto band_through_apex = cut(restored_band->model, z, sx, sy);
    require(std::abs(measured_volume(band_through_apex.positive) - above) < .003 &&
                std::abs(measured_volume(band_through_apex.negative) - (band_volume - above)) <
                    .003,
            "The cut shared by both cone rims did not preserve the closed volumes");
  }
  // The nearly tangent cut leaves a real planar region bounded by a
  // very short arc and a line. Its display needs a sample inside that arc.
  const auto narrow_cap = cut(cone, 1.999999, .99999999 * std::cos(.23),
                              .99999999 * std::sin(.23));
  const double narrow_volume = measured_volume(narrow_cap.positive);
  require(narrow_volume > 2.5e-9 && narrow_volume < 4.5e-9 &&
              std::abs(measured_volume(narrow_cap.negative) - 8 * pi / 3) < .003,
          "A nearly tangent cone cap lost its small positive volume");
  // The plane passes through the authored seam at (2, 0, 0) and the
  // opposite point on the rim. The retained radial span is limited by
  // r <= 2 / (1 + max(0, .375 * sin(theta))).
  const auto corner_cut = cut(cone, 0, 0, .375);
  constexpr double corner_volume = 6.99638925902356;
  require(std::abs(measured_volume(corner_cut.positive) - corner_volume) < .003 &&
              std::abs(measured_volume(corner_cut.negative) - (8 * pi / 3 - corner_volume)) <
                  .003,
          "A cone section through a stored rim corner lost volume");
  require(encode(cone, {}) == original, "Conic loft plane split modified its original model");

  const auto append_outline = [&](Model &model, std::span<const Vec3> points) {
    Id first = 0, previous = 0;
    Selection outline;
    for (size_t i = 0; i < points.size(); ++i) {
      require(append_curve(model, *line(points[i], points[(i + 1) % points.size()]),
                           0, 1, previous, i + 1 == points.size() ? first : 0, false,
                           &outline, &error),
              error);
      const Edge &boundary = model.edges.back();
      if (!first) {
        first = boundary.vertices[0];
      }
      previous = boundary.vertices[1];
    }
    return outline;
  };
  const std::array<Vec3, 6> elbow{
      {{-3, -3, .5}, {3, -3, .5}, {3, 0, .5}, {0, 0, .5}, {0, 3, .5}, {-3, 3, .5}}};
  const std::array<Vec3, 4> square{{{-3, -3, .5}, {3, -3, .5}, {3, 3, .5}, {-3, 3, .5}}};
  const std::array<Vec3, 4> hole{{{-.5, -.5, .5}, {-.5, .5, .5}, {.5, .5, .5}, {.5, -.5, .5}}};
  for (bool has_hole : {false, true}) {
    Model combined = cone;
    const Id cutter_start = combined.next_id;
    const auto outline = append_outline(
        combined, has_hole ? std::span<const Vec3>(square) : std::span<const Vec3>(elbow));
    auto profile = prepare_profile(combined, outline, &error);
    require(bool(profile), error);
    if (has_hole) {
      const Selection inner = append_outline(profile->model, hole);
      std::vector<Coedge> uses;
      for (Id id : inner.edges) {
        uses.push_back({id, false});
      }
      const auto cap = std::find_if(profile->model.faces.begin(), profile->model.faces.end(),
                                    [&](const Face &f) { return f.id == profile->face; });
      cap->holes.push_back(std::move(uses));
    }
    const auto with_cutter = extrude(*profile, 2, &error);
    require(bool(with_cutter), error);
    std::vector<Id> cone_faces, cutter_faces;
    for (const Face &f : with_cutter->model.faces) {
      (f.id < cutter_start ? cone_faces : cutter_faces).push_back(f.id);
    }
    constexpr double cone_volume = 8 * pi / 3;
    const double cutter_volume = has_hole ? 70. : 54.;
    // The elbow retains three quadrants above z = .5. For the ring subtract
    // the integral of 1.5 - hypot(x, y) over the unit square from that full tip.
    const double intersection_volume = has_hole ?
        9 * pi / 8 - 1.5 + (std::sqrt(2.) + std::asinh(1.)) / 6 : 27 * pi / 32;
    for (bool reverse : {false, true}) {
      const auto &a = reverse ? cutter_faces : cone_faces;
      const auto &b = reverse ? cone_faces : cutter_faces;
      for (const auto &[operation, expected] : {
               std::pair{BooleanOperation::Intersect, intersection_volume},
               std::pair{BooleanOperation::Subtract,
                         (reverse ? cutter_volume : cone_volume) - intersection_volume},
               std::pair{BooleanOperation::Union, cone_volume + cutter_volume - intersection_volume}})
      {
        const auto result = boolean_bodies(with_cutter->model, a, b, operation, &error);
        require(bool(result), "Concave planar cutter failed: " + error);
        require(std::abs(measured_volume(*result) - expected) < .004,
                "Concave planar cutter changed the expected closed volume");
      }
    }
  }

  // The cylinder crosses the cone farther down while fully enclosing its
  // tip. Reverse the subtraction and that same tip bounds the new cavity.
  Model source = cone;
  const Id first_cylinder = source.next_id;
  const Curve cutter_rim{0, CurveKind::Conic, {.25, 0, -1}, {1, 0, 0}, {0, 1, 0}};
  Selection rim_selection;
  require(append_curve(source, cutter_rim, 0, 2 * pi, 0, 0, true, &rim_selection, &error), error);
  const auto profile = prepare_profile(source, rim_selection, &error);
  require(bool(profile), error);
  const auto extruded = extrude(*profile, 4, &error);
  require(bool(extruded), error);
  std::vector<Id> cones, cylinders;
  for (const Face &f : extruded->model.faces) {
    (f.id < first_cylinder ? cones : cylinders).push_back(f.id);
  }
  const auto input = encode(extruded->model, {});
  for (BooleanOperation operation : {BooleanOperation::Intersect, BooleanOperation::Subtract}) {
    const auto result = boolean_bodies(extruded->model, cylinders, cones, operation, &error);
    require(result && !result->faces.empty() &&
                validate_source_body(*result, result->faces.front().id, &error),
            "Could not rebuild a closed solid around the untouched cone tip: " + error);
    require(std::count_if(result->vertices.begin(), result->vertices.end(), [](const Vertex &v) {
              return v.position == Vec3{0, 0, 2};
            }) == 1,
            "The native cone tip position or vertex identity was lost");
    if (operation == BooleanOperation::Intersect) {
      const auto saved = encode(*result, {});
      // The lower cuts integrate the retained height across the offset cylinder.
      // The high cuts lie above its wall and retain the full cone section.
      const double oblique_tip_volume = pi * std::pow(.24, 3) / (3 * std::pow(251. / 256, 1.5));
      for (const auto &[sx, sy, height, volume] : {
               std::array{.6875, .6875, .875, 1.35705657399663},
               std::array{.9375, .5, .875, 1.31375813429668},
               std::array{0., 0., 1.75, pi / 192},
               std::array{.125, .0625, 1.76, oblique_tip_volume}})
      {
        auto reopened = decode(saved.data(), saved.size(), &error);
        require(bool(reopened), error);
        const Id first_box = reopened->model.next_id;
        auto outline = square;
        for (Vec3 &point : outline) {
          point.z = height + sx * point.x + sy * point.y;
        }
        const auto box_profile = prepare_profile(
            reopened->model, append_outline(reopened->model, outline), &error);
        require(bool(box_profile), error);
        const auto boxed = extrude(*box_profile, 3, &error);
        require(bool(boxed), error);
        std::vector<Id> curved_result, box;
        for (const Face &f : boxed->model.faces) {
          (f.id < first_box ? curved_result : box).push_back(f.id);
        }
        const auto recut = boolean_bodies(
            boxed->model, curved_result, box, BooleanOperation::Intersect, &error);
        require(bool(recut), "Planar recut across a saved cone/cylinder seam failed: " + error);
        require(std::abs(measured_volume(*recut) - volume) < (height > 1.5 ? .0002 : .01),
                "The planar recut changed the volume above the new cap");
        require(std::ranges::count_if(recut->vertices, [](const Vertex &v) {
                  return v.position == Vec3{0, 0, 2};
                }) == 1,
                "The planar recut lost the original cone tip");
        if (sx > .9) {
          require(std::ranges::any_of(recut->curves, [](const Curve &curve) {
                    return curve.spline && curve.spline->degree == 2 && curve.spline->poles.size() > 3;
                  }),
                  "The open cone section lost its native rational spans");
        }
      }
    }
  }
  require(encode(extruded->model, {}) == input, "Cone tip Boolean modified its source");
}

int main()
{
  conic_loft_splits();
  std::string error;
  const auto cube = extrude(rectangle(1), 2, &error);
  require(bool(cube), error);
  require(std::abs(volume(cube->model) - 8) < 1e-12, "Box volume reference failed");
  split(cube->model, plane({.2, 0, 0}, {0, 1, 0}, {0, 0, 1}), 4.8, 3.2);
  split(cube->model, plane({0, 0, .7}, {1, 0, 0}, {0, 1, 0}), 2.8, 5.2);
  split(cube->model, plane({0, 0, 1}, {1, 0, .21}, {0, 1, -.13}), 4, 4);
  split(cube->model, plane({}, {1, 1, 0}, {0, 0, 1}), 4, 4);
  split(cube->model, plane({1, 0, 0}, {0, 1, 0}, {0, 0, 1}), 8, 0);
  split(cube->model, plane({-1, 0, 0}, {0, 1, 0}, {0, 0, 1}), 0, 8);
  split(cube->model, plane({2, 0, 0}, {0, 1, 0}, {0, 0, 1}), 8, 0);
  for (double distance : {2., -2.}) {
    const Model round = cylinder(distance);
    const double full = 2 * std::numbers::pi;
    require(std::abs(volume(round) - full) < 1e-12, "Cylinder volume reference failed");
    split(round, plane({0, 0, distance / 2}, {1, 0, 0}, {0, 1, 0}), full / 2, full / 2);
    split(round, plane({0, 0, distance / 2}, {1, 0, .21}, {0, 1, -.13}), full / 2, full / 2);
    split(round, plane({}, {0, 1, 0}, {0, 0, 1}), full / 2, full / 2);
    split(round, plane({}, {0, 0, 1}, {1, 0, 0}), full / 2, full / 2);
    split(round, plane({1, 0, 0}, {0, 1, 0}, {0, 0, 1}), full, 0);
  }

  Profile annulus = rectangle(2);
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
  const auto tube = extrude(annulus, 2, &error);
  require(bool(tube), error);
  const auto halves = split(tube->model, plane({0, 0, 1}, {1, 0, 0}, {0, 1, 0}), 12, 12);
  for (const Model *half : {&halves.negative, &halves.positive}) {
    require(std::any_of(half->faces.begin(),
                        half->faces.end(),
                        [](const Face &f) { return !f.holes.empty(); }),
            "Plane cap filled its inner loop");
    require(classify_body_point(*half, {0, 0, .5}) == PointClassification::Outside,
            "Plane cap filled a through-hole");
  }
  // Circular cavity walls create conic inner cap loops as well as conic outer loops.
  Model circular;
  Selection outer_selection;
  require(append_curve(circular,
                       *circle({}, {2, 0, 0}, {0, 0, 1}),
                       0,
                       2 * std::numbers::pi,
                       0,
                       0,
                       true,
                       &outer_selection,
                       &error),
          error);
  auto circular_profile = prepare_profile(circular, outer_selection, &error);
  require(bool(circular_profile), error);
  Selection inner_selection;
  require(append_curve(circular_profile->model,
                       *circle({}, {1, 0, 0}, {0, 0, 1}),
                       0,
                       -2 * std::numbers::pi,
                       0,
                       0,
                       true,
                       &inner_selection,
                       &error),
          error);
  circular_profile->model.faces.front().holes.push_back({{inner_selection.edges.front(), false}});
  const auto circular_tube = extrude(*circular_profile, 2, &error);
  require(bool(circular_tube), error);
  split(circular_tube->model,
        plane({0, 0, 1}, {1, 0, 0}, {0, 1, 0}),
        3 * std::numbers::pi,
        3 * std::numbers::pi);
  Model unsupported = cube->model;
  unsupported.surfaces.front().kind = SurfaceKind::Sphere;
  require(!boolean_split_body_by_plane(unsupported, plane({}, {1, 0, 0}, {0, 1, 0}), 0, &error),
          "Unsupported surface was accepted");
  require(!boolean_split_body_by_plane(cube->model, Surface{}, 0, &error),
          "Degenerate clipping plane was accepted");
  require(!boolean_split_body_by_plane(cube->model, plane({}, {1, 0, 0}, {0, 1, 0}), -1, &error),
          "Negative joining tolerance was accepted");
  std::cout << "Native closed-body plane clipping tests passed\n";
}
