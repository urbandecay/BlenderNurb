/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersections.hh"
#include "SOL_coplanar.hh"
#include "SOL_face_regions.hh"
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "SOL_spline.hh"
#include "exact_predicates.hh"
#include "line_plane_root.hh"
#include "native_endpoint_jet.hh"
#include "quadric_factor.hh"
#include "boolean_pave.hh"
#include "boundary_interface.hh"
#include "regular_surface_cuts.hh"
#include "spline_sweep.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

using namespace blender::solid;

static void require(const bool condition, const char *message)
{
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}

static Surface plane(const Vec3 origin, const Vec3 u, const Vec3 v)
{
  Surface result;
  result.kind = SurfaceKind::Plane;
  result.origin = origin;
  result.u = u;
  result.v = v;
  return result;
}

static void check_bounded_conic_plane_roots()
{
  constexpr double period = 2 * std::numbers::pi;
  const Curve rim{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}};
  const Surface meridian = plane({.125, 0, 0}, {0, 1, 0}, {0, 0, 1});
  const long double first = std::acos(.125L);
  for (bool reverse : {false, true}) {
    const Edge trim{0, 0, {}, reverse ? period : 0, reverse ? 0 : period};
    size_t work = 4096;
    const auto roots = detail::bounded_conic_plane_roots(rim, trim, meridian, 1e-9, work);
    require(roots && roots->size() == 2 && work < 4096,
            "The transversely cut original ellipse lost a bounded root");
    for (size_t i = 0; i < 2; ++i) {
      const long double expected = ((i == 0) != reverse) ? first :
                                   2 * std::numbers::pi_v<long double> - first;
      const auto &root = (*roots)[i];
      require(root.lower <= expected && expected <= root.upper &&
                  root.lower <= root.parameter && root.parameter <= root.upper &&
                  std::abs(evaluate(rim, root.parameter).x - .125) < 1e-13,
              "Bounded Conic/Plane root left the native trim or its certified interval");
    }
  }
  size_t work = 1;
  require(!detail::bounded_conic_plane_roots(rim, {0, 0, {}, 0, period}, meridian, 1e-9, work),
          "An exhausted transverse Conic solve published partial roots");

  // Direct interval evaluation near sin(t) == 1 loses the endpoint signs
  // needed to tighten these two distinct transverse root brackets.
  const double height = 1 - std::ldexp(1., -25);
  const auto near_plane = plane({0, height, 0}, {1, 0, 0}, {0, 0, 1});
  const long double near_first = std::asin((long double)height);
  const long double near_second = std::numbers::pi_v<long double> - near_first;
  work = 4096;
  const auto near_roots = detail::bounded_conic_plane_roots(
      rim, {0, 0, {}, 0, period}, near_plane, 1e-9, work);
  require(near_roots && near_roots->size() == 2 &&
              (*near_roots)[0].lower <= near_first && near_first <= (*near_roots)[0].upper &&
              (*near_roots)[1].lower <= near_second && near_second <= (*near_roots)[1].upper,
          "Near-tangent Conic/plane roots lost their separate angular enclosures");

  const Surface cylinder{0, SurfaceKind::Cylinder, {.125, 1, 1}, {1, 0, 0}, {0, 0, 1},
                         0, 0, 1, {0, -1, 0}};
  const Edge trim{0, 0, {}, 0, period};
  work = 4096;
  const auto grazes = detail::bounded_conic_cylinder_tangencies(rim, trim, cylinder, 1e-9, work);
  require(grazes && grazes->size() == 2 && (*grazes)[0].lower <= first && first <= (*grazes)[0].upper,
          "An exact cylindrical tangent plane lost its double conic roots");
  for (double offset : {-1e-10, 1e-10}) {
    Curve nearby = rim;
    nearby.origin.z = offset;
    work = 4096;
    require(!detail::bounded_conic_cylinder_tangencies(nearby, trim, cylinder, 1e-9, work),
            "A near-tangent plane was promoted to an exact cylinder tangency");
  }
}

static void check_isolated_line_plane_roots()
{
  auto affine = [](Vec3 p) { return Vec3{p.x+.5*p.z,p.y+.25*p.x,p.z+.5*p.y}; };
  for (bool transformed : {false,true}) for (double direction : {-1.,1.}) {
    Surface plane; plane.origin = {0,0,1}; plane.u = {1,0,0}; plane.v = {0,1,0};
    Curve line; line.kind = CurveKind::Line; line.u = {0,0,3*direction};
    if (transformed) {
      const Vec3 shift{2,-3,4};
      plane.origin = affine(plane.origin)+shift; plane.u = affine(plane.u); plane.v = affine(plane.v);
      line.origin = affine(line.origin)+shift; line.u = affine(line.u);
    }
    size_t visits = 0;
    const auto root = detail::isolate_line_plane_root(plane,line,[&]() { ++visits; });
    require(root && visits && root->lower < root->upper &&
            std::nextafter(root->lower,INFINITY) == root->upper,
            "Nonrepresentable original Line/Plane root lacks an adjacent-double bracket");
    const long double a = 3*direction*(long double)root->lower,
                      b = 3*direction*(long double)root->upper;
    require(std::min(a,b) < 1 && std::max(a,b) > 1,
            "Certified bracket does not contain the independent rational root 1/3");
    auto visit = []() {};
    require(detail::isolated_line_plane_parameter(plane,line,root->parameter,1e-9,visit) &&
            !detail::isolated_line_plane_parameter(plane,line,std::nextafter(root->upper,INFINITY),1e-9,visit) &&
            !detail::isolated_line_plane_parameter(plane,line,root->parameter,1e-20,visit) &&
            !detail::isolated_line_plane_parameter(plane,line,NAN,1e-9,visit),
            "Root identity accepted an outside parameter, excessive bracket or NaN");
    bool exhausted = false; size_t remaining = visits-1;
    try {
      (void)detail::isolate_line_plane_root(plane,line,[&]() {
        if (!remaining--) throw std::runtime_error("work exhausted");
      });
    }
    catch (const std::runtime_error &) { exhausted = true; }
    require(exhausted,"Original-equation root proof escaped its caller's work budget");
  }
  auto visit = []() {};
  Surface plane; plane.origin.z = 2; plane.u = {1,0,0}; plane.v = {0,1,0};
  Curve line; line.u = {0,0,1};
  const auto exact = detail::isolate_line_plane_root(plane,line,visit);
  require(exact && exact->parameter == 2 && exact->lower == 2 && exact->upper == 2,
          "Representable original root was unnecessarily widened");
  line.u = {1,0,0};
  require(!detail::isolate_line_plane_root(plane,line,visit),"Separated parallel supports invented a root");
  line.origin.z = 2;
  require(!detail::isolate_line_plane_root(plane,line,visit),"Coincident supports invented a unique root");
  line.u.z = std::numeric_limits<double>::infinity();
  require(!detail::isolate_line_plane_root(plane,line,visit),"Nonfinite root geometry was accepted");
}

static void check_nearly_coplanar_straight_spline_root()
{
  const Surface cutter = plane({-0.56359457964529014, 1.9133200488664688, 0.88004961609840393},
                               {1.5972710847854614, 1.2036299705505371, 0},
                               {0.3918636060934233, -0.52002062303790453, 1.8910371065139771});
  const double start = 1.1738749528410537, end = 2.1839982888356353;
  const Curve rim = *bspline_curve(
      {1,
       {start, start, end, end},
       {{-0.38094424043103869, 2, 0.99823943525552761},
        {0.12069314456909841, 2, 1.8750000000000004}},
       {1, 1}});
  const auto forward = intersect_spline_plane(rim, {0, 0, {}, start, end}, cutter, {1e-9, 64, 256});
  const auto reverse = intersect_spline_plane(rim, {0, 0, {}, end, start}, cutter, {1e-9, 64, 256});
  require(forward.status == SplinePlaneStatus::Complete &&
              reverse.status == SplinePlaneStatus::Complete && forward.roots.size() == 1 &&
              reverse.roots.size() == 1,
          "The nearly coplanar straight spline should isolate its root within the small budget");
  const auto &root = forward.roots.front(), &reversed = reverse.roots.front();
  require(start < root.lower && root.upper < end &&
              std::nextafter(root.lower, INFINITY) == root.upper &&
              root.lower == reversed.lower && root.upper == reversed.upper &&
              root.parameter == reversed.parameter && !root.tangent,
          "The nearly coplanar crossing lost its native bracket or changed after reversal");
}

static void check_saved_planar_section_endpoints()
{
  Model model;
  model.surfaces = {{1, SurfaceKind::Plane, {0, 1, 0}, {1, 0, 0}, {0, .3, 1}},
                    {2, SurfaceKind::Plane, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}}};
  const Curve rim{3, CurveKind::Line, {0, 1.3, 1}, {1, 0, 0}};
  model.curves = {rim};
  model.vertices = {{4, rim.origin}, {5, evaluate(rim, .5)}, {6, {0, 1.6, 2}}, {7, {0, 2, 1}}};
  model.edges = {{8, rim.id, {4, 5}, 0, .5}};
  model.next_id = 9;
  for (const bool reverse : {false, true}) {
    const Curve map{0, CurveKind::Line, {0, reverse ? 1.3 : 1., 0}, {1, 0, 0}};
    Face face;
    face.id = model.next_id++;
    face.surface = reverse ? 2 : 1;
    face.outer.push_back({8, reverse, std::make_shared<const Curve>(map)});
    const std::array<Id, 3> corners{reverse ? 4u : 5u, reverse ? 7u : 6u, reverse ? 5u : 4u};
    for (int i = 0; i < 2; ++i) {
      const auto segment = line(vertex(model, corners[i])->position,
                                vertex(model, corners[i + 1])->position);
      require(segment &&
                  append_curve(model, *segment, 0, 1, corners[i], corners[i + 1], false, nullptr),
              "Could not complete the saved planar rim fixture");
      face.outer.push_back({model.edges.back().id, false});
    }
    model.faces.push_back(std::move(face));
  }
  const Surface &first = model.surfaces[0], &second = model.surfaces[1];
  require(validate_source(model) && detail::exact::line_plane_sign(first, rim, 0) != 0,
          "The saved rim fixture needs a valid rounded planar border");
  const IntersectionEvent left{1, rim.origin, {{8, 0}}, 4};
  const IntersectionEvent right{2, evaluate(rim, .5), {{8, .5}}, 5};
  const auto proved = [&] {
    return detail::midpoint_between_exact_boundary_roots(
        model, first, second, rim, left, right, .25, {}, [] {});
  };
  require(proved(), "Exact authored section coordinates lost their order after rounding");
  const Curve oval{0, CurveKind::Conic, {.25, 1, 1}, {.25, 0, 0}, {0, .5, 0}};
  require(append_curve(model, oval, 0, std::numbers::pi, 0, 0, false, nullptr),
          "Could not create the exact opposing section rim");
  size_t contact_work = 4096;
  auto contacts = detail::saved_planar_rim_conic_contacts(
      model, 8, model.edges.back().id, {}, contact_work);
  require(contacts && contacts->size() == 2 &&
              reconcile_intersection_events(model, *contacts, 1e-9),
          "The original planar rim lost its two certified conic contacts");
  auto &witness = contacts->front().attachments.front().rounded_line_conic;
  witness->parameter = std::nextafter(witness->parameter, INFINITY);
  require(!reconcile_intersection_events(model, *contacts, 1e-9),
          "A different conic parameter was accepted as the saved planar rim contact");
  const Edge half = model.edges.back();
  require(append_curve(model, oval, std::numbers::pi, 2 * std::numbers::pi,
                       half.vertices[1], half.vertices[0], false, nullptr),
          "Could not close the opposing coplanar disk");
  const Id disk = model.next_id++;
  model.faces.push_back({disk, second.id, {{half.id, false}, {model.edges.back().id, false}}});
  std::string error;
  const auto overlay = intersect_coplanar_face_interfaces(model, model.faces[1].id, disk, {}, &error);
  if (!overlay) std::cerr << error << '\n';
  require(overlay && std::ranges::count_if(overlay->events, [](const auto &event) {
            return std::ranges::any_of(event.attachments, [](const auto &hit) {
              return hit.edge == 8 && hit.rounded_line_conic.has_value();
            });
          }) == 2,
          "The exact coplanar view lost the original adjacent plane's two proved rim roots");

  Coedge &use = model.faces[1].outer.front();
  Curve shifted = *use.parameter_curve;
  shifted.origin.x = 0x1p-45;
  use.parameter_curve = std::make_shared<const Curve>(shifted);
  require(!proved(), "A different authored ordering coordinate was accepted");
}

static void check_exact_straight_rim_conic_contact()
{
  Model model;
  const Curve rim{0, CurveKind::Line, {-.5, 0, 0}, {0, -2, 0}};
  const Curve conic{0, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}};
  require(append_curve(model, rim, 0, 1, 0, 0, false, nullptr), "Invalid straight rim");
  const Id rim_id = model.edges.back().id;
  require(append_curve(model, conic, std::numbers::pi, 2 * std::numbers::pi,
                       0, 0, false, nullptr), "Invalid opposing circular rim");
  const Id conic_id = model.edges.back().id;
  size_t work = 4096;
  const auto contacts = detail::saved_planar_rim_conic_contacts(model, rim_id, conic_id, {}, work);
  require(contacts && contacts->size() == 1 &&
              reconcile_intersection_events(model, *contacts, 1e-9),
          "An exact straight rim lost its proved circular contact");
  const auto &hit = contacts->front().attachments.front();
  require(hit.edge == rim_id && hit.rounded_line_conic &&
              std::abs(hit.parameter - std::sqrt(3.) / 4) < 1e-15,
          "The straight rim received the wrong native split parameter");

  // A nearby parallel rim in another plane must not reuse the contact.
  Model displaced = model;
  displaced.curves.front().origin.z = 1e-12;
  for (Vertex &point : displaced.vertices) {
    if (point.id == model.edges.front().vertices[0] ||
        point.id == model.edges.front().vertices[1])
    {
      point.position.z = 1e-12;
    }
  }
  work = 4096;
  require(!detail::saved_planar_rim_conic_contacts(displaced, rim_id, conic_id, {}, work),
          "A nearby noncoplanar carrier acquired a false root identity");
}

static void check_finite_nearly_parallel_planar_pair()
{
  const double tilt = 0x1p-42;
  for (const double height : {1., -tilt / 2}) {
    Model model;
    model.surfaces = {{1, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}},
                      {2, SurfaceKind::Plane, {0, 0, height}, {1, 0, tilt}, {0, 1, 0}}};
    model.next_id = 3;
    for (const Surface &plane : model.surfaces) {
      const std::array points{plane.origin, plane.origin + plane.u,
                              plane.origin + plane.u + plane.v, plane.origin + plane.v};
      const Id first = model.next_id;
      for (const Vec3 p : points) {
        model.vertices.push_back({model.next_id++, p});
      }
      Face face{model.next_id++, plane.id};
      for (int i = 0; i < 4; ++i) {
        const int next = (i + 1) % 4;
        require(append_curve(model, *line(points[i], points[next]), 0, 1,
                             first + i, first + next, false, nullptr),
                "Could not build the nearly parallel planar pair");
        face.outer.push_back({model.edges.back().id, false});
      }
      model.faces.push_back(std::move(face));
    }
    const auto pair = intersect_planar_faces(model, model.faces[0].id, model.faces[1].id);
    if (height > 0) {
      require(pair.status == BoundaryPlaneStatus::Resolved && pair.cuts.empty(),
              "A remote support intersection rejected two separated finite faces");
    }
    else {
      require(pair.status == BoundaryPlaneStatus::Unresolved || !pair.cuts.empty(),
              "A real cut through nearly parallel faces was treated as separation");
    }
  }
}

static void check_saved_coincident_spline_endpoints()
{
  Model model;
  model.surfaces = {{1, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}},
                    {2, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 0, 1}}};
  const Vec3 left{0, 0, 0}, joint{1, 0, 0}, right{2, 0, 0};
  model.vertices = {{3, left}, {4, {std::nextafter(1., 2.), 0, 0}}, {5, right},
                    {6, {0, 1, 0}}, {7, {2, 0, 1}}};
  model.next_id = 8;
  const auto make_face = [&](Id support,
                             std::array<Vec3, 3> points,
                             std::array<Id, 3> ids,
                             bool reverse_rim)
  {
    Face face;
    face.id = model.next_id++;
    face.surface = support;
    const Curve rim = *bspline_curve({1, {0, 0, 1, 1}, {points[0], points[1]}, {1, 2}});
    require(append_curve(model, rim, reverse_rim ? 1 : 0, reverse_rim ? 0 : 1,
                         reverse_rim ? ids[1] : ids[0], reverse_rim ? ids[0] : ids[1],
                         false, nullptr),
            "Could not build the saved rational rim");
    face.outer.push_back({model.edges.back().id, reverse_rim});
    for (int i = 1; i < 3; ++i) {
      const int next = (i + 1) % 3;
      require(append_curve(model, *line(points[i], points[next]), 0, 1, ids[i], ids[next],
                           false, nullptr),
              "Could not build the adjoining trim");
      face.outer.push_back({model.edges.back().id, false});
    }
    model.faces.push_back(std::move(face));
  };
  make_face(1, {left, joint, {0, 1, 0}}, {3, 4, 6}, false);
  make_face(2, {joint, right, {2, 0, 1}}, {4, 5, 7}, true);
  const Id first = model.faces[0].id, second = model.faces[1].id;
  const auto bytes = encode(model, {});
  const auto section = section_planar_face(model, first, model.surfaces[1], {}, 4096, second);
  require(section.status == BoundaryPlaneStatus::Resolved && section.segments.size() == 1 &&
              section.segments.front().source_edge == model.faces[0].outer.front().edge &&
              std::ranges::count(section.events, Id(4), &IntersectionEvent::vertex) == 1,
          ("A clamped end one step from its saved vertex lost its section rim: " + section.message)
              .c_str());
  const auto pair = intersect_planar_faces(model, first, second);
  require(pair.status == BoundaryPlaneStatus::Resolved && pair.cuts.empty() &&
              encode(model, {}) == bytes,
          ("Point contact between consecutive section rims invented a cut: " + pair.message)
              .c_str());
  model.vertices[1].position.x = 1. + 0x1p-46;
  require(validate_source(model), "The farther endpoint fixture should still pass source validation");
  const auto farther = section_planar_face(model, first, model.surfaces[1], {}, 4096, second);
  require(farther.status == BoundaryPlaneStatus::Unresolved && farther.segments.empty(),
          "A larger endpoint displacement was accepted as a rounding step");
}

static void check_saved_transverse_spline_endpoint()
{
  for (const double end : {.2, .2 + 0x1p-47}) {
    Model model;
    model.surfaces = {{1, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 0, 1}},
                      {2, SurfaceKind::Plane, {0, 0, 2.5}, {1, 0, 0}, {0, 1, 0}}};
    const std::array<Vec3, 8> points{{{0, 0, 2}, {1, 0, 2}, {1, 0, 2.5}, {0, 0, 2.5},
                                     {-1, -1, 2.5}, {2, -1, 2.5}, {2, 1, 2.5}, {-1, 1, 2.5}}};
    model.next_id = 3;
    for (const Vec3 point : points) {
      model.vertices.push_back({model.next_id++, point});
    }
    const auto spline = bspline_curve(
        {1, {0, 0, 1, 1}, {points[1], {1, 0, 3.5}}, {1, 2}});
    require(bool(spline), "Could not build the transverse rational trim");
    for (int face_index = 0; face_index < 2; ++face_index) {
      Face face{model.next_id++, Id(face_index + 1)};
      const int first = face_index * 4;
      for (int i = 0; i < 4; ++i) {
        const int a = first + i, b = first + (i + 1) % 4;
        const bool curved = a == 1;
        const Curve carrier = curved ? *spline : *line(points[a], points[b]);
        require(append_curve(model, carrier, 0, curved ? end : 1,
                             model.vertices[a].id, model.vertices[b].id, false, nullptr),
                "Could not close the transverse rational trim fixture");
        face.outer.push_back({model.edges.back().id, false});
      }
      model.faces.push_back(std::move(face));
    }
    // z(t) = (2 + 5t) / (1 + t) crosses z = 2.5 at 1/5, which
    // rounds to .2. The longer trim leaves that crossing in its interior.
    const auto section = section_planar_face(
        model, model.faces[0].id, model.surfaces[1], {}, 4096, model.faces[1].id);
    if (end == .2) {
      require(section.status == BoundaryPlaneStatus::Resolved && section.segments.size() == 1 &&
                  section.segments.front().source_edge == model.faces[0].outer[2].edge &&
                  std::ranges::count(section.events, model.vertices[2].id,
                                     &IntersectionEvent::vertex) == 1,
              ("The saved transverse endpoint lost its section rim: " + section.message).c_str());
    }
    else {
      require(section.status != BoundaryPlaneStatus::Resolved ||
                  std::ranges::any_of(section.events, [](const IntersectionEvent &event) {
                    return !event.vertex;
                  }),
              "The interior transverse root was discarded as a saved endpoint");
    }
  }
}

static void check_finite_trim_misses_support_contact()
{
  const auto patch = bspline_surface({1, 1, {0, 0, 1, 1}, {0, 0, 1, 1}, 2, 2,
      {{0, 0, 0}, {1, 0, 0}, {0, 1, 1}, {1, 1, 2}}, {1, 2, 3, 4}});
  require(bool(patch), "Could not build the one-sided rational patch");
  const auto misses = [&](double lower_y, size_t allowance) {
    Model model;
    model.surfaces = {{1, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}}};
    const std::array<Vec3, 3> points{{{.25, lower_y, 0}, {.75, lower_y, 0}, {.5, 2, 0}}};
    Face face;
    face.id = 2;
    face.surface = 1;
    model.next_id = 6;
    for (int i = 0; i < 3; ++i) {
      model.vertices.push_back({Id(3 + i), points[i]});
    }
    for (int i = 0; i < 3; ++i) {
      const int next = (i + 1) % 3;
      const Curve trim = i == 0 ?
                             *bspline_curve({2, {0, 0, 0, 1, 1, 1},
                                 {points[i], {.5, lower_y + .125, 0}, points[next]},
                                 {1, 2, 1}}) :
                             *line(points[i], points[next]);
      require(append_curve(model, trim, 0, 1, 3 + i, 3 + next, false, nullptr),
              "Could not build the finite planar patch outline");
      face.outer.push_back({model.edges.back().id, false});
    }
    model.faces.push_back(face);
    return detail::planar_trim_misses_spline_support_contact(
        model, *patch, face, model.surfaces.front(), 1e-9, allowance);
  };
  require(misses(.25, 64), "The infinite plane contact obscured a finite trim gap");
  require(!misses(0, 64) && !misses(-.25, 64),
          "A trim touching or crossing the exact support contact was skipped");
  require(!misses(.25, 3), "The finite support proof exceeded its supplied budget");
}

static void check_conic_root_height()
{
  Surface shifted{0, SurfaceKind::Cylinder, {.75, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  shifted.w.z = 1;
  const double phase = std::acos(.375);
  const std::array level_bracket{phase - 1e-8, phase + 1e-8};
  Curve level_rim{0, CurveKind::Conic, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
  for (int side : {0, -1, 1}) {
    size_t work = 4096;
    level_rim.origin.z = side == 0 ? 1 : std::nextafter(1., 1. + side);
    require(detail::conic_cylinder_root_height_sign(level_rim, shifted, 1, level_bracket, work) ==
                side,
            "Exact and adjacent heights gave the same conic root classification");
  }
  level_rim.origin.z = 1;
  size_t level_work = 4096;
  require(!detail::conic_cylinder_root_height_sign(
              level_rim, shifted, 1, {phase + .1, phase + .2}, level_work),
          "A coplanar conic was credited with a root outside the isolated interval");

  // In the first half turn, radial incidence simplifies to
  // sin(t) = c.origin.y / (1 - c.v.y). The axial height differs from
  // the cap by less than two double increments.
  constexpr double radial = 0x1.ffffffffffff8p-1;
  constexpr double tilt = -0x1.777a5bffffffap-25;
  constexpr double axial = 0x1.000000bbbd2ep+0;
  const Surface cylinder{0, SurfaceKind::Cylinder, {}, {1, 0, 0}, {0, 1, 0}, 0, 0, 1,
                         {0, 0, 2}};
  const Edge trim{0, 0, {}, 0, std::numbers::pi};
  for (const int expected : {-1, 1}) {
    const double height = expected > 0 ? axial : std::nextafter(axial, -INFINITY);
    const Curve conic{0, CurveKind::Conic, {0, radial, height}, {1, 0, 0}, {0, tilt, radial}};
    const auto hits = intersect_conic_quadric(conic, trim, cylinder);
    require(hits && hits->intersection.state == EdgePlaneState::Points &&
                hits->conic_brackets.size() == 2,
            "The nearly flush conic lost its original cylinder roots");
    for (const auto &bracket : hits->conic_brackets) {
      size_t work = 4096;
      require(detail::conic_cylinder_root_height_sign(
                  conic, cylinder, 1, {bracket.lower, bracket.upper}, work) == expected,
              "An isolated conic root was assigned to the wrong side of the cap");
    }
  }

  // The two crossings in the opposite cap round onto the disk outline.
  // Their exact radial side survives the small difference between the
  // stored curve and the rim lifted from its cylinder chart.
  const Surface cap{0, SurfaceKind::Plane, {}, {1, 0, 0}, {0, 1, 0}};
  const Edge lower_trim{0, 0, {}, std::numbers::pi, 2 * std::numbers::pi};
  const double stored_z = axial + 2 * tilt;
  const auto height_shift = detail::exact::product_sum({{axial}, {2, tilt}, {-stored_z}});
  require(bool(height_shift), "Could not form the exact lifted rim translation");
  const std::array<detail::exact::Expansion, 3> shift{{{0}, {0}, *height_shift}};
  for (const int expected : {-1, 1}) {
    const double y = expected > 0 ? -radial :
                        std::nextafter(std::nextafter(-radial, INFINITY), INFINITY);
    const Curve rim{0, CurveKind::Conic, {0, y, stored_z}, {1, 0, 0}, {0, tilt, radial}};
    size_t work = 4096;
    const auto contacts = detail::bounded_conic_plane_roots(rim, lower_trim, cap, 1e-9, work);
    require(contacts && contacts->size() == 2, "Could not isolate the original lower cap contacts");
    for (const auto &contact : *contacts) {
      const std::array bracket{contact.lower, contact.upper};
      require(detail::conic_plane_root_quadric_sign(rim, cap, cylinder, bracket, work) ==
                      expected &&
                  detail::conic_plane_root_quadric_sign(rim, cap, cylinder, bracket, work, &shift) ==
                      expected,
              "The original or lifted cap crossing lies on the wrong radial side");
    }
    const auto wall_contacts = intersect_conic_quadric(rim, lower_trim, cylinder);
    require(wall_contacts && wall_contacts->conic_brackets.size() == 2,
            "Could not isolate the original lower wall contacts");
    for (const auto &contact : wall_contacts->conic_brackets) {
      const std::array bracket{contact.lower, contact.upper};
      require(detail::conic_cylinder_root_height_sign(rim, cylinder, 0, bracket, work) ==
                      -expected &&
                  detail::conic_cylinder_root_height_sign(
                      rim, cylinder, 0, bracket, work, &shift) == -expected,
              "The original or lifted wall crossing lies on the wrong axial side");
    }
  }
}

static void check_factored_cylinder_supports()
{
  Surface first;
  first.kind = SurfaceKind::Cylinder;
  first.u = {1, 0, 0};
  first.v = {0, 1, 0};
  first.w = {0, 0, 1};
  Surface second = first;
  second.origin = {0, 1, 1};
  second.v = {0, 0, 1};
  second.w = {0, -1, 0};
  auto skew = second;
  skew.origin.x = .125;
  require(!factor_cylinder_intersection_planes(first, skew),
          "A skew Cylinder pair acquired unproved planar factors");

  const std::array<std::array<Vec3, 3>, 3> bases{{
      {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}},
      {{{1, 0, 0}, {.5, 1, 0}, {0, .5, 1}}},
      {{{1, 0, 0}, {0, 1, 1}, {0, 1, -1}}},
  }};
  const std::array translations{Vec3{}, Vec3{2, -1, .5}, Vec3{0, -1, 1}};
  for (size_t transform = 0; transform < bases.size(); ++transform) {
    const auto vector = [&](Vec3 v) {
      return bases[transform][0] * v.x + bases[transform][1] * v.y + bases[transform][2] * v.z;
    };
    const auto point = [&](Vec3 p) { return vector(p) + translations[transform]; };
    const auto pose = [&](Surface s) {
      s.origin = point(s.origin);
      s.u = vector(s.u);
      s.v = vector(s.v);
      s.w = vector(s.w);
      return s;
    };
    const Surface a = pose(first), b = pose(second);
    for (const auto reverse : {false, true}) {
      const auto &left = reverse ? b : a;
      const auto &right = reverse ? a : b;
      const auto factors = factor_cylinder_intersection_planes(left, right);
      require(bool(factors), "Two exact Cylinder factors were not recovered");
      const auto incidence = [&](Vec3 p) {
        return std::count_if(factors->begin(), factors->end(), [&](const Surface &s) {
          return detail::exact::line_plane_sign(s, {0, CurveKind::Line, point(p)}, 0) == 0;
        });
      };
      require(incidence({1, 0, 1}) == 2 && incidence({-1, 0, 1}) == 2 &&
                  incidence({0, 1, 0}) == 1 && incidence({0, 1, 2}) == 1 &&
                  incidence({0, 0, 0}) == 0,
              "The Cylinder factors gained or lost an exact branch point");
      const auto supports = intersect_surfaces(Model{}, left, right, {}, nullptr, true);
      require(supports && supports->state == SurfaceIntersectionState::Curves &&
                  supports->curves.size() == 2 &&
                  supports->curves[0].kind == CurveKind::Conic &&
                  supports->curves[1].kind == CurveKind::Conic,
              "The Cylinder supports did not produce both native conic branches");
    }
  }
}

static void check_rounded_cylinder_factors()
{
  // Original double-precision coefficients from the rotated solid. The
  // factor planes exist, although neither fits in a double-precision frame.
  constexpr double radial = 0x1.ffffffffffff8p-1;
  constexpr double tilt = -0x1.777a5bffffffap-25;
  constexpr double axial = 0x1.000000bbbd2ep+0;
  Surface upright;
  upright.kind = SurfaceKind::Cylinder;
  upright.origin = {1.25, 0, 0};
  upright.u = {1, 0, 0};
  upright.v = {0, 1, 0};
  upright.w = {0, 0, 2};
  Surface rotated = upright;
  rotated.origin = {1.25, radial, axial};
  rotated.v = {0, tilt, radial};
  rotated.w = {0, -2 * radial, 2 * tilt};

  for (const bool reverse : {false, true}) {
    const auto factors = reverse ?
        detail::factor_cylinder_intersection_equations(rotated, upright) :
        detail::factor_cylinder_intersection_equations(upright, rotated);
    require(bool(factors), "The rotated cylinder lost its two exact factor equations");
    const Curve seam{0, CurveKind::Line, {.25, radial, axial}, rotated.w};
    Curve stored_seam = seam;
    stored_seam.u.z = std::nextafter(seam.u.z, INFINITY);
    const auto authored_seam = detail::cylinder_chart_generator(rotated, {-1, 0, 0}, 0, 1);
    require(bool(authored_seam), "Could not lift the original cylinder seam");
    for (const auto &factor : *factors) {
      require(!detail::representable_factor_plane(factor),
              "A rounded factor was mistaken for an exact geometric plane");
      const auto constant = detail::factor_plane_value(factor, seam.origin, true);
      const auto slope = detail::factor_plane_value(factor, seam.u, false);
      require(constant && slope, "Could not evaluate the original cylinder seam");
      const auto root = detail::isolate_line_plane_root(*constant, *slope, [] {});
      require(root && root->lower == .5 && root->upper == .5,
              "The exact factor lost the shared transverse seam root");
      const auto section = detail::cylinder_factor_conic(upright, factor);
      const auto authored = detail::factor_generator_equation(factor, *authored_seam);
      const auto rounded_slope = detail::factor_plane_value(factor, stored_seam.u, false);
      require(section && authored && rounded_slope, "Could not compare the exact and stored seam");
      const auto rounded = detail::isolate_line_plane_root(*constant, *rounded_slope, [] {});
      require(rounded && rounded->lower <= .5 && .5 <= rounded->upper &&
                  evaluate(stored_seam, rounded->parameter) == evaluate(seam, .5) &&
                  detail::factor_conic_cardinal_matches_line(
                      *section, 2, *authored_seam, (*authored)[0], (*authored)[1]) &&
                  !detail::factor_conic_cardinal_matches_line(
                      *section, 2, stored_seam, *constant, *rounded_slope),
              "Only the authored seam should prove the shared cardinal contact");
    }
    for (int branch = 0; branch < 2; ++branch) {
      const auto section = detail::cylinder_factor_conic(upright, (*factors)[branch]);
      require(bool(section), "Could not form the exact factor conic");
      require(detail::factor_conic_cardinal_contacts(*section, (*factors)[1 - branch]) ==
                  std::vector<int>{0, 2},
              "The exact branches lost their two common angular positions");
      require(detail::factor_conic_cardinal_point(*section, 0) == Vec3{2.25, 0, 1} &&
                  detail::factor_conic_cardinal_point(*section, 2) == Vec3{.25, 0, 1},
              "The exact branches disagreed on their rounded common vertices");
    }
    const Edge edge{0, 0, {}, 0, 2 * std::numbers::pi};
    for (const double z : {0., 2.}) {
      const Curve rim{0, CurveKind::Conic, {1.25, 0, z}, upright.u, upright.v};
      size_t work = 131072;
      size_t total = 0;
      for (const auto &factor : *factors) {
        const auto roots = detail::bounded_factored_rim_roots(
            rim, edge, factor, rotated, 1e-9, work);
        require(bool(roots), "Could not clip an exact factor at the original cylinder rim");
        const auto section = detail::cylinder_factor_conic(upright, factor);
        const auto stored = section ? detail::rounded_factor_conic(*section) : std::nullopt;
        const Surface cap = plane({0, 0, z}, {1, 0, 0}, {0, 1, 0});
        const auto plane_roots = stored ? detail::bounded_factor_conic_plane_roots(
                                             *section, *stored, edge, cap, 1e-9, work) :
                                         std::nullopt;
        require(plane_roots && plane_roots->size() == roots->size(),
                "The exact factor's native conic acquired different cap contacts");
        for (size_t i = 0; i < roots->size(); ++i) {
          require((*plane_roots)[i].lower <= (*roots)[i].upper &&
                      (*roots)[i].lower <= (*plane_roots)[i].upper,
                  "The exact factor-conic and native rim contacts lost their common parameter");
        }
        for (const auto &root : *roots) {
          const auto point = evaluate(rim, root.parameter);
          const long double s = radial, c = tilt;
          const long double expected_y = (s * (z - axial) - c * s) / (s * s + c * c - c);
          require(root.lower <= root.parameter && root.parameter <= root.upper &&
                      std::abs(point.y - expected_y) < 1e-15L,
                  "The exact factor selected a different original rim root");
          ++total;
        }
      }
      require(total == 2, "The exact factors duplicated or dropped a rim crossing");
    }
  }
}

static void check_factored_cylinder_graph()
{
  constexpr double half = std::numbers::pi / 2;
  Model source;
  const auto add_wall = [&](Surface support, double first, double last) {
    support.id = source.next_id++;
    source.surfaces.push_back(support);
    const Curve bottom{0, CurveKind::Conic, support.origin, support.u, support.v};
    Curve top = bottom;
    top.origin = top.origin + support.w * 2;
    const std::array curves{bottom,
                            *line(evaluate(bottom, last), evaluate(top, last)),
                            top,
                            *line(evaluate(top, first), evaluate(bottom, first))};
    const std::array starts{first, 0., last, 0.}, ends{last, 1., first, 1.};
    const std::array maps{
        Curve{0, CurveKind::Line, {}, {1, 0, 0}},
        Curve{0, CurveKind::Line, {last, 0, 0}, {0, 2, 0}},
        Curve{0, CurveKind::Line, {0, 2, 0}, {1, 0, 0}},
        Curve{0, CurveKind::Line, {first, 2, 0}, {0, -2, 0}},
    };
    Face wall;
    wall.id = source.next_id++;
    wall.surface = support.id;
    Id first_vertex = 0, previous = 0;
    for (int i = 0; i < 4; ++i) {
      require(append_curve(source, curves[i], starts[i], ends[i], previous,
                           i == 3 ? first_vertex : 0, false, nullptr),
              "Could not build an original Cylinder wall trim");
      const Edge &edge = source.edges.back();
      if (i == 0) first_vertex = edge.vertices[0];
      previous = edge.vertices[1];
      wall.outer.push_back({edge.id, false, std::make_shared<const Curve>(maps[i])});
    }
    source.faces.push_back(wall);
    return wall.id;
  };
  for (const bool rounded : {false, true}) {
    source = {};
    Surface a;
    a.kind = SurfaceKind::Cylinder;
    a.u.x = a.v.y = a.w.z = 1;
    Surface b = a;
    b.origin = {0, 1, 1};
    b.v = {0, 0, 1};
    b.w = {0, -1, 0};
    Vec3 junction{1, 0, 1};
    if (rounded) {
      const double tilt = std::ldexp(1., -27);
      a.w.z = 2;
      b.origin = {0, 2, 2};
      b.v = {0, tilt, 1};
      b.w = {0, -2, 2 * tilt};
      junction.z = 2 + 2 * tilt;
      const auto equations = detail::factor_cylinder_intersection_equations(a, b);
      require(equations && !factor_cylinder_intersection_planes(a, b),
              "The second fixture must need exact factor coefficients for clipping");
    }
    const Id first = add_wall(a, 0, 2 * half), second = add_wall(b, -half, half);
    const auto immutable = encode(source, {});
    const AnalyticFacePair pair{{first, second},
                                {SurfaceDomain{{-1e-8, -1e-8}, {2 * half + 1e-8, 2 + 1e-8}},
                                 SurfaceDomain{{-half - 1e-8, -1e-8}, {half + 1e-8, 2 + 1e-8}}}};
    std::string error;
    const auto graph = build_analytic_graph_batch(source, std::array{pair}, {}, &error);
    if (!graph) std::cerr << error << '\n';
    require(graph && graph->cuts.size() == 2,
            "Both bounded Cylinder intersections did not reach the native graph");
    std::optional<Id> shared;
    for (const auto &cut : graph->cuts) {
      const Edge &interval = *edge(graph->model, cut.edge);
      const Curve &spatial = *curve(graph->model, interval.curve);
      require(spatial.kind == CurveKind::Conic && cut.uses.size() == 2,
              "A bounded factor lost its two mapped Cylinder incidences");
      for (const auto &use : cut.uses) {
        const Surface &s = *surface(graph->model, face(graph->model, use.face)->surface);
        require(check_parameter_curve(spatial, *use.use.parameter_curve, s, interval,
                                      use.use.parameter_tolerance).status ==
                    ParameterCurveStatus::Verified,
                "A bounded factor has an invalid parameter map");
      }
      for (Id id : interval.vertices) {
        if (vertex(graph->model, id)->position == junction) {
          require(!shared || *shared == id, "Two factored branches duplicated their singular vertex");
          shared = id;
        }
      }
    }
    const auto crossings = discover_quadric_cut_crossings(*graph);
    if (crossings.status != QuadricCutCrossings::Status::Resolved) {
      std::cerr << crossings.message << '\n';
    }
    require(shared && crossings.status == QuadricCutCrossings::Status::Resolved &&
                crossings.events.empty() && encode(source, {}) == immutable,
            "Two bounded factors lost a proved shared junction or changed their source");
    if (rounded) {
      auto split = *graph;
      const Id cut_edge = split.cuts.back().edge;
      const auto interval = std::find_if(split.model.edges.begin(), split.model.edges.end(),
                                        [&](const Edge &edge) { return edge.id == cut_edge; });
      const auto endpoint = std::find(interval->vertices.begin(), interval->vertices.end(), *shared);
      require(endpoint != interval->vertices.end(), "The test cuts must share a junction");
      const Id duplicate = split.model.next_id++;
      split.model.vertices.push_back({duplicate, junction});
      *endpoint = duplicate;
      const auto unresolved = discover_quadric_cut_crossings(split);
      require(unresolved.status == QuadricCutCrossings::Status::Unresolved &&
                  unresolved.events.empty(),
              "A factor junction with different native IDs was accepted as shared");
    }
  }
}

static void check_translated_factored_rim_roots()
{
  constexpr double sine = 0x1.ffffffffffff8p-1;
  constexpr double cosine = -0x1.777a5bffffffap-25;
  Surface upright{1, SurfaceKind::Cylinder, {1.25, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  upright.w = {0, 0, 2};
  Surface tilted{2, SurfaceKind::Cylinder,
                 {1.25, 0x1.000000044b82cp+0, 0x1.c00001777a5cp-1},
                 upright.u, {0, cosine, sine}};
  tilted.w = {0, -2 * sine, 2 * cosine};
  // The stored cap center was rounded. Its actual chart lift differs by a
  // translation, and the resulting angular brackets are disjoint near tangency.
  const Curve rim{0, CurveKind::Conic, {1.25, -0x1.fffffff768f99p-1, 0x1.bffffe8885a4p-1},
                  tilted.u, tilted.v};
  const Curve map{0, CurveKind::Line, {0, 0x1.fffffffffffffp-1, 0}, {1, 0, 0}};
  const Edge trim{0, 0, {}, std::numbers::pi, 2 * std::numbers::pi};
  const auto translation = detail::cylinder_rim_translation(rim, map, tilted);
  const auto factors = detail::factor_cylinder_intersection_equations(upright, tilted);
  const auto original = intersect_conic_quadric(rim, trim, upright);
  require(translation && factors && original && original->conic_brackets.size() == 2,
          "The rounded rim fixture lost its two original roots");

  size_t work = 131072;
  size_t seen = 0;
  for (const auto &factor : *factors) {
    const auto roots = detail::bounded_factored_rim_roots(
        rim, trim, factor, upright, 1e-9, work, &*translation);
    require(roots.has_value(), "The translated chart needs a unique root for each crossing");
    for (const auto &root : *roots) {
      require(seen < 2 && root.parameter == original->intersection.parameters[seen],
              "The translated factor changed the original rim key");
      const auto &spatial = original->conic_brackets[seen++];
      require(root.lower <= spatial.lower && spatial.upper <= root.upper &&
                  (spatial.lower - root.lower > 5e-13 || root.upper - spatial.upper > 5e-13),
              "The root enclosure lost the separate lifted interval");
    }
  }
  require(seen == 2, "The translated factors duplicated or dropped a crossing");
}

static void check_saved_section_rim_and_interior()
{
  constexpr double first = .5, split = 1.25, last = 2.5;
  for (bool partial : {false, true}) {
    Model model;
    Surface flat = plane({}, {1, 0, 0}, {0, 1, .5});
    flat.id = model.next_id++;
    model.surfaces.push_back(flat);
    Surface cylinder{model.next_id++, SurfaceKind::Cylinder, {}, {1, 0, 0}, {0, 1, 0},
                     0, 0, 1, {0, 0, 1}};
    model.surfaces.push_back(cylinder);
    const Curve flat_rim{0, CurveKind::Conic, {}, flat.u * 2, flat.v * 2};
    require(append_curve(model, flat_rim, 0, 2 * std::numbers::pi, 0, 0, true, nullptr),
            "Could not build the enclosing planar cut face");
    const Id flat_face = model.next_id++;
    model.faces.push_back({flat_face, flat.id, {{model.edges.back().id, false}}});

    const auto common = intersect_surfaces(model, flat, cylinder);
    require(common && common->curves.size() == 1, "The fixture needs one original section conic");
    const Curve conic = common->curves.front();
    const Curve level{0, CurveKind::Conic, {}, cylinder.u, cylinder.v};
    Curve top = level;
    top.origin.z = 1;
    Face wall{model.next_id++, cylinder.id};
    Id first_vertex = 0, previous = 0;
    const auto append = [&](Curve carrier, double a, double b,
                            std::optional<Curve> map, bool closed = false) {
      require(append_curve(model, carrier, a, b, previous, closed ? first_vertex : 0, false, nullptr),
              "Could not build the bounded Cylinder trim");
      const Edge &border = model.edges.back();
      if (!map) {
        const auto fitted = fit_parameter_curve(carrier, border, cylinder, {{.4, -.1}, {2.6, 1.1}});
        require(fitted.curve && fitted.curve->spline, "Could not fit the original oblique rim");
        RationalBSplineCurve spline = *fitted.curve->spline;
        for (Vec3 &pole : spline.poles) pole.x = std::clamp(pole.x, a, b);
        map = bspline_curve(spline);
      }
      if (!first_vertex) first_vertex = border.vertices[0];
      previous = border.vertices[1];
      wall.outer.push_back({border.id, false, std::make_shared<const Curve>(*map)});
    };
    const auto generator = [&](double angle, double height, bool closed = false) {
      append(Curve{0, CurveKind::Line, evaluate(level, angle), cylinder.w},
             vertex(model, previous)->position.z, height,
             Curve{0, CurveKind::Line, {angle, 0, 0}, {0, 1, 0}}, closed);
    };
    append(conic, first, partial ? split : last, {});
    const Id saved = model.edges.back().id;
    if (partial) {
      generator(split, 0);
      append(level, split, last, Curve{0, CurveKind::Line, {}, {1, 0, 0}});
    }
    generator(last, 1);
    append(top, last, first, Curve{0, CurveKind::Line, {0, 1, 0}, {1, 0, 0}});
    generator(first, evaluate(conic, first).z, true);
    model.faces.push_back(std::move(wall));
    const Id wall_face = model.faces.back().id;
    std::string error;
    const bool valid = validate_source(model, &error);
    if (!valid) std::cerr << error << '\n';
    require(valid, "The saved-rim fixture needs valid native geometry and maps");

    size_t work = 65536;
    const auto covered = detail::cylinder_planar_rims_cover_section(model, flat_face, wall_face, {}, work);
    require(partial ? !covered : covered == std::vector<Id>{saved},
            "Saved rim coverage lost a fully covered face or swallowed an interior cut");
    if (!partial) continue;
    std::set<Id> rims;
    const auto mixed = detail::section_planar_cylinder_with_saved_rims(
        model, flat_face, wall_face, {}, 4096, rims);
    if (mixed.status != BoundaryPlaneStatus::Resolved) std::cerr << mixed.message << '\n';
    require(mixed.status == BoundaryPlaneStatus::Resolved && rims == std::set<Id>{saved} &&
                mixed.segments.size() == 1 &&
                std::abs(mixed.segments[0].start - split) < 1e-12 &&
                std::abs(mixed.segments[0].end - last) < 1e-12,
            "Mixed section failed to retain both its original rim and the new interior arc");
  }
}

static void check_tangent_planar_face_pair()
{
  const double half = std::numbers::pi;
  const double narrow_offset = std::ldexp(1., -31);
  const std::array cases{
      std::pair{Vec3{0, 1, 1}, 0.},
      std::pair{Vec3{.25, .5, .5}, std::sqrt(3.) - .25},
      std::pair{Vec3{narrow_offset, .5, .5}, std::sqrt(3.) - narrow_offset}};
  for (const auto &[center, expected_width] : cases) {
    const bool tangent = expected_width == 0;
    Model model;
    const auto add_disk = [&](Surface support) {
      support.id = model.next_id++;
      model.surfaces.push_back(support);
      Face disk;
      disk.id = model.next_id++;
      disk.surface = support.id;
      const Curve rim{0, CurveKind::Conic, support.origin, support.u, support.v};
      require(append_curve(model, rim, 0, half, 0, 0, false, nullptr),
              "Could not create the first rim span");
      const Edge first = model.edges.back();
      require(append_curve(
                  model, rim, half, 2 * half, first.vertices[1], first.vertices[0], false, nullptr),
              "Could not close the second rim span");
      disk.outer = {{first.id, false}, {model.edges.back().id, false}};
      model.faces.push_back(disk);
      return disk.id;
    };
    const Id a = add_disk(plane({}, {1, 0, 0}, {0, 1, 0}));
    const Id b = add_disk(plane(center, {1, 0, 0}, {0, 0, 1}));
    const Surface &cutter = *surface(model, face(model, b)->surface);
    const auto section = section_planar_face(model, a, cutter, {}, 4096, b);
    require(section.status == BoundaryPlaneStatus::Resolved,
            "The paired disk could not account for its bounded rim");
    if (tangent) {
      require(section.segments.empty() && section.events.size() == 1 &&
                  section.events.front().position == Vec3{0, 1, 0},
              "An exact point contact created a planar material interval");
      const auto border = intersect_face_boundaries_plane(model, std::array{a}, cutter);
      require(border.status == BoundaryPlaneStatus::Resolved && border.edges.size() == 2 &&
                  border.edges[1].intersection.state == EdgePlaneState::Separated &&
                  !border.edges[1].intersection.tangent,
              "A conic tangent outside the edge trim appeared as a border contact");
    }
    const auto pair = intersect_planar_faces(model, a, b);
    require(pair.status == BoundaryPlaneStatus::Resolved,
            "Clipping the pair of disks returned an unresolved section");
    if (tangent) {
      require(pair.cuts.empty() && pair.events.empty(), "A tangent disk pair published a cut");
    }
    else {
      require(pair.cuts.size() == 1 && pair.events.size() == 2,
              "A transverse disk pair lost its shared material interval");
      const auto &cut = pair.cuts.front();
      require(std::abs(length(evaluate(cut.curve, cut.end) - evaluate(cut.curve, cut.start)) -
                       expected_width) < 1e-12,
              "The transverse disk cut retained the wrong interval");
    }
  }
}

int main()
{
  check_factored_cylinder_supports();
  check_rounded_cylinder_factors();
  check_translated_factored_rim_roots();
  check_factored_cylinder_graph();
  check_saved_section_rim_and_interior();
  check_tangent_planar_face_pair();
  check_isolated_line_plane_roots();
  check_saved_planar_section_endpoints();
  check_exact_straight_rim_conic_contact();
  check_finite_nearly_parallel_planar_pair();
  check_saved_coincident_spline_endpoints();
  check_saved_transverse_spline_endpoint();
  check_finite_trim_misses_support_contact();
  check_nearly_coplanar_straight_spline_root();
  check_bounded_conic_plane_roots();
  check_conic_root_height();
  Model model;
  const Surface xy = plane({}, {1, 0, 0}, {0, 1, 0});
  const Surface yz = plane({.3, 0, 0}, {0, 1, 0}, {0, 0, 1});
  auto result = intersect_surfaces(model, xy, yz);
  require(result && result->state == SurfaceIntersectionState::Curves &&
              result->curves.size() == 1 && result->curves[0].kind == CurveKind::Line,
          "Crossing planes must produce one native line");
  for (double t : {-10., 0., 3.}) {
    const Vec3 p = evaluate(result->curves[0], t);
    require(std::abs(p.z) < 1e-12 && std::abs(p.x - .3) < 1e-12,
            "Plane intersection line left its support surfaces");
  }
  require(intersect_surfaces(model, xy, xy)->state == SurfaceIntersectionState::Coincident,
          "Identical planes must be classified as coincident");
  Surface parallel = xy;
  parallel.origin.z = 2;
  require(intersect_surfaces(model, xy, parallel)->state == SurfaceIntersectionState::Separated,
          "Parallel offset planes must be separated");
  parallel.origin.z = 1e-11;
  require(intersect_surfaces(model, xy, parallel)->state == SurfaceIntersectionState::Uncertain,
          "Near-coincident planes must not be silently merged");

  {
    // Oblique frames whose normalized normals introduce residuals still admit
    // an exactly represented intersection line. Certify all t, not sampled points.
    const Surface slant = plane({4,0,0},{-4,4,0},{-4,0,4});
    const Surface offset_x = plane({.5,.75,1},{0,0,4},{0,4,0});
    const auto anchored = intersect_surfaces(model,slant,offset_x,{},nullptr,true);
    const auto anchored_reverse = intersect_surfaces(model,offset_x,slant,{},nullptr,true);
    require(anchored && anchored_reverse && anchored->curves.size() == 1 &&
                anchored_reverse->curves.size() == 1,
            "Oblique plane pair lost its native intersection line");
    const Curve &anchored_line = anchored->curves[0];
    require(anchored_line.origin == anchored_reverse->curves[0].origin &&
                anchored_line.u == anchored_reverse->curves[0].u,
            "Exact plane intersection depends on operand order");
    for (const Surface *support : {&slant,&offset_x}) for (double t : {0.,1.}) {
      const auto sign = detail::exact::line_plane_sign(*support,anchored_line,t);
      require(sign && *sign == 0,"Representable plane intersection retained a support residual");
    }
    // x=1/3 has no exact double representation. Keep the numerical path available
    // without pretending its rounded coefficients establish exact incidence.
    const Surface thirds = plane({0,1,0},{1,-3,0},{0,0,1});
    const Surface diagonal = plane({}, {1,0,0},{0,0,1});
    const auto rational = intersect_surfaces(model,thirds,diagonal,{},nullptr,true);
    require(rational && rational->state == SurfaceIntersectionState::Curves,
            "Nonrepresentable plane intersection lost its numerical fallback");
    const auto rounded_incidence = detail::exact::line_plane_sign(thirds,rational->curves[0],0);
    require(rounded_incidence && *rounded_incidence != 0,
            "Nonrepresentable root was incorrectly certified as an exact native line");
    Model root_fixture;
    root_fixture.curves.push_back({1,CurveKind::Line,{.5,.75,1},{0,4,0}});
    const auto exact_root = intersect_edge_plane(root_fixture,{2,1,{},0,1},slant,{},nullptr,true);
    require(exact_root && exact_root->state == EdgePlaneState::Points &&
                exact_root->parameters == std::vector<double>{.4375},
            "Representable edge/plane root retained normalization error");
  }

  Surface sphere;
  sphere.kind = SurfaceKind::Sphere;
  sphere.u = {1,0,0}; sphere.v = {0,1,0}; sphere.w = {0,0,1};
  for (const double offset : {0., .5, 1., 2., 1.+1e-11, 1.-1e-11}) {
    const Surface section = plane({offset,0,0},{0,1,0},{0,0,1});
    const auto hit = intersect_surfaces(model,section,sphere);
    require(bool(hit),"Valid plane/sphere section failed");
    if (offset == 0 || offset == .5) {
      require(hit->state == SurfaceIntersectionState::Curves && hit->curves.size() == 1 &&
                  hit->curves[0].kind == CurveKind::Conic && hit->points.empty() && !hit->tangent,
              "Sphere section was sampled, lost or misclassified");
      require(curve_on_quadric(hit->curves[0],{0,0,{},0,2*std::numbers::pi},sphere,1e-12),
              "Complete plane/sphere conic left its support");
      for (int i = 0; i < 41; ++i) {
        const Vec3 p = evaluate(hit->curves[0],i*.17);
        require(std::abs(p.x-offset) < 1e-12 && std::abs(dot(p,p)-1) < 1e-12,
                "Sphere section left its plane or sphere");
      }
    }
    else if (offset == 1) {
      require(hit->state == SurfaceIntersectionState::Points && hit->points.size() == 1 &&
                  hit->points[0] == Vec3{1,0,0} && hit->curves.empty() && hit->tangent,
              "Sphere tangency must be a point, not a degenerate cut curve");
    }
    else {
      require(hit->state == (offset == 2 ? SurfaceIntersectionState::Separated :
                                            SurfaceIntersectionState::Uncertain) &&
                  hit->curves.empty() && hit->points.empty(),
              "Near sphere contact was silently snapped into contact or separation");
    }
  }
  for (const double offset : {std::nextafter(1.,0.),std::nextafter(1.,2.)}) {
    const auto hit = intersect_surfaces(model,plane({offset,0,0},{0,1,0},{0,0,1}),sphere,{0,0});
    require(hit && !hit->tangent && hit->points.empty() &&
                hit->state == (offset < 1 ? SurfaceIntersectionState::Curves :
                                           SurfaceIntersectionState::Separated),
            "Adjacent-double sphere contacts were rounded into tangency");
  }
  // With the stored binary values .6/.8, 3*.6 + 4*.8 is slightly greater
  // than 5, although ordinary rounded dot products can report exactly 5.
  const Surface rounded_tangent = plane({.6,.8,0},{0,0,1},{4,-3,0});
  const auto exact_sign = intersect_surfaces(model,rounded_tangent,sphere,{0,0});
  require(exact_sign && exact_sign->state == SurfaceIntersectionState::Separated &&
          !exact_sign->tangent && exact_sign->points.empty(),
          "Rounded oblique plane coefficients invented exact sphere tangency");
  Surface rounded_crossing = rounded_tangent;
  rounded_crossing.origin.y = std::nextafter(.8,0.);
  const auto exact_crossing = intersect_surfaces(model,rounded_crossing,sphere,{0,0});
  require(exact_crossing && exact_crossing->state == SurfaceIntersectionState::Curves &&
          !exact_crossing->tangent,"Exact oblique discriminant lost a thin circle");
  for (double scale : {1e-6,1.,1e6}) {
    const auto near = intersect_surfaces(model,
        plane({1.+1e-11,0,0},{0,scale,0},{0,0,scale}),sphere);
    require(near && near->state == SurfaceIntersectionState::Uncertain,
            "Plane parameter-frame scaling changed the world-space contact band");
  }
  Surface ellipsoid = sphere;
  ellipsoid.origin = {3,-2,5}; ellipsoid.u = {2,.1,0};
  ellipsoid.v = {.3,1.5,.2}; ellipsoid.w = {.1,.2,3};
  for (const Surface &section : {plane(ellipsoid.origin, {1,1,0},{0,1,1}),
       plane(ellipsoid.origin+ellipsoid.w*.3,ellipsoid.u,ellipsoid.v)})
  {
    const auto hit = intersect_surfaces(model,section,ellipsoid);
    require(hit && hit->state == SurfaceIntersectionState::Curves && hit->curves.size() == 1,
            "Affine sphere was treated as an axis-aligned round sphere");
    const Curve &c = hit->curves[0];
    require(curve_on_quadric(c,{0,0,{},-1,4},ellipsoid,1e-12),
            "Whole affine-sphere section failed native support membership");
    for (int i = 0; i < 41; ++i) {
      require(std::abs(dot(evaluate(c,i*.17)-section.origin,cross(section.u,section.v))) < 1e-11,
              "Affine sphere section left its plane");
    }
    const auto swapped = intersect_surfaces(model,ellipsoid,section);
    require(swapped && swapped->curves.size() == 1 && swapped->curves[0].origin == c.origin &&
                swapped->curves[0].u == c.u && swapped->curves[0].v == c.v,
            "Swapping sphere operands changed the native intersection");
  }
  ellipsoid.u = {2,0,0}; ellipsoid.v = {.5,1,0}; ellipsoid.w = {.25,.5,3};
  const auto affine_touch = intersect_surfaces(model,
      plane(ellipsoid.origin+ellipsoid.w,ellipsoid.u,ellipsoid.v),ellipsoid,{0,0});
  require(affine_touch && affine_touch->state == SurfaceIntersectionState::Points &&
              affine_touch->points == std::vector<Vec3>{ellipsoid.origin+ellipsoid.w},
          "Exact affine sphere tangency lost its isolated contact");
  Surface tiny_sphere = sphere;
  tiny_sphere.u = {1e-12,0,0}; tiny_sphere.v = {0,1e-12,0}; tiny_sphere.w = {0,0,1e-12};
  require(intersect_surfaces(model,xy,tiny_sphere,{0,0})->state == SurfaceIntersectionState::Curves,
          "Tiny sphere section was rejected by an arbitrary world-unit cutoff");
  Surface far_sphere = sphere;
  far_sphere.origin = {1e16,1e16,1e16};
  const auto lost_section = intersect_surfaces(model,
      plane(far_sphere.origin+Vec3{0,0,2},{1,0,-1},{0,1,-1}),far_sphere,{0,0});
  require(lost_section && lost_section->state == SurfaceIntersectionState::Separated,
          "A separated far-translated sphere changed support classification");
  const auto rounded_away = intersect_surfaces(model,
      plane(far_sphere.origin+Vec3{2,0,0},{3,0,-1},{0,1,0}),far_sphere,{0,0});
  require(rounded_away && rounded_away->state == SurfaceIntersectionState::Uncertain &&
              rounded_away->curves.empty(),
          "An unrepresentable section center published a conic off its supports");
  Surface invalid_sphere = sphere; invalid_sphere.w = {};
  require(!intersect_surfaces(model,xy,invalid_sphere),"A zero sphere axis was accepted");
  invalid_sphere = sphere; invalid_sphere.w = {1,0,0};
  require(intersect_surfaces(model,xy,invalid_sphere)->state == SurfaceIntersectionState::Uncertain,
          "Singular sphere frame produced geometry");

  Surface cylinder;
  cylinder.kind = SurfaceKind::Cylinder;
  cylinder.origin = {3, -2, 5};
  cylinder.u = {2, 0, 0};
  cylinder.v = {.7, 1.3, 0};
  cylinder.w = {.2, .4, 3};
  // Check exact intersection residuals for circular, elliptical and sheared sections.
  for (const Surface &section : {xy, yz, plane({1, 2, 3}, {1, 1, 0}, {0, 1, 1})}) {
    result = intersect_surfaces(model, section, cylinder);
    require(result && result->state == SurfaceIntersectionState::Curves &&
                result->curves.size() == 1 && result->curves[0].kind == CurveKind::Conic,
            "A transverse plane must cut an affine cylinder in an exact conic");
    const Vec3 n = cross(section.u, section.v);
    const double determinant = dot(cylinder.u, cross(cylinder.v, cylinder.w));
    for (int i = 0; i < 41; ++i) {
      const Vec3 p = evaluate(result->curves[0], i * .17);
      const Vec3 q = p - cylinder.origin;
      const double x = dot(q, cross(cylinder.v, cylinder.w)) / determinant;
      const double y = dot(q, cross(cylinder.w, cylinder.u)) / determinant;
      require(std::abs(dot(p - section.origin, n)) < 1e-10 &&
                  std::abs(x * x + y * y - 1) < 1e-10,
              "Intersection conic left one of its support surfaces");
    }
    const auto swapped = intersect_surfaces(model, cylinder, section);
    require(swapped && swapped->curves[0].origin == result->curves[0].origin,
            "Swapping surface operands changed their intersection");
  }

  {
    Surface native; native.kind = SurfaceKind::Cylinder;
    native.u = {1,0,0}; native.v = {0,1,0}; native.w = {0,0,1};
    Surface other = native; other.origin = {1,0,0};
    const auto pair = intersect_surfaces(model,native,other,{},nullptr,true);
    const auto pair_reversed = intersect_surfaces(model,other,native,{},nullptr,true);
    require(pair && pair_reversed && pair->state == SurfaceIntersectionState::Curves && pair->curves.size() == 2 &&
            pair_reversed->curves.size() == 2,"Opt-in parallel Cylinder support dispatch failed");
    for (size_t i = 0; i < 2; ++i)
      require(pair->curves[i].origin == pair_reversed->curves[i].origin &&
              pair->curves[i].u == pair_reversed->curves[i].u,"Cylinder dispatch changed with operand order");
    require(!intersect_surfaces(model,native,other),"Legacy surface dispatch changed without opt-in");
    for (double x : {0.,1.,std::nextafter(1.,0.),std::nextafter(1.,2.)}) {
      const auto section = plane({x,0,0},{0,1,0},{0,0,1});
      const auto exact = intersect_surfaces(model,section,native,{},nullptr,true);
      const auto reversed = intersect_surfaces(model,native,section,{},nullptr,true);
      require(exact && reversed && exact->state == reversed->state &&
              exact->curves.size() == reversed->curves.size(),"Exact generator routing changed with operand order");
      if (x > 1) {
        require(exact->state == SurfaceIntersectionState::Separated && exact->curves.empty(),
                "Opt-in generator route lost exact adjacent-double separation");
      }
      else {
        require(exact->state == SurfaceIntersectionState::Curves && exact->tangent == (x == 1) &&
                exact->curves.size() == (x == 1 ? 1 : 2),"Opt-in generator route lost exact branch count");
        for (size_t i = 0; i < exact->curves.size(); ++i)
          require(exact->curves[i].origin == reversed->curves[i].origin &&
                  exact->curves[i].u == reversed->curves[i].u,"Generator coefficients changed with operand order");
      }
    }
  }
  cylinder.origin = {};
  cylinder.u = {1, 0, 0};
  cylinder.v = {0, 1, 0};
  cylinder.w = {0, 0, 1};
  for (const double x : {0., 1., 2., 1. + 1e-11, 1. - 1e-11}) {
    const Surface section = plane({x, 0, 0}, {0, 1, 0}, {0, 0, 1});
    result = intersect_surfaces(model, section, cylinder);
    require(bool(result), "Valid plane/cylinder intersection failed");
    if (x == 0 || x == 1) {
      require(result->state == SurfaceIntersectionState::Curves &&
                  result->curves.size() == (x == 0 ? 2 : 1) && result->tangent == (x == 1),
              "Crossing and tangent generators were misclassified");
      for (const Curve &curve : result->curves) {
        for (double t : {-2., 0., 7.}) {
          const Vec3 p = evaluate(curve, t);
          require(std::abs(p.x - x) < 1e-12 && std::abs(p.x * p.x + p.y * p.y - 1) < 1e-12,
                  "Generator line left its exact supporting surfaces");
        }
      }
    }
    else {
      require(result->state == (x == 2 ? SurfaceIntersectionState::Separated :
                                         SurfaceIntersectionState::Uncertain),
              "Near tangency was silently snapped or a separated plane intersected");
    }
  }

  model.curves.push_back({1, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}});
  Surface extrusion;
  extrusion.kind = SurfaceKind::Extrusion;
  extrusion.curve = 1;
  extrusion.u = {0, 0, -2};
  result = intersect_surfaces(model, xy, extrusion);
  require(result && result->state == SurfaceIntersectionState::Curves,
          "A reversed native conic extrusion must intersect as a cylinder");
  Surface invalid = xy;
  invalid.u = {};
  require(!intersect_surfaces(model, invalid, cylinder), "Invalid plane was accepted");
  require(!intersect_surfaces(model, xy, cylinder, {std::numeric_limits<double>::quiet_NaN(), 0}),
          "Invalid tolerance was accepted");

  // Ellipse cuts retain the original support and parameterization. The cut
  // crosses a periodic seam, which must survive as two endpoint occurrences.
  model.curves.push_back({2, CurveKind::Conic, {3, -2, 5}, {2, 0, 0}, {.7, 1.3, 0}});
  const Curve &ellipse = model.curves.back();
  const double period = 2 * std::numbers::pi;
  const Edge full{20, 2, {10, 10}, 0, period};
  const Surface seam_plane = plane(ellipse.origin + ellipse.u,
                                   ellipse.u, {0, 0, 1});
  const auto hits = intersect_edge_plane(model, full, seam_plane);
  require(hits && hits->state == EdgePlaneState::Points && hits->parameters.size() == 3,
          "Periodic edge must retain both seam occurrences and the opposite crossing");
  std::vector<BooleanPave> paves;
  for (size_t i = 0; i < hits->parameters.size(); ++i) {
    const double t = hits->parameters[i];
    require(std::abs(dot(evaluate(ellipse, t) - seam_plane.origin,
                         cross(seam_plane.u, seam_plane.v))) < 1e-12,
            "Analytic edge intersection left the original ellipse or plane");
    paves.push_back({i == 1 ? Id(11) : Id(10), t});
  }
  const auto blocks = boolean_pave_blocks(full.id, {10, 0}, {10, period}, paves);
  require(blocks && blocks->size() == 2 && blocks->front().first.vertex == 10 &&
              blocks->back().last.vertex == 10 &&
              blocks->front().last.vertex == blocks->back().first.vertex,
          "Edge partition lost shared vertices or the periodic seam");
  double covered = 0;
  for (const auto &block : *blocks) {
    covered += block.last.parameter - block.first.parameter;
    require(block.original_edge == full.id, "Edge partition lost its source history");
  }
  require(covered == period, "Curve partition changed the covered parameter range");
  const auto reverse = boolean_pave_blocks(full.id, {10, period}, {10, 0}, paves);
  require(reverse && reverse->size() == 2 &&
              reverse->front().first.parameter == period && reverse->back().last.parameter == 0,
          "Reversed edge partition changed its traversal");
  const std::vector<BooleanPave> conflict{{99, 0}};
  require(!boolean_pave_blocks(full.id, {10, 0}, {10, period}, conflict),
          "Unreconciled coincident intersection vertices were accepted");
  const std::vector<BooleanPave> outside{{11, period + 1}};
  require(!boolean_pave_blocks(full.id, {10, 0}, {10, period}, outside),
          "Intersection outside the source trim was accepted");
  const double almost_half = std::nextafter(.5, 1.);
  const std::vector<BooleanPave> thin{{11, .5}, {12, almost_half}};
  const auto thin_blocks = boolean_pave_blocks(20, {10, 0}, {13, 1}, thin);
  require(thin_blocks && thin_blocks->size() == 3 &&
              (*thin_blocks)[1].last.parameter > (*thin_blocks)[1].first.parameter,
          "Edge partition silently collapsed a thin interval");

  model.curves.push_back({3, CurveKind::Conic, {}, {1, 0, 0}, {0, 1, 0}});
  const Edge unit_circle{21, 3, {14, 14}, -period, period};
  const auto contact = intersect_edge_plane(model, unit_circle,
      plane({1, 0, 0}, {0, 1, 0}, {0, 0, 1}));
  require(contact && contact->tangent && contact->parameters.size() == 3,
          "Tangent contact must produce one point per periodic occurrence");
  const auto near_contact = intersect_edge_plane(model, unit_circle,
      plane({1 + 1e-11, 0, 0}, {0, 1, 0}, {0, 0, 1}));
  require(near_contact && near_contact->state == EdgePlaneState::Uncertain,
          "Near tangency was silently converted to contact");
  Edge reversed_edge = unit_circle;
  std::swap(reversed_edge.start, reversed_edge.end);
  const auto reversed_hits = intersect_edge_plane(model, reversed_edge, yz);
  require(reversed_hits && reversed_hits->parameters.size() == 4 &&
              reversed_hits->parameters.front() > reversed_hits->parameters.back(),
          "Reversed conic edge lost intersections or traversal order");
  model.curves.push_back({4, CurveKind::Line, {0, 0, -2}, {0, 0, 4}});
  require(intersect_edge_plane(model, Edge{22, 4, {15, 16}, 0, 1}, xy)->parameters ==
              std::vector<double>{.5},
          "Line/plane intersection changed the source parameter");
  require(intersect_edge_plane(model, full, xy)->state == EdgePlaneState::Separated,
          "Coplanar-support conic in an offset plane was not separated");
  model.curves.push_back({5, CurveKind::Line, {0, 0, -1}, {1, 0, 1e-13}});
  const auto long_crossing = intersect_edge_plane(model, Edge{23, 5, {17, 18}, 0, 2e13}, xy);
  require(long_crossing && long_crossing->state == EdgePlaneState::Points &&
              long_crossing->parameters == std::vector<double>{1e13},
          "Angular tolerance incorrectly discarded a long bounded-line crossing");
  require(intersect_edge_plane(model, Edge{23, 5, {17, 18}, 0, 1}, xy)->state ==
              EdgePlaneState::Separated,
          "A separated bounded line was classified using its unbounded support");

  /* Polynomial cuts preserve their original parameter and all bounded roots,
   * including repeated roots and intervals much thinner than the distance tolerance. */
  auto cut = [&](Curve support, const double start = 0, const double end = 1) {
    support.id = model.curves.size() + 1;
    model.curves.push_back(support);
    return intersect_edge_plane(model, Edge{30, support.id, {20, 21}, start, end}, xy);
  };
  const Curve three_roots{0, CurveKind::Cubic, {0, 0, -.09375},
                          {1, 0, .6875}, {0, 0, -1.5}, {0, 0, 1}};
  const auto cubic = cut(three_roots);
  require(cubic && cubic->state == EdgePlaneState::Points && !cubic->tangent &&
              cubic->parameters == std::vector<double>{.25, .5, .75},
          "Cubic/plane intersection lost or moved one of three native roots");
  require(cut(three_roots, .5, .75)->parameters == std::vector<double>{.5, .75},
          "Cubic/plane intersection lost exact trim endpoint roots");
  require(cut(three_roots, 1, 0)->parameters == std::vector<double>{.75, .5, .25},
          "Cubic/plane intersection lost reversed edge traversal");
  require(cut(three_roots, .26, .49)->state == EdgePlaneState::Separated,
          "Cubic/plane intersection used roots outside its bounded trim");
  const double separation = std::ldexp(1., -20);
  const double square_separation = separation * separation;
  const Curve clustered{0, CurveKind::Cubic, {0, 0, -1 + square_separation},
                        {1, 0, 3 - square_separation}, {0, 0, -3}, {0, 0, 1}};
  const auto clustered_roots = cut(clustered, 0, 2);
  require(clustered_roots && !clustered_roots->tangent &&
              clustered_roots->parameters ==
                  std::vector<double>{1 - separation, 1, 1 + separation},
          "Discriminant cancellation merged three distinct cubic intersections");

  Curve repeated{0, CurveKind::Cubic, {0, 0, -.046875},
                 {1, 0, .4375}, {0, 0, -1.25}, {0, 0, 1}};
  const auto double_root = cut(repeated);
  require(double_root && double_root->tangent &&
              double_root->parameters == std::vector<double>{.25, .75},
          "Cubic/plane intersection lost a double root or its separate crossing");
  require(!cut(repeated, .5, 1)->tangent,
          "A repeated root outside the trim marked the bounded crossing tangent");
  repeated.origin.z = -.125;
  repeated.u.z = .75;
  repeated.v.z = -1.5;
  const auto triple_root = cut(repeated);
  require(triple_root && triple_root->tangent &&
              triple_root->parameters == std::vector<double>{.5},
          "Cubic/plane intersection lost a stationary triple root");

  Curve quadratic{0, CurveKind::Cubic, {0, 0, .0625},
                  {1, 0, -.5}, {0, 0, 1}, {}};
  require(cut(quadratic)->tangent &&
              cut(quadratic)->parameters == std::vector<double>{.25},
          "Degree-reduced cubic tangency was not solved natively");
  quadratic.origin.z = std::nextafter(.0625, 1.);
  require(cut(quadratic)->state == EdgePlaneState::Separated,
          "A near-contact polynomial was silently snapped onto the plane");
  quadratic.origin.z = std::nextafter(.0625, 0.);
  const auto thin_polynomial = cut(quadratic);
  require(thin_polynomial && thin_polynomial->state == EdgePlaneState::Points &&
              !thin_polynomial->tangent && thin_polynomial->parameters.size() == 2 &&
              thin_polynomial->parameters[0] < .25 && thin_polynomial->parameters[1] > .25,
          "Two close polynomial crossings were silently merged into tangency");

  Curve coplanar = three_roots;
  coplanar.origin.z = coplanar.u.z = coplanar.v.z = coplanar.w.z = 0;
  require(cut(coplanar)->state == EdgePlaneState::Coincident,
          "A coplanar cubic was not classified as coincident");
  const Curve unrepresentable{0, CurveKind::Cubic,
                              {0, 0, -std::numeric_limits<double>::denorm_min()},
                              {1, 0, 1e308}, {}, {}};
  const auto tiny_root = cut(unrepresentable, -1, 1);
  require(tiny_root && tiny_root->state == EdgePlaneState::Uncertain,
          "An unrepresentable polynomial parameter was silently snapped to zero");

  /* Weighted controls are points, rather than the power coefficients used by
   * Cubic. The plane equation is solved in homogeneous form without fitting. */
  Curve rational{0, CurveKind::RationalQuadratic, {0, 0, .1875},
                 {.5, 0, -.15625}, {1, 0, .1875}, {1, 2, 1}};
  const auto weighted = cut(rational);
  require(weighted && weighted->parameters == std::vector<double>{.25, .75} &&
              !weighted->tangent,
          "Weighted rational quadratic did not retain its native plane roots");
  for (const double t : weighted->parameters) {
    require(std::abs(evaluate(rational, t).z) < 1e-15,
            "Rational intersection left its original support and plane");
  }
  require(cut(rational, 1, 0)->parameters == std::vector<double>{.75, .25},
          "Rational intersections changed reversed trim traversal");
  rational.origin.z = rational.v.z = .25;
  rational.u.z = -.125;
  const auto rational_tangent = cut(rational);
  require(rational_tangent && rational_tangent->tangent &&
              rational_tangent->parameters == std::vector<double>{.5},
          "Rational quadratic exact tangency was lost");
  rational.u.z = std::nextafter(-.125, 0.);
  const auto rational_near_contact = cut(rational);
  require(rational_near_contact && !rational_near_contact->tangent &&
              rational_near_contact->state == EdgePlaneState::Separated,
          "Rational near contact was silently snapped onto the plane");
  rational.origin.z = rational.u.z = rational.v.z = 0;
  require(cut(rational)->state == EdgePlaneState::Coincident,
          "A coplanar rational quadratic was not classified as coincident");
  rational.w = {1, 3, 1};
  require(!cut(rational, -1, 1),
          "A rational denominator pole inside the trim was accepted");
  rational.w = {1, 2, 1};
  require(bool(cut(rational, -.1, 1.1)),
          "A regular rational extension outside the unit interval was rejected");
  rational.w.y = 0;
  require(!cut(rational), "A nonpositive rational control weight was accepted");
  rational.w.y = std::numeric_limits<double>::infinity();
  require(!cut(rational), "A nonfinite rational control weight was accepted");
  repeated.w.z = std::numeric_limits<double>::quiet_NaN();
  require(!cut(repeated), "A nonfinite cubic power coefficient was accepted");
  std::cout << "Native surface intersection checks passed\n";
}
