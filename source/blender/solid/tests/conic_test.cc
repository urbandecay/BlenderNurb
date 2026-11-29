/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_quadric.hh"
#include "SOL_face_regions.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "spline_identity.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <numbers>

using namespace blender::solid;
namespace {
void require(bool ok,const std::string &message)
{ if (!ok) { std::cerr << message << '\n'; std::exit(1); } }
}
int main()
{
  const double pi = std::numbers::pi;
  const Edge whole{0,0,{},0,2*pi};
  Surface plane; plane.u = {1,0,0}; plane.v = {0,1,0};
  Curve circle{0,CurveKind::Conic,{}, {1,0,0},{0,1,0}};
  Curve shifted = circle; shifted.origin = {.5,.125,0};
  std::string error;
  {
    Surface cylinder;
    cylinder.kind = SurfaceKind::Cylinder;
    cylinder.origin = {1.25, 0, 0};
    cylinder.u.x = cylinder.v.y = cylinder.w.z = 1;
    const Curve rim{0,
                    CurveKind::Conic,
                    {1.25, .99999999999999911, 1.0000000437113883},
                    {1, 0, 0},
                    {0, -4.3711388286737889e-8, .99999999999999911}};
    const Edge trim{0, 0, {}, 0, pi};
    const auto hit = intersect_conic_quadric(rim, trim, cylinder, {}, &error);
    require(hit && hit->intersection.state == EdgePlaneState::Points &&
                hit->intersection.parameters.size() == 2 && hit->conic_brackets.size() == 2,
            "Near-tangent conic trim lost its two transverse roots: " + error);
    const auto side = [&](long double t) {
      const long double x = std::cos(t), offset = (long double)rim.v.y * std::sin(t);
      const long double y = rim.origin.y;
      return x * x + (y - 1 + offset) * (y + 1 + offset);
    };
    require(side(hit->conic_brackets[0].lower) > 0 && side(hit->conic_brackets[0].upper) < 0 &&
                side(hit->conic_brackets[1].lower) < 0 && side(hit->conic_brackets[1].upper) > 0,
            "Refined conic intervals do not bracket their original transverse roots");
    auto reversed = trim;
    std::swap(reversed.start, reversed.end);
    const auto reverse_hit = intersect_conic_quadric(rim, reversed, cylinder, {}, &error);
    require(reverse_hit &&
                reverse_hit->intersection.parameters ==
                    std::vector{hit->intersection.parameters[1], hit->intersection.parameters[0]},
            "Transverse roots changed when the native trim was reversed: " + error);
    ConicQuadricOptions limited;
    limited.max_visits = hit->visited - 1;
    const auto stopped = intersect_conic_quadric(rim, trim, cylinder, limited, &error);
    require(stopped && stopped->limited && stopped->intersection.parameters.empty(),
            "Expanded conic equation escaped the shared root budget");
  }
  {
    const Curve rational{0,CurveKind::RationalQuadratic,{-1,-2,0},{3,-6,0},{7,0,0},{2,3,2}};
    auto visit = [] {};
    require(detail::exact_rational_point(rational,.5,{3,-4,0},visit),
            "Original homogeneous equation lost an exact rational subtrim point");
    auto near = rational; near.origin.x = std::nextafter(-1.,0.);
    require(evaluate(near,.5) == Vec3{3,-4,0} && !detail::exact_rational_point(near,.5,{3,-4,0},visit),
            "Rational point identity trusted rounded Cartesian evaluation");
    RationalBSplineCurve source{2,{-3,-3,-3,1,1,1},{rational.origin,rational.u,rational.v},{2,3,2}};
    const auto native = *bspline_curve(source,&error);
    require(detail::exact_rational_point(native,-1,{3,-4,0},visit),
            "Stored NURBS point identity normalized the original native parameter");
    auto altered = source; altered.poles[0].x = near.origin.x;
    const auto perturbed = *bspline_curve(altered,&error);
    require(evaluate(perturbed,-1) == Vec3{3,-4,0} &&
            !detail::exact_rational_point(perturbed,-1,{3,-4,0},visit),
            "Stored NURBS point identity lost an original-coefficient remainder");
    require(!detail::exact_rational_point(native,-1,{3,-4,std::nextafter(0.,1.)},visit),
            "Rational point identity omitted its third coordinate");
    const auto unclamped = bspline_curve(
        {2, {0, 0, 1, 2, 3, 3, 4, 5},
         {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}}, {1, 2, 1, 3, 1}}, &error);
    require(unclamped && detail::exact_rational_point(*unclamped, 3, {3, 0, 0}, visit) &&
                !detail::exact_rational_point(*unclamped, 3, {4, 0, 0}, visit),
            "Exact endpoint identity did not use the last active nonempty knot span");
  }
  {
    Surface support; support.kind = SurfaceKind::Cylinder;
    support.u = {1,0,0}; support.v = {0,1,0}; support.w = {0,0,1};
    Curve rational{0,CurveKind::RationalQuadratic,{0,0,0},{1,0,0},{0,4,0},{2,3,2}};
    const auto represented = point_quadric_sign(evaluate(rational,.5),support);
    require(represented && *represented != 0,"Subtrim fixture did not exercise a rounded rational point");
    for (const auto &range : {std::pair{0.,.5},std::pair{.5,1.},std::pair{.5,0.},std::pair{1.,.5}}) {
      ConicQuadricOptions policy; policy.max_roots = 1;
      const auto hit = intersect_rational_quadratic_quadric(rational,{0,0,{},range.first,range.second},support,policy,&error);
      require(hit && hit->intersection.parameters == std::vector<double>{.5},
              "Rational subtrim endpoint lost its exact native parameter: "+error);
      policy.max_visits = hit->visited-1;
      const auto limited = intersect_rational_quadratic_quadric(rational,{0,0,{},range.first,range.second},support,policy,&error);
      require(limited && limited->limited && limited->intersection.parameters.empty(),
              "Rational subtrim endpoint proof escaped its work budget");
    }
    RationalBSplineCurve single{2,{-3,-3,-3,1,1,1},{{0,0,0},{1,0,0},{0,4,0}},{2,3,2}};
    RationalBSplineCurve multiple{2,{-3,-3,-3,1,1,6,6,6},
        {{0,0,0},{1,0,0},{0,4,0},{0,5,0},{0,6,0}},{2,3,2,2,2}};
    for (const auto &payload : {single,multiple}) {
      const auto native = *bspline_curve(payload,&error); const double last = payload.knots.back();
      for (const auto &range : {std::pair{-3.,-1.},std::pair{-1.,last},std::pair{-1.,-3.},std::pair{last,-1.}}) {
        SplineQuadricOptions policy; policy.max_roots = 1;
        const auto hit = intersect_bspline_quadric(native,{0,0,{},range.first,range.second},support,policy,&error);
        require(hit && hit->intersection.parameters == std::vector<double>{-1},
                "Stored NURBS subtrim endpoint was lost or normalized: "+error);
        policy.max_visits = hit->visited-1;
        const auto limited = intersect_bspline_quadric(native,{0,0,{},range.first,range.second},support,policy,&error);
        require(limited && limited->limited && limited->intersection.parameters.empty(),
                "Stored NURBS endpoint proof escaped aggregate work limits");
      }
      const auto excluded = intersect_bspline_quadric(native,{0,0,{},-.99,last},support,{},&error);
      require(excluded && excluded->intersection.state == EdgePlaneState::Separated,
              "Excluded subtrim endpoint became an interior root: "+error);
      auto perturbed = payload; perturbed.weights[1] = std::nextafter(3.,4.);
      const auto near = *bspline_curve(perturbed,&error);
      const auto no_snap = intersect_bspline_quadric(near,{0,0,{},-1,last},support,{},&error);
      require(no_snap && std::find(no_snap->intersection.parameters.begin(),no_snap->intersection.parameters.end(),-1) ==
              no_snap->intersection.parameters.end(),"Nearby spline endpoint was snapped onto the quadric");
      auto large = payload;
      for (auto &p : large.poles) p = p*512+Vec3{1e18,0,0};
      auto distant = support; distant.origin = {1e18,0,0};
      distant.u = {512,0,0}; distant.v = {0,512,0}; distant.w = {0,0,512};
      const auto huge = *bspline_curve(large,&error);
      const auto inaccurate = intersect_bspline_quadric(huge,{0,0,{},-1,last},distant,{},&error);
      require(inaccurate && inaccurate->intersection.state == EdgePlaneState::Uncertain &&
              inaccurate->intersection.parameters.empty(),"Exact subtrim parameter hid inaccurate world reconstruction");
      require(native.spline->knots == payload.knots && native.spline->poles == payload.poles &&
              native.spline->weights == payload.weights,"Subtrim proof changed stored NURBS geometry");
    }
    const auto specialized = intersect_quadratic_bspline_quadric(*bspline_curve(single,&error),
        {0,0,{},-1,1},support,{},&error);
    require(specialized && specialized->intersection.parameters == std::vector<double>{-1},
            "One-span NURBS entry point lost subtrim endpoint ownership: "+error);
    for (const RationalBSplineCurve &payload : {
        RationalBSplineCurve{1,{0,0,1,1},{{0,0,0},{2,0,0}},{1,1}},
        RationalBSplineCurve{3,{0,0,0,0,1,1,1,1},{{0,0,0},{.5,0,0},{1.5,0,0},{2,0,0}},{1,1,1,1}}}) {
      const auto native = *bspline_curve(payload,&error);
      for (const auto &range : {std::pair{0.,.5},std::pair{1.,.5}}) {
        const auto hit = intersect_bspline_quadric(native,{0,0,{},range.first,range.second},support,{},&error);
        require(hit && hit->intersection.parameters == std::vector<double>{.5},
                "Linear/cubic NURBS lost its interior-span trim endpoint: "+error);
      }
    }
  }
  {
    Surface unit; unit.kind = SurfaceKind::Cylinder;
    unit.u = {1,0,0}; unit.v = {0,1,0}; unit.w = {0,0,1};
    RationalBSplineCurve rational{2,{0,0,0,1,2,2,2},{{0,0,0},{1,0,0},{0,2,0},{0,3,0}},{1,3,2,1}};
    const auto curve = *bspline_curve(rational,&error);
    const auto point = evaluate(curve,1); const auto sign = point_quadric_sign(point,unit);
    require(sign && *sign != 0 && std::abs(point.x-.6) < 1e-15 && std::abs(point.y-.8) < 1e-15,
            "Simple-knot fixture did not exercise rounded Cartesian coordinates");
    SplineQuadricOptions policy; policy.max_roots = 1;
    const auto hit = intersect_bspline_quadric(curve,{0,0,{},0,2},unit,policy,&error);
    require(hit && hit->intersection.parameters == std::vector<double>{1},
            "Exact rational simple-knot crossing was lost: "+error);
    const auto reverse = intersect_bspline_quadric(curve,{0,0,{},2,0},unit,policy,&error);
    require(reverse && reverse->intersection.parameters == std::vector<double>{1},
            "Reversed rational knot crossing was duplicated or lost: "+error);
    auto altered = rational; altered.weights[1] = std::nextafter(3.,4.);
    const auto near_curve = *bspline_curve(altered,&error);
    const auto unproved = intersect_bspline_quadric(near_curve,{0,0,{},0,2},unit,{},&error);
    require(unproved && std::none_of(unproved->intersection.parameters.begin(),unproved->intersection.parameters.end(),
            [](double t) { return t == 1; }),
            "Near-surface simple knot was promoted to an exact root");
    auto large = rational;
    for (auto &p : large.poles) p = p*512+Vec3{1e18,0,0};
    auto target = unit; target.origin = {1e18,0,0}; target.u = {512,0,0}; target.v = {0,512,0}; target.w = {0,0,512};
    const auto large_curve = *bspline_curve(large,&error);
    const auto inaccurate = intersect_bspline_quadric(large_curve,{0,0,{},0,2},target,{},&error);
    require(inaccurate && inaccurate->intersection.state == EdgePlaneState::Uncertain &&
            inaccurate->intersection.parameters.empty(),"Exact knot parameter hid inaccurate world reconstruction");
    policy.max_visits = hit->visited-1;
    const auto limited = intersect_bspline_quadric(curve,{0,0,{},0,2},unit,policy,&error);
    require(limited && limited->limited && limited->intersection.parameters.empty(),
            "Exact knot algebra escaped the aggregate visit limit");
    RationalBSplineCurve cubic{3,{0,0,0,0,1,2,2,2,2},
        {{0,0,0},{.5,0,0},{1,0,0},{1.5,0,0},{2,0,0}},{1,1,1,1,1}};
    for (int multiplicity : {1,2}) {
      if (multiplicity == 2) {
        cubic.knots = {0,0,0,0,1,1,2,2,2,2};
        cubic.poles = {{0,0,0},{.25,0,0},{.75,0,0},{1.25,0,0},{1.75,0,0},{2,0,0}};
        cubic.weights = {1,1,1,1,1,1};
      }
      const auto cubic_curve = *bspline_curve(cubic,&error);
      const auto cubic_hit = intersect_bspline_quadric(cubic_curve,{0,0,{},0,2},unit,{},&error);
      require(cubic_hit && cubic_hit->intersection.parameters == std::vector<double>{1},
              "Partially repeated cubic knot lost exact crossing ownership: "+error);
    }
    require(curve.spline->knots == rational.knots && curve.spline->poles == rational.poles &&
            curve.spline->weights == rational.weights,"Exact knot proof changed stored curve data");
  }
  {
    Surface support; support.kind = SurfaceKind::Cylinder;
    support.u = {1.5,0,0}; support.v = {0,1,0}; support.w = {0,0,1};
    RationalBSplineCurve cubic{3,{0,0,0,0,1,1,1,1},
        {{-1.5,-2,0},{-.5,10,0},{.5,-10,0},{1.5,2,0}},{1,1,1,1}};
    const auto curve = *bspline_curve(cubic,&error);
    const auto six = intersect_bspline_quadric(curve,{0,0,{},0,1},support,{},&error);
    require(six && six->intersection.parameters.size() == 6,"Cubic NURBS lost six transverse crossings: "+error);
    for (double t : six->intersection.parameters) {
      const Vec3 p = evaluate(curve,t); const double r = p.x/1.5,r2 = r*r;
      require(std::abs(64*r2*r2*r2-96*r2*r2+37*r2-1) < 1e-10 &&
              std::abs(r2+p.y*p.y-1) < 1e-10,"Cubic roots disagree with independent sextic equation");
    }
    const auto reverse = intersect_bspline_quadric(curve,{0,0,{},1,0},support,{},&error);
    require(reverse && reverse->intersection.parameters.size() == 6,"Reversed cubic trim lost crossings");
    for (size_t i = 0; i < 6; ++i)
      require(reverse->intersection.parameters[i] == six->intersection.parameters[5-i],"Cubic root traversal order changed");
    auto split = cubic; split.knots = {0,0,0,0,.5,1,1,1,1};
    split.poles = {{-1.5,-2,0},{-1,4,0},{0,0,0},{1,-4,0},{1.5,2,0}}; split.weights = {1,1,1,1,1};
    const auto split_curve = *bspline_curve(split,&error);
    const auto split_hits = intersect_bspline_quadric(split_curve,{0,0,{},0,1},support,{},&error);
    require(split_hits && split_hits->intersection.parameters.size() == 6,"Simple-knot cubic spans lost crossings: "+error);
    for (size_t i = 0; i < 6; ++i)
      require(std::abs(split_hits->intersection.parameters[i]-six->intersection.parameters[i]) < 1e-12,
              "Cubic span extraction changed native geometry");
    auto weighted = cubic; weighted.weights = {1,1.125,1.125,1};
    const auto weighted_curve = *bspline_curve(weighted,&error);
    const auto weighted_hits = intersect_bspline_quadric(weighted_curve,{0,0,{},0,1},support,{},&error);
    require(weighted_hits && weighted_hits->intersection.parameters.size() == 6,"Weighted cubic NURBS lost crossings: "+error);
    for (double t : weighted_hits->intersection.parameters) {
      const auto p = evaluate(weighted_curve,t); require(std::abs(p.x*p.x/2.25+p.y*p.y-1) < 1e-10,"Cubic roots ignored weights");
    }
    auto spatial = cubic; for (size_t i = 0; i < 4; ++i) spatial.poles[i].z = .05*i;
    auto sphere = support; sphere.kind = SurfaceKind::Sphere;
    const auto spatial_curve = *bspline_curve(spatial,&error);
    const auto spatial_hits = intersect_bspline_quadric(spatial_curve,{0,0,{},0,1},sphere,{},&error);
    require(spatial_hits && spatial_hits->intersection.parameters.size() == 6,"Spatial cubic/Sphere crossings failed: "+error);
    for (double t : spatial_hits->intersection.parameters) {
      const auto p = evaluate(spatial_curve,t);
      require(std::abs(p.x*p.x/2.25+p.y*p.y+p.z*p.z-1) < 1e-10,"Cubic/Sphere ignored its third coordinate");
    }
    SplineQuadricOptions cap; cap.max_roots = 4;
    const auto limited = intersect_bspline_quadric(curve,{0,0,{},0,1},support,cap,&error);
    require(limited && limited->limited && limited->intersection.parameters.empty(),"Cubic root budget leaked partial output");
    auto native = cubic; native.knots = {-2.5,-2.5,-2.5,-2.5,3.5,3.5,3.5,3.5};
    const auto native_curve = *bspline_curve(native,&error);
    const auto native_hits = intersect_bspline_quadric(native_curve,{0,0,{},-2.5,3.5},support,{},&error);
    require(native_hits && native_hits->intersection.parameters.size() == 6,"Cubic native knot range lost crossings: "+error);
    for (size_t i = 0; i < 6; ++i)
      require(std::abs(native_hits->intersection.parameters[i]-(-2.5+6*six->intersection.parameters[i])) < 1e-12,
              "Cubic NURBS normalized original parameters");
    auto unit = support; unit.u = {1,0,0};
    RationalBSplineCurve knot{3,{0,0,0,0,1,1,1,2,2,2,2},
        {{0,0,0},{.25,0,0},{.75,0,0},{1,0,0},{1.25,0,0},{1.75,0,0},{2,0,0}},{1,1,1,1,1,1,1}};
    const auto knot_curve = *bspline_curve(knot,&error); cap = {}; cap.max_roots = 1;
    const auto joined = intersect_bspline_quadric(knot_curve,{0,0,{},0,2},unit,cap,&error);
    require(joined && joined->intersection.parameters == std::vector<double>{1},"Triple-knot cubic root was duplicated: "+error);
    RationalBSplineCurve linear{1,{2,2,7,7},{{-2,.5,0},{2,.5,0}},{1,2}};
    const auto linear_curve = *bspline_curve(linear,&error);
    const auto linear_hits = intersect_bspline_quadric(linear_curve,{0,0,{},2,7},unit,{},&error);
    require(linear_hits && linear_hits->intersection.parameters.size() == 2,"Degree-one rational NURBS lost crossings: "+error);
    for (double t : linear_hits->intersection.parameters) {
      const auto p = evaluate(linear_curve,t); require(std::abs(dot(p,p)-1) < 1e-10,"Linear NURBS rational mapping is incorrect");
    }
    require(curve.spline->poles == cubic.poles && curve.spline->knots == cubic.knots && curve.spline->weights == cubic.weights,
            "Cubic intersection rewrote stored NURBS data");
  }
  {
    Surface support; support.kind = SurfaceKind::Cylinder;
    support.u = {1,0,0}; support.v = {0,1,0}; support.w = {0,0,1};
    Curve q{0,CurveKind::RationalQuadratic,{-2,14,0},{0,-18,0},{2,14,0},{1,1,1}};
    const Edge domain{0,0,{},0,1};
    const auto four = intersect_rational_quadratic_quadric(q,domain,support,{},&error);
    require(four && four->intersection.parameters.size() == 4 && !four->limited,
            "Rational quadratic failed complete quartic-root isolation: "+error);
    for (double t : four->intersection.parameters) {
      const Vec3 p = evaluate(q,t);
      const double x2 = p.x*p.x;
      require(std::min(std::abs(x2-(15+std::sqrt(33.))/32),
                       std::abs(x2-(15-std::sqrt(33.))/32)) < 1e-11 && std::abs(dot(p,p)-1) < 1e-10,
              "Rational quadratic roots disagree with independent parabola/circle equation");
    }
    const auto reverse = intersect_rational_quadratic_quadric(q,{0,0,{},1,0},support,{},&error);
    require(reverse && reverse->intersection.parameters.size() == 4,"Descending rational trim lost crossings: "+error);
    for (size_t i = 0; i < 4; ++i)
      require(reverse->intersection.parameters[i] == four->intersection.parameters[3-i],
              "Rational quadratic changed native descending root order");
    const auto excluded = intersect_rational_quadratic_quadric(q,{0,0,{},0,.1},support,{},&error);
    require(excluded && excluded->intersection.state == EdgePlaneState::Separated,"Rational trim exclusion invented roots");
    auto huge = q;
    for (Vec3 *p : {&huge.origin,&huge.u,&huge.v}) *p = *p*1024+Vec3{1e18,0,0};
    auto huge_support = support; huge_support.origin = {1e18,0,0};
    huge_support.u = {1024,0,0}; huge_support.v = {0,1024,0}; huge_support.w = {0,0,1024};
    const auto collapsed = intersect_rational_quadratic_quadric(huge,domain,huge_support,{},&error);
    require(collapsed && collapsed->intersection.state == EdgePlaneState::Uncertain &&
            collapsed->intersection.parameters.empty(),"Rational roots with unrepresentable world precision were published");
    q.w.y = 1.125;
    const auto weighted = intersect_rational_quadratic_quadric(q,domain,support,{},&error);
    require(weighted && weighted->intersection.parameters.size() == 4,
            "Unequal positive weights lost rational crossings: "+error);
    for (double t : weighted->intersection.parameters) {
      const auto p = evaluate(q,t); require(std::abs(dot(p,p)-1) < 1e-10,"Rational root ignored stored weights");
    }
    for (const auto &range : {std::pair{2.,7.},std::pair{-3.25,-.875}}) {
      const auto [a,b] = range;
      RationalBSplineCurve payload{2,{a,a,a,b,b,b},{q.origin,q.u,q.v},{q.w.x,q.w.y,q.w.z}};
      const auto stored = bspline_curve(payload,&error); require(bool(stored),error);
      const auto hits = intersect_quadratic_bspline_quadric(*stored,{0,0,{},a,b},support,{},&error);
      require(hits && hits->intersection.parameters.size() == 4,"Stored quadratic NURBS lost native roots: "+error);
      for (size_t i = 0; i < 4; ++i) {
        const double t = hits->intersection.parameters[i]; const Vec3 p = evaluate(*stored,t);
        require(std::abs(t-(a+(b-a)*weighted->intersection.parameters[i])) < 1e-12 && std::abs(dot(p,p)-1) < 1e-10,
                "Stored NURBS intersection normalized parameters or changed geometry");
      }
      const auto reverse = intersect_quadratic_bspline_quadric(*stored,{0,0,{},b,a},support,{},&error);
      require(reverse && reverse->intersection.parameters.size() == 4,"Descending stored NURBS trim lost roots: "+error);
      for (size_t i = 0; i < 4; ++i)
        require(reverse->intersection.parameters[i] == hits->intersection.parameters[3-i],
                "Stored NURBS changed native descending order");
      const auto excluded = intersect_quadratic_bspline_quadric(*stored,{0,0,{},a,a+.1*(b-a)},support,{},&error);
      require(excluded && excluded->intersection.state == EdgePlaneState::Separated,"Stored NURBS subtrim invented roots");
      require(stored->spline->knots == payload.knots && stored->spline->poles == payload.poles &&
              stored->spline->weights == payload.weights,"Stored NURBS intersection rewrote its payload");
      ConicQuadricOptions cap; cap.max_visits = 1;
      const auto limited = intersect_quadratic_bspline_quadric(*stored,{0,0,{},a,b},support,cap,&error);
      require(limited && limited->limited && limited->intersection.parameters.empty(),"Stored NURBS work limit leaked roots");
    }
    RationalBSplineCurve endpoint_payload{2,{-2,-2,-2,4,4,4},{{1,0,0},{2,0,0},{3,0,0}},{1,1,1}};
    const auto pole_curve = *bspline_curve(endpoint_payload,&error);
    const auto pole_hit = intersect_quadratic_bspline_quadric(pole_curve,{0,0,{},-2,4},support,{},&error);
    require(pole_hit && pole_hit->intersection.parameters == std::vector<double>{-2},
            "Stored NURBS endpoint lost original knot parameter: "+error);
    RationalBSplineCurve unsupported{2,{0,0,0,.5,1,1,1},{{-2,1,0},{0,2,0},{1,-2,0},{2,1,0}},{1,1,1,1}};
    const auto multi = bspline_curve(unsupported,&error); require(bool(multi),error);
    require(!intersect_quadratic_bspline_quadric(*multi,{0,0,{},0,1},support,{},&error),
            "Unsupported multiple knot spans were silently truncated");
    {
      RationalBSplineCurve smooth{2,{0,0,0,1,2,2,2},{{-2,14,0},{-1,-2,0},{1,-2,0},{2,14,0}},{1,1,1,1}};
      const auto curve = *bspline_curve(smooth,&error);
      const auto hits = intersect_bspline_quadric(curve,{0,0,{},0,2},support,{},&error);
      require(hits && hits->intersection.parameters.size() == 4,
              "Simple-knot quadratic spans lost roots: "+error);
      for (size_t i = 0; i < 4; ++i)
        require(std::abs(hits->intersection.parameters[i]-2*four->intersection.parameters[i]) < 1e-12,
                "Span extraction changed the original quadratic geometry");
      RationalBSplineCurve nonuniform{2,{0,0,0,.75,3,3,3},
          {{-2,14,0},{-1.5,6,0},{.5,-10,0},{2,14,0}},{1,1,1,1}};
      const auto nonuniform_curve = *bspline_curve(nonuniform,&error);
      const auto nonuniform_hits = intersect_bspline_quadric(nonuniform_curve,{0,0,{},0,3},support,{},&error);
      require(nonuniform_hits && nonuniform_hits->intersection.parameters.size() == 4,
              "Nonuniform knot spans lost crossings: "+error);
      for (size_t i = 0; i < 4; ++i)
        require(std::abs(nonuniform_hits->intersection.parameters[i]-3*four->intersection.parameters[i]) < 1e-12,
                "Nonuniform span extraction changed native parameters");
      RationalBSplineCurve chain{2,{0,0,0,1,1,2,2,2},
          {{-2,14,0},{0,-18,.5},{2,14,1},{0,-18,1.5},{-2,14,2}},{1,1,1,1,1}};
      const auto stored = *bspline_curve(chain,&error);
      const auto eight = intersect_bspline_quadric(stored,{0,0,{},0,2},support,{},&error);
      require(eight && eight->intersection.parameters.size() == 8,
              "Multiple quadratic spans did not retain all eight crossings: "+error);
      for (size_t i = 0; i < 8; ++i) {
        const double t = eight->intersection.parameters[i]; const auto p = evaluate(stored,t);
        require(std::abs(t-((i/4)+four->intersection.parameters[i%4])) < 1e-12 &&
                std::abs(p.x*p.x+p.y*p.y-1) < 1e-10 && std::abs(p.z-t) < 1e-12,
                "Multi-span roots lost native parameters or 3D geometry");
      }
      auto sphere_support = support; sphere_support.kind = SurfaceKind::Sphere;
      const auto spatial = intersect_bspline_quadric(stored,{0,0,{},0,2},sphere_support,{},&error);
      require(spatial && spatial->intersection.parameters.size() == 4,"Multi-span Sphere query ignored 3D coordinates: "+error);
      for (double t : spatial->intersection.parameters) {
        const auto p = evaluate(stored,t); require(std::abs(dot(p,p)-1) < 1e-10,"Multi-span Sphere root is off support");
      }
      auto weighted_chain = chain; weighted_chain.weights = {1,1.125,1,1.125,1};
      const auto weighted_curve = *bspline_curve(weighted_chain,&error);
      const auto weighted_hits = intersect_bspline_quadric(weighted_curve,{0,0,{},0,2},support,{},&error);
      require(weighted_hits && weighted_hits->intersection.parameters.size() == 8,
              "Weighted multi-span NURBS lost crossings: "+error);
      for (size_t i = 0; i < 8; ++i)
        require(std::abs(weighted_hits->intersection.parameters[i]-((i/4)+weighted->intersection.parameters[i%4])) < 1e-12,
                "Weighted span extraction changed native rational geometry");
      const auto backwards = intersect_bspline_quadric(stored,{0,0,{},2,0},support,{},&error);
      require(backwards && backwards->intersection.parameters.size() == 8,"Descending multi-span trim lost roots");
      for (size_t i = 0; i < 8; ++i)
        require(backwards->intersection.parameters[i] == eight->intersection.parameters[7-i],
                "Multi-span native root order changed on reversal");
      const auto subset = intersect_bspline_quadric(stored,{0,0,{},0,1},support,{},&error);
      require(subset && subset->intersection.parameters.size() == 4,"Multi-span subtrim included excluded roots");
      SplineQuadricOptions cap; cap.max_roots = 4;
      auto limited = intersect_bspline_quadric(stored,{0,0,{},0,2},support,cap,&error);
      require(limited && limited->limited && limited->intersection.parameters.empty(),"Spline root quota reset per span");
      cap = {}; cap.max_spans = 1;
      limited = intersect_bspline_quadric(stored,{0,0,{},0,2},support,cap,&error);
      require(limited && limited->limited && limited->intersection.parameters.empty(),"Spline span quota leaked partial roots");
      cap = {}; cap.max_visits = eight->visited-1;
      limited = intersect_bspline_quadric(stored,{0,0,{},0,2},support,cap,&error);
      require(limited && limited->limited && limited->intersection.parameters.empty(),"Late spline work quota leaked roots");
      RationalBSplineCurve crossing{2,{0,0,0,1,1,2,2,2},{{0,0,0},{.5,0,0},{1,0,0},{1.5,0,0},{2,0,0}},{1,1,1,1,1}};
      auto knot_curve = *bspline_curve(crossing,&error); cap = {}; cap.max_roots = 1;
      const auto knot = intersect_bspline_quadric(knot_curve,{0,0,{},0,2},support,cap,&error);
      require(knot && knot->intersection.parameters == std::vector<double>{1},
              "Shared exact knot crossing was duplicated or lost: "+error);
      crossing.poles[3] = {.5,0,0}; crossing.poles[4] = {0,0,0};
      knot_curve = *bspline_curve(crossing,&error);
      const auto touch = intersect_bspline_quadric(knot_curve,{0,0,{},0,2},support,{},&error);
      require(touch && touch->intersection.state == EdgePlaneState::Uncertain && touch->intersection.parameters.empty(),
              "Opposite knot-side derivatives published a tangent contact");
      require(stored.spline->knots == chain.knots && stored.spline->poles == chain.poles &&
              stored.spline->weights == chain.weights,"Span extraction rewrote stored NURBS data");
    }
    RationalBSplineCurve huge_domain{2,{1e12,1e12,1e12,1e12+2.5,1e12+2.5,1e12+2.5},
        {q.origin,q.u,q.v},{1,1.125,1}};
    const auto huge_curve = *bspline_curve(huge_domain,&error);
    const auto unresolved = intersect_quadratic_bspline_quadric(huge_curve,{0,0,{},1e12,1e12+2.5},support,{},&error);
    require(unresolved && unresolved->intersection.state == EdgePlaneState::Uncertain &&
            unresolved->intersection.parameters.empty(),"Stored NURBS published unresolvable native parameter precision");
    support.kind = SurfaceKind::Sphere;
    for (Vec3 *p : {&q.origin,&q.u,&q.v}) p->z = .25*p->x+.125*p->y+.25;
    const auto spatial = intersect_rational_quadratic_quadric(q,domain,support,{},&error);
    require(spatial && spatial->intersection.parameters.size() == 4,"Spatial rational/Sphere crossings failed: "+error);
    for (double t : spatial->intersection.parameters) {
      const auto p = evaluate(q,t); require(std::abs(dot(p,p)-1) < 1e-10,"Rational/Sphere root ignored its third coordinate");
    }
    auto affine = [](Vec3 p) { return Vec3{2*p.x+p.y,p.y+.5*p.z,p.z+.25*p.x}; };
    auto transformed = q;
    for (Vec3 *p : {&transformed.origin,&transformed.u,&transformed.v}) *p = affine(*p)+Vec3{3,-2,4};
    auto target = support; target.origin = {3,-2,4};
    target.u = affine(support.u); target.v = affine(support.v); target.w = affine(support.w);
    const auto changed = intersect_rational_quadratic_quadric(transformed,domain,target,{},&error);
    require(changed && changed->intersection.parameters.size() == 4,"Affine rational/quadric lost native roots: "+error);
    for (size_t i = 0; i < 4; ++i)
      require(std::abs(changed->intersection.parameters[i]-spatial->intersection.parameters[i]) < 1e-12,
              "Affine transformation changed rational root parameters");
    Curve endpoint{0,CurveKind::RationalQuadratic,{1,0,0},{2,0,0},{3,0,0},{1,1,1}};
    const auto start = intersect_rational_quadratic_quadric(endpoint,domain,support,{},&error);
    require(start && start->intersection.parameters == std::vector<double>{0},"Rational pole endpoint zero was lost: "+error);
    std::swap(endpoint.origin,endpoint.v);
    const auto end = intersect_rational_quadratic_quadric(endpoint,domain,support,{},&error);
    require(end && end->intersection.parameters == std::vector<double>{1},"Rational pole endpoint one was lost: "+error);
    Curve tangent{0,CurveKind::RationalQuadratic,{-2,1,0},{0,1,0},{2,1,0},{1,1,1}};
    const auto contact = intersect_rational_quadratic_quadric(tangent,domain,support,{},&error);
    require(contact && contact->intersection.state == EdgePlaneState::Uncertain && contact->intersection.parameters.empty(),
            "Rational tangent contact was published as a crossing");
    ConicQuadricOptions cap; cap.max_visits = 1;
    auto limited = intersect_rational_quadratic_quadric(q,domain,support,cap,&error);
    require(limited && limited->limited && limited->intersection.parameters.empty(),"Rational visit cap leaked roots");
    cap = {}; cap.max_roots = 1;
    limited = intersect_rational_quadratic_quadric(q,domain,support,cap,&error);
    require(limited && limited->limited && limited->intersection.parameters.empty(),"Rational root cap leaked earlier roots");
    q.w.y = 0;
    require(!intersect_rational_quadratic_quadric(q,domain,support,{},&error),"Nonpositive rational weight accepted");
    require(!intersect_rational_quadratic_quadric(endpoint,{0,0,{},-.1,1},support,{},&error),"Invalid rational trim accepted");
  }
  {
    Surface support; support.kind = SurfaceKind::Cylinder;
    support.u = {1,0,0}; support.v = {0,1,0}; support.w = {0,0,1};
    Curve ellipse = circle; ellipse.u = {2,0,0}; ellipse.v = {0,.5,0};
    const auto hits = intersect_conic_quadric(ellipse,whole,support,{},&error);
    require(hits && hits->intersection.state == EdgePlaneState::Points &&
            hits->intersection.parameters.size() == 4 && hits->conic_brackets.size() == 4 &&
            hits->visited && !hits->limited,
            "Conic/Cylinder failed complete four-root isolation: "+error);
    const long double first_angle = std::acos(std::sqrt(1.L / 5));
    const long double long_pi = std::numbers::pi_v<long double>;
    const std::array angles{first_angle, long_pi - first_angle, long_pi + first_angle,
                            2 * long_pi - first_angle};
    for (size_t i = 0; i < angles.size(); ++i) {
      const double t = hits->intersection.parameters[i];
      const auto [lower, upper] = hits->conic_brackets[i];
      require(lower <= angles[i] && angles[i] <= upper && lower <= t && t <= upper &&
                  upper - lower < 1e-12 && (i == 0 || hits->conic_brackets[i - 1].upper < lower),
              "Conic/Cylinder root bracket lost the original angle or overlapped another root");
      const Vec3 p = evaluate(ellipse,t);
      require(std::abs(std::abs(p.x)-std::sqrt(.8)) < 1e-12 &&
              std::abs(std::abs(p.y)-std::sqrt(.2)) < 1e-12,
              "Conic/Cylinder roots disagree with independent ellipse equation");
    }
    const auto reverse = intersect_conic_quadric(ellipse,{0,0,{},2*pi,0},support,{},&error);
    require(reverse && reverse->intersection.parameters.size() == 4 && reverse->conic_brackets.size() == 4,
            "Reversed Conic/quadric trim lost roots: " + error);
    for (size_t i = 0; i < 4; ++i) {
      require(reverse->intersection.parameters[i] == hits->intersection.parameters[3 - i] &&
                  reverse->conic_brackets[i].lower == hits->conic_brackets[3 - i].lower &&
                  reverse->conic_brackets[i].upper == hits->conic_brackets[3 - i].upper,
              "Conic/quadric changed original descending root order");
    }
    const auto excluded = intersect_conic_quadric(ellipse,{0,0,{},.05,.15},support,{},&error);
    require(excluded && excluded->intersection.state == EdgePlaneState::Separated &&
            excluded->intersection.parameters.empty(),"Conic/quadric invented excluded trim roots");
    auto distant = ellipse; distant.origin.x = 4;
    const auto miss = intersect_conic_quadric(distant,whole,support,{},&error);
    require(miss && miss->intersection.state == EdgePlaneState::Separated,"Separated Conic/quadric invented crossings");
    support.kind = SurfaceKind::Sphere;
    ellipse.origin = {0,0,.3}; ellipse.u.z = .25; ellipse.v.z = .5;
    const auto spatial = intersect_conic_quadric(ellipse,whole,support,{},&error);
    require(spatial && spatial->intersection.parameters.size() == 4,
            "Conic/Sphere lost roots with nonconstant third coordinate: "+error);
    for (double t : spatial->intersection.parameters) {
      const Vec3 p = evaluate(ellipse,t);
      require(std::abs(dot(p,p)-1) < 1e-12,"Conic/Sphere ignored the third local coordinate");
    }
    const auto shear = [](Vec3 p) { return Vec3{-2*p.x+.5*p.y,1.5*p.y,p.z+.25*p.x}; };
    auto transformed = ellipse;
    transformed.origin = shear(ellipse.origin)+Vec3{3,-2,4};
    transformed.u = shear(ellipse.u); transformed.v = shear(ellipse.v);
    auto affine_support = support; affine_support.origin = {3,-2,4};
    affine_support.u = shear(support.u); affine_support.v = shear(support.v); affine_support.w = shear(support.w);
    const auto affine_hits = intersect_conic_quadric(transformed,whole,affine_support,{},&error);
    require(affine_hits && affine_hits->intersection.parameters.size() == 4,
            "Affine reflected/sheared Conic/quadric lost crossings: "+error);
    for (size_t i = 0; i < 4; ++i)
      require(std::abs(affine_hits->intersection.parameters[i]-spatial->intersection.parameters[i]) < 1e-13,
              "Affine transformation changed Conic/quadric native root ownership");
    for (Vec3 center : {Vec3{},Vec3{2,0,0}}) {
      auto contact = circle; contact.origin = center;
      const auto uncertain = intersect_conic_quadric(contact,whole,support,{},&error);
      require(uncertain && uncertain->intersection.state == EdgePlaneState::Uncertain &&
              uncertain->intersection.parameters.empty(),"Coincident/tangent Conic/quadric published topology");
    }
    Curve endpoint = circle; endpoint.origin = {1,1,0}; endpoint.u = {0,-1,0}; endpoint.v = {1,0,0};
    const auto endpoint_hit = intersect_conic_quadric(endpoint,{0,0,{},0,1},support,{},&error);
    require(endpoint_hit && endpoint_hit->intersection.state == EdgePlaneState::Points &&
            endpoint_hit->intersection.parameters == std::vector<double>{0} &&
            endpoint_hit->conic_brackets.size() == 1 && endpoint_hit->conic_brackets[0].lower == 0 &&
            endpoint_hit->conic_brackets[0].upper == 0,
            "Exact zero-parameter Conic endpoint was not retained: "+error);
    const auto endpoint_reverse = intersect_conic_quadric(endpoint,{0,0,{},1,0},support,{},&error);
    require(endpoint_reverse && endpoint_reverse->intersection.parameters == std::vector<double>{0},
            "Descending Conic endpoint lost its native parameter");
    ConicQuadricOptions endpoint_budget; endpoint_budget.max_visits = endpoint_hit->visited-1;
    const auto exhausted_endpoint = intersect_conic_quadric(endpoint,{0,0,{},0,1},support,endpoint_budget,&error);
    require(exhausted_endpoint && exhausted_endpoint->limited && exhausted_endpoint->intersection.parameters.empty(),
            "Exact Conic endpoint proof escaped its visit budget");
    auto shifted_endpoint = endpoint; shifted_endpoint.origin.x = std::nextafter(1.,2.);
    const auto near_endpoint = intersect_conic_quadric(shifted_endpoint,{0,0,{},0,1},support,{},&error);
    require(near_endpoint && std::none_of(near_endpoint->intersection.parameters.begin(),
            near_endpoint->intersection.parameters.end(),[](double t) { return t == 0; }),
            "Merely nearby Conic endpoint was snapped to zero");
    ConicQuadricOptions cap; cap.max_visits = 1;
    auto limited = intersect_conic_quadric(ellipse,whole,support,cap,&error);
    require(limited && limited->limited && limited->visited == 1 && limited->intersection.parameters.empty(),
            "Conic/quadric escaped visit budget or leaked earlier roots");
    cap = {}; cap.max_roots = 1;
    limited = intersect_conic_quadric(ellipse,whole,support,cap,&error);
    require(limited && limited->limited && limited->intersection.parameters.empty() &&
                limited->conic_brackets.empty(),
            "Conic/quadric root cap published its first crossing");
    require(!intersect_conic_quadric(ellipse,{0,0,{},0,4*pi},support,{},&error),
            "Conic/quadric accepted multiple angular turns");
  }
  const auto two = intersect_coplanar_conics(circle,whole,shifted,whole,plane,{},&error);
  require(two && two->state == EdgePlaneState::Points && two->roots.size() == 2,
          "Offset circles failed two-root isolation: "+error);
  const double d = length(shifted.origin), h = std::sqrt(1-d*d/4);
  const Vec3 center = shifted.origin*.5;
  const Vec3 perpendicular = Vec3{-.125,.5,0}/d;
  for (const auto &root : two->roots) {
    require(std::min(length(root.position-(center+perpendicular*h)),
                     length(root.position-(center-perpendicular*h))) < 1e-9 &&
            length(evaluate(circle,root.first)-evaluate(shifted,root.second)) < 1e-9,
            "Circle root disagrees with independent analytic intersection");
  }
  Curve wide = circle; wide.u = {2,0,0};
  Curve tall = circle; tall.v = {0,2,0};
  const auto four = intersect_coplanar_conics(wide,whole,tall,whole,plane,{},&error);
  require(four && four->state == EdgePlaneState::Points && four->roots.size() == 4,
          "Ellipses failed complete four-root isolation: "+error);
  for (const auto &root : four->roots)
    require(std::abs(std::abs(root.position.x)-std::sqrt(.8)) < 1e-9 &&
            std::abs(std::abs(root.position.y)-std::sqrt(.8)) < 1e-9 &&
            length(evaluate(wide,root.first)-evaluate(tall,root.second)) < 1e-9,
            "Four-root ellipse result disagrees with exact geometry");
  const auto swapped = intersect_coplanar_conics(tall,whole,wide,whole,plane,{},&error);
  require(swapped && swapped->roots.size() == 4,"Operand swap lost ellipse roots: "+error);
  for (const auto &root : swapped->roots)
    require(std::any_of(four->roots.begin(),four->roots.end(),[&](const auto &p) {
      return length(p.position-root.position) < 1e-9;
    }),"Operand swap changed ellipse intersection locations");
  const auto backwards = intersect_coplanar_conics(wide,{0,0,{},2*pi,0},tall,whole,plane,{},&error);
  require(backwards && backwards->roots.size() == 4,"Descending conic trim lost roots: "+error);
  for (size_t i = 0; i < four->roots.size(); ++i)
    require(backwards->roots[i].first == four->roots[3-i].first,
            "Descending conic trim changed native traversal order");
  auto miss = shifted; miss.origin = {3,.2,0};
  const auto outside = intersect_coplanar_conics(circle,whole,miss,whole,plane,{},&error);
  require(outside && outside->state == EdgePlaneState::Separated && outside->roots.empty(),
          "Separated circles invented roots: "+error);
  Curve enclosing = circle; enclosing.u = {2,0,0}; enclosing.v = {0,2,0};
  const auto nested = intersect_coplanar_conics(circle,whole,enclosing,whole,plane,{},&error);
  require(nested && nested->state == EdgePlaneState::Separated && nested->roots.empty(),
          "Nested ellipses invented support crossings: "+error);
  const auto clipped = intersect_coplanar_conics(wide,{0,0,{},.1,.5},tall,whole,plane,{},&error);
  require(clipped && clipped->state == EdgePlaneState::Separated && clipped->roots.empty(),
          "Excluded first-trim roots leaked into result: "+error);
  const auto other_clipped = intersect_coplanar_conics(wide,whole,tall,{0,0,{},.05,.15},plane,{},&error);
  require(other_clipped && other_clipped->state == EdgePlaneState::Separated && other_clipped->roots.empty(),
          "Excluded second-trim roots leaked into result: "+error);
  miss.origin = {0,2,0};
  const auto tangent = intersect_coplanar_conics(circle,whole,miss,whole,plane,{},&error);
  require(tangent && tangent->state == EdgePlaneState::Uncertain && tangent->roots.empty(),
          "Tangency was silently dropped or published as a transverse crossing");
  const auto coincident = intersect_coplanar_conics(circle,whole,circle,whole,plane,{},&error);
  require(coincident && coincident->state == EdgePlaneState::Uncertain && coincident->roots.empty(),
          "Coincident conics were mistaken for separation");
  ConicConicOptions cap; cap.max_visits = 1;
  auto limited = intersect_coplanar_conics(wide,whole,tall,whole,plane,cap,&error);
  require(limited && limited->state == EdgePlaneState::Uncertain && limited->roots.empty(),
          "Visit exhaustion published partial conic roots");
  cap = {}; cap.max_roots = 1;
  limited = intersect_coplanar_conics(wide,whole,tall,whole,plane,cap,&error);
  require(limited && limited->state == EdgePlaneState::Uncertain && limited->roots.empty(),
          "Root exhaustion published the first ellipse crossing");
  auto affine = [](Vec3 p) { return Vec3{-2*p.x+.5*p.y,1.5*p.y,.25*p.x}; };
  auto transform = [&](Curve c) { c.origin = affine(c.origin); c.u = affine(c.u); c.v = affine(c.v); return c; };
  Surface tilted = plane; tilted.u = affine(plane.u); tilted.v = affine(plane.v);
  const auto sheared = intersect_coplanar_conics(transform(wide),whole,transform(tall),whole,tilted,{},&error);
  require(sheared && sheared->state == EdgePlaneState::Points && sheared->roots.size() == 4,
          "Affine reflected/sheared ellipses lost roots: "+error);
  for (size_t i = 0; i < four->roots.size(); ++i)
    require(length(sheared->roots[i].position-affine(four->roots[i].position)) < 1e-9,
            "Affine conic frame changed native root branches");
  auto off_plane = circle; off_plane.origin.z = 1e-12;
  const auto unproved = intersect_coplanar_conics(circle,whole,off_plane,whole,plane,{},&error);
  require(unproved && unproved->state == EdgePlaneState::Uncertain && unproved->roots.empty(),
          "Near-plane incidence was snapped into a shared plane");
  require(!intersect_coplanar_conics(circle,{0,0,{},0,4*pi},shifted,whole,plane,{},&error),
          "Multiple-turn trim was accepted");
  require(!intersect_coplanar_conics(circle,whole,shifted,whole,Surface{}, {},&error),
          "Degenerate shared plane was accepted");
  Model model; plane.id = model.next_id++; model.surfaces.push_back(plane);
  Face first_face; first_face.id = model.next_id++; first_face.surface = plane.id;
  const std::vector<Vec3> corners{{-3,-3,0},{3,-3,0},{3,3,0},{-3,3,0}};
  Id first_vertex = 0, previous = 0;
  for (size_t i = 0; i < corners.size(); ++i) {
    require(append_curve(model,*line(corners[i],corners[(i+1)%4]),0,1,previous,
        i+1 == corners.size() ? first_vertex : 0,false,nullptr,&error),error);
    const Edge &e = model.edges.back();
    if (!first_vertex) first_vertex = e.vertices[0];
    previous = e.vertices[1]; first_face.outer.push_back({e.id,false});
  }
  model.faces.push_back(first_face);
  // Two paired incidences on coincident planar fixtures also exercise candidate
  // deduplication: the same curve pair must not generate its four roots twice.
  Face second_face = first_face; second_face.id = model.next_id++;
  model.faces.push_back(second_face);
  {
    auto fragments = [&](const Curve &base,const std::vector<std::pair<double,double>> &ranges,bool share) {
      std::vector<IntersectionEvent> endpoints;
      std::vector<IntersectionCurve> pieces;
      std::map<double,Id> phases;
      auto endpoint = [&](double t) {
        const double phase = std::remainder(t,2*pi);
        if (share && phases.contains(phase)) return phases.at(phase);
        const Id id = Id(endpoints.size()+1); phases.emplace(phase,id);
        endpoints.push_back({id,evaluate(base,t),{}}); return id;
      };
      for (const auto &[a,b] : ranges) {
        const Id first = endpoint(a),last = endpoint(b);
        const auto map = planar_parameter_curve(base,{0,0,{},a,b},plane,1e-9,&error); require(bool(map),error);
        pieces.push_back({Id(pieces.size()+1),base,a,b,first,last,
            {{first_face.id,false,std::make_shared<Curve>(*map)},
             {second_face.id,false,std::make_shared<Curve>(*map)}}});
      }
      const auto result = build_intersection_graph(model,endpoints,pieces,1e-9,&error);
      require(bool(result),"Identical elliptic fragment fixture failed: "+error); return *result;
    };
    for (const auto &base : {circle,wide}) for (const auto &ranges : {
        std::vector<std::pair<double,double>>{{.2,1},{1,1.8}},
        std::vector<std::pair<double,double>>{{.2,.8},{1.2,1.8}},
        std::vector<std::pair<double,double>>{{0,.8},{5.4,2*pi}},
        std::vector<std::pair<double,double>>{{0,pi},{pi,2*pi}}}) {
      const auto source = fragments(base,ranges,true); const auto input = encode(source.model,{});
      const auto found = discover_planar_conic_crossings(source);
      require(found.status == PlanarCutCrossings::Status::Resolved && found.events.empty() && found.compared_pairs == 1,
              "Disjoint or joined native elliptic fragments were treated as overlap: "+found.message);
      auto reverse = source; std::reverse(reverse.cuts.begin(),reverse.cuts.end());
      for (auto &e : reverse.model.edges)
        if (std::any_of(source.cuts.begin(),source.cuts.end(),[&](const auto &c) { return c.edge == e.id; })) {
          std::swap(e.start,e.end); std::swap(e.vertices[0],e.vertices[1]);
        }
      const auto backwards = discover_planar_conic_crossings(reverse);
      require(backwards.status == PlanarCutCrossings::Status::Resolved && backwards.events.empty(),
              "Reversed same-ellipse fragments changed native endpoint ownership: "+backwards.message);
      PlanarCutCrossingOptions budget; budget.max_junction_visits = found.junction_visits-1;
      const auto limited = discover_planar_conic_crossings(source,budget);
      require(limited.status == PlanarCutCrossings::Status::Limit && limited.events.empty(),
              "Finite elliptic trim proof escaped its aggregate work budget");
      if (ranges[0].second == pi) {
        const std::vector<IntersectionFaceRegionRequest> requests{{first_face.id},{second_face.id}};
        const auto regions = resolve_analytic_cut_faces(source,requests,{},&error);
        require(regions && regions->regions.faces.size() == 4 && regions->regions.offsets == std::vector<size_t>{0,2,4},
                "Two joined elliptic halves did not reconstruct both complete faces: "+error);
        const auto bytes = encode(regions->regions.model,{});
        const auto restored = decode(bytes.data(),bytes.size(),&error);
        require(restored && encode(restored->model,{}) == bytes,"Joined elliptic fragments failed native persistence");
      }
      require(encode(source.model,{}) == input,"Finite elliptic trim proof modified its source");
    }
    for (const auto &ranges : {
        std::vector<std::pair<double,double>>{{.2,1.2},{.8,1.8}},
        std::vector<std::pair<double,double>>{{.2,1.2},{2*pi+.8,2*pi+1.8}},
        std::vector<std::pair<double,double>>{{0,1.2},{2*pi-1e-12,2*pi}}}) {
      const auto source = fragments(circle,ranges,false);
      const auto overlap = discover_planar_conic_crossings(source);
      require(overlap.status == PlanarCutCrossings::Status::Unresolved && overlap.events.empty(),
              "Overlapping or unresolved nearby elliptic trims were skipped");
    }
    const auto unjoined = fragments(circle,{{.2,1},{1,1.8}},false);
    const auto contact = discover_planar_conic_crossings(unjoined);
    require(contact.status == PlanarCutCrossings::Status::Unresolved && contact.events.empty(),
            "Independent native endpoint vertices were welded through a shared ellipse");
    const auto quarter_turn = [&](IntersectionGraphResult graph, int sense) {
      IntersectionCut &cut = graph.cuts.back();
      Edge &trim = *std::ranges::find(graph.model.edges, cut.edge, &Edge::id);
      Curve &carrier = *std::ranges::find(graph.model.curves, trim.curve, &Curve::id);
      const Vec3 original_u = carrier.u;
      carrier.u = carrier.v;
      carrier.v = original_u * -sense;
      trim.start = (trim.start - pi / 2) * sense;
      trim.end = (trim.end - pi / 2) * sense;
      const auto map = planar_parameter_curve(carrier, trim, plane, 1e-9, &error);
      require(bool(map), error);
      for (IntersectionFaceArc &arc : cut.uses) {
        arc.use.parameter_curve = std::make_shared<const Curve>(*map);
      }
      return graph;
    };
    for (int sense : {-1, 1}) {
      const auto adjacent = quarter_turn(fragments(wide, {{0, pi / 2}, {pi / 2, pi}}, true),
                                         sense);
      const auto joined = discover_planar_conic_crossings(adjacent);
      require(joined.status == PlanarCutCrossings::Status::Resolved && joined.events.empty(),
              "Adjacent trims in different ellipse frames failed: " + joined.message);
      const auto independent = quarter_turn(
          fragments(wide, {{0, pi / 2}, {pi / 2, pi}}, false), sense);
      require(discover_planar_conic_crossings(independent).status ==
                  PlanarCutCrossings::Status::Unresolved,
              "Separate endpoint identities were welded through an ellipse frame change");
      const auto overlapping = quarter_turn(fragments(wide, {{0, pi}, {pi / 2, pi}}, true),
                                            sense);
      require(discover_planar_conic_crossings(overlapping).status ==
                  PlanarCutCrossings::Status::Unresolved,
              "Overlapping trims were ignored through an ellipse frame change");
    }
    auto near = fragments(circle,{{.2,.8},{1.2,1.8}},true);
    const Id changed = edge(near.model,near.cuts.back().edge)->curve;
    for (auto &c : near.model.curves) if (c.id == changed) c.u.x = std::nextafter(1.,2.);
    const auto unequal = discover_planar_conic_crossings(near);
    require(unequal.status == PlanarCutCrossings::Status::Unresolved && unequal.events.empty(),
            "One-ULP different ellipse frames used an identical-support trim proof");
  }
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  for (const Curve &c : {wide,tall}) {
    const Id id = Id(cuts.size()+1);
    events.push_back({id,evaluate(c,0),{}});
    const auto pc = planar_parameter_curve(c,whole,plane,1e-9,&error);
    require(bool(pc),"Planar elliptic map fixture failed: "+error);
    cuts.push_back({id,c,0,2*pi,id,id,
        {{first_face.id,false,std::make_shared<const Curve>(*pc)},
         {second_face.id,false,std::make_shared<const Curve>(*pc)}}});
  }
  const auto graph = build_intersection_graph(model,events,cuts,1e-9,&error);
  require(bool(graph),"Two-ellipse native graph fixture failed: "+error);
  const auto input_bytes = encode(graph->model,{});
  const auto junctions = discover_planar_conic_crossings(*graph);
  require(junctions.status == PlanarCutCrossings::Status::Resolved &&
          junctions.events.size() == 4 && junctions.compared_pairs == 1,
          "Planar elliptic graph crossing discovery failed: "+junctions.message);
  const auto partition = partition_intersection_graph(*graph,junctions.events,1e-9,&error);
  require(partition && partition->graph.cuts.size() == 10 && partition->graph.vertices.size() == 4,
          "Four elliptic junctions failed shared native partition: "+error);
  std::vector<Coedge> uses;
  for (const auto &cut : partition->graph.cuts)
    for (const auto &arc : cut.uses) if (arc.face == first_face.id) uses.push_back(arc.use);
  const auto regions = split_face_regions(partition->graph.model,first_face.id,uses,std::nullopt,{},&error);
  require(regions && regions->faces.size() == 6,
          "Two crossing ellipses did not reconstruct six planar regions: "+error);
  for (const Coedge &cut : uses) {
    std::vector<bool> directions;
    for (Id id : regions->faces) {
      const Face &f = *face(regions->model,id);
      for (const auto &use : f.outer) if (use.edge == cut.edge) directions.push_back(use.reversed);
      for (const auto &hole : f.holes)
        for (const auto &use : hole) if (use.edge == cut.edge) directions.push_back(use.reversed);
    }
    require(directions.size() == 2 && directions[0] != directions[1],
            "Elliptic fragments lost opposite neighbouring coedge uses");
  }
  const auto bytes = encode(regions->model,{});
  const auto reload = decode(bytes.data(),bytes.size(),&error);
  require(reload && encode(reload->model,{}) == bytes,
          "Elliptic junction regions failed native persistence: "+error);
  PlanarCutCrossingOptions graph_cap; graph_cap.max_events = 3;
  const auto event_limited = discover_planar_conic_crossings(*graph,graph_cap);
  require(event_limited.status == PlanarCutCrossings::Status::Limit && event_limited.events.empty(),
          "Fourth elliptic junction failure leaked three earlier events");
  graph_cap = {}; graph_cap.max_junction_visits = 8;
  const auto visit_limited = discover_planar_conic_crossings(*graph,graph_cap);
  require(visit_limited.status == PlanarCutCrossings::Status::Limit && visit_limited.events.empty(),
          "Elliptic root search escaped aggregate graph visit limits");
  auto reordered = *graph; std::reverse(reordered.cuts.begin(),reordered.cuts.end());
  const auto repeated = discover_planar_conic_crossings(reordered);
  require(repeated.status == PlanarCutCrossings::Status::Resolved && repeated.events.size() == 4,
          "Reordered elliptic graph lost junctions");
  for (size_t i = 0; i < junctions.events.size(); ++i)
    require(repeated.events[i].id == junctions.events[i].id &&
            repeated.events[i].position == junctions.events[i].position &&
            repeated.events[i].attachments[0].parameter == junctions.events[i].attachments[0].parameter &&
            repeated.events[i].attachments[1].parameter == junctions.events[i].attachments[1].parameter,
            "Elliptic junction identities depend on graph record order");
  auto overlapping_cuts = cuts;
  overlapping_cuts.push_back(cuts[0]); overlapping_cuts.back().id = 3;
  overlapping_cuts.back().first_event = overlapping_cuts.back().last_event = 3;
  auto overlapping_events = events;
  overlapping_events.push_back({3,evaluate(wide,0),{}});
  const auto overlapping_graph = build_intersection_graph(model,overlapping_events,overlapping_cuts,1e-9,&error);
  require(bool(overlapping_graph),"Later coincident ellipse fixture failed: "+error);
  const auto later_overlap = discover_planar_conic_crossings(*overlapping_graph);
  require(later_overlap.status == PlanarCutCrossings::Status::Unresolved &&
          later_overlap.events.empty() && later_overlap.compared_pairs == 2,
          "Later coincident elliptic cuts leaked four earlier junctions");
  auto mixed_cuts = cuts;
  auto mixed_events = events;
  const std::array<Curve,2> straight{
      Curve{0,CurveKind::Line,{.2,-3,0},{0,6,0}},
      Curve{0,CurveKind::Line,{-3,.3,0},{6,0,0}}};
  const std::array<std::array<size_t,2>,2> border_indices{{{{0,2}},{{3,1}}}};
  const std::array<std::array<double,2>,2> border_parameters{{{{3.2/6,2.8/6}},{{2.7/6,3.3/6}}}};
  for (size_t i = 0; i < straight.size(); ++i) {
    const Id first = Id(mixed_events.size()+1), last = first+1;
    for (int j = 0; j < 2; ++j)
      mixed_events.push_back({first+Id(j),evaluate(straight[i],j),
          {{first_face.outer[border_indices[i][j]].edge,border_parameters[i][j]}}});
    const auto pc = planar_parameter_curve(straight[i],{0,0,{},0,1},plane,1e-9,&error);
    require(bool(pc),error);
    mixed_cuts.push_back({Id(mixed_cuts.size()+1),straight[i],0,1,first,last,
        {{first_face.id,false,std::make_shared<const Curve>(*pc)},
         {second_face.id,false,std::make_shared<const Curve>(*pc)}}});
  }
  const auto mixed = build_intersection_graph(model,mixed_events,mixed_cuts,1e-9,&error);
  require(bool(mixed),"Mixed planar crossing fixture failed: "+error);
  const auto mixed_bytes = encode(mixed->model,{});
  const auto all = discover_planar_mixed_cut_crossings(*mixed);
  require(all.status == PlanarCutCrossings::Status::Resolved && all.events.size() == 13 &&
          all.compared_pairs == 6,"Mixed planar discovery lost an intersection kind: "+all.message);
  const auto all_partition = partition_intersection_graph(*mixed,all.events,1e-9,&error);
  require(all_partition && all_partition->graph.cuts.size() == 30,
          "Mixed planar crossings failed native partition: "+error);
  std::vector<Coedge> mixed_uses;
  for (const auto &cut : all_partition->graph.cuts)
    for (const auto &arc : cut.uses) if (arc.face == first_face.id) mixed_uses.push_back(arc.use);
  const auto mixed_regions = split_face_regions(all_partition->graph.model,first_face.id,
      mixed_uses,std::nullopt,{},&error);
  require(mixed_regions && mixed_regions->faces.size() == 16,
          "Two Lines and two ellipses did not reconstruct sixteen planar regions: "+error);
  for (const Coedge &cut : mixed_uses) {
    std::vector<bool> directions;
    for (Id id : mixed_regions->faces) {
      const Face &f = *face(mixed_regions->model,id);
      for (const auto &use : f.outer) if (use.edge == cut.edge) directions.push_back(use.reversed);
      for (const auto &hole : f.holes)
        for (const auto &use : hole) if (use.edge == cut.edge) directions.push_back(use.reversed);
    }
    require(directions.size() == 2 && directions[0] != directions[1],
            "Mixed planar fragments lost opposite region uses");
  }
  const auto mixed_saved = encode(mixed_regions->model,{});
  const auto mixed_loaded = decode(mixed_saved.data(),mixed_saved.size(),&error);
  require(mixed_loaded && encode(mixed_loaded->model,{}) == mixed_saved,
          "Mixed planar regions failed native persistence");
  graph_cap = {}; graph_cap.max_events = 13;
  require(discover_planar_mixed_cut_crossings(*mixed,graph_cap).status == PlanarCutCrossings::Status::Resolved,
          "Exact aggregate mixed event quota was rejected");
  graph_cap.max_events = 9;
  auto mixed_failure = discover_planar_mixed_cut_crossings(*mixed,graph_cap);
  require(mixed_failure.status == PlanarCutCrossings::Status::Limit && mixed_failure.events.empty(),
          "Later Conic stage leaked earlier Line and mixed crossings");
  graph_cap = {}; graph_cap.max_pairs = 5;
  mixed_failure = discover_planar_mixed_cut_crossings(*mixed,graph_cap);
  require(mixed_failure.status == PlanarCutCrossings::Status::Limit && mixed_failure.events.empty(),
          "Mixed candidate pair quota reset across intersection kinds");
  graph_cap = {}; graph_cap.max_junction_visits = 40;
  mixed_failure = discover_planar_mixed_cut_crossings(*mixed,graph_cap);
  require(mixed_failure.status == PlanarCutCrossings::Status::Limit && mixed_failure.events.empty(),
          "Mixed crossing work escaped the aggregate visit quota");
  auto mixed_reordered = *mixed; std::reverse(mixed_reordered.cuts.begin(),mixed_reordered.cuts.end());
  const auto mixed_repeated = discover_planar_mixed_cut_crossings(mixed_reordered);
  require(mixed_repeated.status == PlanarCutCrossings::Status::Resolved &&
          mixed_repeated.events.size() == all.events.size(),"Mixed crossing order changed results");
  for (size_t i = 0; i < all.events.size(); ++i)
    require(mixed_repeated.events[i].id == all.events[i].id &&
            mixed_repeated.events[i].position == all.events[i].position,
            "Mixed crossing event IDs depend on graph record order");
  require(encode(mixed->model,{}) == mixed_bytes,"Mixed crossing transaction mutated source");
  // A graph containing only elliptic cuts also uses the common coordinator.
  graph_cap = {}; graph_cap.max_events = 4;
  const auto conic_only = discover_planar_mixed_cut_crossings(*graph,graph_cap);
  require(conic_only.status == PlanarCutCrossings::Status::Resolved && conic_only.events.size() == 4,
          "Mixed coordinator failed a conic-only graph at its exact event quota");
  {
    // Adjacent cylinder charts can store two images of the same section
    // angle, separated by one period and ordinary addition roundoff.
    constexpr double first = 2.8415926535897933;
    constexpr double joint = 5.9831853071795864;
    constexpr double last = 9.1247779607693786;
    const std::array endpoints{IntersectionEvent{1, evaluate(circle, first), {}},
                               IntersectionEvent{2, evaluate(circle, joint), {}}};
    const auto uv = planar_parameter_curve(circle, {0, 0, {}, first, last}, plane, 1e-9);
    require(bool(uv), "Periodic section has no planar map");
    const auto map = std::make_shared<const Curve>(*uv);
    const std::vector<IntersectionCurveUse> uses{{first_face.id, false, map},
                                                 {second_face.id, false, map}};
    const auto check = [&](double end) {
      const std::array sections{IntersectionCurve{1, circle, first, joint, 1, 2, uses},
                                IntersectionCurve{2, circle, joint, end, 2, 1, uses}};
      const auto joined = build_intersection_graph(model, endpoints, sections, 1e-9, &error);
      require(bool(joined), "Periodic section fixture failed: " + error);
      return discover_planar_mixed_cut_crossings(*joined);
    };
    const auto rounded = check(last);
    require(rounded.status == PlanarCutCrossings::Status::Resolved && rounded.events.empty(),
            "Rounded periodic endpoint lost its original shared identity: " + rounded.message);
    require(check(last - 2.3e-14).status == PlanarCutCrossings::Status::Unresolved &&
                check(last + 2.3e-14).status == PlanarCutCrossings::Status::Unresolved,
            "A genuine periodic gap or interior overlap was accepted as roundoff");
  }
  auto empty_later_cuts = mixed_cuts;
  empty_later_cuts.erase(empty_later_cuts.begin(),empty_later_cuts.begin()+2);
  Curve isolated = circle; isolated.origin = {2,2,0}; isolated.u = {.2,0,0}; isolated.v = {0,.2,0};
  const auto isolated_map = planar_parameter_curve(isolated,whole,plane,1e-9,&error);
  require(bool(isolated_map),error);
  empty_later_cuts.push_back({5,isolated,0,2*pi,7,7,
      {{first_face.id,false,std::make_shared<const Curve>(*isolated_map)},
       {second_face.id,false,std::make_shared<const Curve>(*isolated_map)}}});
  auto empty_later_events = mixed_events;
  empty_later_events.push_back({7,evaluate(isolated,0),{}});
  const auto empty_later_graph = build_intersection_graph(model,empty_later_events,empty_later_cuts,1e-9,&error);
  require(bool(empty_later_graph),"Empty later-stage fixture failed: "+error);
  graph_cap = {}; graph_cap.max_events = 1;
  const auto empty_later = discover_planar_mixed_cut_crossings(*empty_later_graph,graph_cap);
  require(empty_later.status == PlanarCutCrossings::Status::Resolved && empty_later.events.size() == 1,
          "Full mixed event quota prevented proving later Line/Conic separation: "+empty_later.message);
  {
    // This reconstructed Line's ellipse root rounds to its final parameter.
    // The finite arc can still establish that there is no junction.
    const Curve rail{0, CurveKind::Line, {-.14555471773060358, -5.3580112929348385, 0},
                     {.35112344158839165, .93632917756904455, 0}};
    const Curve ellipse{0, CurveKind::Conic, {2.5, .87499999604832168, 0},
                        {1, 0, 0}, {0, 1.0000000000000011, 0}};
    const auto discover = [&](double lo, double hi) {
      std::vector<IntersectionEvent> ends;
      std::vector<IntersectionCurve> sections;
      const auto add = [&](const Curve &c, double start, double end) {
        const Id first = Id(ends.size() + 1);
        ends.push_back({first, evaluate(c, start), {}});
        ends.push_back({first + 1, evaluate(c, end), {}});
        const auto uv = planar_parameter_curve(c, {0, 0, {}, start, end}, plane, 1e-9);
        require(bool(uv), "Finite Line/Conic fixture has no planar map");
        auto map = std::make_shared<const Curve>(*uv);
        sections.push_back({Id(sections.size() + 1), c, start, end, first, first + 1,
                            {{first_face.id, false, map}, {second_face.id, false, map}}});
      };
      add(rail, 5.7223585692861114, 7.7225303253127713);
      add(ellipse, lo, hi);
      const auto bounded = build_intersection_graph(model, ends, sections, 1e-9, &error);
      require(bool(bounded), "Finite Line/Conic graph fixture failed: " + error);
      return discover_planar_line_conic_crossings(*bounded);
    };
    const auto separate = discover(4.2070284619379787, 2 * pi);
    require(separate.status == PlanarCutCrossings::Status::Resolved && separate.events.empty(),
            "An ellipse root outside the finite arc blocked a proven separation: " +
                separate.message);
    const auto contact = discover(0, 3);
    require(contact.status == PlanarCutCrossings::Status::Unresolved && contact.events.empty(),
            "An ellipse root near an independently owned Line endpoint was published");
  }
  auto mixed_overlap_cuts = mixed_cuts;
  mixed_overlap_cuts.push_back(cuts[0]); mixed_overlap_cuts.back().id = 5;
  mixed_overlap_cuts.back().first_event = mixed_overlap_cuts.back().last_event = 7;
  auto mixed_overlap_events = mixed_events;
  mixed_overlap_events.push_back({7,evaluate(wide,0),{}});
  const auto mixed_overlap_graph = build_intersection_graph(model,mixed_overlap_events,mixed_overlap_cuts,1e-9,&error);
  require(bool(mixed_overlap_graph),"Mixed later-overlap fixture failed: "+error);
  const auto mixed_overlap = discover_planar_mixed_cut_crossings(*mixed_overlap_graph);
  require(mixed_overlap.status == PlanarCutCrossings::Status::Unresolved && mixed_overlap.events.empty() &&
          mixed_overlap.compared_pairs > 1,
          "Unresolved mixed-stage junctions leaked an earlier Line/Line event");
  const std::vector<IntersectionFaceRegionRequest> complete_requests{{first_face.id},{second_face.id}};
  const auto resolved = resolve_analytic_cut_faces(*mixed,complete_requests,{},&error);
  require(resolved && resolved->regions.faces.size() == 32 && resolved->cuts.size() == 30 &&
          resolved->regions.offsets == std::vector<size_t>{0,16,32} &&
          resolved->source_faces == std::vector<Id>{first_face.id,second_face.id} &&
          resolved->junction_changes.vertices.size() == 13 && resolved->compared_pairs == 6,
          "Atomic analytic face pipeline lost regions or provenance: "+error);
  const auto resolved_bytes = encode(resolved->regions.model,{});
  const auto resolved_reload = decode(resolved_bytes.data(),resolved_bytes.size(),&error);
  require(resolved_reload && encode(resolved_reload->model,{}) == resolved_bytes,
          "Atomic analytic face pipeline failed native persistence");
  AnalyticCutFaceOptions fragment_cap; fragment_cap.max_fragments = 29;
  require(!resolve_analytic_cut_faces(*mixed,complete_requests,fragment_cap,&error),
          "Analytic face pipeline escaped its generated-fragment budget");
  require(!resolve_analytic_cut_faces(*mixed,
      std::vector<IntersectionFaceRegionRequest>{{first_face.id}}, {},&error),
          "Analytic face pipeline accepted an omitted opposite face");
  auto mismatched = complete_requests; mismatched[1].options.tolerance = 1e-8;
  require(!resolve_analytic_cut_faces(*mixed,mismatched,{},&error),
          "Analytic face pipeline mixed crossing and reconstruction tolerances");
  AnalyticCutFaceOptions combined_cap; combined_cap.crossings.max_events = 12;
  require(!resolve_analytic_cut_faces(*mixed,complete_requests,combined_cap,&error),
          "Analytic face pipeline returned partial faces after crossing exhaustion");
  require(encode(mixed->model,{}) == mixed_bytes,"Atomic analytic face pipeline mutated source");
  require(encode(graph->model,{}) == input_bytes,"Elliptic graph operations mutated source geometry");
  std::cout << "Native bounded conic intersection tests passed\n";
}
