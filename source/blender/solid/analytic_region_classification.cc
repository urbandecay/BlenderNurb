/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_face_regions.hh"
#include "SOL_uv_arrangement.hh"
#include "SOL_spline.hh"
#include "SOL_quadric.hh"
#include "exact_predicates.hh"
#include "analytic_classification_policy.hh"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
std::optional<std::vector<ClassifiedFaceRegion>> classify_separated_analytic_regions(
    const Model &source,std::span<const AnalyticFaceRegion> candidates,
    std::span<const AnalyticFaceRegion> opposite,BooleanOperand operand,
    AnalyticRegionClassificationOptions options,std::string *error) try
{
  const auto &t = options.tolerance;
  if (!detail::valid_analytic_classification_policy(candidates.size(),opposite.size(),operand,options))
    throw std::runtime_error("Invalid analytic whole-region classification policy");
  std::string message;
  if (!validate_source(source,&message)) throw std::runtime_error(message);
  std::map<Id,std::optional<SurfaceDomain>> domains;
  std::vector<Id> opposite_ids;
  for (const auto group : {candidates,opposite}) {
    std::set<Id> unique;
    for (const auto &request : group) {
      if (!face(source,request.face) || !unique.insert(request.face).second)
        throw std::runtime_error("Missing or repeated analytic classification face");
      const auto [it,inserted] = domains.emplace(request.face,request.domain);
      if (!inserted && (bool(it->second) != bool(request.domain) ||
          (request.domain && (it->second->min != request.domain->min || it->second->max != request.domain->max))))
        throw std::runtime_error("Conflicting charts for one analytic classification face");
    }
  }
  if (domains.size() > 4096) throw std::runtime_error("Analytic classification preparation budget exceeded");
  for (const auto &request : opposite) opposite_ids.push_back(request.face);
  if (!assemble_native_faces(source,opposite_ids,true,&message))
    throw std::runtime_error("Analytic classification opposite body is not closed: "+message);
  std::vector<std::vector<std::vector<Coedge>>> borders(domains.size());
  std::vector<FaceRegionRequest> preparation;
  std::vector<Id> ordered;
  std::map<Id,SurfaceBounds> bounds;
  std::map<Id,double> paddings;
  std::map<Id,std::optional<SurfaceDomain>> covers;
  size_t occurrences = 0, index = 0;
  for (const auto &[id,domain] : domains) {
    const Face &f = *face(source,id);
    const Surface &s = *surface(source,f.surface);
    if (s.kind != SurfaceKind::Plane && s.kind != SurfaceKind::Sphere && s.kind != SurfaceKind::Cylinder)
      throw std::runtime_error("Unsupported analytic region support");
    if (s.kind != SurfaceKind::Plane && !domain)
      throw std::runtime_error("Curved classification requires a regular chart");
    auto &loops = borders[index++]; loops.push_back(f.outer);
    loops.insert(loops.end(),f.holes.begin(),f.holes.end());
    SurfaceBounds box{{INFINITY,INFINITY,INFINITY},{-INFINITY,-INFINITY,-INFINITY}};
    double padding = t.distance;
    SurfaceDomain uv_cover{{INFINITY,INFINITY},{-INFINITY,-INFINITY}};
    for (const auto &loop : loops) for (const auto &use : loop) {
      if (++occurrences > 1048576) throw std::runtime_error("Analytic classification arc budget exceeded");
      const Edge &e = *edge(source,use.edge);
      padding = std::max(padding,use.parameter_tolerance);
      if (s.kind == SurfaceKind::Plane) {
        const auto b = bound_curve(*curve(source,e.curve),e.start,e.end);
        if (!b) throw std::runtime_error("Unbounded native classification border");
        for (int axis = 0; axis < 3; ++axis) {
          box.min[axis] = std::min(box.min[axis],b->min[axis]);
          box.max[axis] = std::max(box.max[axis],b->max[axis]);
        }
      }
      else {
        // A simple UV region whose complete borders lie in this convex chart
        // also has its bounded interior there. Never substitute spatial border
        // bounds for the curved surface's interior. Require chart clearance
        // rather than silently extending it by a numerical tolerance.
        if (!use.parameter_curve) throw std::runtime_error("Curved classification requires stored maps");
        const auto uv = bound_curve(*use.parameter_curve,e.start,e.end);
        if (!uv) throw std::runtime_error("Unbounded curved classification map");
        for (int axis = 0; axis < 2; ++axis) {
          if (uv->min[axis] < domain->min[axis] || uv->max[axis] > domain->max[axis])
            throw std::runtime_error("Curved classification border leaves its conservative chart");
          uv_cover.min[axis] = std::min(uv_cover.min[axis],uv->min[axis]);
          uv_cover.max[axis] = std::max(uv_cover.max[axis],uv->max[axis]);
        }
      }
    }
    if (s.kind != SurfaceKind::Plane) {
      // Under the checked simple, connected UV trim contract, the bounded
      // interior lies in the rectangle containing ALL complete border curves.
      // Bound the entire surface image of that rectangle, including bulges.
      for (int axis = 0; axis < 2; ++axis)
        if (!(uv_cover.min[axis] < uv_cover.max[axis]))
          throw std::runtime_error("Curved classification has a degenerate trim cover");
      const auto b = bound_surface(source,s.id,uv_cover);
      if (!b) throw std::runtime_error("Curved classification has no conservative surface bound");
      box = *b;
    }
    for (int axis = 0; axis < 3; ++axis) {
      box.min[axis] = std::nextafter(double((long double)box.min[axis]-padding),-INFINITY);
      box.max[axis] = std::nextafter(double((long double)box.max[axis]+padding),INFINITY);
      if (!std::isfinite(box.min[axis]) || !std::isfinite(box.max[axis]))
        throw std::runtime_error("Analytic classification bounds exceed numeric range");
    }
    bounds.emplace(id,box); paddings.emplace(id,padding);
    covers.emplace(id,s.kind == SurfaceKind::Plane ? std::nullopt : std::optional(uv_cover));
    ordered.push_back(id);
    FaceRegionOptions region; region.orientation = f.orientation;
    region.tolerance = t.distance; region.max_visits = options.max_region_visits;
    region.generate_witnesses = true;
    preparation.push_back({f.surface,loops,region,domain,true,id});
  }
  const auto prepared = build_face_regions_batch(source,preparation,&message);
  if (!prepared || prepared->witnesses.size() != ordered.size())
    throw std::runtime_error("Analytic classification trim/witness preparation: "+message);
  std::map<Id,Vec3> witnesses;
  for (size_t i = 0; i < ordered.size(); ++i) {
    if (prepared->offsets[i+1]-prepared->offsets[i] != 1)
      throw std::runtime_error("Analytic classification requires connected source regions");
    const auto point = prepared->witnesses[i].position;
    const auto &box = bounds.at(ordered[i]);
    for (int axis = 0; axis < 3; ++axis)
      if (!std::isfinite(point[axis]) || point[axis] < box.min[axis] || point[axis] > box.max[axis])
        throw std::runtime_error("Analytic classification witness lies outside its bound");
    witnesses.emplace(ordered[i],point);
  }
  std::map<Id,UVTrimClassifier> trims;
  for (const auto &[id,domain] : covers) {
    if (!domain) continue;
    const auto &f = *face(source,id);
    std::vector<UVArc> arcs;
    std::vector<std::vector<UVArcUse>> loops;
    std::map<Id,UVVertex> vertices;
    auto add_loop = [&](const std::vector<Coedge> &loop) {
      loops.emplace_back();
      for (const auto &use : loop) {
        const auto &e = *edge(source,use.edge);
        const Id arc_id = arcs.size()+1;
        arcs.push_back({arc_id,*use.parameter_curve,e.start,e.end,e.vertices[0],e.vertices[1]});
        loops.back().push_back({arc_id,use.reversed});
        for (int end = 0; end < 2; ++end) {
          const auto p = evaluate(*use.parameter_curve,end ? e.end : e.start);
          vertices.emplace(e.vertices[end],UVVertex{e.vertices[end],{p.x,p.y}});
        }
      }
    };
    add_loop(f.outer);
    for (const auto &hole : f.holes) add_loop(hole);
    std::vector<UVVertex> points;
    for (const auto &[key,point] : vertices) points.push_back(point);
    const auto trim = prepare_uv_trim_classifier(points,arcs,loops,t.distance,&message);
    if (!trim) throw std::runtime_error("Analytic classification trim cover preparation: "+message);
    trims.emplace(id,*trim);
  }
  size_t trim_visits = 0;
  size_t halfspace_visits = 0;
  auto visit_halfspace = [&]() {
    if (halfspace_visits == options.max_halfspace_visits)
      throw std::runtime_error("Analytic classification halfspace predicate budget exceeded");
    ++halfspace_visits;
  };
  // A linear plane equation attains its extrema at box corners. Requiring
  // ALL eight exact signs to agree and be nonzero excludes the entire padded
  // box, hence every surface point inside it, from the unbounded plane.
  auto box_clear_of_plane = [&](const SurfaceBounds &box,Id id) {
    if (!options.use_plane_bounds) return false;
    const auto &plane = *surface(source,face(source,id)->surface);
    if (plane.kind != SurfaceKind::Plane) return false;
    int side = 0;
    for (int corner = 0; corner < 8; ++corner) {
      Curve point; point.kind = CurveKind::Line;
      for (int axis = 0; axis < 3; ++axis)
        point.origin[axis] = corner & (1 << axis) ? box.max[axis] : box.min[axis];
      visit_halfspace();
      const auto sign = detail::exact::line_plane_sign(plane,point,0);
      if (!sign || !*sign || (side && side != *sign)) return false;
      side = *sign;
    }
    return true;
  };
  size_t quadric_visits = 0;
  auto box_clear_of_quadric = [&](const SurfaceBounds &box,Id id) {
    if (!options.use_quadric_bounds) return false;
    const auto &s = *surface(source,face(source,id)->surface);
    if (s.kind != SurfaceKind::Sphere && s.kind != SurfaceKind::Cylinder) return false;
    // Affine balls and solid cylinders are convex. Strictly interior corners
    // imply a strictly interior convex hull, excluding the entire support
    // boundary. Outside corners do NOT imply outside material.
    bool inside = true;
    for (int corner = 0; corner < 8; ++corner) {
      Vec3 point;
      for (int axis = 0; axis < 3; ++axis)
        point[axis] = corner & (1 << axis) ? box.max[axis] : box.min[axis];
      if (quadric_visits == options.max_quadric_visits)
        throw std::runtime_error("Analytic classification quadric predicate budget exceeded");
      ++quadric_visits;
      const auto sign = point_quadric_sign(point,s);
      if (!sign || *sign != -1) { inside = false; break; }
    }
    if (inside) return true;
    // Charge the fixed maximum corner work even if the lower bound stops early.
    if (options.max_quadric_visits-quadric_visits < 8)
      throw std::runtime_error("Analytic classification quadric predicate budget exceeded");
    quadric_visits += 8;
    const auto outside = box_outside_quadric(box,s);
    return outside && *outside;
  };
  // Certify an affine plane equation over the candidate's native UV region.
  // Native straight endpoints or positive-weight control hulls exclude complete
  // borders. The nonconstant affine equation then excludes the open UV interior.
  auto one_sided_interior = [&](Id id,Id opposing_id) {
    const auto &f = *face(source,id);
    const auto &s = *surface(source,f.surface);
    const auto &plane = *surface(source,face(source,opposing_id)->surface);
    if (plane.kind != SurfaceKind::Plane ||
        (s.kind != SurfaceKind::Plane && s.kind != SurfaceKind::Cylinder)) return false;
    if (s.kind == SurfaceKind::Plane) {
      auto straight = [&](const std::vector<Coedge> &loop) {
        return std::all_of(loop.begin(),loop.end(),[&](const Coedge &use) {
          return curve(source,edge(source,use.edge)->curve)->kind == CurveKind::Line;
        });
      };
      bool all_lines = straight(f.outer);
      for (const auto &hole : f.holes) all_lines &= straight(hole);
      if (all_lines) {
        // Use ORIGINAL spatial lines, including untouched faces without maps.
        // A projected/reconstructed UV endpoint is not an exact world endpoint.
        int side = 0;
        auto clear = [&](const std::vector<Coedge> &loop) {
          for (const auto &use : loop) {
            const auto &e = *edge(source,use.edge);
            const auto &c = *curve(source,e.curve);
            for (double parameter : {e.start,e.end}) {
              visit_halfspace();
              const auto on_support = detail::exact::line_plane_sign(s,c,parameter);
              if (!on_support || *on_support) return false;
              visit_halfspace();
              const auto value = detail::exact::line_plane_sign(plane,c,parameter);
              if (!value || (side && *value && side != *value)) return false;
              if (*value) side = *value;
            }
          }
          return true;
        };
        if (!clear(f.outer)) return false;
        for (const auto &hole : f.holes) if (!clear(hole)) return false;
        return side != 0;
      }
    }
    auto coefficient = [&](Vec3 origin,Vec3 direction,double parameter) {
      visit_halfspace();
      Curve line; line.kind = CurveKind::Line; line.origin = origin; line.u = direction;
      return detail::exact::line_plane_value(plane,line,parameter);
    };
    const auto constant = coefficient(s.origin,{},0);
    const auto u = coefficient(plane.origin,s.u,1);
    const auto v = coefficient(plane.origin,s.v,1);
    if (!constant || !u || !v) return false;
    auto first = *u, second = *v;
    if (s.kind == SurfaceKind::Cylinder) {
      // The angular terms vanish only for exact radial-plane orthogonality.
      // Otherwise the plane equation is trigonometric, outside this proof.
      if (u->back() != 0 || v->back() != 0) return false;
      const auto height = coefficient(plane.origin,s.w,1);
      if (!height) return false;
      first = {0}; second = *height;
    }
    if (first.back() == 0 && second.back() == 0) return false;
    int side = 0;
    auto accept_value = [&](const detail::exact::Expansion &value) {
      const int sign = value.back() > 0 ? 1 : value.back() < 0 ? -1 : 0;
      if (side && sign && side != sign) return false;
      if (sign) side = sign;
      return true;
    };
    auto accept_control = [&](Vec3 point) {
      visit_halfspace();
      auto value = *constant;
      return detail::exact::accumulate_scaled(value,first,point.x) &&
             detail::exact::accumulate_scaled(value,second,point.y) && accept_value(value);
    };
    auto loop_clear = [&](const std::vector<Coedge> &loop) {
      for (const auto &use : loop) {
        if (!use.parameter_curve) return false;
        const auto &uv = *use.parameter_curve;
        const auto &e = *edge(source,use.edge);
        if (uv.kind == CurveKind::Conic) {
          using detail::exact::Expansion;
          // cos(t),sin(t) both lie in [-1,1]. The four corners of this
          // coefficient rectangle contain the COMPLETE native conic support,
          // including any trimmed interval. Work in exact scalar expansions;
          // do not round origin +/- axes into replacement control points.
          std::array<Expansion,3> coefficients{*constant,Expansion{0},Expansion{0}};
          const std::array<Vec3,3> vectors{uv.origin,uv.u,uv.v};
          for (size_t i = 0; i < coefficients.size(); ++i) {
            visit_halfspace();
            if (!detail::exact::accumulate_scaled(coefficients[i],first,vectors[i].x) ||
                !detail::exact::accumulate_scaled(coefficients[i],second,vectors[i].y)) return false;
          }
          for (double cosine : {-1.,1.}) for (double sine : {-1.,1.}) {
            visit_halfspace();
            auto value = coefficients[0];
            if (!detail::exact::accumulate_scaled(value,coefficients[1],cosine) ||
                !detail::exact::accumulate_scaled(value,coefficients[2],sine) ||
                !accept_value(value)) return false;
          }
          continue;
        }
        if (uv.kind == CurveKind::Cubic) {
          using detail::exact::Expansion;
          // Exact scalar power coefficients of the plane equation composed
          // with the native UV polynomial; no rounded control points are made.
          std::array<Expansion,4> polynomial{*constant,Expansion{0},Expansion{0},Expansion{0}};
          const std::array<Vec3,4> vectors{uv.origin,uv.u,uv.v,uv.w};
          for (size_t i = 0; i < polynomial.size(); ++i) {
            visit_halfspace();
            if (!detail::exact::accumulate_scaled(polynomial[i],first,vectors[i].x) ||
                !detail::exact::accumulate_scaled(polynomial[i],second,vectors[i].y)) return false;
          }
          const auto controls = detail::exact::cubic_bernstein_ordinates(polynomial,e.start,e.end);
          if (!controls) return false;
          for (const auto &control : *controls) {
            visit_halfspace();
            if (!accept_value(control)) return false;
          }
          continue;
        }
        if (uv.kind == CurveKind::BSpline) {
          if (!uv.spline) return false;
          const auto domain = spline_domain(*uv.spline);
          if (!domain || std::min(e.start,e.end) < domain->min ||
              std::max(e.start,e.end) > domain->max) return false;
          // Using every original pole is conservative for a trimmed spline;
          // no rounded Bezier extraction or sampled replacement is needed.
          for (const auto &point : uv.spline->poles) if (!accept_control(point)) return false;
          continue;
        }
        if (uv.kind == CurveKind::RationalQuadratic) {
          if (std::min(e.start,e.end) < 0 || std::max(e.start,e.end) > 1 ||
              !(uv.w.x > 0 && uv.w.y > 0 && uv.w.z > 0)) return false;
          for (const auto &point : {uv.origin,uv.u,uv.v}) if (!accept_control(point)) return false;
          continue;
        }
        if (uv.kind != CurveKind::Line) return false;
        for (double parameter : {e.start,e.end}) {
          visit_halfspace();
          auto value = *constant;
          detail::exact::Expansion delta{0};
          if (!detail::exact::accumulate_scaled(value,first,uv.origin.x) ||
              !detail::exact::accumulate_scaled(value,second,uv.origin.y)) return false;
          if (!detail::exact::accumulate_scaled(delta,first,uv.u.x) ||
              !detail::exact::accumulate_scaled(delta,second,uv.u.y) ||
              !detail::exact::accumulate_scaled(value,delta,parameter)) return false;
          if (!accept_value(value)) return false;
        }
      }
      return true;
    };
    if (!loop_clear(f.outer)) return false;
    for (const auto &hole : f.holes) if (!loop_clear(hole)) return false;
    return side != 0;
  };
  // A bounded planar region lies in the convex hull of its complete border.
  // Closed balls/solid cylinders are convex. If that hull is inside, its open
  // planar interior is STRICTLY inside: a positive-semidefinite quadric cannot
  // attain its maximum at an interior planar point unless constant on the
  // entire plane. A nonsingular sphere/cylinder has no 2D planar nullspace.
  auto planar_in_closed_quadric = [&](Id id,Id opposing_id) {
    const auto &f = *face(source,id);
    if (surface(source,f.surface)->kind != SurfaceKind::Plane) return false;
    const auto &s = *surface(source,face(source,opposing_id)->surface);
    if (s.kind != SurfaceKind::Sphere && s.kind != SurfaceKind::Cylinder) return false;
    auto loop_inside = [&](const std::vector<Coedge> &loop) {
      for (const auto &use : loop) {
        const auto &e = *edge(source,use.edge);
        const auto &c = *curve(source,e.curve);
        if (c.kind != CurveKind::Line && c.kind != CurveKind::Conic) return false;
        const size_t cost = c.kind == CurveKind::Line ? 2 : 16;
        if (cost > options.max_quadric_visits-quadric_visits)
          throw std::runtime_error("Analytic classification quadric predicate budget exceeded");
        quadric_visits += cost;
        const auto inside = curve_in_closed_quadric(c,e,s);
        if (!inside || !*inside) return false;
      }
      return true;
    };
    if (!loop_inside(f.outer)) return false;
    for (const auto &hole : f.holes) if (!loop_inside(hole)) return false;
    return true;
  };
  // On a Cylinder, F(u,v)=C+A*cos(u)+B*sin(u)+D*v. If D is
  // exactly nonzero, F has no stationary interior point in a regular chart.
  // Complete one-sided spatial borders therefore exclude the OPEN interior
  // from the plane, including oblique planes and nonlinear parameter maps.
  auto curved_plane_interior = [&](Id id,Id other) {
    const auto &f = *face(source,id); const auto &s = *surface(source,f.surface);
    const auto &plane = *surface(source,face(source,other)->surface);
    if ((s.kind != SurfaceKind::Cylinder && s.kind != SurfaceKind::Sphere) ||
        plane.kind != SurfaceKind::Plane) return false;
    auto coefficient = [&](Vec3 origin,Vec3 direction,double parameter) {
      visit_halfspace(); Curve line; line.origin = origin; line.u = direction;
      return detail::exact::line_plane_value(plane,line,parameter);
    };
    if (s.kind == SurfaceKind::Cylinder) {
      const auto axial = coefficient(plane.origin,s.w,1);
      if (!axial || axial->back() == 0) return false;
    }
    int side = 0;
    auto accept = [&](const detail::exact::Expansion &value) {
      const int sign = value.back() > 0 ? 1 : value.back() < 0 ? -1 : 0;
      if (side && sign && side != sign) return false;
      if (sign) side = sign;
      return true;
    };
    auto point = [&](Vec3 p) {
      const auto value = coefficient(p,{},0); return value && accept(*value);
    };
    auto clear = [&](const std::vector<Coedge> &loop) {
      for (const auto &use : loop) {
        const auto &e = *edge(source,use.edge); const auto &c = *curve(source,e.curve);
        if (c.kind == CurveKind::Line) {
          for (double t : {e.start,e.end}) {
            const auto value = coefficient(c.origin,c.u,t);
            if (!value || !accept(*value)) return false;
          }
        }
        else if (c.kind == CurveKind::Conic) {
          // A^2+B^2 retains the correlation lost by independent sin/cos
          // rectangle bounds. Tangency is weak boundary contact only.
          for (int i = 0; i < 16; ++i) visit_halfspace();
          const auto support_side = conic_plane_support_side(c,plane);
          if (!support_side) return false;
          if (*support_side) {
            if (!accept(detail::exact::Expansion{static_cast<long double>(*support_side)})) return false;
            continue;
          }
          const auto constant = coefficient(c.origin,{},0),
                     u = coefficient(plane.origin,c.u,1), v = coefficient(plane.origin,c.v,1);
          if (!constant || !u || !v) return false;
          // Certified sign strips, using 1 < pi/2 and 3 < pi. Outside
          // these strips keep the full [-1,1] range; no rounded trig values.
          const double lo = std::min(e.start,e.end), hi = std::max(e.start,e.end);
          const std::array<double,2> cosine{lo >= -1 && hi <= 1 ? 0. : -1.,1.};
          const std::array<double,2> sine{lo >= 0 && hi <= 3 ? 0. : -1.,
                                        lo >= -3 && hi <= 0 ? 0. : 1.};
          for (int corner = 0; corner < 4; ++corner) {
            visit_halfspace(); auto value = *constant;
            if (!detail::exact::accumulate_scaled(value,*u,cosine[corner & 1]) ||
                !detail::exact::accumulate_scaled(value,*v,sine[(corner >> 1) & 1]) || !accept(value)) return false;
          }
        }
        else if (c.kind == CurveKind::Cubic) {
          using detail::exact::Expansion;
          std::array<Expansion,4> polynomial;
          const std::array<Vec3,4> vectors{c.origin,c.u,c.v,c.w};
          for (int i = 0; i < 4; ++i) {
            const auto value = i == 0 ? coefficient(vectors[i],{},0) :
                                       coefficient(plane.origin,vectors[i],1);
            if (!value) return false;
            polynomial[i] = *value;
          }
          const auto controls = detail::exact::cubic_bernstein_ordinates(polynomial,e.start,e.end);
          if (!controls) return false;
          for (const auto &control : *controls) {
            visit_halfspace(); if (!accept(control)) return false;
          }
        }
        else if (c.kind == CurveKind::BSpline) {
          if (!c.spline) return false;
          const auto domain = spline_domain(*c.spline);
          if (!domain || std::min(e.start,e.end) < domain->min || std::max(e.start,e.end) > domain->max)
            return false;
          for (Vec3 p : c.spline->poles) if (!point(p)) return false;
        }
        else if (c.kind == CurveKind::RationalQuadratic) {
          if (std::min(e.start,e.end) < 0 || std::max(e.start,e.end) > 1 ||
              !(c.w.x > 0 && c.w.y > 0 && c.w.z > 0)) return false;
          for (Vec3 p : {c.origin,c.u,c.v}) if (!point(p)) return false;
        }
        else return false;
      }
      return true;
    };
    if (!clear(f.outer)) return false;
    for (const auto &hole : f.holes) if (!clear(hole)) return false;
    if (!side) return false;
    if (s.kind == SurfaceKind::Sphere) {
      // Charge the fixed bounded algebraic comparisons as well as border work.
      for (int i = 0; i < 48; ++i) visit_halfspace();
      const auto safe = sphere_plane_extrema_on_side_or_outside_box(bounds.at(id),s,plane,side);
      return safe && *safe;
    }
    return true;
  };
  struct StraightBorder {
    std::set<Id> edges, vertices;
  };
  std::map<Id,std::optional<StraightBorder>> straight_borders;
  auto straight_border = [&](Id id) -> const std::optional<StraightBorder> & {
    if (straight_borders.contains(id)) return straight_borders.at(id);
    const auto &f = *face(source,id); const auto &s = *surface(source,f.surface);
    StraightBorder border;
    auto loop = [&](const std::vector<Coedge> &uses) {
      for (const auto &use : uses) {
        const auto &e = *edge(source,use.edge); const auto &c = *curve(source,e.curve);
        if (c.kind != CurveKind::Line) return false;
        for (int end = 0; end < 2; ++end) {
          const double parameter = end ? e.end : e.start;
          visit_halfspace();
          const auto on_support = detail::exact::line_plane_sign(s,c,parameter);
          if (!on_support || *on_support) return false;
          const auto point = vertex(source,e.vertices[end])->position;
          for (int axis = 0; axis < 3; ++axis) {
            visit_halfspace();
            const auto exact = detail::exact::product_sum_sign(
                {{c.origin[axis]},{c.u[axis],parameter},{-point[axis]}});
            if (!exact || *exact) return false;
          }
          border.vertices.insert(e.vertices[end]);
        }
        border.edges.insert(e.id);
      }
      return true;
    };
    bool valid = s.kind == SurfaceKind::Plane && loop(f.outer);
    for (const auto &hole : f.holes) if (valid) valid = loop(hole);
    return straight_borders.emplace(id,valid ? std::optional(std::move(border)) : std::nullopt).first->second;
  };
  // The OTHER open polygon is strictly on one side of the candidate plane.
  // Every remaining contact must be a shared native candidate boundary entity.
  // Thus even a nonconvex candidate that straddles the other's infinite plane
  // has no OPEN material intersection with the other's bounded face.
  auto planar_contacts_on_border = [&](Id id,Id other) {
    const auto &f = *face(source,id), &opposing = *face(source,other);
    const auto &s = *surface(source,f.surface), &os = *surface(source,opposing.surface);
    if (s.kind != SurfaceKind::Plane || os.kind != SurfaceKind::Plane) return false;
    const auto &candidate_border = straight_border(id), &other_border = straight_border(other);
    if (!candidate_border || !other_border) return false;
    int side = 0;
    auto clear = [&](const std::vector<Coedge> &loop) {
      for (const auto &use : loop) {
        const auto &e = *edge(source,use.edge); const auto &c = *curve(source,e.curve);
        bool contact_edge = true;
        for (int end = 0; end < 2; ++end) {
          visit_halfspace();
          const auto value = detail::exact::line_plane_sign(s,c,end ? e.end : e.start);
          if (!value || (side && *value && side != *value)) return false;
          if (*value) { side = *value; contact_edge = false; }
          else if (!candidate_border->vertices.contains(e.vertices[end])) return false;
        }
        if (contact_edge && !candidate_border->edges.contains(e.id)) return false;
      }
      return true;
    };
    if (!clear(opposing.outer)) return false;
    for (const auto &hole : opposing.holes) if (!clear(hole)) return false;
    return side != 0; // Entirely coplanar polygons need coincidence ownership.
  };
  // Complete finite contact partition for straight planar trims. New contact
  // positions are proof witnesses only; they never allocate or join topology.
  auto planar_contact_intervals = [&](Id id,Id other) {
    const auto &a = straight_border(id), &b = straight_border(other);
    if (!a || !b) return false;
    const auto &sa = *surface(source,face(source,id)->surface);
    const auto &sb = *surface(source,face(source,other)->surface);
    std::vector<Vec3> points;
    auto collect = [&](const StraightBorder &border,const Surface &plane) {
      bool off_plane = false;
      for (Id eid : border.edges) {
        const auto &e = *edge(source,eid); const auto &c = *curve(source,e.curve);
        std::array<int,2> signs;
        for (int end = 0; end < 2; ++end) {
          visit_halfspace();
          const auto sign = detail::exact::line_plane_sign(plane,c,end ? e.end : e.start);
          if (!sign) return false;
          signs[end] = *sign; off_plane |= *sign != 0;
          if (!*sign) points.push_back(vertex(source,e.vertices[end])->position);
        }
        if (signs[0]*signs[1] >= 0) continue;
        visit_halfspace();
        const auto hit = intersect_edge_plane(source,e,plane,{0,0},nullptr,true);
        if (!hit || hit->state != EdgePlaneState::Points || hit->parameters.size() != 1) return false;
        const double parameter = hit->parameters[0];
        if (!(parameter > std::min(e.start,e.end) && parameter < std::max(e.start,e.end))) return false;
        visit_halfspace();
        const auto zero = detail::exact::line_plane_sign(plane,c,parameter);
        if (!zero || *zero) return false;
        const Vec3 point = evaluate(c,parameter);
        for (int axis = 0; axis < 3; ++axis) {
          visit_halfspace();
          const auto exact = detail::exact::product_sum_sign(
              {{c.origin[axis]},{c.u[axis],parameter},{-point[axis]}});
          if (!exact || *exact) return false;
        }
        points.push_back(point);
      }
      return off_plane; // Coplanar supports require coincidence ownership.
    };
    if (!collect(*a,sb) || !collect(*b,sa)) return false;
    if (points.empty()) return true;
    int axis = 0;
    for (int i = 0; i < 3; ++i) {
      bool varies = false;
      for (const auto &p : points) varies |= p[i] != points.front()[i];
      if (varies) { axis = i; break; }
    }
    std::sort(points.begin(),points.end(),[&](Vec3 p,Vec3 q) { return p[axis] < q[axis]; });
    std::vector<Vec3> ordered;
    for (Vec3 p : points) {
      visit_halfspace();
      if (!ordered.empty() && p[axis] == ordered.back()[axis]) {
        if (!(p == ordered.back())) return false;
      }
      else ordered.push_back(p);
    }
    auto location = [&](Id fid,Vec3 point) -> std::optional<int> {
      const auto &f = *face(source,fid); const auto &s = *surface(source,f.surface);
      int drop = -1;
      for (int i = 0; i < 3; ++i) {
        visit_halfspace(); const int j = (i+1)%3, k = (i+2)%3;
        const auto n = detail::exact::product_sum_sign({{s.u[j],s.v[k]},{-s.u[k],s.v[j]}});
        if (!n) return {};
        if (*n) { drop = i; break; }
      }
      if (drop < 0) return {};
      const int j = (drop+1)%3, k = (drop+2)%3;
      auto winding = [&](const std::vector<Coedge> &loop) -> std::optional<int> {
        int count = 0;
        for (const auto &use : loop) {
          const auto &e = *edge(source,use.edge);
          const Vec3 p = vertex(source,e.vertices[use.reversed ? 1 : 0])->position;
          const Vec3 q = vertex(source,e.vertices[use.reversed ? 0 : 1])->position;
          visit_halfspace();
          const auto sign = detail::exact::product_sum_sign({{p[j],q[k]},{-p[k],q[j]},
              {q[j],point[k]},{-q[k],point[j]},{point[j],p[k]},{-point[k],p[j]}});
          if (!sign) return {};
          if (!*sign && point[j] >= std::min(p[j],q[j]) && point[j] <= std::max(p[j],q[j]) &&
              point[k] >= std::min(p[k],q[k]) && point[k] <= std::max(p[k],q[k])) return 0;
          if (p[k] <= point[k] && point[k] < q[k] && *sign > 0) ++count;
          if (q[k] <= point[k] && point[k] < p[k] && *sign < 0) --count;
        }
        return count ? 1 : -1;
      };
      const auto outer = winding(f.outer);
      if (!outer || *outer <= 0) return outer;
      for (const auto &hole : f.holes) {
        const auto state = winding(hole);
        if (!state) return {};
        if (*state == 0) return 0;
        if (*state == 1) return -1;
      }
      return 1;
    };
    auto shared_border = [&](Vec3 p,Vec3 q) {
      for (Id eid : a->edges) {
        visit_halfspace();
        if (!b->edges.contains(eid)) continue;
        const auto &e = *edge(source,eid);
        const auto x = vertex(source,e.vertices[0])->position, y = vertex(source,e.vertices[1])->position;
        // Endpoints must be on BOTH planes, not merely overlap in projection.
        const auto &c = *curve(source,e.curve);
        for (double parameter : {e.start,e.end}) {
          visit_halfspace();
          const auto zero = detail::exact::line_plane_sign(sb,c,parameter);
          if (!zero || *zero) return false;
        }
        bool covered = true;
        for (int coordinate = 0; coordinate < 3; ++coordinate)
          covered &= std::min(x[coordinate],y[coordinate]) <= std::min(p[coordinate],q[coordinate]) &&
                     std::max(x[coordinate],y[coordinate]) >= std::max(p[coordinate],q[coordinate]);
        if (covered) return true;
      }
      if (p == q) for (Id vid : a->vertices) {
        visit_halfspace();
        if (b->vertices.contains(vid) && vertex(source,vid)->position == p) return true;
      }
      return false;
    };
    auto check = [&](Vec3 witness,Vec3 lo,Vec3 hi) {
      const auto x = location(id,witness), y = location(other,witness);
      if (!x || !y || (*x == 1 && *y >= 0)) return false;
      if (*x == 0 && *y == 0 && !shared_border(lo,hi)) return false;
      return true;
    };
    for (size_t i = 0; i < ordered.size(); ++i) {
      if (!check(ordered[i],ordered[i],ordered[i])) return false;
      if (!i) continue;
      Vec3 middle;
      for (int coordinate = 0; coordinate < 3; ++coordinate) {
        middle[coordinate] = std::midpoint(ordered[i-1][coordinate],ordered[i][coordinate]);
        visit_halfspace();
        const auto exact = detail::exact::product_sum_sign({{2,middle[coordinate]},
            {-ordered[i-1][coordinate]},{-ordered[i][coordinate]}});
        if (!exact || *exact) return false;
      }
      if (!(middle[axis] > ordered[i-1][axis] && middle[axis] < ordered[i][axis]) ||
          !check(middle,ordered[i-1],ordered[i])) return false;
    }
    return true;
  };
  auto separated = [&](const SurfaceBounds &a,const SurfaceBounds &b) {
    for (int axis = 0; axis < 3; ++axis)
      if (std::nextafter((long double)a.min[axis]-b.max[axis],-INFINITY) > t.distance ||
          std::nextafter((long double)b.min[axis]-a.max[axis],-INFINITY) > t.distance) return true;
    return false;
  };
  // A pair is separated only if EVERY leaf of this rectangular cover is
  // separated or proven wholly outside its own trimmed material.
  struct Tile {
    Id face;
    SurfaceBounds box;
    std::optional<SurfaceDomain> domain;
  };
  size_t bound_visits = 0;
  std::function<bool(const Tile &,const Tile &,size_t)> exclude;
  exclude = [&](const Tile &a,const Tile &b,size_t depth) {
    if (++bound_visits > options.max_bound_visits)
      throw std::runtime_error("Analytic classification bound refinement budget exceeded");
    if (separated(a.box,b.box)) return true;
    if (box_clear_of_plane(a.box,b.face) || box_clear_of_plane(b.box,a.face)) return true;
    if (box_clear_of_quadric(a.box,b.face) || box_clear_of_quadric(b.box,a.face)) return true;
    for (const Tile *tile : {&a,&b}) {
      if (!tile->domain) continue;
      if (trim_visits == options.max_trim_visits)
        throw std::runtime_error("Analytic classification trim exclusion budget exceeded");
      const auto state = trims.at(tile->face).classify_rectangle(
          tile->domain->min,tile->domain->max,t.distance,options.max_trim_visits-trim_visits);
      trim_visits += state.visited;
      if (state.status == UVArrangementStatus::Limit)
        throw std::runtime_error("Analytic classification trim exclusion budget exceeded");
      if (state.status == UVArrangementStatus::Success && !state.inside) return true;
      if (state.status != UVArrangementStatus::Success && state.status != UVArrangementStatus::Uncertain)
        throw std::runtime_error("Analytic classification trim exclusion failed: "+state.message);
    }
    if (depth == options.max_bound_depth || a.face == b.face) return false;
    auto curved = [&](const Tile &tile) {
      return tile.domain && surface(source,face(source,tile.face)->surface)->kind != SurfaceKind::Plane;
    };
    auto diameter = [](const SurfaceBounds &box) {
      long double size = 0;
      for (int i = 0; i < 3; ++i) size = std::max(size,(long double)box.max[i]-box.min[i]);
      return size;
    };
    const bool split_a = curved(a) && (!curved(b) || diameter(a.box) >= diameter(b.box));
    if (!split_a && !curved(b)) return false;
    const Tile &parent = split_a ? a : b;
    const auto &d = *parent.domain;
    const int axis = (long double)d.max[0]-d.min[0] >= (long double)d.max[1]-d.min[1] ? 0 : 1;
    const double middle = std::midpoint(d.min[axis],d.max[axis]);
    if (!(middle > d.min[axis] && middle < d.max[axis])) return false;
    for (int half = 0; half < 2; ++half) {
      Tile child = parent;
      if (half == 0) child.domain->max[axis] = middle;
      else child.domain->min[axis] = middle;
      const auto box = bound_surface(source,face(source,parent.face)->surface,*child.domain);
      if (!box) throw std::runtime_error("Analytic classification refinement has no surface bound");
      child.box = *box;
      for (int i = 0; i < 3; ++i) {
        child.box.min[i] = std::nextafter(double((long double)child.box.min[i]-paddings.at(parent.face)),-INFINITY);
        child.box.max[i] = std::nextafter(double((long double)child.box.max[i]+paddings.at(parent.face)),INFINITY);
        if (!std::isfinite(child.box.min[i]) || !std::isfinite(child.box.max[i]))
          throw std::runtime_error("Analytic classification refined bound exceeds numeric range");
      }
      if (!(split_a ? exclude(child,b,depth+1) : exclude(a,child,depth+1))) return false;
    }
    return true;
  };
  std::vector<ClassifiedFaceRegion> result;
  std::vector<Vec3> seeds;
  std::vector<size_t> resolved;
  for (const auto &candidate : candidates) {
    bool clear = true;
    for (const auto &other : opposite) {
      if (options.use_quadric_bounds) {
        const auto &a = *surface(source,face(source,candidate.face)->surface);
        const auto &b = *surface(source,face(source,other.face)->surface);
        const auto quadric = [](const Surface &s) {
          return s.kind == SurfaceKind::Sphere || s.kind == SurfaceKind::Cylinder;
        };
        // A rounded center difference is only a proposed witness direction.
        // Original-coefficient predicates must prove the actual projection gap.
        const Vec3 axis = b.origin-a.origin;
        if (quadric(a) && quadric(b) && std::isfinite(axis.x) && std::isfinite(axis.y) &&
            std::isfinite(axis.z) && (axis.x != 0 || axis.y != 0 || axis.z != 0)) {
          if (options.max_quadric_visits-quadric_visits < 64)
            throw std::runtime_error("Analytic classification quadric predicate budget exhausted");
          quadric_visits += 64;
          const auto separated = quadric_supports_separated_on_axis(a,b,axis);
          if (separated && *separated) continue;
        }
      }
      if (options.use_plane_bounds) {
        const auto &a = *surface(source,face(source,candidate.face)->surface);
        const auto &b = *surface(source,face(source,other.face)->surface);
        const auto quadric = [](const Surface &s) {
          return s.kind == SurfaceKind::Cylinder || s.kind == SurfaceKind::Sphere;
        };
        const Surface *support = quadric(a) && b.kind == SurfaceKind::Plane ? &a :
                                 quadric(b) && a.kind == SurfaceKind::Plane ? &b : nullptr;
        if (support) {
          const auto &plane = support == &a ? b : a;
          for (int i = 0; i < 32; ++i) visit_halfspace();
          const auto side = quadric_plane_support_strict_side(*support,plane);
          if (side && *side) continue;
        }
      }
      if (options.allow_boundary_contact &&
          (one_sided_interior(candidate.face,other.face) ||
           curved_plane_interior(candidate.face,other.face) ||
           planar_contacts_on_border(candidate.face,other.face) ||
           planar_contact_intervals(candidate.face,other.face) ||
           planar_in_closed_quadric(candidate.face,other.face))) continue;
      if (!exclude({candidate.face,bounds.at(candidate.face),covers.at(candidate.face)},
                   {other.face,bounds.at(other.face),covers.at(other.face)},0)) { clear = false; break; }
    }
    result.push_back({candidate.face,operand,FaceRegionMembership::Unresolved});
    if (clear) { resolved.push_back(result.size()-1); seeds.push_back(witnesses.at(candidate.face)); }
  }
  const auto states = classify_body_points(source,opposite_ids,seeds,t,&message);
  if (!states) throw std::runtime_error("Analytic classification body query: "+message);
  for (size_t i = 0; i < states->size(); ++i) {
    if ((*states)[i] == PointClassification::Inside) result[resolved[i]].membership = FaceRegionMembership::Inside;
    if ((*states)[i] == PointClassification::Outside) result[resolved[i]].membership = FaceRegionMembership::Outside;
  }
  return result;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}
}  // namespace blender::solid
