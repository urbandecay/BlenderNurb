/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_parametric.hh"
#include "SOL_quadric.hh"
#include "exact_predicates.hh"
#include "generator_identity.hh"
#include "line_plane_root.hh"
#include "quadric_factor.hh"
#include "regular_surface_cuts.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {
using Status = SphericalCutCrossings::Status;
struct Failure { Status status; std::string message; };
struct CylinderFactors {
  std::array<std::optional<detail::CylinderFactorConic>, 2> exact;
  std::array<std::optional<Curve>, 2> curves;
  std::array<std::optional<Surface>, 2> planes;
  std::optional<std::vector<std::pair<double, Vec3>>> junctions;
};
struct Cut {
  const Edge *edge;
  const Curve *curve;
  const IntersectionCut *source;
  const Surface *plane = nullptr;
  std::vector<const Surface *> cylinders;
  const CylinderFactors *factors = nullptr;
  int factor_branch = -1;
  double map_allowance = 0;
};
double norm(Vec3 p) { return std::hypot(p.x,p.y,p.z); }
bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
constexpr double period = 2*std::numbers::pi;
constexpr double epsilon = std::numeric_limits<double>::epsilon();

CylinderFactors describe_cylinder_factors(const Surface &first, const Surface &second)
{
  CylinderFactors result;
  const auto equations = detail::factor_cylinder_intersection_equations(first, second);
  if (!equations) return result;
  for (int i = 0; i < 2; ++i) {
    result.planes[i] = detail::representable_factor_plane((*equations)[i]);
    result.exact[i] = detail::cylinder_factor_conic(first, (*equations)[i]);
    if (result.exact[i]) {
      result.curves[i] = detail::rounded_factor_conic(*result.exact[i]);
    }
  }
  if (!result.exact[0] || !result.exact[1]) return result;
  const auto contacts = detail::factor_conic_cardinal_contacts(*result.exact[0], (*equations)[1]);
  if (!contacts) return result;
  std::vector<std::pair<double, Vec3>> junctions;
  for (const int phase : *contacts) {
    const auto point = detail::factor_conic_cardinal_point(*result.exact[0], phase);
    if (!point || detail::factor_conic_cardinal_point(*result.exact[1], phase) != point) {
      return result;
    }
    junctions.emplace_back(phase * (period / 4), *point);
  }
  result.junctions = std::move(junctions);
  return result;
}

bool known_factor_junctions(const Model &model, const Cut &first, const Cut &second)
{
  if (!first.factors || first.factors != second.factors ||
      first.factor_branch == second.factor_branch || !first.factors->junctions)
  {
    return false;
  }
  const auto [a, b] = std::minmax(first.edge->start, first.edge->end);
  const auto [c, d] = std::minmax(second.edge->start, second.edge->end);
  if (a < 0 || c < 0 || b >= 2 * period || d >= 2 * period ||
      b - a >= period || d - c >= period)
  {
    return false;
  }
  const auto endpoint = [](const Edge &edge, double parameter) {
    return parameter == edge.start ? edge.vertices[0] :
           parameter == edge.end   ? edge.vertices[1] : Id(0);
  };
  for (const auto &[phase, point] : *first.factors->junctions) {
    for (const double first_turn : {0., period}) {
      const double first_parameter = phase + first_turn;
      if (first_parameter < a || first_parameter > b) continue;
      for (const double second_turn : {0., period}) {
        const double second_parameter = phase + second_turn;
        if (second_parameter < c || second_parameter > d) continue;
        const Id shared = endpoint(*first.edge, first_parameter);
        if (!shared || shared != endpoint(*second.edge, second_parameter) ||
            vertex(model, shared)->position != point)
        {
          return false;
        }
      }
    }
  }
  return true;
}

bool known_factor_plane_endpoints(const Model &model,
                                  const Cut &factor,
                                  const Cut &planar,
                                  const Surface &support,
                                  IntersectionTolerance tolerance,
                                  size_t &work)
{
  if (!factor.factors || !planar.plane || support.kind != SurfaceKind::Cylinder) {
    return false;
  }
  const auto &exact = factor.factors->exact[factor.factor_branch];
  if (!exact) {
    return false;
  }
  const auto section = intersect_surfaces(model, *planar.plane, support, tolerance);
  if (!section || section->state != SurfaceIntersectionState::Curves || section->curves.size() != 1) {
    return false;
  }
  const Curve &section_curve = section->curves.front();
  const Curve &planar_curve = *planar.curve;
  if (section_curve.kind != CurveKind::Conic || planar_curve.origin != section_curve.origin ||
      planar_curve.u != section_curve.u || planar_curve.v != section_curve.v)
  {
    return false;
  }
  Edge extended = *factor.edge;
  const Curve &stored = *factor.curve;
  const double band = tolerance.distance / (64 * (norm(stored.u) + norm(stored.v)));
  if (!(band > 0 && 2 * band < std::abs(extended.end - extended.start))) {
    return false;
  }
  const double sense = extended.start < extended.end ? 1 : -1;
  std::array<bool, 2> shared{};
  for (int end = 0; end < 2; ++end) {
    const Id id = extended.vertices[end];
    shared[end] = id == planar.edge->vertices[0] || id == planar.edge->vertices[1];
  }
  if (shared[0]) extended.start -= sense * band;
  if (shared[1]) extended.end += sense * band;
  const auto roots = detail::bounded_factor_conic_plane_roots(
      *exact, stored, extended, *planar.plane, tolerance.distance / 16, work);
  if (!roots || roots->size() != size_t(shared[0]) + size_t(shared[1])) {
    return false;
  }
  const double rounding = 64 * epsilon *
                          std::max({1., norm(stored.origin), norm(stored.u), norm(stored.v)});
  for (const auto &root : *roots) {
    const int end = shared[0] && root.lower >= factor.edge->start - band &&
                                 root.upper <= factor.edge->start + band ? 0 :
                    shared[1] && root.lower >= factor.edge->end - band &&
                                 root.upper <= factor.edge->end + band ? 1 : -1;
    if (end < 0 || !work) {
      return false;
    }
    --work;
    const auto bounds = bound_curve(stored, root.lower, root.upper);
    const Vec3 position = vertex(model, factor.edge->vertices[end])->position;
    if (!bounds) {
      return false;
    }
    Vec3 delta;
    for (int axis = 0; axis < 3; ++axis) {
      delta[axis] = std::max(position[axis] - bounds->min[axis], bounds->max[axis] - position[axis]);
    }
    if (norm(delta) + rounding > tolerance.distance / 16) {
      return false;
    }
    shared[end] = false;
  }
  return true;
}

struct ConicFrame {
  Vec3 u,v;
  double scale,band;
  long double uu,uv,vv,det;
};
long double dot_long(Vec3 a,Vec3 b)
{ return (long double)a.x*b.x+(long double)a.y*b.y+(long double)a.z*b.z; }
ConicFrame frame(const Curve &c,double distance,double angle)
{
  const double scale = std::max(norm(c.u),norm(c.v));
  if (!(scale > 0) || !std::isfinite(scale))
    throw Failure{Status::Unresolved,"Curved cut frame exceeds numeric range"};
  ConicFrame f; f.scale = scale; f.u = c.u/scale; f.v = c.v/scale;
  f.uu = dot_long(f.u,f.u); f.uv = dot_long(f.u,f.v); f.vv = dot_long(f.v,f.v);
  f.det = f.uu*f.vv-f.uv*f.uv;
  if (!(f.det > 4096*epsilon*f.uu*f.vv))
    throw Failure{Status::Unresolved,"Curved cut frame is ill conditioned"};
  f.band = std::max(angle,double((f.uu+f.vv)/std::sqrt(f.det))*(8*distance/scale+4096*epsilon));
  if (!std::isfinite(f.band) || f.band >= .125)
    throw Failure{Status::Unresolved,"Curved cut angular resolution is insufficient"};
  return f;
}
double parameter_band(const Cut &cut,double distance,double angle)
{
  if (cut.curve->kind == CurveKind::Conic) return frame(*cut.curve,distance,angle).band;
  if (cut.curve->kind != CurveKind::Line) throw Failure{Status::Unresolved,"Unsupported curved cut kind"};
  const double speed = norm(cut.curve->u);
  const double band = 8*distance/speed+512*epsilon*std::max(std::abs(cut.edge->start),std::abs(cut.edge->end));
  if (!(speed > 0) || !std::isfinite(speed) || !std::isfinite(band))
    throw Failure{Status::Unresolved,"Generator parameter resolution exceeded range"};
  return band;
}

bool shared_generator_endpoint(const Model &model,
                               const Cut &line,
                               const Cut &arc,
                               const Surface &support,
                               double root,
                               double line_end,
                               double arc_end,
                               Id vertex_id,
                               IntersectionTolerance tolerance,
                               const auto &visit)
{
  const Vec3 point = vertex(model, vertex_id)->position;
  const auto agrees = [&](Vec3 position) {
    const double roundoff = 128 * epsilon * std::max({1., norm(point), norm(position)});
    return finite(position) && norm(point - position) <= std::min(roundoff, tolerance.distance);
  };
  if (!agrees(evaluate(*line.curve, root)) || !agrees(evaluate(*line.curve, line_end)) ||
      !agrees(evaluate(*arc.curve, arc_end)))
  {
    return false;
  }
  const auto isolated = detail::isolate_line_plane_root(*arc.plane, *line.curve, visit);
  if (!isolated || root < isolated->lower || isolated->upper < root) {
    return false;
  }
  // Verify both carriers against their original support equations. A line
  // crosses the second plane only once, even when its stored trim parameter
  // and the computed root round differently at the shared native endpoint.
  if (line.plane) {
    const auto generators = intersect_plane_cylinder_generators(*line.plane, support);
    if (!generators || generators->tangent ||
        std::none_of(generators->curves.begin(), generators->curves.end(), [&](const Curve &c) {
          return c.origin == line.curve->origin && c.u == line.curve->u;
        }))
    {
      return false;
    }
  }
  else if (line_end < isolated->lower || isolated->upper < line_end ||
           !detail::generator_section_identity(
               *line.curve, *arc.curve, support, line.cylinders, visit))
  {
    return false;
  }
  visit();
  const auto section = intersect_surfaces(model, *arc.plane, support, tolerance);
  return section && section->curves.size() == 1 && section->curves.front().kind == CurveKind::Conic &&
         section->curves.front().origin == arc.curve->origin &&
         section->curves.front().u == arc.curve->u && section->curves.front().v == arc.curve->v;
}

bool separated_line_trims(const Cut &a,const Cut &b,double distance)
{
  // A linear coordinate reaches its extrema at the native trim endpoints.
  // Keep origin + direction*parameter unevaluated: rounded endpoints can erase
  // a gap or manufacture one when origins and parameter offsets cancel.
  for (int axis = 0; axis < 3; ++axis) {
    auto bounds = [axis](const Cut &cut) {
      const double low = std::min(cut.edge->start,cut.edge->end);
      const double high = std::max(cut.edge->start,cut.edge->end);
      return cut.curve->u[axis] < 0 ? std::pair{high,low} : std::pair{low,high};
    };
    const auto [al,ah] = bounds(a);
    const auto [bl,bh] = bounds(b);
    auto gap = [&](const Cut &left,double end,const Cut &right,double start) {
      const auto sign = detail::exact::product_sum_sign({
          {right.curve->origin[axis]},{right.curve->u[axis],start},
          {-left.curve->origin[axis]},{-left.curve->u[axis],end},{-4.,distance}});
      if (!sign) throw Failure{Status::Unresolved,"Generator trim bounds exceeded arithmetic range"};
      return *sign > 0;
    };
    if (gap(a,ah,b,bl) || gap(b,bh,a,al)) return true;
  }
  return false;
}
bool joined_line_trims(const Model &model,const Cut &a,const Cut &b)
{
  for (int ai = 0; ai < 2; ++ai) for (int bi = 0; bi < 2; ++bi) {
    if (a.edge->vertices[ai] != b.edge->vertices[bi]) continue;
    const Vec3 point = vertex(model,a.edge->vertices[ai])->position;
    const double at = ai ? a.edge->end : a.edge->start;
    const double bt = bi ? b.edge->end : b.edge->start;
    auto sign_from_vertex = [&](const Cut &cut,double t,int axis) {
      const auto sign = detail::exact::product_sum_sign({
          {cut.curve->origin[axis]},{cut.curve->u[axis],t},{-point[axis]}});
      if (!sign) throw Failure{Status::Unresolved,"Shared generator endpoint exceeded arithmetic range"};
      return *sign;
    };
    // Identity alone is insufficient: both native curves must pass exactly
    // through that vertex, and their interiors must occupy opposite open slabs.
    bool exact = true;
    for (int axis = 0; axis < 3; ++axis)
      exact &= sign_from_vertex(a,at,axis) == 0 && sign_from_vertex(b,bt,axis) == 0;
    if (!exact) continue;
    for (int axis = 0; axis < 3; ++axis) {
      const int left = sign_from_vertex(a,ai ? a.edge->start : a.edge->end,axis);
      const int right = sign_from_vertex(b,bi ? b.edge->start : b.edge->end,axis);
      if (left*right < 0) return true;
    }
  }
  return false;
}
bool separated_parallel_lines(const Curve &a,const Curve &b,double distance)
{
  using E = detail::exact::Expansion;
  auto require = [](bool ok) { if (!ok) throw Failure{Status::Unresolved,"Parallel generator predicate exceeded range"}; };
  auto multiply = [&](const E &x,const E &y) {
    E out{0}; for (auto term : y) require(detail::exact::accumulate_scaled(out,x,term)); return out;
  };
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3,k = (i+2)%3;
    const auto parallel = detail::exact::product_sum_sign({{a.u[j],b.u[k]},{-a.u[k],b.u[j]}});
    require(bool(parallel)); if (*parallel) return false;
  }
  std::array<E,3> delta;
  for (int i = 0; i < 3; ++i) {
    const auto d = detail::exact::product_sum({{b.origin[i]},{-a.origin[i]}}); require(bool(d)); delta[i] = *d;
  }
  E cross_square{0};
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3,k = (i+2)%3; E component{0};
    require(detail::exact::accumulate_scaled(component,delta[j],a.u[k]) &&
            detail::exact::accumulate_scaled(component,delta[k],-a.u[j]));
    const auto square = multiply(component,component);
    require(detail::exact::accumulate_scaled(cross_square,square,1));
  }
  const auto speed = detail::exact::product_sum({{a.u.x,a.u.x},{a.u.y,a.u.y},{a.u.z,a.u.z}}),
             tolerance = detail::exact::product_sum({{distance,distance}});
  require(speed && tolerance && speed->back() > 0);
  const auto threshold = multiply(*speed,*tolerance);
  require(detail::exact::accumulate_scaled(cross_square,threshold,-16));
  return cross_square.back() > 0;
}

}
static QuadricCutCrossings discover_quadric_cut_crossings_impl(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options,
    std::optional<SurfaceKind> kind)
{
  SphericalCutCrossings result;
  try {
    if (!(options.distance_tolerance > 0) || !std::isfinite(options.distance_tolerance) ||
        options.angle_tolerance < 0 || !std::isfinite(options.angle_tolerance) ||
        !options.max_pairs || options.max_pairs > 1048576 ||
        !options.max_events || options.max_events > 1000000 ||
        !options.max_junction_visits || options.max_junction_visits > 16777216 ||
        source.cuts.size() > 131072)
      throw Failure{Status::InvalidInput,"Invalid quadric crossing policy"};
    std::string error;
    if (!validate_source(source.model,&error)) throw Failure{Status::InvalidInput,error};
    auto visit = [&]() {
      if (result.junction_visits == options.max_junction_visits)
        throw Failure{Status::Limit,"Quadric crossing visit budget exceeded"};
      ++result.junction_visits;
    };
    std::map<std::pair<Id, Id>, CylinderFactors> cylinder_factors;
    std::map<Id,Cut> cuts;
    std::map<Id,Id> edge_cuts;
    std::vector<Id> event_faces;
    std::map<Id,std::vector<Id>> incident;
    std::set<Id> edges;
    for (const auto &cut : source.cuts) {
      const Edge *e = edge(source.model,cut.edge);
      if (!cut.intersection || !e || !edges.insert(e->id).second || cuts.contains(cut.intersection))
        throw Failure{Status::InvalidInput,"Invalid quadric cut identity"};
      Cut prepared{e, curve(source.model, e->curve), &cut};
      std::set<Id> faces;
      for (const auto &arc : cut.uses) {
        visit();
        const Face *f = face(source.model,arc.face);
        if (!f || arc.use.edge != e->id || !arc.use.parameter_curve || !faces.insert(f->id).second)
          throw Failure{Status::InvalidInput,"Invalid quadric cut incidence"};
        const Surface &s = *surface(source.model,f->surface);
        if (s.kind == SurfaceKind::Cylinder) prepared.cylinders.push_back(&s);
        if (check_parameter_curve(*prepared.curve,*arc.use.parameter_curve,s,*e,
            arc.use.parameter_tolerance,curve(source.model,s.curve),curve(source.model,s.other_curve)).status !=
            ParameterCurveStatus::Verified)
          throw Failure{Status::Unresolved,"Quadric cut map could not be verified"};
        prepared.map_allowance = std::max(prepared.map_allowance, arc.use.parameter_tolerance);
        if (s.kind == SurfaceKind::Plane && !prepared.plane) prepared.plane = &s;
        if ((s.kind == SurfaceKind::Sphere || s.kind == SurfaceKind::Cylinder) &&
            (!kind || s.kind == *kind))
          incident[f->id].push_back(cut.intersection);
      }
      if (faces.size() < 2) throw Failure{Status::InvalidInput,"Unpaired quadric cut"};
      if (!prepared.plane && prepared.curve->kind == CurveKind::Conic &&
          prepared.cylinders.size() == 2 && faces.size() == 2)
      {
        visit();
        const auto ordered = std::minmax(
            prepared.cylinders[0], prepared.cylinders[1],
            [](const Surface *a, const Surface *b) { return a->id < b->id; });
        const auto [at, inserted] = cylinder_factors.try_emplace(
            std::pair{ordered.first->id, ordered.second->id});
        if (inserted) {
          at->second = describe_cylinder_factors(*ordered.first, *ordered.second);
        }
        const CylinderFactors &factors = at->second;
        const Curve &conic = *prepared.curve;
        const Curve cosine{0, CurveKind::Line, conic.origin, conic.u};
        const Curve sine{0, CurveKind::Line, conic.origin, conic.v};
        int matches = 0;
        for (int branch = 0; branch < 2; ++branch) {
          const auto &known = factors.curves[branch];
          if (known && known->origin == conic.origin && known->u == conic.u && known->v == conic.v) {
            prepared.factor_branch = branch;
            ++matches;
          }
          const auto &plane = factors.planes[branch];
          if (plane && detail::exact::line_plane_sign(*plane, cosine, 0) == 0 &&
              detail::exact::line_plane_sign(*plane, cosine, 1) == 0 &&
              detail::exact::line_plane_sign(*plane, sine, 1) == 0)
          {
            prepared.plane = &*plane;
          }
        }
        if (matches == 1) {
          prepared.factors = &factors;
        }
      }
      cuts.emplace(cut.intersection,prepared);
      edge_cuts.emplace(e->id,cut.intersection);
    }
    std::set<std::pair<Id,Id>> compared;
    for (auto &[face_id,ids] : incident) {
      (void)face_id;
      std::sort(ids.begin(),ids.end());
      for (size_t i = 0; i < ids.size(); ++i) for (size_t j = i+1; j < ids.size(); ++j) {
        visit();
        if (!compared.emplace(ids[i],ids[j]).second) continue;
        if (result.compared_pairs == options.max_pairs)
          throw Failure{Status::Limit,"Quadric crossing pair budget exceeded"};
        ++result.compared_pairs;
        const Cut *first = &cuts.at(ids[i]), *second = &cuts.at(ids[j]);
        if (first->curve->kind == CurveKind::Conic && second->curve->kind == CurveKind::Line) std::swap(first,second);
        const Cut &a = *first, &b = *second;
        const auto &shared_support = *surface(source.model,face(source.model,face_id)->surface);
        if ((a.curve->kind == CurveKind::Line || b.curve->kind == CurveKind::Line) &&
            shared_support.kind != SurfaceKind::Cylinder)
          throw Failure{Status::Unresolved,"Generator cuts require a shared Cylinder face"};
        const double al = std::min(a.edge->start,a.edge->end), ah = std::max(a.edge->start,a.edge->end);
        const double bl = std::min(b.edge->start,b.edge->end), bh = std::max(b.edge->start,b.edge->end);
        if (a.curve->kind == CurveKind::Line && b.curve->kind == CurveKind::Line) {
          for (int work = 0; work < 64; ++work) visit();
          if (joined_line_trims(source.model,a,b) ||
              separated_line_trims(a,b,options.distance_tolerance) ||
              separated_parallel_lines(*a.curve,*b.curve,options.distance_tolerance)) continue;
          throw Failure{Status::Unresolved,"Generator overlap or endpoint ownership remains unresolved"};
        }
        if ((a.curve->kind != CurveKind::Line && a.curve->kind != CurveKind::Conic) || b.curve->kind != CurveKind::Conic)
          throw Failure{Status::Unresolved,"Unsupported quadric cut pair"};
        const bool linear = a.curve->kind == CurveKind::Line;
        if (!linear && known_factor_junctions(source.model, a, b)) continue;
        if ((!linear && (ah-al > period || std::max(std::abs(al),std::abs(ah)) > 1000000)) ||
            bh-bl > period || std::max(std::abs(bl),std::abs(bh)) > 1000000)
          throw Failure{Status::Unresolved,"Quadric cut spans multiple periodic turns"};
        const double a_band = parameter_band(a,options.distance_tolerance,options.angle_tolerance);
        const auto bf = frame(*b.curve,options.distance_tolerance,options.angle_tolerance);
        const double angular_band = std::max(a_band,bf.band);
        // Reversing only the sine axis represents exactly the same Conic at
        // parameter -t. Compare in a common frame without rewriting native data.
        const bool same_frame = !linear && a.curve->origin == b.curve->origin &&
            a.curve->u == b.curve->u &&
            (a.curve->v == b.curve->v || a.curve->v == b.curve->v*-1);
        const double direction = a.curve->v == b.curve->v ? 1 : -1;
        const double common_bl = direction > 0 ? bl : -bh;
        const double common_bh = direction > 0 ? bh : -bl;
        // Guard the unused angular gap as well: remote parameter endpoints
        // must not meet across the periodic seam of the common frame.
        const auto single_turn = !same_frame ? std::optional<int>{0} :
            detail::exact::product_sum_sign({{period},{-std::max(ah,common_bh)},
                                            {std::min(al,common_bl)},{-2.,angular_band}});
        if (!single_turn) throw Failure{Status::Unresolved,"Conic trim window exceeded arithmetic range"};
        if (same_frame && *single_turn > 0 && (ah <= common_bl || common_bh <= al)) {
          const bool forward = ah <= common_bl;
          const double left = forward ? ah : common_bh, right = forward ? common_bl : al;
          const auto gap = detail::exact::product_sum_sign({{right},{-left},{-angular_band}});
          if (!gap) throw Failure{Status::Unresolved,"Conic trim gap exceeded arithmetic range"};
          if (*gap > 0) continue;
          auto vertex_at = [](const Edge &e,double t) { return e.vertices[t == e.start ? 0 : 1]; };
          if (left == right && vertex_at(*a.edge,forward ? ah : al) ==
              vertex_at(*b.edge,direction*(forward ? common_bl : common_bh))) continue;
          throw Failure{Status::Unresolved,"Coincident cut endpoint identity needs resolution"};
        }
        if (!b.plane || (!linear && !a.plane)) {
          visit();
          const auto first_bounds = bound_curve(*a.curve, al, ah);
          const auto second_bounds = bound_curve(*b.curve, bl, bh);
          const long double clearance = std::nextafter(
              (long double)std::max(options.distance_tolerance, a.map_allowance) +
                  std::max(options.distance_tolerance, b.map_allowance),
              HUGE_VALL);
          bool separated = false;
          if (first_bounds && second_bounds) {
            for (int axis = 0; axis < 3; ++axis) {
              const double high = std::min(first_bounds->max[axis], second_bounds->max[axis]);
              const double low = std::max(first_bounds->min[axis], second_bounds->min[axis]);
              separated |= std::nextafter((long double)low - high, -HUGE_VALL) > clearance;
            }
          }
          // Some exact factor planes cannot be represented by a double
          // frame. Whole-trim separation does not need either incident plane.
          if (separated) continue;
          const bool common_vertex = std::any_of(a.edge->vertices.begin(),
                                                 a.edge->vertices.end(),
                                                 [&](Id vertex) {
            return vertex == b.edge->vertices[0] || vertex == b.edge->vertices[1];
          });
          if (common_vertex) {
            const auto chart_map = [&](const Cut &cut) -> const Curve & {
              const auto use = std::find_if(cut.source->uses.begin(),
                                            cut.source->uses.end(), [&](const auto &arc) {
                visit();
                return arc.face == face_id;
              });
              return *use->use.parameter_curve;
            };
            const Curve &map_a = chart_map(a), &map_b = chart_map(b);
            const size_t available = options.max_junction_visits - result.junction_visits;
            size_t work = available;
            const IntersectionTolerance tolerance{options.distance_tolerance, options.angle_tolerance};
            const bool only_joint = detail::fitted_uv_interiors_separate(
                                        map_a, *a.edge, map_b, *b.edge, work) ||
                                    (!linear &&
                                     (known_factor_plane_endpoints(
                                          source.model, a, b, shared_support, tolerance, work) ||
                                      known_factor_plane_endpoints(
                                          source.model, b, a, shared_support, tolerance, work)));
            result.junction_visits += available - work;
            // Existing graph vertices own the only possible contacts. Use
            // either the checked charts or the original support equations.
            if (only_joint) continue;
          }
          throw Failure{Status::Unresolved,"Conic cuts need incident planes"};
        }
        const auto roots = intersect_edge_plane(source.model,*a.edge,*b.plane,
            {options.distance_tolerance,options.angle_tolerance},&error,linear);
        if (!roots || roots->state == EdgePlaneState::Uncertain || roots->state == EdgePlaneState::Coincident || roots->tangent)
          throw Failure{Status::Unresolved,"Curved cut contact or overlap needs resolution"};
        for (double ta : roots->parameters) {
          visit();
          const Vec3 p = evaluate(*a.curve,ta), delta = (p-b.curve->origin)/bf.scale;
          const long double du = dot_long(delta,bf.u), dv = dot_long(delta,bf.v);
          const double x = double((du*bf.vv-dv*bf.uv)/bf.det);
          const double y = double((dv*bf.uu-du*bf.uv)/bf.det);
          const double theta = std::atan2(y,x);
          if (!finite(p) || !finite(delta) || !std::isfinite(theta) || std::abs(std::hypot(x,y)-1) > bf.band)
            throw Failure{Status::Unresolved,"Curved crossing disagrees with its second conic"};
          const double turn = std::ceil((bl-theta)/period);
          const double tb = theta+turn*period;
          // A root near either trim bound cannot be rounded into/out of a cut.
          const double near_low = tb-bl, near_high = bh-tb;
          if (near_low > bf.band && near_high < -bf.band && tb-period < bl-bf.band) continue;
          if (tb < bl || tb > bh || near_low <= bf.band || near_high <= bf.band) {
            bool shared = false;
            for (int ai = 0; ai < 2; ++ai) for (int bi = 0; bi < 2; ++bi) {
              const double at = ai ? a.edge->end : a.edge->start;
              const double bt = bi ? b.edge->end : b.edge->start;
              const double difference = std::remainder(theta-bt,period);
              if (!shared && std::abs(difference) <= bf.band &&
                  a.edge->vertices[ai] == b.edge->vertices[bi])
              {
                shared = ta == at ||
                         (linear && shared_generator_endpoint(
                                        source.model, a, b, shared_support, ta, at, bt,
                                        a.edge->vertices[ai],
                                        {options.distance_tolerance, options.angle_tolerance}, visit));
              }
            }
            if (shared) continue;
            throw Failure{Status::Unresolved,"Curved crossing endpoint contact needs an identity proof"};
          }
          Id endpoint_vertex = 0;
          if (linear && (ta == a.edge->start || ta == a.edge->end)) {
            endpoint_vertex = a.edge->vertices[ta == a.edge->start ? 0 : 1];
            visit();
            if (vertex(source.model,endpoint_vertex)->position != p)
              throw Failure{Status::Unresolved,"Generator endpoint disagrees with its exact junction point"};
            for (int axis = 0; axis < 3; ++axis) {
              visit(); const auto exact = detail::exact::product_sum_sign({
                  {a.curve->origin[axis]},{a.curve->u[axis],ta},{-p[axis]}});
              if (!exact || *exact)
                throw Failure{Status::Unresolved,"Generator endpoint lacks exact coordinate incidence"};
            }
            Surface ellipse; ellipse.origin = b.curve->origin;
            ellipse.u = b.curve->u; ellipse.v = b.curve->v;
            Curve point; point.origin = p;
            const auto coplanar = detail::exact::line_plane_sign(ellipse,point,0);
            ellipse.kind = SurfaceKind::Cylinder;
            ellipse.w = cross(b.curve->u/bf.scale,b.curve->v/bf.scale);
            for (int work = 0; work < 32; ++work) visit();
            const auto on_ellipse = point_quadric_sign(p,ellipse);
            if (!coplanar || *coplanar || !on_ellipse)
              throw Failure{Status::Unresolved,"Generator endpoint lacks exact Conic incidence"};
            if (*on_ellipse && !detail::generator_section_identity(*a.curve,*b.curve,shared_support,a.cylinders,visit))
              throw Failure{Status::Unresolved,"Generator endpoint lacks a common surface-branch identity"};
          }
          if ((!endpoint_vertex && (ta-al <= a_band || ah-ta <= a_band)) ||
              norm(evaluate(*b.curve,tb)-p) > options.distance_tolerance)
            throw Failure{Status::Unresolved,"Curved crossing cannot resolve native parameters"};
          const Vec3 ad = tangent(*a.curve,ta), bd = tangent(*b.curve,tb);
          const double transverse = norm(cross(ad/norm(ad),bd/norm(bd)));
          if (!std::isfinite(transverse) || transverse <= std::max(options.angle_tolerance,4096*epsilon))
            throw Failure{Status::Unresolved,"Curved crossing is not resolved transverse contact"};
          std::optional<size_t> near;
          for (size_t k = 0; k < result.events.size(); ++k) {
            visit();
            if (norm(result.events[k].position-p) <= 2*options.distance_tolerance) {
              if (near) throw Failure{Status::Unresolved,"Several nearby curved junctions remain ambiguous"};
              near = k;
            }
          }
          if (near) {
            auto &previous = result.events[*near];
            if (endpoint_vertex || previous.vertex) {
              // Both individual endpoint/Conic incidences have already passed
              // their original-coordinate or surface-branch proofs. A shared
              // native vertex identifies their common junction. Never alias
              // distinct vertices or mix an unproved interior discovery in.
              visit();
              if (!endpoint_vertex || endpoint_vertex != previous.vertex || previous.position != p)
                throw Failure{Status::Unresolved,"Multiway endpoint junction needs a common identity proof"};
              std::map<Id,double> joined;
              auto include = [&](const EdgeIntersectionParameter &attachment) {
                visit(); const auto [it,inserted] = joined.emplace(attachment.edge,attachment.parameter);
                if (!inserted && it->second != attachment.parameter)
                  throw Failure{Status::Unresolved,"Endpoint junction disagrees on a native cut parameter"};
              };
              for (const auto &attachment : previous.attachments) include(attachment);
              include({a.edge->id,ta}); include({b.edge->id,tb});
              previous.attachments.clear();
              for (const auto &[id,t] : joined) previous.attachments.push_back({id,t});
              continue;
            }
            if (event_faces[*near] != face_id || (linear && !a.plane)) {
              if (result.junction_visits == options.max_junction_visits)
                throw Failure{Status::Limit,"Curved exact junction work exhausted"};
              const IntersectionEvent candidate{Id(result.events.size()+1),p,{{a.edge->id,ta},{b.edge->id,tb}}};
              auto joined = reconcile_exact_cut_events(source,previous,candidate,options.distance_tolerance,
                  options.max_junction_visits-result.junction_visits);
              result.junction_visits += joined.junction_visits;
              if (joined.status == Status::Resolved) {
                previous = std::move(joined.events.front()); continue;
              }
              if (joined.status == Status::Limit || event_faces[*near] != face_id)
                throw Failure{joined.status,joined.message};
            }
            std::map<Id,double> attachments;
            for (const auto &attachment : previous.attachments)
              attachments.emplace(attachment.edge,attachment.parameter);
            bool shared = false;
            for (const auto &attachment : std::array<EdgeIntersectionParameter,2>{{{a.edge->id,ta},{b.edge->id,tb}}}) {
              const auto found = attachments.find(attachment.edge);
              if (found != attachments.end()) {
                shared = true;
                const auto &native = cuts.at(edge_cuts.at(attachment.edge));
                if (std::abs(found->second-attachment.parameter) >
                    parameter_band(native,options.distance_tolerance,options.angle_tolerance))
                  throw Failure{Status::Unresolved,"Multiway roots disagree on a native cut branch"};
              }
              else attachments.emplace(attachment.edge,attachment.parameter);
            }
            if (!shared) throw Failure{Status::Unresolved,"Nearby independent curved roots need resolution"};
            // Construct candidates from the ORIGINAL incident planes and quadric.
            // Only a representable point exactly on every support can establish
            // a common identity. Distance is merely a construction/error check.
            const Surface *first_plane = a.plane, *second_plane = b.plane;
            if (!first_plane) for (const auto &[edge_id,t] : attachments) {
              visit(); (void)t;
              const auto *plane = cuts.at(edge_cuts.at(edge_id)).plane;
              if (plane && plane != second_plane) { first_plane = plane; break; }
            }
            if (!first_plane || !second_plane)
              throw Failure{Status::Unresolved,"Multiway cuts lack two resolved incident planes"};
            const auto line = intersect_surfaces(source.model,*first_plane,*second_plane,
                {options.distance_tolerance,options.angle_tolerance},&error,true);
            if (!line || line->state != SurfaceIntersectionState::Curves || line->curves.size() != 1 ||
                line->curves[0].kind != CurveKind::Line)
              throw Failure{Status::Unresolved,"Multiway planes have no resolved common line"};
            const Curve &axis = line->curves[0];
            for (const Surface *plane : {first_plane,second_plane}) for (double t : {0.,1.}) {
              visit();
              const auto on_plane = detail::exact::line_plane_sign(*plane,axis,t);
              if (!on_plane || *on_plane != 0)
                throw Failure{Status::Unresolved,"Multiway intersection line lacks exact support incidence"};
            }
            const Surface &quadric = *surface(source.model,face(source.model,face_id)->surface);
            const double largest = std::numeric_limits<double>::max();
            const auto roots_on_axis = intersect_line_quadric(axis,{0,0,{},-largest,largest},quadric,&error);
            if (!roots_on_axis || roots_on_axis->state != EdgePlaneState::Points || roots_on_axis->tangent)
              throw Failure{Status::Unresolved,"Multiway support roots are unresolved"};
            std::optional<Vec3> witness;
            for (double parameter : roots_on_axis->parameters) {
              visit();
              const Vec3 candidate = evaluate(axis,parameter);
              if (!finite(candidate) || norm(candidate-p) > options.distance_tolerance ||
                  norm(candidate-previous.position) > options.distance_tolerance) continue;
              const auto on_quadric = point_quadric_sign(candidate,quadric);
              if (!on_quadric || *on_quadric != 0) continue;
              bool checked = true;
              for (const auto &[edge_id,t] : attachments) {
                visit();
                const Cut &native = cuts.at(edge_cuts.at(edge_id));
                Curve constant; constant.kind = CurveKind::Line; constant.origin = candidate;
                if (native.plane) {
                  const auto on_plane = detail::exact::line_plane_sign(*native.plane,constant,0);
                  checked &= on_plane && *on_plane == 0;
                }
                else if (native.curve->kind == CurveKind::Line) {
                  for (int axis = 0; axis < 3; ++axis) {
                    visit();
                    const auto same = detail::exact::product_sum_sign({{native.curve->origin[axis]},
                        {native.curve->u[axis],t},{-candidate[axis]}});
                    checked &= same && *same == 0;
                  }
                }
                else checked = false;
                checked &= norm(evaluate(*native.curve,t)-candidate) <= options.distance_tolerance;
              }
              // Exclude the other support root with a conservative construction
              // allowance; a tiny sphere or collapsed branch cannot pick a side.
              for (double other_parameter : roots_on_axis->parameters) {
                if (other_parameter == parameter) continue;
                visit();
                const Vec3 other = evaluate(axis,other_parameter);
                const double error_bound = 4096*epsilon*(norm(axis.origin)+
                    std::abs(other_parameter)*norm(axis.u));
                checked &= finite(other) && std::isfinite(error_bound) &&
                    norm(other-candidate) > 4*options.distance_tolerance+error_bound;
              }
              if (checked) {
                if (witness) throw Failure{Status::Unresolved,"Multiway support root is not unique"};
                witness = candidate;
              }
            }
            if (!witness) throw Failure{Status::Unresolved,"Multiway curved junction lacks an exact common support point"};
            previous.position = *witness;
            previous.attachments.clear();
            for (const auto &[edge_id,t] : attachments) previous.attachments.push_back({edge_id,t});
            continue;
          }
          if (result.events.size() == options.max_events)
            throw Failure{Status::Limit,"Quadric crossing event budget exceeded"};
          result.events.push_back({Id(result.events.size()+1),p,{{a.edge->id,ta},{b.edge->id,tb}},endpoint_vertex});
          event_faces.push_back(face_id);
        }
      }
    }
    result.status = Status::Resolved;
    return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &failure) { result.status = Status::Unresolved; result.message = failure.what(); }
  result.events.clear();
  return result;
}
SphericalCutCrossings discover_spherical_cut_crossings(
    const IntersectionGraphResult &source,PlanarCutCrossingOptions options)
{
  return discover_quadric_cut_crossings_impl(source,options,SurfaceKind::Sphere);
}
SphericalCutCrossings discover_cylindrical_cut_crossings(
    const IntersectionGraphResult &source,PlanarCutCrossingOptions options)
{
  return discover_quadric_cut_crossings_impl(source,options,SurfaceKind::Cylinder);
}
QuadricCutCrossings discover_quadric_cut_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options)
{
  return discover_quadric_cut_crossings_impl(source,options,std::nullopt);
}
}  // namespace blender::solid
