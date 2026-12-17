/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "id_index.hh"
#include "exact_predicates.hh"
#include "line_plane_root.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <initializer_list>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {
using Status = PlanarCutCrossings::Status;
struct Failure { Status status; std::string message; };
struct Interval {
  long double lo, hi;
  Interval(long double x = 0) : lo(x), hi(x) {}
  Interval(long double a, long double b) : lo(a), hi(b) {}
};
constexpr long double infinity = std::numeric_limits<long double>::infinity();
Interval outward(long double lo, long double hi)
{
  if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi)
    throw Failure{Status::Unresolved,"Cut crossing arithmetic exceeded its range"};
  return {std::nextafter(lo,-infinity),std::nextafter(hi,infinity)};
}
Interval operator+(Interval a, Interval b) { return outward(a.lo+b.lo,a.hi+b.hi); }
Interval operator-(Interval a, Interval b) { return outward(a.lo-b.hi,a.hi-b.lo); }
Interval operator*(Interval a, Interval b)
{
  const std::array<long double,4> values{a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};
  for (auto x : values)
    if (!std::isfinite(x)) throw Failure{Status::Unresolved,"Cut crossing product exceeded its range"};
  return outward(*std::min_element(values.begin(),values.end()),
                 *std::max_element(values.begin(),values.end()));
}
Interval operator/(Interval a, Interval b)
{
  if (b.lo <= 0 && b.hi >= 0)
    throw Failure{Status::Unresolved,"Cut crossing has an unresolved denominator"};
  return a*outward(1/b.hi,1/b.lo);
}
long double magnitude(Interval a) { return std::max(std::abs(a.lo),std::abs(a.hi)); }
long double norm(Vec3 p) { return std::hypot(std::hypot((long double)p.x,p.y),p.z); }
long double distance(Vec3 a, Vec3 b)
{
  return std::hypot(std::hypot((long double)a.x-b.x,(long double)a.y-b.y),
                    (long double)a.z-b.z);
}
struct NativeCut {
  const IntersectionCut *cut;
  const Edge *edge;
  const Curve *curve;
  std::array<Interval,3> bounds;
  long double speed;
};

using namespace detail::exact;
std::optional<Expansion> multiply(const Expansion &a, const Expansion &b)
{
  Expansion result;
  for (long double factor : b) if (!accumulate_scaled(result,a,factor)) return {};
  return result;
}
struct ExactRoot {
  Expansion numerator, denominator;
};
ExactRoot line_root(const NativeCut &a, const NativeCut &b, int axis, bool second)
{
  const int j = (axis+1)%3, k = (axis+2)%3;
  const Curve &c = second ? *a.curve : *b.curve;
  const auto numerator = product_sum({{b.curve->origin[j],c.u[k]},
      {-a.curve->origin[j],c.u[k]}, {-b.curve->origin[k],c.u[j]},
      {a.curve->origin[k],c.u[j]}});
  const auto denominator = product_sum({{a.curve->u[j],b.curve->u[k]},
                                       {-a.curve->u[k],b.curve->u[j]}});
  if (!numerator || !denominator || denominator->back() == 0)
    throw Failure{Status::Unresolved,"Exact line root witness exceeded its arithmetic range"};
  return {*numerator,*denominator};
}
std::optional<bool> same_root(const ExactRoot &a, const ExactRoot &b)
{
  const auto lhs = multiply(a.numerator,b.denominator);
  const auto rhs = multiply(b.numerator,a.denominator);
  if (!lhs || !rhs) return {};
  Expansion difference;
  if (!accumulate_scaled(difference,*lhs,1) || !accumulate_scaled(difference,*rhs,-1)) return {};
  return difference.back() == 0;
}
double root_parameter(const ExactRoot &r)
{
  if (const auto parameter = rounded_ratio(r.numerator,r.denominator))
    return *parameter;
  throw Failure{Status::Unresolved,"Exact root has no certified finite parameter representative"};
}
std::optional<bool> endpoint_on_line(const NativeCut &a, double t, const NativeCut &b)
{
  // cross((a.origin+a.u*t)-b.origin, b.u) == 0 in all three coordinates.
  for (int axis = 0; axis < 3; ++axis) {
    const int j = (axis+1)%3, k = (axis+2)%3;
    const auto sign = product_sum_sign({
        {a.curve->origin[j],b.curve->u[k]}, {-b.curve->origin[j],b.curve->u[k]},
        {a.curve->u[j],t,b.curve->u[k]}, {-a.curve->origin[k],b.curve->u[j]},
        {b.curve->origin[k],b.curve->u[j]}, {-a.curve->u[k],t,b.curve->u[j]}});
    if (!sign) return {};
    if (*sign != 0) return false;
  }
  return true;
}
std::optional<bool> same_line_point(const NativeCut &a, const ExactRoot &ta,
                                  const NativeCut &b, const ExactRoot &tb)
{
  const auto denominator = multiply(ta.denominator,tb.denominator);
  const auto first = multiply(ta.numerator,tb.denominator);
  const auto second = multiply(tb.numerator,ta.denominator);
  if (!denominator || !first || !second) return {};
  for (int axis = 0; axis < 3; ++axis) {
    Expansion difference;
    if (!accumulate_scaled(difference,*denominator,a.curve->origin[axis]) ||
        !accumulate_scaled(difference,*denominator,-b.curve->origin[axis]) ||
        !accumulate_scaled(difference,*first,a.curve->u[axis]) ||
        !accumulate_scaled(difference,*second,-b.curve->u[axis])) return {};
    if (difference.back() != 0) return false;
  }
  return true;
}

/** Compare an exact crossing parameter with the original trim, once both
 * trim vertices are proved to occupy their stored line parameters. */
std::optional<std::array<int, 2>> order_root_against_trim(const NativeCut &cut,
                                                         const ExactRoot &root,
                                                         const IdIndex<Vertex> &vertices,
                                                         const auto &visit)
{
  std::array<int, 2> order;
  for (int end = 0; end < 2; ++end) {
    const double t = end == 0 ? cut.edge->start : cut.edge->end;
    const Vec3 position = vertices.at(cut.edge->vertices[end])->position;
    for (int axis = 0; axis < 3; ++axis) {
      visit();
      if (product_sum_sign({{cut.curve->origin[axis]}, {cut.curve->u[axis], t}, {-position[axis]}}) != 0) {
        return {};
      }
    }
    visit();
    auto difference = root.numerator;
    if (!accumulate_scaled(difference, root.denominator, -t)) {
      return {};
    }
    const long double sign = root.denominator.back() > 0 ? difference.back() : -difference.back();
    order[end] = (sign > 0) - (sign < 0);
  }
  return order;
}

std::optional<bool> parallel_lines(const NativeCut &a, const NativeCut &b)
{
  for (int axis = 0; axis < 3; ++axis) {
    const int j = (axis+1)%3, k = (axis+2)%3;
    const auto sign = product_sum_sign({{a.curve->u[j],b.curve->u[k]},
                                      {-a.curve->u[k],b.curve->u[j]}});
    if (!sign) return {};
    if (*sign != 0) return false;
  }
  return true;
}
// For exactly parallel supports, distance^2 = |(Ob-Oa) x Ua|^2 / |Ua|^2.
// Clear the denominator and compare exact coefficient expressions instead of
// rounding a closest-point construction. Finite trims cannot be closer than
// their infinite supports. Caller establishes parallelism and topology policy.
bool parallel_support_distance_exceeds(const NativeCut &a, const NativeCut &b, double tolerance)
{
  Expansion difference;
  for (int axis = 0; axis < 3; ++axis) {
    const int j = (axis+1)%3, k = (axis+2)%3;
    const auto cross = product_sum({
        {b.curve->origin[j],a.curve->u[k]}, {-a.curve->origin[j],a.curve->u[k]},
        {-b.curve->origin[k],a.curve->u[j]}, {a.curve->origin[k],a.curve->u[j]}});
    if (!cross) return false;
    const auto square = multiply(*cross,*cross);
    const auto threshold = product_sum({{tolerance,tolerance,a.curve->u[axis],a.curve->u[axis]}});
    if (!square || !threshold || !accumulate_scaled(difference,*square,1) ||
        !accumulate_scaled(difference,*threshold,-1)) return false;
  }
  return difference.back() > 0;
}
std::optional<Expansion> endpoint_difference(const NativeCut &a, double at,
                                            const NativeCut &b, double bt, int axis)
{
  return product_sum({{a.curve->origin[axis]}, {a.curve->u[axis],at},
                     {-b.curve->origin[axis]}, {-b.curve->u[axis],bt}});
}

// Each coordinate-axis plane through a's line gives a lower bound on the
// distance to b. Prove both ends of b are beyond the same side of one plane.
bool separated_from_line_plane(const NativeCut &a, const NativeCut &b, double tolerance)
{
  for (int axis = 0; axis < 3; ++axis) {
    const int j = (axis + 1) % 3, k = (axis + 2) % 3;
    const double uj = a.curve->u[j], uk = a.curve->u[k];
    if (uj == 0 && uk == 0) continue;
    const auto minimum = product_sum({{tolerance, tolerance, uj, uj},
                                      {tolerance, tolerance, uk, uk}});
    if (!minimum) continue;
    int side = 0;
    for (double t : {b.edge->start, b.edge->end}) {
      const auto dj = endpoint_difference(a, 0, b, t, j);
      const auto dk = endpoint_difference(a, 0, b, t, k);
      Expansion height;
      if (!dj || !dk || !accumulate_scaled(height, *dj, uk) ||
          !accumulate_scaled(height, *dk, -uj))
        break;
      const int sign = height.back() > 0 ? 1 : height.back() < 0 ? -1 : 0;
      if (!sign || (side && sign != side)) break;
      auto square = multiply(height, height);
      if (!square || !accumulate_scaled(*square, *minimum, -1) || square->back() <= 0)
        break;
      if (side) return true;
      side = sign;
    }
  }
  return false;
}

// Projection onto the common direction identifies whether the nearest pair
// lies at endpoints or in overlapping projection ranges. This handles finite
// parallel trims on both coincident and distinct supports with the same logic.
bool separated_parallel_trims(const NativeCut &a, const NativeCut &b, double tolerance)
{
  for (Id av : a.edge->vertices)
    for (Id bv : b.edge->vertices)
      if (av == bv) return false;
  const auto parallel = parallel_lines(a,b);
  if (!parallel || !*parallel) return false;
  int axis = 0;
  for (int i = 1; i < 3; ++i)
    if (std::abs(a.curve->u[i]) > std::abs(a.curve->u[axis])) axis = i;
  const bool same_direction = (a.curve->u[axis] > 0) == (b.curve->u[axis] > 0);
  const double alo = std::min(a.edge->start,a.edge->end);
  const double ahi = std::max(a.edge->start,a.edge->end);
  const double blo = same_direction ? std::min(b.edge->start,b.edge->end) :
                                      std::max(b.edge->start,b.edge->end);
  const double bhi = same_direction ? std::max(b.edge->start,b.edge->end) :
                                      std::min(b.edge->start,b.edge->end);
  auto projected_difference = [&](double at, double bt) -> std::optional<int> {
    Expansion projection;
    for (int i = 0; i < 3; ++i) {
      const auto delta = endpoint_difference(a,at,b,bt,i);
      if (!delta || !accumulate_scaled(projection,*delta,a.curve->u[i])) return {};
    }
    return projection.back() > 0 ? 1 : projection.back() < 0 ? -1 : 0;
  };
  double at = ahi, bt = blo;
  const auto forward_gap = projected_difference(at,bt);
  if (!forward_gap) return false;
  if (*forward_gap >= 0) {
    at = alo; bt = bhi;
    const auto backward_gap = projected_difference(at,bt);
    if (!backward_gap) return false;
    if (*backward_gap <= 0) return parallel_support_distance_exceeds(a,b,tolerance);
  }
  // Disjoint projection ranges put the minimum at these two endpoints.
  // Compare the full 3D distance, including the perpendicular displacement.
  Expansion separation;
  for (int i = 0; i < 3; ++i) {
    const auto delta = endpoint_difference(a,at,b,bt,i);
    if (!delta) return false;
    const auto square = multiply(*delta,*delta);
    if (!square || !accumulate_scaled(separation,*square,1)) return false;
  }
  const auto threshold = product_sum({{tolerance,tolerance}});
  if (!threshold || !accumulate_scaled(separation,*threshold,-1)) return false;
  return separation.back() > 0;
}
// Newly discovered, nearly parallel cuts require angular resolution. For two
// original rims on different faces, their exact common endpoint and opposite
// progress on one coordinate already prove disjoint open intervals.
std::optional<std::array<int, 2>> opposing_trim_endpoint(const NativeCut &a, const NativeCut &b)
{
  const auto parallel = parallel_lines(a, b);
  if (!parallel) {
    return {};
  }
  if (!*parallel) {
    const auto rim_face = [](const NativeCut &cut) -> Id {
      if (cut.cut->uses.size() != 2 ||
          cut.cut->uses[0].source_boundary == cut.cut->uses[1].source_boundary)
      {
        return 0;
      }
      return cut.cut->uses[cut.cut->uses[0].source_boundary ? 0 : 1].face;
    };
    const Id left = rim_face(a), right = rim_face(b);
    if (!left || !right || left == right) {
      return {};
    }
  }
  int axis = 0;
  for (int i = 1; i < 3; ++i)
    if (std::abs(a.curve->u[i]) > std::abs(a.curve->u[axis])) axis = i;
  if (a.edge->start == a.edge->end || b.edge->start == b.edge->end ||
      b.curve->u[axis] == 0) return {};
  for (int ae = 0; ae < 2; ++ae) {
    const double at = ae == 0 ? a.edge->start : a.edge->end;
    const double other_a = ae == 0 ? a.edge->end : a.edge->start;
    const bool positive_a = (a.curve->u[axis] > 0) == (other_a > at);
    for (int be = 0; be < 2; ++be) {
      const double bt = be == 0 ? b.edge->start : b.edge->end;
      const double other_b = be == 0 ? b.edge->end : b.edge->start;
      const bool positive_b = (b.curve->u[axis] > 0) == (other_b > bt);
      if (positive_a == positive_b) continue;
      const auto equal = same_line_point(a,ExactRoot{{at},{1}},b,ExactRoot{{bt},{1}});
      if (!equal) return {};
      if (*equal) return std::array<int,2>{ae,be};
    }
  }
  return {};
}
}  // namespace

PlanarCutCrossings discover_planar_cut_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options)
{
  PlanarCutCrossings result;
  try {
    const double tolerance = options.distance_tolerance;
    if (!std::isfinite(tolerance) || tolerance <= 0 ||
        !std::isfinite(options.angle_tolerance) || options.angle_tolerance <= 0 ||
        options.angle_tolerance >= 1 || !options.max_pairs || options.max_pairs > 1000000 ||
        !options.max_events || options.max_events > 1000000 ||
        !options.max_junction_visits || options.max_junction_visits > 16777216 ||
        source.cuts.size() > 131072)
      throw Failure{Status::InvalidInput,"Invalid planar cut crossing policy"};
    std::string error;
    if (!validate_source(source.model,&error)) throw Failure{Status::InvalidInput,error};
    const IdIndex<Edge> edges(source.model.edges);
    const IdIndex<Curve> curves(source.model.curves);
    const IdIndex<Face> faces(source.model.faces);
    const IdIndex<Surface> surfaces(source.model.surfaces);
    const IdIndex<Vertex> vertices(source.model.vertices);
    std::vector<const IntersectionCut *> ordered;
    for (const auto &cut : source.cuts) ordered.push_back(&cut);
    std::sort(ordered.begin(),ordered.end(),[](auto a,auto b) {
      return a->intersection < b->intersection;
    });
    std::vector<NativeCut> cuts;
    std::map<Id,size_t> edge_cut_index;
    std::set<Id> cut_edges;
    std::map<Id,std::vector<size_t>> face_cuts;
    size_t incidences = 0;
    for (const auto *cut : ordered) {
      if (!cut->intersection || (!cuts.empty() && cut->intersection == cuts.back().cut->intersection) ||
          !edges.contains(cut->edge) || !cut_edges.insert(cut->edge).second)
        throw Failure{Status::InvalidInput,"Invalid or repeated planar cut identity"};
      const Edge &e = *edges.at(cut->edge);
      const Curve &c = *curves.at(e.curve);
      if (c.kind != CurveKind::Line)
        throw Failure{Status::Unresolved,"Automatic cut crossing discovery requires native lines"};
      const long double speed = norm(c.u);
      if (!(speed > 0) || !std::isfinite(speed))
        throw Failure{Status::Unresolved,"Cut line direction exceeded numeric range"};
      std::array<Interval,3> bounds;
      for (int axis = 0; axis < 3; ++axis)
        bounds[axis] = Interval(c.origin[axis])+Interval(c.u[axis])*
            Interval(std::min(e.start,e.end),std::max(e.start,e.end));
      std::set<Id> incident;
      for (const auto &arc : cut->uses) {
        if (++incidences > 524288)
          throw Failure{Status::Limit,"Planar crossing incidence budget exhausted"};
        if (!faces.contains(arc.face) || arc.use.edge != e.id || !arc.use.parameter_curve ||
            !incident.insert(arc.face).second)
          throw Failure{Status::InvalidInput,"Invalid or repeated planar cut incidence"};
        const Surface &s = *surfaces.at(faces.at(arc.face)->surface);
        if (s.kind != SurfaceKind::Plane && s.kind != SurfaceKind::Sphere &&
            s.kind != SurfaceKind::Cylinder &&
            !(options.allow_spline_incidence && s.kind == SurfaceKind::BSpline))
          throw Failure{Status::Unresolved,"Unsupported opposite cut incidence in planar crossing discovery"};
        if (check_parameter_curve(c,*arc.use.parameter_curve,s,e,
                                  arc.use.parameter_tolerance).status != ParameterCurveStatus::Verified)
          throw Failure{Status::InvalidInput,"Planar cut has an invalid parameter map"};
        if (s.kind == SurfaceKind::Plane) face_cuts[arc.face].push_back(cuts.size());
      }
      if (incident.size() < 2)
        throw Failure{Status::InvalidInput,"Cut crossing discovery requires paired incidences"};
      edge_cut_index.emplace(e.id,cuts.size());
      cuts.push_back({cut,&e,&c,bounds,speed});
    }
    std::set<std::pair<size_t,size_t>> pairs;
    size_t occurrences = 0;
    for (const auto &[face,indices] : face_cuts) {
      (void)face;
      for (size_t i = 0; i < indices.size(); ++i)
        for (size_t j = i+1; j < indices.size(); ++j) {
          if (++occurrences > 4*options.max_pairs)
            throw Failure{Status::Limit,"Planar crossing pair enumeration budget exhausted"};
          pairs.emplace(indices[i],indices[j]);
          if (pairs.size() > options.max_pairs)
            throw Failure{Status::Limit,"Planar crossing pair budget exhausted"};
        }
    }
    std::vector<std::map<double,size_t>> roots(cuts.size());
    std::vector<IntersectionEvent> junctions;
    std::vector<std::map<Id,ExactRoot>> junction_roots;
    std::vector<size_t> parents;
    auto root = [&](size_t index) {
      size_t r = index;
      while (parents[r] != r) r = parents[r];
      while (parents[index] != index) {
        const size_t next = parents[index]; parents[index] = r; index = next;
      }
      return r;
    };
    auto visit = [&]() {
      if (result.junction_visits == options.max_junction_visits)
        throw Failure{Status::Limit,"Cut junction reconciliation budget exhausted"};
      ++result.junction_visits;
    };
    for (const auto &[first,second] : pairs) {
      ++result.compared_pairs;
      const auto &a = cuts[first], &b = cuts[second];
      bool separated = false;
      for (int axis = 0; axis < 3; ++axis) {
        separated |= (Interval(b.bounds[axis].lo)-Interval(a.bounds[axis].hi)).lo > tolerance ||
                     (Interval(a.bounds[axis].lo)-Interval(b.bounds[axis].hi)).lo > tolerance;
      }
      if (separated) continue;
      std::array<Interval,3> delta, determinant;
      for (int axis = 0; axis < 3; ++axis) {
        delta[axis] = Interval(b.curve->origin[axis])-Interval(a.curve->origin[axis]);
        const int j = (axis+1)%3, k = (axis+2)%3;
        determinant[axis] = Interval(a.curve->u[j])*Interval(b.curve->u[k])-
                            Interval(a.curve->u[k])*Interval(b.curve->u[j]);
      }
      int axis = 0;
      for (int i = 1; i < 3; ++i)
        if (magnitude(determinant[i]) > magnitude(determinant[axis])) axis = i;
      const Interval d = determinant[axis];
      const long double angular_band = a.speed*b.speed*options.angle_tolerance;
      std::optional<std::array<int,2>> contact;
      std::array<ExactRoot,2> exact_roots;
      std::array<Interval,2> parameters;
      if (!std::isfinite(angular_band) || (d.lo <= angular_band && d.hi >= -angular_band)) {
        if (separated_parallel_trims(a,b,tolerance)) continue;
        const bool shared = std::find_first_of(a.edge->vertices.begin(), a.edge->vertices.end(),
                                               b.edge->vertices.begin(), b.edge->vertices.end()) !=
                            a.edge->vertices.end();
        if (!shared && (separated_from_line_plane(a, b, tolerance) ||
                        separated_from_line_plane(b, a, tolerance)))
          continue;
        contact = opposing_trim_endpoint(a,b);
        if (!contact)
          throw Failure{Status::Unresolved,"Candidate cuts need parallel/overlap or angular resolution"};
        const std::array<const NativeCut *,2> pair{&a,&b};
        for (int i = 0; i < 2; ++i) {
          const double t = (*contact)[i] == 0 ? pair[i]->edge->start : pair[i]->edge->end;
          exact_roots[i] = ExactRoot{{t},{1}};
          parameters[i] = Interval(t);
        }
      }
      else {
        const int j = (axis+1)%3, k = (axis+2)%3;
        parameters[0] = (delta[j]*Interval(b.curve->u[k])-
                          delta[k]*Interval(b.curve->u[j]))/d;
        parameters[1] = (delta[j]*Interval(a.curve->u[k])-
                          delta[k]*Interval(a.curve->u[j]))/d;
        exact_roots = {line_root(a,b,axis,false),line_root(a,b,axis,true)};
      }
      const std::array<const NativeCut *,2> pair{&a,&b};
      std::array<double,2> values;
      std::array<Id,2> endpoints{};
      std::array<double,2> endpoint_parameters{};
      bool outside = false, near_endpoint = false;
      std::array<bool, 2> exact_interior{};
      std::optional<bool> shared_exact_root;
      for (int i = 0; i < 2; ++i) {
        const auto &cut = *pair[i];
        const auto p = parameters[i];
        if (contact) {
          const int end = (*contact)[i];
          values[i] = end == 0 ? cut.edge->start : cut.edge->end;
          endpoints[i] = cut.edge->vertices[end];
          endpoint_parameters[i] = values[i];
          near_endpoint = true;
          continue;
        }
        const long double band = 8*tolerance/cut.speed;
        const long double lo = std::min(cut.edge->start,cut.edge->end);
        const long double hi = std::max(cut.edge->start,cut.edge->end);
        outside |= (Interval(lo)-Interval(p.hi)).lo > band ||
                   (Interval(p.lo)-Interval(hi)).lo > band;
        values[i] = root_parameter(exact_roots[i]);
        if (!std::isfinite(values[i]) || (p.hi-p.lo)*cut.speed > tolerance/8 ||
            std::abs((long double)values[i]-p.lo)*cut.speed > tolerance/4 ||
            std::abs((long double)values[i]-p.hi)*cut.speed > tolerance/4)
          throw Failure{Status::Unresolved,"Crossing root construction exceeded its world tolerance"};
        if (hi - lo <= 2 * band) {
          if (!shared_exact_root.has_value()) {
            visit();
            shared_exact_root = same_line_point(a, exact_roots[0], b, exact_roots[1]) == true;
          }
          const auto order = *shared_exact_root ?
                                 order_root_against_trim(cut, exact_roots[i], vertices, visit) :
                                 std::nullopt;
          if (order) {
            const auto [start, end] = *order;
            if (start == 0 || end == 0) {
              const int endpoint = start == 0 ? 0 : 1;
              endpoints[i] = cut.edge->vertices[endpoint];
              endpoint_parameters[i] = endpoint == 0 ? cut.edge->start : cut.edge->end;
              near_endpoint = true;
            }
            else if (start == end) {
              outside = true;
            }
            else {
              if (!(lo < values[i] && values[i] < hi)) {
                throw Failure{Status::Unresolved, "Narrow cut root rounded to an endpoint"};
              }
              exact_interior[i] = true;
            }
            continue;
          }
        }
        if (!(p.lo > lo+band && p.hi < hi-band)) {
          near_endpoint = true;
          for (int end = 0; end < 2; ++end) {
            const double t = end == 0 ? cut.edge->start : cut.edge->end;
            if (std::max(std::abs(p.lo-t),std::abs(p.hi-t)) <= band) {
              if (endpoints[i])
                throw Failure{Status::Unresolved,"Cut trim endpoints are too close to distinguish"};
              endpoints[i] = cut.edge->vertices[end];
              endpoint_parameters[i] = t;
            }
          }
        }
      }
      if (outside) continue;
      Id junction_vertex = 0;
      if (near_endpoint) {
        if (endpoints[0] && endpoints[0] == endpoints[1] &&
            distance(evaluate(*a.curve,values[0]),evaluate(*b.curve,values[1])) <= tolerance &&
            distance(evaluate(*a.curve,values[0]),vertices.at(endpoints[0])->position) <= tolerance &&
            distance(evaluate(*b.curve,values[1]),vertices.at(endpoints[0])->position) <= tolerance &&
            distance(evaluate(*a.curve,endpoint_parameters[0]),vertices.at(endpoints[0])->position) <= tolerance &&
            distance(evaluate(*b.curve,endpoint_parameters[1]),vertices.at(endpoints[0])->position) <= tolerance)
          continue;
        for (int i = 0; i < 2; ++i) {
          const auto &cut = *pair[i];
          const auto p = parameters[i];
          const long double lo = std::min(cut.edge->start,cut.edge->end);
          const long double hi = std::max(cut.edge->start,cut.edge->end);
          const long double band = 8*tolerance/cut.speed;
          if (exact_interior[i] || (p.lo > lo+band && p.hi < hi-band)) continue;
          if (!endpoints[i])
            throw Failure{Status::Unresolved,"Near-endpoint root has no resolved native endpoint"};
          const double t = endpoint_parameters[i];
          const auto exact = endpoint_on_line(cut,t,*pair[1-i]);
          if (!exact || !*exact || !(p.lo <= t && t <= p.hi))
            throw Failure{Status::Unresolved,"Near endpoint is not an established line incidence"};
          if (!(distance(evaluate(*cut.curve,t),vertices.at(endpoints[i])->position) <= tolerance))
            throw Failure{Status::Unresolved,"Endpoint incidence disagrees with stored native vertex"};
          values[i] = t;
          if (!junction_vertex || endpoints[i] < junction_vertex) junction_vertex = endpoints[i];
        }
      }
      const Vec3 position = junction_vertex ? vertices.at(junction_vertex)->position :
                                             evaluate(*a.curve,values[0]);
      if (!(distance(position,evaluate(*a.curve,values[0])) <= tolerance) ||
          !(distance(position,evaluate(*b.curve,values[1])) <= tolerance))
        throw Failure{Status::Unresolved,"Projected cut crossing disagrees in world space"};
      for (Id endpoint : endpoints)
        if (endpoint && !(distance(position,vertices.at(endpoint)->position) <= tolerance))
          throw Failure{Status::Unresolved,"Junction endpoint vertices disagree at requested tolerance"};
      std::set<size_t> owners;
      for (int i = 0; i < 2; ++i) {
        const size_t index = i == 0 ? first : second;
        auto next = roots[index].lower_bound(values[i]);
        auto check = [&](auto it) {
          if (std::abs((long double)values[i]-it->first)*pair[i]->speed > 16*tolerance) return;
          if (it->first != values[i])
            throw Failure{Status::Unresolved,"Nearby distinct roots need junction reconciliation"};
          owners.insert(root(it->second));
        };
        if (next != roots[index].end()) check(next);
        if (next != roots[index].begin()) check(std::prev(next));
      }
      std::map<Id,double> attachments;
      std::map<Id,ExactRoot> witnesses;
      auto include = [&](Id id, double t, const ExactRoot &witness) {
        visit();
        const auto [it,fresh] = attachments.emplace(id,t);
        if (!fresh && it->second != t)
          throw Failure{Status::Unresolved,"Junction has conflicting original curve parameters"};
        if (fresh) witnesses.emplace(id,witness);
        else {
          const auto exact = same_root(witnesses.at(id),witness);
          if (!exact || !*exact)
            throw Failure{Status::Unresolved,"Rounded parameter keys represent different exact line roots"};
        }
      };
      for (size_t owner : owners) {
        const auto &event = junctions[owner];
        if (event.vertex && (!junction_vertex || event.vertex < junction_vertex))
          junction_vertex = event.vertex;
        for (const auto &attachment : event.attachments)
          include(attachment.edge,attachment.parameter,junction_roots[owner].at(attachment.edge));
      }
      include(a.edge->id,values[0],exact_roots[0]);
      include(b.edge->id,values[1],exact_roots[1]);
      const size_t canonical = owners.empty() ? junctions.size() : *owners.begin();
      const Vec3 canonical_position = junction_vertex ? vertices.at(junction_vertex)->position :
          owners.empty() ? position : junctions[canonical].position;
      IntersectionEvent event{0,canonical_position,{},junction_vertex};
      const auto reference = *attachments.begin();
      const auto &reference_cut = cuts[edge_cut_index.at(reference.first)];
      const Curve point{0, CurveKind::Line, canonical_position};
      const NativeCut point_carrier{nullptr, nullptr, &point, {}, 0};
      for (const auto &[id,t] : attachments) {
        visit();
        const auto &cut = cuts[edge_cut_index.at(id)];
        if (!owners.empty()) {
          const auto exact = same_line_point(reference_cut,witnesses.at(reference.first),cut,witnesses.at(id));
          if (!exact || !*exact)
            throw Failure{Status::Unresolved,"Repeated root parameters do not establish one exact junction"};
        }
        if (!(distance(canonical_position,evaluate(*cut.curve,t)) <= tolerance))
          throw Failure{Status::Unresolved,"Merged junction disagrees with native curve positions"};
        for (int end = 0; end < 2; ++end)
          if (t == (end == 0 ? cut.edge->start : cut.edge->end) &&
              !(distance(canonical_position,vertices.at(cut.edge->vertices[end])->position) <= tolerance))
            throw Failure{Status::Unresolved,"Merged junction endpoint vertices disagree"};
        // The position can be exact even when the native Line parameter
        // needs rounding. Prove both the parameter and the original root.
        const bool rounded = detail::rounded_line_point_parameter(
                                 *cut.curve, *cut.edge, canonical_position, tolerance) == t &&
                             same_line_point(cut, witnesses.at(id), point_carrier, {{0}, {1}}) ==
                                 true;
        event.attachments.push_back({id, t, rounded});
      }
      if (owners.empty()) {
        parents.push_back(canonical);
        junctions.push_back(std::move(event));
        junction_roots.push_back(std::move(witnesses));
      }
      else {
        junctions[canonical] = std::move(event);
        junction_roots[canonical] = std::move(witnesses);
        for (size_t owner : owners) if (owner != canonical) {
          parents[owner] = canonical;
          junctions[owner] = IntersectionEvent{};
          junction_roots[owner].clear();
        }
      }
      roots[first].emplace(values[0],canonical);
      roots[second].emplace(values[1],canonical);
    }
    size_t output_attachments = 0;
    for (size_t i = 0; i < junctions.size(); ++i) {
      if (root(i) != i) continue;
      if (result.events.size() == options.max_events ||
          junctions[i].attachments.size() > 4*options.max_events-output_attachments)
        throw Failure{Status::Limit,"Planar junction output event or attachment budget exhausted"};
      for (const auto &attachment : junctions[i].attachments) { (void)attachment; visit(); }
      output_attachments += junctions[i].attachments.size();
      junctions[i].id = Id(result.events.size()+1);
      result.events.push_back(std::move(junctions[i]));
    }
    result.status = Status::Resolved;
    return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &exception) { result.status = Status::Unresolved; result.message = exception.what(); }
  result.events.clear();
  return result;
}
}  // namespace blender::solid
