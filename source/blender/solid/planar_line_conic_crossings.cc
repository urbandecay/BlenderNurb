/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "exact_predicates.hh"
#include "id_index.hh"
#include "native_endpoint_jet.hh"
#include "shared_curve_trims.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>
#include <tuple>

namespace blender::solid {
namespace {
using Status = PlanarCutCrossings::Status;
struct Failure { Status status; std::string message; };
struct Cut { const Edge *edge; const Curve *curve; };
double norm(Vec3 p) { return std::hypot(p.x,p.y,p.z); }
bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
long double dot_long(Vec3 a,Vec3 b)
{ return (long double)a.x*b.x+(long double)a.y*b.y+(long double)a.z*b.z; }
bool exactly_on_plane(const Curve &c, const Surface &plane)
{
  // Exact linear equations certify all coefficients of the original support.
  // Evaluating rounded points and comparing distances would not establish this.
  for (Vec3 direction : {c.u,c.kind == CurveKind::Conic ? c.v : Vec3{}}) {
    Curve axis; axis.kind = CurveKind::Line; axis.origin = c.origin; axis.u = direction;
    for (double t : {0.,1.}) {
      const auto sign = detail::exact::line_plane_sign(plane,axis,t);
      if (!sign || *sign != 0) {
        return false;
      }
    }
  }
  return true;
}

double plane_roundoff_allowance(const Curve &curve, const Surface &plane, double tolerance)
{
  const double roundoff =
      128 * std::numeric_limits<double>::epsilon() *
      std::max({1.0, norm(plane.origin), norm(curve.origin), norm(curve.u), norm(curve.v)});
  return std::min(tolerance, roundoff);
}

struct CutProjection {
  int axis;
  double tolerance = 0;
  std::array<Curve, 2> curves;

  Vec3 point(Vec3 p) const
  {
    p[axis] = 0;
    return p;
  }
};

/** Select two original coordinates without rounding the curve coefficients.
 * A real intersection must survive projection. For this rounded pair we can
 * therefore exclude additional crossings by accounting for every projected
 * root. Only shared native endpoint identities can account for contact. */
std::optional<CutProjection> project_rounded_cuts(
    const Model &model, const Cut &first, const Cut &second, const Surface &plane, double tolerance)
{
  const auto shared = [](Id id, const Edge &edge) {
    return id && (id == edge.vertices[0] || id == edge.vertices[1]);
  };

  CutProjection projection{.axis = 2};
  const Vec3 normal = cross(plane.u, plane.v);
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(normal[axis]) > std::abs(normal[projection.axis])) {
      projection.axis = axis;
    }
  }
  const int j = (projection.axis + 1) % 3, k = (projection.axis + 2) % 3;
  const auto rank = detail::exact::product_sum_sign(
      {{plane.u[j], plane.v[k]}, {-plane.u[k], plane.v[j]}});
  if (!rank || !*rank) {
    return {};
  }

  const std::array cuts{&first, &second};
  for (size_t side = 0; side < cuts.size(); ++side) {
    const Edge &edge = *cuts[side]->edge, &opposite = *cuts[1 - side]->edge;
    const Curve &curve = *cuts[side]->curve;
    const double allowed = plane_roundoff_allowance(curve, plane, tolerance);
    if (!planar_parameter_curve(curve, edge, plane, allowed)) {
      return {};
    }
    for (int end = 0; end < 2; ++end) {
      const Id id = edge.vertices[end];
      if (shared(id, opposite)) {
        const Vec3 p = evaluate(curve, end ? edge.end : edge.start);
        const Vertex *anchor = vertex(model, id);
        if (!anchor || !(norm(p - anchor->position) <= allowed)) {
          return {};
        }
      }
    }
    projection.curves[side] = {curve.id, curve.kind, projection.point(curve.origin),
                               projection.point(curve.u), projection.point(curve.v)};
    projection.tolerance = std::max(projection.tolerance, allowed);
  }
  return projection;
}

/** Two affine ellipses with one exact common supporting tangent and centers on
 * opposite sides can meet only at that support point. Cardinal endpoint data
 * supplies that point/tangent from original coefficients, without snapping an
 * arbitrary phase or declaring nearby independent endpoints equivalent. */
template<typename Visit>
std::optional<IntersectionEvent> external_conic_endpoint(const Model &model,const Cut &a,const Cut &b,
    const Surface &plane,double tolerance,Visit &&visit)
{
  if (a.curve->kind != CurveKind::Conic || b.curve->kind != CurveKind::Conic ||
      std::abs(a.edge->end-a.edge->start) > 2*std::numbers::pi ||
      std::abs(b.edge->end-b.edge->start) > 2*std::numbers::pi) return {};
  auto side = [&](Vec3 d,Vec3 radial) -> std::optional<int> {
    detail::exact::Expansion sum{0};
    for (int i = 0; i < 3; ++i) {
      visit(); const int j = (i+1)%3,k = (i+2)%3;
      const auto term = detail::exact::product_sum({
          {d[j],radial[k],plane.u[j],plane.v[k]}, {-d[k],radial[j],plane.u[j],plane.v[k]},
          {-d[j],radial[k],plane.u[k],plane.v[j]}, {d[k],radial[j],plane.u[k],plane.v[j]}});
      if (!term || !detail::exact::accumulate_scaled(sum,*term,1)) return {};
    }
    return sum.back() > 0 ? 1 : sum.back() < 0 ? -1 : 0;
  };
  for (int ai = 0; ai < 2; ++ai) for (int bi = 0; bi < 2; ++bi) {
    visit();
    const auto aj = detail::native_endpoint_jet(*a.curve,ai ? a.edge->end : a.edge->start,1);
    const auto bj = detail::native_endpoint_jet(*b.curve,bi ? b.edge->end : b.edge->start,1);
    if (!aj || !bj || !detail::same_jet_point(*aj,*bj)) continue;
    bool parallel = true;
    for (int i = 0; i < 3; ++i) {
      visit(); const int j = (i+1)%3,k = (i+2)%3;
      const auto sign = detail::exact::product_sum_sign({
          {aj->direction[j],bj->direction[k]}, {-aj->direction[k],bj->direction[j]}});
      parallel &= sign && *sign == 0;
    }
    if (!parallel) continue;
    const auto first = side(aj->direction,aj->offset),second = side(aj->direction,bj->offset);
    if (!first || !second || !*first || *first != -*second) continue;
    // Retain an exactly represented ORIGINAL vertex as the numeric witness.
    // The other original vertex may contain ordinary trigonometric roundoff.
    const Vertex *anchor = nullptr;
    for (Id id : {a.edge->vertices[ai],b.edge->vertices[bi]}) {
      visit(); const Vertex *v = vertex(model,id);
      const detail::NativeEndpointJet point{v->position,{},{},{},1};
      if (detail::same_jet_point(*aj,point) && (!anchor || v->id < anchor->id)) anchor = v;
    }
    if (!anchor) continue;
    IntersectionEvent event{0,anchor->position,{},anchor->id};
    for (const Cut *cut : {&a,&b}) for (int end = 0; end < 2; ++end) {
      visit(); const double t = end ? cut->edge->end : cut->edge->start;
      const auto jet = detail::native_endpoint_jet(*cut->curve,t,1);
      if (!jet || !detail::same_jet_point(*aj,*jet)) continue;
      const Vec3 evaluated = evaluate(*cut->curve,t);
      const Vec3 original = vertex(model,cut->edge->vertices[end])->position;
      if (!finite(evaluated) || norm(evaluated-event.position) > tolerance ||
          norm(original-event.position) > tolerance) return {};
      event.attachments.push_back({cut->edge->id,t});
    }
    return event;
  }
  return {};
}
struct ConicAngleFrame {
  int quarter_turns;
  int sense;
};

/* Equal ellipse carriers may use any of the four cardinal origins and either
 * direction. Match the original coefficients exactly before comparing trims. */
std::optional<ConicAngleFrame> conic_angle_frame(const Curve &first, const Curve &second)
{
  if (first.origin != second.origin) {
    return {};
  }
  const std::array<Vec3, 4> directions{first.u, first.v, first.u * -1, first.v * -1};
  for (int i = 0; i < 4; ++i) {
    if (second.u == directions[i]) {
      const Vec3 next = directions[(i + 1) % 4];
      if (second.v == next || second.v == next * -1) {
        return ConicAngleFrame{i, second.v == next ? 1 : -1};
      }
    }
  }
  return {};
}

template<typename Visit>
bool disjoint_common_conic_trims(const Model &model,const Cut &a,const Cut &b,
    double tolerance,double roundoff,Visit &&visit)
{
  const auto frame = conic_angle_frame(*a.curve, *b.curve);
  if (!frame) {
    return false;
  }
  constexpr double quarter = std::numbers::pi / 2;
  constexpr double period = 4 * quarter;
  const double al = std::min(a.edge->start,a.edge->end),ah = std::max(a.edge->start,a.edge->end);
  const auto [b_min, b_max] = std::minmax(b.edge->start, b.edge->end);
  const double bl = frame->sense > 0 ? b_min : b_max;
  const double bh = frame->sense > 0 ? b_max : b_min;
  if (std::max({std::abs(al),std::abs(ah),std::abs(bl),std::abs(bh)}) > 1000000)
    throw Failure{Status::Unresolved,"Identical Conic trims exceed supported periodic turns"};
  const auto compare = [&](double first, double second, int sense, double quarters) {
    visit();
    const auto sign = detail::exact::product_sum_sign(
        {{first}, {-second, double(sense)}, {-quarters, quarter}});
    if (!sign) throw Failure{Status::Unresolved,"Conic trim comparison exceeded exact arithmetic range"};
    return *sign;
  };
  if (compare(ah, al, 1, 4) > 0 || compare(bh * frame->sense, bl * frame->sense, 1, 4) > 0)
    throw Failure{Status::Unresolved,"Identical Conic trim exceeds one native period"};
  // Compare the original parameters with the exact quarter-turn offset and
  // period images. Never round a shifted endpoint into a new parameter.
  const double turn = std::floor(
      ((long double)al - (long double)bl * frame->sense - (long double)frame->quarter_turns * quarter) /
      period);
  const auto compare_phases = [&](double first, double second, double image) {
    return compare(first, second, frame->sense, image * 4 + frame->quarter_turns);
  };
  auto shared_endpoint = [&](double at,double bt,double allowance) {
    visit();
    const Id av = a.edge->vertices[at == a.edge->start ? 0 : 1];
    const Id bv = b.edge->vertices[bt == b.edge->start ? 0 : 1];
    const Vertex *v = vertex(model,av);
    const Vec3 pa = evaluate(*a.curve,at),pb = evaluate(*b.curve,bt);
    if (!av || av != bv || !v || !finite(pa) || !finite(pb) ||
        norm(pa-pb) > allowance || norm(v->position-pa) > allowance ||
        norm(v->position-pb) > allowance)
      throw Failure{Status::Unresolved,"Identical Conic trim contact lacks a shared native endpoint"};
  };
  for (int image = -2; image <= 2; ++image) {
    const double shift = turn+image;
    const int after = compare_phases(al, bh, shift), before = compare_phases(ah, bl, shift);
    if (after > 0 || before < 0) continue;
    if (after == 0) shared_endpoint(al,bh,tolerance);
    else if (before == 0) shared_endpoint(ah,bl,tolerance);
    else throw Failure{Status::Unresolved,"Identical Conic trims overlap in their interiors"};
  }
  // Adding a period to a stored section parameter can introduce a gap at
  // roundoff scale. Exact interval comparison already excluded interior
  // overlap. Require the existing vertex identity even for a rounded gap.
  for (double at : {al,ah}) for (double bt : {bl,bh}) {
    visit(); const Vec3 pa = evaluate(*a.curve,at),pb = evaluate(*b.curve,bt);
    if (!finite(pa) || !finite(pb))
      throw Failure{Status::Unresolved,"Conic trim endpoint exceeded world arithmetic range"};
    if (norm(pa-pb) > 2*tolerance) continue;
    const long double angular_roundoff = 8 * std::numeric_limits<double>::epsilon() *
                                         std::max({period, std::abs(at), std::abs(bt)});
    bool same_phase = false, rounded_phase = false;
    for (int image = -2; image <= 2; ++image) {
      const double shift = turn + image;
      same_phase |= compare_phases(at, bt, shift) == 0;
      const long double offset = ((long double)shift * 4 + frame->quarter_turns) * quarter;
      rounded_phase |= std::abs((long double)at - (long double)bt * frame->sense - offset) <=
                       angular_roundoff;
    }
    if (!same_phase && !rounded_phase) {
      throw Failure{Status::Unresolved,"Nearby distinct Conic trim endpoints need separate identities"};
    }
    shared_endpoint(at,bt,same_phase ? tolerance : roundoff);
  }
  return true;
}

struct ExactEndpointContact {
  IntersectionEvent event;
  bool distinct_vertices;
};

/* A tangent Line and a nondegenerate ellipse meet at only one point. Two
 * trims on the same ellipse can also meet there, provided their open intervals
 * are disjoint. Prove the endpoint using both original curve parameters before
 * allowing cut reconstruction to share it across separate operand corners. */
template<typename Visit>
std::optional<ExactEndpointContact> exact_cut_endpoint_contact(const Model &model,
                                                               const IdIndex<Vertex> &vertices,
                                                               const Cut &a,
                                                               const Cut &b,
                                                               bool conic_pair,
                                                               double tolerance,
                                                               Visit &&visit)
{
  if (conic_pair &&
      (a.curve->origin != b.curve->origin || a.curve->u != b.curve->u || a.curve->v != b.curve->v))
  {
    return {};
  }
  if (!conic_pair && std::abs(b.edge->end - b.edge->start) >= 2 * std::numbers::pi) {
    return {};
  }
  std::optional<ExactEndpointContact> contact;
  for (int ai = 0; ai < 2; ++ai) for (int bi = 0; bi < 2; ++bi) {
    visit();
    const Id av = a.edge->vertices[ai], bv = b.edge->vertices[bi];
    const double at = ai ? a.edge->end : a.edge->start;
    const double bt = bi ? b.edge->end : b.edge->start;
    const Vec3 point = vertices.at(av)->position;
    if (point != vertices.at(bv)->position || (conic_pair && (at != bt || av == bv))) {
      continue;
    }
    const auto first = detail::native_endpoint_jet(*a.curve, at, 1);
    const auto second = detail::native_endpoint_jet(*b.curve, bt, 1);
    const detail::NativeEndpointJet anchor{point, {}, {}, {}};
    if (!first || !second || !detail::same_jet_point(*first, anchor) ||
        !detail::same_jet_point(*second, anchor))
    {
      continue;
    }
    if (conic_pair) {
      Edge joined = *b.edge;
      joined.vertices[bi] = av;
      if (!disjoint_common_conic_trims(model, a, {&joined, b.curve}, tolerance, 0, visit)) {
        continue;
      }
    }
    else {
      bool parallel = true;
      for (int axis = 0; axis < 3; ++axis) {
        const int j = (axis + 1) % 3, k = (axis + 2) % 3;
        parallel &= detail::exact::product_sum_sign(
                        {{first->direction[j], second->direction[k]},
                         {-first->direction[k], second->direction[j]}}) == 0;
      }
      if (!parallel) {
        continue;
      }
    }
    if (contact) {
      throw Failure{Status::Unresolved, "Planar cuts have several exact endpoint contacts"};
    }
    contact = ExactEndpointContact{
        {0, point, {{a.edge->id, at}, {b.edge->id, bt}}, std::min(av, bv)}, av != bv};
  }
  return contact;
}
/** A shared native endpoint already carries topology identity. Search the full
 * original supports first, so rounded trim estimates cannot truncate that root.
 * Then exclude only isolated roots matching that identity on BOTH parameters.
 * Remaining roots still need strict interior ownership on both original trims. */
template<typename Visit>
void trim_conic_support_roots(const Model &model,const Cut &a,const Cut &b,
    ConicConicIntersection &roots,const PlanarCutCrossingOptions &options,Visit &&visit,
    const CutProjection *projection)
{
  constexpr double period = 2*std::numbers::pi;
  auto band = [&](const Curve &c,const Edge &e) {
    visit();
    const double scale = std::max(norm(c.u),norm(c.v));
    const Vec3 u = c.u/scale,v = c.v/scale;
    const double inverse = std::hypot(norm(u),norm(v))/(scale*norm(cross(u,v)));
    const double width = 16*options.distance_tolerance*inverse+8192*std::numeric_limits<double>::epsilon();
    if (!(width < .125) || !std::isfinite(width) || std::abs(e.end-e.start) > period ||
        std::max(std::abs(e.start),std::abs(e.end)) > 1000000)
      throw Failure{Status::Unresolved,"Shared Conic endpoint exceeds angular resolution"};
    return width;
  };
  const double ab = band(*a.curve,*a.edge),bb = band(*b.curve,*b.edge);
  const double match_distance = projection ? std::min(2 * projection->tolerance,
                                                       options.distance_tolerance) :
                                             options.distance_tolerance;
  struct Anchor { Id vertex; double first,second; Vec3 position; };
  std::vector<Anchor> anchors;
  for (int ai = 0; ai < 2; ++ai) for (int bi = 0; bi < 2; ++bi) {
    visit(); const Id id = a.edge->vertices[ai];
    if (!id || id != b.edge->vertices[bi]) continue;
    const auto *v = vertex(model,id);
    const double at = ai ? a.edge->end : a.edge->start,bt = bi ? b.edge->end : b.edge->start;
    const Vec3 pa = evaluate(*a.curve,at),pb = evaluate(*b.curve,bt);
    const Vec3 ad = tangent(*a.curve,at),bd = tangent(*b.curve,bt);
    const double angle = norm(cross(ad/norm(ad),bd/norm(bd)));
    const Vec3 position = v ? (projection ? projection->point(v->position) : v->position) : Vec3{};
    if (!v || !finite(pa) || !finite(pb) || norm(pa-pb) > options.distance_tolerance ||
        norm(pa-position) > options.distance_tolerance || norm(pb-position) > options.distance_tolerance ||
        !std::isfinite(angle) || angle <= options.angle_tolerance)
      throw Failure{Status::Unresolved,"Shared Conic endpoint lacks checked transverse incidence"};
    anchors.push_back({id,at,bt,position});
  }
  struct Parameter { bool present = false,near = false; double value = 0; long double shift = 0; };
  auto parameter = [&](double value,const Edge &e,double width) {
    const double lo = std::min(e.start,e.end),hi = std::max(e.start,e.end);
    const long double base = std::floor(((long double)lo-value)/period);
    Parameter result;
    for (int image = -1; image <= 2; ++image) {
      visit(); const long double shift = (base+image)*period;
      const double t = double((long double)value+shift);
      if (t < lo-width || t > hi+width) continue;
      if (result.present) { result.near = true; continue; }
      result = {true,t <= lo+width || t >= hi-width,t,shift};
    }
    return result;
  };
  std::set<Id> matched;
  std::vector<ConicConicRoot> interior;
  for (auto root : roots.roots) {
    std::set<Id> identities;
    for (const auto &anchor : anchors) {
      visit();
      if (std::abs(std::remainder(root.first-anchor.first,period)) <= ab &&
          std::abs(std::remainder(root.second-anchor.second,period)) <= bb &&
          norm(root.position-anchor.position) <= match_distance)
        identities.insert(anchor.vertex);
    }
    if (!identities.empty()) {
      if (identities.size() != 1 || !matched.insert(*identities.begin()).second)
        throw Failure{Status::Unresolved,"Shared Conic endpoint matches ambiguous support roots"};
      const Id id = *identities.begin();
      for (const auto &[cut,t,width] : {std::tuple{&a,root.first,ab},std::tuple{&b,root.second,bb}})
        for (int end = 0; end < 2; ++end) {
          visit(); const double endpoint = end ? cut->edge->end : cut->edge->start;
          if (std::abs(std::remainder(t-endpoint,period)) <= width && cut->edge->vertices[end] != id)
            throw Failure{Status::Unresolved,"Nearby distinct Conic endpoint identities remain unresolved"};
        }
      continue;
    }
    const auto first = parameter(root.first,*a.edge,ab),second = parameter(root.second,*b.edge,bb);
    if (!first.present || !second.present) continue;
    if (first.near || second.near)
      throw Failure{Status::Unresolved,"Conic trim endpoint still requires a shared native identity"};
    root.first = first.value; root.second = second.value;
    root.position = evaluate(*a.curve,root.first);
    root.first_low = std::nextafter(double((long double)root.first_low+first.shift),-INFINITY);
    root.first_high = std::nextafter(double((long double)root.first_high+first.shift),INFINITY);
    interior.push_back(root);
  }
  std::set<Id> expected;
  for (const auto &anchor : anchors) expected.insert(anchor.vertex);
  if (matched != expected)
    throw Failure{Status::Unresolved,"A shared Conic endpoint lacks a unique isolated support root"};
  roots.roots = std::move(interior);
  roots.state = roots.roots.empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
}

}
static PlanarCutCrossings discover_planar_elliptic_crossings_impl(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options, bool conic_pairs)
{
  PlanarCutCrossings result;
  try {
    if (!(options.distance_tolerance > 0) || !std::isfinite(options.distance_tolerance) ||
        options.angle_tolerance < 0 || !std::isfinite(options.angle_tolerance) ||
        !options.max_pairs || options.max_pairs > 1048576 ||
        !options.max_events || options.max_events > 1000000 ||
        !options.max_junction_visits || options.max_junction_visits > 16777216 ||
        source.cuts.size() > 131072)
      throw Failure{Status::InvalidInput,"Invalid planar Line/Conic crossing policy"};
    std::string error;
    if (!validate_source(source.model,&error)) throw Failure{Status::InvalidInput,error};
    auto visit = [&]() {
      if (result.junction_visits == options.max_junction_visits)
        throw Failure{Status::Limit,"Planar Line/Conic visit budget exceeded"};
      ++result.junction_visits;
    };
    std::map<Id,Cut> cuts;
    std::map<Id,const Edge *> edges;
    std::map<Id,std::vector<Id>> incident;
    for (const auto &cut : source.cuts) {
      const Edge *e = edge(source.model,cut.edge);
      if (!cut.intersection || !e || cuts.contains(cut.intersection) || !edges.emplace(e->id,e).second)
        throw Failure{Status::InvalidInput,"Invalid planar Line/Conic cut identity"};
      const Curve &c = *curve(source.model,e->curve);
      std::set<Id> faces;
      for (const auto &arc : cut.uses) {
        visit();
        const Face *f = face(source.model,arc.face);
        if (!f || arc.use.edge != e->id || !arc.use.parameter_curve || !faces.insert(f->id).second)
          throw Failure{Status::InvalidInput,"Invalid planar Line/Conic incidence"};
        const Surface &s = *surface(source.model,f->surface);
        if (check_parameter_curve(c,*arc.use.parameter_curve,s,*e,arc.use.parameter_tolerance,
            curve(source.model,s.curve),curve(source.model,s.other_curve)).status != ParameterCurveStatus::Verified)
          throw Failure{Status::Unresolved,"Planar Line/Conic map could not be verified"};
        if (s.kind == SurfaceKind::Plane) incident[f->id].push_back(cut.intersection);
      }
      if (faces.size() < 2) throw Failure{Status::InvalidInput,"Unpaired planar Line/Conic cut"};
      cuts.emplace(cut.intersection,Cut{e,&c});
    }
    constexpr double period = 2*std::numbers::pi;
    constexpr double eps = std::numeric_limits<double>::epsilon();
    const IdIndex<Vertex> vertices = options.resolve_exact_endpoint_sectors ?
                                         IdIndex<Vertex>(source.model.vertices) :
                                         IdIndex<Vertex>{};
    std::set<std::pair<Id,Id>> compared;
    for (auto &[face_id,ids] : incident) {
      std::sort(ids.begin(),ids.end());
      const Surface &plane = *surface(source.model,face(source.model,face_id)->surface);
      for (size_t i = 0; i < ids.size(); ++i) for (size_t j = i+1; j < ids.size(); ++j) {
        visit();
        const Cut *a = &cuts.at(ids[i]), *b = &cuts.at(ids[j]);
        if (conic_pairs) {
          if (a->curve->kind != CurveKind::Conic || b->curve->kind != CurveKind::Conic) continue;
        }
        else {
          if (a->curve->kind == CurveKind::Conic) std::swap(a,b);
          if (a->curve->kind != CurveKind::Line || b->curve->kind != CurveKind::Conic) continue;
        }
        if (!compared.emplace(ids[i], ids[j]).second)
          continue;
        if (result.compared_pairs == options.max_pairs)
          throw Failure{Status::Limit, "Planar Line/Conic pair budget exceeded"};
        ++result.compared_pairs;
        if (!conic_pairs && detail::bounded_curve_trims_separated(
                *a->curve, *a->edge, *b->curve, *b->edge, options.distance_tolerance))
        {
          continue;
        }
        std::optional<CutProjection> projection;
        std::array<Cut, 2> projected;
        if (!exactly_on_plane(*a->curve, plane) || !exactly_on_plane(*b->curve, plane)) {
          if (conic_pairs && detail::bounded_curve_trims_separated(
                                 *a->curve, *a->edge, *b->curve, *b->edge,
                                 options.distance_tolerance))
          {
            continue;
          }
          if (conic_pairs && conic_angle_frame(*a->curve, *b->curve))
          {
            // The two trims on this original carrier have no new interior
            // root even if its constructed frame rounded off the cap plane.
            const double allowance = plane_roundoff_allowance(
                *a->curve, plane, options.distance_tolerance);
            if (planar_parameter_curve(*a->curve, *a->edge, plane, allowance) &&
                planar_parameter_curve(*b->curve, *b->edge, plane, allowance) &&
                // Any remaining gap is at a native shared vertex and must
                // pass the roundoff-sized endpoint check. The exact periodic
                // interval comparison still excludes interior overlap.
                disjoint_common_conic_trims(source.model, *a, *b, allowance, allowance, visit))
            {
              continue;
            }
          }
          projection = project_rounded_cuts(source.model, *a, *b, plane, options.distance_tolerance);
          if (!projection) {
            throw Failure{Status::Unresolved,
                          "Line/conic supports lack exact shared-plane incidence"};
          }
          projected = {{{a->edge, &projection->curves[0]}, {b->edge, &projection->curves[1]}}};
          a = &projected[0];
          b = &projected[1];
        }
        if (conic_pairs && !projection) {
          auto contact = external_conic_endpoint(
              source.model, *a, *b, plane, options.distance_tolerance, visit);
          if (contact) {
            if (result.events.size() == options.max_events)
              throw Failure{Status::Limit, "Planar Conic endpoint event budget exceeded"};
            std::set<Id> known{contact->vertex};
            for (const auto &a : contact->attachments) {
              visit(); const Edge &e = *edges.at(a.edge);
              if (a.parameter == e.start) known.insert(e.vertices[0]);
              if (a.parameter == e.end) known.insert(e.vertices[1]);
            }
            for (const auto &previous : result.events) {
              visit();
              if (norm(previous.position-contact->position) > 2*options.distance_tolerance) continue;
              bool shared = previous.vertex && known.contains(previous.vertex);
              for (const auto &a : previous.attachments) {
                visit(); const Edge &e = *edges.at(a.edge);
                shared |= (a.parameter == e.start && known.contains(e.vertices[0])) ||
                          (a.parameter == e.end && known.contains(e.vertices[1]));
              }
              if (!shared)
                throw Failure{Status::Unresolved,"Nearby Conic endpoint junctions lack common native identity"};
            }
            contact->id = Id(result.events.size()+1); result.events.push_back(std::move(*contact));
            continue;
          }
        }
        if (options.resolve_exact_endpoint_sectors && !projection) {
          auto contact = exact_cut_endpoint_contact(
              source.model, vertices, *a, *b, conic_pairs, options.distance_tolerance, visit);
          if (contact) {
            if (contact->distinct_vertices) {
              if (result.events.size() == options.max_events) {
                throw Failure{Status::Limit, "Planar tangent endpoint event budget exceeded"};
              }
              contact->event.id = Id(result.events.size() + 1);
              result.events.push_back(std::move(contact->event));
            }
            continue;
          }
        }
        // A rounded root just outside an original trim must not hide an
        // unresolved contact between separately owned endpoint identities.
        for (int ai = 0; ai < 2; ++ai) for (int bi = 0; bi < 2; ++bi) {
          visit();
          const Vec3 pa = evaluate(*a->curve,ai ? a->edge->end : a->edge->start);
          const Vec3 pb = evaluate(*b->curve,bi ? b->edge->end : b->edge->start);
          if (!finite(pa) || !finite(pb)) throw Failure{Status::Unresolved,"Conic endpoint arithmetic exceeded range"};
          if (norm(pa-pb) <= 2*options.distance_tolerance && a->edge->vertices[ai] != b->edge->vertices[bi])
            throw Failure{Status::Unresolved,"Nearby Conic endpoint contact requires original native identity"};
        }
        if (conic_pairs) {
          if (!projection &&
              disjoint_common_conic_trims(
                  source.model, *a, *b, options.distance_tolerance,
                  plane_roundoff_allowance(*a->curve, plane, options.distance_tolerance), visit))
          {
            continue;
          }
          Surface search_plane = plane;
          if (projection) {
            search_plane.origin = search_plane.u = search_plane.v = {};
            search_plane.u[(projection->axis + 1) % 3] = 1;
            search_plane.v[(projection->axis + 2) % 3] = 1;
          }
          if (result.junction_visits == options.max_junction_visits)
            throw Failure{Status::Limit,"Planar Conic visit budget exceeded"};
          ConicConicOptions remaining;
          remaining.distance_tolerance = options.distance_tolerance;
          remaining.max_visits = std::min(size_t(1048576),
              options.max_junction_visits-result.junction_visits);
          bool shared = false;
          for (Id av : a->edge->vertices) for (Id bv : b->edge->vertices) {
            visit(); shared |= av && av == bv;
          }
          Edge first_trim = *a->edge,second_trim = *b->edge;
          if (shared) {
            first_trim.start = second_trim.start = 0;
            first_trim.end = second_trim.end = period;
          }
          if (result.junction_visits == options.max_junction_visits)
            throw Failure{Status::Limit,"Planar Conic endpoint preflight exhausted work"};
          remaining.max_visits = std::min(size_t(1048576),options.max_junction_visits-result.junction_visits);
          bool full_support = shared;
          auto roots = intersect_coplanar_conics(*a->curve,first_trim,*b->curve,second_trim,
              search_plane,remaining,&error);
          if (roots) result.junction_visits += roots->visited;
          // A root near one finite trim endpoint may be strictly outside the
          // other trim. A complete support search can prove that exclusion;
          // it cannot invent an identity for a contact inside BOTH trims.
          if (!full_support && (!roots || roots->state == EdgePlaneState::Uncertain) &&
              result.junction_visits < options.max_junction_visits) {
            first_trim.start = second_trim.start = 0;
            first_trim.end = second_trim.end = period;
            remaining.max_visits = std::min(size_t(1048576),options.max_junction_visits-result.junction_visits);
            roots = intersect_coplanar_conics(*a->curve,first_trim,*b->curve,second_trim,
                search_plane,remaining,&error);
            if (roots) result.junction_visits += roots->visited;
            full_support = true;
          }
          if (!roots || roots->state == EdgePlaneState::Uncertain)
            throw Failure{roots && roots->visited == remaining.max_visits ? Status::Limit : Status::Unresolved,
                          "Planar Conic crossings: "+error};
          if (full_support) {
            trim_conic_support_roots(source.model, *a, *b, *roots, options, visit,
                                     projection ? &*projection : nullptr);
          }
          if (projection && roots->state != EdgePlaneState::Separated) {
            throw Failure{Status::Unresolved, "Projected Conic pair may cross in its interior"};
          }
          for (const auto &root : roots->roots) {
            visit();
            const Vec3 other = evaluate(*b->curve,root.second);
            const double native_error = 64*std::numeric_limits<double>::epsilon()*
                std::max({1.,norm(root.position),norm(other)});
            if (norm(other-root.position) > native_error)
              throw Failure{Status::Unresolved,"Planar Conic root lacks native endpoint accuracy"};
            const Vec3 ad = tangent(*a->curve,root.first), bd = tangent(*b->curve,root.second);
            const double transverse = norm(cross(ad/norm(ad),bd/norm(bd)));
            if (!std::isfinite(transverse) || transverse <= options.angle_tolerance)
              throw Failure{Status::Unresolved,"Planar Conic angle policy needs contact resolution"};
            for (const auto &previous : result.events) {
              visit();
              if (norm(previous.position-root.position) <= 2*options.distance_tolerance)
                throw Failure{Status::Unresolved,"Nearby planar Conic junctions need a common identity proof"};
            }
            if (result.events.size() == options.max_events)
              throw Failure{Status::Limit,"Planar Conic event budget exceeded"};
            result.events.push_back({Id(result.events.size()+1),root.position,
                {{a->edge->id,root.first},{b->edge->id,root.second}}});
          }
          continue;
        }
        const double low = std::min(b->edge->start,b->edge->end);
        const double high = std::max(b->edge->start,b->edge->end);
        if (high-low > period || std::max(std::abs(low),std::abs(high)) > 1000000)
          throw Failure{Status::Unresolved,"Planar Conic spans unsupported periodic turns"};
        const double scale = std::max(norm(b->curve->u),norm(b->curve->v));
        if (!(scale > 0) || !std::isfinite(scale))
          throw Failure{Status::Unresolved,"Planar Conic frame exceeds numeric range"};
        const Vec3 u = b->curve->u/scale, v = b->curve->v/scale;
        const long double uu = dot_long(u,u), uv = dot_long(u,v), vv = dot_long(v,v);
        const long double det = uu*vv-uv*uv;
        if (!(det > 4096*eps*uu*vv))
          throw Failure{Status::Unresolved,"Planar Conic frame is ill conditioned"};
        const double band = std::max(options.angle_tolerance,double((uu+vv)/std::sqrt(det))*
            (8*options.distance_tolerance/scale+4096*eps));
        if (!std::isfinite(band) || band >= .125)
          throw Failure{Status::Unresolved,"Planar Conic angular resolution is insufficient"};
        // The conic's affine radial equation supplies the ellipse implicitly.
        // This temporary support is arithmetic only; no native surface is added.
        Surface radial; radial.kind = SurfaceKind::Cylinder; radial.origin = b->curve->origin;
        radial.u = b->curve->u; radial.v = b->curve->v; radial.w = cross(u,v);
        struct SharedEndpoint { Id vertex; double line,conic; Vec3 point; };
        std::vector<SharedEndpoint> shared_endpoints;
        const double speed = norm(a->curve->u);
        for (int ai = 0; ai < 2; ++ai) for (int bi = 0; bi < 2; ++bi) {
          visit(); const Id id = a->edge->vertices[ai];
          if (!id || id != b->edge->vertices[bi]) continue;
          const double at = ai ? a->edge->end : a->edge->start,bt = bi ? b->edge->end : b->edge->start;
          const Vec3 pa = evaluate(*a->curve,at),pb = evaluate(*b->curve,bt);
          const Vertex *v = vertex(source.model,id);
          if (!v) {
            throw Failure{Status::Unresolved, "Shared Line/Conic endpoint has no native vertex"};
          }
          const Vec3 position = projection ? projection->point(v->position) : v->position;
          const Vec3 derivative = tangent(*b->curve,bt);
          const double angle = norm(cross(a->curve->u/speed,derivative/norm(derivative)));
          if (!finite(pa) || !finite(pb) || norm(pa-pb) > options.distance_tolerance ||
              norm(pa-position) > options.distance_tolerance || norm(pb-position) > options.distance_tolerance ||
              !std::isfinite(angle) || angle <= std::max(options.angle_tolerance,4096*eps))
            throw Failure{Status::Unresolved,"Shared Line/Conic endpoint lacks checked transverse incidence"};
          shared_endpoints.push_back({id,at,bt,position});
        }
        Edge line_trim = *a->edge;
        if (!shared_endpoints.empty()) {
          const double lo = std::min(line_trim.start,line_trim.end),hi = std::max(line_trim.start,line_trim.end);
          const double padding = std::max({1.,std::abs(lo),std::abs(hi)});
          line_trim.start = std::nextafter(lo-padding,-INFINITY);
          line_trim.end = std::nextafter(hi+padding,INFINITY);
          if (!std::isfinite(line_trim.start) || !std::isfinite(line_trim.end))
            throw Failure{Status::Unresolved,"Line/Conic endpoint search exceeds native arithmetic range"};
        }
        auto roots = intersect_line_quadric(*a->curve,line_trim,radial,&error);
        if (roots && roots->state == EdgePlaneState::Uncertain && shared_endpoints.empty()) {
          // A root can round to a Line trim endpoint and still miss the
          // finite Conic. Isolate it in the neighboring representable cell
          // and let both original trims decide its ownership below.
          line_trim.start = std::nextafter(std::min(a->edge->start, a->edge->end), -INFINITY);
          line_trim.end = std::nextafter(std::max(a->edge->start, a->edge->end), INFINITY);
          if (std::isfinite(line_trim.start) && std::isfinite(line_trim.end)) {
            roots = intersect_line_quadric(*a->curve, line_trim, radial, &error);
          }
        }
        if (!roots || roots->state == EdgePlaneState::Uncertain ||
            roots->state == EdgePlaneState::Coincident || roots->tangent)
          throw Failure{Status::Unresolved,"Planar Line/Conic contact needs resolution"};
        std::set<Id> matched_endpoints;
        const double match_distance = projection ?
            std::min(2 * projection->tolerance, options.distance_tolerance) : options.distance_tolerance;
        for (double t : roots->parameters) {
          visit();
          const Vec3 p = evaluate(*a->curve,t), delta = (p-b->curve->origin)/scale;
          const long double du = dot_long(delta,u), dv = dot_long(delta,v);
          const double x = double((du*vv-dv*uv)/det), y = double((dv*uu-du*uv)/det);
          const double theta = std::atan2(y,x);
          if (!finite(p) || !finite(delta) || !std::isfinite(theta) || std::abs(std::hypot(x,y)-1) > band)
            throw Failure{Status::Unresolved,"Planar root disagrees with native Conic"};
          const double line_band = 8*options.distance_tolerance/speed+512*eps*std::abs(t);
          if (!std::isfinite(line_band)) throw Failure{Status::Unresolved,"Line/Conic parameter resolution exceeded range"};
          std::set<Id> identities;
          for (const auto &endpoint : shared_endpoints) {
            visit();
            if (std::abs(t-endpoint.line) <= line_band &&
                std::abs(std::remainder(theta-endpoint.conic,period)) <= band &&
                norm(p-endpoint.point) <= match_distance)
              identities.insert(endpoint.vertex);
          }
          if (!identities.empty()) {
            if (identities.size() != 1 || !matched_endpoints.insert(*identities.begin()).second)
              throw Failure{Status::Unresolved,"Shared Line/Conic endpoint matches ambiguous support roots"};
            const Id id = *identities.begin();
            for (int end = 0; end < 2; ++end) {
              visit();
              const double at = end ? a->edge->end : a->edge->start,bt = end ? b->edge->end : b->edge->start;
              if ((std::abs(t-at) <= line_band && a->edge->vertices[end] != id) ||
                  (std::abs(std::remainder(theta-bt,period)) <= band && b->edge->vertices[end] != id))
                throw Failure{Status::Unresolved,"Nearby Line/Conic endpoint identities remain distinct"};
            }
            continue;
          }
          if (t < std::min(a->edge->start,a->edge->end)-line_band ||
              t > std::max(a->edge->start,a->edge->end)+line_band) continue;
          const double q = theta+std::ceil((low-theta)/period)*period;
          if (q-low > band && high-q < -band && q-period < low-band) continue;
          if (q < low || q > high || q-low <= band || high-q <= band)
            throw Failure{Status::Unresolved,"Planar Line/Conic endpoint needs an identity proof"};
          if (projection) {
            throw Failure{Status::Unresolved, "Projected Line/Conic pair may cross in its interior"};
          }
          if (t-std::min(a->edge->start,a->edge->end) <= line_band ||
              std::max(a->edge->start,a->edge->end)-t <= line_band ||
              norm(evaluate(*b->curve,q)-p) > options.distance_tolerance)
            throw Failure{Status::Unresolved,"Planar Line/Conic trim ownership is unresolved"};
          const Vec3 derivative = tangent(*b->curve,q);
          const double transverse = norm(cross(a->curve->u/speed,derivative/norm(derivative)));
          if (!std::isfinite(transverse) || transverse <= std::max(options.angle_tolerance,4096*eps))
            throw Failure{Status::Unresolved,"Planar Line/Conic crossing is not transverse"};
          std::optional<size_t> nearby;
          for (size_t i = 0; i < result.events.size(); ++i) {
            visit();
            if (norm(result.events[i].position-p) <= 2*options.distance_tolerance) {
              if (nearby) throw Failure{Status::Unresolved,"Several nearby Line/Conic junctions remain ambiguous"};
              nearby = i;
            }
          }
          if (nearby) {
            if (result.junction_visits == options.max_junction_visits)
              throw Failure{Status::Limit,"Line/Conic join work exhausted"};
            const IntersectionEvent candidate{Id(result.events.size()+1),p,{{a->edge->id,t},{b->edge->id,q}}};
            auto joined = reconcile_exact_cut_events(source,result.events[*nearby],candidate,
                options.distance_tolerance,options.max_junction_visits-result.junction_visits);
            result.junction_visits += joined.junction_visits;
            if (joined.status != Status::Resolved) throw Failure{joined.status,joined.message};
            result.events[*nearby] = std::move(joined.events.front()); continue;
          }
          if (result.events.size() == options.max_events)
            throw Failure{Status::Limit,"Planar Line/Conic event budget exceeded"};
          result.events.push_back({Id(result.events.size()+1),p,{{a->edge->id,t},{b->edge->id,q}}});
        }
        std::set<Id> expected_endpoints;
        for (const auto &endpoint : shared_endpoints) expected_endpoints.insert(endpoint.vertex);
        if (matched_endpoints != expected_endpoints)
          throw Failure{Status::Unresolved,"Shared Line/Conic endpoint lacks a unique isolated support root"};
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
PlanarCutCrossings discover_planar_line_conic_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options)
{
  return discover_planar_elliptic_crossings_impl(source,options,false);
}
PlanarCutCrossings discover_planar_conic_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options)
{
  return discover_planar_elliptic_crossings_impl(source,options,true);
}
}  // namespace blender::solid
