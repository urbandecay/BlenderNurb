/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_uv_arrangement.hh"
#include "SOL_parametric.hh"
#include "SOL_spline.hh"
#include "exact_predicates.hh"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>
#include <tuple>

namespace blender::solid {
namespace {
struct Failure {
  UVArrangementStatus status;
  const char *message;
};
struct Winding {
  const std::map<Id,const UVArc *> &arcs;
  double tolerance;
  size_t &visits;
  size_t budget;
  const std::map<Id, SurfaceUV> *anchors = nullptr;
  const std::array<SurfaceUV, 2> *enclosure = nullptr;
  struct ArcSample {
    SurfaceBounds bounds;
    Vec3 start, end;
  };
  std::map<std::tuple<Id, double, double>, ArcSample> spline_samples{};

  ArcSample sample_interval(const UVArc &arc, double start, double end)
  {
    const auto [low, high] = std::minmax(start, end);
    const auto evaluate_interval = [&]() {
      const auto bounds = bound_curve(arc.curve, low, high);
      if (!bounds) {
        throw Failure{UVArrangementStatus::Uncertain, "UV curve interval could not be bounded"};
      }
      return ArcSample{*bounds, evaluate(arc.curve, low), evaluate(arc.curve, high)};
    };
    ArcSample sample;
    if (arc.curve.kind == CurveKind::BSpline && std::isfinite(low) && std::isfinite(high)) {
      // Region witnesses often encounter the same spline interval. Reuse
      // its unanchored geometry, independent of witness and traversal.
      const auto key = std::tuple{arc.id, low, high};
      const auto found = spline_samples.find(key);
      if (found != spline_samples.end()) {
        sample = found->second;
      }
      else {
        sample = evaluate_interval();
        if (spline_samples.size() < 4096) {
          spline_samples.emplace(key, sample);
        }
      }
    }
    else {
      sample = evaluate_interval();
    }
    if (start > end) {
      std::swap(sample.start, sample.end);
    }
    return sample;
  }

  int operator()(const std::vector<UVArcUse> &loop, Vec3 query)
  {
    long double angle = 0;
    const auto contains = [&](Vec3 point) {
      const auto &[minimum, maximum] = *enclosure;
      return minimum[0] <= point.x && point.x <= maximum[0] &&
             minimum[1] <= point.y && point.y <= maximum[1];
    };
    struct Interval { double first, last; };
    for (const auto &use : loop) {
      const UVArc &arc = *arcs.at(use.arc);
      const Interval directed{use.reversed ? arc.end : arc.start,
                              use.reversed ? arc.start : arc.end};
      std::vector<Interval> pending{directed};
      while (!pending.empty()) {
        if (visits == budget)
          throw Failure{UVArrangementStatus::Limit,"UV region point-location budget exhausted"};
        ++visits;
        const auto interval = pending.back(); pending.pop_back();
        auto [bounds, a, b] = sample_interval(arc, interval.first, interval.last);
        if (anchors) {
          // Include each endpoint's connection to the canonical vertex in
          // the convex enclosure used to prove the chord's angular change.
          const auto connect = [&](Vec3 &end, Id id) {
            const auto &uv = anchors->at(id);
            end = {uv[0], uv[1], 0};
          };
          if (interval.first == directed.first) {
            connect(a, use.reversed ? arc.last : arc.first);
          }
          if (interval.last == directed.last) {
            connect(b, use.reversed ? arc.first : arc.last);
          }
          for (int axis = 0; axis < 2; ++axis) {
            bounds.min[axis] = std::min({bounds.min[axis], a[axis], b[axis]});
            bounds.max[axis] = std::max({bounds.max[axis], a[axis], b[axis]});
          }
        }
        const auto touches = [&](Vec3 point) {
          return enclosure ? contains(point) :
                             std::hypot(point.x - query.x, point.y - query.y) <= tolerance;
        };
        if (touches(a) || touches(b))
          throw Failure{UVArrangementStatus::Uncertain,"UV region witness touches a boundary"};
        const bool excluded = enclosure ?
                                  (*enclosure)[1][0] < bounds.min.x ||
                                      (*enclosure)[0][0] > bounds.max.x ||
                                      (*enclosure)[1][1] < bounds.min.y ||
                                      (*enclosure)[0][1] > bounds.max.y :
                                  (long double)query.x+tolerance < bounds.min.x ||
                                      (long double)query.x-tolerance > bounds.max.x ||
                                      (long double)query.y+tolerance < bounds.min.y ||
                                      (long double)query.y-tolerance > bounds.max.y;
        if (excluded) {
          // The convex enclosure avoids the query, so replacing this interval
          // by its endpoint chord preserves its angular change around the query.
          const long double ax = (long double)a.x-query.x, ay = (long double)a.y-query.y;
          const long double bx = (long double)b.x-query.x, by = (long double)b.y-query.y;
          const long double contribution = std::atan2(ax*by-ay*bx,ax*bx+ay*by);
          if (!std::isfinite(contribution))
            throw Failure{UVArrangementStatus::Uncertain,"UV winding exceeds numerical range"};
          angle += contribution;
          continue;
        }
        const double middle = interval.first+(interval.last-interval.first)/2;
        const bool enclosed = !enclosure && bounds.max.x - bounds.min.x <= 2 * tolerance &&
                              bounds.max.y - bounds.min.y <= 2 * tolerance;
        if (middle == interval.first || middle == interval.last || enclosed)
          throw Failure{UVArrangementStatus::Uncertain,"UV boundary proximity is unresolved"};
        pending.push_back({middle,interval.last});
        pending.push_back({interval.first,middle});
      }
    }
    const long double winding = angle/(2*std::numbers::pi_v<long double>);
    const long double integer = std::round(winding);
    if (!std::isfinite(winding) || std::abs(winding-integer) > 1e-7 || std::abs(integer) > 1)
      throw Failure{UVArrangementStatus::Uncertain,"UV loop winding is not a simple resolved boundary"};
    return int(integer);
  }
};
std::map<Id, SurfaceUV> index_uv_vertices(std::span<const UVVertex> vertices)
{
  std::map<Id, SurfaceUV> result;
  for (const UVVertex &vertex : vertices) {
    result.emplace(vertex.id, vertex.position);
  }
  return result;
}

/** Bound the signed loop area from the anchor polygon and elliptic segments,
 * with the possible detour through each original curve endpoint. */
int analytic_region_orientation(const std::vector<UVArcUse> &loop,
                                const std::map<Id, const UVArc *> &indexed,
                                const std::map<Id, SurfaceUV> &anchors,
                                size_t &visits, size_t budget)
{
  using namespace detail::exact;
  Expansion area{0}, lower_segments{0}, upper_segments{0};
  long double uncertainty = 0;
  constexpr long double infinity = std::numeric_limits<long double>::infinity();
  const auto upper = [&](long double value) { return std::nextafter(value, infinity); };
  const auto distance = [&](const SurfaceBounds &p, SurfaceUV anchor) {
    return std::max({upper(std::abs((long double)p.min.x - anchor[0])),
                     upper(std::abs((long double)p.max.x - anchor[0])),
                     upper(std::abs((long double)p.min.y - anchor[1])),
                     upper(std::abs((long double)p.max.y - anchor[1]))});
  };
  for (const auto &use : loop) {
    if (visits == budget) return 0;
    ++visits;
    const UVArc &arc = *indexed.at(use.arc);
    if (arc.curve.kind != CurveKind::Conic && arc.curve.kind != CurveKind::Line &&
        (!arc.curve.spline || arc.curve.spline->degree != 1 || arc.curve.spline->poles.size() != 2))
      return 0;
    const SurfaceUV a = anchors.at(use.reversed ? arc.last : arc.first);
    const SurfaceUV b = anchors.at(use.reversed ? arc.first : arc.last);
    const auto x = bound_curve(arc.curve, use.reversed ? arc.end : arc.start,
                                          use.reversed ? arc.end : arc.start);
    const auto y = bound_curve(arc.curve, use.reversed ? arc.start : arc.end,
                                          use.reversed ? arc.start : arc.end);
    if (!x || !y) return 0;
    const auto term = product_sum({{a[0], b[1]}, {-a[1], b[0]}});
    if (!term || !accumulate_scaled(area, *term, 1)) return 0;
    if (arc.curve.kind == CurveKind::Conic) {
      const auto &u = arc.curve.u, &v = arc.curve.v;
      const auto determinant = product_sum({{u.x, v.y}, {-u.y, v.x}});
      if (!determinant || determinant->back() == 0) {
        return 0;
      }
      const long double delta = std::abs((long double)arc.end - arc.start);
      if (!(delta > 0 && delta <= 2 * std::numbers::pi_v<long double>)) {
        return 0;
      }
      // The conic and its closing chord contribute det(u, v) times
      // delta - sin(delta). For 0 <= delta <= 1 this is bounded by
      // delta cubed over 8 and delta cubed over 4. The expression is
      // monotone, and delta + 1 supplies another upper bound.
      const auto lower = [&](long double value) { return std::nextafter(value, -infinity); };
      const long double l = std::min(1.L, lower(delta)), h = upper(delta);
      const long double low = lower(lower(lower(l * l) * l) / 8);
      const long double high = std::min(upper(upper(upper(h * h) * h) / 4), upper(h + 1));
      const int direction = (arc.start < arc.end) != use.reversed ? 1 : -1;
      const bool positive = (determinant->back() > 0) == (direction > 0);
      if (!accumulate_scaled(lower_segments, *determinant, direction * (positive ? low : high)) ||
          !accumulate_scaled(upper_segments, *determinant, direction * (positive ? high : low)))
      {
        return 0;
      }
    }
    const long double ex = distance(*x, a), ey = distance(*y, b);
    const long double width = upper(std::max(std::abs((long double)a[0] - b[0]),
                                               std::abs((long double)a[1] - b[1])));
    // Bound the signed area perturbation of an anchored edge detouring via
    // the two native curve endpoints. Its two determinants are sums of two products.
    uncertainty = upper(uncertainty + 2 * upper(upper(upper(ex + ey) * width) + upper(ex * ey)));
  }
  Expansion positive = area, negative = std::move(area);
  if (!accumulate_scaled(positive, lower_segments, 1) ||
      !accumulate_scaled(negative, upper_segments, 1) ||
      !add_exact(positive, -uncertainty) || !add_exact(negative, uncertainty))
  {
    return 0;
  }
  return positive.back() > 0 ? 1 : negative.back() < 0 ? -1 : 0;
}

int loop_orientation(const std::vector<UVArcUse> &loop,
                     const std::map<Id, const UVArc *> &indexed,
                     Winding &winding,
                     double tolerance,
                     const auto &get_anchors)
{
  const auto orientation_from_arc = [&](const UVArcUse &use) {
    const UVArc &arc = *indexed.at(use.arc);
    const auto bound = bound_curve(arc.curve,arc.start,arc.end);
    if (!bound) {
      return 0;
    }
    for (const double fraction : {.5, .25, .75}) {
      const double parameter = std::lerp(arc.start, arc.end, fraction);
      const Vec3 point = evaluate(arc.curve, parameter);
      const Vec3 direction = tangent(arc.curve, parameter) *
                             ((arc.end > arc.start) != use.reversed ? 1 : -1);
      const double size = std::hypot(direction.x, direction.y);
      if (!std::isfinite(size) || size == 0) {
        continue;
      }
      const Vec3 left{-direction.y / size, direction.x / size, 0};
      double step = std::max(
          std::hypot(bound->max.x - bound->min.x, bound->max.y - bound->min.y) * .125,
          4 * tolerance);
      if (!std::isfinite(step)) {
        continue;
      }
      for (int trial = 0; trial < 48 && step > 2 * tolerance; ++trial, step *= .5) {
        try {
          const int l = winding(loop, point + left * step), r = winding(loop, point - left * step);
          if (l == 1 && r == 0) {
            return 1;
          }
          if (l == 0 && r == -1) {
            return -1;
          }
        }
        catch (const Failure &failure) {
          if (failure.status != UVArrangementStatus::Uncertain) {
            throw;
          }
        }
      }
    }
    return 0;
  };
  if (const int orientation = orientation_from_arc(loop.front())) {
    return orientation;
  }
  if (const int orientation = analytic_region_orientation(
          loop, indexed, get_anchors(), winding.visits, winding.budget))
  {
    return orientation;
  }
  // A short edge near a corner might have no clear probe on either side.
  // Another edge of the same simple loop can still establish its winding.
  for (size_t i = 1; i < loop.size(); ++i) {
    if (const int orientation = orientation_from_arc(loop[i])) {
      return orientation;
    }
  }
  throw Failure{UVArrangementStatus::Uncertain, "UV loop orientation could not be resolved"};
}

/** An exterior walk can return to a shared vertex before finishing the whole
 * component. Recover each simple ring while retaining every directed side. */
void append_simple_uv_rings(const std::vector<UVArcUse> &walk,
                            const std::map<Id, const UVArc *> &arcs,
                            std::vector<std::vector<UVArcUse>> &rings)
{
  std::vector<UVArcUse> path;
  std::vector<Id> vertices;
  std::map<Id, size_t> positions;
  std::set<Id> used_arcs;
  for (const UVArcUse &use : walk) {
    const UVArc &arc = *arcs.at(use.arc);
    const Id from = use.reversed ? arc.last : arc.first;
    const Id to = use.reversed ? arc.first : arc.last;
    if (!used_arcs.insert(use.arc).second) {
      throw Failure{UVArrangementStatus::Uncertain, "UV partition has a slit"};
    }
    positions.emplace(from, path.size());
    path.push_back(use);
    vertices.push_back(from);
    const auto closed = positions.find(to);
    if (closed == positions.end()) {
      continue;
    }
    if (rings.size() == 4096) {
      throw Failure{UVArrangementStatus::Limit, "UV partition exceeds its loop budget"};
    }
    const size_t first = closed->second;
    rings.emplace_back(path.begin() + first, path.end());
    for (size_t i = first; i < vertices.size(); ++i) {
      positions.erase(vertices[i]);
    }
    path.resize(first);
    vertices.resize(first);
  }
}
}  // namespace

UVRegions group_uv_regions(std::span<const UVVertex> vertices,
                            std::span<const UVArc> arcs,
                            std::span<const std::vector<UVArcUse>> loops,
                            double tolerance,
                            size_t max_visits)
{
  UVRegions result;
  try {
    if (!std::isfinite(tolerance) || tolerance <= 0 || !max_visits || max_visits > 16777216)
      throw Failure{UVArrangementStatus::InvalidInput,"Invalid UV region policy"};
    if (loops.size() > 4096)
      throw Failure{UVArrangementStatus::Limit,"UV region containment exceeds its loop budget"};
    const auto graph = build_uv_cycles(vertices,arcs,tolerance);
    if (graph.status != UVArrangementStatus::Success)
      throw Failure{graph.status,"Invalid UV region boundary graph"};
    std::map<Id,const UVArc *> indexed;
    for (const auto &arc : arcs) indexed.emplace(arc.id,&arc);
    std::set<Id> used_arcs, used_vertices;
    for (const auto &loop : loops) {
      if (loop.empty()) throw Failure{UVArrangementStatus::InvalidInput,"Empty UV region loop"};
      Id first = 0, previous = 0;
      for (const auto &use : loop) {
        if (!indexed.contains(use.arc) || !used_arcs.insert(use.arc).second)
          throw Failure{UVArrangementStatus::InvalidInput,"Repeated or missing UV region arc"};
        const auto &arc = *indexed.at(use.arc);
        const Id from = use.reversed ? arc.last : arc.first;
        const Id to = use.reversed ? arc.first : arc.last;
        if ((previous && previous != from) || !used_vertices.insert(from).second)
          throw Failure{UVArrangementStatus::Uncertain,"UV region loops touch or fail to connect"};
        if (!first) first = from;
        previous = to;
      }
      if (previous != first)
        throw Failure{UVArrangementStatus::InvalidInput,"UV region loop does not close"};
    }
    if (used_arcs.size() != arcs.size())
      throw Failure{UVArrangementStatus::InvalidInput,"UV region loops omit source arcs"};
    std::optional<std::map<Id, SurfaceUV>> anchors;
    const auto get_anchors = [&]() -> const std::map<Id, SurfaceUV> & {
      if (!anchors) anchors = index_uv_vertices(vertices);
      return *anchors;
    };
    Winding winding{indexed,tolerance,result.visited,max_visits};
    std::vector<int> orientations;
    std::vector<Vec3> witnesses;
    for (const auto &loop : loops) {
      const UVArcUse &use = loop.front();
      const UVArc &arc = *indexed.at(use.arc);
      witnesses.push_back(evaluate(arc.curve,use.reversed ? arc.end : arc.start));
      const int orientation = loop_orientation(loop, indexed, winding, tolerance, get_anchors);
      orientations.push_back(orientation);
    }
    // The noncrossing/disjoint input contract makes containment laminar.
    // Validate alternating material/hole nesting before assigning ownership.
    const size_t count = loops.size();
    std::vector<unsigned char> contains(count*count,0);
    std::vector<size_t> depths(count,0), region_index(count,count);
    for (size_t i = 0; i < count; ++i)
      for (size_t j = 0; j < count; ++j)
        if (i != j && winding(loops[j],witnesses[i])) {
          contains[j*count+i] = 1;
          ++depths[i];
        }
    for (size_t i = 0; i < count; ++i)
      if (orientations[i] > 0) {
        region_index[i] = result.regions.size();
        result.regions.push_back({i,{}});
      }
    for (size_t i = 0; i < count; ++i) {
      size_t parent = count;
      for (size_t j = 0; j < count; ++j) {
        if (!contains[j*count+i]) continue;
        if (parent == count || depths[j] > depths[parent]) parent = j;
        else if (depths[j] == depths[parent])
          throw Failure{UVArrangementStatus::Uncertain,"UV boundary has ambiguous enclosing borders"};
      }
      if (parent == count) {
        if (orientations[i] < 0)
          throw Failure{UVArrangementStatus::Uncertain,"UV hole has no enclosing positive border"};
      }
      else {
        if (depths[parent]+1 != depths[i] || orientations[parent] == orientations[i])
          throw Failure{UVArrangementStatus::Uncertain,"UV material boundaries have inconsistent nesting"};
        if (orientations[i] < 0)
          result.regions[region_index[parent]].holes.push_back(i);
      }
    }
    result.status = UVArrangementStatus::Success;
    return result;
  }
  catch (const Failure &failure) {
    result.status = failure.status; result.message = failure.message;
  }
  catch (const std::exception &exception) {
    result.status = UVArrangementStatus::Failed; result.message = exception.what();
  }
  result.regions.clear();
  return result;
}

UVPartition partition_uv_regions(std::span<const UVVertex> vertices,
                                 std::span<const UVArc> arcs,
                                 double tolerance,
                                 size_t max_visits)
{
  UVPartition result;
  try {
    if (!std::isfinite(tolerance) || tolerance <= 0 || !max_visits || max_visits > 16777216)
      throw Failure{UVArrangementStatus::InvalidInput,"Invalid UV partition policy"};
    auto graph = build_uv_cycles(vertices,arcs,tolerance);
    if (graph.status != UVArrangementStatus::Success) {
      result.status = graph.status;
      result.message = graph.message;
      return result;
    }
    if (graph.cycles.size() > 4096)
      throw Failure{UVArrangementStatus::Limit,"UV partition exceeds its loop budget"};
    std::map<Id,const UVArc *> indexed;
    std::map<Id,Id> parents;
    for (const auto &vertex : vertices) parents.emplace(vertex.id,vertex.id);
    auto root = [&](Id id) {
      Id top = id;
      while (parents.at(top) != top) top = parents.at(top);
      while (parents.at(id) != id) {
        const Id next = parents.at(id); parents.at(id) = top; id = next;
      }
      return top;
    };
    for (const auto &arc : arcs) {
      indexed.emplace(arc.id,&arc);
      const Id a = root(arc.first), b = root(arc.last);
      parents.at(std::max(a,b)) = std::min(a,b);
    }
    std::optional<std::map<Id, SurfaceUV>> anchors;
    const auto get_anchors = [&]() -> const std::map<Id, SurfaceUV> & {
      if (!anchors) anchors = index_uv_vertices(vertices);
      return *anchors;
    };
    Winding winding{indexed,tolerance,result.visited,max_visits};
    std::vector<std::vector<UVArcUse>> cycles;
    std::vector<std::array<size_t, 2>> exteriors;
    std::vector<Id> components;
    std::vector<Vec3> witnesses;
    std::vector<size_t> positive;
    const auto contains_ring = [&](size_t outer, size_t inner) {
      const auto locate = [&](Vec3 point) -> std::optional<int> {
        try {
          return winding(cycles[outer], point);
        }
        catch (const Failure &failure) {
          if (failure.status != UVArrangementStatus::Uncertain) {
            throw;
          }
          return {};
        }
      };
      if (const auto first = locate(witnesses[inner])) {
        if (*first < 0) {
          throw Failure{UVArrangementStatus::Uncertain, "UV outer ring winding is reversed"};
        }
        return *first == 1;
      }
      // The input graph is already cut at its crossings. A ring can come
      // close to another border at one endpoint and still have a clear
      // boundary witness on another part of the same connected ring.
      std::optional<int> side;
      for (const auto &use : cycles[inner]) {
        if (result.visited == max_visits) {
          throw Failure{UVArrangementStatus::Limit, "UV ring containment exhausted its work budget"};
        }
        ++result.visited;
        const auto &arc = *indexed.at(use.arc);
        const auto next = locate(evaluate(arc.curve, std::midpoint(arc.start, arc.end)));
        if (!next) {
          continue;
        }
        if (side && *side != *next) {
          throw Failure{UVArrangementStatus::Uncertain, "UV ring witnesses disagree on containment"};
        }
        side = next;
      }
      if (!side) {
        throw Failure{UVArrangementStatus::Uncertain, "UV ring containment has no clear witness"};
      }
      if (*side < 0) {
        throw Failure{UVArrangementStatus::Uncertain, "UV outer ring winding is reversed"};
      }
      return *side == 1;
    };
    for (auto &walk : graph.cycles) {
      const size_t start = cycles.size();
      append_simple_uv_rings(walk, indexed, cycles);
      const size_t end = cycles.size();
      std::optional<size_t> outer;
      for (size_t i = start; i < end; ++i) {
        const auto &loop = cycles[i];
        const auto &first = *indexed.at(loop.front().arc);
        witnesses.push_back(evaluate(first.curve, loop.front().reversed ? first.end : first.start));
        components.push_back(root(first.first));
        if (loop_orientation(loop, indexed, winding, tolerance, get_anchors) > 0) {
          if (outer) {
            throw Failure{UVArrangementStatus::Uncertain,
                          "UV partition cannot assign multiple outer rings to one region"};
          }
          outer = i;
        }
      }
      if (outer) {
        positive.push_back(*outer);
        auto &region = result.regions.emplace_back(UVRegion{*outer, {}});
        for (size_t i = start; i < end; ++i) {
          if (i == *outer) continue;
          const auto &use = cycles[i].front();
          const auto &arc = *indexed.at(use.arc);
          const Vec3 point = evaluate(arc.curve, std::midpoint(arc.start, arc.end));
          if (winding(cycles[*outer], point) != 1) {
            throw Failure{UVArrangementStatus::Uncertain,
                          "A joined UV hole must lie inside its outer ring"};
          }
          region.holes.push_back(i);
        }
      }
      else {
        exteriors.push_back({start, end});
      }
      if (end > start + 1) result.joined_walks.push_back({std::move(walk), start, end});
    }
    // A negative cycle bounds the exterior of its connected graph component.
    // It becomes a hole in the innermost positive cycle of ANOTHER component.
    // Same-component positive cycles already occupy its interior, and must never
    // own their own exterior. Adjacent positive cycles can share cut edges.
    auto enclosing_region = [&](size_t i) {
      size_t owner = positive.size();
      for (size_t r = 0; r < positive.size(); ++r) {
        const size_t candidate = positive[r];
        if (components[candidate] == components[i] || !contains_ring(candidate, i))
          continue;
        if (owner == positive.size()) { owner = r; continue; }
        const size_t previous = positive[owner];
        const bool candidate_inside = contains_ring(previous, candidate);
        const bool previous_inside = contains_ring(candidate, previous);
        if (candidate_inside && !previous_inside) owner = r;
        else if (candidate_inside || !previous_inside)
          throw Failure{UVArrangementStatus::Uncertain,"UV partition has ambiguous hole ownership"};
      }
      return owner;
    };
    for (const auto &[start, end] : exteriors) {
      const size_t owner = enclosing_region(start);
      if (end > start + 1 && owner == positive.size()) {
        throw Failure{UVArrangementStatus::Uncertain,
                      "Touching UV rings need an enclosing material region"};
      }
      for (size_t i = start + 1; i < end; ++i) {
        if (enclosing_region(i) != owner) {
          throw Failure{UVArrangementStatus::Uncertain,
                        "Touching UV rings have different enclosing regions"};
        }
      }
      if (owner != positive.size()) {
        for (size_t i = start; i < end; ++i) result.regions[owner].holes.push_back(i);
      }
    }
    result.cycles = std::move(cycles);
    result.status = UVArrangementStatus::Success;
    return result;
  }
  catch (const Failure &failure) {
    result.status = failure.status; result.message = failure.message;
  }
  catch (const std::exception &exception) {
    result.status = UVArrangementStatus::Failed; result.message = exception.what();
  }
  result.regions.clear();
  result.cycles.clear();
  result.joined_walks.clear();
  return result;
}

UVPartition partition_trimmed_uv_regions(
    std::span<const UVVertex> vertices, std::span<const UVArc> arcs,
    std::span<const std::vector<UVArcUse>> trims, double tolerance, size_t max_visits)
{
  UVPartition result;
  try {
    if (trims.empty() || trims.size() > 4096)
      throw Failure{UVArrangementStatus::InvalidInput,"Invalid source trim loop count"};
    result = partition_uv_regions(vertices,arcs,tolerance,max_visits);
    if (result.status != UVArrangementStatus::Success) return result;
    std::map<Id,const UVArc *> indexed;
    for (const auto &arc : arcs) indexed.emplace(arc.id,&arc);
    std::set<Id> trim_arcs;
    std::vector<int> orientations;
    std::optional<std::map<Id, SurfaceUV>> anchors;
    const auto get_anchors = [&]() -> const std::map<Id, SurfaceUV> & {
      if (!anchors) anchors = index_uv_vertices(vertices);
      return *anchors;
    };
    Winding winding{indexed,tolerance,result.visited,max_visits};
    for (const auto &loop : trims) {
      if (loop.empty())
        throw Failure{UVArrangementStatus::InvalidInput,"Empty source trim loop"};
      Id first = 0, previous = 0;
      std::set<Id> loop_vertices;
      for (const auto &use : loop) {
        if (!indexed.contains(use.arc) || !trim_arcs.insert(use.arc).second)
          throw Failure{UVArrangementStatus::InvalidInput,"Missing or repeated source trim arc"};
        const UVArc &arc = *indexed.at(use.arc);
        const Id from = use.reversed ? arc.last : arc.first;
        const Id to = use.reversed ? arc.first : arc.last;
        if (previous && previous != from)
          throw Failure{UVArrangementStatus::InvalidInput,"Source trim loop is disconnected"};
        if (!loop_vertices.insert(from).second)
          throw Failure{UVArrangementStatus::Uncertain, "Source trim repeats a vertex"};
        if (!first) first = from;
        previous = to;
      }
      if (previous != first)
        throw Failure{UVArrangementStatus::InvalidInput,"Source trim loop does not close"};
      orientations.push_back(loop_orientation(loop, indexed, winding, tolerance, get_anchors));
    }
    // Region zero is the unbounded exterior. Both directed sides of each arc
    // inherit the owner of their cycle, including hole cycles of bounded regions.
    std::vector<size_t> cycle_owner(result.cycles.size(),0);
    for (size_t r = 0; r < result.regions.size(); ++r) {
      const UVRegion &region = result.regions[r];
      cycle_owner[region.outer] = r+1;
      for (size_t hole : region.holes) cycle_owner[hole] = r+1;
    }
    std::map<std::pair<Id,bool>,size_t> side_owner;
    for (size_t i = 0; i < result.cycles.size(); ++i)
      for (const auto &use : result.cycles[i])
        side_owner.emplace(std::pair{use.arc,use.reversed},cycle_owner[i]);
    std::vector<std::vector<std::pair<size_t,bool>>> adjacent(result.regions.size()+1);
    for (const auto &arc : arcs) {
      const size_t a = side_owner.at({arc.id,false}), b = side_owner.at({arc.id,true});
      const bool barrier = trim_arcs.contains(arc.id);
      adjacent[a].push_back({b,barrier});
      adjacent[b].push_back({a,barrier});
    }
    std::vector<int> inside(adjacent.size(),-1);
    inside[0] = 0;
    std::vector<size_t> pending{0};
    for (size_t i = 0; i < pending.size(); ++i) {
      const size_t from = pending[i];
      for (const auto &[to,barrier] : adjacent[from]) {
        const int expected = inside[from]^int(barrier);
        if (inside[to] == -1) { inside[to] = expected; pending.push_back(to); }
        else if (inside[to] != expected)
          throw Failure{UVArrangementStatus::Uncertain,"Source trim graph has contradictory region sides"};
      }
    }
    if (pending.size() != inside.size())
      throw Failure{UVArrangementStatus::Uncertain,"Source trim graph has unreachable regions"};
    // Outer material lies inside its loop; hole material lies outside its loop.
    // Check these absolute sides as well as parity: an outside/nested hole must
    // not silently introduce an extra material island.
    for (size_t i = 0; i < trims.size(); ++i) {
      const int left_material = int((orientations[i] > 0) == (i == 0));
      for (const auto &use : trims[i])
        if (inside[side_owner.at({use.arc,use.reversed})] != left_material ||
            inside[side_owner.at({use.arc,!use.reversed})] != 1-left_material)
          throw Failure{UVArrangementStatus::Uncertain,"Source outer and hole borders disagree with region material"};
    }
    std::vector<UVRegion> kept;
    for (size_t i = 0; i < result.regions.size(); ++i)
      if (inside[i+1]) kept.push_back(result.regions[i]);
    result.regions = std::move(kept);
    return result;
  }
  catch (const Failure &failure) {
    result.status = failure.status; result.message = failure.message;
  }
  catch (const std::exception &exception) {
    result.status = UVArrangementStatus::Failed; result.message = exception.what();
  }
  result.regions.clear(); result.cycles.clear(); result.joined_walks.clear();
  return result;
}

UVRegionWitnesses find_uv_region_witnesses(
    std::span<const UVVertex> vertices, std::span<const UVArc> arcs,
    std::span<const std::vector<UVArcUse>> loops, std::span<const UVRegion> regions,
    double tolerance, size_t max_visits, size_t witness_index, bool allow_narrow_witness)
{
  UVRegionWitnesses result;
  try {
    if (!std::isfinite(tolerance) || tolerance <= 0 || !max_visits || max_visits > 16777216)
      throw Failure{UVArrangementStatus::InvalidInput,"Invalid UV witness policy"};
    if (loops.size() > 4096 || regions.size() > 4096)
      throw Failure{UVArrangementStatus::Limit,"UV witnesses exceed the region budget"};
    const auto graph = build_uv_cycles(vertices,arcs,tolerance);
    if (graph.status != UVArrangementStatus::Success)
      throw Failure{graph.status,"Invalid UV witness graph"};
    std::map<Id,const UVArc *> indexed;
    for (const auto &arc : arcs) indexed.emplace(arc.id,&arc);
    std::set<size_t> used_loops;
    std::set<std::pair<Id,bool>> used_sides;
    for (const auto &region : regions) {
      auto validate_loop = [&](size_t index) {
        if (index >= loops.size() || !used_loops.insert(index).second || loops[index].empty())
          throw Failure{UVArrangementStatus::InvalidInput,"Missing or repeated UV witness border"};
        Id first = 0, previous = 0;
        std::set<Id> used_vertices;
        for (const auto &use : loops[index]) {
          if (!indexed.contains(use.arc) || !used_sides.emplace(use.arc,use.reversed).second)
            throw Failure{UVArrangementStatus::InvalidInput,"Missing or repeated UV witness arc side"};
          const UVArc &arc = *indexed.at(use.arc);
          const Id from = use.reversed ? arc.last : arc.first;
          const Id to = use.reversed ? arc.first : arc.last;
          if ((previous && previous != from) || !used_vertices.insert(from).second)
            throw Failure{UVArrangementStatus::InvalidInput,"UV witness border is not a simple connected loop"};
          if (!first) first = from;
          previous = to;
        }
        if (previous != first)
          throw Failure{UVArrangementStatus::InvalidInput,"UV witness border is open"};
      };
      validate_loop(region.outer);
      for (size_t hole : region.holes) validate_loop(hole);
    }
    const auto find_witness = [&](const UVRegion &region,
                                  Winding &winding) -> std::optional<SurfaceUV> {
      size_t skip = witness_index;
      for (const auto &use : loops[region.outer]) {
        const UVArc &arc = *indexed.at(use.arc);
        const auto bound = bound_curve(arc.curve,arc.start,arc.end);
        if (!bound) continue;
        for (double fraction : {.5,.25,.75}) {
          const double parameter = arc.start+(arc.end-arc.start)*fraction;
          const Vec3 p = evaluate(arc.curve,parameter);
          const Vec3 direction = tangent(arc.curve,parameter)*
                                ((arc.end > arc.start) != use.reversed ? 1 : -1);
          const double size = std::hypot(direction.x,direction.y);
          if (!std::isfinite(size) || size == 0) continue;
          const Vec3 left{-direction.y/size,direction.x/size,0};
          double step = std::max(std::hypot(bound->max.x-bound->min.x,
                                            bound->max.y-bound->min.y)*.125,8*winding.tolerance);
          if (!std::isfinite(step)) continue;
          for (int trial = 0; trial < 64 && step > 2*winding.tolerance; ++trial, step *= .5) {
            const Vec3 query = p+left*step;
            if (!std::isfinite(query.x) || !std::isfinite(query.y)) continue;
            try {
              if (winding(loops[region.outer],query) != 1) continue;
              bool clear = true;
              for (size_t hole : region.holes)
                if (winding(loops[hole],query) != 0) { clear = false; break; }
              if (!clear) continue;
              if (skip) {
                --skip;
                break;
              }
              return SurfaceUV{query.x, query.y};
            }
            catch (const Failure &failure) {
              if (failure.status != UVArrangementStatus::Uncertain) throw;
            }
          }
        }
      }
      return {};
    };
    Winding winding{indexed,tolerance,result.visited,max_visits};
    std::optional<std::map<Id, SurfaceUV>> anchors;
    for (const UVRegion &region : regions) {
      auto point = find_witness(region, winding);
      if (!point && allow_narrow_witness) {
        if (!anchors) anchors = index_uv_vertices(vertices);
        // The interval bounds must still clear every boundary, even when a
        // thin region does not contain a point with the nominal clearance.
        Winding exact{indexed, 0, result.visited, max_visits, &*anchors};
        point = find_witness(region, exact);
      }
      if (!point) {
        throw Failure{UVArrangementStatus::Uncertain, "No resolved interior UV witness was found"};
      }
      result.points.push_back(*point);
    }
    result.status = UVArrangementStatus::Success;
    return result;
  }
  catch (const Failure &failure) {
    result.status = failure.status; result.message = failure.message;
  }
  catch (const std::exception &exception) {
    result.status = UVArrangementStatus::Failed; result.message = exception.what();
  }
  result.points.clear();
  return result;
}

struct UVTrimClassifier::Data {
  std::vector<UVArc> arcs;
  std::map<Id,const UVArc *> indexed;
  std::vector<std::vector<UVArcUse>> trims;
  std::map<Id, SurfaceUV> anchors;
};

std::optional<UVTrimClassifier> prepare_uv_trim_classifier(
    std::span<const UVVertex> vertices, std::span<const UVArc> arcs,
    std::span<const std::vector<UVArcUse>> trims, double tolerance, std::string *error,
    size_t *remaining_visits) try
{
  const size_t budget = remaining_visits ? std::min(size_t(262144), *remaining_visits) : 262144;
  if (budget == 0) throw std::runtime_error("Prepared UV trim exhausted its work budget");
  const auto partition = partition_trimmed_uv_regions(vertices, arcs, trims, tolerance, budget);
  if (remaining_visits) *remaining_visits -= partition.visited;
  if (partition.status != UVArrangementStatus::Success || partition.regions.size() != 1)
    throw std::runtime_error(partition.message.empty() ? "Unresolved UV source trimming region" :
                                                       partition.message);
  size_t count = 0;
  for (const auto &loop : trims) count += loop.size();
  if (count != arcs.size())
    throw std::runtime_error("Prepared UV trims must use every source arc exactly once");
  auto data = std::make_shared<UVTrimClassifier::Data>();
  data->arcs.assign(arcs.begin(),arcs.end());
  data->trims.assign(trims.begin(),trims.end());
  for (const auto &arc : data->arcs) data->indexed.emplace(arc.id,&arc);
  data->anchors = index_uv_vertices(vertices);
  return UVTrimClassifier(std::move(data));
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}

UVTrimLocation UVTrimClassifier::classify_rectangle(std::array<double,2> minimum,
                                                    std::array<double,2> maximum,
                                                    double tolerance,size_t max_visits) const try
{
  UVTrimLocation result;
  result.status = UVArrangementStatus::InvalidInput;
  if (!data_ || !std::isfinite(tolerance) || tolerance < 0 || !max_visits || max_visits > 16777216)
    return result;
  for (int axis = 0; axis < 2; ++axis)
    if (!std::isfinite(minimum[axis]) || !std::isfinite(maximum[axis]) ||
        !(minimum[axis] < maximum[axis])) return result;
  std::function<bool(const Curve &,double,double,size_t)> exclude;
  exclude = [&](const Curve &curve,double start,double end,size_t depth) {
    if (result.visited == max_visits) {
      result.status = UVArrangementStatus::Limit; return false;
    }
    ++result.visited;
    const auto box = bound_curve(curve,start,end);
    if (!box) return false;
    for (int axis = 0; axis < 2; ++axis)
      if (std::nextafter((long double)minimum[axis]-box->max[axis],-INFINITY) > tolerance ||
          std::nextafter((long double)box->min[axis]-maximum[axis],-INFINITY) > tolerance) return true;
    if (depth == 24) return false;
    const double middle = std::midpoint(start,end);
    if (middle == start || middle == end) return false;
    return exclude(curve,start,middle,depth+1) && exclude(curve,middle,end,depth+1);
  };
  result.status = UVArrangementStatus::Uncertain;
  for (const auto &arc : data_->arcs)
    if (!exclude(arc.curve,arc.start,arc.end,0)) return result;
  if (result.visited == max_visits) {
    result.status = UVArrangementStatus::Limit; return result;
  }
  // A connected rectangle with no trim-border contact has uniform winding.
  const auto seed = classify({std::midpoint(minimum[0],maximum[0]),
                             std::midpoint(minimum[1],maximum[1])},
                            tolerance,max_visits-result.visited);
  result.visited += seed.visited;
  result.status = seed.status; result.message = seed.message;
  if (seed.status == UVArrangementStatus::Success) result.inside = seed.inside;
  return result;
}
catch (const std::exception &exception) {
  UVTrimLocation result;
  result.status = UVArrangementStatus::Failed; result.message = exception.what();
  return result;
}

UVTrimLocation UVTrimClassifier::classify(std::array<double,2> point,
                                         double tolerance, size_t max_visits) const
{
  return classify_point(point, tolerance, max_visits);
}

UVTrimLocation UVTrimClassifier::classify_enclosure(SurfaceUV minimum,
                                                   SurfaceUV maximum,
                                                   size_t max_visits) const
{
  SurfaceUV point;
  for (int axis = 0; axis < 2; ++axis) {
    if (!std::isfinite(minimum[axis]) || !std::isfinite(maximum[axis]) ||
        minimum[axis] > maximum[axis])
    {
      return {UVArrangementStatus::InvalidInput, false, 0, "Invalid UV point enclosure"};
    }
    point[axis] = std::midpoint(minimum[axis], maximum[axis]);
  }
  const std::array enclosure{minimum, maximum};
  return classify_point(point, 0, max_visits, &enclosure);
}

UVTrimLocation UVTrimClassifier::classify_point(SurfaceUV point,
                                               double tolerance,
                                               size_t max_visits,
                                               const std::array<SurfaceUV, 2> *enclosure) const
{
  UVTrimLocation result;
  try {
    if (!data_ || !std::isfinite(point[0]) || !std::isfinite(point[1]) ||
        !std::isfinite(tolerance) || tolerance < 0 || !max_visits || max_visits > 16777216)
      throw Failure{UVArrangementStatus::InvalidInput,"Invalid prepared UV trim query"};
    Winding winding{data_->indexed, tolerance, result.visited, max_visits,
                    enclosure ? &data_->anchors : nullptr, enclosure};
    const Vec3 query{point[0],point[1],0};
    result.outer_winding = winding(data_->trims.front(),query);
    result.inside = result.outer_winding != 0;
    if (result.inside)
      for (size_t i = 1; i < data_->trims.size(); ++i)
        if (winding(data_->trims[i],query)) { result.inside = false; break; }
    result.status = UVArrangementStatus::Success;
    return result;
  }
  catch (const Failure &failure) {
    result.status = failure.status; result.message = failure.message;
  }
  catch (const std::exception &exception) {
    result.status = UVArrangementStatus::Failed; result.message = exception.what();
  }
  result.inside = false;
  return result;
}
}  // namespace blender::solid
